#include "src/sentry_auto_aim/frame_capture_worker.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "io/camera.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/frame_sequence_gap.hpp"

using namespace std::chrono_literals;

namespace sentry
{
namespace
{
constexpr auto CAMERA_READ_TIMEOUT = 100ms;
constexpr auto CAMERA_STALL_TIMEOUT = 1500ms;
}  // namespace

class FrameCaptureWorker::Impl
{
public:
    Impl(
        const std::string & config_path, std::size_t worker_count,
        auto_aim::YoloPerformanceMode performance_mode,
        std::chrono::milliseconds reorder_wait)
    : camera_(config_path), reorder_wait_(reorder_wait)
    {
        if (worker_count == 0 || worker_count > MAX_INFERENCE_WORKERS) {
            throw std::invalid_argument("Inference worker count must be in [1, 3]");
        }
        inference_yolos_.push_back(std::make_unique<auto_aim::YOLO>(
            config_path, false, performance_mode));
        for (std::size_t index = 1; index < worker_count; ++index) {
            inference_yolos_.push_back(inference_yolos_.front()->create_worker());
        }
    }

    ~Impl()
    {
        request_stop();
        join();
    }

    Impl(const Impl &) = delete;
    Impl & operator=(const Impl &) = delete;

    void start()
    {
        if (started_) throw std::logic_error("Capture worker already started");
        started_ = true;
        try {
            for (std::size_t index = 0; index < inference_yolos_.size(); ++index) {
                inference_threads_.emplace_back(
                    &Impl::inference_loop, this, index);
            }
            capture_thread_ = std::thread(&Impl::capture_loop, this);
        } catch (...) {
            request_stop();
            join();
            throw;
        }
    }

    void request_stop() noexcept
    {
        stop_requested_.store(true);
        input_ready_.notify_all();
        result_ready_.notify_all();
    }

    void join() noexcept
    {
        if (capture_thread_.joinable()) capture_thread_.join();
        for (auto & worker : inference_threads_) {
            if (worker.joinable()) worker.join();
        }
    }

    bool wait_for_next(CapturedFrame & frame, std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto caller_deadline = std::chrono::steady_clock::now() + timeout;
        while (true) {
            while (!completed_frames_.empty() &&
                          completed_frames_.begin()->first < next_expected_sequence_) {
                completed_frames_.erase(completed_frames_.begin());
                ++stats_.late_result_drops;
            }

            auto expected = completed_frames_.find(next_expected_sequence_);
            if (expected != completed_frames_.end()) {
                frame = std::move(expected->second);
                completed_frames_.erase(expected);
                ++next_expected_sequence_;
                gap_wait_started_at_.reset();
                frame.result_queue_wait =
                    std::chrono::steady_clock::now() - frame.inference_completed_at;
                if (last_delivered_timestamp_ && frame.timestamp <= *last_delivered_timestamp_) {
                    ++stats_.timestamp_order_drops;
                    continue;
                }
                last_delivered_timestamp_ = frame.timestamp;
                return true;
            }

            const auto pending_sequence = input_frames_.empty()
                ? std::optional<std::uint64_t>{}
                : std::optional<std::uint64_t>{input_frames_.front().sequence};
            const auto in_flight = in_flight_frames_.lower_bound(next_expected_sequence_);
            const auto in_flight_sequence = in_flight == in_flight_frames_.end()
                ? std::optional<std::uint64_t>{}
                : std::optional<std::uint64_t>{in_flight->first};
            const auto next_completed = completed_frames_.lower_bound(next_expected_sequence_);
            const auto completed_sequence = next_completed == completed_frames_.end()
                ? std::optional<std::uint64_t>{}
                : std::optional<std::uint64_t>{next_completed->first};
            const auto known_drops = tools::known_dropped_prefix(
                next_expected_sequence_, latest_captured_sequence_, pending_sequence,
                in_flight_sequence, completed_sequence);
            if (known_drops > 0) {
                // 队列已淘汰的帧没有等待价值；只对仍在推理中的缺口执行有界重排等待。
                stats_.known_drop_skips += known_drops;
                next_expected_sequence_ += known_drops;
                gap_wait_started_at_.reset();
                continue;
            }

            if (!completed_frames_.empty()) {
                const auto earliest = completed_frames_.begin();
                if (!gap_wait_started_at_) gap_wait_started_at_ = std::chrono::steady_clock::now();
                const auto gap_deadline = *gap_wait_started_at_ + reorder_wait_;
                const bool workers_done = finished_workers_ == inference_threads_.size();
                if (workers_done || std::chrono::steady_clock::now() >= gap_deadline) {
                    // 等待超时后，仍在推理的帧记为重排超时；已淘汰的帧归入已知丢弃。
                    const auto gap_size = earliest->first - next_expected_sequence_;
                    std::uint64_t active_count = pending_sequence &&
                        *pending_sequence >= next_expected_sequence_ &&
                        *pending_sequence < earliest->first ? 1 : 0;
                    for (auto it = in_flight_frames_.lower_bound(next_expected_sequence_);
                              it != in_flight_frames_.end() && it->first < earliest->first; ++it) {
                        ++active_count;
                    }
                    stats_.reorder_skips += active_count;
                    stats_.known_drop_skips += gap_size - active_count;
                    if (pending_sequence && *pending_sequence < earliest->first) {
                        input_frames_.pop_front();
                    }
                    next_expected_sequence_ = earliest->first;
                    gap_wait_started_at_.reset();
                    continue;
                }
                if (std::chrono::steady_clock::now() >= caller_deadline) return false;
                result_ready_.wait_until(lock, std::min(caller_deadline, gap_deadline));
                continue;
            }

            const auto expected_in_flight = in_flight_frames_.find(next_expected_sequence_);
            const auto active_timestamp = expected_in_flight != in_flight_frames_.end()
                ? std::optional<std::chrono::steady_clock::time_point>{expected_in_flight->second}
                : pending_sequence && *pending_sequence == next_expected_sequence_
                    ? std::optional<std::chrono::steady_clock::time_point>{input_frames_.front().timestamp}
                    : std::optional<std::chrono::steady_clock::time_point>{};
            if (active_timestamp &&
                    std::chrono::steady_clock::now() - *active_timestamp > kMaxFrameAge) {
                // 没有后续结果时也要给卡住的推理设终点，迟到结果随后按旧序号丢弃。
                if (pending_sequence && *pending_sequence == next_expected_sequence_) {
                    input_frames_.pop_front();
                }
                ++stats_.reorder_skips;
                ++next_expected_sequence_;
                gap_wait_started_at_.reset();
                continue;
            }

            const bool all_done = capture_finished_ &&
                finished_workers_ == inference_threads_.size() && input_frames_.empty();
            if (all_done || failure_) return false;
            if (std::chrono::steady_clock::now() >= caller_deadline) return false;
            const auto active_deadline = active_timestamp
                ? *active_timestamp + kMaxFrameAge : caller_deadline;
            result_ready_.wait_until(lock, std::min(caller_deadline, active_deadline));
        }
    }

    bool finished() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return capture_finished_ && finished_workers_ == inference_threads_.size() &&
                      input_frames_.empty() && completed_frames_.empty();
    }

    Stats stats() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

    void rethrow_if_failed() const
    {
        std::exception_ptr failure;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            failure = failure_;
        }
        if (failure) std::rethrow_exception(failure);
    }

private:
    static constexpr std::size_t INPUT_QUEUE_CAPACITY = 1;
    static constexpr std::size_t MAX_COMPLETED_FRAMES = 3;
    static constexpr std::size_t MAX_INFERENCE_WORKERS = 3;

    void record_failure(std::exception_ptr failure) noexcept
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!failure_) failure_ = std::move(failure);
        }
        stop_requested_.store(true);
        input_ready_.notify_all();
        result_ready_.notify_all();
    }

    void capture_loop() noexcept
    {
        try {
            auto last_frame_at = std::chrono::steady_clock::now();
            std::uint64_t sequence = 0;

            while (!stop_requested_.load()) {
                CapturedFrame frame;
                if (!camera_.read_for(frame.image, frame.timestamp, CAMERA_READ_TIMEOUT)) {
                    if (std::chrono::steady_clock::now() - last_frame_at > CAMERA_STALL_TIMEOUT) {
                        throw std::runtime_error("Front camera stalled; stopping the auto-aim test");
                    }
                    continue;
                }
                if (frame.image.empty()) throw std::runtime_error("Front camera returned an empty frame");

                last_frame_at = std::chrono::steady_clock::now();
                frame.sequence = ++sequence;
                frame.queued_at = std::chrono::steady_clock::now();
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (stop_requested_.load()) break;
                    ++stats_.captured_frames;
                    latest_captured_sequence_ = frame.sequence;
                    if (input_frames_.size() >= INPUT_QUEUE_CAPACITY) {
                        input_frames_.pop_front();
                        ++stats_.capture_queue_drops;
                    }
                    input_frames_.push_back(std::move(frame));
                }
                input_ready_.notify_one();
                result_ready_.notify_all();
            }
        } catch (...) {
            record_failure(std::current_exception());
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            capture_finished_ = true;
        }
        input_ready_.notify_all();
        result_ready_.notify_all();
    }

    void inference_loop(std::size_t worker_index) noexcept
    {
        try {
            while (true) {
                CapturedFrame frame;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    input_ready_.wait(lock, [this] {
                        return stop_requested_.load() || !input_frames_.empty() || capture_finished_;
                    });
                    if (input_frames_.empty() && (stop_requested_.load() || capture_finished_)) break;
                    frame = std::move(input_frames_.front());
                    input_frames_.pop_front();
                    in_flight_frames_.emplace(frame.sequence, frame.timestamp);
                    frame.inference_started_at = std::chrono::steady_clock::now();
                    frame.inference_queue_wait = frame.inference_started_at - frame.queued_at;
                }

                const auto armor_started_at = std::chrono::steady_clock::now();
                frame.armors = inference_yolos_[worker_index]->detect(frame.image);
                frame.armor_detection_duration = std::chrono::steady_clock::now() - armor_started_at;
                const auto lightbar_started_at = std::chrono::steady_clock::now();
                frame.lightbars = inference_yolos_[worker_index]->detect_lightbars(frame.image);
                frame.lightbar_detection_duration =
                    std::chrono::steady_clock::now() - lightbar_started_at;
                frame.inference_completed_at = std::chrono::steady_clock::now();

                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    in_flight_frames_.erase(frame.sequence);
                    if (frame.sequence < next_expected_sequence_) {
                        ++stats_.late_result_drops;
                    } else {
                        completed_frames_.emplace(frame.sequence, std::move(frame));
                        while (completed_frames_.size() > MAX_COMPLETED_FRAMES) {
                            completed_frames_.erase(completed_frames_.begin());
                            ++stats_.result_queue_drops;
                        }
                    }
                }
                result_ready_.notify_all();
            }
        } catch (...) {
            record_failure(std::current_exception());
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++finished_workers_;
        }
        result_ready_.notify_all();
    }

    io::Camera camera_;
    std::vector<std::unique_ptr<auto_aim::YOLO>> inference_yolos_;
    const std::chrono::milliseconds reorder_wait_;
    mutable std::mutex mutex_;
    std::condition_variable input_ready_;
    std::condition_variable result_ready_;
    std::deque<CapturedFrame> input_frames_;
    // 运行中的序号至多等于 Worker 数；与输入和完成队列一起判定缺口是否已被淘汰。
    std::map<std::uint64_t, std::chrono::steady_clock::time_point> in_flight_frames_;
    std::map<std::uint64_t, CapturedFrame> completed_frames_;
    std::uint64_t latest_captured_sequence_ = 0;
    std::optional<std::chrono::steady_clock::time_point> gap_wait_started_at_;
    std::optional<std::chrono::steady_clock::time_point> last_delivered_timestamp_;
    std::atomic<bool> stop_requested_{false};
    bool started_ = false;
    bool capture_finished_ = false;
    std::size_t finished_workers_ = 0;
    std::uint64_t next_expected_sequence_ = 1;
    FrameCaptureWorker::Stats stats_;
    std::exception_ptr failure_;
    std::thread capture_thread_;
    std::vector<std::thread> inference_threads_;
};


FrameCaptureWorker::FrameCaptureWorker(
    const std::string & config_path, std::size_t worker_count,
    auto_aim::YoloPerformanceMode performance_mode,
    std::chrono::milliseconds reorder_wait)
: impl_(std::make_unique<Impl>(config_path, worker_count, performance_mode, reorder_wait)) {}

FrameCaptureWorker::~FrameCaptureWorker() = default;

void FrameCaptureWorker::start() { impl_->start(); }
void FrameCaptureWorker::request_stop() noexcept { impl_->request_stop(); }
void FrameCaptureWorker::join() noexcept { impl_->join(); }
bool FrameCaptureWorker::wait_for_next(CapturedFrame & frame, std::chrono::milliseconds timeout)
{
    return impl_->wait_for_next(frame, timeout);
}
bool FrameCaptureWorker::finished() const { return impl_->finished(); }
FrameCaptureWorker::Stats FrameCaptureWorker::stats() const { return impl_->stats(); }
void FrameCaptureWorker::rethrow_if_failed() const { impl_->rethrow_if_failed(); }
}  // namespace sentry
