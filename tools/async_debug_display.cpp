#include "tools/async_debug_display.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <map>
#include <mutex>
#include <opencv2/highgui.hpp>
#include <set>
#include <thread>
#include <utility>
#include <vector>

namespace tools
{
namespace
{
AsyncDebugDisplay::Backend default_highgui_backend()
{
    return AsyncDebugDisplay::Backend{
        [](const std::string & window_name, const cv::Mat & image) {
            cv::imshow(window_name, image);
        },
        [](int delay_ms) { return cv::waitKey(delay_ms); },
        [](const std::string & window_name) { cv::destroyWindow(window_name); }};
}
}  // namespace

class AsyncDebugDisplay::Impl
{
public:
    Impl(std::chrono::milliseconds min_interval, std::optional<Backend> backend)
    : min_interval_(min_interval.count() < 0 ? std::chrono::milliseconds(0) : min_interval),
      backend_(backend ? std::move(*backend) : default_highgui_backend())
    {
        worker_ = std::thread(&Impl::display_loop, this);
    }

    ~Impl() { stop(); }

    Impl(const Impl &) = delete;
    Impl & operator=(const Impl &) = delete;

    bool ready_for_frame(const std::string & window_name) const
    {
        if (stopping_.load(std::memory_order_relaxed)) return false;
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_.load(std::memory_order_relaxed)) return false;
        const auto it = slots_.find(window_name);
        if (it == slots_.end() || !it->second.has_submitted) return true;
        return (now - it->second.last_submit_at) >= min_interval_;
    }

    bool submit(const std::string & window_name, RenderJob render_job)
    {
        if (!render_job || window_name.empty()) return false;
        if (stopping_.load(std::memory_order_relaxed)) return false;
        const auto now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_.load(std::memory_order_relaxed)) return false;
            auto & slot = slots_[window_name];
            if (slot.has_submitted && (now - slot.last_submit_at) < min_interval_) {
                ++stats_.throttled_frames;
                return false;
            }
            if (slot.pending_job) {
                ++stats_.overwritten_frames;
            } else {
                ++pending_count_;
            }
            slot.pending_job = std::move(render_job);
            slot.last_submit_at = now;
            slot.has_submitted = true;
            ++stats_.submitted_frames;
        }
        ready_.notify_one();
        return true;
    }

    bool quit_requested() const noexcept
    {
        return quit_requested_.load(std::memory_order_relaxed);
    }

    std::optional<int> poll_key()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (key_queue_.empty()) return std::nullopt;
        const int key = key_queue_.front();
        key_queue_.pop_front();
        return key;
    }

    void stop() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_.store(true, std::memory_order_relaxed);
        }
        ready_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    AsyncDisplayStats stats() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    struct WindowSlot
    {
        RenderJob pending_job;
        std::chrono::steady_clock::time_point last_submit_at{};
        bool has_submitted = false;
    };

    void record_error(const std::string & message) noexcept
    {
        try {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stats_.error.empty()) stats_.error = message;
        } catch (...) {
        }
    }

    void display_loop() noexcept
    {
        while (true) {
            std::vector<std::pair<std::string, RenderJob>> jobs;
            bool should_exit = false;
            bool has_opened_windows = false;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                const auto wait_slice = opened_windows_.empty()
                    ? std::chrono::milliseconds(50)
                    : std::chrono::milliseconds(20);
                ready_.wait_for(lock, wait_slice, [this] {
                    return stopping_.load(std::memory_order_relaxed) || pending_count_ > 0;
                });
                if (stopping_.load(std::memory_order_relaxed)) {
                    should_exit = true;
                } else if (pending_count_ > 0) {
                    jobs.reserve(pending_count_);
                    for (auto & [name, slot] : slots_) {
                        if (slot.pending_job) {
                            jobs.emplace_back(name, std::move(slot.pending_job));
                            slot.pending_job = nullptr;
                        }
                    }
                    pending_count_ = 0;
                }
                has_opened_windows = !opened_windows_.empty();
            }
            if (should_exit) break;

            bool showed_any = false;
            for (auto & [name, job] : jobs) {
                if (stopping_.load(std::memory_order_relaxed)) break;
                cv::Mat frame;
                try {
                    frame = job();
                } catch (const std::exception & err) {
                    record_error(err.what());
                    continue;
                } catch (...) {
                    record_error("unknown display render error");
                    continue;
                }
                if (frame.empty()) continue;
                try {
                    if (backend_.show) backend_.show(name, frame);
                    showed_any = true;
                    std::lock_guard<std::mutex> lock(mutex_);
                    opened_windows_.insert(name);
                    ++stats_.displayed_frames;
                } catch (const std::exception & err) {
                    record_error(err.what());
                } catch (...) {
                    record_error("unknown display show error");
                }
            }

            if ((showed_any || has_opened_windows) && !stopping_.load(std::memory_order_relaxed)) {
                try {
                    const int raw_key = backend_.wait_key ? backend_.wait_key(1) : -1;
                    if (raw_key >= 0) {
                        const int key = raw_key & 0xFF;
                        if (key == 'q' || key == 'Q' || key == 27) {
                            quit_requested_.store(true, std::memory_order_relaxed);
                        }
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (key_queue_.size() < 16) key_queue_.push_back(key);
                    }
                } catch (const std::exception & err) {
                    record_error(err.what());
                } catch (...) {
                    record_error("unknown display wait_key error");
                }
            }
        }

        // 所有销毁操作留在显示线程执行，并泵一次事件队列确保窗口及时关闭。
        std::set<std::string> windows_to_close;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            windows_to_close = std::move(opened_windows_);
            opened_windows_.clear();
            for (auto & [_, slot] : slots_) slot.pending_job = nullptr;
            pending_count_ = 0;
        }
        if (!windows_to_close.empty()) {
            for (const auto & name : windows_to_close) {
                try {
                    if (backend_.destroy_window) backend_.destroy_window(name);
                } catch (...) {
                }
            }
            try {
                if (backend_.wait_key) backend_.wait_key(1);
            } catch (...) {
            }
        }
    }

    const std::chrono::milliseconds min_interval_;
    Backend backend_;
    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::map<std::string, WindowSlot> slots_;
    std::set<std::string> opened_windows_;
    std::deque<int> key_queue_;
    std::size_t pending_count_ = 0;
    AsyncDisplayStats stats_;
    std::atomic<bool> stopping_{false};
    std::atomic<bool> quit_requested_{false};
    std::thread worker_;
};

AsyncDebugDisplay::AsyncDebugDisplay(
    std::chrono::milliseconds min_interval, std::optional<Backend> backend)
: impl_(std::make_unique<Impl>(min_interval, std::move(backend))) {}

AsyncDebugDisplay::~AsyncDebugDisplay() = default;

bool AsyncDebugDisplay::ready_for_frame(const std::string & window_name) const
{
    return impl_->ready_for_frame(window_name);
}

bool AsyncDebugDisplay::submit(const std::string & window_name, RenderJob render_job)
{
    return impl_->submit(window_name, std::move(render_job));
}

bool AsyncDebugDisplay::submit_image(const std::string & window_name, cv::Mat image)
{
    if (image.empty()) return false;
    return impl_->submit(
        window_name, [img = std::move(image)]() mutable { return std::move(img); });
}

bool AsyncDebugDisplay::quit_requested() const noexcept
{
    return impl_->quit_requested();
}

std::optional<int> AsyncDebugDisplay::poll_key()
{
    return impl_->poll_key();
}

void AsyncDebugDisplay::stop() noexcept
{
    impl_->stop();
}

AsyncDisplayStats AsyncDebugDisplay::stats() const
{
    return impl_->stats();
}
}  // namespace tools
