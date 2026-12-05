#include "tools/async_video_recorder.hpp"

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <filesystem>
#include <mutex>
#include <opencv2/videoio.hpp>
#include <stdexcept>
#include <thread>
#include <utility>

namespace tools
{
// 异步保存原始帧，避免 AVI 编码和磁盘写入占住 Tracker/Aimer 主循环。
// 队列满时只丢录像副本，并在 JSONL 标记该帧没有对应视频图像，不阻塞实时控制。
class AsyncVideoRecorder::Impl
{
public:
    Impl(const std::string & path, cv::Size frame_size)
    {
        if (path.empty()) throw std::invalid_argument("AVI output path must not be empty");
        const auto parent = std::filesystem::path(path).parent_path();
        if (!parent.empty()) std::filesystem::create_directories(parent);
        constexpr double VIDEO_FPS = 30.0;  // 播放帧率仅供普通播放器使用，回放时以 JSONL 时间戳为准。
        if (!writer_.open(
                    path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), VIDEO_FPS, frame_size, true)) {
            throw std::runtime_error("Failed to open AVI recorder: " + path);
        }
        worker_ = std::thread(&Impl::write_loop, this);
    }

    ~Impl() { finish(); }

    Impl(const Impl &) = delete;
    Impl & operator=(const Impl &) = delete;

    VideoRecordSubmission submit(const cv::Mat & image)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!failure_.empty()) return {{}, "writer_failed"};
        if (stopping_) return {{}, "recorder_stopped"};
        if (queue_.size() >= MAX_QUEUE_SIZE) {
            ++queue_drops_;
            return {{}, "queue_full"};
        }

        const auto frame_index = queued_frames_++;
        // Mat 的引用计数保证缓冲区在线程消费前仍存活；调用方不得原地修改该帧。
        queue_.push_back({image, frame_index});
        ready_.notify_one();
        return {frame_index, "queued"};
    }

    void finish() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        ready_.notify_all();
        if (worker_.joinable()) worker_.join();
        writer_.release();
    }

    VideoRecordStats stats() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return {queued_frames_, written_frames_, queue_drops_, failure_};
    }

private:
    struct QueuedFrame
    {
        cv::Mat image;
        std::uint64_t frame_index;
    };

    static constexpr std::size_t MAX_QUEUE_SIZE = 8;

    void write_loop() noexcept
    {
        try {
            while (true) {
                QueuedFrame frame;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
                    if (queue_.empty() && stopping_) break;
                    frame = std::move(queue_.front());
                    queue_.pop_front();
                }

                writer_.write(frame.image);
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++written_frames_;
                }
            }
        } catch (const std::exception & error) {
            std::lock_guard<std::mutex> lock(mutex_);
            failure_ = error.what();
            queue_.clear();
        } catch (...) {
            std::lock_guard<std::mutex> lock(mutex_);
            failure_ = "unknown AVI writer error";
            queue_.clear();
        }
    }

    mutable std::mutex mutex_;
    std::condition_variable ready_;
    std::deque<QueuedFrame> queue_;
    cv::VideoWriter writer_;
    std::thread worker_;
    bool stopping_ = false;
    std::uint64_t queued_frames_ = 0;
    std::uint64_t written_frames_ = 0;
    std::uint64_t queue_drops_ = 0;
    std::string failure_;
};


AsyncVideoRecorder::AsyncVideoRecorder(const std::string & path, cv::Size frame_size)
: impl_(std::make_unique<Impl>(path, frame_size)) {}

AsyncVideoRecorder::~AsyncVideoRecorder() = default;

VideoRecordSubmission AsyncVideoRecorder::submit(const cv::Mat & image)
{
    return impl_->submit(image);
}

void AsyncVideoRecorder::finish() noexcept { impl_->finish(); }
VideoRecordStats AsyncVideoRecorder::stats() const { return impl_->stats(); }
}  // namespace tools
