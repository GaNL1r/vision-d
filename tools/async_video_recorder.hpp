#ifndef TOOLS__ASYNC_VIDEO_RECORDER_HPP
#define TOOLS__ASYNC_VIDEO_RECORDER_HPP

#include <cstdint>
#include <memory>
#include <optional>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <string>

namespace tools
{
// 提交结果用于对齐 JSONL 与 AVI；队列满或写入失败时不阻塞控制线程。
struct VideoRecordSubmission
{
    std::optional<std::uint64_t> frame_index;
    std::string status = "disabled";
};

// 录像完成后读取的累计状态；写入失败原因由工作线程保存。
struct VideoRecordStats
{
    std::uint64_t queued_frames = 0;
    std::uint64_t written_frames = 0;
    std::uint64_t queue_drops = 0;
    std::string error;
};

// 独占 AVI 写入线程和 VideoWriter；析构时停止接收并写完已入队的帧。
class AsyncVideoRecorder
{
public:
    AsyncVideoRecorder(const std::string & path, cv::Size frame_size);
    ~AsyncVideoRecorder();

    AsyncVideoRecorder(const AsyncVideoRecorder &) = delete;
    AsyncVideoRecorder & operator=(const AsyncVideoRecorder &) = delete;

    // 图像缓冲采用 cv::Mat 引用计数共享；调用方提交后不得原地改写像素。
    VideoRecordSubmission submit(const cv::Mat & image);
    // 可重复调用；等待后台线程结束后释放文件句柄。
    void finish() noexcept;
    VideoRecordStats stats() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace tools

#endif  // TOOLS__ASYNC_VIDEO_RECORDER_HPP
