#ifndef SENTRY__FRAME_CAPTURE_WORKER_HPP
#define SENTRY__FRAME_CAPTURE_WORKER_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <list>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <string>

#include "tasks/auto_aim/armor.hpp"
#include "src/sentry_auto_aim/frame_policy.hpp"

namespace auto_aim
{
enum class YoloPerformanceMode;
}

namespace sentry
{
// 携带采集、推理及排队时间戳；主线程按序消费后再更新 Tracker。
struct CapturedFrame
{
    cv::Mat image;
    std::chrono::steady_clock::time_point timestamp;
    std::uint64_t sequence = 0;
    std::list<auto_aim::Armor> armors;
    std::list<auto_aim::Lightbar> lightbars;
    std::chrono::steady_clock::duration armor_detection_duration{};
    std::chrono::steady_clock::duration lightbar_detection_duration{};
    std::chrono::steady_clock::time_point queued_at{};
    std::chrono::steady_clock::time_point inference_started_at{};
    std::chrono::steady_clock::time_point inference_completed_at{};
    std::chrono::steady_clock::duration inference_queue_wait{};
    std::chrono::steady_clock::duration result_queue_wait{};
};

// 持有相机及独立 YOLO Worker：采集保留最新帧，推理结果有界排序交给主线程。
// 析构时先请求停止再等待全部线程；后台异常由 rethrow_if_failed 交给调用者。
class FrameCaptureWorker
{
public:
    struct Stats
    {
        std::uint64_t captured_frames = 0;
        std::uint64_t capture_queue_drops = 0;
        std::uint64_t result_queue_drops = 0;
        std::uint64_t known_drop_skips = 0;
        std::uint64_t reorder_skips = 0;
        std::uint64_t late_result_drops = 0;
        std::uint64_t timestamp_order_drops = 0;
    };

    FrameCaptureWorker(
        const std::string & config_path, std::size_t worker_count,
        auto_aim::YoloPerformanceMode performance_mode,
        std::chrono::milliseconds reorder_wait);
    ~FrameCaptureWorker();

    FrameCaptureWorker(const FrameCaptureWorker &) = delete;
    FrameCaptureWorker & operator=(const FrameCaptureWorker &) = delete;

    void start();
    void request_stop() noexcept;
    void join() noexcept;
    // 超时、运行结束或后台失败时返回 false；失败原因需调用 rethrow_if_failed 获取。
    bool wait_for_next(CapturedFrame & frame, std::chrono::milliseconds timeout);
    bool finished() const;
    Stats stats() const;
    void rethrow_if_failed() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace sentry

#endif  // SENTRY__FRAME_CAPTURE_WORKER_HPP
