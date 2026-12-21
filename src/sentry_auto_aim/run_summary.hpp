#ifndef SENTRY_AUTO_AIM__RUN_SUMMARY_HPP
#define SENTRY_AUTO_AIM__RUN_SUMMARY_HPP

#include <chrono>
#include <cstdint>
#include <vector>

#include "src/sentry_auto_aim/frame_capture_worker.hpp"
#include "src/sentry_auto_aim/options.hpp"
#include "tools/frame_telemetry_sink.hpp"
#include "tools/jsonl_recorder.hpp"

namespace sentry
{
// 控制循环只追加原始样本；汇总模块在停止采集和排空日志后读取。
struct RunMetrics
{
    std::uint64_t tracker_update_count = 0;
    std::vector<double> capture_to_command_ready_ms;
    std::vector<double> capture_to_tx_return_ms;
    std::vector<double> feedback_bracket_ms_samples;
};

// 写入运行汇总并输出同一份统计的控制台摘要；不负责设备和记录器生命周期。
void emit_run_summary(
    const Options & options,
    const RunMetrics & metrics,
    const FrameCaptureWorker::Stats & pipeline_stats,
    const tools::FrameTelemetrySink & telemetry,
    const tools::JsonlRecorder::Stats & jsonl_stats,
    std::chrono::steady_clock::time_point pipeline_run_started_at,
    std::chrono::steady_clock::time_point pipeline_run_finished_at,
    tools::JsonlRecorder * jsonl);
}  // namespace sentry

#endif  // SENTRY_AUTO_AIM__RUN_SUMMARY_HPP
