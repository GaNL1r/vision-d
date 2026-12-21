#include "src/sentry_auto_aim/run_summary.hpp"

#include <fmt/core.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>

#include "tools/logger.hpp"

namespace sentry
{
namespace
{
std::optional<double> percentile_ms(const std::vector<double> & samples, double percentile)
{
    if (samples.empty()) return std::nullopt;
    auto sorted = samples;
    std::sort(sorted.begin(), sorted.end());
    const auto index = static_cast<std::size_t>(
        std::ceil(percentile * static_cast<double>(sorted.size())) - 1.0);
    return sorted[std::min(index, sorted.size() - 1)];
}

std::int64_t steady_ns(std::chrono::steady_clock::time_point time)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        time.time_since_epoch()).count();
}
}  // namespace

void emit_run_summary(
    const Options & options,
    const RunMetrics & metrics,
    const FrameCaptureWorker::Stats & pipeline_stats,
    const tools::FrameTelemetrySink & telemetry,
    const tools::JsonlRecorder::Stats & jsonl_stats,
    std::chrono::steady_clock::time_point pipeline_run_started_at,
    std::chrono::steady_clock::time_point pipeline_run_finished_at,
    tools::JsonlRecorder * jsonl)
{
    const auto optional_number = [](const std::optional<double> & value) {
        return value ? nlohmann::json(*value) : nlohmann::json(nullptr);
    };
    const double run_duration_s = std::chrono::duration<double>(
        pipeline_run_finished_at - pipeline_run_started_at).count();
    const std::optional<double> effective_tracker_fps =
        run_duration_s > 0.0
        ? std::optional<double>(static_cast<double>(metrics.tracker_update_count) / run_duration_s)
        : std::nullopt;
    const auto capture_to_command_p50 = percentile_ms(metrics.capture_to_command_ready_ms, 0.50);
    const auto capture_to_command_p95 = percentile_ms(metrics.capture_to_command_ready_ms, 0.95);
    const auto capture_to_tx_p50 = percentile_ms(metrics.capture_to_tx_return_ms, 0.50);
    const auto capture_to_tx_p95 = percentile_ms(metrics.capture_to_tx_return_ms, 0.95);
    const auto feedback_bracket_p50 = percentile_ms(metrics.feedback_bracket_ms_samples, 0.50);
    const auto feedback_bracket_p95 = percentile_ms(metrics.feedback_bracket_ms_samples, 0.95);
    const auto telemetry_build_p50 = percentile_ms(telemetry.build_duration_ms(), 0.50);
    const auto telemetry_build_p95 = percentile_ms(telemetry.build_duration_ms(), 0.95);
    const auto plotter_call_p50 = percentile_ms(telemetry.plotter_call_duration_ms(), 0.50);
    const auto plotter_call_p95 = percentile_ms(telemetry.plotter_call_duration_ms(), 0.95);
    const auto jsonl_enqueue_p50 = percentile_ms(telemetry.jsonl_enqueue_duration_ms(), 0.50);
    const auto jsonl_enqueue_p95 = percentile_ms(telemetry.jsonl_enqueue_duration_ms(), 0.95);
    const auto jsonl_dump_p50 = percentile_ms(jsonl_stats.dump_duration_ms, 0.50);
    const auto jsonl_dump_p95 = percentile_ms(jsonl_stats.dump_duration_ms, 0.95);
    const auto jsonl_stream_write_p50 = percentile_ms(
        jsonl_stats.stream_write_duration_ms, 0.50);
    const auto jsonl_stream_write_p95 = percentile_ms(
        jsonl_stats.stream_write_duration_ms, 0.95);
    const auto jsonl_flush_p50 = percentile_ms(jsonl_stats.flush_duration_ms, 0.50);
    const auto jsonl_flush_p95 = percentile_ms(jsonl_stats.flush_duration_ms, 0.95);
    nlohmann::json summary{
        {"event", "run_summary"},
        {"steady_ns", steady_ns(pipeline_run_finished_at)},
        {"infer_mode", options.infer_mode_name},
        {"infer_workers", options.infer_worker_count},
        {"capture_queue_capacity", 1},
        {"completed_result_queue_capacity", 3},
        {"reorder_wait_ms", options.reorder_wait.count()},
        {"image_timestamp_source", "host_steady_clock_in_camera_capture_adapter"},
        {"hardware_exposure_timestamp_available", false},
        {"image_timestamp_accuracy_status", "absolute_accuracy_unavailable_without_hardware_timestamp"},
        {"run_duration_s", run_duration_s},
        {"captured_frames_enqueued", pipeline_stats.captured_frames},
        {"tracker_update_count", metrics.tracker_update_count},
        {"effective_tracker_update_fps", optional_number(effective_tracker_fps)},
        {"capture_queue_drops", pipeline_stats.capture_queue_drops},
        {"result_queue_drops", pipeline_stats.result_queue_drops},
        {"known_drop_skips", pipeline_stats.known_drop_skips},
        {"reorder_skips", pipeline_stats.reorder_skips},
        {"late_result_drops", pipeline_stats.late_result_drops},
        {"timestamp_order_drops", pipeline_stats.timestamp_order_drops},
        {"capture_to_command_ready_p50_ms", optional_number(capture_to_command_p50)},
        {"capture_to_command_ready_p95_ms", optional_number(capture_to_command_p95)},
        {"capture_to_tx_return_p50_ms", optional_number(capture_to_tx_p50)},
        {"capture_to_tx_return_p95_ms", optional_number(capture_to_tx_p95)},
        {"feedback_bracket_p50_ms", optional_number(feedback_bracket_p50)},
        {"feedback_bracket_p95_ms", optional_number(feedback_bracket_p95)},
        {"latency_telemetry_build_p50_ms", optional_number(telemetry_build_p50)},
        {"latency_telemetry_build_p95_ms", optional_number(telemetry_build_p95)},
        {"latency_plotter_call_p50_ms", optional_number(plotter_call_p50)},
        {"latency_plotter_call_p95_ms", optional_number(plotter_call_p95)},
        {"latency_jsonl_enqueue_p50_ms", optional_number(jsonl_enqueue_p50)},
        {"latency_jsonl_enqueue_p95_ms", optional_number(jsonl_enqueue_p95)},
        {"latency_jsonl_dump_p50_ms", optional_number(jsonl_dump_p50)},
        {"latency_jsonl_dump_p95_ms", optional_number(jsonl_dump_p95)},
        {"latency_jsonl_stream_write_p50_ms", optional_number(jsonl_stream_write_p50)},
        {"latency_jsonl_stream_write_p95_ms", optional_number(jsonl_stream_write_p95)},
        {"latency_jsonl_flush_p50_ms", optional_number(jsonl_flush_p50)},
        {"latency_jsonl_flush_p95_ms", optional_number(jsonl_flush_p95)},
        {"jsonl_queue_capacity", 32},
        {"jsonl_accepted_samples_before_summary", jsonl_stats.accepted_samples},
        {"jsonl_written_samples_before_summary", jsonl_stats.written_samples},
        {"jsonl_dropped_samples_before_summary", jsonl_stats.dropped_samples},
        {"jsonl_queue_peak", jsonl_stats.queue_peak},
        {"jsonl_writer_error", jsonl_stats.error.empty()
            ? nlohmann::json(nullptr) : nlohmann::json(jsonl_stats.error)}};
    if (jsonl && jsonl->enabled()) jsonl->write(std::move(summary));
    const auto latency_p50_text = capture_to_command_p50
        ? fmt::format("{:.2f}", *capture_to_command_p50) : "n/a";
    const auto latency_p95_text = capture_to_command_p95
        ? fmt::format("{:.2f}", *capture_to_command_p95) : "n/a";
    tools::logger()->info(
        "[PipelineSummary] updates={} update_hz={} cmd_ready_p50/p95={}/{}ms "
        "capture_drops={} result_drops={} known_drop_skips={} reorder_skips={}",
        metrics.tracker_update_count,
        effective_tracker_fps ? fmt::format("{:.1f}", *effective_tracker_fps) : "n/a",
        latency_p50_text, latency_p95_text,
        pipeline_stats.capture_queue_drops, pipeline_stats.result_queue_drops,
        pipeline_stats.known_drop_skips, pipeline_stats.reorder_skips);
}
}  // namespace sentry
