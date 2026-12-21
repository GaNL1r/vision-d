#ifndef TOOLS__FRAME_TELEMETRY_SINK_HPP
#define TOOLS__FRAME_TELEMETRY_SINK_HPP

#include <chrono>
#include <nlohmann/json.hpp>
#include <vector>

namespace tools
{
class JsonlRecorder;
class Plotter;

// 统一逐帧遥测的输出与耗时记录；只借用输出对象，不负责其停止和销毁。
class FrameTelemetrySink
{
public:
    FrameTelemetrySink(JsonlRecorder * jsonl, Plotter * plotter) noexcept;

    // record_jsonl 是构造该帧字段时取得的快照，保证字段和输出选择一致。
    void emit(
        nlohmann::json data,
        std::chrono::steady_clock::time_point build_started_at,
        bool record_jsonl);

    const std::vector<double> & build_duration_ms() const noexcept;
    const std::vector<double> & plotter_call_duration_ms() const noexcept;
    const std::vector<double> & jsonl_enqueue_duration_ms() const noexcept;

private:
    JsonlRecorder * jsonl_;
    Plotter * plotter_;
    std::vector<double> build_duration_ms_;
    std::vector<double> plotter_call_duration_ms_;
    std::vector<double> jsonl_enqueue_duration_ms_;
};
}  // namespace tools

#endif  // TOOLS__FRAME_TELEMETRY_SINK_HPP
