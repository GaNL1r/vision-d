#ifndef SENTRY_AUTO_AIM__FRAME_TELEMETRY_HPP
#define SENTRY_AUTO_AIM__FRAME_TELEMETRY_HPP

#include <Eigen/Core>
#include <chrono>
#include <cstdint>
#include <list>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "io/command.hpp"
#include "io/gimbal/feedback_buffer.hpp"
#include "io/gimbal/gimbal_types.hpp"
#include "src/sentry_auto_aim/frame_capture_worker.hpp"
#include "src/sentry_auto_aim/options.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/async_video_recorder.hpp"
#include "tools/tx_command_rate_window.hpp"
#include "tools/gimbal_sweep_trajectory.hpp"

namespace sentry
{
// 原始观测必须在 Tracker 修改装甲板前采样；禁用 JSONL 时保持空值。
struct RawObservationSnapshot
{
    nlohmann::json armors;
    nlohmann::json lightbars;
    nlohmann::json pnp_candidates;
};

RawObservationSnapshot capture_raw_observations(
    const std::list<auto_aim::Armor> & armors,
    const std::list<auto_aim::Lightbar> & lightbars,
    const auto_aim::Solver & solver);

// 逐帧诊断借用本帧对象，不延长设备或算法状态的生命周期。
// 字段构造发生在发送命令之后，任何诊断都不得反向影响控制决策。
struct FrameTelemetryInput
{
    const Options & options;
    const CapturedFrame & frame;
    const FrameCaptureWorker::Stats & pipeline_stats;
    const tools::VideoRecordSubmission & video_submission;
    bool video_recording_enabled;
    const std::list<auto_aim::Armor> & armors;
    const std::list<auto_aim::Target> & targets;
    const std::list<auto_aim::Target> & no_independent_lightbar_targets;
    bool no_independent_lightbar_tracker_enabled;
    double no_independent_lightbar_tracker_duration_ms;
    std::size_t detected_armor_count;
    std::size_t detected_lightbar_count;
    const io::MatchedGimbalPose & feedback;
    const io::GimbalState & gimbal_state;
    const Eigen::Vector3d & gimbal_pos;
    const io::Command & command;
    const std::string & command_source;
    const io::Command & aimer_command;
    const auto_aim::Plan & plan;
    const auto_aim::SwitchPreview & switch_preview;
    const auto_aim::Solver & solver;
    const auto_aim::Tracker & tracker;
    const std::string & tracker_state;
    const auto_aim::Aimer & aimer;
    const tools::TxCommandRateWindow::Rates & tx_rates;
    const std::vector<io::GimbalWireEvent> & wire_events;
    RawObservationSnapshot & raw_observations;
    std::optional<Eigen::Vector2d> aim_prediction_velocity;
    std::optional<double> loop_start_interval_ms;
    std::chrono::steady_clock::time_point gimbal_pose_query_at;
    std::chrono::steady_clock::time_point process_started_at;
    std::chrono::steady_clock::time_point command_ready_at;
    std::chrono::steady_clock::time_point tx_started_at;
    std::chrono::steady_clock::time_point tx_returned_at;
    std::chrono::steady_clock::duration frame_age;
    std::chrono::steady_clock::duration feedback_wait_duration;
    std::chrono::steady_clock::duration pose_duration;
    std::chrono::steady_clock::duration tracker_duration;
    std::chrono::steady_clock::duration aimer_duration;
    std::chrono::steady_clock::duration planner_duration;
    std::chrono::steady_clock::duration shooter_duration;
    std::int64_t planner_start_steady_ns;
    std::int64_t planner_tx_prepare_steady_ns;
    double tx_yaw_vel;
    double tx_yaw_acc;
    double tx_pitch_vel;
    double tx_pitch_acc;
    double tx_yaw_vel_unscaled;
    double tx_yaw_acc_unscaled;
    double tx_pitch_vel_unscaled;
    double tx_pitch_acc_unscaled;
    double sweep_elapsed_s;
    const std::string & sweep_phase;
    const io::GimbalState & sweep_center;
    double target_distance;
    double aim_bullet_speed;
    bool rx_bullet_speed_valid;
    bool valid_bullet_speed;
    bool frame_fresh_at_tx;
    bool shooter_fire;
    bool distance_ok;
    bool aimer_called;
    bool planner_attempted;
    bool tx_sent;
    bool record_jsonl;
    std::uint64_t wire_events_dropped;
};

// 启停事件由遥测模块统一序列化；调用方仍负责记录器生命周期。
nlohmann::json build_run_config_telemetry(
    const Options & options,
    std::chrono::steady_clock::time_point now,
    const std::string & program = "sentry_auto_aim_test");

nlohmann::json build_shutdown_telemetry(
    bool gimbal_sweep,
    const std::string & sweep_stop_reason,
    bool video_recording_enabled,
    const tools::VideoRecordStats & video_stats,
    std::uint64_t wire_events_dropped,
    const std::vector<io::GimbalWireEvent> & wire_events,
    std::chrono::steady_clock::time_point now);

// 保留既有 JSONL 键、单位和 null 语义；调用者只决定是否写出。
nlohmann::json build_frame_telemetry(FrameTelemetryInput & input);

struct SkipTelemetryInput
{
    const CapturedFrame & frame;
    const FrameCaptureWorker::Stats & pipeline_stats;
    const tools::VideoRecordSubmission & video_submission;
    const std::vector<io::GimbalWireEvent> & wire_events;
    std::chrono::steady_clock::time_point gimbal_pose_query_at;
    std::chrono::steady_clock::duration feedback_wait_duration;
    tools::TxCommandRateWindow::Rates tx_rates;
    bool valid_age_at_start;
    bool hold_sent;
    bool video_recording_enabled;
    bool record_jsonl;
    std::uint64_t wire_events_dropped;
};

nlohmann::json build_skip_telemetry(const SkipTelemetryInput & input);

nlohmann::json wire_event_json(const io::GimbalWireEvent & event);
}  // namespace sentry

#endif  // SENTRY_AUTO_AIM__FRAME_TELEMETRY_HPP
