#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <list>
#include <stdexcept>
#include <opencv2/core.hpp>
#include <string>
#include <utility>
#include <vector>

#include "tools/gimbal_sweep_trajectory.hpp"
#include "src/sentry_auto_aim/aim_pipeline.hpp"
#include "tasks/auto_aim/control/command_policy.hpp"
#include "tasks/auto_aim/debug/debug_view.hpp"
#include "src/sentry_auto_aim/frame_telemetry.hpp"

namespace
{
void require(bool condition, const char * message)
{
    if (!condition) throw std::runtime_error(message);
}

void test_sweep_trajectory()
{
    const tools::GimbalSweepConfig config{2.0, 1.0, 8.0, 32.0, 34.0};
    const auto started = std::chrono::steady_clock::time_point{};
    const auto at_start = tools::sample_gimbal_sweep(
        config, 0.3, -0.2, started, started, true);
    require(at_start.abort_reason.empty() && at_start.phase == "slow_sine",
            "sweep must start in the sine phase");
    require(std::abs(at_start.yaw_rad - 0.3) < 1e-12,
            "sweep yaw must start at the RX center");
    require(std::abs(at_start.pitch_rad + 0.2 - CV_PI / 180.0) < 1e-12,
            "sweep pitch must keep its quarter-period phase");
    const auto at_step = tools::sample_gimbal_sweep(
        config, 0.3, -0.2, started, started + std::chrono::seconds(32), true);
    require(at_step.phase == "yaw_step_hold" &&
            std::abs(at_step.yaw_rad - 0.3 - 5.0 * CV_PI / 180.0) < 1e-12,
            "sweep step must start from the sine endpoint");
    require(at_step.yaw_velocity_rad_s == 0.0 && at_step.yaw_acceleration_rad_s2 == 0.0,
            "step hold must send zero feedforward");
    const auto stopped = tools::sample_gimbal_sweep(
        config, 0.3, -0.2, started, started + std::chrono::seconds(34), true);
    require(stopped.abort_reason == "duration_complete", "sweep duration must stop output");
    const auto mode_lost = tools::sample_gimbal_sweep(
        config, 0.3, -0.2, started, started + std::chrono::seconds(1), false);
    require(mode_lost.abort_reason == "gimbal_mode_changed", "mode change must stop output");
}

void test_skip_telemetry()
{
    sentry::CapturedFrame frame;
    frame.sequence = 17;
    frame.timestamp = std::chrono::steady_clock::time_point(std::chrono::milliseconds(100));
    sentry::FrameCaptureWorker::Stats stats;
    stats.capture_queue_drops = 2;
    tools::VideoRecordSubmission video;
    video.status = "disabled";
    std::vector<io::GimbalWireEvent> events;
    sentry::SkipTelemetryInput input{
        frame, stats, video, events, frame.timestamp,
        std::chrono::milliseconds(2), {1.0, 0.0},
        false, true, false, false, 0};
    const auto plot = sentry::build_skip_telemetry(input);
    require(plot.at("frame") == 17 && plot.at("skip_reason_code") == 2,
            "skip frame and stale reason must be retained");
    require(plot.at("pipeline_capture_queue_drops") == 2,
            "skip telemetry must retain queue counters");
    require(plot.at("tx_command_fire_flag") == 0 &&
            !plot.contains("wire_trace_events"),
            "plotter mode must retain zero fire and omit detailed wire trace");
    input.record_jsonl = true;
    const auto jsonl = sentry::build_skip_telemetry(input);
    require(jsonl.at("wire_trace_events").is_array(),
            "JSONL mode must include the wire trace array");
}

void test_command_policy()
{
    const auto_aim::CommandFeedforward raw{0.4, -3.0, -0.2, 1.0};
    const auto scaled = auto_aim::scale_feedforward(raw, {1.0, 0.2, 0.5, 1.0});
    require(std::abs(scaled.yaw_acceleration + 0.6) < 1e-12 &&
            std::abs(scaled.pitch_velocity + 0.1) < 1e-12 &&
            auto_aim::feedforward_finite(scaled),
            "axis-specific feedforward scales must affect only selected TX values");
    auto_aim::FireGateInput gate{false, true, true, true, true, true, true, true, true};
    require(auto_aim::request_fire(gate), "all existing fire conditions must permit request");
    gate.planner_fire = false;
    require(!auto_aim::request_fire(gate), "Planner fire gate must still block request");
    gate.planner_fire = true;
    gate.gimbal_sweep = true;
    require(!auto_aim::request_fire(gate), "sweep must always block fire");
}

void test_shutdown_telemetry()
{
    tools::VideoRecordStats video;
    video.queued_frames = 4;
    video.written_frames = 3;
    std::vector<io::GimbalWireEvent> events;
    const auto data = sentry::build_shutdown_telemetry(
        true, "duration_complete", true, video, 2, events,
        std::chrono::steady_clock::time_point{});
    require(data.at("gimbal_sweep_stop_reason") == "duration_complete" &&
            data.at("video_frames_written") == 3 &&
            data.at("wire_events_dropped") == 2,
            "shutdown event must retain sweep, video, and wire statistics");
}

void test_empty_target_core(const std::string & config_path)
{
    sentry::AimPipeline core(
        config_path, 20.0, false, false, false);
    const auto frame_timestamp = std::chrono::steady_clock::now();
    io::MatchedGimbalPose feedback;
    feedback.q = Eigen::Quaterniond::Identity();
    bool observed_before_tracking = false;
    const auto tracking = core.track(
        {}, {}, frame_timestamp, feedback,
        [&observed_before_tracking](const auto & armors, const auto & lightbars,
                                    const auto &) {
            require(armors.empty() && lightbars.empty(),
                    "raw observer must see observations before Tracker mutation");
            observed_before_tracking = true;
        });
    require(observed_before_tracking, "raw observer must run synchronously");
    require(tracking.targets.empty() && tracking.tracker_state == core.tracker().state(),
            "empty observation must pass through Tracker without fabricating a target");
    io::GimbalState state;
    state.yaw = 0.2F;
    state.pitch = -0.1F;
    state.bullet_speed = 16.0F;
    const auto aiming = core.plan(tracking, frame_timestamp, state, {false, 0.0});
    require(!aiming.command.control && !aiming.command.shoot &&
            std::abs(aiming.command.yaw - state.yaw) < 1e-12 &&
            std::abs(aiming.command.pitch - state.pitch) < 1e-12,
            "no target must keep the latest RX command and disable fire");
    require(!aiming.planner_attempted && !aiming.selected_armor_id,
            "no target must not enter Planner");
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    const auto debug_image = auto_aim::render_debug_view(
        image, 1, tracking.armors, tracking.targets, core.solver(), core.aimer(),
        false, tracking.tracker_state, aiming.command);
    require(debug_image.cols == 320 && debug_image.rows == 240,
            "debug view must keep the original half-size display contract");
    core.reset_tx_yaw();
}

void test_tracking_matches_reference(const std::string & config_path)
{
    sentry::AimPipeline core(config_path, 20.0, false, false, false);
    auto_aim::Solver reference_solver(config_path);
    auto_aim::Tracker reference_tracker(config_path, reference_solver);
    io::MatchedGimbalPose feedback;
    feedback.q = Eigen::Quaterniond(
        0.4976096812197345, 0.012762641984074065,
        0.009238304336140073, -0.8672579626956294);
    const auto base_time = std::chrono::steady_clock::now();
    bool saw_target = false;
    for (int frame_index = 0; frame_index < 20; ++frame_index) {
        const auto timestamp = base_time + std::chrono::milliseconds(10 * frame_index);
        const std::vector<cv::Point2f> points{
            {641.6827F, 591.0577F}, {691.0096F, 589.3269F},
            {691.8750F, 609.6635F}, {642.5481F, 611.3942F}};
        // 两条链各自构造观测，防止 Tracker 对输入的就地修改互相影响。
        std::list<auto_aim::Armor> core_armors;
        std::list<auto_aim::Armor> reference_armors;
        core_armors.emplace_back(0, 0.999F, cv::Rect(641, 575, 54, 43), points);
        reference_armors.emplace_back(0, 0.999F, cv::Rect(641, 575, 54, 43), points);
        const auto tracking = core.track(
            std::move(core_armors), {}, timestamp, feedback);
        reference_solver.set_R_gimbal2world(feedback.q);
        std::list<auto_aim::Lightbar> reference_lightbars;
        const auto expected_targets = reference_tracker.track(
            reference_armors, reference_lightbars, timestamp);
        require(tracking.tracker_state == reference_tracker.state(),
                "extracted tracking must preserve Tracker state transitions");
        require(tracking.targets.size() == expected_targets.size(),
                "extracted tracking must preserve selected target count");
        if (!tracking.targets.empty()) {
            saw_target = true;
            require((tracking.targets.front().ekf_x() -
                     expected_targets.front().ekf_x()).norm() < 1e-9,
                    "extracted tracking must preserve target state");
        }
    }
    require(saw_target, "tracking fixture must exercise a nonempty target");
}
}  // namespace

int main(int argc, char ** argv)
{
    require(argc == 2, "absolute test config path is required");
    test_sweep_trajectory();
    test_skip_telemetry();
    test_command_policy();
    test_shutdown_telemetry();
    test_empty_target_core(argv[1]);
    test_tracking_matches_reference(argv[1]);
    return 0;
}
