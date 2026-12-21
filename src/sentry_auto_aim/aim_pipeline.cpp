#include "src/sentry_auto_aim/aim_pipeline.hpp"
#include "tools/clock.hpp"
#include "src/sentry_auto_aim/frame_policy.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "tools/math_tools.hpp"

namespace sentry
{
using namespace std::chrono_literals;

namespace
{
auto_aim::LateralAccelFeedforwardConfig load_lateral_accel_ff_config(
    const std::string & config_path)
{
    auto_aim::LateralAccelFeedforwardConfig cfg{};
    const auto yaml = YAML::LoadFile(config_path);
    if (yaml["aim_lateral_accel_ff_gain"]) {
        cfg.gain = yaml["aim_lateral_accel_ff_gain"].as<double>();
    }
    if (yaml["aim_lateral_accel_tau_ms"]) {
        cfg.tau_ms = yaml["aim_lateral_accel_tau_ms"].as<double>();
    }
    if (yaml["aim_lateral_accel_deadband_mps2"]) {
        cfg.deadband_mps2 = yaml["aim_lateral_accel_deadband_mps2"].as<double>();
    }
    if (yaml["aim_lateral_accel_max_shift_m"]) {
        cfg.max_shift_m = yaml["aim_lateral_accel_max_shift_m"].as<double>();
    }
    return cfg;
}

auto_aim::AngularAccelFeedforwardConfig load_angular_accel_ff_config(
    const std::string & config_path)
{
    auto_aim::AngularAccelFeedforwardConfig cfg{};
    const auto yaml = YAML::LoadFile(config_path);
    if (yaml["aim_angular_accel_ff_gain"]) {
        cfg.gain = yaml["aim_angular_accel_ff_gain"].as<double>();
    }
    if (yaml["aim_angular_accel_tau_ms"]) {
        cfg.tau_ms = yaml["aim_angular_accel_tau_ms"].as<double>();
    }
    if (yaml["aim_angular_accel_deadband_rad_s2"]) {
        cfg.deadband_rad_s2 = yaml["aim_angular_accel_deadband_rad_s2"].as<double>();
    }
    if (yaml["aim_angular_accel_max_shift_deg"]) {
        cfg.max_shift_deg = yaml["aim_angular_accel_max_shift_deg"].as<double>();
    }
    return cfg;
}

TxPitchSmootherConfig load_tx_pitch_smoother_config(const std::string & config_path)
{
    TxPitchSmootherConfig cfg{};
    const auto yaml = YAML::LoadFile(config_path);
    if (yaml["planner_tx_pitch_tau_ms"]) {
        cfg.tau_ms = yaml["planner_tx_pitch_tau_ms"].as<double>();
    }
    if (yaml["planner_tx_pitch_max_rate_deg_s"]) {
        cfg.max_rate_deg_s = yaml["planner_tx_pitch_max_rate_deg_s"].as<double>();
    }
    if (!std::isfinite(cfg.tau_ms) || cfg.tau_ms < 0.0) {
        throw std::invalid_argument("planner_tx_pitch_tau_ms must be finite and non-negative");
    }
    if (!std::isfinite(cfg.max_rate_deg_s) || cfg.max_rate_deg_s < 0.0) {
        throw std::invalid_argument(
            "planner_tx_pitch_max_rate_deg_s must be finite and non-negative");
    }
    return cfg;
}
}  // namespace

TxPitchSmoother::TxPitchSmoother(TxPitchSmootherConfig config) : config_(config) {}

double TxPitchSmoother::update(
    double raw_pitch_rad, std::chrono::steady_clock::time_point timestamp)
{
    if (!std::isfinite(raw_pitch_rad)) return raw_pitch_rad;
    if (config_.tau_ms <= 0.0 && config_.max_rate_deg_s <= 0.0) {
        initialized_ = true;
        filtered_pitch_rad_ = raw_pitch_rad;
        last_timestamp_ = timestamp;
        return raw_pitch_rad;
    }

    constexpr double kResetGapSeconds = 0.25;
    if (!initialized_) {
        initialized_ = true;
        filtered_pitch_rad_ = raw_pitch_rad;
        last_timestamp_ = timestamp;
        return filtered_pitch_rad_;
    }

    const double dt_s = std::chrono::duration<double>(timestamp - last_timestamp_).count();
    if (!std::isfinite(dt_s) || dt_s > kResetGapSeconds) {
        filtered_pitch_rad_ = raw_pitch_rad;
        last_timestamp_ = timestamp;
        return filtered_pitch_rad_;
    }
    if (dt_s <= 0.0) {
        return filtered_pitch_rad_;
    }

    double next_pitch_rad = raw_pitch_rad;
    if (config_.tau_ms > 0.0) {
        const double alpha = 1.0 - std::exp(-dt_s / (config_.tau_ms * 1e-3));
        next_pitch_rad = filtered_pitch_rad_ + alpha * (raw_pitch_rad - filtered_pitch_rad_);
    }
    if (config_.max_rate_deg_s > 0.0) {
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        const double max_step = config_.max_rate_deg_s * kDegToRad * dt_s;
        const double delta = std::clamp(
            next_pitch_rad - filtered_pitch_rad_, -max_step, max_step);
        next_pitch_rad = filtered_pitch_rad_ + delta;
    }
    filtered_pitch_rad_ = next_pitch_rad;
    last_timestamp_ = timestamp;
    return filtered_pitch_rad_;
}

void TxPitchSmoother::reset() noexcept
{
    initialized_ = false;
    filtered_pitch_rad_ = 0.0;
    last_timestamp_ = {};
}

AimPipeline::AimPipeline(
    const std::string & config_path,
    double lateral_velocity_tau_ms,
    bool enable_fire,
    bool counterfactual_tracking_enabled,
    bool detailed_diagnostics_enabled)
    : solver_(config_path),
      tracker_(config_path, solver_),
      aimer_(config_path),
      velocity_filter_(
          lateral_velocity_tau_ms,
          load_lateral_accel_ff_config(config_path),
          load_angular_accel_ff_config(config_path)),
      planner_(config_path, {}, auto_aim::PlannerMode::tx_pitch_only),
      tx_pitch_smoother_(load_tx_pitch_smoother_config(config_path)),
      shooter_(config_path, enable_fire)
{
    tracker_.set_uvl_jsonl_diagnostics_enabled(detailed_diagnostics_enabled);
    if (counterfactual_tracking_enabled) {
        counterfactual_solver_ = std::make_unique<auto_aim::Solver>(config_path);
        counterfactual_tracker_ = std::make_unique<auto_aim::Tracker>(
            config_path, *counterfactual_solver_);
    }
    // 真机入口只允许 TX Yaw + Pitch 两个求解器；构造时验证资源布局。
    if (planner_.mode() != auto_aim::PlannerMode::tx_pitch_only ||
        planner_.has_main_yaw_solver() || !planner_.has_tx_yaw_solver() ||
        !planner_.has_pitch_solver()) {
        throw std::logic_error("Planner solver allocation does not match tx_pitch_only");
    }
}

TrackingFrame AimPipeline::track(
    std::list<auto_aim::Armor> armors,
    std::list<auto_aim::Lightbar> lightbars,
    std::chrono::steady_clock::time_point frame_timestamp,
    const io::MatchedGimbalPose & feedback,
    const RawFrameObserver & before_tracking)
{
    TrackingFrame result;
    const auto pose_started_at = std::chrono::steady_clock::now();
    solver_.set_R_gimbal2world(feedback.q);
    result.gimbal_pos = tools::eulers(solver_.R_gimbal2world(), 2, 1, 0);
    result.pose_duration = std::chrono::steady_clock::now() - pose_started_at;

    result.armors = std::move(armors);
    result.lightbars = std::move(lightbars);
    result.detected_armor_count = result.armors.size();
    result.detected_lightbar_count = result.lightbars.size();
    if (counterfactual_tracker_) {
        // 反事实 Tracker 必须取得主 Tracker 修改前的整板观测。
        result.counterfactual_armors = result.armors;
    }
    if (before_tracking) {
        before_tracking(result.armors, result.lightbars, solver_);
    }

    const auto tracker_started_at = std::chrono::steady_clock::now();
    result.targets = tracker_.track(result.armors, result.lightbars, frame_timestamp);
    result.tracker_duration = std::chrono::steady_clock::now() - tracker_started_at;
    result.tracker_state = tracker_.state();
    return result;
}

AimPlanFrame AimPipeline::plan(
    const TrackingFrame & tracking,
    std::chrono::steady_clock::time_point frame_timestamp,
    const io::GimbalState & gimbal_state,
    const AimingSpeedConfig & speed_config)
{
    AimPlanFrame result;
    // 图像姿态在 track() 取样；规划和开火使用跟踪结束后的最新完整 RX。
    result.command = {false, false, gimbal_state.yaw, gimbal_state.pitch};
    result.aimer_command = {false, false, 0.0, 0.0};
    result.rx_bullet_speed_valid =
        std::isfinite(gimbal_state.bullet_speed) &&
        gimbal_state.bullet_speed >= 10.0F && gimbal_state.bullet_speed <= 25.0F;
    result.aim_bullet_speed = speed_config.use_configured_speed
        ? speed_config.configured_speed_mps : gimbal_state.bullet_speed;
    result.valid_bullet_speed =
        std::isfinite(result.aim_bullet_speed) &&
        result.aim_bullet_speed >= 10.0 && result.aim_bullet_speed <= 25.0;
    result.frame_age = std::chrono::steady_clock::now() - frame_timestamp;
    const bool frame_fresh = result.frame_age >= 0ms && result.frame_age <= kMaxFrameAge;

    if (frame_fresh && result.valid_bullet_speed && !tracking.targets.empty() &&
        tracking.tracker_state != "lost" && tracking.tracker_state != "switching") {
        const auto aimer_started_at = std::chrono::steady_clock::now();
        // 两个预测器共用速度副本；Tracker 和 Shooter 保留原始后验。
        auto aim_targets = tracking.targets;
        aim_targets.front() = velocity_filter_.apply(
            tracking.targets.front(), frame_timestamp, tracker_.target_generation(),
            result.aim_bullet_speed);
        const auto aim_x = aim_targets.front().ekf_x();
        result.aim_prediction_velocity = Eigen::Vector2d(aim_x[1], aim_x[3]);
        result.aimer_command = aimer_.aim_with_explicit_speed(
            aim_targets, frame_timestamp, result.aim_bullet_speed);
        result.aimer_duration = std::chrono::steady_clock::now() - aimer_started_at;
        result.aimer_called = true;
        if (result.aimer_command.control && aimer_.debug_aim_point.valid &&
            aimer_.debug_aim_point.armor_id >= 0) {
            result.selected_armor_id = aimer_.debug_aim_point.armor_id;
            auto target = aim_targets.front();
            const auto planner_start = std::chrono::steady_clock::now();
            result.planner_start_steady_ns = tools::steady_ns(planner_start);
            target.predict_state_only(planner_start);
            // 串口 pitch 与轨迹 pitch 符号相反；位置和速度必须同时转换。
            const auto planner_state = auto_aim::PlannerState{
                gimbal_state.yaw, gimbal_state.yaw_vel,
                -gimbal_state.pitch, -gimbal_state.pitch_vel};
            result.plan = planner_.plan(
                target, result.aim_bullet_speed, planner_state,
                *result.selected_armor_id, &aimer_, &result.switch_preview);
            const auto tx_prepare_time = std::chrono::steady_clock::now();
            result.planner_tx_prepare_steady_ns = tools::steady_ns(tx_prepare_time);
            planner_.prepare_control_yaw(
                result.plan, tracker_.target_generation(), *result.selected_armor_id,
                planner_state, tx_prepare_time, &result.switch_preview, planner_start);
            result.planner_attempted = true;
            result.planner_duration = std::chrono::steady_clock::now() - planner_start;
            if (result.plan.diagnostic_valid && result.plan.control) {
                result.command.control = true;
                result.command.yaw = result.plan.tx_yaw;
                result.command.pitch =
                    tx_pitch_smoother_.update(result.plan.pitch, frame_timestamp);
                result.command_source = "planner_tx_mpc";
            }
        }
    }
    return result;
}

bool AimPipeline::shoot(
    const io::Command & command,
    const TrackingFrame & tracking,
    const io::GimbalState & gimbal_state)
{
    const Eigen::Vector3d shooter_feedback(
        gimbal_state.yaw, gimbal_state.pitch, 0.0);
    return shooter_.shoot(command, aimer_, tracking.targets, shooter_feedback);
}

void AimPipeline::track_counterfactual(
    TrackingFrame & tracking,
    const io::MatchedGimbalPose & feedback,
    std::chrono::steady_clock::time_point frame_timestamp)
{
    if (!counterfactual_tracker_) return;
    const auto started_at = std::chrono::steady_clock::now();
    counterfactual_solver_->set_R_gimbal2world(feedback.q);
    const std::list<auto_aim::Lightbar> no_lightbars;
    tracking.counterfactual_targets = counterfactual_tracker_->track(
        tracking.counterfactual_armors, no_lightbars, frame_timestamp);
    tracking.counterfactual_tracker_duration_ms =
        tools::duration_ms(std::chrono::steady_clock::now() - started_at);
}

void AimPipeline::reset_tx_yaw()
{
    planner_.reset_tx_yaw();
    tx_pitch_smoother_.reset();
}

const auto_aim::Solver & AimPipeline::solver() const noexcept { return solver_; }
const auto_aim::Tracker & AimPipeline::tracker() const noexcept { return tracker_; }
const auto_aim::Aimer & AimPipeline::aimer() const noexcept { return aimer_; }
bool AimPipeline::counterfactual_tracking_enabled() const noexcept
{
    return counterfactual_tracker_ != nullptr;
}
}  // namespace sentry
