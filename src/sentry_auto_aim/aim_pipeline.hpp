#ifndef SENTRY_AUTO_AIM__AIM_PIPELINE_HPP
#define SENTRY_AUTO_AIM__AIM_PIPELINE_HPP

#include <Eigen/Core>
#include <chrono>
#include <cstdint>
#include <functional>
#include <list>
#include <memory>
#include <optional>
#include <string>

#include "io/command.hpp"
#include "io/gimbal/feedback_buffer.hpp"
#include "io/gimbal/gimbal_types.hpp"
#include "tasks/auto_aim/aim_lateral_velocity_filter.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"

namespace sentry
{
// 一帧跟踪结果持有被 Tracker 更新后的观测和目标；仅在本帧内消费。
struct TrackingFrame
{
    std::list<auto_aim::Armor> armors;
    std::list<auto_aim::Lightbar> lightbars;
    std::list<auto_aim::Target> targets;
    std::list<auto_aim::Armor> counterfactual_armors;
    std::list<auto_aim::Target> counterfactual_targets;
    Eigen::Vector3d gimbal_pos = Eigen::Vector3d::Zero();
    std::string tracker_state;
    std::size_t detected_armor_count = 0;
    std::size_t detected_lightbar_count = 0;
    double counterfactual_tracker_duration_ms = 0.0;
    std::chrono::steady_clock::duration pose_duration{};
    std::chrono::steady_clock::duration tracker_duration{};
};

// 保存一次 Planner 求解的全部输出，供发送层和只读诊断共享。
struct AimPlanFrame
{
    io::Command command{};
    io::Command aimer_command{};
    auto_aim::Plan plan{};
    auto_aim::SwitchPreview switch_preview{};
    std::optional<Eigen::Vector2d> aim_prediction_velocity;
    std::optional<int> selected_armor_id;
    std::int64_t planner_start_steady_ns = 0;
    std::int64_t planner_tx_prepare_steady_ns = 0;
    std::chrono::steady_clock::duration frame_age{};
    std::chrono::steady_clock::duration aimer_duration{};
    std::chrono::steady_clock::duration planner_duration{};
    double aim_bullet_speed = 0.0;
    bool rx_bullet_speed_valid = false;
    bool valid_bullet_speed = false;
    bool aimer_called = false;
    bool planner_attempted = false;
    std::string command_source = "feedback_hold";
};

struct AimingSpeedConfig
{
    bool use_configured_speed = false;
    double configured_speed_mps = 0.0;
};

// 下发 Pitch 一阶低通 + 限速平滑器；两项配置均为 0 时完全透传，不改变既有行为。
struct TxPitchSmootherConfig
{
    double tau_ms = 0.0;
    double max_rate_deg_s = 0.0;
};

class TxPitchSmoother
{
public:
    explicit TxPitchSmoother(TxPitchSmootherConfig config = {});

    double update(double raw_pitch_rad, std::chrono::steady_clock::time_point timestamp);
    void reset() noexcept;

private:
    TxPitchSmootherConfig config_{};
    bool initialized_ = false;
    double filtered_pitch_rad_ = 0.0;
    std::chrono::steady_clock::time_point last_timestamp_{};
};

// 同步回调在 Tracker 修改观测前执行，只供外层抓取诊断；Core 不保存回调。
using RawFrameObserver = std::function<void(
    const std::list<auto_aim::Armor> &,
    const std::list<auto_aim::Lightbar> &,
    const auto_aim::Solver &)>;

// 持有同一控制链的 Solver、Tracker、Aimer、Planner 和 Shooter。
// 相机与串口均由入口持有；调用顺序固定为 track -> 当前 RX 快照 -> plan -> shoot。
class AimPipeline
{
public:
    AimPipeline(
        const std::string & config_path,
        double lateral_velocity_tau_ms,
        bool enable_fire,
        bool counterfactual_tracking_enabled,
        bool detailed_diagnostics_enabled);

    TrackingFrame track(
        std::list<auto_aim::Armor> armors,
        std::list<auto_aim::Lightbar> lightbars,
        std::chrono::steady_clock::time_point frame_timestamp,
        const io::MatchedGimbalPose & feedback,
        const RawFrameObserver & before_tracking = {});

    AimPlanFrame plan(
        const TrackingFrame & tracking,
        std::chrono::steady_clock::time_point frame_timestamp,
        const io::GimbalState & gimbal_state,
        const AimingSpeedConfig & speed_config);

    bool shoot(
        const io::Command & command,
        const TrackingFrame & tracking,
        const io::GimbalState & gimbal_state);

    void track_counterfactual(
        TrackingFrame & tracking,
        const io::MatchedGimbalPose & feedback,
        std::chrono::steady_clock::time_point frame_timestamp);

    void reset_tx_yaw();
    const auto_aim::Solver & solver() const noexcept;
    const auto_aim::Tracker & tracker() const noexcept;
    const auto_aim::Aimer & aimer() const noexcept;
    bool counterfactual_tracking_enabled() const noexcept;

private:
    auto_aim::Solver solver_;
    auto_aim::Tracker tracker_;
    std::unique_ptr<auto_aim::Solver> counterfactual_solver_;
    std::unique_ptr<auto_aim::Tracker> counterfactual_tracker_;
    auto_aim::Aimer aimer_;
    auto_aim::AimLateralVelocityFilter velocity_filter_;
    auto_aim::Planner planner_;
    TxPitchSmoother tx_pitch_smoother_;
    auto_aim::Shooter shooter_;
};
}  // namespace sentry

#endif  // SENTRY_AUTO_AIM__AIM_PIPELINE_HPP
