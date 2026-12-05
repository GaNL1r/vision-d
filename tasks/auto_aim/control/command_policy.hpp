#ifndef AUTO_AIM__COMMAND_POLICY_HPP
#define AUTO_AIM__COMMAND_POLICY_HPP

#include <cmath>

namespace auto_aim
{
// 角速度单位 rad/s、角加速度单位 rad/s²；缩放仅作用于最终 TX 前馈。
struct CommandFeedforward
{
    double yaw_velocity = 0.0;
    double yaw_acceleration = 0.0;
    double pitch_velocity = 0.0;
    double pitch_acceleration = 0.0;
};

struct FeedforwardScales
{
    double yaw_velocity = 1.0;
    double yaw_acceleration = 1.0;
    double pitch_velocity = 1.0;
    double pitch_acceleration = 1.0;
};

inline CommandFeedforward scale_feedforward(
    const CommandFeedforward & raw, const FeedforwardScales & scales)
{
    return {
        raw.yaw_velocity * scales.yaw_velocity,
        raw.yaw_acceleration * scales.yaw_acceleration,
        raw.pitch_velocity * scales.pitch_velocity,
        raw.pitch_acceleration * scales.pitch_acceleration};
}

inline bool feedforward_finite(const CommandFeedforward & feedforward)
{
    return std::isfinite(feedforward.yaw_velocity) &&
           std::isfinite(feedforward.yaw_acceleration) &&
           std::isfinite(feedforward.pitch_velocity) &&
           std::isfinite(feedforward.pitch_acceleration);
}

// 保留既有外层开火门的短路条件；Planner、Shooter、距离与帧年龄逐项输入。
struct FireGateInput
{
    bool gimbal_sweep = false;
    bool enable_fire = false;
    bool selected_armor = false;
    bool command_control = false;
    bool planner_control = false;
    bool planner_fire = false;
    bool shooter_fire = false;
    bool distance_ok = false;
    bool frame_fresh_at_tx = false;
};

inline bool request_fire(const FireGateInput & input)
{
    return !input.gimbal_sweep && input.enable_fire && input.selected_armor &&
           input.command_control && input.planner_control && input.planner_fire &&
           input.shooter_fire && input.distance_ok && input.frame_fresh_at_tx;
}
}  // namespace auto_aim

#endif  // AUTO_AIM__COMMAND_POLICY_HPP
