#ifndef TOOLS__GIMBAL_SWEEP_TRAJECTORY_HPP
#define TOOLS__GIMBAL_SWEEP_TRAJECTORY_HPP

#include <chrono>
#include <string>

namespace tools
{
inline constexpr double kGimbalSweepYawStepDeg = 5.0;

// 扫动轨迹只使用角度和时间，不拥有云台或发送资源。
struct GimbalSweepConfig
{
    double yaw_amplitude_deg = 0.0;
    double pitch_amplitude_deg = 0.0;
    double period_s = 0.0;
    double duration_s = 0.0;
    double total_duration_s = 0.0;
};

struct GimbalSweepSample
{
    double yaw_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_velocity_rad_s = 0.0;
    double yaw_acceleration_rad_s2 = 0.0;
    double pitch_velocity_rad_s = 0.0;
    double pitch_acceleration_rad_s2 = 0.0;
    double elapsed_s = 0.0;
    std::string phase = "inactive";
    std::string command_source;
    std::string abort_reason;
};

// 只计算已确认扫动的期望命令；设备发送、禁火和停止顺序由入口负责。
GimbalSweepSample sample_gimbal_sweep(
    const GimbalSweepConfig & config,
    double center_yaw_rad,
    double center_pitch_rad,
    std::chrono::steady_clock::time_point started_at,
    std::chrono::steady_clock::time_point now,
    bool auto_aim_mode);
}  // namespace tools

#endif  // TOOLS__GIMBAL_SWEEP_TRAJECTORY_HPP
