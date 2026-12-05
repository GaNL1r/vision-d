#include "tools/gimbal_sweep_trajectory.hpp"

#include <cmath>
#include <opencv2/core.hpp>

namespace tools
{
namespace
{
constexpr double kRadToDeg = 180.0 / CV_PI;
}

GimbalSweepSample sample_gimbal_sweep(
    const GimbalSweepConfig & config,
    double center_yaw_rad,
    double center_pitch_rad,
    std::chrono::steady_clock::time_point started_at,
    std::chrono::steady_clock::time_point now,
    bool auto_aim_mode)
{
    GimbalSweepSample sample;
    sample.elapsed_s = std::chrono::duration<double>(now - started_at).count();
    if (!auto_aim_mode) {
        sample.abort_reason = "gimbal_mode_changed";
        return sample;
    }
    if (sample.elapsed_s >= config.total_duration_s) {
        sample.abort_reason = "duration_complete";
        return sample;
    }

    // 正弦段和阶跃段共用终点相位，保持跨段的角度定义。
    constexpr double kTwoPi = 2.0 * CV_PI;
    const double omega = kTwoPi / config.period_s;
    const double yaw_amplitude = config.yaw_amplitude_deg / kRadToDeg;
    const double pitch_amplitude = config.pitch_amplitude_deg / kRadToDeg;
    const double end_phase = omega * config.duration_s;
    const double yaw_step_origin =
        center_yaw_rad + yaw_amplitude * std::sin(end_phase);
    const double pitch_step_hold =
        center_pitch_rad + pitch_amplitude * std::sin(end_phase + CV_PI / 2.0);
    if (sample.elapsed_s >= config.duration_s) {
        sample.yaw_rad = yaw_step_origin + kGimbalSweepYawStepDeg / kRadToDeg;
        sample.pitch_rad = pitch_step_hold;
        sample.phase = "yaw_step_hold";
        sample.command_source = "gimbal_sweep_yaw_step";
        return sample;
    }

    // 解析求导让角度和前馈共享相位，不读取云台反馈作数值微分。
    const double yaw_phase = omega * sample.elapsed_s;
    const double pitch_phase = yaw_phase + CV_PI / 2.0;
    sample.yaw_rad = center_yaw_rad + yaw_amplitude * std::sin(yaw_phase);
    sample.pitch_rad = center_pitch_rad + pitch_amplitude * std::sin(pitch_phase);
    sample.yaw_velocity_rad_s = yaw_amplitude * omega * std::cos(yaw_phase);
    sample.yaw_acceleration_rad_s2 = -yaw_amplitude * omega * omega * std::sin(yaw_phase);
    sample.pitch_velocity_rad_s = pitch_amplitude * omega * std::cos(pitch_phase);
    sample.pitch_acceleration_rad_s2 = -pitch_amplitude * omega * omega * std::sin(pitch_phase);
    sample.phase = "slow_sine";
    sample.command_source = "gimbal_sweep";
    return sample;
}
}  // namespace tools
