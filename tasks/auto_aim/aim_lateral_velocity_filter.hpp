#ifndef AUTO_AIM__AIM_LATERAL_VELOCITY_FILTER_HPP
#define AUTO_AIM__AIM_LATERAL_VELOCITY_FILTER_HPP

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

#include "target.hpp"

namespace auto_aim
{

struct LateralAccelFeedforwardConfig
{
    // 折返切向加速度前馈增益（0 表示关闭）；按 0.5 * gain * a_eff * t_fly^2 补偿。
    double gain = 0.0;
    // 切向加速度 EMA 时间常数（ms）。
    double tau_ms = 80.0;
    // 加速度软死区（m/s²），抑制匀速巡航阶段的噪声抖动。
    double deadband_mps2 = 0.3;
    // 原始差分加速度限幅（m/s²），避免单帧跳变污染 EMA。
    double max_accel_mps2 = 5.0;
    // 前馈等效水平位移硬限幅（m），例如 0.04 表示 ±4 cm。
    double max_shift_m = 0.04;
};

struct AngularAccelFeedforwardConfig
{
    // 小陀螺变速角加速度前馈增益（0 表示关闭）；按 0.5 * gain * alpha_eff * t_fly^2 补偿。
    double gain = 0.0;
    // 角加速度 EMA 时间常数（ms）。
    double tau_ms = 80.0;
    // 角加速度软死区（rad/s²），抑制匀速小陀螺噪声抖动。
    double deadband_rad_s2 = 2.5;
    // 原始差分角加速度限幅（rad/s²），避免换板或噪声尖峰污染 EMA。
    double max_accel_rad_s2 = 40.0;
    // 前馈等效相位偏移硬限幅（deg），例如 12°（r=0.22m 时约 ±4.6 cm）。
    double max_shift_deg = 12.0;
};

// 主线程独占的瞄准预测速度/角速度滤波器；仅改变返回副本的预测运动量，不触碰 Tracker 后验。
// 时间常数单位 ms，0 表示关闭速度平滑，合法范围 [0, 500]。板号变化不重置，以覆盖换板后的短时回摆。
class AimLateralVelocityFilter
{
public:
    explicit AimLateralVelocityFilter(
        double tau_ms,
        LateralAccelFeedforwardConfig accel_ff = {},
        AngularAccelFeedforwardConfig angular_accel_ff = {})
        : tau_s_(tau_ms / 1000.0), accel_ff_(accel_ff), angular_accel_ff_(angular_accel_ff)
    {
        if (!std::isfinite(tau_ms) || tau_ms < 0.0 || tau_ms > 500.0) {
            throw std::invalid_argument("Invalid aim_lateral_velocity_tau_ms configuration");
        }
        if (!std::isfinite(accel_ff_.gain) || accel_ff_.gain < 0.0 || accel_ff_.gain > 2.0 ||
            !std::isfinite(accel_ff_.tau_ms) || accel_ff_.tau_ms <= 0.0 || accel_ff_.tau_ms > 500.0 ||
            !std::isfinite(accel_ff_.deadband_mps2) || accel_ff_.deadband_mps2 < 0.0 ||
            !std::isfinite(accel_ff_.max_accel_mps2) || accel_ff_.max_accel_mps2 <= 0.0 ||
            !std::isfinite(accel_ff_.max_shift_m) || accel_ff_.max_shift_m < 0.0 ||
            accel_ff_.max_shift_m > 0.20) {
            throw std::invalid_argument("Invalid aim_lateral_accel_ff configuration");
        }
        if (!std::isfinite(angular_accel_ff_.gain) || angular_accel_ff_.gain < 0.0 ||
            angular_accel_ff_.gain > 2.0 ||
            !std::isfinite(angular_accel_ff_.tau_ms) || angular_accel_ff_.tau_ms <= 0.0 ||
            angular_accel_ff_.tau_ms > 500.0 ||
            !std::isfinite(angular_accel_ff_.deadband_rad_s2) ||
            angular_accel_ff_.deadband_rad_s2 < 0.0 ||
            !std::isfinite(angular_accel_ff_.max_accel_rad_s2) ||
            angular_accel_ff_.max_accel_rad_s2 <= 0.0 ||
            !std::isfinite(angular_accel_ff_.max_shift_deg) ||
            angular_accel_ff_.max_shift_deg < 0.0 ||
            angular_accel_ff_.max_shift_deg > 30.0) {
            throw std::invalid_argument("Invalid aim_angular_accel_ff configuration");
        }
    }

    Target apply(
        const Target & target, std::chrono::steady_clock::time_point timestamp,
        std::uint64_t generation, double bullet_speed_mps = 0.0)
    {
        const bool speed_valid = std::isfinite(bullet_speed_mps) && bullet_speed_mps > 1.0;
        const bool accel_ff_enabled =
            accel_ff_.gain > 0.0 && accel_ff_.max_shift_m > 0.0 && speed_valid;
        const bool angular_ff_enabled =
            angular_accel_ff_.gain > 0.0 && angular_accel_ff_.max_shift_deg > 0.0 &&
            speed_valid && target.name != ArmorName::outpost;
        if (tau_s_ == 0.0 && !accel_ff_enabled && !angular_ff_enabled) return target;

        const Eigen::VectorXd x = target.ekf_x();
        const Eigen::Vector2d center(x[0], x[2]);
        const Eigen::Vector2d velocity(x[1], x[3]);
        const double omega = x[7];
        const double distance = center.norm();
        if (!center.allFinite() || !velocity.allFinite() || !std::isfinite(omega) ||
            distance <= 1e-3) {
            reset();
            return target;
        }

        const Eigen::Vector2d radial = center / distance;
        const Eigen::Vector2d tangent(-radial.y(), radial.x());
        const double radial_speed = velocity.dot(radial);
        const double lateral_speed = velocity.dot(tangent);
        const double dt = last_timestamp_
            ? std::chrono::duration<double>(timestamp - *last_timestamp_).count() : 0.0;

        // 新目标、时间倒退或长时间无有效帧时，旧速度与旧加速度不再可用于当前目标。
        if (!last_timestamp_ || generation != last_generation_ || dt <= 0.0 || dt > 0.15) {
            filtered_lateral_speed_ = lateral_speed;
            filtered_lateral_accel_ = 0.0;
            filtered_omega_ = omega;
            filtered_angular_accel_ = 0.0;
        } else {
            const double prev_filtered_speed = filtered_lateral_speed_;
            const double prev_filtered_omega = filtered_omega_;
            if (tau_s_ > 0.0) {
                const double alpha = -std::expm1(-dt / tau_s_);
                filtered_lateral_speed_ += alpha * (lateral_speed - filtered_lateral_speed_);
                filtered_omega_ += alpha * (omega - filtered_omega_);
            } else {
                filtered_lateral_speed_ = lateral_speed;
                filtered_omega_ = omega;
            }
            const double raw_accel = std::clamp(
                (filtered_lateral_speed_ - prev_filtered_speed) / dt,
                -accel_ff_.max_accel_mps2, accel_ff_.max_accel_mps2);
            const double alpha_a = -std::expm1(-dt / (accel_ff_.tau_ms / 1000.0));
            filtered_lateral_accel_ += alpha_a * (raw_accel - filtered_lateral_accel_);

            const double raw_ang_accel = std::clamp(
                (filtered_omega_ - prev_filtered_omega) / dt,
                -angular_accel_ff_.max_accel_rad_s2, angular_accel_ff_.max_accel_rad_s2);
            const double alpha_ang = -std::expm1(-dt / (angular_accel_ff_.tau_ms / 1000.0));
            filtered_angular_accel_ += alpha_ang * (raw_ang_accel - filtered_angular_accel_);
        }
        last_timestamp_ = timestamp;
        last_generation_ = generation;

        double effective_lateral_speed = filtered_lateral_speed_;
        double effective_omega = omega;
        last_accel_shift_m_ = 0.0;
        last_angular_shift_deg_ = 0.0;
        const double t_fly = speed_valid ? (distance / bullet_speed_mps) : 0.0;
        if (accel_ff_enabled && t_fly > 1e-3) {
            const double abs_a = std::abs(filtered_lateral_accel_);
            const double a_eff = abs_a <= accel_ff_.deadband_mps2
                ? 0.0
                : std::copysign(abs_a - accel_ff_.deadband_mps2, filtered_lateral_accel_);
            if (a_eff != 0.0) {
                const double shift_m = std::clamp(
                    0.5 * accel_ff_.gain * a_eff * t_fly * t_fly,
                    -accel_ff_.max_shift_m, accel_ff_.max_shift_m);
                last_accel_shift_m_ = shift_m;
                // 等效折算为飞行时间内的平均速度增量：Δv * t_fly = ½ a t_fly²，
                // 既能补偿折返位移，又不会在 Planner 1 秒预览窗口内发散。
                effective_lateral_speed += shift_m / t_fly;
            }
        }
        if (angular_ff_enabled && t_fly > 1e-3) {
            const double abs_alpha = std::abs(filtered_angular_accel_);
            const double alpha_eff = abs_alpha <= angular_accel_ff_.deadband_rad_s2
                ? 0.0
                : std::copysign(
                      abs_alpha - angular_accel_ff_.deadband_rad_s2, filtered_angular_accel_);
            if (alpha_eff != 0.0) {
                constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
                const double max_shift_rad = angular_accel_ff_.max_shift_deg * kDegToRad;
                const double shift_rad = std::clamp(
                    0.5 * angular_accel_ff_.gain * alpha_eff * t_fly * t_fly,
                    -max_shift_rad, max_shift_rad);
                last_angular_shift_deg_ = shift_rad / kDegToRad;
                // 仅在预测副本中叠加等效平均角速度 Δω = (½ α t_fly²) / t_fly，
                // 基础角速度仍保留 EKF 原始 ω（不引入额外相位滞后）。
                effective_omega += shift_rad / t_fly;
            }
        }

        // 径向速度保留弹道距离提前量，只平滑/补偿横向速度与变速陀螺角速度。
        const Eigen::Vector2d prediction_velocity =
            radial_speed * radial + effective_lateral_speed * tangent;
        return target.with_prediction_motion(
            prediction_velocity.x(), prediction_velocity.y(), effective_omega);
    }

    void reset()
    {
        last_timestamp_.reset();
        filtered_lateral_speed_ = 0.0;
        filtered_lateral_accel_ = 0.0;
        filtered_omega_ = 0.0;
        filtered_angular_accel_ = 0.0;
        last_accel_shift_m_ = 0.0;
        last_angular_shift_deg_ = 0.0;
    }

    double last_lateral_accel_mps2() const noexcept { return filtered_lateral_accel_; }
    double last_accel_shift_m() const noexcept { return last_accel_shift_m_; }
    double last_angular_accel_rad_s2() const noexcept { return filtered_angular_accel_; }
    double last_angular_shift_deg() const noexcept { return last_angular_shift_deg_; }

private:
    double tau_s_ = 0.0;
    LateralAccelFeedforwardConfig accel_ff_{};
    AngularAccelFeedforwardConfig angular_accel_ff_{};
    std::optional<std::chrono::steady_clock::time_point> last_timestamp_;
    std::uint64_t last_generation_ = 0;
    double filtered_lateral_speed_ = 0.0;
    double filtered_lateral_accel_ = 0.0;
    double filtered_omega_ = 0.0;
    double filtered_angular_accel_ = 0.0;
    double last_accel_shift_m_ = 0.0;
    double last_angular_shift_deg_ = 0.0;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIM_LATERAL_VELOCITY_FILTER_HPP
