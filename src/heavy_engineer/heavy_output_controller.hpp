#ifndef HEAVY_ENGINEER__HEAVY_OUTPUT_CONTROLLER_HPP
#define HEAVY_ENGINEER__HEAVY_OUTPUT_CONTROLLER_HPP

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <list>
#include <optional>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/target.hpp"

namespace heavy_engineer
{
// 重装专用输出层：只由 heavy_engineer 入口调用，不改其他兵种的共用控制路径。
//
// 逻辑与 WUST/awakening 的 heavy_output 对齐：
//  - yaw 跳变门控 + 中位数滤波 + 死区保持，pitch 中位数滤波 / 死区保持；
//  - 保持/离散跳步时清零速度、加速度前馈，避免重装发射头被额外激励；
//  - 单板单发脉冲，且只在装甲板中心窗口内开火。
class HeavyOutputController
{
public:
  explicit HeavyOutputController(const YAML::Node & yaml);

  bool enabled() const noexcept { return enabled_; }

  void apply(
    io::Command & cmd,
    const auto_aim::Plan & plan,
    const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets,
    const std::string & tracker_state,
    std::uint64_t target_generation,
    bool fire_allowed,
    std::chrono::steady_clock::time_point now,
    double & tx_yaw_vel,
    double & tx_yaw_acc,
    double & tx_pitch_vel,
    double & tx_pitch_acc);

private:
  using TimePoint = std::chrono::steady_clock::time_point;

  bool gate_yaw_update(
    double raw_yaw_deg, bool tracker_temp_lost, const TimePoint & now, bool & blocked);
  void start_yaw_jump_pending(double raw_yaw_deg, const TimePoint & now);
  void log_yaw_jump_hold(const char * reason, double raw_yaw_deg, const TimePoint & now);
  void reset_tracking_state();
  double pitch_history_median() const;
  double yaw_history_median(double fallback) const;
  bool compute_aligned(
    double yaw_deg,
    double pitch_deg,
    const auto_aim::Plan & plan,
    const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets,
    double window_ratio) const;

  bool enabled_ = false;
  bool deadband_enable_ = true;
  double yaw_deadband_deg_ = 1.0;
  double pitch_deadband_deg_ = 0.8;

  bool pitch_median_filter_enable_ = true;
  double pitch_median_window_ms_ = 200.0;
  double pitch_stay_ms_ = 500.0;

  bool single_shot_per_armor_ = true;
  double fire_pulse_ms_ = 100.0;
  double fire_center_window_ratio_ = 0.35;
  double fire_center_exit_ratio_ = 0.6;
  double single_shot_reset_ms_ = 2000.0;
  double target_lost_reset_ms_ = 1500.0;

  bool yaw_jump_gate_enable_ = true;
  double yaw_jump_threshold_deg_ = 2.0;
  double yaw_jump_confirm_ms_ = 150.0;
  double yaw_jump_stable_tol_deg_ = 0.5;
  bool yaw_jump_hold_on_temp_lost_ = true;

  bool yaw_median_filter_enable_ = true;
  double yaw_median_window_ms_ = 500.0;

  // 与 WUST very_aimer 的开火窗口参数对齐。
  double shooting_range_h_m_ = 0.12;
  double shooting_range_w_small_m_ = 0.12;
  double shooting_range_w_large_m_ = 0.24;
  double min_enable_pitch_deg_ = 0.25;
  double min_enable_yaw_deg_ = 0.25;
  // WUST very_aimer.cmd_rate_limit_dps：对最终下发角做限速，0 表示关闭。
  double cmd_rate_limit_dps_ = 120.0;

  bool has_last_valid_ = false;
  TimePoint last_valid_{};
  std::optional<std::uint64_t> last_target_generation_;

  bool has_last_output_ = false;
  double last_output_yaw_deg_ = 0.0;
  double last_output_pitch_deg_ = 0.0;
  TimePoint last_output_time_{};

  bool has_held_ = false;
  bool has_accepted_yaw_ = false;
  double held_yaw_deg_ = 0.0;
  double accepted_yaw_deg_ = 0.0;
  double held_pitch_deg_ = 0.0;

  bool yaw_jump_pending_ = false;
  TimePoint yaw_jump_start_{};
  double yaw_jump_center_deg_ = 0.0;

  std::deque<std::pair<TimePoint, double>> yaw_history_;
  std::deque<std::pair<TimePoint, double>> pitch_history_;
  bool has_last_pitch_update_ = false;
  TimePoint last_pitch_update_{};
  int last_select_id_ = -1;

  std::uint32_t fired_mask_ = 0;
  std::array<TimePoint, 32> plate_fired_at_{};
  bool pulse_active_ = false;
  TimePoint pulse_end_{};

  bool has_yaw_gate_log_ = false;
  TimePoint last_yaw_gate_log_{};
};

}  // namespace heavy_engineer

#endif  // HEAVY_ENGINEER__HEAVY_OUTPUT_CONTROLLER_HPP