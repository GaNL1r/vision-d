#include "src/heavy_engineer/heavy_output_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/logger.hpp"

namespace heavy_engineer
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double RAD_TO_DEG = 180.0 / kPi;
constexpr double DEG_TO_RAD = kPi / 180.0;

double elapsed_ms(
  const std::chrono::steady_clock::time_point & now,
  const std::chrono::steady_clock::time_point & then)
{
  return std::chrono::duration<double, std::milli>(now - then).count();
}

double shortest_angle_deg(double a, double b)
{
  return std::remainder(a - b, 360.0);
}

double normalize_yaw_deg(double angle)
{
  return std::remainder(angle, 360.0);
}

bool finite(double value)
{
  return std::isfinite(value);
}

bool read_bool(const YAML::Node & node, const char * key, bool fallback)
{
  const auto value = node[key];
  return value ? value.as<bool>() : fallback;
}

double read_double(const YAML::Node & node, const char * key, double fallback)
{
  const auto value = node[key];
  return value ? value.as<double>() : fallback;
}
}  // namespace

HeavyOutputController::HeavyOutputController(const YAML::Node & yaml)
{
  const YAML::Node node = yaml["heavy_output"];
  if (!node || !node.IsMap()) {
    enabled_ = false;
    tools::logger()->info("[HeavyOutput] heavy_output not configured; controller disabled");
    return;
  }

  enabled_ = read_bool(node, "enabled", true);
  deadband_enable_ = read_bool(node, "deadband_enable", true);
  yaw_deadband_deg_ = read_double(node, "yaw_deadband_deg", 1.0);
  pitch_deadband_deg_ = read_double(node, "pitch_deadband_deg", 0.8);

  pitch_median_filter_enable_ = read_bool(node, "pitch_median_filter_enable", true);
  pitch_median_window_ms_ = read_double(node, "pitch_median_window_ms", 200.0);
  pitch_stay_ms_ = read_double(node, "pitch_stay_ms", 500.0);

  single_shot_per_armor_ = read_bool(node, "single_shot_per_armor", true);
  fire_pulse_ms_ = read_double(node, "fire_pulse_ms", 100.0);
  fire_center_window_ratio_ = read_double(node, "fire_center_window_ratio", 0.35);
  fire_center_exit_ratio_ = read_double(node, "fire_center_exit_ratio", 0.6);
  single_shot_reset_ms_ = read_double(node, "single_shot_reset_ms", 2000.0);
  target_lost_reset_ms_ = read_double(node, "target_lost_reset_ms", 1500.0);

  yaw_jump_gate_enable_ = read_bool(node, "yaw_jump_gate_enable", true);
  yaw_jump_threshold_deg_ = read_double(node, "yaw_jump_threshold_deg", 2.0);
  yaw_jump_confirm_ms_ = read_double(node, "yaw_jump_confirm_ms", 150.0);
  yaw_jump_stable_tol_deg_ = read_double(node, "yaw_jump_stable_tol_deg", 0.5);
  yaw_jump_hold_on_temp_lost_ = read_bool(node, "yaw_jump_hold_on_temp_lost", true);

  yaw_median_filter_enable_ = read_bool(node, "yaw_median_filter_enable", true);
  yaw_median_window_ms_ = read_double(node, "yaw_median_window_ms", 500.0);

  shooting_range_h_m_ = read_double(node, "shooting_range_h", 0.12);
  shooting_range_w_small_m_ = read_double(node, "shooting_range_w_small", 0.12);
  shooting_range_w_large_m_ = read_double(node, "shooting_range_w_large", 0.24);
  min_enable_pitch_deg_ = read_double(node, "min_enable_pitch_deg", 0.25);
  min_enable_yaw_deg_ = read_double(node, "min_enable_yaw_deg", 0.25);
  cmd_rate_limit_dps_ = read_double(node, "cmd_rate_limit_dps", 120.0);

  if (!finite(yaw_deadband_deg_) || yaw_deadband_deg_ < 0.0) yaw_deadband_deg_ = 1.0;
  if (!finite(pitch_deadband_deg_) || pitch_deadband_deg_ < 0.0) pitch_deadband_deg_ = 0.8;
  if (!finite(pitch_median_window_ms_) || pitch_median_window_ms_ <= 0.0)
    pitch_median_window_ms_ = 200.0;
  if (!finite(pitch_stay_ms_) || pitch_stay_ms_ < 0.0) pitch_stay_ms_ = 500.0;
  if (!finite(fire_pulse_ms_) || fire_pulse_ms_ < 0.0) fire_pulse_ms_ = 100.0;
  if (!finite(fire_center_window_ratio_) || fire_center_window_ratio_ <= 0.0)
    fire_center_window_ratio_ = 0.35;
  if (!finite(fire_center_exit_ratio_) || fire_center_exit_ratio_ <= 0.0)
    fire_center_exit_ratio_ = std::max(0.6, fire_center_window_ratio_);
  if (!finite(single_shot_reset_ms_) || single_shot_reset_ms_ < 0.0)
    single_shot_reset_ms_ = 2000.0;
  if (!finite(target_lost_reset_ms_) || target_lost_reset_ms_ < 0.0)
    target_lost_reset_ms_ = 1500.0;
  if (!finite(yaw_jump_threshold_deg_) || yaw_jump_threshold_deg_ <= 0.0)
    yaw_jump_threshold_deg_ = 2.0;
  if (!finite(yaw_jump_confirm_ms_) || yaw_jump_confirm_ms_ < 0.0) yaw_jump_confirm_ms_ = 150.0;
  if (!finite(yaw_jump_stable_tol_deg_) || yaw_jump_stable_tol_deg_ < 0.0)
    yaw_jump_stable_tol_deg_ = 0.5;
  if (!finite(yaw_median_window_ms_) || yaw_median_window_ms_ <= 0.0)
    yaw_median_window_ms_ = 500.0;
  if (!finite(shooting_range_h_m_) || shooting_range_h_m_ <= 0.0) shooting_range_h_m_ = 0.12;
  if (!finite(shooting_range_w_small_m_) || shooting_range_w_small_m_ <= 0.0)
    shooting_range_w_small_m_ = 0.12;
  if (!finite(shooting_range_w_large_m_) || shooting_range_w_large_m_ <= 0.0)
    shooting_range_w_large_m_ = 0.24;
  if (!finite(min_enable_pitch_deg_) || min_enable_pitch_deg_ < 0.0) min_enable_pitch_deg_ = 0.25;
  if (!finite(min_enable_yaw_deg_) || min_enable_yaw_deg_ < 0.0) min_enable_yaw_deg_ = 0.25;
  if (!finite(cmd_rate_limit_dps_) || cmd_rate_limit_dps_ < 0.0) cmd_rate_limit_dps_ = 120.0;

  tools::logger()->info(
    "[HeavyOutput] enabled={} deadband={} yaw_db={:.2f}deg pitch_db={:.2f}deg "
    "pitch_median={} window={:.0f}ms stay={:.0f}ms single_shot={} pulse={:.0f}ms "
    "center_win={:.2f} center_exit={:.2f} reset={:.0f}ms lost_reset={:.0f}ms "
    "yaw_jump_gate={} thr={:.2f}deg confirm={:.0f}ms stable_tol={:.2f}deg temp_lost_hold={} "
    "yaw_median={} window={:.0f}ms cmd_rate_limit={:.0f}dps",
    enabled_ ? "on" : "off", deadband_enable_ ? "on" : "off", yaw_deadband_deg_, pitch_deadband_deg_,
    pitch_median_filter_enable_ ? "on" : "off", pitch_median_window_ms_, pitch_stay_ms_,
    single_shot_per_armor_ ? "on" : "off", fire_pulse_ms_, fire_center_window_ratio_,
    fire_center_exit_ratio_, single_shot_reset_ms_, target_lost_reset_ms_,
    yaw_jump_gate_enable_ ? "on" : "off", yaw_jump_threshold_deg_, yaw_jump_confirm_ms_,
    yaw_jump_stable_tol_deg_, yaw_jump_hold_on_temp_lost_ ? "on" : "off",
    yaw_median_filter_enable_ ? "on" : "off", yaw_median_window_ms_, cmd_rate_limit_dps_);
}

void HeavyOutputController::apply(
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
  double & tx_pitch_acc)
{
  if (!enabled_) return;

  if (!cmd.control || tracker_state == "lost" || tracker_state == "switching") {
    pulse_active_ = false;
    cmd.shoot = false;
    return;
  }

  // 目标短暂丢失（TEMP_LOST）不清记录；超过阈值才视为新目标重新计数。
  if (has_last_valid_ && elapsed_ms(now, last_valid_) > target_lost_reset_ms_) {
    reset_tracking_state();
  }
  if (last_target_generation_ && *last_target_generation_ != target_generation) {
    reset_tracking_state();
  }
  last_valid_ = now;
  has_last_valid_ = true;
  last_target_generation_ = target_generation;

  const double raw_yaw_deg = cmd.yaw * RAD_TO_DEG;
  const double raw_pitch_deg = cmd.pitch * RAD_TO_DEG;
  const bool tracker_temp_lost = tracker_state == "temp_lost";
  bool yaw_blocked_by_gate = false;
  const bool yaw_update_allowed = has_held_
    ? gate_yaw_update(raw_yaw_deg, tracker_temp_lost, now, yaw_blocked_by_gate)
    : true;
  double desired_yaw_deg = raw_yaw_deg;
  if (yaw_median_filter_enable_ && yaw_update_allowed) {
    yaw_history_.emplace_back(now, raw_yaw_deg);
    while (!yaw_history_.empty()
           && elapsed_ms(now, yaw_history_.front().first) > yaw_median_window_ms_) {
      yaw_history_.pop_front();
    }
    while (yaw_history_.size() > 4000) {
      yaw_history_.pop_front();
    }
    desired_yaw_deg = yaw_history_median(raw_yaw_deg);
  }

  const int selected_armor_id = aimer.debug_aim_point.valid
    ? aimer.debug_aim_point.armor_id : -1;
  if (selected_armor_id != last_select_id_) {
    pitch_history_.clear();
    has_last_pitch_update_ = false;
    pulse_active_ = false;
    last_select_id_ = selected_armor_id;
  }
  if (deadband_enable_ && pitch_median_filter_enable_) {
    pitch_history_.emplace_back(now, raw_pitch_deg);
    while (!pitch_history_.empty()
           && elapsed_ms(now, pitch_history_.front().first) > pitch_median_window_ms_) {
      pitch_history_.pop_front();
    }
    while (pitch_history_.size() > 2000) {
      pitch_history_.pop_front();
    }
  }

  if (!has_held_) {
    has_held_ = true;
    held_yaw_deg_ = desired_yaw_deg;
    accepted_yaw_deg_ = raw_yaw_deg;
    has_accepted_yaw_ = true;
    yaw_jump_pending_ = false;
    held_pitch_deg_ = raw_pitch_deg;
    if (deadband_enable_ && pitch_median_filter_enable_) {
      last_pitch_update_ = now;
      has_last_pitch_update_ = true;
    }
  } else {
    if (yaw_update_allowed) {
      const double yaw_err = std::abs(shortest_angle_deg(held_yaw_deg_, desired_yaw_deg));
      if (yaw_err > yaw_deadband_deg_) {
        held_yaw_deg_ = desired_yaw_deg;
      }
    }
    if (deadband_enable_ && pitch_median_filter_enable_) {
      // 按 stay 周期更新一次：取最近一段观测窗口的中位数，hold 期间保持不变。
      if (!has_last_pitch_update_ || pitch_stay_ms_ <= 0.0
          || elapsed_ms(now, last_pitch_update_) >= pitch_stay_ms_) {
        const double median = pitch_history_median();
        if (finite(median)) held_pitch_deg_ = median;
        last_pitch_update_ = now;
        has_last_pitch_update_ = true;
      }
    } else {
      const double pitch_err = std::abs(held_pitch_deg_ - raw_pitch_deg);
      if (pitch_err > pitch_deadband_deg_) {
        held_pitch_deg_ = raw_pitch_deg;
      }
    }
  }

  if (deadband_enable_) {
    cmd.yaw = held_yaw_deg_ * DEG_TO_RAD;
    cmd.pitch = held_pitch_deg_ * DEG_TO_RAD;
    // 保持/离散跳步不再叠加 v/a 前馈，避免重装云台被额外激励。
    tx_yaw_vel = 0.0;
    tx_yaw_acc = 0.0;
    tx_pitch_vel = 0.0;
    tx_pitch_acc = 0.0;
  } else if (yaw_median_filter_enable_ && yaw_update_allowed) {
    cmd.yaw = desired_yaw_deg * DEG_TO_RAD;
  } else if (yaw_blocked_by_gate && has_held_) {
    cmd.yaw = held_yaw_deg_ * DEG_TO_RAD;
  }

  if (cmd_rate_limit_dps_ > 0.0) {
    if (has_last_output_
        && elapsed_ms(now, last_output_time_) > 500.0) {
      // 目标长时间丢失后重新出现：不把旧输出作为限速起点。
      has_last_output_ = false;
    }
    if (has_last_output_) {
      const double dt_s = std::clamp(elapsed_ms(now, last_output_time_) / 1000.0, 0.0, 0.1);
      const double max_step = cmd_rate_limit_dps_ * dt_s;
      double yaw_deg = cmd.yaw * RAD_TO_DEG;
      double pitch_deg = cmd.pitch * RAD_TO_DEG;
      const double dy = shortest_angle_deg(yaw_deg, last_output_yaw_deg_);
      const double dp = pitch_deg - last_output_pitch_deg_;
      bool limited = false;
      if (std::abs(dy) > max_step) {
        yaw_deg = normalize_yaw_deg(last_output_yaw_deg_ + std::clamp(dy, -max_step, max_step));
        limited = true;
      }
      if (std::abs(dp) > max_step) {
        pitch_deg = last_output_pitch_deg_ + std::clamp(dp, -max_step, max_step);
        limited = true;
      }
      if (limited) {
        cmd.yaw = yaw_deg * DEG_TO_RAD;
        cmd.pitch = pitch_deg * DEG_TO_RAD;
        // 限速段不再叠加原始 v/a 前馈，避免超速指令。
        tx_yaw_vel = 0.0;
        tx_yaw_acc = 0.0;
        tx_pitch_vel = 0.0;
        tx_pitch_acc = 0.0;
      }
    }
    last_output_yaw_deg_ = normalize_yaw_deg(cmd.yaw * RAD_TO_DEG);
    last_output_pitch_deg_ = cmd.pitch * RAD_TO_DEG;
    last_output_time_ = now;
    has_last_output_ = true;
  }

  if (pulse_active_ && now >= pulse_end_) {
    pulse_active_ = false;
  }
  if (!fire_allowed) {
    pulse_active_ = false;
    cmd.shoot = false;
    return;
  }

  const bool fire_advice = cmd.shoot;
  const double command_yaw_deg = cmd.yaw * RAD_TO_DEG;
  const double command_pitch_deg = cmd.pitch * RAD_TO_DEG;

  int armor_count = 4;
  if (!targets.empty()) armor_count = std::clamp(targets.front().armor_num(), 1, 32);
  const int plate_id = selected_armor_id;
  const bool plate_valid = plate_id >= 0 && plate_id < armor_count && plate_id < 32;
  const bool aligned = plate_valid && compute_aligned(
    command_yaw_deg, command_pitch_deg, plan, aimer, targets, fire_center_window_ratio_);
  const bool still_in_fire_window = plate_valid && compute_aligned(
    command_yaw_deg, command_pitch_deg, plan, aimer, targets, fire_center_exit_ratio_);

  if (!single_shot_per_armor_) {
    cmd.shoot = fire_advice && aligned;
    return;
  }

  if (pulse_active_) {
    // 触发后连续保持 fireflag，期间若已明显偏离中间窗口则提前结束，保证精度。
    if (still_in_fire_window && plate_valid) {
      cmd.shoot = true;
      return;
    }
    pulse_active_ = false;
    cmd.shoot = false;
    return;
  }

  // 单板单发锁按每块板独立计时，超过 single_shot_reset_ms 后允许再次击打该板。
  if (single_shot_reset_ms_ > 0.0) {
    for (int i = 0; i < armor_count && i < 32; ++i) {
      if (((fired_mask_ >> i) & 1U) != 0
          && elapsed_ms(now, plate_fired_at_[i]) >= single_shot_reset_ms_) {
        fired_mask_ &= ~(1U << i);
      }
    }
  }

  const bool already_fired = plate_valid && ((fired_mask_ >> plate_id) & 1U) != 0;
  if (plate_valid && aligned && !already_fired && fire_advice) {
    fired_mask_ |= (1U << plate_id);
    plate_fired_at_[plate_id] = now;
    const auto pulse_duration = std::chrono::duration_cast<TimePoint::duration>(
      std::chrono::duration<double, std::milli>(fire_pulse_ms_));
    pulse_active_ = fire_pulse_ms_ > 0.0;
    pulse_end_ = now + pulse_duration;
    cmd.shoot = true;
    if (!plan.command_target_yaw_reference_valid || !aimer.debug_aim_point.valid) {
      tools::logger()->debug("[HeavyOutput] single shot fired with partial diagnostics");
    } else {
      const double yaw_err_deg = std::abs(shortest_angle_deg(
        command_yaw_deg, plan.command_target_yaw * RAD_TO_DEG));
      const double pitch_err_deg = std::abs(
        command_pitch_deg - plan.command_target_pitch * RAD_TO_DEG);
      tools::logger()->info(
        "[HeavyOutput] single shot plate={} yaw_err={:.2f}deg pitch_err={:.2f}deg "
        "fired_mask=0x{:x} ({}/{})",
        plate_id, yaw_err_deg, pitch_err_deg, fired_mask_,
        __builtin_popcount(fired_mask_), armor_count);
    }
  } else {
    cmd.shoot = false;
  }
}

bool HeavyOutputController::compute_aligned(
  double yaw_deg,
  double pitch_deg,
  const auto_aim::Plan & plan,
  const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets,
  double window_ratio) const
{
  if (!plan.command_target_yaw_reference_valid || !plan.control
      || !aimer.debug_aim_point.valid || targets.empty()
      || !finite(plan.command_target_yaw) || !finite(plan.command_target_pitch)) {
    return false;
  }
  const Eigen::Vector3d position = aimer.debug_aim_point.xyza.head<3>();
  const double distance = position.norm();
  if (!finite(distance) || distance <= 0.1) return false;

  const auto & target = targets.front();
  const double armor_width = target.armor_type == auto_aim::ArmorType::big
    ? shooting_range_w_large_m_ : shooting_range_w_small_m_;
  const double half_w = armor_width * 0.5;
  const double half_h = shooting_range_h_m_ * 0.5;
  const double min_yaw_rad = min_enable_yaw_deg_ * DEG_TO_RAD;
  const double min_pitch_rad = min_enable_pitch_deg_ * DEG_TO_RAD;
  const double yaw_window = std::max(min_yaw_rad, std::atan2(half_w, distance));
  const double pitch_window = std::max(
    min_pitch_rad, std::atan2(half_h, distance) * std::cos(15.0 * DEG_TO_RAD));

  const double yaw_err_deg = std::abs(
    shortest_angle_deg(yaw_deg, plan.command_target_yaw * RAD_TO_DEG));
  const double pitch_err_deg = std::abs(
    pitch_deg - plan.command_target_pitch * RAD_TO_DEG);
  const double yaw_limit_deg = yaw_window * window_ratio * RAD_TO_DEG;
  const double pitch_limit_deg = pitch_window * window_ratio * RAD_TO_DEG;
  return yaw_err_deg <= yaw_limit_deg && pitch_err_deg <= pitch_limit_deg;
}

bool HeavyOutputController::gate_yaw_update(
  double raw_yaw_deg, bool tracker_temp_lost, const TimePoint & now, bool & blocked)
{
  blocked = false;
  if (!yaw_jump_gate_enable_ || !has_accepted_yaw_ || !has_held_) return true;
  if (yaw_jump_hold_on_temp_lost_ && tracker_temp_lost) {
    yaw_jump_pending_ = false;
    blocked = true;
    log_yaw_jump_hold("temp_lost", raw_yaw_deg, now);
    return false;
  }

  const double delta = std::abs(shortest_angle_deg(accepted_yaw_deg_, raw_yaw_deg));
  if (!yaw_jump_pending_) {
    if (delta <= yaw_jump_threshold_deg_) {
      accepted_yaw_deg_ = raw_yaw_deg;
      return true;
    }
    start_yaw_jump_pending(raw_yaw_deg, now);
    blocked = true;
    log_yaw_jump_hold("jump_rejected", raw_yaw_deg, now);
    return false;
  }

  const double pending_dev = std::abs(shortest_angle_deg(yaw_jump_center_deg_, raw_yaw_deg));
  if (delta <= yaw_jump_threshold_deg_) {
    // 尖峰回来了，取消待确认值。
    yaw_jump_pending_ = false;
    accepted_yaw_deg_ = raw_yaw_deg;
    return true;
  }
  if (pending_dev > yaw_jump_stable_tol_deg_) {
    // 候选值在确认窗口内不稳定，重新开始计时。
    start_yaw_jump_pending(raw_yaw_deg, now);
    blocked = true;
    return false;
  }
  if (elapsed_ms(now, yaw_jump_start_) >= yaw_jump_confirm_ms_) {
    accepted_yaw_deg_ = raw_yaw_deg;
    yaw_jump_pending_ = false;
    tools::logger()->info(
      "[HeavyOutput] yaw jump confirmed new_yaw={:.2f}deg (held_yaw={:.2f}deg)",
      raw_yaw_deg, held_yaw_deg_);
    return true;
  }
  blocked = true;
  return false;
}

void HeavyOutputController::start_yaw_jump_pending(double raw_yaw_deg, const TimePoint & now)
{
  yaw_jump_pending_ = true;
  yaw_jump_start_ = now;
  yaw_jump_center_deg_ = raw_yaw_deg;
}

void HeavyOutputController::log_yaw_jump_hold(
  const char * reason, double raw_yaw_deg, const TimePoint & now)
{
  if (has_yaw_gate_log_ && elapsed_ms(now, last_yaw_gate_log_) < 500.0) return;
  has_yaw_gate_log_ = true;
  last_yaw_gate_log_ = now;
  tools::logger()->info(
    "[HeavyOutput] yaw gate hold reason={} raw_yaw={:.2f}deg accepted_yaw={:.2f}deg "
    "held_yaw={:.2f}deg",
    reason, raw_yaw_deg, accepted_yaw_deg_, held_yaw_deg_);
}

void HeavyOutputController::reset_tracking_state()
{
  has_held_ = false;
  has_accepted_yaw_ = false;
  accepted_yaw_deg_ = 0.0;
  yaw_jump_pending_ = false;
  yaw_jump_start_ = {};
  yaw_jump_center_deg_ = 0.0;
  yaw_history_.clear();
  fired_mask_ = 0;
  plate_fired_at_.fill(TimePoint{});
  pitch_history_.clear();
  last_select_id_ = -1;
  has_last_pitch_update_ = false;
  pulse_active_ = false;
  last_target_generation_.reset();
}

double HeavyOutputController::pitch_history_median() const
{
  if (pitch_history_.empty()) return held_pitch_deg_;
  std::vector<double> values;
  values.reserve(pitch_history_.size());
  for (const auto & sample : pitch_history_) values.push_back(sample.second);
  const std::size_t mid = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
  const double hi = values[mid];
  if ((values.size() & 1U) != 0U) return hi;
  const double lo = *std::max_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid));
  return 0.5 * (lo + hi);
}

double HeavyOutputController::yaw_history_median(double fallback) const
{
  if (yaw_history_.empty()) return fallback;
  // 以最新样本为参考做角度解缠，避免 ±180° 附近直接取中位数出错。
  const double ref = yaw_history_.back().second;
  std::vector<double> offsets;
  offsets.reserve(yaw_history_.size());
  for (const auto & sample : yaw_history_) {
    offsets.push_back(shortest_angle_deg(sample.second, ref));
  }
  const std::size_t mid = offsets.size() / 2;
  std::nth_element(
    offsets.begin(), offsets.begin() + static_cast<std::ptrdiff_t>(mid), offsets.end());
  const double hi = offsets[mid];
  double median_offset = hi;
  if ((offsets.size() & 1U) == 0U) {
    const double lo = *std::max_element(
      offsets.begin(), offsets.begin() + static_cast<std::ptrdiff_t>(mid));
    median_offset = 0.5 * (lo + hi);
  }
  return normalize_yaw_deg(ref + median_offset);
}

}  // namespace heavy_engineer