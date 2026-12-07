#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "io/talos_sim/talos_sim_client.hpp"
#include "io/talos_sim/talos_sim_protocol.hpp"
#include "src/sentry_auto_aim/aim_pipeline.hpp"

namespace
{
using io::talos_sim::GimbalCmd;
using io::talos_sim::GimbalTripleBuffer;
using io::talos_sim::SimFeedbackEstimator;
using io::talos_sim::TripleBufferOps;
using io::talos_sim::gimbal_yaw_pitch_up_rad;
using io::talos_sim::to_daedalus_gimbal_cmd;

void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void test_gimbal_angles_and_pitch_signs()
{
  // ROS FLU: +Z yaw CCW, +Y pitch down -> looking UP by +15 deg is -15 deg around +Y.
  const double yaw_rad = 35.0 * CV_PI / 180.0;
  const double pitch_up_rad = 15.0 * CV_PI / 180.0;
  const Eigen::Quaterniond q =
    Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-pitch_up_rad, Eigen::Vector3d::UnitY());

  const auto angles = gimbal_yaw_pitch_up_rad(q);
  require(std::abs(angles.yaw_rad - yaw_rad) < 1e-6, "yaw extraction mismatch");
  require(std::abs(angles.pitch_up_rad - pitch_up_rad) < 1e-6, "pitch_up sign mismatch");

  // AimPipeline outputs pitch with UP = NEGATIVE; Daedalus expects pitch_deg with UP = NEGATIVE.
  io::Command aim_cmd{true, true, yaw_rad, -pitch_up_rad};
  const auto sim_cmd = to_daedalus_gimbal_cmd(aim_cmd, 3.5);
  require(std::abs(sim_cmd.yaw_deg - 35.0F) < 1e-3F, "Daedalus yaw_deg mismatch");
  require(std::abs(sim_cmd.pitch_deg + 15.0F) < 1e-3F, "Daedalus pitch_deg sign mismatch");
  require(std::abs(sim_cmd.distance_m - 3.5F) < 1e-5F, "Daedalus distance_m mismatch");
  require(sim_cmd.fire, "Daedalus fire flag must pass through");

  // control=false must emit distance_m=-1.0 to release Daedalus GimbalAimTracker.
  io::Command idle_cmd{false, true, yaw_rad, -pitch_up_rad};
  const auto stop_cmd = to_daedalus_gimbal_cmd(idle_cmd, 3.5);
  require(stop_cmd.distance_m == -1.0F && !stop_cmd.fire, "idle command must stop tracker and fire");
}

void test_feedback_estimator_wrap_and_velocity()
{
  SimFeedbackEstimator estimator;
  const auto t0 = std::chrono::steady_clock::time_point(std::chrono::milliseconds(1000));
  const auto t1 = t0 + std::chrono::milliseconds(10);

  // Wrap across +179 deg -> -179 deg (+2 deg in 10 ms => +200 deg/s).
  const double y0 = 179.0 * CV_PI / 180.0;
  const double y1 = -179.0 * CV_PI / 180.0;
  const double p0 = 5.0 * CV_PI / 180.0;
  const double p1 = 6.0 * CV_PI / 180.0;

  const Eigen::Quaterniond q0 =
    Eigen::AngleAxisd(y0, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-p0, Eigen::Vector3d::UnitY());
  const Eigen::Quaterniond q1 =
    Eigen::AngleAxisd(y1, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-p1, Eigen::Vector3d::UnitY());

  const auto s0 = estimator.update(q0, t0, 25.0F);
  require(!s0.gimbal_state.velocity_valid, "first sample must not report valid velocity");
  require(std::abs(s0.gimbal_state.pitch - static_cast<float>(p0)) < 1e-5F,
          "GimbalState.pitch must be positive when looking up");

  const auto s1 = estimator.update(q1, t1, 25.0F);
  require(s1.gimbal_state.velocity_valid, "second sample must estimate angular velocity");
  const double expected_yaw_rate = (2.0 * CV_PI / 180.0) / 0.01;
  const double expected_pitch_rate = (1.0 * CV_PI / 180.0) / 0.01;
  require(std::abs(s1.gimbal_state.yaw_vel - expected_yaw_rate) < 1e-2,
          "yaw rate must unwrap cleanly across +/-180 deg");
  require(std::abs(s1.gimbal_state.pitch_vel - expected_pitch_rate) < 1e-2,
          "pitch rate must keep upward-positive sign");

  // Large simulator timestamp jump must reset angular velocity even if host wall delta is small.
  const auto t2 = t1 + std::chrono::milliseconds(10);
  const auto s2 = estimator.update(q0, t2, 25.0F, 1, 5000000000ULL);
  const auto s3 = estimator.update(q1, t2 + std::chrono::milliseconds(10), 25.0F, 1, 10000000000ULL);
  require(!s3.gimbal_state.velocity_valid && s3.gimbal_state.yaw_vel == 0.0F,
          "large sim timestamp jump must reset angular velocity");
  (void)s2;
}

void test_triple_buffer_roundtrip()
{
  GimbalTripleBuffer buf;
  TripleBufferOps<GimbalTripleBuffer, GimbalCmd> ops(&buf);
  require(!ops.borrow().has_value(), "fresh buffer must have no new data");

  auto & slot = ops.borrow_mut();
  slot.yaw_deg = 12.5F;
  slot.pitch_deg = -4.25F;
  slot.distance_m = 4.0F;
  slot.fire_advice = 1U;
  ops.publish();

  const auto read = ops.borrow();
  require(read.has_value(), "published slot must be readable");
  require((*read)->yaw_deg == 12.5F && (*read)->pitch_deg == -4.25F &&
            (*read)->distance_m == 4.0F && (*read)->fire_advice == 1U,
          "triple buffer payload mismatch");
  require(!ops.borrow().has_value(), "consumed buffer must return nullopt until next publish");
}

void test_sim_config_initializes_aim_pipeline(const std::string & config_path)
{
  sentry::AimPipeline core(config_path, 100.0, true, false, false);
  const auto now = std::chrono::steady_clock::now();
  SimFeedbackEstimator estimator;
  const auto snap = estimator.update(Eigen::Quaterniond::Identity(), now, 25.0F);
  const auto tracking = core.track({}, {}, now, snap.matched_pose);
  const auto aiming = core.plan(tracking, now, snap.gimbal_state, {true, 25.0});
  require(aiming.rx_bullet_speed_valid && aiming.valid_bullet_speed,
          "25.0 m/s simulator bullet speed must pass AimPipeline validation");
  require(!aiming.command.control && !aiming.command.shoot,
          "empty observation must stay idle");
}
}  // namespace

int main(int argc, char * argv[])
{
  const std::string config_path = argc > 1 ? argv[1] : "configs/sim_daedalus.yaml";
  test_gimbal_angles_and_pitch_signs();
  test_feedback_estimator_wrap_and_velocity();
  test_triple_buffer_roundtrip();
  test_sim_config_initializes_aim_pipeline(config_path);
  std::cout << "talos_sim_bridge_test passed\n";
  return 0;
}
