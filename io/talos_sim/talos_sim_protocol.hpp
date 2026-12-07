#ifndef IO__TALOS_SIM__TALOS_SIM_PROTOCOL_HPP
#define IO__TALOS_SIM__TALOS_SIM_PROTOCOL_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

#include "io/command.hpp"
#include "io/gimbal/feedback_buffer.hpp"
#include "io/gimbal/gimbal_types.hpp"

namespace io
{
namespace talos_sim
{
inline constexpr std::size_t kCacheLineSize = 64;
inline constexpr std::uint32_t kShmMagic = 0x54414C05U;
inline constexpr std::uint32_t kShmVersion = 2U;

inline constexpr std::uint32_t kImageWidth = 1440U;
inline constexpr std::uint32_t kImageHeight = 1080U;
inline constexpr std::uint32_t kImageChannels = 3U;
inline constexpr std::size_t kImageSize =
  static_cast<std::size_t>(kImageWidth) * kImageHeight * kImageChannels;
inline constexpr std::size_t kImagePoolSize = kImageSize * 3U;

inline constexpr std::string_view kShmNameMeta = "talos_ipc_meta";
inline constexpr std::string_view kShmNameImagePool = "talos_ipc_image_pool";

inline constexpr std::uint8_t kFlagNew = 0x80U;
inline constexpr std::uint8_t kIndexMask = 0x03U;

inline constexpr std::size_t kGroundTruthMaxTargets = 16U;
inline constexpr std::size_t kGroundTruthMaxRunes = 4U;

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kRadToDeg = 180.0 / kPi;

enum PoseIndex : std::uint8_t
{
  kPoseGimbal = 0,
  kPoseOdom = 1,
  kPoseMuzzle = 2,
  kPoseCamera = 3,
  kPoseChassisObservation = 4,
};

struct alignas(32) ImageMeta
{
  std::uint64_t seq;
  std::uint64_t timestamp_ns;
  std::uint32_t width;
  std::uint32_t height;
  std::uint8_t buffer_id;
  std::uint8_t format;  // 0=RGB8, 1=BGR8, 2=GRAY8
  std::uint8_t _pad[6];
};
static_assert(sizeof(ImageMeta) == 32, "ImageMeta layout mismatch");

struct alignas(64) PoseMeta
{
  std::uint64_t frame_seq;
  float position[3];
  float quaternion[4];  // [w, x, y, z]
  std::uint64_t timestamp_ns;
  std::uint8_t _pad[16];
};
static_assert(sizeof(PoseMeta) == 64, "PoseMeta layout mismatch");

struct alignas(32) GimbalCmd
{
  std::uint64_t timestamp_ns;
  float yaw_deg;
  float pitch_deg;
  float distance_m;
  std::uint8_t fire_advice;
  std::uint8_t _pad[11];
};
static_assert(sizeof(GimbalCmd) == 32, "GimbalCmd layout mismatch");

struct alignas(64) CameraInfo
{
  std::uint64_t timestamp_ns;
  double fx;
  double fy;
  double cx;
  double cy;
  double distortion[5];
  std::uint32_t width;
  std::uint32_t height;
  std::uint8_t _pad[24];
};
static_assert(sizeof(CameraInfo) == 128, "CameraInfo layout mismatch");

struct alignas(64) ChassisObservation
{
  std::uint64_t frame_seq;
  std::uint64_t timestamp_ns;
  float dt_s;
  float v_body[2];
  float wz_radps;
  float wheel_linear_mps[4];
  float wheel_angular_radps[4];
  float a_body[2];
  float alpha_z_radps2;
  float rpy_rad[3];
  float gyro_xyz_radps[3];
  float accel_xyz_mps2[3];
  std::uint8_t _pad[16];
};
static_assert(sizeof(ChassisObservation) == 128, "ChassisObservation layout mismatch");

struct alignas(32) GroundTruthTarget
{
  std::uint64_t frame_seq;
  std::uint64_t timestamp_ns;
  std::uint8_t team;
  std::uint8_t armor_label;
  std::uint8_t is_outpost;
  std::uint8_t _pad1;
  float position[3];
  float vyaw;
  float yaw;
  std::uint8_t _pad[24];
};
static_assert(sizeof(GroundTruthTarget) == 64, "GroundTruthTarget layout mismatch");

struct alignas(64) GroundTruthRune
{
  std::uint64_t frame_seq;
  std::uint64_t timestamp_ns;
  std::uint8_t team;
  std::uint8_t rune_mode;
  std::uint8_t mechanism_state;
  std::uint8_t _pad1;
  float r_center_odom[3];
  float radius;
  float current_angle;
  float v_roll;
  std::int32_t direction;
  float sin_amplitude;
  float sin_omega;
  float sin_phase;
  float sin_offset;
  float relative_time;
  std::int32_t blade_id;
  std::uint8_t target_activations[5];
  std::uint8_t _pad[20];
};
static_assert(sizeof(GroundTruthRune) == 128, "GroundTruthRune layout mismatch");

struct alignas(64) GroundTruthBatch
{
  std::uint64_t frame_seq;
  std::uint64_t timestamp_ns;
  std::uint32_t target_count;
  std::uint32_t rune_count;
  GroundTruthTarget targets[kGroundTruthMaxTargets];
  GroundTruthRune runes[kGroundTruthMaxRunes];
  std::uint8_t _pad[64];
};
static_assert(sizeof(GroundTruthBatch) == 1664, "GroundTruthBatch layout mismatch");

struct alignas(64) RuntimeState
{
  std::uint64_t timestamp_ns;
  std::uint8_t following;
  std::uint8_t _pad[55];
};
static_assert(sizeof(RuntimeState) == 64, "RuntimeState layout mismatch");

struct alignas(kCacheLineSize) ImageTripleBuffer
{
  alignas(kCacheLineSize) std::atomic<std::uint8_t> state{1};
  std::uint8_t write_idx{0};
  std::uint8_t read_idx{2};
  std::uint8_t _pad1[61];
  ImageMeta slots[3]{};
};
static_assert(sizeof(ImageTripleBuffer) == 192, "ImageTripleBuffer layout mismatch");

struct alignas(kCacheLineSize) PoseTripleBuffer
{
  alignas(kCacheLineSize) std::atomic<std::uint8_t> state{1};
  std::uint8_t write_idx{0};
  std::uint8_t read_idx{2};
  std::uint8_t _pad1[61];
  PoseMeta slots[3]{};
};
static_assert(sizeof(PoseTripleBuffer) == 256, "PoseTripleBuffer layout mismatch");

struct alignas(kCacheLineSize) GimbalTripleBuffer
{
  alignas(kCacheLineSize) std::atomic<std::uint8_t> state{1};
  std::uint8_t write_idx{0};
  std::uint8_t read_idx{2};
  std::uint8_t _pad1[61];
  GimbalCmd slots[3]{};
};
static_assert(sizeof(GimbalTripleBuffer) == 192, "GimbalTripleBuffer layout mismatch");

struct alignas(kCacheLineSize) ShmHeader
{
  std::uint32_t magic;
  std::uint32_t version;
  std::uint64_t created_ns;
  std::uint64_t heartbeat_ns;
  std::uint32_t image_width;
  std::uint32_t image_height;
  std::uint8_t _pad[32];
};
static_assert(sizeof(ShmHeader) == 64, "ShmHeader layout mismatch");

struct ShmMetaRegion
{
  ShmHeader header;
  ImageTripleBuffer image;
  PoseTripleBuffer poses[5];
  GimbalTripleBuffer gimbal_cmd;
  CameraInfo camera_info;
  ChassisObservation chassis_observation;
  GroundTruthBatch ground_truth;
  RuntimeState runtime_state;
};
static_assert(sizeof(ShmMetaRegion) == 3712, "ShmMetaRegion layout mismatch");
static_assert(offsetof(ShmMetaRegion, camera_info) == 1728, "camera_info offset mismatch");
static_assert(
  offsetof(ShmMetaRegion, chassis_observation) == 1856, "chassis_observation offset mismatch");
static_assert(offsetof(ShmMetaRegion, ground_truth) == 1984, "ground_truth offset mismatch");
static_assert(offsetof(ShmMetaRegion, runtime_state) == 3648, "runtime_state offset mismatch");

struct GimbalAnglesRad
{
  double yaw_rad = 0.0;       // ROS FLU CCW around +Z
  double pitch_up_rad = 0.0;  // Positive when muzzle points upward
};

struct SimFeedbackSnapshot
{
  io::MatchedGimbalPose matched_pose{};
  io::GimbalState gimbal_state{};
  GimbalAnglesRad angles{};
};

struct DaedalusCmdValues
{
  float yaw_deg = 0.0F;
  float pitch_deg = 0.0F;
  float distance_m = -1.0F;
  bool fire = false;
};

inline double wrap_angle_rad(double angle)
{
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle <= -kPi) angle += 2.0 * kPi;
  return angle;
}

inline Eigen::Quaterniond quaternion_from_pose(const PoseMeta & pose)
{
  Eigen::Quaterniond q(
    pose.quaternion[0], pose.quaternion[1], pose.quaternion[2], pose.quaternion[3]);
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
    return Eigen::Quaterniond::Identity();
  }
  return q.normalized();
}

// 从 Daedalus 发布的 ROS FLU 云台四元数提取水平偏航（CCW 为正）与仰角（抬头为正）。
inline GimbalAnglesRad gimbal_yaw_pitch_up_rad(const Eigen::Quaterniond & q_gimbal)
{
  const Eigen::Vector3d forward = q_gimbal.normalized() * Eigen::Vector3d::UnitX();
  const double yaw = std::atan2(forward.y(), forward.x());
  const double pitch_up = std::atan2(forward.z(), std::hypot(forward.x(), forward.y()));
  return {yaw, pitch_up};
}

// 把 Daedalus 同步云台姿态转换成 AimPipeline 所需的 MatchedGimbalPose 和 GimbalState。
// GimbalState.pitch 采用串口约定（抬头为正），与 AimPipeline::plan() 的符号翻转完全对齐。
class SimFeedbackEstimator
{
public:
  SimFeedbackSnapshot update(
    const Eigen::Quaterniond & q_gimbal_raw,
    std::chrono::steady_clock::time_point timestamp,
    float bullet_speed_mps,
    int robot_color = 1,
    std::uint64_t sim_timestamp_ns = 0)
  {
    const Eigen::Quaterniond q_norm =
      (q_gimbal_raw.coeffs().allFinite() && q_gimbal_raw.norm() >= 1e-6)
        ? q_gimbal_raw.normalized()
        : Eigen::Quaterniond::Identity();
    const auto angles = gimbal_yaw_pitch_up_rad(q_norm);

    if (prev_time_) {
      double dt = std::chrono::duration<double>(timestamp - *prev_time_).count();
      if (sim_timestamp_ns > 0 && prev_sim_timestamp_ns_ && *prev_sim_timestamp_ns_ > 0) {
        if (sim_timestamp_ns >= *prev_sim_timestamp_ns_) {
          dt = static_cast<double>(sim_timestamp_ns - *prev_sim_timestamp_ns_) * 1e-9;
        } else {
          dt = -1.0;
        }
      }
      if (dt >= 0.002 && dt <= 0.1) {
        constexpr double kVelocityFilterTauS = 0.02;
        const double alpha = -std::expm1(-dt / kVelocityFilterTauS);
        const double yaw_rate = wrap_angle_rad(angles.yaw_rad - prev_yaw_rad_) / dt;
        const double pitch_rate = (angles.pitch_up_rad - prev_pitch_up_rad_) / dt;
        if (std::isfinite(yaw_rate) && std::isfinite(pitch_rate)) {
          yaw_vel_ = velocity_valid_ ? yaw_vel_ + alpha * (yaw_rate - yaw_vel_) : yaw_rate;
          pitch_vel_ =
            velocity_valid_ ? pitch_vel_ + alpha * (pitch_rate - pitch_vel_) : pitch_rate;
          velocity_valid_ = true;
        } else {
          velocity_valid_ = false;
        }
        prev_time_ = timestamp;
        prev_sim_timestamp_ns_ = sim_timestamp_ns;
        prev_yaw_rad_ = angles.yaw_rad;
        prev_pitch_up_rad_ = angles.pitch_up_rad;
      } else if (dt > 0.1 || dt < 0.0) {
        yaw_vel_ = 0.0;
        pitch_vel_ = 0.0;
        velocity_valid_ = false;
        prev_time_ = timestamp;
        prev_sim_timestamp_ns_ = sim_timestamp_ns;
        prev_yaw_rad_ = angles.yaw_rad;
        prev_pitch_up_rad_ = angles.pitch_up_rad;
      }
    } else {
      yaw_vel_ = 0.0;
      pitch_vel_ = 0.0;
      velocity_valid_ = false;
      prev_time_ = timestamp;
      prev_sim_timestamp_ns_ = sim_timestamp_ns;
      prev_yaw_rad_ = angles.yaw_rad;
      prev_pitch_up_rad_ = angles.pitch_up_rad;
    }

    SimFeedbackSnapshot snapshot;
    snapshot.angles = angles;
    snapshot.matched_pose.q = q_norm;
    snapshot.matched_pose.before_at = timestamp;
    snapshot.matched_pose.after_at = timestamp;
    snapshot.matched_pose.bracket_ms = 0.0;

    snapshot.gimbal_state.yaw = static_cast<float>(angles.yaw_rad);
    snapshot.gimbal_state.pitch = static_cast<float>(angles.pitch_up_rad);
    snapshot.gimbal_state.yaw_vel = static_cast<float>(yaw_vel_);
    snapshot.gimbal_state.pitch_vel = static_cast<float>(pitch_vel_);
    snapshot.gimbal_state.velocity_valid = velocity_valid_;
    snapshot.gimbal_state.received_at = timestamp;
    snapshot.gimbal_state.bullet_speed = bullet_speed_mps;
    snapshot.gimbal_state.color = robot_color;
    return snapshot;
  }

  void reset()
  {
    prev_time_.reset();
    prev_sim_timestamp_ns_.reset();
    prev_yaw_rad_ = 0.0;
    prev_pitch_up_rad_ = 0.0;
    yaw_vel_ = 0.0;
    pitch_vel_ = 0.0;
    velocity_valid_ = false;
  }

private:
  std::optional<std::chrono::steady_clock::time_point> prev_time_;
  std::optional<std::uint64_t> prev_sim_timestamp_ns_;
  double prev_yaw_rad_ = 0.0;
  double prev_pitch_up_rad_ = 0.0;
  double yaw_vel_ = 0.0;
  double pitch_vel_ = 0.0;
  bool velocity_valid_ = false;
};

// 将 vision-d 的视觉指令（yaw CCW 为正，pitch 抬头为负）转换为 Daedalus Talos GimbalCmd。
// Daedalus 侧在 talos/plugin.rs:144 调用 from_solver_degrees(cmd.yaw_deg, -cmd.pitch_deg)，
// 因此 pitch_deg 同样使用抬头为负；无目标控制时下发 distance_m = -1.0 释放 PID 跟踪器。
inline DaedalusCmdValues to_daedalus_gimbal_cmd(
  const io::Command & command, double distance_m)
{
  if (!command.control || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)) {
    return {0.0F, 0.0F, -1.0F, false};
  }
  const float yaw_deg = static_cast<float>(command.yaw * kRadToDeg);
  const float pitch_deg = static_cast<float>(command.pitch * kRadToDeg);
  const float valid_distance =
    (std::isfinite(distance_m) && distance_m > 0.0) ? static_cast<float>(distance_m) : 1.0F;
  return {yaw_deg, pitch_deg, valid_distance, command.shoot};
}
}  // namespace talos_sim
}  // namespace io

#endif  // IO__TALOS_SIM__TALOS_SIM_PROTOCOL_HPP
