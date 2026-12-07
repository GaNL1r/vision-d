#ifndef IO__TALOS_SIM__TALOS_SIM_CLIENT_HPP
#define IO__TALOS_SIM__TALOS_SIM_CLIENT_HPP

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "io/talos_sim/talos_sim_protocol.hpp"

namespace io
{
namespace talos_sim
{
template <typename BufferType, typename SlotType>
class TripleBufferOps
{
public:
  explicit TripleBufferOps(BufferType * buf) : buf_(buf) {}

  SlotType & borrow_mut() noexcept { return buf_->slots[buf_->write_idx]; }

  void publish() noexcept
  {
    const auto old = buf_->state.exchange(
      static_cast<std::uint8_t>(buf_->write_idx | kFlagNew), std::memory_order_acq_rel);
    buf_->write_idx = static_cast<std::uint8_t>(old & kIndexMask);
  }

  std::optional<const SlotType *> borrow() noexcept
  {
    auto expected = buf_->state.load(std::memory_order_acquire);
    if ((expected & kFlagNew) == 0U) return std::nullopt;

    auto ready_idx = static_cast<std::uint8_t>(expected & kIndexMask);
    if (auto desired = buf_->read_idx; !buf_->state.compare_exchange_strong(
          expected, desired, std::memory_order_acq_rel, std::memory_order_acquire)) {
      if ((expected & kFlagNew) == 0U) return std::nullopt;
      ready_idx = static_cast<std::uint8_t>(expected & kIndexMask);
      desired = buf_->read_idx;
      if (!buf_->state.compare_exchange_strong(
            expected, desired, std::memory_order_acq_rel, std::memory_order_relaxed)) {
        return std::nullopt;
      }
    }

    buf_->read_idx = ready_idx;
    return &buf_->slots[ready_idx];
  }

  const SlotType & current() const noexcept { return buf_->slots[buf_->read_idx]; }

private:
  BufferType * buf_;
};

class MmapRegion
{
public:
  MmapRegion() = default;
  ~MmapRegion() { release(); }

  MmapRegion(MmapRegion && other) noexcept
  : data_(other.data_), size_(other.size_), fd_(other.fd_)
  {
    other.data_ = nullptr;
    other.size_ = 0;
    other.fd_ = -1;
  }

  MmapRegion & operator=(MmapRegion && other) noexcept
  {
    if (this != &other) {
      release();
      data_ = other.data_;
      size_ = other.size_;
      fd_ = other.fd_;
      other.data_ = nullptr;
      other.size_ = 0;
      other.fd_ = -1;
    }
    return *this;
  }

  MmapRegion(const MmapRegion &) = delete;
  MmapRegion & operator=(const MmapRegion &) = delete;

  static std::optional<MmapRegion> open(
    std::string_view name, std::size_t expected_size, std::string * error_out)
  {
    if (!name.empty() && name.front() == '/') name.remove_prefix(1);
    const auto path = std::filesystem::path("/tmp") / std::string(name);
    if (!std::filesystem::exists(path)) {
      if (error_out) *error_out = "shm file not found: " + path.string();
      return std::nullopt;
    }

    const int fd = ::open(path.c_str(), O_RDWR, 0);
    if (fd < 0) {
      if (error_out) *error_out = "failed to open shm file: " + path.string();
      return std::nullopt;
    }

    struct stat st{};
    if (::fstat(fd, &st) < 0 || static_cast<std::size_t>(st.st_size) < expected_size) {
      ::close(fd);
      if (error_out) *error_out = "shm file size too small: " + path.string();
      return std::nullopt;
    }

    void * ptr = ::mmap(nullptr, expected_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (ptr == MAP_FAILED) {
      ::close(fd);
      if (error_out) *error_out = "mmap failed: " + path.string();
      return std::nullopt;
    }

    return MmapRegion(ptr, expected_size, fd);
  }

  template <typename T>
  T * as() noexcept
  {
    return static_cast<T *>(data_);
  }

  std::uint8_t * bytes() noexcept { return static_cast<std::uint8_t *>(data_); }

private:
  MmapRegion(void * data, std::size_t size, int fd) : data_(data), size_(size), fd_(fd) {}

  void release() noexcept
  {
    if (data_ != nullptr && data_ != MAP_FAILED) {
      ::munmap(data_, size_);
    }
    if (fd_ >= 0) {
      ::close(fd_);
    }
    data_ = nullptr;
    size_ = 0;
    fd_ = -1;
  }

  void * data_ = nullptr;
  std::size_t size_ = 0;
  int fd_ = -1;
};

struct SyncedSimFrame
{
  cv::Mat bgr;
  std::uint64_t seq = 0;
  std::uint64_t sim_timestamp_ns = 0;
  std::chrono::steady_clock::time_point received_at{};
  PoseMeta gimbal{};
  PoseMeta odom{};
  PoseMeta muzzle{};
  PoseMeta camera{};
  GroundTruthBatch ground_truth{};
  bool has_ground_truth = false;
  bool auto_aim_enabled = false;
};

class TalosSimClient
{
public:
  static std::optional<TalosSimClient> connect(std::string * error_out = nullptr)
  {
    auto meta_region = MmapRegion::open(kShmNameMeta, sizeof(ShmMetaRegion), error_out);
    if (!meta_region) return std::nullopt;

    auto pool_region = MmapRegion::open(kShmNameImagePool, kImagePoolSize, error_out);
    if (!pool_region) return std::nullopt;

    auto * meta = meta_region->as<ShmMetaRegion>();
    if (meta->header.magic != kShmMagic || meta->header.version != kShmVersion) {
      if (error_out) *error_out = "talos shm magic/version mismatch";
      return std::nullopt;
    }

    return TalosSimClient(std::move(*meta_region), std::move(*pool_region));
  }

  CameraInfo camera_info() const noexcept { return meta_->camera_info; }

  bool is_producer_alive(std::uint64_t timeout_ns = 1500000000ULL) const noexcept
  {
    const auto now = now_system_ns();
    const auto hb = meta_->header.heartbeat_ns;
    return hb != 0 && now >= hb && (now - hb) < timeout_ns;
  }

  // 按 Daedalus 同步握手协议一次性消费 image 与 0..=3 号位姿通道，
  // 保证生产者立即释放下一帧且图像与云台姿态严格同帧对齐。
  std::optional<SyncedSimFrame> recv_synchronized_frame()
  {
    TripleBufferOps<ImageTripleBuffer, ImageMeta> img_ops(&meta_->image);
    const auto img_slot = img_ops.borrow();
    if (!img_slot) return std::nullopt;

    const ImageMeta img_meta = **img_slot;
    const auto borrow_pose = [&](PoseIndex idx) -> PoseMeta {
      TripleBufferOps<PoseTripleBuffer, PoseMeta> ops(&meta_->poses[idx]);
      if (const auto slot = ops.borrow()) return **slot;
      return ops.current();
    };

    SyncedSimFrame frame;
    frame.seq = img_meta.seq;
    frame.sim_timestamp_ns = img_meta.timestamp_ns;
    frame.received_at = std::chrono::steady_clock::now();
    if (last_received_at_ && frame.received_at <= *last_received_at_) {
      frame.received_at = *last_received_at_ + std::chrono::microseconds(1);
    }
    last_received_at_ = frame.received_at;

    frame.gimbal = borrow_pose(kPoseGimbal);
    frame.odom = borrow_pose(kPoseOdom);
    frame.muzzle = borrow_pose(kPoseMuzzle);
    frame.camera = borrow_pose(kPoseCamera);

    if (img_meta.buffer_id < 3U && img_meta.width > 0U && img_meta.height > 0U) {
      std::uint8_t * ptr =
        image_pool_ + static_cast<std::size_t>(img_meta.buffer_id) * kImageSize;
      if (img_meta.format == 0U) {
        const cv::Mat rgb(
          static_cast<int>(img_meta.height), static_cast<int>(img_meta.width), CV_8UC3, ptr);
        cv::cvtColor(rgb, frame.bgr, cv::COLOR_RGB2BGR);
      } else if (img_meta.format == 1U) {
        const cv::Mat bgr(
          static_cast<int>(img_meta.height), static_cast<int>(img_meta.width), CV_8UC3, ptr);
        bgr.copyTo(frame.bgr);
      } else {
        const cv::Mat gray(
          static_cast<int>(img_meta.height), static_cast<int>(img_meta.width), CV_8UC1, ptr);
        cv::cvtColor(gray, frame.bgr, cv::COLOR_GRAY2BGR);
      }
    }

    const auto & gt = meta_->ground_truth;
    if (gt.timestamp_ns != 0U) {
      frame.ground_truth = gt;
      frame.has_ground_truth = true;
    }
    if (meta_->runtime_state.timestamp_ns != 0U) {
      frame.auto_aim_enabled = (meta_->runtime_state.following != 0U);
    }

    return frame;
  }

  void send_gimbal_cmd(const DaedalusCmdValues & cmd_in) const
  {
    TripleBufferOps<GimbalTripleBuffer, GimbalCmd> ops(&meta_->gimbal_cmd);
    auto & cmd = ops.borrow_mut();
    cmd.timestamp_ns = now_steady_ns();
    cmd.yaw_deg = cmd_in.yaw_deg;
    cmd.pitch_deg = cmd_in.pitch_deg;
    cmd.distance_m = cmd_in.distance_m;
    cmd.fire_advice = cmd_in.fire ? 1U : 0U;
    ops.publish();
  }

private:
  TalosSimClient(MmapRegion meta_region, MmapRegion pool_region)
  : meta_region_(std::move(meta_region)),
    pool_region_(std::move(pool_region)),
    meta_(meta_region_.as<ShmMetaRegion>()),
    image_pool_(pool_region_.bytes())
  {
  }

  static std::uint64_t now_system_ns() noexcept
  {
    return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch())
        .count());
  }

  static std::uint64_t now_steady_ns() noexcept
  {
    return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch())
        .count());
  }

  MmapRegion meta_region_;
  MmapRegion pool_region_;
  ShmMetaRegion * meta_ = nullptr;
  std::uint8_t * image_pool_ = nullptr;
  std::optional<std::chrono::steady_clock::time_point> last_received_at_;
};
}  // namespace talos_sim
}  // namespace io

#endif  // IO__TALOS_SIM__TALOS_SIM_CLIENT_HPP
