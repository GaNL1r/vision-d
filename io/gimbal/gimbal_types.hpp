#ifndef IO__GIMBAL_TYPES_HPP
#define IO__GIMBAL_TYPES_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>

namespace io
{
// 云台固件模式的上位机视图；AUTO_AIM 才允许扫动命令。
enum class GimbalMode
{
    IDLE,        // 空闲
    AUTO_AIM,    // 自瞄
    SMALL_BUFF,  // 小符
    BIG_BUFF     // 大符
};

// 最近完整 RX 反馈；速度为主机差分估计值，单位 rad/s。
struct GimbalState
{
    float yaw = 0.0F;
    // 串口协议没有角速度；这里是按主机接收时刻差分并低通后的估计值，单位 rad/s。
    float yaw_vel = 0.0F;
    float pitch = 0.0F;
    float pitch_vel = 0.0F;
    bool velocity_valid = false;
    std::chrono::steady_clock::time_point received_at{};
    float bullet_speed = 0.0F;
    uint16_t bullet_count = 0;
    int color = 1;
};

// 串口实际写入或完整解析后的只读事件；角度统一用度，时间为主机 steady_clock。
struct GimbalWireEvent
{
    enum class Kind { TX_TARGET, RX_FEEDBACK };
    Kind kind;
    std::chrono::steady_clock::time_point time;
    float yaw_deg = 0.0F;
    float pitch_deg = 0.0F;
    float roll_deg = 0.0F;
    float bullet_speed_mps = 0.0F;
    int fire_flag = 0;
    float yaw_vel_deg_s = 0.0F;
    float pitch_vel_deg_s = 0.0F;
    float yaw_acc_deg_s2 = 0.0F;
    float pitch_acc_deg_s2 = 0.0F;
    int mode = 0;
    int robot_id = 0;
    int color = 0;  // 保留历史 JSONL 字段名，值与 robot_id 相同。
    std::chrono::steady_clock::time_point read_started_at{};
    std::size_t batch_index = 0;
    std::size_t batch_frames = 1;
};

}  // namespace io

#endif  // IO__GIMBAL_TYPES_HPP
