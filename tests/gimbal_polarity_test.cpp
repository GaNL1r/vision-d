#include "io/gimbal/gimbal.hpp"

#include <chrono>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

const std::string kCliKeys =
  "{help h usage ? |       | 输出命令行参数说明}"
  "{yaw-deg        | 10.0  | Yaw 测试幅值（度，默认 10）}"
  "{pitch-deg      | 5.0   | Pitch 测试幅值（度，默认 5）}"
  "{hold-s         | 2.0   | 每个测试阶段保持时间（秒，默认 2.0）}"
  "{@config-path   |       | yaml 配置文件路径}";

struct Step
{
  std::string label;
  double dyaw_deg;
  double dpitch_wire_deg;  // 串口右手系：+ 为低头，- 为抬头
  double hold_s;
};
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, kCliKeys);
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("@config-path");
  const double yaw_deg = std::abs(cli.get<double>("yaw-deg"));
  const double pitch_deg = std::abs(cli.get<double>("pitch-deg"));
  const double hold_s = std::max(0.5, cli.get<double>("hold-s"));

  tools::Exiter exiter;
  io::Gimbal gimbal(config_path);

  // 等待 200 ms 确保拿到最新 RX 姿态，并以当前姿态为安全零点，避免撞限位。
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto init_state = gimbal.state();
  const double yaw0_rad = init_state.yaw;
  // GimbalState::pitch 为抬头为正；串口 TX 为右手系（低头为正），故初始串口 pitch = -state.pitch。
  const double pitch0_wire_rad = -static_cast<double>(init_state.pitch);

  tools::logger()->info(
    "[PolarityTest] 初始姿态基准: yaw0={:+.2f} deg, pitch0(wire)={:+.2f} deg (RX state.pitch={:+.2f} deg)",
    yaw0_rad * kRadToDeg, pitch0_wire_rad * kRadToDeg, init_state.pitch * kRadToDeg);
  tools::logger()->info(
    "[PolarityTest] 本测试全程不开火(fire=0)，按 Ctrl+C 可随时释放控制。");

  const std::vector<Step> steps = {
    {"回初始位 (0, 0)", 0.0, 0.0, 1.5},
    {"Yaw +" + std::to_string(static_cast<int>(std::round(yaw_deg))) + "° (预期: 向左转)", yaw_deg, 0.0, hold_s},
    {"Yaw -" + std::to_string(static_cast<int>(std::round(yaw_deg))) + "° (预期: 向右转)", -yaw_deg, 0.0, hold_s},
    {"回初始位 (0, 0)", 0.0, 0.0, 1.5},
    {"Pitch +" + std::to_string(static_cast<int>(std::round(pitch_deg))) + "° [串口发+] (预期: 低头)", 0.0, pitch_deg, hold_s},
    {"Pitch -" + std::to_string(static_cast<int>(std::round(pitch_deg))) + "° [串口发-] (预期: 抬头)", 0.0, -pitch_deg, hold_s},
    {"回初始位 (0, 0)", 0.0, 0.0, 1.5},
  };

  for (const auto & step : steps) {
    if (exiter.exit()) break;
    const float tx_yaw = static_cast<float>(yaw0_rad + step.dyaw_deg * kDegToRad);
    const float tx_pitch = static_cast<float>(pitch0_wire_rad + step.dpitch_wire_deg * kDegToRad);

    tools::logger()->info(
      "[PolarityTest] >>> {} | TX yaw={:+.2f}°, TX pitch(wire)={:+.2f}°",
      step.label, tx_yaw * kRadToDeg, tx_pitch * kRadToDeg);

    const auto step_start = std::chrono::steady_clock::now();
    auto last_print = step_start;
    while (!exiter.exit()) {
      const auto now = std::chrono::steady_clock::now();
      const double elapsed_s = std::chrono::duration<double>(now - step_start).count();
      if (elapsed_s >= step.hold_s) break;

      gimbal.send(true, false, tx_yaw, 0.0F, 0.0F, tx_pitch, 0.0F, 0.0F);

      if (std::chrono::duration<double>(now - last_print).count() >= 0.4) {
        const auto s = gimbal.state();
        const double rx_dyaw = (s.yaw - yaw0_rad) * kRadToDeg;
        const double rx_dpitch_wire = (-static_cast<double>(s.pitch) - pitch0_wire_rad) * kRadToDeg;
        tools::logger()->info(
          "    t={:.1f}s | RX Δyaw={:+.2f}° (TX {:+.1f}°), RX Δpitch_wire={:+.2f}° (TX {:+.1f}°)",
          elapsed_s, rx_dyaw, step.dyaw_deg, rx_dpitch_wire, step.dpitch_wire_deg);
        last_print = now;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // 释放控制
  gimbal.send(false, false, static_cast<float>(yaw0_rad), 0.0F, 0.0F,
              static_cast<float>(pitch0_wire_rad), 0.0F, 0.0F);
  tools::logger()->info("[PolarityTest] 测试结束，已释放控制 (control=0, fire=0)。");
  return 0;
}
