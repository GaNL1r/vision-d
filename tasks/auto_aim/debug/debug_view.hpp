#ifndef AUTO_AIM__DEBUG_VIEW_HPP
#define AUTO_AIM__DEBUG_VIEW_HPP

#include <cstdint>
#include <list>
#include <opencv2/core/mat.hpp>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
// 只生成调试图像；窗口生命周期和键盘退出仍由应用入口管理。
cv::Mat render_debug_view(
    const cv::Mat & image,
    std::uint64_t frame_sequence,
    const std::list<auto_aim::Armor> & armors,
    const std::list<auto_aim::Target> & targets,
    const auto_aim::Solver & solver,
    const auto_aim::AimPoint & debug_aim_point,
    bool aimer_called,
    const std::string & tracker_state,
    const io::Command & command);

cv::Mat render_debug_view(
    const cv::Mat & image,
    std::uint64_t frame_sequence,
    const std::list<auto_aim::Armor> & armors,
    const std::list<auto_aim::Target> & targets,
    const auto_aim::Solver & solver,
    const auto_aim::Aimer & aimer,
    bool aimer_called,
    const std::string & tracker_state,
    const io::Command & command);
}  // namespace auto_aim

#endif  // AUTO_AIM__DEBUG_VIEW_HPP
