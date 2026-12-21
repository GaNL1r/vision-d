#include "tasks/auto_aim/debug/debug_view.hpp"

#include <fmt/core.h>
#include <opencv2/imgproc.hpp>

#include "tools/img_tools.hpp"

namespace auto_aim
{
cv::Mat render_debug_view(
    const cv::Mat & image,
    std::uint64_t frame_sequence,
    const std::list<auto_aim::Armor> & armors,
    const std::list<auto_aim::Target> & targets,
    const auto_aim::Solver & solver,
    const auto_aim::AimPoint & debug_aim_point,
    bool aimer_called,
    const std::string & tracker_state,
    const io::Command & command)
{
    auto debug_image = image.clone();
    for (const auto & armor : armors) {
        tools::draw_points(debug_image, armor.points, {0, 255, 255});
    }
    for (const auto & target : targets) {
        const auto predicted_armors = target.armor_xyza_list();
        for (std::size_t id = 0; id < predicted_armors.size(); ++id) {
            // 预览与 UVL 关联使用同一完整姿态，避免绿色框误导几何诊断。
            const auto points = solver.reproject_armor_pose(
                predicted_armors[id].head(3),
                target.armor_rotation_matrix(static_cast<int>(id)),
                target.armor_type);
            tools::draw_points(debug_image, points, {0, 255, 0});
        }
    }
    if (aimer_called && debug_aim_point.valid && !targets.empty()) {
        const auto & target = targets.front();
        const auto & point = debug_aim_point.xyza;
        const auto points = solver.reproject_armor(
            point.head(3), point[3], target.armor_type, target.name);
        tools::draw_points(debug_image, points, {0, 0, 255});
    }
    tools::draw_text(
        debug_image,
        fmt::format(
            "Tracker: {}  frame: {}  control: {}  fire: {}",
            tracker_state, frame_sequence, command.control, command.shoot),
        {10, 30});
    cv::resize(debug_image, debug_image, {}, 0.5, 0.5);
    return debug_image;
}

cv::Mat render_debug_view(
    const cv::Mat & image,
    std::uint64_t frame_sequence,
    const std::list<auto_aim::Armor> & armors,
    const std::list<auto_aim::Target> & targets,
    const auto_aim::Solver & solver,
    const auto_aim::Aimer & aimer,
    bool aimer_called,
    const std::string & tracker_state,
    const io::Command & command)
{
    return render_debug_view(
        image, frame_sequence, armors, targets, solver, aimer.debug_aim_point,
        aimer_called, tracker_state, command);
}
}  // namespace auto_aim
