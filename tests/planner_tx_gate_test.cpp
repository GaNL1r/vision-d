#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"

namespace
{
constexpr double kRadPerDegree = 3.14159265358979323846 / 180.0;

void require(bool condition, const char * message)
{
    if (!condition) throw std::runtime_error(message);
}

double degrees(double radians)
{
    return radians / kRadPerDegree;
}

auto_aim::Plan prepare(
    auto_aim::Planner & planner, int elapsed_ms, double yaw_deg,
    int armor_id = 0, std::uint64_t generation = 1,
    const auto_aim::SwitchPreview * preview = nullptr,
    int preview_origin_ms = 0)
{
    auto_aim::Plan plan{};
    plan.control = true;
    plan.fire = true;
    plan.diagnostic_valid = true;
    plan.yaw = static_cast<float>(yaw_deg * kRadPerDegree);
    plan.yaw_vel = 0.0F;
    plan.command_target_yaw_vel = 0.0F;
    // 使用确定性时钟验证按实际 dt 推进的 TX 状态，避免依赖真实调度与相机。
    const auto timestamp = std::chrono::steady_clock::time_point{} +
        std::chrono::milliseconds(elapsed_ms);
    planner.prepare_tx_yaw(
        plan, generation, armor_id, timestamp, preview,
        std::chrono::steady_clock::time_point{} +
            std::chrono::milliseconds(preview_origin_ms));
    return plan;
}

void test_single_frame_and_continuous_follow()
{
    auto_aim::Planner planner("configs/sentry_srm.yaml");
    require(prepare(planner, 0, 0.0).tx_yaw_valid, "initial TX yaw must be valid");

    const auto spike = prepare(planner, 10, 1.0);
    require(spike.tx_yaw_spike_suppressed, "isolated spike must be rejected");
    require(!spike.fire, "isolated spike must close fire gate");
    require(std::abs(degrees(spike.tx_yaw)) < 1e-4, "isolated spike must not move TX yaw");

    const auto recovery = prepare(planner, 20, 0.0);
    require(!recovery.tx_yaw_spike_suppressed, "return to baseline must clear spike state");

    require(prepare(planner, 30, 1.0).tx_yaw_spike_suppressed,
        "first sample of new trend must remain protected");
    const auto second = prepare(planner, 40, 1.1);
    require(!second.tx_yaw_spike_suppressed, "second consistent sample must confirm trend");
    require(std::abs(degrees(second.tx_yaw) - 0.35) < 1e-3,
        "confirmed trend must follow at 35 degrees per second");
    require(!second.fire, "TX angle far from raw aim must still block fire");

    const auto third = prepare(planner, 50, 1.2);
    require(std::abs(degrees(third.tx_yaw - second.tx_yaw) - 0.35) < 1e-3,
        "continued trend must obey dt rate limit");

    const auto switched = prepare(planner, 60, 4.0, 1);
    require(switched.tx_armor_switch && switched.tx_cross_board_follow,
        "same-generation armor switch must retain TX continuity");
    require(switched.tx_timeline_phase == 2,
        "switch without preview must start a timed settling segment");
    require(std::abs(switched.tx_mpc_acceleration_rad_s2) <= 50.001,
        "switch without preview must obey the TX acceleration limit");
    require(!switched.fire, "cross-board TX error must close the fire gate");

    const auto gap = prepare(planner, 260, 5.0, 1);
    require(!gap.tx_yaw_spike_suppressed, "long frame gap must reset spike history");
    require(std::abs(degrees(gap.tx_yaw) - 5.0) < 1e-3,
        "long frame gap must reinitialize TX yaw");

    const auto regenerated = prepare(planner, 270, 6.0, 1, 2);
    require(!regenerated.tx_yaw_spike_suppressed, "new target generation must reset history");
}

void test_committed_preview_crosses_armor_switch()
{
    auto_aim::Planner planner("configs/sentry_srm.yaml");
    auto_aim::SwitchPreview preview{};
    preview.valid = true;
    preview.switch_step = 5;
    preview.switch_id = 1;
    for (int index = 0; index < auto_aim::HORIZON; ++index) {
        preview.armor_id[static_cast<std::size_t>(index)] = index < 5 ? 0 : 1;
        preview.yaw_rad[static_cast<std::size_t>(index)] =
            std::min(40.0, 0.4 * index) * kRadPerDegree;
    }

    prepare(planner, 0, 0.0, 0, 1, &preview);
    prepare(planner, 10, 0.0, 0, 1, &preview);
    const auto before = prepare(planner, 20, 0.0, 0, 1, &preview);
    require(before.tx_switch_preview_active,
        "two matching forecasts must commit the MPC switch trajectory");
    require(before.tx_timeline_phase == 1,
        "committed trajectory must enter the switching phase");
    require(before.tx_mpc_action_finite,
        "committed switch preview must produce a finite MPC action");
    require(std::abs(before.tx_mpc_acceleration_rad_s2) <= 50.001,
        "MPC preview acceleration must respect the configured yaw acceleration limit");
    require(degrees(before.tx_yaw) > 0.0,
        "committed preview must start the crossing before the armor ID changes");

    const auto during_preview = prepare(planner, 30, 0.0, 0, 1, &preview);
    require(std::abs(degrees(during_preview.tx_step_yaw_rad)) / 0.01 > 35.0,
        "MPC preview must be able to exceed the former 35 degree/s cap");
    require(std::abs(during_preview.tx_mpc_acceleration_rad_s2) <= 50.001,
        "MPC preview acceleration must remain bounded without a speed cap");

    const auto after = prepare(planner, 40, 4.0, 1, 1);
    require(after.tx_armor_switch && after.tx_cross_board_follow,
        "first new-armor TX must keep a continuous MPC handoff");
    require(after.tx_timeline_phase == 2,
        "observed armor switch must hand off from preview to current-board settling");
    require(std::abs(after.tx_mpc_acceleration_rad_s2) <= 50.001,
        "preview handoff must obey the TX acceleration limit");
    require(std::abs(degrees(after.tx_yaw) - 4.0) > 0.172,
        "first new-armor TX must not jump directly to raw yaw");
    require(!after.fire, "new armor cannot fire until TX reaches its aim gate");

    const auto handoff = prepare(planner, 90, 4.0, 1, 1);
    require(handoff.tx_cross_board_follow && handoff.tx_timeline_phase != 0,
        "actual armor switch must remain on the MPC trajectory through handoff");
    require(std::abs(handoff.tx_mpc_acceleration_rad_s2) <= 50.001,
        "continued timed trajectory must obey the TX acceleration limit");
    require(!handoff.fire, "cross-board trajectory cannot fire while out of the aim gate");
    auto aligned = handoff;
    for (int elapsed_ms = 100; elapsed_ms <= 600; elapsed_ms += 10) {
        aligned = prepare(planner, elapsed_ms, 4.0, 1, 1);
        if (aligned.tx_to_raw_error_rad < 0.003 && aligned.fire) break;
    }
    require(aligned.tx_to_raw_error_rad < 0.003 && aligned.fire,
        "new armor may fire only after the continuous settling segment reaches its target");
}

// 固定时钟与板号序列，分别验证扩大窗口、锚定过渡及速度权重只在离线选项生效。
void test_offline_replay_variants()
{
    auto_aim::SwitchPreview preview{};
    preview.valid = true;
    preview.switch_step = 12;
    preview.switch_id = 1;
    for (int index = 0; index < auto_aim::HORIZON; ++index) {
        preview.armor_id[static_cast<std::size_t>(index)] = index < 12 ? 0 : 1;
        preview.yaw_rad[static_cast<std::size_t>(index)] =
            index < 12 ? 0.0 : 5.0 * kRadPerDegree;
        preview.yaw_vel_rad_s[static_cast<std::size_t>(index)] = 0.0;
    }

    auto_aim::TxReplayOptions original_options;
    original_options.preview_window_steps = 10;
    auto_aim::Planner original("configs/sentry_srm.yaml", original_options);
    prepare(original, 0, 0.0, 0, 1, &preview);
    prepare(original, 10, 0.0, 0, 1, &preview);
    require(prepare(original, 20, 0.0, 0, 1, &preview).tx_timeline_phase == 0,
        "A must retain the 100 ms preview window");

    auto_aim::SwitchPreview configured_preview = preview;
    configured_preview.switch_step = 8;
    for (int index = 0; index < auto_aim::HORIZON; ++index) {
        configured_preview.armor_id[static_cast<std::size_t>(index)] =
            index < 8 ? 0 : 1;
        configured_preview.yaw_rad[static_cast<std::size_t>(index)] =
            index < 8 ? 0.0 : 5.0 * kRadPerDegree;
    }
    auto_aim::Planner configured("configs/sentry_srm.yaml");
    prepare(configured, 0, 0.0, 0, 1, &configured_preview);
    prepare(configured, 10, 0.0, 0, 1, &configured_preview);
    require(prepare(configured, 20, 0.0, 0, 1, &configured_preview)
          .tx_timeline_phase == 1,
        "the configured eight-step preview must commit");

    auto_aim::SwitchPreview early_preview = preview;
    early_preview.switch_step = 5;
    for (int index = 0; index < auto_aim::HORIZON; ++index) {
        early_preview.armor_id[static_cast<std::size_t>(index)] =
            index < 5 ? 0 : 1;
        early_preview.yaw_rad[static_cast<std::size_t>(index)] =
            index < 5 ? 0.0 : 5.0 * kRadPerDegree;
    }
    auto_aim::TxReplayOptions five_step_options;
    five_step_options.preview_window_steps = 5;
    auto_aim::Planner five_step("configs/sentry_srm.yaml", five_step_options);
    prepare(five_step, 0, 0.0, 0, 1, &early_preview);
    prepare(five_step, 10, 0.0, 0, 1, &early_preview);
    require(prepare(five_step, 20, 0.0, 0, 1, &early_preview).tx_timeline_phase == 1,
        "a five-step timing option must commit a five-step preview");

    auto_aim::TxReplayOptions b_options;
    b_options.preview_window_steps = 14;
    b_options.yaw_velocity_weight = 0.0;
    auto_aim::Planner wider("configs/sentry_srm.yaml", b_options);
    prepare(wider, 0, 0.0, 0, 1, &preview);
    prepare(wider, 10, 0.0, 0, 1, &preview);
    const auto b = prepare(wider, 20, 0.0, 0, 1, &preview);
    require(b.tx_timeline_phase == 1 && !b.tx_blend_active,
        "B must commit the wider preview without blending");

    b_options.blend_duration_ms = 120.0;
    auto_aim::Planner blended("configs/sentry_srm.yaml", b_options);
    prepare(blended, 0, 0.0, 0, 1, &preview);
    prepare(blended, 10, 0.0, 0, 1, &preview);
    const auto c = prepare(blended, 20, 0.0, 0, 1, &preview);
    require(c.tx_timeline_phase == 1 && c.tx_blend_active,
        "C must enter the anchored blend");
    require(std::abs(degrees(c.tx_reference_yaw_rad)) < 1e-6,
        "C reference must start from the confirmed TX angle");
    require(std::abs(c.tx_blend_duration_ms - 90.0) < 1e-6,
        "C must shorten the actual blend to the available preview time");
    require(prepare(blended, 30, 0.0, 0, 1, &preview).tx_blend_active,
        "C must retain the frozen reference after confirmation");

    b_options.yaw_velocity_weight = 5000.0;
    auto_aim::Planner weighted("configs/sentry_srm.yaml", b_options);
    prepare(weighted, 0, 0.0, 0, 1, &preview);
    prepare(weighted, 10, 0.0, 0, 1, &preview);
    const auto d = prepare(weighted, 20, 0.0, 0, 1, &preview);
    require(d.tx_blend_active && d.tx_mpc_action_finite,
        "D must keep the same blend with a finite weighted TX action");
}

void test_planner_solver_layout_modes()
{
    auto_aim::Planner three_solver("configs/sentry_srm.yaml");
    require(three_solver.mode() == auto_aim::PlannerMode::three_solver,
        "the default Planner layout must remain three_solver");
    require(three_solver.has_main_yaw_solver() &&
            three_solver.has_tx_yaw_solver() && three_solver.has_pitch_solver(),
        "three_solver must allocate all three MPC solvers");

    auto_aim::Planner tx_pitch_only(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    require(tx_pitch_only.mode() == auto_aim::PlannerMode::tx_pitch_only,
        "the explicit two-solver layout must be retained");
    require(!tx_pitch_only.has_main_yaw_solver() &&
            tx_pitch_only.has_tx_yaw_solver() && tx_pitch_only.has_pitch_solver(),
        "tx_pitch_only must allocate only TX Yaw and Pitch solvers");

    bool legacy_config_rejected = false;
    try {
        auto_aim::Planner invalid(
            "configs/sentry.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    } catch (const std::invalid_argument &) {
        legacy_config_rejected = true;
    }
    require(legacy_config_rejected,
        "tx_pitch_only must reject configs without switch-preview TX MPC");

    bool yaw_trace_rejected = false;
    try {
        tx_pitch_only.set_main_mpc_iteration_trace_enabled(true);
    } catch (const std::logic_error &) {
        yaw_trace_rejected = true;
    }
    require(yaw_trace_rejected,
        "main Yaw tracing must report that its solver is absent");
}

void test_opposite_direction_and_legacy_config()
{
    auto_aim::Planner follow("configs/sentry_srm.yaml");
    prepare(follow, 0, 0.0);
    require(prepare(follow, 10, 1.0).tx_yaw_spike_suppressed,
        "first positive spike must be rejected");
    require(prepare(follow, 20, -1.0).tx_yaw_spike_suppressed,
        "opposite spike must not confirm previous direction");
    const auto negative = prepare(follow, 30, -1.1);
    require(!negative.tx_yaw_spike_suppressed,
        "second consistent negative sample must confirm new trend");
    require(std::abs(degrees(negative.tx_yaw) + 0.35) < 1e-3,
        "negative trend must use the same rate limit");

    auto_aim::Planner legacy("configs/sentry.yaml");
    prepare(legacy, 0, 0.0);
    require(prepare(legacy, 10, 1.0).tx_yaw_spike_suppressed,
        "legacy first spike must be suppressed");
    require(prepare(legacy, 20, 1.1).tx_yaw_spike_suppressed,
        "legacy second spike must be suppressed");
    const auto legacy_third = prepare(legacy, 30, 1.2);
    require(legacy_third.tx_yaw_spike_suppressed,
        "legacy confirmed trend must preserve old fire gate");
    require(std::abs(degrees(legacy_third.tx_yaw) - 0.15) < 1e-3,
        "legacy recovery step must remain 0.15 degrees per frame");
}

void test_settling_velocity_gate_and_reversal_no_runaway()
{
    auto_aim::Planner planner(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);

    auto step_target = [&](int elapsed_ms, double yaw_deg, double vel_deg_s, int armor_id) {
        auto_aim::Plan plan{};
        plan.control = true;
        plan.fire = true;
        plan.diagnostic_valid = true;
        plan.command_target_yaw = static_cast<float>(yaw_deg * kRadPerDegree);
        plan.command_target_yaw_vel = static_cast<float>(vel_deg_s * kRadPerDegree);
        plan.command_target_yaw_reference_valid = true;
        plan.command_target_pitch = 0.0F;
        plan.command_target_pitch_vel = 0.0F;
        plan.command_target_pitch_acc = 0.0F;
        plan.pitch = 0.0F;
        plan.pitch_vel = 0.0F;
        plan.pitch_acc = 0.0F;
        plan.pitch_solver_status = 0;
        plan.planner_target_armor_id = armor_id;

        const auto now = std::chrono::steady_clock::time_point{} +
            std::chrono::milliseconds(elapsed_ms);
        const auto_aim::PlannerState feedback{yaw_deg * kRadPerDegree, 0.0, 0.0, 0.0};
        planner.prepare_control_yaw(plan, 1, armor_id, feedback, now, nullptr, now);
        return plan;
    };

    // 1. 模拟 60~80 Hz 下近距离小陀螺换板（+11 deg 阶跃到以 -35 deg/s 反向移动的新板），
    //    验证 settling 不会在高速穿越 fire_thresh_ 时提前切入直跟导致飞车。
    step_target(0, 88.0, -15.0, 0);
    step_target(13, 87.8, -15.0, 0);
    double target_yaw_deg = 99.5;
    constexpr double kMovingVelDegS = -35.0;
    bool settled = false;
    double max_overshoot_deg = 0.0;
    for (int step = 1; step <= 45; ++step) {
        const int t_ms = 13 + step * 13;
        target_yaw_deg += kMovingVelDegS * 0.013;
        const auto plan = step_target(t_ms, target_yaw_deg, kMovingVelDegS, 1);
        const double tx_deg = degrees(plan.tx_yaw);
        if (tx_deg > target_yaw_deg) {
            max_overshoot_deg = std::max(max_overshoot_deg, tx_deg - target_yaw_deg);
        }
        if (plan.tx_timeline_phase == 0 && plan.tx_to_raw_error_rad < 0.003) {
            settled = true;
        }
        if (step >= 25) {
            require(std::abs(tx_deg - target_yaw_deg) < 1.0,
                "TX yaw must stay locked after settling instead of running away");
        }
    }
    require(settled, "settling must eventually converge and enter direct tracking");
    require(max_overshoot_deg < 3.0,
        "settling overshoot must remain bounded without runaway");

    // 2. 模拟直跟阶段目标突然反向（如折返平移靶 +45 -> -45 deg/s，60 Hz dt=17ms），
    //    验证不会卡死在 rejected_count=1 沿旧斜率飞车。
    auto_aim::Planner reversal_planner(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    auto step_rev = [&](int elapsed_ms, double yaw_deg, double vel_deg_s) {
        auto_aim::Plan plan{};
        plan.control = true;
        plan.fire = true;
        plan.diagnostic_valid = true;
        plan.command_target_yaw = static_cast<float>(yaw_deg * kRadPerDegree);
        plan.command_target_yaw_vel = static_cast<float>(vel_deg_s * kRadPerDegree);
        plan.command_target_yaw_reference_valid = true;
        plan.pitch_solver_status = 0;
        plan.planner_target_armor_id = 0;
        const auto now = std::chrono::steady_clock::time_point{} +
            std::chrono::milliseconds(elapsed_ms);
        const auto_aim::PlannerState feedback{yaw_deg * kRadPerDegree, vel_deg_s * kRadPerDegree, 0.0, 0.0};
        reversal_planner.prepare_control_yaw(plan, 1, 0, feedback, now, nullptr, now);
        return plan;
    };

    double y = 0.0;
    int t_ms = 0;
    for (int i = 0; i < 15; ++i) {
        step_rev(t_ms, y, 45.0);
        t_ms += 17;
        y += 45.0 * 0.017;
    }
    double max_err_after_reversal = 0.0;
    for (int i = 0; i < 25; ++i) {
        y -= 45.0 * 0.017;
        const auto plan = step_rev(t_ms, y, -45.0);
        t_ms += 17;
        const double err = std::abs(degrees(plan.tx_yaw) - y);
        max_err_after_reversal = std::max(max_err_after_reversal, err);
        if (i >= 15) {
            require(err < 0.5,
                "direct_tracking must converge back after target velocity reversal");
        }
    }
    require(max_err_after_reversal < 4.0,
        "target velocity reversal must not cause unbounded yaw drift");

    // 3. 模拟 60 Hz 下高速小陀螺单板弧线（ω=8 rad/s，幅值 6 deg，二阶角加速度 ~384 deg/s²），
    //    验证解析速度前馈能消除曲率滞后，使直跟段保持在 fire_thresh_ 内高占空比开火。
    auto_aim::Planner curve_planner(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    constexpr double kOmega = 8.0;
    constexpr double kAmpRad = 6.0 * kRadPerDegree;
    int fired_frames = 0;
    int eval_frames = 0;
    for (int step = 0; step < 30; ++step) {
        const double t_s = step * 0.016;
        const double theta = -kAmpRad * std::sin(kOmega * t_s);
        const double theta_dot = -kAmpRad * kOmega * std::cos(kOmega * t_s);
        auto_aim::Plan plan{};
        plan.control = true;
        plan.fire = true;
        plan.diagnostic_valid = true;
        plan.command_target_yaw = static_cast<float>(theta);
        plan.command_target_yaw_vel = static_cast<float>(theta_dot);
        plan.command_target_yaw_reference_valid = true;
        plan.pitch_solver_status = 0;
        plan.planner_target_armor_id = 0;
        const auto now = std::chrono::steady_clock::time_point{} +
            std::chrono::milliseconds(step * 16);
        const auto_aim::PlannerState feedback{theta, theta_dot, 0.0, 0.0};
        curve_planner.prepare_control_yaw(plan, 1, 0, feedback, now, nullptr, now);
        if (step >= 5) {
            ++eval_frames;
            if (plan.fire) ++fired_frames;
        }
    }
    require(fired_frames * 10 >= eval_frames * 8,
        "60 Hz curved spinning plate tracking must sustain >= 80% Planner fire availability");
}

void test_fast_approaching_target_far_horizon_clamped()
{
    auto_aim::Planner planner(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    auto_aim::Aimer aimer("configs/sentry_srm.yaml");
    // 目标在 2.6 m 处以 -3.5 m/s 直冲我方，约 0.74 s 后匀速外推穿身（< 1.0 s HORIZON）。
    // 当前步（next_step=2）仍完全可打，远期外推步应末端保持而不抛 Unsolvable 丢控。
    Eigen::VectorXd state(13);
    state << 2.6, -3.5, 0.0, 0.0, -0.2, 0.0, 0.0, 3.0, 0.22, 0.0, 0.0, 0.0, 0.0;
    const auto now = std::chrono::steady_clock::now();
    auto target = auto_aim::Target::from_prediction_state(
        state, auto_aim::ArmorName::four, 4, now);
    auto_aim::SwitchPreview preview{};
    const auto plan = planner.plan(
        target, 25.0, auto_aim::PlannerState{0.0, 0.0, 0.0, 0.0}, 0, &aimer, &preview);
    require(plan.control && plan.diagnostic_valid && preview.valid,
        "fast approaching target must remain controllable when far-horizon crosses origin");
}

void test_settling_observed_velocity_eliminates_acceleration_lag()
{
    auto_aim::Planner planner(
        "configs/sentry_srm.yaml", {}, auto_aim::PlannerMode::tx_pitch_only);
    auto step = [&](int elapsed_ms, double yaw_deg, double model_vel_deg_s, int armor_id) {
        auto_aim::Plan plan{};
        plan.control = true;
        plan.fire = true;
        plan.diagnostic_valid = true;
        plan.command_target_yaw = static_cast<float>(yaw_deg * kRadPerDegree);
        plan.command_target_yaw_vel = static_cast<float>(model_vel_deg_s * kRadPerDegree);
        plan.command_target_yaw_reference_valid = true;
        plan.pitch_solver_status = 0;
        plan.planner_target_armor_id = armor_id;
        const auto now = std::chrono::steady_clock::time_point{} +
            std::chrono::milliseconds(elapsed_ms);
        const auto_aim::PlannerState feedback{
            yaw_deg * kRadPerDegree, model_vel_deg_s * kRadPerDegree, 0.0, 0.0};
        planner.prepare_control_yaw(plan, 1, armor_id, feedback, now, nullptr, now);
        return plan;
    };

    // 先在 0 号板稳定跟踪 5 帧，然后在近端折返瞬间切到 1 号板：
    // 1 号板实际 raw_yaw 以 -65 deg/s 运动，而常速展开的 command_target_yaw_vel 仅 -35 deg/s。
    // 融合同板实测速率后，settling 应在 <= 10 帧内退出而不是卡滞 25+ 帧。
    for (int i = 0; i < 5; ++i) {
        step(i * 11, -38.0 + i * 0.15, 15.0, 0);
    }

    int settling_frames = 0;
    int exited_step = -1;
    double raw_yaw_deg = -30.0;
    for (int i = 0; i < 25; ++i) {
        const auto plan = step((5 + i) * 11, raw_yaw_deg, -35.0, 1);
        if (plan.tx_timeline_phase == 2) ++settling_frames;
        if (exited_step < 0 && (plan.tx_timeline_phase == 0 || plan.tx_settling_exited)) {
            exited_step = i;
        }
        if (exited_step >= 0 && i > exited_step) {
            const double err_deg = std::abs(degrees(plan.tx_yaw) - raw_yaw_deg);
            require(err_deg < 0.25 && plan.fire,
                "post-settling direct tracking must stay locked and fireable without runaway");
        }
        raw_yaw_deg -= 65.0 * 0.011;
    }
    require(exited_step >= 0 && exited_step <= 10 && settling_frames <= 11,
        "settling must converge within 10 frames even when raw target rate exceeds model velocity");
}
}  // namespace

int main()
{
    test_single_frame_and_continuous_follow();
    test_committed_preview_crosses_armor_switch();
    test_offline_replay_variants();
    test_planner_solver_layout_modes();
    test_opposite_direction_and_legacy_config();
    test_settling_velocity_gate_and_reversal_no_runaway();
    test_fast_approaching_target_far_horizon_clamped();
    test_settling_observed_velocity_eliminates_acceleration_lag();
    return 0;
}
