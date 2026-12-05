#ifndef IO__GIMBAL_COMMAND_GUARD_HPP
#define IO__GIMBAL_COMMAND_GUARD_HPP

#include "io/gimbal/gimbal.hpp"

namespace io
{
// 退出控制流程时尽力发送撤销控制命令；借用的 Gimbal 必须比守卫活得更久。
class GimbalCommandGuard
{
public:
    GimbalCommandGuard(Gimbal & gimbal, bool enabled)
    : gimbal_(gimbal), enabled_(enabled) {}

    ~GimbalCommandGuard() { stop(); }

    bool stop() noexcept
    {
        if (!enabled_) return false;
        try {
            const auto state = gimbal_.state();
            const bool sent = gimbal_.send(
                false, false, state.yaw, 0.0F, 0.0F, state.pitch, 0.0F, 0.0F);
            enabled_ = !sent;
            return sent;
        } catch (...) {
            // 析构路径只尽力撤销控制，异常不跨越栈展开边界。
            return false;
        }
    }

private:
    Gimbal & gimbal_;
    bool enabled_;
};
}  // namespace io

#endif  // IO__GIMBAL_COMMAND_GUARD_HPP
