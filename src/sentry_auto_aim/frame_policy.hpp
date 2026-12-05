#ifndef SENTRY_AUTO_AIM__FRAME_POLICY_HPP
#define SENTRY_AUTO_AIM__FRAME_POLICY_HPP

#include <chrono>

namespace sentry
{
// 控制决策和推理重排共用图像年龄门，避免两个阶段各自采用不同的时限。
inline constexpr std::chrono::milliseconds kMaxFrameAge{200};
}  // namespace sentry

#endif  // SENTRY_AUTO_AIM__FRAME_POLICY_HPP
