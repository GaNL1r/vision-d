#ifndef TOOLS__CLOCK_HPP
#define TOOLS__CLOCK_HPP

#include <chrono>
#include <cstdint>

namespace tools
{
// 诊断时间统一使用主机 steady_clock，不混入相机硬件或下位机时钟。
inline std::int64_t steady_ns(std::chrono::steady_clock::time_point time)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        time.time_since_epoch()).count();
}

inline double duration_ms(std::chrono::steady_clock::duration duration)
{
    return std::chrono::duration<double, std::milli>(duration).count();
}
}  // namespace tools

#endif  // TOOLS__CLOCK_HPP
