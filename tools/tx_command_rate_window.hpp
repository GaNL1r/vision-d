#ifndef TOOLS__TX_COMMAND_RATE_WINDOW_HPP
#define TOOLS__TX_COMMAND_RATE_WINDOW_HPP

#include <chrono>
#include <deque>

namespace tools
{
// 按串口整包写入成功的主机时刻统计最近 1 秒；保位包与有效控制分开计数。
class TxCommandRateWindow
{
public:
    using Clock = std::chrono::steady_clock;

    struct Rates
    {
        double command_hz = 0.0;
        double control_hz = 0.0;
    };

    Rates observe(Clock::time_point now, bool sent, bool control)
    {
        if (sent) {
            command_times_.push_back(now);
            if (control) control_times_.push_back(now);
        }
        const auto cutoff = now - std::chrono::seconds(1);
        while (!command_times_.empty() && command_times_.front() <= cutoff)
            command_times_.pop_front();
        while (!control_times_.empty() && control_times_.front() <= cutoff)
            control_times_.pop_front();
        return {static_cast<double>(command_times_.size()),
                static_cast<double>(control_times_.size())};
    }

private:
    std::deque<Clock::time_point> command_times_;
    std::deque<Clock::time_point> control_times_;
};
}  // namespace tools

#endif  // TOOLS__TX_COMMAND_RATE_WINDOW_HPP
