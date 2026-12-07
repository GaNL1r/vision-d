#ifndef TOOLS__ASYNC_DEBUG_DISPLAY_HPP
#define TOOLS__ASYNC_DEBUG_DISPLAY_HPP

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <opencv2/core/mat.hpp>
#include <optional>
#include <string>

namespace tools
{
struct AsyncDisplayStats
{
    std::uint64_t submitted_frames = 0;
    std::uint64_t displayed_frames = 0;
    std::uint64_t overwritten_frames = 0;
    std::uint64_t throttled_frames = 0;
    std::string error;
};

// 后台单线程异步画面显示：
// - 所有 OpenCV HighGUI 调用（imshow / waitKey / destroyWindow）集中在独占显示线程，
//   既满足 GTK/Qt/X11 的 GUI 线程亲和性，又避免实时控制线程被窗口刷新或远程桌面阻塞；
// - 每个窗口仅保留单槽最新待显示作业并按 min_interval 限频（默认 30 Hz），
//   即使显示后端卡顿，主循环也只覆盖旧槽位、不积压内存、不阻塞。
class AsyncDebugDisplay
{
public:
    using RenderJob = std::function<cv::Mat()>;

    // 可选后端回调，供无头单元测试替换真实 OpenCV HighGUI。
    struct Backend
    {
        std::function<void(const std::string &, const cv::Mat &)> show;
        std::function<int(int)> wait_key;
        std::function<void(const std::string &)> destroy_window;
    };

    explicit AsyncDebugDisplay(
        std::chrono::milliseconds min_interval = std::chrono::milliseconds(33),
        std::optional<Backend> backend = std::nullopt);
    ~AsyncDebugDisplay();

    AsyncDebugDisplay(const AsyncDebugDisplay &) = delete;
    AsyncDebugDisplay & operator=(const AsyncDebugDisplay &) = delete;

    // 在主线程拷贝调试快照前先检查刷新节拍，未到时间时直接跳过快照构建。
    bool ready_for_frame(const std::string & window_name) const;

    // 提交延迟渲染作业，在显示线程中完成 clone/绘制/resize 与 imshow。
    // 返回 true 表示已接纳，false 表示因节流或已停止而跳过。
    bool submit(const std::string & window_name, RenderJob render_job);

    // 提交已渲染好的图像（cv::Mat 引用计数共享；调用方提交后不得原地改写像素）。
    bool submit_image(const std::string & window_name, cv::Mat image);

    // 用户按下 q / Q / Esc 时返回 true。
    bool quit_requested() const noexcept;

    // 取出显示线程捕获到的按键；无新按键返回 nullopt。
    std::optional<int> poll_key();

    // 可重复调用；通知显示线程销毁已打开窗口并等待线程退出。
    void stop() noexcept;

    AsyncDisplayStats stats() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace tools

#endif  // TOOLS__ASYNC_DEBUG_DISPLAY_HPP
