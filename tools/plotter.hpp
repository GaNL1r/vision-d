#ifndef TOOLS__PLOTTER_HPP
#define TOOLS__PLOTTER_HPP

#include <netinet/in.h>  // sockaddr_in

#include <condition_variable>
#include <deque>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>

namespace tools
{
// 异步 UDP 曲线发送器：将 JSON dump 与 sendto 移出控制线程，队列满时丢弃最旧样本。
class Plotter
{
public:
  Plotter(std::string host = "127.0.0.1", uint16_t port = 9870);

  ~Plotter();

  Plotter(const Plotter &) = delete;
  Plotter & operator=(const Plotter &) = delete;

  void plot(const nlohmann::json & json);
  void plot(nlohmann::json && json);

private:
  static constexpr std::size_t kMaxQueueSize = 32;

  void sender_loop() noexcept;

  int socket_ = -1;
  sockaddr_in destination_{};
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<nlohmann::json> queue_;
  bool stopping_ = false;
  std::thread worker_;
};

}  // namespace tools

#endif  // TOOLS__PLOTTER_HPP