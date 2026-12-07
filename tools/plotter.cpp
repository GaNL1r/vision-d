#include "plotter.hpp"

#include <arpa/inet.h>   // htons, inet_addr
#include <sys/socket.h>  // socket, sendto
#include <unistd.h>      // close

#include <utility>

namespace tools
{
Plotter::Plotter(std::string host, uint16_t port)
{
  socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);

  destination_.sin_family = AF_INET;
  destination_.sin_port = ::htons(port);
  destination_.sin_addr.s_addr = ::inet_addr(host.c_str());

  worker_ = std::thread(&Plotter::sender_loop, this);
}

Plotter::~Plotter()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_all();
  if (worker_.joinable()) worker_.join();
  if (socket_ >= 0) ::close(socket_);
}

void Plotter::plot(const nlohmann::json & json)
{
  plot(nlohmann::json(json));
}

void Plotter::plot(nlohmann::json && json)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) return;
    if (queue_.size() >= kMaxQueueSize) {
      // 曲线调试优先展示最新帧；队列满时淘汰最旧包，绝不阻塞实时主循环。
      queue_.pop_front();
    }
    queue_.push_back(std::move(json));
  }
  ready_.notify_one();
}

void Plotter::sender_loop() noexcept
{
  while (true) {
    nlohmann::json sample;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      ready_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
      if (queue_.empty() && stopping_) return;
      sample = std::move(queue_.front());
      queue_.pop_front();
    }
    if (socket_ < 0) continue;
    try {
      const auto data = sample.dump();
      ::sendto(
        socket_, data.c_str(), data.length(), MSG_DONTWAIT,
        reinterpret_cast<const sockaddr *>(&destination_), sizeof(destination_));
    } catch (...) {
      // 调试曲线发送失败不应终止实时进程。
    }
  }
}

}  // namespace tools