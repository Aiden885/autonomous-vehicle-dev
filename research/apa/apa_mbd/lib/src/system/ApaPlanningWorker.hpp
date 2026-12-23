#pragma once

#include "ApaPlanning.hpp"
#include <chrono>
#include <cstddef>

namespace apa::planning {

// Internal native scheduler; none of these resources are GAASD ports.
class Worker {
 public:
  enum class Status { Running, Complete, Failed, Timeout };
  Worker() = default;
  ~Worker();
  Worker(const Worker&) = delete;
  Worker& operator=(const Worker&) = delete;

  bool start(const ApaPlanning::Input& input, double timeoutSec);
  Status poll(ApaPlanning::Output& output);
  void cancel() noexcept;
  bool running() const noexcept;
  const ApaPlanning::Input& snapshot() const noexcept;

 private:
  int pid_ = 0;  ///< 后台规划子进程标识 (0: 未运行)
  int fd_ = -1;  ///< 用于规划请求和结果交换的套接字 (-1: 未打开)
  std::size_t sent_ = 0;  ///< 本次请求已发送的字节数
  std::size_t received_ = 0;  ///< 本次结果已接收的字节数
  std::chrono::steady_clock::time_point deadline_{};  ///< 后台作业的单调时钟截止时间
  ApaPlanning::Input input_{};  ///< 启动后台规划时冻结的输入
  ApaPlanning::Output output_{};  ///< 接收后台规划结果的缓冲区
};

} // namespace apa::planning
