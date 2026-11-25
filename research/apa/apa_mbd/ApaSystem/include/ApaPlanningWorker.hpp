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
  ~Worker() { cancel(); }
  Worker(const Worker&) = delete;
  Worker& operator=(const Worker&) = delete;

  bool start(const ApaPlanning::Input& input, double timeoutSec);
  Status poll(ApaPlanning::Output& output);
  void cancel() noexcept;
  bool running() const noexcept { return pid_ > 0; }
  const ApaPlanning::Input& snapshot() const noexcept { return input_; }

 private:
  int pid_ = 0;
  int fd_ = -1;
  std::size_t sent_ = 0;
  std::size_t received_ = 0;
  std::chrono::steady_clock::time_point deadline_{};
  ApaPlanning::Input input_{};
  ApaPlanning::Output output_{};
};

} // namespace apa::planning
