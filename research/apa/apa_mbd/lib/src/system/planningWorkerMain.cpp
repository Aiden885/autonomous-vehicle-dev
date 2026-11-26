#include "ApaPlanning.hpp"

#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace {
bool transfer(void* data, std::size_t size, bool writing) {
  auto* bytes = static_cast<char*>(data);
  while (size) {
    const auto n = writing ? send(3, bytes, size, MSG_NOSIGNAL) : recv(3, bytes, size, 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return false;
    bytes += n;
    size -= static_cast<std::size_t>(n);
  }
  return true;
}
}

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  char* end = nullptr;
  const auto parent = std::strtol(argv[1], &end, 10);
  if (end == argv[1] || *end || parent <= 1 || prctl(PR_SET_PDEATHSIG, SIGKILL) != 0 ||
      getppid() != parent) return 2;
  const auto timeoutMs = std::strtol(argv[2], &end, 10);
  if (end == argv[2] || *end || timeoutMs <= 0 || timeoutMs > 3600000) return 2;
  const itimerval watchdog{{0, 0}, {timeoutMs / 1000, (timeoutMs % 1000) * 1000}};
  if (setitimer(ITIMER_REAL, &watchdog, nullptr) != 0) return 2;
  apa::ApaPlanning::Input input{};
  if (!transfer(&input, sizeof(input), false)) return 2;
  apa::ApaPlanning module;
  apa::ApaPlanning::Output output{};
  module.run(input, output);
  return transfer(&output, sizeof(output), true) ? 0 : 2;
}
