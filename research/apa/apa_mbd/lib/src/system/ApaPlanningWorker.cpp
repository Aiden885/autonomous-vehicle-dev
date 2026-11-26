#include "ApaPlanningWorker.hpp"

#include <cerrno>
#include <cmath>
#include <csignal>
#include <dlfcn.h>
#include <fcntl.h>
#include <filesystem>
#include <spawn.h>
#include <string>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace apa::planning {
namespace {

static_assert(std::is_trivially_copyable_v<ApaPlanning::Input>);
static_assert(std::is_trivially_copyable_v<ApaPlanning::Output>);

std::string workerPath() {
  Dl_info location{};
  if (!dladdr(reinterpret_cast<void*>(&workerPath), &location)) return {};
  const auto lib = std::filesystem::path(location.dli_fname).parent_path();
  const auto colocated = lib / "bin" / "apa_mbd_planning_worker";
  if (access(colocated.c_str(), X_OK) == 0) return colocated.string();
  const auto sibling = lib.parent_path() / "bin" / "apa_mbd_planning_worker";
  if (access(sibling.c_str(), X_OK) == 0) return sibling.string();
  return {};
}

bool transferAvailable(int fd, char* bytes, std::size_t size, std::size_t& pos, bool writing) {
  while (pos < size) {
    const auto n = writing ? send(fd, bytes + pos, size - pos, MSG_NOSIGNAL | MSG_DONTWAIT)
                           : recv(fd, bytes + pos, size - pos, MSG_DONTWAIT);
    if (n > 0) pos += static_cast<std::size_t>(n);
    else if (n < 0 && errno == EINTR) continue;
    else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return true;
    else return false;
  }
  return true;
}

} // namespace

Worker::~Worker() { cancel(); }

bool Worker::running() const noexcept { return pid_ > 0; }

const ApaPlanning::Input& Worker::snapshot() const noexcept { return input_; }

bool Worker::start(const ApaPlanning::Input& input, double timeoutSec) {
  if (running() || !std::isfinite(timeoutSec) || timeoutSec <= 0 || timeoutSec > 3600) return false;
  const auto bin = workerPath();
  if (bin.empty()) return false;
  auto parent = std::to_string(getpid());
  auto timeoutMs = std::to_string(static_cast<int>(std::ceil(timeoutSec * 1000.0)));
  int sockets[2]{};
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets) != 0) return false;

  posix_spawn_file_actions_t actions;
  const int init = posix_spawn_file_actions_init(&actions);
  int error = init;
  if (error == 0) error = posix_spawn_file_actions_adddup2(&actions, sockets[1], 3);
  if (error == 0 && sockets[0] != 3) error = posix_spawn_file_actions_addclose(&actions, sockets[0]);
  if (error == 0 && sockets[1] != 3) error = posix_spawn_file_actions_addclose(&actions, sockets[1]);
  pid_t pid = 0;
  char* argv[]{const_cast<char*>(bin.c_str()), parent.data(), timeoutMs.data(), nullptr};
  if (error == 0) error = posix_spawn(&pid, bin.c_str(), &actions, nullptr, argv, environ);
  if (init == 0) posix_spawn_file_actions_destroy(&actions);
  close(sockets[1]);
  if (error != 0) {
    close(sockets[0]);
    return false;
  }
  pid_ = pid;
  fd_ = sockets[0];
  input_ = input;
  output_ = {};
  sent_ = received_ = 0;
  deadline_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<
      std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeoutSec));
  return true;
}

Worker::Status Worker::poll(ApaPlanning::Output& output) {
  if (!running()) return Status::Failed;
  if (std::chrono::steady_clock::now() >= deadline_) {
    cancel();
    return Status::Timeout;
  }
  const bool sent = transferAvailable(fd_, reinterpret_cast<char*>(&input_), sizeof(input_), sent_, true);
  const bool received = sent && (sent_ < sizeof(input_) ||
      transferAvailable(fd_, reinterpret_cast<char*>(&output_), sizeof(output_), received_, false));
  int status = 0;
  const pid_t waited = waitpid(pid_, &status, WNOHANG);
  if (waited == pid_) {
    pid_ = 0;
    // Drain data that arrived between the nonblocking recv and waitpid.
    if (sent && WIFEXITED(status) && WEXITSTATUS(status) == 0 &&
        transferAvailable(fd_, reinterpret_cast<char*>(&output_), sizeof(output_), received_, false) &&
        received_ == sizeof(output_)) {
      output = output_;
      cancel();
      return Status::Complete;
    }
    cancel();
    return Status::Failed;
  }
  if (!received || (waited < 0 && errno != EINTR)) {
    // ECHILD can occur if the process host has already reaped children.
    if (waited < 0 && errno == ECHILD) pid_ = 0;
    cancel();
    return Status::Failed;
  }
  return Status::Running;
}

void Worker::cancel() noexcept {
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
  }
  if (pid_ > 0) {
    pid_t child;
    do { child = waitpid(pid_, nullptr, WNOHANG); } while (child < 0 && errno == EINTR);
    if (child == 0) {
      kill(pid_, SIGKILL);
      while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    }
    pid_ = 0;
  }
}

} // namespace apa::planning
