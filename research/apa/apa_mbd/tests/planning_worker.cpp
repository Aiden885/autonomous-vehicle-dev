#include "fixture.hpp"
#include <chrono>
#include <thread>

namespace {

bool waitForResult(apa::runtime::ApaRuntimeHost& system,
                   apa::runtime::ApaRuntimeHost::Input& input,
                   apa::runtime::ApaRuntimeHost::Output& output, bool tracking) {
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline) {
    input.feedback.timestamp += 0.01;
    system.run(input, output);
    if (output.report.systemState >= 4) return false;
    if (tracking ? output.report.systemState == 2 : system.getState().hasNewPlan) return true;
    if (output.actuatorCmd.throttlePedal != 0.0) return false;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

int checkNonBlockingMainControl(apa::runtime::ApaRuntimeHost& system) {
  using namespace std::chrono_literals;
  auto param = system.getParam();
  param.usePlanningWorker = true;
  param.planningWorkerTimeout = 5.0;
  system.setParam(param);
  system.resetState();

  auto input = clearSlot();
  apa::runtime::ApaRuntimeHost::Output output{};
  system.run(input, output);
  if (output.report.systemState != 1 || !output.systemActive ||
      !output.actuatorCmd.actuatorValid || output.actuatorCmd.throttlePedal != 0.0 ||
      output.actuatorCmd.brakePedal <= 0.0) {
    return 7;
  }

  auto prevSeq = system.publishSequence();
  int inFlightTicks = 0;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline) {
    input.feedback.timestamp += 0.02;
    const auto t0 = std::chrono::steady_clock::now();
    system.run(input, output);
    const auto dtMs = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    if (dtMs >= 50.0) return 8;
    const auto seq = system.publishSequence();
    if (seq != prevSeq + 1) return 8;
    prevSeq = seq;
    if (output.report.systemState == 2) {
      if (!output.systemActive || !output.actuatorCmd.actuatorValid ||
          output.actuatorCmd.throttlePedal <= 0.0) {
        return 9;
      }
      return inFlightTicks >= 1 ? 0 : 9;
    }
    if (output.report.systemState != 1 || !output.systemActive ||
        !output.actuatorCmd.actuatorValid || output.actuatorCmd.throttlePedal != 0.0 ||
        output.actuatorCmd.brakePedal <= 0.0 ||
        output.report.actuator.brakePedal != output.actuatorCmd.brakePedal) {
      return 8;
    }
    ++inFlightTicks;
    std::this_thread::sleep_for(1ms);
  }
  return 9;
}

int checkImmediateReclamation() {
  apa::runtime::ApaRuntimeHost host;
  auto param = host.getParam();
  param.usePlanningWorker = true;
  param.planningWorkerTimeout = 5.0;
  host.setParam(param);
  auto input = clearSlot();
  apa::runtime::ApaRuntimeHost::Output output{};
  host.run(input, output);
  if (!host.workerRunning()) return 10;
  host.resetState();
  if (host.workerRunning()) return 11;

  const auto start = std::chrono::steady_clock::now();
  {
    apa::runtime::ApaRuntimeHost scoped;
    scoped.setParam(param);
    scoped.run(input, output);
    if (!scoped.workerRunning()) return 12;
  }
  const auto dtMs = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  return dtMs < 500.0 ? 0 : 13;
}

} // namespace

int main() {
  apa::runtime::ApaRuntimeHost system;
  auto param = system.getParam();
  param.usePlanningWorker = true;
  system.setParam(param);
  auto input = clearSlot();
  apa::runtime::ApaRuntimeHost::Output output{};
  system.run(input, output);
  if (output.report.systemState != 1 || system.getState().hasNewPlan) return 1;
  system.run(input, output);
  if (output.report.systemState != 1 || system.getState().hasNewPlan) return 2;
  system.resetState();  // Cancels and reaps the first worker immediately.
  if (system.workerRunning()) return 11;
  input.task.taskId += 1;
  if (!waitForResult(system, input, output, true)) return 3;

  system.resetState();
  input = clearSlot();
  if (!waitForResult(system, input, output, false) || !system.getState().lastPlannedPath.planOk) return 4;
  // The result now belongs to the previous scene. A new barrier before
  // adoption must stop control from using the already-computed route.
  input.environment.boundaryLineCount = 1;
  input.environment.lineStartX[0] = input.environment.lineEndX[0] = 4.5;
  input.environment.lineStartY[0] = -5.0;
  input.environment.lineEndY[0] = 5.0;
  input.feedback.timestamp += 0.01;
  system.run(input, output);
  if (output.report.systemState == 2 || output.actuatorCmd.throttlePedal != 0.0) return 5;

  system.resetState();
  input = clearSlot();
  param.planningWorkerTimeout = 0.000001;
  system.setParam(param);
  system.run(input, output);
  input.feedback.timestamp += 0.01;
  system.run(input, output);
  if (!system.getState().hasNewPlan || system.getState().lastPlannedPath.errorType != 67) return 6;

  if (const int rc = checkNonBlockingMainControl(system); rc != 0) return rc;
  return checkImmediateReclamation();
}
