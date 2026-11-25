#include "fixture.hpp"
#include <chrono>
#include <thread>

namespace {

bool waitForResult(apa::ApaSystem& system, apa::ApaSystem::Input& input,
                   apa::ApaSystem::Output& output, bool tracking) {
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

} // namespace

int main() {
  apa::ApaSystem system;
  auto param = system.getParam();
  param.usePlanningWorker = true;
  system.setParam(param);
  auto input = clearSlot();
  apa::ApaSystem::Output output{};
  system.run(input, output);
  if (output.report.systemState != 1 || system.getState().hasNewPlan) return 1;
  system.run(input, output);
  if (output.report.systemState != 1 || system.getState().hasNewPlan) return 2;
  system.resetState();  // Cancels the first worker. No abandoned result may be consumed.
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
  return 0;
}
