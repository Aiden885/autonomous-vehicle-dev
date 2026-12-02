#include "fixture.hpp"
#include <cstdio>
#include <cstring>

int checkNativeReplay() {
  auto frame = clearSlot();
  auto& native = frame.feedback.native;
  native.present = true;
  native.vehicleProfileId[0] = 'x'; // No plan is authorized until a matching stop confirmation.
  native.frameId = 100;
  native.cycleTime = 0.02;
  native.maxAbsAcceleration = 0.9;
  frame.environment.liveScene.present = true;
  frame.environment.liveScene.version = native.frameId;
  apa::runtime::ApaRuntimeHost system{};
  apa::runtime::ApaRuntimeHost::Output output{};
  system.run(frame, output);
  if (output.report.systemState != 3 || output.report.recoveryState != 1 ||
      output.report.recoveryId != 1 || output.actuatorCmd.throttlePedal != 0.0 ||
      output.actuatorCmd.brakePedal != 1.0) return 5;
  system.run(frame, output);
  if (output.report.recoveryId != 1 || output.report.errorCode != 0) return 6;
  native.longitudinalAcceleration = 0.3; // Same physics frame, changed source data.
  system.run(frame, output);
  if (output.report.systemState != 6 || output.report.errorCode != 5 ||
      output.actuatorCmd.throttlePedal != 0.0 || output.actuatorCmd.brakePedal != 1.0) return 7;
  return 0;
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  if (std::strcmp(argv[1], "native-replay") == 0) return checkNativeReplay();
  const auto sample = clearSlot();
  apa::ApaPlanning planner;
  apa::ApaPlanningTraits::Input input{};
  input.feedback = sample.feedback;
  input.task = sample.task;
  input.environment = sample.environment;
  input.decisionContext.allowPlanning = true;
  apa::ApaPlanningTraits::Output output{};
  planner.run(input, output);
  if (!output.planningSuccess) return 3;
  apa::Integer expected = 65;
  if (std::strcmp(argv[1], "recovery") == 0) {
    input.decisionContext.requestRecovery = true;
  } else if (std::strcmp(argv[1], "live") == 0) {
    auto& scene = input.environment.liveScene;
    scene.present = true;
    scene.version = 1;
    scene.obstacleCount = 1;
    scene.obstacles[0].vertexCount = 4;
    scene.obstacles[0].vertexX = {4.8, 5.2, 5.2, 4.8};
    scene.obstacles[0].vertexY = {2.4, 2.4, 2.8, 2.8};
#ifdef APA_TEST_LIVE_BACKEND
    planner.run(input, output);
    if (!output.planningSuccess) {
      std::fprintf(stderr, "planner rejected clear live scene: error=%d\n", output.errorCode);
      return 4;
    }
    ++scene.version;
    expected = 61;
#else
    expected = 64;
#endif
    scene.obstacles[0].velocityY = -2.0;
  } else {
    return 2;
  }
  planner.run(input, output);
  if (output.planningSuccess || output.plannedPath.pointCount != 0 || output.errorCode != expected) {
    std::fprintf(stderr, "planner guard %s: points=%d error=%d expected=%d\n",
        argv[1], output.plannedPath.pointCount, output.errorCode, expected);
    return 1;
  }
  return 0;
}
