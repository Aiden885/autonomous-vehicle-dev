#include "fixture.hpp"
#include "BuildPlanResult.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

int checkWorldPath() {
  apa::BuildPlanResult builder;
  apa::BuildPlanResult::Input in{};
  apa::BuildPlanResult::Output out{};
  in.enabled = true;
  in.localPath.planOk = true;
  in.task.targetYaw = 3.0;
  in.localPath.pointCount = 100;
  in.localPath.pointYaw[99] = 1.0;
  builder.run(in, out);
  if (!out.resultValid || out.finalPath.pointCount != 100 ||
      std::abs(out.finalPath.pointYaw[99] - (4.0 - 2.0 * std::acos(-1.0))) > 1e-8) return 10;
  const auto rejected = [&](int error) {
    builder.run(in, out);
    return !out.resultValid && out.errorCode == error && !out.finalPath.planOk &&
        out.finalPath.candidateRejected && out.finalPath.errorType == error &&
        out.finalPath.pointCount == 0;
  };
  for (int count : {-1, 0, 1, 101, 105}) {
    in.localPath.pointCount = count;
    if (!rejected(52)) return 11;
  }
  in.errorCode = 61;
  if (!rejected(61)) return 12;
  in.errorCode = 0;
  in.localPath.pointCount = 2;
  const auto valid = in;
  for (double value : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),
                       -std::numeric_limits<double>::infinity(), 1e20, -1e20}) {
    in = valid;
    in.localPath.pointYaw[1] = value;
    if (!rejected(42)) return 13;
    in = valid;
    in.task.targetYaw = value;
    if (!rejected(42)) return 14;
  }
  in = valid;
  in.localPath.pointX[1] = std::numeric_limits<double>::quiet_NaN();
  if (!rejected(42)) return 15;
  in = valid;
  in.task.targetY = std::numeric_limits<double>::infinity();
  if (!rejected(42)) return 16;
  in = valid;
  in.task.targetYaw = -3.0;
  in.localPath.pointYaw[0] = -1.0;
  in.localPath.pointYaw[2] = std::numeric_limits<double>::quiet_NaN();
  builder.run(in, out);
  if (!out.resultValid || out.errorCode != 0 ||
      std::abs(out.finalPath.pointYaw[0] - (2.0 * std::acos(-1.0) - 4.0)) > 1e-8) return 17;
  in.enabled = false;
  builder.run(in, out);
  return out.resultValid || out.finalPath.planOk || out.errorCode != 0 ? 18 : 0;
}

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

int checkEndpointStallRecovery(bool rejectReplan) {
  const auto fixture = clearSlot();
  apa::ApaSystem system{};
  apa::ApaSystem::Input input{};
  apa::ApaSystem::Output output{};
  input.task = fixture.task;
  input.feedback = fixture.feedback;
  input.feedback.gear = 2;
  input.environment = fixture.environment;
  input.enableSyncPlanning = false;
  auto& native = input.feedback.native;
  // SHA-256 of the pinned 1112 Prius profile.
  constexpr char profile[] = "62077abf975cf6786f302d195a23cac45d667a1dfe4ce5746e9ed5b0812892af";
  std::copy_n(profile, sizeof(profile), native.vehicleProfileId.begin());
  native.present = true;
  native.frameId = 100;
  native.cycleTime = 0.02;
  native.maxAbsAcceleration = 0.9;

  const auto tick = [&] {
    input.feedback.timestamp += native.cycleTime;
    ++native.frameId;
    system.run(input, output);
  };
  const auto held = [&] {
    return output.actuatorCmd.gearCommand == 2 && output.actuatorCmd.brakePedal == 1.0 &&
        output.actuatorCmd.throttlePedal == 0.0;
  };
  tick();
  native.recoveryId = output.decisionContext.recoveryId;
  native.stopConfirmed = true;
  native.stopEventId = 1;
  native.stopStandstillDuration = 0.50;
  tick();
  if (!output.allowPlanning || output.decisionContext.apaState != 3) return 10;

  input.pathReceived = true;
  auto& path = input.plannedPath;
  path.planOk = true;
  path.pathType = 4;
  path.pointCount = 8;
  path.pointX = {0.0, -0.2, -0.4, -0.6, -0.8, -1.0, -1.2, 5.0};
  path.gear = {2, 2, 2, 2, 2, 2, 1, 1};
  path.targetSpeed.fill(0.35);
  tick();
  if (output.decisionContext.apaState != 2 || output.controlErrorCode != 0) return 11;
  input.pathReceived = false;

  input.feedback.standstill = false;
  input.feedback.standstillDuration = 0.0;
  input.feedback.speed = -0.15;
  native.motionSpeed = 0.15;
  for (int i = 1; i <= 5; ++i) {
    input.feedback.vehicleX = -0.2 * i;
    tick();
    if (output.controlErrorCode != 0 || !output.committedProjectionValid) return 12;
  }
  input.feedback.vehicleX = -1.1929578304;
  input.feedback.vehicleY = 0.101002968;
  input.feedback.speed = 0.0;
  native.motionSpeed = 0.0;
  input.feedback.standstill = true;
  input.feedback.standstillDuration = 0.19;
  tick();
  if (output.controlErrorCode != 0 || output.actuatorCmd.gearCommand != 2) return 13;
  input.feedback.standstillDuration = 0.21;
  tick();
  if (output.controlErrorCode != 306 || !output.emergencyTriggered ||
      output.committedProjectionValid || !held() || output.decisionContext.apaState != 2) return 14;

  input.emergencyTriggered = output.emergencyTriggered;
  tick();
  input.emergencyTriggered = false;
  const auto token = output.decisionContext.recoveryId;
  if (!held() || token <= native.recoveryId || output.allowPlanning ||
      output.decisionContext.apaState != 3 || output.decisionContext.recoveryState != 1) return 15;
  tick();
  if (output.allowPlanning || !held()) return 16; // Reject a stale token.
  native.recoveryId = token;
  native.stopEventId = 0;
  tick();
  if (output.allowPlanning || !held()) return 17; // Require a real confirmation.
  native.stopEventId = 2;
  tick();
  if (!output.allowPlanning || !output.decisionContext.requestRecovery || !held()) return 18;

  if (!rejectReplan) {
    const auto version = output.decisionContext.pathVersion;
    // A fresh, non-prefix route starts at the acknowledged stopped pose.
    path = {};
    path.planOk = true;
    path.pathType = 4;
    path.pointCount = 2;
    path.pointX = {input.feedback.vehicleX, input.task.targetX};
    path.pointY = {input.feedback.vehicleY, input.task.targetY};
    path.gear = {1, 1};
    path.targetSpeed = {0.35, 0.35};
    input.pathReceived = true;
    tick();
    input.pathReceived = false;
    if (output.decisionContext.apaState != 2 || output.decisionContext.pathVersion <= version ||
        output.controlErrorCode != 0 || output.actuatorCmd.gearCommand != 1 ||
        output.actuatorCmd.throttlePedal != 0.0 || output.actuatorCmd.brakePedal != 1.0) return 22;
    input.feedback.gear = 1;
    tick();
    if (output.controlErrorCode != 0 || !output.committedProjectionValid ||
        output.actuatorCmd.throttlePedal <= 0.0) return 23;
    return 0;
  }

  // Four rejected planning responses must terminate this recovery, not shift.
  path = {};
  path.errorType = 65;
  for (int attempt = 0; attempt < 4; ++attempt) {
    input.pathReceived = true;
    tick();
    input.pathReceived = false;
    if (!held() || output.decisionContext.apaState != 3 || output.allowPlanning) return 19;
    if (attempt < 3) {
      for (int i = 0; i < 24; ++i) {
        tick();
        if (output.allowPlanning || !held()) return 20;
      }
      // Sample past 0.5 s instead of requiring exact floating-point clock equality.
      tick();
      tick();
      if (!output.allowPlanning || output.decisionContext.recoveryId != token) return 20;
    } else {
      tick();
    }
  }
  if (output.decisionContext.apaState != 5 || output.decisionErrorCode != 201 || !held()) return 21;
  return 0;
}

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  if (std::strcmp(argv[1], "world-path") == 0) return checkWorldPath();
  if (std::strcmp(argv[1], "native-replay") == 0) {
    const int replay = checkNativeReplay();
    if (replay != 0) return replay;
    const int resumed = checkEndpointStallRecovery(false);
    if (resumed != 0) {
      std::fprintf(stderr, "endpoint stall/resume step failed: %d\n", resumed);
      return resumed;
    }
    const int endpoint = checkEndpointStallRecovery(true);
    if (endpoint != 0) std::fprintf(stderr, "endpoint stall/recovery step failed: %d\n", endpoint);
    return endpoint;
  }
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
