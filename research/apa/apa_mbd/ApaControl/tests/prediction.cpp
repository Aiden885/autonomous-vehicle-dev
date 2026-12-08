#include "ApaControl.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <string_view>

namespace {
using Input = apa::ApaControl::Input;
using Output = apa::ApaControl::Output;

void expect(bool condition, const char* message) {
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

Input straightPath(bool reverse = false) {
  Input input{};
  input.feedback.valid = true;
  input.feedback.timestamp = 1.0;
  input.feedback.gear = reverse ? 2 : 1;
  input.feedback.speed = reverse ? -0.35 : 0.35;
  input.decisionContext.allowTracking = true;
  input.environment.environmentValid = true;
  input.path.planOk = true;
  input.path.pointCount = 36;
  for (int i = 0; i < input.path.pointCount; ++i) {
    input.path.pointX[i] = (reverse ? -0.2 : 0.2) * i;
    input.path.gear[i] = input.feedback.gear;
    input.path.targetSpeed[i] = 0.65;
  }
  return input;
}

void movingObstacle(Input& input, bool reverse, double velocityY) {
  auto& scene = input.environment.liveScene;
  scene.present = true;
  scene.version = 12;
  scene.obstacleCount = 1;
  auto& obstacle = scene.obstacles[0];
  const double x = reverse ? -1.55 : 4.3;
  obstacle.vertexCount = 4;
  obstacle.vertexX = {x, x + 0.4, x + 0.4, x};
  obstacle.vertexY = {2.6, 2.6, 3.2, 3.2};
  obstacle.velocityY = velocityY;
}

Output runFresh(const Input& input) {
  apa::ApaControl control{};
  Output output{};
  control.run(input, output);
  return output;
}

void expectDrive(const Output& output, const char* message) {
  expect(output.errorCode == 0 && !output.emergencyTriggered &&
      output.controlCmd.controlActive && output.actuatorCmd.throttlePedal > 0.0 &&
      output.actuatorCmd.brakePedal == 0.0, message);
}

void expectStop(const Output& output, int error, const char* message) {
  expect(output.errorCode == error && output.emergencyTriggered &&
      output.controlCmd.emergencyBrake && !output.controlCmd.controlActive &&
      !output.trackingFinished && output.actuatorCmd.actuatorValid &&
      output.actuatorCmd.throttlePedal == 0.0 && output.actuatorCmd.brakePedal == 1.0,
      message);
}

void movingCase(bool reverse) {
  auto input = straightPath(reverse);
  movingObstacle(input, reverse, 2.0);
  expectDrive(runFresh(input), "moving-away footprint must permit traction");
  input.environment.liveScene.obstacles[0].velocityY = -2.0;
  expectStop(runFresh(input), 301, "crossing footprint must brake before body contact");
}

void rollbackCase() {
  auto input = straightPath();
  movingObstacle(input, true, -2.0);
  input.feedback.speed = 0.35;
  expectDrive(runFresh(input), "the rear obstacle is clear of the forward reference and motion sweeps");
  input.feedback.speed = -0.7;
  expectStop(runFresh(input), 301, "signed rollback must predict contact behind a forward path");
}

void offlineCase() {
  auto input = straightPath();
  movingObstacle(input, false, -2.0);
  input.environment.liveScene.present = false;
  expectDrive(runFresh(input), "absent live scene must use the offline component");
  input.environment.obstaclePointCount = 1;
  input.environment.pointX[0] = 8.0;
  expectStop(runFresh(input), 301, "offline sweep must still check the remaining route");
}

void liveEmptyCase() {
  auto input = straightPath();
  input.environment.liveScene.present = true;
  expectStop(runFresh(input), 302, "a live scene without a frame version must fail closed");
  input.environment.liveScene.version = 12;
  input.environment.obstaclePointCount = 1;
  input.environment.pointX[0] = 8.0;
  expectDrive(runFresh(input), "live native check must not use the offline whole-route sweep");
  input.environment.pointX[0] = 2.0;
  expectStop(runFresh(input), 301, "native live safety must still check static points");
}

void invalidCase() {
  auto input = straightPath();
  movingObstacle(input, false, 2.0);
  input.environment.liveScene.obstacles[0].vertexX[2] =
      input.environment.liveScene.obstacles[0].vertexX[1];
  input.environment.liveScene.obstacles[0].vertexY[2] =
      input.environment.liveScene.obstacles[0].vertexY[1];
  expectStop(runFresh(input), 302, "degenerate live polygon must fail closed");
  movingObstacle(input, false, std::numeric_limits<double>::quiet_NaN());
  expectStop(runFresh(input), 302, "invalid world velocity must fail closed");
  movingObstacle(input, false, 2.0);
  input.environment.liveScene.obstacleCount = 65;
  expectStop(runFresh(input), 302, "live scene capacity overflow must fail closed");
  input.environment.liveScene.obstacleCount = 1;
  input.feedback.yawRate = std::numeric_limits<double>::quiet_NaN();
  expectStop(runFresh(input), 302, "invalid yaw rate must fail closed");
}

void replayCase() {
  auto input = straightPath();
  movingObstacle(input, false, 2.0);
  apa::ApaControl control{};
  Output output{};
  control.run(input, output);
  expectDrive(output, "first live frame must permit traction");
  control.run(input, output);
  expectDrive(output, "identical live replay must preserve the safe response");
  input.environment.liveScene.obstacles[0].velocityY = -2.0;
  control.run(input, output);
  expect(output.errorCode == 5 && output.actuatorCmd.throttlePedal == 0.0 &&
      output.actuatorCmd.brakePedal == 1.0, "changed velocity at the same tick must not replay traction");
  ++input.feedback.timestamp;
  ++input.environment.liveScene.version;
  control.run(input, output);
  expectStop(output, 301, "fresh frame must check the new crossing velocity");
}

void continuityCase(bool withdrawn) {
  auto input = straightPath();
  movingObstacle(input, false, 2.0);
  apa::ApaControl control{};
  Output output{};
  control.run(input, output);
  expectDrive(output, "live session must start with a valid clear frame");
  ++input.feedback.timestamp;
  input.environment.liveScene.present = !withdrawn;
  control.run(input, output);
  expectStop(output, 302, "missing or replayed live scene on a fresh tick must brake");
  ++input.feedback.timestamp;
  input.environment.liveScene.present = true;
  --input.environment.liveScene.version;
  control.run(input, output);
  expectStop(output, 302, "old live version must not roll the session watermark back");
  ++input.feedback.timestamp;
  input.environment.liveScene.version += 2;
  control.run(input, output);
  expectDrive(output, "newer live version may resume the typed controller");
  control.getSub().executeTracking.resetState();
  input.environment.liveScene.present = false;
  control.run(input, output);
  expectDrive(output, "explicit controller reset may start a new offline session");
}
} // namespace

int main(int argc, char* argv[]) {
  expect(argc == 2, "expected test case argument");
  const std::string_view test = argv[1];
  if (test == "forward") movingCase(false);
  else if (test == "reverse") movingCase(true);
  else if (test == "rollback") rollbackCase();
  else if (test == "offline") offlineCase();
  else if (test == "live_empty") liveEmptyCase();
  else if (test == "invalid") invalidCase();
  else if (test == "replay") replayCase();
  else if (test == "stale") continuityCase(false);
  else if (test == "dropout") continuityCase(true);
  else if (test == "unavailable") {
    auto input = straightPath();
    input.environment.liveScene.present = true;
    expectStop(runFresh(input), 303, "explicit live scene with no native backend must fail closed");
  } else expect(false, "unknown test case");
}
