#include "ApaControl.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

using Control = apa::ApaControl;

/** @brief Report failed expectations in Release builds as well. */
void expect(bool pass, const char* message) {
  if (!pass) {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

/** @brief Build a signed straight or constant-curvature reference with a known steering result. */
Control::Input pathInput(int gear, double curvature, double yaw = 0.0) {
  Control::Input input{};
  input.feedback.valid = true;
  input.feedback.timestamp = 0.02;
  input.feedback.gear = gear;
  input.feedback.speed = gear == 2 ? -0.35 : 0.35;
  input.decisionContext.allowTracking = true;
  input.environment.environmentValid = true;
  input.path.planOk = true;
  input.path.pointCount = 30;
  for (int i = 0; i < input.path.pointCount; ++i) {
    const double distance = (gear == 2 ? -0.2 : 0.2) * i;
    const double heading = yaw + curvature * distance;
    input.path.pointX[i] = curvature != 0.0 ?
        (std::sin(heading) - std::sin(yaw)) / curvature : std::cos(yaw) * distance;
    input.path.pointY[i] = curvature != 0.0 ?
        (std::cos(yaw) - std::cos(heading)) / curvature : std::sin(yaw) * distance;
    input.path.pointYaw[i] = heading;
    input.path.curvature[i] = curvature;
    input.path.gear[i] = gear;
    input.path.targetSpeed[i] = 0.65;
  }
  return input;
}

/** @brief Verify native feedforward, state replay and commit after the MBD safety gate. */
void verifyFeedforwardAndSafety() {
  Control control;
  control.getSub().executeTracking.setParam({.lateralKp = 0.0, .headingKp = 0.0});
  auto input = pathInput(1, 0.04);
  Control::Output output{};
  control.run(input, output);
  const double first = output.controlCmd.targetSteer;
  expect(output.controlCmd.controlActive && std::abs(first - 0.05) < 1e-6,
      "native curvature feedforward must start with the steering slew limit");
  expect(std::abs(output.actuatorCmd.targetSteerWheelAngle - 15.0 * first) < 1e-6,
      "steering wheel conversion must retain the existing ratio");
  control.run(input, output);
  expect(output.controlCmd.targetSteer == first, "identical replay must not advance steering");

  input.feedback.timestamp += 0.02;
  input.environment.obstaclePointCount = 1;
  input.environment.pointX[0] = 2.0;
  control.run(input, output);
  expect(output.errorCode == 301 && output.emergencyTriggered &&
      output.actuatorCmd.brakePedal == 1.0 && output.actuatorCmd.throttlePedal == 0.0 &&
      control.getSub().executeTracking.getState().lastSteerOutput == first, "blocked frame must not commit steering state");

  input.feedback.timestamp += 0.02;
  input.environment.obstaclePointCount = 0;
  control.run(input, output);
  expect(std::abs(output.controlCmd.targetSteer - 0.10) < 1e-6, "slew must resume from the last safe state");
  input.feedback.timestamp += 0.02;
  control.run(input, output);
  expect(std::abs(output.controlCmd.targetSteer - std::atan(2.81919 * 0.04)) < 1e-6,
      "steady-state command must use the native wheelbase and curvature law");

  input.path.curvature[0] = 0.12;
  control.run(input, output);
  expect(output.errorCode == 5 && output.actuatorCmd.brakePedal == 1.0 &&
      output.actuatorCmd.throttlePedal == 0.0, "same-frame curvature changes must invalidate replay");
  input.feedback.timestamp += 0.02;
  input.path.curvature[0] = std::numeric_limits<double>::quiet_NaN();
  control.run(input, output);
  expect(output.errorCode == 302 && output.emergencyTriggered && output.actuatorCmd.brakePedal == 1.0,
      "invalid path curvature must fail closed");
}

/** @brief Check signed reference-speed mapping without changing the pedal or gear owner. */
void verifyReverseHeading() {
  Control control;
  control.getSub().executeTracking.setParam({.lateralKp = 0.0});
  auto input = pathInput(2, 0.0, 0.02);
  Control::Output output{};
  control.run(input, output);
  expect(output.errorCode == 0 && std::abs(output.controlCmd.targetSteer + 0.03) < 1e-6,
      "native reverse heading correction must invert the steering feedback sign");
  expect(output.actuatorCmd.gearCommand == 2 && output.actuatorCmd.throttlePedal > 0.0 &&
      output.actuatorCmd.brakePedal == 0.0, "MBD must still own gear and traction");
}

/** @brief Check that native feedback turns toward the path in either gear. */
void verifyLateralSign() {
  for (int gear : {1, 2}) {
    Control control;
    auto input = pathInput(gear, 0.0);
    input.feedback.vehicleY = -0.05;
    Control::Output output{};
    control.run(input, output);
    expect(output.errorCode == 0 && output.controlCmd.targetSteer > 0.0,
        "a path at positive local Y must command positive road-wheel angle");
  }
}

} // namespace

int main() {
  verifyFeedforwardAndSafety();
  verifyReverseHeading();
  verifyLateralSign();
}
