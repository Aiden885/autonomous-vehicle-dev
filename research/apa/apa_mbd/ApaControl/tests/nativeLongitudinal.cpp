#include "ApaControl.hpp"
#include "nativeLongitudinalAdapter.hpp"

extern "C" {
#include <apaMocoActuator.h>
#include <apaMocoExecution.h>
#include <apaMocoParkingControl.h>
}
#include <apaVehicleDefaults.h>

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>

namespace {
using Control = apa::ApaControl;

void expect(bool condition, const char* message) {
  if (!condition) {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

Control::Input straightInput(int gear, double speed) {
  Control::Input input{};
  input.feedback.valid = true;
  input.feedback.timestamp = 1.0;
  input.feedback.speed = gear == 2 ? -speed : speed;
  input.feedback.gear = gear;
  input.feedback.standstill = speed == 0.0;
  input.feedback.standstillDuration = speed == 0.0 ? 0.3 : 0.0;
  input.decisionContext.allowTracking = true;
  input.environment.environmentValid = true;
  input.path.planOk = true;
  input.path.pathType = 1;
  input.path.pointCount = 26;
  for (int i = 0; i < input.path.pointCount; ++i) {
    input.path.pointX[i] = (gear == 2 ? -0.2 : 0.2) * i;
    input.path.gear[i] = gear;
    input.path.targetSpeed[i] = 0.65;
  }
  return input;
}

apa::control::NativeLongitudinalFeedback telemetry(double speed) {
  return {APA_VEHICLE_PROFILE_ID, speed, 0.0, 0.0, 0.02, 0.9};
}

void expectHold(const Control::Output& output, int error) {
  expect(output.errorCode == error && output.actuatorCmd.throttlePedal == 0.0 &&
      output.actuatorCmd.brakePedal == 1.0 && !output.controlCmd.controlActive &&
      output.actuatorCmd.targetSteerWheelAngle == 0.0,
      "rejected native frame must publish a full hold");
}

/** @brief Compute the expected output with separate, direct calls to the vendor primitives. */
void compareDirect(int gear, double speed) {
  auto input = straightInput(gear, speed);
  auto sample = telemetry(speed);
  const int direction = gear == 2 ? -1 : 1;
  sample.longitudinalAcceleration = direction * 0.04;
  sample.gravityAlongVehicle = -direction * 0.12;
  ApaMocoParkingControlParam_t calibrated{};
  apaMocoParkingControlDefaultParam(&calibrated);
  calibrated.Longi.CycleTime = static_cast<float>(sample.cycleTime);
  calibrated.Longi.SpeedUpperLimit = 0.8f;
  calibrated.Longi.SpeedLowerLimit = -0.8f;
  calibrated.Longi.ForwardRefSpeed = 0.65f;
  calibrated.Longi.AccelerationUpperLimit = 0.9f;
  calibrated.Longi.AccelerationLowerLimit = -0.9f;
  calibrated.Longi.StopDeceleration = 0.9f;

  Control control{};
  Control standardEntry{};
  Control::Output output{};
  ApaMocoLongiCtrlV2State_t longi{};
  ApaMocoActuatorState_t actuator{};
  for (int i = 0; i < 12; ++i) {
    ApaMocoParkingControlInput_t motion{};
    motion.VehicleSpeed = static_cast<float>(input.feedback.speed);
    motion.VehicleAcceleration = static_cast<float>(sample.longitudinalAcceleration);
    const auto braking = apaMocoParkingBrakingProfile(motion.VehicleSpeed, motion.VehicleAcceleration,
        longi.LastAcceleration, &calibrated);
    auto tuning = calibrated.Longi;
    const float endCap = apaMocoParkingSpeedForDistance(&motion, &calibrated, longi.LastAcceleration,
        5.0f + tuning.StandstillSpeedThreshold * apaMocoParkingSpeedResponseTime(&calibrated), direction);
    tuning.SpeedUpperLimit = std::min(endCap, tuning.SpeedUpperLimit);
    tuning.SpeedLowerLimit = std::max(-endCap, tuning.SpeedLowerLimit);
    ApaMocoLongiCtrlV2Input_t request{};
    request.CtrlPhase = APA_MOCO_TRACK;
    request.ApaStpNow = request.ApaStpNum = 1;
    request.ApaGoDir = direction;
    request.Dist2Go = request.SegmentLength = request.GoalDistance = 5.0f;
    request.BrakeDistance = braking.Distance;
    request.ParkingCate = 1;
    request.VehicleSpeed = motion.VehicleSpeed;
    request.VehicleAcceleration = motion.VehicleAcceleration;
    request.GearPos = request.TargetGearReq = gear;
    ApaMocoLongiCtrlV2Output_t expected{};
    apaMocoLongiCtrlV2(&request, &tuning, &longi, &expected);
    ApaMocoActuatorInput_t pedals{};
    pedals.VehicleSpeed = motion.VehicleSpeed;
    pedals.VehicleMotionSpeed = static_cast<float>(sample.motionSpeed);
    pedals.VehicleAcceleration = motion.VehicleAcceleration;
    pedals.GravityAcceleration = static_cast<float>(sample.gravityAlongVehicle);
    pedals.TargetSpeed = expected.TargetSpeed;
    pedals.TargetAcceleration = expected.TargetAcceleration;
    pedals.SpeedLimit = 0.8f;
    pedals.CycleTime = calibrated.Longi.CycleTime;
    pedals.FeedbackGear = pedals.TargetGear = gear;
    pedals.Enable = expected.ControlEnabled != 0;
    pedals.StopReq = expected.StopReq != 0;
    ApaMocoActuatorOutput_t expectedActuator{};
    apaMocoActuate(&pedals, &actuator, &expectedActuator);

    apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
    expect(output.errorCode == 0 && output.controlCmd.controlActive,
        "native comparator fixture must admit motion");
    expect(std::abs(output.controlCmd.targetSpeed - std::abs(expected.TargetSpeed)) < 1e-6 &&
        std::abs(output.controlCmd.targetAcceleration - expected.TargetAcceleration) < 1e-6,
        "MBD speed and acceleration must match the vendor longitudinal primitive");
    expect(std::abs(output.actuatorCmd.throttlePedal - expectedActuator.Throttle) < 1e-6 &&
        std::abs(output.actuatorCmd.brakePedal - expectedActuator.Brake) < 1e-6 &&
        output.actuatorCmd.gearCommand == expectedActuator.Gear &&
        output.actuatorCmd.handbrake == expectedActuator.HandBrake,
        "MBD pedal commands must match the stateful vendor actuator primitive");
    auto standardInput = input;
    auto& feedback = standardInput.feedback.native;
    feedback.present = true;
    std::copy_n(sample.vehicleProfileId, std::strlen(sample.vehicleProfileId),
        feedback.vehicleProfileId.data());
    feedback.frameId = static_cast<std::uint64_t>(i + 1);
    feedback.motionSpeed = sample.motionSpeed;
    feedback.longitudinalAcceleration = sample.longitudinalAcceleration;
    feedback.roadGravityX = sample.gravityAlongVehicle;
    feedback.cycleTime = sample.cycleTime;
    feedback.maxAbsAcceleration = sample.maxAbsAcceleration;
    Control::Output standardOutput{};
    standardEntry.run(standardInput, standardOutput);
    expect(standardOutput.errorCode == 0 && standardOutput.committedProjectionValid &&
        std::abs(standardOutput.actuatorCmd.throttlePedal - expectedActuator.Throttle) < 1e-6 &&
        std::abs(standardOutput.actuatorCmd.brakePedal - expectedActuator.Brake) < 1e-6,
        "default run must use vendor actuator with the validated native feedback");
    if (i == 11) {
      standardInput.feedback.timestamp += sample.cycleTime;
      standardEntry.run(standardInput, standardOutput);
      expectHold(standardOutput, 302);
    }
    apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
    expect(std::abs(output.actuatorCmd.throttlePedal - expectedActuator.Throttle) < 1e-6,
        "identical replay must not advance actuator state");
    input.feedback.timestamp += sample.cycleTime;
  }
  input.feedback.native = {};
  input.feedback.timestamp += sample.cycleTime;
  standardEntry.run(input, output);
  expectHold(output, 302);
  standardEntry.getSub().executeTracking.resetState();
  input.path.recoveryPrefixLength = 0.3;
  standardEntry.run(input, output);
  expectHold(output, 305);
}

void verifyRejections() {
  Control control{};
  auto input = straightInput(1, 0.35);
  auto sample = telemetry(0.35);
  Control::Output output{};
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expect(output.errorCode == 0 && output.actuatorCmd.throttlePedal > 0.0,
      "clear accepted native frame must produce traction");
  sample.gravityAlongVehicle = 0.1;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 5);
  input.feedback.timestamp += sample.cycleTime;
  control.run(input, output);
  expectHold(output, 302);
  input.feedback.timestamp += sample.cycleTime;
  input.environment.obstaclePointCount = 1;
  input.environment.pointX[0] = 2.0;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 301);
  input.environment.obstaclePointCount = 0;
  input.feedback.timestamp += sample.cycleTime;
  auto invalid = sample;
  invalid.maxAbsAcceleration = std::numeric_limits<double>::quiet_NaN();
  apa::control::runControlWithNativeLongitudinal(control, input, invalid, output);
  expectHold(output, 302);

  control.getSub().executeTracking.resetState();
  input = straightInput(1, 1.2);
  sample = telemetry(1.2);
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 304);
  input.feedback.timestamp += sample.cycleTime;
  input.feedback.speed = sample.motionSpeed = 0.35;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 304);
}

void verifyModeAndGearSafety() {
  Control control{};
  auto input = straightInput(1, 0.35);
  auto sample = telemetry(0.35);
  Control::Output output{};
  control.run(input, output);
  expect(output.errorCode == 0 && output.actuatorCmd.throttlePedal > 0.0,
      "ordinary typed inputs must retain their existing controller");
  const double lastTick = input.feedback.timestamp;
  input.feedback.timestamp -= sample.cycleTime;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 5);
  input.feedback.timestamp = lastTick;
  control.run(input, output);
  expectHold(output, 5);
  input.feedback.timestamp += 2.0 * sample.cycleTime;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 302);

  control.getSub().executeTracking.resetState();
  input = straightInput(1, 0.0);
  input.feedback.gear = 3;
  sample = telemetry(0.10);
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expect(output.actuatorCmd.throttlePedal == 0.0 && output.actuatorCmd.brakePedal == 1.0 &&
      !output.actuatorCmd.handbrake && output.actuatorCmd.gearCommand != 1,
      "3D motion must prevent a shift or handbrake despite zero longitudinal speed");
  input.feedback.timestamp += sample.cycleTime;
  sample.vehicleProfileId = "unverified";
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 302);
  expect(!output.actuatorCmd.handbrake, "unknown profile must not command the handbrake");
  input.feedback.timestamp += sample.cycleTime;
  sample = apa::control::NativeLongitudinalFeedback{.vehicleProfileId = APA_VEHICLE_PROFILE_ID};
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 302);
}

void verifySparseReverseProjection() {
  Control control{};
  auto input = straightInput(2, 0.50);
  const auto sample = telemetry(0.50);
  for (int i = 0; i < input.path.pointCount; ++i) input.path.pointX[i] = -0.38 * i;
  Control::Output output{};
  for (int i = 0; i <= 100; ++i) {
    input.feedback.vehicleX = -0.01 * i;
    input.feedback.timestamp = 1.0 + i * sample.cycleTime;
    apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
    expect(output.errorCode == 0 && output.committedProjectionValid &&
        std::abs(output.committedSegmentProgressM - 0.01 * i) < 1.0e-6,
        "sparse reverse route must use previous projection, not previous waypoint");
  }
  input.feedback.vehicleY = 1.0;
  input.feedback.timestamp += sample.cycleTime;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 302);
  input.feedback.vehicleY = 0.0;
  input.feedback.vehicleX = -1.02;
  input.feedback.timestamp += sample.cycleTime;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expect(output.errorCode == 0 && output.committedProjectionValid,
      "a rejected projection must not replace the previous committed progress");
  control.getSub().executeTracking.resetState();
  input.feedback.vehicleX = -0.31;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 302);
}

void verifySparseReverseCurveReference() {
  Control control{};
  auto input = straightInput(2, 0.50);
  const auto sample = telemetry(0.50);
  constexpr double radius = 4.8;
  for (int i = 0; i < input.path.pointCount; ++i) {
    const double yaw = 0.38 * i / radius;
    input.path.pointX[i] = -radius * std::sin(yaw);
    input.path.pointY[i] = radius * (std::cos(yaw) - 1.0);
    input.path.pointYaw[i] = yaw;
    input.path.curvature[i] = -1.0 / radius;
  }
  Control::Output output{};
  for (int i = 0; i <= 20; ++i) {
    input.feedback.timestamp = 1.0 + i * sample.cycleTime;
    apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  }
  expect(output.errorCode == 0 &&
      std::abs(output.controlCmd.targetSteer + std::atan(APA_VEHICLE_WHEELBASE_M / radius)) < 1.0e-6,
      "an on-path reverse pose must not treat preview curvature as lateral or heading error");
}

void verifyStoppedOutsideSegmentEnd() {
  struct Sample {
    Control::Output output;
    apa::ApaNativeLongitudinalState before;
    apa::ApaNativeLongitudinalState after;
  };
  const auto run = [](bool cusp, double x, double y, double dwell, int measuredGear = 2, double yaw = 0.0) {
    Control control{};
    auto input = straightInput(2, 0.0);
    if (cusp) {
      for (int i = 6; i < input.path.pointCount; ++i) {
        input.path.pointX[i] = -1.2 + 0.2 * (i - 6);
        input.path.gear[i] = 1;
      }
    }
    input.feedback.vehicleX = x;
    input.feedback.vehicleY = y;
    input.feedback.vehicleYaw = yaw;
    input.feedback.gear = measuredGear;
    input.feedback.standstillDuration = dwell;
    auto state = control.getSub().executeTracking.getState();
    const int referenceIndex = static_cast<int>(-x / 0.2);
    state.currentTargetIndex = referenceIndex;
    state.nativeLongitudinal.projectionIndex = referenceIndex;
    state.nativeLongitudinal.projectionProgress = 0.2 * referenceIndex;
    state.nativeLongitudinal.throttle = 0.12;
    state.nativeLongitudinal.brake = 0.25;
    state.nativeLongitudinal.bias = 0.04;
    state.nativeLongitudinal.integralError = 0.03;
    state.nativeLongitudinal.direction = -1;
    control.getSub().executeTracking.setState(state);
    Control::Output output{};
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.0), output);
    const Sample sample{output, state.nativeLongitudinal,
                       control.getSub().executeTracking.getState().nativeLongitudinal};
    Control::Output duplicate{};
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.0), duplicate);
    expect(duplicate.errorCode == output.errorCode &&
        duplicate.actuatorCmd.gearCommand == output.actuatorCmd.gearCommand,
        "same-frame replay must preserve the original stall or hold verdict");
    return sample;
  };
  const auto stalled = run(true, -1.1929578304, 0.101002968, 0.20);
  expectHold(stalled.output, 306);
  expect(stalled.output.emergencyTriggered && stalled.output.actuatorCmd.gearCommand == 2 &&
      !stalled.output.committedProjectionValid &&
      stalled.before.projectionProgress == stalled.after.projectionProgress &&
      stalled.before.projectionIndex == stalled.after.projectionIndex &&
      stalled.before.throttle == stalled.after.throttle && stalled.before.brake == stalled.after.brake &&
      stalled.before.bias == stalled.after.bias && stalled.before.integralError == stalled.after.integralError,
      "an outside-cusp stop must hold the measured gear and discard the motion proposal");
  const auto endpoint = run(false, -4.993, 0.101, 0.20);
  expectHold(endpoint.output, 306);
  expect(endpoint.output.emergencyTriggered && !endpoint.output.trackingFinished,
      "an outside-endpoint stop must request recovery instead of finishing");
  expectHold(run(false, -4.993, 0.0, 0.20, 2, 0.04).output, 306);
  const auto early = run(true, 0.0, 0.0, 0.50);
  expect(early.output.errorCode == 0 && early.output.controlCmd.targetSpeed > 0.0,
      "a stationary start must not be diagnosed as a cusp stall");
  const auto waitingGear = run(true, -1.193, 0.101, 0.50, 1);
  expect(waitingGear.output.errorCode == 0 && waitingGear.output.actuatorCmd.gearCommand == 2 &&
      waitingGear.output.actuatorCmd.throttlePedal == 0.0, "ordinary gear confirmation must not raise a stall");
  const auto inside = run(true, -1.193, 0.098, 0.20);
  expect(inside.output.errorCode == 0 && inside.output.actuatorCmd.gearCommand == 1 &&
      inside.output.actuatorCmd.brakePedal == 1.0, "inside and stopped must still shift normally");
  const auto poseDwell = run(true, -1.193, 0.101, 0.19);
  expect(poseDwell.output.errorCode == 0 && poseDwell.output.actuatorCmd.gearCommand == 2,
      "a marginal duration must not raise a stall before the hold dwell");
}

void verifyCuspStopPrecision() {
  const auto runCase = [](const apa::ParkingPathData& path, int segLenCount, double stepSize,
      double rem, double lateral, double speed, double dwell, bool standstill) {
    Control control{};
    auto input = straightInput(2, std::abs(speed));
    input.path = path;
    const double segChord = stepSize * segLenCount;
    const double progress = std::max(0.0, segChord - rem);
    input.feedback.vehicleX = -(segChord - rem);
    input.feedback.vehicleY = lateral;
    input.feedback.vehicleYaw = 0.0;
    input.feedback.gear = 2;
    input.feedback.speed = speed;
    input.feedback.standstill = standstill;
    input.feedback.standstillDuration = dwell;
    auto state = control.getSub().executeTracking.getState();
    const int refIndex = std::clamp(static_cast<int>(progress / stepSize), 0, segLenCount - 1);
    state.currentTargetIndex = refIndex;
    state.segmentStartIndex = 0;
    state.nativeLongitudinal.projectionIndex = refIndex;
    state.nativeLongitudinal.projectionProgress = std::min(progress, segChord);
    state.nativeLongitudinal.direction = -1;
    control.getSub().executeTracking.setState(state);
    Control::Output output{};
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(std::abs(speed)), output);
    return output;
  };

  // 1. Intermediate R->D cusp (chord = 0.64 m, like HT slot-901).
  apa::ParkingPathData htPath{};
  htPath.planOk = true;
  htPath.pathType = 2;
  htPath.pointCount = 16;
  for (int i = 0; i < 8; ++i) {
    htPath.pointX[i] = -0.08 * i;
    htPath.gear[i] = 2;
    htPath.targetSpeed[i] = 0.30;
  }
  for (int i = 8; i < 16; ++i) {
    htPath.pointX[i] = -0.64 + 0.08 * (i - 8);
    htPath.gear[i] = 1;
    htPath.targetSpeed[i] = 0.30;
  }
  const auto rem9Moving = runCase(htPath, 8, 0.08, 0.09, 0.0, -0.05, 0.0, false);
  expect(rem9Moving.errorCode == 0 && rem9Moving.controlCmd.targetSpeed > 0.0 &&
      rem9Moving.actuatorCmd.gearCommand == 2,
      "9 cm before 0.64 m cusp must continue creeping instead of stopping early");
  const auto rem9Dip = runCase(htPath, 8, 0.08, 0.09, 0.0, 0.0, 0.0, true);
  expect(rem9Dip.errorCode == 0 && rem9Dip.controlCmd.targetSpeed > 0.0 &&
      rem9Dip.actuatorCmd.gearCommand == 2,
      "brief standstill dip 9 cm before cusp must not latch an early brake");
  const auto rem5Moving = runCase(htPath, 8, 0.08, 0.05, 0.0, -0.05, 0.0, false);
  expect(rem5Moving.errorCode == 0 && rem5Moving.controlCmd.targetSpeed > 0.0 &&
      rem5Moving.actuatorCmd.gearCommand == 2,
      "5 cm before 0.64 m cusp must continue creeping");
  const auto rem24Stop = runCase(htPath, 8, 0.08, 0.024, 0.0, -0.03, 0.0, false);
  expect(rem24Stop.errorCode == 0 && rem24Stop.controlCmd.targetSpeed == 0.0 &&
      rem24Stop.actuatorCmd.brakePedal == 1.0 && rem24Stop.actuatorCmd.gearCommand == 2,
      "2.4 cm before cusp must command full stop before shifting");
  const auto rem24Shift = runCase(htPath, 8, 0.08, 0.024, 0.0, 0.0, 0.20, true);
  expect(rem24Shift.errorCode == 0 && rem24Shift.actuatorCmd.gearCommand == 1 &&
      rem24Shift.actuatorCmd.brakePedal == 1.0,
      "2.4 cm before cusp held for 0.20 s must shift cleanly");
  const auto overshootStop = runCase(htPath, 8, 0.08, -0.01, 0.0, -0.02, 0.0, false);
  expect(overshootStop.errorCode == 0 && overshootStop.controlCmd.targetSpeed == 0.0 &&
      overshootStop.actuatorCmd.brakePedal == 1.0 && overshootStop.actuatorCmd.gearCommand == 2,
      "1 cm overshoot past cusp must stop immediately instead of driving past");
  const auto overshootShift = runCase(htPath, 8, 0.08, -0.01, 0.0, 0.0, 0.20, true);
  expect(overshootShift.errorCode == 0 && overshootShift.actuatorCmd.gearCommand == 1 &&
      overshootShift.actuatorCmd.brakePedal == 1.0,
      "1 cm overshoot held for 0.20 s must shift cleanly");

  // 2. Lateral offset at cusp (like vertical slot-129 cusp #2).
  const auto latInside = runCase(htPath, 8, 0.08, 0.020, 0.095, 0.0, 0.20, true);
  expect(latInside.errorCode == 0 && latInside.actuatorCmd.gearCommand == 1 &&
      latInside.actuatorCmd.brakePedal == 1.0,
      "cusp within 0.10 m Euclidean radius and 0.025 m along-track must shift cleanly");
  const auto latOutside = runCase(htPath, 8, 0.08, 0.007, 0.105, 0.0, 0.20, true);
  expectHold(latOutside, 306);
  expect(latOutside.actuatorCmd.gearCommand == 2,
      "cusp outside 0.10 m Euclidean radius must still trigger 306 and hold gear");

  // 3. Short segment (chord = 0.10 m -> cuspTolerance = 0.02 m < 0.025 m).
  apa::ParkingPathData shortPath{};
  shortPath.planOk = true;
  shortPath.pathType = 2;
  shortPath.pointCount = 3;
  shortPath.pointX = {0.0, -0.10, 0.50};
  shortPath.gear = {2, 1, 1};
  shortPath.targetSpeed = {0.30, 0.30, 0.0};
  const auto shortRem5 = runCase(shortPath, 1, 0.10, 0.05, 0.0, -0.05, 0.0, false);
  expect(shortRem5.errorCode == 0 && shortRem5.controlCmd.targetSpeed > 0.0 &&
      shortRem5.actuatorCmd.gearCommand == 2,
      "short segment at 5 cm remaining must keep driving");
  const auto shortRem22 = runCase(shortPath, 1, 0.10, 0.022, 0.0, -0.05, 0.0, false);
  expect(shortRem22.errorCode == 0 && shortRem22.controlCmd.targetSpeed > 0.0 &&
      shortRem22.actuatorCmd.gearCommand == 2,
      "short segment outside 0.02 m cuspTolerance must keep driving");
  const auto shortShift = runCase(shortPath, 1, 0.10, 0.015, 0.0, 0.0, 0.20, true);
  expect(shortShift.errorCode == 0 && shortShift.actuatorCmd.gearCommand == 1 &&
      shortShift.actuatorCmd.brakePedal == 1.0,
      "short segment within 0.02 m cuspTolerance held 0.20 s must shift cleanly");
}

void verifyTerminalStop() {
  const auto stepAt = [](double distance, double yaw, double speed, double stoppedTime,
      double lateral = 0.0, int gear = 2, double lastSteer = 0.0) {
    Control control{};
    auto input = straightInput(gear, speed);
    input.feedback.vehicleX = (gear == 2 ? -1.0 : 1.0) * (5.0 - distance);
    input.feedback.vehicleY = lateral;
    input.feedback.vehicleYaw = yaw;
    input.feedback.standstillDuration = stoppedTime;
    auto state = control.getSub().executeTracking.getState();
    const int referenceIndex = static_cast<int>((5.0 - distance) / 0.2);
    state.currentTargetIndex = referenceIndex;
    state.lastSteerOutput = lastSteer;
    state.nativeLongitudinal.projectionIndex = referenceIndex;
    state.nativeLongitudinal.projectionProgress = 0.2 * referenceIndex;
    control.getSub().executeTracking.setState(state);
    Control::Output output{};
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(speed), output);
    expect(output.errorCode == 0, "terminal fixture must pass normal projection and safety checks");
    return output;
  };
  const auto approaching = stepAt(0.14, 0.02, 0.08, 0.0);
  expect(!approaching.trackingFinished && approaching.controlCmd.targetSpeed > 0.0,
      "14 cm away must continue creeping instead of commanding a terminal stop");
  const auto insidePose = stepAt(0.09, 0.02, 0.08, 0.0);
  expect(!insidePose.trackingFinished && insidePose.controlCmd.targetSpeed > 0.0,
      "a moving car at 9 cm is inside the acceptance zone but not yet in the brake zone");
  const auto braking = stepAt(0.079, 0.02, 0.08, 0.0);
  expect(!braking.trackingFinished && braking.controlCmd.targetSpeed == 0.0 &&
      braking.actuatorCmd.brakePedal == 1.0, "valid pose below 8 cm must command braking, not completion");
  expect(!stepAt(0.079, 0.02, 0.0, 0.19).trackingFinished,
      "the vehicle must hold still for the required dwell");
  expect(stepAt(0.079, 0.02, 0.0, 0.2).trackingFinished,
      "an in-tolerance pose held for 200 ms must complete");
  expect(!stepAt(0.079, 0.036, 0.0, 0.3).trackingFinished,
      "a yaw error above two degrees must not complete");
  const auto yawCorrection = stepAt(0.11, 0.033, 0.08, 0.0, 0.040);
  expect(yawCorrection.controlCmd.targetSpeed > 0.0 && yawCorrection.controlCmd.targetSteer > 0.0,
      "terminal reverse steering must correct positive yaw instead of chasing four centimeters of cross track");
  const auto straightMismatch = stepAt(0.53, 0.026, 0.08, 0.0, 0.044);
  expect(straightMismatch.controlCmd.targetSpeed > 0.0 && straightMismatch.controlCmd.targetSteer > 0.0,
      "straight terminal reverse approach must correct conflicting yaw before the final 20 cm");
  const auto mirrored = stepAt(0.53, -0.026, 0.08, 0.0, -0.044);
  expect(mirrored.controlCmd.targetSpeed > 0.0 && mirrored.controlCmd.targetSteer < 0.0,
      "terminal yaw priority must work in both steering directions");
  const auto forward = stepAt(0.53, 0.026, 0.08, 0.0, -0.044, 1);
  expect(forward.controlCmd.targetSpeed > 0.0 && forward.controlCmd.targetSteer < 0.0,
      "forward terminal yaw uses the opposite steering sign from reverse");
  const auto aligned = stepAt(0.53, 0.0, 0.08, 0.0, 0.044);
  expect(aligned.controlCmd.targetSteer < 0.0,
      "an already aligned vehicle must still correct cross track");
  const auto outsideTerminal = stepAt(1.45, 0.026, 0.08, 0.0, 0.044);
  expect(outsideTerminal.controlCmd.targetSteer < 0.0,
      "the normal lateral feedback balance must remain unchanged outside the terminal approach");
  // Straight-terminal heading gain boost (up to 5x) must act only inside the straight end zone.
  const auto boostedHeading = stepAt(0.45, 0.07, 0.08, 0.0, 0.0, 2, 0.50);
  expect(boostedHeading.controlCmd.targetSteer > 0.45,
      "straight terminal heading gain must boost steering above unboosted 1.5 * 0.07");
  const auto outsideBoost = stepAt(1.45, 0.07, 0.08, 0.0, 0.0, 2, 0.10);
  expect(std::abs(outsideBoost.controlCmd.targetSteer - 0.105) < 1.0e-4,
      "heading gain must remain unboosted outside the terminal straight zone");
  const auto deadbandBoost = stepAt(0.45, 0.005, 0.08, 0.0, 0.0, 2, 0.0);
  expect(std::abs(deadbandBoost.controlCmd.targetSteer - 0.0075) < 1.0e-4,
      "heading gain must remain unboosted inside the 0.5 degree deadband");
}

void verifyLivePrediction() {
  Control control{};
  auto input = straightInput(1, 0.35);
  auto sample = telemetry(0.35);
  Control::Output output{};
  input.environment.liveScene.present = true;
  input.environment.liveScene.version = 12;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expect(output.errorCode == 0 && output.actuatorCmd.throttlePedal > 0.0,
      "live safety must admit the clear native actuator proposal");
  const double throttle = control.getSub().executeTracking.getState().nativeLongitudinal.throttle;
  input.feedback.timestamp += sample.cycleTime;
  ++input.environment.liveScene.version;
  input.environment.obstaclePointCount = 1;
  input.environment.pointX[0] = 2.0;
  apa::control::runControlWithNativeLongitudinal(control, input, sample, output);
  expectHold(output, 301);
  expect(control.getSub().executeTracking.getState().nativeLongitudinal.throttle == throttle,
      "live safety rejection must not commit native pedal history");
}
void verifyNonfiniteTypedFeedback() {
  Control control;
  auto input = straightInput(1, 0.35);
  auto& measured = input.feedback.native;
  measured.present = true;
  std::copy_n(APA_VEHICLE_PROFILE_ID, std::strlen(APA_VEHICLE_PROFILE_ID), measured.vehicleProfileId.begin());
  measured.frameId = 1;
  measured.motionSpeed = 0.35;
  measured.cycleTime = 0.02;
  measured.maxAbsAcceleration = 0.9;
  Control::Output output;
  input.feedback.vehicleYaw = std::numeric_limits<double>::infinity();
  std::feclearexcept(FE_ALL_EXCEPT);
  control.run(input, output);
  expect(std::fetestexcept(FE_INVALID) == 0, "infinite yaw must not reach gravity projection");
  expectHold(output, 5);

  control.getSub().executeTracking.resetState();
  input.feedback.vehicleYaw = 0.0;
  measured.roadGravityY = std::numeric_limits<double>::infinity();
  std::feclearexcept(FE_ALL_EXCEPT);
  control.run(input, output);
  expect(std::fetestexcept(FE_INVALID) == 0, "nonfinite slope must not reach gravity projection");
  expectHold(output, 302);
}
} // namespace

int main(int argc, char* argv[]) {
  if (argc == 2 && std::strcmp(argv[1], "live") == 0) {
    verifyLivePrediction();
  } else {
    compareDirect(1, 0.35);
    compareDirect(2, 0.35);
    compareDirect(1, 0.0);
    verifyRejections();
    verifyModeAndGearSafety();
    verifySparseReverseProjection();
    verifySparseReverseCurveReference();
    verifyTerminalStop();
    verifyStoppedOutsideSegmentEnd();
    verifyCuspStopPrecision();
    verifyNonfiniteTypedFeedback();
  }
}
