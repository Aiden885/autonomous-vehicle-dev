#include "ApaControl.hpp"
#include "nativeLongitudinalAdapter.hpp"

extern "C" {
#include <apaEnums.h>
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

void verifyCuspBrakeLatchHysteresis() {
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
  const double chord = 0.64;

  Control control{};
  auto input = straightInput(2, 0.03);
  input.path = htPath;
  input.feedback.vehicleX = -(chord - 0.0253);
  input.feedback.vehicleY = 0.013;
  input.feedback.vehicleYaw = 0.0;
  input.feedback.gear = 2;
  input.feedback.speed = -0.03;
  input.feedback.standstill = false;
  input.feedback.standstillDuration = 0.0;
  Control::Output output{};
  auto state = control.getSub().executeTracking.getState();
  state.currentTargetIndex = 7;
  state.segmentStartIndex = 0;
  state.nativeLongitudinal.projectionIndex = 7;
  state.nativeLongitudinal.projectionProgress = chord - 0.0253;
  state.nativeLongitudinal.direction = -1;
  control.getSub().executeTracking.setState(state);

  // Frame 0: outside 0.025 m entry without latch -> keep creeping.
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.03), output);
  expect(output.errorCode == 0 && output.controlCmd.targetSpeed > 0.0 &&
      output.actuatorCmd.gearCommand == 2 &&
      !control.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
      "2.53 cm before cusp without latch must keep creeping");

  // Frame 1: cross inside 0.025 m -> latch full brake immediately.
  input.feedback.timestamp += 0.02;
  input.feedback.vehicleX = -(chord - 0.0249);
  input.feedback.speed = -0.02;
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.02), output);
  expect(output.errorCode == 0 && output.controlCmd.targetSpeed == 0.0 &&
      output.actuatorCmd.brakePedal == 1.0 && output.actuatorCmd.gearCommand == 2 &&
      control.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
      "2.49 cm before cusp must latch full brake");

  // Duplicate timestamp replay must preserve latch state.
  Control::Output replay{};
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.02), replay);
  expect(replay.errorCode == 0 && replay.controlCmd.targetSpeed == 0.0 &&
      replay.actuatorCmd.brakePedal == 1.0 &&
      control.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
      "replay at cusp must preserve brake latch");

  // Frames 2..11: rebound to 2.53 cm inside 5 cm hysteresis band -> hold full brake until 0.20 s dwell.
  input.feedback.vehicleX = -(chord - 0.0253);
  input.feedback.speed = 0.0;
  input.feedback.standstill = true;
  for (int k = 1; k <= 10; ++k) {
    input.feedback.timestamp += 0.02;
    input.feedback.standstillDuration = 0.02 * k;
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.0), output);
    const int expectedGear = k == 10 ? 1 : 2;
    expect(output.errorCode == 0 && output.controlCmd.targetSpeed == 0.0 &&
        output.actuatorCmd.brakePedal == 1.0 && output.actuatorCmd.gearCommand == expectedGear &&
        control.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
        "rebound to 2.53 cm inside hysteresis band must stay braked and shift at 0.20 s");
  }

  // Frame 12: measured gear confirms D -> segment shifts and latch clears.
  input.feedback.timestamp += 0.02;
  input.feedback.gear = 1;
  input.feedback.standstillDuration = 0.22;
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.0), output);
  const auto afterShift = control.getSub().executeTracking.getState();
  expect(output.errorCode == 0 && afterShift.segmentStartIndex == 8 &&
      !afterShift.nativeLongitudinal.cuspBrakeLatched,
      "completed cusp shift must advance segmentStartIndex and clear brake latch");

  // Rollback beyond 5 cm hysteresis band must release latch.
  Control rollback{};
  auto rbIn = straightInput(2, 0.02);
  rbIn.path = htPath;
  rbIn.feedback.vehicleX = -(chord - 0.0249);
  rbIn.feedback.speed = -0.02;
  rbIn.feedback.standstill = false;
  auto rbState = rollback.getSub().executeTracking.getState();
  rbState.currentTargetIndex = 7;
  rbState.nativeLongitudinal.projectionIndex = 7;
  rbState.nativeLongitudinal.projectionProgress = chord - 0.0249;
  rbState.nativeLongitudinal.direction = -1;
  rollback.getSub().executeTracking.setState(rbState);
  apa::control::runControlWithNativeLongitudinal(rollback, rbIn, telemetry(0.02), output);
  expect(rollback.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
      "rollback test must start latched");
  rbIn.feedback.timestamp += 0.02;
  rbIn.feedback.vehicleX = -(chord - 0.051);
  apa::control::runControlWithNativeLongitudinal(rollback, rbIn, telemetry(0.02), output);
  expect(output.errorCode == 0 && output.controlCmd.targetSpeed > 0.0 &&
      !rollback.getSub().executeTracking.getState().nativeLongitudinal.cuspBrakeLatched,
      "rollback past 5 cm hysteresis band must release brake latch");
}

void verifyProgressStallGuard() {
  // 1. Positive target speed with +-1.5 cm oscillation for 4.0 s must trigger 306 without committing.
  Control osc{};
  auto input = straightInput(1, 0.02);
  input.feedback.standstill = false;
  input.feedback.standstillDuration = 0.0;
  Control::Output output{};
  apa::ApaNativeLongitudinalState beforeTrigger{};
  for (int frame = 0; frame <= 200; ++frame) {
    input.feedback.timestamp = 1.0 + 0.02 * frame;
    input.feedback.vehicleX = 0.10 + (frame % 2 == 0 ? 0.015 : -0.005);
    if (frame == 200) {
      beforeTrigger = osc.getSub().executeTracking.getState().nativeLongitudinal;
    }
    apa::control::runControlWithNativeLongitudinal(osc, input, telemetry(0.02), output);
    if (frame == 100) {
      const double elapsedBefore =
          osc.getSub().executeTracking.getState().nativeLongitudinal.progressStallElapsed;
      Control::Output dup{};
      apa::control::runControlWithNativeLongitudinal(osc, input, telemetry(0.02), dup);
      expect(dup.errorCode == 0 &&
          osc.getSub().executeTracking.getState().nativeLongitudinal.progressStallElapsed ==
              elapsedBefore,
          "duplicate frame must not advance net-progress stall timer");
    }
    if (frame < 200) {
      expect(output.errorCode == 0 && output.controlCmd.targetSpeed > 0.0,
          "oscillation below 4.0 s must not trigger premature 306");
    } else {
      expectHold(output, 306);
      const auto afterTrigger = osc.getSub().executeTracking.getState().nativeLongitudinal;
      expect(output.emergencyTriggered && output.actuatorCmd.gearCommand == 1 &&
          !output.committedProjectionValid &&
          afterTrigger.projectionProgress == beforeTrigger.projectionProgress &&
          afterTrigger.projectionIndex == beforeTrigger.projectionIndex &&
          afterTrigger.throttle == beforeTrigger.throttle &&
          afterTrigger.brake == beforeTrigger.brake &&
          afterTrigger.bias == beforeTrigger.bias &&
          afterTrigger.integralError == beforeTrigger.integralError,
          "net-progress 306 must hold gear and preserve prior native actuator state");
    }
  }

  // 2. Steady slow creep (>= 2 cm every 0.8 s over 6.0 s) must not false-trigger 306.
  Control creep{};
  input = straightInput(1, 0.025);
  input.feedback.standstill = false;
  for (int frame = 0; frame <= 300; ++frame) {
    input.feedback.timestamp = 1.0 + 0.02 * frame;
    input.feedback.vehicleX = 0.0005 * frame;
    apa::control::runControlWithNativeLongitudinal(creep, input, telemetry(0.025), output);
    expect(output.errorCode == 0 && !output.emergencyTriggered,
        "steady slow creep must not false-trigger net-progress 306");
  }

  // 3. Waiting for gear confirmation (gear != path.gear) for 5.0 s must not false-trigger 306.
  Control waitGear{};
  input = straightInput(1, 0.0);
  input.feedback.gear = 2;
  input.feedback.standstill = true;
  for (int frame = 0; frame <= 250; ++frame) {
    input.feedback.timestamp = 1.0 + 0.02 * frame;
    input.feedback.standstillDuration = 0.02 * frame;
    apa::control::runControlWithNativeLongitudinal(waitGear, input, telemetry(0.0), output);
    expect(output.errorCode == 0 && !output.emergencyTriggered,
        "waiting for gear confirmation must not false-trigger net-progress 306");
  }
}

void verifyDownhillStationaryCreepAndRecoil() {
  // 1a. Direct actuator check (D and R): stationary downhill creep must not apply static brake.
  for (int gear = 1; gear <= 2; ++gear) {
    const int dir = gear == 2 ? -1 : 1;
    ApaMocoActuatorInput_t ain{};
    ain.Enable = true;
    ain.CycleTime = 0.02f;
    ain.SpeedLimit = 1.1f;
    ain.FeedbackGear = ain.TargetGear = gear;
    ain.TargetSpeed = dir * 0.064f;
    ain.TargetAcceleration = dir * 0.096f;
    ain.GravityAcceleration = dir * 0.754f;
    ApaMocoActuatorState_t ast{};
    ast.Direction = dir;
    ast.LaunchHold = false;
    ApaMocoActuatorOutput_t aout{};
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Brake == 0.0f && aout.Throttle > 0.0f,
        "stationary downhill creep without LaunchHold must apply positive throttle and zero brake");
  }

  // 1b. Full ApaControl downhill launch (D and R): immediate throttle buildup and LaunchHold release <= 35 frames.
  for (int gear = 1; gear <= 2; ++gear) {
    const int dir = gear == 2 ? -1 : 1;
    Control ctl{};
    auto input = straightInput(gear, 0.0);
    auto sample = telemetry(0.0);
    sample.gravityAlongVehicle = dir * 0.754;
    Control::Output output{};
    apa::control::runControlWithNativeLongitudinal(ctl, input, sample, output);
    bool throttleReadyBy5 = false;
    bool builtThrottle = false;
    int firstFrame = -1;
    for (int k = 1; k <= 35; ++k) {
      input.feedback.timestamp += sample.cycleTime;
      apa::control::runControlWithNativeLongitudinal(ctl, input, sample, output);
      expect(output.errorCode == 0 && output.controlCmd.targetSpeed > 0.0,
          "stationary downhill launch must stay active without error");
      if (k == 5 && output.actuatorCmd.throttlePedal >= 0.10) {
        throttleReadyBy5 = true;
      }
      if (!builtThrottle && output.actuatorCmd.throttlePedal > 0.0 && output.actuatorCmd.brakePedal == 0.0) {
        builtThrottle = true;
        firstFrame = k;
      }
    }
    expect(throttleReadyBy5 && builtThrottle && firstFrame <= 35,
        "stationary downhill launch must reach >=0.10 throttle by frame 5 and release brake within 35 frames");
  }

  // 2. Moving downhill slightly above target speed (D and R): stays in gravity-feedforward branch and must brake.
  for (int gear = 1; gear <= 2; ++gear) {
    const int dir = gear == 2 ? -1 : 1;
    Control ctl{};
    auto input = straightInput(gear, 0.08);
    input.feedback.standstill = false;
    input.feedback.standstillDuration = 0.0;
    for (int i = 0; i < input.path.pointCount; ++i) {
      input.path.targetSpeed[i] = 0.06;
    }
    auto sample = telemetry(0.08);
    sample.gravityAlongVehicle = dir * 0.754;
    Control::Output output{};
    apa::control::runControlWithNativeLongitudinal(ctl, input, sample, output);
    expect(output.errorCode == 0 && output.actuatorCmd.brakePedal > 0.0 &&
        output.actuatorCmd.throttlePedal == 0.0,
        "moving downhill above target speed must preserve full gravity feedforward braking");
  }

  // 3. Single-frame reverse recoil (-0.066 m/s in D) must be handled by LaunchHold without clearing bias.
  Control recoil{};
  auto in = straightInput(1, 0.0);
  in.feedback.speed = -0.066;
  in.feedback.standstill = false;
  in.feedback.standstillDuration = 0.0;
  auto st = recoil.getSub().executeTracking.getState();
  st.nativeLongitudinal.selected = true;
  st.nativeLongitudinal.bias = 0.25;
  st.nativeLongitudinal.direction = 1;
  recoil.getSub().executeTracking.setState(st);
  Control::Output out{};
  apa::control::runControlWithNativeLongitudinal(recoil, in, telemetry(0.066), out);
  const auto afterRecoil = recoil.getSub().executeTracking.getState().nativeLongitudinal;
  expect(out.errorCode == 0 && out.actuatorCmd.brakePedal >= 0.079 &&
      !afterRecoil.holdPending && afterRecoil.bias > 0.1,
      "small single-frame reverse recoil must brake via LaunchHold without clearing bias");

  // 4. Larger rollback (-0.25 m/s in D) must still hard-block traction with full brake and holdPending.
  Control bigRollback{};
  auto rb = straightInput(1, 0.0);
  rb.feedback.speed = -0.25;
  rb.feedback.standstill = false;
  rb.feedback.standstillDuration = 0.0;
  apa::control::runControlWithNativeLongitudinal(bigRollback, rb, telemetry(0.25), out);
  const auto afterBig = bigRollback.getSub().executeTracking.getState().nativeLongitudinal;
  expect(out.errorCode == 0 && out.actuatorCmd.throttlePedal == 0.0 &&
      out.actuatorCmd.brakePedal == 1.0 && afterBig.holdPending,
      "large reverse rollback must hard-block traction with full brake and holdPending");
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

  // Short corrective replan (like Town15 slot 6 pv=3: 2 pts, chord=0.084 m <= 0.10 m) must launch instead of finishing in place.
  Control shortReplan{};
  auto sr = straightInput(1, 0.0);
  sr.path.pointCount = 2;
  sr.path.pointX = {0.0, 0.084};
  sr.path.pointY = {0.0, 0.0};
  sr.path.pointYaw = {0.0, 0.0};
  sr.path.gear = {1, 1};
  sr.path.targetSpeed = {0.26, 0.0};
  sr.feedback.vehicleX = 0.0;
  sr.feedback.vehicleY = 0.0;
  sr.feedback.vehicleYaw = -0.022;
  sr.feedback.standstill = true;
  sr.feedback.standstillDuration = 0.34;
  Control::Output srOut{};
  apa::control::runControlWithNativeLongitudinal(shortReplan, sr, telemetry(0.0), srOut);
  expect(srOut.errorCode == 0 && !srOut.trackingFinished && srOut.controlCmd.targetSpeed > 0.0,
      "fresh 8.4 cm corrective replan must launch instead of completing in place");
  sr.feedback.timestamp += 0.02;
  sr.feedback.vehicleX = 0.05;
  sr.feedback.standstillDuration = 0.20;
  apa::control::runControlWithNativeLongitudinal(shortReplan, sr, telemetry(0.0), srOut);
  expect(srOut.errorCode == 0 && srOut.trackingFinished && srOut.actuatorCmd.brakePedal == 1.0,
      "corrective replan held stationary past half chord must complete with full brake");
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

void verifyMultiFrameRecoilArrest() {
  Control control{};
  auto input = straightInput(1, 0.0);
  input.feedback.speed = -0.05;
  input.feedback.standstill = false;
  input.feedback.standstillDuration = 0.0;
  auto st = control.getSub().executeTracking.getState();
  st.nativeLongitudinal.selected = true;
  st.nativeLongitudinal.bias = 0.25;
  st.nativeLongitudinal.direction = 1;
  control.getSub().executeTracking.setState(st);

  Control::Output output{};
  // Frames 1 and 2 of small reverse recoil (-0.05 m/s) pass through LaunchHold without clearing bias.
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.05), output);
  auto nl = control.getSub().executeTracking.getState().nativeLongitudinal;
  expect(output.errorCode == 0 && output.actuatorCmd.brakePedal >= 0.079 &&
      !nl.holdPending && nl.bias > 0.1 && nl.recoilFrames == 1,
      "frame 1 of micro-recoil must brake via LaunchHold and record recoilFrames=1");

  input.feedback.timestamp += 0.02;
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.05), output);
  nl = control.getSub().executeTracking.getState().nativeLongitudinal;
  expect(output.errorCode == 0 && output.actuatorCmd.brakePedal >= 0.079 &&
      !nl.holdPending && nl.bias > 0.1 && nl.recoilFrames == 2,
      "frame 2 of micro-recoil must remain allowed and record recoilFrames=2");

  // Same-frame duplicate replay on frame 2 must not increment recoilFrames.
  Control::Output replay{};
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.05), replay);
  nl = control.getSub().executeTracking.getState().nativeLongitudinal;
  expect(replay.errorCode == 0 && nl.recoilFrames == 2 && !nl.holdPending,
      "duplicate replay on recoil frame 2 must not advance recoilFrames");

  // Frames 3 and 4 of sustained reverse motion must force full brake 1.0 and holdPending.
  for (int f = 3; f <= 4; ++f) {
    input.feedback.timestamp += 0.02;
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.05), output);
    nl = control.getSub().executeTracking.getState().nativeLongitudinal;
    expect(output.errorCode == 0 && output.controlCmd.targetSpeed == 0.0 &&
        output.actuatorCmd.throttlePedal == 0.0 && output.actuatorCmd.brakePedal == 1.0 &&
        nl.holdPending && nl.recoilFrames == 3,
        "sustained recoil frame 3+ must force full brake and holdPending");
  }

  // Returning to stationary resets recoilFrames and permits clean re-launch.
  input.feedback.timestamp += 0.02;
  input.feedback.speed = 0.0;
  input.feedback.standstill = true;
  input.feedback.standstillDuration = 0.02;
  apa::control::runControlWithNativeLongitudinal(control, input, telemetry(0.0), output);
  nl = control.getSub().executeTracking.getState().nativeLongitudinal;
  expect(output.errorCode == 0 && output.controlCmd.targetSpeed > 0.0 && nl.recoilFrames == 0,
      "returning to stationary must reset recoilFrames and allow re-launch");

  // Severe single-frame rollback (-0.15 m/s < -0.10 m/s) must hard-block on frame 1.
  Control severe{};
  auto sv = straightInput(1, 0.0);
  sv.feedback.speed = -0.15;
  sv.feedback.standstill = false;
  sv.feedback.standstillDuration = 0.0;
  apa::control::runControlWithNativeLongitudinal(severe, sv, telemetry(0.15), output);
  nl = severe.getSub().executeTracking.getState().nativeLongitudinal;
  expect(output.errorCode == 0 && output.controlCmd.targetSpeed == 0.0 &&
      output.actuatorCmd.throttlePedal == 0.0 && output.actuatorCmd.brakePedal == 1.0 &&
      nl.holdPending,
      "severe single-frame rollback (-0.15 m/s) must apply full brake immediately");
}

void verifyUnifiedTaskGoalReference() {
  // 1. Path endpoint offset 6.6 cm from task target: 7.8 cm before path.end (14.4 cm from task.target)
  //    must NOT stop early whether moving or stationary; 2.0 cm before path.end (8.6 cm from task.target)
  //    held for 0.20 s must finish cleanly.
  const auto makeOffsetInput = [](double egoX, double speed, bool standstill, double dwell) {
    auto input = straightInput(1, speed);
    input.path.hasTaskGoal = true;
    input.path.taskTargetX = 5.066;
    input.path.taskTargetY = 0.0;
    input.path.taskTargetYaw = 0.0;
    input.feedback.vehicleX = egoX;
    input.feedback.standstill = standstill;
    input.feedback.standstillDuration = dwell;
    return input;
  };
  const auto runOnce = [](Control::Input input, double speed) {
    Control control{};
    auto st = control.getSub().executeTracking.getState();
    const int refIdx = std::clamp(static_cast<int>(input.feedback.vehicleX / 0.2), 0, 24);
    st.currentTargetIndex = refIdx;
    st.nativeLongitudinal.projectionIndex = refIdx;
    st.nativeLongitudinal.projectionProgress = 0.2 * refIdx;
    control.getSub().executeTracking.setState(st);
    Control::Output out{};
    apa::control::runControlWithNativeLongitudinal(control, input, telemetry(speed), out);
    expect(out.errorCode == 0, "unified goal fixture must stay error-free");
    return out;
  };

  const auto movingFar = runOnce(makeOffsetInput(4.922, 0.08, false, 0.0), 0.08);
  expect(!movingFar.trackingFinished && movingFar.controlCmd.targetSpeed > 0.0,
      "moving car 7.8 cm from path.end but 14.4 cm from task.target must keep creeping");
  const auto stoppedFar = runOnce(makeOffsetInput(4.922, 0.0, true, 0.25), 0.0);
  expect(!stoppedFar.trackingFinished && stoppedFar.controlCmd.targetSpeed > 0.0,
      "stationary car 7.8 cm from path.end but 14.4 cm from task.target must not latch terminalHold");
  const auto finished = runOnce(makeOffsetInput(4.980, 0.0, true, 0.20), 0.0);
  expect(finished.trackingFinished && finished.actuatorCmd.brakePedal == 1.0,
      "car 2.0 cm from path.end and 8.6 cm from task.target held 0.20 s must finish with full brake");

  // 2. Transient stationary dip at 9.85 cm from identical path.end and task.target must keep creeping.
  auto dipIn = straightInput(1, 0.0);
  dipIn.path.hasTaskGoal = true;
  dipIn.path.taskTargetX = 5.0;
  dipIn.path.taskTargetY = 0.0;
  dipIn.path.taskTargetYaw = 0.0;
  dipIn.feedback.vehicleX = 4.9015;
  dipIn.feedback.standstill = true;
  dipIn.feedback.standstillDuration = 0.22;
  const auto dipOut = runOnce(dipIn, 0.0);
  expect(!dipOut.trackingFinished && dipOut.controlCmd.targetSpeed > 0.0,
      "transient stationary dip at 9.85 cm (> 8 cm stop zone) must continue creeping");

  // 3. ht_out_906 lateral-offset sentinel-speed case: nearest==count-1 with targetSpeed[count-1]==0,
  //    cte=0.06 m, alongRemaining=0.073 m (d_tgt=0.0945 m) must keep creeping instead of stalling.
  auto latOff = straightInput(1, 0.17);
  latOff.path.hasTaskGoal = true;
  latOff.path.taskTargetX = 5.0;
  latOff.path.taskTargetY = 0.0;
  latOff.path.taskTargetYaw = 0.0;
  latOff.path.targetSpeed[latOff.path.pointCount - 2] = 0.30;
  latOff.path.targetSpeed[latOff.path.pointCount - 1] = 0.0;
  latOff.feedback.vehicleX = 5.0 - 0.073;
  latOff.feedback.vehicleY = 0.06;
  latOff.feedback.vehicleYaw = 0.0;
  latOff.feedback.standstill = false;
  latOff.feedback.standstillDuration = 0.0;
  Control latCtl{};
  auto latSt = latCtl.getSub().executeTracking.getState();
  latSt.currentTargetIndex = latOff.path.pointCount - 1;
  latSt.nativeLongitudinal.projectionIndex = latOff.path.pointCount - 2;
  latSt.nativeLongitudinal.projectionProgress = 4.927;
  latCtl.getSub().executeTracking.setState(latSt);
  Control::Output latOut{};
  apa::control::runControlWithNativeLongitudinal(latCtl, latOff, telemetry(0.17), latOut);
  expect(latOut.errorCode == 0 && !latOut.trackingFinished && latOut.controlCmd.targetSpeed > 0.0,
      "lateral offset at nearest==count-1 with sentinel zero speed must keep creeping");

  // 4. All-zero waypoint speeds while stationary and poseReached must finish cleanly (no deadlock).
  auto zeroIn = straightInput(1, 0.0);
  zeroIn.path.hasTaskGoal = true;
  zeroIn.path.taskTargetX = 5.0;
  zeroIn.path.taskTargetY = 0.0;
  zeroIn.path.taskTargetYaw = 0.0;
  zeroIn.path.targetSpeed.fill(0.0);
  zeroIn.feedback.vehicleX = 5.0 - 0.095;
  zeroIn.feedback.standstill = true;
  zeroIn.feedback.standstillDuration = 0.20;
  const auto zeroOut = runOnce(zeroIn, 0.0);
  expect(zeroOut.errorCode == 0 && zeroOut.trackingFinished &&
      zeroOut.actuatorCmd.brakePedal == 1.0,
      "all-zero speed path at poseReached must complete cleanly without deadlocking");

  // 5. Past along-track end (alongRemaining=0.005 m <= 0.02 m) with cte=0.085 m (d_tgt=0.085 m <= 0.10 m)
  //    held for 0.20 s must finish cleanly.
  auto pastIn = straightInput(1, 0.0);
  pastIn.path.hasTaskGoal = true;
  pastIn.path.taskTargetX = 5.0;
  pastIn.path.taskTargetY = 0.0;
  pastIn.path.taskTargetYaw = 0.0;
  pastIn.feedback.vehicleX = 5.0 - 0.005;
  pastIn.feedback.vehicleY = 0.085;
  pastIn.feedback.vehicleYaw = 0.0;
  pastIn.feedback.standstill = true;
  pastIn.feedback.standstillDuration = 0.20;
  const auto pastOut = runOnce(pastIn, 0.0);
  expect(pastOut.errorCode == 0 && pastOut.trackingFinished &&
      pastOut.actuatorCmd.brakePedal == 1.0,
      "pose past along-track stop margin within goal tolerance held 0.20 s must finish");

  // 6. Town15 slot-6 frame-15266 isomorphic recovery case: path.end offset 5.81 cm from task.target,
  //    ego 7.85 cm from path.end and 12.96 cm from task.target, stationary held 0.22 s must NOT finish.
  auto recIn = straightInput(1, 0.0);
  recIn.path.hasTaskGoal = true;
  recIn.path.taskTargetX = 5.0511;
  recIn.path.taskTargetY = 0.0;
  recIn.path.taskTargetYaw = 0.0;
  recIn.feedback.vehicleX = 5.0 - 0.0785;
  recIn.feedback.vehicleY = 0.0;
  recIn.feedback.vehicleYaw = 0.0;
  recIn.feedback.standstill = true;
  recIn.feedback.standstillDuration = 0.22;
  const auto recOut = runOnce(recIn, 0.0);
  expect(recOut.errorCode == 0 && !recOut.trackingFinished &&
      recOut.controlCmd.targetSpeed > 0.0,
      "recovery path with real task goal 12.96 cm away must not complete early at 7.85 cm from path.end");

  // 7. Comfortable yaw stop margin (1.3 deg): inside 8 cm goal circle with |goalYaw|=1.95 deg
  //    (above 1.3 deg, within 2.0 deg) keep creeping while remaining > 1.0 cm; finish once remaining <= 1.0 cm.
  auto yawMarginMoving = straightInput(1, 0.05);
  yawMarginMoving.path.hasTaskGoal = true;
  yawMarginMoving.path.taskTargetX = 5.0;
  yawMarginMoving.path.taskTargetY = 0.0;
  yawMarginMoving.path.taskTargetYaw = 0.0;
  yawMarginMoving.feedback.vehicleX = 5.0 - 0.045;
  yawMarginMoving.feedback.vehicleY = 0.060; // goalDistance = 0.075 m <= 0.08 m, endpointRemaining = 0.045 m > 0.01 m
  yawMarginMoving.feedback.vehicleYaw = 0.034; // 1.948 deg
  yawMarginMoving.feedback.standstill = false;
  yawMarginMoving.feedback.standstillDuration = 0.0;
  const auto yawMarginMovingOut = runOnce(yawMarginMoving, 0.05);
  expect(yawMarginMovingOut.errorCode == 0 && !yawMarginMovingOut.trackingFinished &&
      yawMarginMovingOut.controlCmd.targetSpeed > 0.0,
      "moving pose inside 8 cm with 1.95 deg yaw error and 4.5 cm remaining must keep creeping");

  auto yawMarginStop = yawMarginMoving;
  yawMarginStop.feedback.speed = 0.0;
  yawMarginStop.feedback.vehicleX = 5.0 - 0.008; // endpointRemaining = 0.008 m <= 0.01 m
  yawMarginStop.feedback.vehicleY = 0.07457; // goalDistance ~ 0.075 m <= 0.10 m
  yawMarginStop.feedback.standstill = true;
  yawMarginStop.feedback.standstillDuration = 0.20;
  const auto yawMarginStopOut = runOnce(yawMarginStop, 0.0);
  expect(yawMarginStopOut.errorCode == 0 && yawMarginStopOut.trackingFinished &&
      yawMarginStopOut.actuatorCmd.brakePedal == 1.0,
      "stationary pose at 0.8 cm remaining with 1.95 deg yaw error held 0.20 s must complete");

  // 8. Town04 ht_in_912 pv=2 case: fresh unstarted 13.5 cm replan (> goalDistTolerance=0.10)
  //    starting inside 8 cm goal circle with |goalYaw|=2.03 deg (> 2.0 deg) on matching gear
  //    must launch cleanly instead of deadlocking in terminalHold.
  auto ht912In = straightInput(1, 0.0);
  ht912In.path.pointCount = 3;
  ht912In.path.pointX = {0.0, 0.120, 0.135};
  ht912In.path.pointY = {0.0, 0.0, 0.0};
  ht912In.path.pointYaw = {0.0, 0.0, 0.0};
  ht912In.path.gear = {1, 1, 1};
  ht912In.path.targetSpeed = {0.20, 0.12, 0.0};
  ht912In.path.hasTaskGoal = true;
  ht912In.path.taskTargetX = 0.050;
  ht912In.path.taskTargetY = 0.028; // goalDistance = 0.0573 m <= 0.08 m
  ht912In.path.taskTargetYaw = 0.0;
  ht912In.feedback.vehicleX = 0.0;
  ht912In.feedback.vehicleY = 0.0;
  ht912In.feedback.vehicleYaw = 0.0355; // 2.034 deg (> 2.0 deg, !poseReached)
  ht912In.feedback.gear = 1;
  ht912In.feedback.standstill = true;
  ht912In.feedback.standstillDuration = 0.20;
  Control ht912Ctl{};
  Control::Output ht912Out{};
  apa::control::runControlWithNativeLongitudinal(ht912Ctl, ht912In, telemetry(0.0), ht912Out);
  expect(ht912Out.errorCode == 0 && !ht912Out.trackingFinished &&
      ht912Out.controlCmd.targetSpeed > 0.0,
      "fresh unstarted 13.5 cm replan at 5.73 cm / 2.03 deg on matching gear must launch cleanly");
}

void verifyLaunchHoldAntiWindupAndCuspSteering() {
  // 1. Direct apaMocoActuate uphill (-0.78) and downhill (+0.75) from StopReq=true.
  const auto runGrade = [](float gravAlong, float& maxThr, float& maxSpeed, int& releaseFrame) {
    ApaMocoActuatorInput_t ain{};
    ain.Enable = true;
    ain.CycleTime = 0.02f;
    ain.SpeedLimit = 1.1f;
    ain.TargetGear = ain.FeedbackGear = APA_GEAR_POS_D;
    ain.TargetSpeed = 0.15f;
    ain.GravityAcceleration = gravAlong;
    ApaMocoActuatorState_t state{};
    ApaMocoActuatorOutput_t out{};
    ain.StopReq = true;
    apaMocoActuate(&ain, &state, &out);
    ain.StopReq = false;
    float v = 0.0f;
    float a = 0.0f;
    maxThr = 0.0f;
    maxSpeed = 0.0f;
    releaseFrame = -1;
    for (int i = 0; i < 250; ++i) {
      ain.VehicleSpeed = v;
      ain.VehicleMotionSpeed = std::fabs(v);
      ain.VehicleAcceleration = a;
      ain.TargetAcceleration = std::fmin(0.35f, 2.0f * (0.15f - v));
      const bool wasHolding = state.LaunchHold && state.Brake > 0.0f;
      const float biasBefore = state.Bias;
      apaMocoActuate(&ain, &state, &out);
      if (wasHolding) {
        expect(state.Bias == biasBefore,
            "LaunchHold must not integrate actuator bias while brake is actively holding");
      }
      if (releaseFrame < 0 && !state.LaunchHold) {
        releaseFrame = i;
      }
      maxThr = std::fmax(maxThr, out.Throttle);
      const float force = out.Throttle * APA_MOCO_DRIVE_GAIN_MPS2 + gravAlong;
      const float resistance = 0.28f + out.Brake * APA_MOCO_BRAKE_GAIN_MPS2;
      const float freeSpeed = v + force * ain.CycleTime;
      const float next = std::copysign(
          std::fmax(0.0f, std::fabs(freeSpeed) - resistance * ain.CycleTime), freeSpeed);
      a = (next - v) / ain.CycleTime;
      v = next;
      maxSpeed = std::fmax(maxSpeed, v);
    }
  };
  float maxThr = 0.0f;
  float maxSpeed = 0.0f;
  int releaseFrame = -1;
  runGrade(-0.78f, maxThr, maxSpeed, releaseFrame);
  expect(maxThr < 0.95f, "uphill LaunchHold anti-windup must avoid 1.00 throttle slingshot");
  runGrade(+0.75f, maxThr, maxSpeed, releaseFrame);
  expect(releaseFrame >= 0 && releaseFrame <= 40 && maxSpeed < 0.22f,
      "downhill LaunchHold anti-windup must release within 40 frames without overspeed surge");

  // 2. Curved cusp approach (k=+0.263, remaining=0.25 m, competing lat=-0.075 m & hdg=+0.035 rad):
  //    cusp heading protection must prevent lateral feedback from collapsing feedforward below 0.55 rad.
  Control cuspCtl{};
  auto ci = straightInput(1, 0.12);
  constexpr double kRadius = 3.8;
  constexpr double kArcStep = 0.10;
  ci.path.pointCount = 16;
  for (int i = 0; i <= 8; ++i) {
    const double yaw = (i * kArcStep) / kRadius;
    ci.path.pointX[i] = kRadius * std::sin(yaw);
    ci.path.pointY[i] = kRadius * (1.0 - std::cos(yaw));
    ci.path.pointYaw[i] = yaw;
    ci.path.curvature[i] = 1.0 / kRadius;
    ci.path.gear[i] = 1;
    ci.path.targetSpeed[i] = 0.30;
  }
  for (int i = 9; i < 16; ++i) {
    const double yaw = ((8 - (i - 8)) * kArcStep) / kRadius;
    ci.path.pointX[i] = kRadius * std::sin(yaw);
    ci.path.pointY[i] = kRadius * (1.0 - std::cos(yaw));
    ci.path.pointYaw[i] = yaw;
    ci.path.curvature[i] = -1.0 / kRadius;
    ci.path.gear[i] = 2;
    ci.path.targetSpeed[i] = 0.30;
  }
  const double refArc = 0.55;
  const double refYaw = refArc / kRadius;
  const double refX = kRadius * std::sin(refYaw);
  const double refY = kRadius * (1.0 - std::cos(refYaw));
  ci.feedback.vehicleYaw = refYaw - 0.035;
  ci.feedback.vehicleX = refX - 0.075 * std::sin(ci.feedback.vehicleYaw);
  ci.feedback.vehicleY = refY + 0.075 * std::cos(ci.feedback.vehicleYaw);
  auto cst = cuspCtl.getSub().executeTracking.getState();
  cst.currentTargetIndex = 5;
  cst.segmentStartIndex = 0;
  cst.lastSteerOutput = 0.55;
  cst.nativeLongitudinal.projectionIndex = 5;
  cst.nativeLongitudinal.projectionProgress = refArc;
  cst.nativeLongitudinal.direction = 1;
  cuspCtl.getSub().executeTracking.setState(cst);
  Control::Output cout{};
  apa::control::runControlWithNativeLongitudinal(cuspCtl, ci, telemetry(0.12), cout);
  expect(cout.errorCode == 0 && cout.controlCmd.targetSteer > 0.55,
      "curved cusp heading protection must preserve steering feedforward against opposing lateral error");

  // 3. Early cusp protection (remaining=0.60 m inside 0.65..1.00 m zone) vs unattenuated (remaining=1.20 m).
  const auto runCuspAt = [](double remainingM) {
    Control ctl{};
    auto in = straightInput(1, 0.12);
    constexpr double kR = 3.8;
    constexpr double kStep = 0.10;
    in.path.pointCount = 24;
    for (int i = 0; i <= 16; ++i) {
      const double yaw = (i * kStep) / kR;
      in.path.pointX[i] = kR * std::sin(yaw);
      in.path.pointY[i] = kR * (1.0 - std::cos(yaw));
      in.path.pointYaw[i] = yaw;
      in.path.curvature[i] = 1.0 / kR;
      in.path.gear[i] = 1;
      in.path.targetSpeed[i] = 0.30;
    }
    for (int i = 17; i < 24; ++i) {
      const double yaw = ((16 - (i - 16)) * kStep) / kR;
      in.path.pointX[i] = kR * std::sin(yaw);
      in.path.pointY[i] = kR * (1.0 - std::cos(yaw));
      in.path.pointYaw[i] = yaw;
      in.path.curvature[i] = -1.0 / kR;
      in.path.gear[i] = 2;
      in.path.targetSpeed[i] = 0.30;
    }
    const double arc = 1.60 - remainingM;
    const double rYaw = arc / kR;
    const double rX = kR * std::sin(rYaw);
    const double rY = kR * (1.0 - std::cos(rYaw));
    in.feedback.vehicleYaw = rYaw - 0.015;
    in.feedback.vehicleX = rX - 0.050 * std::sin(in.feedback.vehicleYaw);
    in.feedback.vehicleY = rY + 0.050 * std::cos(in.feedback.vehicleYaw);
    auto st = ctl.getSub().executeTracking.getState();
    const int idx = std::clamp(static_cast<int>(arc / kStep), 0, 15);
    st.currentTargetIndex = idx;
    st.segmentStartIndex = 0;
    st.lastSteerOutput = 0.55;
    st.nativeLongitudinal.projectionIndex = idx;
    st.nativeLongitudinal.projectionProgress = arc;
    st.nativeLongitudinal.direction = 1;
    ctl.getSub().executeTracking.setState(st);
    Control::Output out{};
    apa::control::runControlWithNativeLongitudinal(ctl, in, telemetry(0.12), out);
    expect(out.errorCode == 0, "early cusp steering fixture must stay error-free");
    return out.controlCmd.targetSteer;
  };
  const double nearCuspSteer = runCuspAt(0.60);
  const double farCuspSteer = runCuspAt(1.20);
  expect(nearCuspSteer > 0.55 && farCuspSteer < 0.55,
      "early cusp protection must preserve feedforward at 0.60 m and stay unattenuated at 1.20 m");
}
void verifyLowSpeedCoastZoneAndHysteresis() {
  auto makeInput = [](int gear, float speed, float targetSpeed, float targetAccel, float gravity) {
    const int dir = gear == 2 ? -1 : 1;
    ApaMocoActuatorInput_t ain{};
    ain.Enable = true;
    ain.CycleTime = 0.02f;
    ain.SpeedLimit = 1.1f;
    ain.FeedbackGear = ain.TargetGear = gear;
    ain.VehicleSpeed = dir * speed;
    ain.VehicleMotionSpeed = std::fabs(speed);
    ain.TargetSpeed = dir * targetSpeed;
    ain.TargetAcceleration = dir * targetAccel;
    ain.GravityAcceleration = dir * gravity;
    return ain;
  };
  auto makeState = [](int gear, float brake, float bias, float filtAccel) {
    ApaMocoActuatorState_t ast{};
    ast.Direction = gear == 2 ? -1 : 1;
    ast.Brake = brake;
    ast.Bias = bias;
    ast.FilteredAcceleration = filtAccel;
    ast.LaunchHold = false;
    return ast;
  };

  // 1. Frame-16937-like predictiveUnload with tiny negative driveDemand must coast instead of micro-braking.
  {
    auto ain = makeInput(1, 0.1573f, 0.1523f, 0.05f, 0.20f);
    ain.VehicleAcceleration = 0.20f;
    auto ast = makeState(1, 0.0f, 0.0f, 0.20f);
    ast.Throttle = 0.01f;
    ApaMocoActuatorOutput_t aout{};
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f,
        "predictiveUnload with tiny negative driveDemand must enter coast zone");
  }

  // 2. Moving downhill below target speed (D and R) must coast and not wind Bias negative.
  for (int gear = 1; gear <= 2; ++gear) {
    const int dir = gear == 2 ? -1 : 1;
    auto ain = makeInput(gear, 0.18f, 0.30f, 0.10f, 0.754f);
    ain.VehicleAcceleration = dir * 0.75f;
    auto ast = makeState(gear, 0.0f, 0.0f, 0.75f);
    ApaMocoActuatorOutput_t aout{};
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f && ast.Bias == 0.0f,
        "downhill below target speed must coast without negative Bias windup");
  }

  // 3. Hysteresis: engage >= 0.04, hold >= 0.015, release < 0.015, coast buffer for 0 <= driveDemand < 0.015.
  {
    auto ain = makeInput(1, 0.175f, 0.150f, -0.05f, 0.26f); // rawBrake ~ 0.0233
    auto ast = makeState(1, 0.0f, 0.0f, 0.0f);
    ApaMocoActuatorOutput_t aout{};
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f,
        "rawBrake 0.0233 from non-braking state must stay in coast zone");

    ain.GravityAcceleration = 0.45f; // rawBrake ~ 0.055 >= 0.04
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake >= 0.04f,
        "rawBrake >= 0.04 above target speed must engage service brake");

    ain.GravityAcceleration = 0.26f; // rawBrake ~ 0.0233 in [0.015, 0.04)
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake >= 0.015f,
        "active braking must hold inside hysteresis band [0.015, 0.04)");

    ain.GravityAcceleration = 0.16f; // rawBrake ~ 0.0067 < 0.015
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f,
        "active braking must release to coast when rawBrake drops below 0.015");

    ain = makeInput(1, 0.175f, 0.150f, 0.0f, 0.1725f); // driveDemand ~ +0.005
    ast = makeState(1, 0.05f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f,
        "active braking with tiny positive driveDemand < 0.015 must buffer through coast");
  }

  // 4. High-priority safety brakes must remain unaffected.
  {
    ApaMocoActuatorOutput_t aout{};
    auto ain = makeInput(1, 0.15f, 0.15f, 0.0f, 0.0f);
    ain.StopReq = true;
    auto ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Brake == 1.0f && aout.Throttle == 0.0f, "StopReq must apply full brake");

    ain = makeInput(1, 0.10f, 0.01f, 0.0f, 0.0f);
    ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Brake > 0.0f && aout.Throttle == 0.0f, "stop targetSpeed while moving must brake");

    ain = makeInput(1, 0.27f, 0.15f, 0.0f, 0.0f);
    ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Brake > 0.0f && aout.Throttle == 0.0f, "overspeedBraking (+0.12) must brake");

    ain = makeInput(1, -0.01f, 0.15f, 0.20f, 0.0f);
    ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Brake > 0.0f && (aout.Throttle == 0.0f || aout.LaunchHold),
        "rollback must engage LaunchHold arrest brake");
  }

  // 5. All-grade overspeed braking safety, predictiveUnload decel, downhill margin, and Bias monotonicity.
  {
    ApaMocoActuatorOutput_t aout{};
    // 5a. Uphill 4.4 deg overspeed (+0.13 m/s > 0.10) must engage braking.
    auto ain = makeInput(1, 0.43f, 0.30f, 0.0f, -0.754f);
    auto ast = makeState(1, 0.0f, 0.20f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake > 0.0f,
        "uphill 4.4 deg overspeed (+0.13 m/s) must engage braking");

    // 5b. Steep uphill 6.0 deg severe overspeed (0.95 vs 0.15, decel=-0.90) must engage braking.
    ain = makeInput(1, 0.95f, 0.15f, -0.90f, -1.025f);
    ast = makeState(1, 0.0f, 0.20f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake > 0.0f,
        "steep uphill 6.0 deg severe overspeed must engage braking");

    // 5c. Uphill terminal stop must brake unconditionally.
    ain = makeInput(1, 0.10f, 0.0f, 0.0f, -0.754f);
    ast = makeState(1, 0.0f, 0.20f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake > 0.0f,
        "uphill terminal stop must still brake unconditionally");

    // 5d. Downhill slight overspeed within +0.015 m/s coasts; beyond +0.015 m/s brakes.
    ain = makeInput(1, 0.088f, 0.080f, 0.0f, 0.754f); // +0.008 <= +0.015
    ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f,
        "downhill slight overspeed within +0.015 m/s margin must coast");

    ain = makeInput(1, 0.100f, 0.080f, 0.0f, 0.754f); // +0.020 > +0.015
    ast = makeState(1, 0.0f, 0.0f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake > 0.0f,
        "downhill overspeed beyond +0.015 m/s margin must brake");

    // 5e. predictiveUnload active must not block strong upstream deceleration (< -0.25 m/s2).
    ain = makeInput(1, 0.25f, 0.25f, -0.60f, 0.754f);
    ain.VehicleAcceleration = 0.60f;
    ast = makeState(1, 0.0f, 0.0f, 0.60f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake > 0.0f,
        "predictiveUnload must not block upstream strong deceleration request");

    // 5f. Coast-zone negative Bias must decay monotonically toward 0 without jumping on aErr < 0.
    ain = makeInput(1, 0.20f, 0.30f, 0.05f, 0.754f);
    ain.VehicleAcceleration = 0.0f;
    ast = makeState(1, 0.0f, -0.10f, 0.0f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f && ast.Bias > -0.10f && ast.Bias <= 0.0f,
        "coast-zone negative Bias with aErr > 0 must recover monotonically toward 0");

    ain.VehicleAcceleration = 0.50f;
    ast = makeState(1, 0.0f, -0.10f, 0.50f);
    apaMocoActuate(&ain, &ast, &aout);
    expect(aout.Throttle == 0.0f && aout.Brake == 0.0f && ast.Bias == -0.10f,
        "coast-zone negative Bias with aErr < 0 must stay at -0.10 without jumping to 0");
  }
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
    verifyCuspBrakeLatchHysteresis();
    verifyProgressStallGuard();
    verifyDownhillStationaryCreepAndRecoil();
    verifyNonfiniteTypedFeedback();
    verifyMultiFrameRecoilArrest();
    verifyUnifiedTaskGoalReference();
    verifyLaunchHoldAntiWindupAndCuspSteering();
    verifyLowSpeedCoastZoneAndHysteresis();
  }
}
