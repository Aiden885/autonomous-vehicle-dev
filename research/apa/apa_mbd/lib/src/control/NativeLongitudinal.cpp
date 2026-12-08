#include "NativeLongitudinal.hpp"

extern "C" {
#include "apaEnums.h"
#include "apaMocoExecution.h"
#include "apaMocoParkingControl.h"
#include "apaMocoPathGeometry.h"
}
#include "apaVehicleDefaults.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace apa::control {
namespace {

/** @brief Check that a finite source value can be converted to the vendor's float. */
Boolean nativeReal(Real value) {
  return std::isfinite(value) && std::abs(value) <= std::numeric_limits<::Real>::max();
}

/** @brief Project the vehicle onto the bounded active segment in rear-axle coordinates. */
ApaMocoPathProjection_t projectSegment(const ExecuteSafeTracking::Input& input, Integer first,
    Integer last, const NativeState& history, const ApaMocoPathPointTransferV2Param_t& param) {
  std::array<::Real, 100> x{}, y{}, yaw{};
  const auto& path = input.path;
  const auto& feedback = input.feedback;
  for (Integer i = first; i <= last; ++i) {
    const Integer j = i - first;
    x[j] = static_cast<::Real>(path.pointX[i] - feedback.vehicleX);
    y[j] = static_cast<::Real>(path.pointY[i] - feedback.vehicleY);
    yaw[j] = static_cast<::Real>(path.pointYaw[i]);
  }
  ApaMocoPathProjection_t projection{};
  apaMocoProjectPath(x.data(), y.data(), yaw.data(), last - first + 1, 0.0f, 0.0f,
      static_cast<::Real>(feedback.vehicleYaw), history.projectionIndex,
      static_cast<::Real>(history.projectionProgress),
      param.SearchBackSteps, param.SearchAheadSteps, param.MaxProgressAdvance,
      param.MaxReferenceDistance, param.MaxHeadingError, &projection);
  return projection;
}

/** @brief Set native segment counters from the admitted MBD gear sequence. */
void setRunCounts(const ParkingPathData& path, Integer first, ApaMocoLongiCtrlV2Input_t& request) {
  request.ApaStpNow = request.ApaStpNum = 1;
  for (Integer i = 1; i < path.pointCount; ++i) {
    if (path.gear[i] != path.gear[i - 1]) {
      ++request.ApaStpNum;
      request.ApaStpNow += i <= first ? 1 : 0;
    }
  }
}

/** @brief Apply typed capability limits to the unmodified vendor factory calibration. */
ApaMocoParkingControlParam_t calibration(const Telemetry& measured, Real speedLimit,
    Real reference) {
  ApaMocoParkingControlParam_t result{};
  apaMocoParkingControlDefaultParam(&result);
  auto& p = result.Longi;
  const auto limit = static_cast<::Real>(speedLimit);
  const auto ref = static_cast<::Real>(reference);
  const auto acceleration = static_cast<::Real>(measured.maxAbsAcceleration);
  p.CycleTime = static_cast<::Real>(measured.cycleTime);
  p.SpeedUpperLimit = std::min(p.SpeedUpperLimit, limit);
  p.SpeedLowerLimit = std::max(p.SpeedLowerLimit, -limit);
  p.ForwardRefSpeed = std::min({p.ForwardRefSpeed, p.SpeedUpperLimit, ref});
  p.ReverseRefSpeed = std::max({p.ReverseRefSpeed, p.SpeedLowerLimit, -ref});
  p.AccelerationUpperLimit = std::min(p.AccelerationUpperLimit, acceleration);
  p.AccelerationLowerLimit = std::max(p.AccelerationLowerLimit, -acceleration);
  p.StopDeceleration = std::min(p.StopDeceleration, acceleration);
  return result;
}

} // namespace

Boolean validTelemetry(const VehicleFeedbackData& feedback, const Telemetry& measured) {
  return measured.vehicleProfileId != nullptr &&
      std::strcmp(measured.vehicleProfileId, APA_VEHICLE_PROFILE_ID) == 0 &&
      nativeReal(feedback.speed) &&
      nativeReal(measured.motionSpeed) && measured.motionSpeed >= 0.0 &&
      measured.motionSpeed + 1.e-6 >= std::abs(feedback.speed) &&
      nativeReal(measured.longitudinalAcceleration) &&
      std::abs(measured.gravityAlongVehicle) <= 9.80665 &&
      measured.cycleTime >= 1.e-6 && measured.cycleTime <= 0.1 &&
      nativeReal(measured.maxAbsAcceleration) &&
      static_cast<::Real>(measured.maxAbsAcceleration) > 0.0f;
}

std::array<Real, 5> sampleValues(const Telemetry& measured) {
  return {measured.motionSpeed, measured.longitudinalAcceleration, measured.gravityAlongVehicle,
          measured.cycleTime, measured.maxAbsAcceleration};
}

LongitudinalProposal proposeLongitudinal(const ExecuteSafeTracking::Input& input, const Telemetry& measured,
    const NativeState& history, Integer first, Integer last,
    Real speedLimit, Real speedReference) {
  LongitudinalProposal result{};
  result.state = history;
  const Boolean valid = nativeReal(speedLimit) && static_cast<::Real>(speedLimit) > 0.02f &&
      nativeReal(speedReference) && speedReference > 0.0 && first < last &&
      input.path.pathType >= 1 && input.path.pathType <= 5;
  if (valid) {
    auto param = calibration(measured, speedLimit, speedReference);
    const auto projection = projectSegment(input, first, last, history, param.Path);
    const ::Real speed = static_cast<::Real>(input.feedback.speed);
    const ::Real acceleration = static_cast<::Real>(measured.longitudinalAcceleration);
    const Integer gear = input.feedback.gear;
    const Integer direction = gear == APA_GEAR_POS_R ? -1 : 1;
    ApaMocoLongiCtrlV2State_t longitudinal{static_cast<::Real>(history.lastSpeed), history.terminalLatch,
        static_cast<::Real>(history.integralError), static_cast<::Real>(history.lastAcceleration)};
    ApaMocoActuatorState_t actuator{static_cast<::Real>(history.bias), static_cast<::Real>(history.throttle),
        static_cast<::Real>(history.brake), static_cast<::Real>(history.filteredAcceleration),
        history.direction, history.overspeed, history.launchHold};
    ApaMocoActuatorInput_t pedals{};
    pedals.VehicleSpeed = speed;
    pedals.VehicleMotionSpeed = static_cast<::Real>(measured.motionSpeed);
    pedals.VehicleAcceleration = acceleration;
    pedals.GravityAcceleration = static_cast<::Real>(measured.gravityAlongVehicle);
    pedals.SpeedLimit = std::max(param.Longi.SpeedUpperLimit, -param.Longi.SpeedLowerLimit);
    pedals.CycleTime = param.Longi.CycleTime;
    pedals.FeedbackGear = pedals.TargetGear = gear;
    if (history.holdPending) {
      // Synchronize the next live proposal with the last full-brake command.
      ApaMocoActuatorOutput_t held{};
      pedals.StopReq = true;
      apaMocoActuate(&pedals, &actuator, &held);
      longitudinal = {};
    }
    const auto braking = apaMocoParkingBrakingProfile(
        speed, acceleration, longitudinal.LastAcceleration, &param);
    if (projection.Valid && projection.Remaining >= 0.0f && braking.Valid) {
      ApaMocoParkingControlInput_t motion{};
      motion.VehicleSpeed = speed;
      motion.VehicleAcceleration = acceleration;
      const ::Real responseDistance =
          param.Longi.StandstillSpeedThreshold * apaMocoParkingSpeedResponseTime(&param);
      const ::Real endCap = apaMocoParkingSpeedForDistance(&motion, &param,
          longitudinal.LastAcceleration, projection.Remaining + responseDistance, direction);
      param.Longi.SpeedUpperLimit = std::min(param.Longi.SpeedUpperLimit, endCap);
      param.Longi.SpeedLowerLimit = std::max(param.Longi.SpeedLowerLimit, -endCap);
      ApaMocoLongiCtrlV2Input_t request{};
      request.CtrlPhase = APA_MOCO_TRACK;
      setRunCounts(input.path, first, request);
      request.ApaGoDir = direction;
      request.Dist2Go = projection.Remaining;
      request.SegmentLength = projection.Length;
      request.BrakeDistance = braking.Distance;
      request.CrossTrackError = projection.CrossTrackError;
      request.HeadingError = projection.HeadingError;
      request.ParkingCate = input.path.pathType;
      request.VehicleSpeed = speed;
      request.VehicleAcceleration = acceleration;
      request.GearPos = request.TargetGearReq = gear;
      ApaMocoLongiCtrlV2Output_t command{};
      apaMocoLongiCtrlV2(&request, &param.Longi, &longitudinal, &command);
      pedals.TargetSpeed = command.TargetSpeed;
      pedals.TargetAcceleration = command.TargetAcceleration;
      pedals.Enable = command.ControlEnabled != 0;
      pedals.StopReq = command.StopReq != 0;
      ApaMocoActuatorOutput_t output{};
      apaMocoActuate(&pedals, &actuator, &output);

      result.valid = output.Gear == gear && command.ControlEnabled &&
          std::isfinite(command.TargetSpeed) && std::isfinite(command.TargetAcceleration) &&
          std::isfinite(output.Throttle) && std::isfinite(output.Brake);
      result.remaining = projection.Remaining;
      result.progress = projection.Progress;
      result.curvature = input.path.curvature[first + projection.Index];
      result.longitudinalError = projection.X * std::cos(input.feedback.vehicleYaw) +
          projection.Y * std::sin(input.feedback.vehicleYaw);
      result.lateralError = projection.CrossTrackError;
      result.headingError = projection.HeadingError;
      result.speed = std::abs(command.TargetSpeed);
      result.acceleration = command.TargetAcceleration;
      result.throttle = output.Throttle;
      result.brake = output.Brake;
      result.state.lastSpeed = longitudinal.LastSpeed;
      result.state.terminalLatch = longitudinal.TerminalLatch;
      result.state.integralError = longitudinal.IntegralError;
      result.state.lastAcceleration = longitudinal.LastAcceleration;
      result.state.bias = actuator.Bias;
      result.state.throttle = actuator.Throttle;
      result.state.brake = actuator.Brake;
      result.state.filteredAcceleration = actuator.FilteredAcceleration;
      result.state.direction = actuator.Direction;
      result.state.overspeed = output.Overspeed;
      result.state.launchHold = actuator.LaunchHold;
      result.state.holdPending = false;
      result.state.projectionIndex = projection.Index;
      result.state.projectionProgress = projection.Progress;
    }
  }
  return result;
}

} // namespace apa::control
