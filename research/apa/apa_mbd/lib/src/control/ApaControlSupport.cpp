#include <ApaControlFrame.hpp>
#include <ApaControlSteps.hpp>
#include <ApaStaticSweep.hpp>
#include <ApaSystemSupport.hpp>
#include <NativeLongitudinal.hpp>
#include <nativeSteering.h>
#include <apaVehicleDefaults.h>
#include <algorithm>
#include <cmath>
#ifdef APA_CONTROL_HAS_1112_PREDICTION
#include <typedPrediction.h>
#endif

namespace apa::control {
namespace {
Real distanceTo(const ParkingPathData& path, Integer i, const VehicleFeedbackData& feedback) {
  return std::hypot(path.pointX[i] - feedback.vehicleX, path.pointY[i] - feedback.vehicleY);
}

Real smoothRamp(Real value) {
  const Real ratio = std::clamp(value, 0.0, 1.0);
  return ratio * ratio * (3.0 - 2.0 * ratio);
}

/** @brief Give yaw priority only when lateral correction opposes it on a straight terminal approach. */
Real terminalLateralWeight(const ApaMbdSteeringInput& steer, Real remaining, Real endpointYaw) {
  constexpr Real radPerDegree = 3.141592653589793 / 180.0;
  const Real terminalLookahead = std::max(0.4, 0.2 * APA_VEHICLE_WHEELBASE_M);
  const Real lateralWeight = std::max(0.15, smoothRamp(remaining / terminalLookahead));
  const Real signedHeading = (steer.Reverse ? -1.0 : 1.0) * steer.HeadingGain * steer.HeadingError;
  const Boolean competing = signedHeading * (steer.LateralGain * steer.LateralError) < 0.0;
  Real weight = lateralWeight;
  if (competing) {
    const Real tangentGap = std::abs(std::remainder(endpointYaw - steer.HeadingError, 360.0 * radPerDegree));
    const Real curvatureSteer = std::abs(std::atan(APA_VEHICLE_WHEELBASE_M * steer.ReferenceCurvature));
    // Retain curvature feedforward and the original feedback blend while the route is still turning.
    const Real straight = 1.0 - smoothRamp(std::max(tangentGap, curvatureSteer) / radPerDegree);
    const Real proximity = 1.0 - smoothRamp((remaining - 0.55) / 0.70);
    const Real yawPriority = smoothRamp((std::abs(endpointYaw) - 0.35 * radPerDegree) / (0.90 * radPerDegree));
    weight *= 1.0 - 0.90 * straight * proximity * yawPriority;
  }
  return weight;
}

/** @brief Boost heading gain on a straight terminal approach so yaw converges before stop. */
Real terminalHeadingScale(const ApaMbdSteeringInput& steer, Real remaining, Real endpointYaw) {
  constexpr Real radPerDegree = 3.141592653589793 / 180.0;
  const Real tangentGap = std::abs(std::remainder(endpointYaw - steer.HeadingError, 360.0 * radPerDegree));
  const Real curvatureSteer = std::abs(std::atan(APA_VEHICLE_WHEELBASE_M * steer.ReferenceCurvature));
  const Real straight = 1.0 - smoothRamp(std::max(tangentGap, curvatureSteer) / radPerDegree);
  const Real proximity = 1.0 - smoothRamp((remaining - 0.60) / 0.45);
  const Real yawDemand = smoothRamp((std::abs(endpointYaw) - 0.50 * radPerDegree) / (1.00 * radPerDegree));
  return 1.0 + 4.0 * straight * proximity * yawDemand;
}

ActuatorCommand hold(const VehicleFeedbackData& feedback, Boolean trustFeedback, Integer previousGear,
    Boolean motionStopped) {
  ActuatorCommand out{};
  out.brakePedal = 1.0;
  const Integer gear = trustFeedback ? feedback.gear : previousGear;
  const Boolean verifiedStop = trustFeedback && motionStopped && feedback.standstill &&
      std::abs(feedback.speed) <= 0.02;
  out.gearCommand = gear >= 0 && (gear <= 2 || (gear == 3 && verifiedStop)) ? gear : 0;
  out.handbrake = verifiedStop && out.gearCommand == 3;
  out.actuatorValid = true;
  return out;
}

Boolean sameControlFrameFields(const VehicleFeedbackData& x, const ParkingPathData& p,
    const EnvironmentObstacleData& s, const DecisionContextData& ctx,
    const ApaControlInputCache& b) {
  const auto& y = b.feedback;
  const auto& q = b.path;
  const auto& t = b.environment;
  return x.valid == y.valid && x.vehicleX == y.vehicleX && x.vehicleY == y.vehicleY &&
      x.vehicleYaw == y.vehicleYaw && x.speed == y.speed && x.gear == y.gear &&
      x.standstill == y.standstill && x.standstillDuration == y.standstillDuration &&
      system_detail::sameNativeExecutionFeedback(x.native, y.native) &&
      ctx.allowTracking == b.decisionContext.allowTracking &&
      ctx.requestRecovery == b.decisionContext.requestRecovery &&
      ctx.pathVersion == b.decisionContext.pathVersion &&
      p.planOk == q.planOk && p.candidateRejected == q.candidateRejected &&
      p.pointCount == q.pointCount && p.pointX == q.pointX && p.pointY == q.pointY &&
      p.pointYaw == q.pointYaw && p.curvature == q.curvature &&
      p.signedIntervalDistance == q.signedIntervalDistance &&
      p.recoveryPrefixLength == q.recoveryPrefixLength &&
      p.gear == q.gear && p.targetSpeed == q.targetSpeed &&
      s.environmentValid == t.environmentValid && s.boundaryLineCount == t.boundaryLineCount &&
      s.obstaclePointCount == t.obstaclePointCount && s.lineStartX == t.lineStartX &&
      s.lineStartY == t.lineStartY && s.lineEndX == t.lineEndX && s.lineEndY == t.lineEndY &&
      s.pointX == t.pointX && s.pointY == t.pointY &&
      system_detail::sameLiveScene(s.liveScene, t.liveScene) &&
      s.virtualLineCount == t.virtualLineCount &&
      s.virtualLineStartX == t.virtualLineStartX && s.virtualLineStartY == t.virtualLineStartY &&
      s.virtualLineEndX == t.virtualLineEndX && s.virtualLineEndY == t.virtualLineEndY &&
      (!s.liveScene.present || (x.yawRate == y.yawRate && x.steerAngle == y.steerAngle &&
                                p.pathType == q.pathType));
}

/** @brief Keeps the preinitialized full brake hold and publishes an emergency reason. */
void stopForSafety(ApaControlOutputCache& output, Integer errorCode) {
  output.errorCode = errorCode;
  output.emergencyTriggered = true;
  output.controlCmd.emergencyBrake = true;
}

/** @brief Dispatches same-frame safety without substituting offline safety for live input. */
Integer safetyError(const VehicleFeedbackData& fb, const ParkingPathData& path,
    const EnvironmentObstacleData& environment, Boolean clockInitialized, Real lastTimestamp,
    Real prevFeedbackSpeed, Integer retained, Integer segmentStart, Integer segmentLast,
    Integer nearest, Real commandSteer, Real targetSpeed, const Telemetry* measured) {
  Integer error = 0;
  if (!environment.liveScene.present) {
    const staticSweep::Footprint body{};
    const Real currentGap = staticSweep::poseClearance(environment,
        {fb.vehicleX, fb.vehicleY, fb.vehicleYaw}, body);
    const Real pathGap = staticSweep::pathClearance(environment, path, retained, body);
    error = currentGap == 0.0 || pathGap == 0.0 ? 301 : 0;
  } else {
#ifdef APA_CONTROL_HAS_1112_PREDICTION
    const auto& scene = environment.liveScene;
    std::array<Apa1112PredictionObstacle, Apa1112PredictionMaxObstacles> obstacles{};
    static_assert(decltype(scene.obstacles){}.size() == Apa1112PredictionMaxObstacles);
    static_assert(decltype(scene.obstacles[0].vertexX){}.size() == Apa1112PredictionMaxVertices);
    if (scene.obstacleCount >= 0 && scene.obstacleCount <= static_cast<Integer>(obstacles.size())) {
      for (Integer i = 0; i < scene.obstacleCount; ++i) {
        const auto& obstacle = scene.obstacles[i];
        obstacles[i] = {obstacle.vertexCount, obstacle.vertexX.data(), obstacle.vertexY.data(),
            obstacle.velocityX, obstacle.velocityY};
      }
    }
    const Apa1112PredictionScene live{scene.version, scene.obstacleCount, obstacles.data(),
        environment.boundaryLineCount, environment.lineStartX.data(), environment.lineStartY.data(),
        environment.lineEndX.data(), environment.lineEndY.data(), environment.obstaclePointCount,
        environment.pointX.data(), environment.pointY.data()};
    const Apa1112PredictionPath segment{segmentLast - segmentStart + 1, nearest - segmentStart,
        path.gear[segmentStart], path.pathType, path.pointX.data() + segmentStart,
        path.pointY.data() + segmentStart, path.pointYaw.data() + segmentStart, targetSpeed};
    const Real acceleration = measured ? measured->longitudinalAcceleration :
        (clockInitialized ? (fb.speed - prevFeedbackSpeed) / (fb.timestamp - lastTimestamp) : 0.0);
    const Apa1112PredictionMotion motion{fb.vehicleX, fb.vehicleY, fb.vehicleYaw, fb.speed,
        acceleration, fb.yawRate, fb.steerAngle, commandSteer, fb.gear};
    error = apa1112_check_typed_online_safety(&live, &segment, &motion);
#else
    (void)clockInitialized;
    (void)lastTimestamp;
    (void)prevFeedbackSpeed;
    (void)segmentStart;
    (void)segmentLast;
    (void)nearest;
    (void)commandSteer;
    (void)targetSpeed;
    (void)measured;
    error = 303;
#endif
  }
  return error;
}

template <typename Dst, typename Src>
void copyControlOutput(Dst& dst, const Src& src) {
  dst.controlCmd = src.controlCmd;
  dst.actuatorCmd = src.actuatorCmd;
  dst.trackingFinished = src.trackingFinished;
  dst.emergencyTriggered = src.emergencyTriggered;
  dst.errorCode = src.errorCode;
  dst.committedProjectionValid = src.committedProjectionValid;
  dst.committedSegmentStartIndex = src.committedSegmentStartIndex;
  dst.committedSegmentEndIndex = src.committedSegmentEndIndex;
  dst.committedSegmentProgressM = src.committedSegmentProgressM;
}

ApaControlInputCache cacheControlInputFields(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState) {
  ApaControlInputCache dst{};
  dst.feedback = feedback;
  dst.path = path;
  dst.environment = environment;
  dst.decisionContext = decisionContext;
  dst.resetTaskState = resetTaskState;
  return dst;
}

NativeLongitudinalFeedback makeNativeFeedback(const VehicleFeedbackData& feedback,
    const ControlFramePreparationData& prepared, Boolean sampleMatches) {
  const auto& measured = feedback.native;
  return NativeLongitudinalFeedback{
      sampleMatches ? &measured.vehicleProfileId[0] : "",
      measured.motionSpeed, measured.longitudinalAcceleration,
      prepared.roadGravityAlongHeading, measured.cycleTime, measured.maxAbsAcceleration};
}

} // namespace

void stepCheckControlReplayAndClock(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, Integer currentTargetIndex,
    Integer segmentStartIndex, Real lastTimestamp, Real lastSteerOutput,
    Boolean clockInitialized, Boolean replayInvalid, Boolean liveSceneSeen,
    std::uint64_t lastLiveSceneVersion, std::uint64_t lastTypedNativeFrameId,
    const ApaControlInputCache& cachedInput, const ApaControlOutputCache& cachedOutput,
    const ApaNativeLongitudinalState& nativeLongitudinal, Real segmentStallElapsed,
    Boolean segmentStallTracking, const NativeLongitudinalFeedback* injected,
    ControlReplayContextData& out) {
  out = ControlReplayContextData{};
  NativeLongitudinalFeedback localNative{};
  const NativeLongitudinalFeedback* measured = nullptr;
  if (injected) {
    measured = injected;
  } else if (prepared.nativePresent) {
    const auto& raw = feedback.native;
    const Boolean physicalFrameMatches = resetTaskState ||
        raw.frameId > lastTypedNativeFrameId ||
        (raw.frameId == lastTypedNativeFrameId && feedback.timestamp == lastTimestamp);
    out.nativeFeedbackActive = true;
    out.nativeSampleMatches = prepared.sampleMatches && physicalFrameMatches;
    out.preparedRoadGravityAlongHeading = prepared.roadGravityAlongHeading;
    localNative = makeNativeFeedback(feedback, prepared, out.nativeSampleMatches);
    measured = &localNative;
  }

  const ApaControlInputCache emptyInput{};
  const ApaControlOutputCache emptyOutput{};
  const ApaControlInputCache& prevInput = resetTaskState ? emptyInput : cachedInput;
  const ApaControlOutputCache& prevOutput = resetTaskState ? emptyOutput : cachedOutput;

  out.workingTargetIndex = resetTaskState ? 0 : currentTargetIndex;
  out.workingSegmentStartIndex = resetTaskState ? 0 : segmentStartIndex;
  out.workingLastTimestamp = resetTaskState ? 0.0 : lastTimestamp;
  out.workingLastSteerOutput = resetTaskState ? 0.0 : lastSteerOutput;
  out.workingClockInitialized = resetTaskState ? false : clockInitialized;
  out.nextReplayInvalid = resetTaskState ? false : replayInvalid;
  out.workingLiveSceneSeen = resetTaskState ? false : liveSceneSeen;
  out.workingLastLiveSceneVersion = resetTaskState ? 0 : lastLiveSceneVersion;
  out.workingLastTypedNativeFrameId = resetTaskState ? 0 : lastTypedNativeFrameId;
  out.workingSegmentStallElapsed = resetTaskState ? 0.0 : segmentStallElapsed;
  out.workingSegmentStallTracking = resetTaskState ? false : segmentStallTracking;
  out.workingNative = resetTaskState ? ApaNativeLongitudinalState{} : nativeLongitudinal;
  out.prevFeedbackSpeed = prevInput.feedback.speed;

  const staticSweep::Pose current{feedback.vehicleX, feedback.vehicleY, feedback.vehicleYaw};
  out.validFeedback = feedback.valid && std::isfinite(feedback.timestamp) &&
      feedback.timestamp >= 0.0 && std::isfinite(feedback.speed) &&
      feedback.gear >= 0 && feedback.gear <= 3 && staticSweep::validPose(current);
  out.sameTick = out.workingClockInitialized && feedback.timestamp == out.workingLastTimestamp;
  out.fresh = !out.workingClockInitialized || feedback.timestamp > out.workingLastTimestamp;
  const Boolean allowed = decisionContext.allowTracking;
  out.workingNative.selected = out.workingNative.selected || measured != nullptr;
  out.nativeSelected = out.workingNative.selected;
  out.sampleValid = measured != nullptr && validTelemetry(feedback, *measured);
  out.sample = out.sampleValid ? sampleValues(*measured) : std::array<Real, 5>{};
  const Boolean nativeReplay = !out.workingNative.selected ||
      (out.sampleValid && out.workingNative.lastSampleValid &&
       out.sample == out.workingNative.lastSample);
  out.cycleMatches = out.sampleValid && (!out.workingClockInitialized ||
      std::abs(feedback.timestamp - out.workingLastTimestamp - measured->cycleTime) <= 1.e-6);
  if (out.sameTick && (!out.validFeedback || !nativeReplay ||
      !sameControlFrameFields(feedback, path, environment, decisionContext, prevInput))) {
    out.nextReplayInvalid = true;
  }
  out.replayHit = out.validFeedback && out.sameTick && !out.nextReplayInvalid;
  if (out.replayHit) {
    copyControlOutput(out.replayOutput, prevOutput);
    return;
  }

  out.pathChanged = decisionContext.pathVersion != prevInput.decisionContext.pathVersion;
  if (out.validFeedback && out.fresh && out.pathChanged) {
    out.workingTargetIndex = 0;
    out.workingSegmentStartIndex = 0;
    out.workingNative.projectionIndex = 0;
    out.workingNative.projectionProgress = 0.0;
  }
  out.motionStopped = !out.workingNative.selected ||
      (out.cycleMatches && measured->motionSpeed <= 0.02);
  out.holdActuatorCmd = hold(feedback, out.validFeedback && out.fresh,
      prevInput.feedback.gear, out.motionStopped);

  if (allowed && (!out.validFeedback || !out.fresh)) {
    out.earlyErrorCode = 5;
  } else if (allowed && out.workingNative.selected && !out.cycleMatches) {
    out.earlyErrorCode = 302;
    out.earlyEmergency = true;
  } else if (allowed && out.workingNative.selected && out.workingNative.overspeed) {
    out.earlyErrorCode = 304;
    out.earlyEmergency = true;
  } else if (allowed && path.recoveryPrefixLength != 0.0) {
    // The generic tracker cannot apply the native, frozen recovery allowances.
    out.earlyErrorCode = 305;
    out.earlyEmergency = true;
  } else if (allowed) {
    const auto& scene = environment.liveScene;
    out.liveContinuous = !out.workingLiveSceneSeen ||
        (scene.present && scene.version > out.workingLastLiveSceneVersion);
    const Integer count = path.pointCount;
    Boolean validPath = path.planOk && !path.candidateRejected && count > 1 && count <= 100;
    for (Integer i = 0; validPath && i < count; ++i) {
      validPath = (path.gear[i] == 1 || path.gear[i] == 2) &&
          staticSweep::validPose(staticSweep::pathPose(path, i)) &&
          std::isfinite(path.curvature[i]) &&
          std::isfinite(path.targetSpeed[i]) && path.targetSpeed[i] >= 0.0;
    }
    out.validPath = validPath;
    out.validScene = staticSweep::validScene(environment);
    if (!out.liveContinuous || !out.validPath || !out.validScene) {
      out.earlyErrorCode = 302;
      out.earlyEmergency = true;
    } else {
      out.trackingBranchActive = true;
    }
  }
}

void stepComputeSegmentTrackingPose(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const DecisionContextData& decisionContext,
    const ControlReplayContextData& replayContext, Real maxSpeedNormal, Real recoverySpeed,
    Real lookaheadDistance, Real goalDistTolerance, Real goalYawTolerance,
    Real standstillThreshold, SegmentTrackingContextData& out) {
  out = SegmentTrackingContextData{};
  if (!replayContext.trackingBranchActive) {
    return;
  }
  const Integer count = path.pointCount;
  Integer nearest = std::clamp(replayContext.workingTargetIndex, 0, count - 1);
  const Integer retained = nearest;
  const Integer segmentGear = path.gear[nearest];
  Integer segmentEnd = nearest;
  while (segmentEnd + 1 < count && path.gear[segmentEnd + 1] == segmentGear) ++segmentEnd;
  for (Integer i = nearest + 1; i <= segmentEnd; ++i) {
    if (distanceTo(path, i, feedback) < distanceTo(path, nearest, feedback)) nearest = i;
  }
  const Real speed = std::abs(feedback.speed);
  const Boolean stationary = feedback.standstill && speed <= 0.02 &&
      (!replayContext.nativeSelected || replayContext.sample[0] <= 0.02);
  const Boolean validGoalParams =
      std::isfinite(goalDistTolerance) && goalDistTolerance >= 0.0 &&
      std::isfinite(goalYawTolerance) && goalYawTolerance >= 0.0 &&
      std::isfinite(standstillThreshold) && standstillThreshold >= 0.0;
  const Boolean goalHoldConfirmed = stationary && feedback.standstillDuration >= standstillThreshold;
  const Boolean shiftHoldConfirmed = stationary && feedback.standstillDuration >=
      std::max(0.2, standstillThreshold);
  const Boolean gearBoundary = segmentEnd + 1 < count;
  const Integer cusp = gearBoundary ? segmentEnd + 1 : segmentEnd;
  const Integer segmentStart = std::clamp(replayContext.workingSegmentStartIndex, 0, nearest);
  const Real chord = std::hypot(path.pointX[cusp] - path.pointX[segmentStart],
      path.pointY[cusp] - path.pointY[segmentStart]);
  const Real cuspDistance = distanceTo(path, cusp, feedback);
  const Real cuspTolerance = std::clamp(0.2 * chord, 0.00001, 0.10);
  Real cuspRemaining = cuspDistance;
  if (gearBoundary) {
    Integer refIndex = segmentEnd;
    Real segDx = path.pointX[cusp] - path.pointX[refIndex];
    Real segDy = path.pointY[cusp] - path.pointY[refIndex];
    Real segLen = std::hypot(segDx, segDy);
    while (segLen <= 1.0e-5 && refIndex > segmentStart) {
      --refIndex;
      segDx = path.pointX[cusp] - path.pointX[refIndex];
      segDy = path.pointY[cusp] - path.pointY[refIndex];
      segLen = std::hypot(segDx, segDy);
    }
    if (segLen > 1.0e-5) {
      cuspRemaining = ((path.pointX[cusp] - feedback.vehicleX) * segDx +
          (path.pointY[cusp] - feedback.vehicleY) * segDy) / segLen;
    }
  }
  const Real cuspStopDistance = std::min(cuspTolerance, 0.025);
  const Boolean waitingAtCusp = gearBoundary && cuspDistance <= cuspTolerance &&
      cuspRemaining <= cuspStopDistance;
  const Boolean travelled = chord > 0.00001 &&
      distanceTo(path, segmentStart, feedback) >= std::min(0.5 * chord, 0.10);
  const Boolean canShiftAtCusp = waitingAtCusp && shiftHoldConfirmed && travelled;
  Integer target = nearest;
  while (target < segmentEnd && distanceTo(path, target, feedback) < lookaheadDistance) ++target;
  const Real angle = std::remainder(path.pointYaw[target] - feedback.vehicleYaw,
      2.0 * 3.141592653589793);
  const Real dx = path.pointX[target] - feedback.vehicleX;
  const Real dy = path.pointY[target] - feedback.vehicleY;
  const Real localY = dy * std::cos(feedback.vehicleYaw) - dx * std::sin(feedback.vehicleYaw);
  const Integer gear = path.gear[nearest];
  const Boolean recovery = decisionContext.requestRecovery;
  const Real configuredLimit = recovery ? recoverySpeed : maxSpeedNormal;
  const Real limit = recovery ? std::min(0.15, configuredLimit) : configuredLimit;
  const Real endpointYaw = std::remainder(path.pointYaw[count - 1] - feedback.vehicleYaw,
      2.0 * 3.141592653589793);
  const Real endpointDistance = distanceTo(path, count - 1, feedback);
  const Boolean nearGoal = !gearBoundary && endpointDistance <= goalDistTolerance;
  const Boolean poseReached = nearGoal && std::abs(endpointYaw) <= goalYawTolerance;
  // Keep the moving approach and yaw correction. Do not launch a short final
  // segment from rest inside the stop zone just to correct heading.
  const Boolean terminalHold = nearGoal && stationary &&
      (poseReached || !travelled || gear != feedback.gear || path.targetSpeed[count - 1] == 0.0);
  const Boolean stopAtGoal = terminalHold || (poseReached && endpointDistance <= 0.08);
  const Real steeringRefSpeed = std::min(limit, path.targetSpeed[nearest]);
  const Real postStopTargetSpeed = (stopAtGoal || waitingAtCusp) ? 0.0 : steeringRefSpeed;
  const Boolean mayDrive = gear == feedback.gear && postStopTargetSpeed > 0.0 &&
      (stationary || (gear == 1 ? feedback.speed >= 0.0 : feedback.speed <= 0.0));

  out.active = true;
  out.retained = retained;
  out.nearest = nearest;
  out.segmentStart = segmentStart;
  out.segmentEnd = segmentEnd;
  out.cusp = cusp;
  out.target = target;
  out.gear = gear;
  out.gearBoundary = gearBoundary;
  out.stationary = stationary;
  out.validGoalParams = validGoalParams;
  out.goalHoldConfirmed = goalHoldConfirmed;
  out.shiftHoldConfirmed = shiftHoldConfirmed;
  out.waitingAtCusp = waitingAtCusp;
  out.travelled = travelled;
  out.canShiftAtCusp = canShiftAtCusp;
  out.nearGoal = nearGoal;
  out.poseReached = poseReached;
  out.terminalHold = terminalHold;
  out.stopAtGoal = stopAtGoal;
  out.mayDrive = mayDrive;
  out.speed = speed;
  out.configuredLimit = configuredLimit;
  out.limit = limit;
  out.endpointYaw = endpointYaw;
  out.endpointDistance = endpointDistance;
  out.steeringRefSpeed = steeringRefSpeed;
  out.postStopTargetSpeed = postStopTargetSpeed;
  out.referenceCurvature = path.curvature[target];
  out.longitudinalError = dx * std::cos(feedback.vehicleYaw) + dy * std::sin(feedback.vehicleYaw);
  out.lateralError = localY;
  out.headingError = angle;
}

void stepProposeLongitudinalAndSteer(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const EnvironmentObstacleData& environment,
    const DecisionContextData& decisionContext, Boolean resetTaskState,
    const ControlFramePreparationData& prepared, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext, Real maxAllowedSteer, Real lateralKp,
    Real headingKp, const NativeLongitudinalFeedback* injected,
    ControlProposalContextData& out) {
  (void)environment;
  (void)resetTaskState;
  out = ControlProposalContextData{};
  if (!replayContext.trackingBranchActive || !trackingContext.active) {
    return;
  }
  NativeLongitudinalFeedback localNative{};
  const NativeLongitudinalFeedback* measured = nullptr;
  if (injected) {
    measured = injected;
  } else if (replayContext.nativeFeedbackActive) {
    localNative = makeNativeFeedback(feedback, prepared, replayContext.nativeSampleMatches);
    measured = &localNative;
  }

  Real targetSpeed = trackingContext.postStopTargetSpeed;
  ApaMbdSteeringInput steering{
      .ReferenceCurvature = trackingContext.referenceCurvature,
      .LongitudinalError = trackingContext.longitudinalError,
      .LateralError = trackingContext.lateralError,
      .HeadingError = trackingContext.headingError,
      .ReferenceSpeedMagnitude = trackingContext.steeringRefSpeed,
      .LateralGain = lateralKp,
      .HeadingGain = headingKp,
      .SteeringLimit = maxAllowedSteer,
      .PreviousSteer = replayContext.workingLastSteerOutput,
      .Reverse = trackingContext.gear == 2};

  const Boolean proposeNative = replayContext.nativeSelected && trackingContext.mayDrive;
  Boolean overspeedLatched = replayContext.workingNative.overspeed;
  LongitudinalProposal proposal{};
  if (proposeNative) {
    proposal = proposeLongitudinal(feedback, path, *measured, replayContext.workingNative,
        trackingContext.segmentStart, trackingContext.cusp, trackingContext.limit, targetSpeed);
    overspeedLatched = overspeedLatched || proposal.state.overspeed;
    targetSpeed = proposal.speed;
    if (proposal.valid) {
      // The preview point is not a tracking error on a curved, sparse path.
      steering.ReferenceCurvature = proposal.curvature;
      steering.LongitudinalError = proposal.longitudinalError;
      steering.LateralError = proposal.lateralError;
      steering.HeadingError = proposal.headingError;
      steering.ReferenceSpeedMagnitude = proposal.speed;
      if (!trackingContext.gearBoundary && !decisionContext.requestRecovery) {
        steering.LateralGain *= terminalLateralWeight(
            steering, proposal.remaining, trackingContext.endpointYaw);
        steering.HeadingGain *= terminalHeadingScale(
            steering, proposal.remaining, trackingContext.endpointYaw);
      }
    }
  } else if (replayContext.nativeSelected) {
    targetSpeed = 0.0;
  }

  Real limitedSteer = 0.0;
  const Boolean steerValid = (!replayContext.nativeSelected ||
      std::isfinite(trackingContext.configuredLimit)) &&
      apaMbdProposeSteering(&steering, &limitedSteer);

  out.active = true;
  out.proposeNative = proposeNative;
  out.proposalValid = proposal.valid;
  out.steerValid = steerValid;
  out.overspeedLatched = overspeedLatched;
  out.targetSpeed = targetSpeed;
  out.limitedSteer = limitedSteer;
  out.steeringLateralError = steering.LateralError;
  out.steeringHeadingError = steering.HeadingError;
  out.proposalRemaining = proposal.remaining;
  out.proposalProgress = proposal.progress;
  out.proposalAcceleration = proposal.acceleration;
  out.proposalThrottle = proposal.throttle;
  out.proposalBrake = proposal.brake;
  out.proposedNativeState = proposal.state;
}

void stepCheckSafetyAndCommit(const VehicleFeedbackData& feedback, const ParkingPathData& path,
    const EnvironmentObstacleData& environment, const DecisionContextData& decisionContext,
    Boolean resetTaskState, const ControlReplayContextData& replayContext,
    const SegmentTrackingContextData& trackingContext,
    const ControlProposalContextData& proposalContext, Real prevLateralIntegral,
    Real prevLastThrottleOutput, Real prevLastBrakeOutput,
    const ApaControlInputCache& prevCachedInput, const ApaControlOutputCache& prevCachedOutput,
    Real standstillThreshold, const NativeLongitudinalFeedback* injected,
    ApaControlOutputCache& outResult, Integer& nextCurrentTargetIndex,
    Integer& nextSegmentStartIndex, Real& nextLastTimestamp, Real& nextLateralIntegral,
    Real& nextLastSteerOutput, Real& nextLastThrottleOutput, Real& nextLastBrakeOutput,
    Boolean& nextClockInitialized, Boolean& nextReplayInvalid, Boolean& nextLiveSceneSeen,
    std::uint64_t& nextLastLiveSceneVersion, std::uint64_t& nextLastTypedNativeFrameId,
    ApaControlInputCache& nextCachedInput, ApaControlOutputCache& nextCachedOutput,
    ApaNativeLongitudinalState& nextNativeLongitudinal, Real& nextSegmentStallElapsed,
    Boolean& nextSegmentStallTracking) {
  nextCurrentTargetIndex = replayContext.workingTargetIndex;
  nextSegmentStartIndex = replayContext.workingSegmentStartIndex;
  nextLastTimestamp = replayContext.workingLastTimestamp;
  nextLateralIntegral = resetTaskState ? 0.0 : prevLateralIntegral;
  nextLastSteerOutput = replayContext.workingLastSteerOutput;
  nextLastThrottleOutput = resetTaskState ? 0.0 : prevLastThrottleOutput;
  nextLastBrakeOutput = resetTaskState ? 0.0 : prevLastBrakeOutput;
  nextClockInitialized = replayContext.workingClockInitialized;
  nextReplayInvalid = replayContext.nextReplayInvalid;
  nextLiveSceneSeen = replayContext.workingLiveSceneSeen;
  nextLastLiveSceneVersion = replayContext.workingLastLiveSceneVersion;
  nextLastTypedNativeFrameId = replayContext.workingLastTypedNativeFrameId;
  nextCachedInput = resetTaskState ? ApaControlInputCache{} : prevCachedInput;
  nextCachedOutput = resetTaskState ? ApaControlOutputCache{} : prevCachedOutput;
  nextNativeLongitudinal = replayContext.workingNative;
  nextSegmentStallElapsed = replayContext.workingSegmentStallElapsed;
  nextSegmentStallTracking = replayContext.workingSegmentStallTracking;

  if (replayContext.replayHit) {
    outResult = ApaControlOutputCache{};
    copyControlOutput(outResult, replayContext.replayOutput);
    return;
  }

  outResult = ApaControlOutputCache{};
  outResult.actuatorCmd = replayContext.holdActuatorCmd;
  Boolean motionCommitted = false;
  Boolean nextStallTracking = false;
  Real nextStallElapsed = 0.0;

  if (!replayContext.trackingBranchActive) {
    if (replayContext.earlyErrorCode != 0) {
      if (replayContext.earlyEmergency) {
        stopForSafety(outResult, replayContext.earlyErrorCode);
      } else {
        outResult.errorCode = replayContext.earlyErrorCode;
      }
    }
  } else {
    NativeLongitudinalFeedback localNative{};
    const NativeLongitudinalFeedback* measured = nullptr;
    if (injected) {
      measured = injected;
    } else if (replayContext.nativeFeedbackActive) {
      localNative = makeNativeFeedback(feedback, ControlFramePreparationData{
          true, replayContext.nativeSampleMatches,
          replayContext.preparedRoadGravityAlongHeading},
          replayContext.nativeSampleMatches);
      measured = &localNative;
    }
    nextNativeLongitudinal.overspeed = proposalContext.overspeedLatched;
    Integer blocked = 0;
    if (nextNativeLongitudinal.overspeed) {
      blocked = 304;
    } else if (!trackingContext.validGoalParams || !proposalContext.steerValid ||
        (proposalContext.proposeNative && !proposalContext.proposalValid)) {
      blocked = 302;
    } else {
      blocked = safetyError(feedback, path, environment, replayContext.workingClockInitialized,
          replayContext.workingLastTimestamp, replayContext.prevFeedbackSpeed,
          trackingContext.retained, trackingContext.segmentStart, trackingContext.cusp,
          trackingContext.nearest, proposalContext.limitedSteer, proposalContext.targetSpeed,
          measured);
    }
    const Boolean holdForEnd = trackingContext.gearBoundary ?
        trackingContext.shiftHoldConfirmed : trackingContext.goalHoldConfirmed;
    const Boolean outsideEndPose = trackingContext.gearBoundary ?
        !trackingContext.waitingAtCusp : !trackingContext.poseReached;
    const Boolean stoppedShort = outsideEndPose && proposalContext.targetSpeed <= 0.0 &&
        trackingContext.stationary;
    if (blocked == 0 && stoppedShort &&
        (trackingContext.nearGoal || trackingContext.nearest == trackingContext.segmentEnd)) {
      if (!trackingContext.travelled) {
        // Count only adjacent new frames of the same active segment, never pre-entry dwell.
        nextStallTracking = true;
        if (!replayContext.pathChanged && replayContext.workingSegmentStallTracking) {
          nextStallElapsed = replayContext.workingSegmentStallElapsed +
              (feedback.timestamp - replayContext.workingLastTimestamp);
        }
        if (holdForEnd && nextStallElapsed + 1.e-6 >= std::max(0.5, standstillThreshold)) {
          blocked = 306;
        }
      } else if (trackingContext.gear == feedback.gear && holdForEnd) {
        blocked = 306;
      }
    }
    if (blocked == 0 && proposalContext.proposeNative && proposalContext.proposalValid) {
      constexpr Real endStopWindow = 0.02; // Along-path diagnostic window, never a shift permission.
      const Boolean nearSegmentEnd = trackingContext.travelled &&
          proposalContext.proposalProgress > 0.0 &&
          proposalContext.proposalProgress >= proposalContext.proposalRemaining &&
          proposalContext.proposalRemaining <= endStopWindow;
      const Boolean stoppedByLongitudinal = holdForEnd && proposalContext.targetSpeed <= 0.0 &&
          proposalContext.proposalThrottle == 0.0 && proposalContext.proposalBrake > 0.0;
      if (nearSegmentEnd && stoppedByLongitudinal && outsideEndPose) {
        // Escape a stationary dead end through the existing stop/plan handshake.
        blocked = 306;
      }
    }
    if (blocked != 0) {
      stopForSafety(outResult, blocked);
    } else {
      nextCurrentTargetIndex = trackingContext.nearest;
      outResult.trackingFinished = trackingContext.poseReached && trackingContext.goalHoldConfirmed;
      outResult.controlCmd.controlActive = true;
      outResult.controlCmd.targetSteer = proposalContext.limitedSteer;
      outResult.controlCmd.targetSpeed = proposalContext.targetSpeed;
      outResult.controlCmd.targetGear = trackingContext.gear;
      outResult.controlCmd.headingError = proposalContext.steeringHeadingError;
      outResult.controlCmd.lateralError = -proposalContext.steeringLateralError; // Keep the diagnostic sign.
      outResult.actuatorCmd.targetSteerWheelAngle = proposalContext.limitedSteer * 15.0;
      if (trackingContext.canShiftAtCusp) {
        outResult.actuatorCmd.gearCommand = path.gear[trackingContext.cusp];
        outResult.actuatorCmd.handbrake = false;
        if (feedback.gear == path.gear[trackingContext.cusp]) {
          // Leave this cycle braked. The following frame can start the new segment.
          nextSegmentStartIndex = trackingContext.cusp;
          nextCurrentTargetIndex = trackingContext.cusp;
          nextNativeLongitudinal.projectionIndex = 0;
          nextNativeLongitudinal.projectionProgress = 0.0;
        }
      } else if (trackingContext.gear != feedback.gear && trackingContext.shiftHoldConfirmed &&
          !trackingContext.stopAtGoal && !trackingContext.waitingAtCusp) {
        // Request the shift while stationary; wait for measured gear before traction.
        outResult.actuatorCmd.gearCommand = trackingContext.gear;
        outResult.actuatorCmd.handbrake = false;
      } else if (proposalContext.proposeNative) {
        outResult.controlCmd.targetAcceleration = proposalContext.proposalAcceleration;
        outResult.controlCmd.remainingDistance = proposalContext.proposalRemaining;
        outResult.committedProjectionValid = true;
        outResult.committedSegmentStartIndex = trackingContext.segmentStart;
        outResult.committedSegmentEndIndex = trackingContext.cusp;
        outResult.committedSegmentProgressM = proposalContext.proposalProgress;
        outResult.actuatorCmd.handbrake = false;
        outResult.actuatorCmd.throttlePedal = proposalContext.proposalThrottle;
        outResult.actuatorCmd.brakePedal = proposalContext.proposalBrake;
        nextNativeLongitudinal = proposalContext.proposedNativeState;
        motionCommitted = true;
      } else if (trackingContext.mayDrive) {
        outResult.actuatorCmd.handbrake = false;
        const Real error = proposalContext.targetSpeed - trackingContext.speed;
        if (error < 0.0) {
          outResult.actuatorCmd.brakePedal = std::min(0.8, -3.0 * error + 0.1);
        } else {
          outResult.actuatorCmd.brakePedal = 0.0;
          outResult.actuatorCmd.throttlePedal = std::min(0.4, 0.6 * error);
        }
      }
      nextLastSteerOutput = proposalContext.limitedSteer;
    }
  }

  if (nextNativeLongitudinal.selected && !motionCommitted) {
    nextNativeLongitudinal.holdPending = true;
  }
  if (replayContext.validFeedback && replayContext.fresh) {
    const auto& scene = environment.liveScene;
    if (scene.present && (!nextLiveSceneSeen || scene.version > nextLastLiveSceneVersion)) {
      nextLiveSceneSeen = true;
      nextLastLiveSceneVersion = scene.version;
    }
    nextClockInitialized = true;
    nextLastTimestamp = feedback.timestamp;
    nextReplayInvalid = false;
    nextCachedInput = cacheControlInputFields(
        feedback, path, environment, decisionContext, resetTaskState);
    copyControlOutput(nextCachedOutput, outResult);
    if (replayContext.cycleMatches && feedback.native.present) {
      nextLastTypedNativeFrameId = feedback.native.frameId;
    }
    nextSegmentStallTracking = nextStallTracking;
    nextSegmentStallElapsed = nextStallElapsed;
    nextNativeLongitudinal.lastSample = replayContext.sample;
    nextNativeLongitudinal.lastSampleValid = replayContext.sampleValid;
  }
}

} // namespace apa::control
