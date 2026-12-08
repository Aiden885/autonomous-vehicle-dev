#include "ExecuteSafeTracking.hpp"
#include "ApaStaticSweep.hpp"
#include "NativeLongitudinal.hpp"
#include "nativeSteering.h"
#include "apaVehicleDefaults.h"
#include <algorithm>
#include <cmath>
#ifdef APA_CONTROL_HAS_1112_PREDICTION
#include "typedPrediction.h"
#endif

namespace apa::control {
namespace {
Real distanceTo(const ParkingPathData& path, Integer i, const VehicleFeedbackData& feedback) {
  return std::hypot(path.pointX[i] - feedback.vehicleX, path.pointY[i] - feedback.vehicleY);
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

Boolean sameControlFrame(const ExecuteSafeTrackingTraits::Input& a, const ApaControlInputCache& b) {
  const auto& x = a.feedback;
  const auto& y = b.feedback;
  const auto& p = a.path;
  const auto& q = b.path;
  const auto& s = a.environment;
  const auto& t = b.environment;
  return x.valid == y.valid && x.vehicleX == y.vehicleX && x.vehicleY == y.vehicleY &&
      x.vehicleYaw == y.vehicleYaw && x.speed == y.speed && x.gear == y.gear &&
      x.standstill == y.standstill && x.standstillDuration == y.standstillDuration &&
      x.native == y.native &&
      a.decisionContext.allowTracking == b.decisionContext.allowTracking &&
      a.decisionContext.requestRecovery == b.decisionContext.requestRecovery &&
      a.decisionContext.pathVersion == b.decisionContext.pathVersion &&
      p.planOk == q.planOk && p.candidateRejected == q.candidateRejected &&
      p.pointCount == q.pointCount && p.pointX == q.pointX && p.pointY == q.pointY &&
      p.pointYaw == q.pointYaw && p.curvature == q.curvature &&
      p.signedIntervalDistance == q.signedIntervalDistance &&
      p.recoveryPrefixLength == q.recoveryPrefixLength &&
      p.gear == q.gear && p.targetSpeed == q.targetSpeed &&
      s.environmentValid == t.environmentValid && s.boundaryLineCount == t.boundaryLineCount &&
      s.obstaclePointCount == t.obstaclePointCount && s.lineStartX == t.lineStartX &&
      s.lineStartY == t.lineStartY && s.lineEndX == t.lineEndX && s.lineEndY == t.lineEndY &&
      s.pointX == t.pointX && s.pointY == t.pointY && s.liveScene == t.liveScene &&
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
Integer safetyError(const ExecuteSafeTrackingTraits::Input& input, const ExecuteSafeTrackingTraits::State& state,
    Integer retained, Integer segmentStart, Integer segmentLast, Integer nearest,
    Real commandSteer, Real targetSpeed, const Telemetry* measured) {
  const auto& environment = input.environment;
  Integer error = 0;
  if (!environment.liveScene.present) {
    const auto& fb = input.feedback;
    const staticSweep::Footprint body{};
    const Real currentGap = staticSweep::poseClearance(environment,
        {fb.vehicleX, fb.vehicleY, fb.vehicleYaw}, body);
    const Real pathGap = staticSweep::pathClearance(environment, input.path, retained, body);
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
    const auto& path = input.path;
    const Apa1112PredictionPath segment{segmentLast - segmentStart + 1, nearest - segmentStart,
        path.gear[segmentStart], path.pathType, path.pointX.data() + segmentStart,
        path.pointY.data() + segmentStart, path.pointYaw.data() + segmentStart, targetSpeed};
    const auto& fb = input.feedback;
    const Real acceleration = measured ? measured->longitudinalAcceleration :
        (state.clockInitialized ?
            (fb.speed - state.cachedInput.feedback.speed) / (fb.timestamp - state.lastTimestamp) : 0.0);
    const Apa1112PredictionMotion motion{fb.vehicleX, fb.vehicleY, fb.vehicleYaw, fb.speed,
        acceleration, fb.yawRate, fb.steerAngle, commandSteer, fb.gear};
    error = apa1112_check_typed_online_safety(&live, &segment, &motion);
#else
    (void)state;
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

ApaControlInputCache cacheControlInput(const ExecuteSafeTrackingTraits::Input& src) {
  ApaControlInputCache dst{};
  dst.feedback = src.feedback;
  dst.path = src.path;
  dst.environment = src.environment;
  dst.decisionContext = src.decisionContext;
  dst.resetTaskState = src.resetTaskState;
  return dst;
}

void runControlFrame(const ExecuteSafeTrackingTraits::Input& input, const ExecuteSafeTrackingTraits::Param& param,
    ExecuteSafeTrackingTraits::State& state, const NativeLongitudinalFeedback* measured,
    ApaControlOutputCache& output) {
  if (input.resetTaskState) state = ExecuteSafeTrackingTraits::State{};
  const auto& fb = input.feedback;
  auto& native = state.nativeLongitudinal;
  const staticSweep::Pose current{fb.vehicleX, fb.vehicleY, fb.vehicleYaw};
  const Boolean validFeedback = fb.valid && std::isfinite(fb.timestamp) &&
      fb.timestamp >= 0.0 && std::isfinite(fb.speed) && fb.gear >= 0 && fb.gear <= 3 &&
      staticSweep::validPose(current);
  const Boolean sameTick = state.clockInitialized && fb.timestamp == state.lastTimestamp;
  const Boolean fresh = !state.clockInitialized || fb.timestamp > state.lastTimestamp;
  const Boolean allowed = input.decisionContext.allowTracking;
  native.selected = native.selected || measured != nullptr;
  const Boolean sampleValid = measured && validTelemetry(fb, *measured);
  const auto sample = sampleValid ? sampleValues(*measured) : std::array<Real, 5>{};
  const Boolean nativeReplay = !native.selected ||
      (sampleValid && native.lastSampleValid && sample == native.lastSample);
  const Boolean cycleMatches = sampleValid && (!state.clockInitialized ||
      std::abs(fb.timestamp - state.lastTimestamp - measured->cycleTime) <= 1.e-6);
  if (sameTick && (!validFeedback || !nativeReplay || !sameControlFrame(input, state.cachedInput))) {
    state.replayInvalid = true;
  }
  if (validFeedback && sameTick && !state.replayInvalid) {
    copyControlOutput(output, state.cachedOutput);
  } else {
    Boolean motionCommitted = false;
    if (validFeedback && fresh &&
        input.decisionContext.pathVersion != state.cachedInput.decisionContext.pathVersion) {
      native.projectionIndex = 0;
      native.projectionProgress = 0.0;
    }
    output = ApaControlOutputCache{};
    const Boolean motionStopped = !native.selected ||
        (cycleMatches && measured->motionSpeed <= 0.02);
    output.actuatorCmd = hold(fb, validFeedback && fresh, state.cachedInput.feedback.gear, motionStopped);
    if (allowed && (!validFeedback || !fresh)) {
      output.errorCode = 5;
    } else if (allowed && native.selected && !cycleMatches) {
      stopForSafety(output, 302);
    } else if (allowed && native.selected && native.overspeed) {
      stopForSafety(output, 304);
    } else if (allowed && input.path.recoveryPrefixLength != 0.0) {
      // The generic tracker cannot apply the native, frozen recovery allowances.
      stopForSafety(output, 305);
    } else if (allowed) {
      const auto& path = input.path;
      const auto& scene = input.environment.liveScene;
      const Boolean liveContinuous = !state.liveSceneSeen ||
          (scene.present && scene.version > state.lastLiveSceneVersion);
      const Integer count = path.pointCount;
      Boolean validPath = path.planOk && !path.candidateRejected && count > 1 && count <= 100;
      for (Integer i = 0; validPath && i < count; ++i) {
        validPath = (path.gear[i] == 1 || path.gear[i] == 2) &&
            staticSweep::validPose(staticSweep::pathPose(path, i)) &&
            std::isfinite(path.curvature[i]) &&
            std::isfinite(path.targetSpeed[i]) && path.targetSpeed[i] >= 0.0;
      }
      if (!liveContinuous || !validPath || !staticSweep::validScene(input.environment)) {
        stopForSafety(output, 302);
      } else {
        Integer nearest = std::clamp(state.currentTargetIndex, 0, count - 1);
        const Integer retained = nearest;
        const Integer segmentGear = path.gear[nearest];
        Integer segmentEnd = nearest;
        while (segmentEnd + 1 < count && path.gear[segmentEnd + 1] == segmentGear) ++segmentEnd;
        for (Integer i = nearest + 1; i <= segmentEnd; ++i) {
          if (distanceTo(path, i, fb) < distanceTo(path, nearest, fb)) nearest = i;
        }
        const Real speed = std::abs(fb.speed);
        const Boolean stationary = fb.standstill && speed <= 0.02 &&
            (!native.selected || measured->motionSpeed <= 0.02);
        const Boolean holdConfirmed = stationary && fb.standstillDuration >= 0.2;
        const Boolean gearBoundary = segmentEnd + 1 < count;
        const Integer cusp = gearBoundary ? segmentEnd + 1 : segmentEnd;
        const Integer segmentStart = std::clamp(state.segmentStartIndex, 0, nearest);
        const Real chord = std::hypot(path.pointX[cusp] - path.pointX[segmentStart],
            path.pointY[cusp] - path.pointY[segmentStart]);
        const Real cuspTolerance = std::clamp(0.2 * chord, 0.00001, 0.10);
        const Boolean waitingAtCusp = gearBoundary && distanceTo(path, cusp, fb) <= cuspTolerance;
        const Boolean travelled = chord > 0.00001 &&
            distanceTo(path, segmentStart, fb) >= std::min(0.5 * chord, 0.10);
        const Boolean canShiftAtCusp = waitingAtCusp && holdConfirmed && travelled;
        Integer target = nearest;
        while (target < segmentEnd && distanceTo(path, target, fb) < param.lookaheadDistance) ++target;
        const Real angle = std::remainder(path.pointYaw[target] - fb.vehicleYaw,
            2.0 * 3.141592653589793);
        const Real dx = path.pointX[target] - fb.vehicleX;
        const Real dy = path.pointY[target] - fb.vehicleY;
        const Real localY = dy * std::cos(fb.vehicleYaw) - dx * std::sin(fb.vehicleYaw);
        const Integer gear = path.gear[nearest];
        const Boolean recovery = input.decisionContext.requestRecovery;
        const Real configuredLimit = recovery ? param.recoverySpeed : param.maxSpeedNormal;
        const Real limit = recovery ? std::min(0.15, configuredLimit) : configuredLimit;
        const Real endpointYaw = std::remainder(path.pointYaw[count - 1] - fb.vehicleYaw,
            2.0 * 3.141592653589793);
        const Real endpointDistance = distanceTo(path, count - 1, fb);
        const Boolean poseReached = !gearBoundary && endpointDistance <= 0.10 &&
            std::abs(endpointYaw) <= 0.03490658503988659;
        const Boolean stopAtGoal = poseReached && (stationary || endpointDistance <= 0.08);
        Real targetSpeed = std::min(limit, path.targetSpeed[nearest]);
        ApaMbdSteeringInput steering{
            .ReferenceCurvature = path.curvature[target],
            .LongitudinalError = dx * std::cos(fb.vehicleYaw) + dy * std::sin(fb.vehicleYaw),
            .LateralError = localY,
            .HeadingError = angle,
            .ReferenceSpeedMagnitude = targetSpeed,
            .LateralGain = param.lateralKp,
            .HeadingGain = param.headingKp,
            .SteeringLimit = param.maxAllowedSteer,
            .PreviousSteer = state.lastSteerOutput,
            .Reverse = gear == 2};
        if (stopAtGoal || waitingAtCusp) targetSpeed = 0.0;
        const Boolean mayDrive = gear == fb.gear && targetSpeed > 0.0 &&
            (stationary || (gear == 1 ? fb.speed >= 0.0 : fb.speed <= 0.0));
        const Boolean proposeNative = native.selected && mayDrive;
        LongitudinalProposal proposal{};
        if (proposeNative) {
          proposal = proposeLongitudinal(input, *measured, native, segmentStart,
              cusp, limit, targetSpeed);
          native.overspeed = native.overspeed || proposal.state.overspeed;
          targetSpeed = proposal.speed;
          if (proposal.valid) {
            // The preview point is not a tracking error on a curved, sparse path.
            steering.ReferenceCurvature = proposal.curvature;
            steering.LongitudinalError = proposal.longitudinalError;
            steering.LateralError = proposal.lateralError;
            steering.HeadingError = proposal.headingError;
            steering.ReferenceSpeedMagnitude = proposal.speed;
            if (!gearBoundary && !recovery) {
              // Match LatCtrlV2's terminal lateral taper without replacing the steering or safety pipeline.
              const Real terminalLookahead = std::max(0.4, 0.2 * APA_VEHICLE_WHEELBASE_M);
              const Real ratio = std::clamp(proposal.remaining / terminalLookahead, 0.0, 1.0);
              const Real weight = std::max(0.15, ratio * ratio * (3.0 - 2.0 * ratio));
              steering.LateralGain *= weight;
            }
          }
        } else if (native.selected) {
          targetSpeed = 0.0;
        }
        Real limitedSteer = 0.0;
        const Boolean steerValid = (!native.selected || std::isfinite(configuredLimit)) &&
            apaMbdProposeSteering(&steering, &limitedSteer);
        Integer blocked = 0;
        if (native.overspeed) {
          blocked = 304;
        } else if (!steerValid || (proposeNative && !proposal.valid)) {
          blocked = 302;
        } else {
          blocked = safetyError(input, state, retained, segmentStart, cusp, nearest,
              limitedSteer, targetSpeed, measured);
        }
        if (blocked != 0) {
          stopForSafety(output, blocked);
        } else {
          state.currentTargetIndex = nearest;
          output.trackingFinished = poseReached && holdConfirmed;
          output.controlCmd.controlActive = true;
          output.controlCmd.targetSteer = limitedSteer;
          output.controlCmd.targetSpeed = targetSpeed;
          output.controlCmd.targetGear = gear;
          output.controlCmd.headingError = steering.HeadingError;
          output.controlCmd.lateralError = -steering.LateralError; // Keep the diagnostic sign.
          output.actuatorCmd.targetSteerWheelAngle = limitedSteer * 15.0;
          if (canShiftAtCusp) {
            output.actuatorCmd.gearCommand = path.gear[cusp];
            output.actuatorCmd.handbrake = false;
            if (fb.gear == path.gear[cusp]) {
              // Leave this cycle braked. The following frame can start the new segment.
              state.segmentStartIndex = cusp;
              state.currentTargetIndex = cusp;
              native.projectionIndex = 0;
              native.projectionProgress = 0.0;
            }
          } else if (gear != fb.gear && holdConfirmed && !stopAtGoal && !waitingAtCusp) {
            // Request the shift while stationary; wait for measured gear before traction.
            output.actuatorCmd.gearCommand = gear;
            output.actuatorCmd.handbrake = false;
          } else if (proposeNative) {
            output.controlCmd.targetAcceleration = proposal.acceleration;
            output.controlCmd.remainingDistance = proposal.remaining;
            output.committedProjectionValid = true;
            output.committedSegmentStartIndex = segmentStart;
            output.committedSegmentEndIndex = cusp;
            output.committedSegmentProgressM = proposal.progress;
            output.actuatorCmd.handbrake = false;
            output.actuatorCmd.throttlePedal = proposal.throttle;
            output.actuatorCmd.brakePedal = proposal.brake;
            native = proposal.state;
            motionCommitted = true;
          } else if (mayDrive) {
            output.actuatorCmd.handbrake = false;
            const Real error = targetSpeed - speed;
            if (error < 0.0) {
              output.actuatorCmd.brakePedal = std::min(0.8, -3.0 * error + 0.1);
            } else {
              output.actuatorCmd.brakePedal = 0.0;
              output.actuatorCmd.throttlePedal = std::min(0.4, 0.6 * error);
            }
          }
          state.lastSteerOutput = limitedSteer;
        }
      }
    }
    if (native.selected && !motionCommitted) {
      native.holdPending = true;
    }
    if (validFeedback && fresh) {
      const auto& scene = input.environment.liveScene;
      if (scene.present && (!state.liveSceneSeen || scene.version > state.lastLiveSceneVersion)) {
        state.liveSceneSeen = true;
        state.lastLiveSceneVersion = scene.version;
      }
      state.clockInitialized = true;
      state.lastTimestamp = fb.timestamp;
      state.replayInvalid = false;
      state.cachedInput = cacheControlInput(input);
      copyControlOutput(state.cachedOutput, output);
      if (cycleMatches && fb.native.present) state.lastTypedNativeFrameId = fb.native.frameId;
      native.lastSample = sample;
      native.lastSampleValid = sampleValid;
    }
  }
}

} // namespace

template <typename Traits>
void runPreparedControlFrame(const typename Traits::Input& input, const typename Traits::Param& param,
    typename Traits::State& state, const NativeLongitudinalFeedback* injected,
    ApaControlOutputCache& output) {
  if (injected) {
    runControlFrame(input, param, state, injected, output);
  } else if (input.prepared.nativePresent) {
    const auto& measured = input.feedback.native;
    const Boolean physicalFrameMatches = input.resetTaskState ||
        measured.frameId > state.lastTypedNativeFrameId ||
        (measured.frameId == state.lastTypedNativeFrameId &&
         input.feedback.timestamp == state.lastTimestamp);
    const Boolean sampleMatches = input.prepared.sampleMatches && physicalFrameMatches;
    const NativeLongitudinalFeedback native{
        sampleMatches ? &measured.vehicleProfileId[0] : "",
        measured.motionSpeed, measured.longitudinalAcceleration,
        input.prepared.roadGravityAlongHeading, measured.cycleTime, measured.maxAbsAcceleration};
    runControlFrame(input, param, state, &native, output);
  } else {
    runControlFrame(input, param, state, nullptr, output);
  }
}

template void runPreparedControlFrame<ExecuteSafeTrackingTraits>(const ExecuteSafeTrackingTraits::Input&,
    const ExecuteSafeTrackingTraits::Param&, ExecuteSafeTrackingTraits::State&,
    const NativeLongitudinalFeedback*, ApaControlOutputCache&);

} // namespace apa::control
