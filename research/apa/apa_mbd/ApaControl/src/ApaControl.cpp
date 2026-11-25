#include "ApaControl.hpp"
#include "ApaStaticSweep.hpp"
#include "NativeLongitudinal.hpp"
#include "nativeSteering.h"
#include <algorithm>
#ifdef APA_CONTROL_HAS_1112_PREDICTION
#include "typedPrediction.h"
#endif

namespace apa {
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

Boolean sameControlFrame(const ApaControlTraits::Input& a, const ApaControlTraits::Input& b) {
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
void stopForSafety(ApaControlTraits::Output& output, Integer errorCode) {
  output.errorCode = errorCode;
  output.emergencyTriggered = true;
  output.controlCmd.emergencyBrake = true;
}

/** @brief Dispatches same-frame safety without substituting offline safety for live input. */
Integer safetyError(const ApaControlTraits::Input& input, const ApaControlTraits::State& state,
    Integer retained, Integer segmentStart, Integer segmentLast, Integer nearest,
    Real commandSteer, Real targetSpeed, const control::Telemetry* measured) {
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
}

/**
 * @brief Applies native live or offline static safety, timing and stopped gear-change guards.
 * @cn_name 安全运动控制
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 控制包
 * @tag_level2 跟踪组
 * @tag_level3 运动控制
 * @version 1.1
 * @date 2026-11-23
 * @author aide
 */
void ApaControl::run(const Input& input, Output& output) {
  const auto& measured = input.feedback.native;
  if (measured.present) {
    const auto end = std::find(measured.vehicleProfileId.begin(), measured.vehicleProfileId.end(), '\0');
    const auto length = static_cast<std::size_t>(end - measured.vehicleProfileId.begin());
    const auto yaw = input.feedback.vehicleYaw;
    const Boolean physicalFrameMatches = input.resetTaskState ||
        measured.frameId > state_.lastTypedNativeFrameId ||
        (measured.frameId == state_.lastTypedNativeFrameId &&
         input.feedback.timestamp == state_.lastTimestamp);
    const Boolean sampleMatches = measured.frameId != 0 && physicalFrameMatches &&
        end != measured.vehicleProfileId.end() &&
        (!input.environment.liveScene.present || input.environment.liveScene.version == measured.frameId) &&
        std::hypot(measured.roadGravityX, measured.roadGravityY) <= 9.80665 &&
        measured.cycleTime <= 0.02 + 1.e-9;
    const NativeLongitudinalFeedback native{
        sampleMatches ? std::string_view(measured.vehicleProfileId.data(), length) : std::string_view{},
        measured.motionSpeed, measured.longitudinalAcceleration,
        measured.roadGravityX * std::cos(yaw) + measured.roadGravityY * std::sin(yaw),
        measured.cycleTime, measured.maxAbsAcceleration};
    runFrame(input, &native, output);
  } else {
    runFrame(input, nullptr, output);
  }
}

void ApaControl::runWithNativeLongitudinal(const Input& input,
    const NativeLongitudinalFeedback& feedback, Output& output) {
  runFrame(input, &feedback, output);
}

/** @brief Admit one fresh control frame before committing steering or native pedal state. */
void ApaControl::runFrame(const Input& input, const NativeLongitudinalFeedback* measured,
    Output& output) {
  if (input.resetTaskState) state_ = State{};
  const auto& fb = input.feedback;
  auto& native = state_.nativeLongitudinal;
  const staticSweep::Pose current{fb.vehicleX, fb.vehicleY, fb.vehicleYaw};
  const Boolean validFeedback = fb.valid && std::isfinite(fb.timestamp) &&
      fb.timestamp >= 0.0 && std::isfinite(fb.speed) && fb.gear >= 0 && fb.gear <= 3 &&
      staticSweep::validPose(current);
  const Boolean sameTick = state_.clockInitialized && fb.timestamp == state_.lastTimestamp;
  const Boolean fresh = !state_.clockInitialized || fb.timestamp > state_.lastTimestamp;
  const Boolean allowed = input.decisionContext.allowTracking;
  native.selected = native.selected || measured != nullptr;
  const Boolean sampleValid = measured && control::validTelemetry(fb, *measured);
  const auto sample = sampleValid ? control::sampleValues(*measured) : std::array<Real, 5>{};
  const Boolean nativeReplay = !native.selected ||
      (sampleValid && native.lastSampleValid && sample == native.lastSample);
  const Boolean cycleMatches = sampleValid && (!state_.clockInitialized ||
      std::abs(fb.timestamp - state_.lastTimestamp - measured->cycleTime) <= 1.e-6);
  if (sameTick && (!validFeedback || !nativeReplay || !sameControlFrame(input, state_.cachedInput))) {
    state_.replayInvalid = true;
  }
  if (validFeedback && sameTick && !state_.replayInvalid) {
    output = state_.cachedOutput;
  } else {
    Boolean motionCommitted = false;
    output = Output{};
    const Boolean motionStopped = !native.selected ||
        (cycleMatches && measured->motionSpeed <= 0.02);
    output.actuatorCmd = hold(fb, validFeedback && fresh, state_.cachedInput.feedback.gear, motionStopped);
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
      const Boolean liveContinuous = !state_.liveSceneSeen ||
          (scene.present && scene.version > state_.lastLiveSceneVersion);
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
        Integer nearest = std::clamp(state_.currentTargetIndex, 0, count - 1);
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
        const Integer segmentStart = std::clamp(state_.segmentStartIndex, 0, nearest);
        const Real chord = std::hypot(path.pointX[cusp] - path.pointX[segmentStart],
            path.pointY[cusp] - path.pointY[segmentStart]);
        const Real cuspTolerance = std::clamp(0.2 * chord, 0.00001, 0.10);
        const Boolean waitingAtCusp = gearBoundary && distanceTo(path, cusp, fb) <= cuspTolerance;
        const Boolean travelled = chord > 0.00001 &&
            distanceTo(path, segmentStart, fb) >= std::min(0.5 * chord, 0.10);
        const Boolean canShiftAtCusp = waitingAtCusp && holdConfirmed && travelled;
        Integer target = nearest;
        while (target < segmentEnd && distanceTo(path, target, fb) < param_.lookaheadDistance) ++target;
        const Real angle = std::remainder(path.pointYaw[target] - fb.vehicleYaw,
            2.0 * 3.141592653589793);
        const Real dx = path.pointX[target] - fb.vehicleX;
        const Real dy = path.pointY[target] - fb.vehicleY;
        const Real localY = dy * std::cos(fb.vehicleYaw) - dx * std::sin(fb.vehicleYaw);
        const Integer gear = path.gear[nearest];
        const Boolean recovery = input.decisionContext.requestRecovery;
        const Real configuredLimit = recovery ? param_.recoverySpeed : param_.maxSpeedNormal;
        const Real limit = recovery ? std::min(0.15, configuredLimit) : configuredLimit;
        const Real endpointYaw = std::remainder(path.pointYaw[count - 1] - fb.vehicleYaw,
            2.0 * 3.141592653589793);
        const Boolean nearGoal = segmentEnd == count - 1 &&
            distanceTo(path, count - 1, fb) <= 0.15;
        Real targetSpeed = std::min(limit, path.targetSpeed[nearest]);
        const ApaMbdSteeringInput steering{
            .ReferenceCurvature = path.curvature[target],
            .LongitudinalError = dx * std::cos(fb.vehicleYaw) + dy * std::sin(fb.vehicleYaw),
            .LateralError = localY,
            .HeadingError = angle,
            .ReferenceSpeedMagnitude = targetSpeed,
            .LateralGain = param_.lateralKp,
            .HeadingGain = param_.headingKp,
            .SteeringLimit = param_.maxAllowedSteer,
            .PreviousSteer = state_.lastSteerOutput,
            .Reverse = gear == 2};
        Real limitedSteer = 0.0;
        const Boolean steerValid = (!native.selected || std::isfinite(configuredLimit)) &&
            apaMbdProposeSteering(&steering, &limitedSteer);
        if (nearGoal || waitingAtCusp) targetSpeed = 0.0;
        const Boolean mayDrive = gear == fb.gear && targetSpeed > 0.0 &&
            (stationary || (gear == 1 ? fb.speed >= 0.0 : fb.speed <= 0.0));
        const Boolean proposeNative = native.selected && mayDrive && steerValid;
        control::LongitudinalProposal proposal{};
        if (proposeNative) {
          proposal = control::proposeLongitudinal(input, *measured, native, segmentStart,
              nearest, cusp, limit, targetSpeed);
          native.overspeed = native.overspeed || proposal.state.overspeed;
          targetSpeed = proposal.speed;
        } else if (native.selected) {
          targetSpeed = 0.0;
        }
        Integer blocked = 0;
        if (native.overspeed) {
          blocked = 304;
        } else if (!steerValid || (proposeNative && !proposal.valid)) {
          blocked = 302;
        } else {
          blocked = safetyError(input, state_, retained, segmentStart, cusp, nearest,
              limitedSteer, targetSpeed, measured);
        }
        if (blocked != 0) {
          stopForSafety(output, blocked);
        } else {
          state_.currentTargetIndex = nearest;
          output.trackingFinished = nearGoal && holdConfirmed && std::abs(endpointYaw) <= 0.05;
          output.controlCmd.controlActive = true;
          output.controlCmd.targetSteer = limitedSteer;
          output.controlCmd.targetSpeed = targetSpeed;
          output.controlCmd.targetGear = gear;
          output.controlCmd.headingError = angle;
          output.controlCmd.lateralError = -localY; // Keep the existing diagnostic sign.
          output.actuatorCmd.targetSteerWheelAngle = limitedSteer * 15.0;
          if (canShiftAtCusp) {
            output.actuatorCmd.gearCommand = path.gear[cusp];
            output.actuatorCmd.handbrake = false;
            if (fb.gear == path.gear[cusp]) {
              // Leave this cycle braked. The following frame can start the new segment.
              state_.segmentStartIndex = cusp;
              state_.currentTargetIndex = cusp;
            }
          } else if (gear != fb.gear && holdConfirmed && !nearGoal && !waitingAtCusp) {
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
          state_.lastSteerOutput = limitedSteer;
        }
      }
    }
    if (native.selected && !motionCommitted) {
      native.holdPending = true;
    }
    if (validFeedback && fresh) {
      const auto& scene = input.environment.liveScene;
      if (scene.present && (!state_.liveSceneSeen || scene.version > state_.lastLiveSceneVersion)) {
        state_.liveSceneSeen = true;
        state_.lastLiveSceneVersion = scene.version;
      }
      state_.clockInitialized = true;
      state_.lastTimestamp = fb.timestamp;
      state_.replayInvalid = false;
      state_.cachedInput = input;
      state_.cachedOutput = output;
      if (cycleMatches && fb.native.present) state_.lastTypedNativeFrameId = fb.native.frameId;
      native.lastSample = sample;
      native.lastSampleValid = sampleValid;
    }
  }
}

} // namespace apa
