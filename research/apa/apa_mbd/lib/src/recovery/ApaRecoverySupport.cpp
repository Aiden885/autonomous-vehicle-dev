#include <ApaRecoverySupport.hpp>
#include <ApaNativePathAssembly.hpp>
#include <cmath>

#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
#include <typedRecovery.h>
#include <algorithm>
#endif

namespace apa::recovery_support {
namespace {

constexpr Integer rejected = 65;

Boolean validTimeout(Real timeout) {
  return std::isfinite(timeout) && timeout > 0.0 && timeout <= 15.0;
}

#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
static_assert(rejected == Apa1112RecoveryRejected);
constexpr std::size_t kMaxRecoveryObstacles = std::tuple_size_v<decltype(LiveScene::obstacles)>;
static_assert(kMaxRecoveryObstacles == Apa1112RecoveryMaxObstacles);

/** @brief Copy live obstacle views without rescanning or changing their source identities. */
Boolean obstacleViews(const LiveScene& scene,
    std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles>& obstacles) {
  Boolean valid = scene.obstacleCount >= 0 &&
      scene.obstacleCount <= static_cast<Integer>(obstacles.size());
  for (Integer i = 0; valid && i < scene.obstacleCount; ++i) {
    const auto& shape = scene.obstacles[i];
    valid = std::find(shape.sourceId.begin(), shape.sourceId.end(), '\0') != shape.sourceId.end();
    if (valid) {
      obstacles[i] = {shape.sourceId.data(), {shape.vertexCount, shape.vertexX.data(), shape.vertexY.data()},
          shape.velocityX, shape.velocityY};
    }
  }
  return valid;
}

/** @brief Marshal the stopped world-frame snapshot into the isolated vendor adapter. */
Apa1112RecoveryRequest makeRequest(const RecoverySnapshot& input,
    const std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles>& obstacles, Real maxPrefix, Real timeout) {
  const auto& feedback = input.feedback;
  const auto& native = feedback.native;
  const auto& task = input.task;
  const auto& environment = input.environment;
  return {{feedback.vehicleX, feedback.vehicleY, feedback.vehicleYaw},
      {task.targetX, task.targetY, task.targetYaw},
      {task.slotPoint1X, task.slotPoint2X, task.slotPoint3X, task.slotPoint4X},
      {task.slotPoint1Y, task.slotPoint2Y, task.slotPoint3Y, task.slotPoint4Y},
      feedback.gear, task.parkingAction, task.targetSlotKind, task.slotEntranceEdge,
      static_cast<std::uint64_t>(task.taskId), native.frameId, environment.liveScene.version,
      native.recoveryId, input.decisionContext.recoveryId, native.stopEventId,
      native.vehicleProfileId.data(), feedback.timestamp, native.stopStandstillDuration,
      native.cycleTime, feedback.speed, native.motionSpeed, native.longitudinalAcceleration,
      native.roadGravityX, native.roadGravityY, native.steeringCommand, native.maxAbsAcceleration,
      {environment.boundaryLineCount, environment.lineStartX.data(), environment.lineStartY.data(),
        environment.lineEndX.data(), environment.lineEndY.data()},
      {environment.virtualLineCount, environment.virtualLineStartX.data(), environment.virtualLineStartY.data(),
        environment.virtualLineEndX.data(), environment.virtualLineEndY.data()},
      {environment.obstaclePointCount, environment.pointX.data(), environment.pointY.data()},
      environment.liveScene.obstacleCount, obstacles.data(), maxPrefix, timeout};
}

/** @brief Check that the typed inputs carry an acknowledged recovery transaction. */
Boolean eligible(const RecoverySnapshot& input) {
  const auto& native = input.feedback.native;
  const auto terminator = std::find(native.vehicleProfileId.begin(), native.vehicleProfileId.end(), '\0');
  const Boolean valid = input.feedback.valid && native.present && native.stopConfirmed &&
      input.task.taskValid && input.task.taskId > 0 && input.environment.environmentValid &&
      input.environment.liveScene.present && input.decisionContext.recoveryId != 0 &&
      native.recoveryId == input.decisionContext.recoveryId && native.stopEventId != 0 &&
      terminator != native.vehicleProfileId.end();
  return valid;
}

Integer preflight(const RecoverySnapshot& input, Real maxRecoveryTimeout,
    std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles>& obstacles) {
  const Real elapsed = input.decisionContext.recoveryElapsedTime;
  Integer status = rejected;
  if (eligible(input) && std::isfinite(elapsed) && elapsed >= 0.0 &&
      validTimeout(maxRecoveryTimeout) && obstacleViews(input.environment.liveScene, obstacles)) {
    status = elapsed < maxRecoveryTimeout ? 0 : Apa1112RecoveryTimeout;
  }
  return status;
}
#endif

} // namespace

Boolean validRecoveryParams(const RecoveryParams& params) {
  return validTimeout(params.maxRecoveryTimeout) &&
      std::isfinite(params.prefixLength) && params.prefixLength > 0.0 && params.prefixLength <= 0.8 &&
      std::isfinite(params.recoverySpeed) && params.recoverySpeed > 0.0 && params.recoverySpeed <= 0.15;
}

Integer checkRecoveryEligibility(const RecoverySnapshot& input, Real maxRecoveryTimeout) {
  Integer status = rejected;
#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
  std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles> obstacles{};
  status = preflight(input, maxRecoveryTimeout, obstacles);
#else
  (void)input;
  (void)maxRecoveryTimeout;
#endif
  return status;
}

Integer planRecoverySamples(const RecoverySnapshot& input, const RecoveryParams& params,
    NativeRecoveryTrajectory& output) {
  output = NativeRecoveryTrajectory{};
  Integer status = rejected;
#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
  std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles> obstacles{};
  if (validRecoveryParams(params)) {
    status = preflight(input, params.maxRecoveryTimeout, obstacles);
  }
  if (status == 0) {
    const Real elapsed = input.decisionContext.recoveryElapsedTime;
    const auto request = makeRequest(input, obstacles, params.prefixLength, params.maxRecoveryTimeout - elapsed);
    Apa1112RecoveryResult result{};
    status = apa1112_plan_typed_recovery(&request, &result);
    if (status == 0 && result.Count >= 2 && result.Count <= Apa1112RecoveryMaxSamples) {
      auto& samples = output.samples;
      samples.count = result.Count;
      std::copy_n(result.X, samples.count, samples.x.begin());
      std::copy_n(result.Y, samples.count, samples.y.begin());
      std::copy_n(result.Yaw, samples.count, samples.yaw.begin());
      std::copy_n(result.SignedOdo, samples.count, samples.odo.begin());
      output.prefixLength = result.PrefixLength;
    }
  }
#else
  (void)input;
  (void)params;
#endif
  return status;
}

ParkingPathData assembleRecoveryPath(const NativeRecoveryTrajectory& result, const ParkingTaskData& task,
    Real prefixLength, Real recoverySpeed) {
  ParkingPathData path{};
  constexpr Real joinTolerance = 1.e-4; // Same allowance as the typed adapter.
  if (validRecoveryParams({prefixLength, recoverySpeed, 15.0}) &&
      std::isfinite(result.prefixLength) && result.prefixLength >= 0.0 &&
      result.prefixLength <= prefixLength + joinTolerance) {
    path = planning::assembleNativePath(result.samples, task);
    if (path.planOk) {
      if (std::isfinite(task.targetX) && std::isfinite(task.targetY) &&
          std::isfinite(task.targetYaw)) {
        path.hasTaskGoal = true;
        path.taskTargetX = task.targetX;
        path.taskTargetY = task.targetY;
        path.taskTargetYaw = task.targetYaw;
      }
      path.recoveryPrefixLength = result.prefixLength;
      Real traveled = 0.0;
      for (Integer i = 0; i + 1 < path.pointCount; ++i) {
        if (traveled < path.recoveryPrefixLength - 1.e-5) {
          path.targetSpeed[i] = recoverySpeed;
        }
        traveled += std::abs(path.signedIntervalDistance[i]);
      }
    }
  }
  return path;
}

Integer planRecovery(const RecoverySnapshot& input, const RecoveryParams& params, ParkingPathData& path) {
  NativeRecoveryTrajectory result;
  Integer status = planRecoverySamples(input, params, result);
  if (status == 0) {
    const auto candidate = assembleRecoveryPath(result, input.task, params.prefixLength, params.recoverySpeed);
    status = candidate.planOk ? 0 : rejected;
    if (candidate.planOk) {
      path = candidate;
    }
  }
  return status;
}

Boolean revalidateRecovery(const RecoverySnapshot& frozen,
    const VehicleFeedbackData& latestFeedback,
    const EnvironmentObstacleData& latestEnvironment,
    const RecoveryParams& params, const ParkingPathData& path) {
  Boolean valid = false;
#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
  auto latest = frozen;
  latest.feedback = latestFeedback;
  latest.environment = latestEnvironment;
  std::array<Apa1112RecoveryObstacle, kMaxRecoveryObstacles> frozenObstacles{}, latestObstacles{};
  if (path.planOk && !path.candidateRejected && path.errorType == 0 && path.pointCount >= 2 &&
      path.pointCount <= Apa1112RecoveryMaxSamples && eligible(frozen) && eligible(latest) &&
      obstacleViews(frozen.environment.liveScene, frozenObstacles) &&
      obstacleViews(latestEnvironment.liveScene, latestObstacles)) {
    const auto origin = makeRequest(frozen, frozenObstacles, params.prefixLength, params.maxRecoveryTimeout);
    const auto current = makeRequest(latest, latestObstacles, params.prefixLength, params.maxRecoveryTimeout);
    Apa1112RecoveryResult route{};
    route.Count = path.pointCount;
    route.PrefixLength = path.recoveryPrefixLength;
    std::copy_n(path.pointX.begin(), path.pointCount, route.X);
    std::copy_n(path.pointY.begin(), path.pointCount, route.Y);
    std::copy_n(path.pointYaw.begin(), path.pointCount, route.Yaw);
    std::copy_n(path.signedIntervalDistance.begin(), path.pointCount, route.SignedOdo);
    valid = apa1112_revalidate_typed_recovery(&origin, &current, &route) == 0;
  }
#else
  (void)frozen;
  (void)latestFeedback;
  (void)latestEnvironment;
  (void)params;
  (void)path;
#endif
  return valid;
}

} // namespace apa::recovery_support
