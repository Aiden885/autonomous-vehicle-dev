#include "ClearanceRecoveryPlan.hpp"

#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
#include "ApaNativePathAssembly.hpp"
#include "typedRecovery.h"
#include <algorithm>
#include <cmath>
#endif

namespace apa {
namespace {

constexpr Integer rejected = 65;

#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
static_assert(rejected == Apa1112RecoveryRejected);

/** @brief Copy live obstacle views without rescanning or changing their source identities. */
Boolean obstacleViews(const EnvironmentObstacleData::LiveScene& scene,
    std::array<Apa1112RecoveryObstacle, 64>& obstacles) {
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
Apa1112RecoveryRequest makeRequest(const ClearanceRecoveryPlan::Input& input,
    const std::array<Apa1112RecoveryObstacle, 64>& obstacles, Real maxPrefix, Real timeout) {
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

/** @brief Preserve signed native distances and cap only the recovery portion. */
ParkingPathData assembleWorldPath(const Apa1112RecoveryResult& result,
    const ParkingTaskData& task, Real recoverySpeed) {
  NativeParkingSamples samples{};
  if (result.Count >= 2 && result.Count <= Apa1112RecoveryMaxSamples) {
    samples.count = result.Count;
    std::copy_n(result.X, samples.count, samples.x.begin());
    std::copy_n(result.Y, samples.count, samples.y.begin());
    std::copy_n(result.Yaw, samples.count, samples.yaw.begin());
    std::copy_n(result.SignedOdo, samples.count, samples.odo.begin());
  }
  auto path = planning::assembleNativePath(samples, task);
  if (path.planOk) {
    path.recoveryPrefixLength = result.PrefixLength;
    Real traveled = 0.0;
    for (Integer i = 0; i + 1 < path.pointCount; ++i) {
      if (traveled < path.recoveryPrefixLength - 1.e-5) {
        path.targetSpeed[i] = recoverySpeed;
      }
      traveled += std::abs(path.signedIntervalDistance[i]);
    }
  }
  return path;
}

/** @brief Check that the typed inputs carry an acknowledged recovery transaction. */
Boolean eligible(const ClearanceRecoveryPlan::Input& input) {
  const auto& native = input.feedback.native;
  const auto terminator = std::find(native.vehicleProfileId.begin(), native.vehicleProfileId.end(), '\0');
  const Boolean valid = input.feedback.valid && native.present && native.stopConfirmed &&
      input.task.taskValid && input.task.taskId > 0 && input.environment.environmentValid &&
      input.environment.liveScene.present && input.decisionContext.recoveryId != 0 &&
      native.recoveryId == input.decisionContext.recoveryId && native.stopEventId != 0 &&
      terminator != native.vehicleProfileId.end();
  return valid;
}

/** @brief Fail closed unless the typed recovery attempt returns a complete route. */
Integer planRecovery(const ClearanceRecoveryPlan::Input& input,
    const ClearanceRecoveryPlan::Param& params, ParkingPathData& path) {
  Integer status = rejected;
  const Real elapsed = input.decisionContext.recoveryElapsedTime;
  std::array<Apa1112RecoveryObstacle, 64> obstacles{};
  const Boolean valid = eligible(input) && std::isfinite(elapsed) && elapsed >= 0.0 &&
      std::isfinite(params.maxRecoveryTimeout) &&
      params.maxRecoveryTimeout > 0.0 && params.maxRecoveryTimeout <= 15.0 &&
      std::isfinite(params.prefixLength) && params.prefixLength > 0.0 && params.prefixLength <= 0.8 &&
      std::isfinite(params.recoverySpeed) && params.recoverySpeed > 0.0 && params.recoverySpeed <= 0.15 &&
      obstacleViews(input.environment.liveScene, obstacles);
  if (valid && elapsed < params.maxRecoveryTimeout) {
    const auto request = makeRequest(input, obstacles, params.prefixLength, params.maxRecoveryTimeout - elapsed);
    Apa1112RecoveryResult result{};
    status = apa1112_plan_typed_recovery(&request, &result);
    if (status == 0) {
      auto candidate = assembleWorldPath(result, input.task, params.recoverySpeed);
      status = candidate.planOk ? 0 : rejected;
      if (candidate.planOk) {
        path = candidate;
      }
    }
  } else if (valid) {
    status = Apa1112RecoveryTimeout;
  }
  return status;
}
#endif

} // namespace

/**
 * @brief 根据原生停稳确认规划完整世界坐标轨迹
 * @cn_name 净距恢复前缀规划元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 恢复组
 * @tag_level3 净距前缀
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ClearanceRecoveryPlan::run(const Input& input, Output& output) {
  output = {};
  if (input.requestRecovery || input.decisionContext.requestRecovery ||
      input.decisionContext.recoveryState == 4) {
#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
    output.errorCode = planRecovery(input, param_, output.recoveryPrefix);
#else
    output.errorCode = rejected;
#endif
    output.recoveryReady = output.errorCode == 0;
    if (!output.recoveryReady) {
      output.recoveryPrefix.errorType = output.errorCode;
      output.recoveryPrefix.candidateRejected = true;
    }
  }
}

Boolean ClearanceRecoveryPlan::revalidate(const Input& frozen, const VehicleFeedbackData& latestFeedback,
    const EnvironmentObstacleData& latestEnvironment, const ParkingPathData& path) const {
  Boolean valid = false;
#ifdef APA_HAS_NATIVE_CLEARANCE_RECOVERY
  auto latest = frozen;
  latest.feedback = latestFeedback;
  latest.environment = latestEnvironment;
  std::array<Apa1112RecoveryObstacle, 64> frozenObstacles{}, latestObstacles{};
  if (path.planOk && !path.candidateRejected && path.errorType == 0 && path.pointCount >= 2 &&
      path.pointCount <= Apa1112RecoveryMaxSamples && eligible(frozen) && eligible(latest) &&
      obstacleViews(frozen.environment.liveScene, frozenObstacles) &&
      obstacleViews(latestEnvironment.liveScene, latestObstacles)) {
    const auto origin = makeRequest(frozen, frozenObstacles, param_.prefixLength, param_.maxRecoveryTimeout);
    const auto current = makeRequest(latest, latestObstacles, param_.prefixLength, param_.maxRecoveryTimeout);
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
  (void)path;
#endif
  return valid;
}

} // namespace apa
