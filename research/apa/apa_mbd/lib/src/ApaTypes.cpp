#include "ApaTypes.hpp"

namespace apa {

Boolean operator==(const NativeExecutionFeedbackData& a, const NativeExecutionFeedbackData& b) {
  return a.present == b.present && (!a.present ||
      (a.vehicleProfileId == b.vehicleProfileId && a.frameId == b.frameId &&
       a.motionSpeed == b.motionSpeed &&
       a.longitudinalAcceleration == b.longitudinalAcceleration &&
       a.roadGravityX == b.roadGravityX && a.roadGravityY == b.roadGravityY &&
       a.cycleTime == b.cycleTime && a.steeringCommand == b.steeringCommand &&
       a.maxAbsAcceleration == b.maxAbsAcceleration && a.recoveryId == b.recoveryId &&
       a.stopEventId == b.stopEventId && a.stopConfirmed == b.stopConfirmed &&
       a.stopStandstillDuration == b.stopStandstillDuration));
}

Boolean operator==(const EnvironmentObstacleData::LiveObstacle& a,
    const EnvironmentObstacleData::LiveObstacle& b) {
  Boolean same = a.vertexCount == b.vertexCount && a.vertexCount >= 0 &&
      a.vertexCount <= static_cast<Integer>(a.vertexX.size()) &&
      a.velocityX == b.velocityX && a.velocityY == b.velocityY && a.sourceId == b.sourceId;
  for (Integer i = 0; same && i < a.vertexCount; ++i) {
    same = a.vertexX[i] == b.vertexX[i] && a.vertexY[i] == b.vertexY[i];
  }
  return same;
}

Boolean operator==(const EnvironmentObstacleData::LiveScene& a,
    const EnvironmentObstacleData::LiveScene& b) {
  Boolean same = a.present == b.present;
  if (same && a.present) {
    same = a.version == b.version && a.obstacleCount == b.obstacleCount &&
        a.obstacleCount >= 0 && a.obstacleCount <= static_cast<Integer>(a.obstacles.size());
    for (Integer i = 0; same && i < a.obstacleCount; ++i) {
      same = a.obstacles[i] == b.obstacles[i];
    }
  }
  return same;
}

} // namespace apa
