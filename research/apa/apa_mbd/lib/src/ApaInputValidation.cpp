#include "ApaInputValidation.hpp"
#include "ApaStaticSweep.hpp"
#include <algorithm>
#include <cmath>

namespace apa::input_detail {

Boolean validSlotGeometry(const ParkingTaskData& task) {
  const Real x[] = {task.slotPoint1X, task.slotPoint2X, task.slotPoint3X, task.slotPoint4X};
  const Real y[] = {task.slotPoint1Y, task.slotPoint2Y, task.slotPoint3Y, task.slotPoint4Y};
  Boolean valid = task.slotEntranceEdge >= 1 && task.slotEntranceEdge <= 4;
  for (Integer i = 0; valid && i < 4; ++i) {
    valid = staticSweep::validCoordinate(x[i]) && staticSweep::validCoordinate(y[i]);
  }
  Real orientation = 0.0;
  for (Integer i = 0; valid && i < 4; ++i) {
    const Integer j = (i + 1) % 4;
    const Integer k = (i + 2) % 4;
    const Real cross = (x[j] - x[i]) * (y[k] - y[j]) -
                       (y[j] - y[i]) * (x[k] - x[j]);
    valid = std::abs(cross) >= 1.0e-6 && (i == 0 || cross * orientation > 0.0);
    orientation = cross;
  }
  return valid;
}

Boolean validLiveObstacle(const EnvironmentObstacleData::LiveObstacle& obstacle) {
  const Integer count = obstacle.vertexCount;
  Boolean valid = count >= 3 && count <= static_cast<Integer>(obstacle.vertexX.size()) &&
      std::abs(obstacle.velocityX) <= 100.0 && std::abs(obstacle.velocityY) <= 100.0;
  Real orientation = 0.0;
  for (Integer i = 0; valid && i < count; ++i) {
    const Integer next = (i + 1) % count;
    const Real ax = obstacle.vertexX[i], ay = obstacle.vertexY[i];
    valid = staticSweep::validCoordinate(ax) && staticSweep::validCoordinate(ay);
    for (Integer j = 0; valid && j < count; ++j) {
      if (j != i && j != next) {
        const Real cross = (obstacle.vertexX[next] - ax) * (obstacle.vertexY[j] - ay) -
                           (obstacle.vertexY[next] - ay) * (obstacle.vertexX[j] - ax);
        valid = std::isfinite(cross) && std::abs(cross) >= 1.0e-8 &&
            (orientation == 0.0 || cross * orientation > 0.0);
        orientation = cross;
      }
    }
  }
  return valid;
}

Boolean validLiveScene(const EnvironmentObstacleData::LiveScene& scene) {
  Boolean valid = true;
  if (scene.present) {
    valid = scene.version > 0 && scene.obstacleCount >= 0 &&
        scene.obstacleCount <= static_cast<Integer>(scene.obstacles.size());
    for (Integer i = 0; valid && i < scene.obstacleCount; ++i) {
      valid = validLiveObstacle(scene.obstacles[i]);
    }
  }
  return valid;
}

Boolean validNativeFrame(const VehicleFeedbackData& feedback,
    const EnvironmentObstacleData::LiveScene& scene) {
  const auto& native = feedback.native;
  const Real cycles = native.cycleTime >= 1.e-6 ? 0.02 / native.cycleTime : 0.0;
  const auto terminator = std::find(native.vehicleProfileId.begin(), native.vehicleProfileId.end(), '\0');
  return !native.present || (scene.present && native.frameId != 0 && native.frameId == scene.version &&
      terminator != native.vehicleProfileId.begin() && terminator != native.vehicleProfileId.end() &&
      native.motionSpeed >= 0.0 && native.motionSpeed <= 100.0 &&
      native.motionSpeed + 1.e-4 >= std::abs(feedback.speed) &&
      std::abs(native.longitudinalAcceleration) <= 100.0 &&
      std::hypot(native.roadGravityX, native.roadGravityY) <= 9.80665 + 1.e-6 &&
      std::abs(native.steeringCommand) <= 1.5 && cycles >= 1.0 - 1.e-4 &&
      std::abs(cycles - std::round(cycles)) <= 1.e-4 &&
      std::isfinite(native.maxAbsAcceleration) && native.maxAbsAcceleration > 0.0 &&
      std::isfinite(native.stopStandstillDuration) && native.stopStandstillDuration >= 0.0 &&
      (!native.stopConfirmed || (native.stopEventId != 0 && native.recoveryId != 0)));
}

Boolean validVirtualLines(const EnvironmentObstacleData& scene) {
  Boolean valid = scene.virtualLineCount >= 0 &&
      scene.virtualLineCount <= static_cast<Integer>(scene.virtualLineStartX.size());
  for (Integer i = 0; valid && i < scene.virtualLineCount; ++i) {
    valid = staticSweep::validCoordinate(scene.virtualLineStartX[i]) &&
        staticSweep::validCoordinate(scene.virtualLineStartY[i]) &&
        staticSweep::validCoordinate(scene.virtualLineEndX[i]) &&
        staticSweep::validCoordinate(scene.virtualLineEndY[i]);
  }
  return valid;
}

} // namespace apa::input_detail
