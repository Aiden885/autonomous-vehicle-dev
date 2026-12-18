#include "ApaSystemSupport.hpp"
#include <cmath>

namespace apa::system_detail {

Boolean sameTask(const ParkingTaskData& a, const ParkingTaskData& b) {
  return a.parkingAction == b.parkingAction && a.targetSlotKind == b.targetSlotKind &&
      a.targetX == b.targetX && a.targetY == b.targetY && a.targetYaw == b.targetYaw &&
      a.slotLength == b.slotLength && a.slotWidth == b.slotWidth &&
      a.slotPoint1X == b.slotPoint1X && a.slotPoint1Y == b.slotPoint1Y &&
      a.slotPoint2X == b.slotPoint2X && a.slotPoint2Y == b.slotPoint2Y &&
      a.slotPoint3X == b.slotPoint3X && a.slotPoint3Y == b.slotPoint3Y &&
      a.slotPoint4X == b.slotPoint4X && a.slotPoint4Y == b.slotPoint4Y &&
      a.slotEntranceEdge == b.slotEntranceEdge &&
      a.minTurningRadius == b.minTurningRadius && a.needHybridFusion == b.needHybridFusion;
}

Boolean sameFeedback(const VehicleFeedbackData& a, const VehicleFeedbackData& b) {
  return a.vehicleX == b.vehicleX && a.vehicleY == b.vehicleY && a.vehicleYaw == b.vehicleYaw &&
      a.speed == b.speed && a.yawRate == b.yawRate && a.steerAngle == b.steerAngle &&
      a.gear == b.gear && a.standstill == b.standstill && a.standstillDuration == b.standstillDuration &&
      sameNativeExecutionFeedback(a.native, b.native);
}

Boolean sameScene(const EnvironmentObstacleData& a, const EnvironmentObstacleData& b) {
  Boolean same = a.obstaclePointCount == b.obstaclePointCount &&
      a.boundaryLineCount == b.boundaryLineCount && a.virtualLineCount == b.virtualLineCount &&
      sameLiveScene(a.liveScene, b.liveScene);
  for (Integer i = 0; same && i < a.obstaclePointCount; ++i) {
    same = a.pointX[i] == b.pointX[i] && a.pointY[i] == b.pointY[i];
  }
  for (Integer i = 0; same && i < a.boundaryLineCount; ++i) {
    same = a.lineStartX[i] == b.lineStartX[i] && a.lineStartY[i] == b.lineStartY[i] &&
        a.lineEndX[i] == b.lineEndX[i] && a.lineEndY[i] == b.lineEndY[i];
  }
  for (Integer i = 0; same && i < a.virtualLineCount; ++i) {
    same = a.virtualLineStartX[i] == b.virtualLineStartX[i] && a.virtualLineStartY[i] == b.virtualLineStartY[i] &&
        a.virtualLineEndX[i] == b.virtualLineEndX[i] && a.virtualLineEndY[i] == b.virtualLineEndY[i];
  }
  return same;
}

Boolean atPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback) {
  constexpr Real tau = 6.283185307179586;
  return feedback.standstill && std::abs(feedback.speed) <= 0.02 &&
      std::hypot(feedback.vehicleX - path.pointX[0], feedback.vehicleY - path.pointY[0]) <= 0.1 &&
      std::abs(std::remainder(feedback.vehicleYaw - path.pointYaw[0], tau)) <= 0.05;
}

Integer checkInputFrameConsistency(Boolean valValid, Integer valErrorCode,
    const ParkingTaskData& inputTask, const ParkingTaskData& activeTask,
    const VehicleFeedbackData& inputFeedback, const VehicleFeedbackData& lastFeedback,
    const EnvironmentObstacleData& inputScene, const EnvironmentObstacleData& lastScene,
    Boolean hasFrame, Boolean repeated, Boolean nativeStreamContinues) {
  const auto& live = inputScene.liveScene;
  const Boolean liveMetadataValid = !live.present ||
      (live.version > 0 && live.obstacleCount >= 0 &&
       live.obstacleCount <= static_cast<Integer>(live.obstacles.size()));
  const Boolean liveStreamContinues = !hasFrame || !lastScene.liveScene.present ||
      repeated || (live.present && live.version > lastScene.liveScene.version);
  Integer errorCode = 0;
  if (!valValid) {
    errorCode = valErrorCode;
  } else if (!liveMetadataValid || !liveStreamContinues || !nativeStreamContinues) {
    errorCode = 4;
  } else if (inputTask.taskId != activeTask.taskId || !sameTask(inputTask, activeTask)) {
    errorCode = 3;
  } else if (repeated && (!sameFeedback(inputFeedback, lastFeedback) ||
                          !sameScene(inputScene, lastScene))) {
    errorCode = 5;
  }
  return errorCode;
}

void buildLatchedFaultOutput(const VehicleFeedbackData& rawFeedback,
    const VehicleFeedbackData& validatedFeedback, Boolean valValid, Boolean repeated,
    Boolean hasFrame, Integer lastGear, Integer latchedError,
    PublishReportData& report, ActuatorCommand& actuatorCmd) {
  report = PublishReportData{};
  actuatorCmd = ActuatorCommand{};
  report.systemState = 6;
  report.errorCode = latchedError;
  actuatorCmd.brakePedal = 1.0;
  const Boolean trustFeedback = valValid && !repeated;
  const Boolean verifiedStop = trustFeedback && rawFeedback.standstill &&
      std::abs(rawFeedback.speed) <= 0.02 &&
      (!rawFeedback.native.present || rawFeedback.native.motionSpeed <= 0.02);
  Integer holdGear = hasFrame ? lastGear : 0;
  if (trustFeedback) holdGear = validatedFeedback.gear;
  if (holdGear == 3 && !verifiedStop) holdGear = 0;
  actuatorCmd.gearCommand = holdGear;
  actuatorCmd.handbrake = verifiedStop && holdGear == 3;
  actuatorCmd.actuatorValid = true;
  report.actuator = actuatorCmd;
}

} // namespace apa::system_detail
