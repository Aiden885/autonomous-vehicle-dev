#include "ValidateInput.hpp"
#include "ApaStaticSweep.hpp"
#include <algorithm>
#include <cmath>

namespace apa {
namespace {

/** @brief Checks the slot fields shared with 1112 ValidateApaRequest. */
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

/** @brief Checks the footprint and velocity subset of 1112 ValidateApaFeedback. */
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

/** @brief Checks a declared live snapshot without inventing a feedback frame ID. */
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

/** @brief Reject a malformed or mixed-frame 1112 sample before dispatch. */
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

} // namespace

/**
 * @brief 执行高频底盘时钟、低频任务几何及动态障碍物边界契约校验
 * @cn_name 输入数据契约校验元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 接口包
 * @tag_level2 校验组
 * @tag_level3 输入契约
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ValidateInput::run(const Input& input, Output& output) {
  // 1. 上游数据有效性标志预检
  const Boolean isFeedbackValid0 = input.feedback.valid;
  const Boolean isTaskValid0 = input.task.taskValid && (input.task.taskId > 0);
  const Boolean isEnvValid0 = input.environment.environmentValid;

  // 2. 底盘反馈物理范围校验
  const Real speed0 = input.feedback.speed;
  const Real yawRate0 = input.feedback.yawRate;
  const Real timestamp0 = input.feedback.timestamp;
  const Real maxSpeed0 = param_.maxAllowedSpeed;
  const Real maxYawRate0 = param_.maxAllowedYawRate;
  const Real maxDt0 = param_.maxClockJump;

  const Boolean isSpeedValid0 = (std::abs(speed0) <= maxSpeed0);
  const Boolean isYawRateValid0 = (std::abs(yawRate0) <= maxYawRate0);
  const Boolean isPoseValid0 = staticSweep::validPose(
      {input.feedback.vehicleX, input.feedback.vehicleY, input.feedback.vehicleYaw});
  const Boolean isTimingValid0 = std::isfinite(timestamp0) && timestamp0 >= 0.0 &&
      std::isfinite(input.feedback.standstillDuration) && input.feedback.standstillDuration >= 0.0;
  const Boolean isGearValid0 = input.feedback.gear >= 0 && input.feedback.gear <= 3 &&
      std::isfinite(input.feedback.steerAngle);

  // 3. 时钟单调性校验
  Boolean isClockValid0 = true;
  if (state_.isInitialized) {
    const Real dt0 = timestamp0 - state_.lastTimestamp;
    const Boolean isDtPositive0 = (dt0 >= 0.0);
    const Boolean isDtBounded0 = (dt0 <= maxDt0);
    isClockValid0 = isDtPositive0 && isDtBounded0;
  }

  // 4. 任务与车位几何校验
  const Integer action0 = input.task.parkingAction;
  const Integer slotKind0 = input.task.targetSlotKind;
  const Real slotLen0 = input.task.slotLength;
  const Real slotWid0 = input.task.slotWidth;
  const Real minLen0 = param_.minSlotLength;
  const Real minWid0 = param_.minSlotWidth;

  const Boolean isActionValid0 = (action0 == 1 || action0 == 2);
  const Boolean isSlotKindValid0 = (slotKind0 >= 1 && slotKind0 <= 4);
  const Boolean isSlotSizeValid0 = std::isfinite(slotLen0) && std::isfinite(slotWid0) &&
      slotLen0 >= minLen0 && slotWid0 >= minWid0;
  const Boolean isTargetValid0 = staticSweep::validPose(
      {input.task.targetX, input.task.targetY, input.task.targetYaw}) && validSlotGeometry(input.task);
  const Boolean isTaskGeometryValid0 = isActionValid0 && isSlotKindValid0 && isSlotSizeValid0 && isTargetValid0;

  // 5. 环境障碍物数量校验
  const Boolean isEnvBounded0 = staticSweep::validScene(input.environment) &&
      validLiveScene(input.environment.liveScene) && validVirtualLines(input.environment);

  // 6. 综合错误裁决与输出填充
  Integer errCode0 = 0;
  Boolean overallValid0 = false;

  if (!isFeedbackValid0) {
    errCode0 = 1; // 上游底盘反馈无效
  } else if (!isTaskValid0) {
    errCode0 = 2; // 上游任务定义无效或 taskId<=0
  } else if (!isEnvValid0) {
    errCode0 = 4; // 上游环境数据无效
  } else if (!isSpeedValid0 || !isYawRateValid0 || !isPoseValid0 || !isTimingValid0 || !isGearValid0 ||
             !validNativeFrame(input.feedback, input.environment.liveScene)) {
    errCode0 = 1; // 底盘动态超限
  } else if (!isClockValid0) {
    errCode0 = 5; // 时钟跳跃异常
  } else if (!isTaskGeometryValid0) {
    errCode0 = 3; // 车位几何尺寸或动作非法
  } else if (!isEnvBounded0) {
    errCode0 = 4; // 环境容量或几何非法
  } else {
    errCode0 = 0;
    overallValid0 = true;
  }

  // 更新跨周期状态
  if (!overallValid0) {
    if (state_.errorLatchCount < 1000) state_.errorLatchCount = state_.errorLatchCount + 1;
  } else {
    state_.lastTimestamp = timestamp0;
    state_.isInitialized = true;
    state_.errorLatchCount = 0;
  }

  // 端口赋值：若未通过校验，输出的有效性标志必须明确置 false，防止未校验数据穿透
  output.valid = overallValid0;
  output.errorCode = errCode0;
  output.validatedFeedback = input.feedback;
  output.validatedFeedback.valid = overallValid0;
  output.validatedTask = input.task;
  output.validatedTask.taskValid = overallValid0;
  output.validatedEnvironment = input.environment;
  output.validatedEnvironment.environmentValid = overallValid0;
}

} // namespace apa
