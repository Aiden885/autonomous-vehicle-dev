#include "ValidateInput.hpp"
#include "ApaInputValidation.hpp"
#include "ApaStaticSweep.hpp"
#include <cmath>

namespace apa {

/**
 * @brief 执行高频底盘时钟、低频任务几何及动态障碍物边界契约校验
 * @cn_name 输入数据契约校验元件
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 接口包
 * @tag_level2 校验组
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
      {input.task.targetX, input.task.targetY, input.task.targetYaw}) && input_detail::validSlotGeometry(input.task);
  const Boolean isTaskGeometryValid0 = isActionValid0 && isSlotKindValid0 && isSlotSizeValid0 && isTargetValid0;

  // 5. 环境障碍物数量校验
  const Boolean isEnvBounded0 = staticSweep::validScene(input.environment) &&
      input_detail::validLiveScene(input.environment.liveScene) && input_detail::validVirtualLines(input.environment);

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
             !input_detail::validNativeFrame(input.feedback, input.environment.liveScene)) {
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
