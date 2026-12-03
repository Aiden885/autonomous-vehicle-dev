#include "ApaInputValidator.hpp"
#include "ApaInputValidation.hpp"
#include "ApaStaticSweep.hpp"
#include "ApaSystemSupport.hpp"
#include <cmath>

namespace apa::runtime {

void InputValidator::reset() noexcept {
  lastTimestamp_ = 0.0;
  errorLatchCount_ = 0;
  isInitialized_ = false;
  hasFrame_ = false;
  committedTimestamp_ = 0.0;
  latchedInputError_ = 0;
  activeTask_ = ParkingTaskData{};
  lastFeedback_ = VehicleFeedbackData{};
  lastScene_ = EnvironmentObstacleData{};
}

InputValidator::Output InputValidator::validate(const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    Boolean enforceFrameConsistency) {
  Output output{};

  const Boolean isFeedbackValid = feedback.valid;
  const Boolean isTaskValid = task.taskValid && (task.taskId > 0);
  const Boolean isEnvValid = environment.environmentValid;

  const Real speed = feedback.speed;
  const Real yawRate = feedback.yawRate;
  const Real timestamp = feedback.timestamp;

  const Boolean isSpeedValid = (std::abs(speed) <= param_.maxAllowedSpeed);
  const Boolean isYawRateValid = (std::abs(yawRate) <= param_.maxAllowedYawRate);
  const Boolean isPoseValid = staticSweep::validPose(
      {feedback.vehicleX, feedback.vehicleY, feedback.vehicleYaw});
  const Boolean isTimingValid = std::isfinite(timestamp) && timestamp >= 0.0 &&
      std::isfinite(feedback.standstillDuration) && feedback.standstillDuration >= 0.0;
  const Boolean isGearValid = feedback.gear >= 0 && feedback.gear <= 3 &&
      std::isfinite(feedback.steerAngle);

  Boolean isClockValid = true;
  if (isInitialized_) {
    const Real dt = timestamp - lastTimestamp_;
    isClockValid = (dt >= 0.0) && (dt <= param_.maxClockJump);
  }

  const Integer action = task.parkingAction;
  const Integer slotKind = task.targetSlotKind;
  const Real slotLen = task.slotLength;
  const Real slotWid = task.slotWidth;
  const Boolean isActionValid = (action == 1 || action == 2);
  const Boolean isSlotKindValid = (slotKind >= 1 && slotKind <= 4);
  const Boolean isSlotSizeValid = std::isfinite(slotLen) && std::isfinite(slotWid) &&
      slotLen >= param_.minSlotLength && slotWid >= param_.minSlotWidth;
  const Boolean isRadiusValid = std::isfinite(task.minTurningRadius) &&
      task.minTurningRadius >= 0.0 && task.minTurningRadius <= 1000.0;
  const Boolean isTargetValid = staticSweep::validPose(
      {task.targetX, task.targetY, task.targetYaw}) && input_detail::validSlotGeometry(task);
  const Boolean isTaskGeometryValid = isActionValid && isSlotKindValid && isSlotSizeValid &&
      isRadiusValid && isTargetValid;

  const Boolean isEnvBounded = staticSweep::validScene(environment) &&
      input_detail::validLiveScene(environment.liveScene) && input_detail::validVirtualLines(environment);

  Integer errCode = 0;
  Boolean overallValid = false;
  if (!isFeedbackValid) {
    errCode = 1;
  } else if (!isTaskValid) {
    errCode = 2;
  } else if (!isEnvValid) {
    errCode = 4;
  } else if (!isSpeedValid || !isYawRateValid || !isPoseValid || !isTimingValid || !isGearValid ||
             !input_detail::validNativeFrame(feedback, environment.liveScene)) {
    errCode = 1;
  } else if (!isClockValid) {
    errCode = 5;
  } else if (!isTaskGeometryValid) {
    errCode = 3;
  } else if (!isEnvBounded) {
    errCode = 4;
  } else {
    errCode = 0;
    overallValid = true;
  }

  if (!overallValid) {
    if (errorLatchCount_ < 1000) ++errorLatchCount_;
  } else {
    lastTimestamp_ = timestamp;
    isInitialized_ = true;
    errorLatchCount_ = 0;
  }

  output.valid = overallValid;
  output.errorCode = errCode;
  output.validatedFeedback = feedback;
  output.validatedFeedback.valid = overallValid;
  output.validatedTask = task;
  output.validatedTask.taskValid = overallValid;
  output.validatedEnvironment = environment;
  output.validatedEnvironment.environmentValid = overallValid;
  output.latchedInputError = errCode;
  output.activeTaskId = task.taskId;

  if (enforceFrameConsistency) {
    const Boolean repeated = hasFrame_ && feedback.timestamp == committedTimestamp_;
    const Boolean newTaskId = !repeated && task.taskId > activeTask_.taskId;
    const Boolean nativeStreamContinues = !hasFrame_ ||
        feedback.native.present == lastFeedback_.native.present ||
        (newTaskId && feedback.native.present);
    const Boolean newTask = overallValid && newTaskId && nativeStreamContinues;
    if (newTask) {
      hasFrame_ = false;
      committedTimestamp_ = 0.0;
      latchedInputError_ = 0;
      activeTask_ = task;
    }
    if (latchedInputError_ == 0) {
      latchedInputError_ = system_detail::checkInputFrameConsistency(
          overallValid, errCode, task, activeTask_, feedback, lastFeedback_,
          environment, lastScene_, hasFrame_, repeated, nativeStreamContinues);
    }
    if (latchedInputError_ != 0) {
      system_detail::buildLatchedFaultOutput(feedback, output.validatedFeedback,
          overallValid, repeated, hasFrame_, lastFeedback_.gear,
          latchedInputError_, output.faultReport, output.faultActuatorCmd);
    }

    output.isRepeatedFrame = repeated;
    output.isNewTask = newTask;
    output.latchedInputError = latchedInputError_;
    output.activeTaskId = activeTask_.taskId;

    if (latchedInputError_ == 0 && !repeated) {
      hasFrame_ = true;
      committedTimestamp_ = feedback.timestamp;
      lastFeedback_ = feedback;
      lastScene_ = environment;
    }
  }
  return output;
}

} // namespace apa::runtime
