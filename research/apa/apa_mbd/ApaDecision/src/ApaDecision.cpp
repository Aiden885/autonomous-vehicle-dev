#include "ApaDecision.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace apa {
namespace {
Boolean closeTo(Real x, Real y, Real yaw, const VehicleFeedbackData& feedback,
                Real positionTolerance, Real yawTolerance) {
  const Real angle = std::remainder(yaw - feedback.vehicleYaw, 2.0 * 3.141592653589793);
  return std::hypot(x - feedback.vehicleX, y - feedback.vehicleY) <= positionTolerance &&
      std::abs(angle) <= yawTolerance;
}

Boolean validPlan(const ParkingPathData& path) {
  return path.planOk && !path.candidateRejected && path.pointCount > 1 &&
      path.pointCount <= static_cast<Integer>(path.pointX.size());
}

Boolean matchesPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback) {
  return validPlan(path) && closeTo(path.pointX[0], path.pointY[0], path.pointYaw[0],
      feedback, 0.1, 0.05);
}

Boolean confirmsRecoveryStop(const VehicleFeedbackData& feedback,
    const ApaDecision::State& state, Real dwell) {
  const auto& native = feedback.native;
  return native.present && state.recoveryId != 0 && native.recoveryId == state.recoveryId &&
      native.frameId > state.recoveryRequestFrame && native.stopConfirmed &&
      native.stopEventId != 0 &&
      std::isfinite(native.stopStandstillDuration) && native.stopStandstillDuration >= dwell &&
      std::isfinite(native.motionSpeed) && native.motionSpeed >= 0.0 && native.motionSpeed <= 0.02;
}

void beginNativeStop(const VehicleFeedbackData& feedback, ApaDecision::State& state) {
  const auto lastId = std::max(state.recoveryId, feedback.native.recoveryId);
  if (lastId == std::numeric_limits<std::uint64_t>::max()) {
    state.currentState = 5;
    state.latchedError = 201;
  } else {
    state.currentState = 3;
    state.recoveryId = lastId + 1;
    state.recoveryRequestFrame = feedback.native.frameId;
    state.nextRecoveryAttempt = feedback.timestamp;
    state.failedRecoveryAttempts = 0;
  }
}
}

/**
 * @brief 执行泊车生命周期状态迁移、停稳核验、路径接纳与停稳重规划
 * @cn_name 任务与恢复决策元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 决策包
 * @tag_level2 状态机组
 * @tag_level3 任务与恢复
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaDecision::run(const Input& input, Output& output) {
  if (input.resetTaskState) state_ = State{};
  const Boolean newTask = input.task.taskValid && input.task.taskId > 0 &&
      input.task.taskId != state_.activeTaskId;
  const Boolean clockValid = std::isfinite(input.feedback.timestamp) && input.feedback.timestamp >= 0.0;
  const Boolean newTick = clockValid &&
      (!state_.clockInitialized || input.feedback.timestamp > state_.lastTimestamp);
  const Boolean modeMatches = newTask || !state_.clockInitialized ||
      input.feedback.native.present == state_.nativeMode;
  // 1112 applies a changed safety state before considering same-frame replay.
  const Boolean sameFrameStop = state_.clockInitialized &&
      input.feedback.timestamp == state_.lastTimestamp && state_.currentState == 2 &&
      input.emergencyTriggered;
  if (clockValid && !newTick && !newTask && !sameFrameStop &&
      modeMatches && input.feedback.valid && input.task.taskValid && input.task.taskId > 0) {
    output = state_.cachedOutput;
  } else {
    if (newTask) {
      state_ = State{};
      state_.activeTaskId = input.task.taskId;
    }
    const Real dt = state_.clockInitialized && newTick ? input.feedback.timestamp - state_.lastTimestamp : 0.0;
    if (!state_.clockInitialized) state_.nativeMode = input.feedback.native.present;
    if (clockValid) {
      state_.clockInitialized = true;
      state_.lastTimestamp = input.feedback.timestamp;
    }
    const Boolean stopped = input.feedback.standstill && std::abs(input.feedback.speed) <= 0.02 &&
        input.feedback.standstillDuration >= param_.standstillThreshold;
    state_.standstillTimer = stopped ? input.feedback.standstillDuration : 0.0;
    output = Output{};

    if (!clockValid || !modeMatches || !input.feedback.valid || !input.task.taskValid ||
        input.task.taskId <= 0) {
      state_.currentState = 5;
      state_.latchedError = 101;
      state_.pathAccepted = false;
      state_.storedPath = {};
    } else if (state_.currentState == 0) {
      if (input.feedback.native.present) {
        beginNativeStop(input.feedback, state_);
      } else {
        state_.currentState = 1;
        output.context.allowPlanning = stopped;
      }
    } else if (state_.currentState == 1) {
      if (input.pathReceived && !validPlan(input.plannedPath)) {
        state_.currentState = 5;
        state_.latchedError = input.plannedPath.errorType == 0 ? 101 : input.plannedPath.errorType;
      } else {
        if (input.pathReceived && stopped && matchesPathStart(input.plannedPath, input.feedback)) {
          state_.storedPath = input.plannedPath;
          state_.pathAccepted = true;
          ++state_.pathVersion;
          state_.currentState = 2;
          output.context.allowTracking = true;
        } else {
          output.context.allowPlanning = stopped;
        }
      }
    } else if (state_.currentState == 2) {
      if (input.emergencyTriggered || input.trackingFinished) {
        // The native chart checks the request pose, not the last discretized sample.
        const Boolean atGoal = state_.pathAccepted && state_.storedPath.pointCount > 1 &&
            closeTo(input.task.targetX, input.task.targetY, input.task.targetYaw, input.feedback,
            param_.goalDistTolerance, param_.goalYawTolerance);
        state_.currentState = !input.emergencyTriggered && atGoal && stopped ? 4 : 3;
        state_.recoveryTimer = 0.0;
        if (state_.currentState == 3 && input.feedback.native.present) {
          beginNativeStop(input.feedback, state_);
        }
        state_.pathAccepted = false;
        state_.storedPath = {};
      } else {
        output.context.allowTracking = state_.pathAccepted;
      }
    } else if (state_.currentState == 3) {
      state_.recoveryTimer += dt;
      if (state_.recoveryTimer >= param_.maxRecoveryDuration || state_.failedRecoveryAttempts >= 4) {
        state_.currentState = 5;
        state_.latchedError = 201;
      } else if (state_.recoveryId != 0) {
        const Boolean acknowledged = stopped && !input.emergencyTriggered &&
            confirmsRecoveryStop(input.feedback, state_, param_.standstillThreshold);
        if (acknowledged && input.pathReceived && matchesPathStart(input.plannedPath, input.feedback)) {
          state_.storedPath = input.plannedPath;
          state_.pathAccepted = true;
          ++state_.pathVersion;
          state_.currentState = 2;
          output.context.allowTracking = true;
        } else if (acknowledged && input.pathReceived) {
          ++state_.failedRecoveryAttempts;
          state_.nextRecoveryAttempt = input.feedback.timestamp + 0.5;
        } else if (acknowledged && input.feedback.timestamp >= state_.nextRecoveryAttempt) {
          // The initial attempt retains the visible regular planning tree.
          output.context.requestRecovery = state_.pathVersion != 0 || state_.failedRecoveryAttempts > 0;
          output.context.allowPlanning = true;
        }
      } else if (stopped && !input.emergencyTriggered && !input.feedback.native.present) {
        state_.currentState = 1;
        output.context.allowPlanning = true;
      }
    }
    output.context.apaState = state_.currentState;
    output.allowPlanning = output.context.allowPlanning;
    output.context.recoveryState = state_.currentState == 3 ? (output.context.allowPlanning ? 4 : 1) : 0;
    output.context.recoveryElapsedTime = state_.recoveryTimer;
    output.context.recoveryId = state_.recoveryId;
    output.context.pathVersion = state_.pathVersion;
    output.acceptedPath = state_.storedPath;
    output.errorCode = state_.latchedError;
    state_.cachedOutput = output;
  }
}

} // namespace apa
