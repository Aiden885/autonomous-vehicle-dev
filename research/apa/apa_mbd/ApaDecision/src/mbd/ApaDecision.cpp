#include "ApaDecision.hpp"

namespace apa {

/**
 * @brief 执行泊车生命周期状态迁移、停稳核验、路径接纳与停稳重规划
 * @cn_name 任务与恢复决策元件
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 决策包
 * @tag_level2 状态机组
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
  // 1112 先处理变化后的安全/急停状态，再考虑同帧重放缓存。
  const Boolean sameFrameStop = state_.clockInitialized &&
      input.feedback.timestamp == state_.lastTimestamp && state_.currentState == 2 &&
      input.emergencyTriggered;
  if (clockValid && !newTick && !newTask && !sameFrameStop &&
      modeMatches && input.feedback.valid && input.task.taskValid && input.task.taskId > 0) {
    output.allowPlanning = state_.cachedOutput.allowPlanning;
    output.context = state_.cachedOutput.context;
    output.acceptedPath = state_.cachedOutput.acceptedPath;
    output.errorCode = state_.cachedOutput.errorCode;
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
        decision_detail::beginNativeStop(input.feedback, state_.currentState, state_.latchedError,
            state_.recoveryId, state_.recoveryRequestFrame, state_.nextRecoveryAttempt,
            state_.failedRecoveryAttempts);
      } else {
        state_.currentState = 1;
        output.context.allowPlanning = stopped;
      }
    } else if (state_.currentState == 1) {
      if (input.pathReceived && !decision_detail::validPlan(input.plannedPath)) {
        state_.currentState = 5;
        state_.latchedError = input.plannedPath.errorType == 0 ? 101 : input.plannedPath.errorType;
      } else {
        if (input.pathReceived && stopped && decision_detail::matchesPathStart(input.plannedPath, input.feedback)) {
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
        // 1112 原生状态机校验任务目标点位姿，而非离散路径末点。
        const Boolean atGoal = state_.pathAccepted && state_.storedPath.pointCount > 1 &&
            decision_detail::closeTo(input.task.targetX, input.task.targetY, input.task.targetYaw, input.feedback,
            param_.goalDistTolerance, param_.goalYawTolerance);
        state_.currentState = !input.emergencyTriggered && atGoal && stopped ? 4 : 3;
        state_.recoveryTimer = 0.0;
        if (state_.currentState == 3 && input.feedback.native.present) {
          decision_detail::beginNativeStop(input.feedback, state_.currentState, state_.latchedError,
              state_.recoveryId, state_.recoveryRequestFrame, state_.nextRecoveryAttempt,
              state_.failedRecoveryAttempts);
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
            decision_detail::confirmsRecoveryStop(input.feedback, state_.recoveryId,
                state_.recoveryRequestFrame, param_.standstillThreshold);
        if (acknowledged && input.pathReceived && decision_detail::matchesPathStart(input.plannedPath, input.feedback)) {
          state_.storedPath = input.plannedPath;
          state_.pathAccepted = true;
          ++state_.pathVersion;
          state_.currentState = 2;
          output.context.allowTracking = true;
        } else if (acknowledged && input.pathReceived) {
          ++state_.failedRecoveryAttempts;
          state_.nextRecoveryAttempt = input.feedback.timestamp + 0.5;
        } else if (acknowledged && input.feedback.timestamp >= state_.nextRecoveryAttempt) {
          // 首次恢复尝试保留可见的常规规划子树。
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
    state_.cachedOutput.allowPlanning = output.allowPlanning;
    state_.cachedOutput.context = output.context;
    state_.cachedOutput.acceptedPath = output.acceptedPath;
    state_.cachedOutput.errorCode = output.errorCode;
  }
}

} // namespace apa
