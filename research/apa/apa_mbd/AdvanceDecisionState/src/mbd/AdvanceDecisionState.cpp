#include "AdvanceDecisionState.hpp"
#include "ApaDecisionSupport.hpp"

namespace apa {

/**
 * @brief 维护决策状态机、同帧缓存、路径接纳和恢复握手
 * @cn_name 更新决策状态
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void AdvanceDecisionState::run(const Input& input, Output& output) {
  /** @brief 复位任务并判定缓存是否允许重放，急停优先于同帧重放 */
  if (input.resetTaskState) {
    state_ = State{};
  }
  const Boolean taskIdValid0 = input.task.taskId > 0;
  const Boolean taskValid0 = input.task.taskValid && taskIdValid0;
  const Boolean taskChanged0 = input.task.taskId != state_.activeTaskId;
  const Boolean newTask0 = taskValid0 && taskChanged0;
  const Boolean clockUninitialized0 = !state_.clockInitialized;
  const Boolean timeAdvanced0 = input.feedback.timestamp > state_.lastTimestamp;
  const Boolean tickCandidate0 = clockUninitialized0 || timeAdvanced0;
  const Boolean newTick0 = input.clockValid && tickCandidate0;
  const Boolean nativeModeMatches0 = input.feedback.native.present == state_.nativeMode;
  const Boolean currentModeAllowed0 = clockUninitialized0 || nativeModeMatches0;
  const Boolean modeMatches0 = newTask0 || currentModeAllowed0;
  const Boolean sameTimestamp0 = input.feedback.timestamp == state_.lastTimestamp;
  const Boolean sameFrame0 = state_.clockInitialized && sameTimestamp0;
  const Boolean tracking0 = state_.currentState == 2;
  const Boolean trackingEmergency0 = tracking0 && input.emergencyTriggered;
  const Boolean sameFrameStop0 = sameFrame0 && trackingEmergency0;
  const Boolean frameValid0 = input.clockValid && input.inputsValid;
  const Boolean processingAllowed0 = frameValid0 && modeMatches0;
  const Boolean oldTick0 = !newTick0;
  const Boolean oldTask0 = !newTask0;
  const Boolean replayTick0 = oldTick0 && oldTask0;
  const Boolean noNewStop0 = !sameFrameStop0;
  const Boolean replaySafe0 = replayTick0 && noNewStop0;
  const Boolean useCache0 = processingAllowed0 && replaySafe0;
  if (useCache0) {
    output.result = state_.cachedOutput;
    return;
  }

  /** @brief 更新时序基线并冻结本周期的迁移起点 */
  if (newTask0) {
    state_ = State{};
    state_.activeTaskId = input.task.taskId;
  }
  const Boolean accumulateTime0 = state_.clockInitialized && newTick0;
  Real dt0 = 0.0;
  if (accumulateTime0) {
    dt0 = input.feedback.timestamp - state_.lastTimestamp;
  }
  const Boolean initializeMode0 = !state_.clockInitialized;
  if (initializeMode0) {
    state_.nativeMode = input.feedback.native.present;
  }
  if (input.clockValid) {
    state_.clockInitialized = true;
    state_.lastTimestamp = input.feedback.timestamp;
  }
  Real standstillTime0 = 0.0;
  if (input.stopped) {
    standstillTime0 = input.feedback.standstillDuration;
  }
  state_.standstillTimer = standstillTime0;

  ApaDecisionOutputCache result;
  if (processingAllowed0) {
    const Integer enteringState0 = state_.currentState;
    const Boolean standby0 = enteringState0 == 0;
    const Boolean planning0 = enteringState0 == 1;
    const Boolean following0 = enteringState0 == 2;
    const Boolean recovering0 = enteringState0 == 3;
    /** @brief 空闲态进入常规规划或原生停稳握手 */
    if (standby0) {
      if (input.feedback.native.present) {
        decision_detail::beginNativeStop(input.feedback, state_.currentState, state_.latchedError,
            state_.recoveryId, state_.recoveryRequestFrame, state_.nextRecoveryAttempt,
            state_.failedRecoveryAttempts);
      } else {
        state_.currentState = 1;
        result.context.allowPlanning = input.stopped;
      }
    }

    /** @brief 规划态锁存路径错误，或在停稳且起点匹配时接纳路径 */
    if (planning0) {
      const Boolean noValidPlan0 = !input.planValid;
      const Boolean receivedBadPlan0 = input.pathReceived && noValidPlan0;
      if (receivedBadPlan0) {
        state_.currentState = 5;
        state_.latchedError = input.planErrorCode;
      } else {
        const Boolean arrivedStopped0 = input.pathReceived && input.stopped;
        const Boolean acceptPlan0 = arrivedStopped0 && input.pathStartMatches;
        if (acceptPlan0) {
          state_.storedPath = input.plannedPath;
          state_.pathAccepted = true;
          ++state_.pathVersion;
          state_.currentState = 2;
          result.context.allowTracking = true;
        } else {
          result.context.allowPlanning = input.stopped;
        }
      }
    }

    /** @brief 跟踪结束时以任务目标为准，未到位或急停则进入恢复 */
    if (following0) {
      const Boolean stopTracking0 = input.emergencyTriggered || input.trackingFinished;
      if (stopTracking0) {
        const Boolean enoughPoints0 = state_.storedPath.pointCount > 1;
        const Boolean acceptedPathUsable0 = state_.pathAccepted && enoughPoints0;
        const Boolean reachedWithPath0 = acceptedPathUsable0 && input.atGoal;
        const Boolean notEmergency0 = !input.emergencyTriggered;
        const Boolean completedPose0 = notEmergency0 && reachedWithPath0;
        const Boolean completed0 = completedPose0 && input.stopped;
        if (completed0) {
          state_.currentState = 4;
        } else {
          /** @brief 区分单次规划失败和反复接纳路径后仍不能完成的任务 */
          const Boolean progress0 = acceptedPathUsable0 &&
              decision_detail::madeRecoveryProgress(state_.storedPath, input.feedback);
          if (progress0) {
            state_.consecutiveStallRecoveries = 0;
          } else {
            ++state_.consecutiveStallRecoveries;
          }
          ++state_.totalRecoveryCycles;
          const Boolean exhausted0 = state_.consecutiveStallRecoveries >= 4 || state_.totalRecoveryCycles >= 12;
          if (exhausted0) {
            state_.currentState = 5;
            state_.latchedError = 201;
          } else {
            state_.currentState = 3;
          }
        }
        state_.recoveryTimer = 0.0;
        const Boolean needsRecovery0 = state_.currentState == 3;
        const Boolean nativeNeedsRecovery0 = needsRecovery0 && input.feedback.native.present;
        if (nativeNeedsRecovery0) {
          decision_detail::beginNativeStop(input.feedback, state_.currentState, state_.latchedError,
              state_.recoveryId, state_.recoveryRequestFrame, state_.nextRecoveryAttempt,
              state_.failedRecoveryAttempts);
        }
        state_.pathAccepted = false;
        state_.storedPath = ParkingPathData{};
      } else {
        result.context.allowTracking = state_.pathAccepted;
      }
    }

    /** @brief 恢复态只接受本事务的停稳确认，并按原重试节拍规划 */
    if (recovering0) {
      const Real recoveryTime0 = state_.recoveryTimer + dt0;
      state_.recoveryTimer = recoveryTime0;
      const Boolean timedOut0 = recoveryTime0 >= param_.maxRecoveryDuration;
      const Boolean retryLimit0 = state_.failedRecoveryAttempts >= 4;
      const Boolean stopRetrying0 = timedOut0 || retryLimit0;
      if (stopRetrying0) {
        state_.currentState = 5;
        state_.latchedError = 201;
      } else {
        const Boolean hasRecoveryId0 = state_.recoveryId != 0;
        const Boolean notEmergency0 = !input.emergencyTriggered;
        const Boolean canCheckStop0 = input.stopped && notEmergency0;
        if (hasRecoveryId0) {
          Boolean acknowledged0 = false;
          if (canCheckStop0) {
            acknowledged0 = decision_detail::confirmsRecoveryStop(input.feedback, state_.recoveryId,
                state_.recoveryRequestFrame, param_.standstillThreshold);
          }
          if (acknowledged0) {
            if (input.pathReceived) {
              if (input.pathStartMatches) {
                state_.storedPath = input.plannedPath;
                state_.pathAccepted = true;
                ++state_.pathVersion;
                state_.currentState = 2;
                result.context.allowTracking = true;
              } else {
                ++state_.failedRecoveryAttempts;
                const Real nextRetryTime0 = input.feedback.timestamp + 0.5;
                state_.nextRecoveryAttempt = nextRetryTime0;
              }
            } else {
              const Boolean canRetry0 = input.feedback.timestamp >= state_.nextRecoveryAttempt;
              if (canRetry0) {
                const Boolean hasPathHistory0 = state_.pathVersion != 0;
                const Boolean hasFailedAttempt0 = state_.failedRecoveryAttempts > 0;
                const Boolean needsPrefix0 = hasPathHistory0 || hasFailedAttempt0;
                result.context.requestRecovery = needsPrefix0;
                result.context.allowPlanning = true;
              }
            }
          }
        } else {
          const Boolean offline0 = !input.feedback.native.present;
          const Boolean resumeOffline0 = canCheckStop0 && offline0;
          if (resumeOffline0) {
            state_.currentState = 1;
            result.context.allowPlanning = true;
          }
        }
      }
    }
  } else {
    state_.currentState = 5;
    state_.latchedError = 101;
    state_.pathAccepted = false;
    state_.storedPath = ParkingPathData{};
  }

  /** @brief 提交同一份输出快照，保证重放与新处理使用相同字段 */
  Integer recoveryState0 = 0;
  const Boolean recoveryActive0 = state_.currentState == 3;
  if (recoveryActive0) {
    if (result.context.allowPlanning) {
      recoveryState0 = 4;
    } else {
      recoveryState0 = 1;
    }
  }
  result.context.apaState = state_.currentState;
  result.allowPlanning = result.context.allowPlanning;
  result.context.recoveryState = recoveryState0;
  result.context.recoveryElapsedTime = state_.recoveryTimer;
  result.context.recoveryId = state_.recoveryId;
  result.context.pathVersion = state_.pathVersion;
  result.acceptedPath = state_.storedPath;
  result.errorCode = state_.latchedError;
  state_.cachedOutput = result;
  output.result = result;
}

} // namespace apa
