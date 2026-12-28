#include "DetectDecisionReplay.hpp"

namespace apa {

/**
 * @brief 判定决策帧新任务、时钟推进与同帧重放命中
 * @cn_name 判定时钟与重放
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void DetectDecisionReplay::run(const Input& input, Output& output) {
  /** @brief 装载上周期决策状态并在复位请求时清零 */
  DecisionReplayContextData replayContext{};
  replayContext.currentState = input.currentState;
  replayContext.activeTaskId = input.activeTaskId;
  replayContext.standstillTimer = input.standstillTimer;
  replayContext.recoveryTimer = input.recoveryTimer;
  replayContext.pathAccepted = input.pathAccepted;
  replayContext.storedPath = input.storedPath;
  replayContext.lastTimestamp = input.lastTimestamp;
  replayContext.clockInitialized = input.clockInitialized;
  replayContext.nativeMode = input.nativeMode;
  replayContext.latchedError = input.latchedError;
  replayContext.recoveryId = input.recoveryId;
  replayContext.pathVersion = input.pathVersion;
  replayContext.recoveryRequestFrame = input.recoveryRequestFrame;
  replayContext.nextRecoveryAttempt = input.nextRecoveryAttempt;
  replayContext.failedRecoveryAttempts = input.failedRecoveryAttempts;
  replayContext.consecutiveStallRecoveries = input.consecutiveStallRecoveries;
  replayContext.totalRecoveryCycles = input.totalRecoveryCycles;

  if (input.resetTaskState) {
    replayContext = DecisionReplayContextData{};
  }

  /** @brief 判定新任务、时钟推进、契约模式与同帧重放许可，急停优先于重放 */
  const Boolean taskIdValid0 = input.task.taskId > 0;
  const Boolean taskValid0 = input.task.taskValid && taskIdValid0;
  const Boolean taskChanged0 = input.task.taskId != replayContext.activeTaskId;
  const Boolean newTask0 = taskValid0 && taskChanged0;
  const Boolean clockUninitialized0 = !replayContext.clockInitialized;
  const Boolean timeAdvanced0 = input.feedback.timestamp > replayContext.lastTimestamp;
  const Boolean tickCandidate0 = clockUninitialized0 || timeAdvanced0;
  const Boolean newTick0 = input.clockValid && tickCandidate0;
  const Boolean nativeModeMatches0 = input.feedback.native.present == replayContext.nativeMode;
  const Boolean currentModeAllowed0 = clockUninitialized0 || nativeModeMatches0;
  const Boolean modeMatches0 = newTask0 || currentModeAllowed0;
  const Boolean sameTimestamp0 = input.feedback.timestamp == replayContext.lastTimestamp;
  const Boolean sameFrame0 = replayContext.clockInitialized && sameTimestamp0;
  const Boolean tracking0 = replayContext.currentState == 2;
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

  output.newTask = newTask0;
  output.newTick = newTick0;
  if (useCache0) {
    replayContext.useCache = true;
    output.replayContext = replayContext;
    return;
  }

  replayContext.useCache = false;
  replayContext.processingAllowed = processingAllowed0;
  output.replayContext = replayContext;
}

} // namespace apa
