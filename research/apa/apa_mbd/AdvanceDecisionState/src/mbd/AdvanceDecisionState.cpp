#include "AdvanceDecisionState.hpp"

namespace apa {

/**
 * @brief 独占决策状态，编排重放核验、主迁移、恢复握手与快照提交
 * @cn_name 更新决策状态
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void AdvanceDecisionState::run(const Input& input, Output& output) {
  /** @brief 核验时钟顺序、同帧重放、任务复位与契约模式 */
  CheckDecisionReplayAndClockTraits::Input checkReplay_in;
  checkReplay_in.feedback = input.feedback;
  checkReplay_in.task = input.task;
  checkReplay_in.emergencyTriggered = input.emergencyTriggered;
  checkReplay_in.resetTaskState = input.resetTaskState;
  checkReplay_in.clockValid = input.clockValid;
  checkReplay_in.inputsValid = input.inputsValid;
  checkReplay_in.stopped = input.stopped;
  checkReplay_in.currentState = state_.currentState;
  checkReplay_in.activeTaskId = state_.activeTaskId;
  checkReplay_in.standstillTimer = state_.standstillTimer;
  checkReplay_in.recoveryTimer = state_.recoveryTimer;
  checkReplay_in.pathAccepted = state_.pathAccepted;
  checkReplay_in.storedPath = state_.storedPath;
  checkReplay_in.lastTimestamp = state_.lastTimestamp;
  checkReplay_in.clockInitialized = state_.clockInitialized;
  checkReplay_in.nativeMode = state_.nativeMode;
  checkReplay_in.latchedError = state_.latchedError;
  checkReplay_in.recoveryId = state_.recoveryId;
  checkReplay_in.pathVersion = state_.pathVersion;
  checkReplay_in.recoveryRequestFrame = state_.recoveryRequestFrame;
  checkReplay_in.nextRecoveryAttempt = state_.nextRecoveryAttempt;
  checkReplay_in.failedRecoveryAttempts = state_.failedRecoveryAttempts;
  checkReplay_in.consecutiveStallRecoveries = state_.consecutiveStallRecoveries;
  checkReplay_in.totalRecoveryCycles = state_.totalRecoveryCycles;
  CheckDecisionReplayAndClockTraits::Output checkReplay_out;
  sub_.checkReplay.run(checkReplay_in, checkReplay_out);

  /** @brief 判定空闲、规划、跟踪以及无效输入故障迁移 */
  EvaluatePrimaryTransitionTraits::Input evalPrimary_in;
  evalPrimary_in.feedback = input.feedback;
  evalPrimary_in.plannedPath = input.plannedPath;
  evalPrimary_in.pathReceived = input.pathReceived;
  evalPrimary_in.trackingFinished = input.trackingFinished;
  evalPrimary_in.emergencyTriggered = input.emergencyTriggered;
  evalPrimary_in.stopped = input.stopped;
  evalPrimary_in.planValid = input.planValid;
  evalPrimary_in.pathStartMatches = input.pathStartMatches;
  evalPrimary_in.atGoal = input.atGoal;
  evalPrimary_in.planErrorCode = input.planErrorCode;
  evalPrimary_in.replayContext = checkReplay_out.replayContext;
  EvaluatePrimaryTransitionTraits::Output evalPrimary_out;
  sub_.evalPrimary.run(evalPrimary_in, evalPrimary_out);

  /** @brief 判定恢复超时与原生停稳事务握手 */
  EvaluateRecoveryHandshakeTraits::Input evalRecovery_in;
  evalRecovery_in.feedback = input.feedback;
  evalRecovery_in.plannedPath = input.plannedPath;
  evalRecovery_in.pathReceived = input.pathReceived;
  evalRecovery_in.emergencyTriggered = input.emergencyTriggered;
  evalRecovery_in.stopped = input.stopped;
  evalRecovery_in.pathStartMatches = input.pathStartMatches;
  evalRecovery_in.primaryContext = evalPrimary_out.primaryContext;
  evalRecovery_in.standstillThreshold = param_.standstillThreshold;
  evalRecovery_in.maxRecoveryDuration = param_.maxRecoveryDuration;
  EvaluateRecoveryHandshakeTraits::Output evalRecovery_out;
  sub_.evalRecovery.run(evalRecovery_in, evalRecovery_out);

  /** @brief 组装决策输出快照并统一写回父组件全部 18 项局部状态 */
  CommitDecisionSnapshotTraits::Input commitSnapshot_in;
  commitSnapshot_in.recoveryContext = evalRecovery_out.recoveryContext;
  commitSnapshot_in.prevCachedOutput = state_.cachedOutput;
  CommitDecisionSnapshotTraits::Output commitSnapshot_out;
  sub_.commitSnapshot.run(commitSnapshot_in, commitSnapshot_out);

  output.result = commitSnapshot_out.result;
  state_.currentState = commitSnapshot_out.nextCurrentState;
  state_.activeTaskId = commitSnapshot_out.nextActiveTaskId;
  state_.standstillTimer = commitSnapshot_out.nextStandstillTimer;
  state_.recoveryTimer = commitSnapshot_out.nextRecoveryTimer;
  state_.pathAccepted = commitSnapshot_out.nextPathAccepted;
  state_.storedPath = commitSnapshot_out.nextStoredPath;
  state_.lastTimestamp = commitSnapshot_out.nextLastTimestamp;
  state_.clockInitialized = commitSnapshot_out.nextClockInitialized;
  state_.nativeMode = commitSnapshot_out.nextNativeMode;
  state_.latchedError = commitSnapshot_out.nextLatchedError;
  state_.recoveryId = commitSnapshot_out.nextRecoveryId;
  state_.pathVersion = commitSnapshot_out.nextPathVersion;
  state_.recoveryRequestFrame = commitSnapshot_out.nextRecoveryRequestFrame;
  state_.nextRecoveryAttempt = commitSnapshot_out.nextNextRecoveryAttempt;
  state_.failedRecoveryAttempts = commitSnapshot_out.nextFailedRecoveryAttempts;
  state_.consecutiveStallRecoveries = commitSnapshot_out.nextConsecutiveStallRecoveries;
  state_.totalRecoveryCycles = commitSnapshot_out.nextTotalRecoveryCycles;
  state_.cachedOutput = commitSnapshot_out.nextCachedOutput;
}

} // namespace apa
