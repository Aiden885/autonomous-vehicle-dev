#include "CommitDecisionSnapshot.hpp"

namespace apa {

/**
 * @brief 提交决策输出快照并生成下一周期状态
 * @cn_name 提交决策快照
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void CommitDecisionSnapshot::run(const Input& input, Output& output) {
  /** @brief 输出全部 17 项标量与路径状态写回值 */
  output.nextCurrentState = input.recoveryContext.currentState;
  output.nextActiveTaskId = input.recoveryContext.activeTaskId;
  output.nextStandstillTimer = input.recoveryContext.standstillTimer;
  output.nextRecoveryTimer = input.recoveryContext.recoveryTimer;
  output.nextPathAccepted = input.recoveryContext.pathAccepted;
  output.nextStoredPath = input.recoveryContext.storedPath;
  output.nextLastTimestamp = input.recoveryContext.lastTimestamp;
  output.nextClockInitialized = input.recoveryContext.clockInitialized;
  output.nextNativeMode = input.recoveryContext.nativeMode;
  output.nextLatchedError = input.recoveryContext.latchedError;
  output.nextRecoveryId = input.recoveryContext.recoveryId;
  output.nextPathVersion = input.recoveryContext.pathVersion;
  output.nextRecoveryRequestFrame = input.recoveryContext.recoveryRequestFrame;
  output.nextNextRecoveryAttempt = input.recoveryContext.nextRecoveryAttempt;
  output.nextFailedRecoveryAttempts = input.recoveryContext.failedRecoveryAttempts;
  output.nextConsecutiveStallRecoveries = input.recoveryContext.consecutiveStallRecoveries;
  output.nextTotalRecoveryCycles = input.recoveryContext.totalRecoveryCycles;

  /** @brief 命中同帧重放时原样保留上次输出快照，否则按新状态组装输出快照 */
  if (input.recoveryContext.useCache) {
    output.result = input.prevCachedOutput;
    output.nextCachedOutput = input.prevCachedOutput;
    return;
  }

  Integer recoveryState0 = 0;
  const Boolean recoveryActive0 = input.recoveryContext.currentState == 3;
  if (recoveryActive0) {
    if (input.recoveryContext.allowPlanning) {
      recoveryState0 = 4;
    } else {
      recoveryState0 = 1;
    }
  }
  ApaDecisionOutputCache result{};
  result.context.apaState = input.recoveryContext.currentState;
  result.context.allowPlanning = input.recoveryContext.allowPlanning;
  result.context.allowTracking = input.recoveryContext.allowTracking;
  result.context.requestRecovery = input.recoveryContext.requestRecovery;
  result.allowPlanning = input.recoveryContext.allowPlanning;
  result.context.recoveryState = recoveryState0;
  result.context.recoveryElapsedTime = input.recoveryContext.recoveryTimer;
  result.context.recoveryId = input.recoveryContext.recoveryId;
  result.context.pathVersion = input.recoveryContext.pathVersion;
  result.acceptedPath = input.recoveryContext.storedPath;
  result.errorCode = input.recoveryContext.latchedError;
  output.result = result;
  output.nextCachedOutput = result;
}

} // namespace apa
