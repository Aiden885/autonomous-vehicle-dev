#include "CheckRecoveryBudget.hpp"

namespace apa {

/**
 * @brief 累计恢复耗时并判定是否超限锁存 201
 * @cn_name 核验恢复预算
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void CheckRecoveryBudget::run(const Input& input, Output& output) {
  /** @brief 透传主状态迁移结果作为恢复握手起点 */
  DecisionRecoveryContextData recoveryContext{};
  recoveryContext.useCache = input.primaryContext.useCache;
  recoveryContext.processingAllowed = input.primaryContext.processingAllowed;
  recoveryContext.dt = input.primaryContext.dt;
  recoveryContext.enteringState = input.primaryContext.enteringState;
  recoveryContext.currentState = input.primaryContext.currentState;
  recoveryContext.activeTaskId = input.primaryContext.activeTaskId;
  recoveryContext.standstillTimer = input.primaryContext.standstillTimer;
  recoveryContext.recoveryTimer = input.primaryContext.recoveryTimer;
  recoveryContext.pathAccepted = input.primaryContext.pathAccepted;
  recoveryContext.storedPath = input.primaryContext.storedPath;
  recoveryContext.lastTimestamp = input.primaryContext.lastTimestamp;
  recoveryContext.clockInitialized = input.primaryContext.clockInitialized;
  recoveryContext.nativeMode = input.primaryContext.nativeMode;
  recoveryContext.latchedError = input.primaryContext.latchedError;
  recoveryContext.recoveryId = input.primaryContext.recoveryId;
  recoveryContext.pathVersion = input.primaryContext.pathVersion;
  recoveryContext.recoveryRequestFrame = input.primaryContext.recoveryRequestFrame;
  recoveryContext.nextRecoveryAttempt = input.primaryContext.nextRecoveryAttempt;
  recoveryContext.failedRecoveryAttempts = input.primaryContext.failedRecoveryAttempts;
  recoveryContext.consecutiveStallRecoveries = input.primaryContext.consecutiveStallRecoveries;
  recoveryContext.totalRecoveryCycles = input.primaryContext.totalRecoveryCycles;
  recoveryContext.allowPlanning = input.primaryContext.allowPlanning;
  recoveryContext.allowTracking = input.primaryContext.allowTracking;
  recoveryContext.requestRecovery = input.primaryContext.requestRecovery;

  Boolean recoveryAllowed0 = false;
  /** @brief 仅在非重放、允许处理且进入前为恢复态时执行预算与超时校验 */
  const Boolean notCached0 = !recoveryContext.useCache;
  const Boolean activeFrame0 = notCached0 && recoveryContext.processingAllowed;
  const Boolean recovering0 = recoveryContext.enteringState == 3;
  const Boolean runRecovery0 = activeFrame0 && recovering0;
  if (runRecovery0) {
    const Real recoveryTime0 = recoveryContext.recoveryTimer + recoveryContext.dt;
    recoveryContext.recoveryTimer = recoveryTime0;
    const Boolean timedOut0 = recoveryTime0 >= input.maxRecoveryDuration;
    const Boolean retryLimit0 = recoveryContext.failedRecoveryAttempts >= 4;
    const Boolean stopRetrying0 = timedOut0 || retryLimit0;
    if (stopRetrying0) {
      recoveryContext.currentState = 5;
      recoveryContext.latchedError = 201;
    } else {
      recoveryAllowed0 = true;
    }
  }

  output.recoveryContext = recoveryContext;
  output.recoveryAllowed = recoveryAllowed0;
}

} // namespace apa
