#include "EvaluateStandbyAndPlan.hpp"

namespace apa {

/**
 * @brief 判定空闲态、规划态及无效帧故障迁移
 * @cn_name 空闲与规划迁移
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateStandbyAndPlan::run(const Input& input, Output& output) {
  /** @brief 透传重放核验阶段的状态基线并清零本周期许可标志 */
  DecisionPrimaryContextData primaryContext{};
  primaryContext.useCache = input.replayContext.useCache;
  primaryContext.processingAllowed = input.replayContext.processingAllowed;
  primaryContext.dt = input.replayContext.dt;
  primaryContext.enteringState = input.replayContext.enteringState;
  primaryContext.currentState = input.replayContext.currentState;
  primaryContext.activeTaskId = input.replayContext.activeTaskId;
  primaryContext.standstillTimer = input.replayContext.standstillTimer;
  primaryContext.recoveryTimer = input.replayContext.recoveryTimer;
  primaryContext.pathAccepted = input.replayContext.pathAccepted;
  primaryContext.storedPath = input.replayContext.storedPath;
  primaryContext.lastTimestamp = input.replayContext.lastTimestamp;
  primaryContext.clockInitialized = input.replayContext.clockInitialized;
  primaryContext.nativeMode = input.replayContext.nativeMode;
  primaryContext.latchedError = input.replayContext.latchedError;
  primaryContext.recoveryId = input.replayContext.recoveryId;
  primaryContext.pathVersion = input.replayContext.pathVersion;
  primaryContext.recoveryRequestFrame = input.replayContext.recoveryRequestFrame;
  primaryContext.nextRecoveryAttempt = input.replayContext.nextRecoveryAttempt;
  primaryContext.failedRecoveryAttempts = input.replayContext.failedRecoveryAttempts;
  primaryContext.consecutiveStallRecoveries = input.replayContext.consecutiveStallRecoveries;
  primaryContext.totalRecoveryCycles = input.replayContext.totalRecoveryCycles;

  const Boolean runTransition0 = !primaryContext.useCache;
  if (runTransition0) {
    if (primaryContext.processingAllowed) {
      const Integer enteringState0 = primaryContext.enteringState;
      const Boolean standby0 = enteringState0 == 0;
      const Boolean planning0 = enteringState0 == 1;

      /** @brief 空闲态进入常规规划或原生停稳握手 */
      if (standby0) {
        if (input.feedback.native.present) {
          decision_detail::beginNativeStop(input.feedback, primaryContext.currentState,
              primaryContext.latchedError, primaryContext.recoveryId,
              primaryContext.recoveryRequestFrame, primaryContext.nextRecoveryAttempt,
              primaryContext.failedRecoveryAttempts);
        } else {
          primaryContext.currentState = 1;
          primaryContext.allowPlanning = input.stopped;
        }
      }

      /** @brief 规划态锁存路径错误，或在停稳且起点匹配时接纳路径 */
      if (planning0) {
        const Boolean noValidPlan0 = !input.planValid;
        const Boolean receivedBadPlan0 = input.pathReceived && noValidPlan0;
        if (receivedBadPlan0) {
          primaryContext.currentState = 5;
          primaryContext.latchedError = input.planErrorCode;
        } else {
          const Boolean arrivedStopped0 = input.pathReceived && input.stopped;
          const Boolean acceptPlan0 = arrivedStopped0 && input.pathStartMatches;
          if (acceptPlan0) {
            primaryContext.storedPath = input.plannedPath;
            primaryContext.pathAccepted = true;
            ++primaryContext.pathVersion;
            primaryContext.currentState = 2;
            primaryContext.allowTracking = true;
          } else {
            primaryContext.allowPlanning = input.stopped;
          }
        }
      }
    } else {
      /** @brief 无效时钟、输入或契约模式时锁存 101 故障并清空执行路径 */
      primaryContext.currentState = 5;
      primaryContext.latchedError = 101;
      primaryContext.pathAccepted = false;
      primaryContext.storedPath = ParkingPathData{};
    }
  }

  output.primaryContext = primaryContext;
}

} // namespace apa
