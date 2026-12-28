#include "EvaluateFollowingAndStall.hpp"

namespace apa {

/**
 * @brief 判定跟踪结束、泊车完成及停滞恢复计数上限
 * @cn_name 跟踪与停滞迁移
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateFollowingAndStall::run(const Input& input, Output& output) {
  /** @brief 透传空闲与规划阶段上下文，仅在有效跟踪帧执行完成或恢复迁移 */
  DecisionPrimaryContextData primaryContext = input.primaryContext;
  const Boolean notCached0 = !primaryContext.useCache;
  const Boolean activeFrame0 = notCached0 && primaryContext.processingAllowed;
  const Boolean following0 = primaryContext.enteringState == 2;
  const Boolean runFollowing0 = activeFrame0 && following0;
  if (runFollowing0) {
    /** @brief 跟踪结束时以任务目标为准，未到位或急停则进入恢复或锁存 201 */
    const Boolean stopTracking0 = input.emergencyTriggered || input.trackingFinished;
    if (stopTracking0) {
      const Boolean enoughPoints0 = primaryContext.storedPath.pointCount > 1;
      const Boolean acceptedPathUsable0 = primaryContext.pathAccepted && enoughPoints0;
      const Boolean reachedWithPath0 = acceptedPathUsable0 && input.atGoal;
      const Boolean notEmergency0 = !input.emergencyTriggered;
      const Boolean completedPose0 = notEmergency0 && reachedWithPath0;
      const Boolean completed0 = completedPose0 && input.stopped;
      if (completed0) {
        primaryContext.currentState = 4;
      } else {
        const Boolean progress0 = acceptedPathUsable0 &&
            decision_detail::madeRecoveryProgress(primaryContext.storedPath, input.feedback);
        if (progress0) {
          primaryContext.consecutiveStallRecoveries = 0;
        } else {
          ++primaryContext.consecutiveStallRecoveries;
        }
        ++primaryContext.totalRecoveryCycles;
        const Boolean stallLimit0 = primaryContext.consecutiveStallRecoveries >= 4;
        const Boolean totalLimit0 = primaryContext.totalRecoveryCycles >= 12;
        const Boolean exhausted0 = stallLimit0 || totalLimit0;
        if (exhausted0) {
          primaryContext.currentState = 5;
          primaryContext.latchedError = 201;
        } else {
          primaryContext.currentState = 3;
        }
      }
      primaryContext.recoveryTimer = 0.0;
      const Boolean needsRecovery0 = primaryContext.currentState == 3;
      const Boolean nativeNeedsRecovery0 = needsRecovery0 && input.feedback.native.present;
      if (nativeNeedsRecovery0) {
        decision_detail::beginNativeStop(input.feedback, primaryContext.currentState,
            primaryContext.latchedError, primaryContext.recoveryId,
            primaryContext.recoveryRequestFrame, primaryContext.nextRecoveryAttempt,
            primaryContext.failedRecoveryAttempts);
      }
      primaryContext.pathAccepted = false;
      primaryContext.storedPath = ParkingPathData{};
    } else {
      primaryContext.allowTracking = primaryContext.pathAccepted;
    }
  }

  output.primaryContext = primaryContext;
}

} // namespace apa
