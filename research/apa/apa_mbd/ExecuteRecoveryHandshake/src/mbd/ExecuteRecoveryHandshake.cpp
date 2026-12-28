#include "ExecuteRecoveryHandshake.hpp"

namespace apa {

/**
 * @brief 在恢复预算许可内执行停稳握手与路径接纳
 * @cn_name 执行停稳握手
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void ExecuteRecoveryHandshake::run(const Input& input, Output& output) {
  /** @brief 仅在预算核验放行时执行原生停稳事务握手或离线重规划 */
  DecisionRecoveryContextData recoveryContext = input.recoveryContext;
  if (input.recoveryAllowed) {
    const Boolean hasRecoveryId0 = recoveryContext.recoveryId != 0;
    const Boolean notEmergency0 = !input.emergencyTriggered;
    const Boolean canCheckStop0 = input.stopped && notEmergency0;
    if (hasRecoveryId0) {
      Boolean acknowledged0 = false;
      if (canCheckStop0) {
        acknowledged0 = decision_detail::confirmsRecoveryStop(input.feedback,
            recoveryContext.recoveryId, recoveryContext.recoveryRequestFrame,
            input.standstillThreshold);
      }
      if (acknowledged0) {
        if (input.pathReceived) {
          if (input.pathStartMatches) {
            recoveryContext.storedPath = input.plannedPath;
            recoveryContext.pathAccepted = true;
            ++recoveryContext.pathVersion;
            recoveryContext.currentState = 2;
            recoveryContext.allowTracking = true;
          } else {
            ++recoveryContext.failedRecoveryAttempts;
            const Real nextRetryTime0 = input.feedback.timestamp + 0.5;
            recoveryContext.nextRecoveryAttempt = nextRetryTime0;
          }
        } else {
          const Boolean canRetry0 = input.feedback.timestamp >= recoveryContext.nextRecoveryAttempt;
          if (canRetry0) {
            const Boolean hasPathHistory0 = recoveryContext.pathVersion != 0;
            const Boolean hasFailedAttempt0 = recoveryContext.failedRecoveryAttempts > 0;
            const Boolean needsPrefix0 = hasPathHistory0 || hasFailedAttempt0;
            recoveryContext.requestRecovery = needsPrefix0;
            recoveryContext.allowPlanning = true;
          }
        }
      }
    } else {
      const Boolean offline0 = !input.feedback.native.present;
      const Boolean resumeOffline0 = canCheckStop0 && offline0;
      if (resumeOffline0) {
        recoveryContext.currentState = 1;
        recoveryContext.allowPlanning = true;
      }
    }
  }

  output.recoveryContext = recoveryContext;
}

} // namespace apa
