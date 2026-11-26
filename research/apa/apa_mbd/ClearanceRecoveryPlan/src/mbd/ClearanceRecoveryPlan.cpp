#include "ClearanceRecoveryPlan.hpp"
#include "ApaRecoverySupport.hpp"

namespace apa {

/**
 * @brief 根据原生停稳确认规划完整世界坐标轨迹
 * @cn_name 净距恢复前缀规划元件
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 恢复组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ClearanceRecoveryPlan::run(const Input& input, Output& output) {
  output = {};
  if (input.requestRecovery || input.decisionContext.requestRecovery ||
      input.decisionContext.recoveryState == 4) {
    const recovery_support::RecoverySnapshot snapshot{
        input.decisionContext, input.feedback, input.task, input.environment};
    const recovery_support::RecoveryParams params{
        param_.prefixLength, param_.recoverySpeed, param_.maxRecoveryTimeout};
    output.errorCode = recovery_support::planRecovery(snapshot, params, output.recoveryPrefix);
    output.recoveryReady = output.errorCode == 0;
    if (!output.recoveryReady) {
      output.recoveryPrefix.errorType = output.errorCode;
      output.recoveryPrefix.candidateRejected = true;
    }
  }
}

} // namespace apa
