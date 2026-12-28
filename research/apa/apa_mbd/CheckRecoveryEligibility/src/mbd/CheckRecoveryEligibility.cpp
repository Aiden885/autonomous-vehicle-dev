#include "CheckRecoveryEligibility.hpp"


namespace apa {

/**
 * @brief 核验恢复使能、停稳事务、场景视图与超时预算
 * @cn_name 判定恢复条件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 恢复组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void CheckRecoveryEligibility::run(const Input& input, Output& output) {
  /** @brief 兼容显式请求、决策请求及旧恢复观察状态。 */
  const Boolean legacyRecovery0 = input.decisionContext.recoveryState == 4;
  const Boolean decisionRequest0 = input.requestRecovery || input.decisionContext.requestRecovery;
  const Boolean recoveryRequested0 = decisionRequest0 || legacyRecovery0;
  const Boolean requested0 = input.enabled && recoveryRequested0;
  output = Output{};
  output.requested = requested0;
  if (requested0) {
    const RecoveryPlanningSnapshot snapshot0{
        input.decisionContext, input.feedback, input.task, input.environment};
    const Integer errorCode0 = recovery_support::checkRecoveryEligibility(snapshot0, param_.maxRecoveryTimeout);
    const Boolean eligible0 = errorCode0 == 0;
    output.snapshot = snapshot0;
    output.errorCode = errorCode0;
    output.eligible = eligible0;
  }
}

} // namespace apa
