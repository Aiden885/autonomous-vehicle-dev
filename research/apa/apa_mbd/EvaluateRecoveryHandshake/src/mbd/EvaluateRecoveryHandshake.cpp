#include "EvaluateRecoveryHandshake.hpp"

namespace apa {

/**
 * @brief 判定恢复超时与原生停稳事务握手
 * @cn_name 判定恢复握手
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluateRecoveryHandshake::run(const Input& input, Output& output) {
  /** @brief 核验恢复累计耗时与失败规划重试上限 */
  CheckRecoveryBudgetTraits::Input checkBudget_in;
  checkBudget_in.primaryContext = input.primaryContext;
  checkBudget_in.maxRecoveryDuration = input.maxRecoveryDuration;
  CheckRecoveryBudgetTraits::Output checkBudget_out;
  sub_.checkBudget.run(checkBudget_in, checkBudget_out);

  /** @brief 在预算许可内执行原生停稳事务握手或离线重规划 */
  ExecuteRecoveryHandshakeTraits::Input executeHandshake_in;
  executeHandshake_in.feedback = input.feedback;
  executeHandshake_in.plannedPath = input.plannedPath;
  executeHandshake_in.pathReceived = input.pathReceived;
  executeHandshake_in.emergencyTriggered = input.emergencyTriggered;
  executeHandshake_in.stopped = input.stopped;
  executeHandshake_in.pathStartMatches = input.pathStartMatches;
  executeHandshake_in.recoveryContext = checkBudget_out.recoveryContext;
  executeHandshake_in.recoveryAllowed = checkBudget_out.recoveryAllowed;
  executeHandshake_in.standstillThreshold = input.standstillThreshold;
  ExecuteRecoveryHandshakeTraits::Output executeHandshake_out;
  sub_.executeHandshake.run(executeHandshake_in, executeHandshake_out);

  output.recoveryContext = executeHandshake_out.recoveryContext;
}

} // namespace apa
