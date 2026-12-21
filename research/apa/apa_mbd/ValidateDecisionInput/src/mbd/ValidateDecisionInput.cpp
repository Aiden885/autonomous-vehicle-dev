#include "ValidateDecisionInput.hpp"

namespace apa {

/**
 * @brief 校验任务、时钟、车辆停稳、候选路径及目标位姿
 * @cn_name 校验决策输入
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-10
 * @author 赵煜坤
 */
void ValidateDecisionInput::run(const Input& input, Output& output) {
  /** @brief 校验时间戳有限非负、输入有效性与本车航向有限性 */
  CheckDecisionTimestampAndInputTraits::Input checkTimestampAndInput_in;
  checkTimestampAndInput_in.feedback = input.feedback;
  checkTimestampAndInput_in.task = input.task;
  CheckDecisionTimestampAndInputTraits::Output checkTimestampAndInput_out;
  sub_.checkTimestampAndInput.run(checkTimestampAndInput_in, checkTimestampAndInput_out);

  /** @brief 核对底盘停稳标志、车速与持续时长门限 */
  ConfirmStandstillTraits::Input confirmStandstill_in;
  confirmStandstill_in.feedback = input.feedback;
  ConfirmStandstillTraits::Output confirmStandstill_out;
  sub_.confirmStandstill.run(confirmStandstill_in, confirmStandstill_out);

  /** @brief 在 pathReceived 门控下校验已到达的候选路径与起点匹配 */
  ValidateCandidatePlanTraits::Input validateCandidatePlan_in;
  validateCandidatePlan_in.feedback = input.feedback;
  validateCandidatePlan_in.plannedPath = input.plannedPath;
  validateCandidatePlan_in.pathReceived = input.pathReceived;
  validateCandidatePlan_in.checkEnabled = checkTimestampAndInput_out.checkEnabled;
  validateCandidatePlan_in.egoYawFinite = checkTimestampAndInput_out.egoYawFinite;
  ValidateCandidatePlanTraits::Output validateCandidatePlan_out;
  sub_.validateCandidatePlan.run(validateCandidatePlan_in, validateCandidatePlan_out);

  /** @brief 判定本车是否满足 10 cm / 2° 目标到位容差 */
  CheckGoalPoseReachedTraits::Input checkGoalPose_in;
  checkGoalPose_in.feedback = input.feedback;
  checkGoalPose_in.task = input.task;
  checkGoalPose_in.checkEnabled = checkTimestampAndInput_out.checkEnabled;
  checkGoalPose_in.egoYawFinite = checkTimestampAndInput_out.egoYawFinite;
  CheckGoalPoseReachedTraits::Output checkGoalPose_out;
  sub_.checkGoalPose.run(checkGoalPose_in, checkGoalPose_out);

  output.clockValid = checkTimestampAndInput_out.clockValid;
  output.inputsValid = checkTimestampAndInput_out.inputsValid;
  output.stopped = confirmStandstill_out.stopped;
  output.planValid = validateCandidatePlan_out.planValid;
  output.pathStartMatches = validateCandidatePlan_out.pathStartMatches;
  output.atGoal = checkGoalPose_out.atGoal;
  output.planErrorCode = validateCandidatePlan_out.planErrorCode;
}

} // namespace apa
