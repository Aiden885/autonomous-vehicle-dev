#include "ApaDecision.hpp"

namespace apa {

/**
 * @brief 依次校验决策输入、推进任务与恢复状态并装配输出
 * @cn_name 任务与恢复决策
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ApaDecision::run(const Input& input, Output& output) {
  /** @brief 校验任务、车辆反馈及本帧候选路径 */
  ValidateDecisionInputTraits::Input validateInput_in;
  validateInput_in.feedback = input.feedback;
  validateInput_in.task = input.task;
  validateInput_in.plannedPath = input.plannedPath;
  validateInput_in.pathReceived = input.pathReceived;
  ValidateDecisionInputTraits::Output validateInput_out;
  sub_.validateInput.run(validateInput_in, validateInput_out);

  /** @brief 将输入和检查结果交给唯一的决策状态持有者 */
  AdvanceDecisionStateTraits::Input advanceState_in;
  advanceState_in.feedback = input.feedback;
  advanceState_in.task = input.task;
  advanceState_in.plannedPath = input.plannedPath;
  advanceState_in.pathReceived = input.pathReceived;
  advanceState_in.trackingFinished = input.trackingFinished;
  advanceState_in.emergencyTriggered = input.emergencyTriggered;
  advanceState_in.resetTaskState = input.resetTaskState;
  advanceState_in.clockValid = validateInput_out.clockValid;
  advanceState_in.inputsValid = validateInput_out.inputsValid;
  advanceState_in.stopped = validateInput_out.stopped;
  advanceState_in.planValid = validateInput_out.planValid;
  advanceState_in.pathStartMatches = validateInput_out.pathStartMatches;
  advanceState_in.atGoal = validateInput_out.atGoal;
  advanceState_in.planErrorCode = validateInput_out.planErrorCode;
  AdvanceDecisionStateTraits::Output advanceState_out;
  sub_.advanceState.run(advanceState_in, advanceState_out);

  /** @brief 映射状态机快照至外部端口 */
  BuildDecisionOutputTraits::Input buildOutput_in;
  buildOutput_in.result = advanceState_out.result;
  BuildDecisionOutputTraits::Output buildOutput_out;
  sub_.buildOutput.run(buildOutput_in, buildOutput_out);

  output.allowPlanning = buildOutput_out.allowPlanning;
  output.context = buildOutput_out.context;
  output.acceptedPath = buildOutput_out.acceptedPath;
  output.errorCode = buildOutput_out.errorCode;
}

} // namespace apa
