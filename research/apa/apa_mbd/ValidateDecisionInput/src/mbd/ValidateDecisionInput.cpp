#include "ValidateDecisionInput.hpp"

namespace apa {

/**
 * @brief 校验任务、时钟、车辆停稳、候选路径及目标位姿
 * @cn_name 决策输入校验
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ValidateDecisionInput::run(const Input& input, Output& output) {
  /** @brief 校验时钟、反馈与任务标识 */
  const Boolean timestampFinite0 = std::isfinite(input.feedback.timestamp);
  Boolean clockValid0 = false;
  if (timestampFinite0) {
    clockValid0 = input.feedback.timestamp >= 0.0;
  }
  const Boolean taskIdValid0 = input.task.taskId > 0;
  const Boolean taskValid0 = input.task.taskValid && taskIdValid0;
  const Boolean inputsValid0 = input.feedback.valid && taskValid0;

  /** @brief 核对底盘停稳与当前目标位姿 */
  const Real absSpeed0 = std::abs(input.feedback.speed);
  const Boolean lowSpeed0 = absSpeed0 <= 0.02;
  const Boolean standstillDwell0 = input.feedback.standstillDuration >= param_.standstillThreshold;
  const Boolean reportsStop0 = input.feedback.standstill && lowSpeed0;
  const Boolean stopped0 = reportsStop0 && standstillDwell0;
  const Boolean goalCheckEnabled0 = inputsValid0 && clockValid0;
  const Boolean egoYawFinite0 = std::isfinite(input.feedback.vehicleYaw);
  const Boolean goalYawFinite0 = std::isfinite(input.task.targetYaw);
  const Boolean goalAnglesFinite0 = egoYawFinite0 && goalYawFinite0;
  const Boolean canCompareGoal0 = goalCheckEnabled0 && goalAnglesFinite0;
  Boolean atGoal0 = false;
  if (canCompareGoal0) {
    atGoal0 = decision_detail::closeTo(input.task.targetX, input.task.targetY, input.task.targetYaw,
        input.feedback, param_.goalDistTolerance, param_.goalYawTolerance);
  }

  /** @brief 只校验已到达的候选，保留规划失败原因 */
  Boolean planValid0 = false;
  Boolean pathStartMatches0 = false;
  Integer planErrorCode0 = 0;
  const Boolean candidateCheckEnabled0 = goalCheckEnabled0 && input.pathReceived;
  if (candidateCheckEnabled0) {
    planValid0 = decision_detail::validPlan(input.plannedPath);
    if (planValid0) {
      const Boolean startYawFinite0 = std::isfinite(input.plannedPath.pointYaw[0]);
      const Boolean canComparePathStart0 = egoYawFinite0 && startYawFinite0;
      if (canComparePathStart0) {
        pathStartMatches0 = decision_detail::matchesPathStart(input.plannedPath, input.feedback);
      }
    } else {
      const Boolean hasPlanError0 = input.plannedPath.errorType != 0;
      if (hasPlanError0) {
        planErrorCode0 = input.plannedPath.errorType;
      } else {
        planErrorCode0 = 101;
      }
    }
  }

  output.clockValid = clockValid0;
  output.inputsValid = inputsValid0;
  output.stopped = stopped0;
  output.planValid = planValid0;
  output.pathStartMatches = pathStartMatches0;
  output.atGoal = atGoal0;
  output.planErrorCode = planErrorCode0;
}

} // namespace apa
