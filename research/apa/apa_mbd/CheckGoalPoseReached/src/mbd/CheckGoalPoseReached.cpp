#include "CheckGoalPoseReached.hpp"
#include "ApaDecisionSupport.hpp"

namespace apa {

/**
 * @brief 在使能与航向有限前提下判定车辆是否满足 10 cm / 2° 目标到位门限
 * @cn_name 目标位姿到位判定
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-10
 * @author 赵煜坤
 */
void CheckGoalPoseReached::run(const Input& input, Output& output) {
  /** @brief 仅在使能且本车与目标航向有限时比对目标位姿容差 */
  const Boolean goalYawFinite0 = std::isfinite(input.task.targetYaw);
  const Boolean goalAnglesFinite0 = input.egoYawFinite && goalYawFinite0;
  const Boolean canCompareGoal0 = input.checkEnabled && goalAnglesFinite0;
  Boolean atGoal0 = false;
  if (canCompareGoal0) {
    atGoal0 = decision_detail::closeTo(input.task.targetX, input.task.targetY, input.task.targetYaw,
        input.feedback, param_.goalDistTolerance, param_.goalYawTolerance);
  }
  output.atGoal = atGoal0;
}

} // namespace apa
