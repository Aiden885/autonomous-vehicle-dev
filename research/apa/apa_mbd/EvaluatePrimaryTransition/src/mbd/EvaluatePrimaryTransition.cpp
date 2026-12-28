#include "EvaluatePrimaryTransition.hpp"

namespace apa {

/**
 * @brief 判定决策空闲、规划、跟踪及故障迁移
 * @cn_name 判定主状态迁移
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-25
 * @author 赵煜坤
 */
void EvaluatePrimaryTransition::run(const Input& input, Output& output) {
  /** @brief 执行空闲态、规划态与无效帧 101 故障迁移 */
  EvaluateStandbyAndPlanTraits::Input standbyAndPlan_in;
  standbyAndPlan_in.feedback = input.feedback;
  standbyAndPlan_in.plannedPath = input.plannedPath;
  standbyAndPlan_in.pathReceived = input.pathReceived;
  standbyAndPlan_in.stopped = input.stopped;
  standbyAndPlan_in.planValid = input.planValid;
  standbyAndPlan_in.pathStartMatches = input.pathStartMatches;
  standbyAndPlan_in.planErrorCode = input.planErrorCode;
  standbyAndPlan_in.replayContext = input.replayContext;
  EvaluateStandbyAndPlanTraits::Output standbyAndPlan_out;
  sub_.standbyAndPlan.run(standbyAndPlan_in, standbyAndPlan_out);

  /** @brief 执行跟踪完成、停滞恢复两级计数与原生停稳发起 */
  EvaluateFollowingAndStallTraits::Input followingAndStall_in;
  followingAndStall_in.feedback = input.feedback;
  followingAndStall_in.trackingFinished = input.trackingFinished;
  followingAndStall_in.emergencyTriggered = input.emergencyTriggered;
  followingAndStall_in.stopped = input.stopped;
  followingAndStall_in.atGoal = input.atGoal;
  followingAndStall_in.primaryContext = standbyAndPlan_out.primaryContext;
  EvaluateFollowingAndStallTraits::Output followingAndStall_out;
  sub_.followingAndStall.run(followingAndStall_in, followingAndStall_out);

  output.primaryContext = followingAndStall_out.primaryContext;
}

} // namespace apa
