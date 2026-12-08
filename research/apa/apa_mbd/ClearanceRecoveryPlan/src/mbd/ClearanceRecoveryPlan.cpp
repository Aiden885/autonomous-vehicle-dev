#include "ClearanceRecoveryPlan.hpp"

namespace apa {

/**
 * @brief 编排恢复资格检查、原生轨迹规划和世界坐标路径装配
 * @cn_name 净距恢复规划
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 恢复组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void ClearanceRecoveryPlan::run(const Input& input, Output& output) {
  /** @brief 核验恢复请求与同帧停稳事务 */
  CheckRecoveryEligibilityTraits::Input checkEligibility_in;
  checkEligibility_in.enabled = input.enabled;
  checkEligibility_in.requestRecovery = input.requestRecovery;
  checkEligibility_in.decisionContext = input.decisionContext;
  checkEligibility_in.feedback = input.feedback;
  checkEligibility_in.task = input.task;
  checkEligibility_in.environment = input.environment;
  CheckRecoveryEligibilityTraits::Output checkEligibility_out;
  sub_.checkEligibility.run(checkEligibility_in, checkEligibility_out);

  /** @brief 仅在资格通过后尝试原生恢复规划 */
  PlanRecoveryTrajectoryTraits::Input planTrajectory_in;
  planTrajectory_in.snapshot = checkEligibility_out.snapshot;
  planTrajectory_in.requested = checkEligibility_out.requested;
  planTrajectory_in.eligible = checkEligibility_out.eligible;
  planTrajectory_in.preflightError = checkEligibility_out.errorCode;
  PlanRecoveryTrajectoryTraits::Output planTrajectory_out;
  sub_.planTrajectory.run(planTrajectory_in, planTrajectory_out);

  /** @brief 装配轨迹与恢复诊断 */
  AssembleRecoveryPathTraits::Input assemblePath_in;
  assemblePath_in.requested = checkEligibility_out.requested;
  assemblePath_in.task = input.task;
  assemblePath_in.nativeResult = planTrajectory_out.nativeResult;
  assemblePath_in.planError = planTrajectory_out.errorCode;
  AssembleRecoveryPathTraits::Output assemblePath_out;
  sub_.assemblePath.run(assemblePath_in, assemblePath_out);

  output.recoveryPrefix = assemblePath_out.recoveryPrefix;
  output.recoveryReady = assemblePath_out.recoveryReady;
  output.errorCode = assemblePath_out.errorCode;
}

} // namespace apa
