#include "ValidateCandidatePlan.hpp"
#include "ApaDecisionSupport.hpp"

namespace apa {

/**
 * @brief 在 pathReceived 门控下校验候选轨迹、起点重合及规划错误码
 * @cn_name 候选规划路径校验
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 状态机组
 * @version 2.0.0
 * @date 2026-12-10
 * @author 赵煜坤
 */
void ValidateCandidatePlan::run(const Input& input, Output& output) {
  /** @brief 严格保留 pathReceived 门控，仅校验已到达的候选路径 */
  Boolean planValid0 = false;
  Boolean pathStartMatches0 = false;
  Integer planErrorCode0 = 0;
  const Boolean candidateCheckEnabled0 = input.checkEnabled && input.pathReceived;
  if (candidateCheckEnabled0) {
    planValid0 = decision_detail::validPlan(input.plannedPath);
    if (planValid0) {
      const Boolean startYawFinite0 = std::isfinite(input.plannedPath.pointYaw[0]);
      const Boolean canComparePathStart0 = input.egoYawFinite && startYawFinite0;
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

  output.planValid = planValid0;
  output.pathStartMatches = pathStartMatches0;
  output.planErrorCode = planErrorCode0;
}

} // namespace apa
