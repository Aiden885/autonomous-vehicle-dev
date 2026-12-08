#include "EvaluateCandidates.hpp"

namespace apa {

/**
 * @brief 串联结构合规检查、扫掠防撞核验与质量评分门控流水线
 * @cn_name 候选路径综合筛选组件
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void EvaluateCandidates::run(const Input& input, Output& output) {
  /** @brief 调度路径点列与挡位段结构校验子模块 */
  CheckPathStructureTraits::Input structureCheck_in;
  structureCheck_in.candidatePath = input.candidatePath;
  structureCheck_in.enabled = input.enabled;
  CheckPathStructureTraits::Output structureCheck_out;
  sub_.structureCheck.run(structureCheck_in, structureCheck_out);

  /** @brief 调度候选轨迹车身多边形静态扫掠防撞校验子模块 */
  CheckCandidateSweepTraits::Input sweepCheck_in;
  sweepCheck_in.candidatePath = input.candidatePath;
  sweepCheck_in.environment = input.environment;
  sweepCheck_in.enabled = input.enabled;
  CheckCandidateSweepTraits::Output sweepCheck_out;
  sub_.sweepCheck.run(sweepCheck_in, sweepCheck_out);

  /** @brief 归并结构与扫掠前置故障码并调度质量评分门控子模块 */
  const Boolean structureValid0 = structureCheck_out.structureValid;
  const Boolean sweepFree0 = sweepCheck_out.isSweepCollisionFree;
  const Boolean structureFailed0 = !structureValid0;
  const Boolean sweepFailed0 = !sweepFree0;
  const Integer sweepError0 = sweepCheck_out.sweepErrorCode;
  const Integer structureError0 = structureCheck_out.structureErrorCode;
  Integer prerequisiteError0;
  if (sweepFailed0) {
    prerequisiteError0 = sweepError0;
  } else {
    prerequisiteError0 = 0;
  }
  Integer prerequisiteError1;
  if (structureFailed0) {
    prerequisiteError1 = structureError0;
  } else {
    prerequisiteError1 = prerequisiteError0;
  }
  CompareCandidateQualityTraits::Input qualityCompare_in;
  qualityCompare_in.candidatePath = input.candidatePath;
  qualityCompare_in.minObstacleDistance = sweepCheck_out.minObstacleDistance;
  qualityCompare_in.prerequisiteError = prerequisiteError1;
  qualityCompare_in.enabled = input.enabled;
  CompareCandidateQualityTraits::Output qualityCompare_out;
  sub_.qualityCompare.run(qualityCompare_in, qualityCompare_out);

  /** @brief 汇总安全门控通过标志、错误码与评估后轨迹至输出端口 */
  const Boolean qualityAccepted0 = qualityCompare_out.accepted;
  const Boolean passed0 = input.enabled && qualityAccepted0;
  const Boolean evaluationEnabled0 = input.enabled;
  const Integer qualityError0 = qualityCompare_out.errorCode;
  Integer evaluationError0;
  if (evaluationEnabled0) {
    evaluationError0 = qualityError0;
  } else {
    evaluationError0 = 0;
  }
  output.evaluatedPath = qualityCompare_out.evaluatedPath;
  output.passedSafetyGate = passed0;
  output.errorCode = evaluationError0;
}

} // namespace apa
