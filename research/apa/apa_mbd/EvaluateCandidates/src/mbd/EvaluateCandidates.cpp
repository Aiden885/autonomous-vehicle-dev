#include "EvaluateCandidates.hpp"

namespace apa {

/**
 * @brief 串联结构合规检查、扫掠防撞核验与质量评分门控流水线
 * @cn_name 评估候选路径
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

  /** @brief 经选择元件归并结构与扫掠前置故障码并调度质量评分门控子模块 */
  SelectPrerequisiteErrorTraits::Input selectPrereqError_in;
  selectPrereqError_in.structureValid = structureCheck_out.structureValid;
  selectPrereqError_in.structureErrorCode = structureCheck_out.structureErrorCode;
  selectPrereqError_in.sweepCollisionFree = sweepCheck_out.isSweepCollisionFree;
  selectPrereqError_in.sweepErrorCode = sweepCheck_out.sweepErrorCode;
  SelectPrerequisiteErrorTraits::Output selectPrereqError_out;
  sub_.selectPrereqError.run(selectPrereqError_in, selectPrereqError_out);

  CompareCandidateQualityTraits::Input qualityCompare_in;
  qualityCompare_in.candidatePath = input.candidatePath;
  qualityCompare_in.minObstacleDistance = sweepCheck_out.minObstacleDistance;
  qualityCompare_in.prerequisiteError = selectPrereqError_out.prerequisiteError;
  qualityCompare_in.enabled = input.enabled;
  CompareCandidateQualityTraits::Output qualityCompare_out;
  sub_.qualityCompare.run(qualityCompare_in, qualityCompare_out);

  /** @brief 汇总安全门控通过标志、错误码与评估后轨迹（禁用时质量元件已输出 errorCode=0） */
  const Boolean qualityAccepted0 = qualityCompare_out.accepted;
  const Boolean passed0 = input.enabled && qualityAccepted0;
  output.evaluatedPath = qualityCompare_out.evaluatedPath;
  output.passedSafetyGate = passed0;
  output.errorCode = qualityCompare_out.errorCode;
}

} // namespace apa
