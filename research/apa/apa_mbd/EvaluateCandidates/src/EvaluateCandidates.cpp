#include "EvaluateCandidates.hpp"

namespace apa {

/**
 * @brief 串联结构合规检查、扫掠防撞核验与质量评分门控流水线
 * @cn_name 候选路径综合筛选组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 筛选组
 * @tag_level3 安全门与筛选流水线
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void EvaluateCandidates::run(const Input& input, Output& output) {
  // 1. 结构检查
  CheckPathStructureTraits::Input strIn{.candidatePath = input.candidatePath};
  CheckPathStructureTraits::Output strOut{};
  sub_.structureCheck.run(strIn, strOut);

  // 2. 扫掠碰撞检查
  CheckCandidateSweepTraits::Input sweepIn{.candidatePath = input.candidatePath, .environment = input.environment};
  CheckCandidateSweepTraits::Output sweepOut{};
  sub_.sweepCheck.run(sweepIn, sweepOut);

  // 3. 质量评分
  const Integer prerequisiteError = !strOut.structureValid ? strOut.structureErrorCode :
      !sweepOut.isSweepCollisionFree ? sweepOut.sweepErrorCode : 0;
  CompareCandidateQualityTraits::Input qualIn{.candidatePath = input.candidatePath,
      .minObstacleDistance = sweepOut.minObstacleDistance, .prerequisiteError = prerequisiteError};
  CompareCandidateQualityTraits::Output qualOut{};
  sub_.qualityCompare.run(qualIn, qualOut);

  // 4. 综合安全门判定（无 return，自然合流）
  output.evaluatedPath = qualOut.evaluatedPath;
  output.passedSafetyGate = qualOut.accepted;
  output.errorCode = qualOut.errorCode;
}

} // namespace apa
