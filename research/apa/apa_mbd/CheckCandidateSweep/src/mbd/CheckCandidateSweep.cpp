#include "CheckCandidateSweep.hpp"
#include "ApaCandidateEvaluation.hpp"

namespace apa {

/**
 * @brief 沿候选轨迹均匀离散包络，检测是否与静态障碍物点或边界线发生干涉
 * @cn_name 检测轨迹碰撞
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CheckCandidateSweep::run(const Input& input, Output& output) {
  candidate_eval::checkCandidateSweep(input.candidatePath, input.environment, input.enabled,
      param_.vehicleLength, param_.vehicleWidth, param_.safeClearanceThreshold, param_.rearOverhang,
      output.isSweepCollisionFree, output.minObstacleDistance, output.sweepErrorCode);
}

} // namespace apa
