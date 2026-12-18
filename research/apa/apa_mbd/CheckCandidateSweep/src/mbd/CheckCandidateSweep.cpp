#include "CheckCandidateSweep.hpp"
#include "ApaStaticSweep.hpp"

namespace apa {

/**
 * @brief 沿候选轨迹均匀离散包络，检测是否与静态障碍物点或边界线发生干涉
 * @cn_name 候选多边形碰撞扫掠元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CheckCandidateSweep::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  const Integer count = input.candidatePath.pointCount;
  const Boolean dimensionsValid = param_.rearOverhang > 0.0 &&
      param_.vehicleLength > param_.rearOverhang && param_.vehicleWidth > 0.0 &&
      param_.safeClearanceThreshold >= 0.0;
  if (!input.candidatePath.planOk || count <= 0 || count > 100 || !dimensionsValid) {
    output.isSweepCollisionFree = false;
    output.minObstacleDistance = 0.0;
    output.sweepErrorCode = 60;
  } else {
    const staticSweep::Footprint body{param_.vehicleLength - param_.rearOverhang,
        param_.rearOverhang, param_.vehicleWidth * 0.5, param_.safeClearanceThreshold};
    const Real minObsDist = staticSweep::pathClearance(input.environment, input.candidatePath, 0, body);
    const Boolean collisionDetected = minObsDist == 0.0;

    output.isSweepCollisionFree = !collisionDetected;
    output.minObstacleDistance = minObsDist;
    output.sweepErrorCode = collisionDetected ? 61 : 0;
  }
}

} // namespace apa
