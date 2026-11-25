#include "CheckCandidateSweep.hpp"
#include "ApaStaticSweep.hpp"
#include <cmath>

namespace apa {

/**
 * @brief 沿候选轨迹均匀离散包络，检测是否与静态障碍物点或边界线发生干涉
 * @cn_name 候选多边形碰撞扫掠元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 筛选组
 * @tag_level3 碰撞扫掠
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void CheckCandidateSweep::run(const Input& input, Output& output) {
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
