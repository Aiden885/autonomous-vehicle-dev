#include "CheckSnapshotStart.hpp"

namespace apa {

/**
 * @brief 校验规划起点是否与静态障碍物重叠或初始净距不足
 * @cn_name 快照起点安全性检查元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 准备组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void CheckSnapshotStart::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  const Real vx0 = input.snapshotFeedback.vehicleX;
  const Real vy0 = input.snapshotFeedback.vehicleY;
  const Integer obsCount0 = input.snapshotEnvironment.obstaclePointCount;

  Real minClearance0 = 999.0;
  for (Integer i0 = 0; i0 < obsCount0 && i0 < 128; i0 = i0 + 1) {
    const Real dx0 = input.snapshotEnvironment.pointX[i0] - vx0;
    const Real dy0 = input.snapshotEnvironment.pointY[i0] - vy0;
    const Real dist0 = std::sqrt(dx0 * dx0 + dy0 * dy0);
    if (dist0 < minClearance0) {
      minClearance0 = dist0;
    }
  }

  // 计算扣除车身半宽后的净距
  const Real netClearance0 = minClearance0 - param_.vehicleHalfWidth;
  Integer errCode0 = 0;
  Boolean isSafe0 = true;

  if (netClearance0 < 0.0) {
    errCode0 = 1; // 与静态障碍物实体干涉
    isSafe0 = false;
  } else if (netClearance0 < param_.minStartClearance) {
    errCode0 = 2; // 起始安全净距不足
    isSafe0 = false;
  }

  output.isStartSafe = isSafe0;
  output.minDistanceToObstacle = netClearance0;
  output.startErrorCode = errCode0;
}

} // namespace apa
