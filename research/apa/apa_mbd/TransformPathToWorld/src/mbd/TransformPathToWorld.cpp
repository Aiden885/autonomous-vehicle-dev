#include "TransformPathToWorld.hpp"
#include "ApaStaticSweep.hpp"

namespace apa {

/**
 * @brief 在使能与上游错误码门控下将局部轨迹转换至世界坐标系
 * @cn_name 还原世界坐标
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 结果组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void TransformPathToWorld::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  const auto& path = input.localPath;
  const staticSweep::Pose goal{input.task.targetX, input.task.targetY, input.task.targetYaw};
  Integer error = input.errorCode;
  if (error == 0) {
    if (!path.planOk || path.candidateRejected) {
      error = 42;
    } else if (path.pointCount < 2 || path.pointCount > 100) {
      error = 52;
    } else if (!staticSweep::validPose(goal)) {
      error = 42;
    }
  }

  // 只提交完整有效的轨迹，不让部分转换的坐标进入下游。
  ParkingPathData world = path;
  if (error == 0) {
    const Real cosTh = std::cos(goal.yaw);
    const Real sinTh = std::sin(goal.yaw);
    const Real pi = 3.141592653589793;
    for (Integer i = 0; i < path.pointCount && error == 0; i = i + 1) {
      const staticSweep::Pose local{path.pointX[i], path.pointY[i], path.pointYaw[i]};
      if (!staticSweep::validPose(local)) {
        error = 42;
      } else {
        world.pointX[i] = goal.x + local.x * cosTh - local.y * sinTh;
        world.pointY[i] = goal.y + local.x * sinTh + local.y * cosTh;
        Real yaw = std::fmod(goal.yaw + local.yaw, 2.0 * pi);
        if (yaw > pi) yaw -= 2.0 * pi;
        if (yaw < -pi) yaw += 2.0 * pi;
        world.pointYaw[i] = yaw;
        if (!staticSweep::validCoordinate(world.pointX[i]) ||
            !staticSweep::validCoordinate(world.pointY[i])) {
          error = 42;
        }
      }
    }
  }
  if (error != 0) {
    output.errorCode = error;
    output.finalPath.errorType = error;
    output.finalPath.candidateRejected = true;
  } else {
    output.finalPath = world;
    output.resultValid = true;
  }
}

} // namespace apa
