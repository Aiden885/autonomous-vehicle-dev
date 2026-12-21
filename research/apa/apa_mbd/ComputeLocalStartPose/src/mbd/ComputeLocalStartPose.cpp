#include "ComputeLocalStartPose.hpp"
#include "ApaStaticSweep.hpp"

namespace apa {

/**
 * @brief 执行前置有效性检查与自车局部起点位姿计算
 * @cn_name 计算局部起点
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void ComputeLocalStartPose::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  const auto& fb = input.feedback;
  const auto& task = input.task;
  const auto& env = input.environment;
  if (!staticSweep::validPose({fb.vehicleX, fb.vehicleY, fb.vehicleYaw}) ||
      !staticSweep::validPose({task.targetX, task.targetY, task.targetYaw}) ||
      !staticSweep::validScene(env)) return;
  if (!staticSweep::validCoordinate(task.slotPoint1X) || !staticSweep::validCoordinate(task.slotPoint1Y) ||
      !staticSweep::validCoordinate(task.slotPoint2X) || !staticSweep::validCoordinate(task.slotPoint2Y) ||
      !staticSweep::validCoordinate(task.slotPoint3X) || !staticSweep::validCoordinate(task.slotPoint3Y) ||
      !staticSweep::validCoordinate(task.slotPoint4X) || !staticSweep::validCoordinate(task.slotPoint4Y)) return;
  // 以目标车位停止点作为局部系参考原点
  const Real originX = task.targetX;
  const Real originY = task.targetY;
  const Real originTheta = task.targetYaw;

  const Real cosTh = std::cos(-originTheta);
  const Real sinTh = std::sin(-originTheta);

  // 变换自车起点
  const Real dx = fb.vehicleX - originX;
  const Real dy = fb.vehicleY - originY;
  const Real lx = dx * cosTh - dy * sinTh;
  const Real ly = dx * sinTh + dy * cosTh;
  Real lyaw = fb.vehicleYaw - originTheta;
  while (lyaw > 3.1415926535) lyaw -= 6.283185307;
  while (lyaw < -3.1415926535) lyaw += 6.283185307;

  output.localStartX = lx;
  output.localStartY = ly;
  output.localStartYaw = lyaw;

  // 在局部系下，目标点自然位于原点，航向为 0
  output.localTargetX = 0.0;
  output.localTargetY = 0.0;
  output.localTargetYaw = 0.0;
  output.isTransformValid = true;
}

} // namespace apa
