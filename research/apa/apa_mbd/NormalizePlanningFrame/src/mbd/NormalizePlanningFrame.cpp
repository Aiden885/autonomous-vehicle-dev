#include "NormalizePlanningFrame.hpp"
#include "ApaStaticSweep.hpp"

namespace apa {

/**
 * @brief 执行逆齐次变换，将当前自车位姿投影至车位入口规划基准系
 * @cn_name 规划坐标归一化转换元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void NormalizePlanningFrame::run(const Input& input, Output& output) {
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

  // 装配目标坐标系场景与同帧世界反馈请求
  const staticSweep::Pose goal{task.targetX, task.targetY, task.targetYaw};
  const Real cosGoal = std::cos(goal.yaw);
  const Real sinGoal = std::sin(goal.yaw);
  output.nativeRequest.startX = lx;
  output.nativeRequest.startY = ly;
  output.nativeRequest.startYaw = lyaw;
  output.nativeRequest.parkingAction = task.parkingAction;
  output.nativeRequest.slotKind = task.targetSlotKind;
  output.nativeRequest.entranceEdge = task.slotEntranceEdge;
  const auto c1 = staticSweep::localPoint(goal, cosGoal, sinGoal, task.slotPoint1X, task.slotPoint1Y);
  const auto c2 = staticSweep::localPoint(goal, cosGoal, sinGoal, task.slotPoint2X, task.slotPoint2Y);
  const auto c3 = staticSweep::localPoint(goal, cosGoal, sinGoal, task.slotPoint3X, task.slotPoint3Y);
  const auto c4 = staticSweep::localPoint(goal, cosGoal, sinGoal, task.slotPoint4X, task.slotPoint4Y);
  output.nativeRequest.corner1X = c1.x;
  output.nativeRequest.corner1Y = c1.y;
  output.nativeRequest.corner2X = c2.x;
  output.nativeRequest.corner2Y = c2.y;
  output.nativeRequest.corner3X = c3.x;
  output.nativeRequest.corner3Y = c3.y;
  output.nativeRequest.corner4X = c4.x;
  output.nativeRequest.corner4Y = c4.y;
  output.nativeRequest.lineCount = env.boundaryLineCount;
  output.nativeRequest.pointCount = env.obstaclePointCount;
  for (Integer i = 0; i < output.nativeRequest.lineCount; ++i) {
    const auto start = staticSweep::localPoint(goal, cosGoal, sinGoal, env.lineStartX[i], env.lineStartY[i]);
    const auto end = staticSweep::localPoint(goal, cosGoal, sinGoal, env.lineEndX[i], env.lineEndY[i]);
    output.nativeRequest.lineStartX[i] = start.x;
    output.nativeRequest.lineStartY[i] = start.y;
    output.nativeRequest.lineEndX[i] = end.x;
    output.nativeRequest.lineEndY[i] = end.y;
  }
  for (Integer i = 0; i < output.nativeRequest.pointCount; ++i) {
    const auto point = staticSweep::localPoint(goal, cosGoal, sinGoal, env.pointX[i], env.pointY[i]);
    output.nativeRequest.pointX[i] = point.x;
    output.nativeRequest.pointY[i] = point.y;
  }
  output.nativeRequest.worldFeedback = fb;
}

} // namespace apa
