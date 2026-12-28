#include "TransformSlotToLocalFrame.hpp"


namespace apa {

/**
 * @brief 在前置校验通过后转换车位与场景要素并装配原生规划请求
 * @cn_name 转换车位坐标
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void TransformSlotToLocalFrame::run(const Input& input, Output& output) {
  output = {};
  if (!input.isTransformValid) {
    return;
  }
  const auto& fb = input.feedback;
  const auto& task = input.task;
  const auto& env = input.environment;
  if (!staticSweep::validPose({task.targetX, task.targetY, task.targetYaw}) ||
      !staticSweep::validScene(env)) return;
  if (!staticSweep::validCoordinate(task.slotPoint1X) || !staticSweep::validCoordinate(task.slotPoint1Y) ||
      !staticSweep::validCoordinate(task.slotPoint2X) || !staticSweep::validCoordinate(task.slotPoint2Y) ||
      !staticSweep::validCoordinate(task.slotPoint3X) || !staticSweep::validCoordinate(task.slotPoint3Y) ||
      !staticSweep::validCoordinate(task.slotPoint4X) || !staticSweep::validCoordinate(task.slotPoint4Y)) return;

  // 装配目标坐标系场景与同帧世界反馈请求
  const staticSweep::Pose goal{task.targetX, task.targetY, task.targetYaw};
  const Real cosGoal = std::cos(goal.yaw);
  const Real sinGoal = std::sin(goal.yaw);
  output.nativeRequest.startX = input.localStartX;
  output.nativeRequest.startY = input.localStartY;
  output.nativeRequest.startYaw = input.localStartYaw;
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
  const Integer lineCount0 = env.boundaryLineCount;
  const Integer pointCount0 = env.obstaclePointCount;
  output.nativeRequest.lineCount = lineCount0;
  output.nativeRequest.pointCount = pointCount0;
  for (Integer i = 0; i < lineCount0; ++i) {
    const auto start = staticSweep::localPoint(goal, cosGoal, sinGoal, env.lineStartX[i], env.lineStartY[i]);
    const auto end = staticSweep::localPoint(goal, cosGoal, sinGoal, env.lineEndX[i], env.lineEndY[i]);
    output.nativeRequest.lineStartX[i] = start.x;
    output.nativeRequest.lineStartY[i] = start.y;
    output.nativeRequest.lineEndX[i] = end.x;
    output.nativeRequest.lineEndY[i] = end.y;
  }
  for (Integer i = 0; i < pointCount0; ++i) {
    const auto point = staticSweep::localPoint(goal, cosGoal, sinGoal, env.pointX[i], env.pointY[i]);
    output.nativeRequest.pointX[i] = point.x;
    output.nativeRequest.pointY[i] = point.y;
  }
  output.nativeRequest.worldFeedback = fb;
}

} // namespace apa
