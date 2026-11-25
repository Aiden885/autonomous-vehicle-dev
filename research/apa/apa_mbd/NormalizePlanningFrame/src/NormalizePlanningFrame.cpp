#include "NormalizePlanningFrame.hpp"
#include "ApaStaticSweep.hpp"
#include <cmath>

namespace apa {
namespace {

NativeParkingRequest makeRequest(const VehicleFeedbackData& feedback, const ParkingTaskData& task,
    const EnvironmentObstacleData& environment, Real startX, Real startY, Real startYaw) {
  const staticSweep::Pose goal{task.targetX, task.targetY, task.targetYaw};
  const Real cosYaw = std::cos(goal.yaw);
  const Real sinYaw = std::sin(goal.yaw);
  const auto local = [&](Real x, Real y) {
    return staticSweep::localPoint(goal, cosYaw, sinYaw, x, y);
  };

  NativeParkingRequest request{};
  request.startX = startX;
  request.startY = startY;
  request.startYaw = startYaw;
  request.parkingAction = task.parkingAction;
  request.slotKind = task.targetSlotKind;
  request.entranceEdge = task.slotEntranceEdge;
  const auto c1 = local(task.slotPoint1X, task.slotPoint1Y);
  const auto c2 = local(task.slotPoint2X, task.slotPoint2Y);
  const auto c3 = local(task.slotPoint3X, task.slotPoint3Y);
  const auto c4 = local(task.slotPoint4X, task.slotPoint4Y);
  request.corner1X = c1.x;
  request.corner1Y = c1.y;
  request.corner2X = c2.x;
  request.corner2Y = c2.y;
  request.corner3X = c3.x;
  request.corner3Y = c3.y;
  request.corner4X = c4.x;
  request.corner4Y = c4.y;
  request.lineCount = environment.boundaryLineCount;
  request.pointCount = environment.obstaclePointCount;
  for (Integer i = 0; i < request.lineCount; ++i) {
    const auto start = local(environment.lineStartX[i], environment.lineStartY[i]);
    const auto end = local(environment.lineEndX[i], environment.lineEndY[i]);
    request.lineStartX[i] = start.x;
    request.lineStartY[i] = start.y;
    request.lineEndX[i] = end.x;
    request.lineEndY[i] = end.y;
  }
  for (Integer i = 0; i < request.pointCount; ++i) {
    const auto point = local(environment.pointX[i], environment.pointY[i]);
    request.pointX[i] = point.x;
    request.pointY[i] = point.y;
  }
  request.worldFeedback = feedback;
  return request;
}

} // namespace

/**
 * @brief 执行逆齐次变换，将当前自车位姿投影至车位入口规划基准系
 * @cn_name 规划坐标归一化转换元件
 * @type atomic
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 解析组
 * @tag_level3 坐标系归一化
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void NormalizePlanningFrame::run(const Input& input, Output& output) {
  output = {};
  const auto& fb = input.feedback;
  const auto& task = input.task;
  if (!staticSweep::validPose({fb.vehicleX, fb.vehicleY, fb.vehicleYaw}) ||
      !staticSweep::validPose({task.targetX, task.targetY, task.targetYaw}) ||
      !staticSweep::validScene(input.environment)) return;
  if (!staticSweep::validCoordinate(task.slotPoint1X) || !staticSweep::validCoordinate(task.slotPoint1Y) ||
      !staticSweep::validCoordinate(task.slotPoint2X) || !staticSweep::validCoordinate(task.slotPoint2Y) ||
      !staticSweep::validCoordinate(task.slotPoint3X) || !staticSweep::validCoordinate(task.slotPoint3Y) ||
      !staticSweep::validCoordinate(task.slotPoint4X) || !staticSweep::validCoordinate(task.slotPoint4Y)) return;
  // 以目标车位停止点作为局部系参考原点
  const Real originX = input.task.targetX;
  const Real originY = input.task.targetY;
  const Real originTheta = input.task.targetYaw;

  const Real cosTh = std::cos(-originTheta);
  const Real sinTh = std::sin(-originTheta);

  // 变换自车起点
  const Real dx = input.feedback.vehicleX - originX;
  const Real dy = input.feedback.vehicleY - originY;
  const Real lx = dx * cosTh - dy * sinTh;
  const Real ly = dx * sinTh + dy * cosTh;
  Real lyaw = input.feedback.vehicleYaw - originTheta;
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
  output.nativeRequest = makeRequest(input.feedback, input.task, input.environment, lx, ly, lyaw);
}

} // namespace apa
