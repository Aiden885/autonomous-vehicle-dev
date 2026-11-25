#include "ResolvePlanningRequest.hpp"

namespace apa {

/**
 * @brief 调度车位校验、坐标归一化与目标约束构造流水线
 * @cn_name 规划请求解析组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 规划包
 * @tag_level2 解析组
 * @tag_level3 请求解析流水线
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ResolvePlanningRequest::run(const Input& input, Output& output) {
  // 1. 调度执行车位几何参数校验元件
  ValidateSlotGeometryTraits::Input slotIn{};
  slotIn.task = input.task;
  ValidateSlotGeometryTraits::Output slotOut{};
  sub_.valSlot.run(slotIn, slotOut);

  // 2. 调度执行规划坐标系归一化转换元件
  NormalizePlanningFrameTraits::Input normIn{};
  normIn.feedback = input.feedback;
  normIn.task = input.task;
  normIn.environment = input.environment;
  NormalizePlanningFrameTraits::Output normOut{};
  sub_.normFrame.run(normIn, normOut);

  // 3. 调度执行目标约束边界构建元件
  BuildTargetConstraintsTraits::Input constrIn{};
  constrIn.task = input.task;
  constrIn.resolvedLength = slotOut.resolvedLength;
  constrIn.resolvedWidth = slotOut.resolvedWidth;
  constrIn.nativeRequest = normOut.nativeRequest;
  BuildTargetConstraintsTraits::Output constrOut{};
  sub_.buildConstraints.run(constrIn, constrOut);

  // 4. 聚合输出（无 return，自然合流）
  output.localStartX = normOut.localStartX;
  output.localStartY = normOut.localStartY;
  output.localStartYaw = normOut.localStartYaw;
  output.minTurningRadius = constrOut.minTurningRadius;
  output.targetSlotKind = constrOut.targetSlotKind;
  output.parkingAction = constrOut.parkingAction;

  const Boolean overallSuccess = slotOut.isGeometryValid && normOut.isTransformValid && constrOut.constraintsReady;
  output.isResolved = overallSuccess;
  output.errorCode = overallSuccess ? 0 : slotOut.slotErrorCode != 0 ? slotOut.slotErrorCode : 11;
  output.nativeRequest = constrOut.nativeRequest;
}

} // namespace apa
