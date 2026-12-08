#include "ResolvePlanningRequest.hpp"

namespace apa {

/**
 * @brief 调度车位校验、坐标归一化与目标约束构造流水线
 * @cn_name 规划请求解析组件
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void ResolvePlanningRequest::run(const Input& input, Output& output) {
  /** @brief 调度车位几何参数校验子模块，检查车位尺寸与关键角点完整性 */
  ValidateSlotGeometryTraits::Input valSlot_in;
  valSlot_in.task = input.task;
  valSlot_in.enabled = input.enabled;
  ValidateSlotGeometryTraits::Output valSlot_out;
  sub_.valSlot.run(valSlot_in, valSlot_out);

  /** @brief 调度规划坐标系归一化转换子模块，将世界位姿转换到车位局部系 */
  NormalizePlanningFrameTraits::Input normFrame_in;
  normFrame_in.feedback = input.feedback;
  normFrame_in.task = input.task;
  normFrame_in.environment = input.environment;
  normFrame_in.enabled = input.enabled;
  NormalizePlanningFrameTraits::Output normFrame_out;
  sub_.normFrame.run(normFrame_in, normFrame_out);

  /** @brief 调度目标约束边界构建子模块，组装运动学半径、车位类与原生请求 */
  BuildTargetConstraintsTraits::Input buildConstraints_in;
  buildConstraints_in.task = input.task;
  buildConstraints_in.resolvedLength = valSlot_out.resolvedLength;
  buildConstraints_in.resolvedWidth = valSlot_out.resolvedWidth;
  buildConstraints_in.nativeRequest = normFrame_out.nativeRequest;
  buildConstraints_in.enabled = input.enabled;
  BuildTargetConstraintsTraits::Output buildConstraints_out;
  sub_.buildConstraints.run(buildConstraints_in, buildConstraints_out);

  /** @brief 逐级判定校验、变换与约束三项前提是否全部成立 */
  const Boolean geometryValid0 = valSlot_out.isGeometryValid;
  const Boolean transformValid0 = normFrame_out.isTransformValid;
  const Boolean constraintsReady0 = buildConstraints_out.constraintsReady;
  const Boolean slotPassed0 = input.enabled && geometryValid0;
  const Boolean framePassed0 = slotPassed0 && transformValid0;
  const Boolean overallSuccess0 = framePassed0 && constraintsReady0;
  const Boolean requestDisabled0 = !input.enabled;
  const Boolean requestHasNoError0 = requestDisabled0 || overallSuccess0;
  const Integer slotError0 = valSlot_out.slotErrorCode;
  const Boolean hasSlotError0 = slotError0 != 0;
  Integer resolvedError0;
  if (hasSlotError0) {
    resolvedError0 = slotError0;
  } else {
    resolvedError0 = 11;
  }
  Integer resolvedError1;
  if (requestHasNoError0) {
    resolvedError1 = 0;
  } else {
    resolvedError1 = resolvedError0;
  }
  /** @brief 映射归一化起点、约束参数与解析结果至输出端口 */
  output.localStartX = normFrame_out.localStartX;
  output.localStartY = normFrame_out.localStartY;
  output.localStartYaw = normFrame_out.localStartYaw;
  output.minTurningRadius = buildConstraints_out.minTurningRadius;
  output.targetSlotKind = buildConstraints_out.targetSlotKind;
  output.parkingAction = buildConstraints_out.parkingAction;
  output.isResolved = overallSuccess0;
  output.errorCode = resolvedError1;
  output.nativeRequest = buildConstraints_out.nativeRequest;
}

} // namespace apa
