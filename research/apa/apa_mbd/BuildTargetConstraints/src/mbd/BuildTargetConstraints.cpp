#include "BuildTargetConstraints.hpp"

namespace apa {

/**
 * @brief 提取车位物理约束并绑定运动学转弯能力极值
 * @cn_name 目标约束边界构建元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void BuildTargetConstraints::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  const Real requestedMinRadius = (std::isfinite(input.task.minTurningRadius) &&
      input.task.minTurningRadius > 0.0)
      ? input.task.minTurningRadius
      : param_.defaultMinRadius;
  const Real wheelBaseM = 2.81919;
  const Real vehicleMinRadiusM = 3.8;
  const Real vehicleSteerLimitRad = 0.6598714414429312;
  const Real controlSteerRad = std::fmin(param_.controlSteerLimitRad, vehicleSteerLimitRad);
  const Boolean isSteerValid = std::isfinite(param_.controlSteerLimitRad) && controlSteerRad > 0.0;
  const Real controlMinRadius = isSteerValid ? wheelBaseM / std::tan(controlSteerRad) : 0.0;
  const Boolean isRadiusValid = std::isfinite(requestedMinRadius) && requestedMinRadius > 0.0 &&
      std::isfinite(controlMinRadius) && controlMinRadius > 0.0;
  const Real resolvedMinRadius = std::fmax(std::fmax(requestedMinRadius, vehicleMinRadiusM), controlMinRadius);
  output.nativeRequest = input.nativeRequest;
  output.nativeRequest.minRadius = resolvedMinRadius;
  output.minTurningRadius = resolvedMinRadius;
  output.goalPosTolerance = param_.defaultPosTol;
  output.goalYawTolerance = param_.defaultYawTol;
  output.targetSlotKind = input.task.targetSlotKind;
  output.parkingAction = input.task.parkingAction;
  output.constraintsReady = input.task.taskValid && (input.resolvedLength > 0.0) && isRadiusValid;
}

} // namespace apa
