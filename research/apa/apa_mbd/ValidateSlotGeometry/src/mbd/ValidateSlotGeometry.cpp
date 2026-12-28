#include "ValidateSlotGeometry.hpp"

namespace apa {

/**
 * @brief 计算车位深度开度并验证是否满足泊车入位尺寸下界
 * @cn_name 校验车位尺寸
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 解析组
 * @version 2.0.0
 * @date 2026-11-20
 * @author 赵煜坤
 */
void ValidateSlotGeometry::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  // 从角点计算相邻边长，并按短边=开度、长边=长度归一化（兼容平行与斜列车位边序）
  const Real dx12 = input.task.slotPoint2X - input.task.slotPoint1X;
  const Real dy12 = input.task.slotPoint2Y - input.task.slotPoint1Y;
  const Real edge12 = std::sqrt(dx12 * dx12 + dy12 * dy12);

  const Real dx23 = input.task.slotPoint3X - input.task.slotPoint2X;
  const Real dy23 = input.task.slotPoint3Y - input.task.slotPoint2Y;
  const Real edge23 = std::sqrt(dx23 * dx23 + dy23 * dy23);

  const Real widthCalculated = (edge12 <= edge23) ? edge12 : edge23;
  const Real lengthCalculated = (edge12 >= edge23) ? edge12 : edge23;

  const Real finalWidth = (widthCalculated > 0.5) ? widthCalculated : input.task.slotWidth;
  const Real finalLength = (lengthCalculated > 0.5) ? lengthCalculated : input.task.slotLength;

  const Boolean isSizeSufficient = (finalLength >= param_.minLength) && (finalWidth >= param_.minWidth);

  output.resolvedLength = finalLength;
  output.resolvedWidth = finalWidth;
  output.isGeometryValid = isSizeSufficient;
  output.slotErrorCode = isSizeSufficient ? 0 : 11;
}

} // namespace apa
