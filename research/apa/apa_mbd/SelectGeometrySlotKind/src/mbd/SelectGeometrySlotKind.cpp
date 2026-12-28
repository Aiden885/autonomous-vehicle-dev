#include "SelectGeometrySlotKind.hpp"

namespace apa {

/**
 * @brief 选择传入几何生成模块的车位类别编号
 * @cn_name 选择几何车位
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void SelectGeometrySlotKind::run(const Input& input, Output& output) {
  /** @brief 泊入使能透传车位类别，否则传 0 触发非法动作拦截 */
  output.geometrySlotKind = input.parkIn ? input.slotKind : 0;
}

} // namespace apa
