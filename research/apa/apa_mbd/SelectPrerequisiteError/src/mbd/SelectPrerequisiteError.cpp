#include "SelectPrerequisiteError.hpp"

namespace apa {

/**
 * @brief 选择路径结构与扫掠防撞前置故障码
 * @cn_name 筛选前置故障
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 筛选组
 * @version 2.0.0
 * @date 2026-12-24
 * @author 赵煜坤
 */
void SelectPrerequisiteError::run(const Input& input, Output& output) {
  /** @brief 结构故障优先于扫掠故障，两者均通过返回 0 */
  output.prerequisiteError = !input.structureValid ? input.structureErrorCode : (!input.sweepCollisionFree ? input.sweepErrorCode : 0);
}

} // namespace apa
