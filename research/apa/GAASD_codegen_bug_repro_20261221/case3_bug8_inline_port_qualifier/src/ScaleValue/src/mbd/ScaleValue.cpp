#include "ScaleValue.hpp"

namespace apa {

/**
 * @brief 将输入乘以 2
 * @cn_name 倍增计算
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG8组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void ScaleValue::run(const Input& input, Output& output) {
  output.scaled = input.x * 2;
}

} // namespace apa
