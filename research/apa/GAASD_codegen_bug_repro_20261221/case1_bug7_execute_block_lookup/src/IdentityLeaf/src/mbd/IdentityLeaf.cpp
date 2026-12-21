#include "IdentityLeaf.hpp"

namespace apa {

/**
 * @brief 透传输入整数
 * @cn_name 透传元件
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG7组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void IdentityLeaf::run(const Input& input, Output& output) {
  output.out = input.value;
}

} // namespace apa
