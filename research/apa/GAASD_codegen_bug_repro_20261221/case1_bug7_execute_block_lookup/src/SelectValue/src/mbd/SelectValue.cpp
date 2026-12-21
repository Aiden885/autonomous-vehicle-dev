#include "SelectValue.hpp"

namespace apa {

/**
 * @brief 根据布尔条件选择 a 或 b 并通过子模块输出
 * @cn_name 条件选择
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG7组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void SelectValue::run(const Input& input, Output& output) {
  const Boolean useA0 = input.useA;
  const Integer a0 = input.a;
  const Integer b0 = input.b;
  Integer chosen0;
  if (useA0) {
    chosen0 = a0;
  } else {
    chosen0 = b0;
  }

  IdentityLeafTraits::Input pass_in;
  pass_in.value = chosen0;
  IdentityLeafTraits::Output pass_out;
  sub_.pass.run(pass_in, pass_out);

  output.selected = pass_out.out;
}

} // namespace apa
