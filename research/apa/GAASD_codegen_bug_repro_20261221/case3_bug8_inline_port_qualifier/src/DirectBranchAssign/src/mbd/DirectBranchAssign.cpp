#include "DirectBranchAssign.hpp"

namespace apa {

/**
 * @brief 在 if/else 分支内直接引用 input.* 与子模块输出字段
 * @cn_name 直连分支赋值
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG8组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void DirectBranchAssign::run(const Input& input, Output& output) {
  ScaleValueTraits::Input scaler_in;
  scaler_in.x = input.rawX;
  ScaleValueTraits::Output scaler_out;
  sub_.scaler.run(scaler_in, scaler_out);

  Integer chosen0;
  if (input.useDirectInput) {
    chosen0 = input.rawX;
  } else {
    chosen0 = scaler_out.scaled;
  }

  output.result = chosen0;
}

} // namespace apa
