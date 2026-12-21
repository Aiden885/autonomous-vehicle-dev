#include "DirectBranchAssign.hpp"
namespace control {
/**
 * @brief 在 if/else 分支内直接引用 input.* 与子模块输出字段
 */
void DirectBranchAssign::run(const Input &input, Output &output)
{
    Integer chosen0;
        Integer x;
    x = input.rawX;
    ScaleValueTraits::Input scaler_in;
    scaler_in.x = x;
    ScaleValueTraits::Output scaler_out{};

    sub_.scaler.run(scaler_in, scaler_out);
    if (input.useDirectInput) {
        chosen0 = rawX;

    }
    else {
        chosen0 = scaled;

    }
    output.result = chosen0;

}
} // namespace control