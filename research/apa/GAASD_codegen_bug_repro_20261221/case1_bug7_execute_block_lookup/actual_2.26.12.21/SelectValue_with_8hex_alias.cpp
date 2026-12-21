#include "SelectValue.hpp"
namespace control {
/**
 * @brief 根据布尔条件选择 a 或 b 并通过子模块输出
 */
void SelectValue::run(const Input &input, Output &output)
{
    Integer value;
        Integer chosen0;
        Integer b0;
        Integer a0;
        Boolean useA0;
    useA0 = input.useA;
    a0 = input.a;
    b0 = input.b;
    if (useA0) {
        chosen0 = a0;

    }
    else {
        chosen0 = b0;

    }
    value = chosen0;
    IdentityLeafTraits::Input pass_in;
    pass_in.value = value;
    IdentityLeafTraits::Output pass_out{};

    sub_.pass.run(pass_in, pass_out);
    output.selected = pass_out.out;

}
} // namespace control