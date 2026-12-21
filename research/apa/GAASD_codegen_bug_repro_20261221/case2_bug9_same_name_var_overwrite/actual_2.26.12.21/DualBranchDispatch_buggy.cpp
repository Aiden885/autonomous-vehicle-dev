#include "DualBranchDispatch.hpp"
namespace control {
/**
 * @brief 双分支独立使能分发（无 if/else，独立于 BUG-7 与 BUG-8）
 */
void DualBranchDispatch::run(const Input &input, Output &output)
{
    const int const_1 = 0;  // 常量 0
        const bool const_2 = false;  // 常量 false
        const int const_3 = 0;  // 常量 0
        const bool const_4 = false;  // 常量 false
    Boolean enabled;
        Integer value;
        Boolean bEnabled0;
        Boolean aEnabled0;
        bool cg_value_1;
        bool cg_value_2;
        bool cg_value_3;
        bool cg_value_4;
    cg_value_1 = input.valA > const_1;
    cg_value_2 = input.valB > const_3;
    value = input.valA;
    value = input.valB;
    cg_value_3 = (input.runA ? cg_value_1 : const_2);
    cg_value_4 = (input.runB ? cg_value_2 : const_4);
    aEnabled0 = cg_value_3;
    bEnabled0 = cg_value_4;
    enabled = aEnabled0;
    enabled = bEnabled0;
    BranchWorkerATraits::Input workerA_in;
    workerA_in.enabled = enabled;
    workerA_in.value = value;
    BranchWorkerATraits::Output workerA_out{};

    sub_.workerA.run(workerA_in, workerA_out);
    BranchWorkerBTraits::Input workerB_in;
    workerB_in.enabled = enabled;
    workerB_in.value = value;
    BranchWorkerBTraits::Output workerB_out{};

    sub_.workerB.run(workerB_in, workerB_out);
    output.outA = workerA_out.result;
    output.outB = workerB_out.result;

}
} // namespace control