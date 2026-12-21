#include "DualBranchDispatch.hpp"

namespace apa {

/**
 * @brief 双分支独立使能分发（无 if/else，独立于 BUG-7 与 BUG-8）
 * @cn_name 双分支分发
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 复现包
 * @tag_level2 BUG9组
 * @version 1.0.0
 * @date 2026-12-21
 * @author GAASD复现
 */
void DualBranchDispatch::run(const Input& input, Output& output) {
  const Boolean aEnabled0 = input.runA && (input.valA > 0);
  const Boolean bEnabled0 = input.runB && (input.valB > 0);

  BranchWorkerATraits::Input workerA_in;
  workerA_in.enabled = aEnabled0;
  workerA_in.value = input.valA;
  BranchWorkerATraits::Output workerA_out;
  sub_.workerA.run(workerA_in, workerA_out);

  BranchWorkerBTraits::Input workerB_in;
  workerB_in.enabled = bEnabled0;
  workerB_in.value = input.valB;
  BranchWorkerBTraits::Output workerB_out;
  sub_.workerB.run(workerB_in, workerB_out);

  output.outA = workerA_out.result;
  output.outB = workerB_out.result;
}

} // namespace apa
