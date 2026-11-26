#include "DiscretizeParkingPath.hpp"
#include "ApaNativePathAssembly.hpp"

namespace apa {

/**
 * @brief 装配原生离散结果并保留有符号区间里程；不重复采样
 * @cn_name 路径离散装配
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 路径规划
 * @tag_level2 候选生成
 * @version 1.0
 * @date 2026-11-24
 * @author aide
 */
void DiscretizeParkingPath::run(const Input& input, Output& output) {
  output = {};
  output.resolvedResult = input.nativeResult;
  if (input.fallbackInvalidSlot) {
    output.resolvedResult.invalidSlot = true;
  }
  output.discretePath = planning::assembleNativePath(output.resolvedResult.path, input.task);
  output.discretizationSuccess = output.discretePath.planOk;
  output.invalidSlot = output.resolvedResult.invalidSlot;
  output.gateFault = output.resolvedResult.gateFault;
  output.errorCode = planning::candidateError(output.resolvedResult, output.discretizationSuccess);
}

} // namespace apa
