#include "DiscretizeParkingPath.hpp"
#include "ApaNativePathAssembly.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

/**
 * @brief 按车位类型选择原生结果并装配点列，保留有符号区间里程
 * @cn_name 离散泊车路径
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 候选生成组
 * @version 2.0.0
 * @date 2026-11-24
 * @author 赵煜坤
 */
void DiscretizeParkingPath::run(const Input& input, Output& output) {
  output = {};
  if (input.geometryEnabled) {
    /** @brief 仅接纳当前车位分支的完整结果，包括原生诊断信息 */
    if (input.slotKind == 1) {
      output.resolvedResult = input.vtResult;
    } else if (input.slotKind == 2) {
      output.resolvedResult = input.htResult;
    } else if (input.slotKind == 3) {
      output.resolvedResult = input.dthResult;
    } else if (input.slotKind == 4) {
      output.resolvedResult = input.vhResult;
    } else {
      output.resolvedResult.invalidSlot = true;
    }
    output.discretePath = planning::assembleNativePath(output.resolvedResult.path, input.task);
    output.discretizationSuccess = output.discretePath.planOk;
    output.invalidSlot = output.resolvedResult.invalidSlot;
    output.gateFault = output.resolvedResult.gateFault;
    output.errorCode = planning::candidateError(output.resolvedResult, output.discretizationSuccess);
  }
}

} // namespace apa
