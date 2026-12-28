#include "DiscretizeParkingPath.hpp"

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
    NativeParkingResult resolvedResult0{};
    if (input.slotKind == 1) {
      resolvedResult0 = input.vtResult;
    } else if (input.slotKind == 2) {
      resolvedResult0 = input.htResult;
    } else if (input.slotKind == 3) {
      resolvedResult0 = input.dthResult;
    } else if (input.slotKind == 4) {
      resolvedResult0 = input.vhResult;
    } else {
      resolvedResult0.invalidSlot = true;
    }
    const ParkingPathData discretePath0 = planning::assembleNativePath(resolvedResult0.path, input.task);
    const Boolean discretizationSuccess0 = discretePath0.planOk;
    const Integer errorCode0 = planning::candidateError(resolvedResult0, discretizationSuccess0);
    output.resolvedResult = resolvedResult0;
    output.discretePath = discretePath0;
    output.discretizationSuccess = discretizationSuccess0;
    output.invalidSlot = resolvedResult0.invalidSlot;
    output.gateFault = resolvedResult0.gateFault;
    output.errorCode = errorCode0;
  }
}

} // namespace apa
