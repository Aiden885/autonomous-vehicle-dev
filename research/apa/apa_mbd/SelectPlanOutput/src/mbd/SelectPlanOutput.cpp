#include "SelectPlanOutput.hpp"

namespace apa {

/**
 * @brief 选择恢复、评估或装配路径并保留规划状态与错误语义
 * @cn_name 规划结果选择
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 规划总控组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void SelectPlanOutput::run(const Input& input, Output& output) {
  /** @brief 请求恢复时直接使用恢复结果；否则选择评估路径或装配失败结果。 */
  const Boolean recoveryRequested0 = input.recoveryRequested;
  const Boolean resultValid0 = input.resultValid;
  Integer selectedError0;
  Boolean selectedSuccess0;
  if (recoveryRequested0) {
    output.plannedPath = input.recoveryPath;
    selectedError0 = input.recoveryError;
    selectedSuccess0 = input.recoveryReady;
  } else {
    if (resultValid0) {
      output.plannedPath = input.evaluatedPath;
      selectedError0 = input.evaluateError;
      selectedSuccess0 = input.regularSuccess;
    } else {
      output.plannedPath = input.finalPath;
      selectedError0 = input.buildError;
      selectedSuccess0 = false;
    }
  }

  /** @brief 停用只屏蔽成功和诊断码，所选路径保持原样。 */
  const Boolean enabled0 = input.enabled;
  const Boolean planningSuccess0 = enabled0 && selectedSuccess0;
  output.planningSuccess = planningSuccess0;
  if (enabled0) {
    output.errorCode = selectedError0;
  } else {
    output.errorCode = 0;
  }
}

} // namespace apa
