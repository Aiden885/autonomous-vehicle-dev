#include "AssemblePlanningDiagnostics.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

/**
 * @brief 根据原生规划结果与有效标志装配诊断来源和故障明细
 * @cn_name 生成规划诊断
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 结果组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void AssemblePlanningDiagnostics::run(const Input& input, Output& output) {
  output = {};
  if (!input.enabled) {
    return;
  }
  output.diagnostics.nativePlannerCase = input.nativeResult.plannerCase;
  output.diagnostics.nativeGeometryFault = input.nativeResult.geometryFault;
  output.diagnostics.nativeFault = input.nativeResult.nativeFault;
  output.diagnostics.nativeSearchFault = input.nativeResult.searchFault;
  output.diagnostics.nativeSearchAttempted = input.nativeResult.searchAttempted;
  if (input.resultValid) {
    if (input.nativeResult.source == planning::kNativeGeometry) {
      output.diagnostics.source = 1;
    } else if (input.nativeResult.source == planning::kNativeSearch) {
      output.diagnostics.source = 2;
    }
  }
}

} // namespace apa
