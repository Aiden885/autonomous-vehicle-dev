#include "BuildPlanResult.hpp"

namespace apa {

/**
 * @brief 还原世界坐标并生成规划诊断
 * @cn_name 组装规划结果
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 结果组
 * @version 2.0.0
 * @date 2026-12-18
 * @author 赵煜坤
 */
void BuildPlanResult::run(const Input& input, Output& output) {
  /** @brief 在上游错误与使能门控下将局部轨迹还原至世界坐标系 */
  TransformPathToWorldTraits::Input transformPath_in;
  transformPath_in.localPath = input.localPath;
  transformPath_in.task = input.task;
  transformPath_in.errorCode = input.errorCode;
  transformPath_in.enabled = input.enabled;
  TransformPathToWorldTraits::Output transformPath_out;
  sub_.transformPath.run(transformPath_in, transformPath_out);

  /** @brief 在使能开关下装配原生规划分支来源与故障明细 */
  AssemblePlanningDiagnosticsTraits::Input assembleDiagnostics_in;
  assembleDiagnostics_in.nativeResult = input.nativeResult;
  assembleDiagnostics_in.resultValid = transformPath_out.resultValid;
  assembleDiagnostics_in.enabled = input.enabled;
  AssemblePlanningDiagnosticsTraits::Output assembleDiagnostics_out;
  sub_.assembleDiagnostics.run(assembleDiagnostics_in, assembleDiagnostics_out);

  output.finalPath = transformPath_out.finalPath;
  output.resultValid = transformPath_out.resultValid;
  output.diagnostics = assembleDiagnostics_out.diagnostics;
  output.errorCode = transformPath_out.errorCode;
}

} // namespace apa
