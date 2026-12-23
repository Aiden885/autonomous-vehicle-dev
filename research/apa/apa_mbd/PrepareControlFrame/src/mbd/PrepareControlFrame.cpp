#include "PrepareControlFrame.hpp"

namespace apa {

/**
 * @brief 核验物理反馈契约并计算沿车体方向的道路重力分量
 * @cn_name 准备控制帧
 * @type component
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void PrepareControlFrame::run(const Input& input, Output& output) {
  /** @brief 核验原生执行反馈标识、帧号、场景版本与物理步长 */
  ValidateNativeTelemetryTraits::Input validateTelemetry_in;
  validateTelemetry_in.feedback = input.feedback;
  validateTelemetry_in.environment = input.environment;
  ValidateNativeTelemetryTraits::Output validateTelemetry_out;
  sub_.validateTelemetry.run(validateTelemetry_in, validateTelemetry_out);

  /** @brief 校核道路重力幅值并投影至车体航向，汇总样本匹配标志 */
  ComputeRoadGravityProjectionTraits::Input projectGravity_in;
  projectGravity_in.feedback = input.feedback;
  projectGravity_in.nativePresent = validateTelemetry_out.nativePresent;
  projectGravity_in.telemetryValid = validateTelemetry_out.telemetryValid;
  ComputeRoadGravityProjectionTraits::Output projectGravity_out;
  sub_.projectGravity.run(projectGravity_in, projectGravity_out);

  output.prepared = projectGravity_out.prepared;
}

} // namespace apa
