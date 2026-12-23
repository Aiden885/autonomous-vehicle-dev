#include "ComputeRoadGravityProjection.hpp"

namespace apa {

/**
 * @brief 计算沿车体航向投影的道路重力分量并汇总样本匹配标志
 * @cn_name 计算坡度重力投影
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void ComputeRoadGravityProjection::run(const Input& input, Output& output) {
  /** @brief 仅在原生样本存在时校核重力幅值并投影，保持原实现即使遥测未通过仍输出合法投影的语义 */
  output = {};
  const auto& measured = input.feedback.native;
  ControlFramePreparationData prepared;
  prepared.nativePresent = input.nativePresent;
  if (input.nativePresent) {
    const Real yaw0 = input.feedback.vehicleYaw;
    const Real gravityX0 = measured.roadGravityX;
    const Real gravityY0 = measured.roadGravityY;
    const Boolean finiteYaw0 = std::isfinite(yaw0);
    const Boolean finiteGravityX0 = std::isfinite(gravityX0);
    const Boolean finiteGravityY0 = std::isfinite(gravityY0);
    const Boolean finiteGravity0 = finiteGravityX0 && finiteGravityY0;
    const Boolean finiteProjection0 = finiteGravity0 && finiteYaw0;
    Boolean gravityValid0 = false;
    if (finiteProjection0) {
      const Real gravityMagnitude0 = std::hypot(gravityX0, gravityY0);
      gravityValid0 = gravityMagnitude0 <= 9.80665;
      if (gravityValid0) {
        const Real cosYaw0 = std::cos(yaw0);
        const Real sinYaw0 = std::sin(yaw0);
        const Real longitudinalX0 = gravityX0 * cosYaw0;
        const Real longitudinalY0 = gravityY0 * sinYaw0;
        const Real gravityAlongHeading0 = longitudinalX0 + longitudinalY0;
        prepared.roadGravityAlongHeading = gravityAlongHeading0;
      }
    }
    prepared.sampleMatches = input.telemetryValid && gravityValid0;
  }
  output.prepared = prepared;
}

} // namespace apa
