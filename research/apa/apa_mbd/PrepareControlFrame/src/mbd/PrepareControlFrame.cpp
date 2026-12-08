#include "PrepareControlFrame.hpp"

namespace apa {

/**
 * @brief 核验物理反馈契约并计算沿车体方向的道路重力分量
 * @cn_name 控制帧准备
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-08
 * @author 赵煜坤
 */
void PrepareControlFrame::run(const Input& input, Output& output) {
  /** @brief 仅检验随反馈到达的原生物理样本，不访问跨帧状态 */
  const auto& measured = input.feedback.native;
  ControlFramePreparationData prepared;
  prepared.nativePresent = measured.present;
  if (measured.present) {
    const Integer profileCapacity0 = 65;
    Integer profileLength0 = 0;
    while (profileLength0 < profileCapacity0 && measured.vehicleProfileId[profileLength0] != '\0') {
      ++profileLength0;
    }
    const Boolean profileBounded0 = profileLength0 < profileCapacity0;
    const Boolean frameValid0 = measured.frameId != 0;
    const Boolean sceneAbsent0 = !input.environment.liveScene.present;
    const Boolean sceneFrameMatches0 = input.environment.liveScene.version == measured.frameId;
    const Boolean sceneMatches0 = sceneAbsent0 || sceneFrameMatches0;
    const Boolean finiteCycle0 = std::isfinite(measured.cycleTime);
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
    Boolean cycleValid0 = false;
    if (finiteCycle0) {
      const Real cycleUpperBound0 = 0.02 + 1.e-9;
      cycleValid0 = measured.cycleTime <= cycleUpperBound0;
    }
    const Boolean identityValid0 = profileBounded0 && frameValid0;
    const Boolean geometryValid0 = sceneMatches0 && gravityValid0;
    const Boolean sampleGeometryValid0 = identityValid0 && geometryValid0;
    const Boolean sampleMatches0 = sampleGeometryValid0 && cycleValid0;
    prepared.sampleMatches = sampleMatches0;
  }
  output.prepared = prepared;
}

} // namespace apa
