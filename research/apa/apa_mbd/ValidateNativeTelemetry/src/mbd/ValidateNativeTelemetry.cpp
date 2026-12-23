#include "ValidateNativeTelemetry.hpp"

namespace apa {

/**
 * @brief 执行原生遥测契约有效性核验
 * @cn_name 核验原生遥测
 * @type element
 * @tag_level0 应用模块库
 * @tag_level1 APA包
 * @tag_level2 跟踪控制组
 * @version 2.0.0
 * @date 2026-12-21
 * @author 赵煜坤
 */
void ValidateNativeTelemetry::run(const Input& input, Output& output) {
  /** @brief 仅核验随当前反馈到达的原生遥测标识、帧号、场景版本与周期 */
  output = {};
  const auto& measured = input.feedback.native;
  output.nativePresent = measured.present;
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
    Boolean cycleValid0 = false;
    if (finiteCycle0) {
      const Real cycleUpperBound0 = 0.02 + 1.e-9;
      cycleValid0 = measured.cycleTime <= cycleUpperBound0;
    }
    const Boolean identityValid0 = profileBounded0 && frameValid0;
    const Boolean sampleValid0 = identityValid0 && sceneMatches0;
    output.telemetryValid = sampleValid0 && cycleValid0;
  }
}

} // namespace apa
