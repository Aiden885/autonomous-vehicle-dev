#include "ApaControl.hpp"
#include "ApaControlSupport.hpp"
#include <algorithm>
#include <cmath>

namespace apa {

/**
 * @brief Native live or offline static safety, stopped gear change and path following.
 * @cn_name 安全运动控制与执行元件
 * @type element
 * @tag_level0 自动泊车库
 * @tag_level1 控制包
 * @tag_level2 跟踪控制组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaControl::run(const Input& input, Output& output) {
  const auto& measured = input.feedback.native;
  if (measured.present) {
    const auto end = std::find(measured.vehicleProfileId.begin(), measured.vehicleProfileId.end(), '\0');
    const auto length = static_cast<std::size_t>(end - measured.vehicleProfileId.begin());
    const auto yaw = input.feedback.vehicleYaw;
    const Boolean physicalFrameMatches = input.resetTaskState ||
        measured.frameId > state_.lastTypedNativeFrameId ||
        (measured.frameId == state_.lastTypedNativeFrameId &&
         input.feedback.timestamp == state_.lastTimestamp);
    const Boolean sampleMatches = measured.frameId != 0 && physicalFrameMatches &&
        end != measured.vehicleProfileId.end() &&
        (!input.environment.liveScene.present || input.environment.liveScene.version == measured.frameId) &&
        std::hypot(measured.roadGravityX, measured.roadGravityY) <= 9.80665 &&
        measured.cycleTime <= 0.02 + 1.e-9;
    const control::NativeLongitudinalFeedback native{
        sampleMatches ? std::string_view(measured.vehicleProfileId.data(), length) : std::string_view{},
        measured.motionSpeed, measured.longitudinalAcceleration,
        measured.roadGravityX * std::cos(yaw) + measured.roadGravityY * std::sin(yaw),
        measured.cycleTime, measured.maxAbsAcceleration};
    control::runControlFrame(input, param_, state_, &native, output);
  } else {
    control::runControlFrame(input, param_, state_, nullptr, output);
  }
}

} // namespace apa
