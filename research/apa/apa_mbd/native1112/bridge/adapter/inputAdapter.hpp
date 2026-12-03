#pragma once

#include "ApaRuntimeHost.hpp"

#include <limits>
#include <string>

namespace pangu::modules { class ApaInput; }

namespace apa::bridge1112 {

/** @brief Same-frame measurements not carried by the stock ApaInput schema. */
struct MeasuredFeedback {
  std::uint64_t FrameId = 0;  ///< Full CARLA frame identifier.
  Real YawRate = std::numeric_limits<Real>::quiet_NaN();     ///< Measured yaw rate (rad/s).
  Real SteerAngle = std::numeric_limits<Real>::quiet_NaN();  ///< Measured front-wheel angle (rad).
};

/** @brief Per-consumer history of physically stopped simulation frames. */
class StandstillHistory {
  friend bool adaptInput(const pangu::modules::ApaInput&, const MeasuredFeedback&,
      StandstillHistory&, runtime::ApaRuntimeHost::Input&, std::string&);

  void observe(const pangu::modules::ApaInput& source, Real speedLimit,
      VehicleFeedbackData& feedback);

  std::string sessionId_;
  std::uint64_t taskId_ = 0;
  std::uint64_t frameId_ = 0;
  Real timestamp_ = 0.0;
  Real cycleTime_ = 0.0;
  Real stoppedSince_ = 0.0;
  bool stopped_ = false;
};

/**
 * @brief Projects an externally assembled 1112 snapshot into the typed system.
 * @en_name adaptInput
 * @cn_name 原版输入转换
 * @type module
 * @param source Assembled input from the stock input contract.
 * @param measured Extra measurements for the same CARLA frame.
 * @param history Keep one per stream across calls; cleared on rejection.
 * @param output Fully converted input on success; cleared and invalid on failure.
 * @param error Empty on success; reason on failure.
 * @retval true Valid tracking or disabled snapshot.
 * @retval false Missing, invalid or unsupported input.
 * @granularity composite
 * @tag_level1 apa
 * @tag_level2 bridge
 * @version 1.0
 * @date 2026-11-25
 */
[[nodiscard, gnu::visibility("default")]] bool adaptInput(const pangu::modules::ApaInput& source,
    const MeasuredFeedback& measured, StandstillHistory& history,
    runtime::ApaRuntimeHost::Input& output, std::string& error);

} // namespace apa::bridge1112
