#pragma once

#include "ApaControl.hpp"
#include <limits>
#include <string_view>

namespace apa::control {

/** @brief Measured same-frame feedback for an explicitly identified 1112 vehicle. */
struct NativeLongitudinalFeedback {
  std::string_view vehicleProfileId;     ///< Must match the vendored calibration.
  Real motionSpeed = std::numeric_limits<Real>::quiet_NaN(); ///< Nonnegative 3D speed (m/s).
  Real longitudinalAcceleration = std::numeric_limits<Real>::quiet_NaN(); ///< Forward-axis acceleration (m/s^2).
  Real gravityAlongVehicle = std::numeric_limits<Real>::quiet_NaN(); ///< Projected road gravity (m/s^2).
  Real cycleTime = 0.0;                 ///< Accepted physics-frame interval (s).
  Real maxAbsAcceleration = 0.0;         ///< Verified positive task acceleration limit (m/s^2).
};

/** @brief Admit one fresh control frame before committing steering or native pedal state. */
void runControlFrame(const ApaControlTraits::Input& input, const ApaControlTraits::Param& param,
    ApaControlTraits::State& state, const NativeLongitudinalFeedback* measured,
    ApaControlTraits::Output& output);

/** @brief Use native longitudinal and pedal control with verified same-frame feedback. */
void runControlWithNativeLongitudinal(ApaControl& control,
    const ApaControlTraits::Input& input, const NativeLongitudinalFeedback& feedback,
    ApaControlTraits::Output& output);

} // namespace apa::control
