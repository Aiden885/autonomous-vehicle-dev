#pragma once

#include "ApaControl.hpp"
#include "ApaControlFrame.hpp"

namespace apa::control {

/** @brief Inject native telemetry into the same three-stage control path for vendor comparisons. */
void runControlWithNativeLongitudinal(ApaControl& control, const ApaControl::Input& input,
    const NativeLongitudinalFeedback& telemetry, ApaControl::Output& output);

} // namespace apa::control
