#pragma once

#include "ApaControl.hpp"

namespace apa::control {

using Telemetry = ApaControl::NativeLongitudinalFeedback;
using NativeState = ApaControl::State::NativeLongitudinal;

struct LongitudinalProposal {
  NativeState state{};
  Real remaining = 0.0;
  Real progress = 0.0;
  Real speed = 0.0;
  Real acceleration = 0.0;
  Real throttle = 0.0;
  Real brake = 1.0;
  Boolean valid = false;
};

/** @brief Reject missing profile evidence, impossible motion and invalid capabilities. */
Boolean validTelemetry(const VehicleFeedbackData& feedback, const Telemetry& measured);

/** @brief Preserve same-frame replay policy without retaining external string storage. */
std::array<Real, 5> sampleValues(const Telemetry& measured);

/** @brief Propose native tracking and pedals on the MBD-admitted gear segment. */
LongitudinalProposal proposeLongitudinal(const ApaControl::Input& input, const Telemetry& measured,
    const NativeState& history, Integer first, Integer nearest, Integer last,
    Real speedLimit, Real speedReference);

} // namespace apa::control
