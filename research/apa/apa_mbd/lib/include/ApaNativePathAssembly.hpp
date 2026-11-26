#pragma once

#include "ApaNativeCandidate.hpp"

namespace apa::planning {
namespace pathAssembly {
extern const Real kTwoPi;
extern const Real kParkingSpeed;
}

/** @brief Assembles a typed ParkingPathData from native discrete pose and odo samples. */
ParkingPathData assembleNativePath(const NativeParkingSamples& candidate, const ParkingTaskData& task);

} // namespace apa::planning
