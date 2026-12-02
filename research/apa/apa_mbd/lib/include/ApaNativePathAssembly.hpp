#pragma once

#include "ApaNativeCandidate.hpp"

namespace apa::planning {
namespace pathAssembly {
extern const Real kTwoPi;
extern const Real kParkingSpeed;
}

/** @brief 根据原生离散位姿与带符号里程点列装配标准 ParkingPathData */
ParkingPathData assembleNativePath(const NativeParkingSamples& candidate, const ParkingTaskData& task);

} // namespace apa::planning
