#pragma once

#include "FuncModule.hpp"

namespace apa {

/** @brief Origin of the published MBD path. */
enum class PlanningCandidateSource { None, NativeGeometry, NativeSearch, RecoveryPrefix };

/** @brief Native details are distinct from the MBD planning error code. */
struct ApaPlanningDiagnostics {
  PlanningCandidateSource source = PlanningCandidateSource::None;
  Integer nativePlannerCase = 0;
  Integer nativeGeometryFault = 0;
  Integer nativeFault = 0;
  Integer nativeSearchFault = 0; ///< Per-search detail for park-in fallback; park-out exposes nativeFault.
  Boolean nativeSearchAttempted = false;
};

} // namespace apa
