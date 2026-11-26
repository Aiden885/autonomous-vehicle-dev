#pragma once

#include "FuncModule.hpp"

namespace apa {

/** @brief Origin of the published MBD path. */
enum class PlanningCandidateSource { None, NativeGeometry, NativeSearch, RecoveryPrefix };

/** @brief Native details are distinct from the MBD planning error code. */
struct ApaPlanningDiagnostics {
  PlanningCandidateSource source = PlanningCandidateSource::None;  ///< 候选路径来源
  Integer nativePlannerCase = 0;  ///< 原版最终规划分支编号
  Integer nativeGeometryFault = 0;  ///< 原版几何规划错误码 (0: 无错误)
  Integer nativeFault = 0;  ///< 原版规划故障码 (0: 无故障)
  Integer nativeSearchFault = 0; ///< Per-search detail for park-in fallback; park-out exposes nativeFault.
  Boolean nativeSearchAttempted = false;  ///< 是否尝试原版搜索回退
};

} // namespace apa
