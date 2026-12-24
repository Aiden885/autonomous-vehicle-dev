#pragma once

#include "ApaSupportTypes.hpp"

namespace apa {

/** @brief 1112 原生分支诊断明细，与 MBD 规划错误码相互独立 */
struct ApaPlanningDiagnostics {
  Integer source = 0;  ///< 候选路径来源 (0:无, 1:原生几何, 2:原生搜索, 3:恢复前缀)
  Integer nativePlannerCase = 0;  ///< 原版最终规划分支编号
  Integer nativeGeometryFault = 0;  ///< 原版几何规划错误码 (0: 无错误)
  Integer nativeFault = 0;  ///< 原版规划故障码 (0: 无故障)
  Integer nativeSearchFault = 0; ///< 泊入搜索回退的细化故障码；泊出分支通过 nativeFault 体现
  Boolean nativeSearchAttempted = false;  ///< 是否尝试原版搜索回退
};

} // namespace apa
