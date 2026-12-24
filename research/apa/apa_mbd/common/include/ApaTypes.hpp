#pragma once

#include "FuncModule.hpp"
#include <ApaSupportTypes.hpp>
#include <ApaPlanningDiagnostics.hpp>

namespace apa {

/** @brief 决策模块跨周期同帧缓存输出 */
struct ApaDecisionOutputCache {
  Boolean allowPlanning = false;          ///< 本周期规划允许标志
  DecisionContextData context{};          ///< 决策状态机上下文
  ParkingPathData acceptedPath{};         ///< 接纳并确认有效的执行路径
  Integer errorCode = 0;                  ///< 决策错误诊断码
};

} // namespace apa
