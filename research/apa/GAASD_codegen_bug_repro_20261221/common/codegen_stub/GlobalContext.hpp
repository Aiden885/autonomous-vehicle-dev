#pragma once

#include "FuncModule.hpp"

namespace control {

/**
 * @brief 工程级全局参数集合。
 */
struct GlobalParams {
};

/**
 * @brief 工程级全局运行状态集合。
 */
struct GlobalStates {
};

namespace global {

extern GlobalParams params;
extern GlobalStates states;

} // namespace global

} // namespace control
