#pragma once

#include "ApaControl.hpp"

namespace apa::control {

/** @brief 基于已校验的同帧反馈执行 1112 原生纵向与踏板控制 */
void runControlWithNativeLongitudinal(ApaControl& control,
    const ApaControlTraits::Input& input, const NativeLongitudinalFeedback& feedback,
    ApaControlTraits::Output& output);

} // namespace apa::control
