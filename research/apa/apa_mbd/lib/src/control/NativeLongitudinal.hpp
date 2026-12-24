#pragma once

#include <ApaControlFrame.hpp>
#include <ApaSupportTypes.hpp>

namespace apa::control {

using Telemetry = NativeLongitudinalFeedback;
using NativeState = ApaNativeLongitudinalState;

struct LongitudinalProposal {
  NativeState state{};  ///< 采纳提案后要提交的原版控制状态
  Real remaining = 0.0;  ///< 当前挡位段的剩余距离 (m)
  Real progress = 0.0;  ///< 当前挡位段的投影进度 (m)
  Real curvature = 0.0;  ///< 投影所在段的有符号参考曲率 (1/m)
  Real longitudinalError = 0.0;  ///< 车身前向轴的投影偏差 (m)
  Real lateralError = 0.0;  ///< 车身横向轴的投影偏差 (m)
  Real headingError = 0.0;  ///< 投影切线相对车头航向角 (rad)
  Real speed = 0.0;  ///< 提案的目标车速幅值 (m/s)
  Real acceleration = 0.0;  ///< 沿车身前向轴的有符号目标加速度 (m/s^2)
  Real throttle = 0.0;  ///< 油门踏板开度 (0~1)
  Real brake = 1.0;  ///< 制动踏板开度 (0~1)
  Boolean valid = false;  ///< 提案或结果是否有效
};

/** @brief Reject missing profile evidence, impossible motion and invalid capabilities. */
Boolean validTelemetry(const VehicleFeedbackData& feedback, const Telemetry& measured);

/** @brief Preserve same-frame replay policy without retaining external string storage. */
std::array<Real, 5> sampleValues(const Telemetry& measured);

/** @brief Propose native tracking and pedals on the MBD-admitted gear segment. */
LongitudinalProposal proposeLongitudinal(const VehicleFeedbackData& feedback,
    const ParkingPathData& path, const Telemetry& measured,
    const NativeState& history, Integer first, Integer last,
    Real speedLimit, Real speedReference);

} // namespace apa::control
