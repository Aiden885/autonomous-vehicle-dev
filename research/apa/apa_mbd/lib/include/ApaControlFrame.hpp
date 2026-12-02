#pragma once

#include "FuncModule.hpp"
#include <limits>
#include <string_view>

namespace apa::control {

/** @brief 显式标识的 1112 车辆同帧实测反馈输入 */
struct NativeLongitudinalFeedback {
  std::string_view vehicleProfileId;     ///< 须与内置 1112 车辆标定配置标识一致
  Real motionSpeed = std::numeric_limits<Real>::quiet_NaN(); ///< 非负三维合速度 (m/s)
  Real longitudinalAcceleration = std::numeric_limits<Real>::quiet_NaN(); ///< 车体前向轴纵向加速度 (m/s^2)
  Real gravityAlongVehicle = std::numeric_limits<Real>::quiet_NaN(); ///< 沿车身轴线投影的道路重力加速度 (m/s^2)
  Real cycleTime = 0.0;                 ///< 已接纳的物理帧步长周期 (s)
  Real maxAbsAcceleration = 0.0;         ///< 来自已验证标定表的纵向加速度正向限幅 (m/s^2)
};

/** @brief 在提交转向或原生踏板状态前核验并接纳单步最新控制帧 */
template <typename Traits>
void runControlFrame(const typename Traits::Input& input, const typename Traits::Param& param,
    typename Traits::State& state, const NativeLongitudinalFeedback* measured,
    typename Traits::Output& output);

} // namespace apa::control
