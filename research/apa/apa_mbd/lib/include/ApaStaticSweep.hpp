#pragma once

#include "ApaSupportTypes.hpp"

namespace apa::staticSweep {

struct Pose {
  Real x;  ///< 后轴中心 X (m)
  Real y;  ///< 后轴中心 Y (m)
  Real yaw;  ///< 车身航向 (rad)
};
struct Point {
  Real x;  ///< 平面点 X (m)
  Real y;  ///< 平面点 Y (m)
};

// 源于 1112 车辆标定参数的后轴参考切角八边形外廓（前切角 0.38/0.24 m，后切角 0.24/0.22 m）。
struct Footprint {
  Real front = 3.65801;  ///< 后轴中心到车身前缘的距离 (m)
  Real rear = 0.85551;  ///< 后轴中心到车身后缘的距离 (m)
  Real halfWidth = 2.00681 / 2.0;  ///< 车身半宽 (m)
  Real margin = 0.04;  ///< 与 1112 APA_PARKIN_PHYSICAL_MARGIN_M 对齐的车身物理安全裕量 (m)
};

/** @brief 校验坐标是否为区间 [-1e6, 1e6] 内的有限实数 */
Boolean validCoordinate(Real value);

/** @brief 校验环境边界线与障碍物点计数及坐标合法性 */
Boolean validScene(const EnvironmentObstacleData& env);

/** @brief 校验位姿坐标及有限范围航向角合法性 */
Boolean validPose(const Pose& p);

/** @brief 将世界坐标点 (x, y) 转换至位姿 p 的局部坐标系 */
Point localPoint(const Pose& p, Real cosYaw, Real sinYaw, Real x, Real y);

/** @brief 按区间 [lower, upper] 裁剪一维线段参数区间 [lo, hi] */
Boolean clipAxis(Real origin, Real delta, Real lower, Real upper, Real& lo, Real& hi);

/** @brief 计算单点最小安全净距，发生边界线碰撞时返回 0 */
Real poseClearance(const EnvironmentObstacleData& env, const Pose& p, const Footprint& f);

/** @brief 从 ParkingPathData 轨迹中提取第 i 个采样点的位姿 */
Pose pathPose(const ParkingPathData& path, Integer i);

/** @brief 沿路径保守计算最小静态扫掠安全净距 */
Real pathClearance(const EnvironmentObstacleData& scene, const ParkingPathData& path,
    Integer first, const Footprint& f);

} // namespace apa::staticSweep
