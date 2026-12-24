#pragma once

#include "ApaSupportTypes.hpp"
#include <array>
#include <cstdint>

namespace apa {

/** @brief 含目标坐标系几何约束与同帧世界坐标系车辆反馈的原生规划请求 */
struct NativeParkingRequest {
  Real startX = 0.0;  ///< 规划起点在目标坐标系内的 X (m)
  Real startY = 0.0;  ///< 规划起点在目标坐标系内的 Y (m)
  Real startYaw = 0.0;  ///< 规划起点在目标坐标系内的航向 (rad)
  Real minRadius = 0.0;  ///< 最小允许转弯半径 (m)
  Integer parkingAction = 0;  ///< 泊车动作 (1: 泊入, 2: 泊出)
  Integer slotKind = 0;  ///< 目标车位类型 (1: 垂直尾入, 2: 平行, 3: 斜列, 4: 垂直头入)
  Integer entranceEdge = 0;  ///< 车位入口边编号 (1~4)
  Real corner1X = 0.0;  ///< 目标坐标系内车位角点 1 的 X (m)
  Real corner1Y = 0.0;  ///< 目标坐标系内车位角点 1 的 Y (m)
  Real corner2X = 0.0;  ///< 目标坐标系内车位角点 2 的 X (m)
  Real corner2Y = 0.0;  ///< 目标坐标系内车位角点 2 的 Y (m)
  Real corner3X = 0.0;  ///< 目标坐标系内车位角点 3 的 X (m)
  Real corner3Y = 0.0;  ///< 目标坐标系内车位角点 3 的 Y (m)
  Real corner4X = 0.0;  ///< 目标坐标系内车位角点 4 的 X (m)
  Real corner4Y = 0.0;  ///< 目标坐标系内车位角点 4 的 Y (m)
  Integer lineCount = 0;  ///< 有效静态边界线数量 (0~64)
  Integer pointCount = 0;  ///< 有效静态障碍点数量 (0~128)
  std::array<Real, 64> lineStartX{};  ///< 目标坐标系内边界线起点 X (m)
  std::array<Real, 64> lineStartY{};  ///< 目标坐标系内边界线起点 Y (m)
  std::array<Real, 64> lineEndX{};  ///< 目标坐标系内边界线终点 X (m)
  std::array<Real, 64> lineEndY{};  ///< 目标坐标系内边界线终点 Y (m)
  std::array<Real, 128> pointX{};  ///< 目标坐标系内障碍点 X (m)
  std::array<Real, 128> pointY{};  ///< 目标坐标系内障碍点 Y (m)
  VehicleFeedbackData worldFeedback{};  ///< 同帧世界坐标系车辆反馈，用于执行预演
};

/** @brief 1112 原生产出的位姿与带符号出段里程采样点列 */
struct NativeParkingSamples {
  Integer count = 0;  ///< 实际采样点数量 (0~100)
  std::array<Real, 100> x{};  ///< 采样点 X (m)
  std::array<Real, 100> y{};  ///< 采样点 Y (m)
  std::array<Real, 100> yaw{};  ///< 采样点车身航向 (rad)
  std::array<Real, 100> odo{};  ///< 各采样点的有符号出段里程末项为 0 (m)
};

/** @brief 通过原生恢复验证的世界坐标采样及前缀长度 */
struct NativeRecoveryTrajectory {
  NativeParkingSamples samples;   ///< 位姿与有符号里程采样
  Real prefixLength = 0.0;        ///< 原生报告的前缀长度 (m)
};

/** @brief 原生分支预解析输出结果与有效性状态 */
struct NativeParkingPrelude {
  Boolean valid = false;  ///< 提案或结果是否有效
  Integer slotKind = 0;  ///< 目标车位类型 (1: 垂直尾入, 2: 平行, 3: 斜列, 4: 垂直头入)
  Integer entranceEdge = 0;  ///< 车位入口边编号 (1~4)
  Integer parkingSide = 0;  ///< 原版规划解析后的车位侧别
  Real startX = 0.0;  ///< 规划起点在目标坐标系内的 X (m)
  Real startY = 0.0;  ///< 规划起点在目标坐标系内的 Y (m)
  Real startYaw = 0.0;  ///< 规划起点在目标坐标系内的航向 (rad)
  Real targetYaw = 0.0;  ///< 原版规划解析后的目标航向 (rad)
  Real entranceX = 0.0;  ///< 解析后的车位入口 X (m)
  Real entranceY = 0.0;  ///< 解析后的车位入口 Y (m)
  Real minRadius = 0.0;  ///< 最小允许转弯半径 (m)
  std::uint64_t requestFingerprint = 0;  ///< 用于将预解析结果绑定到原请求的指纹
};

/** @brief 1112 原生规划分支完整输出与候选接纳诊断状态 */
struct NativeParkingResult {
  NativeParkingSamples path{};  ///< 规划结果路径点列
  NativeParkingPrelude resolved{};  ///< 归属当前请求的原版预解析结果
  Integer source = 0;  ///< 候选路径来源
  Integer plannerCase = 0;  ///< 原版规划分支编号
  Integer geometryFault = 0;  ///< 原版几何规划故障码 (0: 无故障)
  Integer nativeFault = 0;  ///< 原版规划故障码 (0: 无故障)
  Integer searchFault = 0;  ///< 原版搜索故障码 (0: 无故障)
  Boolean searchAttempted = false;  ///< 是否执行过原版搜索回退
  Boolean invalidSlot = false;  ///< 车位或预解析上下文是否被拒绝
  Boolean collision = false;  ///< 候选路径是否被碰撞检测拒绝
  Integer gateFault = 0;  ///< 候选接纳检查故障码 (0: 无故障)
};

} // namespace apa
