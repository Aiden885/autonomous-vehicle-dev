#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief CheckCandidateSweepTraits 候选多边形碰撞扫掠特征定义 */
struct CheckCandidateSweepTraits {
  struct Input {
    ParkingPathData candidatePath{};      ///< 待审核候选轨迹
    EnvironmentObstacleData environment{};///< Obstacles in the same world frame as the path
  };

  struct Output {
    Boolean isSweepCollisionFree = false; ///< 全轨迹扫掠无碰撞标志
    Real minObstacleDistance = 999.0;     ///< 全轨迹最小静态净距 (m)
    Integer sweepErrorCode = 0;           ///< 错误码 (0:正常, 61:碰撞入侵)
  };

  struct Param {
    Real vehicleLength = 4.51352;         ///< 1112 vehicle length (m)
    Real vehicleWidth = 2.00681;          ///< 1112 vehicle width (m)
    Real safeClearanceThreshold = 0.15;   ///< Static sweep margin (m)
    Real rearOverhang = 0.85551;          ///< Rear-axle to rear bumper (m)
  };

  struct State {};
  struct Sub {};
};

/**
 * @brief 车辆运动外轮廓多边形沿候选轨迹扫掠防撞核验原子组件
 */
class CheckCandidateSweep : public FuncModule<CheckCandidateSweepTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 沿候选轨迹均匀离散包络，检测是否与静态障碍物点或边界线发生干涉
   * @cn_name 候选多边形碰撞扫掠元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 筛选组
   * @tag_level3 碰撞扫掠
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
