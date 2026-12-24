#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include <ApaCandidateEvaluation.hpp>

namespace apa {

/** @brief CheckCandidateSweepTraits 候选多边形碰撞扫掠特征定义 */
struct CheckCandidateSweepTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData candidatePath{};      ///< 待审核候选轨迹
    EnvironmentObstacleData environment{};///< 与候选轨迹处于同一世界坐标系的障碍物环境
    Boolean enabled = true;               ///< 扫掠检查使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Boolean isSweepCollisionFree = false; ///< 全轨迹扫掠无碰撞标志
    Real minObstacleDistance = 999.0;     ///< 全轨迹最小静态净距 (m)
    Integer sweepErrorCode = 0;           ///< 错误码 (0:正常, 61:碰撞入侵)
  };

  /** @brief 1112 车辆外廓包络与扫掠安全参数集合 */
  struct Param {
    Real vehicleLength = 4.51352;         ///< 1112 原版车长 (m)
    Real vehicleWidth = 2.00681;          ///< 1112 原版车宽 (m)
    Real safeClearanceThreshold = 0.04;   ///< 静态扫掠安全裕量门限 (m)
    Real rearOverhang = 0.85551;          ///< 后轴中心到后保外缘的后悬长度 (m)
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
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
   * @cn_name 检测轨迹碰撞
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 筛选组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
