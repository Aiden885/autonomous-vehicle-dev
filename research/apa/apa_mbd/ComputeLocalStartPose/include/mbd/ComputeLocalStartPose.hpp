#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include <ApaStaticSweep.hpp>

namespace apa {

/** @brief ComputeLocalStartPoseTraits 计算局部起点特征定义 */
struct ComputeLocalStartPoseTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};        ///< 规划起点世界位姿
    ParkingTaskData task{};                ///< 目标车位世界位姿
    EnvironmentObstacleData environment{}; ///< 待校验环境场景
    Boolean enabled = true;                ///< 计算局部起点的使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Real localStartX = 0.0;               ///< 目标停靠位姿系起点 X (m)
    Real localStartY = 0.0;               ///< 目标停靠位姿系起点 Y (m)
    Real localStartYaw = 0.0;             ///< 目标停靠位姿系起点航向 (rad)
    Real localTargetX = 0.0;              ///< 车位局部系目标停止点 X (m)
    Real localTargetY = 0.0;              ///< 车位局部系目标停止点 Y (m)
    Real localTargetYaw = 0.0;            ///< 车位局部系目标航向 (rad)
    Boolean isTransformValid = false;     ///< 前置校验与坐标变换有效标志
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 校验输入位姿与场景并将自车起点变换至目标车位局部坐标系
 */
class ComputeLocalStartPose : public FuncModule<ComputeLocalStartPoseTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行前置有效性检查与自车局部起点位姿计算
   * @cn_name 计算局部起点
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-12-18
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
