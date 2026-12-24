#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief ComputeSegmentTrackingPoseTraits 计算段内目标特征定义 */
struct ComputeSegmentTrackingPoseTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};          ///< 经校验的后轴底盘反馈
    ParkingPathData path{};                  ///< 已接纳的执行路径
    DecisionContextData decisionContext{};   ///< 决策状态机上下文
    ControlReplayContextData replayContext{}; ///< 时钟、重放与前置门控上下文
    Real maxSpeedNormal = 0.8;               ///< 正常泊车限速 (m/s)
    Real recoverySpeed = 0.15;               ///< 恢复前缀限速红线 (m/s)
    Real lookaheadDistance = 0.8;            ///< 前视距离 (m)
    Real goalDistTolerance = 0.10;           ///< 到位停车距离容差 (m)
    Real goalYawTolerance = 0.03490658503988659; ///< 到位停正角度容差 (rad)
    Real standstillThreshold = 0.2;          ///< 终点停稳确认时长门限 (s)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    SegmentTrackingContextData trackingContext{}; ///< 段内投影、换向等待与终点停稳上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 计算当前挡位段最近点、前视目标、换向等待与终点停车判据的无状态元件
 */
class ComputeSegmentTrackingPose : public FuncModule<ComputeSegmentTrackingPoseTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行段内投影、换向容差与终点停稳条件计算
   * @cn_name 计算段内目标
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-21
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
