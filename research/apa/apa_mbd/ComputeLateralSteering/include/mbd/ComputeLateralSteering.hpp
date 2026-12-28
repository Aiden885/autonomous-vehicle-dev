#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief ComputeLateralSteeringTraits 横向转向计算特征定义 */
struct ComputeLateralSteeringTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    DecisionContextData decisionContext{};               ///< 决策状态机上下文
    ControlReplayContextData replayContext{};            ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{};        ///< 段内投影与终点停稳上下文
    LongitudinalCommandContextData longitudinalContext{}; ///< 原生纵向指令试算上下文
    Real maxAllowedSteer = 0.6598714414429312;           ///< 最大前轮转角限幅 (rad)
    Real lateralKp = 1.2;                                ///< 横向误差比例增益
    Real headingKp = 1.5;                                ///< 航向误差比例增益
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlProposalContextData proposalContext{}; ///< 原生纵向与转向限幅试算结果
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行末端航向权重修正与前轮转角限幅的无状态元件
 */
class ComputeLateralSteering : public FuncModule<ComputeLateralSteeringTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行本周期横向转向控制量计算与限幅
   * @cn_name 横向转向计算
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
