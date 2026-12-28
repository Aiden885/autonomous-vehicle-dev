#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ComputeLongitudinalCommand.hpp"
#include "ComputeLateralSteering.hpp"

namespace apa {

/** @brief ProposeLongitudinalAndSteerTraits 试算纵横控制特征定义 */
struct ProposeLongitudinalAndSteerTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};             ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                     ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};      ///< 环境障碍物
    DecisionContextData decisionContext{};      ///< 决策状态机上下文
    Boolean proposeResetTaskState = false;      ///< 试算阶段任务复位标志
    ControlFramePreparationData prepared{};     ///< 原生反馈的无状态校核结果
    ControlReplayContextData replayContext{};   ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{}; ///< 段内投影与终点停稳上下文
    Real maxAllowedSteer = 0.6598714414429312;  ///< 最大前轮转角限幅 (rad)
    Real lateralKp = 1.2;                       ///< 横向误差比例增益
    Real headingKp = 1.5;                       ///< 航向误差比例增益
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlProposalContextData proposalContext{}; ///< 原生纵向与转向限幅试算结果
  };

  /** @brief 无状态复合组件无配置参数 */
  struct Param {};

  /** @brief 无状态复合组件无跨帧状态 */
  struct State {};

  /** @brief 子模块集合 */
  struct Sub {
    ComputeLongitudinalCommand computeLongitudinal; ///< 原版纵向踏板与目标车速试算
    ComputeLateralSteering computeLateral;          ///< 末端航向权重修正与前轮转角限幅
  };
};

/**
 * @brief 编排纵向指令试算与横向转向计算的无状态复合组件
 */
class ProposeLongitudinalAndSteer : public FuncModule<ProposeLongitudinalAndSteerTraits> {
 public:
  ProposeLongitudinalAndSteer(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ComputeLongitudinalCommand(ComputeLongitudinalCommandTraits::Param{},
                ComputeLongitudinalCommandTraits::State{}),
            ComputeLateralSteering(ComputeLateralSteeringTraits::Param{},
                ComputeLateralSteeringTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 执行本周期纵横向控制量试算与限幅
   * @cn_name 试算纵横控制
   * @type component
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
