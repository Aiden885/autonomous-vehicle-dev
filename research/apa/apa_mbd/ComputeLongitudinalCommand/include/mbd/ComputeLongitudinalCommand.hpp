#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief ComputeLongitudinalCommandTraits 纵向指令试算特征定义 */
struct ComputeLongitudinalCommandTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};               ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                       ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};        ///< 环境障碍物
    DecisionContextData decisionContext{};        ///< 决策状态机上下文
    Boolean proposeResetTaskState = false;        ///< 试算阶段任务复位标志
    ControlFramePreparationData prepared{};       ///< 原生反馈的无状态校核结果
    ControlReplayContextData replayContext{};     ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{}; ///< 段内投影与终点停稳上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    LongitudinalCommandContextData longitudinalContext{}; ///< 原生纵向指令试算上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行原版纵向踏板与目标车速试算的无状态元件
 */
class ComputeLongitudinalCommand : public FuncModule<ComputeLongitudinalCommandTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行本周期原生纵向指令试算
   * @cn_name 纵向指令试算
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
