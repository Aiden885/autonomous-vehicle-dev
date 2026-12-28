#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief EvaluateOnlineSafetyGateTraits 在线安全门评估特征定义 */
struct EvaluateOnlineSafetyGateTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};               ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                       ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};        ///< 环境障碍物与在线场景
    ControlReplayContextData replayContext{};     ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{}; ///< 段内投影与终点停稳上下文
    ControlProposalContextData proposalContext{}; ///< 纵横向试算与限幅上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlSafetyGuardContextData safetyContext{}; ///< 超速锁存、参数/转向与 1112 在线安全门评估结果
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行超速锁存、控制前置校验与 1112 在线预测安全门的无状态元件
 */
class EvaluateOnlineSafetyGate : public FuncModule<EvaluateOnlineSafetyGateTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行超速锁存与 1112 在线预测安全门判定
   * @cn_name 在线安全门评估
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-25
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
