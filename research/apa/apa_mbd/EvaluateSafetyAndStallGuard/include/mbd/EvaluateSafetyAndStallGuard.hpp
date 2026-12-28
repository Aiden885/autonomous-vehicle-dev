#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "EvaluateOnlineSafetyGate.hpp"
#include "EvaluateStallGuard.hpp"

namespace apa {

/** @brief EvaluateSafetyAndStallGuardTraits 安全停滞评估特征定义 */
struct EvaluateSafetyAndStallGuardTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};               ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                       ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};        ///< 环境障碍物与在线场景
    ControlReplayContextData replayContext{};     ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{}; ///< 段内投影与终点停稳上下文
    ControlProposalContextData proposalContext{}; ///< 纵横向试算与限幅上下文
    Real commitStandstillThreshold = 0.2;         ///< 终点停稳与停滞确认时长门限 (s)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlSafetyGuardContextData safetyContext{}; ///< 安全扫掠、超速锁存与 306 停滞评估结果
  };

  /** @brief 无状态复合组件无配置参数 */
  struct Param {};

  /** @brief 无状态复合组件无跨帧状态 */
  struct State {};

  /** @brief 子模块实例集合 */
  struct Sub {
    EvaluateOnlineSafetyGate onlineSafetyGate; ///< 超速锁存与 1112 在线预测安全门
    EvaluateStallGuard stallGuard;             ///< 段尾/终点 306 停滞保护与计时
  };
};

/**
 * @brief 编排在线安全门判定与停滞保护评估的无状态复合组件
 */
class EvaluateSafetyAndStallGuard : public FuncModule<EvaluateSafetyAndStallGuardTraits> {
 public:
  EvaluateSafetyAndStallGuard(Param param = Param{}, State state = State{})
      : FuncModule{Sub{EvaluateOnlineSafetyGate{}, EvaluateStallGuard{}},
                   std::move(param), std::move(state)} {}

  /**
   * @brief 执行安全扫掠、超速锁存与段尾停滞 306 判定
   * @cn_name 安全停滞评估
   * @type component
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
