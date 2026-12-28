#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief EvaluateStallGuardTraits 停滞保护评估特征定义 */
struct EvaluateStallGuardTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};                ///< 经校验的后轴底盘反馈，含原生执行反馈
    ControlReplayContextData replayContext{};      ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{};  ///< 段内投影与终点停稳上下文
    ControlProposalContextData proposalContext{};  ///< 纵横向试算与限幅上下文
    Real commitStandstillThreshold = 0.2;          ///< 终点停稳与停滞确认时长门限 (s)
    ControlSafetyGuardContextData safetyContext{}; ///< 在线安全门评估输出上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlSafetyGuardContextData safetyContext{}; ///< 融合 306 停滞保护与计时状态的安全评估结果
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行段尾/终点停滞保护 306 判定与短路径停滞计时的无状态元件
 */
class EvaluateStallGuard : public FuncModule<EvaluateStallGuardTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 评估段尾/终点停滞保护 306 与短路径停滞计时
   * @cn_name 停滞保护评估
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
