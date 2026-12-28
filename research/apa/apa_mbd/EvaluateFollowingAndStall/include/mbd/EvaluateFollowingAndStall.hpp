#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaDecisionSupport.hpp>

namespace apa {

/** @brief EvaluateFollowingAndStallTraits 跟踪与停滞迁移特征定义 */
struct EvaluateFollowingAndStallTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};            ///< 校验后的底盘状态
    Boolean trackingFinished = false;          ///< 控制模块反馈当前段或整车跟踪结束
    Boolean emergencyTriggered = false;        ///< 控制或在线安全门触发急停
    Boolean stopped = false;                   ///< 底盘速度和停稳时长满足门限
    Boolean atGoal = false;                    ///< 车辆位姿满足任务目标门限
    DecisionPrimaryContextData primaryContext{}; ///< 空闲与规划阶段输出的主状态上下文
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionPrimaryContextData primaryContext{}; ///< 跟踪与停滞恢复判定后的主状态上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行跟踪完成判定、两级停滞恢复计数及原生停稳发起的无状态元件
 */
class EvaluateFollowingAndStall : public FuncModule<EvaluateFollowingAndStallTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 判定跟踪结束、泊车完成及停滞恢复计数上限
   * @cn_name 跟踪与停滞迁移
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-25
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
