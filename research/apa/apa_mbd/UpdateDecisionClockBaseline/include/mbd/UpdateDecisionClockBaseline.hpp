#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief UpdateDecisionClockBaselineTraits 更新时钟基线特征定义 */
struct UpdateDecisionClockBaselineTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};            ///< 校验后的底盘状态
    ParkingTaskData task{};                    ///< 校验后的任务数据
    Boolean clockValid = false;                ///< 时间戳有限且非负
    Boolean stopped = false;                   ///< 底盘速度和停稳时长满足门限
    DecisionReplayContextData replayContext{}; ///< 决策重放判定上下文
    Boolean newTask = false;                   ///< 是否为有效且不同于活跃任务的新任务
    Boolean newTick = false;                   ///< 是否为时钟有效且推进的新物理帧
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionReplayContextData replayContext{}; ///< 更新基线后的决策重放上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 更新新任务基线、时间增量、反馈契约与停稳累计时长的无状态元件
 */
class UpdateDecisionClockBaseline : public FuncModule<UpdateDecisionClockBaselineTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 更新新任务基线、时钟增量与停稳时长
   * @cn_name 更新时钟基线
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
