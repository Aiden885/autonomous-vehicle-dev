#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaDecisionSupport.hpp>

namespace apa {

/** @brief ExecuteRecoveryHandshakeTraits 执行停稳握手特征定义 */
struct ExecuteRecoveryHandshakeTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};                ///< 校验后的底盘状态
    ParkingPathData plannedPath{};                 ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;                  ///< 本周期是否有新规划轨迹到达
    Boolean emergencyTriggered = false;            ///< 控制或在线安全门触发急停
    Boolean stopped = false;                       ///< 底盘速度和停稳时长满足门限
    Boolean pathStartMatches = false;              ///< 收到的合法路径起点与车辆位姿匹配
    DecisionRecoveryContextData recoveryContext{}; ///< 恢复预算核验后的上下文
    Boolean recoveryAllowed = false;               ///< 是否允许执行停稳握手与重规划
    Real standstillThreshold = 0.2;                ///< 恢复握手确认计时门限 (s)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionRecoveryContextData recoveryContext{}; ///< 停稳握手判定后的上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 执行原生停稳事务握手与离线恢复重规划的无状态元件
 */
class ExecuteRecoveryHandshake : public FuncModule<ExecuteRecoveryHandshakeTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 在恢复预算许可内执行停稳握手与路径接纳
   * @cn_name 执行停稳握手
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
