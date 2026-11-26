#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ApaDecisionTraits 任务状态机与恢复决策特征定义 */
struct ApaDecisionTraits {
  /** @brief 外部输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 校验后的底盘状态
    ParkingTaskData task{};               ///< 校验后的任务数据
    ParkingPathData plannedPath{};        ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;         ///< 本周期是否有新规划轨迹到达
    Boolean trackingFinished = false;     ///< 控制模块反馈当前段或整车跟踪结束
    Boolean emergencyTriggered = false;   ///< 控制或在线安全门触发急停
    Boolean resetTaskState = false;        ///< Reset decision state before processing a new task.
  };

  /** @brief 外部输出端口 */
  struct Output {
    Boolean allowPlanning = false;       ///< Explicit planning gate for the composite.
    DecisionContextData context{};        ///< 决策状态机上下文
    ParkingPathData acceptedPath{};       ///< 接纳并确认有效的执行路径
    Integer errorCode = 0;                ///< 决策错误诊断码
  };

  /** @brief 决策参数配置（严格贯彻 0.15m/s 与 15s 红线） */
  struct Param {
    Real standstillThreshold = 0.2;       ///< 停稳确认计时门限 (s)
    Real maxRecoveryDuration = 15.0;      ///< 净距恢复最大超时 (s) - 严格标定自 apaTrackingPolicy.h
    Real recoverySpeedLimit = 0.15;       ///< 净距恢复最高限速 (m/s) - 严格标定自 apaTrackingPolicy.h
    Real goalDistTolerance = 0.15;        ///< 到位停车距离容差 (m)
    Real goalYawTolerance = 0.05;         ///< 到位停正角度容差 (rad)
  };

  /** @brief 跨周期状态记忆 */
  struct State {
    Integer currentState = 0;             ///< 内部主状态 (0:Standby, 1:Planning, 2:Controlling, 3:Recovery, 4:Completed, 5:Failed)
    Integer activeTaskId = 0;             ///< 当前活跃任务ID
    Real standstillTimer = 0.0;           ///< 车辆连续静止累计时间 (s)
    Real recoveryTimer = 0.0;             ///< 恢复动作累计耗时 (s)
    Boolean pathAccepted = false;         ///< 是否已接纳有效路径
    ParkingPathData storedPath{};         ///< 锁存的执行路径
    Real lastTimestamp = 0.0;             ///< 上一周期时间戳
    Boolean clockInitialized = false;  ///< 是否已有供时序校验的物理帧
    Boolean nativeMode = false;          ///< The accepted feedback mode is fixed for this task.
    Integer latchedError = 0;  ///< 当前任务锁存的决策错误码 (0: 无错误)
    std::uint64_t recoveryId = 0;  ///< 当前恢复流程的编号 (0: 未建立)
    std::uint64_t pathVersion = 0;  ///< 当前任务已接纳路径的版本号
    std::uint64_t recoveryRequestFrame = 0;  ///< 发出恢复停稳请求时的物理帧号
    Real nextRecoveryAttempt = 0.0;  ///< 允许下一次重试的仿真时间 (s)
    Integer failedRecoveryAttempts = 0;  ///< 本次恢复中已失败的规划次数
    Output cachedOutput{};  ///< 上次处理的输出，供同帧重放
  };

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 泊车主状态机、停稳核验与恢复决策原子组件
 */
class ApaDecision : public FuncModule<ApaDecisionTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行泊车生命周期状态迁移、停稳核验、路径接纳与停稳重规划
   * @cn_name 任务与恢复决策元件
   * @type element
   * @tag_level0 自动泊车库
   * @tag_level1 决策包
   * @tag_level2 状态机组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
