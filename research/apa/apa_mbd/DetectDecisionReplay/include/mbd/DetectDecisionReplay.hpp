#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief DetectDecisionReplayTraits 判定时钟与重放特征定义 */
struct DetectDecisionReplayTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};          ///< 校验后的底盘状态
    ParkingTaskData task{};                  ///< 校验后的任务数据
    Boolean emergencyTriggered = false;      ///< 控制或在线安全门触发急停
    Boolean resetTaskState = false;          ///< 处理新任务前重置决策状态机
    Boolean clockValid = false;              ///< 时间戳有限且非负
    Boolean inputsValid = false;             ///< 车辆反馈有效且具有合法任务标识
    Integer currentState = 0;                ///< 上周期内部主状态
    Integer activeTaskId = 0;                ///< 上周期活跃任务标识
    Real standstillTimer = 0.0;              ///< 上周期连续静止累计时间 (s)
    Real recoveryTimer = 0.0;                ///< 上周期恢复动作累计耗时 (s)
    Boolean pathAccepted = false;            ///< 上周期是否已接纳有效路径
    ParkingPathData storedPath{};            ///< 上周期锁存的执行路径
    Real lastTimestamp = 0.0;                ///< 上周期时间戳 (s)
    Boolean clockInitialized = false;        ///< 上周期是否已有供时序校验的物理帧
    Boolean nativeMode = false;              ///< 上周期锁定的反馈契约模式
    Integer latchedError = 0;                ///< 上周期锁存的决策错误码
    std::uint64_t recoveryId = 0;            ///< 上周期恢复流程编号
    std::uint64_t pathVersion = 0;           ///< 上周期已接纳路径版本号
    std::uint64_t recoveryRequestFrame = 0;  ///< 上周期恢复停稳请求物理帧号
    Real nextRecoveryAttempt = 0.0;          ///< 上周期允许下一次重试的仿真时间 (s)
    Integer failedRecoveryAttempts = 0;      ///< 上周期本次恢复失败规划次数
    Integer consecutiveStallRecoveries = 0;  ///< 上周期连续无进展恢复次数
    Integer totalRecoveryCycles = 0;         ///< 上周期当前任务累计恢复次数
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    DecisionReplayContextData replayContext{}; ///< 装载复位后的决策重放判定上下文
    Boolean newTask = false;                   ///< 是否为有效且不同于活跃任务的新任务
    Boolean newTick = false;                   ///< 是否为时钟有效且推进的新物理帧
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 装载上周期决策状态并判定新任务、新物理帧、契约模式与同帧重放许可的无状态元件
 */
class DetectDecisionReplay : public FuncModule<DetectDecisionReplayTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 判定决策帧新任务、时钟推进与同帧重放命中
   * @cn_name 判定时钟与重放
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
