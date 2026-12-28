#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "DetectDecisionReplay.hpp"
#include "UpdateDecisionClockBaseline.hpp"

namespace apa {

/** @brief CheckDecisionReplayAndClockTraits 核验决策重放特征定义 */
struct CheckDecisionReplayAndClockTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};          ///< 校验后的底盘状态
    ParkingTaskData task{};                  ///< 校验后的任务数据
    Boolean emergencyTriggered = false;      ///< 控制或在线安全门触发急停
    Boolean resetTaskState = false;          ///< 处理新任务前重置决策状态机
    Boolean clockValid = false;              ///< 时间戳有限且非负
    Boolean inputsValid = false;             ///< 车辆反馈有效且具有合法任务标识
    Boolean stopped = false;                 ///< 底盘速度和停稳时长满足门限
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
    DecisionReplayContextData replayContext{}; ///< 决策时钟校验、重放与前置上下文
  };

  /** @brief 无状态复合组件无配置参数 */
  struct Param {};

  /** @brief 无状态复合组件无跨帧状态 */
  struct State {};

  /** @brief 子模块实例集合 */
  struct Sub {
    DetectDecisionReplay detectReplay;            ///< 判定时钟推进、新任务与同帧重放
    UpdateDecisionClockBaseline updateBaseline;   ///< 更新新任务基线、增量与停稳时长
  };
};

/**
 * @brief 编排决策帧重放判定与时钟基线更新的无状态复合组件
 */
class CheckDecisionReplayAndClock : public FuncModule<CheckDecisionReplayAndClockTraits> {
 public:
  CheckDecisionReplayAndClock(Param param = Param{}, State state = State{})
      : FuncModule{Sub{DetectDecisionReplay{}, UpdateDecisionClockBaseline{}},
                   std::move(param), std::move(state)} {}

  /**
   * @brief 执行决策帧时钟、同帧重放与任务复位核验
   * @cn_name 核验决策重放
   * @type component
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
