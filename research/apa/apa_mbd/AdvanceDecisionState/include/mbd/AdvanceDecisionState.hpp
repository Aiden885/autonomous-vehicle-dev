#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "CheckDecisionReplayAndClock.hpp"
#include "EvaluatePrimaryTransition.hpp"
#include "EvaluateRecoveryHandshake.hpp"
#include "CommitDecisionSnapshot.hpp"

namespace apa {

/** @brief 维护决策状态机、同帧缓存、路径接纳和恢复握手的接口 */
struct AdvanceDecisionStateTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback;        ///< 校验后的底盘状态
    ParkingTaskData task;                ///< 校验后的任务数据
    ParkingPathData plannedPath;         ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;        ///< 本周期是否有新规划轨迹到达
    Boolean trackingFinished = false;    ///< 控制模块反馈当前段或整车跟踪结束
    Boolean emergencyTriggered = false;  ///< 控制或在线安全门触发急停
    Boolean resetTaskState = false;       ///< 处理新任务前重置决策状态机
    Boolean clockValid = false;        ///< 时间戳有限且非负
    Boolean inputsValid = false;       ///< 车辆反馈有效且具有合法任务标识
    Boolean stopped = false;           ///< 底盘速度和停稳时长满足门限
    Boolean planValid = false;         ///< 收到的规划路径通过结构校验
    Boolean pathStartMatches = false;  ///< 收到的合法路径起点与车辆位姿匹配
    Boolean atGoal = false;            ///< 车辆位姿满足任务目标门限
    Integer planErrorCode = 0;         ///< 规划无效时的错误码，缺省使用 101
  };

  /** @brief 输出端口 */
  struct Output {
    ApaDecisionOutputCache result;  ///< 当前输出快照，由状态机生成或重放
  };

  /** @brief 参数配置 */
  struct Param {
    Real standstillThreshold = 0.2;       ///< 恢复握手确认计时门限 (s)
    Real maxRecoveryDuration = 15.0;      ///< 净距恢复最大超时 (s)
    Real recoverySpeedLimit = 0.15;       ///< 净距恢复最高限速 (m/s)
  };

  /** @brief 跨周期状态 */
  struct State {
    Integer currentState = 0;             ///< 内部主状态：空闲、规划、跟踪、恢复、完成或失败
    Integer activeTaskId = 0;             ///< 当前活跃任务标识
    Real standstillTimer = 0.0;           ///< 车辆连续静止累计时间 (s)
    Real recoveryTimer = 0.0;             ///< 恢复动作累计耗时 (s)
    Boolean pathAccepted = false;         ///< 是否已接纳有效路径
    ParkingPathData storedPath;           ///< 锁存的执行路径
    Real lastTimestamp = 0.0;             ///< 上一周期时间戳
    Boolean clockInitialized = false;     ///< 是否已有供时序校验的物理帧
    Boolean nativeMode = false;           ///< 当前任务锁定的反馈契约模式
    Integer latchedError = 0;             ///< 当前任务锁存的决策错误码
    std::uint64_t recoveryId = 0;          ///< 当前恢复流程的编号
    std::uint64_t pathVersion = 0;         ///< 当前任务已接纳路径的版本号
    std::uint64_t recoveryRequestFrame = 0; ///< 发出恢复停稳请求时的物理帧号
    Real nextRecoveryAttempt = 0.0;       ///< 允许下一次重试的仿真时间 (s)
    Integer failedRecoveryAttempts = 0;    ///< 本次恢复中已失败的规划次数
    Integer consecutiveStallRecoveries = 0; ///< 连续无明显位姿进展的恢复次数
    Integer totalRecoveryCycles = 0;       ///< 当前任务累计恢复次数
    ApaDecisionOutputCache cachedOutput;   ///< 上次处理的输出，供同帧重放
  };

  /** @brief 子模块集合 */
  struct Sub {
    CheckDecisionReplayAndClock checkReplay;  ///< 核验决策帧时钟、重放与任务复位
    EvaluatePrimaryTransition evalPrimary;    ///< 判定空闲、规划、跟踪与故障迁移
    EvaluateRecoveryHandshake evalRecovery;   ///< 判定恢复超时与原生停稳握手
    CommitDecisionSnapshot commitSnapshot;    ///< 组装输出快照并生成全部状态写回值
  };
};

/**
 * @brief 独占全部 18 项决策状态与 3 项参数，纯前向编排四个无状态决策子元件
 */
class AdvanceDecisionState : public FuncModule<AdvanceDecisionStateTraits> {
 public:
  AdvanceDecisionState(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            CheckDecisionReplayAndClock(CheckDecisionReplayAndClockTraits::Param{},
                CheckDecisionReplayAndClockTraits::State{}),
            EvaluatePrimaryTransition(EvaluatePrimaryTransitionTraits::Param{},
                EvaluatePrimaryTransitionTraits::State{}),
            EvaluateRecoveryHandshake(EvaluateRecoveryHandshakeTraits::Param{},
                EvaluateRecoveryHandshakeTraits::State{}),
            CommitDecisionSnapshot(CommitDecisionSnapshotTraits::Param{},
                CommitDecisionSnapshotTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 独占决策状态，编排重放核验、主迁移、恢复握手与快照提交
   * @cn_name 更新决策状态
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
