#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief CommitDecisionSnapshotTraits 提交决策快照特征定义 */
struct CommitDecisionSnapshotTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    DecisionRecoveryContextData recoveryContext{}; ///< 恢复握手判定后的决策上下文
    ApaDecisionOutputCache prevCachedOutput{};     ///< 上次处理的输出快照，供同帧重放
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ApaDecisionOutputCache result{};            ///< 当前输出快照，由状态机生成或重放
    Integer nextCurrentState = 0;               ///< 写回后的内部主状态
    Integer nextActiveTaskId = 0;               ///< 写回后的活跃任务标识
    Real nextStandstillTimer = 0.0;             ///< 写回后的连续静止累计时间 (s)
    Real nextRecoveryTimer = 0.0;               ///< 写回后的恢复动作累计耗时 (s)
    Boolean nextPathAccepted = false;           ///< 写回后的路径接纳标志
    ParkingPathData nextStoredPath{};           ///< 写回后的锁存执行路径
    Real nextLastTimestamp = 0.0;               ///< 写回后的上一周期时间戳 (s)
    Boolean nextClockInitialized = false;       ///< 写回后的时钟初始化标志
    Boolean nextNativeMode = false;             ///< 写回后的反馈契约模式
    Integer nextLatchedError = 0;               ///< 写回后的锁存决策错误码
    std::uint64_t nextRecoveryId = 0;           ///< 写回后的恢复流程编号
    std::uint64_t nextPathVersion = 0;          ///< 写回后的已接纳路径版本号
    std::uint64_t nextRecoveryRequestFrame = 0; ///< 写回后的恢复停稳请求物理帧号
    Real nextNextRecoveryAttempt = 0.0;         ///< 写回后的下次重试仿真时间 (s)
    Integer nextFailedRecoveryAttempts = 0;     ///< 写回后的本次恢复失败规划次数
    Integer nextConsecutiveStallRecoveries = 0; ///< 写回后的连续无进展恢复次数
    Integer nextTotalRecoveryCycles = 0;        ///< 写回后的任务累计恢复次数
    ApaDecisionOutputCache nextCachedOutput{};  ///< 写回后的同帧重放输出快照
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 装配决策输出快照并生成父组件全部 18 项状态写回值的无状态元件
 */
class CommitDecisionSnapshot : public FuncModule<CommitDecisionSnapshotTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 提交决策输出快照并生成下一周期状态
   * @cn_name 提交决策快照
   * @type element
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
