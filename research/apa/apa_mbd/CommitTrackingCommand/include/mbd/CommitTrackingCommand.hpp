#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>

namespace apa {

/** @brief CommitTrackingCommandTraits 仲裁状态提交特征定义 */
struct CommitTrackingCommandTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};                 ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                         ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};          ///< 环境障碍物与在线场景
    DecisionContextData decisionContext{};          ///< 决策状态机上下文
    Boolean commitResetTaskState = false;           ///< 提交阶段任务复位标志
    ControlReplayContextData replayContext{};       ///< 时钟、重放与前置门控上下文
    SegmentTrackingContextData trackingContext{};   ///< 段内投影与终点停稳上下文
    ControlProposalContextData proposalContext{};   ///< 纵横向试算与限幅上下文
    ControlSafetyGuardContextData safetyContext{};  ///< 安全扫掠、超速锁存与 306 停滞评估结果
    Real prevLateralIntegral = 0.0;                 ///< 上帧预留横向积分状态
    Real prevLastThrottleOutput = 0.0;              ///< 上帧预留油门状态
    Real prevLastBrakeOutput = 0.0;                 ///< 上帧预留制动状态
    ApaControlInputCache prevCachedInput{};         ///< 上帧输入快照缓存
    ApaControlOutputCache prevCachedOutput{};       ///< 上帧输出快照缓存
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ApaControlOutputCache result{};                      ///< 本帧执行结果及已提交投影
    Integer nextCurrentTargetIndex = 0;                  ///< 写回后的离散轨迹点索引
    Integer nextSegmentStartIndex = 0;                   ///< 写回后的挡位段起点索引
    Real nextLastTimestamp = 0.0;                        ///< 写回后的物理反馈时间戳 (s)
    Real nextLateralIntegral = 0.0;                      ///< 写回后的预留横向积分状态
    Real nextLastSteerOutput = 0.0;                      ///< 写回后的转向输出 (rad)
    Real nextLastThrottleOutput = 0.0;                   ///< 写回后的预留油门状态
    Real nextLastBrakeOutput = 0.0;                      ///< 写回后的预留制动状态
    Boolean nextClockInitialized = false;                ///< 写回后的时钟初始化标志
    Boolean nextReplayInvalid = false;                   ///< 写回后的重放失效标志
    Boolean nextLiveSceneSeen = false;                   ///< 写回后的实时场景会话标志
    std::uint64_t nextLastLiveSceneVersion = 0;          ///< 写回后的实时场景版本高水位
    std::uint64_t nextLastTypedNativeFrameId = 0;        ///< 写回后的原生物理帧号
    ApaControlInputCache nextCachedInput{};              ///< 写回后的输入快照缓存
    ApaControlOutputCache nextCachedOutput{};            ///< 写回后的输出快照缓存
    ApaNativeLongitudinalState nextNativeLongitudinal{}; ///< 写回后的原生纵向控制状态
    Real nextSegmentStallElapsed = 0.0;                  ///< 写回后的停滞累计时长 (s)
    Boolean nextSegmentStallTracking = false;            ///< 写回后的停滞计时标志
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 根据安全评估结果仲裁挡位/踏板指令并产出全部 17 项状态写回快照的无状态元件
 */
class CommitTrackingCommand : public FuncModule<CommitTrackingCommandTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行挡位踏板指令仲裁与下一周期状态快照提交
   * @cn_name 仲裁状态提交
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
