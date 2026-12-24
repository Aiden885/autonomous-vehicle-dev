#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <ApaControlSteps.hpp>
namespace apa {

/** @brief CheckControlReplayAndClockTraits 核验控帧重放特征定义 */
struct CheckControlReplayAndClockTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};                  ///< 经校验的后轴底盘反馈，含原生执行反馈
    ParkingPathData path{};                          ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};           ///< 环境障碍物与在线场景
    DecisionContextData decisionContext{};           ///< 决策状态机上下文
    Boolean resetTaskState = false;                  ///< 处理本帧前复位控制器状态
    ControlFramePreparationData prepared{};          ///< 原生反馈的无状态校核结果
    Integer currentTargetIndex = 0;                  ///< 当前追踪的离散轨迹点索引
    Integer segmentStartIndex = 0;                   ///< 最近一次已确认挡位段的起点索引
    Real lastTimestamp = 0.0;                        ///< 上一物理反馈时间戳 (s)
    Real lastSteerOutput = 0.0;                      ///< 上一时刻转向输出 (rad)
    Boolean clockInitialized = false;                ///< 是否已有供时序校验的物理帧
    Boolean replayInvalid = false;                   ///< 当前重放输入是否已被判定不一致
    Boolean liveSceneSeen = false;                   ///< 会话是否已接收实时动态场景
    std::uint64_t lastLiveSceneVersion = 0;          ///< 已处理最新实时场景版本高水位
    std::uint64_t lastTypedNativeFrameId = 0;        ///< 上一已处理原生执行反馈帧号
    ApaControlInputCache cachedInput{};              ///< 上一已处理帧的输入快照
    ApaControlOutputCache cachedOutput{};            ///< 上次处理的输出快照
    ApaNativeLongitudinalState nativeLongitudinal{}; ///< 原版纵向控制跨帧状态快照
    Real segmentStallElapsed = 0.0;                  ///< 当前段连续停滞的有效新帧时长 (s)
    Boolean segmentStallTracking = false;            ///< 当前段是否正在计时停滞
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ControlReplayContextData replayContext{}; ///< 时钟、重放与前置门控上下文
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 核验控制帧时钟顺序、幂等重放、路径切换与前置安全门控的无状态元件
 */
class CheckControlReplayAndClock : public FuncModule<CheckControlReplayAndClockTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行控帧时钟、幂等重放与前置合法性核验
   * @cn_name 核验控帧重放
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-21
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
