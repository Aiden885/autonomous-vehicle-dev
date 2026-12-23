#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "CheckControlReplayAndClock.hpp"
#include "ComputeSegmentTrackingPose.hpp"
#include "ProposeLongitudinalAndSteer.hpp"
#include "CheckSafetyAndCommit.hpp"

namespace apa {

/** @brief ExecuteSafeTracking 接口与组件特征 */
struct ExecuteSafeTrackingTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback;       ///< 经校验的后轴底盘反馈，含带符号车速与前轮转角
    ParkingPathData path;               ///< 已接纳的执行路径
    EnvironmentObstacleData environment;///< 环境障碍物
    DecisionContextData decisionContext;///< 决策状态机上下文
    Boolean resetTaskState = false;        ///< 处理本帧前复位控制器状态
    ControlFramePreparationData prepared;  ///< 原生反馈的无状态校核结果
  };

  /** @brief 输出端口 */
  struct Output {
    ApaControlOutputCache result;  ///< 本帧执行结果及已提交投影；遇 306（段尾停稳未到位）保持制动且不提交投影
  };

  /** @brief 参数配置 */
  struct Param {
    Real maxAllowedSteer = 0.6598714414429312; ///< 最大前轮转角限幅 (rad)
    Real maxSpeedNormal = 0.8;            ///< 正常泊车限速 (m/s)
    Real recoverySpeed = 0.15;            ///< 恢复前缀限速红线 (m/s)
    Real lateralKp = 1.2;                 ///< 横向误差比例增益
    Real headingKp = 1.5;                 ///< 航向误差比例增益
    Real safetyBrakeDist = 0.3;           ///< 预留，兼容历史安全制动距离配置
    Real lookaheadDistance = 0.8;         ///< 前视距离 (m)
    Real goalDistTolerance = 0.10;        ///< 到位停车距离容差 (m)
    Real goalYawTolerance = 0.03490658503988659; ///< 到位停正角度容差 (rad)
    Real standstillThreshold = 0.2;       ///< 终点停稳确认时长门限 (s)
  };

  /** @brief 跨周期状态 */
  struct State {
    Integer currentTargetIndex = 0;       ///< 当前追踪的离散轨迹点索引
    Integer segmentStartIndex = 0;        ///< 最近一次已确认挡位段的起点索引
    Real lastTimestamp = 0.0;             ///< 上一物理反馈时间戳（用于幂等防重放）
    Real lateralIntegral = 0.0;           ///< 预留，兼容历史横向积分状态
    Real lastSteerOutput = 0.0;           ///< 上一时刻转向输出（用于平滑滤波）
    Real lastThrottleOutput = 0.0;        ///< 预留，兼容历史油门状态
    Real lastBrakeOutput = 0.0;           ///< 预留，兼容历史制动状态
    Boolean clockInitialized = false;  ///< 是否已有供时序校验的物理帧
    Boolean replayInvalid = false;  ///< 当前重放输入是否已被判定不一致
    Boolean liveSceneSeen = false;        ///< 已接收实时动态场景的会话不可在途中回退离线模式
    std::uint64_t lastLiveSceneVersion = 0; ///< 已处理最新实时物理帧的版本高水位标记
    std::uint64_t lastTypedNativeFrameId = 0; ///< 用于防止重复物理帧推进踏板执行器
    ApaControlInputCache cachedInput;  ///< 上一已处理帧的输入快照
    ApaControlOutputCache cachedOutput;  ///< 上次处理的输出，供同帧重放
    ApaNativeLongitudinalState nativeLongitudinal;  ///< 原版纵向控制和踏板执行器的跨帧状态
    Real segmentStallElapsed = 0.0;      ///< 当前段连续停滞的有效新帧时长 (s)
    Boolean segmentStallTracking = false; ///< 当前段是否正在计时停滞
  };

  /** @brief 子模块集合 */
  struct Sub {
    CheckControlReplayAndClock checkReplay;      ///< 核验控帧时钟、重放与前置门控
    ComputeSegmentTrackingPose trackPose;        ///< 计算段内最近点、换向等待与终点停稳判据
    ProposeLongitudinalAndSteer proposeCmd;      ///< 试算原生纵向踏板与前轮转角限幅
    CheckSafetyAndCommit commitFrame;            ///< 安全校验、306 保护、指令仲裁与状态快照生成
  };
};

/**
 * @brief 独占全部 17 项控制状态与 10 项参数，纯前向编排四个无状态控制子元件
 */
class ExecuteSafeTracking : public FuncModule<ExecuteSafeTrackingTraits> {
 public:
  ExecuteSafeTracking(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            CheckControlReplayAndClock(CheckControlReplayAndClockTraits::Param{},
                CheckControlReplayAndClockTraits::State{}),
            ComputeSegmentTrackingPose(ComputeSegmentTrackingPoseTraits::Param{},
                ComputeSegmentTrackingPoseTraits::State{}),
            ProposeLongitudinalAndSteer(ProposeLongitudinalAndSteerTraits::Param{},
                ProposeLongitudinalAndSteerTraits::State{}),
            CheckSafetyAndCommit(CheckSafetyAndCommitTraits::Param{},
                CheckSafetyAndCommitTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 独占控制状态，编排重放核验、段内跟踪、纵横试算与安全提交
   * @cn_name 安全跟踪轨迹
   * @type component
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
