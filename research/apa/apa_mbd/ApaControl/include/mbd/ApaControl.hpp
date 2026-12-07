#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaControlFrame.hpp"
#include <cmath>
#include <iterator>

namespace apa {

/** @brief ApaControlTraits 运动控制与执行器生成特征定义 */
struct ApaControlTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 经校验的后轴底盘反馈，含带符号车速与前轮转角
    ParkingPathData path{};               ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};///< 环境障碍物
    DecisionContextData decisionContext{};///< 决策状态机上下文
    Boolean resetTaskState = false;        ///< 处理本帧前复位控制器状态
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    MotionControlCommand controlCmd{};    ///< 跟踪控制指令
    ActuatorCommand actuatorCmd{};        ///< 底层执行器油门/刹车/转向指令
    Boolean trackingFinished = false;     ///< 当前路径跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 在线安全扫掠触发紧急制动
    Integer errorCode = 0;                ///< 错误码 (301:阻断, 302:输入非法, 303:预测不可用, 304:超速)
    Boolean committedProjectionValid = false; ///< 是否已接纳原生控制提案
    Integer committedSegmentStartIndex = -1;  ///< 已接纳路径段的闭区间起始索引
    Integer committedSegmentEndIndex = -1;    ///< 已接纳路径段的闭区间终止索引
    Real committedSegmentProgressM = 0.0;     ///< 原生沿当前路径段的投影进度 (m)
  };

  /** @brief 原型跟踪控制与静态安全防护参数配置 */
  struct Param {
    Real maxAllowedSteer = 0.6598714414429312; ///< 最大前轮转角限幅 (rad)
    Real maxSpeedNormal = 0.8;            ///< 正常泊车限速 (m/s)
    Real recoverySpeed = 0.15;            ///< 恢复前缀限速红线 (m/s)
    Real lateralKp = 1.2;                 ///< 横向误差比例增益
    Real headingKp = 1.5;                 ///< 航向误差比例增益
    Real safetyBrakeDist = 0.3;           ///< 预留，兼容历史安全制动距离配置
    Real lookaheadDistance = 0.8;         ///< 前视距离 (m)
  };

  /** @brief 已接纳物理帧跟踪记忆与重放一致性状态 */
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
    ApaControlInputCache cachedInput{};  ///< 上一已处理帧的输入快照
    ApaControlOutputCache cachedOutput{};  ///< 上次处理的输出，供同帧重放
    ApaNativeLongitudinalState nativeLongitudinal{};  ///< 原版纵向控制和踏板执行器的跨帧状态
  };

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 路径闭环跟踪、在线安全扫掠与执行器动态生成原子组件
 */
class ApaControl : public FuncModule<ApaControlTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 执行原生在线安全或离线静态安全检查、停稳换挡与路径跟踪控制
   * @cn_name 安全运动控制与执行元件
   * @type element
   * @tag_level0 自动泊车库
   * @tag_level1 控制包
   * @tag_level2 跟踪控制组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
