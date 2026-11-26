#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ApaControlTraits 运动控制与执行器生成特征定义 */
struct ApaControlTraits {
  /** @brief 外部输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< Validated rear-axle feedback, with signed speed and road-wheel angle
    ParkingPathData path{};               ///< 已接纳的执行路径
    EnvironmentObstacleData environment{};///< 环境障碍物
    DecisionContextData decisionContext{};///< 决策状态机上下文
    Boolean resetTaskState = false;        ///< Reset the controller before processing this frame.
  };

  /** @brief 外部输出端口 */
  struct Output {
    MotionControlCommand controlCmd{};    ///< 跟踪控制指令
    ActuatorCommand actuatorCmd{};        ///< 底层执行器油门/刹车/转向指令
    Boolean trackingFinished = false;     ///< 当前路径跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 在线安全扫掠触发紧急制动
    Integer errorCode = 0;                ///< 301 blocked, 302 invalid input, 303 prediction unavailable, 304 overspeed
    Boolean committedProjectionValid = false; ///< A native control proposal was admitted.
    Integer committedSegmentStartIndex = -1;  ///< Inclusive index into the admitted path.
    Integer committedSegmentEndIndex = -1;    ///< Inclusive index into the admitted path.
    Real committedSegmentProgressM = 0.0;     ///< Native along-segment projection (m).
  };

  /** @brief Prototype tracking and static safety guard parameters. */
  struct Param {
    Real maxAllowedSteer = 0.55;          ///< 最大前轮转角限幅 (rad)
    Real maxSpeedNormal = 0.8;            ///< 正常泊车限速 (m/s)
    Real recoverySpeed = 0.15;            ///< 恢复前缀限速红线 (m/s)
    Real lateralKp = 1.2;                 ///< 横向误差比例增益
    Real headingKp = 1.5;                 ///< 航向误差比例增益
    Real safetyBrakeDist = 0.3;           ///< Reserved for legacy configuration compatibility
    Real lookaheadDistance = 0.8;         ///< 前视距离 (m)
  };

  /** @brief Accepted-frame tracking and replay state. */
  struct State {
    /** @brief Task-local native controller history; no vendor types in public headers. */
    struct NativeLongitudinal {
      std::array<Real, 5> lastSample{};  ///< 上一已接纳物理帧的执行器反馈量
      Boolean selected = false;  ///< 是否已启用原版纵向控制模式
      Boolean lastSampleValid = false;  ///< 上一帧的原版反馈量是否有效
      Boolean holdPending = false;  ///< 是否在等待制动保持确认
      Real lastSpeed = 0.0;  ///< 原版纵向控制记忆车速 (m/s)
      Integer terminalLatch = 0;  ///< 原版末端控制锁存状态
      Real integralError = 0.0;  ///< 原版纵向误差积分状态
      Real lastAcceleration = 0.0;  ///< 上一周期加速度指令 (m/s^2)
      Real bias = 0.0;  ///< 原版执行器学习到的驱动偏置
      Real throttle = 0.0;  ///< 油门踏板开度 (0~1)
      Real brake = 0.0;  ///< 制动踏板开度 (0~1)
      Real filteredAcceleration = 0.0;  ///< 滤波后的纵向加速度 (m/s^2)
      Integer direction = 0;  ///< 当前行驶方向符号 (1: 前进, -1: 倒车, 0: 未知)
      Boolean overspeed = false;  ///< 超速故障是否已锁存
      Boolean launchHold = false;  ///< 是否需要起步制动保持
    };
    Integer currentTargetIndex = 0;       ///< 当前追踪的离散轨迹点索引
    Integer segmentStartIndex = 0;        ///< First point in the last acknowledged gear segment
    Real lastTimestamp = 0.0;             ///< 上一物理反馈时间戳（用于幂等防重放）
    Real lateralIntegral = 0.0;           ///< Reserved for legacy state compatibility
    Real lastSteerOutput = 0.0;           ///< 上一时刻转向输出（用于平滑滤波）
    Real lastThrottleOutput = 0.0;        ///< Reserved for legacy state compatibility
    Real lastBrakeOutput = 0.0;           ///< Reserved for legacy state compatibility
    Boolean clockInitialized = false;  ///< 是否已有供时序校验的物理帧
    Boolean replayInvalid = false;  ///< 当前重放输入是否已被判定不一致
    Boolean liveSceneSeen = false;        ///< A session that has received live input cannot fall back mid-session
    std::uint64_t lastLiveSceneVersion = 0; ///< High-water mark on fresh feedback frames
    std::uint64_t lastTypedNativeFrameId = 0; ///< Prevents a repeated physical frame from advancing pedals.
    Input cachedInput{};  ///< 上一已处理帧的输入快照
    Output cachedOutput{};  ///< 上次处理的输出，供同帧重放
    NativeLongitudinal nativeLongitudinal{};  ///< 原版纵向控制和踏板执行器的跨帧状态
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
   * @brief Native live or offline static safety, stopped gear change and path following.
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
