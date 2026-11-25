#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <limits>
#include <string_view>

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
      std::array<Real, 5> lastSample{};
      Boolean selected = false;
      Boolean lastSampleValid = false;
      Boolean holdPending = false;
      Real lastSpeed = 0.0;
      Integer terminalLatch = 0;
      Real integralError = 0.0;
      Real lastAcceleration = 0.0;
      Real bias = 0.0;
      Real throttle = 0.0;
      Real brake = 0.0;
      Real filteredAcceleration = 0.0;
      Integer direction = 0;
      Boolean overspeed = false;
      Boolean launchHold = false;
    };
    Integer currentTargetIndex = 0;       ///< 当前追踪的离散轨迹点索引
    Integer segmentStartIndex = 0;        ///< First point in the last acknowledged gear segment
    Real lastTimestamp = 0.0;             ///< 上一物理反馈时间戳（用于幂等防重放）
    Real lateralIntegral = 0.0;           ///< Reserved for legacy state compatibility
    Real lastSteerOutput = 0.0;           ///< 上一时刻转向输出（用于平滑滤波）
    Real lastThrottleOutput = 0.0;        ///< Reserved for legacy state compatibility
    Real lastBrakeOutput = 0.0;           ///< Reserved for legacy state compatibility
    Boolean clockInitialized = false;
    Boolean replayInvalid = false;
    Boolean liveSceneSeen = false;        ///< A session that has received live input cannot fall back mid-session
    std::uint64_t lastLiveSceneVersion = 0; ///< High-water mark on fresh feedback frames
    std::uint64_t lastTypedNativeFrameId = 0; ///< Prevents a repeated physical frame from advancing pedals.
    Input cachedInput{};
    Output cachedOutput{};
    NativeLongitudinal nativeLongitudinal{};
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

  /** @brief Measured same-frame feedback for an explicitly identified 1112 vehicle. */
  struct NativeLongitudinalFeedback {
    std::string_view vehicleProfileId;     ///< Must match the vendored calibration.
    Real motionSpeed = std::numeric_limits<Real>::quiet_NaN(); ///< Nonnegative 3D speed (m/s).
    Real longitudinalAcceleration = std::numeric_limits<Real>::quiet_NaN(); ///< Forward-axis acceleration (m/s^2).
    Real gravityAlongVehicle = std::numeric_limits<Real>::quiet_NaN(); ///< Projected road gravity (m/s^2).
    Real cycleTime = 0.0;                 ///< Accepted physics-frame interval (s).
    Real maxAbsAcceleration = 0.0;         ///< Verified positive task acceleration limit (m/s^2).
  };

  /**
   * @brief Use native longitudinal and pedal control with verified same-frame feedback.
   * @note With native mode selected, missing or invalid telemetry brakes until a valid
   *       fresh sample arrives. resetState() starts a new session, including its mode.
   *       Target speed remains a magnitude; target acceleration is signed on the vehicle axis.
   */
  void runWithNativeLongitudinal(const Input& input,
      const NativeLongitudinalFeedback& feedback, Output& output);

  /**
   * @brief Native live or offline static safety, stopped gear change and path following.
   * @cn_name 安全运动控制与执行元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 控制包
   * @tag_level2 跟踪控制组
   * @tag_level3 安全运动执行
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;

 private:
  void runFrame(const Input& input, const NativeLongitudinalFeedback* native, Output& output);
};

} // namespace apa
