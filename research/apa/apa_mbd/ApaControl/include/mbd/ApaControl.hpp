#pragma once

#include "ApaTypes.hpp"
#include "PrepareControlFrame.hpp"
#include "ExecuteSafeTracking.hpp"
#include "ArbitrateControlOutput.hpp"

namespace apa {

/** @brief ApaControl 接口与组件特征 */
struct ApaControlTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback;       ///< 经校验的后轴底盘反馈，含带符号车速与前轮转角
    ParkingPathData path;               ///< 已接纳的执行路径
    EnvironmentObstacleData environment;///< 环境障碍物
    DecisionContextData decisionContext;///< 决策状态机上下文
    Boolean resetTaskState = false;        ///< 处理本帧前复位控制器状态
  };

  /** @brief 输出端口 */
  struct Output {
    MotionControlCommand controlCmd;    ///< 跟踪控制指令
    ActuatorCommand actuatorCmd;        ///< 底层执行器油门/刹车/转向指令
    Boolean trackingFinished = false;     ///< 当前路径跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 在线安全扫掠触发紧急制动
    Integer errorCode = 0;                ///< 错误码 (301:阻断, 302:输入非法, 303:预测不可用, 304:超速, 305:恢复前缀不可执行, 306:段尾停稳未到位)
    Boolean committedProjectionValid = false; ///< 是否已接纳原生控制提案
    Integer committedSegmentStartIndex = -1;  ///< 已接纳路径段的闭区间起始索引
    Integer committedSegmentEndIndex = -1;    ///< 已接纳路径段的闭区间终止索引
    Real committedSegmentProgressM = 0.0;     ///< 原生沿当前路径段的投影进度 (m)
  };

  /** @brief 参数配置 */
  struct Param {};

  /** @brief 跨周期状态 */
  struct State {};

  /** @brief 子模块集合 */
  struct Sub {
    PrepareControlFrame prepareFrame;          ///< 无状态原生反馈预处理
    ExecuteSafeTracking executeTracking;       ///< 独占跟踪状态和安全提交
    ArbitrateControlOutput arbitrateOutput;     ///< 安全指令装配
  };
};

class ApaControl : public FuncModule<ApaControlTraits> {
 public:
  ApaControl(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            PrepareControlFrame(PrepareControlFrameTraits::Param{}, PrepareControlFrameTraits::State{}),
            ExecuteSafeTracking(ExecuteSafeTrackingTraits::Param{
                .maxAllowedSteer = 0.6598714414429312,
                .maxSpeedNormal = 0.8,
                .recoverySpeed = 0.15,
                .lateralKp = 1.2,
                .headingKp = 1.5,
                .safetyBrakeDist = 0.3,
                .lookaheadDistance = 0.8,
                .goalDistTolerance = 0.10,
                .goalYawTolerance = 0.03490658503988659,
                .standstillThreshold = 0.2,
            }, ExecuteSafeTrackingTraits::State{
                .currentTargetIndex = 0,
                .segmentStartIndex = 0,
                .lastTimestamp = 0.0,
                .lateralIntegral = 0.0,
                .lastSteerOutput = 0.0,
                .lastThrottleOutput = 0.0,
                .lastBrakeOutput = 0.0,
                .clockInitialized = false,
                .replayInvalid = false,
                .liveSceneSeen = false,
                .lastLiveSceneVersion = 0,
                .lastTypedNativeFrameId = 0,
                .cachedInput = {
                  .feedback = {
                    .vehicleX = 0.0,
                    .vehicleY = 0.0,
                    .vehicleYaw = 0.0,
                    .speed = 0.0,
                    .yawRate = 0.0,
                    .steerAngle = 0.0,
                    .gear = 0,
                    .standstill = false,
                    .standstillDuration = 0.0,
                    .timestamp = 0.0,
                    .valid = false,
                    .native = {
                      .present = false,
                      .vehicleProfileId = {'\0'},
                      .frameId = 0,
                      .motionSpeed = 0.0,
                      .longitudinalAcceleration = 0.0,
                      .roadGravityX = 0.0,
                      .roadGravityY = 0.0,
                      .cycleTime = 0.0,
                      .steeringCommand = 0.0,
                      .maxAbsAcceleration = 0.0,
                      .recoveryId = 0,
                      .stopEventId = 0,
                      .stopConfirmed = false,
                      .stopStandstillDuration = 0.0,
                    },
                  },
                  .path = {
                    .planOk = false,
                    .errorType = 0,
                    .pathType = 0,
                    .segmentCount = 0,
                    .totalLength = 0.0,
                    .pointCount = 0,
                    .pointX = {0.0},
                    .pointY = {0.0},
                    .pointYaw = {0.0},
                    .signedIntervalDistance = {0.0},
                    .curvature = {0.0},
                    .gear = {0},
                    .targetSpeed = {0.0},
                    .candidateRejected = false,
                    .candidateCost = 0.0,
                    .recoveryPrefixLength = 0.0,
                  },
                  .environment = {
                    .boundaryLineCount = 0,
                    .lineStartX = {0.0},
                    .lineStartY = {0.0},
                    .lineEndX = {0.0},
                    .lineEndY = {0.0},
                    .obstaclePointCount = 0,
                    .pointX = {0.0},
                    .pointY = {0.0},
                    .environmentValid = false,
                    .virtualLineCount = 0,
                    .virtualLineStartX = {0.0},
                    .virtualLineStartY = {0.0},
                    .virtualLineEndX = {0.0},
                    .virtualLineEndY = {0.0},
                    .liveScene = {
                      .present = false,
                      .version = 0,
                      .obstacleCount = 0,
                      .obstacles = {{{
                        .vertexCount = 0,
                        .vertexX = {0.0},
                        .vertexY = {0.0},
                        .velocityX = 0.0,
                        .velocityY = 0.0,
                        .sourceId = {'\0'},
                      }}},
                    },
                  },
                  .decisionContext = {
                    .apaState = 0,
                    .recoveryState = 0,
                    .allowPlanning = false,
                    .allowTracking = false,
                    .requestRecovery = false,
                    .recoveryRemainingDistance = 0.0,
                    .recoveryElapsedTime = 0.0,
                    .currentManeuverIndex = 0,
                    .recoveryId = 0,
                    .pathVersion = 0,
                  },
                  .resetTaskState = false,
                },
                .cachedOutput = {
                  .controlCmd = {
                    .targetSteer = 0.0,
                    .targetSpeed = 0.0,
                    .targetAcceleration = 0.0,
                    .targetGear = 0,
                    .emergencyBrake = false,
                    .remainingDistance = 0.0,
                    .lateralError = 0.0,
                    .headingError = 0.0,
                    .controlActive = false,
                  },
                  .actuatorCmd = {
                    .throttlePedal = 0.0,
                    .brakePedal = 0.0,
                    .steeringTorque = 0.0,
                    .targetSteerWheelAngle = 0.0,
                    .gearCommand = 0,
                    .handbrake = false,
                    .actuatorValid = false,
                  },
                  .trackingFinished = false,
                  .emergencyTriggered = false,
                  .errorCode = 0,
                  .committedProjectionValid = false,
                  .committedSegmentStartIndex = -1,
                  .committedSegmentEndIndex = -1,
                  .committedSegmentProgressM = 0.0,
                },
                .nativeLongitudinal = {
                  .lastSample = {0.0},
                  .selected = false,
                  .lastSampleValid = false,
                  .holdPending = false,
                  .lastSpeed = 0.0,
                  .terminalLatch = 0,
                  .integralError = 0.0,
                  .lastAcceleration = 0.0,
                  .bias = 0.0,
                  .throttle = 0.0,
                  .brake = 0.0,
                  .filteredAcceleration = 0.0,
                  .direction = 0,
                  .overspeed = false,
                  .launchHold = false,
                  .projectionIndex = 0,
                  .projectionProgress = 0.0,
                },
                .segmentStallElapsed = 0.0,
                .segmentStallTracking = false,
            }),
            ArbitrateControlOutput(ArbitrateControlOutputTraits::Param{}, ArbitrateControlOutputTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 依次准备控制帧、执行安全轨迹跟踪并装配输出
   * @cn_name 安全运动控制
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 跟踪控制组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
