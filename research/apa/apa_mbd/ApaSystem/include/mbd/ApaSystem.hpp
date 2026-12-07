#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaPlanningDiagnostics.hpp"
#include "ApaDecision.hpp"
#include "ApaPlanning.hpp"
#include "ApaControl.hpp"

namespace apa {

/** @brief ApaSystemTraits 自动泊车顶层算法编排特征集合 */
struct ApaSystemTraits {
  /** @brief 顶层算法输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 校验后的底盘反馈位姿
    ParkingTaskData task{};               ///< 校验后的任务与车位定义
    EnvironmentObstacleData environment{};///< 校验后的感知环境与障碍物
    ParkingPathData plannedPath{};        ///< 上一帧规划或异步进程产出的候选轨迹
    Boolean pathReceived = false;         ///< 是否有新规划轨迹等待决策接纳
    Boolean trackingFinished = false;     ///< 上一帧控制反馈跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 上一帧控制反馈急停标志
    Boolean resetTaskState = false;       ///< 新任务或会话复位触发子模块状态清零
    Boolean enableSyncPlanning = true;    ///< 是否在编排内同步执行路径规划
  };

  /** @brief 顶层算法输出端口 */
  struct Output {
    Boolean allowPlanning = false;        ///< 决策本帧发出的规划许可信号
    DecisionContextData decisionContext{};///< 决策状态机上下文
    ParkingPathData acceptedPath{};       ///< 决策接纳并确认有效的执行路径
    Integer decisionErrorCode = 0;        ///< 决策错误诊断码
    ParkingPathData plannedPath{};        ///< 同步规划产出的候选轨迹
    Boolean planningSuccess = false;      ///< 同步规划成功标志
    Integer planningErrorCode = 0;        ///< 同步规划错误码
    ApaPlanningDiagnostics planningDiag{};///< 同步规划来源与故障明细
    MotionControlCommand controlCmd{};    ///< 运动跟踪控制指令
    ActuatorCommand actuatorCmd{};        ///< 底层执行器油门/刹车/转向指令
    Boolean trackingFinished = false;     ///< 控制输出跟踪完成标志
    Boolean emergencyTriggered = false;   ///< 控制输出紧急制动标志
    Integer controlErrorCode = 0;         ///< 控制错误诊断码
    Boolean committedProjectionValid = false; ///< 原版控制投影有效标志
    Integer committedSegmentStartIndex = -1;  ///< 已接纳路径段起始点索引
    Integer committedSegmentEndIndex = -1;    ///< 已接纳路径段终止点索引
    Real committedSegmentProgressM = 0.0;     ///< 已接纳路径段沿程投影进度 (m)
  };

  /** @brief 顶层复合组件无额外配置参数 */
  struct Param {};

  /** @brief 顶层复合组件无跨帧内部状态 */
  struct State {};

  /** @brief 核心算法级联子模块（决策、规划、控制） */
  struct Sub {
    ApaDecision apaDecision;  ///< 泊车任务和恢复决策子组件
    ApaPlanning apaPlanning;  ///< 路径规划主干复合子组件
    ApaControl apaControl;    ///< 安全运动控制和执行器子组件
  };
};

/**
 * @brief 自动泊车核心算法顶层顺序编排复合组件（Level 0 Block）
 */
class ApaSystem : public FuncModule<ApaSystemTraits> {
 public:
  ApaSystem(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ApaDecision(ApaDecisionTraits::Param{
                .standstillThreshold = 0.2,
                .maxRecoveryDuration = 15.0,
                .recoverySpeedLimit = 0.15,
                .goalDistTolerance = 0.10,
                .goalYawTolerance = 0.03490658503988659,
            }, ApaDecisionTraits::State{
                .currentState = 0,
                .activeTaskId = 0,
                .standstillTimer = 0.0,
                .recoveryTimer = 0.0,
                .pathAccepted = false,
                .storedPath = {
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
                .lastTimestamp = 0.0,
                .clockInitialized = false,
                .nativeMode = false,
                .latchedError = 0,
                .recoveryId = 0,
                .pathVersion = 0,
                .recoveryRequestFrame = 0,
                .nextRecoveryAttempt = 0.0,
                .failedRecoveryAttempts = 0,
                .cachedOutput = {
                  .allowPlanning = false,
                  .context = {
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
                  .acceptedPath = {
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
                  .errorCode = 0,
                },
            }),
            ApaPlanning(ApaPlanningTraits::Param{}, ApaPlanningTraits::State{}),
            ApaControl(ApaControlTraits::Param{
                .maxAllowedSteer = 0.6598714414429312,
                .maxSpeedNormal = 0.8,
                .recoverySpeed = 0.15,
                .lateralKp = 1.2,
                .headingKp = 1.5,
                .safetyBrakeDist = 0.3,
                .lookaheadDistance = 0.8,
            }, ApaControlTraits::State{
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
            }),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 纯顺序串联任务决策、条件使能规划与安全运动控制核心流水线
   * @cn_name 自动泊车系统编排组件
   * @type component
   * @tag_level0 自动泊车库
   * @tag_level1 系统包
   * @tag_level2 系统编排组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
