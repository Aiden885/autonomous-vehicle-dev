#pragma once

#include "FuncModule.hpp"
#include <array>
#include <cstdint>

namespace apa {

/** @brief Bounded copy of 1112 feedback already carried by the Bridge protocol. */
struct NativeExecutionFeedbackData {
  Boolean present = false;               ///< Explicitly select the 1112 feedback contract.
  std::array<char, 65> vehicleProfileId{};
  std::uint64_t frameId = 0;
  Real motionSpeed = 0.0;                 ///< 3D speed magnitude (m/s).
  Real longitudinalAcceleration = 0.0;    ///< Acceleration on the forward vehicle axis (m/s²).
  Real roadGravityX = 0.0;                 ///< World-frame road gravity (m/s²).
  Real roadGravityY = 0.0;
  Real cycleTime = 0.0;                   ///< Measured physics interval (s).
  Real steeringCommand = 0.0;             ///< Last actually applied front wheel command (rad).
  Real maxAbsAcceleration = 0.0;         ///< Positive limit from the verified control calibration (m/s²).
  std::uint64_t recoveryId = 0;           ///< Recovery transaction acknowledged by the Bridge.
  std::uint64_t stopEventId = 0;          ///< Observed stop event, distinct from the recovery token.
  Boolean stopConfirmed = false;
  Real stopStandstillDuration = 0.0;      ///< Hold duration of that specific stop event (s).

  Boolean operator==(const NativeExecutionFeedbackData& other) const {
    return present == other.present && (!present ||
        (vehicleProfileId == other.vehicleProfileId && frameId == other.frameId &&
         motionSpeed == other.motionSpeed && longitudinalAcceleration == other.longitudinalAcceleration &&
         roadGravityX == other.roadGravityX && roadGravityY == other.roadGravityY &&
         cycleTime == other.cycleTime && steeringCommand == other.steeringCommand &&
         maxAbsAcceleration == other.maxAbsAcceleration && recoveryId == other.recoveryId &&
         stopEventId == other.stopEventId && stopConfirmed == other.stopConfirmed &&
         stopStandstillDuration == other.stopStandstillDuration));
  }
};

/** @brief 车辆高频底盘状态反馈数据 */
struct VehicleFeedbackData {
  Real vehicleX = 0.0;                    ///< 车辆后轴中心 X (m)
  Real vehicleY = 0.0;                    ///< 车辆后轴中心 Y (m)
  Real vehicleYaw = 0.0;                  ///< 车辆航向角 (rad)
  Real speed = 0.0;                       ///< 车速 (m/s)
  Real yawRate = 0.0;                     ///< 横摆角速度 (rad/s)
  Real steerAngle = 0.0;                  ///< 前轮转角 (rad)
  Integer gear = 0;                       ///< 挡位 (0:N, 1:D, 2:R, 3:P)
  Boolean standstill = false;             ///< 车辆是否完全静止
  Real standstillDuration = 0.0;          ///< 持续静止时间 (s)
  Real timestamp = 0.0;                   ///< 反馈时间戳 (s)
  Boolean valid = false;                  ///< 底盘信号合法性标志
  NativeExecutionFeedbackData native{};
};

/** @brief 目标车位与任务几何数据 */
struct ParkingTaskData {
  Integer taskId = 0;                     ///< 任务流水号
  Integer parkingAction = 1;              ///< 动作：1-泊入(Park In), 2-泊出(Park Out)
  Integer targetSlotKind = 1;             ///< 车位类型：1-垂直VT, 2-平行HT, 3-斜列DTH, 4-头入VH
  Real targetX = 0.0;                     ///< 目标车位停止点 X (m)
  Real targetY = 0.0;                     ///< 目标车位停止点 Y (m)
  Real targetYaw = 0.0;                   ///< 目标车位停正航向 (rad)
  Real slotLength = 5.2;                  ///< 车位长度 (m)
  Real slotWidth = 2.4;                   ///< 车位宽度 (m)
  Real slotPoint1X = 0.0;                 ///< 车位角点1 X (m)
  Real slotPoint1Y = 0.0;                 ///< 车位角点1 Y (m)
  Real slotPoint2X = 0.0;                 ///< 车位角点2 X (m)
  Real slotPoint2Y = 0.0;                 ///< 车位角点2 Y (m)
  Real slotPoint3X = 0.0;                 ///< 车位角点3 X (m)
  Real slotPoint3Y = 0.0;                 ///< 车位角点3 Y (m)
  Real slotPoint4X = 0.0;                 ///< 车位角点4 X (m)
  Real slotPoint4Y = 0.0;                 ///< 车位角点4 Y (m)
  Integer slotEntranceEdge = 0;           ///< 车位入口边标识
  Boolean taskValid = false;              ///< 任务有效性
};

/** @brief 感知环境障碍物与边界数据（定长一维数组存储） */
struct EnvironmentObstacleData {
  Integer boundaryLineCount = 0;          ///< 有效边界线数量 (<=64)
  std::array<Real, 64> lineStartX{};      ///< 边界线起点 X (m)
  std::array<Real, 64> lineStartY{};      ///< 边界线起点 Y (m)
  std::array<Real, 64> lineEndX{};        ///< 边界线终点 X (m)
  std::array<Real, 64> lineEndY{};        ///< 边界线终点 Y (m)
  Integer obstaclePointCount = 0;         ///< 离散障碍点数量 (<=128)
  std::array<Real, 128> pointX{};         ///< 障碍点 X (m)
  std::array<Real, 128> pointY{};         ///< 障碍点 Y (m)
  Boolean environmentValid = false;       ///< 环境数据合法标志
  Integer virtualLineCount = 0;           ///< Native virtual boundaries, kept separate from hard boundaries.
  std::array<Real, 64> virtualLineStartX{};
  std::array<Real, 64> virtualLineStartY{};
  std::array<Real, 64> virtualLineEndX{};
  std::array<Real, 64> virtualLineEndY{};

  /** @brief Same-frame world XY obstacle footprints for native online safety. */
  struct LiveObstacle {
    Integer vertexCount = 0;              ///< Strictly convex polygon, vertices in boundary order (3..8)
    std::array<Real, 8> vertexX{};         ///< World X (m)
    std::array<Real, 8> vertexY{};         ///< World Y (m)
    Real velocityX = 0.0;                 ///< World X velocity (m/s)
    Real velocityY = 0.0;                 ///< World Y velocity (m/s)
    std::array<char, 97> sourceId{};       ///< Original obstacle identity; zero terminated.
    /** @brief Compares active vertices and velocity for replay validation. */
    Boolean operator==(const LiveObstacle& other) const {
      Boolean same = vertexCount == other.vertexCount && vertexCount >= 0 &&
          vertexCount <= static_cast<Integer>(vertexX.size()) &&
          velocityX == other.velocityX && velocityY == other.velocityY && sourceId == other.sourceId;
      for (Integer i = 0; same && i < vertexCount; ++i) {
        same = vertexX[i] == other.vertexX[i] && vertexY[i] == other.vertexY[i];
      }
      return same;
    }
  };

  struct LiveScene {
    Boolean present = false;              ///< False selects offline safety; true with zero obstacles is live
    std::uint64_t version = 0;             ///< Strictly increasing on fresh feedback frames within a control session
    Integer obstacleCount = 0;            ///< Number of occupied entries in obstacles (0..64)
    std::array<LiveObstacle, 64> obstacles{}; ///< Excludes ego

    /** @brief Compares the live payload, ignoring inactive entries and absent scenes. */
    Boolean operator==(const LiveScene& other) const {
      Boolean same = present == other.present;
      if (same && present) {
        same = version == other.version && obstacleCount == other.obstacleCount &&
            obstacleCount >= 0 && obstacleCount <= static_cast<Integer>(obstacles.size());
        for (Integer i = 0; same && i < obstacleCount; ++i) {
          same = obstacles[i] == other.obstacles[i];
        }
      }
      return same;
    }
  } liveScene{};
};

/** @brief 规划轨迹与点列数据 */
struct ParkingPathData {
  Boolean planOk = false;                 ///< 规划成功标志
  Integer errorType = 0;                  ///< 规划错误码 (0:正常)
  Integer pathType = 0;                   ///< 规划路径类别 (1:VT, 2:HT, 3:DTH, 4:VH, 5:Exit)
  Integer segmentCount = 0;               ///< 折返段数 (挡位切换次数)
  Real totalLength = 0.0;                 ///< 轨迹总长度 (m)
  Integer pointCount = 0;                 ///< 离散轨迹点总数 (<=100)
  std::array<Real, 100> pointX{};         ///< 轨迹点 X (m)
  std::array<Real, 100> pointY{};         ///< 轨迹点 Y (m)
  std::array<Real, 100> pointYaw{};       ///< 轨迹点切线航向 (rad)
  std::array<Real, 100> signedIntervalDistance{}; ///< 本点到下一点的有符号原生里程 (m)
  std::array<Real, 100> curvature{};      ///< 轨迹点曲率 (1/m)
  std::array<Integer, 100> gear{};        ///< 对应路段目标挡位 (1:D, 2:R)
  std::array<Real, 100> targetSpeed{};    ///< 建议限速 (m/s)
  Boolean candidateRejected = false;      ///< 是否被安全筛选门拦截
  Real candidateCost = 0.0;               ///< 候选综合评分代价
  Real recoveryPrefixLength = 0.0;        ///< Length of an admitted recovery prefix, never a standalone path.
};

/** @brief 控制计算与执行指令数据 */
struct MotionControlCommand {
  Real targetSteer = 0.0;                 ///< 期望前轮转角 (rad)
  Real targetSpeed = 0.0;                 ///< 期望目标线速度 (m/s)
  Real targetAcceleration = 0.0;          ///< 期望纵向加速度 (m/s^2)
  Integer targetGear = 0;                 ///< 期望挡位 (1:D, 2:R, 3:P)
  Boolean emergencyBrake = false;         ///< 紧急制动介入标志
  Real remainingDistance = 0.0;           ///< 本段剩余跟踪距离 (m)
  Real lateralError = 0.0;                ///< 当前横向跟踪误差 (m)
  Real headingError = 0.0;                ///< 当前航向跟踪误差 (rad)
  Boolean controlActive = false;          ///< 控制使能状态
};

/** @brief 底层执行器底层输出指令 */
struct ActuatorCommand {
  Real throttlePedal = 0.0;               ///< 油门踏板开度 (0.0~1.0)
  Real brakePedal = 0.0;                  ///< 制动踏板开度 (0.0~1.0)
  Real steeringTorque = 0.0;              ///< 方向盘转向扭矩 (Nm)
  Real targetSteerWheelAngle = 0.0;       ///< 方向盘转角指令 (rad)
  Integer gearCommand = 0;                ///< 执行挡位 (0:N, 1:D, 2:R, 3:P)
  Boolean handbrake = false;              ///< 电子手刹使能
  Boolean actuatorValid = false;          ///< 指令有效性
};

/** @brief 任务生命周期与恢复决策上下文数据 */
struct DecisionContextData {
  Integer apaState = 0;                   ///< 0 idle, 1 planning, 2 tracking, 3 recovery, 4 complete, 5 failed, 6 input fault
  Integer recoveryState = 0;              ///< 恢复状态 (0:None, 1:Hold, 2:Observe, 3:Wait, 4:PlanPrefix, 5:Aborted)
  Boolean allowPlanning = false;          ///< 是否触发/允许路径规划
  Boolean allowTracking = false;          ///< 是否允许运动控制
  Boolean requestRecovery = false;        ///< 是否需要执行净距恢复前缀
  Real recoveryRemainingDistance = 0.0;   ///< 恢复前缀剩余可用距离 (m)
  Real recoveryElapsedTime = 0.0;         ///< 恢复动作持续计时 (s)
  Integer currentManeuverIndex = 0;       ///< 当前执行折返段序号
  std::uint64_t recoveryId = 0;            ///< Local token published with the stop request.
  std::uint64_t pathVersion = 0;           ///< Monotonic within the current task.
};

/** @brief 顶层输出与诊断发布数据 */
struct PublishReportData {
  Integer systemState = 0;                ///< 对外发布系统状态
  Integer errorCode = 0;                  ///< 诊断错误码 (0:正常)
  Real progressPercent = 0.0;             ///< 泊车完成进度 (0~100%)
  ActuatorCommand actuator{};             ///< 最终执行器输出指令
  Boolean active = false;                 ///< APA活跃使能标志
  Integer recoveryState = 0;              ///< Existing recovery phase represented in the typed output.
  std::uint64_t recoveryId = 0;
  std::uint64_t pathVersion = 0;
};

} // namespace apa
