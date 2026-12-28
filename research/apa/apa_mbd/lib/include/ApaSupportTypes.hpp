#pragma once

#include "ApaScalarTypes.hpp"
#include <array>
#include <cstdint>

namespace apa {

/** @brief Bridge 协议已承载的 1112 执行反馈有界拷贝 */
struct NativeExecutionFeedbackData {
  Boolean present = false;               ///< 显式启用 1112 原版执行反馈契约
  std::array<char, 65> vehicleProfileId{};  ///< 原版车辆标定配置标识（以 NUL 结尾）
  std::uint64_t frameId = 0;  ///< 同帧 CARLA 物理反馈编号
  Real motionSpeed = 0.0;                 ///< 三维合速度幅值 (m/s)
  Real longitudinalAcceleration = 0.0;    ///< 车体前向轴纵向加速度 (m/s^2)
  Real roadGravityX = 0.0;                 ///< 世界坐标系 X 方向道路重力分量 (m/s^2)
  Real roadGravityY = 0.0;  ///< 世界坐标系 Y 方向的道路重力分量 (m/s^2)
  Real cycleTime = 0.0;                   ///< 实测物理步长周期 (s)
  Real steeringCommand = 0.0;             ///< 上一周期实际施加的前轮转角指令 (rad)
  Real maxAbsAcceleration = 0.0;         ///< 来自已验证控制标定表的纵向加速度正向限幅 (m/s^2)
  std::uint64_t recoveryId = 0;           ///< Bridge 已确认的恢复事务编号
  std::uint64_t stopEventId = 0;          ///< 观测到的停稳事件编号（独立于恢复事务编号）
  Boolean stopConfirmed = false;  ///< 本次恢复是否已收到对应的停稳确认
  Real stopStandstillDuration = 0.0;      ///< 该次停稳事件的持续保持时长 (s)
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
  NativeExecutionFeedbackData native{};  ///< 随该物理帧携带的原版执行反馈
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
  Real minTurningRadius = 0.0;            ///< 请求最小转弯半径，<=0 时回退默认标称半径 (m)
  Boolean needHybridFusion = false;       ///< 几何有解时是否继续启用混合A*候选融合择优
  Boolean taskValid = false;              ///< 任务有效性
};

/** @brief 用于原生在线安全检查的同帧世界坐标 XY 障碍物轮廓 */
struct LiveObstacle {
  Integer vertexCount = 0;                ///< 按边界序排列的严格凸多边形顶点数 (3..8)
  std::array<Real, 8> vertexX{};           ///< 顶点世界坐标 X (m)
  std::array<Real, 8> vertexY{};           ///< 顶点世界坐标 Y (m)
  Real velocityX = 0.0;                   ///< 世界坐标系 X 向速度 (m/s)
  Real velocityY = 0.0;                   ///< 世界坐标系 Y 向速度 (m/s)
  std::array<char, 97> sourceId{};         ///< 原始障碍物身份标识（以 NUL 结尾）
};

/** @brief 同帧动态障碍物实时场景快照 */
struct LiveScene {
  Boolean present = false;                ///< false 选择离线安全检查，true 表示启用实时场景（可含 0 个障碍物）
  std::uint64_t version = 0;               ///< 同一控制会话内随新物理帧严格递增的版本号
  Integer obstacleCount = 0;               ///< obstacles 数组中已占用的有效障碍物条目数 (0..512)
  std::array<LiveObstacle, 512> obstacles{}; ///< 障碍物轮廓集合（不含自车）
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
  Integer virtualLineCount = 0;           ///< 原生虚拟边界数量，与硬边界独立存储
  std::array<Real, 64> virtualLineStartX{};  ///< 虚拟边界起点 X (m)
  std::array<Real, 64> virtualLineStartY{};  ///< 虚拟边界起点 Y (m)
  std::array<Real, 64> virtualLineEndX{};  ///< 虚拟边界终点 X (m)
  std::array<Real, 64> virtualLineEndY{};  ///< 虚拟边界终点 Y (m)

  LiveScene liveScene{};  ///< 该物理帧用于动态安全检查的世界坐标场景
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
  Real recoveryPrefixLength = 0.0;        ///< 已接纳恢复前缀的长度，非独立路径 (m)
  Boolean hasTaskGoal = false;            ///< 是否携带任务级真实目标位姿参考
  Real taskTargetX = 0.0;                 ///< 任务目标世界坐标 X (m)
  Real taskTargetY = 0.0;                 ///< 任务目标世界坐标 Y (m)
  Real taskTargetYaw = 0.0;               ///< 任务目标世界航向角 (rad)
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
  Integer apaState = 0;                   ///< 主状态 (0:空闲, 1:规划中, 2:跟踪中, 3:恢复中, 4:完成, 5:失败, 6:输入故障)
  Integer recoveryState = 0;              ///< 恢复状态 (0:None, 1:Hold, 2:Observe, 3:Wait, 4:PlanPrefix, 5:Aborted)
  Boolean allowPlanning = false;          ///< 是否触发/允许路径规划
  Boolean allowTracking = false;          ///< 是否允许运动控制
  Boolean requestRecovery = false;        ///< 是否需要执行净距恢复前缀
  Real recoveryRemainingDistance = 0.0;   ///< 恢复前缀剩余可用距离 (m)
  Real recoveryElapsedTime = 0.0;         ///< 恢复动作持续计时 (s)
  Integer currentManeuverIndex = 0;       ///< 当前执行折返段序号
  std::uint64_t recoveryId = 0;            ///< 随停稳请求一并发布的本地恢复事务编号
  std::uint64_t pathVersion = 0;           ///< 当前任务内单调递增的路径版本号
};

/** @brief 已校验的世界坐标恢复规划快照，不携带进程或原生指针 */
struct RecoveryPlanningSnapshot {
  DecisionContextData decisionContext;  ///< 恢复事务与已用时间
  VehicleFeedbackData feedback;        ///< 同帧原生停稳反馈
  ParkingTaskData task;                 ///< 当前泊车任务及目标
  EnvironmentObstacleData environment; ///< 同帧世界坐标场景
};

/** @brief 顶层输出与诊断发布数据 */
struct PublishReportData {
  Integer systemState = 0;                ///< 对外发布系统状态
  Integer errorCode = 0;                  ///< 诊断错误码 (0:正常)
  Real progressPercent = 0.0;             ///< 泊车完成进度 (0~100%)
  ActuatorCommand actuator{};             ///< 最终执行器输出指令
  Boolean active = false;                 ///< APA活跃使能标志
  Integer recoveryState = 0;              ///< 类型化输出所表示的既有恢复阶段
  std::uint64_t recoveryId = 0;  ///< 当前恢复流程的编号 (0: 未建立)
  std::uint64_t pathVersion = 0;  ///< 当前任务已接纳路径的版本号
};

/** @brief 无状态预处理输出，帧序与提交仍由跟踪状态所有者判断 */
struct ControlFramePreparationData {
  Boolean nativePresent = false;        ///< 输入携带原生执行反馈
  Boolean sampleMatches = false;        ///< 样本满足标识、帧号、周期及坡度约束
  Real roadGravityAlongHeading = 0.0;    ///< 沿车辆航向投影的重力加速度 (m/s^2)
};

/** @brief 控制模块同帧重放比对输入快照 */
struct ApaControlInputCache {
  VehicleFeedbackData feedback{};         ///< 校验后的车辆后轴反馈
  ParkingPathData path{};                 ///< 已接纳的执行路径
  EnvironmentObstacleData environment{};  ///< 环境障碍物快照
  DecisionContextData decisionContext{};  ///< 决策状态机上下文
  Boolean resetTaskState = false;         ///< 任务状态复位请求
};

/** @brief 控制模块同帧重放缓存输出 */
struct ApaControlOutputCache {
  MotionControlCommand controlCmd{};      ///< 跟踪控制指令
  ActuatorCommand actuatorCmd{};          ///< 底层执行器油门/刹车/转向指令
  Boolean trackingFinished = false;       ///< 当前路径跟踪完成标志
  Boolean emergencyTriggered = false;     ///< 安全阻断或段尾停滞触发紧急制动
  Integer errorCode = 0;                  ///< 控制错误诊断码（305：恢复前缀不可执行，306：段尾停稳未到位）
  Boolean committedProjectionValid = false; ///< 原版控制提案投影是否有效
  Integer committedSegmentStartIndex = -1;  ///< 当前接纳挡位段起始点索引
  Integer committedSegmentEndIndex = -1;    ///< 当前接纳挡位段终止点索引
  Real committedSegmentProgressM = 0.0;     ///< 当前挡位段沿程投影进度 (m)
};

/** @brief 原版纵向控制与踏板执行器跨帧记忆状态 */
struct ApaNativeLongitudinalState {
  std::array<Real, 5> lastSample{};       ///< 上一已接纳物理帧的执行器反馈量
  Boolean selected = false;               ///< 是否已启用原版纵向控制模式
  Boolean lastSampleValid = false;        ///< 上一帧的原版反馈量是否有效
  Boolean holdPending = false;            ///< 是否在等待制动保持确认
  Real lastSpeed = 0.0;                   ///< 原版纵向控制记忆车速 (m/s)
  Integer terminalLatch = 0;              ///< 原版末端控制锁存状态
  Real integralError = 0.0;               ///< 原版纵向误差积分状态
  Real lastAcceleration = 0.0;            ///< 上一周期加速度指令 (m/s^2)
  Real bias = 0.0;                        ///< 原版执行器学习到的驱动偏置
  Real throttle = 0.0;                    ///< 油门踏板开度 (0~1)
  Real brake = 0.0;                       ///< 制动踏板开度 (0~1)
  Real filteredAcceleration = 0.0;        ///< 滤波后的纵向加速度 (m/s^2)
  Integer direction = 0;                  ///< 当前行驶方向符号 (1: 前进, -1: 倒车, 0: 未知)
  Boolean overspeed = false;              ///< 超速故障是否已锁存
  Boolean launchHold = false;             ///< 是否需要起步制动保持
  Integer projectionIndex = 0;            ///< 上次接纳的投影在线段内的索引
  Real projectionProgress = 0.0;         ///< 上次接纳的投影沿当前挡位段的距离 (m)
  Boolean cuspBrakeLatched = false;       ///< 换向点进入制动区后的制动锁存状态
  Boolean progressStallTracking = false;  ///< 驱动期净进展停滞计时激活标志
  Real progressBestM = 0.0;               ///< 当前挡位段已达到的最高有效沿程进度高水位 (m)
  Real progressStallElapsed = 0.0;        ///< 当前段驱动期连续无有效进展累计时长 (s)
  Integer recoilFrames = 0;               ///< 驱动期内连续反向微动帧数计数
};

/** @brief 控帧时钟、重放核验与前置门控的阶段间上下文 */
struct ControlReplayContextData {
  Boolean validFeedback = false;              ///< 底盘反馈、时钟与位姿有效性标志
  Boolean sameTick = false;                   ///< 当前帧与上帧时间戳相同标志
  Boolean fresh = false;                      ///< 当前帧为首帧或时间戳严格前进标志
  Boolean replayHit = false;                  ///< 同帧幂等重放命中标志
  Boolean nextReplayInvalid = false;          ///< 更新后的同帧重放失效标志
  Boolean pathChanged = false;                ///< 决策路径版本号发生变化标志
  Boolean nativeSelected = false;             ///< 会话是否已启用原版纵向控制标志
  Boolean sampleValid = false;                ///< 当前原生物理样本校验通过标志
  std::array<Real, 5> sample{};               ///< 当前原生物理样本五元组快照
  Boolean cycleMatches = false;               ///< 原生样本周期与时间戳步长匹配标志
  Boolean motionStopped = false;              ///< 停稳保持允许使用 P 挡与手刹标志
  Boolean liveContinuous = false;             ///< 在线场景版本连续性校验通过标志
  Boolean validPath = false;                  ///< 当前路径合法性标志
  Boolean validScene = false;                 ///< 当前环境场景合法性标志
  Boolean trackingBranchActive = false;       ///< 是否进入跟踪试算与安全检查主分支
  Integer earlyErrorCode = 0;                 ///< 前置门控直接拦截的错误码 (0: 无拦截)
  Boolean earlyEmergency = false;             ///< 前置拦截是否需要置位紧急制动标志
  Boolean nativeFeedbackActive = false;       ///< 是否存在随帧原生执行反馈
  Boolean nativeSampleMatches = false;        ///< 原生反馈是否通过帧序与预处理核验
  Real preparedRoadGravityAlongHeading = 0.0; ///< 预处理沿航向投影的道路重力分量 (m/s^2)
  Integer workingTargetIndex = 0;             ///< 经复位与路径切换更新后的目标点索引
  Integer workingSegmentStartIndex = 0;       ///< 经复位与路径切换更新后的段起点索引
  Real workingLastTimestamp = 0.0;            ///< 经复位更新后的上帧时间戳 (s)
  Boolean workingClockInitialized = false;    ///< 经复位更新后的时钟初始化标志
  Boolean workingLiveSceneSeen = false;       ///< 经复位更新后的实时场景会话标志
  std::uint64_t workingLastLiveSceneVersion = 0; ///< 经复位更新后的实时场景高水位版本
  std::uint64_t workingLastTypedNativeFrameId = 0; ///< 经复位更新后的最新原生帧号
  Real workingLastSteerOutput = 0.0;          ///< 经复位更新后的上一转向输出 (rad)
  Real workingSegmentStallElapsed = 0.0;      ///< 经复位更新后的停滞累计时长 (s)
  Boolean workingSegmentStallTracking = false; ///< 经复位更新后的停滞计时激活标志
  Real prevFeedbackSpeed = 0.0;               ///< 供离线加速度差分的上帧车速 (m/s)
  ActuatorCommand holdActuatorCmd{};          ///< 预初始化的安全制动保持执行器指令
  ApaControlOutputCache replayOutput{};       ///< 命中同帧重放时直接复用的缓存输出
  ApaNativeLongitudinalState workingNative{}; ///< 经复位与路径切换更新后的原生纵向状态
};

/** @brief 路径段投影、换向等待与终点停稳判定的阶段间上下文 */
struct SegmentTrackingContextData {
  Boolean active = false;                     ///< 当前上下文是否由有效跟踪分支生成
  Integer retained = 0;                       ///< 本帧路径扫描前的起始保留索引
  Integer nearest = 0;                        ///< 当前挡位段内距自车最近的轨迹点索引
  Integer segmentStart = 0;                   ///< 当前挡位段起点索引
  Integer segmentEnd = 0;                     ///< 当前挡位段终点索引
  Integer cusp = 0;                           ///< 换向目标点或末段终点索引
  Integer target = 0;                         ///< 沿当前段前视选取的跟踪目标索引
  Integer gear = 0;                           ///< 当前跟踪段的目标挡位
  Boolean gearBoundary = false;               ///< 当前段末尾是否为挡位换向边界
  Boolean stationary = false;                 ///< 车辆当前是否满足停稳速度门限
  Boolean validGoalParams = false;            ///< 终点与停稳标定参数合法性标志
  Boolean goalHoldConfirmed = false;          ///< 终点停稳保持时长确认标志
  Boolean shiftHoldConfirmed = false;         ///< 换挡停稳保持时长确认标志（保底 0.20 s）
  Boolean waitingAtCusp = false;              ///< 是否在换向点容差范围内等待换挡
  Boolean travelled = false;                  ///< 是否已从当前段起点驶出最小判定距离
  Boolean canShiftAtCusp = false;             ///< 是否允许在换向点请求换挡
  Boolean nearGoal = false;                   ///< 是否进入末段终点距离容差范围
  Boolean poseReached = false;                ///< 是否同时满足终点距离与航向容差
  Boolean terminalHold = false;               ///< 是否在终点容差内保持静止避免微动起步
  Boolean stopAtGoal = false;                 ///< 是否执行终点零速停车指令
  Boolean mayDrive = false;                   ///< 是否满足同挡位同方向驱动条件
  Real speed = 0.0;                           ///< 自车速度幅值 (m/s)
  Real configuredLimit = 0.0;                 ///< 标定配置的当前工况速度上限 (m/s)
  Real limit = 0.0;                           ///< 施加恢复上限钳制后的速度上限 (m/s)
  Real endpointYaw = 0.0;                     ///< 终点航向相对自车航向误差 (rad)
  Real endpointDistance = 0.0;                ///< 自车后轴到终点距离 (m)
  Real steeringRefSpeed = 0.0;                ///< 转向试算用的停车前参考速度幅值 (m/s)
  Real postStopTargetSpeed = 0.0;             ///< 施加停车与换向等待置零后的目标速度 (m/s)
  Real referenceCurvature = 0.0;              ///< 目标点参考曲率 (1/m)
  Real longitudinalError = 0.0;               ///< 车体前向轴目标位置误差 (m)
  Real lateralError = 0.0;                    ///< 车体横向轴目标位置误差 (m)
  Real headingError = 0.0;                    ///< 目标点切线相对车体航向误差 (rad)
  Boolean cuspBrakeLatched = false;           ///< 本周期更新后的换向制动锁存状态
  Real segmentProgressM = 0.0;                ///< 当前挡位段内沿参考折线的投影进度 (m)
  Real goalYaw = 0.0;                         ///< 统一目标参考航向误差 (rad)
  Real goalDistance = 0.0;                    ///< 统一目标参考二维距离 (m)
  Integer nextRecoilFrames = 0;               ///< 本周期更新后的连续反向微动帧数计数
};

/** @brief 原生纵向指令试算的阶段间上下文 */
struct LongitudinalCommandContextData {
  Boolean active = false;                     ///< 当前上下文是否由有效纵向试算生成
  Boolean proposeNative = false;              ///< 本帧是否执行原版纵向控制试算
  Boolean proposalValid = false;              ///< 原版纵向试算提案有效性标志
  Boolean overspeedLatched = false;           ///< 试算后是否已触发或保持超速锁存
  Real targetSpeed = 0.0;                     ///< 纵向试算后的目标车速 (m/s)
  Real proposalCurvature = 0.0;               ///< 原生投影参考曲率 (1/m)
  Real proposalLongitudinalError = 0.0;       ///< 原生投影车体前向误差 (m)
  Real proposalLateralError = 0.0;            ///< 原生投影车体横向误差 (m)
  Real proposalHeadingError = 0.0;            ///< 原生投影航向误差 (rad)
  Real proposalRemaining = 0.0;               ///< 原生投影计算的当前段剩余距离 (m)
  Real proposalProgress = 0.0;                ///< 原生投影计算的当前段沿程进度 (m)
  Real proposalAcceleration = 0.0;            ///< 原生提案目标纵向加速度 (m/s^2)
  Real proposalThrottle = 0.0;                ///< 原生提案油门踏板开度 (0~1)
  Real proposalBrake = 1.0;                   ///< 原生提案制动踏板开度 (0~1)
  ApaNativeLongitudinalState proposedNativeState{}; ///< 原生提案待提交的纵向状态快照
};

/** @brief 安全扫掠、超速锁存与 306 停滞评估的阶段间上下文 */
struct ControlSafetyGuardContextData {
  Boolean active = false;                     ///< 当前上下文是否由有效跟踪安全评估生成
  Integer blocked = 0;                        ///< 安全或停滞拦截错误码 (0: 放行)
  Boolean overspeedLatched = false;           ///< 本帧传递的超速锁存标志
  Boolean nextStallTracking = false;          ///< 更新后的停滞计时激活标志
  Real nextStallElapsed = 0.0;                ///< 更新后的停滞累计时长 (s)
  Boolean nextProgressStallTracking = false;  ///< 更新后的驱动期净进展停滞计时激活标志
  Real nextProgressBestM = 0.0;               ///< 更新后的当前段有效沿程进度高水位 (m)
  Real nextProgressStallElapsed = 0.0;        ///< 更新后的驱动期连续无有效进展累计时长 (s)
};

/** @brief 原生纵向试算与转向限幅结果的阶段间上下文 */
struct ControlProposalContextData {
  Boolean active = false;                     ///< 当前上下文是否由有效试算分支生成
  Boolean proposeNative = false;              ///< 本帧是否执行原版纵向控制试算
  Boolean proposalValid = false;              ///< 原版纵向试算提案有效性标志
  Boolean steerValid = false;                 ///< 转向限幅试算有效性标志
  Boolean overspeedLatched = false;           ///< 试算后是否已触发或保持超速锁存
  Real targetSpeed = 0.0;                     ///< 纵横向试算后的最终目标车速 (m/s)
  Real limitedSteer = 0.0;                    ///< 限幅及速率限制后的前轮转角指令 (rad)
  Real steeringLateralError = 0.0;            ///< 经原生投影覆盖后的横向误差 (m)
  Real steeringHeadingError = 0.0;            ///< 经原生投影覆盖后的航向误差 (rad)
  Real proposalRemaining = 0.0;               ///< 原生投影计算的当前段剩余距离 (m)
  Real proposalProgress = 0.0;                ///< 原生投影计算的当前段沿程进度 (m)
  Real proposalAcceleration = 0.0;            ///< 原生提案目标纵向加速度 (m/s^2)
  Real proposalThrottle = 0.0;                ///< 原生提案油门踏板开度 (0~1)
  Real proposalBrake = 1.0;                   ///< 原生提案制动踏板开度 (0~1)
  ApaNativeLongitudinalState proposedNativeState{}; ///< 原生提案待提交的纵向状态快照
};

/** @brief 决策时钟校验、同帧重放与任务复位的阶段间上下文 */
struct DecisionReplayContextData {
  Boolean useCache = false;                  ///< 是否命中同帧重放缓存
  Boolean processingAllowed = false;         ///< 当前帧是否允许推进决策状态机
  Real dt = 0.0;                             ///< 相对上一物理帧的时间增量 (s)
  Integer enteringState = 0;                 ///< 本周期进入主状态迁移前的起始状态
  Integer currentState = 0;                  ///< 内部主状态：空闲、规划、跟踪、恢复、完成或失败
  Integer activeTaskId = 0;                  ///< 当前活跃任务标识
  Real standstillTimer = 0.0;                ///< 车辆连续静止累计时间 (s)
  Real recoveryTimer = 0.0;                  ///< 恢复动作累计耗时 (s)
  Boolean pathAccepted = false;              ///< 是否已接纳有效路径
  ParkingPathData storedPath{};              ///< 锁存的执行路径
  Real lastTimestamp = 0.0;                  ///< 上一周期时间戳 (s)
  Boolean clockInitialized = false;          ///< 是否已有供时序校验的物理帧
  Boolean nativeMode = false;                ///< 当前任务锁定的反馈契约模式
  Integer latchedError = 0;                  ///< 当前任务锁存的决策错误码
  std::uint64_t recoveryId = 0;              ///< 当前恢复流程的编号
  std::uint64_t pathVersion = 0;             ///< 当前任务已接纳路径的版本号
  std::uint64_t recoveryRequestFrame = 0;    ///< 发出恢复停稳请求时的物理帧号
  Real nextRecoveryAttempt = 0.0;            ///< 允许下一次重试的仿真时间 (s)
  Integer failedRecoveryAttempts = 0;        ///< 本次恢复中已失败的规划次数
  Integer consecutiveStallRecoveries = 0;    ///< 连续无明显位姿进展的恢复次数
  Integer totalRecoveryCycles = 0;           ///< 当前任务累计恢复次数
};

/** @brief 决策主状态迁移（空闲/规划/跟踪/故障）的阶段间上下文 */
struct DecisionPrimaryContextData {
  Boolean useCache = false;                  ///< 是否命中同帧重放缓存
  Boolean processingAllowed = false;         ///< 当前帧是否允许推进决策状态机
  Real dt = 0.0;                             ///< 相对上一物理帧的时间增量 (s)
  Integer enteringState = 0;                 ///< 本周期进入主状态迁移前的起始状态
  Integer currentState = 0;                  ///< 内部主状态：空闲、规划、跟踪、恢复、完成或失败
  Integer activeTaskId = 0;                  ///< 当前活跃任务标识
  Real standstillTimer = 0.0;                ///< 车辆连续静止累计时间 (s)
  Real recoveryTimer = 0.0;                  ///< 恢复动作累计耗时 (s)
  Boolean pathAccepted = false;              ///< 是否已接纳有效路径
  ParkingPathData storedPath{};              ///< 锁存的执行路径
  Real lastTimestamp = 0.0;                  ///< 上一周期时间戳 (s)
  Boolean clockInitialized = false;          ///< 是否已有供时序校验的物理帧
  Boolean nativeMode = false;                ///< 当前任务锁定的反馈契约模式
  Integer latchedError = 0;                  ///< 当前任务锁存的决策错误码
  std::uint64_t recoveryId = 0;              ///< 当前恢复流程的编号
  std::uint64_t pathVersion = 0;             ///< 当前任务已接纳路径的版本号
  std::uint64_t recoveryRequestFrame = 0;    ///< 发出恢复停稳请求时的物理帧号
  Real nextRecoveryAttempt = 0.0;            ///< 允许下一次重试的仿真时间 (s)
  Integer failedRecoveryAttempts = 0;        ///< 本次恢复中已失败的规划次数
  Integer consecutiveStallRecoveries = 0;    ///< 连续无明显位姿进展的恢复次数
  Integer totalRecoveryCycles = 0;           ///< 当前任务累计恢复次数
  Boolean allowPlanning = false;             ///< 主迁移阶段生成的规划许可
  Boolean allowTracking = false;             ///< 主迁移阶段生成的跟踪许可
  Boolean requestRecovery = false;           ///< 主迁移阶段生成的恢复请求标志
};

/** @brief 决策恢复握手判定后的阶段间上下文 */
struct DecisionRecoveryContextData {
  Boolean useCache = false;                  ///< 是否命中同帧重放缓存
  Boolean processingAllowed = false;         ///< 当前帧是否允许推进决策状态机
  Real dt = 0.0;                             ///< 相对上一物理帧的时间增量 (s)
  Integer enteringState = 0;                 ///< 本周期进入主状态迁移前的起始状态
  Integer currentState = 0;                  ///< 内部主状态：空闲、规划、跟踪、恢复、完成或失败
  Integer activeTaskId = 0;                  ///< 当前活跃任务标识
  Real standstillTimer = 0.0;                ///< 车辆连续静止累计时间 (s)
  Real recoveryTimer = 0.0;                  ///< 恢复动作累计耗时 (s)
  Boolean pathAccepted = false;              ///< 是否已接纳有效路径
  ParkingPathData storedPath{};              ///< 锁存的执行路径
  Real lastTimestamp = 0.0;                  ///< 上一周期时间戳 (s)
  Boolean clockInitialized = false;          ///< 是否已有供时序校验的物理帧
  Boolean nativeMode = false;                ///< 当前任务锁定的反馈契约模式
  Integer latchedError = 0;                  ///< 当前任务锁存的决策错误码
  std::uint64_t recoveryId = 0;              ///< 当前恢复流程的编号
  std::uint64_t pathVersion = 0;             ///< 当前任务已接纳路径的版本号
  std::uint64_t recoveryRequestFrame = 0;    ///< 发出恢复停稳请求时的物理帧号
  Real nextRecoveryAttempt = 0.0;            ///< 允许下一次重试的仿真时间 (s)
  Integer failedRecoveryAttempts = 0;        ///< 本次恢复中已失败的规划次数
  Integer consecutiveStallRecoveries = 0;    ///< 连续无明显位姿进展的恢复次数
  Integer totalRecoveryCycles = 0;           ///< 当前任务累计恢复次数
  Boolean allowPlanning = false;             ///< 恢复握手阶段更新后的规划许可
  Boolean allowTracking = false;             ///< 恢复握手阶段更新后的跟踪许可
  Boolean requestRecovery = false;           ///< 恢复握手阶段更新后的恢复请求标志
};

} // namespace apa
