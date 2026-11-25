#include "ApaSystem.hpp"
#include "ApaNativeCandidate.hpp"
#include <cmath>

namespace apa {
namespace {
Boolean sameTask(const ParkingTaskData& a, const ParkingTaskData& b) {
  return a.parkingAction == b.parkingAction && a.targetSlotKind == b.targetSlotKind &&
      a.targetX == b.targetX && a.targetY == b.targetY && a.targetYaw == b.targetYaw &&
      a.slotLength == b.slotLength && a.slotWidth == b.slotWidth &&
      a.slotPoint1X == b.slotPoint1X && a.slotPoint1Y == b.slotPoint1Y &&
      a.slotPoint2X == b.slotPoint2X && a.slotPoint2Y == b.slotPoint2Y &&
      a.slotPoint3X == b.slotPoint3X && a.slotPoint3Y == b.slotPoint3Y &&
      a.slotPoint4X == b.slotPoint4X && a.slotPoint4Y == b.slotPoint4Y &&
      a.slotEntranceEdge == b.slotEntranceEdge;
}

Boolean sameFeedback(const VehicleFeedbackData& a, const VehicleFeedbackData& b) {
  return a.vehicleX == b.vehicleX && a.vehicleY == b.vehicleY && a.vehicleYaw == b.vehicleYaw &&
      a.speed == b.speed && a.yawRate == b.yawRate && a.steerAngle == b.steerAngle &&
      a.gear == b.gear && a.standstill == b.standstill && a.standstillDuration == b.standstillDuration &&
      a.native == b.native;
}

Boolean sameScene(const EnvironmentObstacleData& a, const EnvironmentObstacleData& b) {
  Boolean same = a.obstaclePointCount == b.obstaclePointCount &&
      a.boundaryLineCount == b.boundaryLineCount && a.virtualLineCount == b.virtualLineCount &&
      a.liveScene == b.liveScene;
  for (Integer i = 0; same && i < a.obstaclePointCount; ++i) {
    same = a.pointX[i] == b.pointX[i] && a.pointY[i] == b.pointY[i];
  }
  for (Integer i = 0; same && i < a.boundaryLineCount; ++i) {
    same = a.lineStartX[i] == b.lineStartX[i] && a.lineStartY[i] == b.lineStartY[i] &&
        a.lineEndX[i] == b.lineEndX[i] && a.lineEndY[i] == b.lineEndY[i];
  }
  for (Integer i = 0; same && i < a.virtualLineCount; ++i) {
    same = a.virtualLineStartX[i] == b.virtualLineStartX[i] && a.virtualLineStartY[i] == b.virtualLineStartY[i] &&
        a.virtualLineEndX[i] == b.virtualLineEndX[i] && a.virtualLineEndY[i] == b.virtualLineEndY[i];
  }
  return same;
}

Boolean atPathStart(const ParkingPathData& path, const VehicleFeedbackData& feedback) {
  constexpr Real tau = 6.283185307179586;
  return feedback.standstill && std::abs(feedback.speed) <= 0.02 &&
      std::hypot(feedback.vehicleX - path.pointX[0], feedback.vehicleY - path.pointY[0]) <= 0.1 &&
      std::abs(std::remainder(feedback.vehicleYaw - path.pointYaw[0], tau)) <= 0.05;
}

ClearanceRecoveryPlan::Input recoverySnapshot(const ApaPlanning::Input& frozen) {
  ClearanceRecoveryPlan::Input snapshot{};
  snapshot.requestRecovery = frozen.decisionContext.requestRecovery;
  snapshot.decisionContext = frozen.decisionContext;
  snapshot.feedback = frozen.feedback;
  snapshot.task = frozen.task;
  snapshot.environment = frozen.environment;
  return snapshot;
}
}

void ApaSystem::resetState() {
  planner_.cancel();
  FuncModule::resetState();
  sub_.validateInput.resetState();
  sub_.apaDecision.resetState();
  sub_.apaPlanning.resetState();
  sub_.apaControl.resetState();
  sub_.publishOutput.resetState();
}

void ApaSystem::setState(const State& state) {
  planner_.cancel();
  FuncModule::setState(state);
}

void ApaSystem::setParam(const Param& param) {
  if (param.usePlanningWorker != param_.usePlanningWorker ||
      param.planningWorkerTimeout != param_.planningWorkerTimeout) {
    planner_.cancel();
    state_.hasNewPlan = false;
    state_.lastPlannedPath = {};
  }
  FuncModule::setParam(param);
}

void ApaSystem::resetParam() { setParam(Param{}); }

void ApaSystem::advanceWorker(const ApaPlanning::Input& input) {
  ApaPlanning::Output result{};
  Boolean finished = false;
  if (planner_.running()) {
    const auto status = planner_.poll(result);
    finished = status != planning::Worker::Status::Running;
    if (finished && status != planning::Worker::Status::Complete) {
      result.plannedPath.candidateRejected = true;
      result.plannedPath.errorType = status == planning::Worker::Status::Timeout ? 67 : 66;
    }
  } else {
    Boolean started = false;
    try { started = planner_.start(input, param_.planningWorkerTimeout); } catch (...) {}
    if (!started) {
      finished = true;
      result.plannedPath.candidateRejected = true;
      result.plannedPath.errorType = 66;
    }
  }
  if (finished) {
    state_.lastPlannedPath = result.plannedPath;
    state_.hasNewPlan = true;
  }
}

/**
 * @brief 全局串联输入校验、任务与恢复决策、路径规划、运动控制及发布协议全流水线
 * @cn_name 自动泊车系统编排组件
 * @type block
 * @tag_level0 自动泊车库
 * @tag_level1 系统包
 * @tag_level2 系统编排组
 * @tag_level3 全局闭环
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaSystem::run(const Input& input, Output& output) {
  // 1. 调度输入数据契约校验元件 (Atomic)
  ValidateInputTraits::Input valIn{};
  valIn.feedback = input.feedback;
  valIn.task = input.task;
  valIn.environment = input.environment;
  ValidateInputTraits::Output valOut{};
  sub_.validateInput.run(valIn, valOut);

  const Boolean repeated = state_.hasFrame && input.feedback.timestamp == state_.lastTimestamp;
  const Boolean newTaskId = !repeated && input.task.taskId > state_.activeTask.taskId;
  const Boolean nativeStreamContinues = !state_.hasFrame ||
      input.feedback.native.present == state_.lastFeedback.native.present ||
      (newTaskId && input.feedback.native.present);
  const Boolean newTask = valOut.valid && newTaskId && nativeStreamContinues;
  if (newTask) {
    planner_.cancel();
    state_ = State{};
    state_.activeTask = input.task;
  }
  const auto& live = input.environment.liveScene;
  const Boolean liveMetadataValid = !live.present ||
      (live.version > 0 && live.obstacleCount >= 0 &&
       live.obstacleCount <= static_cast<Integer>(live.obstacles.size()));
  const Boolean liveStreamContinues = !state_.hasFrame || !state_.lastScene.liveScene.present ||
      repeated || (live.present && live.version > state_.lastScene.liveScene.version);
  if (state_.latchedInputError == 0) {
    if (!valOut.valid) {
      state_.latchedInputError = valOut.errorCode;
    } else if (!liveMetadataValid || !liveStreamContinues || !nativeStreamContinues) {
      state_.latchedInputError = 4;
    } else if (input.task.taskId != state_.activeTask.taskId || !sameTask(input.task, state_.activeTask)) {
      state_.latchedInputError = 3;
    } else if (repeated && (!sameFeedback(input.feedback, state_.lastFeedback) ||
                           !sameScene(input.environment, state_.lastScene))) {
      state_.latchedInputError = 5;
    }
    if (state_.latchedInputError != 0) {
      planner_.cancel();
      state_.lastPlannedPath = {};
      state_.hasNewPlan = false;
      state_.trackingFinished = false;
      state_.emergencyTriggered = false;
    }
  }

  if (state_.latchedInputError != 0) {
    output = Output{};
    output.report.systemState = 6;
    output.report.errorCode = state_.latchedInputError;
    output.actuatorCmd.brakePedal = 1.0;
    const Boolean trustFeedback = valOut.valid && !repeated;
    const Boolean verifiedStop = trustFeedback && input.feedback.standstill &&
        std::abs(input.feedback.speed) <= 0.02 &&
        (!input.feedback.native.present || input.feedback.native.motionSpeed <= 0.02);
    Integer holdGear = state_.hasFrame ? state_.lastFeedback.gear : 0;
    if (trustFeedback) holdGear = valOut.validatedFeedback.gear;
    if (holdGear == 3 && !verifiedStop) holdGear = 0;
    output.actuatorCmd.gearCommand = holdGear;
    output.actuatorCmd.handbrake = verifiedStop && holdGear == 3;
    output.actuatorCmd.actuatorValid = true;
    output.report.actuator = output.actuatorCmd;
    state_.cachedOutput = output;
  } else if (repeated) {
    output = state_.cachedOutput;
  } else {
    const Boolean useWorker = param_.usePlanningWorker || valOut.validatedFeedback.native.present;
    if (useWorker && state_.hasNewPlan && state_.lastPlannedPath.planOk &&
        planner_.snapshot().decisionContext.requestRecovery) {
      const auto& path = state_.lastPlannedPath;
      const auto original = recoverySnapshot(planner_.snapshot());
      const Boolean verified = sub_.apaPlanning.getSub().recoveryPlan.revalidate(original,
          valOut.validatedFeedback, valOut.validatedEnvironment, path);
      if (!verified || path.recoveryPrefixLength != 0.0) {
        // Do not run a nonzero prefix until per-frame control owns the frozen allowance.
        state_.lastPlannedPath = {};
        state_.lastPlannedPath.candidateRejected = true;
        state_.lastPlannedPath.errorType = verified ? 68 : 65;
      }
    } else if (useWorker && state_.hasNewPlan && state_.lastPlannedPath.planOk) {
      const Boolean stoppedAtStart = atPathStart(state_.lastPlannedPath, valOut.validatedFeedback);
      const auto checked = stoppedAtStart ? planning::evaluateWorld(state_.lastPlannedPath,
          valOut.validatedTask, valOut.validatedEnvironment,
          sub_.apaPlanning.getSub().evaluateCandidates) : planning::CandidateAdmission{};
      state_.hasNewPlan = checked.path.planOk;
      state_.lastPlannedPath = checked.path;
    }
    // 2. 调度任务状态机与恢复决策元件 (Atomic) - 严格遵循离散时钟节拍
    ApaDecisionTraits::Input decIn{};
    decIn.feedback = valOut.validatedFeedback;
    decIn.task = valOut.validatedTask;
    decIn.plannedPath = state_.lastPlannedPath;
    decIn.pathReceived = state_.hasNewPlan;
    decIn.trackingFinished = state_.trackingFinished;
    decIn.emergencyTriggered = state_.emergencyTriggered;
    decIn.resetTaskState = newTask;
    state_.hasNewPlan = false; // 清除新路径待处理标志

    ApaDecisionTraits::Output decOut{};
    sub_.apaDecision.run(decIn, decOut);

    // 3. 当决策状态机允许规划时，调度路径规划主干组件 (Block)
    if (decOut.allowPlanning) {
      ApaPlanningTraits::Input planIn{};
      planIn.feedback = valOut.validatedFeedback;
      planIn.task = valOut.validatedTask;
      planIn.environment = valOut.validatedEnvironment;
      planIn.decisionContext = decOut.context;
      if (useWorker) {
        advanceWorker(planIn);
      } else {
        ApaPlanningTraits::Output planOut{};
        sub_.apaPlanning.run(planIn, planOut);
        state_.lastPlannedPath = planOut.plannedPath;
        state_.hasNewPlan = true;
      }
    } else {
      planner_.cancel();
      state_.lastPlannedPath = {};
    }

    // 4. 调度安全运动控制与执行器生成元件 (Atomic)
    ApaControlTraits::Input ctrlIn{};
    ctrlIn.feedback = valOut.validatedFeedback;
    ctrlIn.path = decOut.acceptedPath;
    ctrlIn.environment = valOut.validatedEnvironment;
    ctrlIn.decisionContext = decOut.context;
    ctrlIn.resetTaskState = newTask || decOut.allowPlanning;
    ApaControlTraits::Output ctrlOut{};
    sub_.apaControl.run(ctrlIn, ctrlOut);
    state_.trackingFinished = ctrlOut.trackingFinished;
    state_.emergencyTriggered = ctrlOut.emergencyTriggered;

    // 5. 调度输出发布与诊断协议元件 (Atomic)
    PublishOutputTraits::Input pubIn{};
    pubIn.decisionContext = decOut.context;
    pubIn.actuatorCmd = ctrlOut.actuatorCmd;
    pubIn.acceptedPath = decOut.acceptedPath;
    pubIn.validationErrorCode = valOut.errorCode;
    pubIn.decisionErrorCode = decOut.errorCode;
    pubIn.controlErrorCode = ctrlOut.errorCode;
    pubIn.committedProjectionValid = ctrlOut.committedProjectionValid;
    pubIn.committedSegmentStartIndex = ctrlOut.committedSegmentStartIndex;
    pubIn.committedSegmentEndIndex = ctrlOut.committedSegmentEndIndex;
    pubIn.committedSegmentProgressM = ctrlOut.committedSegmentProgressM;
    pubIn.resetTaskState = newTask;
    PublishOutputTraits::Output pubOut{};
    sub_.publishOutput.run(pubIn, pubOut);

    // 6. 聚合顶层输出（无 return，自然合流）
    output.report = pubOut.report;
    output.actuatorCmd = ctrlOut.actuatorCmd;
    output.systemActive = pubOut.report.active;
    state_.hasFrame = true;
    state_.lastTimestamp = input.feedback.timestamp;
    state_.lastFeedback = input.feedback;
    state_.lastScene = input.environment;
    state_.cachedOutput = output;
  }
}

} // namespace apa
