#include "ApaSystem.hpp"
#include "ApaSystemSupport.hpp"
#include "ApaSystemWorkerSupport.hpp"

namespace apa {

/**
 * @brief 全局串联输入校验、任务与恢复决策、路径规划、运动控制及发布协议全流水线
 * @cn_name 自动泊车系统编排组件
 * @type component
 * @tag_level0 自动泊车库
 * @tag_level1 系统包
 * @tag_level2 系统编排组
 * @version 1.0
 * @date 2026-11-20
 * @author aide
 */
void ApaSystem::run(const Input& input, Output& output) {
  system_detail::syncPlanningSession(this, param_, state_, sub_);
  ValidateInputTraits::Input valIn;
  valIn.feedback = input.feedback;
  valIn.task = input.task;
  valIn.environment = input.environment;
  ValidateInputTraits::Output valOut;
  sub_.validateInput.run(valIn, valOut);

  const Boolean repeated = state_.hasFrame && input.feedback.timestamp == state_.lastTimestamp;
  const Boolean newTaskId = !repeated && input.task.taskId > state_.activeTask.taskId;
  const Boolean nativeStreamContinues = !state_.hasFrame ||
      input.feedback.native.present == state_.lastFeedback.native.present ||
      (newTaskId && input.feedback.native.present);
  const Boolean newTask = valOut.valid && newTaskId && nativeStreamContinues;
  if (newTask) {
    system_detail::cancelPlanningWorker(this);
    state_ = State{};
    state_.activeTask = input.task;
  }
  if (state_.latchedInputError == 0) {
    state_.latchedInputError = system_detail::checkInputFrameConsistency(
        valOut.valid, valOut.errorCode, input.task, state_.activeTask,
        input.feedback, state_.lastFeedback, input.environment, state_.lastScene,
        state_.hasFrame, repeated, nativeStreamContinues);
    if (state_.latchedInputError != 0) {
      system_detail::cancelPlanningWorker(this);
      state_.lastPlannedPath = {};
      state_.hasNewPlan = false;
      state_.trackingFinished = false;
      state_.emergencyTriggered = false;
    }
  }

  if (state_.latchedInputError != 0) {
    output = Output{};
    system_detail::buildLatchedFaultOutput(input.feedback, valOut.validatedFeedback,
        valOut.valid, repeated, state_.hasFrame, state_.lastFeedback.gear,
        state_.latchedInputError, output.report, output.actuatorCmd);
    state_.cachedOutput = output;
  } else if (repeated) {
    output = state_.cachedOutput;
  } else {
    const Boolean useWorker = param_.usePlanningWorker || valOut.validatedFeedback.native.present;
    if (useWorker) {
      system_detail::verifyWorkerPlan(this, valOut.validatedFeedback, valOut.validatedTask,
          valOut.validatedEnvironment, sub_.apaPlanning.getSub().recoveryPlan.getParam(),
          sub_.apaPlanning.getSub().evaluateCandidates, state_.lastPlannedPath, state_.hasNewPlan);
    }
    ApaDecisionTraits::Input decIn;
    decIn.feedback = valOut.validatedFeedback;
    decIn.task = valOut.validatedTask;
    decIn.plannedPath = state_.lastPlannedPath;
    decIn.pathReceived = state_.hasNewPlan;
    decIn.trackingFinished = state_.trackingFinished;
    decIn.emergencyTriggered = state_.emergencyTriggered;
    decIn.resetTaskState = newTask;
    state_.hasNewPlan = false;
    ApaDecisionTraits::Output decOut;
    sub_.apaDecision.run(decIn, decOut);

    if (decOut.allowPlanning) {
      ApaPlanningTraits::Input planIn;
      planIn.feedback = valOut.validatedFeedback;
      planIn.task = valOut.validatedTask;
      planIn.environment = valOut.validatedEnvironment;
      planIn.decisionContext = decOut.context;
      if (useWorker) {
        system_detail::advancePlanningWorker(this, param_.planningWorkerTimeout, planIn,
            state_.lastPlannedPath, state_.hasNewPlan);
      } else {
        ApaPlanningTraits::Output planOut;
        sub_.apaPlanning.run(planIn, planOut);
        state_.lastPlannedPath = planOut.plannedPath;
        state_.hasNewPlan = true;
      }
    } else {
      system_detail::cancelPlanningWorker(this);
      state_.lastPlannedPath = {};
    }

    ApaControlTraits::Input ctrlIn;
    ctrlIn.feedback = valOut.validatedFeedback;
    ctrlIn.path = decOut.acceptedPath;
    ctrlIn.environment = valOut.validatedEnvironment;
    ctrlIn.decisionContext = decOut.context;
    ctrlIn.resetTaskState = newTask || decOut.allowPlanning;
    ApaControlTraits::Output ctrlOut;
    sub_.apaControl.run(ctrlIn, ctrlOut);
    state_.trackingFinished = ctrlOut.trackingFinished;
    state_.emergencyTriggered = ctrlOut.emergencyTriggered;

    PublishOutputTraits::Input pubIn;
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
    PublishOutputTraits::Output pubOut;
    sub_.publishOutput.run(pubIn, pubOut);

    output.report = pubOut.report;
    output.actuatorCmd = ctrlOut.actuatorCmd;
    output.systemActive = pubOut.systemActive;
    state_.hasFrame = true;
    state_.lastTimestamp = input.feedback.timestamp;
    state_.lastFeedback = input.feedback;
    state_.lastScene = input.environment;
    state_.cachedOutput = output;
  }
  system_detail::recordPlanningSession(this, state_);
}

} // namespace apa
