#include "ApaRuntimeHost.hpp"
#include "ApaNativeCandidate.hpp"
#include "ApaRecoverySupport.hpp"
#include "ApaSystemSupport.hpp"
#include "EvaluateCandidates.hpp"

#include <cmath>

namespace apa::runtime {

ApaRuntimeHost::~ApaRuntimeHost() {
  cancelWorker();
}

void ApaRuntimeHost::cancelWorker() noexcept {
  worker_.cancel();
  hasWorkerSnapshot_ = false;
}

void ApaRuntimeHost::resetState() {
  cancelWorker();
  validator_.reset();
  publisher_.reset();
  system_.resetState();
  auto& sub = system_.getSub();
  sub.apaDecision.getSub().advanceState.resetState();
  sub.apaPlanning.resetState();
  sub.apaControl.getSub().executeTracking.resetState();
  state_ = State{};
}

void ApaRuntimeHost::setParam(const Param& param) {
  const Boolean workerConfigChanged =
      param.usePlanningWorker != param_.usePlanningWorker ||
      param.planningWorkerTimeout != param_.planningWorkerTimeout;
  param_ = param;
  if (workerConfigChanged) {
    cancelWorker();
    state_.lastPlannedPath = ParkingPathData{};
    state_.hasNewPlan = false;
  }
}

Boolean ApaRuntimeHost::workerRunning() const noexcept {
  return worker_.running();
}

void ApaRuntimeHost::verifyWorkerPlan(const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  if (!hasNewPlan || !lastPlannedPath.planOk) {
    return;
  }
  if (hasWorkerSnapshot_ && worker_.snapshot().decisionContext.requestRecovery) {
    const auto& frozen = worker_.snapshot();
    const recovery_support::RecoverySnapshot original{
        frozen.decisionContext, frozen.feedback, frozen.task, frozen.environment};
    const recovery_support::RecoveryParams params{
        param_.recoveryPrefixLength, param_.recoverySpeed, param_.maxRecoveryTimeout};
    const Boolean verified = recovery_support::revalidateRecovery(
        original, feedback, environment, params, lastPlannedPath);
    if (!verified || lastPlannedPath.recoveryPrefixLength != 0.0) {
      lastPlannedPath = ParkingPathData{};
      lastPlannedPath.candidateRejected = true;
      lastPlannedPath.errorType = verified ? 68 : 65;
    }
  } else {
    const Boolean stoppedAtStart = system_detail::atPathStart(lastPlannedPath, feedback);
    EvaluateCandidates evaluator{};
    const auto checked = stoppedAtStart
        ? planning::evaluateWorld(lastPlannedPath, task, environment, evaluator)
        : planning::CandidateAdmission{};
    hasNewPlan = checked.path.planOk;
    lastPlannedPath = checked.path;
  }
}

void ApaRuntimeHost::advanceWorkerPlan(const ApaPlanning::Input& planIn,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  ApaPlanning::Output result{};
  Boolean finished = false;
  if (worker_.running()) {
    const auto status = worker_.poll(result);
    finished = status != planning::Worker::Status::Running;
    if (finished && status != planning::Worker::Status::Complete) {
      result.plannedPath.candidateRejected = true;
      result.plannedPath.errorType = status == planning::Worker::Status::Timeout ? 67 : 66;
    }
  } else {
    hasWorkerSnapshot_ = false;
    Boolean started = false;
    try {
      started = worker_.start(planIn, param_.planningWorkerTimeout);
    } catch (...) {
      started = false;
    }
    if (started) {
      hasWorkerSnapshot_ = true;
    } else {
      finished = true;
      result.plannedPath.candidateRejected = true;
      result.plannedPath.errorType = 66;
    }
  }
  if (finished) {
    lastPlannedPath = result.plannedPath;
    hasNewPlan = true;
  }
}

void ApaRuntimeHost::run(const Input& input, Output& output) {
  if (!input.parkingEnabled && input.feedback.valid) {
    resetState();
    output = Output{};
    const auto& feedback = input.feedback;
    const Boolean stopped = feedback.standstill && std::abs(feedback.speed) <= 0.02 &&
        (!feedback.native.present || feedback.native.motionSpeed <= 0.02);
    const auto gear = feedback.gear;
    output.actuatorCmd.gearCommand = gear >= 0 && (gear <= 2 || (gear == 3 && stopped)) ? gear : 0;
    output.actuatorCmd.brakePedal = 1.0;
    output.actuatorCmd.handbrake = gear == 3 && stopped;
    output.actuatorCmd.actuatorValid = true;
    output.report.actuator = output.actuatorCmd;
    return;
  }

  const auto valOut = validator_.validate(
      input.feedback, input.task, input.environment, true);

  if (valOut.isNewTask) {
    cancelWorker();
    state_.lastPlannedPath = ParkingPathData{};
    state_.hasNewPlan = false;
  }

  state_.activeTaskId = valOut.activeTaskId;
  state_.latchedInputError = valOut.latchedInputError;

  if (valOut.latchedInputError != 0) {
    cancelWorker();
    state_.lastPlannedPath = ParkingPathData{};
    state_.hasNewPlan = false;
    state_.trackingFinished = false;
    state_.emergencyTriggered = false;
    output.report = valOut.faultReport;
    output.actuatorCmd = valOut.faultActuatorCmd;
    output.systemActive = false;
    state_.cachedOutput = output;
    return;
  }

  if (valOut.isRepeatedFrame) {
    output = state_.cachedOutput;
    return;
  }

  const Boolean useWorker = param_.usePlanningWorker || valOut.validatedFeedback.native.present;
  if (useWorker) {
    verifyWorkerPlan(valOut.validatedFeedback, valOut.validatedTask,
        valOut.validatedEnvironment, state_.lastPlannedPath, state_.hasNewPlan);
  }

  const Boolean keepFeedback = !valOut.isNewTask;
  ApaSystemTraits::Input sysIn{};
  sysIn.feedback = valOut.validatedFeedback;
  sysIn.task = valOut.validatedTask;
  sysIn.environment = valOut.validatedEnvironment;
  sysIn.plannedPath = state_.lastPlannedPath;
  sysIn.pathReceived = state_.hasNewPlan;
  sysIn.trackingFinished = keepFeedback && state_.trackingFinished;
  sysIn.emergencyTriggered = keepFeedback && state_.emergencyTriggered;
  sysIn.resetTaskState = valOut.isNewTask;
  sysIn.enableSyncPlanning = !useWorker;

  ApaSystemTraits::Output sysOut{};
  system_.run(sysIn, sysOut);

  if (sysOut.allowPlanning && !useWorker) {
    cancelWorker();
    state_.lastPlannedPath = sysOut.plannedPath;
    state_.hasNewPlan = true;
  } else if (sysOut.allowPlanning && useWorker) {
    ApaPlanningTraits::Input planIn{};
    planIn.feedback = valOut.validatedFeedback;
    planIn.task = valOut.validatedTask;
    planIn.environment = valOut.validatedEnvironment;
    planIn.decisionContext = sysOut.decisionContext;
    planIn.enabled = true;
    state_.hasNewPlan = false;
    advanceWorkerPlan(planIn, state_.lastPlannedPath, state_.hasNewPlan);
  } else {
    cancelWorker();
    state_.lastPlannedPath = ParkingPathData{};
    state_.hasNewPlan = false;
  }

  state_.trackingFinished = sysOut.trackingFinished;
  state_.emergencyTriggered = sysOut.emergencyTriggered;

  OutputPublisher::Input pubIn{};
  pubIn.decisionContext = sysOut.decisionContext;
  pubIn.actuatorCmd = sysOut.actuatorCmd;
  pubIn.acceptedPath = sysOut.acceptedPath;
  pubIn.validationErrorCode = valOut.errorCode;
  pubIn.decisionErrorCode = sysOut.decisionErrorCode;
  pubIn.controlErrorCode = sysOut.controlErrorCode;
  pubIn.committedProjectionValid = sysOut.committedProjectionValid;
  pubIn.committedSegmentStartIndex = sysOut.committedSegmentStartIndex;
  pubIn.committedSegmentEndIndex = sysOut.committedSegmentEndIndex;
  pubIn.committedSegmentProgressM = sysOut.committedSegmentProgressM;
  pubIn.resetTaskState = valOut.isNewTask;
  const auto pubOut = publisher_.publish(pubIn);

  output.report = pubOut.report;
  output.actuatorCmd = sysOut.actuatorCmd;
  output.systemActive = pubOut.systemActive;
  state_.hasFrame = true;
  state_.lastTimestamp = input.feedback.timestamp;
  state_.cachedOutput = output;
}

} // namespace apa::runtime
