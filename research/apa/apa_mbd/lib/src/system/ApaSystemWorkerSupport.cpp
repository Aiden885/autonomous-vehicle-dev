#include "ApaSystemWorkerSupport.hpp"
#include "ApaNativeCandidate.hpp"
#include "ApaRecoverySupport.hpp"
#include "ApaSystem.hpp"
#include "ApaSystemSupport.hpp"

namespace apa {
namespace system_detail {

void advancePlanningWorker(planning::Worker& planner, Real timeoutSec,
    const ApaPlanning::Input& input, ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  ApaPlanning::Output result{};
  Boolean finished = false;
  if (planner.running()) {
    const auto status = planner.poll(result);
    finished = status != planning::Worker::Status::Running;
    if (finished && status != planning::Worker::Status::Complete) {
      result.plannedPath.candidateRejected = true;
      result.plannedPath.errorType = status == planning::Worker::Status::Timeout ? 67 : 66;
    }
  } else {
    Boolean started = false;
    try { started = planner.start(input, timeoutSec); } catch (...) {}
    if (!started) {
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

void verifyWorkerPlan(const planning::Worker& planner, const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    const ClearanceRecoveryPlan::Param& recoveryParam, EvaluateCandidates& evaluator,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  if (hasNewPlan && lastPlannedPath.planOk &&
      planner.snapshot().decisionContext.requestRecovery) {
    const auto& frozen = planner.snapshot();
    const recovery_support::RecoverySnapshot original{
        frozen.decisionContext, frozen.feedback, frozen.task, frozen.environment};
    const recovery_support::RecoveryParams params{
        recoveryParam.prefixLength, recoveryParam.recoverySpeed, recoveryParam.maxRecoveryTimeout};
    const Boolean verified = recovery_support::revalidateRecovery(
        original, feedback, environment, params, lastPlannedPath);
    if (!verified || lastPlannedPath.recoveryPrefixLength != 0.0) {
      // Do not run a nonzero prefix until per-frame control owns the frozen allowance.
      lastPlannedPath = {};
      lastPlannedPath.candidateRejected = true;
      lastPlannedPath.errorType = verified ? 68 : 65;
    }
  } else if (hasNewPlan && lastPlannedPath.planOk) {
    const Boolean stoppedAtStart = atPathStart(lastPlannedPath, feedback);
    const auto checked = stoppedAtStart
        ? planning::evaluateWorld(lastPlannedPath, task, environment, evaluator)
        : planning::CandidateAdmission{};
    hasNewPlan = checked.path.planOk;
    lastPlannedPath = checked.path;
  }
}

} // namespace system_detail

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

} // namespace apa
