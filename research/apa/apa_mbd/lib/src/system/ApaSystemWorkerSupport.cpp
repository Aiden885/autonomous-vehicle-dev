#include "ApaSystemWorkerSupport.hpp"
#include "ApaNativeCandidate.hpp"
#include "ApaPlanningWorker.hpp"
#include "ApaRecoverySupport.hpp"
#include "ApaSystemSupport.hpp"

#include <mutex>
#include <unordered_map>

namespace apa::system_detail {
namespace {

struct WorkerSession {
  planning::Worker planner{};
  Boolean active = false;
  Boolean hadFrame = false;
  Real lastTimestamp = 0.0;
  Integer activeTaskId = 0;
  Boolean paramInitialized = false;
  ApaSystemTraits::Param lastParam{};
};

std::mutex& registryMutex() {
  static std::mutex mutex;
  return mutex;
}

std::unordered_map<const ApaSystem*, WorkerSession>& registry() {
  static std::unordered_map<const ApaSystem*, WorkerSession> sessions;
  return sessions;
}

} // namespace

void syncPlanningSession(const ApaSystem* owner, const ApaSystemTraits::Param& param,
    ApaSystemTraits::State& state, ApaSystemTraits::Sub& sub) {
  std::lock_guard<std::mutex> lock(registryMutex());
  auto& session = registry()[owner];
  if (!state.hasFrame && state.latchedInputError == 0 && state.activeTask.taskId == 0) {
    session.planner.cancel();
    if (session.active) {
      sub.validateInput.resetState();
      sub.apaDecision.resetState();
      sub.apaPlanning.resetState();
      sub.apaControl.resetState();
      sub.publishOutput.resetState();
      session.active = false;
    }
    session.hadFrame = false;
    session.lastTimestamp = 0.0;
    session.activeTaskId = 0;
  } else if (state.hasFrame != session.hadFrame || state.lastTimestamp != session.lastTimestamp ||
             state.activeTask.taskId != session.activeTaskId) {
    session.planner.cancel();
    session.hadFrame = state.hasFrame;
    session.lastTimestamp = state.lastTimestamp;
    session.activeTaskId = state.activeTask.taskId;
  }
  if (session.paramInitialized &&
      (param.usePlanningWorker != session.lastParam.usePlanningWorker ||
       param.planningWorkerTimeout != session.lastParam.planningWorkerTimeout)) {
    session.planner.cancel();
    state.hasNewPlan = false;
    state.lastPlannedPath = {};
  }
  session.lastParam = param;
  session.paramInitialized = true;
}

void recordPlanningSession(const ApaSystem* owner, const ApaSystemTraits::State& state) {
  std::lock_guard<std::mutex> lock(registryMutex());
  auto& session = registry()[owner];
  session.active = true;
  session.hadFrame = state.hasFrame;
  session.lastTimestamp = state.lastTimestamp;
  session.activeTaskId = state.activeTask.taskId;
}

void cancelPlanningWorker(const ApaSystem* owner) {
  std::lock_guard<std::mutex> lock(registryMutex());
  auto it = registry().find(owner);
  if (it != registry().end()) {
    it->second.planner.cancel();
  }
}

void advancePlanningWorker(const ApaSystem* owner, Real timeoutSec,
    const ApaPlanning::Input& input, ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  std::lock_guard<std::mutex> lock(registryMutex());
  auto& planner = registry()[owner].planner;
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

void verifyWorkerPlan(const ApaSystem* owner, const VehicleFeedbackData& feedback,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    const ClearanceRecoveryPlan::Param& recoveryParam, EvaluateCandidates& evaluator,
    ParkingPathData& lastPlannedPath, Boolean& hasNewPlan) {
  ApaPlanning::Input frozen{};
  Boolean hasRecoverySnapshot = false;
  {
    std::lock_guard<std::mutex> lock(registryMutex());
    auto it = registry().find(owner);
    if (it != registry().end() && it->second.planner.snapshot().decisionContext.requestRecovery) {
      frozen = it->second.planner.snapshot();
      hasRecoverySnapshot = true;
    }
  }
  if (hasNewPlan && lastPlannedPath.planOk && hasRecoverySnapshot) {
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

} // namespace apa::system_detail
