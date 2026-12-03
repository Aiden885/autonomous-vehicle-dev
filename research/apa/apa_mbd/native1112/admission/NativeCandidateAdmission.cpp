#include "ApaNativeCandidate.hpp"
#include "ApaNativePathAssembly.hpp"
#include "BuildPlanResult.hpp"
#include "EvaluateCandidates.hpp"
#include "nativePlanning.h"
#ifdef APA_PLANNING_HAS_1112_PREDICTION
#include "typedPrediction.h"
#include <memory>
#else
struct Apa1112ExecutionPreview;
#endif
#include <cmath>
#include <mutex>
#include <cstring>
#include <tuple>

namespace apa::planning {
namespace {

constexpr Integer kNoCandidate = 42;
constexpr Integer kSweepCollision = 61;
static_assert(Apa1112MaxPath == std::tuple_size_v<decltype(NativeParkingSamples::x)>);
static_assert(Apa1112MaxLines == std::tuple_size_v<decltype(NativeParkingRequest::lineStartX)>);
static_assert(Apa1112MaxPoints == std::tuple_size_v<decltype(NativeParkingRequest::pointX)>);
struct Gate {
  const ParkingTaskData& task;
  const EnvironmentObstacleData& environment;
  BuildPlanResult builder{};
  EvaluateCandidates evaluator{};
  const Apa1112ExecutionPreview* preview = nullptr;
  Integer errorCode = 0;
};

// Make the resolved prelude usable only with the exact same target-frame request.
std::uint64_t requestFingerprint(const NativeParkingRequest& r) {
  std::uint64_t value = 14695981039346656037ull;
  const auto add = [&](std::uint64_t bits) { value = (value ^ bits) * 1099511628211ull; };
  const auto real = [&](Real n) {
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(n));
    std::memcpy(&bits, &n, sizeof(bits));
    add(bits);
  };
  add(r.parkingAction);
  add(r.slotKind);
  add(r.entranceEdge);
  add(r.lineCount);
  add(r.pointCount);
  real(r.startX); real(r.startY); real(r.startYaw); real(r.minRadius);
  real(r.corner1X); real(r.corner1Y); real(r.corner2X); real(r.corner2Y);
  real(r.corner3X); real(r.corner3Y); real(r.corner4X); real(r.corner4Y);
  for (Integer i = 0; i < r.lineCount && i < Apa1112MaxLines; ++i) {
    real(r.lineStartX[i]); real(r.lineStartY[i]); real(r.lineEndX[i]); real(r.lineEndY[i]);
  }
  for (Integer i = 0; i < r.pointCount && i < Apa1112MaxPoints; ++i) {
    real(r.pointX[i]); real(r.pointY[i]);
  }
  return value;
}

#ifdef APA_PLANNING_HAS_1112_PREDICTION
/** @brief Borrows the stage's fixed-size environment arrays for native snapshot creation. */
struct SceneView {
  std::array<Apa1112PredictionObstacle, Apa1112PredictionMaxObstacles> obstacles{};
  std::array<const char*, Apa1112PredictionMaxObstacles> sourceIds{};
  Apa1112ExecutionScene scene{};

  explicit SceneView(const EnvironmentObstacleData& environment) {
    const auto& live = environment.liveScene;
    for (Integer i = 0; i < live.obstacleCount && i < static_cast<Integer>(obstacles.size()); ++i) {
      const auto& shape = live.obstacles[i];
      obstacles[i] = {shape.vertexCount, shape.vertexX.data(), shape.vertexY.data(),
          shape.velocityX, shape.velocityY};
      sourceIds[i] = shape.sourceId.data();
    }
    scene = {{live.version, live.obstacleCount, obstacles.data(),
        environment.boundaryLineCount, environment.lineStartX.data(), environment.lineStartY.data(),
        environment.lineEndX.data(), environment.lineEndY.data(), environment.obstaclePointCount,
        environment.pointX.data(), environment.pointY.data()}, environment.virtualLineCount,
        environment.virtualLineStartX.data(), environment.virtualLineStartY.data(),
        environment.virtualLineEndX.data(), environment.virtualLineEndY.data(), sourceIds.data()};
  }
};

/** @brief Converts the unchanged world slot geometry to the prediction ABI. */
Apa1112ExecutionTask executionTask(const ParkingTaskData& task) {
  return {static_cast<std::uint64_t>(task.taskId), task.parkingAction, task.targetSlotKind,
      task.slotEntranceEdge, task.targetX, task.targetY, task.targetYaw,
      {task.slotPoint1X, task.slotPoint2X, task.slotPoint3X, task.slotPoint4X},
      {task.slotPoint1Y, task.slotPoint2Y, task.slotPoint3Y, task.slotPoint4Y}};
}

/** @brief Checks that target-frame geometry and world feedback describe the same start. */
Boolean consistentStart(const NativeParkingRequest& request, const ParkingTaskData& task) {
  const auto& world = request.worldFeedback;
  const Real c = std::cos(task.targetYaw), s = std::sin(task.targetYaw);
  const Real dx = world.vehicleX - task.targetX, dy = world.vehicleY - task.targetY;
  return std::hypot(dx * c + dy * s - request.startX, dy * c - dx * s - request.startY) <= 1.e-4 &&
      std::abs(std::remainder(world.vehicleYaw - task.targetYaw - request.startYaw,
        pathAssembly::kTwoPi)) <= 1.e-4;
}

/** @brief Freezes the same-frame inputs once before the native planner calls the gate. */
Apa1112ExecutionPreview* makePreview(const NativeParkingRequest& request,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment) {
  Apa1112ExecutionPreview* preview = nullptr;
  const auto& feedback = request.worldFeedback;
  if (feedback.valid && task.taskValid && task.taskId > 0 && environment.environmentValid &&
      environment.liveScene.present && consistentStart(request, task)) {
    const SceneView view{environment};
    const auto& native = feedback.native;
    const Apa1112ExecutionFeedback observed{native.vehicleProfileId.data(),
        static_cast<std::uint32_t>(native.vehicleProfileId.size()), native.frameId,
        feedback.vehicleX, feedback.vehicleY, feedback.vehicleYaw, feedback.speed,
        native.motionSpeed, native.longitudinalAcceleration, native.roadGravityX,
        native.roadGravityY, native.cycleTime, native.steeringCommand, native.maxAbsAcceleration,
        feedback.gear, feedback.standstill, native.recoveryId, native.stopEventId,
        native.stopConfirmed, native.stopStandstillDuration};
    const auto target = executionTask(task);
    preview = apa1112_create_execution_preview(&view.scene, &observed, &target);
  }
  return preview;
}
#endif

/** @brief Applies either the full execution preview or the legacy live candidate sweep. */
Integer checkLiveCandidate(const ParkingPathData& path, const ParkingTaskData& task,
    const EnvironmentObstacleData& environment, const Apa1112ExecutionPreview* preview) {
  Integer error = 0;
  if (preview || environment.liveScene.present) {
#ifdef APA_PLANNING_HAS_1112_PREDICTION
    const Apa1112PredictionCandidate candidate{path.pointCount, path.pathType, path.pointX.data(),
        path.pointY.data(), path.pointYaw.data(), path.gear.data(), task.targetX, task.targetY, task.targetYaw,
        path.signedIntervalDistance.data()};
    auto result = static_cast<std::int32_t>(Apa1112PredictionInvalid);
    if (preview) {
      result = apa1112_check_execution_preview(preview, &candidate);
    } else {
      const SceneView view{environment};
      const auto target = executionTask(task);
      const Boolean hasWorldSlot = task.taskId > 0 && task.slotEntranceEdge >= 1 &&
          task.slotEntranceEdge <= 4;
      result = apa1112_check_typed_world_candidate(&view.scene, &candidate,
          hasWorldSlot ? &target : nullptr);
    }
    if (result != Apa1112PredictionClear)
      error = result == Apa1112PredictionBlocked ? kSweepCollision : kLiveSceneUnavailable;
#else
    (void)path;
    (void)task;
    error = kLiveSceneUnavailable;
#endif
  }
  return error;
}

/** @brief Runs the MBD structural and static checks before the native world check. */
CandidateAdmission evaluateCandidate(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment, EvaluateCandidates& evaluator,
    const Apa1112ExecutionPreview* preview) {
  CandidateAdmission outcome{};
  if (path.planOk) {
    EvaluateCandidatesTraits::Output checked{};
    evaluator.run({.candidatePath = path, .environment = environment}, checked);
    outcome.errorCode = checked.passedSafetyGate
        ? checkLiveCandidate(checked.evaluatedPath, task, environment, preview) : checked.errorCode;
    if (outcome.errorCode == 0 && checked.passedSafetyGate) outcome.path = checked.evaluatedPath;
  } else {
    outcome.errorCode = kNoCandidate;
  }
  return outcome;
}

/** @brief Restores the candidate to the same world coordinates as scene and feedback. */
CandidateAdmission evaluateTransformed(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment, BuildPlanResult& builder,
    EvaluateCandidates& evaluator, const Apa1112ExecutionPreview* preview) {
  BuildPlanResultTraits::Output world{};
  builder.run({.localPath = path, .task = task}, world);
  return world.resultValid ? evaluateCandidate(world.finalPath, task, environment, evaluator, preview) :
      CandidateAdmission{.errorCode = kNoCandidate};
}

extern "C" bool mbdCheckNativeCandidate(const Apa1112Candidate* candidate, void* context) {
  auto& gate = *static_cast<Gate*>(context);
  NativeParkingSamples samples{};
  if (candidate->Count >= 2 && candidate->Count <= Apa1112MaxPath) {
    samples.count = candidate->Count;
    for (Integer i = 0; i < samples.count; ++i) {
      samples.x[i] = candidate->X[i];
      samples.y[i] = candidate->Y[i];
      samples.yaw[i] = candidate->Yaw[i];
      samples.odo[i] = candidate->Odo[i];
    }
  }
  const auto checked = evaluateTransformed(assembleNativePath(samples, gate.task),
      gate.task, gate.environment, gate.builder, gate.evaluator, gate.preview);
  if (checked.errorCode != 0 && (gate.errorCode == 0 || checked.errorCode == kSweepCollision)) {
    gate.errorCode = checked.errorCode;
  }
  return checked.path.planOk;
}

} // namespace

CandidateAdmission evaluateLocal(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    BuildPlanResult& builder, EvaluateCandidates& evaluator) {
  return evaluateTransformed(path, task, environment, builder, evaluator, nullptr);
}

CandidateAdmission evaluateWorld(const ParkingPathData& path,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    EvaluateCandidates& evaluator) {
  return evaluateCandidate(path, task, environment, evaluator, nullptr);
}

NativeParkingResult runCandidateStage(const NativeParkingRequest& request,
    const ParkingTaskData& task, const EnvironmentObstacleData& environment,
    NativeParkingStage stage, const NativeParkingPrelude& resolved,
    const NativeParkingResult* geometryIncumbent) {
  NativeParkingResult result{};
  const auto fingerprint = requestFingerprint(request);
  if (request.parkingAction != task.parkingAction || request.slotKind != task.targetSlotKind ||
      (stage == NativeParkingStage::Search &&
       (!resolved.valid || resolved.requestFingerprint != fingerprint))) {
    result.invalidSlot = true;
    return result;
  }
  Gate gate{task, environment};
#ifdef APA_PLANNING_HAS_1112_PREDICTION
  const std::unique_ptr<Apa1112ExecutionPreview, decltype(&apa1112_destroy_execution_preview)> preview{
      request.worldFeedback.native.present ? makePreview(request, task, environment) : nullptr,
      apa1112_destroy_execution_preview};
  gate.preview = preview.get();
  const Boolean unavailable = request.worldFeedback.native.present && !gate.preview;
#else
  const Boolean unavailable = request.worldFeedback.native.present || environment.liveScene.present;
#endif
  if (unavailable) {
    result.gateFault = kLiveSceneUnavailable;
    return result;
  }
  Apa1112PlanningRequest native{};
  native.Start = {request.startX, request.startY};
  native.StartYaw = request.startYaw;
  native.MinRadius = request.minRadius;
  native.ParkingAction = request.parkingAction;
  native.SlotKind = request.slotKind;
  native.EntranceEdge = request.entranceEdge;
  native.Corners[0] = {request.corner1X, request.corner1Y};
  native.Corners[1] = {request.corner2X, request.corner2Y};
  native.Corners[2] = {request.corner3X, request.corner3Y};
  native.Corners[3] = {request.corner4X, request.corner4Y};
  native.LineCount = request.lineCount;
  native.PointCount = request.pointCount;
  for (Integer i = 0; i < native.LineCount && i < Apa1112MaxLines; ++i) {
    native.Lines[i] = {{request.lineStartX[i], request.lineStartY[i]},
                       {request.lineEndX[i], request.lineEndY[i]}};
  }
  for (Integer i = 0; i < native.PointCount && i < Apa1112MaxPoints; ++i) {
    native.Points[i] = {request.pointX[i], request.pointY[i]};
  }
  const auto nativeStage = stage == NativeParkingStage::Geometry ? Apa1112StageGeometry
      : stage == NativeParkingStage::Search ? Apa1112StageSearch : Apa1112StageParkOut;
  Apa1112PlanningResult raw{};
  const Apa1112PlanningPrelude nativeResolved{resolved.valid, resolved.slotKind,
      resolved.entranceEdge, resolved.parkingSide, static_cast<float>(resolved.startX),
      static_cast<float>(resolved.startY), static_cast<float>(resolved.startYaw),
      static_cast<float>(resolved.targetYaw), static_cast<float>(resolved.entranceX),
      static_cast<float>(resolved.entranceY), static_cast<float>(resolved.minRadius)};
  Apa1112Candidate incumbent{};
  const Boolean hasIncumbent = stage == NativeParkingStage::Search && geometryIncumbent != nullptr &&
      geometryIncumbent->path.count >= 2 && geometryIncumbent->path.count <= Apa1112MaxPath;
  if (hasIncumbent) {
    incumbent.Count = geometryIncumbent->path.count;
    for (Integer i = 0; i < incumbent.Count; ++i) {
      incumbent.X[i] = static_cast<float>(geometryIncumbent->path.x[i]);
      incumbent.Y[i] = static_cast<float>(geometryIncumbent->path.y[i]);
      incumbent.Yaw[i] = static_cast<float>(geometryIncumbent->path.yaw[i]);
      incumbent.Odo[i] = static_cast<float>(geometryIncumbent->path.odo[i]);
    }
  }
  static std::mutex nativeMutex;
  const std::lock_guard<std::mutex> lock(nativeMutex);
  apaMbd1112PlanStage(&native, nativeStage, &nativeResolved,
      hasIncumbent ? &incumbent : nullptr,
      hasIncumbent ? geometryIncumbent->plannerCase : 0,
      mbdCheckNativeCandidate, &gate, &raw);
  result.path.count = raw.Path.Count;
  for (Integer i = 0; i < result.path.count; ++i) {
    result.path.x[i] = raw.Path.X[i];
    result.path.y[i] = raw.Path.Y[i];
    result.path.yaw[i] = raw.Path.Yaw[i];
    result.path.odo[i] = raw.Path.Odo[i];
  }
  result.source = raw.Source;
  result.resolved = {raw.Resolved.Valid, raw.Resolved.SlotKind, raw.Resolved.EntranceEdge,
      raw.Resolved.ParkingSide, raw.Resolved.StartX, raw.Resolved.StartY, raw.Resolved.StartYaw,
      raw.Resolved.TargetYaw, raw.Resolved.EntranceX, raw.Resolved.EntranceY, raw.Resolved.MinRadius,
      raw.Resolved.Valid ? fingerprint : 0};
  result.plannerCase = raw.PlannerCase;
  result.geometryFault = raw.GeometryFault;
  result.nativeFault = raw.NativeFault;
  result.searchFault = raw.SearchFault;
  result.searchAttempted = raw.SearchAttempted;
  result.invalidSlot = raw.InvalidSlot;
  result.collision = raw.Collision;
  if (result.path.count == 0) result.gateFault = gate.errorCode;
  return result;
}

} // namespace apa::planning
