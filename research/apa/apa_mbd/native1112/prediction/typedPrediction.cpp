#include "typedPrediction.h"

#include "apa_control_limits.h"
#include "apa_tracking_execution.h"
#include "apaVehicleDefaults.h"
#include "defaultCalibration.h"
extern "C" {
#include "apaParkingPathPlanningTypes.h"
}

#include <google/protobuf/text_format.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>

struct Apa1112ExecutionPreview {
  const pangu::modules::ApaInput input;
  const ApaMocoParkingControlParam_t calibration;
  const pangu::modules::ApaSafetyScene scene;

  Apa1112ExecutionPreview(pangu::modules::ApaInput snapshot,
      const ApaMocoParkingControlParam_t& control)
      : input(std::move(snapshot)), calibration(control), scene(input) {}
};

namespace {
namespace native = pangu::modules;
using NativePath = apa::ApaParkingPathPlanningOutputData;

/** @brief Validates bounded world coordinates before handing them to native geometry. */
bool worldPoint(double x, double y) {
  return std::abs(x) <= 1.e6 && std::abs(y) <= 1.e6;
}

/** @brief Validates winding and strict convexity for the native swept hull and SAT. */
bool validFootprint(const Apa1112PredictionObstacle& obstacle) {
  const auto count = obstacle.VertexCount;
  bool valid = count >= 3 && count <= Apa1112PredictionMaxVertices && obstacle.VertexX &&
      obstacle.VertexY && std::abs(obstacle.VelocityX) <= 100.0 &&
      std::abs(obstacle.VelocityY) <= 100.0;
  double orientation = 0.0;
  for (int i = 0; valid && i < count; ++i) {
    const int next = (i + 1) % count;
    valid = worldPoint(obstacle.VertexX[i], obstacle.VertexY[i]);
    for (int j = 0; valid && j < count; ++j) {
      if (j != i && j != next) {
        const double dx = obstacle.VertexX[next] - obstacle.VertexX[i];
        const double dy = obstacle.VertexY[next] - obstacle.VertexY[i];
        const double cross = dx * (obstacle.VertexY[j] - obstacle.VertexY[i]) -
                             dy * (obstacle.VertexX[j] - obstacle.VertexX[i]);
        valid = std::abs(cross) >= 1.e-8 && (orientation == 0.0 || cross * orientation > 0.0);
        orientation = cross;
      }
    }
  }
  return valid;
}

/** @brief Marshals typed map geometry and live footprints into a fresh native scene. */
bool populateScene(const Apa1112PredictionScene& scene, native::ApaInput& input,
    const char* const* sourceIds = nullptr, bool requireSourceId = false) {
  bool valid = scene.Version > 0 && scene.LineCount >= 0 && scene.LineCount <= VCC_MAX_BOUNDARY_LINES &&
      scene.PointCount >= 0 && scene.PointCount <= VCC_MAX_SEPARATE_PTS &&
      scene.ObstacleCount >= 0 && scene.ObstacleCount <= Apa1112PredictionMaxObstacles &&
      (scene.LineCount == 0 || (scene.LineX1 && scene.LineY1 && scene.LineX2 && scene.LineY2)) &&
      (scene.PointCount == 0 || (scene.PointX && scene.PointY)) &&
      (scene.ObstacleCount == 0 || scene.Obstacles);
  input.set_boundary_line_num(scene.LineCount);
  input.set_boundary_sep_point_num(scene.PointCount);
  auto* live = input.mutable_scene();
  live->set_version(scene.Version);
  std::unordered_set<std::string> ids;
  for (int i = 0; valid && i < scene.LineCount; ++i) {
    valid = worldPoint(scene.LineX1[i], scene.LineY1[i]) && worldPoint(scene.LineX2[i], scene.LineY2[i]);
    input.add_boundary_line_x1(scene.LineX1[i]);
    input.add_boundary_line_y1(scene.LineY1[i]);
    input.add_boundary_line_x2(scene.LineX2[i]);
    input.add_boundary_line_y2(scene.LineY2[i]);
  }
  for (int i = 0; valid && i < scene.PointCount; ++i) {
    valid = worldPoint(scene.PointX[i], scene.PointY[i]);
    input.add_boundary_sep_point_x(scene.PointX[i]);
    input.add_boundary_sep_point_y(scene.PointY[i]);
  }
  for (int i = 0; valid && i < scene.ObstacleCount; ++i) {
    const auto& obstacle = scene.Obstacles[i];
    valid = validFootprint(obstacle);
    if (valid) {
      const auto* sourceId = sourceIds ? sourceIds[i] : nullptr;
      const auto length = sourceId ? strnlen(sourceId, 97) : 0;
      valid = length <= 96 && (!requireSourceId || length != 0);
      if (valid) {
        const auto id = length != 0 ? std::string(sourceId, length) : "typed:" + std::to_string(i);
        valid = ids.insert(id).second;
        if (valid) {
          auto* nativeObstacle = live->add_obstacles();
          nativeObstacle->set_id(id);
          nativeObstacle->set_velocity_x(obstacle.VelocityX);
          nativeObstacle->set_velocity_y(obstacle.VelocityY);
          for (int vertex = 0; vertex < obstacle.VertexCount; ++vertex) {
            auto* point = nativeObstacle->add_footprint();
            point->set_x(obstacle.VertexX[vertex]);
            point->set_y(obstacle.VertexY[vertex]);
          }
        }
      }
    }
  }
  return valid;
}

/** @brief Keeps virtual geometry separate so the native virtual clearance policy applies. */
bool populateVirtualLines(const Apa1112ExecutionScene& scene, native::ApaInput& input) {
  const int count = scene.VirtualLineCount;
  bool valid = count >= 0 && count <= VCC_MAX_VIRTUAL_LINES &&
      (count == 0 || (scene.VirtualLineX1 && scene.VirtualLineY1 &&
        scene.VirtualLineX2 && scene.VirtualLineY2));
  input.set_virtual_boundary_line_num(count);
  for (int i = 0; valid && i < count; ++i) {
    const auto x1 = scene.VirtualLineX1[i], y1 = scene.VirtualLineY1[i];
    const auto x2 = scene.VirtualLineX2[i], y2 = scene.VirtualLineY2[i];
    valid = worldPoint(x1, y1) && worldPoint(x2, y2) && (x1 != x2 || y1 != y2);
    input.add_virtual_boundary_p1_x(x1);
    input.add_virtual_boundary_p1_y(y1);
    input.add_virtual_boundary_p2_x(x2);
    input.add_virtual_boundary_p2_y(y2);
  }
  return valid;
}

/** @brief Builds the original controller profile, limited by the verified frame capability. */
bool loadExecutionCalibration(const Apa1112ExecutionFeedback& feedback,
    ApaMocoParkingControlParam_t& calibration) {
  native::ApaConfig config;
  std::string error;
  bool valid = google::protobuf::TextFormat::ParseFromString(kDefaultApaConfig, &config) &&
      config.has_params();
  if (valid) {
    auto& params = *config.mutable_params();
    const double period = params.control_period_sec();
    valid = feedback.CycleTime >= 1.e-6 && feedback.CycleTime <= period &&
        feedback.MaxAbsAcceleration > 0.0 &&
        feedback.MaxAbsAcceleration <= params.max_accel_mps2() + 1.e-6 &&
        static_cast<Real>(feedback.MaxAbsAcceleration) > 0.0f;
    if (valid) {
      const double ratio = period / feedback.CycleTime;
      params.set_max_accel_mps2(std::min(feedback.MaxAbsAcceleration, params.max_accel_mps2()));
      valid = std::abs(ratio - std::round(ratio)) <= 1.e-4 &&
          native::BuildApaControlCalibration(params, &calibration, &error) &&
          std::abs(period - calibration.Longi.CycleTime) <= 1.e-6;
    }
  }
  return valid;
}

/** @brief Checks native frame identity, physical bounds and the reduced stop contract. */
bool validExecutionFeedback(const Apa1112ExecutionFeedback& feedback, uint64_t frame,
    const ApaMocoParkingControlParam_t& calibration) {
  constexpr char profile[] = APA_VEHICLE_PROFILE_ID;
  const double stopSpeed = calibration.Chart.StandstillSpeed + 1.e-6;
  const bool stopMetadataValid = std::isfinite(feedback.StopStandstillDuration) &&
      feedback.StopStandstillDuration >= 0.0 &&
      (feedback.StopEventId != 0 ||
        (!feedback.StopConfirmed && feedback.StopStandstillDuration == 0.0)) &&
      (!feedback.StopConfirmed || (feedback.RecoveryId != 0 && feedback.Standstill));
  return feedback.VehicleProfileId && feedback.VehicleProfileIdCapacity >= sizeof(profile) &&
      std::memcmp(feedback.VehicleProfileId, profile, sizeof(profile)) == 0 &&
      frame != 0 && feedback.FrameId == frame &&
      worldPoint(feedback.X, feedback.Y) && std::abs(feedback.Yaw) <= 6.283185307179587 &&
      std::abs(feedback.Speed) <= 100.0 && feedback.MotionSpeed >= 0.0 &&
      feedback.MotionSpeed <= 100.0 && feedback.MotionSpeed + 1.e-4 >= std::abs(feedback.Speed) &&
      std::abs(feedback.Acceleration) <= 100.0 &&
      std::hypot(feedback.GravityX, feedback.GravityY) <= 9.80665 + 1.e-6 &&
      feedback.SteeringCommand >= calibration.Lat.SteerLowerLimit - 1.e-6 &&
      feedback.SteeringCommand <= calibration.Lat.SteerUpperLimit + 1.e-6 &&
      feedback.Gear >= 0 && feedback.Gear <= 3 &&
      (!feedback.Standstill || std::max(feedback.MotionSpeed, std::abs(feedback.Speed)) <= stopSpeed) &&
      stopMetadataValid;
}

/** @brief Checks the task geometry used by the native slot-dependent margins. */
bool validExecutionTask(const Apa1112ExecutionTask& task) {
  bool valid = task.TaskId != 0 && (task.ParkingAction == 1 || task.ParkingAction == 2) &&
      task.SlotKind >= 1 && task.SlotKind <= 4 && task.SlotEntrance >= 1 &&
      task.SlotEntrance <= 4 && worldPoint(task.GoalX, task.GoalY) &&
      std::abs(task.GoalYaw) <= 6.283185307179587;
  for (int i = 0; valid && i < 4; ++i) {
    valid = worldPoint(task.SlotX[i], task.SlotY[i]);
  }
  return valid;
}

/** @brief Preserves the task geometry used to choose margins and validate path completion. */
void populateTask(const Apa1112ExecutionTask& task, native::ApaInput& input) {
  input.set_task_id(task.TaskId);
  input.set_parking_action(task.ParkingAction);
  input.set_target_slot_kind(task.SlotKind);
  input.set_target_x(task.GoalX);
  input.set_target_y(task.GoalY);
  input.set_target_theta(task.GoalYaw);
  input.set_slot_entry(task.SlotEntrance);
  input.set_slot_point1_x(task.SlotX[0]);
  input.set_slot_point1_y(task.SlotY[0]);
  input.set_slot_point2_x(task.SlotX[1]);
  input.set_slot_point2_y(task.SlotY[1]);
  input.set_slot_point3_x(task.SlotX[2]);
  input.set_slot_point3_y(task.SlotY[2]);
  input.set_slot_point4_x(task.SlotX[3]);
  input.set_slot_point4_y(task.SlotY[3]);
}

/** @brief Matches a preview or recheck to the candidate's intended goal and action. */
bool matchingGoal(const Apa1112PredictionCandidate& candidate, const native::ApaInput& input) {
  const int type = input.parking_action() == 2 ? 5 : input.target_slot_kind();
  return candidate.PathType == type && candidate.GoalX == input.target_x() &&
      candidate.GoalY == input.target_y() && candidate.GoalYaw == input.target_theta();
}

/** @brief Builds native tracking inputs from the world pose, never from the candidate start. */
void populateFeedback(const Apa1112ExecutionFeedback& feedback, native::ApaInput& input) {
  input.set_vehicle_profile_id(feedback.VehicleProfileId);
  input.set_carla_frame_id(feedback.FrameId);
  input.set_vehicle_x(feedback.X);
  input.set_vehicle_y(feedback.Y);
  input.set_vehicle_yaw(feedback.Yaw);
  input.set_vehicle_speed(feedback.Speed);
  input.set_vehicle_motion_speed(feedback.MotionSpeed);
  input.set_vehicle_acceleration(feedback.Acceleration);
  input.set_road_gravity_x(feedback.GravityX);
  input.set_road_gravity_y(feedback.GravityY);
  input.set_cycle_time(feedback.CycleTime);
  input.set_vehicle_steering_command_rad(feedback.SteeringCommand);
  input.set_gear_pos(feedback.Gear);
}

/** @brief Copies the original outgoing intervals, counting cusps without using pose chords. */
bool populateCandidate(const Apa1112PredictionCandidate& candidate, NativePath& path) {
  bool valid = candidate.Count >= 2 && candidate.Count <= PATH_PT_MAX &&
      candidate.X && candidate.Y && candidate.Yaw && candidate.Gear && candidate.SignedIntervalOdo &&
      worldPoint(candidate.GoalX, candidate.GoalY) && std::abs(candidate.GoalYaw) <= 6.283185307179587;
  path.pathPointCount = valid ? candidate.Count : 0;
  int direction = 0;
  for (int i = 0; valid && i < candidate.Count; ++i) {
    const double odo = candidate.SignedIntervalOdo[i];
    const bool end = i + 1 == candidate.Count;
    valid = worldPoint(candidate.X[i], candidate.Y[i]) &&
        std::abs(candidate.Yaw[i]) <= 6.283185307179587 &&
        (candidate.Gear[i] == 1 || candidate.Gear[i] == 2) && std::abs(odo) <= 1.e6 &&
        (end ? std::abs(odo) <= 1.e-6 : candidate.Gear[i] == 1 ? odo >= -1.e-6 : odo <= 1.e-6);
    if (valid) {
      path.pathPointX[i] = static_cast<Real>(candidate.X[i]);
      path.pathPointY[i] = static_cast<Real>(candidate.Y[i]);
      path.pathPointTheta[i] = static_cast<Real>(candidate.Yaw[i]);
      path.pathPointOdometer[i] = static_cast<Real>(odo);
      if (!end && std::abs(odo) > 1.e-6) {
        const int nextDirection = odo > 0.0 ? 1 : -1;
        if (direction != 0 && direction != nextDirection) ++path.directionChangeCount;
        direction = nextDirection;
        path.pathLength += std::abs(path.pathPointOdometer[i]);
      }
    }
  }
  path.planOk = valid && direction != 0;
  return path.planOk;
}

/** @brief Adapts the active MBD segment to native poses and signed outgoing odometry. */
bool populatePath(const Apa1112PredictionPath& source, NativePath& path,
    ApaMocoCtrlChartV2State_t& chart) {
  bool valid = source.Count >= 2 && source.Count <= PATH_PT_MAX && source.NearestIndex >= 0 &&
      source.NearestIndex < source.Count && (source.Gear == 1 || source.Gear == 2) &&
      source.X && source.Y && source.Yaw && std::isfinite(source.TargetSpeed) && source.TargetSpeed >= 0.0;
  const int direction = source.Gear == 2 ? -1 : 1;
  chart.Phase = APA_MOCO_TRACK;
  chart.StpNum = 1;
  chart.SegEndIdx[0] = valid ? source.Count - 1 : 0;
  chart.SegGoDir[0] = direction;
  path.pathPointCount = valid ? source.Count : 0;
  for (int i = 0; valid && i < source.Count; ++i) {
    valid = worldPoint(source.X[i], source.Y[i]) && std::abs(source.Yaw[i]) <= 6.283185307179587;
    if (valid) {
      path.pathPointX[i] = static_cast<Real>(source.X[i]);
      path.pathPointY[i] = static_cast<Real>(source.Y[i]);
      path.pathPointTheta[i] = static_cast<Real>(source.Yaw[i]);
    }
  }
  for (int i = 1; valid && i < source.Count; ++i) {
    const Real chord = std::hypot(path.pathPointX[i] - path.pathPointX[i - 1],
        path.pathPointY[i] - path.pathPointY[i - 1]);
    path.pathPointOdometer[i - 1] = direction * chord;
  }
  return valid;
}

/** @brief Uses native projection near the MBD tracker index to initialize progress. */
ApaMocoPathProjection_t projectPath(const NativePath& path, int nearest,
    const Apa1112PredictionMotion& motion) {
  ApaMocoPathProjection_t projected{};
  apaMocoProjectPath(path.pathPointX.data(), path.pathPointY.data(), path.pathPointTheta.data(),
      path.pathPointCount, motion.X, motion.Y, motion.Yaw,
      nearest, 0.0f, 1, 0, 1.e9f, 30.0f, 3.142f, &projected);
  return projected;
}

/** @brief Finds the same local reference heading change per signed meter as the predictor. */
double referenceCurvature(const NativePath& path, const ApaMocoPathProjection_t& projected) {
  const int end = path.pathPointCount - 1;
  int edge = std::min(end - 1, projected.Index + (projected.Fraction >= 1.0f));
  while (edge + 1 < end && std::abs(path.pathPointOdometer[edge]) <= 1.e-5f) ++edge;
  while (edge > 0 && std::abs(path.pathPointOdometer[edge]) <= 1.e-5f) --edge;
  const double step = path.pathPointOdometer[edge];
  const double yaw = double(path.pathPointTheta[edge + 1]) - path.pathPointTheta[edge];
  return std::abs(step) > 1.e-5 ? std::remainder(yaw, 6.283185307179586) / step : 0.0;
}

/** @brief Supplies native braking and steering-response policy to the original sweep. */
int32_t checkOnlineSafety(const Apa1112PredictionScene& scene, const Apa1112PredictionPath& source,
    const Apa1112PredictionMotion& feedback) {
  native::ApaInput input;
  NativePath path{};
  ApaMocoCtrlChartV2State_t chart{};
  ApaMocoParkingControlParam_t calibration{};
  apaMocoParkingControlDefaultParam(&calibration);
  const bool validMotion = worldPoint(feedback.X, feedback.Y) &&
      std::abs(feedback.Yaw) <= 6.283185307179587 && std::abs(feedback.Speed) <= 100.0 &&
      std::abs(feedback.YawRate) <= 100.0 && std::isfinite(feedback.Acceleration) &&
      std::abs(feedback.MeasuredSteer) <= calibration.Lat.SteerUpperLimit + 1.e-5 &&
      std::abs(feedback.CommandSteer) <= calibration.Lat.SteerUpperLimit + 1.e-5 &&
      feedback.Gear >= 0 && feedback.Gear <= 3;
  int32_t status = Apa1112PredictionInvalid;
  if (validMotion && populatePath(source, path, chart) && populateScene(scene, input)) {
    const auto projected = projectPath(path, source.NearestIndex, feedback);
    input.set_vehicle_x(feedback.X);
    input.set_vehicle_y(feedback.Y);
    input.set_vehicle_yaw(feedback.Yaw);
    input.set_vehicle_speed(feedback.Speed);
    input.set_vehicle_acceleration(feedback.Acceleration);
    input.set_gear_pos(feedback.Gear);
    input.set_parking_action(source.PathType == 5 ? APA_SCENARIO_PARKING_ACTION_PARKOUT :
        APA_SCENARIO_PARKING_ACTION_PARKIN);
    if (source.PathType >= 1 && source.PathType <= 4) input.set_target_slot_kind(source.PathType);
    const auto policy = native::BuildApaMotionPredictionPolicy(feedback.Speed,
        feedback.Acceleration, 0.0f, calibration);
    if (projected.Valid && policy.braking.Valid) {
      chart.Progress = std::clamp(projected.Progress, 0.0f, projected.Length);
      native::ApaMotionPrediction motion{};
      motion.measured = true;
      motion.longitudinal_speed = feedback.Speed;
      motion.yaw_rate = feedback.YawRate;
      motion.commanded_curvature = std::tan(feedback.CommandSteer) / policy.wheelbase;
      motion.response_reference_valid = true;
      motion.reference_curvature = referenceCurvature(path, projected);
      motion.steering_angle = feedback.MeasuredSteer;
      const auto safety = native::CheckApaOnlineSafety(input, &path, chart, policy.braking.Distance,
          std::max(std::abs(feedback.Speed), source.TargetSpeed), nullptr, &motion, &policy);
      if (!safety.blocked()) status = Apa1112PredictionClear;
      else if (safety.reason() != "invalid_motion_prediction") status = Apa1112PredictionBlocked;
    }
  }
  return status;
}
} // namespace

extern "C" __attribute__((visibility("default"))) Apa1112ExecutionPreview*
apa1112_create_execution_preview(const Apa1112ExecutionScene* scene,
    const Apa1112ExecutionFeedback* feedback, const Apa1112ExecutionTask* task) {
  std::unique_ptr<Apa1112ExecutionPreview> preview;
  if (scene && feedback && task && validExecutionTask(*task)) {
    try {
      native::ApaInput input;
      ApaMocoParkingControlParam_t calibration{};
      if (loadExecutionCalibration(*feedback, calibration) &&
          validExecutionFeedback(*feedback, scene->Geometry.Version, calibration) &&
          populateScene(scene->Geometry, input, scene->ObstacleSourceIds, true) &&
          populateVirtualLines(*scene, input)) {
        populateTask(*task, input);
        populateFeedback(*feedback, input);
        preview = std::make_unique<Apa1112ExecutionPreview>(std::move(input), calibration);
      }
    } catch (...) {
      // A failed snapshot must never fall back to a legacy candidate check.
    }
  }
  return preview.release();
}

extern "C" __attribute__((visibility("default"))) int32_t apa1112_check_execution_preview(
    const Apa1112ExecutionPreview* preview, const Apa1112PredictionCandidate* candidate) {
  int32_t status = Apa1112PredictionInvalid;
  if (preview && candidate) {
    try {
      NativePath path{};
      const auto& input = preview->input;
      const auto& control = preview->calibration;
      if (matchingGoal(*candidate, input) && populateCandidate(*candidate, path)) {
        const auto safety = native::CheckApaCandidatePath(input, path, nullptr,
            control.Chart.GoalPositionTolerance, control.Chart.GoalYawTolerance);
        status = !safety.blocked() &&
            native::CheckApaTrackingExecution(preview->scene, input, path, control)
            ? Apa1112PredictionClear : Apa1112PredictionBlocked;
      }
    } catch (...) {
      // Keep exceptions within the C ABI and reject the candidate.
    }
  }
  return status;
}

extern "C" __attribute__((visibility("default"))) void apa1112_destroy_execution_preview(
    Apa1112ExecutionPreview* preview) {
  delete preview;
}

extern "C" __attribute__((visibility("default"))) int32_t apa1112_check_typed_candidate(
    const Apa1112PredictionScene* scene, const Apa1112PredictionCandidate* candidate) {
  int32_t status = Apa1112PredictionInvalid;
  if (scene) {
    Apa1112ExecutionScene world{};
    world.Geometry = *scene;
    status = apa1112_check_typed_world_candidate(&world, candidate, nullptr);
  }
  return status;
}

extern "C" __attribute__((visibility("default"))) int32_t apa1112_check_typed_world_candidate(
    const Apa1112ExecutionScene* scene, const Apa1112PredictionCandidate* candidate,
    const Apa1112ExecutionTask* task) {
  int32_t status = Apa1112PredictionInvalid;
  if (scene && candidate && (!task || validExecutionTask(*task))) {
    try {
      native::ApaInput input;
      NativePath path{};
      if (populateCandidate(*candidate, path) &&
          populateScene(scene->Geometry, input, scene->ObstacleSourceIds) &&
          populateVirtualLines(*scene, input)) {
        input.set_vehicle_x(candidate->X[0]);
        input.set_vehicle_y(candidate->Y[0]);
        input.set_vehicle_yaw(candidate->Yaw[0]);
        if (task) {
          populateTask(*task, input);
        } else {
          input.set_target_x(candidate->GoalX);
          input.set_target_y(candidate->GoalY);
          input.set_target_theta(candidate->GoalYaw);
          input.set_parking_action(candidate->PathType == 5 ? 2 : 1);
          if (candidate->PathType >= 1 && candidate->PathType <= 4)
            input.set_target_slot_kind(candidate->PathType);
        }
        if (!task || matchingGoal(*candidate, input)) {
          status = native::CheckApaCandidatePath(input, path).blocked()
              ? Apa1112PredictionBlocked : Apa1112PredictionClear;
        }
      }
    } catch (...) {
      // Leave the outcome invalid on native geometry failure.
    }
  }
  return status;
}

extern "C" __attribute__((visibility("default"))) int32_t apa1112_check_typed_online_safety(
    const Apa1112PredictionScene* scene, const Apa1112PredictionPath* path,
    const Apa1112PredictionMotion* motion) {
  int32_t status = Apa1112PredictionInvalid;
  if (scene && path && motion) {
    try {
      status = checkOnlineSafety(*scene, *path, *motion);
    } catch (...) {
      // Never let a C++ exception cross the C ABI or turn a failed check into a clear result.
      status = Apa1112PredictionInvalid;
    }
  }
  return status;
}
