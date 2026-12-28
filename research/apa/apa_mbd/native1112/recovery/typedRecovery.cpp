#include "typedRecovery.h"

#include "apa_control_limits.h"
#include "apa_input_contract.h"
#include "apa_online_safety.h"
#include "apa_planning_job.h"
#include "apaEnums.h"
#include "apaPlanningTypes.h"
#include "apaTrackingPolicy.h"
#include "apaVehicleDefaults.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <thread>

namespace {
namespace native = pangu::modules;
using Job = native::ApaPlanningJob;
using Path = apa::ApaParkingPathPlanningOutputData;

constexpr double poseTolerance = 1.e-4;
constexpr double twoPi = 6.283185307179586;
static_assert(Apa1112RecoveryMaxSamples == std::tuple_size_v<decltype(Path::pathPointX)>);

/** @brief Admit only an acknowledged native stop and a matching bounded scene. */
bool validStop(const Apa1112RecoveryRequest& r, const ApaMocoParkingControlParam_t& control) {
  const double dwell = control.Chart.StopDwellCycles * double(control.Longi.CycleTime);
  const double speedLimit = control.Chart.StandstillSpeed;
  const bool valid = r.TaskId && r.FrameId && r.SceneVersion == r.FrameId &&
      r.RecoveryId && r.RecoveryId == r.ExpectedRecoveryId && r.StopEventId &&
      std::isfinite(r.StopDwell) && r.StopDwell + 1.e-6 >= dwell &&
      std::abs(r.Speed) <= speedLimit && r.MotionSpeed >= 0.0 && r.MotionSpeed <= speedLimit &&
      r.MotionSpeed + 1.e-4 >= std::abs(r.Speed) &&
      std::abs(r.SteeringCommand) <= control.Lat.SteerUpperLimit + 1.e-6 &&
      std::hypot(r.GravityX, r.GravityY) <= 9.80665 &&
      r.MaxPrefix > 0.0 && r.MaxPrefix <= APA_CLEARANCE_RECOVERY_MAX_LENGTH_M &&
      r.Timeout > 0.0 && r.Timeout <= APA_CLEARANCE_RECOVERY_MAX_DURATION_SEC;
  return valid;
}

/** @brief Copy hard and virtual constraints without changing their clearance class. */
bool addLines(const Apa1112RecoveryLines& lines, native::ApaInput& snapshot,
              apa::ApaParkingPathPlanningInputData& planner, bool virtualLines) {
  const bool valid = lines.Count >= 0 && lines.Count <= APA_SCENARIO_BOUNDARY_LINE_MAX &&
      (!lines.Count || (lines.X1 && lines.Y1 && lines.X2 && lines.Y2));
  if (valid && virtualLines) {
    snapshot.set_virtual_boundary_line_num(lines.Count);
    planner.virtualBoundaryLineCount = lines.Count;
  } else if (valid) {
    snapshot.set_boundary_line_num(lines.Count);
    planner.boundaryLineCount = lines.Count;
  }
  for (int i = 0; valid && i < lines.Count; ++i) {
    if (virtualLines) {
      snapshot.add_virtual_boundary_p1_x(lines.X1[i]); snapshot.add_virtual_boundary_p1_y(lines.Y1[i]);
      snapshot.add_virtual_boundary_p2_x(lines.X2[i]); snapshot.add_virtual_boundary_p2_y(lines.Y2[i]);
      planner.virtualBoundaryPoint1X[i] = lines.X1[i]; planner.virtualBoundaryPoint1Y[i] = lines.Y1[i];
      planner.virtualBoundaryPoint2X[i] = lines.X2[i]; planner.virtualBoundaryPoint2Y[i] = lines.Y2[i];
    } else {
      snapshot.add_boundary_line_x1(lines.X1[i]); snapshot.add_boundary_line_y1(lines.Y1[i]);
      snapshot.add_boundary_line_x2(lines.X2[i]); snapshot.add_boundary_line_y2(lines.Y2[i]);
      planner.boundaryLineX1[i] = lines.X1[i]; planner.boundaryLineY1[i] = lines.Y1[i];
      planner.boundaryLineX2[i] = lines.X2[i]; planner.boundaryLineY2[i] = lines.Y2[i];
    }
  }
  return valid;
}

/** @brief Build the same explicit scene and planner arrays used by the worker. */
bool populateScene(const Apa1112RecoveryRequest& r, native::ApaInput& snapshot,
                   apa::ApaParkingPathPlanningInputData& planner) {
  const auto& points = r.StaticPoints;
  bool valid = addLines(r.HardLines, snapshot, planner, false) &&
      addLines(r.VirtualLines, snapshot, planner, true) &&
      points.Count >= 0 && points.Count <= APA_SCENARIO_BOUNDARY_POINT_MAX &&
      (!points.Count || (points.X && points.Y)) &&
      r.ObstacleCount >= 0 && r.ObstacleCount <= Apa1112RecoveryMaxObstacles && (!r.ObstacleCount || r.Obstacles);
  auto* scene = snapshot.mutable_scene();
  scene->set_version(r.SceneVersion);
  if (valid) {
    snapshot.set_boundary_sep_point_num(points.Count);
    planner.boundarySepPointCount = points.Count;
  }
  for (int i = 0; valid && i < points.Count; ++i) {
    snapshot.add_boundary_sep_point_x(points.X[i]); snapshot.add_boundary_sep_point_y(points.Y[i]);
    planner.boundarySepPointX[i] = points.X[i]; planner.boundarySepPointY[i] = points.Y[i];
  }
  std::set<std::string> ids;
  for (int i = 0; valid && i < r.ObstacleCount; ++i) {
    const auto& source = r.Obstacles[i];
    const auto& footprint = source.Footprint;
    const bool named = source.Id && *source.Id;
    const std::string id = named ? source.Id : "typed-empty:" + std::to_string(i);
    valid = footprint.Count >= 3 && footprint.Count <= 8 && footprint.X && footprint.Y &&
        id.size() <= 96 && id.rfind("json:", 0) != 0 &&
        (!named || id.rfind("typed-empty:", 0) != 0) && ids.insert(id).second;
    if (valid) {
      auto* obstacle = scene->add_obstacles();
      obstacle->set_id(id);
      obstacle->set_velocity_x(source.VelocityX); obstacle->set_velocity_y(source.VelocityY);
      for (int j = 0; j < footprint.Count; ++j) {
        auto* vertex = obstacle->add_footprint();
        vertex->set_x(footprint.X[j]); vertex->set_y(footprint.Y[j]);
      }
    }
  }
  return valid;
}

/** @brief Construct 1112's world-frame request from the typed stopped snapshot. */
bool populateRequest(const Apa1112RecoveryRequest& r, const ApaMocoParkingControlParam_t& control,
                     native::ApaInput& snapshot, apa::ApaParkingPathPlanningInputData& planner) {
  const int edge = std::clamp(r.EntranceEdge, 1, 4) - 1;
  const int next = (edge + 1) % 4;
  const double entranceX = std::midpoint(r.CornerX[edge], r.CornerX[next]);
  const double entranceY = std::midpoint(r.CornerY[edge], r.CornerY[next]);
  snapshot.set_vehicle_profile_id(r.ProfileId ? r.ProfileId : "");
  // The typed boundary has already reconciled the transport session and task.
  snapshot.set_session_id("apa-mbd-recovery");
  snapshot.set_task_id(r.TaskId); snapshot.set_carla_frame_id(r.FrameId);
  snapshot.set_sim_time_sec(r.Time); snapshot.set_parking_enabled(true);
  snapshot.set_vehicle_x(r.Start.X); snapshot.set_vehicle_y(r.Start.Y);
  snapshot.set_vehicle_yaw(r.Start.Yaw); snapshot.set_cycle_time(r.CycleTime);
  snapshot.set_vehicle_speed(r.Speed); snapshot.set_vehicle_motion_speed(r.MotionSpeed);
  snapshot.set_vehicle_acceleration(r.Acceleration); snapshot.set_gear_pos(r.Gear);
  snapshot.set_road_gravity_x(r.GravityX); snapshot.set_road_gravity_y(r.GravityY);
  snapshot.set_vehicle_steering_command_rad(r.SteeringCommand);
  snapshot.mutable_safety_state()->set_state("none");
  snapshot.mutable_recovery()->set_recovery_id(r.RecoveryId);
  auto* stop = snapshot.mutable_recovery()->mutable_stop();
  stop->set_event_id(r.StopEventId); stop->set_state("stopped");
  stop->set_reason("clearance_recovery_stop"); stop->set_standstill_sec(r.StopDwell);
  snapshot.set_parking_action(r.ParkingAction); snapshot.set_target_slot_kind(r.SlotKind);
  snapshot.set_target_x(r.Goal.X); snapshot.set_target_y(r.Goal.Y); snapshot.set_target_theta(r.Goal.Yaw);
  snapshot.set_r_min(APA_VEHICLE_MIN_TURN_RADIUS_M);
  snapshot.set_entry_point_x(entranceX); snapshot.set_entry_point_y(entranceY);
  snapshot.set_slot_point1_x(r.CornerX[0]); snapshot.set_slot_point1_y(r.CornerY[0]);
  snapshot.set_slot_point2_x(r.CornerX[1]); snapshot.set_slot_point2_y(r.CornerY[1]);
  snapshot.set_slot_point3_x(r.CornerX[2]); snapshot.set_slot_point3_y(r.CornerY[2]);
  snapshot.set_slot_point4_x(r.CornerX[3]); snapshot.set_slot_point4_y(r.CornerY[3]);
  snapshot.set_slot_entry(r.EntranceEdge);
  snapshot.set_parking_type(APA_PARKING_TYPE_UNKNOWN);
  snapshot.set_surrounding_type(APA_SURROUND_UNKNOWN);
  snapshot.set_need_hybrid_algorithm_fusion(true);
  planner.vehicleX = r.Start.X; planner.vehicleY = r.Start.Y; planner.vehicleYaw = r.Start.Yaw;
  planner.targetX = r.Goal.X; planner.targetY = r.Goal.Y; planner.targetTheta = r.Goal.Yaw;
  planner.minimumTurningRadius = snapshot.r_min();
  planner.entrancePointX = entranceX; planner.entrancePointY = entranceY;
  planner.slotPoint1X = r.CornerX[0]; planner.slotPoint1Y = r.CornerY[0];
  planner.slotPoint2X = r.CornerX[1]; planner.slotPoint2Y = r.CornerY[1];
  planner.slotPoint3X = r.CornerX[2]; planner.slotPoint3Y = r.CornerY[2];
  planner.slotPoint4X = r.CornerX[3]; planner.slotPoint4Y = r.CornerY[3];
  planner.parkingAction = r.ParkingAction; planner.targetSlotKind = r.SlotKind;
  planner.slotEntrance = r.EntranceEdge; planner.parkingType = snapshot.parking_type();
  planner.surroundingType = snapshot.surrounding_type();
  planner.goalPositionTolerance = control.Chart.GoalPositionTolerance;
  planner.goalYawTolerance = control.Chart.GoalYawTolerance;
  std::string reason;
  const bool valid = populateScene(r, snapshot, planner) &&
      native::ValidateApaFeedback(snapshot, &reason) && native::ValidateApaRequest(snapshot, &reason);
  return valid;
}

/** @brief Require the recovery prefix to end at a sample before the continuation. */
bool validJoin(const Path& path, double prefix) {
  bool valid = path.planOk && path.pathPointCount >= 2 &&
      path.pathPointCount <= Apa1112RecoveryMaxSamples;
  int prefixDirection = 0;
  double traveled = 0.0;
  bool hasJoin = prefix == 0.0;
  for (int i = 0; valid && i < path.pathPointCount; ++i) {
    const double odo = path.pathPointOdometer[i];
    valid = std::isfinite(path.pathPointX[i]) && std::isfinite(path.pathPointY[i]) &&
        std::isfinite(path.pathPointTheta[i]) && std::isfinite(odo);
    if (valid && i + 1 < path.pathPointCount) {
      if (!hasJoin) {
        const int direction = (odo > 0.0) - (odo < 0.0);
        valid = direction != 0 && (prefixDirection == 0 || direction == prefixDirection);
        prefixDirection = direction;
      }
      traveled += std::abs(odo);
      hasJoin = hasJoin || std::abs(traveled - prefix) <= poseTolerance;
    } else if (valid) {
      valid = std::abs(odo) <= 1.e-6;
    }
  }
  return valid && hasJoin && traveled > prefix + poseTolerance;
}

/** @brief Recheck worker completion, origin, restored join, and the full world sweep. */
bool admit(const Apa1112RecoveryRequest& r, const native::ApaInput& snapshot,
           const apa::ApaParkingPathPlanningInputData& planner, const native::ApaPlanResult& result,
           native::ApaClearanceRecovery frozen, Apa1112RecoveryResult& output) {
  const auto& path = result.path;
  const auto& info = result.recovery;
  const double prefix = info.prefix_length;
  bool valid = result.code == native::ApaPlanResultCode::Success &&
      info.enabled == frozen.info.enabled && validJoin(path, prefix) &&
      std::hypot(path.pathPointX[0] - r.Start.X, path.pathPointY[0] - r.Start.Y) <= 0.1 &&
      std::abs(std::remainder(path.pathPointTheta[0] - r.Start.Yaw, twoPi)) <= 0.05;
  if (valid && info.enabled) {
    valid = !frozen.limits.empty() && prefix > 0.0 && prefix <= r.MaxPrefix + poseTolerance &&
        std::hypot(info.origin_x - frozen.info.origin_x, info.origin_y - frozen.info.origin_y) <= poseTolerance &&
        std::abs(std::remainder(info.origin_yaw - frozen.info.origin_yaw, twoPi)) <= poseTolerance;
    frozen.info.prefix_length = prefix;
  } else if (valid) {
    valid = prefix == 0.0;
  }
  if (valid) {
    valid = !native::CheckApaCandidatePath(snapshot, path, &frozen,
        planner.goalPositionTolerance, planner.goalYawTolerance).blocked();
  }
  if (valid) {
    output.Count = path.pathPointCount;
    output.PrefixLength = prefix;
    for (int i = 0; i < output.Count; ++i) {
      output.X[i] = path.pathPointX[i]; output.Y[i] = path.pathPointY[i];
      output.Yaw[i] = path.pathPointTheta[i]; output.SignedOdo[i] = path.pathPointOdometer[i];
    }
  }
  return valid;
}

/** @brief Use the native controller calibration and the acknowledged acceleration cap. */
bool calibrate(double maxAbsAcceleration, ApaMocoParkingControlParam_t& control) {
  native::ApaParams params;
  params.set_target_speed_mps(1.1);
  params.set_max_accel_mps2(maxAbsAcceleration);
  params.set_max_steer_rad(APA_VEHICLE_MAX_STEER_RAD);
  params.set_terminal_keep_speed_mps(0.10);
  params.set_minimum_tracking_speed_mps(0.12);
  params.set_slowdown_distance_m(1.2);
  std::string reason;
  return native::BuildApaControlCalibration(params, &control, &reason);
}

/** @brief Launch and poll the vendor worker without disabling its watchdog. */
int32_t solve(const Apa1112RecoveryRequest& r, Apa1112RecoveryResult& output) {
  int32_t status = Apa1112RecoveryRejected;
  ApaMocoParkingControlParam_t control{};
  native::ApaInput snapshot;
  apa::ApaParkingPathPlanningInputData planner{};
  if (calibrate(r.MaxAbsAcceleration, control) &&
      validStop(r, control) && populateRequest(r, control, snapshot, planner)) {
    const auto deadline = Job::Clock::now() + std::chrono::duration_cast<Job::Clock::duration>(
        std::chrono::duration<double>(r.Timeout));
    const auto frozen = native::PrepareApaClearanceRecovery(snapshot);
    const auto remaining = std::chrono::duration<double>(deadline - Job::Clock::now()).count();
    status = Apa1112RecoveryTimeout;
    if (remaining > 0.0) {
      Job job;
      job.Start(planner, snapshot, remaining, control);
      auto state = Job::State::Running;
      while (state == Job::State::Running && Job::Clock::now() < deadline) {
        state = job.Poll(Job::Clock::now());
        if (state == Job::State::Running) {
          std::this_thread::sleep_until(std::min(deadline, Job::Clock::now() + std::chrono::milliseconds(1)));
        }
      }
      if (state == Job::State::Failed && Job::Clock::now() < deadline) {
        status = Apa1112RecoveryWorkerFailed;
      } else if (state == Job::State::Complete && Job::Clock::now() < deadline) {
        Apa1112RecoveryResult candidate{};
        const bool accepted = admit(r, snapshot, planner, job.Result(), frozen, candidate);
        if (Job::Clock::now() < deadline) {
          status = accepted ? 0 : Apa1112RecoveryRejected;
          if (accepted) output = candidate;
        }
      }
    }
  }
  return status;
}

/** @brief Restore only the original allowances, then test the actual latest geometry. */
bool revalidate(const Apa1112RecoveryRequest& origin, const Apa1112RecoveryRequest& latest,
                const Apa1112RecoveryResult& route) {
  ApaMocoParkingControlParam_t control{};
  native::ApaInput frozenSnapshot;
  native::ApaInput latestSnapshot;
  apa::ApaParkingPathPlanningInputData planner{};
  const double prefix = route.PrefixLength;
  bool valid = route.Count >= 2 && route.Count <= Apa1112RecoveryMaxSamples &&
      std::isfinite(prefix) && prefix >= 0.0 && prefix <= origin.MaxPrefix + poseTolerance &&
      latest.TaskId == origin.TaskId && latest.RecoveryId == origin.RecoveryId &&
      latest.StopEventId == origin.StopEventId && latest.FrameId >= origin.FrameId &&
      latest.StopDwell + 1.e-6 >= origin.StopDwell &&
      (latest.FrameId == origin.FrameId ? latest.Time == origin.Time : latest.Time > origin.Time) &&
      latest.MaxAbsAcceleration == origin.MaxAbsAcceleration &&
      calibrate(origin.MaxAbsAcceleration, control) && validStop(origin, control) &&
      validStop(latest, control) && populateRequest(origin, control, frozenSnapshot, planner) &&
      populateRequest(latest, control, latestSnapshot, planner) &&
      (latest.FrameId != origin.FrameId ||
       latestSnapshot.SerializeAsString() == frozenSnapshot.SerializeAsString()) &&
      std::hypot(latest.Start.X - route.X[0], latest.Start.Y - route.Y[0]) <= 0.1 &&
      std::abs(std::remainder(latest.Start.Yaw - route.Yaw[0], twoPi)) <= 0.05;
  if (valid) {
    auto frozen = native::PrepareApaClearanceRecovery(frozenSnapshot);
    frozen.info.prefix_length = prefix;
    Path path{};
    path.planOk = true;
    path.pathPointCount = route.Count;
    for (int i = 0; i < route.Count; ++i) {
      path.pathPointX[i] = route.X[i]; path.pathPointY[i] = route.Y[i];
      path.pathPointTheta[i] = route.Yaw[i]; path.pathPointOdometer[i] = route.SignedOdo[i];
    }
    valid = bool(frozen.info.enabled) == (prefix > 0.0) && validJoin(path, prefix) &&
        !native::CheckApaCandidatePath(latestSnapshot, path, &frozen,
            planner.goalPositionTolerance, planner.goalYawTolerance).blocked();
  }
  return valid;
}
} // namespace

extern "C" __attribute__((visibility("default"))) int32_t apa1112_plan_typed_recovery(
    const Apa1112RecoveryRequest* request, Apa1112RecoveryResult* result) {
  int32_t status = Apa1112RecoveryRejected;
  if (result) {
    *result = {};
    if (request) {
      try {
        status = solve(*request, *result);
      } catch (...) {
        status = Apa1112RecoveryWorkerFailed;
      }
    }
  }
  return status;
}

extern "C" __attribute__((visibility("default"))) int32_t apa1112_revalidate_typed_recovery(
    const Apa1112RecoveryRequest* origin, const Apa1112RecoveryRequest* latest,
    const Apa1112RecoveryResult* path) {
  int32_t status = Apa1112RecoveryRejected;
  if (origin && latest && path) {
    try {
      status = revalidate(*origin, *latest, *path) ? 0 : Apa1112RecoveryRejected;
    } catch (...) {
      status = Apa1112RecoveryWorkerFailed;
    }
  }
  return status;
}
