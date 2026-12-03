#include "inputAdapter.hpp"
#include "apa_input_contract.h"
#include "apaVehicleDefaults.h"

#include <algorithm>
#include <cmath>

extern "C" {
#include "apaEnums.h"
#include "apaMocoParkingControl.h"
}

namespace apa::bridge1112 {
namespace {

using pangu::modules::ApaInput;

static_assert(APA_GEAR_POS_N == 0 && APA_GEAR_POS_D == 1 &&
    APA_GEAR_POS_R == 2 && APA_GEAR_POS_P == 3,
    "1112 and typed N/D/R/P gear encodings must match");

/** @brief Checks the destination capacity for every column in a validated group. */
template <typename... Arrays>
bool fits(int count, const Arrays&... arrays) {
  return count >= 0 && ((static_cast<std::size_t>(count) <= arrays.size()) && ...);
}

/** @brief Checks typed capacities, including NUL storage for the original IDs. */
bool validateCapacity(const ApaInput& source, const runtime::ApaRuntimeHost::Input& output,
    std::string& error) {
  const auto& env = output.environment;
  const auto& live = env.liveScene;
  const auto& profile = output.feedback.native.vehicleProfileId;
  if (source.task_id() > static_cast<std::uint64_t>(std::numeric_limits<Integer>::max())) {
    error = "task_id_capacity";
  } else if (source.vehicle_profile_id().size() >= profile.size()) {
    error = "profile_id_capacity";
  } else if (!fits(source.boundary_line_num(), env.lineStartX, env.lineStartY,
                 env.lineEndX, env.lineEndY) ||
      !fits(source.virtual_boundary_line_num(), env.virtualLineStartX, env.virtualLineStartY,
          env.virtualLineEndX, env.virtualLineEndY) ||
      !fits(source.boundary_sep_point_num(), env.pointX, env.pointY) ||
      !fits(source.scene().obstacles_size(), live.obstacles)) {
    error = "scene_capacity";
  } else {
    const auto& layout = live.obstacles.front();
    for (const auto& obstacle : source.scene().obstacles()) {
      if (!fits(obstacle.footprint_size(), layout.vertexX, layout.vertexY) ||
          obstacle.id().size() >= layout.sourceId.size() ||
          obstacle.id().find('\0') != std::string::npos) {
        error = "unrepresentable_live_obstacle";
      }
    }
  }
  return error.empty();
}

/** @brief Rejects incomplete snapshots or control modes the typed input cannot express. */
bool validateSource(const ApaInput& source, const MeasuredFeedback& measured,
    const ApaMocoParkingControlParam_t& defaults, std::string& error) {
  bool valid = false;
  if (!source.has_input_validation() || !source.input_validation().feedback_valid() ||
      (source.parking_enabled() && !source.input_validation().request_valid()) ||
      !source.input_validation().error().empty()) {
    error = "missing_or_rejected_input_validation";
  } else if (source.planning_only()) {
    error = "unsupported_control_mode";
  } else if (measured.FrameId == 0 || measured.FrameId != source.carla_frame_id() ||
      !std::isfinite(measured.YawRate) || !std::isfinite(measured.SteerAngle) ||
      std::abs(measured.SteerAngle) > APA_VEHICLE_MAX_STEER_RAD + 1.e-6) {
    error = "missing_or_invalid_same_frame_measurement";
  } else if (pangu::modules::ValidateApaFeedback(source, &error)) {
    const auto& stop = source.recovery().stop();
    const double standstillSpeed = defaults.Chart.StandstillSpeed;
    const bool disabled = !source.parking_enabled();
    const auto& safety = source.safety_state();
    const bool normalCancel = disabled && safety.reason() == "cancelled" &&
        (safety.state() == "braking" || safety.state() == "stopped");
    if (safety.state() != "none" && !normalCancel) {
      error = "bridge_safety_stop";
    } else if (!disabled && (source.slot_track_stopper_num() != 0 || source.stopper_point_num() != 0)) {
      error = "unsupported_stopper_geometry";
    } else if (std::hypot(source.road_gravity_x(), source.road_gravity_y()) > 9.80665 ||
        (stop.state() == "stopped" &&
         !disabled && (source.vehicle_motion_speed() > standstillSpeed ||
          std::abs(source.vehicle_speed()) > standstillSpeed))) {
      error = "inconsistent_motion_feedback";
    } else {
      valid = disabled || pangu::modules::ValidateApaRequest(source, &error);
    }
  }
  return valid;
}

/** @brief Copies same-frame feedback without treating a command as a measurement. */
void copyFeedback(const ApaInput& source, const MeasuredFeedback& measured,
    Real maxAbsAcceleration, VehicleFeedbackData& feedback) {
  const auto& recovery = source.recovery();
  const auto& stop = recovery.stop();
  feedback.vehicleX = source.vehicle_x();
  feedback.vehicleY = source.vehicle_y();
  feedback.vehicleYaw = source.vehicle_yaw();
  feedback.speed = source.vehicle_speed();
  feedback.yawRate = measured.YawRate;
  feedback.steerAngle = measured.SteerAngle;
  feedback.gear = source.gear_pos();
  feedback.timestamp = source.sim_time_sec();
  feedback.valid = true;

  auto& native = feedback.native;
  native.present = true;
  std::copy(source.vehicle_profile_id().begin(), source.vehicle_profile_id().end(),
      native.vehicleProfileId.begin());
  native.frameId = source.carla_frame_id();
  native.motionSpeed = source.vehicle_motion_speed();
  native.longitudinalAcceleration = source.vehicle_acceleration();
  native.roadGravityX = source.road_gravity_x();
  native.roadGravityY = source.road_gravity_y();
  native.cycleTime = source.cycle_time();
  native.steeringCommand = source.vehicle_steering_command_rad();
  native.maxAbsAcceleration = maxAbsAcceleration;
  native.recoveryId = recovery.recovery_id();
  native.stopEventId = stop.event_id();
  native.stopConfirmed = stop.state() == "stopped";
  native.stopStandstillDuration = stop.standstill_sec();
}

/** @brief Copies task corners in stock order and derives typed dimensions from their edges. */
void copyTask(const ApaInput& source, ParkingTaskData& task) {
  task.taskId = static_cast<Integer>(source.task_id());
  task.parkingAction = source.parking_action();
  task.targetSlotKind = source.target_slot_kind();
  task.targetX = source.target_x();
  task.targetY = source.target_y();
  task.targetYaw = source.target_theta();
  task.slotPoint1X = source.slot_point1_x();
  task.slotPoint1Y = source.slot_point1_y();
  task.slotPoint2X = source.slot_point2_x();
  task.slotPoint2Y = source.slot_point2_y();
  task.slotPoint3X = source.slot_point3_x();
  task.slotPoint3Y = source.slot_point3_y();
  task.slotPoint4X = source.slot_point4_x();
  task.slotPoint4Y = source.slot_point4_y();
  task.slotEntranceEdge = source.slot_entry();
  task.minTurningRadius = source.r_min();
  task.needHybridFusion = source.need_hybrid_algorithm_fusion();
  task.slotWidth = std::hypot(task.slotPoint2X - task.slotPoint1X, task.slotPoint2Y - task.slotPoint1Y);
  task.slotLength = std::hypot(task.slotPoint3X - task.slotPoint2X, task.slotPoint3Y - task.slotPoint2Y);
  task.taskValid = true;
}

/** @brief Copies world XY geometry without merging hard and virtual boundaries. */
void copyEnvironment(const ApaInput& source, EnvironmentObstacleData& env) {
  env.boundaryLineCount = source.boundary_line_num();
  env.virtualLineCount = source.virtual_boundary_line_num();
  env.obstaclePointCount = source.boundary_sep_point_num();
  const auto copy = [](const auto& field, auto& values) {
    std::copy(field.begin(), field.end(), values.begin());
  };
  copy(source.boundary_line_x1(), env.lineStartX);
  copy(source.boundary_line_y1(), env.lineStartY);
  copy(source.boundary_line_x2(), env.lineEndX);
  copy(source.boundary_line_y2(), env.lineEndY);
  copy(source.virtual_boundary_p1_x(), env.virtualLineStartX);
  copy(source.virtual_boundary_p1_y(), env.virtualLineStartY);
  copy(source.virtual_boundary_p2_x(), env.virtualLineEndX);
  copy(source.virtual_boundary_p2_y(), env.virtualLineEndY);
  copy(source.boundary_sep_point_x(), env.pointX);
  copy(source.boundary_sep_point_y(), env.pointY);

  auto& live = env.liveScene;
  live.present = true;
  live.version = source.scene().version();
  live.obstacleCount = source.scene().obstacles_size();
  for (int i = 0; i < live.obstacleCount; ++i) {
    const auto& obstacle = source.scene().obstacles(i);
    auto& target = live.obstacles[i];
    copy(obstacle.id(), target.sourceId);
    target.velocityX = obstacle.velocity_x();
    target.velocityY = obstacle.velocity_y();
    target.vertexCount = obstacle.footprint_size();
    for (int j = 0; j < target.vertexCount; ++j) {
      target.vertexX[j] = obstacle.footprint(j).x();
      target.vertexY[j] = obstacle.footprint(j).y();
    }
  }
  env.environmentValid = true;
}

} // namespace

/** @brief Measures general dwell across consecutive stopped physics frames. */
void StandstillHistory::observe(const ApaInput& source, Real speedLimit,
    VehicleFeedbackData& feedback) {
  const auto frame = source.carla_frame_id();
  const auto now = source.sim_time_sec();
  const auto step = source.cycle_time();
  const bool sameStream = taskId_ == source.task_id() && sessionId_ == source.session_id() &&
      std::abs(step - cycleTime_) < 1.e-6;
  const bool repeated = sameStream && frame == frameId_ && now == timestamp_;
  const Real elapsed = now - timestamp_;
  const bool continuous = sameStream && frame > frameId_ && frame - frameId_ == 1 &&
      elapsed > 0.0 && std::abs(elapsed - step) < 1.e-5;
  const bool stopped = source.vehicle_motion_speed() <= speedLimit &&
      std::abs(source.vehicle_speed()) <= speedLimit;
  if (!(stopped && stopped_ && (repeated || continuous))) {
    stoppedSince_ = now;
  }
  feedback.standstill = stopped;
  feedback.standstillDuration = stopped ? now - stoppedSince_ : 0.0;
  sessionId_ = source.session_id();
  taskId_ = source.task_id();
  frameId_ = frame;
  timestamp_ = now;
  cycleTime_ = step;
  stopped_ = stopped;
}

bool adaptInput(const ApaInput& source, const MeasuredFeedback& measured,
    StandstillHistory& history, runtime::ApaRuntimeHost::Input& output, std::string& error) {
  output = {};
  error.clear();
  ApaMocoParkingControlParam_t defaults{};
  apaMocoParkingControlDefaultParam(&defaults);
  const Real limit = std::max(defaults.Longi.AccelerationUpperLimit,
      -defaults.Longi.AccelerationLowerLimit);
  const bool validLimit = std::isfinite(limit) && limit > 0.0;
  const bool valid = validLimit && validateSource(source, measured, defaults, error) &&
      (!source.parking_enabled() || validateCapacity(source, output, error));
  if (valid) {
    copyFeedback(source, measured, limit, output.feedback);
    history.observe(source, defaults.Chart.StandstillSpeed, output.feedback);
    output.parkingEnabled = source.parking_enabled();
    if (output.parkingEnabled) {
      copyTask(source, output.task);
      copyEnvironment(source, output.environment);
    } else {
      history = {};
    }
  } else {
    history = {};
    if (!validLimit) {
      error = "invalid_native_default_acceleration_limit";
    }
  }
  return valid;
}

} // namespace apa::bridge1112
