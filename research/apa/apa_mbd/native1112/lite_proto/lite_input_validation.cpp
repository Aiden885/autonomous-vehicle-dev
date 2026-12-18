#include "apa_input_contract.h"
#include "apa_scene_limits.h"
#include "apaPlanningTypes.h"
#include "apaVehicleDefaults.h"

#include <cmath>
#include <string>
#include <vector>

namespace pangu::modules {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool checkFiniteRange(double value, double low, double high, const char* name, std::string* error) {
  if (!std::isfinite(value) || value < low || value > high) {
    if (error) *error = std::string("out_of_range:") + name;
    return false;
  }
  return true;
}

bool sessionValid(const std::string& session) {
  if (session.empty() || session.size() > 128) return false;
  for (unsigned char c : session) {
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.')) {
      return false;
    }
  }
  return true;
}

bool safetyValid(const ApaSafetyState& safety) {
  if (!std::isfinite(safety.standstill_sec()) || safety.standstill_sec() < 0.0 ||
      safety.reason().size() > 512) {
    return false;
  }
  if (safety.state() == "none") {
    return safety.reason().empty() && safety.standstill_sec() == 0.0;
  }
  return safety.event_id() != 0 && !safety.reason().empty() &&
      (safety.state() == "braking" || safety.state() == "stopped" || safety.state() == "unconfirmed");
}

bool checkArrayGroup(const char* countName, int count, int capacity,
    const std::vector<std::pair<const char*, const std::vector<double>*>>& arrays,
    std::string* error) {
  if (count < 0 || count > capacity) {
    if (error) *error = std::string("capacity:") + countName;
    return false;
  }
  for (const auto& [name, values] : arrays) {
    if (static_cast<int>(values->size()) != count) {
      if (error) *error = std::string("array_length:") + name;
      return false;
    }
    for (int i = 0; i < count; ++i) {
      const double v = (*values)[static_cast<size_t>(i)];
      if (!std::isfinite(v) || std::fabs(v) > 1e6) {
        if (error) *error = std::string("out_of_range:") + name;
        return false;
      }
    }
  }
  return true;
}

} // namespace

bool ValidateApaFeedback(const ApaInput& in, std::string* error) {
  if (in.vehicle_profile_id() != APA_VEHICLE_PROFILE_ID) {
    if (error) *error = "vehicle_profile_mismatch";
    return false;
  }
  if (!sessionValid(in.session_id()) || in.task_id() == 0 || in.carla_frame_id() == 0 ||
      !std::isfinite(in.sim_time_sec()) || in.sim_time_sec() < 0.0) {
    if (error) *error = "invalid_feedback_identity";
    return false;
  }
  const bool numbersOk =
      checkFiniteRange(in.vehicle_x(), -1e6, 1e6, "vehicle_x", error) &&
      checkFiniteRange(in.vehicle_y(), -1e6, 1e6, "vehicle_y", error) &&
      checkFiniteRange(in.vehicle_yaw(), -2 * kPi, 2 * kPi, "vehicle_yaw", error) &&
      checkFiniteRange(in.vehicle_speed(), -100, 100, "vehicle_speed", error) &&
      checkFiniteRange(in.vehicle_motion_speed(), 0, 100, "vehicle_motion_speed", error) &&
      checkFiniteRange(in.vehicle_acceleration(), -100, 100, "vehicle_acceleration", error) &&
      checkFiniteRange(in.road_gravity_x(), -9.80665, 9.80665, "road_gravity_x", error) &&
      checkFiniteRange(in.road_gravity_y(), -9.80665, 9.80665, "road_gravity_y", error) &&
      checkFiniteRange(in.vehicle_steering_command_rad(), -1.5, 1.5, "vehicle_steering_command_rad", error) &&
      checkFiniteRange(in.cycle_time(), 1e-6, 0.02, "cycle_time", error) &&
      checkFiniteRange(static_cast<double>(in.gear_pos()), 0, 3, "gear_pos", error) &&
      checkFiniteRange(static_cast<double>(in.parking_action()), 1, 2, "parking_action", error);
  if (!numbersOk) return false;

  if (in.vehicle_motion_speed() + 1.e-4 < std::fabs(in.vehicle_speed())) {
    if (error) *error = "invalid_motion_speed";
    return false;
  }
  if (in.planning_only() && (!in.parking_enabled() || in.parking_action() != 1)) {
    if (error) *error = "invalid_planning_only_mode";
    return false;
  }
  const double ratio = 0.02 / in.cycle_time();
  if (std::fabs(ratio - std::round(ratio)) > 1e-4) {
    if (error) *error = "invalid_cycle_time";
    return false;
  }
  if (!in.has_safety_state() || !safetyValid(in.safety_state())) {
    if (error) *error = "invalid_safety_state";
    return false;
  }
  if (!in.has_recovery() || !in.recovery().has_stop() || !safetyValid(in.recovery().stop()) ||
      (!in.recovery().stop().reason().empty() && in.recovery().recovery_id() == 0)) {
    if (error) *error = "invalid_recovery_feedback";
    return false;
  }
  if (!in.has_scene() || in.scene().version() != in.carla_frame_id() ||
      in.scene().obstacles_size() > kApaSceneMaxObstacles) {
    if (error) *error = "invalid_scene_version_or_capacity";
    return false;
  }
  for (const auto& obstacle : in.scene().obstacles()) {
    const int count = obstacle.footprint_size();
    if (obstacle.id().empty() || obstacle.id().size() > 96 || count < 3 || count > 8 ||
        !std::isfinite(obstacle.velocity_x()) || std::fabs(obstacle.velocity_x()) > 100 ||
        !std::isfinite(obstacle.velocity_y()) || std::fabs(obstacle.velocity_y()) > 100) {
      if (error) *error = "invalid_scene_obstacle";
      return false;
    }
    double orientation = 0.0;
    for (int i = 0; i < count; ++i) {
      const auto& a = obstacle.footprint(i);
      const auto& b = obstacle.footprint((i + 1) % count);
      if (!std::isfinite(a.x()) || !std::isfinite(a.y()) || std::fabs(a.x()) > 1e6 || std::fabs(a.y()) > 1e6) {
        if (error) *error = "invalid_scene_coordinate";
        return false;
      }
      for (int j = 0; j < count; ++j) {
        if (j == i || j == (i + 1) % count) continue;
        const auto& c = obstacle.footprint(j);
        const double cross = (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
        if (!std::isfinite(cross) || std::fabs(cross) < 1e-8 || (orientation && cross * orientation <= 0.0)) {
          if (error) *error = "invalid_scene_convex_polygon";
          return false;
        }
        orientation = cross;
      }
    }
  }
  return true;
}

bool ValidateApaRequest(const ApaInput& in, std::string* error) {
  if (in.vehicle_profile_id() != APA_VEHICLE_PROFILE_ID) {
    if (error) *error = "vehicle_profile_mismatch";
    return false;
  }
  const bool numbersOk =
      checkFiniteRange(in.target_x(), -1e6, 1e6, "target_x", error) &&
      checkFiniteRange(in.target_y(), -1e6, 1e6, "target_y", error) &&
      checkFiniteRange(in.target_theta(), -2 * kPi, 2 * kPi, "target_theta", error) &&
      checkFiniteRange(in.r_min(), 1e-6, 1000, "r_min", error) &&
      checkFiniteRange(in.entry_point_x(), -1e6, 1e6, "entry_point_x", error) &&
      checkFiniteRange(in.entry_point_y(), -1e6, 1e6, "entry_point_y", error) &&
      checkFiniteRange(in.slot_point1_x(), -1e6, 1e6, "slot_point1_x", error) &&
      checkFiniteRange(in.slot_point1_y(), -1e6, 1e6, "slot_point1_y", error) &&
      checkFiniteRange(in.slot_point2_x(), -1e6, 1e6, "slot_point2_x", error) &&
      checkFiniteRange(in.slot_point2_y(), -1e6, 1e6, "slot_point2_y", error) &&
      checkFiniteRange(in.slot_point3_x(), -1e6, 1e6, "slot_point3_x", error) &&
      checkFiniteRange(in.slot_point3_y(), -1e6, 1e6, "slot_point3_y", error) &&
      checkFiniteRange(in.slot_point4_x(), -1e6, 1e6, "slot_point4_x", error) &&
      checkFiniteRange(in.slot_point4_y(), -1e6, 1e6, "slot_point4_y", error) &&
      checkFiniteRange(in.angle_offset(), -1000, 1000, "angle_offset", error) &&
      checkFiniteRange(in.shortcut_threshold(), 0, 1000, "shortcut_threshold", error) &&
      checkFiniteRange(static_cast<double>(in.parking_action()), 1, 2, "parking_action", error) &&
      checkFiniteRange(static_cast<double>(in.target_slot_kind()), 1, 4, "target_slot_kind", error) &&
      checkFiniteRange(static_cast<double>(in.slot_entry()), 1, 4, "slot_entry", error) &&
      checkFiniteRange(static_cast<double>(in.parking_type()), 0, 3, "parking_type", error) &&
      checkFiniteRange(static_cast<double>(in.surrounding_type()), 0, 4, "surrounding_type", error);
  if (!numbersOk) return false;

  const bool groupsOk =
      checkArrayGroup("boundary_line_num", in.boundary_line_num(), APA_SCENARIO_BOUNDARY_LINE_MAX,
          {{"boundary_line_x1", &in.boundary_line_x1()},
           {"boundary_line_y1", &in.boundary_line_y1()},
           {"boundary_line_x2", &in.boundary_line_x2()},
           {"boundary_line_y2", &in.boundary_line_y2()}},
          error) &&
      checkArrayGroup("virtual_boundary_line_num", in.virtual_boundary_line_num(), APA_SCENARIO_BOUNDARY_LINE_MAX,
          {{"virtual_boundary_p1_x", &in.virtual_boundary_p1_x()},
           {"virtual_boundary_p1_y", &in.virtual_boundary_p1_y()},
           {"virtual_boundary_p2_x", &in.virtual_boundary_p2_x()},
           {"virtual_boundary_p2_y", &in.virtual_boundary_p2_y()}},
          error) &&
      checkArrayGroup("slot_track_stopper_num", in.slot_track_stopper_num(), APA_SCENARIO_BOUNDARY_LINE_MAX,
          {{"slot_track_stopper_x1", &in.slot_track_stopper_x1()},
           {"slot_track_stopper_y1", &in.slot_track_stopper_y1()},
           {"slot_track_stopper_x2", &in.slot_track_stopper_x2()},
           {"slot_track_stopper_y2", &in.slot_track_stopper_y2()}},
          error) &&
      checkArrayGroup("boundary_sep_point_num", in.boundary_sep_point_num(), APA_SCENARIO_BOUNDARY_POINT_MAX,
          {{"boundary_sep_point_x", &in.boundary_sep_point_x()},
           {"boundary_sep_point_y", &in.boundary_sep_point_y()}},
          error) &&
      checkArrayGroup("stopper_point_num", in.stopper_point_num(), APA_SCENARIO_BOUNDARY_POINT_MAX,
          {{"stopper_point_x", &in.stopper_point_x()},
           {"stopper_point_y", &in.stopper_point_y()}},
          error);
  if (!groupsOk) return false;

  const double x[] = {in.slot_point1_x(), in.slot_point2_x(), in.slot_point3_x(), in.slot_point4_x()};
  const double y[] = {in.slot_point1_y(), in.slot_point2_y(), in.slot_point3_y(), in.slot_point4_y()};
  double orientation = 0.0;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    const int k = (i + 2) % 4;
    const double cross = (x[j] - x[i]) * (y[k] - y[j]) - (y[j] - y[i]) * (x[k] - x[j]);
    if (std::fabs(cross) < 1e-6 || (i && cross * orientation <= 0.0)) {
      if (error) *error = "invalid_slot_quadrilateral";
      return false;
    }
    orientation = cross;
  }
  if (in.has_goal_tolerance()) {
    const auto& goal = in.goal_tolerance();
    if (!std::isfinite(goal.position_m()) || goal.position_m() <= 0.0 || goal.position_m() > 1000 ||
        !std::isfinite(goal.yaw_rad()) || goal.yaw_rad() <= 0.0 || goal.yaw_rad() > kPi) {
      if (error) *error = "invalid_goal_tolerance";
      return false;
    }
  }
  return true;
}

} // namespace pangu::modules
