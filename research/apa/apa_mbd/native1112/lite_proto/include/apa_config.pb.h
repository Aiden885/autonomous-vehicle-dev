#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace pangu::modules {

namespace lite_proto_detail {

inline void appendBytes(std::string& out, const void* data, size_t size) {
  out.append(static_cast<const char*>(data), size);
}

template <typename T>
inline void writePod(std::string& out, const T& value) {
  appendBytes(out, &value, sizeof(T));
}

inline void writeBool(std::string& out, bool value) {
  const uint8_t byte = value ? 1 : 0;
  writePod(out, byte);
}

inline void writeString(std::string& out, const std::string& value) {
  const uint32_t size = static_cast<uint32_t>(value.size());
  writePod(out, size);
  appendBytes(out, value.data(), value.size());
}

inline void writeDoubleVec(std::string& out, const std::vector<double>& vec) {
  const uint32_t size = static_cast<uint32_t>(vec.size());
  writePod(out, size);
  if (size > 0) {
    appendBytes(out, vec.data(), size * sizeof(double));
  }
}

template <typename T>
inline bool readPod(const std::string& in, size_t& pos, T& value) {
  if (pos + sizeof(T) > in.size()) return false;
  std::memcpy(&value, in.data() + pos, sizeof(T));
  pos += sizeof(T);
  return true;
}

inline bool readBool(const std::string& in, size_t& pos, bool& value) {
  uint8_t byte = 0;
  if (!readPod(in, pos, byte)) return false;
  value = byte != 0;
  return true;
}

inline bool readString(const std::string& in, size_t& pos, std::string& value) {
  uint32_t size = 0;
  if (!readPod(in, pos, size) || pos + size > in.size()) return false;
  value.assign(in.data() + pos, size);
  pos += size;
  return true;
}

inline bool readDoubleVec(const std::string& in, size_t& pos, std::vector<double>& vec) {
  uint32_t size = 0;
  if (!readPod(in, pos, size)) return false;
  const size_t byteSize = static_cast<size_t>(size) * sizeof(double);
  if (size > (1U << 20) || pos + byteSize > in.size()) return false;
  vec.resize(size);
  if (byteSize > 0) {
    std::memcpy(vec.data(), in.data() + pos, byteSize);
    pos += byteSize;
  }
  return true;
}

} // namespace lite_proto_detail

#define APA_LITE_SCALAR_FIELD(TYPE, NAME, DEFAULT) \
 private: \
  TYPE NAME##_ = DEFAULT; \
 public: \
  TYPE NAME() const { return NAME##_; } \
  void set_##NAME(TYPE value) { NAME##_ = value; } \
  void clear_##NAME() { NAME##_ = DEFAULT; }

#define APA_LITE_STRING_FIELD(NAME) \
 private: \
  std::string NAME##_; \
 public: \
  const std::string& NAME() const { return NAME##_; } \
  void set_##NAME(const std::string& value) { NAME##_ = value; } \
  void set_##NAME(const char* value) { NAME##_ = value ? value : ""; } \
  std::string* mutable_##NAME() { return &NAME##_; } \
  void clear_##NAME() { NAME##_.clear(); }

#define APA_LITE_REPEATED_DOUBLE_FIELD(NAME) \
 private: \
  std::vector<double> NAME##_; \
 public: \
  int NAME##_size() const { return static_cast<int>(NAME##_.size()); } \
  double NAME(int index) const { return NAME##_[static_cast<size_t>(index)]; } \
  void add_##NAME(double value) { NAME##_.push_back(value); } \
  const std::vector<double>& NAME() const { return NAME##_; } \
  std::vector<double>* mutable_##NAME() { return &NAME##_; } \
  void clear_##NAME() { NAME##_.clear(); }

#define APA_LITE_SUBMSG_FIELD(TYPE, NAME) \
 private: \
  TYPE NAME##_; \
  bool has_##NAME##_ = false; \
 public: \
  bool has_##NAME() const { return has_##NAME##_; } \
  const TYPE& NAME() const { return NAME##_; } \
  TYPE* mutable_##NAME() { \
    has_##NAME##_ = true; \
    return &NAME##_; \
  } \
  void clear_##NAME() { \
    NAME##_.Clear(); \
    has_##NAME##_ = false; \
  }

class ApaPoint2D {
 public:
  void Clear() {
    x_ = 0.0;
    y_ = 0.0;
  }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writePod(out, x_);
    lite_proto_detail::writePod(out, y_);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    return lite_proto_detail::readPod(in, pos, x_) &&
        lite_proto_detail::readPod(in, pos, y_);
  }

  APA_LITE_SCALAR_FIELD(double, x, 0.0)
  APA_LITE_SCALAR_FIELD(double, y, 0.0)
};

class ApaObstacle {
 public:
  void Clear() {
    id_.clear();
    footprint_.clear();
    velocity_x_ = 0.0;
    velocity_y_ = 0.0;
  }

  int footprint_size() const { return static_cast<int>(footprint_.size()); }
  const ApaPoint2D& footprint(int index) const { return footprint_[static_cast<size_t>(index)]; }
  ApaPoint2D* add_footprint() {
    footprint_.emplace_back();
    return &footprint_.back();
  }
  const std::vector<ApaPoint2D>& footprint() const { return footprint_; }
  std::vector<ApaPoint2D>* mutable_footprint() { return &footprint_; }
  void clear_footprint() { footprint_.clear(); }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writeString(out, id_);
    const uint32_t count = static_cast<uint32_t>(footprint_.size());
    lite_proto_detail::writePod(out, count);
    for (const auto& pt : footprint_) {
      pt.writeBinary(out);
    }
    lite_proto_detail::writePod(out, velocity_x_);
    lite_proto_detail::writePod(out, velocity_y_);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    Clear();
    uint32_t count = 0;
    if (!lite_proto_detail::readString(in, pos, id_) ||
        !lite_proto_detail::readPod(in, pos, count) || count > (1U << 16)) {
      return false;
    }
    footprint_.resize(count);
    for (uint32_t i = 0; i < count; ++i) {
      if (!footprint_[i].readBinary(in, pos)) return false;
    }
    return lite_proto_detail::readPod(in, pos, velocity_x_) &&
        lite_proto_detail::readPod(in, pos, velocity_y_);
  }

 private:
  std::vector<ApaPoint2D> footprint_;

  APA_LITE_STRING_FIELD(id)
  APA_LITE_SCALAR_FIELD(double, velocity_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, velocity_y, 0.0)
};

class ApaScene {
 public:
  void Clear() {
    version_ = 0;
    obstacles_.clear();
  }

  int obstacles_size() const { return static_cast<int>(obstacles_.size()); }
  const ApaObstacle& obstacles(int index) const { return obstacles_[static_cast<size_t>(index)]; }
  ApaObstacle* add_obstacles() {
    obstacles_.emplace_back();
    return &obstacles_.back();
  }
  const std::vector<ApaObstacle>& obstacles() const { return obstacles_; }
  std::vector<ApaObstacle>* mutable_obstacles() { return &obstacles_; }
  void clear_obstacles() { obstacles_.clear(); }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writePod(out, version_);
    const uint32_t count = static_cast<uint32_t>(obstacles_.size());
    lite_proto_detail::writePod(out, count);
    for (const auto& obs : obstacles_) {
      obs.writeBinary(out);
    }
  }

  bool readBinary(const std::string& in, size_t& pos) {
    Clear();
    uint32_t count = 0;
    if (!lite_proto_detail::readPod(in, pos, version_) ||
        !lite_proto_detail::readPod(in, pos, count) || count > (1U << 16)) {
      return false;
    }
    obstacles_.resize(count);
    for (uint32_t i = 0; i < count; ++i) {
      if (!obstacles_[i].readBinary(in, pos)) return false;
    }
    return true;
  }

 private:
  std::vector<ApaObstacle> obstacles_;

  APA_LITE_SCALAR_FIELD(uint64_t, version, 0)
};

class ApaSafetyState {
 public:
  void Clear() {
    event_id_ = 0;
    reason_.clear();
    state_.clear();
    standstill_sec_ = 0.0;
  }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writePod(out, event_id_);
    lite_proto_detail::writeString(out, reason_);
    lite_proto_detail::writeString(out, state_);
    lite_proto_detail::writePod(out, standstill_sec_);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    return lite_proto_detail::readPod(in, pos, event_id_) &&
        lite_proto_detail::readString(in, pos, reason_) &&
        lite_proto_detail::readString(in, pos, state_) &&
        lite_proto_detail::readPod(in, pos, standstill_sec_);
  }

  APA_LITE_SCALAR_FIELD(uint64_t, event_id, 0)
  APA_LITE_STRING_FIELD(reason)
  APA_LITE_STRING_FIELD(state)
  APA_LITE_SCALAR_FIELD(double, standstill_sec, 0.0)
};

class ApaInputValidation {
 public:
  void Clear() {
    feedback_valid_ = false;
    request_valid_ = false;
    error_.clear();
  }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writeBool(out, feedback_valid_);
    lite_proto_detail::writeBool(out, request_valid_);
    lite_proto_detail::writeString(out, error_);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    return lite_proto_detail::readBool(in, pos, feedback_valid_) &&
        lite_proto_detail::readBool(in, pos, request_valid_) &&
        lite_proto_detail::readString(in, pos, error_);
  }

  APA_LITE_SCALAR_FIELD(bool, feedback_valid, false)
  APA_LITE_SCALAR_FIELD(bool, request_valid, false)
  APA_LITE_STRING_FIELD(error)
};

class ApaRecoveryFeedback {
 public:
  void Clear() {
    recovery_id_ = 0;
    clear_stop();
  }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writePod(out, recovery_id_);
    lite_proto_detail::writeBool(out, has_stop_);
    stop_.writeBinary(out);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    return lite_proto_detail::readPod(in, pos, recovery_id_) &&
        lite_proto_detail::readBool(in, pos, has_stop_) &&
        stop_.readBinary(in, pos);
  }

  APA_LITE_SCALAR_FIELD(uint64_t, recovery_id, 0)
  APA_LITE_SUBMSG_FIELD(ApaSafetyState, stop)
};

class ApaGoalTolerance {
 public:
  void Clear() {
    position_m_ = 0.0;
    yaw_rad_ = 0.0;
  }

  void writeBinary(std::string& out) const {
    lite_proto_detail::writePod(out, position_m_);
    lite_proto_detail::writePod(out, yaw_rad_);
  }

  bool readBinary(const std::string& in, size_t& pos) {
    return lite_proto_detail::readPod(in, pos, position_m_) &&
        lite_proto_detail::readPod(in, pos, yaw_rad_);
  }

  APA_LITE_SCALAR_FIELD(double, position_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, yaw_rad, 0.0)
};

class ApaOnlineSafety {
 public:
  void Clear() {
    blocked_ = false;
    scene_version_ = 0;
    plan_scene_version_ = 0;
    reason_.clear();
    obstacle_id_.clear();
    checked_distance_m_ = 0.0;
  }

  APA_LITE_SCALAR_FIELD(bool, blocked, false)
  APA_LITE_SCALAR_FIELD(uint64_t, scene_version, 0)
  APA_LITE_SCALAR_FIELD(uint64_t, plan_scene_version, 0)
  APA_LITE_STRING_FIELD(reason)
  APA_LITE_STRING_FIELD(obstacle_id)
  APA_LITE_SCALAR_FIELD(double, checked_distance_m, 0.0)
};

class ApaActuationLimits {
 public:
  void Clear() {
    max_abs_target_speed_mps_ = 0.0;
    max_abs_accel_mps2_ = 0.0;
    max_abs_steer_rad_ = 0.0;
  }

  APA_LITE_SCALAR_FIELD(double, max_abs_target_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, max_abs_accel_mps2, 0.0)
  APA_LITE_SCALAR_FIELD(double, max_abs_steer_rad, 0.0)
};

class ApaExecutionLimits {
 public:
  void Clear() {
    cusp_position_m_ = 0.0;
    cusp_yaw_rad_ = 0.0;
    goal_position_m_ = 0.0;
    goal_yaw_rad_ = 0.0;
    standstill_speed_mps_ = 0.0;
    cusp_dwell_sec_ = 0.0;
    goal_dwell_sec_ = 0.0;
    gear_dwell_sec_ = 0.0;
    reference_distance_m_ = 0.0;
    reference_yaw_rad_ = 0.0;
  }

  APA_LITE_SCALAR_FIELD(double, cusp_position_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, cusp_yaw_rad, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_position_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_yaw_rad, 0.0)
  APA_LITE_SCALAR_FIELD(double, standstill_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, cusp_dwell_sec, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_dwell_sec, 0.0)
  APA_LITE_SCALAR_FIELD(double, gear_dwell_sec, 0.0)
  APA_LITE_SCALAR_FIELD(double, reference_distance_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, reference_yaw_rad, 0.0)
};

class ApaPlanningLimits {
 public:
  void Clear() {
    attempt_timeout_sec_ = 0.0;
    recovery_timeout_sec_ = 0.0;
    max_attempts_ = 0;
    retry_delay_sec_ = 0.0;
  }

  APA_LITE_SCALAR_FIELD(double, attempt_timeout_sec, 0.0)
  APA_LITE_SCALAR_FIELD(double, recovery_timeout_sec, 0.0)
  APA_LITE_SCALAR_FIELD(uint32_t, max_attempts, 0)
  APA_LITE_SCALAR_FIELD(double, retry_delay_sec, 0.0)
};

class ApaParams {
 public:
  void Clear() {
    work_root_.clear();
    timer_duration_ = 0.0;
    target_speed_mps_ = 0.0;
    max_accel_mps2_ = 0.0;
    max_steer_rad_ = 0.0;
    enable_control_ = false;
    forward_ref_speed_mps_ = 0.0;
    reverse_ref_speed_mps_ = 0.0;
    terminal_keep_speed_mps_ = 0.0;
    minimum_tracking_speed_mps_ = 0.0;
    slowdown_distance_m_ = 0.0;
    control_period_sec_ = 0.0;
    clear_execution_limits();
    clear_planning_limits();
    cusp_approach_speed_mps_ = 0.0;
    short_segment_length_m_ = 0.0;
    short_segment_speed_mps_ = 0.0;
  }

  APA_LITE_STRING_FIELD(work_root)
  APA_LITE_SCALAR_FIELD(double, timer_duration, 0.0)
  APA_LITE_SCALAR_FIELD(double, target_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, max_accel_mps2, 0.0)
  APA_LITE_SCALAR_FIELD(double, max_steer_rad, 0.0)
  APA_LITE_SCALAR_FIELD(bool, enable_control, false)
  APA_LITE_SCALAR_FIELD(double, forward_ref_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, reverse_ref_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, terminal_keep_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, minimum_tracking_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, slowdown_distance_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, control_period_sec, 0.0)
  APA_LITE_SUBMSG_FIELD(ApaExecutionLimits, execution_limits)
  APA_LITE_SUBMSG_FIELD(ApaPlanningLimits, planning_limits)
  APA_LITE_SCALAR_FIELD(double, cusp_approach_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, short_segment_length_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, short_segment_speed_mps, 0.0)
};

class ApaConfig {
 public:
  void Clear() {
    clear_params();
  }

  APA_LITE_SUBMSG_FIELD(ApaParams, params)
};

class ApaInput {
 public:
  void Clear() {
    *this = ApaInput{};
  }

  std::string SerializeAsString() const {
    std::string out;
    out.reserve(512);
    static constexpr char kMagic[8] = {'A', 'P', 'A', 'L', 'I', 'T', 'E', '1'};
    lite_proto_detail::appendBytes(out, kMagic, sizeof(kMagic));
    lite_proto_detail::writePod(out, frame_id_);
    lite_proto_detail::writePod(out, vehicle_x_);
    lite_proto_detail::writePod(out, vehicle_y_);
    lite_proto_detail::writePod(out, vehicle_yaw_);
    lite_proto_detail::writePod(out, vehicle_speed_);
    lite_proto_detail::writePod(out, vehicle_acceleration_);
    lite_proto_detail::writePod(out, gear_pos_);
    lite_proto_detail::writePod(out, cycle_time_);
    lite_proto_detail::writePod(out, parking_action_);
    lite_proto_detail::writePod(out, target_slot_kind_);
    lite_proto_detail::writePod(out, target_x_);
    lite_proto_detail::writePod(out, target_y_);
    lite_proto_detail::writePod(out, target_theta_);
    lite_proto_detail::writePod(out, r_min_);
    lite_proto_detail::writePod(out, entry_point_x_);
    lite_proto_detail::writePod(out, entry_point_y_);
    lite_proto_detail::writePod(out, slot_point1_x_);
    lite_proto_detail::writePod(out, slot_point1_y_);
    lite_proto_detail::writePod(out, slot_point2_x_);
    lite_proto_detail::writePod(out, slot_point2_y_);
    lite_proto_detail::writePod(out, slot_point3_x_);
    lite_proto_detail::writePod(out, slot_point3_y_);
    lite_proto_detail::writePod(out, slot_point4_x_);
    lite_proto_detail::writePod(out, slot_point4_y_);
    lite_proto_detail::writePod(out, slot_entry_);
    lite_proto_detail::writePod(out, parking_type_);
    lite_proto_detail::writePod(out, surrounding_type_);
    lite_proto_detail::writePod(out, angle_offset_);
    lite_proto_detail::writePod(out, boundary_line_num_);
    lite_proto_detail::writeDoubleVec(out, boundary_line_x1_);
    lite_proto_detail::writeDoubleVec(out, boundary_line_y1_);
    lite_proto_detail::writeDoubleVec(out, boundary_line_x2_);
    lite_proto_detail::writeDoubleVec(out, boundary_line_y2_);
    lite_proto_detail::writePod(out, virtual_boundary_line_num_);
    lite_proto_detail::writeDoubleVec(out, virtual_boundary_p1_x_);
    lite_proto_detail::writeDoubleVec(out, virtual_boundary_p1_y_);
    lite_proto_detail::writeDoubleVec(out, virtual_boundary_p2_x_);
    lite_proto_detail::writeDoubleVec(out, virtual_boundary_p2_y_);
    lite_proto_detail::writePod(out, slot_track_stopper_num_);
    lite_proto_detail::writeDoubleVec(out, slot_track_stopper_x1_);
    lite_proto_detail::writeDoubleVec(out, slot_track_stopper_y1_);
    lite_proto_detail::writeDoubleVec(out, slot_track_stopper_x2_);
    lite_proto_detail::writeDoubleVec(out, slot_track_stopper_y2_);
    lite_proto_detail::writePod(out, boundary_sep_point_num_);
    lite_proto_detail::writeDoubleVec(out, boundary_sep_point_x_);
    lite_proto_detail::writeDoubleVec(out, boundary_sep_point_y_);
    lite_proto_detail::writePod(out, stopper_point_num_);
    lite_proto_detail::writeDoubleVec(out, stopper_point_x_);
    lite_proto_detail::writeDoubleVec(out, stopper_point_y_);
    lite_proto_detail::writeBool(out, shortcut_switch_);
    lite_proto_detail::writePod(out, shortcut_threshold_);
    lite_proto_detail::writeBool(out, need_hybrid_algorithm_fusion_);
    lite_proto_detail::writePod(out, sim_time_sec_);
    lite_proto_detail::writePod(out, carla_frame_id_);
    lite_proto_detail::writeString(out, session_id_);
    lite_proto_detail::writePod(out, task_id_);
    lite_proto_detail::writeBool(out, parking_enabled_);
    lite_proto_detail::writeBool(out, has_goal_tolerance_);
    goal_tolerance_.writeBinary(out);
    lite_proto_detail::writeBool(out, has_safety_state_);
    safety_state_.writeBinary(out);
    lite_proto_detail::writeBool(out, has_input_validation_);
    input_validation_.writeBinary(out);
    lite_proto_detail::writeBool(out, has_scene_);
    scene_.writeBinary(out);
    lite_proto_detail::writeBool(out, has_recovery_);
    recovery_.writeBinary(out);
    lite_proto_detail::writeString(out, vehicle_profile_id_);
    lite_proto_detail::writePod(out, vehicle_motion_speed_);
    lite_proto_detail::writeBool(out, planning_only_);
    lite_proto_detail::writePod(out, road_gravity_x_);
    lite_proto_detail::writePod(out, road_gravity_y_);
    lite_proto_detail::writePod(out, vehicle_steering_command_rad_);
    return out;
  }

  bool ParseFromString(const std::string& in) {
    static constexpr char kMagic[8] = {'A', 'P', 'A', 'L', 'I', 'T', 'E', '1'};
    if (in.size() < sizeof(kMagic) || std::memcmp(in.data(), kMagic, sizeof(kMagic)) != 0) {
      return false;
    }
    Clear();
    size_t pos = sizeof(kMagic);
    const bool ok =
        lite_proto_detail::readPod(in, pos, frame_id_) &&
        lite_proto_detail::readPod(in, pos, vehicle_x_) &&
        lite_proto_detail::readPod(in, pos, vehicle_y_) &&
        lite_proto_detail::readPod(in, pos, vehicle_yaw_) &&
        lite_proto_detail::readPod(in, pos, vehicle_speed_) &&
        lite_proto_detail::readPod(in, pos, vehicle_acceleration_) &&
        lite_proto_detail::readPod(in, pos, gear_pos_) &&
        lite_proto_detail::readPod(in, pos, cycle_time_) &&
        lite_proto_detail::readPod(in, pos, parking_action_) &&
        lite_proto_detail::readPod(in, pos, target_slot_kind_) &&
        lite_proto_detail::readPod(in, pos, target_x_) &&
        lite_proto_detail::readPod(in, pos, target_y_) &&
        lite_proto_detail::readPod(in, pos, target_theta_) &&
        lite_proto_detail::readPod(in, pos, r_min_) &&
        lite_proto_detail::readPod(in, pos, entry_point_x_) &&
        lite_proto_detail::readPod(in, pos, entry_point_y_) &&
        lite_proto_detail::readPod(in, pos, slot_point1_x_) &&
        lite_proto_detail::readPod(in, pos, slot_point1_y_) &&
        lite_proto_detail::readPod(in, pos, slot_point2_x_) &&
        lite_proto_detail::readPod(in, pos, slot_point2_y_) &&
        lite_proto_detail::readPod(in, pos, slot_point3_x_) &&
        lite_proto_detail::readPod(in, pos, slot_point3_y_) &&
        lite_proto_detail::readPod(in, pos, slot_point4_x_) &&
        lite_proto_detail::readPod(in, pos, slot_point4_y_) &&
        lite_proto_detail::readPod(in, pos, slot_entry_) &&
        lite_proto_detail::readPod(in, pos, parking_type_) &&
        lite_proto_detail::readPod(in, pos, surrounding_type_) &&
        lite_proto_detail::readPod(in, pos, angle_offset_) &&
        lite_proto_detail::readPod(in, pos, boundary_line_num_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_line_x1_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_line_y1_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_line_x2_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_line_y2_) &&
        lite_proto_detail::readPod(in, pos, virtual_boundary_line_num_) &&
        lite_proto_detail::readDoubleVec(in, pos, virtual_boundary_p1_x_) &&
        lite_proto_detail::readDoubleVec(in, pos, virtual_boundary_p1_y_) &&
        lite_proto_detail::readDoubleVec(in, pos, virtual_boundary_p2_x_) &&
        lite_proto_detail::readDoubleVec(in, pos, virtual_boundary_p2_y_) &&
        lite_proto_detail::readPod(in, pos, slot_track_stopper_num_) &&
        lite_proto_detail::readDoubleVec(in, pos, slot_track_stopper_x1_) &&
        lite_proto_detail::readDoubleVec(in, pos, slot_track_stopper_y1_) &&
        lite_proto_detail::readDoubleVec(in, pos, slot_track_stopper_x2_) &&
        lite_proto_detail::readDoubleVec(in, pos, slot_track_stopper_y2_) &&
        lite_proto_detail::readPod(in, pos, boundary_sep_point_num_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_sep_point_x_) &&
        lite_proto_detail::readDoubleVec(in, pos, boundary_sep_point_y_) &&
        lite_proto_detail::readPod(in, pos, stopper_point_num_) &&
        lite_proto_detail::readDoubleVec(in, pos, stopper_point_x_) &&
        lite_proto_detail::readDoubleVec(in, pos, stopper_point_y_) &&
        lite_proto_detail::readBool(in, pos, shortcut_switch_) &&
        lite_proto_detail::readPod(in, pos, shortcut_threshold_) &&
        lite_proto_detail::readBool(in, pos, need_hybrid_algorithm_fusion_) &&
        lite_proto_detail::readPod(in, pos, sim_time_sec_) &&
        lite_proto_detail::readPod(in, pos, carla_frame_id_) &&
        lite_proto_detail::readString(in, pos, session_id_) &&
        lite_proto_detail::readPod(in, pos, task_id_) &&
        lite_proto_detail::readBool(in, pos, parking_enabled_) &&
        lite_proto_detail::readBool(in, pos, has_goal_tolerance_) &&
        goal_tolerance_.readBinary(in, pos) &&
        lite_proto_detail::readBool(in, pos, has_safety_state_) &&
        safety_state_.readBinary(in, pos) &&
        lite_proto_detail::readBool(in, pos, has_input_validation_) &&
        input_validation_.readBinary(in, pos) &&
        lite_proto_detail::readBool(in, pos, has_scene_) &&
        scene_.readBinary(in, pos) &&
        lite_proto_detail::readBool(in, pos, has_recovery_) &&
        recovery_.readBinary(in, pos) &&
        lite_proto_detail::readString(in, pos, vehicle_profile_id_) &&
        lite_proto_detail::readPod(in, pos, vehicle_motion_speed_) &&
        lite_proto_detail::readBool(in, pos, planning_only_) &&
        lite_proto_detail::readPod(in, pos, road_gravity_x_) &&
        lite_proto_detail::readPod(in, pos, road_gravity_y_) &&
        lite_proto_detail::readPod(in, pos, vehicle_steering_command_rad_);
    return ok && pos == in.size();
  }

  APA_LITE_SCALAR_FIELD(uint32_t, frame_id, 0)
  APA_LITE_SCALAR_FIELD(double, vehicle_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_yaw, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_speed, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_acceleration, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, gear_pos, 0)
  APA_LITE_SCALAR_FIELD(double, cycle_time, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, parking_action, 0)
  APA_LITE_SCALAR_FIELD(int32_t, target_slot_kind, 0)
  APA_LITE_SCALAR_FIELD(double, target_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, target_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, target_theta, 0.0)
  APA_LITE_SCALAR_FIELD(double, r_min, 0.0)
  APA_LITE_SCALAR_FIELD(double, entry_point_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, entry_point_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point1_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point1_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point2_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point2_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point3_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point3_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point4_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, slot_point4_y, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, slot_entry, 0)
  APA_LITE_SCALAR_FIELD(int32_t, parking_type, 0)
  APA_LITE_SCALAR_FIELD(int32_t, surrounding_type, 0)
  APA_LITE_SCALAR_FIELD(double, angle_offset, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, boundary_line_num, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_line_x1)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_line_y1)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_line_x2)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_line_y2)
  APA_LITE_SCALAR_FIELD(int32_t, virtual_boundary_line_num, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(virtual_boundary_p1_x)
  APA_LITE_REPEATED_DOUBLE_FIELD(virtual_boundary_p1_y)
  APA_LITE_REPEATED_DOUBLE_FIELD(virtual_boundary_p2_x)
  APA_LITE_REPEATED_DOUBLE_FIELD(virtual_boundary_p2_y)
  APA_LITE_SCALAR_FIELD(int32_t, slot_track_stopper_num, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(slot_track_stopper_x1)
  APA_LITE_REPEATED_DOUBLE_FIELD(slot_track_stopper_y1)
  APA_LITE_REPEATED_DOUBLE_FIELD(slot_track_stopper_x2)
  APA_LITE_REPEATED_DOUBLE_FIELD(slot_track_stopper_y2)
  APA_LITE_SCALAR_FIELD(int32_t, boundary_sep_point_num, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_sep_point_x)
  APA_LITE_REPEATED_DOUBLE_FIELD(boundary_sep_point_y)
  APA_LITE_SCALAR_FIELD(int32_t, stopper_point_num, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(stopper_point_x)
  APA_LITE_REPEATED_DOUBLE_FIELD(stopper_point_y)
  APA_LITE_SCALAR_FIELD(bool, shortcut_switch, false)
  APA_LITE_SCALAR_FIELD(double, shortcut_threshold, 0.0)
  APA_LITE_SCALAR_FIELD(bool, need_hybrid_algorithm_fusion, false)
  APA_LITE_SCALAR_FIELD(double, sim_time_sec, 0.0)
  APA_LITE_SCALAR_FIELD(uint64_t, carla_frame_id, 0)
  APA_LITE_STRING_FIELD(session_id)
  APA_LITE_SCALAR_FIELD(uint64_t, task_id, 0)
  APA_LITE_SCALAR_FIELD(bool, parking_enabled, false)
  APA_LITE_SUBMSG_FIELD(ApaGoalTolerance, goal_tolerance)
  APA_LITE_SUBMSG_FIELD(ApaSafetyState, safety_state)
  APA_LITE_SUBMSG_FIELD(ApaInputValidation, input_validation)
  APA_LITE_SUBMSG_FIELD(ApaScene, scene)
  APA_LITE_SUBMSG_FIELD(ApaRecoveryFeedback, recovery)
  APA_LITE_STRING_FIELD(vehicle_profile_id)
  APA_LITE_SCALAR_FIELD(double, vehicle_motion_speed, 0.0)
  APA_LITE_SCALAR_FIELD(bool, planning_only, false)
  APA_LITE_SCALAR_FIELD(double, road_gravity_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, road_gravity_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_steering_command_rad, 0.0)
};

class ApaPedalCommand {
 public:
  void Clear() { *this = ApaPedalCommand{}; }

  APA_LITE_SCALAR_FIELD(double, throttle, 0.0)
  APA_LITE_SCALAR_FIELD(double, brake, 0.0)
  APA_LITE_SCALAR_FIELD(bool, hand_brake, false)
  APA_LITE_SCALAR_FIELD(int32_t, gear_pos, 0)
  APA_LITE_STRING_FIELD(owner)
  APA_LITE_SCALAR_FIELD(bool, launch_hold, false)
};

class ApaControlDiagnostic {
 public:
  void Clear() { *this = ApaControlDiagnostic{}; }

  APA_LITE_SCALAR_FIELD(int32_t, segment, 0)
  APA_LITE_SCALAR_FIELD(int32_t, segment_count, 0)
  APA_LITE_SCALAR_FIELD(int32_t, reference_index, 0)
  APA_LITE_SCALAR_FIELD(double, remaining_distance_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, stop_distance_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, cross_track_error_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, heading_error_rad, 0.0)
  APA_LITE_SCALAR_FIELD(double, endpoint_distance_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, endpoint_yaw_error_rad, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, vehicle_acceleration_mps2, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, feedback_gear, 0)
  APA_LITE_SCALAR_FIELD(int32_t, stop_reason, 0)
  APA_LITE_SCALAR_FIELD(bool, reference_valid, false)
  APA_LITE_SCALAR_FIELD(double, steer_pursuit_rad, 0.0)
  APA_LITE_SCALAR_FIELD(double, steer_heading_rad, 0.0)
  APA_LITE_SCALAR_FIELD(bool, steer_saturated, false)
  APA_LITE_SCALAR_FIELD(double, progress_m, 0.0)
  APA_LITE_SCALAR_FIELD(double, reference_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, reference_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_x, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_y, 0.0)
  APA_LITE_SCALAR_FIELD(double, goal_yaw_rad, 0.0)
};

class ApaReplanDiagnostic {
 public:
  void Clear() { *this = ApaReplanDiagnostic{}; }

  APA_LITE_SCALAR_FIELD(uint64_t, recovery_id, 0)
  APA_LITE_SCALAR_FIELD(uint64_t, path_version, 0)
  APA_LITE_STRING_FIELD(state)
  APA_LITE_SCALAR_FIELD(uint32_t, attempt, 0)
  APA_LITE_STRING_FIELD(reason)
  APA_LITE_SCALAR_FIELD(double, elapsed_sec, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, planner_error_type, 0)
};

class ApaOutput {
 public:
  void Clear() { *this = ApaOutput{}; }

  APA_LITE_SCALAR_FIELD(uint32_t, frame_id, 0)
  APA_LITE_SCALAR_FIELD(bool, enable, false)
  APA_LITE_SCALAR_FIELD(bool, stop_req, false)
  APA_LITE_SCALAR_FIELD(double, target_speed_mps, 0.0)
  APA_LITE_SCALAR_FIELD(double, target_accel_mps2, 0.0)
  APA_LITE_SCALAR_FIELD(double, steer_rad, 0.0)
  APA_LITE_SCALAR_FIELD(int32_t, target_gear_req, 0)
  APA_LITE_SCALAR_FIELD(int32_t, direction_sign, 0)
  APA_LITE_REPEATED_DOUBLE_FIELD(path_point_x)
  APA_LITE_REPEATED_DOUBLE_FIELD(path_point_y)
  APA_LITE_REPEATED_DOUBLE_FIELD(path_point_yaw)
  APA_LITE_SCALAR_FIELD(bool, gear_change_allowed, false)
  APA_LITE_SCALAR_FIELD(int32_t, ctrl_phase, 0)
  APA_LITE_SCALAR_FIELD(uint64_t, carla_frame_id, 0)
  APA_LITE_SCALAR_FIELD(double, sim_time_sec, 0.0)
  APA_LITE_STRING_FIELD(session_id)
  APA_LITE_SCALAR_FIELD(uint64_t, task_id, 0)
  APA_LITE_SCALAR_FIELD(double, control_dt_sec, 0.0)
  APA_LITE_STRING_FIELD(control_status)
  APA_LITE_SCALAR_FIELD(uint64_t, control_step_count, 0)
  APA_LITE_SUBMSG_FIELD(ApaControlDiagnostic, control_diagnostic)
  APA_LITE_REPEATED_DOUBLE_FIELD(path_point_odo)
  APA_LITE_SUBMSG_FIELD(ApaSafetyState, safety_state)
  APA_LITE_SUBMSG_FIELD(ApaInputValidation, input_validation)
  APA_LITE_SUBMSG_FIELD(ApaOnlineSafety, online_safety)
  APA_LITE_SUBMSG_FIELD(ApaReplanDiagnostic, replan)
  APA_LITE_SUBMSG_FIELD(ApaActuationLimits, actuation_limits)
  APA_LITE_STRING_FIELD(vehicle_profile_id)
  APA_LITE_SUBMSG_FIELD(ApaPedalCommand, actuator)
  APA_LITE_SCALAR_FIELD(bool, planning_only, false)
};

#undef APA_LITE_SCALAR_FIELD
#undef APA_LITE_STRING_FIELD
#undef APA_LITE_REPEATED_DOUBLE_FIELD
#undef APA_LITE_SUBMSG_FIELD

} // namespace pangu::modules
