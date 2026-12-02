#pragma once

#include "ApaTypes.hpp"

namespace apa::runtime {

/**
 * @brief 宿主侧高频底盘、任务几何、时钟单调与跨帧一致性校验器（原 ValidateInput 外移实现）
 */
class InputValidator {
 public:
  struct Param {
    Real maxAllowedSpeed = 10.0;   ///< 最大允许车速 (m/s)
    Real maxAllowedYawRate = 1.5;  ///< 最大允许横摆角速度 (rad/s)
    Real minSlotLength = 3.5;      ///< 最小有效车位长度 (m)
    Real minSlotWidth = 1.8;       ///< 最小有效车位宽度 (m)
    Real maxClockJump = 0.5;       ///< 最大允许时钟跳跃 (s)
  };

  struct Output {
    Boolean valid = false;
    Integer errorCode = 0;
    VehicleFeedbackData validatedFeedback{};
    ParkingTaskData validatedTask{};
    EnvironmentObstacleData validatedEnvironment{};
    Boolean isRepeatedFrame = false;
    Boolean isNewTask = false;
    Integer latchedInputError = 0;
    Integer activeTaskId = 0;
    PublishReportData faultReport{};
    ActuatorCommand faultActuatorCmd{};
  };

  InputValidator() = default;
  explicit InputValidator(const Param& param) : param_(param) {}

  Output validate(const VehicleFeedbackData& feedback, const ParkingTaskData& task,
      const EnvironmentObstacleData& environment, Boolean enforceFrameConsistency = true);
  void reset() noexcept;

 private:
  Param param_{};
  Real lastTimestamp_ = 0.0;
  Integer errorLatchCount_ = 0;
  Boolean isInitialized_ = false;
  Boolean hasFrame_ = false;
  Real committedTimestamp_ = 0.0;
  Integer latchedInputError_ = 0;
  ParkingTaskData activeTask_{};
  VehicleFeedbackData lastFeedback_{};
  EnvironmentObstacleData lastScene_{};
};

} // namespace apa::runtime
