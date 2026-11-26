#ifndef APA_MBD_NATIVE_STEERING_H
#define APA_MBD_NATIVE_STEERING_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief A single steering proposal; lateral error is positive along vehicle-local Y. */
typedef struct {
  double ReferenceCurvature;  ///< 参考轨迹曲率 (1/m)
  double LongitudinalError;  ///< 车体系纵向误差 (m)
  double LateralError;  ///< 车体系横向误差 (m)
  double HeadingError;  ///< 参考航向偏差 (rad)
  double ReferenceSpeedMagnitude;  ///< 参考车速幅值 (m/s)
  double LateralGain;  ///< 横向偏差反馈增益
  double HeadingGain;  ///< 航向偏差反馈增益
  double SteeringLimit;  ///< 前轮转角幅值上限 (rad)
  double PreviousSteer;  ///< 上一周期前轮转角 (rad)
  bool Reverse;  ///< 是否倒车
} ApaMbdSteeringInput;

/**
 * @brief Adapt one frame to the original C steering controller.
 * @param input Local reference, existing MBD tuning and last admitted steering angle.
 * @param steer Proposed road-wheel angle in radians; written only on success.
 * @return True for a valid proposal; the caller controls admission and state commit.
 */
bool apaMbdProposeSteering(const ApaMbdSteeringInput *input, double *steer);

#ifdef __cplusplus
}
#endif
#endif
