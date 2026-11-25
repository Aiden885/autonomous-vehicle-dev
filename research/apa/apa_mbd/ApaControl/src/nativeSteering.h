#ifndef APA_MBD_NATIVE_STEERING_H
#define APA_MBD_NATIVE_STEERING_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief A single steering proposal; lateral error is positive along vehicle-local Y. */
typedef struct {
  double ReferenceCurvature;
  double LongitudinalError;
  double LateralError;
  double HeadingError;
  double ReferenceSpeedMagnitude;
  double LateralGain;
  double HeadingGain;
  double SteeringLimit;
  double PreviousSteer;
  bool Reverse;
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
