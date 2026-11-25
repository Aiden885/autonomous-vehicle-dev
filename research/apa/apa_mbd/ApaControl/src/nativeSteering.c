#include "nativeSteering.h"

#include "apaMocoSteerCtrlTypes.h"
#include "apaVehicleDefaults.h"
#include <float.h>
#include <math.h>

/** @brief Check that conversion to the vendor's Real type is defined. */
static bool fitsNativeReal(double value) {
  return isfinite(value) && fabs(value) <= FLT_MAX;
}

bool apaMbdProposeSteering(const ApaMbdSteeringInput *input, double *steer) {
  const double limit = fmin(input->SteeringLimit, APA_VEHICLE_MAX_STEER_RAD);
  bool valid = fitsNativeReal(input->ReferenceCurvature) &&
      fitsNativeReal(input->LongitudinalError) && fitsNativeReal(input->LateralError) &&
      fitsNativeReal(input->HeadingError) && fitsNativeReal(input->ReferenceSpeedMagnitude) &&
      input->ReferenceSpeedMagnitude >= 0.0 && fitsNativeReal(input->LateralGain) &&
      fitsNativeReal(input->HeadingGain) && isfinite(input->SteeringLimit) && limit >= 0.0 &&
      isfinite(input->PreviousSteer) && fabs(input->PreviousSteer) <= limit;
  if (valid) {
    const Real speed = (Real)input->ReferenceSpeedMagnitude;
    const ApaMocoSteerCtrlInput_t nativeInput = {
        .RefX = (Real)input->LongitudinalError,
        .RefY = (Real)input->LateralError,
        // Keep reverse heading feedback even when the speed reference is zero.
        .RefSpeed = input->Reverse ? -fmaxf(speed, FLT_MIN) : speed,
        .RefCurvature = (Real)input->ReferenceCurvature,
        .LateralError = (Real)input->LateralError,
        .HeadingError = (Real)input->HeadingError};
    const ApaMocoSteerCtrlParam_t tuning = {
        .Wheelbase = APA_VEHICLE_WHEELBASE_M,
        .Klat = (Real)input->LateralGain,
        .Kheading = (Real)input->HeadingGain,
        .VMin = 0.3f,
        .SteerRateLimit = 0.05f,
        .SteerUpperLimit = (Real)limit,
        .SteerLowerLimit = (Real)-limit,
        .Kdist = 2.0f,
        .SpeedUpperLimit = speed,
        .SpeedLowerLimit = -speed};
    ApaMocoSteerCtrlState_t state = {.LastSteerAngle = (Real)input->PreviousSteer};
    ApaMocoSteerCtrlOutput_t output = {0};
    apaMocoSteerCtrl(&nativeInput, &tuning, &state, &output);
    valid = isfinite(state.LastSteerAngle);
    if (valid) {
      // The native speed output is not an actuation command in this steering-only slice.
      const double limitedRate = fmax(input->PreviousSteer - 0.05,
          fmin(input->PreviousSteer + 0.05, state.LastSteerAngle));
      *steer = fmax(-limit, fmin(limit, limitedRate));
    }
  }
  return valid;
}
