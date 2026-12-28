#ifndef APA1112_TYPED_PREDICTION_H
#define APA1112_TYPED_PREDICTION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  Apa1112PredictionClear = 0,
  Apa1112PredictionBlocked = 301,
  Apa1112PredictionInvalid = 302,
  Apa1112PredictionMaxObstacles = 512,
  Apa1112PredictionMaxVertices = 8
};

typedef struct {
  int32_t VertexCount;
  const double *VertexX, *VertexY;
  double VelocityX, VelocityY;
} Apa1112PredictionObstacle;

typedef struct {
  uint64_t Version;
  int32_t ObstacleCount;
  const Apa1112PredictionObstacle* Obstacles;
  int32_t LineCount;
  const double *LineX1, *LineY1, *LineX2, *LineY2;
  int32_t PointCount;
  const double *PointX, *PointY;
} Apa1112PredictionScene;

typedef struct {
  int32_t Count, NearestIndex, Gear, PathType;
  const double *X, *Y, *Yaw;
  double TargetSpeed;
} Apa1112PredictionPath;

typedef struct {
  double X, Y, Yaw, Speed, Acceleration, YawRate, MeasuredSteer, CommandSteer;
  int32_t Gear;
} Apa1112PredictionMotion;

typedef struct {
  int32_t Count, PathType;
  const double *X, *Y, *Yaw;
  const int32_t *Gear;
  double GoalX, GoalY, GoalYaw;
  const double *SignedIntervalOdo; /**< Original signed intervals, including terminal zero. */
} Apa1112PredictionCandidate;

typedef struct {
  Apa1112PredictionScene Geometry;
  int32_t VirtualLineCount;
  const double *VirtualLineX1, *VirtualLineY1, *VirtualLineX2, *VirtualLineY2;
  const char* const* ObstacleSourceIds; /**< Each ID is a NUL-terminated native source ID. */
} Apa1112ExecutionScene;

typedef struct {
  const char* VehicleProfileId;
  uint32_t VehicleProfileIdCapacity;
  uint64_t FrameId;
  double X, Y, Yaw, Speed, MotionSpeed, Acceleration;
  double GravityX, GravityY, CycleTime, SteeringCommand, MaxAbsAcceleration;
  int32_t Gear, Standstill;
  uint64_t RecoveryId, StopEventId;
  int32_t StopConfirmed;
  double StopStandstillDuration;
} Apa1112ExecutionFeedback;

typedef struct {
  uint64_t TaskId;
  int32_t ParkingAction, SlotKind, SlotEntrance;
  double GoalX, GoalY, GoalYaw;
  double SlotX[4], SlotY[4];
} Apa1112ExecutionTask;

typedef struct Apa1112ExecutionPreview Apa1112ExecutionPreview;

/** @brief Owns a validated same-frame world snapshot and calibrated native scene.
 * @return A preview to destroy after use, or NULL for unavailable or contradictory inputs.
 */
Apa1112ExecutionPreview* apa1112_create_execution_preview(const Apa1112ExecutionScene* scene,
    const Apa1112ExecutionFeedback* feedback, const Apa1112ExecutionTask* task);

/** @brief Runs the native candidate safety check and tracking execution on original signed odometry. */
int32_t apa1112_check_execution_preview(const Apa1112ExecutionPreview* preview,
    const Apa1112PredictionCandidate* candidate);

/** @brief Releases the preview and its owned snapshot. */
void apa1112_destroy_execution_preview(Apa1112ExecutionPreview* preview);

/** @brief Applies the native whole-path candidate check to a live world snapshot. */
int32_t apa1112_check_typed_candidate(const Apa1112PredictionScene* scene,
    const Apa1112PredictionCandidate* candidate);

/** @brief Rechecks a regular world path in a fresh scene, including virtual boundaries.
 * No recovery allowances are applied. Missing obstacle IDs are accepted only for legacy fixtures.
 */
int32_t apa1112_check_typed_world_candidate(const Apa1112ExecutionScene* scene,
    const Apa1112PredictionCandidate* candidate, const Apa1112ExecutionTask* task);

/** @brief Checks same-frame occupancy using the original 1112 online predictor.
 * @param[in] scene Live world geometry. Array views are borrowed for this call.
 * @param[in] path Active segment with the shared cusp as its terminal point.
 * @param[in] motion Rear-axle pose, signed speed and steering in SI units.
 * @return Apa1112PredictionClear, Apa1112PredictionBlocked or Apa1112PredictionInvalid.
 */
int32_t apa1112_check_typed_online_safety(const Apa1112PredictionScene* scene,
    const Apa1112PredictionPath* path, const Apa1112PredictionMotion* motion);

#ifdef __cplusplus
}
#endif
#endif
