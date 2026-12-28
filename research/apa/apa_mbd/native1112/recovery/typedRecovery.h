#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  Apa1112RecoveryRejected = 65,
  Apa1112RecoveryWorkerFailed = 66,
  Apa1112RecoveryTimeout = 67,
  Apa1112RecoveryMaxSamples = 100,
  Apa1112RecoveryMaxObstacles = 512
};

typedef struct {
  double X, Y, Yaw;
} Apa1112RecoveryPose;

typedef struct {
  int32_t Count;
  const double *X1, *Y1, *X2, *Y2;
} Apa1112RecoveryLines;

typedef struct {
  int32_t Count;
  const double *X, *Y;
} Apa1112RecoveryPoints;

typedef struct {
  const char* Id;
  Apa1112RecoveryPoints Footprint;
  double VelocityX, VelocityY;
} Apa1112RecoveryObstacle;

typedef struct {
  Apa1112RecoveryPose Start, Goal;
  double CornerX[4], CornerY[4];
  int32_t Gear, ParkingAction, SlotKind, EntranceEdge;
  uint64_t TaskId, FrameId, SceneVersion, RecoveryId, ExpectedRecoveryId, StopEventId;
  const char* ProfileId;
  double Time, StopDwell, CycleTime, Speed, MotionSpeed, Acceleration;
  double GravityX, GravityY, SteeringCommand, MaxAbsAcceleration;
  Apa1112RecoveryLines HardLines, VirtualLines;
  Apa1112RecoveryPoints StaticPoints;
  int32_t ObstacleCount;
  const Apa1112RecoveryObstacle* Obstacles;
  double MaxPrefix, Timeout;
} Apa1112RecoveryRequest;

typedef struct {
  int32_t Count;
  double PrefixLength;
  double X[Apa1112RecoveryMaxSamples], Y[Apa1112RecoveryMaxSamples];
  double Yaw[Apa1112RecoveryMaxSamples], SignedOdo[Apa1112RecoveryMaxSamples];
} Apa1112RecoveryResult;

/** @brief Solves and rechecks a frozen recovery request; returns 0 or an error above. */
int32_t apa1112_plan_typed_recovery(const Apa1112RecoveryRequest* request,
                                   Apa1112RecoveryResult* result);

/** @brief Recheck the result against latest geometry with allowances from origin only. */
int32_t apa1112_revalidate_typed_recovery(const Apa1112RecoveryRequest* origin,
    const Apa1112RecoveryRequest* latest, const Apa1112RecoveryResult* path);

#ifdef __cplusplus
}
#endif
