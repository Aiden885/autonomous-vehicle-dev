#ifndef APA_MBD_NATIVE1112_PLANNING_H
#define APA_MBD_NATIVE1112_PLANNING_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  Apa1112MaxLines = 64,
  Apa1112MaxPoints = 128,
  Apa1112MaxPath = 100,
  Apa1112SourceNone = 0,
  Apa1112SourceGeometry = 1,
  Apa1112SourceSearch = 2
};

typedef struct {
  double X;
  double Y;
} Apa1112Point;

typedef struct {
  Apa1112Point A;
  Apa1112Point B;
} Apa1112Line;

/** @brief Planning data in the target frame, with the goal at (0, 0, 0). */
typedef struct {
  Apa1112Point Start;
  double StartYaw;
  double MinRadius;
  int32_t ParkingAction;
  int32_t SlotKind;
  int32_t EntranceEdge;
  Apa1112Point Corners[4];
  int32_t LineCount;
  int32_t PointCount;
  Apa1112Line Lines[Apa1112MaxLines];
  Apa1112Point Points[Apa1112MaxPoints];
} Apa1112PlanningRequest;

/** @brief Native point sequence. Odo is the signed distance of the outgoing interval. */
typedef struct {
  int32_t Count;
  float X[Apa1112MaxPath];
  float Y[Apa1112MaxPath];
  float Yaw[Apa1112MaxPath];
  float Odo[Apa1112MaxPath];
} Apa1112Candidate;

typedef bool (*Apa1112CandidateCheck)(const Apa1112Candidate *candidate, void *context);

/** @brief Resolved slot data owned by the geometry stage of the current request. */
typedef struct {
  bool Valid;
  int32_t SlotKind;
  int32_t EntranceEdge;
  int32_t ParkingSide;
  float StartX, StartY, StartYaw;
  float TargetYaw;
  float EntranceX, EntranceY;
  float MinRadius;
} Apa1112PlanningPrelude;

typedef struct {
  Apa1112Candidate Path;
  Apa1112PlanningPrelude Resolved;
  int32_t Source;
  int32_t PlannerCase;
  int32_t GeometryFault;
  int32_t NativeFault;
  int32_t SearchFault;
  bool SearchAttempted;
  bool InvalidSlot;
  bool Collision;
} Apa1112PlanningResult;

typedef enum {
  Apa1112StageGeometry,
  Apa1112StageSearch,
  Apa1112StageParkOut
} Apa1112PlanningStage;

/**
 * @brief Run one native geometry, search, or park-out stage.
 * @param request Validated, target-frame snapshot; all pointers are call-local.
 * @param check Additional MBD admission gate, including world-frame safety checks.
 * @param context Opaque caller-owned gate state.
 * @param result Zero-path failure or the untruncated native candidate and diagnostics.
 * @note Calls must be serialized because native trace state is process-local.
 */
void apaMbd1112PlanStage(const Apa1112PlanningRequest *request,
                    Apa1112PlanningStage stage,
                    const Apa1112PlanningPrelude *resolved,
                    const Apa1112Candidate *incumbent,
                    int32_t incumbentCase,
                    Apa1112CandidateCheck check,
                    void *context,
                    Apa1112PlanningResult *result);

#ifdef __cplusplus
}
#endif
#endif
