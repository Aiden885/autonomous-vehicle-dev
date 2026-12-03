#include "nativePlanning.h"

#include "apaParkingSearchFallback.h"
#include "apaParkingSlotPathPlanning.h"
#include <math.h>
#include <string.h>

_Static_assert(Apa1112MaxLines == APA_SCENARIO_BOUNDARY_LINE_MAX, "line capacity");
_Static_assert(Apa1112MaxPoints == APA_SCENARIO_BOUNDARY_POINT_MAX, "point capacity");
_Static_assert(Apa1112MaxPath == APA_PARKING_PATH_PT_MAX, "path capacity");

typedef struct {
  Apa1112CandidateCheck Check;
  void *Context;
} CandidateGate;

/** @brief Fill the native request from the isolated MBD DTO. */
static void fillRequest(const Apa1112PlanningRequest *request,
                        ApaParkingPathPlanningInput_t *native) {
  native->ParkingAction = request->ParkingAction;
  native->TargetSlotKind = request->SlotKind;
  native->SltEntr = request->EntranceEdge;
  native->VehicleX = (Real)request->Start.X;
  native->VehicleY = (Real)request->Start.Y;
  native->VehicleYaw = (Real)request->StartYaw;
  native->Rmin = (Real)request->MinRadius;
  native->SltPt1X = (Real)request->Corners[0].X;
  native->SltPt1Y = (Real)request->Corners[0].Y;
  native->SltPt2X = (Real)request->Corners[1].X;
  native->SltPt2Y = (Real)request->Corners[1].Y;
  native->SltPt3X = (Real)request->Corners[2].X;
  native->SltPt3Y = (Real)request->Corners[2].Y;
  native->SltPt4X = (Real)request->Corners[3].X;
  native->SltPt4Y = (Real)request->Corners[3].Y;
  native->BoundaryLineNum = request->LineCount;
  native->BoundarySepPtNum = request->PointCount;
  for (Integer i = 0; i < native->BoundaryLineNum; ++i) {
    native->BoundaryLineX1[i] = (Real)request->Lines[i].A.X;
    native->BoundaryLineY1[i] = (Real)request->Lines[i].A.Y;
    native->BoundaryLineX2[i] = (Real)request->Lines[i].B.X;
    native->BoundaryLineY2[i] = (Real)request->Lines[i].B.Y;
  }
  for (Integer i = 0; i < native->BoundarySepPtNum; ++i) {
    native->BoundarySepPtX[i] = (Real)request->Points[i].X;
    native->BoundarySepPtY[i] = (Real)request->Points[i].Y;
  }
}

/** @brief Copy all path samples or reject an invalid count; never clip a maneuver. */
static void copyCandidate(Integer count, const Real *x, const Real *y, const Real *yaw,
                          const Real *odo, Apa1112Candidate *candidate) {
  if (count >= 2 && count <= Apa1112MaxPath) {
    const size_t bytes = (size_t)count * sizeof(Real);
    candidate->Count = count;
    memcpy(candidate->X, x, bytes);
    memcpy(candidate->Y, y, bytes);
    memcpy(candidate->Yaw, yaw, bytes);
    memcpy(candidate->Odo, odo, bytes);
  }
}

/** @brief Seed a verified MBD geometry path into 1112 candidate-pool competition. */
static void seedIncumbentPath(const Apa1112Candidate *incumbent, int32_t incumbentCase,
                              Integer slotKind, ApaParkingPathPlanningOutput_t *path) {
  const size_t bytes = (size_t)incumbent->Count * sizeof(Real);
  *path = (ApaParkingPathPlanningOutput_t){0};
  path->PlanFlg = 1;
  path->ErrorType = 0;
  path->SelectedSlotKind = slotKind;
  path->PlannerCase = incumbentCase;
  path->PtCount = incumbent->Count;
  memcpy(path->PthPtX, incumbent->X, bytes);
  memcpy(path->PthPtY, incumbent->Y, bytes);
  memcpy(path->PthPtTht, incumbent->Yaw, bytes);
  memcpy(path->PthPtOdo, incumbent->Odo, bytes);
  Real totalLength = 0.0f;
  Integer segments = 1;
  Integer lastSign = 0;
  for (Integer i = 0; i + 1 < path->PtCount; ++i) {
    const Real odo = path->PthPtOdo[i];
    totalLength += fabsf(odo);
    if (fabsf(odo) > 1.0e-6f) {
      const Integer sign = odo > 0.0f ? 1 : -1;
      if (lastSign != 0 && sign != lastSign) {
        ++segments;
      }
      lastSign = sign;
    }
  }
  path->PathLen = totalLength;
  path->SegNum = segments;
  path->StpN = segments;
  path->StepCount = segments;
}

static Boolean sameCandidatePath(const Apa1112Candidate *a, const Apa1112Candidate *b) {
  const size_t bytes = (size_t)a->Count * sizeof(Real);
  return a->Count == b->Count && memcmp(a->X, b->X, bytes) == 0 &&
         memcmp(a->Y, b->Y, bytes) == 0 && memcmp(a->Yaw, b->Yaw, bytes) == 0 &&
         memcmp(a->Odo, b->Odo, bytes) == 0;
}

/** @brief Feed native search candidates to the MBD admission gate. */
static Boolean checkExecution(Integer count, const Real *x, const Real *y, const Real *yaw,
                              const Real *odo, void *context) {
  const CandidateGate *gate = context;
  Apa1112Candidate candidate = {0};
  copyCandidate(count, x, y, yaw, odo, &candidate);
  return candidate.Count != 0 && gate->Check(&candidate, gate->Context);
}

/** @brief Recognize native collision diagnoses without conflating the error namespaces. */
static bool isCollisionFault(Integer fault) {
  return fault == APA_FAULT_COLLISION_AT_START || fault == APA_FAULT_COLLISION_AT_TARGET_SLOT ||
         fault == APA_FAULT_COLLISION_AT_START_2ND_BOUND ||
         fault == APA_FAULT_COLLISION_AT_START_3RD_BOUND ||
         fault == APA_FAULT_COLLISION_AT_TARGET_SLOT_2ND_BOUND ||
         fault == APA_FAULT_COLLISION_AT_TARGET_SLOT_3RD_BOUND ||
         fault == APA_FAULT_COLLISION_RISK_AT_NEW_OBS;
}

/** @brief Keep exactly the fields modified by the original slot resolver. */
static Apa1112PlanningPrelude readPrelude(const ApaParkingPathPlanningInput_t *input) {
  const Apa1112PlanningPrelude prelude = {
    .Valid = true, .SlotKind = input->TargetSlotKind, .EntranceEdge = input->SltEntr,
    .ParkingSide = input->PrkType, .StartX = input->VehicleX, .StartY = input->VehicleY,
    .StartYaw = input->VehicleYaw, .TargetYaw = input->TarTheta, .EntranceX = input->EntrPtX,
    .EntranceY = input->EntrPtY, .MinRadius = input->Rmin
  };
  return prelude;
}

static Boolean resolvedForRequest(const Apa1112PlanningRequest *request,
    const Apa1112PlanningPrelude *resolved) {
  const Boolean valid = resolved && resolved->Valid && resolved->SlotKind == request->SlotKind &&
      resolved->EntranceEdge == request->EntranceEdge &&
      resolved->StartX == (Real)request->Start.X && resolved->StartY == (Real)request->Start.Y &&
      fabsf(atan2f(sinf(resolved->StartYaw - (Real)request->StartYaw),
                  cosf(resolved->StartYaw - (Real)request->StartYaw))) <= 1.0e-5f &&
      isfinite(resolved->TargetYaw) && fabsf(resolved->TargetYaw) <= 1.0e-5f &&
      isfinite(resolved->EntranceX) && isfinite(resolved->EntranceY) &&
      isfinite(resolved->MinRadius) && resolved->MinRadius >= (Real)request->MinRadius &&
      resolved->ParkingSide >= 0 && resolved->ParkingSide <= 3;
  return valid;
}

static void applyPrelude(const Apa1112PlanningPrelude *resolved, ApaParkingPathPlanningInput_t *input) {
  input->PrkType = resolved->ParkingSide;
  input->VehicleX = resolved->StartX;
  input->VehicleY = resolved->StartY;
  input->VehicleYaw = resolved->StartYaw;
  input->TarTheta = resolved->TargetYaw;
  input->EntrPtX = resolved->EntranceX;
  input->EntrPtY = resolved->EntranceY;
  input->Rmin = resolved->MinRadius;
}

void apaMbd1112PlanStage(const Apa1112PlanningRequest *request,
                    Apa1112PlanningStage stage,
                    const Apa1112PlanningPrelude *resolved,
                    const Apa1112Candidate *incumbent,
                    int32_t incumbentCase,
                    Apa1112CandidateCheck check,
                    void *context,
                    Apa1112PlanningResult *result) {
  ApaParkingPathPlanningFromSlotInput_t input = {0};
  ApaParkingPathPlanningFromSlotParam_t param;
  ApaParkingPathPlanningFromSlotOutput_t native = {0};
  CandidateGate gate = {check, context};
  ApaPlanningDiagnostics_t search = {0};
  *result = (Apa1112PlanningResult){0};

  const Boolean valid = request->LineCount >= 0 && request->LineCount <= Apa1112MaxLines &&
      request->PointCount >= 0 && request->PointCount <= Apa1112MaxPoints &&
      isfinite(request->MinRadius) && request->MinRadius > 0.0 && request->MinRadius <= 1000.0 &&
      check != NULL && (stage != Apa1112StageSearch || resolvedForRequest(request, resolved)) &&
      ((stage == Apa1112StageParkOut && request->ParkingAction == APA_SCENARIO_PARKING_ACTION_PARKOUT) ||
       ((stage == Apa1112StageGeometry || stage == Apa1112StageSearch) &&
        request->ParkingAction == APA_SCENARIO_PARKING_ACTION_PARKIN));
  if (valid) {
    fillRequest(request, &input.PlannerInput);
    input.AngleUnit = APA_SLOT_REQUEST_ANGLE_RAD;
    apaParkingPathPlanningFromSlotDefaultParam(&param);
    param.PlannerParam.NeedHybridAlgFusion = 0;
    param.PlannerParam.SceneQuery.CheckExecution = checkExecution;
    param.PlannerParam.SceneQuery.ExecutionData = &gate;
    const Boolean parkOut = stage == Apa1112StageParkOut;
    // The native park-out branch invokes search directly; park-in tries geometry first.
    result->SearchAttempted = parkOut;
    const Boolean hasIncumbent = stage == Apa1112StageSearch && incumbent != NULL &&
        incumbent->Count >= 2 && incumbent->Count <= Apa1112MaxPath;
    if (stage == Apa1112StageSearch) {
      result->SearchAttempted = true;
      applyPrelude(resolved, &input.PlannerInput);
      param.PlannerParam.NeedHybridAlgFusion = 1;
      param.PlannerParam.Diagnostics = &search;
      if (hasIncumbent) {
        seedIncumbentPath(incumbent, incumbentCase, input.PlannerInput.TargetSlotKind, &native.Path);
      }
      (void)apaParkingSelectCandidate(&input.PlannerInput, &param.PlannerParam, &native.Path);
      result->Resolved = *resolved;
    } else {
      apaParkingPathPlanningFromSlot(&input, &param, &native);
      result->InvalidSlot = !native.Target.Valid;
      if (native.Target.Valid) {
        result->Resolved = readPrelude(&native.ResolvedInput);
      }
    }
    if (stage == Apa1112StageGeometry) {
      result->GeometryFault = native.Path.ErrorType;
      const Boolean geometryAccepted = native.Path.PlanFlg &&
          checkExecution(native.Path.PtCount, native.Path.PthPtX, native.Path.PthPtY,
                         native.Path.PthPtTht, native.Path.PthPtOdo, &gate);
      if (!geometryAccepted) {
        native.Path.PlanFlg = 0;
      }
    }
    result->SearchAttempted = result->SearchAttempted && !result->InvalidSlot;
    result->NativeFault = native.Path.ErrorType;
    result->SearchFault = search.SearchFault;
    result->PlannerCase = native.Path.PlannerCase;
    result->Collision = isCollisionFault(native.Path.ErrorType) ||
                        isCollisionFault(result->GeometryFault);
    if (native.Path.PlanFlg) {
      copyCandidate(native.Path.PtCount, native.Path.PthPtX, native.Path.PthPtY,
                    native.Path.PthPtTht, native.Path.PthPtOdo, &result->Path);
      if (result->Path.Count != 0) {
        if (hasIncumbent && sameCandidatePath(&result->Path, incumbent)) {
          result->Source = Apa1112SourceGeometry;
        } else {
          result->Source = result->SearchAttempted ? Apa1112SourceSearch : Apa1112SourceGeometry;
        }
      }
    }
  } else {
    result->InvalidSlot = true;
    result->NativeFault = APA_FAULT_INVALID_APA_STATE;
  }
}
