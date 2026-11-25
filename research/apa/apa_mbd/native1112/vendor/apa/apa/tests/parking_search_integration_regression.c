#include "apaParkingSearchFallback.h"
#include "geoPthDiscretVtTypes.h"
#include "apaPathInterval.h"
#include <assert.h>

static void checkSearchParkout(void) {
  ApaParkingPathPlanningInput_t input = {0};
  input.ParkingAction = APA_SCENARIO_PARKING_ACTION_PARKOUT;
  input.TargetSlotKind = APA_SCENARIO_SLOT_KIND_VT;
  input.Rmin = 3.0f;
  input.SltEntr = 1;
  input.SltPt1X = input.SltPt2X = 1.0f;
  input.SltPt3X = input.SltPt4X = -7.0f;
  input.SltPt1Y = input.SltPt4Y = -2.0f;
  input.SltPt2Y = input.SltPt3Y = 2.0f;
  input.TarX = 2.0f;
  input.GoalPositionTolerance = 0.2f;
  input.GoalYawTolerance = 0.03f;
  ApaParkingPathPlanningParam_t param = {0};
  param.VehLlF = 3.6f;
  param.VehLr = 0.8f;
  param.VehW = 1.8f;
  param.NeedHybridAlgFusion = 1;
  ApaParkingPathPlanningOutput_t output = {0};

  /* No template or search substitute: structured search, discretizer and gate. */
  assert(apaParkingSelectCandidate(&input, &param, &output));
  assert(output.PlanFlg && output.PtCount > 2);
  assert(output.SelectedSlotKind == APA_SCENARIO_SLOT_KIND_PARKOUT);
  assert(fabsf(output.PthPtX[0] - input.VehicleX) < 1.e-4f);
  assert(hypotf(output.PthPtX[output.PtCount - 1] - input.TarX,
                output.PthPtY[output.PtCount - 1]) < 1.e-4f);
  for (Integer i = 0; i + 1 < output.PtCount; ++i) {
    assert(fabsf(output.PthPtY[i]) < 1.e-4f);
    assert(fabsf(output.PthPtTht[i]) < 1.e-4f);
    assert(output.PthPtOdo[i] > 0.0f);
    assert(apaPathIntervalIsConsistent(
        output.PthPtX[i], output.PthPtY[i], output.PthPtTht[i], output.PthPtOdo[i],
        output.PthPtX[i + 1], output.PthPtY[i + 1], output.PthPtTht[i + 1]));
  }

  /* The goal body hits this boundary point, but the start body does not. */
  input.BoundarySepPtNum = 1;
  input.BoundarySepPtX[0] = 5.0f;
  output = (ApaParkingPathPlanningOutput_t){0};
  assert(!apaParkingSelectCandidate(&input, &param, &output));
  assert(!output.PlanFlg);
}

static void checkVtArcStart(void) {
  GeoPthDiscretVtInput_t input = {0};
  input.SegNum = 1;
  input.SegGoDir[0] = -1;
  input.SegTrnDir[0] = 1;
  input.SegCrv[0] = 0.2f;
  input.SegCcY[0] = 5.0f;
  input.PathLen = input.SegLen[0] = 2.0f;
  input.SegTht[0] = 0.4f;
  input.TarPtTheta = -0.4f;
  input.TarPtX = 5.0f * sinf(input.TarPtTheta);
  input.TarPtY = 5.0f * (1.0f - cosf(input.TarPtTheta));
  GeoPthDiscretVtOutput_t output = {0};
  geoPthDiscretVt(&input, &output);
  assert(output.PtCount > 2);
  assert(output.PthPtX[0] == 0.0f && output.PthPtY[0] == 0.0f && output.PthPtTht[0] == 0.0f);
  assert(hypotf(output.PthPtX[output.PtCount - 1] - input.TarPtX,
                output.PthPtY[output.PtCount - 1] - input.TarPtY) < 1.e-4f);
  for (Integer i = 0; i + 1 < output.PtCount; ++i) {
    assert(output.PthPtOdo[i] < 0.0f);
    assert(apaPathIntervalIsConsistent(
        output.PthPtX[i], output.PthPtY[i], output.PthPtTht[i], output.PthPtOdo[i],
        output.PthPtX[i + 1], output.PthPtY[i + 1], output.PthPtTht[i + 1]));
  }
}

int main(void) {
  checkSearchParkout();
  checkVtArcStart();
  return 0;
}
