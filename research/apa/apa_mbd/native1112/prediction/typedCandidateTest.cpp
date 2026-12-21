#include "typedPrediction.h"

#include <cstdio>

int main() {
  const double x[]{0.0, 0.2};
  const double y[]{0.0, 0.0};
  const double yaw[]{0.0, 0.0};
  const double forward[]{0.2, 0.0};
  const double wrongSign[]{-0.2, 0.0};
  const double wrongTerminal[]{0.2, 0.1};
  const int32_t gear[]{1, 1};
  Apa1112PredictionScene scene{};
  scene.Version = 1;
  Apa1112PredictionCandidate candidate{2, 1, x, y, yaw, gear, 0.2, 0.0, 0.0, forward};
  if (apa1112_check_typed_candidate(&scene, &candidate) != Apa1112PredictionClear) {
    std::fprintf(stderr, "valid native intervals were rejected\n");
    return 1;
  }
  candidate.SignedIntervalOdo = wrongSign;
  if (apa1112_check_typed_candidate(&scene, &candidate) != Apa1112PredictionInvalid) return 2;
  candidate.SignedIntervalOdo = wrongTerminal;
  if (apa1112_check_typed_candidate(&scene, &candidate) != Apa1112PredictionInvalid) return 3;
  candidate.SignedIntervalOdo = nullptr;
  if (apa1112_check_typed_candidate(&scene, &candidate) != Apa1112PredictionInvalid) return 4;

  // A late virtual boundary must also block a previously acceptable regular candidate.
  const double lineX[]{0.2};
  const double lineY1[]{-3.0};
  const double lineY2[]{3.0};
  const Apa1112ExecutionScene latest{
      scene, 1, lineX, lineY1, lineX, lineY2, nullptr};
  candidate.SignedIntervalOdo = forward;
  if (apa1112_check_typed_world_candidate(&latest, &candidate, nullptr) != Apa1112PredictionBlocked) {
    std::fprintf(stderr, "a late virtual boundary was not applied to regular admission\n");
    return 5;
  }
  return 0;
}
