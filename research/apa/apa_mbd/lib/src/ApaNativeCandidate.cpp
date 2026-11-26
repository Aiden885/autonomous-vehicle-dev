#include "ApaNativeCandidate.hpp"

namespace apa::planning {

const Integer kLiveSceneUnavailable = 64;
const Integer kNativeGeometry = 1;
const Integer kNativeSearch = 2;

Integer candidateError(const NativeParkingResult& result, Boolean valid) {
  return valid ? 0 : result.invalidSlot ? 11 : result.gateFault != 0 ? result.gateFault :
      result.collision ? 61 : 42;
}

} // namespace apa::planning
