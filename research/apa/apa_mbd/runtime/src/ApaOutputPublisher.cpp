#include "ApaOutputPublisher.hpp"
#include <algorithm>
#include <cmath>

namespace apa::runtime {

void OutputPublisher::reset() noexcept {
  publishSequence_ = 0;
  lastPublishedState_ = 0;
}

OutputPublisher::Output OutputPublisher::publish(const Input& input) {
  if (input.resetTaskState) {
    reset();
  }

  Integer finalErrorCode = 0;
  if (input.validationErrorCode != 0) {
    finalErrorCode = input.validationErrorCode;
  } else if (input.controlErrorCode != 0) {
    finalErrorCode = input.controlErrorCode;
  } else if (input.decisionErrorCode != 0) {
    finalErrorCode = input.decisionErrorCode;
  }

  Real progress = 0.0;
  const Integer currentState = input.decisionContext.apaState;
  if (finalErrorCode == 0 && currentState == 4) {
    progress = 100.0;
  } else if (finalErrorCode == 0 && currentState == 2) {
    const auto& path = input.acceptedPath;
    const Integer start = input.committedSegmentStartIndex;
    const Integer end = input.committedSegmentEndIndex;
    const Integer count = path.pointCount;
    const Real segmentProgress = input.committedSegmentProgressM;
    const Boolean valid = input.committedProjectionValid && path.planOk && !path.candidateRejected &&
        count >= 2 && count <= static_cast<Integer>(path.pointX.size()) &&
        start >= 0 && start < end && end < count && std::isfinite(segmentProgress);
    if (valid) {
      Real prefix = 0.0;
      Real segment = 0.0;
      Real total = 0.0;
      for (Integer i = 1; i < count; ++i) {
        const Real distance = std::hypot(path.pointX[i] - path.pointX[i - 1],
                                         path.pointY[i] - path.pointY[i - 1]);
        total += distance;
        if (i <= start) {
          prefix += distance;
        } else if (i <= end) {
          segment += distance;
        }
      }
      if (std::isfinite(total) && segment > 0.0) {
        const Real distance = prefix + std::clamp(segmentProgress, 0.0, segment);
        progress = 100.0 * std::clamp(distance / total, 0.0, 1.0);
      }
    }
  }

  ++publishSequence_;
  lastPublishedState_ = currentState;

  Output output{};
  output.report.systemState = currentState;
  output.report.recoveryState = input.decisionContext.recoveryState;
  output.report.recoveryId = input.decisionContext.recoveryId;
  output.report.pathVersion = input.decisionContext.pathVersion;
  output.report.errorCode = finalErrorCode;
  output.report.progressPercent = progress;
  output.report.actuator = input.actuatorCmd;
  const Boolean active = finalErrorCode == 0 && currentState >= 1 && currentState <= 3;
  output.report.active = active;
  output.publishValid = true;
  output.systemActive = active;
  return output;
}

} // namespace apa::runtime
