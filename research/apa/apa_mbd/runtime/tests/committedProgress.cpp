#include "ApaOutputPublisher.hpp"

#include <cmath>
#include <cstdio>
#include <limits>

namespace {

using apa::runtime::OutputPublisher;

bool expectProgress(OutputPublisher& publisher, const OutputPublisher::Input& input,
                    double percent, const char* message) {
  const auto output = publisher.publish(input);
  const bool ok = output.publishValid &&
      output.systemActive == output.report.active &&
      std::abs(output.report.progressPercent - percent) < 1.0e-8 &&
      output.report.actuator.throttlePedal == input.actuatorCmd.throttlePedal &&
      output.report.actuator.brakePedal == input.actuatorCmd.brakePedal &&
      output.report.actuator.actuatorValid == input.actuatorCmd.actuatorValid;
  if (!ok) {
    std::fprintf(stderr, "%s: expected %.9f%%, got %.9f%%\n",
                 message, percent, output.report.progressPercent);
  }
  return ok;
}

} // namespace

int main() {
  OutputPublisher publisher;
  OutputPublisher::Input input{};
  input.decisionContext.apaState = 2;
  input.actuatorCmd.actuatorValid = true;
  input.actuatorCmd.throttlePedal = 0.3;
  auto& path = input.acceptedPath;
  path.planOk = true;
  path.segmentCount = 2;
  path.totalLength = 500.0;
  path.pointCount = 5;
  path.pointX = {0.0, 3.0, 3.0, 1.0, 1.0};
  path.pointY = {0.0, 0.0, 4.0, 4.0, 2.0};
  path.gear = {1, 1, 2, 2, 2};
  bool ok = expectProgress(publisher, input, 0.0, "no projection must not invent progress");

  input.committedProjectionValid = true;
  input.committedSegmentStartIndex = 0;
  input.committedSegmentEndIndex = 2;
  input.committedSegmentProgressM = 2.0;
  ok &= expectProgress(publisher, input, 200.0 / 11.0, "first segment uses geometric length");
  input.committedSegmentProgressM = 8.0;
  ok &= expectProgress(publisher, input, 700.0 / 11.0, "overshoot must not count the next segment");
  input.committedSegmentStartIndex = 2;
  input.committedSegmentEndIndex = 4;
  input.committedSegmentProgressM = 0.0;
  ok &= expectProgress(publisher, input, 700.0 / 11.0, "cusp must preserve cumulative progress");
  input.committedSegmentProgressM = 3.0;
  ok &= expectProgress(publisher, input, 1000.0 / 11.0, "reverse travel advances the route");
  input.committedSegmentProgressM = std::numeric_limits<double>::quiet_NaN();
  ok &= expectProgress(publisher, input, 0.0, "nonfinite progress must be discarded");
  input.committedSegmentProgressM = 3.0;
  input.committedSegmentEndIndex = 5;
  ok &= expectProgress(publisher, input, 0.0, "out-of-range segment must be discarded");
  input.committedSegmentEndIndex = 4;
  path.candidateRejected = true;
  ok &= expectProgress(publisher, input, 0.0, "rejected paths must not publish progress");
  path.candidateRejected = false;
  input.controlErrorCode = 301;
  input.actuatorCmd.throttlePedal = 0.0;
  input.actuatorCmd.brakePedal = 1.0;
  ok &= expectProgress(publisher, input, 0.0, "fault must suppress stale tracking progress");

  input.decisionContext.apaState = 4;
  input.acceptedPath = {};
  ok &= expectProgress(publisher, input, 0.0, "fault must not publish completion");
  input.controlErrorCode = 0;
  ok &= expectProgress(publisher, input, 100.0, "committed completion needs no retained path");
  return ok ? 0 : 1;
}
