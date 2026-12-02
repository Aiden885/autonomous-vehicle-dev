#pragma once

#include "ApaTypes.hpp"

namespace apa::runtime {

/**
 * @brief 宿主侧系统错误仲裁、段进度计算与状态发布生成器（原 PublishOutput 外移实现）
 */
class OutputPublisher {
 public:
  struct Input {
    DecisionContextData decisionContext{};
    ActuatorCommand actuatorCmd{};
    ParkingPathData acceptedPath{};
    Integer validationErrorCode = 0;
    Integer decisionErrorCode = 0;
    Integer controlErrorCode = 0;
    Boolean committedProjectionValid = false;
    Integer committedSegmentStartIndex = -1;
    Integer committedSegmentEndIndex = -1;
    Real committedSegmentProgressM = 0.0;
    Boolean resetTaskState = false;
  };

  struct Output {
    PublishReportData report{};
    Boolean publishValid = false;
    Boolean systemActive = false;
  };

  Output publish(const Input& input);
  void reset() noexcept;
  Integer publishSequence() const noexcept { return publishSequence_; }
  Integer lastPublishedState() const noexcept { return lastPublishedState_; }

 private:
  Integer publishSequence_ = 0;
  Integer lastPublishedState_ = 0;
};

} // namespace apa::runtime
