#pragma once

#include "ApaInputValidator.hpp"
#include "ApaOutputPublisher.hpp"
#include "ApaPlanningWorker.hpp"
#include "ApaSystem.hpp"

namespace apa::runtime {

/**
 * @brief 自动泊车外部宿主运行壳：负责输入契约校验、同帧缓存、异步 Worker 进程调度与输出发布
 */
class ApaRuntimeHost {
 public:
  struct Input {
    VehicleFeedbackData feedback{};
    ParkingTaskData task{};
    EnvironmentObstacleData environment{};
    Boolean parkingEnabled = true;  ///< 显式启用泊车，不把正常取消送入故障校验。
  };

  struct Output {
    PublishReportData report{};
    ActuatorCommand actuatorCmd{};
    Boolean systemActive = false;
  };

  struct Param {
    Boolean usePlanningWorker = false;
    Real planningWorkerTimeout = 5.0;
    Real recoveryPrefixLength = 0.8;
    Real recoverySpeed = 0.15;
    Real maxRecoveryTimeout = 15.0;
  };

  struct State {
    ParkingPathData lastPlannedPath{};
    Boolean hasNewPlan = false;
    Boolean trackingFinished = false;
    Boolean emergencyTriggered = false;
    Integer latchedInputError = 0;
    Boolean hasFrame = false;
    Real lastTimestamp = 0.0;
    Integer activeTaskId = 0;
    Output cachedOutput{};
  };

  ApaRuntimeHost() = default;
  explicit ApaRuntimeHost(const Param& param) : param_(param) {}
  ~ApaRuntimeHost();
  ApaRuntimeHost(const ApaRuntimeHost&) = delete;
  ApaRuntimeHost& operator=(const ApaRuntimeHost&) = delete;

  void run(const Input& input, Output& output);
  void resetState();
  const Param& getParam() const noexcept { return param_; }
  void setParam(const Param& param);
  const State& getState() const noexcept { return state_; }
  Boolean workerRunning() const noexcept;
  Integer publishSequence() const noexcept { return publisher_.publishSequence(); }
  const ApaSystem& system() const noexcept { return system_; }

 private:
  void cancelWorker() noexcept;
  void verifyWorkerPlan(const VehicleFeedbackData& feedback, const ParkingTaskData& task,
      const EnvironmentObstacleData& environment, ParkingPathData& lastPlannedPath,
      Boolean& hasNewPlan);
  void advanceWorkerPlan(const ApaPlanning::Input& planIn, ParkingPathData& lastPlannedPath,
      Boolean& hasNewPlan);

  ApaSystem system_{};
  InputValidator validator_{};
  OutputPublisher publisher_{};
  planning::Worker worker_{};
  Boolean hasWorkerSnapshot_ = false;
  Param param_{};
  State state_{};
};

} // namespace apa::runtime
