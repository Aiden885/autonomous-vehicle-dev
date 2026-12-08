#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ValidateDecisionInput.hpp"
#include "AdvanceDecisionState.hpp"
#include "BuildDecisionOutput.hpp"

namespace apa {

/** @brief 泊车任务与恢复决策的接口 */
struct ApaDecisionTraits {
  /** @brief 外部输入端口 */
  struct Input {
    VehicleFeedbackData feedback;        ///< 校验后的底盘状态
    ParkingTaskData task;                ///< 校验后的任务数据
    ParkingPathData plannedPath;         ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;        ///< 本周期是否有新规划轨迹到达
    Boolean trackingFinished = false;    ///< 控制模块反馈当前段或整车跟踪结束
    Boolean emergencyTriggered = false;  ///< 控制或在线安全门触发急停
    Boolean resetTaskState = false;       ///< 处理新任务前重置决策状态机
  };

  /** @brief 外部输出端口 */
  struct Output {
    Boolean allowPlanning = false;       ///< 显式输出给上层复合组件的规划许可门控信号
    DecisionContextData context;         ///< 决策状态机上下文
    ParkingPathData acceptedPath;        ///< 接纳并确认有效的执行路径
    Integer errorCode = 0;                ///< 决策错误诊断码
  };

  /** @brief 决策参数由对应子元件持有 */
  struct Param {};

  /** @brief 跨周期状态由推进决策状态元件独占 */
  struct State {};

  /** @brief 依次执行输入校验、状态推进、输出装配 */
  struct Sub {
    ValidateDecisionInput validateInput;   ///< 生成无状态的输入门控
    AdvanceDecisionState advanceState;     ///< 独占跨周期状态及缓存
    BuildDecisionOutput buildOutput;       ///< 映射对外输出端口
  };
};

class ApaDecision : public FuncModule<ApaDecisionTraits> {
 public:
  ApaDecision(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ValidateDecisionInput(ValidateDecisionInputTraits::Param{
                .standstillThreshold = 0.2,
                .goalDistTolerance = 0.10,
                .goalYawTolerance = 0.03490658503988659,
            }, ValidateDecisionInputTraits::State{}),
            AdvanceDecisionState(AdvanceDecisionStateTraits::Param{
                .standstillThreshold = 0.2,
                .maxRecoveryDuration = 15.0,
                .recoverySpeedLimit = 0.15,
            }, AdvanceDecisionStateTraits::State{
                .currentState = 0,
                .activeTaskId = 0,
                .standstillTimer = 0.0,
                .recoveryTimer = 0.0,
                .pathAccepted = false,
                .storedPath = {
                  .planOk = false,
                  .errorType = 0,
                  .pathType = 0,
                  .segmentCount = 0,
                  .totalLength = 0.0,
                  .pointCount = 0,
                  .pointX = {0.0},
                  .pointY = {0.0},
                  .pointYaw = {0.0},
                  .signedIntervalDistance = {0.0},
                  .curvature = {0.0},
                  .gear = {0},
                  .targetSpeed = {0.0},
                  .candidateRejected = false,
                  .candidateCost = 0.0,
                  .recoveryPrefixLength = 0.0,
                },
                .lastTimestamp = 0.0,
                .clockInitialized = false,
                .nativeMode = false,
                .latchedError = 0,
                .recoveryId = 0,
                .pathVersion = 0,
                .recoveryRequestFrame = 0,
                .nextRecoveryAttempt = 0.0,
                .failedRecoveryAttempts = 0,
                .cachedOutput = {
                  .allowPlanning = false,
                  .context = {
                    .apaState = 0,
                    .recoveryState = 0,
                    .allowPlanning = false,
                    .allowTracking = false,
                    .requestRecovery = false,
                    .recoveryRemainingDistance = 0.0,
                    .recoveryElapsedTime = 0.0,
                    .currentManeuverIndex = 0,
                    .recoveryId = 0,
                    .pathVersion = 0,
                  },
                  .acceptedPath = {
                    .planOk = false,
                    .errorType = 0,
                    .pathType = 0,
                    .segmentCount = 0,
                    .totalLength = 0.0,
                    .pointCount = 0,
                    .pointX = {0.0},
                    .pointY = {0.0},
                    .pointYaw = {0.0},
                    .signedIntervalDistance = {0.0},
                    .curvature = {0.0},
                    .gear = {0},
                    .targetSpeed = {0.0},
                    .candidateRejected = false,
                    .candidateCost = 0.0,
                    .recoveryPrefixLength = 0.0,
                  },
                  .errorCode = 0,
                },
            }),
            BuildDecisionOutput(BuildDecisionOutputTraits::Param{}, BuildDecisionOutputTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 依次校验决策输入、推进任务与恢复状态并装配输出
   * @cn_name 任务与恢复决策
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
