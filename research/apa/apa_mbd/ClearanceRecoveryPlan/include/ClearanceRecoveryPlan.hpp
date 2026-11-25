#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ClearanceRecoveryPlanTraits 净距恢复规划特征定义 */
struct ClearanceRecoveryPlanTraits {
  struct Input {
    Real startX = 0.0;                    ///< 局部起点 X (m)
    Real startY = 0.0;                    ///< 局部起点 Y (m)
    Real startYaw = 0.0;                  ///< 局部起点航向 (rad)
    Boolean requestRecovery = false;      ///< 决策模块下达的恢复请求
    DecisionContextData decisionContext{}; ///< Context from the current planning decision.
    VehicleFeedbackData feedback{};       ///< Same-frame world rear-axle feedback.
    ParkingTaskData task{};                ///< Active world-frame parking request.
    EnvironmentObstacleData environment{}; ///< Same-frame scene plus static map constraints.
  };

  struct Output {
    ParkingPathData recoveryPrefix{};     ///< Full checked world path, never an isolated prefix.
    Boolean recoveryReady = false;        ///< True for both joined and regular replans.
    Integer errorCode = 0;                ///< 65 rejected/unavailable, 66 worker error, 67 timeout.
  };

  /** @brief 严格贯彻来自 apaTrackingPolicy.h 的标定红线 */
  struct Param {
    Real prefixLength = 0.8;              ///< 前缀最大脱困行程 (m)
    Real recoverySpeed = 0.15;            ///< 恢复前缀最高限速 (m/s) - 严格红线 0.15 m/s
    Real maxRecoveryTimeout = 15.0;       ///< 恢复最大允许耗时 (s) - 严格红线 15.0 s
  };

  struct State {};
  struct Sub {};
};

/**
 * @brief 停稳后规划净距恢复前缀与后续完整轨迹，或直接重规划
 */
class ClearanceRecoveryPlan : public FuncModule<ClearanceRecoveryPlanTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 根据原生停稳确认规划完整世界坐标轨迹
   * @cn_name 净距恢复前缀规划元件
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 恢复组
   * @tag_level3 净距前缀
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;

  /**
   * @brief Recheck an admitted route before motion using the exact attempt input and latest scene.
   * @param frozen Unmodified world-frame snapshot submitted to run().
   * @param latestFeedback Current feedback for the same stopped recovery transaction.
   * @param latestEnvironment Current, matching-frame world scene.
   * @param path Full route returned by run() for frozen.
   * @return False when unavailable, stale, invalid or unsafe. No online execution proof.
   */
  Boolean revalidate(const Input& frozen, const VehicleFeedbackData& latestFeedback,
      const EnvironmentObstacleData& latestEnvironment, const ParkingPathData& path) const;
};

} // namespace apa
