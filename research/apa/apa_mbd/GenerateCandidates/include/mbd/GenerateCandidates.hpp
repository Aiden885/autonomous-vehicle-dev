#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"
#include "GenerateGeometry.hpp"
#include "SearchParkingRoute.hpp"
#include "ParkingExit.hpp"

namespace apa {

/** @brief GenerateCandidatesTraits 泊车候选生成调度复合组件特征集合 */
struct GenerateCandidatesTraits {
  struct Input {
    NativeParkingRequest request{}; ///< 目标坐标系原生规划请求
    ParkingTaskData task{}; ///< 关联任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景
    Boolean enabled = false; ///< 是否发起规划
    Integer parkingAction = 1; ///< Scalar park-in/park-out selector.
    Integer slotKind = 1; ///< Scalar slot-family selector.
  };

  struct Output {
    NativeParkingResult result{}; ///< 本次所选分支的原始结果
    ParkingPathData candidatePath{}; ///< 已装配的候选轨迹
    Integer errorCode = 0; ///< 候选生成错误码
  };

  struct Param {};
  struct State {};

  struct Sub {
    GenerateGeometry geometryGen;  ///< 四类泊入几何候选调度子组件
    SearchParkingRoute routeSearch;  ///< 几何解不可用时的泊车路线搜索子组件
    ParkingExit parkingExit;  ///< 泊出候选生成子组件
  };
};

/**
 * @brief 泊车候选生成多分支调度复合组件
 */
class GenerateCandidates : public FuncModule<GenerateCandidatesTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 协调几何解析、混合A*启发式搜索与泊出分支，产出初步候选轨迹
   * @cn_name 泊车候选生成调度组件
   * @type component
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 候选生成组
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
