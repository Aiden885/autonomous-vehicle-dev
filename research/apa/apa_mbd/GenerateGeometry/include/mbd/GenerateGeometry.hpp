#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"
#include "VerticalTailIn.hpp"
#include "ParallelParking.hpp"
#include "DiagonalParking.hpp"
#include "VerticalHeadIn.hpp"
#include "DiscretizeParkingPath.hpp"

namespace apa {

/** @brief GenerateGeometryTraits 几何路径生成组合特征集合 */
struct GenerateGeometryTraits {
  struct Input {
    NativeParkingRequest request{}; ///< 目标坐标系原生规划请求
    ParkingTaskData task{}; ///< 关联任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景
    Boolean enabled = false; ///< 是否发起几何规划
    Integer slotKind = 1; ///< Independent scalar selector for the canvas.
  };

  struct Output {
    NativeParkingResult result{}; ///< 几何分支原始结果及诊断
    ParkingPathData geometricPath{}; ///< 局部坐标系已离散几何轨迹
    Boolean generationSuccess = false; ///< 获得可装配的原生几何解
    Boolean invalidSlot = false; ///< 原生请求无效
    Integer gateFault = 0; ///< 接纳失败原因
    Integer errorCode = 0; ///< 几何求解或装配错误码
  };

  struct Param {};
  struct State {};

  struct Sub {
    VerticalTailIn vtPlanner;  ///< 垂直尾入几何规划子组件
    ParallelParking htPlanner;  ///< 平行泊入几何规划子组件
    DiagonalParking dthPlanner;  ///< 斜列泊入几何规划子组件
    VerticalHeadIn vhPlanner;  ///< 垂直头入几何规划子组件
    DiscretizeParkingPath discretizer;  ///< 原版采样结果装配子组件
  };
};

/**
 * @brief 泊车几何曲线组合求解与离散装配复合组件
 */
class GenerateGeometry : public FuncModule<GenerateGeometryTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 根据车位类型分派 VT/HT/DTH/VH 场景求解，并统一调度离散化装配
   * @cn_name 几何路径生成组合组件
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
