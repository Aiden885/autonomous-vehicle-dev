#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

struct DiagonalParkingTraits {
  struct Input {
    NativeParkingRequest request{};     ///< 原版目标坐标系规划请求
    ParkingTaskData task{};              ///< 世界坐标系任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景快照
    Boolean enabled = false;             ///< 分支有效
  };

  struct Output {
    NativeParkingResult result{};      ///< 原生离散点列及诊断
  };

  struct Param {};
  struct State {};
  struct Sub {};
};

class DiagonalParking : public FuncModule<DiagonalParkingTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
   * @cn_name 斜列泊入
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 路径规划
   * @tag_level2 候选生成
   * @tag_level3 斜列泊入
   * @version 1.0
   * @date 2026-11-24
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
