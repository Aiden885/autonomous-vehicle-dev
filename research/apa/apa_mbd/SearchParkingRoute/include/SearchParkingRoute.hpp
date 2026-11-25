#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

struct SearchParkingRouteTraits {
  struct Input {
    NativeParkingRequest request{};     ///< 原版目标坐标系规划请求
    ParkingTaskData task{};              ///< 世界坐标系任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景快照
    NativeParkingResult geometryResult{}; ///< 失败几何分支的诊断
    Boolean enabled = false;             ///< 分支有效
  };

  struct Output {
    NativeParkingResult result{};      ///< 原生离散点列及诊断
    ParkingPathData candidatePath{}; ///< 原生搜索候选轨迹
    Integer errorCode = 0; ///< 搜索或候选接纳错误
  };

  struct Param {};
  struct State {};
  struct Sub {};
};

class SearchParkingRoute : public FuncModule<SearchParkingRouteTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
   * @cn_name 搜索泊车路线
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 路径规划
   * @tag_level2 候选生成
   * @tag_level3 搜索候选
   * @version 1.0
   * @date 2026-11-24
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
