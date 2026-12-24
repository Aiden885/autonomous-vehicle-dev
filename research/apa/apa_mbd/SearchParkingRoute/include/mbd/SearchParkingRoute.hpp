#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaNativePathAssembly.hpp>
#include <ApaNativeCandidate.hpp>

namespace apa {

/** @brief SearchParkingRouteTraits 泊车路线搜索特征定义 */
struct SearchParkingRouteTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    NativeParkingRequest request{};     ///< 原版目标坐标系规划请求
    ParkingTaskData task{};              ///< 世界坐标系任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景快照
    NativeParkingResult geometryResult{}; ///< 失败几何分支的诊断
    Boolean enabled = false;             ///< 分支有效
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    NativeParkingResult result{};      ///< 原生离散点列及诊断
    ParkingPathData candidatePath{}; ///< 原生搜索候选轨迹
    Integer errorCode = 0; ///< 搜索或候选接纳错误
  };

  /** @brief 原子元件无配置参数 */
  struct Param {};

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/** @brief 几何求解失败后的 1112 原生路线搜索原子组件 */
class SearchParkingRoute : public FuncModule<SearchParkingRouteTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 复用 1112 原生求解、采样和候选检查，不合成替代路径
   * @cn_name 搜索泊车路线
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 候选生成组
   * @version 2.0.0
   * @date 2026-11-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
