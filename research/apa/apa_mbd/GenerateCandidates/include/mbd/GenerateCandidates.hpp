#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include "ParkingExit.hpp"
#include "SelectGeometrySlotKind.hpp"
#include "GenerateGeometry.hpp"
#include "SearchParkingRoute.hpp"
#include "SelectCandidateResult.hpp"

namespace apa {

/** @brief GenerateCandidatesTraits 泊车候选生成调度复合组件特征集合 */
struct GenerateCandidatesTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    NativeParkingRequest request{}; ///< 目标坐标系原生规划请求
    ParkingTaskData task{}; ///< 关联任务
    EnvironmentObstacleData environment{}; ///< 世界坐标系场景
    Boolean enabled = false; ///< 是否发起规划
    Integer parkingAction = 1; ///< 泊入/泊出标量动作选择信号 (1:泊入, 2:泊出)
    Integer slotKind = 1; ///< 车位类型标量选择信号 (1:VT, 2:HT, 3:DTH, 4:VH)
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    NativeParkingResult result{}; ///< 本次所选分支的原始结果
    ParkingPathData candidatePath{}; ///< 已装配的候选轨迹
    Integer errorCode = 0; ///< 候选生成错误码
  };

  /** @brief 无独立配置参数 */
  struct Param {};

  /** @brief 无跨帧状态记忆 */
  struct State {};

  /** @brief 候选生成分支调度子模块集合 */
  struct Sub {
    ParkingExit parkingExit;  ///< 泊出候选生成子组件
    SelectGeometrySlotKind selectSlotKind;  ///< 几何车位类别选择元件
    GenerateGeometry geometryGen;  ///< 四类泊入几何候选调度子组件
    SearchParkingRoute routeSearch;  ///< 几何解不可用时的泊车路线搜索子组件
    SelectCandidateResult selectResult;  ///< 候选路径和同源原生结果选择元件
  };
};

/**
 * @brief 泊车候选生成多分支调度复合组件
 */
class GenerateCandidates : public FuncModule<GenerateCandidatesTraits> {
 public:
  GenerateCandidates(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ParkingExit(ParkingExitTraits::Param{}, ParkingExitTraits::State{}),
            SelectGeometrySlotKind(SelectGeometrySlotKindTraits::Param{}, SelectGeometrySlotKindTraits::State{}),
            GenerateGeometry(GenerateGeometryTraits::Param{}, GenerateGeometryTraits::State{}),
            SearchParkingRoute(SearchParkingRouteTraits::Param{},
                SearchParkingRouteTraits::State{}),
            SelectCandidateResult(SelectCandidateResultTraits::Param{}, SelectCandidateResultTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 协调几何解析、混合A*启发式搜索与泊出分支，产出初步候选轨迹
   * @cn_name 生成候选路径
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 候选生成组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
