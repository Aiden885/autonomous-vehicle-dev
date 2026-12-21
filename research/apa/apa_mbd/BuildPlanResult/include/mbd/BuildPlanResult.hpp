#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include "TransformPathToWorld.hpp"
#include "AssemblePlanningDiagnostics.hpp"

namespace apa {

/** @brief BuildPlanResultTraits 规划输出结果组织复合组件特征定义 */
struct BuildPlanResultTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData localPath{};          ///< 局部坐标系下的合格轨迹
    ParkingTaskData task{};               ///< 原始任务位姿基准
    NativeParkingResult nativeResult{};   ///< 原生候选诊断
    Integer errorCode = 0;                ///< 上游失败原因
    Boolean enabled = true;               ///< 结果组装使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ParkingPathData finalPath{};          ///< 转换至世界坐标系的最终可执行轨迹
    Boolean resultValid = false;          ///< 结果有效性
    ApaPlanningDiagnostics diagnostics{}; ///< 原生规划来源和错误明细
    Integer errorCode = 0;                ///< 结果组装错误码
  };

  /** @brief 参数与实现已下沉至对应子元件 */
  struct Param {};

  /** @brief 复合组件无跨帧状态 */
  struct State {};

  /** @brief 规划结果组装子元件集合 */
  struct Sub {
    TransformPathToWorld transformPath;              ///< 还原世界坐标并判定轨迹有效性
    AssemblePlanningDiagnostics assembleDiagnostics; ///< 原生规划诊断明细装配子元件
  };
};

/**
 * @brief 局部轨迹点列逆变换至世界全局坐标系并装配最终结果与诊断的复合组件
 */
class BuildPlanResult : public FuncModule<BuildPlanResultTraits> {
 public:
  BuildPlanResult(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            TransformPathToWorld(TransformPathToWorldTraits::Param{},
                TransformPathToWorldTraits::State{}),
            AssemblePlanningDiagnostics(AssemblePlanningDiagnosticsTraits::Param{},
                AssemblePlanningDiagnosticsTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 还原世界坐标并生成规划诊断
   * @cn_name 组装规划结果
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 结果组
   * @version 2.0.0
   * @date 2026-12-18
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
