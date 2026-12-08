#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include "ApaPlanningDiagnostics.hpp"

namespace apa {

/** @brief BuildPlanResultTraits 规划输出结果组织特征定义 */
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
    Integer errorCode = 0; ///< 结果组装错误码
  };

  /** @brief 原子元件无配置参数 */
  struct Param {};

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 局部轨迹点列逆变换至世界全局坐标系并装配最终结果的原子组件
 */
class BuildPlanResult : public FuncModule<BuildPlanResultTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 将车位局部系轨迹通过正齐次变换投影回世界坐标系，输出标准格式轨迹
   * @cn_name 组织规划结果元件
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 结果组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
