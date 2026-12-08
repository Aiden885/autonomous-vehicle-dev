#pragma once

#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"

namespace apa {

/** @brief 候选结果选择接口契约 */
struct SelectCandidateResultTraits {
  /** @brief 分支状态和待选结果 */
  struct Input {
    Boolean enabled = false;  ///< 候选阶段是否启用
    Boolean parkOut = false;  ///< 选用泊出分支
    Boolean searchEnabled = false;  ///< 选用搜索分支
    NativeParkingResult exitResult;  ///< 泊出原生结果
    ParkingPathData exitPath;  ///< 泊出路径
    Integer exitError = 0;  ///< 泊出错误码
    NativeParkingResult searchResult;  ///< 搜索原生结果
    ParkingPathData searchPath;  ///< 搜索路径
    Integer searchError = 0;  ///< 搜索错误码
    NativeParkingResult geometryResult;  ///< 几何原生结果
    ParkingPathData geometryPath;  ///< 几何路径
    Integer geometryError = 0;  ///< 几何错误码
  };

  /** @brief 选中的分支输出 */
  struct Output {
    NativeParkingResult result;  ///< 所选分支的原生结果
    ParkingPathData candidatePath;  ///< 同一分支的已装配路径
    Integer errorCode = 0;  ///< 所选分支错误码，禁用时为零
  };

  /** @brief 无可配置参数 */
  struct Param {};

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原件无子模块 */
  struct Sub {};
};

class SelectCandidateResult : public FuncModule<SelectCandidateResultTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 按泊出、搜索和几何的原优先级选择候选，不改变规划算法
   * @cn_name 候选结果选择
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 候选生成组
   * @version 2.0.0
   * @date 2026-12-08
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
