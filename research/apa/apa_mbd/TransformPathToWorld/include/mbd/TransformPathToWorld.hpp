#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"
#include <ApaCandidateEvaluation.hpp>
namespace apa {

/** @brief TransformPathToWorldTraits 还原世界坐标特征定义 */
struct TransformPathToWorldTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingPathData localPath{};          ///< 局部坐标系下的合格轨迹
    ParkingTaskData task{};               ///< 原始任务位姿基准
    Integer errorCode = 0;                ///< 上游失败原因
    Boolean enabled = true;               ///< 轨迹还原使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    ParkingPathData finalPath{};          ///< 转换至世界坐标系的最终可执行轨迹
    Boolean resultValid = false;          ///< 轨迹还原结果有效性
    Integer errorCode = 0;                ///< 结果组装错误码
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 将车位局部系轨迹通过正齐次变换还原至世界坐标系并输出错误码与有效性状态
 */
class TransformPathToWorld : public FuncModule<TransformPathToWorldTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 在使能与上游错误码门控下将局部轨迹转换至世界坐标系
   * @cn_name 还原世界坐标
   * @type element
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
