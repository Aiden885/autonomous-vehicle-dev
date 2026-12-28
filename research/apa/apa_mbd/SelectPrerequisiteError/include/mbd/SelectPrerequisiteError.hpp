#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief SelectPrerequisiteErrorTraits 筛选前置故障特征定义 */
struct SelectPrerequisiteErrorTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Boolean structureValid = false;      ///< 路径结构检查是否通过
    Integer structureErrorCode = 0;      ///< 路径结构检查故障码
    Boolean sweepCollisionFree = false;  ///< 静态扫掠是否无碰撞
    Integer sweepErrorCode = 0;          ///< 静态扫掠故障码
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Integer prerequisiteError = 0;       ///< 归并后的前置故障码
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 归并结构校验与静态扫掠前置故障码的无状态元件
 */
class SelectPrerequisiteError : public FuncModule<SelectPrerequisiteErrorTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择路径结构与扫掠防撞前置故障码
   * @cn_name 筛选前置故障
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 筛选组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
