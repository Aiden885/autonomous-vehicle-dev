#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief SelectGeometrySlotKindTraits 选择几何车位特征定义 */
struct SelectGeometrySlotKindTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Boolean parkIn = false;          ///< 是否为已使能泊入动作
    Integer slotKind = 0;            ///< 请求的原始车位类别编号
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Integer geometrySlotKind = 0;    ///< 传入几何规划的车位类别编号
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 在泊入使能时透传车位类别否则输出 0 以触发拦截的无状态元件
 */
class SelectGeometrySlotKind : public FuncModule<SelectGeometrySlotKindTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择传入几何生成模块的车位类别编号
   * @cn_name 选择几何车位
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 候选生成组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
