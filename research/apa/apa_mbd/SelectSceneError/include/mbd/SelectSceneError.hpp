#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief SelectSceneErrorTraits 选择场景故障特征定义 */
struct SelectSceneErrorTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Boolean enabled = false;        ///< 场景准备使能标志
    Boolean snapshotReady = false;  ///< 快照初始化是否成功
    Integer snapshotErrorCode = 0;  ///< 快照初始化故障码
    Integer startErrorCode = 0;     ///< 起点安全检查故障码
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Integer errorCode = 0;          ///< 合流后的场景准备故障码
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 按使能与快照就绪标志选择场景准备故障码的无状态元件
 */
class SelectSceneError : public FuncModule<SelectSceneErrorTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择场景准备阶段最终故障码
   * @cn_name 选择场景故障
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 准备组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
