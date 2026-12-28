#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief SelectRequestErrorTraits 选择解析故障特征定义 */
struct SelectRequestErrorTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Boolean enabled = false;        ///< 请求解析使能标志
    Boolean overallSuccess = false; ///< 校验、变换与约束是否全部通过
    Integer slotErrorCode = 0;      ///< 车位几何校验故障码
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Integer errorCode = 0;          ///< 合流后的请求解析故障码
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 按使能、整体通过标志与车位故障码选择解析故障码的无状态元件
 */
class SelectRequestError : public FuncModule<SelectRequestErrorTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择规划请求解析阶段最终故障码
   * @cn_name 选择解析故障
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
