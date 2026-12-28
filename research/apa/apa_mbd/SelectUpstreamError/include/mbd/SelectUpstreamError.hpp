#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief SelectUpstreamErrorTraits 选择上游故障特征定义 */
struct SelectUpstreamErrorTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    Boolean snapshotReady = false;    ///< 场景准备是否就绪
    Boolean requestResolved = false;  ///< 请求解析是否成功
    Integer prepareErrorCode = 0;     ///< 场景准备故障码
    Integer resolveErrorCode = 0;     ///< 请求解析故障码
    Integer candidateErrorCode = 0;   ///< 候选生成故障码
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Integer upstreamError = 0;        ///< 汇总后的上游故障码
  };

  /** @brief 无状态原子元件无配置参数 */
  struct Param {};

  /** @brief 无状态原子元件无跨帧状态 */
  struct State {};

  /** @brief 无状态原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 按准备、解析与候选生成阶段优先级汇总上游故障码的无状态元件
 */
class SelectUpstreamError : public FuncModule<SelectUpstreamErrorTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 选择常规规划上游故障码
   * @cn_name 选择上游故障
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 规划总控组
   * @version 2.0.0
   * @date 2026-12-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
