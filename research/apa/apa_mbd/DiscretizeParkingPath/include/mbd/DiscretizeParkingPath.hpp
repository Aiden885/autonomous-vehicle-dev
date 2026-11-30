#pragma once

#include "FuncModule.hpp"
#include "ApaNativeCandidate.hpp"

namespace apa {

struct DiscretizeParkingPathTraits {
  struct Input {
    NativeParkingResult nativeResult{};       ///< 1112 原生采样点列与诊断
    ParkingTaskData task{}; ///< 路径所属泊车任务
    Boolean fallbackInvalidSlot = false; ///< 未命中有效分支时标记非法车位或动作
  };
  struct Output {
    NativeParkingResult resolvedResult{}; ///< 应用兜底非法标志后的原生结果
    ParkingPathData discretePath{}; ///< 装配后的本地坐标离散路径
    Boolean discretizationSuccess = false; ///< 点列装配成功
    Boolean invalidSlot = false; ///< 原生请求未通过校验
    Integer gateFault = 0; ///< 原生候选接纳失败原因
    Integer errorCode = 0; ///< 点列或上游规划错误
  };
  struct Param {};
  struct State {};
  struct Sub {};
};

class DiscretizeParkingPath : public FuncModule<DiscretizeParkingPathTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 装配原生离散结果并保留有符号区间里程；不重复采样
   * @cn_name 路径离散装配
   * @type element
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 候选生成组
   * @version 1.0
   * @date 2026-11-24
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
