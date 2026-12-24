#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include <ApaNativePathAssembly.hpp>
#include <ApaNativeCandidate.hpp>

namespace apa {

/** @brief DiscretizeParkingPathTraits 离散泊车路径特征定义 */
struct DiscretizeParkingPathTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    NativeParkingResult vtResult{};  ///< 垂直尾入候选的原生点列与诊断
    NativeParkingResult htResult{};  ///< 平行泊入候选的原生点列与诊断
    NativeParkingResult dthResult{};  ///< 斜列泊入候选的原生点列与诊断
    NativeParkingResult vhResult{};  ///< 垂直头入候选的原生点列与诊断
    ParkingTaskData task{}; ///< 路径所属泊车任务
    Integer slotKind = 1;  ///< 当前选择的车位类型 (1:尾入, 2:平行, 3:斜列, 4:头入)
    Boolean geometryEnabled = false;  ///< 是否接纳并装配当前几何求解结果
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    NativeParkingResult resolvedResult{}; ///< 应用兜底非法标志后的原生结果
    ParkingPathData discretePath{}; ///< 装配后的本地坐标离散路径
    Boolean discretizationSuccess = false; ///< 点列装配成功
    Boolean invalidSlot = false; ///< 原生请求未通过校验
    Integer gateFault = 0; ///< 原生候选接纳失败原因
    Integer errorCode = 0; ///< 点列或上游规划错误
  };

  /** @brief 原子元件无配置参数 */
  struct Param {};

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/** @brief 原生几何离散结果与有符号里程装配原子组件 */
class DiscretizeParkingPath : public FuncModule<DiscretizeParkingPathTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 按车位类型选择原生结果并装配点列，保留有符号区间里程
   * @cn_name 离散泊车路径
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 候选生成组
   * @version 2.0.0
   * @date 2026-11-24
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
