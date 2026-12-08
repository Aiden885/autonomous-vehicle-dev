#pragma once

#include "FuncModule.hpp"
#include <cmath>
#include "ApaTypes.hpp"

namespace apa {

/** @brief ValidateSlotGeometryTraits 车位几何校验特征定义 */
struct ValidateSlotGeometryTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    ParkingTaskData task{};               ///< 原始任务车位数据
    Boolean enabled = true;               ///< 校验使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Boolean isGeometryValid = false;      ///< 几何尺寸是否合规
    Real resolvedLength = 0.0;            ///< 计算实际车位深度 (m)
    Real resolvedWidth = 0.0;             ///< 计算实际车位开度 (m)
    Integer slotErrorCode = 0;            ///< 车位错误码
  };

  /** @brief 车位几何最小尺寸参数集合 */
  struct Param {
    Real minLength = 3.8;                 ///< 最小有效泊入长度 (m)
    Real minWidth = 2.0;                  ///< 最小有效泊入宽度 (m)
  };

  /** @brief 原子元件无跨帧状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

/**
 * @brief 车位四顶点凸多边形几何与空间尺寸核验原子组件
 */
class ValidateSlotGeometry : public FuncModule<ValidateSlotGeometryTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 计算车位深度开度并验证是否满足泊车入位尺寸下界
   * @cn_name 车位几何参数校验元件
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-11-20
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
