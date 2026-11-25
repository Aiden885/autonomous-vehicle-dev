#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"

namespace apa {

/** @brief ValidateSlotGeometryTraits 车位几何校验特征定义 */
struct ValidateSlotGeometryTraits {
  struct Input {
    ParkingTaskData task{};               ///< 原始任务车位数据
  };

  struct Output {
    Boolean isGeometryValid = false;      ///< 几何尺寸是否合规
    Real resolvedLength = 0.0;            ///< 计算实际车位深度 (m)
    Real resolvedWidth = 0.0;             ///< 计算实际车位开度 (m)
    Integer slotErrorCode = 0;            ///< 车位错误码
  };

  struct Param {
    Real minLength = 3.8;                 ///< 最小有效泊入长度 (m)
    Real minWidth = 2.0;                  ///< 最小有效泊入宽度 (m)
  };

  struct State {};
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
   * @type atomic
   * @tag_level0 自动泊车库
   * @tag_level1 规划包
   * @tag_level2 解析组
   * @tag_level3 车位几何
   * @version 1.0
   * @date 2026-11-20
   * @author aide
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
