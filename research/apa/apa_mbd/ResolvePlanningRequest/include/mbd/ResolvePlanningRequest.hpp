#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ValidateSlotGeometry.hpp"
#include "NormalizePlanningFrame.hpp"
#include "BuildTargetConstraints.hpp"
#include "SelectRequestError.hpp"

namespace apa {

/** @brief ResolvePlanningRequestTraits 规划请求解析复合组件特征集合 */
struct ResolvePlanningRequestTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};       ///< 世界坐标系车辆反馈
    ParkingTaskData task{};               ///< 目标车位数据
    EnvironmentObstacleData environment{}; ///< 待归一化场景
    Boolean enabled = true;               ///< 请求解析使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Real localStartX = 0.0;               ///< 局部起点 X (m)
    Real localStartY = 0.0;               ///< 局部起点 Y (m)
    Real localStartYaw = 0.0;             ///< 局部起点航向 (rad)
    Real minTurningRadius = 4.8;          ///< 最小转弯半径 (m)
    Integer targetSlotKind = 1;           ///< 车位类型 (1:VT, 2:HT, 3:DTH, 4:VH)
    Integer parkingAction = 1;            ///< 泊车动作 (1:泊入, 2:泊出)
    Boolean isResolved = false;           ///< 请求解析成功标志
    Integer errorCode = 0;                ///< 解析错误码
    NativeParkingRequest nativeRequest{}; ///< 目标坐标系规划请求，包含原始反馈
  };

  /** @brief 无独立配置参数 */
  struct Param {};

  /** @brief 无跨帧状态记忆 */
  struct State {};

  /** @brief 请求解析级联子模块集合 */
  struct Sub {
    ValidateSlotGeometry valSlot;  ///< 车位几何有效性检查子组件
    NormalizePlanningFrame normFrame;  ///< 世界坐标到目标车位坐标的转换子组件
    BuildTargetConstraints buildConstraints;  ///< 规划目标约束构建子组件
    SelectRequestError selectRequestError;  ///< 解析阶段故障码选择元件
  };
};

/**
 * @brief 规划请求与车位几何解析复合组件
 */
class ResolvePlanningRequest : public FuncModule<ResolvePlanningRequestTraits> {
 public:
  ResolvePlanningRequest(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ValidateSlotGeometry(ValidateSlotGeometryTraits::Param{
                .minLength = 3.8,
                .minWidth = 2.0,
            }, ValidateSlotGeometryTraits::State{}),
            NormalizePlanningFrame(NormalizePlanningFrameTraits::Param{},
                NormalizePlanningFrameTraits::State{}),
            BuildTargetConstraints(BuildTargetConstraintsTraits::Param{
                .defaultMinRadius = 4.8,
                .defaultPosTol = 0.15,
                .defaultYawTol = 0.05,
                .controlSteerLimitRad = 0.6598714414429312,
            }, BuildTargetConstraintsTraits::State{}),
            SelectRequestError(SelectRequestErrorTraits::Param{}, SelectRequestErrorTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 调度车位校验、坐标归一化与目标约束构造流水线
   * @cn_name 解析规划请求
   * @type component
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
