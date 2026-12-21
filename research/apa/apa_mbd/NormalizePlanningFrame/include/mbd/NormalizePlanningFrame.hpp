#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include "ApaNativePlanningTypes.hpp"
#include "ComputeLocalStartPose.hpp"
#include "TransformSlotToLocalFrame.hpp"

namespace apa {

/** @brief NormalizePlanningFrameTraits 统一规划坐标复合组件特征定义 */
struct NormalizePlanningFrameTraits {
  /** @brief 外部输入端口集合 */
  struct Input {
    VehicleFeedbackData feedback{};        ///< 规划起点世界位姿
    ParkingTaskData task{};                ///< 目标车位世界位姿
    EnvironmentObstacleData environment{}; ///< 待归一化场景
    Boolean enabled = true;                ///< 坐标转换使能开关
  };

  /** @brief 外部输出端口集合 */
  struct Output {
    Real localStartX = 0.0;               ///< 目标停靠位姿系起点 X (m)
    Real localStartY = 0.0;               ///< 目标停靠位姿系起点 Y (m)
    Real localStartYaw = 0.0;             ///< 目标停靠位姿系起点航向 (rad)
    Real localTargetX = 0.0;              ///< 车位局部系目标停止点 X (m)
    Real localTargetY = 0.0;              ///< 车位局部系目标停止点 Y (m)
    Real localTargetYaw = 0.0;            ///< 车位局部系目标航向 (rad)
    Boolean isTransformValid = false;     ///< 坐标变换成功标志
    NativeParkingRequest nativeRequest{}; ///< 目标坐标系场景与起点
  };

  /** @brief 参数与实现已下沉至对应子元件 */
  struct Param {};

  /** @brief 复合组件无跨帧状态 */
  struct State {};

  /** @brief 坐标归一化级联子元件集合 */
  struct Sub {
    ComputeLocalStartPose computeStartPose;   ///< 校验输入并计算局部起点
    TransformSlotToLocalFrame transformSlot;  ///< 车位与障碍物局部坐标转换子元件
  };
};

/**
 * @brief 世界坐标系向车位标准化局部规划坐标系转换的复合组件
 */
class NormalizePlanningFrame : public FuncModule<NormalizePlanningFrameTraits> {
 public:
  NormalizePlanningFrame(Param param = Param{}, State state = State{})
      : FuncModule{Sub{
            ComputeLocalStartPose(ComputeLocalStartPoseTraits::Param{},
                ComputeLocalStartPoseTraits::State{}),
            TransformSlotToLocalFrame(TransformSlotToLocalFrameTraits::Param{},
                TransformSlotToLocalFrameTraits::State{}),
        }, std::move(param), std::move(state)} {}

  /**
   * @brief 计算局部起点并转换车位坐标
   * @cn_name 统一规划坐标
   * @type component
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 解析组
   * @version 2.0.0
   * @date 2026-12-18
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
