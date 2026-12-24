#pragma once

#include "FuncModule.hpp"
#include "ApaTypes.hpp"
#include <cmath>
#include <ApaDecisionSupport.hpp>
namespace apa {

/** @brief 校验已到达候选路径结构、起点匹配与故障码透传的接口 */
struct ValidateCandidatePlanTraits {
  /** @brief 输入端口 */
  struct Input {
    VehicleFeedbackData feedback{};      ///< 校验后的底盘状态
    ParkingPathData plannedPath{};       ///< 规划模块产出的候选轨迹
    Boolean pathReceived = false;        ///< 本周期是否有新规划轨迹到达
    Boolean checkEnabled = false;        ///< 上游时钟与基础输入使能门控
    Boolean egoYawFinite = false;        ///< 本车航向角是否有限
  };

  /** @brief 输出端口 */
  struct Output {
    Boolean planValid = false;           ///< 收到的规划路径通过结构校验
    Boolean pathStartMatches = false;    ///< 收到的合法路径起点与车辆位姿匹配
    Integer planErrorCode = 0;           ///< 规划无效时的错误码，缺省使用 101
  };

  /** @brief 无参数配置 */
  struct Param {};

  /** @brief 无跨周期状态 */
  struct State {};

  /** @brief 原子元件无子模块 */
  struct Sub {};
};

class ValidateCandidatePlan : public FuncModule<ValidateCandidatePlanTraits> {
 public:
  using FuncModule::FuncModule;

  /**
   * @brief 在 pathReceived 门控下校验候选轨迹、起点重合及规划错误码
   * @cn_name 校验规划结果
   * @type element
   * @tag_level0 应用模块库
   * @tag_level1 APA包
   * @tag_level2 状态机组
   * @version 2.0.0
   * @date 2026-12-10
   * @author 赵煜坤
   */
  void run(const Input& input, Output& output) override;
};

} // namespace apa
