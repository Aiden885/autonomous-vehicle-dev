#pragma once

#include <cstdint>
#include <type_traits>
#include <utility>

namespace apa {

// 基础标量类型别名标准化定义（遵循 FuncModule v3.9 与 QingMbdExample 标准）
using Real = double;
using Integer = int32_t;
using UInteger = uint32_t;
using Boolean = bool;

// C++20 Concept约束：一个合法的Traits必须完整包含Input, Output, Param, State, Sub五元组定义
template <typename T>
concept ModuleTraits = requires {
  typename T::Input;
  typename T::Output;
  typename T::Param;
  typename T::State;
  typename T::Sub;
};

template <ModuleTraits Traits>
class FuncModule {
 public:
  using Input = typename Traits::Input;
  using Output = typename Traits::Output;
  using Param = typename Traits::Param;
  using State = typename Traits::State;
  using Sub = typename Traits::Sub;

  // 1. 默认无参构造
  FuncModule() = default;

  // 2. 直观按值/移动构造
  explicit FuncModule(Param param, Sub sub = Sub{}, State state = State{})
      : param_(std::move(param)),
        state_(std::move(state)),
        sub_(std::move(sub)) {}

  explicit FuncModule(Param param, State state)
      : FuncModule(Sub{}, std::move(param), std::move(state)) {}

  // 3. 支持 (Sub, Param, State)
  explicit FuncModule(Sub sub, Param param, State state)
      : param_(std::move(param)),
        state_(std::move(state)),
        sub_(std::move(sub)) {}

  virtual ~FuncModule() = default;

  // 非共性核心执行接口
  virtual void run(const Input &input, Output &output) = 0;

  // 共性实现 - Param 配置、观测与重置
  virtual void setParam(const Param &param) { param_ = param; }
  virtual const Param& getParam() const { return param_; }
  virtual void resetParam() { param_ = Param{}; }

  // 共性实现 - State 注入、观测与复位
  virtual void setState(const State &state) { state_ = state; }
  virtual const State& getState() const { return state_; }
  virtual void resetState() { state_ = State{}; }

  // 共性实现 - Sub 子模块依赖注入与观测访问
  virtual void setSub(Sub&& sub) { sub_ = std::move(sub); }
  virtual void setSub(const Sub& sub) { sub_ = sub; }
  virtual const Sub& getSub() const { return sub_; }
  virtual Sub& getSub() { return sub_; }

  Param param_{};  ///< 组件配置参数

 protected:
  State state_{};  ///< 组件跨帧状态
  Sub sub_{};  ///< 按值持有的子组件集合
};

} // namespace apa
