# C++代码规范

规范版本：v1.0.35

- `META-001`：本文档用于约束 C++20 代码改写，使代码能被稳定扫描为图形化建模组件。规范分为三层：工程结构、函数体外规范、函数体规范。
- `META-002`：本文档中的所有规则均为强制性规范，必须按规则执行并校验；本文档不包含任何非强制性规则。

| 中文术语 | 解释 |
| --- | --- |
| 代码改写规范 | 约束 C++20 代码如何组织、命名、注释和编写函数体的 Markdown 文档。 |
| 可扫描代码 | 结构稳定、语义显式、可被工具识别为模块、端口、参数、状态和连线的 C++ 代码。 |
| 图形化建模组件 | 由代码抽取出的可视化建模单元，用于表达模块、端口、参数、状态、子模块和数据流。 |
| 模块 | 继承框架基类 `FuncModule<Traits>` 的 C++ 类，是组件化建模的基本单元。 |
| Traits | 模块的接口结构集合，固定包含 `Input`、`Output`、`Param`、`State`、`Sub`。 |
| 框架基类 | `FuncModule<Traits>`，由固定框架文件提供，用户模块类只继承它，不编写或改写它。 |
| 固定框架文件 | `include/FuncModule.hpp`，由改写输出固定生成，提供 `Real`、`ModuleTraits` 和 `FuncModule<Traits>`。 |
| 函数体外规范 | 约束工程结构、类型、命名、注释和模块结构的规则集合。 |
| 函数体编写规范 | 约束 `.cpp` 中 `run()` 实现签名、内部语句顺序、赋值、调用、状态读写和注释的规则集合。 |
| 原子函数 | `run()` 实现注释中 `@type atomic` 标记的函数；扫描器不扫描该函数体内部实现，也不体现其内部连线关系，但函数签名和函数体外模块规范与 `@type block` 一致。 |
| SSA 式显式赋值 | 面向扫描器的函数体书写约束；局部中间量必须一次赋值，连续计算使用新的具名变量，条件分支使用合流变量，循环携带变量使用 `Next` 模式。 |
| `GlobalContext.hpp` | 全局上下文头文件，用于集中定义全局参数结构、全局状态结构，并声明全局访问对象。 |
| `GlobalContext.cpp` | 全局上下文源文件，用于实现全局状态重置函数，并唯一定义 `GlobalContext.hpp` 中声明的全局访问对象。 |
| 全局参数结构 | 保存工程级配置、控制参数、标定值或多个模块共同读取参数的结构体。 |
| 全局状态结构 | 保存工程级反馈、跨模块共享状态、跨周期保留状态或多个模块共同读写状态的结构体。 |
| 状态重置函数 | 状态结构中的 `reset() noexcept` 成员函数，用于把跨周期状态恢复到默认值。 |
| 第三方库 | 除 C++ 标准库、项目内用户自定义库和框架默认提供库以外的开源依赖库。 |
| 标准库函数白名单 | `docs/C++20预置组件.md` 中表格 `C++20 std 函数` 列列出的标准库函数集合。 |

## 1. 工程结构规范

### 1.1 目录结构

- `ENG-001`：工程结构必须固定为 `include/`、`src/`、`CMakeLists.txt`。

```text
include/
src/
CMakeLists.txt
```

- `ENG-002`：`include/` 只放头文件。
- `ENG-003`：`src/` 只放源文件。
- `ENG-004`：`CMakeLists.txt` 放工程构建配置。
- `ENG-005`：必须生成固定框架文件 `include/FuncModule.hpp`。
- `ENG-006`：待改写代码中存在全局参数结构或全局状态结构时，必须生成 `include/GlobalContext.hpp` 和 `src/GlobalContext.cpp`。
- `ENG-007`：不新增与扫描无关的源码目录。

### 1.2 文件命名

- `FILE-001`：模块头文件必须使用 `类名.hpp`。
- `FILE-002`：模块源文件必须使用 `类名.cpp`。
- `FILE-003`：类型定义头文件必须使用 `类名Types.hpp`。
- `FILE-004`：文件名必须与主类名或类型归属类名一致。
- `FILE-005`：`{ClassName}Traits` 必须定义在 `{ClassName}.hpp` 中。
- `FILE-006`：`Input`、`Output`、`Param`、`State`、`Sub` 必须作为 `{ClassName}Traits` 的嵌套结构定义在 `{ClassName}.hpp` 中。
- `FILE-007`：`{ClassName}Types.hpp` 只用于定义 `Input`、`Output`、`Param`、`State` 字段引用的业务结构体、类型别名或已明确支持并有类型映射规范的容器别名。
- `FILE-008`：`{ClassName}Types.hpp` 不得定义模块 `Traits`，也不得定义 `Input`、`Output`、`Param`、`State`、`Sub` 五个接口结构。
- `FILE-009`：`FuncModule.hpp` 是固定框架文件名，不按类名命名。
- `FILE-010`：`GlobalContext.hpp` 和 `GlobalContext.cpp` 是全局上下文固定文件名，不按类名命名。

示例：

```text
include/PidController.hpp
include/PidControllerTypes.hpp
include/GlobalContext.hpp
src/GlobalContext.cpp
src/PidController.cpp
```

### 1.3 固定框架文件

- `FW-001`：改写输出必须自动生成 `include/FuncModule.hpp`。
- `FW-002`：`FuncModule.hpp` 必须使用本节固定模板，禁止改写器根据业务代码自由修改。
- `FW-003`：业务模块只允许继承 `FuncModule<类名Traits>`，不得重新实现、复制或派生其他基类模板。
- `FW-004`：生成工程不得依赖外部框架 include 路径，例如 `COMPONENT_FRAMEWORK_INCLUDE_DIR`。

固定模板：`include/FuncModule.hpp`

```cpp
#pragma once

#include <type_traits>
#include <utility>

namespace control {

using Real = double;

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
  using Input  = typename Traits::Input;
  using Output = typename Traits::Output;
  using Param  = typename Traits::Param;
  using State  = typename Traits::State;
  using Sub    = typename Traits::Sub;

  FuncModule() = default;

  template <class ParamT, class StateT,
            class = std::enable_if_t<
                std::is_constructible_v<Param, ParamT&&> &&
                std::is_constructible_v<State, StateT&&>>>
  explicit FuncModule(ParamT&& param, StateT&& state)
      : param_(std::forward<ParamT>(param)),
        state_(std::forward<StateT>(state)),
        sub_() {}

  template <class SubT, class ParamT, class StateT,
            class = std::enable_if_t<
                std::is_constructible_v<Sub, SubT&&> &&
                std::is_constructible_v<Param, ParamT&&> &&
                std::is_constructible_v<State, StateT&&>>>
  explicit FuncModule(SubT&& sub, ParamT&& param, StateT&& state)
      : param_(std::forward<ParamT>(param)),
        state_(std::forward<StateT>(state)),
        sub_(std::forward<SubT>(sub)) {}

  virtual ~FuncModule() = default;

  virtual void run(const Input& input, Output& output) = 0;

  virtual void setParam(const Param& param) { param_ = param; }
  virtual void resetParam() { param_ = Param{}; }

  virtual void setState(const State& state) { state_ = state; }
  virtual void resetState() { state_ = State{}; }

protected:
  Param param_;
  State state_;
  Sub sub_;
};

} // namespace control
```

校验点：

- `FW-005`：输出目录必须存在 `include/FuncModule.hpp`。
- `FW-006`：`FuncModule.hpp` 必须定义 `Real`、`ModuleTraits` 和 `FuncModule<Traits>`。
- `FW-007`：`FuncModule.hpp` 必须位于 `control` 命名空间。
- `FW-008`：`CMakeLists.txt` 不得引用外部框架 include 路径。
- `BUILD-001`：生成代码必须能自包含配置和编译；编译验证不得依赖外部示例目录、外部框架目录或额外框架 include 路径。

### 1.4 头文件引用

- `INC-001`：`.cpp` 文件只能直接包含自己的同名 `.hpp`。
- `INC-002`：`.cpp` 文件不得直接包含其他模块头文件、类型头文件、第三方头文件或标准库头文件；所需依赖必须由同名 `.hpp` 间接提供。
- `INC-003`：`.hpp` 文件只允许直接包含自定义 `.hpp` 头文件和 C++ 标准库头文件。
- `INC-004`：`.hpp` 文件不得包含第三方库头文件。
- `INC-005`：头文件引用必须直接引用文件名。
- `INC-006`：禁止使用相对路径或绝对路径。

固定模板：`.cpp` 文件引用

```cpp
#include "ClassName.hpp"
```

固定模板：`.hpp` 文件引用

```cpp
#include "FuncModule.hpp"
#include "ClassNameTypes.hpp"

#include <algorithm>
#include <vector>
```

禁止写法：

```cpp
#include "../include/ClassName.hpp"
#include "/abs/path/ClassName.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/opencv.hpp>
```

校验点：

- `INC-007`：`src/ClassName.cpp` 中只能出现 `#include "ClassName.hpp"`。
- `INC-008`：`include/*.hpp` 中的自定义头文件引用必须使用 `#include "文件名.hpp"`。
- `INC-009`：`include/*.hpp` 中的系统库头文件引用必须使用 C++ 标准库头文件。
- `INC-010`：任意生成文件中不得出现相对路径、绝对路径或第三方库头文件引用。

### 1.5 命名空间

- `NS-001`：所有可扫描代码必须写在明确的 `namespace` 中。
- `NS-002`：同一工程内模块必须使用统一命名空间。
- `NS-003`：禁止把模块类、Traits、类型结构体、全局参数和全局状态放在全局命名空间。

## 2. 函数体外规范

本章约束工程结构、类型、命名、注释和模块结构。`.cpp` 中的 `run()` 实现规范见第 3 章。

### 2.1 模块结构

- `TYPE-001`：`FuncModule<Traits>` 由 `include/FuncModule.hpp` 固定提供，用户代码不得重新实现、复制或改写它。
- `TYPE-002`：每个可建模模块类必须继承 `FuncModule<类名Traits>`。
- `TYPE-003`：每个模块必须有独立的 `Traits` 结构。
- `TYPE-004`：`Traits` 必须包含 `Input`、`Output`、`Param`、`State`、`Sub` 五类嵌套结构。
- `TYPE-005`：`Traits` 和五类嵌套结构必须定义在对应模块的 `类名.hpp` 中，不得放入 `类名Types.hpp`。
- `TYPE-006`：即使某类结构当前为空，也必须显式保留空结构。
- `TYPE-007`：不包含子模块实例的函数模块，`Sub` 必须为空。
- `TYPE-008`：包含子模块实例的函数模块，`Sub` 必须显式声明所有子模块实例。

示例：

```cpp
struct PidControllerTraits {
  struct Input {};
  struct Output {};
  struct Param {};
  struct State {};
  struct Sub {};
};

class PidController : public FuncModule<PidControllerTraits> {};
```

### 2.2 类型规范

- `TYPE-009`：基础数值类型必须使用工程统一别名，例如 `Real`。
- `TYPE-010`：业务组合数据必须用具名结构体表达，例如 `PidGains`、`PidAntiWindup`、`PidParam`。
- `TYPE-011`：类型结构体必须放入 `类名Types.hpp` 或明确的公共类型头文件。
- `TYPE-012`：端口、参数和状态字段必须使用扫描器可识别的类型。
- `TYPE-013`：指针、裸数组、模板元编程类型不得出现在 `Input`、`Output`、`Param`、`State` 字段中。
- `TYPE-014`：第三方库类型不得出现在 `Input`、`Output`、`Param`、`State` 或 `GlobalContext.hpp` 中。
- `TYPE-015`：只有已经写入本规范并给出明确类型映射规则的 C++ 标准库容器，才允许进入 `Input`、`Output`、`Param`、`State` 或 `GlobalContext.hpp` 字段。

### 2.3 命名规范

- `TYPE-016`：`Traits` 命名必须使用 `类名Traits`。
- `TYPE-017`：模块类名必须使用清晰业务名。
- `TYPE-018`：`Input`、`Output`、`Param`、`State`、`Sub` 固定使用这五个名字。
- `TYPE-019`：字段名必须表达物理量、业务量或模块角色。
- `TYPE-020`：子模块实例名必须表达角色，例如 `lonPid`、`latPid`、`vehicle`。
- `TYPE-021`：函数体内子模块输入变量命名使用 `节点名_in`。
- `TYPE-022`：函数体内子模块输出变量命名使用 `节点名_out`。

### 2.4 注释规范

- `CMT-001`：Traits、嵌套结构、字段和 `.cpp` 中的 `run()` 实现都必须写注释。
- `CMT-002`：字段注释必须包含字段含义。
- `CMT-003`：涉及物理量的字段注释必须包含单位。
- `CMT-004`：涉及数学量的字段注释必须说明数学含义。
- `CMT-005`：注释字段清单由本规范固定给出，不得从历史模型、历史 JSON 或旧代码中自动扩展。
- `CMT-006`：如果后续代码新增注释字段，必须先更新本规范中的注释字段定义。
- `CMT-007`：注释字段必须按固定注释类别拆分；不得把不同类别的注释字段合并。
- `CMT-008`：未在本规范中定义的注释字段，不得写入可扫描代码。
- `CMT-037`：生成组件代码注释默认必须使用中文；原源码存在中文业务术语时，生成组件代码注释必须优先保留这些中文业务术语，不得无依据翻译、改写或替换为英文术语。

注释类别要求：

| 规则ID | 注释类别 | 适用位置 | 要求 |
| --- | --- | --- | --- |
| `CMT-009` | Traits 注释 | `{ClassName}Traits` 结构声明前 | 必须说明 Traits 是模块接口结构集合。 |
| `CMT-010` | 接口结构注释 | `Input`、`Output`、`Param`、`State`、`Sub` 结构声明前 | 必须说明该结构的职责，例如输入端口集合、输出端口集合、参数集合、状态集合或子模块集合。 |
| `CMT-011` | 字段尾注 | 结构体字段声明行尾 | 必须说明字段含义；涉及物理量必须包含单位；涉及数学量必须说明数学含义。 |
| `CMT-012` | `run()` 实现注释 | `run()` 函数定义前 | 必须使用本规范定义的 `run()` 实现注释字段。 |
| `CMT-013` | 函数体语句注释 | `@type block` 的 `run()` 函数体内语句前 | 物理、数学、控制、状态读写、子模块调用、输出映射语句必须写注释；注释必须说明语义，禁止只复述代码。 |

`run()` 实现注释字段：

| 规则ID | 注释字段 | 含义 | 取值属性 | 写法 |
| --- | --- | --- | --- | --- |
| `CMT-014` | `@brief` | `run()` 实现的简短说明。 | 描述项 | 人工描述本执行函数的业务含义。 |
| `CMT-015` | `@cn_name` | `run()` 实现中文名称。 | 描述项 | 面向界面展示的中文执行函数名。 |
| `CMT-016` | `@type` | 函数建模类型。 | 固定取值 | 只能为 `block` 或 `atomic`；`atomic` 表示原子函数，扫描器不扫描 `run()` 函数体内部实现。 |
| `CMT-017` | `@tag_level0` | 一级分类标签。 | 描述项 | 人工填写一级分类。 |
| `CMT-018` | `@tag_level1` | 二级分类标签。 | 描述项 | 人工填写二级分类。 |
| `CMT-019` | `@tag_level2` | 三级分类标签。 | 描述项 | 人工填写三级分类。 |
| `CMT-020` | `@version` | 函数注释版本。 | 描述项 | 必须使用项目约定版本格式，例如 `2.0`。 |
| `CMT-021` | `@date` | 函数注释日期。 | 描述项 | 必须使用 `YYYY-MM-DD`。 |
| `CMT-022` | `@author` | 作者或维护团队。 | 描述项 | 人工填写个人、团队或组织名称。 |

Traits 注释字段：

| 规则ID | 注释字段 | 含义 | 取值属性 | 写法 |
| --- | --- | --- | --- | --- |
| `CMT-023` | `@brief` | Traits 的简短说明。 | 描述项 | 必须说明该 Traits 是模块接口结构集合。 |

接口结构注释字段：

| 规则ID | 注释字段 | 含义 | 取值属性 | 写法 |
| --- | --- | --- | --- | --- |
| `CMT-024` | `@brief` | `Input`、`Output`、`Param`、`State` 或 `Sub` 的职责说明。 | 描述项 | 必须说明该结构是输入端口集合、输出端口集合、参数集合、状态集合或子模块集合。 |

字段尾注：

| 规则ID | 注释字段 | 含义 | 取值属性 | 写法 |
| --- | --- | --- | --- | --- |
| `CMT-025` | `///< ...` | 字段含义说明。 | 描述项 | 写在字段声明行尾；必须说明字段含义，涉及物理量必须包含单位，涉及数学量必须说明数学含义。 |

函数体语句注释字段：

| 规则ID | 注释字段 | 含义 | 取值属性 | 写法 |
| --- | --- | --- | --- | --- |
| `CMT-026` | `@brief` | 函数体内单个建模步骤的语义说明。 | 描述项 | 写在语句前，说明物理、数学、控制、状态读写、子模块调用或输出映射含义，禁止只复述代码。 |

字段注释示例：

```cpp
Real lonVel = 0.0; ///< 纵向速度 (m/s)
Real ePrev = 0.0;  ///< 上一周期误差，用于计算离散微分项
```

### 2.5 构造和参数绑定规范

子模块构造时，子模块 `Param{...}` 和 `State{...}` 临时对象必须从顶层字段逐层展开到最底层基础字段。嵌套结构不能在中间层停止，不能把中间结构体对象整体作为字段值传入；每一层结构字段都必须使用 `.field = value` 指定初始化，直到叶子字段为标量、枚举、标准库值类型或规范允许的基础类型表达式。

- `CTOR-001`：`FuncModule<Traits>` 是所有函数模块的统一基类。
- `CTOR-002`：所有函数模块都必须支持打开并配置参数。
- `CTOR-003`：不包含子模块实例的函数模块必须使用 `using FuncModule::FuncModule;`。
- `CTOR-004`：不包含子模块实例的函数模块不得显式编写空构造函数，也不得显式编写只转发 `Param`、`State` 的等价构造函数。
- `CTOR-005`：包含子模块实例的函数模块不得使用 `using FuncModule::FuncModule;`，必须显式编写构造函数。
- `CTOR-006`：包含子模块实例的函数模块构造函数签名固定为 `ClassName(Param param = Param{}, State state = State{})`。
- `CTOR-007`：包含子模块实例的函数模块初始化列表必须使用固定形式 `: FuncModule{Sub{...}, std::move(param), std::move(state)} {}`，实参顺序不得调整。
- `CTOR-008`：禁止使用 `FuncModule(...)`、`FuncModule<Traits>{...}`、其他基类别名、委托构造函数或构造函数体内赋值替代该固定初始化列表。
- `CTOR-009`：派生模块类不得声明 `using Base = FuncModule<ClassNameTraits>;` 或其他基类别名。
- `CTOR-010`：派生模块类不得重复声明 `using Input = ...`、`using Output = ...`、`using Param = ...`、`using State = ...`、`using Sub = ...` 类型别名；这些类型必须直接使用 `FuncModule<Traits>` 提供的 public 类型别名。
- `CTOR-011`：无子模块实例模块必须直接使用 `using FuncModule::FuncModule;`，不得使用 `using Base::Base;`、`using FuncModule<ClassNameTraits>::FuncModule;` 或其他等价继承构造写法替代。
- `CTOR-012`：子模块实例必须写在 `Sub{...}` 中。
- `CTOR-013`：每个子模块必须使用对应的 `子模块类名(子模块Traits::Param{...}, 子模块Traits::State{...})` 显式构造；子模块构造的第一个实参必须是对应 `子模块Traits::Param{...}` 临时对象，第二个实参必须是对应 `子模块Traits::State{...}` 临时对象。
- `CTOR-014`：子模块参数绑定必须集中写在包含子模块实例的函数模块构造函数中。
- `CTOR-015`：模块参数必须放入 `Traits::Param`。
- `CTOR-016`：模块局部跨周期状态必须放入 `Traits::State`。
- `CTOR-017`：工程共享参数必须放入 `GlobalContext.hpp` 中的全局参数结构。
- `CTOR-018`：工程共享状态必须放入 `GlobalContext.hpp` 中的全局状态结构。
- `CTOR-031`：子模块参数和状态存储在 `Sub` 中的子模块实例内部，由子模块自身的 `FuncModule<子模块Traits>` 保存为 `param_` 和 `state_`；不得把子模块参数或状态描述为父模块 `Param` 或 `State` 的固定字段。
- `CTOR-032`：`FuncModule{Sub{...}, std::move(param), std::move(state)}` 中，`Sub{...}` 只初始化父模块持有的子模块实例，`std::move(param)` 和 `std::move(state)` 只初始化当前父模块自身的 `param_` 和 `state_`。

固定模板：无子模块实例模块

```cpp
class ClassName : public FuncModule<ClassNameTraits> {
public:
  using FuncModule::FuncModule;

  void run(const Input& input, Output& output) override;
};
```

固定模板：包含子模块实例模块

```cpp
class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{
                        .field = {
                            .nestedFieldA = {
                                .leafFieldA = valueA,
                                .leafFieldB = valueB},
                            .nestedFieldB = {
                                .leafFieldC = valueC}}},
                    ChildModuleTraits::State{})},
            std::move(param),
            std::move(state)} {}

  void run(const Input& input, Output& output) override;
};
```

嵌套参数绑定示例：

```cpp
PidController(
    PidControllerTraits::Param{
        .pidParam = {
            .gains = {
                .kp = 1.2,
                .ki = 0.8,
                .kd = 0.05},
            .antiWindup = {
                .uMin = -8.0,
                .uMax = 10.0,
                .kaw = 0.5},
            .ts = global::params.controlTs}},
    PidControllerTraits::State{})
```

禁止写法：

```cpp
class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName() = default;
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  using FuncModule::FuncModule;

  ClassName(Param param = Param{}, State state = State{})
      : FuncModule(std::move(param), std::move(state)) {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule<ClassNameTraits>{Sub{}, std::move(param), std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    param.childParam,
                    ChildModuleTraits::State{})},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{param.childParam},
                    ChildModuleTraits::State{})},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{},
                    state.childState)},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{},
                    ChildModuleTraits::State{state.childState})},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{
                        .moduleParam = param.moduleParam},
                    ChildModuleTraits::State{})},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  ClassName(Param param = Param{}, State state = State{})
      : FuncModule{
            Sub{
                ChildModule(
                    ChildModuleTraits::Param{
                        .moduleParam = moduleParam0},
                    ChildModuleTraits::State{})},
            std::move(param),
            std::move(state)} {}
};

class ClassName : public FuncModule<ClassNameTraits> {
public:
  using Base = FuncModule<ClassNameTraits>;
  using Input = typename Base::Input;
  using Output = typename Base::Output;
  using Param = typename Base::Param;
  using State = typename Base::State;
  using Sub = typename Base::Sub;

  using Base::Base;

  void run(const Input& input, Output& output) override;
};
```

校验点：

- `CTOR-019`：无子模块实例模块必须出现 `using FuncModule::FuncModule;`。
- `CTOR-020`：无子模块实例模块不得出现显式构造函数声明或定义。
- `CTOR-021`：包含子模块实例模块不得出现 `using FuncModule::FuncModule;`。
- `CTOR-022`：包含子模块实例模块必须出现固定签名 `ClassName(Param param = Param{}, State state = State{})`。
- `CTOR-023`：包含子模块实例模块必须使用 `FuncModule{Sub{...}, std::move(param), std::move(state)}` 初始化基类，且实参顺序不得变化。
- `CTOR-024`：构造函数体必须为空，不得在构造函数体内绑定子模块、参数或状态。
- `CTOR-025`：派生模块类不得声明 `Base` 或其他基类别名。
- `CTOR-026`：派生模块类不得重复声明 `Input`、`Output`、`Param`、`State`、`Sub` 类型别名。
- `CTOR-027`：无子模块实例模块不得使用 `using Base::Base;` 或其他等价继承构造写法。
- `CTOR-028`：`Sub{...}` 内所有子模块构造表达式的第一个实参必须是对应 `子模块Traits::Param{...}` 临时对象，第二个实参必须是对应 `子模块Traits::State{...}` 临时对象；直接传入裸 `param.xxx`、裸 `state.xxx`、局部变量、非对应 Traits 临时对象、非 Traits 包裹实参，或写成 `ChildModuleTraits::Param{param.childParam}`、`ChildModuleTraits::State{state.childState}`，必须判定为不通过。
- `CTOR-029`：非空子模块 `Param{...}` 和 `State{...}` 临时对象内部必须使用 `.field = value` 字段初始化方式绑定参数或状态字段。
- `CTOR-030`：子模块 `Param{...}` 或 `State{...}` 临时对象内部构造嵌套结构时，嵌套结构也必须使用 `.field = value` 字段初始化方式表达字段来源。
- `CTOR-033`：校验子模块构造时，必须确认子模块参数和状态由 `Sub{...}` 内的子模块实例持有，不得要求或生成父模块 `Param`/`State` 中的 `childParam`、`childState` 等字段作为子模块参数或状态固定存储位置。
- `CTOR-034`：子模块 `Param{...}` 和 `State{...}` 临时对象内部必须递归展开到最底层基础字段；嵌套结构无论有几层，都必须逐层继续使用 `.field = value` 指定初始化，直到叶子字段为标量、枚举、标准库值类型或规范允许的基础类型表达式。
- `CTOR-035`：子模块构造禁止把完整结构体对象、父模块聚合字段、子模块参数对象、子模块状态对象或局部结构体变量整体赋给某个字段；`.childParam = param.childParam`、`.state = state.childState`、`.pidParam = pidParam0` 这类整体对象字段绑定必须判定为不通过。
- `CTOR-036`：子模块构造必须严格参考 `pidcontroller` 的逐层字段初始化形态；嵌套参数必须写成 `.pidParam = {.gains = {.kp = ..., .ki = ..., .kd = ...}, .antiWindup = {.uMin = ..., .uMax = ..., .kaw = ...}, .ts = ...}` 这种逐层字段初始化结构，简单参数必须写成 `.ts = ...` 这种叶子字段初始化结构。

### 2.6 全局上下文规范

- `TYPE-023`：待改写代码中使用全局参数或全局状态时，必须生成 `include/GlobalContext.hpp` 和 `src/GlobalContext.cpp`。
- `TYPE-024`：`GlobalContext.hpp` 必须集中定义全局参数结构和全局状态结构。
- `TYPE-025`：全局参数结构固定命名为 `GlobalParams`。
- `TYPE-026`：全局状态结构固定命名为 `GlobalStates`。
- `TYPE-027`：`GlobalContext.hpp` 必须写在工程命名空间中，不得把结构体或访问对象放在全局命名空间。
- `TYPE-028`：`GlobalContext.hpp` 中的 `namespace global` 必须只声明统一访问对象，写法固定为 `extern GlobalParams params;` 和 `extern GlobalStates states;`。
- `TYPE-029`：全局访问对象必须在 `src/GlobalContext.cpp` 中唯一定义，写法为 `GlobalParams params{...};` 和 `GlobalStates states{...};`。
- `TYPE-030`：`GlobalContext.cpp` 必须直接引用 `GlobalContext.hpp`，并与 `GlobalContext.hpp` 使用同一工程命名空间。
- `TYPE-031`：禁止在 `GlobalContext.hpp` 中使用 `inline GlobalParams params{};` 或 `inline GlobalStates states{};` 定义全局访问对象。
- `TYPE-032`：全局状态结构 `GlobalStates` 必须声明 `void reset() noexcept;`。
- `TYPE-033`：全局状态中的嵌套状态结构如果包含跨周期状态字段，也必须声明 `void reset() noexcept;`。
- `TYPE-034`：`GlobalStates::reset() noexcept` 和嵌套状态结构的 `reset() noexcept` 必须在 `src/GlobalContext.cpp` 中实现。
- `TYPE-035`：状态结构的 `reset()` 实现必须逐字段恢复到默认状态；嵌套状态字段必须调用其自身 `reset()`。
- `TYPE-036`：`GlobalParams` 使用字段默认值和 `global::params` 定义表达默认参数；不得要求 `GlobalParams::reset()`。
- `TYPE-037`：全局参数是工程级配置、控制参数、标定值或多个模块共同读取的参数。
- `TYPE-038`：全局状态是工程级反馈、跨模块共享状态、跨周期保留状态或多个模块共同读写的状态。
- `TYPE-039`：共享参数和共享状态必须通过统一访问对象读取或写入，例如 `global::params.xxx`、`global::states.xxx`。
- `TYPE-040`：模块局部参数不得放入 `GlobalContext.hpp`，必须放入对应模块的 `Traits::Param`。
- `TYPE-041`：模块局部跨周期状态不得放入 `GlobalContext.hpp`，必须放入对应模块的 `Traits::State`。
- `TYPE-042`：禁止在生成代码中保留零散的全局变量、静态局部变量或模块私有文件级变量来表达全局参数、全局状态。

示例：

```cpp
#pragma once

namespace control {

struct GlobalParams {
  Real controlTs = 0.01; ///< 控制周期 (s)
};

struct FeedbackState {
  Real lonVelFb = 0.0; ///< 纵向速度反馈 (m/s)

  void reset() noexcept;
};

struct GlobalStates {
  FeedbackState feedback; ///< 顶层控制图共享反馈缓存

  void reset() noexcept;
};

namespace global {
extern GlobalParams params;
extern GlobalStates states;
}

} // namespace control
```

`src/GlobalContext.cpp` 示例：

```cpp
#include "GlobalContext.hpp"

namespace control {

void FeedbackState::reset() noexcept {
  lonVelFb = 0.0;
}

void GlobalStates::reset() noexcept {
  feedback.reset();
}

namespace global {

GlobalParams params{.controlTs = 0.01};
GlobalStates states{};

} // namespace global

} // namespace control
```

### 2.7 参数与状态识别及搬移规范

- `TYPE-043`：参数、状态、全局参数、全局状态和局部变量的归属必须依据原始代码语义、读写行为、生命周期和共享范围判定。
- `TYPE-044`：不得只依据原始变量存储位置、变量名称或是否为类成员变量判定 `Param`、`State`、`GlobalParams` 或 `GlobalStates`。
- `TYPE-045`：被多个模块共同读取，且表达工程级配置、标定、控制约束或系统周期的字段，必须搬移到 `GlobalParams`。
- `TYPE-046`：被多个模块共同读写，或表达跨模块反馈、共享缓存、系统级跨周期状态的字段，必须搬移到 `GlobalStates`。
- `TYPE-047`：仅属于单个模块，且表达配置、标定、阈值、增益、时间常数、限幅值或模式开关的字段，必须搬移到该模块的 `Traits::Param`。
- `TYPE-048`：仅属于单个模块，且跨周期保留、在运行过程中更新并影响后续周期计算的字段，必须搬移到该模块的 `Traits::State`。
- `TYPE-049`：只在单次 `run()` 调用内产生和消费的中间量，必须写为 `run()` 局部变量。
- `TYPE-050`：原始代码中的类成员变量、全局变量、静态局部变量、文件级变量和单例访问结果必须按 `TYPE-043` 至 `TYPE-049` 重新归属，不得按原始存储形式直接保留。
- `TYPE-051`：原始代码存在参数默认值证据时，生成代码必须搬移该默认值；多个默认值证据冲突时，必须在校验报告中标记为需确认，不得自行选择。
- `TYPE-052`：原始代码存在状态初始值证据时，生成代码必须搬移该初始值；多个初始值证据冲突时，必须在校验报告中标记为需确认，不得自行选择。
- `TYPE-053`：语义证据不足时，必须在校验报告中标记为需确认，不得猜测归入 `Param`、`State`、`GlobalParams` 或 `GlobalStates`。
- `TYPE-054`：字段归属判定必须先判断是否跨模块共享。
- `TYPE-055`：跨模块共享且表达配置、标定、约束或系统周期时，必须归入 `GlobalParams`。
- `TYPE-056`：跨模块共享且表达反馈、缓存或跨周期系统状态时，必须归入 `GlobalStates`。
- `TYPE-057`：不跨模块共享且表达模块配置、标定、阈值、增益、时间常数、限幅值或模式开关时，必须归入 `Traits::Param`。
- `TYPE-058`：不跨模块共享且跨周期更新并影响后续周期计算时，必须归入 `Traits::State`。
- `TYPE-059`：只在单次 `run()` 调用内使用时，必须归入 `run()` 局部变量。

示例：

```cpp
struct SpeedLimitTraits {
  struct Param {
    Real maxSpeed = 30.0; ///< 最大车速限制 (m/s)
  };

  struct State {
    Real lastOutput = 0.0; ///< 上一周期输出车速 (m/s)
  };
};
```

禁止写法：

```cpp
class SpeedLimit {
private:
  Real maxSpeed_ = 30.0;
  static Real lastOutput_;
};
```

校验点：

- `TYPE-060`：校验报告必须说明每个 `Param`、`State`、`GlobalParams` 和 `GlobalStates` 字段的原始代码来源。
- `TYPE-061`：校验报告必须说明每个 `Param`、`State`、`GlobalParams` 和 `GlobalStates` 字段的归属判定依据。
- `TYPE-062`：校验报告必须检查生成代码中是否保留绕开 `Param`、`State`、`GlobalParams` 或 `GlobalStates` 的原始类成员变量、全局变量、静态局部变量或文件级变量。
- `TYPE-063`：未写入明确类型映射规则的 C++ 标准库容器、容器别名或间接展开后为标准库容器的类型别名，必须视为不支持。
- `TYPE-064`：待改写对象的函数签名、输入输出候选字段、参数候选字段、状态候选字段、全局上下文候选字段或直接可达数据流中出现不支持的 C++ 标准库容器时，该待改写对象必须直接列为 `需确认`。
- `TYPE-065`：因 `TYPE-064` 列为 `需确认` 的待改写对象，不得生成模块类声明、`{ClassName}Traits`、`run()` 声明或 `run()` 实现。
- `TYPE-066`：不支持标准库容器不得通过改名、类型擦除、封装为普通结构体字段、拆分为裸数组、指针或临时映射类型的方式绕过。
- `TYPE-067`：因不支持标准库容器列为 `需确认` 时，校验报告必须记录容器原始类型拼写、别名展开结果、出现位置、原始用途、预期接口归属和阻塞原因。

### 2.8 第三方依赖规范

- `DEP-001`：生成组件代码前必须检查待改写函数是否实际使用第三方开源依赖库。
- `DEP-002`：第三方依赖判定范围是待改写函数签名、函数体语句、局部变量类型、字段类型、直接调用函数、直接使用的结构体和该函数实际需要的头文件。
- `DEP-003`：第三方依赖判定不是工程依赖扫描；不得仅因工程中存在第三方库、`CMakeLists.txt` 中配置第三方库、或无关文件使用第三方库，就把当前函数判定为无效改写。
- `DEP-004`：生成组件函数只允许使用 C++ 标准库、项目内用户自定义头文件、用户自定义库和框架默认提供头文件。
- `DEP-005`：待改写函数实际使用第三方开源依赖库时，判定为无效改写。
- `DEP-006`：生成函数的接口类型、函数体语句、直接使用的类型、直接调用的函数和该函数需要的生成头文件中禁止出现第三方库的头文件、类型、函数或命名空间。
- `DEP-007`：常见第三方库包括 `yaml-cpp`、`zmq`、`protobuf`、`OpenCV`、`Qt`、`Eigen`；未列出的第三方开源库同样禁止。
- `DEP-008`：若待改写函数的算法逻辑实际依赖第三方库且无法在函数边界外隔离，该函数改写结果必须标记为无效。

禁止：

```cpp
#include <yaml-cpp/yaml.h>
#include <zmq.h>
#include <opencv2/opencv.hpp>
#include <google/protobuf/message.h>
```

## 3. 函数体编写规范

### 3.1 `run()` 实现签名

- `RUN-001`：待改写的可建模业务函数必须改写为模块类的 `run()` 实现，不得在生成组件代码中保留原普通业务函数入口。
- `RUN-002`：`@type block` 的 `run()` 实现必须遵照本章函数体编写规范。
- `RUN-003`：每个模块 `.cpp` 文件仅实现一个模块的 `run()` 函数。
- `RUN-004`：模块 `.cpp` 文件中不实现其他业务函数。
- `RUN-005`：`src/GlobalContext.cpp` 是全局上下文例外文件，只允许实现全局状态和嵌套状态的 `reset() noexcept`，并唯一定义 `global::params` 和 `global::states`。
- `RUN-006`：`run()` 实现签名固定为：

```cpp
void 类名::run(const Input& input, Output& output)
```

- `RUN-007`：输入必须使用 `const Input& input`。
- `RUN-008`：输出必须使用 `Output& output`。
- `RUN-009`：函数参数只使用引用，不使用指针。
- `RUN-010`：禁止为 `run()` 增加额外参数。
- `RUN-011`：禁止重载多个 `run()`。
- `RUN-012`：`@type atomic` 表示原子函数；扫描器不扫描该 `run()` 函数内部实现，也不体现该 `run()` 内部连线关系。
- `RUN-013`：`@type atomic` 只豁免本章 `run()` 函数体内部写法规则；`run()` 签名、模块类、Traits、Input、Output、Param、State、Sub、构造函数、文件组织、命名、函数体外注释字段和构建规则必须与 `@type block` 模块一致。
- `RUN-014`：`@type atomic` 的 `run()` 函数体可以按具体业务任意书写；不得因函数体内部存在指针、结构体变量、类对象、复杂表达式、非白名单控制结构、未按固定顺序书写或缺少函数体语句注释而判定为违反 `BODY-*` 或 `CMT-027` 至 `CMT-036`。

`@type atomic` 示例：

```cpp
/**
 * @brief 函数描述
 * @cn_name 函数中文名称
 * @type atomic
 * @tag_level0 一级分类标签
 * @tag_level1 二级分类标签
 * @tag_level2 三级分类标签
 * @version 2.0
 * @date 2026-06-10
 * @author aide
 */
void ApaVtParkPlan::run(const Input& input, Output& output) {
  // 函数体按照具体业务进行实现，没有函数体写法约束。
}
```

### 3.2 `run()` 函数体允许语法边界

- `BODY-100`：`@type block` 的 `run()` 函数体只允许使用本章明确列出的语法类别、表达式类别、控制结构、调用形式、状态读写和输出映射方式。
- `BODY-101`：未列入本章允许范围的 C++ 语法、表达式、控制结构、类型构造和副作用调用，禁止出现在 `@type block` 的 `run()` 函数体中。
- `BODY-102`：原始代码中出现未支持写法时，必须先等价改写为本章允许的写法；无法证明等价时，必须在校验报告中标记为 `需确认`，不得生成看似等效但未被规范允许的 `@type block` 代码。
- `BODY-103`：校验 `@type block` 的 `run()` 函数体时，必须先按本节允许语法边界检查生成代码；存在未列入允许范围的写法时，必须判定为 `不通过` 或 `需确认`，不得只依据编译通过判定为通过。

允许语法白名单：

| 类别 | 允许内容 | 对应规则 |
| --- | --- | --- |
| 局部变量 | 基础类型局部变量、枚举局部变量、规范允许的别名类型局部变量、子模块 `Input`/`Output` 结构体变量 | `BODY-013` 至 `BODY-029` |
| 运算表达式 | `+`、`-`、`*`、`/` 四则运算，比较表达式，`&&`、`||`、`!` 逻辑表达式 | `BODY-030` 至 `BODY-035`、`BODY-040` 至 `BODY-047` |
| 控制结构 | `if`、`if/else`、`for`、`while`，且必须符合本章固定模板 | `BODY-040` 至 `BODY-056` |
| 函数调用 | 本章明确允许的标准库函数调用、子模块 `run()` 调用 | `BODY-023` 至 `BODY-029`、`BODY-036` 至 `BODY-039`、`BODY-098`、`BODY-099` |
| 状态读写 | `state_`、`global::states` 显式读写，`global::params` 显式读取 | `BODY-057` 至 `BODY-068` |
| 输出映射 | `output.field = value` 显式输出映射 | `BODY-064` 至 `BODY-068` |

禁止写法示例：

```cpp
Real next0 = condition0 ? valueA : valueB;
int code0 = flag0 << 2;
int code1 = code0 | flag1;
auto state0 = static_cast<StateEnum>(code1);
switch (mode0) {}
```

校验点：

- `BODY-104`：`@type block` 的 `run()` 函数体不得出现三目表达式 `?:`。
- `BODY-105`：`@type block` 的 `run()` 函数体不得出现未在白名单中列出的位运算、移位运算或枚举强制转换表达式。
- `BODY-106`：`@type block` 的 `run()` 函数体不得出现 `switch`、`goto`、异常处理、lambda、宏展开、模板技巧、I/O、线程、网络或其他未在白名单中列出的副作用调用。
- `BODY-107`：原始代码中的三目表达式、状态机压缩表达式、位运算编码或类型转换，只有能改写为白名单中的显式变量、`if/else` 合流、四则运算、比较表达式、逻辑表达式、状态读写或输出映射时，才允许生成组件代码；否则必须标记为 `需确认`。

### 3.3 总体原则

- `BODY-001`：`@type block` 的函数体必须保持算法语义不变。
- `BODY-002`：`@type block` 的函数体必须使用本章定义的固定写法组织；本章中的固定模板、禁止写法和校验点均为强制约束，固定模板代码结构本身属于规则正文。
- `BODY-003`：`@type block` 的函数体采用 SSA 式显式赋值风格组织局部中间量。
- `BODY-004`：这里的 SSA 不是编译器中间表示，而是面向扫描器的代码书写约束。固定模板中的变量名、字段名和业务名是泛化占位，生成代码必须按业务语义替换，但不得改变模板规定的语句结构和数据流顺序，不得以业务代码等效为理由改成不符合模板结构的写法。
- `BODY-005`：`@type block` 的函数体语句必须按数据流和执行顺序书写。
- `BODY-006`：`@type block` 的函数体内不使用指针，只使用值和引用。
- `BODY-007`：`@type block` 的函数体中涉及物理含义、数学含义或控制含义的语句必须写注释。
- `BODY-008`：`@type block` 的注释必须说明该语句在模型中的含义，而不只是重复代码。
- `BODY-009`：除 `@type atomic` 外，本章只约束 `run()` 函数体内部语句；局部中间量、条件合流变量和循环携带变量必须遵守本章的显式赋值写法。
- `BODY-010`：`@type block` 的组件输出仍必须通过 `output.field` 写出，状态仍必须通过 `state_` 或 `global::states` 写回。

### 3.4 固定语句顺序

- `BODY-011`：包含子模块实例的函数模块 `run()` 必须按以下顺序编写：

1. 读取并锁存全局状态或模块状态。
2. 构造第一个子模块输入。
3. 调用第一个子模块。
4. 构造下游子模块输入。
5. 调用下游子模块。
6. 写顶层输出。
7. 更新跨周期状态。

- `BODY-012`：不包含子模块实例的函数模块 `run()` 必须按以下顺序编写：

1. 读取输入、参数和状态。
2. 计算中间物理量或数学量。
3. 更新模块状态。
4. 写输出。

### 3.5 局部变量与语义命名

- `BODY-013`：局部中间量必须使用有业务含义的变量名。
- `BODY-014`：禁止使用 `tmp`、`ret`、`res`、`val`、`a`、`b` 等无法表达业务含义的临时变量名；禁止使用 `tmp0`、`ret0`、`res0`、`val0`、`a0`、`b0` 等同类编号名。
- `BODY-015`：`a` 或 `a0` 只有在明确表示加速度时可用，`x` 或 `x0` 只有在明确表示坐标时可用。
- `BODY-016`：同一语义量连续变换时，必须保持同一 baseName 并递增数字后缀。
- `BODY-017`：产生新物理含义或新数学含义时，必须使用新的 baseName，并从 `0` 后缀重新开始。
- `BODY-018`：一个语句只表达一个可扫描的计算、赋值、状态读写、输出映射或子模块调用。
- `BODY-019`：禁止把多个建模含义压缩到同一个复杂表达式中。
- `BODY-020`：同一局部中间变量不得在同一作用域内反复承载不同计算结果；需要表达新的计算结果时，必须声明新的具名局部变量。
- `BODY-021`：跨迭代携带变量允许在循环体末尾回写，但必须使用第 3.10 节的 `Next` 模式。
- `BODY-022`：除子模块 `run()` 调用所需的输入、输出结构体变量外，`run()` 函数体内禁止定义结构体变量或类对象。

固定模板：同一语义量连续变换

```cpp
Real integral0 = state_.integral;
Real integral1 = integral0 + error0 * dt0;
Real integral2 = std::min(integral1, maxIntegral);
```

固定模板：跨语义计算

```cpp
Real dx0 = targetX - currentX;
Real dy0 = targetY - currentY;
Real distSq0 = dx0 * dx0 + dy0 * dy0;
Real dist0 = std::sqrt(distSq0);
```

禁止写法：

```cpp
Real value0 = input.a;
value0 = value0 + input.b;

Real tmp0 = input.x - input.y;
Real ret0 = tmp0 * tmp0;
```

校验点：

- `BODY-069`：同一语义量连续变换必须保持同一 baseName 并递增数字后缀。
- `BODY-070`：新物理含义或新数学含义必须使用新的 baseName，并从 `0` 后缀重新开始。
- `BODY-071`：同一局部中间变量不得二次赋值表达新的计算结果。
- `BODY-072`：禁止使用无法表达业务含义的临时变量名。

### 3.6 子模块调用

- `BODY-023`：子模块必须通过 `sub_.子模块名.run(...)` 调用。
- `BODY-024`：调用子模块 `run()` 时，只允许定义 `子模块Traits::Input` 和 `子模块Traits::Output` 结构体变量，用于逐字段赋值和接收输出。
- `BODY-025`：子模块输入变量名必须使用 `子模块实例名_in`。
- `BODY-026`：子模块输出变量名必须使用 `子模块实例名_out`。
- `BODY-027`：子模块输入必须先声明再逐字段赋值。
- `BODY-028`：子模块输出必须先声明再传入 `run()`。
- `BODY-029`：子模块调用必须使用固定形式：

```cpp
sub_.node.run(node_in, node_out);
```

固定模板：子模块调用

```cpp
ChildModuleTraits::Input child_in;
child_in.ref = input.ref;
child_in.feedback = feedback0;

ChildModuleTraits::Output child_out;
sub_.child.run(child_in, child_out);
```

禁止写法：

```cpp
sub_.child.run({input.ref, feedback0}, child_out);
```

校验点：

- `BODY-073`：子模块输入变量必须使用 `子模块实例名_in`，输出变量必须使用 `子模块实例名_out`。
- `BODY-074`：子模块输入必须先声明再逐字段赋值。
- `BODY-075`：子模块输出必须先声明再传入 `run()`。
- `BODY-076`：子模块调用必须使用 `sub_.子模块名.run(子模块名_in, 子模块名_out)` 结构。

### 3.7 顺序计算与四则运算

- `BODY-030`：支持 `+`、`-`、`*`、`/` 四则运算。
- `BODY-031`：四则运算表达式必须先赋值给具名局部变量，再用于后续计算、输出或状态回写。
- `BODY-032`：涉及物理量或数学含义的四则运算语句必须在语句前写函数体语句注释。
- `BODY-033`：禁止在输出赋值或状态回写语句中嵌入复杂四则运算。
- `BODY-034`：禁止对同一局部中间变量二次赋值来表达连续计算。
- `BODY-035`：多步计算必须按执行顺序展开为多个具名局部变量。

禁止：

```cpp
Real speed = startSpeed;
speed = speed + acceleration * dt;
```

固定模板：顺序计算与四则运算

```cpp
Real speed0 = startSpeed;
Real speed1 = speed0 + acceleration * dt;
Real speed2 = std::min(speed1, maxSpeed);
```

校验点：

- `BODY-077`：四则运算表达式必须先赋值给具名局部变量。
- `BODY-078`：多步计算必须按执行顺序展开为多个具名局部变量。
- `BODY-079`：输出赋值和状态回写语句中不得嵌入复杂四则运算。
- `BODY-080`：连续计算不得通过同一局部变量二次赋值表达。

### 3.8 标准库函数

- `BODY-036`：标准库函数调用白名单来自 `docs/C++20预置组件.md` 中表格 `C++20 std 函数` 列；生成代码只允许调用白名单内的标准库函数。
- `BODY-037`：标准库函数调用结果必须赋值给具名局部变量。
- `BODY-038`：标准库函数调用语句必须能从变量名和注释中识别其物理、数学或控制含义。
- `BODY-039`：禁止使用 lambda、宏展开、链式调用或模板技巧隐藏建模语义。
- `BODY-098`：标准库函数调用的实参不得包含四则运算表达式；四则运算结果必须先赋值给具名局部变量，再作为标准库函数实参传入。
- `BODY-108`：白名单外 C++ 标准库函数不得出现在生成代码中；若原始代码使用白名单外标准库函数，必须改写为白名单函数、显式基础语句或在校验报告中标记为 `需确认`。

固定模板：标准库函数调用

```cpp
/**
 * @brief 将速度上限限制在允许范围内。
 */
Real speed2 = std::min(speed1, maxSpeed);

/**
 * @brief 计算横纵向距离平方和。
 */
Real lenSq0 = dxSq0 + dySq0;

/**
 * @brief 根据距离平方和计算欧氏距离。
 */
Real len0 = std::sqrt(lenSq0);

/**
 * @brief 计算间距原始差值。
 */
Real gapRaw0 = x1 - x0;

/**
 * @brief 计算间距绝对值。
 */
Real gap0 = std::fabs(gapRaw0);
```

禁止写法：

```cpp
output.speed = std::min(speed1, maxSpeed);
Real speed2 = filter(std::min(speed1, maxSpeed));
Real ratio0 = std::clamp(speed1, Real{0.0}, maxSpeed);
Real len0 = std::sqrt(dxSq0 + dySq0);
Real gap0 = std::fabs(x1 - x0);
```

校验点：

- `BODY-081`：标准库函数调用结果必须赋值给具名局部变量。
- `BODY-082`：标准库函数调用不得嵌入输出映射、状态回写或链式调用。
- `BODY-083`：标准库函数调用语句必须能从变量名和注释中识别语义。
- `BODY-099`：标准库函数调用的每个实参不得包含 `+`、`-`、`*`、`/` 四则运算表达式。
- `BODY-109`：校验时必须从生成代码中提取所有 C++ 标准库函数调用，并逐一与 `docs/C++20预置组件.md` 的 `C++20 std 函数` 列比对；发现白名单外函数调用时必须判定为 `不通过` 或 `需确认`，不得仅以编译通过判定为通过。

### 3.9 条件语句

- `BODY-040`：支持 `if` 和 `if/else`。
- `BODY-041`：条件表达式必须直接引用已命名的输入、状态、参数或局部变量。
- `BODY-042`：产生后续值的条件语句必须写成 `if/else`，两个分支必须都给合流变量赋值。
- `BODY-043`：合流变量必须先声明，不得在声明时赋初值后又在分支内二次赋值。
- `BODY-044`：分支内只能写显式赋值、状态读写、输出映射或子模块调用；禁止在分支内定义结构体变量或类对象。
- `BODY-045`：分支合流后的值必须写入同一个具名变量或明确的状态、输出字段。
- `BODY-046`：禁止在条件表达式中执行赋值、状态更新或函数副作用调用。
- `BODY-047`：单独 `if` 只允许表达不参与后续合流的条件性状态回写、输出映射或子模块调用。

固定模板：条件合流

```cpp
Real steer0 = steer;
Real steer1;
if (steer0 > maxSteerRad) {
  steer1 = maxSteerRad;
} else {
  steer1 = steer0;
}
```

禁止写法：

```cpp
Real steer1 = steer0;
if (steer1 > maxSteerRad) {
  steer1 = maxSteerRad;
}
```

校验点：

- `BODY-084`：产生后续值的条件语句必须写成 `if/else`。
- `BODY-085`：合流变量必须先声明，不得声明时赋初值后再在分支内二次赋值。
- `BODY-086`：`if/else` 两个分支必须都给同一个合流变量赋值。
- `BODY-087`：条件表达式不得执行赋值、状态更新或函数副作用调用。

### 3.10 循环语句

- `BODY-048`：支持 `for` 和 `while`。
- `BODY-049`：循环变量、循环条件和步进表达式必须显式可读。
- `BODY-050`：循环体内每个临时变量必须在循环体内声明，并使用有业务含义的变量名。
- `BODY-051`：循环体内每轮迭代新建的临时变量必须在循环体内声明，不得把循环外临时变量复用为不同含义。
- `BODY-052`：跨迭代携带变量必须遵循固定三步模式：循环前初始化携带变量；循环体内计算 `Next` 变量；循环体末尾将 `Next` 回写到携带变量。
- `BODY-053`：循环体内如果通过条件语句更新携带变量，`Next` 变量必须先声明，再在 `if/else` 两个分支中分别赋值。
- `BODY-054`：`for` 循环的索引变量只用于索引和循环控制，不得承载业务含义。
- `BODY-055`：`while` 循环必须在循环体内显式更新循环条件依赖的携带变量，禁止隐藏在函数调用副作用中。
- `BODY-056`：循环内禁止隐藏状态写入；状态回写必须放在循环结束后，除非循环语义就是逐步更新状态。

固定模板：`for` 循环携带变量

```cpp
int nearestIndex0 = -1;
Real minDistSq0 = maxDistSq;

int nearestIndex1 = nearestIndex0;
Real minDistSq1 = minDistSq0;

for (int i = 0; i < trajSize; ++i) {
  Real dx0 = traj[i].x - stateX;
  Real dy0 = traj[i].y - stateY;
  Real distSq0 = dx0 * dx0 + dy0 * dy0;

  int nearestIndexNext;
  Real minDistSqNext;

  if (distSq0 < minDistSq1) {
    minDistSqNext = distSq0;
    nearestIndexNext = i;
  } else {
    minDistSqNext = minDistSq1;
    nearestIndexNext = nearestIndex1;
  }

  minDistSq1 = minDistSqNext;
  nearestIndex1 = nearestIndexNext;
}
```

固定模板：`while` 循环携带变量

```cpp
int count0 = 0;
Real sum0 = 0.0;

int count1 = count0;
Real sum1 = sum0;

while (count1 < sampleCount) {
  Real sample0 = samples[count1];
  Real sumNext = sum1 + sample0;
  int countNext = count1 + 1;

  sum1 = sumNext;
  count1 = countNext;
}
```

禁止写法：

```cpp
for (int i = 0; i < trajSize; ++i) {
  minDistSq = std::min(minDistSq, distSq);
}
```

校验点：

- `BODY-088`：跨迭代携带变量必须在循环前初始化。
- `BODY-089`：循环体内必须计算 `Next` 变量。
- `BODY-090`：循环体末尾必须将 `Next` 变量回写到携带变量。
- `BODY-091`：循环体内条件更新携带变量时，`Next` 变量必须先声明并在 `if/else` 两个分支中分别赋值。
- `BODY-092`：循环索引变量只用于索引和循环控制，不得承载业务含义。

### 3.11 状态读写和输出

- `BODY-057`：跨周期状态读取必须显式写出。
- `BODY-058`：需要在本周期固定的反馈值，必须先锁存到局部常量。
- `BODY-059`：函数模块只能直接更新自己的 `state_`。
- `BODY-060`：包含子模块实例的函数模块不得直接改写子模块内部状态。
- `BODY-061`：全局状态读写必须通过 `GlobalContext.hpp` 中定义的 `GlobalStates` 表达，并显式写成 `global::states.xxx`。
- `BODY-062`：全局参数读取必须通过 `GlobalContext.hpp` 中定义的 `GlobalParams` 表达，并显式写成 `global::params.xxx`。
- `BODY-063`：状态回写必须显式写成 `state_.field = value` 或 `global::states.field = value`。
- `BODY-064`：输出映射必须显式写成 `output.field = value`。
- `BODY-065`：状态回写和输出映射必须放在相关计算完成后。
- `BODY-066`：禁止将状态回写、输出映射和复杂计算混写在同一个表达式中。
- `BODY-067`：禁止使用指针形式状态回写。
- `BODY-068`：禁止用普通函数 `return value` 表达模块输出；模块输出必须写入 `output.field`。

固定模板：状态读写和输出

```cpp
const auto feedback = global::states.feedback;
global::states.feedback.lonVelFb = vehicle_out.lonVel;

state_.integral = integral2;
output.u = output0;
```

禁止写法：

```cpp
output.u = std::min(state_.integral + error0 * dt0, maxIntegral);
return output0;
```

校验点：

- `BODY-093`：状态读取必须显式写出；需要锁存的反馈值必须先写入局部常量。
- `BODY-094`：状态回写必须显式写成 `state_.field = value` 或 `global::states.field = value`。
- `BODY-095`：输出映射必须显式写成 `output.field = value`。
- `BODY-096`：状态回写和输出映射不得与复杂计算混写。
- `BODY-097`：模块输出不得通过普通函数返回值表达。

### 3.12 注释要求

函数体中以下语句必须写注释：

- `CMT-027`：物理量计算。
- `CMT-028`：数学公式计算。
- `CMT-029`：控制算法关键步骤。
- `CMT-030`：状态更新。
- `CMT-031`：全局状态读写。
- `CMT-032`：子模块调用前的输入含义说明。
- `CMT-033`：顶层输出含义说明。

固定模板：函数体语句注释

```cpp
/**
 * @brief 误差变化率，离散近似 de/dt=(e(k)-e(k-1))/Ts。
 */
const Real de = (e - state_.ePrev) / param_.pidParam.ts;
```

禁止写法：

```cpp
// 计算 de
const Real de = (e - state_.ePrev) / param_.pidParam.ts;
```

校验点：

- `CMT-034`：物理量、数学公式、控制算法、状态更新、全局状态读写、子模块输入和顶层输出语句必须写函数体语句注释。
- `CMT-035`：函数体语句注释必须使用 `@brief`。
- `CMT-036`：函数体语句注释必须说明语义，禁止只复述代码。
