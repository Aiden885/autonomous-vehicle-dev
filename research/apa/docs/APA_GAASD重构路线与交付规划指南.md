# APA GAASD 模块化重构与交付规划指南

本文档记录自动泊车（APA）系统在 GAASD 图形化平台下的架构拆解要求、设计演进方向及下一个交付版本的具体验收标准。

当前代码与未完成功能见 [APA 首期组件源码提交状态](APA_首期扫描提交状态_20261124.md)。

## 交互演示

[APA 泊车几何规划演示](demos/apa_planning_visualizer.html) 可直接用浏览器离线打开，包含垂直倒车、平行侧方、斜列倒车和车头泊入。此页面用于讲解原理，不运行原生规划器。

---

## 一、 总体目标与交付定位

1. **核心任务**：将 `apa_1112.zip` 与 `carla_bridge_1112.zip` 支撑的量产级 APA 算法体系，自上而下重构成适配 GAASD 图形化建模平台（遵循 `FuncModule v3.8` 规范）的层级化、组件化架构。
2. **交付定位**：面向平台工具链团队（文彬团队），提供首期**“可拖拉拽、可扫描解析、可闭环执行”**的工程版本，验证 GAASD 平台对复合嵌套组件与重型单体算法组件的扫描生成能力。
3. **核心原则**：
   - **放弃从底层搭建通用库的路线**：不等待底层细粒度共用模块库（类 ACC 路线），优先自顶向下切分业务流水线；
   - **首期仅聚焦规划纵向贯通（Vertical Slice）**：仅对 `Planning` 模块进行 2~3 级深度展开，其余模块暂不展开；
   - **单体模块全量功能封装（严禁空壳桩代码）**：暂不展开的模块必须封装 100% 完整的业务可执行代码，确保整个系统在第一天就具备端到端真实闭环运行能力。

---

## 二、 架构拆解要求（需要修改什么）

### 1. 顶层一级模块划分与单体封装策略
顶层架构统一划分为 **5 个一级核心模块**。除 `ApaPlanning` 细化展开外，其余 4 个模块在画布上呈现为不可双击下钻的单体原子组件（`@type atomic`），内部封装全量 C/C++ 实现：

```text
Main｜主执行入口
├─ 1. ValidateInput｜输入校验       --> [单体原子组件，首期不展开，代码全量封装]
├─ 2. ApaDecision｜任务与恢复决策    --> [单体原子组件，首期不展开，代码全量封装]
├─ 3. ApaPlanning｜异步路径规划     --> ★【首期核心，唯一允许双击展开三级的模块】
├─ 4. ApaControl｜安全运动执行      --> [单体原子组件，首期不展开，代码全量封装]
└─ 5. PublishOutput｜发布输出       --> [单体原子组件，首期不展开，代码全量封装]
```

#### 4 个暂不展开单体组件的代码封装范围：
- **`ValidateInput`**：封装 `apa_input_contract.cpp` 与 `ApaModule.cc`，包含高频底盘反馈、时钟单调性、动态多边形场景校验，以及低频任务车位几何、凸性、目标姿态与配置指纹的完整校验及错误锁存。
- **`ApaDecision`**：封装 `ApaRecoveryDecision.cpp`、`apa_recovery_context.cpp` 与主状态机，包含新任务识别、会话保持、停稳核验（Standstill）、恢复风险评估、恢复动作决策（Hold/Observe/Wait/Plan/Fail）及规划结果接纳复核。
- **`ApaControl`**：封装 `apa_tracking_execution.cpp`、`apaMocoParkingControl.c`、`CheckOnlineSafety` 与 `apaMocoActuate.c`，包含差分运动估计、两阶段跟踪（试算探距+正式更新）、速度包络规划、横纵向闭环控制、在线制动扫掠预测及踏板/挡位执行器生成。
- **`PublishOutput`**：封装状态汇总、路径点列提取、诊断输出及外部 Protobuf 协议映射。

---

### 2. `ApaPlanning`（规划模块）的三级精细展开
首期唯一展开的模块，展示多层级复合嵌套组件（`@type block / composite`）能力，下拆为约 15 个子模块：

```text
ApaPlanning｜异步路径规划
├─ PreparePlanningScene｜准备规划场景 (Level 2)
│  ├─ InitializeScene｜初始化快照场景 (Level 3)
│  └─ CheckSnapshotStart｜检查快照起点 (Level 3: 区分实体接触、起点净距不足与可继续求解)
│
├─ ResolvePlanningRequest｜解析规划请求 (Level 2)
│  ├─ ValidateSlotGeometry｜检查车位几何 (Level 3)
│  ├─ NormalizePlanningFrame｜统一规划坐标约定 (Level 3)
│  └─ BuildTargetConstraints｜构造目标约束 (Level 3)
│
├─ GenerateCandidates｜生成泊车候选 (Level 2)
│  ├─ GenerateGeometry｜生成几何候选 (Level 3)
│  │  ├─ VerticalTailIn｜垂直尾入 (对应底层 VT - 类型1)
│  │  ├─ ParallelParking｜平行泊入 (对应底层 HT - 类型2)
│  │  ├─ DiagonalParking｜斜列泊入 (对应底层 DTH_ED_VT - Bridge类型3)
│  │  ├─ VerticalHeadIn｜垂直头入 (对应底层 VH - Bridge类型4)
│  │  └─ DiscretizeParkingPath｜离散泊车路径 (几何曲线离散点列采样装配)
│  │
│  ├─ SearchParkingRoute｜搜索泊车路线 (Level 3: 混合 A* 扩展与 Reeds-Shepp 连接)
│  │  ├─ InitializeSearchRoots｜初始化搜索根
│  │  ├─ ExpandVehicleMotions｜扩展车辆运动
│  │  ├─ ConnectReedsSheppPath｜里德斯谢普连接
│  │  └─ ReconstructSearchPath｜恢复执行路线
│  │
│  └─ ParkingExit｜泊出规划 (Level 3)
│
├─ EvaluateCandidates｜筛选泊车候选 (Level 2)
│  ├─ CheckPathStructure｜检查路径结构 (Level 3)
│  ├─ CheckCandidateSweep｜检查候选扫掠 (Level 3)
│  ├─ CompareCandidateQuality｜比较候选质量 (Level 3)
│  ├─ PreviewCandidate｜预演候选执行 (Level 3: 独立名义车辆与执行器预演)
│  └─ RefineCandidate｜优化候选路径 (Level 3)
│
├─ ClearanceRecoveryPlan｜净距恢复规划 (Level 2: 有界恢复前缀生成)
└─ BuildPlanResult｜组织规划结果 (Level 2)
```

---

### 3. 关键机理纠偏与规范约束（技术红线）
1. **严格参数标定**：净距恢复前缀执行参数严格按 `apaTrackingPolicy.h` 标定：**限速 `0.15 m/s`**、**最长超时 `15.0 s`**，超出前缀长度时动态复原正常安全裕量。
2. **控制状态单向推进**：跟踪执行必须遵循“试算名义响应 $\rightarrow$ 约束运动距离 $\rightarrow$ 正式单步更新”逻辑，真实跟踪状态每周期仅推进一次，禁止重复积分。
3. **执行器多速率与同帧幂等**：区分跟踪控制周期与物理反馈时间步 `cycle_time`；禁止同时间戳重放帧重复推进执行器动态状态（滤波/偏置/变化率）。
4. **外部契约严格冻结**：Carla Bridge 外部接口、JSON 协议、车位类型映射（1:垂直, 2:平行, 3:斜列/断头, 4:头入）保持原样不变。

---

## 三、 下一个交付版本需要完成到的情况（验收标准）

下一个交付版本（交付文彬团队用于平台扫描与验证）必须达到以下标准：

| 维度 | 交付验收指标与标准 | 达成判据 |
| :--- | :--- | :--- |
| **画布模块规模** | 整体呈现 **约 20 个可拖拽模块** | 包含 5 个顶层模块 + `Planning` 下约 15 个两级展开子模块，图面简洁、主次分明。 |
| **组件形态规格** | 复合组件与原子组件清晰区分 | - `Planning` 标记为复合组件（`Block / Composite`），包含下级 `Sub` 子模块；<br>- `ValidateInput`、`Decision`、`Control`、`Output` 标记为单体原子组件（`Atomic`）。 |
| **功能完备度** | **100% 具备端到端全量算法逻辑** | 4 个单体组件绝非空壳（Stub），内部打包全量 C/C++ 业务实现，整套系统逻辑闭环、可实际执行。 |
| **代码生成规范** | 严格符合 `FuncModule v3.8` 规范 | - 模块拥有正交五元结构（`Input/Output/Param/State/Sub`）；<br>- 字段以标量和固定长度一维 `std::array` 承载，无嵌套容器；<br>- 父模块不穿透读写子模块内部 State/Param。 |
| **平台扫描验证** | **GAASD 扫描工具链零错误通过** | - 无悬空端口（Floating Ports）；<br>- 元数据与 Traits 宏完整匹配；<br>- 成功生成可编译的组件库元数据与画布连线。 |
| **外部通信兼容** | 与 Carla Bridge 零适配成本对接 | 外部 ZMQ 通信节点、消息字段命名与车型配置指纹与现包 100% 保持二进制级兼容。 |

---

## 四、 后续演进阶段路线图（Roadmap）

- **Phase 1（组件源码交付，平台验证另行负责）**：
  - 聚焦 `ApaPlanning` 展开（准备/解析/生成/搜索/筛选，三级展开至垂直/平行等具体场景）；
  - 顶层其余 4 模块封装为全功能原子组件；
  - 交付约 20 个模块供文彬团队进行首轮工具链扫描与画布验证；
  - **最新实施文件与审核方案**：详见 [APA_GAASD首期架构改造方案与交付审核清单_20261120.md](../APA_GAASD首期架构改造方案与交付审核清单_20261120.md)；
  - **实现工程代码目录**：位于 [apa_mbd](../apa_mbd)，包含全部 28 个独立 C++20 模块、models/*.json 扫描蓝图、CMake 构建与闭环集成测试；
  - **11 月 23 日复验**：补齐故障锁存、任务隔离、同帧幂等、停稳换挡、规划失败与控制事件回传；`ApaPlanning` 已接入原生几何与搜索，`ApaControl` 可选择原生动态安全后端。独立 `apa1112_bridge` 用原版任务状态机、控制、规划进程和网络协议，与 MBD 组件入口分开。含 ZeroMQ 的离线回归覆盖原版 Bridge 接收检查。GAASD 扫描模型本轮不改，未跑 CARLA 或实车。构建方式和原版回归根因见 [APA 1112 接入说明](../apa_mbd/native1112/README.md)。
  - **11 月 25 日核对**：以 `QingMbdExample_1112` 核对 C++20 组件结构、接口规格和本地构建；GAASD 扫描及导入不在本组验证范围内。尚未完成的原版功能按上述源码提交状态单列。
- **Phase 2（控制解耦）**：
  - 吸收文彬团队扫描反馈，同步修正 Planning 相关规范；
  - 启动 `ApaControl` 的展开拆解：拆分为运动估计（`EstimateMotion`）、恢复前缀管理（`ManageRecoveryPrefix`）、受约束单步（试算/探距/正式更新）、在线安全检查与踏板执行器。
- **Phase 3（全量细拆与回归）**：
  - 展开 `ValidateInput`（高频时钟反馈 vs 低频车位几何）与 `ApaDecision`（状态机、停稳、恢复动作决策）；
  - 全系统完成深层图形化解耦，开展 CARLA 联合仿真闭环测试与物理泊车指标回归。
