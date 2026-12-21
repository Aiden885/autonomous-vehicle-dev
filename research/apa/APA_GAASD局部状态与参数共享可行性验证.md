# APA：GAASD 局部状态与局部参数共享可行性验证报告（基于 `2.26.12.21` 复测）

**验证日期**：2026-12-21  
**主验证工具链**：`gaasd_code_tools_build_2.26.12.21`（构建于 `2026-12-21 14:21:06`）  
**验证性质**：独立最小验证工程（未修改现有 APA 45 组件工程、`native1112/vendor/apa/apa/`、GAASD 安装目录/数据库、ACC/LKS 工程或历史交付 ZIP）  
**归档目录**：
- **`2.26.12.21` 主验证归档**：[v2_26_12_21](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/)
- **`execute-block` 根因排查与 45 组件隔离验证归档**：[execute_block_investigation](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/)
- 历史 `2.26.11.3` / `1126` 对照归档：[apa_local_state_demo_20261221](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/)

---

## 0. 验证环境与工具指纹

| 工具 / 对象 | 路径 | 修改时间 / 大小 | SHA-256 |
|---|---|---|---|
| **`codescan-cpp` (`2.26.12.21`)** | `/home/aiden/gaasd_versions/gaasd-2.7.0.5/home/gaasd_server/codeTools/codescan-cpp` | 2026-12-21 14:21 / 83,533,496 B | `3b23be7a3a3bffb1c6843f47a09cdb65ed110abf4a0162b81c6842d7b777481a` |
| **`gaas_codegen` (`2.26.12.21`)** | `/home/aiden/gaasd_versions/gaasd-2.7.0.5/home/gaasd_server/codeTools/gaas_codegen` | 2026-12-21 14:21 / 6,753,752 B | `884c91507ec12238735fa9ac2c8299780eaaa32e6eaf6b29369fd013aa0952f0` |
| 对照：`codescan-cpp` (`1126`) | `codescan-cpp-20261126-110656.tar.gz` | 2026-11-24 / 78,671,816 B | `3286258fd116c33131a6605fde341a34efef29d5ef0bae4c7a3009215dceac9c` |
| 对照：`codescan-cpp` (`2.26.11.3`) | `/home/aiden/gaasd_server/codeTools/codescan-cpp` | 2026-11-03 / 75,451,704 B | `af1e8694f07722fd702ac1a444a2527c14674a99174ce66ae8533fbb4888140e` |
| 对照：`gaas_codegen` (`2.26.11.3`) | `/home/aiden/gaasd_server/codeTools/gaas_codegen` | 2026-11-03 / 6,750,024 B | `a0a667d519bcae8e26be3ce9aaf878c1a9a041781b3591300a1244350e63c207` |
| 编译器 / 构建器 | `/usr/bin/clang++` `10.0.0-4ubuntu1` / `cmake 3.31.10` | Ubuntu 20.04 | 见 [tool_inventory_1221.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/tool_inventory_1221.txt) |
| 框架头文件 | `apa_mbd/common/include/FuncModule.hpp`（原样复制，`namespace apa`，C++20 `ModuleTraits`） | 未修改 | — |

---

## 1. 验证背景与三种方案架构图

当前 APA 45 组件版本中的 `ExecuteSafeTracking`（[ExecuteSafeTracking.hpp](file:///data/aiden/文档/Pro/APA/apa_mbd/ExecuteSafeTracking/include/mbd/ExecuteSafeTracking.hpp)）以原子元件形式独占 17 个状态字段（含结构体 `cachedInput`、`cachedOutput`、`nativeLongitudinal`）与 10 个参数字段，内部通过 `control::runPreparedControlFrame`（[ApaControlSupport.cpp](file:///data/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp)）完成“读状态 → 试算 → 安全判定/306 停滞保护 → 条件提交”的原子周期语义。

本轮复用同一套独立最小工程（[src/](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/src/)），在最新 **`gaasd_code_tools_build_2.26.12.21`** 下完整重跑方案 A、方案 B、方案 C 及自定义结构体状态实验（含 3 变体全量与隔离测试）。

```mermaid
flowchart LR
  subgraph A["方案 A（探针，违反 v3.9 隔离）"]
    direction LR
    AP["TrackingStateDemo<br/>持有 Param + State"] -->|"透传 state_/param_"| AC["CalculateTrackingTarget<br/>(无状态)"]
    AC -->|"candidateIndex / targetIndex"| AS["CheckTrackingSafety<br/>(无状态)"]
    AC -->|"多下游复用"| AP
    AS -->|"safetyPassed / commitAllowed"| AP
  end

  subgraph B["方案 B（目标方案：父组件算业务量）"]
    direction LR
    BP["TrackingStateDemo<br/>持有 Param + State<br/>计算 maxAllowed / trial"] -->|"真实业务量"| BC["CalculateTrackingTarget<br/>(无状态校验整定)"]
    BC -->|"candidateIndex / targetIndex / targetValid"| BS["CheckTrackingSafety<br/>(无状态安全检查)"]
    BP -->|"共享 maxAllowedIndex"| BS
    BS -->|"safetyPassed / commitAllowed"| BP
  end

  subgraph C["方案 C（对照：子模块独占 State/Param）"]
    direction LR
    CP["TrackingStateDemo<br/>(无 Param / 无 State)"] --> CS["CheckTrackingSafety<br/>(无状态，仅看外部输入)"]
    CS -->|"safetyPassed / commitAllowed"| CC["CalculateTrackingTarget<br/>持有 Param + State<br/>试算并原子提交"]
    CC --> CP
  end
```

---

## 2. 核心源码与模块接口

三套标量方案对外的父组件 `TrackingStateDemo` 接口完全一致（`Input`: `measuredIndex`, `emergencyStop`, `resetTask`；`Output`: `previousIndex`, `candidateIndex`, `targetIndex`, `safetyPassed`, `committedIndex`, `committedTargetIndex`），全部符合无 `#define` / `constexpr` / `?:` / `return` 及 `CTOR-034`。

| 方案 | 父组件 `Param`/`State` | 子模块 `Param`/`State` | 核心数据流 | 归档源码 |
|---|---|---|---|---|
| **方案 A** | `Param{3,2}`, `State{0,0}` | 均空 `{}` | 父直接读 `state_`/`param_` 传给 `targetCalc`；`candidateIndex0`/`targetIndex0` 分发至 `safetyCheck`、合流及 `output`；末尾写回 `state_` | [scheme_a](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/src/scheme_a/) |
| **方案 B** | 同方案 A | 均空 `{}` | 父先读 `state_`/`param_` 算出业务量 `maxAllowedIndex0`、`trialCandidate0`、`trialTarget0`；仅传业务量给 `targetCalc`；`maxAllowedIndex0`（扇出 4）与 `candidateIndex0`/`targetIndex0`（扇出 3）共享给 `safetyCheck` 与合流；末尾写回 `state_` | [scheme_b](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/src/scheme_b/) |
| **方案 C** | 均空 `{}` | `CheckTrackingSafety` 空；`CalculateTrackingTarget` 独占 `Param{3,2}`、`State{0,0}` | `CheckTrackingSafety` 先仅基于 `(emergencyStop, resetTask)` 判定许可；`CalculateTrackingTarget` 再原子执行试算与状态提交；父仅转发 | [scheme_c](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/src/scheme_c/) |
| **结构体实验** | 均含 `Param{maxAdvance=3}`：<br/>1. `StructField`: `State{TrackingHistory history;}`（逐成员读写）<br/>2. `StructWhole`: `State{TrackingHistory history;}`（整体读写探针）<br/>3. `ScalarFlat`: 4 个展平标量 `State` | 均空 `{}` | 验证 `TrackingHistory{trackingIndex, projectedDistance, previousThrottle, trackingValid}` 按成员、整体、展平三种形态的扫描与反生成 | [scheme_struct](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/src/scheme_struct/) |

> **方案 C 的固有局限**：本 demo 中 `safetyPassed = !emergencyStop` 不依赖试算结果，因此 `CheckTrackingSafety` 可前置；但在真实 APA `ExecuteSafeTracking` 中，`306` 停滞保护、转向/速度限幅与投影提交强依赖本周期试算结果，无法按方案 C 直接拆分而不引入反向循环或 1 帧延迟。

---

## 3. FuncModule v3.9 规范符合性分析

| 条款 | 要求 | 方案 A | 方案 B | 方案 C | `StructField` / `StructWhole` / `ScalarFlat` |
|---|---|---|---|---|---|
| **Param/State 运行期隔离**（v3.9 L347–351） | 禁传父 `param_`/`state_` 或等价值至子 `Input` | **违规** | **合规** | **合规** | 均合规 |
| **CTOR-034**（v3.9 L317–345） | 显式构造 `Sub{...}` 并展开至叶子字面值 | 合规 | 合规 | 合规 | 合规 |
| **BODY-022**（`C++代码规范.md:802`） | 复合组件 `run()` 禁非端口局部结构体变量 | 合规 | 合规 | 合规 | `StructField`/`ScalarFlat` 合规；**`StructWhole` 违规** |
| **BODY-104**（v3.9 L531） | 禁三目 `?:`，改用显式 `if/else` | 合规 | 合规 | 合规 | 合规 |
| **v3.8 禁 `return`**（v3.9 L14/L430） | `@type component` 禁任何 `return` | 合规 | 合规 | 合规 | 合规 |
| **BODY-036**（v3.9 L24） | 数值字面量禁类型后缀 | 合规 | 合规 | 合规 | 合规 |

> **方案 C 副作用**：父 `demo.resetState()` **不会复位子模块状态**（原码实测 `prev=3 cIdx=3`），必须调用 `demo.getSub().targetCalc.resetState()`（反生成框架中为 `mutableSub()`）。

---

## 4. `2.26.12.21` 实测结果（源码 → 扫描 → 反生成 → 回放）

### 4.1 原始 C++ 源码编译与断言测试

Clang 10 Release（`-std=c++2a -Wall -Wextra`）编译 4 个工程均 **0 告警 / 0 错误**，断言全绿（9 帧规定序列、1000 帧推进、连续急停、`resetTask+emergencyStop`、双实例零串扰、非默认 `Param`、`resetState()`、负索引 `-5` 及结构体 7 帧序列）：
- `scheme_a` / `scheme_b` / `scheme_c` / `scheme_struct`：`ALL ASSERTIONS PASSED`（日志见 [v2_26_12_21/test_logs/](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/test_logs/)）。

### 4.2 `codescan-cpp 2.26.12.21` 扫描（14 组，`--no-cache --diagnostic-format legacy`）

见 [json_audit_1221.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/scan/json_audit_1221.txt)：

| 目标 | 模式 | `RC` | JSON 数 | 父组件关键节点（`P/S/rS/wS/rP/cond/mrg/ex`） | 输出连线 | 悬空 | `rS` 的 `dataType` | 变量流摘要 |
|---|---|---:|---:|---|---:|---:|---|---|
| `scheme_a` | `auto` / `off` | **0** / **0** | 6 / 6 | `2/2/2/2/2/2/2/3` | `6/6` | 0 | `['Integer']` | `auto`: `enhanced=0, unenhanced=3, failed=0` |
| `scheme_b` | `auto` / `off` | **0** / **0** | 10 / 10 | `2/2/2/2/2/4/4/7` | `6/6` | 0 | `['Integer']` | `auto`: `enhanced=0, unenhanced=3, failed=0` |
| `scheme_c` | `auto` / `off` | **0** / **0** | 3 / 3 | `0/0/0/0/0/0/0/0` | `6/6` | 0 | `[]` | `auto`: `enhanced=0, unenhanced=3, failed=0` |
| `scheme_struct`（整包） | `auto` / `off` | **3** / **3** | 18 / 18 | 跳过失败的 `StructWhole` 继续产出其余 4 组件 | 各 `5/5` | 0 | `ScalarFlat`: 准确；`StructField`: `['TrackingHistory']` | 新增默认 `--keep-going` |
| `iso_StructField` | `auto` / `off` | **0** / **0** | 9 / 9 | `1/1/4/4/1/4/6/7` | `5/5` | 0 | **`['TrackingHistory']`**（误标外层） | `enhanced=0, unenhanced=2, failed=0` |
| `iso_StructWhole` | `auto` / `off` | **3** / **3** | 1 / 1 | 失败：`VF-MAPPING: merge lacks uncovered-path fallback` | — | — | — | `failed` |
| `iso_ScalarFlat` | `auto` / `off` | **0** / **0** | 9 / 9 | `1/4/4/4/1/4/6/7` | `5/5` | 0 | `['Boolean', 'Integer', 'double']` | `enhanced=0, unenhanced=2, failed=0` |

> 所有成功扫描均**无悬空节点、无代数环告警**。`2.26.12.21` 的 `auto` 与 `off` 在以上所有案例中产出的图结构完全一致。

### 4.3 `gaas_codegen 2.26.12.21` 反生成、编译与逐帧回放（12 组全 `RC=0, fail_summary=0`）

原始生成目录直接编译仍因缺失 `GlobalContext.hpp` / `GlobalContextTypes.hpp` / `base_types.hpp`（且命名空间被改为 `control`）失败；提供只读外部头桩（**零修改任何生成文件**）后结果如下：

| 目标（`auto` 与 `off` 结果一致） | 反生成 `RC` / `.cpp` 数 | 外部头桩编译 | `-Wuninitialized` 警告数 | 逐帧回放 | 关键观察 |
|---|---|---|---|---|---|
| `scheme_a` | `0` / `3/3` | **通过** | 2（`committedIndex0`, `committedTarget0`） | **失败**（帧 1：`cand=1,tgt=3,cIdx=0,cTgt=0`） | `state_` 写回顺序已修正；**但 `if / else if / else` 分支体全为空** |
| `scheme_b` | `0` / `3/3` | **通过** | 4（`committedIndex0`, `committedTarget0`, `trialCandidate0`, `clampedMeasured0`） | **失败**（帧 1：`cand=0,tgt=0,cIdx=0,cTgt=0`） | 拓扑顺序与 `state_` 写回顺序已修正；**但 3 处 `if / else` 分支体全为空** |
| **`scheme_c`** | **`0` / `3/3`** | **通过** | **0** | **`GENERATED_REPLAY_PASS`** | **唯一 0 告警 + 逐帧完全一致方案；子 `.hpp` 默认值已保留** |
| `iso_StructField` | `0` / `2/2` | **通过** | 6 | **失败**（步 1：`0,0,0,0,0`） | 不再报“结构体与非结构体不能直接赋值”；**但 `if / else` 分支体全为空** |
| `iso_ScalarFlat` | `0` / `2/2` | **通过** | 6 | **失败**（步 1：`0,0,0,0,0`） | 不再报未声明 `temp*`；**但 `if / else` 分支体全为空** |

---

## 5. **`2.26.12.21` 相对 `2.26.11.3` / `1126` 的版本演进对比**

| 缺陷编号 | 缺陷现象 | `2.26.11.3` / `1126` | **`2.26.12.21` 最新实测** |
|---|---|---|---|
| **BUG-1** | `write-local-state` 提前至 `if/else` 与子模块调用前 | 存在 | **已修复**（均位于 `run()` 末尾，在 `if/else` 后） |
| **BUG-2** | `output.<localVar> = input.<localVar>` 错引端口（`1126` 混用 `2.26.11.3`） | 存在 | **已修复**（同批 `12.21` 配套消除） |
| **BUG-3** | `scheme_b` 中 `trialTarget0`/`isForward0`/`sub_.targetCalc.run()` 排在 `if/else` 前 | 存在 | **已修复**（`if (withinMax0) → isForward0 → if (isForward0) → trialTarget0 → targetCalc → safetyCheck → if (resetTask) → state_ → output` 顺序完全正确） |
| **BUG-4** | `StructField` 反生成报错 / `ScalarFlat` 报 `temp*` 未声明 / `StructWhole` 扫描失败 | 全部存在 | **部分修复**：`StructField` 与 `ScalarFlat` 反生成不再报错且可编译；`StructField` 的 `rS` `dataType` 仍误标 `"TrackingHistory"`；`StructWhole` 扫描仍报 `merge lacks uncovered-path fallback`（但新增 `--keep-going` `RC=3`） |
| **BUG-5** | `scheme_c` 子模块 `.hpp` 丢失 `Param`/`State` 字段默认值 | 存在 | **已修复**（实测 `Integer maxAdvance = 3; Integer lookaheadCount = 2; Integer currentIndex = 0; Integer lastTargetIndex = 0;`） |
| **BUG-6** | 生成目录缺失 `GlobalContext.hpp` / `GlobalContextTypes.hpp` / `base_types.hpp`，命名空间强改 `control` | 存在 | **未修复**（`codeTools/public/` 已随包提供 `FuncModule.hpp`、`GlobalContext.hpp`、`GlobalContext.cpp`，但仍缺失 `GlobalContextTypes.hpp` 与 `base_types.hpp`） |
| **BUG-7（原以为空分支，已定位根因）** | **跨工具 `execute-block` 文件命名契约不匹配**：`codescan-cpp` 输出 `<Parent>_execute_<full-uuid>.json`（且 `instanceId` 为空），`gaas_codegen` 的 `find_execute_block_json_path()` 仅按 `execute_<originId[:8]>.json` 与 `execute.json` 查找 | 未表现为全空 | **已定位并验证**：直跑原生扫描产物时 `if/else` 全空；**0 字节改动 JSON 内容、仅补齐 `execute_<8hex>.json` 别名后**，`scheme_a`/`scheme_b` 全通（0 告警 + 逐帧一致），APA 45 组件 20/20 分支块全部恢复 |
| **BUG-8（M6 解封后新暴露）** | 内联 `execute-block` 未将直连父端口/子输出的输入端口映射回 `input.*` / `<sub_out>.*`，直接输出裸标识符 | 被 BUG-7 掩盖 | **影响 `iso_StructField` 与 `iso_ScalarFlat`**（报 5 个未声明标识符 `measuredIndex`、`nextIndex`、`nextDistance`、`nextThrottle`、`nextValid`）；APA 正式 45 组件因遵循 v3.9 先绑局部变量，13 个复合组件均为 `0` 个缺失 |
| **BUG-9（APA 45 隔离实测新发现）** | `gaas_codegen` 将父组件内多个同 `name`（不同 `instanceId`）的中间变量节点折叠成单个局部变量并相互覆盖 | 未检出 | **严重影响 APA 正式工程反生成**（实测 `ApaPlanning`、`GenerateCandidates`、`GenerateGeometry` 均出现实值覆盖） |

---

## 6. 专项排查：`find_execute_block_json_path()` 根因、M6 复验与 APA 45 组件影响

### 6.1 M1–M7 诊断矩阵（`scheme_b/1221_auto`）

通过 `strace` 与受控参数/布局矩阵（[matrix_summary.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/matrix/matrix_summary.txt)、[m2_strace_excerpt.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/matrix/m2_strace_excerpt.txt)）证实：

| 用例 | 调用 / 布局配置 | `RC` | 入队 JSON | 非组件文件 | `find_err` | `hit/miss` | 分支体非空 |
|---|---|---:|---:|---|---:|---:|---|
| M1 | `--input-dir <scan>/out --scan-path <scan>/out` | 0 | 14 | `summary.json` 等 4 个 | 14 | 0/7 | `0/4` |
| M2 | `--input-dir <scan>/out/component --scan-path <scan>/out` | 0 | 10 | 无 | 14 | 0/7 | `0/4` |
| M3 | M2 + `--main-canvas TrackingStateDemo` | 0 | 10 | 无 | 14 | 0/7 | `0/4` |
| M4 | M2 + `--is-integration true --is-oscilloscope false` | 0 | 10 | 无 | 14 | 0/7 | `0/4` |
| M5 | 原文件名，但从父 JSON 回填 `instanceId` | 0 | 10 | 无 | 14 | 0/7 | `0/4` |
| **M6** | **`component/` 补齐 `execute_<originId[:8]>.json`（0 字节改内容）** | **0** | 17 | 无 | **0** | **7/0** | **`4/4`** |
| **M7** | `--input-dir` 仅放 3 组件 JSON，`execute_<8hex>.json` 仅放 `--scan-path/component` | **0** | 3 | 无 | **0** | **7/0** | **`4/4`** |

**根因已闭环证实**：
- `codescan-cpp 2.26.12.21` 写出的文件名为 `TrackingStateDemo_execute_<full-uuid>.json`（JSON 内 `"instanceId": ""`）。
- `M2` 的 `strace` 显示：队列扫描阶段确实以 `O_RDONLY` 打开过 7 个 `TrackingStateDemo_execute_<full-uuid>.json`（仅作“跳过独立代码生成”）；随后 `find_execute_block_json_path()` 实际以 `stat()` 探测的是 **`execute_<originId[:8]>.json`**（如 `execute_f831516d.json`）与 **`execute.json`**，全部返回 `ENOENT`。
- **调用参数假设结论**：将 `--input-dir` 改为 `<scan>/component`（M2）确能阻止 `designDoc/summary.json`、`diagnostics/*.json` 入队，但**单独修改 CLI 参数（M2/M3/M4）或补填 `instanceId`（M5）均不能修复子图查找失败**；M7 进一步证实 `find_execute_block_json_path()` 会检索 `--scan-path/component`。

### 6.2 M6（补齐 `execute_<8hex>.json` 别名，零修改生成代码）复验结果

使用官方 `codeTools/public/GlobalContext.{hpp,cpp}` 配合外部最小桩（仅补齐缺失的 `GlobalContextTypes.hpp` 与 `base_types.hpp`），`1221_auto` 与 `1221_off` 共 10 组结果完全一致（[schemes_m6_summary.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/schemes_m6/schemes_m6_summary.txt)）：

| 方案（`auto` / `off` 一致） | 别名数 | `find_err` | `hit/miss` | 编译警告（含 `-Wuninitialized`） | 基础回放 | 扩展测试（非默认参数 / `resetState()`） |
|---|---:|---:|---:|---:|---|---|
| **`scheme_b`** | **7** | **0** | **7/0** | **0（0）** | **`GENERATED_REPLAY_PASS`** | **`EXT_AB_PASS`**（`maxAdvance=1, lookaheadCount=4` 与父 `resetState()` 全通过） |
| **`scheme_a`** | **3** | **0** | **3/0** | **0（0）** | **`GENERATED_REPLAY_PASS`** | **`EXT_AB_PASS`** |
| **`scheme_c`** | 0 | 0 | 0/0 | **0（0）** | **`GENERATED_REPLAY_PASS`** | `EXT_C_PASS`（确认父 `resetState()` 不清子状态，`prev=3 cand=5 cIdx=5`；输入 `resetTask=true` 可清零） |
| `iso_StructField` | 7 | 0 | 7/0 | 编译失败（5 error） | 未运行 | **`BUG-8`**：`measuredIndex`、`nextThrottle`、`nextValid`、`nextIndex`、`nextDistance` 未声明 |
| `iso_ScalarFlat` | 7 | 0 | 7/0 | 编译失败（5 error） | 未运行 | **`BUG-8`**：同上 5 个未声明裸标识符 |

> **`BUG-8` 根因**：`TrackingStateStructField` 与 `TrackingStateScalarFlat` 中 `input.measuredIndex` 与 `historyStep_out.next*` 未先赋给局部变量就直接连入 `execute-block`；内联展开时 `gaas_codegen` 直接输出了 `execute-block` 内部端口名（如 `clampedIdx0 = measuredIndex;`、`outIdx0 = nextIndex;`），未按父图连线还原为 `input.measuredIndex` 与 `historyStep_out.nextIndex`。`scheme_b` 因事先绑定了同名局部变量而未触发。

### 6.3 正式 45 组件 APA 工程隔离扫描与反生成验证（`2.26.12.21`）

在 `/tmp` 中用 Clang 10 导出并过滤 45 条 MBD 编译命令（`APA_BUILD_NATIVE_BRIDGE=OFF`），分别运行 `codescan-cpp 2.26.12.21` `off` 与 `auto`（[apa45_audit.txt](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/apa45/apa45_audit.txt)）：

- **扫描结果**（`off` 与 `auto` 均为 `RC=3`）：**45/45 MBD 模块通过**（`0` 条 `/src/mbd/` `E-CODESCAN` 错误，45/45 PDF，13 个复合组件 **81/81** 输出全部接通，共 65 个组件 JSON = 45 组件 + 20 个 `*_execute_*.json`，**0 处 8 位前缀冲突**）。`RC=3` 系传入 `--project-root` 后额外扫描了非 MBD 文件（唯一 `failed` 模块为 `apa::runtime::ApaRuntimeHost`，测试文件缺头）。`auto` 模式下 45 个 MBD 组件全部为 `enhanced=0 unenhanced=1 failed=0`。
- **反生成对比**（`scan_off` 与 `scan_auto` 下 13 个复合组件 `.cpp` 完全零差异）：

| 复合组件 | 原生 M2（`find_err=40, miss=20`）非空块/总块 | 补别名 M6（`find_err=0, hit=20`）非空块/总块 | `BUG-8` 缺失裸标识符 |
|---|---|---|---|
| `ApaPlanning` | `0/4` | **`4/4`** | `[]` |
| `EvaluateCandidates` | `0/6` | **`6/6`** | `[]` |
| `GenerateCandidates` | `0/2` | **`2/2`** | `[]` |
| `PreparePlanningScene` | `0/4` | **`4/4`** | `[]` |
| `ResolvePlanningRequest` | `0/4` | **`4/4`** | `[]` |

- **额外发现 `BUG-9`（比 `BUG-7` 更隐蔽的 APA 45 反生成错误）**：即使在 M6 下 20/20 分支块全部恢复，检查 13 个复合组件 `.cpp`（[m2_vs_m6_cpp/](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/apa45/m2_vs_m6_cpp/)）发现 `gaas_codegen` 把父组件内多个同 `name`（但不同 `instanceId`）的中间变量节点折叠为同一局部变量名并覆盖：
  - **`GenerateGeometry.cpp`**：JSON 中明明有 4 个独立变量节点（`vhPlanner_in_enabled_19`、`dthPlanner_in_enabled_20`、`htPlanner_in_enabled_21`、`vtPlanner_in_enabled_22`，连线完全正确），但反生成代码全部塌缩为 `Boolean enabled;`：`enabled = vtEnabled0; enabled = htEnabled0; enabled = dthEnabled0; enabled = vhEnabled0;`，导致 **4 个子规划器全收到 `vhEnabled0`**。
  - **`ApaPlanning.cpp`**：`generateCandidates_in.enabled` 收到被覆盖后的 `buildEnabled0`（源码为 `generateEnabled0`），`selectOutput_in.enabled` 收到 `evalEnabled0`（源码为 `input.enabled`）。
  - **`GenerateCandidates.cpp`**：`selectResult_in.enabled` 收到 `searchEnabled0`（源码为 `input.enabled`）。

### 6.4 原始 JSON 与生成代码证据摘要

1. **扫描器 `execute-block` JSON 连线完整**（[scheme_a/1221_auto](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/scan/scheme_a/1221_auto/out/component/)）：`resetTask` / `commitAllowed0` / `else` 均含完整 `const/input -> output` 连线。
2. **M6 后 `scheme_b` 的 `TrackingStateDemo.cpp` 完整正确**（[scheme_b/1221_auto](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/schemes_m6/scheme_b/1221_auto/generated/TrackingStateDemo/TrackingStateDemo.cpp)）：3 组 `if / else if / else` 分支体全部正确填充，末尾写回 `state_.currentIndex` 与 `state_.lastTargetIndex`，Clang 10 `-Wall -Wextra` **0 告警 / 0 错误**，全部逐帧与扩展断言通过。
3. **ACC/LKS 已有画布能力边界**（只读核查 [acc_lks_local_state_nodes.json](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/canvas_ref/acc_lks_local_state_nodes.json)）：`newaccpro4/data/cbdes.db` 实有 `read-local-state` × 4、`write-local-state` × 4、`read-local-param` × 9（扇出可达 2）；`lks2` 仅用 `read-global-param` × 15。GAASD GUI 导入并运行带 `if/merge + write-local-state` 的画布仍属**未验证**。

---

## 7. 对比总表（13 项必选指标，`2.26.12.21` 实测）

| 验证项目 | 方案A（直跑 M2 / 补别名 M6） | **方案B（直跑 M2 / 补别名 M6）** | 方案C |
|---|---|---|---|
| 符合v3.9规范 | 否（透传 `state_`/`param_`） | **是**（仅传真实业务计算量） | **是**（子模块独占 Param/State） |
| 原始源码编译 | 通过（0 告警/0 错误） | 通过（0 告警/0 错误） | 通过（0 告警/0 错误） |
| 原始源码功能测试 | 通过 | 通过 | 通过（但父 `resetState()` 不清子状态） |
| 默认扫描（`1221 auto`） | 通过（`RC=0`，回退未增强） | 通过（`RC=0`，回退未增强） | 通过（`RC=0`，回退未增强） |
| 兼容扫描（`1221 off`） | 通过（`RC=0`） | 通过（`RC=0`） | 通过（`RC=0`） |
| 状态读取正确 | 是（`operateKeys` 准确） | 是（`operateKeys` 准确） | 子模块内源码保持 |
| 状态回写正确 | 是（位置与逻辑均正确） | **是（位置与逻辑均正确）** | 子模块内原子写回正确 |
| 参数读取正确 | 是（但透传违规） | **是（非默认 `Param` 实测通过）** | **是（`12.21` 已保留子 `.hpp` 默认值）** |
| 多下游共享计算结果 | 是（扇出 `3`） | **是（扇出 `3–4`）** | 无需共享 |
| 条件状态提交 | M2 空分支 / **M6 正确** | M2 空分支 / **M6 正确** | 源码/反生成均正确（**仅限安全不依赖试算**） |
| 反生成编译* | M2 2 警告 / **M6 0 告警** | M2 4 警告 / **M6 0 告警** | **0 告警/0 错误** |
| 逐帧行为一致* | M2 失败 / **M6 通过** | M2 失败 / **M6 通过（含扩展用例）** | **通过（`GENERATED_REPLAY_PASS`）** |
| 推荐正式使用 | **否**（违背 v3.9） | **强烈保留 / 首选目标方案**（仅需平台修 `BUG-7`；落盘时还应规避 `BUG-8`/`BUG-9`） | **临时备选**（仅限安全独立于试算或原子内核封装） |

> `*` 均使用官方 `codeTools/public/GlobalContext.{hpp,cpp}` 并以外部桩补齐缺失的 `GlobalContextTypes.hpp` 与 `base_types.hpp`（零改动任何生成文件）。

---

## 8. 对 7 个最终问题的明确回答

1. **GAASD 是否能够利用局部状态实现统一状态管理？**  
   **能够。** 此前 `2.26.12.21` 的空分支现象并非局部状态功能故障，而是 `codescan-cpp` 与 `gaas_codegen` 之间的 `execute-block` 文件命名契约不匹配（`BUG-7`）；在零修改 JSON 内容与生成代码的前提下补齐 `execute_<8hex>.json` 别名后，标量局部状态方案已 100% 跑通。
2. **父组件能否持有自己的状态，并将业务计算结果提供给多个无状态子模块？**  
   **可以（已全链路实测通过）。** 方案 B 在 `auto`/`off` 双模式下均实现零告警编译、9 帧 + 1000 帧 + 急停/复位/双实例 + 非默认 `Param` + `resetState()` 全通过。
3. **是否可以实现“先试算、再安全检查、最后统一提交”？**  
   **可以（M6 实测闭环通过）。** `state_.currentIndex` 与 `state_.lastTargetIndex` 在 `run()` 末尾按 `resetTask -> commitAllowed0 -> prev` 条件统一提交，安全失败时不提前污染历史。
4. **局部状态是否能够用于解决 APA 控制模块拆分问题？**  
   **方案 B 路线完全可行，不应放弃，也不必急于切向方案 D。** 当前真正需要平台解决的是三个明确的**生成器通用缺陷**（`BUG-7` 命名不匹配、`BUG-8` 直连端口内联未映射、`BUG-9` 同名变量折叠覆盖），且 `BUG-7` 与 `BUG-9` **已直接影响当前正式 45 组件版本**。
5. **哪些状态应该由父组件持有，哪些应该由子组件持有？**  
   - **父组件适合持有**：跨阶段共享的标量/控制仲裁状态（展平标量，如 `currentTargetIndex`、`segmentStartIndex`、`lastSteerOutput`、`segmentStallElapsed`、`segmentStallTracking`、`clockInitialized`、`replayInvalid`、`liveSceneSeen`、`lastLiveSceneVersion`、`lastTypedNativeFrameId`）。
   - **子原子组件适合继续封装**：底层私有执行器状态（`nativeLongitudinal`）及大型缓存结构体（`cachedInput`、`cachedOutput`），避免触发 `StructWhole` 的 `VF-MAPPING` 与 `StructField` 的外层 `dataType` 误标。
6. **需要提交给平台开发团队确认/修复的缺陷清单（按优先级）**：
   1. **`BUG-7`（P0，影响全部含 `if/else` 的工程含 APA 45）**：`codescan-cpp` 产出 `<Parent>_execute_<full-uuid>.json`（`instanceId=""`），而 `gaas_codegen` 的 `find_execute_block_json_path()` 仅按 `execute_<originId[:8]>.json` 与 `execute.json` 查找（另请注意 8 位 UUID 截断在大型工程有碰撞风险，建议按完整 `originId` 匹配）。
   2. **`BUG-9`（P0，已直接影响正式 APA 45）**：`gaas_codegen` 将 `GenerateGeometry`、`ApaPlanning`、`GenerateCandidates` 等父组件中多个不同 `instanceId` 但同 `name`（如 `enabled`）的变量节点折叠为单个局部变量并相互覆盖。
   3. **`BUG-8`（P1，影响 `StructField`/`ScalarFlat`）**：`GetExecuteBlockInlineCode()` 内联直连父输入或子输出的 `execute-block` 时未替换成 `input.*` / `<sub_out>.*`。
   4. **`BUG-4` 残留（P1）**：`codescan-cpp` 将结构体成员 `read/write-local-state` 的 `dataType` 误标为外层 `"TrackingHistory"`；`StructWhole` 仍报 `merge lacks uncovered-path fallback`。
   5. **`BUG-6`（P2）**：`codeTools/public/` 缺失 `GlobalContextTypes.hpp` 与 `base_types.hpp`，且反生成命名空间强改 `control`。
   6. **GUI 验证**：确认 GAASD 界面导入并运行带 `if/merge + write-local-state` 画布的表现（仍属未验证）。
7. **推荐 `ExecuteSafeTracking` 采用什么结构拆分？**  
   - **明确保留方案 B 作为唯一目标架构**（暂不放弃，暂不转方案 D），先向平台提交 `BUG-7`、`BUG-9`、`BUG-8` 的最小复现包（[execute_block_investigation](file:///data/aiden/文档/Modularization/logs/apa_local_state_demo_20261221/v2_26_12_21/execute_block_investigation/)）。
   - 在平台修好 `BUG-7`/`BUG-9` 前，不急于改动当前 APA 45 正式源码；修复后可基于 **方案 B + 展平标量状态（且遵循“先绑局部变量再进 `if/else`”规避 `BUG-8`）**推进深化拆分。

---

## 9. 红线核查与清理

- `/home/aiden/文档/Pro/APA/apa_mbd`：`check_apa1112_baseline.py` 复核结果 `PASS`，未做任何修改。
- `newaccpro4/data/cbdes.db` 与 `lks2/data/cbdes.db`：仅只读查询，未修改。
- `/tmp/apa_local_state_1221` 与 `/tmp/apa_codegen_probe_1221` 均已清理；未执行 CARLA、未修改 APA 源码、未打包、未提交 Git、未推送 GitHub。
