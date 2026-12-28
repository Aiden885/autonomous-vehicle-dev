# APA 研究与 GAASD 架构

这里保存 APA 原版代码基线（1112）、GAASD 架构及当前 72 组件 MBD 源码（`apa_mbd/`）。

## 当前版本（2026-12-28）

- **72 组件（25 复合、47 元件）稳定基线 `noproto` 双包发布**：对齐 `FuncModule v3.11` 与 `LiveScene[512]` 高密度场景容量，严格保持模块单向调用第三方库（`THIRD_PARTY_REV_DEPS={}`、`REVERSE_REFS=[]`），固化为后续 **L3–L5 画布基础算子化拆分**前的稳定回归基线。
- **控制、安全与恢复闭环收口**：换向点制动锁存滞回（保持 `0.025 m` 进入门限）与高水位净进展 `306` 保护；常规与恢复路径统一透传真实任务目标；`apaMocoActuator.c` 清理为 1 single hunk（恢复全坡度超速制动、修复强减速不误阻断及滑行区负 `Bias` 单调收敛）；新增 `1.3°` 舒适停稳航向阈值与同挡未起步重规划 `correctiveLaunch` 修复；修复规格回放工具默认 `8 MiB` 栈溢出。
- **验证结果（基于解包双包、`12.28` 扫描与 CARLA 0.9.15 同二进制实测）**：独立 `lib/` `0` 告警；Clang 10 离线 CTest **`24/24 PASS`**、`72/72` 独立头文件 `FAIL_OR_WARN=0`；Docker GCC 9.4.0 CTest **`40/40 PASS`**、生产 `79 .so + 2 Worker`、`ELF_FAILS=0`、`LDD_ERRORS=0`、`MAX_GLIBC=GLIBC_2.29`、`MAX_GLIBCXX=GLIBCXX_3.4.26`、`THIRD_PARTY_REV_DEPS={}`；部署 Round-3 **`898/0`**；`12.28 codescan-cpp`（`auto` & `off`）**`72/72`**（`25` 复合、`47` 元件、`72/72` PDF 逐字节一致、`984` 连线 `0` 悬空 `0` 真实类型错配、`0 diff`）；1112 原始基线 **`331/331 PASS`**；CARLA 0.9.15 同二进制（`src=39984f6dae29`）**`10/10 PASS`、0 黄灯、0 碰撞**（Town04 5/5 + Town15 平路/微坡 3/3 + 动态障碍 `obs_transient_27`/`obs_blocked_27` 2/2）。
- **交付附件与已知边界**：[交付与验证](docs/APA_20261228交付与验证.md)含散列、两个 Worker 部署方式及已知专题边界（CARLA 低速动力学顿挫、`t15_ht_19` 4.42° 大坡专题、12.28 `gaas_codegen` `70/72` 与 `BUG-7/8/9`）。下载 [GitHub 预发布 `apa-mbd-20261228`](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261228)（`apa_mbd_20261228_noproto.zip` + `externalLib_20261228_noproto.zip`），请同批更新头文件、`externalLib/` 79 个 `.so` 与兄弟 `bin/` 下两个 Worker，勿与旧库混用。

## 阶段记录（2026-12-24）

- **51 组件（15 复合、36 元件）noproto 双包发布**：对齐 `apa3.zip` 完成严格单向头文件/CMake/`#include` 隔离（`common/CMakeLists.txt` + `lib/include/{ApaScalarTypes,ApaSupportTypes,ApaNativePlannerTypes}.hpp`，`ApaPlanningDiagnostics` 下沉至 `lib/include/`；`lib/` 与 `native1112/` 排除 `vendor/` 零反向引用 `common/include` 或 `apa::FuncModule`），消除 GAASD 函数级仿真重复定义风险。
- **静态扫掠与控制精修**：`ApaStaticSweep` 采用切角八边形包络（前 `0.38×0.24 m`、后 `0.24×0.22 m`）+ `0.04 m` 物理安全裕量，`verifySweptInterval()` 改为 **fail-closed 连续下界**；中间换向点（cusp）收紧为 `cuspStopDistance = 0.025 m`。
- **设计文档同步**：更新 `CheckCandidateSweep.pdf`（`safeClearanceThreshold = 0.04 m`，无 `0.15`）与 `BuildTargetConstraints.pdf`（补齐 `controlSteerLimitRad = 0.6598714414429312 rad`）。
- **验证结果（基于解包双包与 CARLA 0.9.15 冒烟）**：独立 `lib/` `0` 告警；Clang 10 离线 CTest **`24/24 PASS`**、`51/51` 独立头文件 `FAIL_OR_WARN=0`；Docker GCC 9.4.0 CTest **`40/40 PASS`**、生产 `58 .so + 2 Worker`、`ELF_FAILS=0`、5 个支撑/第三方 `.so` 全 `MBD_DEPS=[]`、`HAS_EVAL_DIRECT=False`、`MBD_DEPENDS_ON_HOST_LIBS=[]`；部署 Round-3 **`898/0`**；`1126 codescan-cpp` **`51/51`**（`51/51` PDF、`15` 复合组件 `83/83` 输出、`bad=0`）；1112 原始基线 **`331/331 PASS`**；CARLA 0.9.15 两场景轻量冒烟（双车紧致平行 `slot-906` 泊出 `7.815 cm / 0.758°` + 垂直 `slot-129` 链式泊入 `7.827 cm / 1.003°` 与泊出 `7.670 cm / 0.570°`）全部 `passed`、零碰撞、零 `302/305/306`。
- **交付附件**：下载 [GitHub 预发布 `apa-mbd-20261224`](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261224)（`apa_mbd_20261224_noproto.zip` + `externalLib_20261224_noproto.zip`），请同批更新头文件、`externalLib/` 58 个 `.so` 与兄弟 `bin/` 下两个 Worker，勿与旧库混用。

## 阶段记录（2026-12-23）

- **51 组件（15 复合、36 元件）**：完成 Phase 3（`PrepareControlFrame` 拆分 +2 叶子）与 Phase 5（`ExecuteSafeTracking` 方案 B 拆分 +4 叶子，见 [ExecuteSafeTracking 方案 B 拆分设计方案](APA_ExecuteSafeTracking_方案B拆分设计方案_20261221.md)）。
- **垂直泊出 `306` 清零**：`apa_parking_search.cpp` 末端回正直线段 + `ApaControlSupport.cpp` `terminalHeadingScale`，CARLA 0.9.15 正式 5+3 回归全部通过（`27/129/34` 泊出 `306: 1/1/1 -> 0/0/0`、`replans=[]`）。
- **单向依赖重构**：新增 `lib/include/ApaCandidateEvaluation.hpp`、`lib/src/ApaCandidateEvaluation.cpp` 与 `tests/test_dependency_direction.py`，消除全部支撑/原生 `.so` 对 51 个 MBD 组件的反向 `DT_NEEDED`。
- **水平车位（HT）泊出 P0 约束对齐修复**：在 `native1112/patches/module_lib/apa_parking_search.cpp` 中对齐车位 3 条非入口边硬约束，18 组离线泊出 **16/16 有效通过 + 2/2 受阻安全拒绝（`err=31`）**；维持 4 份批准补丁，原始 `native1112/vendor/apa/apa/` 保持 331/331 零差异。
- **验证结果**：Docker GCC 9.4.0 CTest **`40/40 PASS`**、Clang 10 离线 **`24/24 PASS`**、规格回放 **`100/100 PASS`**、Round-3 **`898/0`**、Python `unittest` **`55/55 OK`**、`1126 codescan-cpp` **`51/51`**（15 复合组件 **`83/83`** 输出接通）、`ELF_FAILS=0`。
- **说明**：当前 `master` 提交仅同步源码与文档，暂未附带新的 Release ZIP（既有 `apa-mbd-20261221-v3a` 保持不变）；待后续修改确认后再重新打包发布。

## 阶段记录（2026-12-21-v3a）

- 45 组件（13 复合、32 元件），合入 1112 路径离散化 `v3a` 补丁集（3 个覆盖文件，原始 `vendor` 保持 331/331 零差异）：原生 Docker GCC 9.4.0 CTest **`40/40 PASS`**、离线 Clang 10 **`24/24 PASS`**、Round-3 **`898/0`**。
- 同步 [GAASD 局部状态与参数共享可行性验证](APA_GAASD局部状态与参数共享可行性验证.md) 与 `gaas_codegen 2.26.12.21` 最小复现包 [GAASD_codegen_bug_repro_20261221/](GAASD_codegen_bug_repro_20261221/)。
- [交付与验证](docs/APA_20261221_v3a交付与验证.md)含散列、两个 Worker 的部署方法与 1126 解包扫描结果。下载 [GitHub 预发布附件](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261221-v3a)，既有 `apa-mbd-20261221` 保持不变，不要混用旧库。

## 阶段记录（2026-12-21）

- 45 组件（13 复合、32 元件），完成规划坐标归一化与结果组织拆分、45 组件中文名称与别名统一、`TransformPathToWorld` 路径保护及文档/PDF 校准，函数级与节点通信解耦。源码包和动态库包沿用 1203_noproto 布局。
- [交付与验证](docs/APA_20261221交付与验证.md)含散列、两个 Worker 的部署方法、1126 双端扫描与已知限制。下载 [GitHub 预发布附件](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261221)，不要混用旧库。

## 阶段记录（2026-12-18）

- 41 组件（11 复合、30 元件），同步 26 组件交付线修复，函数级与节点通信解耦。源码包和动态库包沿用 1203_noproto 布局。
- [交付与验证](docs/APA_20261218交付与验证.md)含散列、两个 Worker 的部署方法、1126 扫描与已知限制。下载 [GitHub 预发布附件](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261218)，不要混用旧库。

## 阶段记录（2026-12-08）

- 37 组件（10 个复合组件、27 个元件），展开决策、控制、规划结果选择及净距恢复，模块元数据统一为 `2.0.0`。1112 生产基线保持不变。
- [1208 交付与最终验证](docs/APA_20261208交付与最终验证.md)记录 ZIP 用法、三种构建模式、1126 实扫验收和已知限制。ZIP 保存在 [GitHub 预发布](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261208)，不提交到 Git 源码树。

## 阶段记录（2026-12-07）

- 修复 Prius 转向上限与规划最小半径不匹配的问题；统一末段停靠与完结门限，并在末段减弱横向误差反馈，避免贴近终点时修横偏带大航向误差。
- CARLA 0.9.15 Town04 的 29、27、34、61、129 号车位通过 `10 cm / 2°` 与连续停稳 `0.20 s` 核验，未记录碰撞或 `302`。其中 61 号航向余量很小，不视为有充分鲁棒性。
- [1207 交付与变更说明](docs/APA_20261207交付与变更说明.md)记录逐项改动、文件、实测结果及已知限制；验收 ZIP 另附于 [GitHub Release](https://github.com/Aiden885/autonomous-vehicle-dev/releases/tag/apa-mbd-20261207)。

## 阶段记录（2026-12-02）

- `ApaSystem` 保留决策、规划和控制三段算法编排，输入校验、帧缓存、发布及后台 Worker 调度归外置宿主 `runtime/`。仓库保存开发源码布局；部署交付包另有宿主、Worker 和原生依赖分层，不在 Git 中保存 ZIP。
- `GenerateGeometry` 保留原五个叶子和对外端口，VT、HT、DTH、VH 四路直连 `DiscretizeParkingPath`，由该元件选择结果、装配路径和处理非法或禁用状态；模型、规格及设计 PDF 同步。1112 生产文件未改。
- 本地验证：Release CTest 22/22、规格回放 43/43、模型单测 33/33。独立扫描产出 26 个组件、28 个执行块。随包扫描器的分支代理端口缺失及反生成未通过的问题见 [扫描与反生成复测](docs/APA_20261202扫描与反生成复测.md)。
- 当前参照 [FuncModule v3.9](FuncModule代码生成指南v3.9.md) 和 [C++ 代码规范](C++代码规范.md)，不声明全量合规。下一阶段按 [层级架构清单](APA_GAASD层级架构与模块功能清单_20261117.md) 优先展开决策判断，不重拆几何规划。

## 阶段记录（2026-11-30）

- `ApaSystem/include/mbd/ApaSystem.hpp` 仅保留 `run()` 声明，将后台 `planning::Worker` 生命周期与状态/参数同步辅助逻辑移出头文件至 `lib/src/system/ApaSystemWorkerSupport.cpp`。
- 全部 28 个组件 `run()` 注释的 `@tag_level0/1/2` 统一对齐“XXX库 / XXX包 / XXX组”规范（修复 7 个规划/退泊组件），并在 `tests/check_apa_code_style.py` 与 `tests/test_apa_scan.py` 中补充自动校验。
- 补充规范依据 [APA 代码规范问题](docs/APA代码规范问题.pdf)，并同步更新 [首期架构改造方案与交付审核清单](APA_GAASD首期架构改造方案与交付审核清单_20261120.md) 与 [首期组件源码提交状态](docs/APA_首期扫描提交状态_20261124.md)。

## 阶段记录（2026-11-26）

- [APA MBD 扫描适配与交付变更](docs/APA_MBD扫描适配与交付变更_20261126.md)：记录方案 A、规划分支与非法输入兜底修复、回归结果及 GAASD 验证边界。
- `apa_mbd/` 已同步首期最终源码。内部端口有变化，需成套更新；1112 原版、独立 CARLA Bridge 和外部协议不变。
- Git 不保存空目录。从仓库检出后，如需运行目录规范检查或重新制作交付包，请在 `research/apa/apa_mbd/` 下恢复空 `func/` 目录：

  ```sh
  for dir in */src/mbd; do
    component=${dir%/src/mbd}
    mkdir -p "$component/include/func" "$component/src/func"
  done
  ```

- `apa_mbd/tests/test_apa_scan.py` 的示例回归另外需要平台提供的 `QingMbdExample_1112/`，放在 `apa_mbd/` 同级；该样例不随本仓库提交。C++ 构建、CTest 与 APA 规格回放不依赖这个示例目录。

## 首期路线与历史进展（2026-11-25）

- **路线与方案**：
  - [GAASD 重构路线与交付规划指南](docs/APA_GAASD重构路线与交付规划指南.md)：Phase 1 / Phase 2 / Phase 3 阶段路线、顶层 5 模块与规划拆解及验收标准。
  - [首期架构改造方案与交付审核清单](APA_GAASD首期架构改造方案与交付审核清单_20261120.md)：首期 28 组件矩阵、`FuncModule v3.8` 规范红线与审核清单。
  - [1112 组件调用链补齐计划](docs/APA_1112组件调用链补齐计划.md)：1112 原生能力接入 MBD 主链的逐项进度清单。
- **首期实现与当前状态**：
  - [首期组件源码提交状态](docs/APA_首期扫描提交状态_20261124.md)：已接通能力、未完成功能与验证明细。
  - [apa_mbd/](apa_mbd/) 现已更新到本页顶部的 26 组件版本；历史 28 组件版本请查 Git 历史。1112 原生接入层见 [原版接入说明](apa_mbd/native1112/README.md)。
  - [泊车几何规划交互演示](docs/demos/apa_planning_visualizer.html)：离线可视化演示（VT / HT / DTH / VH 四场景几何原理，配套单测见 [tests/apa_planning_visualizer.test.cjs](tests/apa_planning_visualizer.test.cjs)）。
- **2026-11-25 阶段快照**：
  - 本地验证：默认 Release CTest **22/22**、28 组件 Spec 行为回放 **41/41**、启用 1112 原生与 Bridge 构建 **40/42**（保留 2 项既有搜索断言，不改原包）、`vendor/apa/apa` **331/331** 生产文件逐字节一致、规划子树 6 个复合模型静态检查 **0 报错**；首期版本已打包提交平台方做首轮 GAASD 试扫描。
  - 保留待后续闭环项：① 在线控制逐帧应用冻结净距裕量（当前对非零恢复前缀保持 Fail-Closed 制动）；② 现有 CARLA Bridge → 新版 `ApaSystem` 的输入/输出端口映射联调（当前 `apa1112_bridge` 仅验证原版 `ApaModule` 通信链）；③ 视首轮扫描反馈决定 `ApaSystem` 顶层模型/行数收敛及是否将规划子树收口为仅展开至 `GenerateGeometry` 的 20 模块树。

## 架构基线文档（11/17 与历史参考）

- [层级架构与模块功能清单](APA_GAASD层级架构与模块功能清单_20261117.md)：逐层模块及功能，已按源码复核结果修订。
- [GAASD 模块架构设计](APA_GAASD模块架构设计_20261117.md)：当前分层、组件候选、状态与异步边界。
- [HTML 架构预览](APA_GAASD模块架构预览_20261117.html)：下载后用浏览器离线打开，无需插件。
- [联调代码评估](APA_CARLA联调代码评估_20261113.md)：1112 基线的已有检查与验证边界。
- [原 Simulink 原理详解](APA_Simulink全层级架构与模块原理详解.md)：历史架构与原理参考，不替代当前代码。

## 代码与范围

`联调代码审阅_20261113/apa_1112/` 保存 `apa_1112.zip` 的源码基线，
`联调代码审阅_20261113/carla_bridge_1112/` 保存对应 Bridge 源码、配置和场景资源。
两包是后续工作的第一参照；MBD 改写保存在 `apa_mbd/`，不替换原包或现有 Bridge。

已确定：APA 功能全部进入 GAASD，按平台具备异步能力设计；Bridge 职责和外部协议先保持不变。
平台的具体异步接口及生成行为尚待验证。

不保存安装包、原始 ZIP、Git 历史、缓存、CARLA PythonAPI 二进制包和编译输出。
APA 场景依赖的四份 `parking_maps/*.json.gz` 是运行数据，单独保留。
审阅环境临时创建的绝对路径软链接不入库；这份快照不等于可直接部署的发布包。
原始压缩包及首次存档文件摘要见 `snapshot_manifest.json`。该清单保留首次快照基线，后续文档修订不覆盖旧摘要；当前修订以对应文件和 Git 变更为准。

## 重新导出 HTML

在本目录运行：

```bash
node assets/architecture_preview/build_html_preview.mjs \
  assets/architecture_preview/APA-GAASD-module-architecture.canvas.tsx \
  APA_GAASD模块架构预览_20261117.html
```

只需 Node.js，无需 npm 安装。原 TSX 需要专用 Canvas 运行环境；普通 VS Code 阅读请使用 HTML。

本目录从本机 `/data/aiden/文档/Pro/APA` 同步；保留源码字节，不把已有的编译或回归记录表述为新增物理闭环验证。
