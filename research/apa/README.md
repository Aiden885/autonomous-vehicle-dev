# APA 研究与 GAASD 架构

这里保存 APA 当前代码基线（1112）、GAASD 架构与重构方案、首期 28 组件 MBD 源码实现（`apa_mbd/`）及阶段进展；当前尚未完成 GAASD 平台实际扫描导入与新版 `ApaSystem` 在 CARLA 上的闭环验证。

## 最新变更（2026-11-30）

- `ApaSystem/include/mbd/ApaSystem.hpp` 仅保留 `run()` 声明，将后台 `planning::Worker` 生命周期与状态/参数同步辅助逻辑移出头文件至 `lib/src/system/ApaSystemWorkerSupport.cpp`。
- 全部 28 个组件 `run()` 注释的 `@tag_level0/1/2` 统一对齐“XXX库 / XXX包 / XXX组”规范（修复 7 个规划/退泊组件），并在 `tests/check_apa_code_style.py` 与 `tests/test_apa_scan.py` 中补充自动校验。
- 补充规范依据 [APA 代码规范问题](docs/APA代码规范问题.pdf)，并同步更新 [首期架构改造方案与交付审核清单](APA_GAASD首期架构改造方案与交付审核清单_20261120.md) 与 [首期组件源码提交状态](docs/APA_首期扫描提交状态_20261124.md)。

## 最新变更（2026-11-26）

- [APA MBD 扫描适配与交付变更](docs/APA_MBD扫描适配与交付变更_20261126.md)：记录方案 A、规划分支与非法输入兜底修复、回归结果及 GAASD 验证边界。
- `apa_mbd/` 已同步首期最终源码。内部端口有变化，需成套更新；1112 原版、独立 CARLA Bridge 和外部协议不变。
- Git 不保存空目录。从仓库检出后，如需运行目录规范检查或重新制作交付包，请在 `research/apa/apa_mbd/` 下恢复空 `func/` 目录：

  ```sh
  for dir in */src/mbd; do
    component=${dir%/src/mbd}
    mkdir -p "$component/include/func" "$component/src/func"
  done
  ```

## 首期路线与历史进展（2026-11-25）

- **路线与方案**：
  - [GAASD 重构路线与交付规划指南](docs/APA_GAASD重构路线与交付规划指南.md)：Phase 1 / Phase 2 / Phase 3 阶段路线、顶层 5 模块与规划拆解及验收标准。
  - [首期架构改造方案与交付审核清单](APA_GAASD首期架构改造方案与交付审核清单_20261120.md)：首期 28 组件矩阵、`FuncModule v3.8` 规范红线与审核清单。
  - [1112 组件调用链补齐计划](docs/APA_1112组件调用链补齐计划.md)：1112 原生能力接入 MBD 主链的逐项进度清单。
- **首期实现与当前状态**：
  - [首期组件源码提交状态](docs/APA_首期扫描提交状态_20261124.md)：已接通能力、未完成功能与验证明细。
  - [apa_mbd/](apa_mbd/)：首期 28 个 C++20 MBD 组件源码（7 个 `component` + 21 个 `element`）、`models/*.json`、`doc/mbd/*_spec.json` 及 1112 原生接入层（详见 [apa_mbd/native1112/README.md](apa_mbd/native1112/README.md)）。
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
