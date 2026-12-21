# GAASD `gaas_codegen 2.26.12.21` 缺陷最小复现包

本包整理了在 `gaasd_code_tools_build_2.26.12.21` 工具链中实测定位的 3 个代码生成器缺陷的最小独立复现案例：

- **`BUG-7`（P0）**：`execute-block` 子图文件查找契约不匹配，导致所有 `if/else` 分支生成空代码块 `{}`。
- **`BUG-9`（P0）**：同一父组件内多个 `instanceId` 不同但同名（如 `enabled`、`value`）的中间变量节点被折叠为单个局部变量并相互覆盖。
- **`BUG-8`（P1）**：内联 `execute-block` 未将直连父输入或子输出的端口还原为 `input.*` / `<sub_out>.*`，产生未声明裸标识符导致编译失败。

详细分析、APA 45 组件真实影响、实际/预期代码对比与验收标准见：[GAASD_codegen_2.26.12.21_缺陷复现报告.md](./GAASD_codegen_2.26.12.21_缺陷复现报告.md)。

## 快速复现

默认模式直接复用 `pre_scanned/` 中由 `codescan-cpp 2.26.12.21` 产出的 JSON（仅需 `gaas_codegen` 与 `clang++`）：

```bash
./repro_all.sh
```

从最小 C++ 源码全链路重跑（需 `cmake`、`clang++`、`codescan-cpp`、`gaas_codegen`）：

```bash
./repro_all.sh --from-source
```

支持通过环境变量覆盖工具路径，或保留临时产物排查：

```bash
CODESCAN=/path/to/codescan-cpp CODEGEN=/path/to/gaas_codegen CXX=clang++ \
  ./repro_all.sh --from-source --keep-out /tmp/repro_debug
```

## 目录结构

```text
GAASD_codegen_bug_repro_20261221/
├── README.md
├── GAASD_codegen_2.26.12.21_缺陷复现报告.md
├── repro_all.sh
├── common/
│   ├── FuncModule.hpp                         # MBD 基类头（namespace apa）
│   └── codegen_stub/                          # 编译生成代码用的外部头（零修改生成文件）
│       ├── GlobalContext.hpp / .cpp           # 原样取自 codeTools/public/
│       ├── GlobalContextTypes.hpp             # 补齐缺失平台头的最小占位
│       └── base_types.hpp                     # 补齐缺失基础类型别名的最小占位
├── case1_bug7_execute_block_lookup/           # BUG-7 最小工程 + pre_scanned + 实际产物
├── case2_bug9_same_name_var_overwrite/        # BUG-9 最小工程 + pre_scanned + 实际产物
└── case3_bug8_inline_port_qualifier/          # BUG-8 最小工程 + pre_scanned + 实际产物
```

## 预期结果

- 在当前 `2.26.12.21` 上应输出：
  - `[BUG-7 REPRODUCED]`（且 `execute_<8hex>.json` 别名对照 `BUG7_GEN_PASS`）
  - `[BUG-9 REPRODUCED]`（`(true,false)` 实测返回 `(0,0)` 而非 `(10,0)`）
  - `[BUG-8 REPRODUCED]`（`clang++` 报 `use of undeclared identifier 'rawX'` 与 `'scaled'`）
- 修复完成后运行同一脚本，三项均应变为 `[BUG-* FIXED]`。
