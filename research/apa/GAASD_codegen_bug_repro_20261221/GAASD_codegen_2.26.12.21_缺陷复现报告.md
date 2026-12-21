# GAASD `gaas_codegen 2.26.12.21` 缺陷复现报告

**提交日期**：2026-12-21  
**问题范围**：`gaasd_code_tools_build_2.26.12.21`（`codescan-cpp` + `gaas_codegen`）  
**测试环境**：Ubuntu 20.04，`clang++ 10.0.0-4ubuntu1`，`cmake 3.31.10`，`-std=c++2a -O2 -Wall -Wextra`

## 1. 工具指纹

| 工具 | 路径 | 大小 | SHA-256 |
|---|---|---:|---|
| `codescan-cpp` (`2.26.12.21`) | `codeTools/codescan-cpp` | 83,533,496 B | `3b23be7a3a3bffb1c6843f47a09cdb65ed110abf4a0162b81c6842d7b777481a` |
| `gaas_codegen` (`2.26.12.21`) | `codeTools/gaas_codegen` | 6,753,752 B | `884c91507ec12238735fa9ac2c8299780eaaa32e6eaf6b29369fd013aa0952f0` |

> 说明：本报告中的 3 个最小复现案例均通过 `codescan-cpp 2.26.12.21` 扫描（全部 `RC=0`），且**不修改 `gaas_codegen` 生成的任何一行 C++ 代码**；编译生成代码所需的 `GlobalContext.hpp` / `GlobalContext.cpp` 原样复制自 `codeTools/public/`，仅用外部最小桩补齐随包缺失的 `GlobalContextTypes.hpp` 与 `base_types.hpp`。

---

## 2. 缺陷总览

| 编号 | 级别 | 简述 | 直接影响（含正式 45 组件 APA 工程实测） | 建议修复方向 |
|---|---|---|---|---|
| **BUG-7** | **P0** | `execute-block` 查找命名契约不匹配，导致所有 `if/else` 分支生成空代码块 `{}` | APA 45 组件中 5 个复合组件共 20/20 分支块全空：`ApaPlanning (0/4)`、`EvaluateCandidates (0/6)`、`GenerateCandidates (0/2)`、`PreparePlanningScene (0/4)`、`ResolvePlanningRequest (0/4)` | 统一 `codescan-cpp` 与 `gaas_codegen` 的子图索引规则；建议 `find_execute_block_json_path()` 按 JSON 内**完整 `originId`** 匹配，避免 8 位 UUID 截断碰撞 |
| **BUG-9** | **P0** | 同一父组件内多个 `instanceId` 不同但 `name` 相同的变量节点被折叠为单个局部变量并相互覆盖 | **即使修好 BUG-7 仍静默算错**：`GenerateGeometry.cpp` 中 4 个独立 `enabled` 节点塌缩，导致 4 个子规划器全收到 `vhEnabled0`；`ApaPlanning.cpp` 与 `GenerateCandidates.cpp` 亦有 `enabled` 实值被覆盖 | 生成器局部变量符号表与命名需按 `instanceId`（而非仅 `name`）去重，或保留扫描器生成的唯一前缀名（如 `workerA_in_enabled_11`） |
| **BUG-8** | **P1** | 内联 `execute-block` 未将直连父输入或子输出的端口还原为 `input.*` / `<sub_out>.*`，直接输出裸标识符 | 在未事先绑定局部变量的组件（如 `StructField`/`ScalarFlat` 状态提交示例）上直接编译失败；APA 45 组件当前因事先绑了局部变量暂未触发 | `GetExecuteBlockInlineCode()` 在输出内联语句前，按父图连接将 `execute-block` 的边界输入端口映射回源表达式 |

---

## 3. BUG-7（P0）：`execute-block` 子图文件查找契约不匹配

### 3.1 最小复现工程
- 路径：`case1_bug7_execute_block_lookup/`（2 个组件：`IdentityLeaf` + `SelectValue`）
- 原始 C++（`SelectValue.cpp`）已事先将输入绑定为同名局部变量（排除 `BUG-8` 干扰）：
  ```cpp
  const Boolean useA0 = input.useA;
  const Integer a0 = input.a;
  const Integer b0 = input.b;
  Integer chosen0;
  if (useA0) {
    chosen0 = a0;
  } else {
    chosen0 = b0;
  }
  IdentityLeafTraits::Input pass_in;
  pass_in.value = chosen0;
  IdentityLeafTraits::Output pass_out;
  sub_.pass.run(pass_in, pass_out);
  output.selected = pass_out.out;
  ```
- 原始 C++ 断言测试：`BUG7_ORIG_PASS`（Clang 10 `-Wall -Wextra` 0 告警）。

### 3.2 根因证据
- `codescan-cpp 2.26.12.21` 输出的 `execute-block` 文件名为：
  - `SelectValue_execute_a9b1296c-ada7-541b-b924-3fedc70d2ca8.json`
  - `SelectValue_execute_e85c18d7-0472-5ac3-90ec-5916e2ad3453.json`
  - 且 JSON 内 `"instanceId": ""`，`"originId"` 为完整 UUID。
- `gaas_codegen 2.26.12.21` 在队列扫描阶段确实打开过上述文件（仅打印“跳过独立代码生成”），但在 `find_execute_block_json_path()` 阶段通过 `stat()` 仅查找 `execute_<originId[:8]>.json` 与 `execute.json`（均 `ENOENT`）：
  ```text
  ERROR - [utils.py:8174] - find_execute_block_json_path() : 未找到 execute-block JSON: name=execute, originId=e85c18d7-0472-5ac3-90ec-5916e2ad3453, instanceId=Component_Module_..._execute_block_if_then_body_1_8
  WARNING - [utils.py:8821] - GetExecuteBlockInlineCode() : execute-block execute 未找到可内联子图 (json_path=N/A)
  ```
- 注意：单独将 `--input-dir` 改为 `<scan>/component`、`--main-canvas`、`--is-integration` 或在 JSON 内回填 `instanceId` 均无法解决。

### 3.3 实际生成代码 vs 对照结果
- **直跑原生扫描产物（`actual_2.26.12.21/SelectValue_raw_buggy.cpp`）**：
  ```cpp
  if (useA0) {
      
  }
  else {
      
  }
  value = chosen0;   // 未初始化！
  ```
  编译出现 1 条 `-Wuninitialized`，运行回放失败：`[GEN FAIL] useA=true got=-27992960 exp=10`。
- **对照验证（0 字节改动 JSON 内容，仅复制为 `execute_<originId[:8]>.json`）**：
  - `find_execute_block_json_path()` 错误降为 0，2/2 子图内联成功（见 `actual_2.26.12.21/SelectValue_with_8hex_alias.cpp`），Clang 10 **0 告警**，回放输出 **`BUG7_GEN_PASS`**。

### 3.4 验收标准
在不创建任何 `execute_<8hex>.json` 副本的情况下，直接运行：
```bash
gaas_codegen --input-dir <scan>/component --scan-path <scan> --output-dir <out>
```
`find_execute_block_json_path()` 0 报错、`SelectValue.cpp` 的 `if/else` 分支体完整生成、0 编译告警、回放通过（`./repro_all.sh` 显示 `[BUG-7 FIXED]`）。

---

## 4. BUG-9（P0）：同名不同 `instanceId` 的局部变量被折叠覆盖

### 4.1 最小复现工程
- 路径：`case2_bug9_same_name_var_overwrite/`（3 个组件：`BranchWorkerA`、`BranchWorkerB`、`DualBranchDispatch`）
- 父组件 `DualBranchDispatch` **不含任何 `if/else`**（完全独立于 `BUG-7` 与 `BUG-8`）：
  ```cpp
  const Boolean aEnabled0 = input.runA && (input.valA > 0);
  const Boolean bEnabled0 = input.runB && (input.valB > 0);

  BranchWorkerATraits::Input workerA_in;
  workerA_in.enabled = aEnabled0;
  workerA_in.value = input.valA;
  BranchWorkerATraits::Output workerA_out;
  sub_.workerA.run(workerA_in, workerA_out);

  BranchWorkerBTraits::Input workerB_in;
  workerB_in.enabled = bEnabled0;
  workerB_in.value = input.valB;
  BranchWorkerBTraits::Output workerB_out;
  sub_.workerB.run(workerB_in, workerB_out);

  output.outA = workerA_out.result;
  output.outB = workerB_out.result;
  ```
- 原始 C++ 断言测试：`BUG9_ORIG_PASS`（`(true,false,10,20) -> (10,0)`；`(false,true,10,20) -> (0,20)`）。

### 4.2 扫描 JSON 证明（上游连线正确）
见 `actual_2.26.12.21/json_enabled_nodes_excerpt.txt`，`codescan-cpp` 已生成两个**完全独立**且连线正确的变量节点：
- `..._variable_workerA_in_enabled_11` (`name="enabled"`): `aEnabled0_Out -> workerA_in_enabled_In -> workerA_8:enabled_In`
- `..._variable_workerB_in_enabled_9` (`name="enabled"`): `bEnabled0_Out -> workerB_in_enabled_In -> workerB_7:enabled_In`

### 4.3 实际生成代码（同时折叠了 `enabled` 与 `value`）
见 `actual_2.26.12.21/DualBranchDispatch_buggy.cpp`：
```cpp
    Boolean enabled;
    Integer value;
    ...
    value = input.valA;
    value = input.valB;          // 覆盖 workerA 的 value！
    ...
    enabled = aEnabled0;
    enabled = bEnabled0;         // 覆盖 workerA 的 enabled！
    BranchWorkerATraits::Input workerA_in;
    workerA_in.enabled = enabled; // 实际传入 bEnabled0！
    workerA_in.value = value;     // 实际传入 input.valB！
    ...
    sub_.workerA.run(workerA_in, workerA_out);
    BranchWorkerBTraits::Input workerB_in;
    workerB_in.enabled = enabled;
    workerB_in.value = value;
```
编译 0 告警，但**运行时静默算错**：`[GEN FAIL] (true,false) got=(0,0) exp=(10,0)`。

### 4.4 在正式 APA 45 组件中的实际影响
- `GenerateGeometry.cpp`：4 个独立 JSON 变量节点（`vtPlanner_in_enabled_22`、`htPlanner_in_enabled_21`、`dthPlanner_in_enabled_20`、`vhPlanner_in_enabled_19`）塌缩为单一 `Boolean enabled;`，导致 4 个几何规划器全部收到 `vhEnabled0`。
- `ApaPlanning.cpp`：`generateCandidates_in.enabled` 实得 `buildEnabled0`（源码 `generateEnabled0`），`selectOutput_in.enabled` 实得 `evalEnabled0`（源码 `input.enabled`）。
- `GenerateCandidates.cpp`：`selectResult_in.enabled` 实得 `searchEnabled0`（源码 `input.enabled`）。

### 4.5 验收标准
`workerA` 与 `workerB` 各自接收独立的 `enabled`（`aEnabled0` / `bEnabled0`）与 `value`（`input.valA` / `input.valB`），回放通过（`./repro_all.sh` 显示 `[BUG-9 FIXED]`）。

---

## 5. BUG-8（P1）：内联 `execute-block` 丢失 `input.*` / `<sub_out>.*` 限定符

### 5.1 最小复现工程
- 路径：`case3_bug8_inline_port_qualifier/`（2 个组件：`ScaleValue` + `DirectBranchAssign`）
- 父组件在 `if/else` 内直接引用 `input.rawX` 与 `scaler_out.scaled`（无中间局部变量）：
  ```cpp
  Integer chosen0;
  if (input.useDirectInput) {
    chosen0 = input.rawX;
  } else {
    chosen0 = scaler_out.scaled;
  }
  output.result = chosen0;
  ```
- 原始 C++ 断言测试：`BUG8_ORIG_PASS`（`(true,7) -> 7`；`(false,7) -> 14`）。

### 5.2 实际生成代码与编译报错（补齐 `execute_<8hex>.json` 以隔离 BUG-7）
见 `actual_2.26.12.21/DirectBranchAssign_buggy.cpp`：
```cpp
    if (input.useDirectInput) {
        chosen0 = rawX;      // 缺少 input. 前缀

    }
    else {
        chosen0 = scaled;    // 缺少 scaler_out. 前缀

    }
```
Clang 10 编译失败（`actual_2.26.12.21/compile_error.log`）：
```text
error: use of undeclared identifier 'rawX'
error: use of undeclared identifier 'scaled'
```

### 5.3 验收标准
`if/else` 分支体内输出 `chosen0 = input.rawX;` 与 `chosen0 = scaler_out.scaled;`（或先绑定到已声明的局部临时变量），编译 0 错误、回放通过（`./repro_all.sh` 显示 `[BUG-8 FIXED]`）。

---

## 6. 附录：其他已观察到的次要问题（未单独打包）
- **`BUG-4`（P1，结构体局部状态）**：`codescan-cpp 2.26.12.21` 将结构体成员 `read/write-local-state` 的 `dataType` 误标为外层结构体类型名；整体结构体回写 `if/else` 时报 `VF-MAPPING: merge lacks uncovered-path fallback`。
- **`BUG-6`（P2，独立编译头缺失）**：`codeTools/public/` 随包提供 `FuncModule.hpp`、`GlobalContext.hpp`、`GlobalContext.cpp`，但生成代码引用的 `GlobalContextTypes.hpp` 与 `base_types.hpp` 未随包输出，且命名空间被统一改写为 `control`。
