# 1112 原生路径离散化补丁说明（v3 完整重置与分段元数据同步修复）

`native1112/vendor/apa/apa/` 始终保持原始 `apa_1112.zip` 生产基线（331/331 逐字节一致），不得直接改动。

本目录仅保留三个最小修复覆盖文件，由 CMake 开关 `APA_USE_FIXED_1112_DISCRETIZATION`（默认 `ON`）在构建阶段按需替换（`native1112/planning` 与 `native1112/bridge` 同步生效）：

- `apa_algorithm/apa/geoLnDirectDisctet.c`（仅 `condReset` 分支，自 v2 保持不变）
- `apa_algorithm/apa/geoTrnDirectDisctet.c`（仅 `condReset` 分支，自 v2 保持不变）
- `apa_algorithm/apa/geoPthDiscretCommon.c`（v3 新增：在提交直线/圆弧段及 shortcut 裁剪后同步 `St2Idx` 与 `StepCount`）

## 根因

1. **原始版缺陷（首点跳过）**：当 `ptN == 1` 且首采样点满足 `condReset` 时，跳过写入点 `[1]` 仅重置 `ptN = 1`，而 `lstX/lstY/lstTheta` 与 `remaining` 仍前推一个 `stepLen`（如 `0.12 m`），导致首段点距 `0.24 m` 而 `PthPtOdo[0] = 0.12 m`，被安全门以 `error=31` 拒绝。
2. **第一轮 v1 残留缺陷（多点重置里程跳跃）**：仅增加 `ptN > 1` 虽避免了首点跳过，但在 `ptN > 1`（如 `InPtCount = 5` 多点前缀重置）或 `VehPos` 相对段起点存在偏移（如 `VehPosX = 0.12 m`）时，重置仍仅把 `ptN` 设为 `1`，既保留了旧的 `PthPt[0]`，又把 `lstX/lstY` 前推至下一个采样点，造成首段跳跃达 `0.36 m`、`0.72 m` 甚至 `6.12 m`，同时残留旧尾部数据。
3. **第二轮 v2 残留缺陷（前缀裁剪后分段元数据失效）**：`geoPthDiscretVt.c`（VT/DTH）、`geoPthDiscretHt.c`（HT/HTPkIn）与 `geoPthDiscretVh.c`（VH）共用 `geoPthDiscretCommon.c` 提交每段输出并执行 shortcut。当后续段触发 `condReset` 丢弃已提交前缀时，`CommitLine`/`CommitTurn` 仅覆盖点列和 `PtCount`，未同步 `work->St2Idx` 与 `work->StepCount`，导致 `St2Idx > PtCount`（如反例 1：`PtCount=11, St2Idx=21`；反例 2：`PtCount=8, St2Idx=9`）或 `St2Idx` 误指裁剪后新段内部；`geoPthShortCut` 裁剪（`CutApplied != 0`）后同样未重新定位 `St2Idx`。

## v3 修复语义

### 1. 直线 / 圆弧离散化（`geoLnDirectDisctet.c`、`geoTrnDirectDisctet.c`，沿用 v2）

在触发 `condReset` 时，按各候选点与当前车辆位姿 `(vehX, vehY)` 的距离平方严格区分三种情况：

1. **`ptN == 0 || curDistSq < prevDistSq`**（正在靠近或重新接入自车位姿）：将 `ptSave` 写入 `PthPt[0]`，`PthPtOdo[0] = 0.0f`，`ptN = 1`，并清零旧的 `[1..prevPtN-1]` 尾部。
2. **`ptN > 1 && prevDistSq < startDistSq`**（`lst` 已是更近点，`ptSave` 是离开自车的下一步）：将 `lst`（圆弧使用 `curTheta` 保证航向连续）写入 `PthPt[0]`，`PthPtOdo[0] = goDirF * stepLen`，将 `ptSave` 写入 `PthPt[1]`，`PthPtOdo[1] = 0.0f`，`ptN = 2`，并清零旧的 `[2..prevPtN-1]` 尾部。
3. **其余情况**：回落到原有正常追加点逻辑。

### 2. 公共提交与 shortcut 同步（`geoPthDiscretCommon.c`，v3 新增）

- `geoPthDiscretCommonPrefixPreserved` 检查提交后的点列是否完整保留了提交前的有效前缀（`0..prevCount-2` 的 `X/Y/Theta/Odo` 逐值一致，且非满容量时 `prevCount-1` 的 `X/Y/Theta` 一致）。
- **第一段自身部分裁剪**：`CommitLine`/`CommitTurn` 先清 `St2Idx = 0; StepCount = 1;`，随后 `geoPthDiscretVt.c:252` / `geoPthDiscretHt.c:229` 立即按裁剪后的真实 `PtCount` 回写 `work->St2Idx = work->PtCount`，保留准确的首段结束序号。
- **后续段丢弃前缀**：`CommitLine`/`CommitTurn` 检测到前缀被裁剪，置 `work->St2Idx = 0`（不可用）与 `work->StepCount = 1`（后续未裁剪的换向段仍按 `currentDirection * currentOdo < 0` 正常递增 `StepCount`）。
- **shortcut 裁剪提交前守卫与同步（`CutApplied != 0`）**：在写回工作区前先用 `geoPthDiscretCommonPathIntervalsValid` 复用 `apaPathIntervalIsConsistent` 逐段校验裁剪结果（含 `2 <= PtCount <= PATH_PT_MAX` 与末点有限、`odo[PtCount-1]==0`）；若裁剪产生的拼接区间不合法（原版 `geoPthShortCut` 在直行转圆弧换向裁剪时可能出现方向相反），直接放弃本次裁剪并保留裁剪前的有效 `work` 与分段元数据。仅当裁剪结果合法时才写回并按首个换向区间重同步 `St2Idx`（`flipIdx == 0` 置 `0`，`flipIdx > 0` 置 `flipIdx + 1`，否则仅在 `St2Idx > PtCount` 时钳位至 `PtCount`）。
- 所有原始 `.h` 结构体与 ABI 保持不变。

## 版本切换

- 修复版（默认）：`-DAPA_USE_FIXED_1112_DISCRETIZATION=ON`
- 原始 1112 基线：`-DAPA_USE_FIXED_1112_DISCRETIZATION=OFF`

```bash
# 构建原始基线并按 OFF 预期复核（原 37/39；2 项既有原生搜索断言失败 + 新回归捕获缺陷）
cmake -S . -B build_orig -DCMAKE_BUILD_TYPE=Release -DAPA_BUILD_NATIVE_BRIDGE=ON -DAPA_USE_FIXED_1112_DISCRETIZATION=OFF
cmake --build build_orig -j4
ctest --test-dir build_orig -E apa1112_discretization_regression --output-on-failure

# 构建默认修复版并运行全量测试（40/40 通过）
cmake -S . -B build_fixed -DCMAKE_BUILD_TYPE=Release -DAPA_BUILD_NATIVE_BRIDGE=ON
cmake --build build_fixed -j4
ctest --test-dir build_fixed --output-on-failure
```
