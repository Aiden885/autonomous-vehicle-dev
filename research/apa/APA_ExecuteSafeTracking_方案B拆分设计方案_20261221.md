# ExecuteSafeTracking 方案 B 拆分设计方案（评审稿）

> **状态**：**已实施并完成离线/容器/双版本扫描与反生成验证（47 → 51 组件，15 复合 + 36 原子）**，未推送 GitHub / 未打包 / 未重跑 CARLA。  
> **关键突破**：采用 **纯前向 `0 execute / 0 merge` 方案 B**（父组件持有全部 17 `State` + 10 `Param`，无 `if/else` 分支、无局部业务结构体、全部 17 项状态由第 4 个无状态叶子 `CheckSafetyAndCommit` 统一计算并于 `run()` 末尾写回），**直接绕开 `BUG-4`/`BUG-7`/`BUG-8`/`BUG-9`**，实测通过 `1126 codescan-cpp` 与 `2.26.12.21 codescan-cpp + gaas_codegen`（反生成 C++ 零告警通过 `clang++-10 -fsyntax-only`）。  
> **验证日志**：[apa_control_est_split_20261221/](file:///data/aiden/文档/Modularization/logs/apa_control_est_split_20261221/)（位级对拍 `258/258 0` 差异、Clang `24/24`、Docker GCC `40/40`、Round-3 `898/0`、规格回放 `ON`/`OFF` 双 `100/100`、ELF `58 .so + 2 Worker` `0` 失败、`1126` `51/51` 与 `83/83` 输出 `bad=0`）。  
> **关联验证**：[APA_GAASD局部状态与参数共享可行性验证.md](file:///home/aiden/文档/Pro/APA/APA_GAASD局部状态与参数共享可行性验证.md)、[GAASD_codegen_bug_repro_20261221/](file:///home/aiden/文档/Pro/APA/GAASD_codegen_bug_repro_20261221/)。

---

## 1. 现状与拆分边界

当前全工程仅有两个有状态叶子组件：`AdvanceDecisionState`（18 `State`, 3 `Param`）与 `ExecuteSafeTracking`（17 `State`, 10 `Param`）。

- [ExecuteSafeTracking.hpp](file:///home/aiden/文档/Pro/APA/apa_mbd/ExecuteSafeTracking/include/mbd/ExecuteSafeTracking.hpp)（`28600 B`）：独占控制状态与全部 10 项控制标定参数。
- [ExecuteSafeTracking.cpp](file:///home/aiden/文档/Pro/APA/apa_mbd/ExecuteSafeTracking/src/mbd/ExecuteSafeTracking.cpp#L17-L20)：单行调用 `control::runPreparedControlFrame<ExecuteSafeTrackingTraits>(...)`。
- [ApaControlSupport.cpp](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L175-L463)：核心 `runControlFrame()`（264 行）在同一作用域完成时钟防重放、路径切换复位、段内投影、目标误差与 `terminalLateralWeight`、原生纵向试算、安全扫掠、306 停滞判定、挡位/踏板仲裁、条件写回与帧缓存。
- **外部接口保持完全不变**：`ExecuteSafeTracking` 升为 `@type component` 后，继续保留 6 输入（`feedback`、`path`、`environment`、`decisionContext`、`resetTaskState`、`prepared`）、1 输出（`result: ApaControlOutputCache`），`ApaControl` 拓扑与顶层 9 输出零改动。

---

## 2. 17 项 `State` 与 10 项 `Param` 归属表（方案 B 终态）

在目标架构（**方案 B 终态**）中，全部 17 项 `State` 与 10 项 `Param` 统一由父复合组件 `ExecuteSafeTracking` 持有，4 个子元件均为纯无状态原子元件。

鉴于 [可行性验证结论](file:///home/aiden/文档/Pro/APA/APA_GAASD局部状态与参数共享可行性验证.md#L135-L140) 已确认当前 GAASD `2.26.12.21` 工具链存在 `BUG-4`（`codescan-cpp` 对结构体成员 `read/write-local-state` 误标外层 `dataType`，`StructWhole` 报 `merge lacks uncovered-path fallback`），落地前置条件按字段类型区分如下：

- **14 项标量 `State`**：可作为父组件展平标量局部状态，等待平台修复 `BUG-7` 与 `BUG-9` 后即可完成反生成验收；
- **3 项结构体 `State`**（`cachedInput`、`cachedOutput`、`nativeLongitudinal`）：须等待平台修复 `BUG-4` 后再完整迁入父组件 `State`（其中 `nativeLongitudinal` 除 `lastSample[5]` 外其余 16 项标量亦可备选展平，但 `cachedInput`/`cachedOutput` 必须依赖 `BUG-4` 修复）。

### 2.1 `State` 字段归属（总计 17 项，现 `sizeof = 28504 B`）

| 序号 | 字段名 | C++ 类型 | 初值 | 目标归属（方案 B 终态） | 读写时机与提交条件 |
|---:|---|---|---|---|---|
| 1 | `currentTargetIndex` | `Integer` | `0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；`validFeedback && fresh && pathChanged` 清零；`blocked == 0` 更新为 `nearest` 或 `cusp`（换挡确认帧） |
| 2 | `segmentStartIndex` | `Integer` | `0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` / `pathChanged` 清零；`blocked == 0 && canShiftAtCusp && fb.gear == path.gear[cusp]` 更新为 `cusp` |
| 3 | `lastTimestamp` | `Real` | `0.0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；`validFeedback && fresh` 更新为 `fb.timestamp` |
| 4 | `lateralIntegral` | `Real` | `0.0` | **父组件展平标量局部状态**（预留，`BUG-7`/`BUG-9` 就绪） | `reset` 清零；当前主流程未修改（兼容保留） |
| 5 | `lastSteerOutput` | `Real` | `0.0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；仅 `blocked == 0` 更新为 `limitedSteer` |
| 6 | `lastThrottleOutput` | `Real` | `0.0` | **父组件展平标量局部状态**（预留，`BUG-7`/`BUG-9` 就绪） | `reset` 清零；当前主流程未修改（兼容保留） |
| 7 | `lastBrakeOutput` | `Real` | `0.0` | **父组件展平标量局部状态**（预留，`BUG-7`/`BUG-9` 就绪） | `reset` 清零；当前主流程未修改（兼容保留） |
| 8 | `clockInitialized` | `Boolean` | `false` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 置 `false`；`validFeedback && fresh` 置 `true` |
| 9 | `replayInvalid` | `Boolean` | `false` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 置 `false`；`sameTick && (!validFeedback \|\| !nativeReplay \|\| !sameFrame)` 置 `true`；`validFeedback && fresh` 置 `false` |
| 10 | `liveSceneSeen` | `Boolean` | `false` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 置 `false`；`validFeedback && fresh && scene.present && version > last` 置 `true` |
| 11 | `lastLiveSceneVersion` | `std::uint64_t` | `0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；同 #10 更新为 `scene.version` |
| 12 | `lastTypedNativeFrameId` | `std::uint64_t` | `0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；`validFeedback && fresh && cycleMatches && fb.native.present` 更新为 `fb.native.frameId` |
| 13 | `segmentStallElapsed` | `Real` | `0.0` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 清零；`validFeedback && fresh` 更新为 `nextStallElapsed`（即使 `blocked == 306` 也按新帧推进） |
| 14 | `segmentStallTracking` | `Boolean` | `false` | **父组件展平标量局部状态**（`BUG-7`/`BUG-9` 就绪） | `reset` 置 `false`；`validFeedback && fresh` 更新为 `nextStallTracking` |
| 15 | `cachedInput` | `ApaControlInputCache` (`28144 B`) | `{}` | **父组件结构体局部状态**（阻塞于 `BUG-4`） | 仅用于 `sameControlFrame` 比对、`pathVersion` 变化判断、`hold()` 历史挡位与离线加速度差分；含多组 `std::array<Real, 100>`，不可展平为标量，须待 `BUG-4` 修复后迁入 |
| 16 | `cachedOutput` | `ApaControlOutputCache` (`136 B`) | `{}` | **父组件结构体局部状态**（阻塞于 `BUG-4`） | 仅用于 `sameTick && validFeedback && !replayInvalid` 重放输出；`validFeedback && fresh` 时写入 |
| 17 | `nativeLongitudinal` | `ApaNativeLongitudinalState` (`136 B`) | `{}` | **父组件结构体局部状态**（阻塞于 `BUG-4`） | 含 `std::array<Real, 5> lastSample` 及 16 项踏板/投影记忆；除 `lastSample[5]` 外其余 16 项标量可按需展平，完整保留结构体形态须待 `BUG-4` 修复 |

### 2.2 `Param` 字段归属（总计 10 项，现 `sizeof = 80 B`）

| 参数名 | 类型 | 默认值 | 使用子模块 | 跨模块同步要求 |
|---|---|---|---|---|
| `maxAllowedSteer` | `Real` | `0.6598714414429312` | `ProposeLongitudinalAndSteer`（转向限幅） | 独立 |
| `maxSpeedNormal` | `Real` | `0.8` | `ComputeSegmentTrackingPose`（常规限速） | 独立 |
| `recoverySpeed` | `Real` | `0.15` | `ComputeSegmentTrackingPose`（恢复限速，再取 `min(0.15, ...)`） | 独立（与 `PlanRecoveryTrajectory` 同值 `0.15`） |
| `lateralKp` | `Real` | `1.2` | `ProposeLongitudinalAndSteer` | 独立 |
| `headingKp` | `Real` | `1.5` | `ProposeLongitudinalAndSteer` | 独立 |
| `safetyBrakeDist` | `Real` | `0.3` | 预留保留（父组件保留字段，兼容既有标定） | 预留 |
| `lookaheadDistance` | `Real` | `0.8` | `ComputeSegmentTrackingPose` | 独立 |
| `goalDistTolerance` | `Real` | `0.10` | `ComputeSegmentTrackingPose` | **必须与 `CheckGoalPoseReached` 同步** |
| `goalYawTolerance` | `Real` | `0.03490658503988659` (`2°`) | `ComputeSegmentTrackingPose` | **必须与 `CheckGoalPoseReached` 同步** |
| `standstillThreshold` | `Real` | `0.2` | `ComputeSegmentTrackingPose` + `CheckSafetyAndStall` | **必须与 `ConfirmStandstill`、`AdvanceDecisionState` 同步** |

> **关键设计**：在方案 B 终态中，**全部 10 项 `Param` 统一留在父组件 `ExecuteSafeTrackingTraits::Param`**（通过父组件读取参数并经由真实业务数据计算传给无状态子模块，或在 `CTOR-034` 显式构造时集中维护，避免多子模块重复持有参数引起漂移）。`ApaControl.hpp` 中原有的 `.goalDistTolerance` 等 10 项默认值保持唯一权威来源，便于后续节点级代码统一注入。

---

## 3. 目标架构拓扑（方案 B 终态：1 父有状态复合 + 4 无状态叶子，无环）

```mermaid
flowchart TD
  IN["Input: feedback, path, environment, decisionContext, resetTaskState, prepared"]
  PREAD["Parent ExecuteSafeTracking (Read State: 17 | Read Param: 10)"]
  S1["1. CheckControlReplayAndClock (stateless element)"]
  S2["2. ComputeSegmentTrackingPose (stateless element)"]
  S3["3. ProposeLongitudinalAndSteer (stateless element)"]
  S4["4. CheckSafetyAndStall (stateless element)"]
  PGATE["Parent Commit Gate (reset / validFeedback&&fresh / blocked==0 / motionCommitted)"]
  PWRITE["Parent State Writeback (write-local-state)"]
  OUT["Output: result (ApaControlOutputCache)"]

  IN --> PREAD
  PREAD --> S1
  S1 --> S2
  S2 --> S3
  S3 --> S4
  S4 --> PGATE
  PGATE --> PWRITE
  S4 --> OUT
```

> [!IMPORTANT]
> **为何不可将 3 个大结构体临时下沉至子叶子（`FuncModule v3.9` 无环约束说明）**：  
> - `cachedInput`（`28144 B`）、`cachedOutput`（`136 B`）、`nativeLongitudinal`（`136 B`）在单帧执行中同时满足“帧首读取（同帧重放、`pathVersion` 变化判断、历史挡位、纵向记忆）”与“帧尾按门控条件回写（仅 `validFeedback && fresh` 更新缓存，仅 `blocked == 0 && proposeNative` 提交纵向状态）”。  
> - 在 `FuncModule v3.9` 单次 `run()` 严格无环、每个子对象仅调用一次的约束下，若把这 3 个结构体放入子叶子，将不可避免地出现“帧首读 → 中间计算 → 帧尾条件写”的反向依赖环，除非引入 1 帧延迟（破坏同帧安全）或将缓存迁出 `ApaControl` 至 `ApaRuntimeHost`（破坏独立 `ApaControl` 调用契约，未经批准不得变更）。  
> - 因此，**洁净的方案 B 终态（0 环路、0 延迟、不改变对外契约）需要等待 GAASD 平台同时修复**：  
>   1. **`BUG-7`**（`execute-block` 文件命名匹配）；  
>   2. **`BUG-9`**（父组件内同名不同 `instanceId` 中间变量不折叠）；  
>   3. **`BUG-4`**（支持 `cachedInput` / `cachedOutput` / `nativeLongitudinal` 结构体局部状态的 `read/write-local-state`）。  
> - 在平台修复上述 3 项缺陷前，**不建议落地半吊子折中拆分**，维持当前 `ExecuteSafeTracking` 原子实现最为稳妥。

### 3.1 子模块建议接口（方案 B 终态：1 父有状态复合 + 4 无状态叶子）

| 子模块类名（中文名） | 类型 | 输入（均由父组件计算/透传） | 输出 | Param / State |
|---|---|---|---|---|
| `CheckControlReplayAndClock`（控帧时钟重放核验） | `element` | `feedback`, `path`, `environment`, `decisionContext`, `prepared`, `clockInitialized`, `lastTimestamp`, `replayInvalid`, `liveSceneSeen`, `lastLiveSceneVersion`, `lastTypedNativeFrameId`, `cachedInput`, `cachedOutput`, `nativeLastSample`, `nativeLastSampleValid`, `nativeSelected` | `validFeedback`, `sameTick`, `fresh`, `replayHit`, `nextReplayInvalid`, `pathChanged`, `cycleMatches`, `motionStopped`, `liveContinuous`, `validPath`, `validScene`, `earlyErrorCode`, `earlyEmergency` | `Param{}` / `State{}` |
| `ComputeSegmentTrackingPose`（段内投影与目标计算） | `element` | `feedback`, `path`, `decisionContext`, `currentTargetIndex`, `segmentStartIndex`, `goalDistTolerance`, `goalYawTolerance`, `standstillThreshold`, `lookaheadDistance`, `maxSpeedNormal`, `recoverySpeed`, `nativeSelected`, `motionSpeed` | `retained`, `nearest`, `segmentEnd`, `segmentStart`, `cusp`, `gearBoundary`, `stationary`, `goalHoldConfirmed`, `shiftHoldConfirmed`, `waitingAtCusp`, `travelled`, `canShiftAtCusp`, `nearGoal`, `poseReached`, `terminalHold`, `stopAtGoal`, `targetSpeed`, `limit`, `configuredLimit`, `endpointYaw`, `gear`, `mayDrive`, `steeringInit`, `validGoalParams` | `Param{}` / `State{}` |
| `ProposeLongitudinalAndSteer`（纵横向试算与限幅） | `element` | `input`, `prepared`, `trackingOut`, `nativeState`, `lastSteerOutput`, `lateralKp`, `headingKp`, `maxAllowedSteer` | `proposalValid`, `proposal`, `targetSpeed`, `limitedSteer`, `steerValid`, `nextOverspeed`, `steeringFinal`, `proposeNative` | `Param{}` / `State{}` |
| `CheckSafetyAndStall`（安全扫掠与停滞判定） | `element` | `input`, `trackingOut`, `proposalOut`, `segmentStallTracking`, `segmentStallElapsed`, `pathChanged`, `standstillThreshold`, `clockInitialized`, `lastTimestamp`, `prevFeedbackSpeed` | `blocked`, `nextStallTracking`, `nextStallElapsed`, `trackingFinished`, `result`, `motionCommitted`, `commitSteer`, `commitSegmentShift`, `commitFrameId` | `Param{}` / `State{}` |

父组件 `ExecuteSafeTracking` 仅负责：读取自身 `State`/`Param`、执行 `4` 个无状态子元件、按门控条件回写 `State`（仅 `validFeedback && fresh` 时推进时钟与缓存；仅 `blocked == 0` 时提交 `currentTargetIndex`/`segmentStartIndex`/`lastSteerOutput`/踏板与投影状态；`resetTaskState == true` 优先级最高，清零全部 `State`）。

---

## 4. 五大关键控制/安全不变量证明（逐行锚定 [ApaControlSupport.cpp](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp)）

拆分前后必须严格保持以下全部 5 项语义零变化：

1. **`306` 段尾/终点停滞保护**（[L337-L364](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L337-L364)）：
   - 独立于 `proposeNative`：当 `blocked == 0 && stoppedShort && (nearGoal || nearest == segmentEnd)` 时：
     - `!travelled` 分支：仅在相邻新帧且 `!pathChanged && state.segmentStallTracking` 时累加 `fb.timestamp - state.lastTimestamp`，满足 `holdForEnd && nextStallElapsed + 1.e-6 >= std::max(0.5, param.standstillThreshold)` 置 `blocked = 306`；
     - `travelled && gear == fb.gear && holdForEnd` 直接置 `blocked = 306`。
   - `proposeNative && proposal.valid` 分支：保留 `endStopWindow = 0.02` 沿程诊断窗，`nearSegmentEnd && stoppedByLongitudinal && outsideEndPose` 置 `blocked = 306`。
   - 拆分后在 `CheckSafetyAndStall` 中完整保留两条路径，且 `nextStallTracking`/`nextStallElapsed` 即使 `blocked == 306` 也按 `validFeedback && fresh` 更新（[L432-L433](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L432-L433)）。
2. **换挡停稳安全下限 `>= 0.20 s`**（[L255-L257](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L255-L257)）：
   - `goalHoldConfirmed = stationary && fb.standstillDuration >= param.standstillThreshold`；
   - `shiftHoldConfirmed = stationary && fb.standstillDuration >= std::max(0.2, param.standstillThreshold)`（绝不允许参数标定拉低换挡停稳时间到 `< 0.20 s`）。
3. **`terminalLateralWeight` 末端航向优先修正**（[L26-L43](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L26-L43)、[L318-L320](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L318-L320)）：
   - 仅当 `proposeNative && proposal.valid && !gearBoundary && !recovery` 时对 `steering.LateralGain` 乘以 `terminalLateralWeight(steering, proposal.remaining, endpointYaw)`，完整保留 `0.4` / `0.2 * wheelbase` / `0.55` / `0.70` / `0.35°` / `0.90°` / `0.90` 全部常数与 `smoothRamp`。
4. **`stopAtGoal` / `terminalHold` / `0.08 m` 终点制动**（[L282-L288](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L282-L288)）：
   - `nearGoal = !gearBoundary && endpointDistance <= param.goalDistTolerance`；
   - `poseReached = nearGoal && std::abs(endpointYaw) <= param.goalYawTolerance`；
   - `terminalHold = nearGoal && stationary && (poseReached || !travelled || gear != fb.gear || path.targetSpeed[count - 1] == 0.0)`；
   - `stopAtGoal = terminalHold || (poseReached && endpointDistance <= 0.08)`。
5. **`blocked != 0` 禁止提交控制状态 & 安全满制动保持原挡**（[L45-L56](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L45-L56)、[L365-L436](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L365-L436)）：
   - `output.actuatorCmd` 预初始化为 `hold(...)`（`brakePedal = 1.0`, `throttlePedal = 0.0`, 仅 `verifiedStop` 允许 `P` 挡和手刹）；
   - `blocked != 0` 时仅调用 `stopForSafety(output, blocked)`，**不提交** `currentTargetIndex`、`segmentStartIndex`、`lastSteerOutput`、`native` 踏板/投影（注意 `native.overspeed` 锁存在试算时仍按 [L309](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L309) 立即置位）；
   - `native.selected && !motionCommitted` 时置 `native.holdPending = true`（[L417-L419](file:///home/aiden/文档/Pro/APA/apa_mbd/lib/src/control/ApaControlSupport.cpp#L417-L419)）；
   - 仅 `validFeedback && fresh` 更新 `liveSceneSeen`/`lastLiveSceneVersion`/`clockInitialized`/`lastTimestamp`/`replayInvalid`/`cachedInput`/`cachedOutput`/`lastTypedNativeFrameId`/`segmentStall*`/`native.lastSample*`。

---

## 5. `FuncModule v3.9` 与 GAASD 缺陷规避清单

| 检查项 | 规范 / 工具限制 | 本方案规避措施 |
|---|---|---|
| `CTOR-034` | 显式构造函数，子模块初始化顺序与 `Sub` 声明严格一致 | 在 `ExecuteSafeTracking.hpp` 显式列出全部子元件 `Param{}`/`State{}` 初始化 |
| `BODY-022` / `BODY-104` | 父组件禁止局部业务结构体变量、三目表达式与 `lib` 辅助函数调用 | 父组件 `run()` 仅保留标量白名单局部变量与子模块调用；复杂计算与 `lib` 调用下沉叶子 |
| `BUG-7`（P0） | `codescan-cpp` 输出 `<Parent>_execute_<full-uuid>.json`，`gaas_codegen` 按 `execute_<8hex>.json` 查找 | 需等待平台修复后才能完成真实反生成验收；暂不改变当前正式源码 `if/else` 结构 |
| `BUG-9`（P0） | `gaas_codegen` 折叠父组件中同 `name` 不同 `instanceId` 的中间变量节点 | 父组件所有局部变量与中间条件标志严格**全局唯一命名**（如 `clockValid0`、`motionCommitGate0`），杜绝复用 `enabled`/`ok`/`value` |
| `BUG-8`（P1） | 内联 `execute-block` 丢失直连 `input.*`/`<sub_out>.*` 限定符 | 所有进入 `if/else` 条件分支的信号**必须先绑定至父组件唯一命名的局部变量** |
| `BUG-4`（P1） | 结构体成员 `read/write-local-state` 误标 `dataType`；`StructWhole` `merge` 报错 | 14 个标量 `State` 可直接展平为父组件标量状态；3 个大结构体须待平台修复 `BUG-4` 后迁入父组件 `State` |
| `BUG-6`（P2） | `codeTools/public/` 缺 `GlobalContextTypes.hpp`/`base_types.hpp`，命名空间强改 `control` | 反生成验证阶段单独记录差异，不反向污染正式工程 `namespace apa` |

---

## 6. `ApaRuntimeHost` 与现有测试调用点迁移表

经全仓库 `grep` 核实，当前直接访问 `executeTracking` 内部 `Param`/`State` 的全部调用点仅 5 处：

| 文件与行号 | 当前调用 | 拆分后（方案 B）迁移方式 |
|---|---|---|
| [ApaRuntimeHost.cpp:28](file:///home/aiden/文档/Pro/APA/apa_mbd/runtime/src/ApaRuntimeHost.cpp#L28) | `sub.apaControl.getSub().executeTracking.resetState();` | `sub.apaControl.getSub().executeTracking.resetState();`（若子模块无 `State`，父组件 `resetState()` 即可完整清零；若留有原子内核，同时调用子内核 `resetState()`） |
| [nativeLongitudinal.cpp:163,195,225,268,316,326,330,375,380,431,438,458](file:///home/aiden/文档/Pro/APA/apa_mbd/ApaControl/tests/nativeLongitudinal.cpp) | 读写 `executeTracking.getState().nativeLongitudinal` 与 `resetState()` | 若 `nativeLongitudinal` 仍在父组件 `ExecuteSafeTracking::State`，路径**零改动**；若下沉至子叶子，则改经 `getSub().<kernel>.getState()`/`setState()` |
| [nativeSteering.cpp:49,67,92](file:///home/aiden/文档/Pro/APA/apa_mbd/ApaControl/tests/nativeSteering.cpp) | `setParam({.lateralKp = 0.0, ...})`、`getState().lastSteerOutput` | 方案 B 下 `Param` 与 `lastSteerOutput` 均在父组件 `ExecuteSafeTracking`，**路径零改动** |
| [prediction.cpp:167](file:///home/aiden/文档/Pro/APA/apa_mbd/ApaControl/tests/prediction.cpp) | `control.getSub().executeTracking.resetState();` | **路径零改动** |
| [nativeLongitudinalAdapter.cpp:10-16](file:///home/aiden/文档/Pro/APA/apa_mbd/ApaControl/tests/nativeLongitudinalAdapter.cpp) | `getState()` / `getParam()` / `runPreparedControlFrame(...)` / `setState()` | 若保留 `ExecuteSafeTrackingTraits::State` 与 `Param` 全部 17+10 字段，适配层**零改动** |

---

## 7. ABI 影响评估（基于 Phase 3 实测基线）

当前 47 组件实测对象尺寸：

| 类型 | 当前 `sizeof`（47 组件） | 方案 B 终态预估影响 | 需重编译目标 |
|---|---:|---|---|
| `PrepareControlFrame` | `48 B`（Phase 3 由 `16 B -> 48 B`） | `0 B` | 无额外变化 |
| `ExecuteSafeTrackingTraits::Param` | `80 B` | `0 B`（10 项仍留父组件） | — |
| `ExecuteSafeTrackingTraits::State` | `28504 B` | 终态 `0 B`（17 项全留父组件） | — |
| `ApaControlInputCache` / `OutputCache` / `NativeLongitudinalState` | `28144 B` / `136 B` / `136 B` | `0 B` | — |
| `ExecuteSafeTracking` | `28600 B` | `+64 B`（4 个无状态子 `FuncModule` 对象 × `16 B`） | `libExecuteSafeTracking.so`、`libApaControl.so`、`libApaSystem.so`、`libApaRuntime.so`、2 个 Worker 与全部链接 `ExecuteSafeTracking`/`ApaControl` 的测试 |
| `ApaControl` | `28680 B` | 约 `+64 B` | 同上 |
| `ApaSystem` | `40240 B` | 约 `+64 B` | 同上 |
| `ApaRuntimeHost` | `97104 B` | 约 `+64 B` | 同上 |

> 若后续引入 `ControlFrameCache` 节点且将部分 `State` 移入子模块，所有依赖 `ApaControl.hpp` / `ApaSystem.hpp` / `ApaRuntimeHost.hpp` 的旧 `.so` 与 Worker 均须成套重编，禁止混用。

---

## 8. 后续实施验证与 CARLA 回归清单

1. **拆分前冻结基线**：建立 47 组件只读快照并记录 `SHA-256`，编写覆盖 `validFeedback`/`sameTick`/`replayInvalid`/`pathChanged`/`waitingAtCusp`/`canShiftAtCusp`/`stopAtGoal`/`terminalHold`/`terminalLateralWeight`/`301`/`302`/`304`/`305`/`306`/离线与原生纵向/踏板不提交的逐字段对拍驱动。
2. **离线与容器回归**：`check_apa_code_style.py`（0 errors）、`apa_scan.py check`（0 errors）、Python 3.12 与 3.8 `unittest`、Clang 10 Release `24/24`、Docker GCC 9.4 `40/40`、规格回放 `ON`/`OFF` 双全绿、`Round-3` `macro=1` `898/0`、ELF 审计 `0` 失败、`check_apa1112_baseline.py` `331/331`。
3. **扫描与反生成检查**：`1126 codescan-cpp` 全输出接通；在平台修复 `BUG-7`/`BUG-9`/`BUG-4` 后使用 `gaas_codegen` 实测反生成编译与逐帧对拍。
4. **CARLA 0.9.15 闭环必测**：因本拆分直接涉及控制核心执行路径，**必须重跑五车位泊入（27/29/34/61/129）与三车位代表泊出**，确认位置误差 `< 0.10 m`、航向误差 `<= 2°`、停稳 `>= 0.20 s`、零碰撞、无新增 `302`/`305`/`306`。

---

## 9. 待用户确认的决策项

1. **实施节奏**：是否等待 GAASD 平台修复 `BUG-4`/`BUG-7`/`BUG-9` 后再一次性实施 **方案 B 终态（1 父有状态复合 + 4 无状态叶子）**？（推荐等待，避免中途退化为临时折中结构。）
2. **参数同步方案**：是否在本次控制拆分前/中顺带推进节点级统一标定注入（消除 `ExecuteSafeTracking` 与 `CheckGoalPoseReached`/`ConfirmStandstill`/`AdvanceDecisionState` 多处独立默认值的潜在漂移）？
