# APA 1112 接入与回归

`vendor/apa/apa` 的生产文件与 `apa_1112.zip` 逐字节一致。原压缩包、原审查目录和 CARLA Bridge 未修改。测试目录中保留的诊断和附加回归不算生产源码；可运行 `python3 tests/check_apa1112_baseline.py` 分开校核。

## 两个入口

- **MBD 组件调用**：`ApaPlanning` 通过 `GenerateCandidates` 调度四类原生几何、搜索和泊出，保留 MBD 输入输出包装。开启 `APA_BUILD_NATIVE_BRIDGE` 后，`apa1112_typed_prediction` 及其内部纯 C++ `lite_proto` 后端直接编译进本工程，无需外部 Protobuf、ZeroMQ 或 SDK；规划候选会检查带版本号的实时障碍物多边形与速度，`ApaControl` 使用原版在线预测扫掠；实时场景出错、失去更新或没有原生后端时不会放行。未声明实时场景的调用走离线静态检查；净距恢复规划通过 `apa_planner_worker` 执行完整脱困求解。

## 构建与运行

从 `apa_mbd` 目录直接配置并构建（不再依赖外部 SDK 目录、`libprotobuf` 或 `zmq`）：

```sh
cmake -S . -B build-native -DAPA_BUILD_NATIVE_BRIDGE=ON
cmake --build build-native -j
ctest --test-dir build-native --output-on-failure
```

## 原版失败项

- **搜索方向**：删除靠近原点但与保留起点不同的采样后，留下了单步有符号里程，导致首段几何位移与里程不一致。原有路径结构门拒绝此候选，方向断言保留失败。本次按原版交付不修改采样。另一个附加回归的严格直线泊出假设，在原版选择末段前进修正时不成立，独立跟踪。
- **在线安全预瞄**：反向段约在 1.55 m 首次检出障碍。1.50 m 预瞄未检出符合现有语义。用例现同时断言 1.50 m 内放行、2.00 m 内拦截，并补齐段位、目标、里程等现场数据。未修改原版在线安全算法。
