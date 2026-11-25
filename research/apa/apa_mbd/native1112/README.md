# APA 1112 接入与回归

`vendor/apa/apa` 的生产文件与 `apa_1112.zip` 逐字节一致。原压缩包、原审查目录和 CARLA Bridge 未修改。测试目录中保留的诊断和附加回归不算生产源码；可运行 `python3 tests/check_apa1112_baseline.py` 分开校核。

## 两个入口

- **MBD 组件调用**：`ApaPlanning` 通过 `GenerateCandidates` 调度四类原生几何、搜索和泊出，保留 MBD 输入输出包装。开启原生运行选项后，规划候选会检查带版本号的实时障碍物多边形与速度，`ApaControl` 使用原版在线预测扫掠；实时场景出错、失去更新或没有原生后端时不会放行。未声明实时场景的调用走离线静态检查。暂不发布未经原版复核的恢复前缀；完整脱困仍由下述原生运行入口负责。MBD 的状态机、跟踪和执行器与原版运行入口仍不同。
- **CARLA Bridge 通信**：`apa1112_bridge` 直接复用原版任务状态机、跟踪与预测控制、异步规划进程和 ZeroMQ 收发。独立入口只替代 Pangu 调度与发布包装，不通过上面的 MBD `ApaSystem`。协议仍是 `0.13.0`，默认连 `tcp://127.0.0.1:5701`、绑定 `tcp://127.0.0.1:5702`，可用原有 `GAASD_CARLA_INPUT_ENDPOINT`、`GAASD_CARLA_OUTPUT_ENDPOINT` 覆盖。不要和原 Pangu APA 进程同时占用默认端口。

## 构建与运行

从 `apa_mbd` 目录运行，`PANGU_DEPS` 指向同时含 `thirdparty/X86` 和 `common/os_adapter/icvos/X86/sdk` 的 Pangu dependencies 目录。离线测试需要 Python 3、pyzmq；额外跑原版 Bridge 接收器测试时，需要 Pillow。

```sh
cmake -S . -B build-native -DAPA_BUILD_NATIVE_BRIDGE=ON \
  -DAPA_1112_SDK_ROOT="$PANGU_DEPS"
cmake --build build-native -j
ctest --test-dir build-native --output-on-failure
build-native/bin/apa1112_bridge native1112/vendor/apa/apa/conf/apa.pt
```

给 CMake 额外设置 `-DAPA_1112_CARLA_BRIDGE_DIR=<原版 carla_bridge_apa.py 所在目录>` 后，回归还将把真实收发的 JSON 回包送入未修改的 Bridge `accept_control()`，用离线桩记录车辆控制调用。回归用私有 IPC 套接字，不启动 CARLA，也不会驱动车辆。

## 原版失败项

- **搜索方向**：删除靠近原点但与保留起点不同的采样后，留下了单步有符号里程，导致首段几何位移与里程不一致。原有路径结构门拒绝此候选，方向断言保留失败。本次按原版交付不修改采样。另一个附加回归的严格直线泊出假设，在原版选择末段前进修正时不成立，独立跟踪。
- **在线安全预瞄**：反向段约在 1.55 m 首次检出障碍。1.50 m 预瞄未检出符合现有语义。用例现同时断言 1.50 m 内放行、2.00 m 内拦截，并补齐段位、目标、里程等现场数据。未修改原版在线安全算法。
