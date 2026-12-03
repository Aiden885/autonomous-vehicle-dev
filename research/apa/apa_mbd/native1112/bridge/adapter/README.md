# Typed 1112 input experiment

Register `add_subdirectory(native1112/bridge/adapter)` after ApaRuntime,
inside the existing `APA_BUILD_NATIVE_BRIDGE` guard. Build with the stock
`APA_1112_SDK_ROOT` setting:

```sh
cmake --build build-native --target test_apa1112_input_adapter
ctest --test-dir build-native -R '^apa1112_input_adapter$' --output-on-failure
```

Link `apa::Apa1112InputAdapter` and call `apa::bridge1112::adaptInput` with
the stock assembled `pangu::modules::ApaInput`, actual same-frame yaw
rate and equivalent front wheel angle, and a persistent `StandstillHistory`
for that stream. The wire's applied steering command
is kept separately, not substituted for the wheel measurement. The adapter
preserves CARLA world XY, rear-axle poses, radian angles, full frame IDs,
hard and virtual lines, boundary points, and live footprints with source IDs.
General standstill dwell is measured from consecutive simulation frames whose
signed and 3D speeds both stay below the native standstill threshold. It starts
at zero; duplicate frames earn no time, and discontinuities, motion, a new
task/session, or rejected feedback clear it. Recovery stop dwell is copied
separately and never substitutes for general dwell. The acceleration cap comes
from the compiled 1112 default, not a runtime configuration override.

Pass the adapted value directly to `ApaRuntimeHost::run`. A valid disabled
frame does not need an active parking request. It clears the work in progress
and holds the brakes without latching a fault. A subsequent valid enabled
frame begins a new planning cycle, even with the same task ID.
This is not a wire runtime. The caller owns session boundaries and stop handling
on rejection. On false, the destination is cleared: do not reuse an older
input or actuator command. Planning-only mode, safety faults other than
normal cancellation, and nonempty active stopper geometry remain unsupported.
Nonmatching planner knobs (e.g. turning radius,
tolerances, and shortcut policy) have no destination ports.

The experiment's generated-message library is shared by the adapter and
the typed native DSOs. Do not also embed the static schema archive in the
same process. The standalone `apa1112_bridge` retains its existing link path.
