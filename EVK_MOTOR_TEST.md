# EVK GM6020 bench preparation

Branch: `test/evk-ethercat-motor`, based on RMCS main `a27e3d14`.
Do not run on a vehicle or with an unsecured motor. Starting the component
automatically commands +1 rad/s once fresh motor feedback arrives. No RC switch
or arming input is required. Gains are conservative initial bench values, not tuned.

## Wiring and protocol

- EVK IN to dedicated Ethernet adapter `enp0s20f0u9u4`.
- EVK J7 CAN to GM6020 ID 1, classic CAN 1 Mbps, correct termination.
- Current-control protocol: command 0x1fe slot 0, feedback 0x205.
- Current limit 0.3 A (hard parameter ceiling 0.5 A), target ceiling 1 rad/s.
- Other slots in the command frame are always zero. Do not share this test bus
  with other actuators. GPIO/IMU/remote control are not part of this bench.

## Build

In the existing RMCS container, source `/opt/ros/jazzy/setup.bash` and an existing
RMCS workspace install for dependencies. Build this worktree's rmcs_core with
separate `--build-base` and `--install-base` (verified `/tmp/evk-rmcs-build` and
`/tmp/evk-rmcs-install`). SOEM 1.4 is pinned via FetchContent. For offline sources
set `FETCHCONTENT_SOURCE_DIR_SOEM` and `FETCHCONTENT_SOURCE_DIR_LIBRMCS`.
`CMAKE_POSITION_INDEPENDENT_CODE=ON` is needed for static SDK dependencies.

## Start (causes motion)

Use this worktree's config, not an installed vehicle config. Source the isolated
`/tmp/evk-rmcs-install/setup.bash` last. Launch the normal RMCS executor using
`rmcs_ws/src/rmcs_bringup/config/evk-motor-test.yaml` as its ROS parameter file.
The Ethernet master needs NET_RAW and NET_ADMIN; real-time scheduling privileges
and measured cycle timing are required before claiming deterministic 1 kHz.
No actual motor execution or timing acceptance has been performed yet.

Reset: ROS Trigger service `/evk_motor_test/reset`. It requests zero current,
clears PI state, reconnects and automatically resumes after fresh feedback.
Executor heartbeat older than 20 ms, feedback older than 20 ms, invalid dt,
WKC loss, transfer admission timeout or >10 ms scheduling slip inhibit output or
reconnect. Reconnection retries every 500 ms until shutdown. WKC faults are not
hidden by blindly replaying old queued torque commands.

Firmware must be the latest librmcs EVK package: after 20 ms without fresh SM2,
it pauses output and flushes peripheral queues, retaining the short-lived session;
the host rebuilds the network/new epoch on faults. A 4-second lease still expires.
The board cannot transmit a stop frame across a broken wire or guarantee motor
power removal: the motor's own CAN watchdog and an accessible power disconnect
remain necessary. Firmware has not been flashed during the preparation-only task.

## Evidence and remaining acceptance

- rmcs_core compiled and installed in the existing ROS Jazzy container.
- Offline PI test covers saturation, reset, NaN and scheduling gaps.
- Firmware unit tests cover session preservation on brief outage and deduplication.
- Required next: flash latest image, verify plugin loading without a powered motor,
  verify CAN command/feedback on analyzer, then secured motor low-current tuning.
- Not yet proven: real hardware 1 kHz cadence, stable 1 rad/s, hot unplug/replug,
  process kill and power-cycle behavior. Do not describe these as passed.

## Latest bench findings

The latest firmware was flashed and verified. The plugin loaded with a temporary
zero-target, zero-gain configuration (no intentional motion). The executor itself
updated around 1 kHz. This is NOT the EtherCAT transaction rate.

On the current RTL8152 adapter, a Python send/receive PDO transaction measured
5.750 ms median, 6.167 ms p99 (200 samples); a short raw BRD measured 0.828 ms
median, 0.949 ms p99 (100 samples). The C++ master could not sustain its 1-ms
schedule, even with overlapping PDO mapping; the >10-ms cumulative-lag protection
repeatedly stopped output and retried. Increasing receive timeout removed some
WKC failures but did not fix transaction latency. The GM6020 was not started.

Next step is a dedicated onboard/PCIe Ethernet port, or further packet-size and
driver diagnosis. Do not disable safety checks or call this a successful 1-kHz
motor run. No closed-loop velocity tuning has been performed.
