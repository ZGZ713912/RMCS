# EVK GM6020 bench preparation

## Steering cascade and timing bench

`evk-steering-test.yaml` selects the angle -> velocity -> torque cascade used by
`SteeringWheelController`. Reference gains come from `sentry.yaml`: angle P=30,
velocity P=0.15, I=D=0. The velocity loop output is Nm, converted to current with
the GM6020 constant 0.741 Nm/A. The bench adds a 1 rad/s reference limit and 0.3 A
current limit. These vehicle gains are references, not tuned or qualified for an
unloaded motor. The target is +0.5 rad from the first received encoder position;
encoder wrap is unwrapped, rather than applying the vehicle's wheel-flip symmetry.
Both loops reset on stale feedback, reset, shutdown or communication failure.
The previously removed 2 rad/s overspeed stop remains disabled.

Start explicitly (causes motion; stops hardware loop after 10 seconds):

```bash
sudo -n /usr/local/bin/rmcs-with-network /bin/bash -c \
  'source /home/ubuntu/env_setup.bash; exec ros2 launch rmcs_bringup rmcs.launch.py robot:=evk-steering-test'
```

At completion, `Timing` reports actual PDO frequency, admitted new CAN-command
frequency, feedback frame frequency and start lateness counts (>100 us).
The three distributions report host-observed p50/p99/max in microseconds:

- `PDO start interval`: worker iteration intervals, including the initial sample.
- `PDO send/receive`: SOEM exchange call duration, not MCU processing latency.
- `CAN software admission ACK`: command creation to the observed board ACK,
  not physical CAN completion or command-to-motor-response latency.

Feedback may arrive in batches; its rate is frame throughput, not evidence of
uniform fresh samples. Stop-and-wait admission can require multiple PDOs per
command: PDO near 1000 Hz does not prove new commands at 1000 Hz. Host receive
timestamps cannot establish motor sample age or true end-to-end latency without
board/motor timestamps or external capture. Compare command ACK Hz, interval p99
and max, lateness, WKC/admission faults and full test duration separately. A single
10-second run is preliminary evidence, not long-duration real-time acceptance.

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

### Persistent development-container network permissions

Use `launch-rmcs` from the container's normal `ubuntu` terminal. The launcher
automatically uses `/usr/local/bin/rmcs-with-network` when NET_RAW/NET_ADMIN are
missing. The helper drops back to `ubuntu` with ambient network capabilities,
which are inherited by ROS launch and the executor. It does not set capabilities
on build outputs or run the development terminal as root. Starting this bench
still causes motion when fresh motor feedback is available.

The helper is included in newly built development images and installed by the
Dev Container post-create hook. For an existing container, install it once:

```bash
bash /workspaces/RMCS/.devcontainer/scripts/setup-network-permissions.sh
```

Host networking and the capability bounding set must permit NET_RAW/NET_ADMIN.
The existing privileged configuration is retained for other hardware; adding
`cap_add` alone does not grant effective capabilities to ordinary-user processes.
The helper relies on the development image's existing passwordless sudo policy;
it is not intended as a production privilege-isolation boundary. Network
capabilities apply to the shared network namespace, not exclusively to `eno1`.

Direct `ros2 launch` calls bypass the automatic launcher. To use one explicitly:

```bash
sudo -n /usr/local/bin/rmcs-with-network /bin/bash -c \
  'source /home/ubuntu/env_setup.bash; exec ros2 launch rmcs_bringup rmcs.launch.py robot:=evk-motor-test'
```

Do not apply file capabilities to `rmcs_executor`: secure dynamic loading can
ignore ROS's `LD_LIBRARY_PATH`, and rebuilding may discard file capabilities.
This configuration fixes raw-network access only, not CAN admission timeouts.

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
