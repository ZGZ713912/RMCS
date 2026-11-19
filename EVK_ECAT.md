# librmcs-backed EVK EtherCAT component

`rmcs_core::hardware::EvkEcat` uses the C++ librmcs EtherCAT transport, not an
embedded SOEM implementation. The existing `EvkMotorTest` bench component and
its SOEM dependency are retained without changing their behavior. Do not load
both components on the same interface.

## Build from the local SDK

Build `rmcs_msgs` from this worktree first, then `rmcs_core`, with the ROS setup
and existing dependency overlay sourced. Use separate build/install directories
to avoid overwriting an existing vehicle installation. Pass these CMake options:

```text
-DRMCS_ENABLE_EVK_ETHERCAT=ON
-DFETCHCONTENT_SOURCE_DIR_LIBRMCS=/home/noir/Documents/workspace/librmcs/host
```

For an offline SOEM checkout, set both
`FETCHCONTENT_SOURCE_DIR_LIBRMCS_SOEM` (new SDK backend) and
`FETCHCONTENT_SOURCE_DIR_SOEM` (existing bench component).
The released SDK archive currently configured in RMCS does not contain this API;
the local source override is required until a new SDK release is published.

Example configuration: `rmcs_ws/src/rmcs_bringup/config/evk-ecat.yaml`.
Change the interface for the target NUC. NET_RAW/NET_ADMIN are required.
The optional plugin is registered in `rmcs_core/evk_plugins.xml` only when enabled.

## Interfaces

| Interface | Type | Meaning |
| --- | --- | --- |
| `/evk/can` | `rmcs_msgs::CanInterface` | Owned-frame read and validated frame submission |
| `/evk/connected` | bool | SDK session/transport health, not motor feedback freshness |
| `/evk/receive_overflow` | bool | Latched receive-queue overflow |
| `/evk/enabled` | optional bool input | Must be paired and true to admit CAN writes |
| `/evk/reset` | optional bool input | True closes the board and inhibits further operation |

`CanInterface::read(frame)` copies the next received frame. The consumer must
drain the bounded 256-frame queue; overflow inhibits the component and closes
the connection at the next executor update. No motor decoder or controller is
embedded in this generic board component. A device component should route IDs,
validate feedback freshness and produce commands during its normal command phase.

`write(frame)` reports local submission only, never CAN delivery. The writer
must not retain interface functions after the hardware component is destroyed.
Writes are rejected if the executor heartbeat is over 20 ms old. Disarming after
enable, reset and receive overflow are terminal: recreate the component to
reconnect, rather than automatically resuming old commands. A reset clears queued
received frames and destroys the SDK session/transmit queues. The supplied YAML
has no enable producer or motor controller, so it does not send CAN commands.

This does not replace a remote-control safety chain, motor CAN watchdog or power
disconnect. Executor stalls do not imply an immediate motor stop. The 1-ms PDO
timer is a configured target; fresh-command frequency and closed-loop behavior
are not qualified. The current firmware still uses stop-and-wait admission.
