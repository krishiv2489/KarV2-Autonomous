# Final Hardware Integration Check — 2026-12-18

## Result

The repository, corrected firmware candidate, ROS workspace, and non-actuating
connected MCU path are in a coherent state. The original Micro-ROS no-handshake
cause was corrected narrowly: the application now explicitly maps UART0 to
GPIO1/TX and GPIO3/RX at 460800 baud, with no console or text diagnostics on
the binary XRCE stream.

The physical acceptance gates are not all closed. A live Agent session and MCU
telemetry are proven, but the exact application SHA currently running on the
ESP32 was not re-read while the user-owned Agent held the serial device;
`/dev/karv2_rplidar` is absent; the physical motor-power cutoff and no-restart
interlock have not been independently verified; and no powered wheel motion,
NVS write, flash, or ground run was performed in this check.

## Safety boundary observed

- Traction power remained disconnected for the connected logic checks.
- The existing native Agent and user-owned wheel-state monitor were not killed
  or restarted.
- No `arm`, `wheel_test`, drive, calibration commit, NVS write, flash, erase,
  or motor-power operation was issued.
- `config/mission_igvc_draft.yaml` remains disabled with `approved: false`.
- The existing backup set under
  `artifacts/flash_backups/20261218T140937Z/` was preserved. It contains the
  full 4 MiB image, NVS, partition, PHY, factory-app, and checksum artifacts;
  it describes the earlier image and was not overwritten.

## Software and artifact evidence

| Area | Evidence | Result |
|---|---|---|
| ESP-IDF | `./scripts/build_all.sh --mode firmware` in `espressif/idf:v5.5.7` | PASS |
| Corrected app | `364,384 B`, SHA-256 `89d2bc2312ce964172bea2fe390d92f33afb64d3a95d73e2054ae2b773aba549` | Built candidate only; board identity not asserted |
| Bootloader | SHA-256 `cada8c8867e7fb164288c6571a1a82454c14ffb6678a4e7912ec568f37f58a0c` | PASS |
| Partition table | SHA-256 `5e71c3c890e04714daa03b21a0d23953a2dadf9fdf15eec02b886f7b6e9f8c81` | Unchanged |
| Firmware memory | DRAM `65,540/180,736` (`36.26%`), IRAM `61,059/131,072` (`46.58%`), app slot headroom `0x1a70a0` | PASS |
| ROS build | `./scripts/build_all.sh --mode ros --workers 2` | 7 packages finished |
| Full software suite | `artifacts/test_reports/20261218T165211Z` | 7 stages PASS; 20 ROS tests, 0 errors/failures/skips; full course 8/8 in 315.7 s |
| Source hygiene | `git diff --check`; shell `bash -n scripts/*.sh`; native C core with ASan/UBSan | PASS |

The Pi deployment is not tied to the current source revision: the remote
deployment has no `.git` metadata and its installed profile still matches the
pre-geometry copy. The local source and build artifacts are therefore the
authoritative candidate until a deliberate, preservation-first deployment is
authorized.

## Connected runtime evidence

The existing Agent process opened `/dev/karv2_esp32 -> /dev/ttyUSB0` through the
Silicon Labs CP2102 by-id path at 460800 baud. The following graph was observed
without opening a second Agent:

- Node: `/karv2_mcu`
- Topics: `/karv2/mcu/imu`, `/karv2/mcu/status`,
  `/karv2/mcu/wheel_command`, `/karv2/mcu/wheel_state`
- Services: `/karv2/mcu/arm`, `/karv2/mcu/config`, `/karv2/mcu/stop`,
  `/karv2/mcu/wheel_test`
- Status sample: `state=DISARMED`, `fault_flags=0`,
  `motor_output_ready=true`, `encoders_ready=true`, `imu_ready=true`,
  `ppr_calibrated=false`, `physical_inhibit=UNKNOWN`,
  `config_generation=0`, `config_persisted=false`, watchdog `300 ms`,
  reversal deadtime `80 ms`, max duty `35%`, max RPM `75`.
- Wheel sample: all four encoder channels valid, all requested/applied duty
  zero, `DIR_ZERO`, `rpm_valid=false`, and measured RPM `NaN`; this is the
  correct disarmed single-channel-encoder state, not signed motion evidence.
- IMU sample: `WHO_AM_I=0x70`, address `0x68`, `valid=true`, positive-Z gravity
  acquisition, and temperature around `32 C`.
- Bounded ROS observations: status about `3.97 Hz`, wheel state about
  `22.9 Hz`, and IMU about `29.8 Hz`. The first matches the nominal 4 Hz
  setting; the latter two are below the configured 25/40 Hz targets and need
  a rate investigation before being called acceptance-compliant.

This proves application-level serial communication, XRCE session/entity
creation, sensor acquisition, and the safe disarmed state. It does not prove
the exact flash hash, RPLIDAR operation, physical inhibit release, or motor
behavior.

## Execution trace and effective configuration

The actual source path is:

1. `app_main()` first forces GPIO23 and all eight PWM outputs low, suppresses
   ESP-IDF logs, loads defaults/NVS without erasing on failure, initializes
   motor hardware and sensors, starts the motor task, registers the custom
   transport, and starts `uros_task()`.
2. `uros_task()` pings the Agent in `UROS_WAITING_AGENT`, creates one node,
   three publishers, one subscription, four services, and a five-handle
   executor only after a successful ping.
3. The connected state publishes the preallocated WheelState, ImuRaw, and
   McuStatus messages, spins the executor, and pings the Agent periodically.
   Publish failure or ping loss enters the deliberate agent-loss path, drops
   motion authority, destroys entities, and returns to waiting.
4. The UART callback uses `UART_NUM_0`, 8N1, no parity, no hardware flow
   control, 2048-byte RX/TX buffers, and explicit `uart_set_pin(GPIO1, GPIO3,
   -1, -1)`. It does not write diagnostic text.

The effective generated configuration was checked in both `firmware/sdkconfig`
and generated Micro-XRCE headers:

| Setting | Effective value |
|---|---|
| UART | `UART_NUM_0`, TX GPIO1, RX GPIO3 |
| Baud | `460800` |
| Console/logging | `CONFIG_ESP_CONSOLE_NONE=y`, bootloader and default logs none |
| Transport | `RMW_UXRCE_TRANSPORT_CUSTOM`, `UCLIENT_PROFILE_CUSTOM_TRANSPORT`, stream framing |
| MTU/history | MTU `512`, RMW history `2`, generated stream history `4` |
| Entities | 1 node, 4 publishers, 2 subscriptions, 4 services, 0 clients |
| Sensors | PCNT rising edge only, 1 us glitch filter; I2C0 GPIO21/22 at 100 kHz |
| NVS | schema-checked dual-slot CRC blobs; init/load failure falls back to safe RAM defaults and never blindly erases |
| GPIO safety | Existing FL/FR/RL/RR PWM/encoder assignments and GPIO23 enable preserved; GPIO4 inhibit feedback remains disabled/UNKNOWN |

The vendor component's checked-in example `colcon.meta` contains UDP example
defaults, but the effective application build uses `firmware/app-colcon.meta`;
the generated headers confirm custom transport rather than UDP or serial
profile transport. No baud value is generated by Micro-XRCE; the baud is owned
by the custom UART callback and the Agent command.

## Geometry and calibration state

The canonical profile is now revision 2 and the measured envelope is propagated
through the URDF wheel positions, Nav2 costmap footprints, mission finish
envelope, and simulation LiDAR origin:

- Frame: `0.340 x 0.240 x 0.150 m`.
- Wheel diameter/radius: `0.070/0.035 m`; axle-centre wheelbase `0.220 m`.
- Tyre width `0.040 m`; physical wheel-centre track `0.310 m`; nominal outer
  wheel envelope `0.290 x 0.350 m`.
- `base_footprint` is ground-centred and `base_link` is axle-centred at
  `z=0.035 m`; wheel joints are FL `(0.110,+0.155)`, FR `(0.110,-0.155)`,
  RL `(-0.110,+0.155)`, RR `(-0.110,-0.155)`.
- The approximate `0.090 m` frame-platform underside is recorded as provisional
  and is not treated as minimum obstacle clearance.
- Effective skid-steer track remains `0.300 m` provisional until a controlled
  rotation test.
- The IMU board measurements are recorded as a provisional lateral/height
  transform; the actual chip x-offset and RPY mounting transform remain open.
- LiDAR placement is now the central provisional `[0, 0, 0.215] m` relative to
  axle-centred `base_link`, but the optical scan-plane height and orientation
  still require verification.
- The ten-revolution encoder report maps to canonical order
  `FL=199, FR=200, RL=203, RR=199`, suggesting approximately 20 PPR. It is not
  accepted: repeat samples and the rising-edge convention must be confirmed;
  profile PPR remains `[0,0,0,0]` and the live MCU correctly reports
  `ppr_calibrated=false`.

## Gate disposition

| Gate | Current disposition |
|---|---|
| G0 | Source, dependency, Pi, CP2102, stable ESP32 path, and backup inventory checked; RPLIDAR/safety wiring pending |
| G1 | PASS for corrected build and software/simulation regression |
| G2 | Partial connected MCU logic evidence only; not accepted because exact image identity, RPLIDAR, physical cutoff proof, and full TF checks are open |
| G3 | Not run; no lifted powered wheel test, cutoff/no-restart test, or motor actuation authorized |
| G4 | Not run; repeat PPR, IMU bias/orientation, effective track, PID, and NVS commit/readback open |
| G5 | Not run; no ground crawl, braking, slip, thermal, or Pi power acceptance |
| G6 | Not run physically; simulation mapping/localization/fault evidence passed |
| G7 | Not run; terrain and minimum-clearance inspection open |
| G8 | Not run; draft mission remains unapproved and course survey/rules confirmation open |

The safe next authorized slice is: preserve the current backup, stop the Agent
only under operator control if exact image readback is required, use the
repository backup-first flash procedure for a reviewed candidate if deployment
is authorized, reconnect the Agent at 460800, verify the app hash and live
telemetry, then separately identify/reconnect the RPLIDAR. Do not proceed to
motor power or wheel motion until the physical cutoff and no-restart interlock
are independently verified and the relevant gate is explicitly authorized.
