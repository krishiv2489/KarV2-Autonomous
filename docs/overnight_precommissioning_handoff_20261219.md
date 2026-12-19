# KarV2-Autonomous — Overnight Pre-Commissioning Handoff

**Evidence cutoff (UTC):** 2026-12-19T03:57Z
**Target:** `krishiv@krishiv-pi.local` (`/home/krishiv/KarV2-Autonomous`)
**Safety state:** traction/motor power disconnected; no flash, NVS erase, arm, wheel motion, or traction motor test was performed. A supervised LiDAR start-motor service call was used only to verify the sensor data path.

## Outcome

The software and logic-only Raspberry Pi/ESP32 pre-commissioning slice is complete and reviewed. The corrected ESP32 image is physically present, the native micro-ROS Agent now completes the client session and creates the MCU ROS entities, and the deployed Pi source/configuration passes the latest target-side regression suite.

The system is ready for supervised logic and sensor commissioning. It is **not** ready for traction power, ground motion, calibration acceptance, or competition operation.

## Root cause and correction

The original no-handshake failure had two separately verified facts:

1. The old ESP32 image did not explicitly map the UART0 transport to TX GPIO1/RX GPIO3. The narrow firmware correction added that mapping without changing the 460800 baud rate, GPIO assignments, motor safety behavior, or binary-stream logging policy.
2. After the corrected image was present, the live Agent session was visible only when the host ROS DDS domain was `0`; the project scripts had defaulted to `42`. With the native Agent at domain `0`, the MCU node and topics appeared immediately. This is the current host-side runtime root cause; baud-rate randomization was not used.

The detailed trace from `app_main` through hardware initialization, transport registration, Agent ping/session creation, and ROS entity creation is in [`docs/microros_runtime_investigation_20261218.md`](microros_runtime_investigation_20261218.md).

## Evidence

| Item | Result |
|---|---|
| Firmware build | ESP-IDF `5.5.7`; app `364,384 B`; SHA-256 `89d2bc2312ce964172bea2fe390d92f33afb64d3a95d73e2054ae2b773aba549` |
| Physical image | Read-only readback from `0x10000`, first `364,384` bytes hash exactly matches the candidate; ESP32-D0WD-V3 rev 3.1, detected 4 MB flash |
| Deployment preservation | Latest backup: `/home/krishiv/KarV2-Autonomous_backups/pre_deploy_20261219T032947Z.tar.gz` |
| Profile identity | Local and Pi `robot_profile.yaml`: `d417120b3332876151aff54276b30845fad835b42ba6cbd189b5d04979166b89` |
| Local regression | `artifacts/test_reports/20261219T033223Z`: 22 tests, 0 errors/failures/skips; firmware sanitizers and doctor passed |
| Pi regression | `artifacts/test_reports/20261219T033243Z`: 22 tests, 0 errors/failures/skips; firmware sanitizers and doctor passed |
| Complete simulation | Local `artifacts/test_reports/20261219T025904Z` and Pi `artifacts/test_reports/20261219T030759Z`: full course `8/8`, `PARK/DONE + STOP_LATCHED` |
| Live Agent | Native Agent at 460800 baud, `ROS_DOMAIN_ID=0`; XRCE session and `/karv2_mcu` entities created |
| Live MCU rates | Status `3.98 Hz`/4 target; wheel `23.60 Hz`/25 target; IMU `31.60 Hz`/40 target; timestamps monotonic |
| Live LiDAR | Health `OK`; real `/scan` samples; observed `7.00 Hz`/10 target; rate acceptance blocked by USB power instability |
| Live safety state | `DISARMED`; `physical_inhibit=UNKNOWN`; `ppr_calibrated=false`; no motor power |

## Remaining blockers

- The IMU stream is fresh and monotonic but below its configured target (`~31.6 Hz` observed versus `40 Hz`). Investigate this under supervised logic/sensor conditions before accepting sensor-rate health; do not alter baud or transport framing as a guess.
- The RPLIDAR was connected during the live follow-up. Its S/N is `C9DBED95C4E493CBA5E69EF0580B4B6F`, firmware `1.29`, health is `OK`, and real `/scan` messages were received. The observed scan rate was approximately `7.0 Hz` versus the `10 Hz` target.
- Starting the LiDAR produced repeated Pi `Undervoltage detected!` kernel events, CP210x timeout errors, USB disconnect/re-enumeration, and a transient `/dev/ttyUSB1` disappearance. The project path aliases followed the physical USB paths, but the tty numbers swapped. This is an unresolved power/USB stability issue.
- `physical_inhibit` is `UNKNOWN`, not proof of a physical cutoff. Independent motor-power cutoff and no-restart interlock are unverified.
- `ppr_calibrated=false`; encoder PPR, IMU bias/axis, track geometry, PID/step response, and NVS commit/readback are pending supervised calibration.
- G3–G8 remain not run. The mission draft remains `approved: false` and is not eligible for a live competition run.

## Morning supervised sequence

Keep traction power disconnected and use the persistent ESP32 path. In one terminal, start the external Agent:

```bash
cd /home/krishiv/KarV2-Autonomous
set +u
source /opt/ros/jazzy/setup.bash
source /home/krishiv/uros_ws/install/setup.bash
source /home/krishiv/KarV2-Autonomous/ros_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=0
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/karv2_esp32 -b 460800 -v4
```

In a second terminal, after confirming the Agent owns the serial port:

```bash
cd /home/krishiv/KarV2-Autonomous
set +u
source /opt/ros/jazzy/setup.bash
source /home/krishiv/uros_ws/install/setup.bash
source /home/krishiv/KarV2-Autonomous/ros_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=0
./scripts/bringup.sh --mode bench --mcu-port /dev/karv2_esp32 --mcu-baud 460800 --launch-agent false --launch-lidar false
```

While that remains DISARMED, run:

```bash
ros2 run karv2_tools karv2 diagnostics --duration-s 10
```

Do not treat `--require-scan` as accepted until the Pi power path is stable and the scan rate remains within tolerance. Do not connect traction power or issue arm/motion commands until the operator has explicitly authorized the next stage and the physical cutoff/interlock has been checked.

## Reference files

- [`docs/RUNBOOK.md`](RUNBOOK.md) — exact deployment, Agent, bringup, calibration, and shutdown sequence.
- [`docs/COMMISSIONING.md`](COMMISSIONING.md) — gate-by-gate supervised commissioning requirements.
- [`docs/CALIBRATION.md`](CALIBRATION.md) — fresh-telemetry and readback-gated calibration workflows.
- [`docs/microros_runtime_investigation_20261218.md`](microros_runtime_investigation_20261218.md) — runtime trace and root-cause evidence.
- [`STATUS.md`](../STATUS.md) — current evidence and physical gate status.
