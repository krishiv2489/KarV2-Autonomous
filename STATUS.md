# KarV2-Autonomous Project Status

**Generated (UTC):** `2026-12-17T11:38:21Z`
**Target Platform:** Raspberry Pi 5 (4 GB RAM, Ubuntu Server 24.04 ARM64, ROS 2 Jazzy) + ESP32S NodeMCU (`esp32` / ESP-WROOM-32) + Slamtec RPLIDAR A1M8 + MPU6500/MPU6050 IMU
**Legacy Reference Checkpoint (read-only, unmodified):** `~/KarV2-Studio` @ `8ca379f` (working tree was already dirty; no target task edits were made there)

## 0. Current Session Verification

- Read the complete `KarV2-Autonomous_ANTIGRAVITY_MASTER_PROMPT.md` and treated it as the implementation authority.
- Rendered and visually inspected the supplied one-page course PDF. The draft profile records the observed `14 m x 10 m` overall field, `12 m x 8 m` active field, NAV STOP, static box, ramp/uneven terrain, STOP ACTION, and PARK/FINISH sequence; all coordinates and rule values remain explicitly unapproved until surveyed.
- Audited the existing KarV2-Studio, KarV2-Control, and RoboFest-6.0-IGVC repositories read-only. No legacy repository was modified, stashed, reset, or overwritten.
- Hardened the integrated target stack with an explicit live `physical_inhibit == RELEASED_RUN` autonomy gate, a shared `SupervisorStatus.physical_inhibit` contract, truthful UNKNOWN handling, complete detected-flash recovery snapshots before any authorized flash, and final PARK completion bookkeeping.
- The current Pi session is reachable as `krishiv-pi.local` (`192.168.1.17`); the local `karv2` SSH alias still points at the stale `10.47.12.51` address. The latest verified software candidate at `243513f852ca0b9f4aabc2ab97f4e15e5bdebc9d` was deployed to `/home/krishiv/KarV2-Autonomous` through the preservation-first deployment script. The remote directory is a deployed snapshot without `.git`, so it has no independent Git HEAD; the local repository HEAD at final handoff is authoritative.
- Current Pi preflight: Ubuntu 24.04.5, kernel `6.8.0-1068-raspi`, `aarch64`, 3.9 GiB RAM with approximately 3.6 GiB available, 6.9 GiB free on `/`, no swap, and `39.1 C` at inspection. Native `./scripts/build_all.sh --mode ros --workers 2` completed with `Summary: 7 packages finished`.
- The complete native ARM64 regression suite passed in remote report `artifacts/test_reports/20261217T111359Z`: 20 ROS tests with 0 errors/failures/skips, simulation TF/Nav2 progression and STOP latch, mapping/SLAM/fault/CLI E2E, and the full draft course `8/8` in `318.6 s` with `PARK/DONE + STOP_LATCHED`. No ESP32, RPLIDAR, motor-power circuit, or powered wheel hardware was attached. No firmware was flashed and no physical wheel or motor actuation was performed.
- The current candidate also hardens the ARM-to-MCU watchdog handshake with an immediate zero-velocity session keepalive, removes one-shot ROS service-discovery decisions from STOP/CLEAR/mission-command CLI paths, and gives the software-only E2E readiness observer a 60 s startup window for a loaded Pi-class graph. These changes are now revalidated on the Pi in simulation only.

---

## 1. Environment & Pinned Dependency Matrix

- **Development Host:** Linux x86_64 (`Python 3.14.2` host, containerized Jazzy/IDF builds)
- **ROS 2 Build/Test Runtime:** `karv2-robotics-jazzy:runtime` (ROS 2 Jazzy + Nav2 + `slam_toolbox` + `robot_localization` + `xacro`)
- **ESP32 Toolchain Container:** `espressif/idf:v5.5.7` (ESP-IDF 5.5, `xtensa-esp32-elf-gcc 14.4.0`, `esptool v4.14.0`, `IDF_COMPONENT_MANAGER=0`)
- **micro-ROS Agent target:** native Jazzy Agent is installed under `/home/krishiv/uros_ws/install/micro_ros_agent` on the Pi. `rosdep check --from-paths src --ignore-src --rosdistro jazzy` passed; the Agent executable is an ARM64 ELF, and `ros2 pkg prefix micro_ros_agent` plus `ros2 run micro_ros_agent micro_ros_agent serial --help` pass. Agent source revisions are `micro_ros_setup` `38bab801097c7c826a80acd08f9e5e1833d9c9bb` and `micro-ROS-Agent` `81c801d913ee5a763f200cf26a39b860a2c491e5`; the pinned ESP32 component remains `5cd71f525eedc1e59a48e3a12184ba75b60b05b7`.
- **Pinned External Sources:**
  - `Slamtec/sllidar_ros2`: `34300099fadfc772965962dec837bf436706188f` (`ros_ws/src/sllidar_ros2`)
  - `micro-ROS/micro_ros_espidf_component` (`jazzy`): `5cd71f525eedc1e59a48e3a12184ba75b60b05b7` (`firmware/components/micro_ros_espidf_component`)
- **Physical Hardware Attached During Current Verification:** ESP32/RPLIDAR/motor hardware none (`serial_devices: []`). `lsusb` shows only Pi USB root hubs; `/dev/serial/by-id`, `/dev/serial/by-path`, `/dev/ttyUSB*`, `/dev/ttyACM*`, and `/dev/karv2_*` are absent. The udev rules are not installed. No flash or motor actuation was performed.

### C. Raspberry Pi 5 ARM64 Target Preflight

- SSH target: `krishiv@krishiv-pi.local` (`192.168.1.17`; `karv2` alias remains stale), 4 Cortex-A76 CPUs, 3.9 GiB RAM, approximately 3.6 GiB available, no swap, 6.9 GiB free on `/`, and `39.1 C` at inspection.
- OS/runtime: Ubuntu 24.04.5, kernel `6.8.0-1068-raspi`, `aarch64`, `/opt/ros/jazzy` present, `rmw_fastrtps_cpp` installed and selected by the deployed scripts.
- Current confirmed native deployment/build: preservation-first `scripts/deploy_pi.sh`, pinned `sllidar_ros2` import, `./scripts/build_all.sh --mode ros --workers 2` — `Summary: 7 packages finished`. The pre-deploy archive is `/home/krishiv/KarV2-Autonomous_backups/pre_deploy_20261217T110446Z.tar.gz`; remote config/map SHA-256 values match the local candidate.
- Current Pi resources: 3.9 GiB RAM, approximately 3.6 GiB available, 6.9 GiB free on `/`, `39.1 C` at initial inspection, and no swap. `vcgencmd` power/throttle status remains unavailable because the user cannot access `/dev/vcio`.
- The current candidate’s complete native Pi suite passed in `artifacts/test_reports/20261217T111359Z`: all seven stages, 20 ROS tests, ARM64 sim/mapping/fault/CLI checks, and full course `8/8` in `318.6 s` with `PARK/DONE + STOP_LATCHED`.
- Target doctor: PASS for profile/disk/serial preflight; no persistent serial adapters; `ppr_calibrated=false` and the draft mission remains blocked. Native Agent installation is complete in the user workspace, but privileged udev/systemd/dialout setup was not run.

---

## 2. Build & Measured Artifact Status

### A. ESP32 Firmware (`firmware/` -> `esp32`, ESP-IDF 5.5 + micro-ROS Jazzy)
Built via `./scripts/build_all.sh --mode firmware --clean` (`artifacts/firmware_manifest.json`, `2026-12-16T17:52:41Z`):

| Artifact | Size | Free Headroom | SHA-256 |
|---|---|---|---|
| `firmware/build/bootloader/bootloader.bin` | `18,320 B` (`0x4790`) | `0x2870 B` (`36%`) | `0401af66ad1a2653c2845a38e5cdeff282ab6d699bf5f1e28e9349018a041745` |
| `firmware/build/partition_table/partition-table.bin` | `3,072 B` | N/A | `5e71c3c890e04714daa03b21a0d23953a2dadf9fdf15eec02b886f7b6e9f8c81` |
| `firmware/build/karv2_autonomous_mcu.bin` | `364,320 B` (`0x58f20`) | `0x1a70e0 B` (`83%` of `2 MB` app slot) | `6f2f41103dead73a0479e3085c06b6351322d215e705ba9e7840199d15d90de7` |

- **Memory Usage (`idf.py size`):**
  - `DRAM`: `65,540 / 180,736 B` (`36.26%` used, `115,196 B` free)
  - `IRAM`: `61,059 / 131,072 B` (`46.58%` used, `70,013 B` free)
  - `Flash Code (.text)`: `210,306 B`, `Flash Data (.rodata + .appdesc)`: `48,208 B`
- **UART0 & Telemetry Budget Verified in `firmware/sdkconfig` & `karv2_interfaces`:**
  - `CONFIG_ESP_CONSOLE_NONE=y`, `CONFIG_BOOTLOADER_LOG_LEVEL_NONE=y`, `CONFIG_LOG_DEFAULT_LEVEL_NONE=y` (zero console bytes corrupting XRCE-DDS frames on UART0)
  - `CONFIG_KARV2_MICROROS_UART_BAUD=460800`, `WHEEL_STATE_PERIOD_MS=40` (`25 Hz`), `IMU_PERIOD_MS=25` (`40 Hz`), `STATUS_PERIOD_MS=250` (`4 Hz`)
  - Measured serialized CDR message payloads: `WheelState=160 B`, `ImuRaw=68 B`, `McuStatus=84 B`, `WheelCommand=48 B`

### B. ROS 2 Jazzy Workspace (`ros_ws/`)
All 7 packages built and installed cleanly in `ros_ws/install/`:
- `karv2_interfaces` (frozen `.msg`/`.srv` shared via symlink into `firmware/extra_ros_packages/karv2_interfaces`)
- `karv2_description`
- `karv2_base`
- `karv2_bringup`
- `karv2_mission`
- `karv2_tools`
- `sllidar_ros2`

---

## 3. Automated Verification Results (Software & Simulation Only)

- **Shell Script Syntax (`bash -n scripts/*.sh`):** `PASS`
- **Firmware Pure-C Core (`gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined`):** `PASS` (`artifacts/test_control_core`) — covers boot safe state, watchdog, reversal deadtime, `STOP` latch precedence, PID closed-loop/slew, encoder uncalibrated guard, dual-slot NVS CRC encode/decode.
- **Complete reproducible software report (`KARV2_DOCKER_NETWORK=host ./scripts/test_all.sh`):** `PASS` in `artifacts/test_reports/20261217T034348Z`; all seven stages passed for this candidate. `scripts/test_all.sh` retains `bridge` as its default and now exposes the bounded `KARV2_DOCKER_NETWORK` override for hosts where Docker cannot create bridge veth pairs. This report uses the same pinned Jazzy image with `--network host`, so it is host evidence, not Pi/ARM64 evidence.
- **ROS 2 Jazzy Unit & Config Tests (`colcon test` across all KarV2 packages):** `PASS` in the final report (`Summary: 20 tests, 0 errors, 0 failures, 0 skipped` — `karv2_base`: 5, `karv2_bringup`: 2 + ctest wrapper, `karv2_description`: 2 + ctest wrapper, `karv2_mission`: 4, `karv2_tools`: 5). The base integration test now explicitly verifies an immediate session-bearing ARM keepalive.
- **Offline Doctor Gate Validation (`./scripts/doctor.sh --offline --json`):** `PASS` (cleanly fails closed for missing physical `/dev/ttyUSB*` and uncalibrated `PPR = [0,0,0,0]`, and keeps `mission_igvc_draft.yaml` blocked for live runs).
- **17-Node Full-Stack Simulation Bringup (`tests/test_e2e_sim_bringup.py` launching `karv2_bringup.launch.py mode:=sim allow_sim_draft:=true`):** `PASS` — five consecutive runs in the rebuilt Jazzy/Fast DDS runtime verified DISARMED boot, the full `map -> odom -> base_footprint -> base_link -> laser/imu_link` TF chain, active Nav2 lifecycle servers, operator `CMD_START` arming + Nav2 progression (`start_x=1.50 -> progressed_x=1.86` typical), and `CMD_ABORT` -> `STATE_STOP_LATCHED`.
- **Mapping Lifecycle, Live CLI & Fault-Injection E2E (`tests/test_e2e_mapping_and_faults.py`):** `PASS` for the current candidate — verifies `mode:=mapping` (`slam_toolbox` `active [3]`, `/map` published, `map -> base_footprint` TF ready), mission TF-loss pose-trust rejection despite recent `/amcl_pose`, live `karv2 status` / `mission status` / `mission start` / `stop` / `clear` / `arm` CLI roundtrips, service-discovery-safe STOP/CLEAR behavior, and finite-Twist `NaN` rejection on `/cmd_vel_safe`.
- **Full 8-Checkpoint Simulation Course Verification (`tests/test_e2e_full_course.py`):** `PASS` for the current candidate — the unified report autonomously completed `START -> NAV_STOP -> DWELL_1 -> AVOID_BOX -> TERRAIN -> TURN -> STOP_ACTION -> DWELL_2 -> PARK -> STATE_DONE` in `318.2 s`, with `8/8` checkpoints, `step_index=8`, PARK/DONE, and supervisor `armed=False`, `STATE_STOP_LATCHED`.
- **Pi 5 ARM64 Native Simulation E2E:** `PASS` — current deployed candidate; report `artifacts/test_reports/20261217T111359Z`; TF/Nav2 progression, STOP latch, mapping/SLAM lifecycle, fault injection, CLI, and full course `8/8`/`318.6 s` passed. This remains software/simulation evidence only.
- **Live Competition Mission Draft Safety:** `config/mission_igvc_draft.yaml` retains `approved: false` and explicit `rules_confirmation` `null`/`"unconfirmed"` fields; live mode rejects execution until field-surveyed and rule-confirmed.

---

## 4. Physical Acceptance Gates (Hardware & Competition Course)

| Gate | Status | Notes / Blocking Requirements |
|---|---|---|
| **G0** | `PASS (Host + Pi software/Agent preflight)` / `PENDING (physical wiring)` | Legacy repos untouched; pinned vendor SHA, Pi OS/ARM64/ROS/storage checks, native Agent package/executable, and no-device serial inventory verified; physical USB wiring and udev installation remain pending |
| **G1** | `PASS (software + Pi ARM64 simulation)` | Firmware (`karv2_autonomous_mcu.bin`), host and native Pi ROS workspaces, 20 ROS tests, Pi E2E sim, mapping/fault E2E, and full course `8/8` verified; no firmware image was flashed |
| **G2** | `NOT RUN` | Blocked on physical Pi 5 + ESP32 + RPLIDAR A1M8 wiring & authorized flash (`scripts/flash_esp32.sh`) |
| **G3** | `NOT RUN` | Blocked on lifted chassis bench test + independent physical motor cutoff & no-restart verification |
| **G4** | `NOT RUN` | Blocked on measured wheel `encoder_ppr`, IMU bias, physical geometry (`robot_profile.yaml`), and NVS commit |
| **G5** | `NOT RUN` | Blocked on supervised low-speed ground crawl, tape validation, braking distance, and `vcgencmd get_throttled == 0x0` |
| **G6** | `NOT RUN` | Blocked on live physical mapping/AMCL localization & sensor-loss / geofence field check (Sim E2E verified only) |
| **G7** | `NOT RUN` | Blocked on physical ramp (`+150 mm` / `3200 mm`) & uneven terrain (`30 mm`) traction/clearance trial |
| **G8** | `NOT RUN` | Blocked on competition field survey, confirmed `rules_confirmation`, `approved: true` profile, and full repeat runs |

---

## 5. Known Verification Gaps (Software Host Limits)

1. Interactive Textual TUI rendering (`karv2_tools/tui.py`): `py_compile` passes and `karv2 tui` exits gracefully (`code 1`) when `textual` is absent in `karv2-robotics-jazzy:runtime`, while `.venv` Textual installation runs inside `scripts/bootstrap_pi.sh`; full Textual PTY rendering has not been interactively exercised.
2. Live ROS execution of `karv2_mission/stop_sign_detector` camera node (`ENABLE_VISION`): red-octagon detection is unit-tested against synthetic OpenCV images, but live camera topic streaming against real competition signage has not been run.
3. Real-hardware `micro_ros_agent` serial framing at `460800` baud against ESP32S CP2102/CH340 USB-UART bridge has not been executed (`sim_mcu_node` was used in simulation).
4. Physical `sllidar_ros2` A1M8 serial scan ingestion and physical wheel/IMU/PCNT/LEDC hardware tests (`G2`–`G8`) remain unexecuted (`NOT RUN`).
5. Native Pi deployment, build, ROS tests, doctor, simulation bringup, mapping/fault E2E, and clean full-course simulation are now verified for the current candidate. Remaining target setup gaps are privileged udev/systemd/journald/dialout configuration, physical serial ownership, and connected ESP32/RPLIDAR verification; `bootstrap_pi.sh --dry-run` was reviewed but its system changes were not applied.
