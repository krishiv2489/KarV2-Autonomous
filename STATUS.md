# KarV2-Autonomous Project Status

**Generated (UTC):** `2026-12-17T03:42:12Z`
**Target Platform:** Raspberry Pi 5 (4 GB RAM, Ubuntu Server 24.04 ARM64, ROS 2 Jazzy) + ESP32S NodeMCU (`esp32` / ESP-WROOM-32) + Slamtec RPLIDAR A1M8 + MPU6500/MPU6050 IMU
**Legacy Reference Checkpoint (read-only, unmodified):** `~/KarV2-Studio` @ `8ca379f` (working tree was already dirty; no target task edits were made there)

## 0. Current Session Verification

- Read the complete `KarV2-Autonomous_ANTIGRAVITY_MASTER_PROMPT.md` and treated it as the implementation authority.
- Rendered and visually inspected the supplied one-page course PDF. The draft profile records the observed `14 m x 10 m` overall field, `12 m x 8 m` active field, NAV STOP, static box, ramp/uneven terrain, STOP ACTION, and PARK/FINISH sequence; all coordinates and rule values remain explicitly unapproved until surveyed.
- Audited the existing KarV2-Studio, KarV2-Control, and RoboFest-6.0-IGVC repositories read-only. No legacy repository was modified, stashed, reset, or overwritten.
- Hardened the integrated target stack with an explicit live `physical_inhibit == RELEASED_RUN` autonomy gate, a shared `SupervisorStatus.physical_inhibit` contract, truthful UNKNOWN handling, complete detected-flash recovery snapshots before any authorized flash, and final PARK completion bookkeeping.
- The Raspberry Pi 5 target was previously verified over SSH as `krishiv-pi` (`aarch64`, Ubuntu 24.04.5, ROS 2 Jazzy). A fresh retry at `2026-12-17T03:42:12Z` still reports `10.47.12.51 ... No route to host` with an incomplete ARP neighbor, so the current candidate has not been redeployed. No ESP32, RPLIDAR, motor-power circuit, or powered wheel hardware was attached. No firmware was flashed and no physical wheel or motor actuation was performed.
- The current candidate also hardens the ARM-to-MCU watchdog handshake with an immediate zero-velocity session keepalive, removes one-shot ROS service-discovery decisions from STOP/CLEAR/mission-command CLI paths, and gives the software-only E2E readiness observer a 60 s startup window for a loaded Pi-class graph. These changes are software-only and have not yet been redeployed to the Pi because the target is currently unreachable (`10.47.12.51`: timeout / no route).

---

## 1. Environment & Pinned Dependency Matrix

- **Development Host:** Linux x86_64 (`Python 3.14.2` host, containerized Jazzy/IDF builds)
- **ROS 2 Build/Test Runtime:** `karv2-robotics-jazzy:runtime` (ROS 2 Jazzy + Nav2 + `slam_toolbox` + `robot_localization` + `xacro`)
- **ESP32 Toolchain Container:** `espressif/idf:v5.5.7` (ESP-IDF 5.5, `xtensa-esp32-elf-gcc 14.4.0`, `esptool v4.14.0`, `IDF_COMPONENT_MANAGER=0`)
- **micro-ROS Agent target:** native Jazzy Agent under `/home/krishiv/uros_ws`; source setup reached the official Agent workspace, but the build is pending the explicitly privileged OS packages `flex`, `bison`, `libncurses-dev`, and `clang-tidy`.
- **Pinned External Sources:**
  - `Slamtec/sllidar_ros2`: `34300099fadfc772965962dec837bf436706188f` (`ros_ws/src/sllidar_ros2`)
  - `micro-ROS/micro_ros_espidf_component` (`jazzy`): `5cd71f525eedc1e59a48e3a12184ba75b60b05b7` (`firmware/components/micro_ros_espidf_component`)
- **Physical Hardware Attached During Current Verification:** ESP32/RPLIDAR/motor hardware none (`serial_devices: []`). The Pi 5 was reachable during the earlier preflight/build checkpoint but is unavailable during the current retry; no flash or motor actuation was performed.

### C. Raspberry Pi 5 ARM64 Target Preflight

- SSH target: `karv2` / `krishiv-pi`, 4 Cortex-A76 CPUs, 3.9 GiB RAM, 3.5 GiB available at inspection, no swap, 7.57 GiB free on `/`.
- OS/runtime: Ubuntu 24.04.5, kernel `6.8.0-1068-raspi`, `aarch64`, `/opt/ros/jazzy` present, `rmw_fastrtps_cpp` installed and selected by the deployed scripts.
- Last confirmed native deployment/build: `scripts/deploy_pi.sh`, pinned `sllidar_ros2` import, `./scripts/build_all.sh --mode ros --workers 2` — `Summary: 7 packages finished`.
- Last confirmed Pi resources: 3.9 GiB RAM, approximately 3.3 GiB available, 7.6 GiB free on `/`, and kernel thermal reading approximately `45.2 C`; no swap. `vcgencmd` power/throttle status remained unavailable because the user could not access `/dev/vcio`.
- Pi test history is split by candidate: an earlier Pi revision completed the full simulation course (`artifacts/test_reports/20261216T192910Z`), while the latest deployed revision (`artifacts/test_reports/20261216T194426Z`) passed shell, firmware-core, 20 ROS tests, and doctor but failed the simulation progression gate before the current ARM-keepalive fix. The current four-file candidate has not yet been deployed or retested on ARM64.
- Last confirmed target doctor: PASS for profile/disk/serial preflight; no persistent serial adapters; `ppr_calibrated=false` and the draft mission remains blocked. The latest SSH retry during this session could not reach `10.47.12.51`, so no claim is made about its current running services.
- `micro_ros_agent` and `micro_ros_setup` are not installed in the system ROS environment. The non-privileged source setup cloned `micro_ros_setup` and Agent sources, then stopped at rosdep because `sudo apt-get install flex bison libncurses-dev clang-tidy` requires explicit operator authorization.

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
- **Complete reproducible software report (`./scripts/test_all.sh`):** `PASS` in `artifacts/test_reports/20261217T032401Z`; all seven stages passed for this candidate. A fresh rerun created `artifacts/test_reports/20261217T033354Z`: the wrapper's Docker bridge setup failed before ROS execution because this host cannot create a veth pair, so the remaining ROS and E2E stages were rerun in the same pinned image with `--network host` and recorded separately; this is host evidence, not Pi/ARM64 evidence.
- **ROS 2 Jazzy Unit & Config Tests (`colcon test` across all KarV2 packages):** `PASS` in the final report (`Summary: 20 tests, 0 errors, 0 failures, 0 skipped` — `karv2_base`: 5, `karv2_bringup`: 2 + ctest wrapper, `karv2_description`: 2 + ctest wrapper, `karv2_mission`: 4, `karv2_tools`: 5). The base integration test now explicitly verifies an immediate session-bearing ARM keepalive.
- **Offline Doctor Gate Validation (`./scripts/doctor.sh --offline --json`):** `PASS` (cleanly fails closed for missing physical `/dev/ttyUSB*` and uncalibrated `PPR = [0,0,0,0]`, and keeps `mission_igvc_draft.yaml` blocked for live runs).
- **17-Node Full-Stack Simulation Bringup (`tests/test_e2e_sim_bringup.py` launching `karv2_bringup.launch.py mode:=sim allow_sim_draft:=true`):** `PASS` — five consecutive runs in the rebuilt Jazzy/Fast DDS runtime verified DISARMED boot, the full `map -> odom -> base_footprint -> base_link -> laser/imu_link` TF chain, active Nav2 lifecycle servers, operator `CMD_START` arming + Nav2 progression (`start_x=1.50 -> progressed_x=1.86` typical), and `CMD_ABORT` -> `STATE_STOP_LATCHED`.
- **Mapping Lifecycle, Live CLI & Fault-Injection E2E (`tests/test_e2e_mapping_and_faults.py`):** `PASS` for the current candidate — verifies `mode:=mapping` (`slam_toolbox` `active [3]`, `/map` published, `map -> base_footprint` TF ready), mission TF-loss pose-trust rejection despite recent `/amcl_pose`, live `karv2 status` / `mission status` / `mission start` / `stop` / `clear` / `arm` CLI roundtrips, service-discovery-safe STOP/CLEAR behavior, and finite-Twist `NaN` rejection on `/cmd_vel_safe`.
- **Full 8-Checkpoint Simulation Course Verification (`tests/test_e2e_full_course.py`):** `PASS` for the current candidate — the fresh host-network rerun autonomously completed `START -> NAV_STOP -> DWELL_1 -> AVOID_BOX -> TERRAIN -> TURN -> STOP_ACTION -> DWELL_2 -> PARK -> STATE_DONE` in `314.2 s`, with `8/8` checkpoints, `step_index=8`, PARK/DONE, and supervisor `armed=False`, `STATE_STOP_LATCHED`.
- **Pi 5 ARM64 Native Simulation E2E:** `REVALIDATION REQUIRED` — the Pi was previously built and tested, but the current ARM-keepalive/CLEAR-discovery candidate is not deployed because SSH is presently unreachable. The last deployed candidate’s simulation-stage failure is preserved as a blocker rather than silently reclassified.
- **Live Competition Mission Draft Safety:** `config/mission_igvc_draft.yaml` retains `approved: false` and explicit `rules_confirmation` `null`/`"unconfirmed"` fields; live mode rejects execution until field-surveyed and rule-confirmed.

---

## 4. Physical Acceptance Gates (Hardware & Competition Course)

| Gate | Status | Notes / Blocking Requirements |
|---|---|---|
| **G0** | `PASS (Host + Pi software preflight)` / `PENDING (physical wiring/Agent)` | Legacy repos untouched; pinned vendor SHA and native Pi OS/ROS/storage/serial checks verified; native micro-ROS Agent is pending explicitly privileged dependencies |
| **G1** | `PASS` | Firmware (`karv2_autonomous_mcu.bin`), ROS 2 workspace, unit tests, and 17-node E2E sim verified |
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
5. Raspberry Pi 5 ARM64 deployment, native build, native ROS tests, doctor, simulation bringup, mapping/fault E2E, and clean full-course simulation were verified for earlier deployed revisions; the current four-file candidate requires a fresh deploy/rebuild/retest when `karv2` returns. `bootstrap_pi.sh` privileged installation, native micro-ROS Agent completion, udev rules, systemd unit startup, and physical serial ownership remain pending.
