# ESP32 Micro-ROS Runtime Investigation — 2026-12-18

## Outcome

The no-handshake failure was traced to the verified physical application image's
UART pin configuration. The image selected `UART_NUM_0` and 460800 baud, but its
effective `CONFIG_MICROROS_UART_TXD=-1` and `CONFIG_MICROROS_UART_RXD=-1`
configuration made `uart_set_pin()` leave the UART routing unchanged. Because
the application disables the ESP-IDF console, it did not explicitly establish
the CP2102 link on the application path. The ROM bootloader still responded,
which is why esptool could identify the chip and read flash while the running
application produced no XRCE bytes.

The narrow correction explicitly binds UART0 to TX GPIO1 and RX GPIO3. No baud
change, motor GPIO change, LiDAR configuration change, or text logging on the
binary XRCE stream was introduced. The corrected candidate has been compiled
and software-validated, but it has **not** been flashed; the physical board
still contains the old verified image. Traction power remained disconnected.

## Runtime evidence

| Check | Evidence |
|---|---|
| Pi and serial endpoint | `krishiv-pi.local` (`192.168.1.12` at this session); `/dev/karv2_esp32 -> /dev/ttyUSB0`; stable by-id path is `usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`. |
| Port ownership | `fuser -v /dev/karv2_esp32` showed no owner after testing; no `micro_ros_agent` process remained running. |
| ESP32 identity | esptool 4.11.0 identified `ESP32-D0WD-V3`, revision v3.1, MAC `84:1f:e8:24:9f:38`. This is ROM-level bidirectional serial evidence, not application-level acceptance. |
| Physical application image | Read-only read of `0x10000`, 364320 bytes, SHA-256 `01d404f89130f1e8ac7215c078d6eb0b7713410d520166096460cf5f6b24e42b`; it exactly matched the pre-existing firmware manifest. |
| Agent attempt | Native Jazzy `micro_ros_agent serial --dev /dev/karv2_esp32 -b 460800 -v 6` opened the device but emitted no client handshake and timed out. The same result occurred after ESP32 reset and USB reconnection. |
| Host-side wire observation | strace showed the Agent opening the CP2102 device, setting `B460800`, and repeatedly polling for input with no completed application read. No text was injected into the device stream. |
| Partition/NVS | The physical partition table at `0x8000` (3072 bytes) matched SHA-256 `5e71c3c890e04714daa03b21a0d23953a2dadf9fdf15eec02b886f7b6e9f8c81`. The NVS partition at `0x9000`, 24576 bytes, was read without modification; SHA-256 `93dbd71603feabdcd8fcc55c9c74203d216dec72f640046c3b3b67f24f80346b`. This does not prove NVS contents valid, but NVS is not required for transport startup and the code does not erase it on failure. |

## Execution trace

1. [`app_main()`](/home/krishiv/KarV2-Autonomous/firmware/main/main.c:716) forces the motor enable/PWM outputs safe, suppresses ESP-IDF logs, initializes configuration/NVS, motor hardware, sensors, and the motor task.
2. It registers the custom RMW transport with `g_uart_port = UART_NUM_0` and starts the Micro-ROS task.
3. [`uros_task()`](/home/krishiv/KarV2-Autonomous/firmware/main/main.c:627) begins in `UROS_WAITING_AGENT` and calls `rmw_uros_ping_agent(100, 1)`.
4. The Micro-XRCE ping path opens the custom transport. [`kv2_serial_open()`](/home/krishiv/KarV2-Autonomous/firmware/main/esp32_serial_transport.c:18) configures 8N1 at `CONFIG_KARV2_MICROROS_UART_BAUD`, calls `uart_set_pin()`, installs the UART driver, and flushes input.
5. A failed ping never reaches session establishment or ROS entity creation. Those begin only after the state changes to `UROS_AGENT_AVAILABLE`; [`create_uros_entities()`](/home/krishiv/KarV2-Autonomous/firmware/main/main.c:638) is therefore not implicated by the observed zero-byte wire result.
6. Once connected, the existing state machine publishes wheel/IMU/status data, pings the Agent, and transitions through the existing deliberate loss-to-safe recovery path. No duplicate TF or direct motor authority is involved in this failure path.

## Configuration audit

- `firmware/sdkconfig.defaults` and the clean generated `firmware/sdkconfig` now resolve to `CONFIG_MICROROS_UART_TXD=1`, `CONFIG_MICROROS_UART_RXD=3`, `CONFIG_KARV2_MICROROS_UART_BAUD=460800`, `CONFIG_ESP_CONSOLE_NONE=y`, and `CONFIG_MICRO_ROS_APP_STACK=16384`.
- The prior physical image had TX/RX set to `-1`, which is ESP-IDF's `UART_PIN_NO_CHANGE`; it is not an explicit route. ESP32 UART0's IOMUX pins are GPIO1/TX and GPIO3/RX.
- The generated Micro-XRCE configuration contains `UCLIENT_PROFILE_CUSTOM_TRANSPORT` and `UCLIENT_PROFILE_STREAM_FRAMING`; UDP/TCP/discovery/serial profiles are disabled. The generated RMW configuration contains `RMW_UXRCE_TRANSPORT_CUSTOM`, MTU 512, and the expected node/publisher/subscription/service limits. There is no generated baud setting to reconcile; baud is owned by the custom UART callback and Agent command.
- The transport uses 8 data bits, no parity, one stop bit, no hardware flow control, 2048-byte RX/TX buffers, partial-read handling, and the exact callback signatures expected by Micro-XRCE-DDS. No framing or callback defect was found.
- The ESP-IDF 5.5.7 build reports 65,540 / 180,736 bytes DRAM used and 61,059 / 131,072 bytes IRAM used. On ESP-IDF 5.5 Xtensa, `StackType_t` is one byte, so the 16,384 Micro-ROS task setting is 16,384 bytes; it is not a hidden 65,536-byte allocation.

## Corrected candidate and validation

The candidate changes are intentionally narrow:

- Explicit TX/RX defaults and a compile-time guard in
  [`esp32_serial_transport.c`](/home/krishiv/KarV2-Autonomous/firmware/main/esp32_serial_transport.c:11)
  prevent the old `-1/-1` mapping from returning silently.
- [`app_main()`](/home/krishiv/KarV2-Autonomous/firmware/main/main.c:766) now treats custom-transport registration and Micro-ROS task creation failures as safe-stop failures instead of silently continuing. These checks add no serial text output.

Validation completed:

- `./scripts/build_all.sh --mode firmware --clean`: PASS with ESP-IDF image `espressif/idf:v5.5.7`.
- Corrected app: 364384 bytes, SHA-256 `89d2bc2312ce964172bea2fe390d92f33afb64d3a95d73e2054ae2b773aba549`.
- Corrected bootloader: SHA-256 `cada8c8867e7fb164288c6571a1a82454c14ffb6678a4e7912ec568f37f58a0c`.
- Partition table remains unchanged: SHA-256 `5e71c3c890e04714daa03b21a0d23953a2dadf9fdf15eec02b886f7b6e9f8c81`.
- `./scripts/build_all.sh --mode host-tests`: PASS.
- `KARV2_DOCKER_NETWORK=host ./scripts/test_all.sh`: PASS; report `artifacts/test_reports/20261218T145003Z`, 20 ROS tests with 0 errors/failures/skips, simulation bringup, mapping/fault E2E, and full course `8/8` in 314.3 seconds with PARK/DONE and STOP_LATCHED.
- `git diff --check`: PASS.

## Remaining deployment gate

The corrected binary has not been deployed, so a corrected physical handshake
has not been claimed. Before any deployment, keep traction power disconnected,
review the candidate hash, and run the repository's backup-first flash workflow
only with explicit current-session authorization. After flashing, run the Agent
at 460800 on the stable by-id device path and verify a real client/session and
truthful MCU status before considering G2. Motor enable, drive, wheel-test,
physical cutoff, calibration, and course gates remain separate and unperformed.

## Follow-up connected verification

The preceding sections record the state at the time of the original no-handshake
investigation. A later non-interfering check found a live native Agent already
owning `/dev/karv2_esp32` and a successful connected MCU graph:

- `/karv2_mcu` is present with the four expected custom topics and four MCU
  services. The Agent command remains `serial --dev /dev/karv2_esp32 -b 460800`.
- Fresh status telemetry reported `state=DISARMED`, `fault_flags=0`,
  `encoders_ready=true`, `imu_ready=true`, `ppr_calibrated=false`,
  `motor_output_ready=true`, `physical_inhibit=UNKNOWN`, and
  `config_generation=0 / config_persisted=false`.
- Fresh samples reported `WHO_AM_I=0x70` at address `0x68`, valid positive-Z
  gravity acquisition, four valid encoder channels, zero applied duty, and
  `DIR_ZERO`/`rpm_valid=false` while disarmed. This proves live acquisition and
  the safe no-command state, not signed wheel motion or completed calibration.
- Bounded live rates were approximately `3.97 Hz` status, `22.9 Hz` wheel state,
  and `29.8 Hz` IMU. Status matches the nominal 4 Hz setting; the measured
  wheel/IMU rates are below their configured 25/40 Hz targets and should be
  investigated before rate acceptance.
- The exact application SHA currently running on the ESP32 is deliberately not
  asserted: a readback would require interrupting the user-owned Agent session.
  The corrected build artifact remains SHA-256
  `89d2bc2312ce964172bea2fe390d92f33afb64d3a95d73e2054ae2b773aba549`, but it
  has not been tied to the board by readback in this session.
- `/dev/karv2_rplidar` is currently absent, so physical LiDAR, `/scan`, laser
  TF, live SLAM, and Nav2 hardware acceptance remain open. No udev alias was
  invented and no Agent/monitor process was terminated.

This follow-up establishes connected serial/MCU logic evidence only. It does
not close G2–G8, does not authorize flash or NVS writes, and does not authorize
motor power or wheel motion.
