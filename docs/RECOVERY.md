# KarV2-Autonomous Flash, Fault & Recovery Procedures

## 1. Emergency Stop & Shutdown

1. **Physical cutoff FIRST** if wheels are moving unexpectedly.
2. Software STOP command:
   ```bash
   ./scripts/stop.sh
   ```
3. Verify `karv2 status` reports `armed: false` and `mcu_state: 4 (STOP_LATCHED)` or `0 (DISARMED)`.

## 2. Explicit Flash Authorization & NVS Recovery

1. **Disconnect motor battery power physically** before connecting USB for flashing.
2. Identify exact ESP32 USB adapter:
   ```bash
   ls -l /dev/serial/by-id/
   ```
3. Flash ONLY with explicit flags (automatically probes and snapshots the complete detected flash, `0x8000` partition table, `0x9000` NVS, `0xf000` PHY-init partition, and the full `0x10000` factory app slot into `artifacts/flash_backups/` with SHA-256 BEFORE writing):
   ```bash
   ./scripts/flash_esp32.sh \
     --port /dev/serial/by-id/<EXACT_ESP32_ID> \
     --motor-power-disconnected \
     --confirm-flash-this-candidate
   ```
4. **Restoring prior backup if rollback is required**: restore the complete image only with the exact flash size recorded in `flash_id.txt`, or restore the individually recorded partitions after checking the target and offsets. The full image is the authoritative recovery artifact; do not guess offsets or erase NVS.

## 3. Common Failure Modes & Recovery

| Symptom | Cause | Recovery |
|---|---|---|
| MCU stays in `STOP_LATCHED` or `FAULT` | Watchdog, agent loss, stall, or operator stop | Inspect `fault_flags` via `karv2 status`, verify wheels clear, run `ros2 run karv2_tools karv2 clear` (or Textual TUI `Clear STOP / Fault Latch`). |
| `/wheel/odom` absent while `/karv2/mcu/wheel_state` publishes | `encoder_ppr == 0` (uncalibrated) or `dir_estimate == UNKNOWN` | Complete `./scripts/calibrate.sh encoder`; never fabricate PPR. |
| `micro_ros_agent` garbled frames or no handshake | Wrong baud (`460800` vs `115200`) or wrong `/dev/ttyUSB*` | Confirm `udev` aliases (`/dev/karv2_esp32 != /dev/karv2_rplidar`), verify baud matches `sdkconfig.defaults` and `robot_profile.yaml`. |
| `karv2_mission` refuses live start | Draft profile `approved: false` or `rules_confirmation` unconfirmed | Survey course, confirm competition rules, update profile YAML with `approved: true` and `origin: surveyed_field`. |
