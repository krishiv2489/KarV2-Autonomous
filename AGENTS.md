# KarV2-Autonomous Engineering & Safety Rules

1. **Read-Only Legacy Repositories**: Never modify, stash, reset, or overwrite `~/KarV2-Studio`, `~/KarV2-Demo`, `~/KarV2-SensorTest`, `~/KarV2-EncoderMotorTest`, `~/KarV2-Control`, or `~/KarV2-Robotics-Lab`.
2. **Hardware Safety First**:
   - No ESP32 flash or powered wheel motion without explicit stage-specific operator confirmation.
   - Always dump flash/partition/NVS recovery backups (`scripts/flash_esp32.sh`) before flashing; never blindly erase NVS.
   - Verify motor power is disconnected during logic/micro-ROS bringup (Gate G2).
   - Verify independent physical motor-power cutoff and no-restart interlock before any ground motion (Gate G3/G5).
3. **Truthfulness & Non-Fabrication**:
   - Never fabricate wheel PPR, signed encoder direction during coasting, physical inhibit status (`UNKNOWN` when unconfigured), battery voltage, or test results.
   - Keep `config/mission_igvc_draft.yaml` (`approved: false`) disabled for live competition runs until field-surveyed and rule parameters are confirmed.
4. **Single Authority & Interfaces**:
   - All MCU interfaces live exclusively in `ros_ws/src/karv2_interfaces` (symlinked into `firmware/extra_ros_packages/karv2_interfaces`).
   - Never run duplicate TF publishers on `map -> odom` or `odom -> base_footprint`.
   - Never bypass `karv2_base_node` or `collision_monitor` to drive the MCU directly during autonomy.
5. **Toolchain Isolation**:
   - Build ESP32 firmware with ESP-IDF 5.5 (never IDF 6.1) in a clean shell with `ROS_DISTRO` / `AMENT_PREFIX_PATH` unset.
   - Build ROS 2 Jazzy workspace in a clean ROS 2 Jazzy environment (`colcon build --parallel-workers 2` on 4 GB Pi 5).

## Required workflow for every KarV2 task

Run `python3 scripts/stacks.py begin` from the root before planning or editing.
Apply all four stacks using [.agents/skills/karv2-stacks/SKILL.md](.agents/skills/karv2-stacks/SKILL.md).
Run `python3 scripts/stacks.py finish` before handoff and include the starting
commit with `--base` if you committed changes. Report missing checks explicitly.
The project workflow applies to development only. Keep all third-party agent
tools outside firmware builds, ROS launch, the Pi runtime and Mission Control.
