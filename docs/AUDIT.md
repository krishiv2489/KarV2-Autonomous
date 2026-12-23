# KarV2 Stage A | Source and evidence audit

**Decision — hold powered testing.** The current code does not enforce the requested safety rules on every output path. A passing core suite includes tests for a bench exception that conflicts with the current requirements. No hardware action, configuration write, arm request, command publication, firmware change or Stage B implementation was performed.

## Scope and evidence

2026-12-23. Baseline [main at 701886f](https://github.com/krishiv2489/KarV2-Autonomous/tree/701886f8e42a11fb202ceca1adeaa560357883ed). All 135 tracked entries were reconstructed through GitHub and checked by Git blob ID, including the interface symlink. This report alone is added on a separate branch. The mission-control branch at cfe3809 adds a separate app outside this base. Its dashboard is not the manual drive page. No changes to either.

AGENTS.md exists. No DESIGN.md or DOCX in this tree. Used docs/ARCHITECTURE.md and the engineering records in docs/, plus the owner's Library copy of KarV2_Final_Technical_Handoff.docx (19 pages, Dec 22, called H below). Both Library copies had identical extracted text. H page references use the rendered document. Missing design decisions remain UNKNOWN. Historical readings are attributed observations, not new measurements. No Pi, serial device or current NVS readback was available. Live rates, installed image, fuses, GPIO4 circuit, traction cutoff, wheel signs and ground behavior are UNKNOWN.

Line references below use the pinned revision. Short names resolve as follows.

| Key | Path |
|---|---|
| P | config/robot_profile.yaml |
| HWP | firmware/core/include/karv2/hw_pins.h |
| C | firmware/core/src/control_core.c |
| CFG | firmware/core/src/config_store.c |
| F | firmware/main/main.c |
| S | firmware/main/sensors_hw.c |
| D | firmware/main/motor_hw.c |
| B, K, L, SIM | ros_ws/src/karv2_base/karv2_base/{base_supervisor_node,kinematics,config_loader,sim_mcu_node}.py respectively |
| W, R, CLI | ros_ws/src/karv2_tools/karv2_tools/{manual_web,ros_client,cli}.py respectively |
| M, V | ros_ws/src/karv2_mission/karv2_mission/{mission_node,stop_sign_detector}.py respectively |
| Launch | ros_ws/src/karv2_bringup/launch/karv2_bringup.launch.py |
| EKF, NAV | ros_ws/src/karv2_bringup/config/{ekf,nav2_params}.yaml respectively |

## 1. Package and node map

This is a static graph. Timers set nominal ceilings, callbacks depend on input, and a service has no periodic rate. All current measured rates are UNKNOWN. Types below use ROS package/type shorthand. K2 means karv2_interfaces, with msg for topics and srv for services.

| Package or component | Node and responsibility | Evidence |
|---|---|---|
| karv2_interfaces | Six messages and six services. No node. Shared with firmware through firmware/extra_ros_packages/karv2_interfaces → ../../ros_ws/src/karv2_interfaces. | ros_ws/src/karv2_interfaces/{msg,srv}, AGENTS.md §4 |
| ESP-IDF + micro-ROS | karv2_mcu controls PCNT, I²C, PWM, state, NVS. Separate 10 ms control and sensor tasks. micro_ros_agent bridges serial at 460800 baud. | HWP:11–47, F:101–167,559–596,742–748, S:154–210, firmware/sdkconfig.defaults:29–36, scripts/bringup.sh:8–10 |
| karv2_base | karv2_base gates motion, translates Twist, estimates wheel odometry and conditions IMU. karv2_sim_mcu substitutes for MCU and can synthesize scan. | B:65–201, SIM:43–102 |
| karv2_tools | CLI, TUI, manual HTTP UI share karv2_tools_client_<suffix>. Browser controls use supervisor authority. Finite wheel tests have a distinct service path. | R:34–86, W:93–120,501–524,709–789, scripts/manual_web.sh |
| karv2_description | Xacro model and robot_state_publisher, joint and fixed transforms. | ros_ws/src/karv2_description/launch/description.launch.py:24–25 |
| karv2_bringup | Live agent and sllidar_node are conditional. Bench omits required scan/TF checks. mapping enables EKF + mapping. localize, mission and sim enable localization/navigation. sim excludes live agent and LiDAR in this launch. | Launch:50–64,75–141,157–272 |
| karv2_mission | karv2_mission in mission/sim. karv2_stop_sign_detector is conditional. Draft stays disabled for live operation. | Launch:309–334, config/mission_igvc_draft.yaml:13 |

Existing optional navigation and vision endpoints are inventoried only. No work on those subsystems. Launch:114–120 disables base odometry TF. EKF:5–18,31 configures odom → base_footprint at 30 Hz. Localization or mapping owns map → odom, according to mode. Robot state publisher supplies body and sensor transforms on /tf and /tf_static (tf2_msgs/TFMessage, dynamic and latched static respectively). Runtime TF ownership and age are UNKNOWN.

### Topics and timing

| Topic | Type | Publisher → consumer | Timing and source |
|---|---|---|---|
| /karv2/mcu/wheel_state | K2/WheelState | MCU → base, tools | Best effort, 40 ms = 25 Hz. H p12 reports 22.47 Hz. |
| /karv2/mcu/imu | K2/ImuRaw | MCU → base, tools | Best effort, 25 ms minimum interval (40 Hz target) plus new sequence. H p12 reports 30.10 Hz. |
| /karv2/mcu/status | K2/McuStatus | MCU → base, tools | Default reliable, 250 ms = 4 Hz. H p12 reports 3.98 Hz. |
| /karv2/mcu/wheel_command | K2/WheelCommand | base → MCU | Default reliable, conditional 20 Hz control tick plus stop events. No continuous disarmed command guarantee. |
| /karv2/supervisor/status | K2/SupervisorStatus | base → tools, mission | 20 Hz default tick, B:74,198–201,781–808 |
| /diagnostics | diagnostic_msgs/DiagnosticArray | base → diagnostics clients | 1 Hz, B:201,844 |
| /imu/data_raw | sensor_msgs/Imu | base → EKF | Per usable stamped IMU sample, B:317–353 |
| /wheel/odom, /joint_states | nav_msgs/Odometry, sensor_msgs/JointState | base → EKF, robot_state_publisher respectively | Per available wheel odometry estimate, B:355–418. No fixed 25 Hz guarantee. |
| /odometry/filtered | nav_msgs/Odometry | EKF → base, mission | 30 Hz target, EKF:5, B:168–171, M:120–127 |
| /scan | sensor_msgs/LaserScan | sllidar_node → base, tools, navigation | 10 Hz target in P:274 and sllidar_a1m8.yaml:11. Historical 7 Hz connected vs 0 Hz absent in H p12. SIM:102 uses 8 Hz when enabled. |
| /karv2/cmd_vel_manual | geometry_msgs/Twist | tools → base | Event driven. Browser repeats every 120 ms while held, approximately 8.33 Hz before transport. W:755–789, static/manual.html:383,424–425. Heartbeat and refresh are separate. |
| /cmd_vel_nav → /cmd_vel_smoothed → /cmd_vel_safe | geometry_msgs/Twist | controller or behavior → smoother → collision monitor → base | 10 Hz controller/behavior, 15 Hz smoother, output conditional. NAV:77,146,181–201, Launch:196,226,256, B:172–177 |
| /amcl_pose | geometry_msgs/PoseWithCovarianceStamped | AMCL → mission | Update driven, M:120–123 |
| /karv2/mission/status, /speed_limit | K2/MissionStatus, nav2_msgs/SpeedLimit | mission → tools, navigation respectively | 10 Hz tick and action-dependent change respectively, M:114–144,267–273,468–471 |
| /camera/image_raw → /karv2/perception/stop_sign_confirmed | sensor_msgs/Image → std_msgs/Bool | external source → optional detector → mission | Configurable input, per callback, actual rate UNKNOWN. V:54–80, M:128–131 |

MCU bindings and QoS are in F:559–596,661–704, firmware/sdkconfig.defaults:30–33, B:144–184 and R:70–86. SIM:99–102,304–305,331 publishes wheels and IMU from a 40 Hz step and status at 4 Hz. Do not treat simulator timing as MCU evidence. The Dec 19 snapshot in docs/overnight_precommissioning_handoff_20261219.md:34–41 reports 23.60/31.60/3.98 Hz for wheel/IMU/status. It was a different run.

### Services and action

| Server | Endpoint → type | Callers and source |
|---|---|---|
| MCU or simulator | /karv2/mcu/arm → K2/McuArm, /karv2/mcu/stop → K2/McuStop, /karv2/mcu/config → K2/McuConfig, /karv2/mcu/wheel_test → K2/McuWheelTest | Base uses first three. Tools bind stop, config and wheel test. F:582–596, SIM:93–96, B:182–184, R:77–82 |
| Base | /karv2/supervisor/arm → K2/SupervisorArm, /karv2/supervisor/stop → std_srvs/Trigger | Tools and mission, B:188–195, M:137–138 |
| Mission | /karv2/mission/command → K2/MissionCommand | Tools, M:140–144, R:82 |
| Navigation | /lifecycle_manager_navigation/is_active → std_srvs/Trigger, /navigate_to_pose → nav2_msgs/action/NavigateToPose | Mission client, M:133–136. Relative action resolves at root by default. |

A service acknowledgement alone does not prove completion or physical movement. H p12 and W:602–641 distinguish terminal telemetry from acceptance.

## 2. Reproducible checks and limitations

Run from the pinned repository root in a disposable Linux environment. GCC 14.2.0, Python 3.12.16. No ROS graph launched. Native C tests exercise an isolated in-memory model only. No real or simulated ROS service was invoked. No build outputs were written to the branch.

```bash
for s in scripts/*.sh; do bash -n "$s" || exit 1; done; echo "shell OK"
gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Ifirmware/core/include firmware/core/src/*.c firmware/tests/test_control_core.c -lm -o /tmp/karv2-audit-core && /tmp/karv2-audit-core
PYTHONPYCACHEPREFIX=/tmp/karv2-audit-cache python3 -m compileall -q ros_ws tests && echo "compileall OK"
(cd firmware && env -u ROS_DISTRO -u AMENT_PREFIX_PATH idf.py --version)
(cd ros_ws && source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2)
python3 -m pytest -q ros_ws/src/karv2_base/test/test_kinematics_and_safety.py
gcc --version |head -1;python3 -V
ASAN_OPTIONS=detect_leaks=0 /tmp/karv2-audit-core
command -v docker colcon idf.py ros2
```

- All ten shell scripts passed syntax checks. Python compileall passed. These checks do not execute ROS imports.
- GCC build passed. Initial execution printed `LeakSanitizer has encountered a fatal error` and `LeakSanitizer does not work under ptrace (strace, gdb, etc)`. Rerun retained address and undefined-behavior instrumentation, disabled leak detection only and returned 0 with `PASS: all firmware core C control/estimator/PID/NVS-codec/safety tests`. Leak result UNKNOWN. This is the native subset of scripts/test_all.sh:39–52.
- `env: ‘idf.py’: No such file or directory`. `/opt/ros/jazzy/setup.bash: No such file or directory`. No docker, colcon, idf.py or ros2 on PATH. The chained colcon command never started. No ESP-IDF image, Jazzy workspace build, colcon tests or E2E result here. Previous reports in STATUS.md:82–85,116 are historical.
- Initial pytest invocation failed with `No module named pytest`. Isolated temporary installs and retries follow.

```bash
python3 -m pip install --target /tmp/karv2-audit-deps --disable-pip-version-check --retries 0 pytest
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=/tmp/karv2-audit-deps:ros_ws/src/karv2_base:ros_ws/src/karv2_mission:ros_ws/src/karv2_tools
python3 -m pytest -p no:cacheprovider -q ros_ws/src/karv2_base/test/test_kinematics_and_safety.py ros_ws/src/karv2_bringup/test ros_ws/src/karv2_mission/test ros_ws/src/karv2_description/test
python3 -m pytest -p no:cacheprovider -q ros_ws/src/karv2_tools/test
python3 -m pip install --target /tmp/karv2-audit-extra --disable-pip-version-check --retries 1 xacro opencv-python-headless
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=/tmp/karv2-audit-deps:ros_ws/src/karv2_base:ros_ws/src/karv2_mission:ros_ws/src/karv2_tools
export PATH=/tmp/karv2-audit-extra/bin:$PATH PYTHONPATH=/tmp/karv2-audit-extra:$PYTHONPATH
python3 -m pytest -p no:cacheprovider -q ros_ws/src/karv2_base/test/test_kinematics_and_safety.py ros_ws/src/karv2_bringup/test ros_ws/src/karv2_mission/test ros_ws/src/karv2_description/test --tb=short
python3 -m pytest -p no:cacheprovider -q ros_ws/src/karv2_base/test/test_kinematics_and_safety.py ros_ws/src/karv2_bringup/test ros_ws/src/karv2_mission/test -k 'not stop_sign_opencv'
```

| Run | Output |
|---|---|
| pytest 9.2.0 with initial dependencies | 10 passed, 3 failed. `No module named 'cv2'` and two `FileNotFoundError: [Errno 2] No such file or directory: 'xacro'` failures. |
| Tools suite | Two collection errors. test_calibration_and_cli.py:9 lacks rclpy. test_manual_web.py:13 lacks generated karv2_interfaces. Manual UI runtime UNKNOWN. |
| Retry with xacro 2.2.0, opencv-python-headless 5.1.0.95, numpy 2.5.5 and PyYAML 6.0.5 | 10 passed, 3 failed. stop_sign_detector.py:9 imports missing rclpy. Both URDF expansions exited 2 with `error: substitution args not supported:  No module named 'ament_index_python'`. |
| Explicit dependency-light selection | `10 passed, 1 deselected`. Description suite excluded. This is a subset of the same tests, not additional passes. |

### Kinematic probe

Pure function, no rover I/O. 21 is a hypothetical common RPM cap for this calculation only.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros_ws/src/karv2_base python3 - <<'PY'
from karv2_base.kinematics import twist_to_wheel_rpm
from math import isclose
for cap in (75,21):
    l,r,rl,rr=twist_to_wheel_rpm(.12,.70,wheel_diameter_m=.070,effective_track_width_m=.300,max_rpm=cap)
    assert (l,r)==(rl,rr) and isclose(r/l,15) and r<=cap+1e-8
    print(cap,round(l,4),round(r,4))
PY
```

Output was `75 4.0926 61.3883` and `21 1.4 21.0`. The left/right ratio is preserved across the common scaling step. The tiny inside-wheel speed is not proof that sustained motion is possible.

## 3. Suspicions and handoff reconciliation

### A — CONFIRMED for the arithmetic and specific lifted samples

P:50–58,111–112,125–133,287–295, B:740–760, K:73–98. The nominal diameter is 0.070 m. Use provisional effective track 0.300 m, not geometric track 0.310 m.

- H p9 records FL 21.11 and RL 20.69 RPM at 35% in separate 3 s trials. Its 2 s individual tests range from RR 15.08 to FR 21.00 RPM. The claim that **every wheel** reaches 21 RPM is WRONG. No simultaneous loaded 35% envelope was established.
- At 21 RPM, π × 0.070 × 21 / 60 = 0.07697 m/s ideal rolling speed. Even 0.12 m/s straight asks for 32.74 RPM.
- At 0.12 m/s and +0.70 rad/s, left/right = 0.12 ∓ 0.70 × 0.300 / 2 = 0.015 and 0.225 m/s, or 4.09 and 61.39 RPM. H p8's 80% lifted row averaged 61.4 RPM, with 57.3–66.0 across wheels. That is a historical comparison only. Required duty under load is UNKNOWN. Do not raise duty.
- These are component bounds, not a guaranteed simultaneously issued command. W:755–767 sends one manual axis at a time. Whether an active autonomy session reaches both maxima is UNKNOWN.

### B — WRONG as a blanket claim, CONFIRMED for the missing physical envelope

K:93–98 already scales both sides by one ratio when peak RPM exceeds the session cap. B:762–774 similarly scales manual duty after rounding. The existing host test at ros_ws/src/karv2_base/test/test_kinematics_and_safety.py:95–97 checks peak and ordering. The probe above checks ratio.

The default 75 RPM limit never engages for 61.39 RPM. B:741–742 independently clips body axes first. C:805–856 regulates and caps each wheel independently. No common rescaling against a measured 35% envelope was found. Differential saturation can change curvature. Actual ground curvature error is UNKNOWN. At 20 PPR, 4.09 RPM means about 733 ms between pulses, longer than 600 ms. Scaling to 1.4 RPM would make it about 2.14 s. A maximum-only limiter cannot resolve the low-speed problem. Reject infeasible combinations without lengthening the stall trip.

### C — CONFIRMED historical identity byte, exact silicon UNKNOWN

H p3, docs/final_hardware_integration_check_20261218.md:69, docs/CALIBRATION.md:40 and docs/HARDWARE.md:24 report bus address 0x68 and register 0x75 returning 0x70. The latter is consistent with MPU6500-compatible behavior. The address does not identify a 6050. S:103–137,192 already accepts 0x68 and 0x70 identities and has chip-specific handling. Current identity, board authenticity and axes remain UNKNOWN. P:243–252 carries provisional zero biases. B:322–332 already passes configured biases into processing.

### D — CONFIRMED historically, cause UNKNOWN

H p12 measured 30.10 Hz over 10 s, about 75% of the 40 Hz target. docs/microros_runtime_investigation_20261218.md:90–96 recorded 29.8 Hz. The Dec 19 report recorded 31.6 Hz. P:18–21 and firmware/sdkconfig.defaults:31–33 agree on targets.

HWP:46–47 and S:154–159,197–210 show a nominal 100 Hz sensor task. F:633,661–704 samples the scheduler time, spins the executor, checks for a different sample sequence, resets the publication baseline to the current loop time, shares the loop with other publishers and agent pings, then delays 5 ms. Late iterations can accumulate timing error. This is a hypothesis, not proof of a transport bottleneck. Separate acquisition, publication attempts/success, Pi receipt and accepted IMU timestamps before changing transport. A new sensor sequence alone does not prove a valid IMU reading.

### E — CONFIRMED duplicate definitions, WRONG for a demonstrated double inversion

P:66–78, CFG:30–33 and SIM:80 all define FL/FR/RL/RR = [0,1,0,1]. L:140–144 checks order and parses configuration. CLI:728 copies it into configuration. F:131–153 passes it to D:135–171 where line 150 selects physical direction once. K:86–98 produces logical sides. H pp5,19 agree on the intended vector. A request to reverse the right side at the event does not prove a second software inversion. Physical polarity is UNKNOWN. firmware/core/src/rpm_estimator.c:127–153 estimates sign from applied duty and distinguishes coasting UNKNOWN from zero.

### F — CONFIRMED version and evidence drift, live mismatch UNKNOWN

| Parameter | Host tree | MCU source and historical evidence |
|---|---|---|
| Revision | P:9 metadata revision 2 | CFG:26 initializes revision 1. F:742–748 attempts NVS load. H p19 mentions a later host revision 4. Revision counters need not share a namespace. |
| PPR | P:67–72 four zeros | CFG:32 also zeros. docs/CALIBRATION.md:29 calls [19.9,20.0,20.3,19.9] provisional. H p19 reports later calibrated MCU data. Earlier Dec 19 record:36,44 says uncalibrated. SIM:49,58 uses 200 by default. |
| Limits and PI | P:22–64,81–106 | CFG:34–44 agrees on 35%, 75 RPM, 300 / 80 / 600 ms, 2 counts, Kp 0.35, Ki 0.80, Kd 0, FF 0.45. H p10 agrees on normal values and separately describes finite tests. SIM:73–74 defaults to 45% duty. |

B:287–312 reads MCU configuration on revision change and updates odometry PPR. This is not a full host/MCU equality check. B:545–550 uses the MCU calibrated flag for autonomy. Do not overwrite NVS from the zero profile or promote the historical PPR without fresh independent evidence.

### G — WRONG for common tracked build outputs, UNKNOWN for absence of all secrets

At this commit the tree contains no conventional build/install/log trees, firmware images, private-key files or tracked local configs under the patterns below. .gitignore:1–19 excludes the usual outputs and private overrides. firmware/sdkconfig.defaults:29–36 is source configuration. The course PDF and draft map are inputs. Earlier revisions, other branches and untracked device files were outside this scan. No matching plaintext secret was found. This is a limited signature scan of the pinned tree, not a history, binary, or entropy audit.

```bash
git ls-files | wc -l
git ls-files | grep -Ei '(^|/)(build|install|log|artifacts|managed_components|__pycache__|\.env|sdkconfig)(/|$)|\.(elf|bin|o|pyc|bag|mcap|pem|key|p12)$'
git grep -IlEi '(BEGIN (RSA |OPENSSH |EC )?PRIVATE KEY|gh[pousr]_[A-Za-z0-9]{30}|github_pat_[[:alnum:]_]{36}|AKIA[A-Z0-9]{16}|(password|api_key|secret|token)[[:space:]]*[:=])' -- .
```

135 paths, no matches. These checks ran on a temporary index populated from the hash-verified snapshot. No credential values are included here.

## 4. Ranked additional findings

These are source-level exposures. A finding does not establish that the rover moved, that any installed image has these exact settings, or that a physical protection failed.

### Safety — resolve before any powered motion

1. **Critical | Finite test exception to inhibit and duty.** GPIO4 is assigned at HWP:31 but disabled by firmware/sdkconfig.defaults:34–36. D:188–205 reports UNKNOWN when disabled. Normal live supervisor authorization blocks it (B:553–564, W:164–170,204–207). W:226–265 only checks asserted stop for the bench inhibit condition. C:653–673 explicitly exempts unconfigured UNKNOWN for wheel tests. HWP:57–63, W:501–524 and C:570–575,730–736,870–876 allow a separate ±100% direct duty test and omit normal slew. This is intentional legacy behavior in docs/SAFETY.md:6 and firmware/tests/test_control_core.c:763–830, contrary to the present rules. H p10 documents that separate range. A manual HTTP 409 in H p12 is not evidence that every path rejects UNKNOWN.
2. **Critical | Different timeouts by authority.** C:675–696 checks the finite deadline (up to 5000 ms, HWP:63) instead of the regular 300 ms command lease during a wheel test. F:696–715 and C:345–355 handle detected agent loss separately. A missing client need not imply a lost agent. C:738–798 only runs the stall check in RPM modes above threshold with valid encoders. Manual direct duty and finite duty are excluded. Invalid feedback resets monitoring. No universal 600 ms no-progress guarantee follows from the profile.
3. **High | Startup and sustained stall differ.** At startup C:77–104 uses the larger of the configured timeout and expected pulse period plus 100 + 50 ms, bounded by HWP:61,82,86. Tracking uses 600 ms by default when monitored. C:765–784 refreshes on one increasing count, consistent with H p10 but inconsistent with the count-based description in docs/SAFETY.md:14 and the apparent meaning of P:43–49. Do not treat the two-count field as enforced. Reversal checks exist at C:813–821,860–866. Physical switching delay is UNKNOWN.
4. **High | Defaults are not fixed ceilings.** P:22–58 permits changing watchdog up to 350 ms and duty up to 60%. HWP:50–61 and CFG:76–94 accept operating duty up to 80%, watchdog up to 350 ms and stall up to 5000 ms. Current rules require 35%, 300 ms, 80 ms reversal deadtime and 600 ms stall. C:402–409 falls back to configured limits for out-of-range requested caps. B:605–608 retains positive requested values, potentially disagreeing with MCU enforcement at C:466–468,494–497.
5. **High | Stale data can look healthy.** B:684–696 treats either fresh wheels or status as connectivity but reads readiness, faults and inhibit from the last status regardless of status age. P:329–335 specifies 0.35 s odometry timeout, L:199,247 loads it, yet B:78,684–688 uses the 0.5 s wheel window and reason. B:230–232 records filtered receipt, B:434–439 tests transform availability without an age bound, and B:788 derives trust without filtered age. B:226–228 updates scan freshness on any receipt. A supervisor status bit alone cannot prove localization or valid obstacle coverage. The MCU's own inhibit check remains separate.

### Correctness

6. **High | Calibration synchronization is incomplete.** B:287–312 keys a read on revision only, ignores exceptions and has no explicit expiry for a never-completed future. A different boot with the same revision may retain old PPR. CLI:285–300 compares more fields than this background path. A pending or late read must not make a new boot appear calibrated.
7. **Medium | Publication failures are aggregated across unrelated streams.** F:669–703 lets a successful wheel or status send clear a run of IMU send failures. Track independent counters. This can obscure a loss pattern but does not establish why the historical rate was low.
8. **Medium | Simulation and hardware disagree.** SIM:49,58,73–80,99–102 vs P:18–21,50–58,67–75. At 200 PPR the simulation gets roughly ten times the pulse resolution of the provisional hardware. It cannot establish low-speed performance or GPIO4 integrity. NAV:185 also permits 0.15 m/s upstream of the base's 0.12 clamp.

### Maintainability

9. **Medium | Duplicate policy and misleading defaults.** CLI:414–416 reads rate targets from P, whereas F:669–689 uses compile-time periods and B:74,199 has its own default. CFG:30–44, SIM:73–80 and P duplicate values. docs/INTERFACES.md already exists. Update it in B1 and explicitly distinguish targets, conditional publishes, source timestamps and observed rates. Keep indispensable MCU hard constraints independent of editable input.
10. **Medium | Test portability.** The pure image routine shares a module with unconditional ROS imports (V:9–16). scripts/test_all.sh:39–68 assumes a suitable sanitizer environment and a sourced build or container. Report unrun suites separately. No tracked GitHub Actions workflow was present on this base.

## 5. Proposed task queue and acceptance criteria

No implementation is authorized by this audit. Keep each task on its own branch. All proposed tests below are offline unless separately authorized. Treat a hardware claim as UNKNOWN until independently witnessed and recorded.

| Priority / task | Acceptance test |
|---|---|
| B1 — interface record and CI | Update existing docs/INTERFACES.md. Pin the Jazzy environment. Compile and test the native core, run isolated colcon tests and publish results. Verify interface names, message types, units, frames and conditional rates against source. Preserve the existing manual page. Separate unavailable dependencies from passing tests. |
| Safety prerequisite for B2 — request explicit scope approval | With no hardware connected, require every authority to reject missing, unknown or asserted inhibit, out-of-policy values and stale feedback. Confirm no automatic restart. Test the policy at duty 35/36%, lease 299/300 ms, reversal 79/80 ms and no-progress 599/600 ms, including finite tests, wrong mode, invalid encoders and agent/client loss. Never loosen the timers to pass. Decline infeasible operations. No physical approval inferred. |
| B2 — configuration and attainable motion | Give each value units, reason, origin and validation. Compare host, generated MCU defaults, runtime readback and simulation. Reject unsupported or extrapolated duty/RPM cells. Test straight, reverse, both turn signs, pivot, zero and combined maxima. Preserve ratio under common scaling, reject sparse-pulse cases that violate the stall requirement and report saturation. Verify stale status, stale TF, reboot with same revision and delayed configuration replies fail closed. |
| B3 — IMU | Test recorded identity cases 0x68, 0x70, invalid ID and read failure. Verify axis signs, units and stationary calibration rejection during motion. Instrument time at acquisition, publish, receive and filter, with per-stream failure counters. Require a documented rate and jitter result against 40 Hz under representative traffic. No assumed root cause. |
| B4 — wheel identity | Derive one order and one logical-to-electrical sign mapping. Test FL/FR/RL/RR for forward, reverse, clockwise and counterclockwise with exactly one inversion and UNKNOWN during unobservable coasting. Preserve the manual page and command paths. Physical polarity remains a separate gate. |
| B5 — Gazebo Harmonic | Derive geometry from karv2_description. Verify parity of topic names, types, TF ownership, scan and IMU frames and encoder quantization. Require an isolated domain with no hardware agent or serial access. Check dropout and simulated stops. |
| B6 — optional ranges | Disabled by default. HWP:27–36 reserves GPIO13 for servo and GPIO32 for ADC. Proposed GPIO15/MTDO and GPIO5 have reset strapping roles. Resolve all four assignments before wiring. Verify divider levels, boot states, I²C address, pullups and bus timing with the existing IMU on 21/22. Require nonblocking timeout, staggered ultrasonic acquisition and correct sensor_msgs/Range frames, units and invalid-reading behavior without degrading IMU or control timing. No pin approval here. |

**External pin reference:** Espressif, [ESP32-WROOM-32 datasheet, strapping pins](https://www.espressif.com/sites/default/files/documentation/esp32-wroom-32_datasheet_en.pdf#page=11). Verify the actual module and carrier before B6.

## 6. Review without operating the rover

Inspect the one-file diff against the pinned baseline. Repeat the native and dependency-light commands above on an isolated development host. Compare the kinematic probe with H pp8–9 and inspect the separate state branches in C:653–696,730–798. Do not run bringup, flash, manual drive, wheel tests or a calibration write to verify this report. Keep the draft disabled (config/mission_igvc_draft.yaml:13).

**Interview summary.** The controller already preserves a turn ratio when it reaches its software RPM cap. That cap is higher than the measured wheel capability at the allowed duty. Each motor can therefore run out of output independently before the shared limiter notices. Slowing both wheels can also push the inner wheel below the encoder resolution needed for timely stall detection. The planner must reject requests that cannot meet both constraints. The other lesson is to inspect every route to the motor driver. A safe default in one route does not protect a separate diagnostic route.
