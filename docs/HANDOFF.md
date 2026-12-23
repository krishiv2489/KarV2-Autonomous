# KarV2 technical handoff

Engineering record from *KarV2_Final_Technical_Handoff.docx*, 22 December 2026, RoboFest Gujarat 6.0 IGVC Level 2, application R620260273. Team David Putra 6.9cc, Institute of Technology, Nirma University.

This Markdown adaptation preserves the hardware baseline, calibration tables, event history and recovery evidence. Historical actuation commands and private archive links are omitted. Use the [audit](AUDIT.md) to reconcile versions and [decisions](DECISIONS.md) for current constraints. **Keep traction isolated.** No historical test, including the rows above 35% below, authorizes a repeat.

## What was demonstrated

The December bench work isolated each wheel and its encoder. The final five-second closed-loop test averaged 12.28 RPM at a 12 RPM request. The manual web interface displayed telemetry and rejected arming when independent feedback was UNKNOWN. Loaded tracking, braking distance, thermal margin, autonomous traversal and course completion remain UNKNOWN.

### Firmware generations

| Period | Architecture | Evidence boundary |
|---|---|---|
| Earlier commissioning | Laptop, Python Motor Lab, ESP32 serial line v1 at 115200 baud | Commissioning v2.0.0 used a different protocol, 250 ms watchdog and 100 ms keepalive. Its limits do not carry over. |
| Dec 19 ROS baseline | Pi 5, Ubuntu 24.04, Jazzy, micro-ROS Agent, XRCE-DDS UART0 at 460800 baud, ESP-IDF 5.5.7 and FreeRTOS | 35% ordinary duty, 75 RPM configured maximum, 300 ms watchdog and 80 ms reversal delay. Legacy finite tests differed. |
| Event fallback | Separate Arduino/PlatformIO standalone, Quick, RC and Timed variants | An RC upload was reported. Spinning, early stops and a rightward curve were reported. Installed image and retained NVS are UNKNOWN. Do not assume a ROS controller on boot. |

The ESP32 USB connector was reportedly lifted on Dec 21. Connector retention, PCB pads, USB-UART integrity and repair status are UNKNOWN. Inspect with power removed before considering a connection. Keep standalone archives separate from this repository.

## Hardware and geometry

- Raspberry Pi 5 with 4 GB RAM, ESP32-S NodeMCU with WROOM-32, four nominal 100 RPM Johnson geared motors, four BTS7960 HW-039 bridges, one per wheel, and single-channel optical encoders. Continuous current capacity is UNKNOWN.
- RPLIDAR A1M8 and an MPU-family IMU. An ESP32-CAM and VL53L0X were exploratory hardware. No accepted range-sensor integration is implied.
- 2020 extrusion frame and prototype deck. Recorded chassis 340 × 240 × 150 mm, wheel diameter 70 mm, width 40 mm, wheelbase 220 mm and centre track 310 mm. Nominal overall envelope 340 × 350 mm excludes protrusions. Effective skid track 300 mm is provisional.
- In base_link, wheel centres are at x = ±0.110 m and y = ±0.155 m, front and left positive. Nominal origin is 35 mm above ground. Mount offsets, minimum clearance and actual mass need verification. The 3.50 kg chassis and 0.15 kg per wheel were model assumptions.

### Wheel wiring and ten-revolution calibration record

| Wheel | RPWM | LPWM | Encoder GPIO | Mask | Counts | PPR | mm/pulse |
|---|---:|---:|---:|---:|---:|---:|---:|
| FL | 25 | 26 | 34 | 1 | 199 | 19.9 | 11.05 |
| FR | 27 | 14 | 35 | 2 | 200 | 20.0 | 11.00 |
| RL | 16 | 17 | 36 | 4 | 203 | 20.3 | 10.83 |
| RR | 18 | 19 | 39 | 8 | 199 | 19.9 | 11.05 |

These are recorded assignments and one calibration series. The source profile retains zero PPR placeholders. The handoff records a later calibrated MCU. Repeatability and active readback are UNKNOWN. Preserve FL/FR/RL/RR order. The historical inversion vector is [0, 1, 0, 1]. Verify physical polarity separately. Coasting direction cannot be measured by a single channel.

### Power and interlocks

The reported motor supply was a 3S 11.1 V 2200 mAh LiPo. The separate 3S3P logic pack and buck showed approximately 5.10 V, yet the Pi reportedly shut down after roughly 20 seconds on battery and stayed up on its charger. Loaded voltage, wiring losses, fuse ratings, thermal performance and independent cutoff acceptance remain UNKNOWN.

GPIO23 commands the driver enable network. GPIO4 is independent feedback. The two-terminal traction switch alone provides no independent contact measurement. The historical baseline reported UNKNOWN and normal web authorization returned HTTP 409. A status or heartbeat response of 200 says nothing about motor authority. Never infer release from GPIO23. See [hardware](HARDWARE.md) and [S1 requirements](DECISIONS.md).

## Lifted wheel measurements

For a time window Δt in seconds and wheel count increase ΔN, RPM = 60 × ΔN / (PPR × Δt). At diameter 0.070 m, ideal speed = π × 0.070 × RPM / 60. The table retains the handoff's rounding. Speed is equivalent rolling speed, not measured vehicle travel.

### Dec 19 all-wheel sweep, one second per row

All 11 historical finite requests reported completion. These measurements describe the old diagnostic build. **35% is the current temporary ceiling.** There was no simultaneous 35% row.

| Duty | Δ counts FL/FR/RL/RR | FL RPM | FR RPM | RL RPM | RR RPM | Mean RPM | m/s | km/h |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 0% | 0/0/0/0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.000 | 0.00 |
| 10% | 0/0/0/0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.000 | 0.00 |
| 20% | 3/3/2/0 | 9.0 | 9.0 | 5.9 | 0.0 | 6.0 | 0.022 | 0.08 |
| 30% | 5/6/6/4 | 15.1 | 18.0 | 17.7 | 12.1 | 15.7 | 0.058 | 0.21 |
| 40% | 8/9/9/7 | 24.1 | 27.0 | 26.6 | 21.1 | 24.7 | 0.091 | 0.33 |
| 50% | 11/12/11/10 | 33.2 | 36.0 | 32.5 | 30.2 | 33.0 | 0.121 | 0.43 |
| 60% | 15/15/14/12 | 45.2 | 45.0 | 41.4 | 36.2 | 41.9 | 0.154 | 0.55 |
| 70% | 17/18/17/15 | 51.3 | 54.0 | 50.2 | 45.2 | 50.2 | 0.184 | 0.66 |
| 80% | 20/22/21/19 | 60.3 | 66.0 | 62.1 | 57.3 | 61.4 | 0.225 | 0.81 |
| 90% | 26/28/27/25 | 78.4 | 84.0 | 79.8 | 75.4 | 79.4 | 0.291 | 1.05 |
| 100% | 27/30/28/25 | 81.4 | 90.0 | 82.8 | 75.4 | 82.4 | 0.302 | 1.09 |

### Individual tests

| Wheel | 35% for 2 s, counts | RPM |
|---|---:|---:|
| FR | 14 | 21.00 |
| RR | 10 | 15.08 |
| RL | 13 | 19.21 |
| FL | 13 | 19.60 |

Only the selected wheel accumulated counts in each reported isolation test.

| Duty, 3 s | FL counts / RPM | RL counts / RPM |
|---|---:|---:|
| 20% | 7 / 7.04 | UNKNOWN |
| 25% | 12 / 12.06 | 11 / 10.84 |
| 30% | 16 / 16.08 | 17 / 16.75 |
| 35% | 21 / 21.11 | 21 / 20.69 |

### Final closed-loop test, 12 RPM for 5 s

| Wheel | Counts | Mean RPM | Deviation |
|---|---:|---:|---:|
| FL | 20 | 12.06 | +0.50% |
| FR | 21 | 12.60 | +5.00% |
| RL | 21 | 12.41 | +3.45% |
| RR | 20 | 12.06 | +0.50% |

Reported mean 12.28 RPM, ideal rolling speed about 0.0450 m/s. Boot ID 5348485788175840891 remained stable. Terminal result 2 (COMPLETED), state 0 and fault flags 0. No settling time, ground accuracy or braking result follows from these averages.

### Why low speed was difficult

At 20 PPR and 12 RPM a pulse arrives about every 250 ms. Dividing the first pulse by a single 10 ms tick would produce a false 300 RPM. The corrected estimator uses the first pulse as an anchor. Tracking progress refreshes on each genuine increment. The historical replay distinguished approximately 610 ms on the old timer from 260 ms of actual no-progress time.

The recorded controller used Kp 0.35, Ki 0.80, Kd 0 and feed-forward 0.45. Breakaway floors were 22% on FL/FR/RL and 27% on RR. Startup and tracking have different timing. The nominal 600 ms tracking timeout is not evidence that all current modes enforce it. See [audit findings](AUDIT.md).

## Telemetry and operator station

| Stream | Target Hz | Dec 19 observation, 10 s |
|---|---:|---:|
| MCU status | 4 | 3.98 |
| Wheel state | 25 | 22.47 |
| IMU | 40 | 30.10 |
| LiDAR | 10 | 0, absent in this bench run |

Another connected LiDAR run reported about 7 Hz. The IMU used SDA 21 and SCL 22, address 0x68 and WHO_AM_I 0x70. Chip identity, orientation and bias acceptance remain UNKNOWN. The IMU rate missed the target. Separate sensor timing from transport and host filtering before diagnosing it.

The Pi-hosted manual UI used one browser lease, pointer and keyboard hold-to-run, release-to-zero, a latching stop, 450 ms command timeout and 1.2 s heartbeat timeout. Its speed slider scales requested velocity. The browser timeouts are separate from the MCU watchdog. Follow [interfaces](INTERFACES.md) for the actual data paths.

## Recovery evidence

| Record | Historical value |
|---|---|
| ESP-IDF candidate | `firmware/build/karv2_autonomous_mcu.bin` |
| Candidate SHA-256 | `54cab47715a49ca38af6916297301f5096b08abd11db4bf25ff76b3ba2436e87` |
| MCU configuration | Revision 2, generation 1, persisted, reported PPR calibrated |
| CLI regression | 9 passed on Pi in that run |
| Stall report | `artifacts/test_reports/20261219T112915Z`, native sanitizer pass and 25 ROS tests |
| Manual web report | `artifacts/test_reports/20261219T123457Z`, 33 ROS tests and 17 tools tests reported |

The runs overlap. Do not add their counts. The recorded candidate hash is not an identification of the current device. Preserve the original image, partition table, NVS, profile, logs and exact source revision before any separately approved recovery. The agent previously held the serial port during a failed upload. Avoid concurrent port owners. See [recovery](RECOVERY.md).

## Course context and unresolved gates

The competition drawing described a 12 × 8 m area and 1 m buffer. Approximate drawing coordinates in metres were start (1.50, 1.50), navigation stop (5.50, 1.50), box (7.70, 1.50), terrain (6.90, 4.30), stop action (7.00, 6.80) and finish (10.25, 6.80). The box is an obstacle. These coordinates are neither surveyed waypoints nor proof of traversal. Keep [the draft](../config/mission_igvc_draft.yaml) disabled.

Before any separately approved physical stage, resolve connector damage, loaded power, fusing, physical isolation, independent feedback and no-restart behavior. Then reconcile image, configuration, sensor age, encoder repeatability and polarity. Ground calibration, effective track, slip, stopping distance and terrain clearance still require independent evidence. Follow the [approved stage order](DECISIONS.md). This document grants no hardware authorization.
