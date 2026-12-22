# KarV2 Hardware Contract & Pinout

Verify all wiring physically against this contract before energizing motor power. Wheel order everywhere is `FL (0), FR (1), RL (2), RR (3)`.

## 1. Compute & Peripherals

- **Onboard Computer**: Raspberry Pi 5, 4 GB RAM, Ubuntu Server 24.04 ARM64, ROS 2 Jazzy.
- **MCU**: ESP32S NodeMCU ESP-WROOM-32 (`ESP32-D0WD-V3 rev3.1`), CP2102 USB-UART onboard (`UART0`).
- **LiDAR**: Slamtec RPLIDAR A1M8 via CP2102 USB adapter (`115200` baud).
- **Motor Drivers**: Four independent HW-039 / IBT-2 (BTS7960) H-bridge modules.
- **Motors**: Four nominal Johnson-type 100 RPM brushed geared DC motors. Exact rated current/stall/gear ratio unverified; do not assume 43 A marketing claim is continuous.

## 2. ESP32 GPIO Pin Assignment (Verified against M1 Baseline)

| Subsystem / Wheel | RPWM GPIO | LPWM GPIO | Encoder GPIO | Notes |
|---|---:|---:|---:|---|
| FL (0) | 25 | 26 | 34 | Input-only GPIO34; verify external 3.3 V pullup |
| FR (1) | 27 | 14 | 35 | Input-only GPIO35; `FR_REVERSE=1` historical |
| RL (2) | 16 | 17 | 36 | Input-only GPIO36; verify external 3.3 V pullup |
| RR (3) | 18 | 19 | 39 | Input-only GPIO39; `RR_REVERSE=1` historical |

- **Common Enable Bus (`R_EN`/`L_EN`)**: `GPIO23` through maintained hardware inhibit switch.
- **Independent Inhibit Feedback**: `GPIO4` (`CONFIG_KARV2_INHIBIT_GPIO_ENABLED=n` until the circuit is verified). It is a separate logic proof of the switch position; `physical_inhibit` is NEVER inferred from `GPIO23`.
- **IMU (`I2C_NUM_0`)**: `GPIO21` SDA, `GPIO22` SCL, 100 kHz. Address `0x68` (`0x69` fallback). Supports `WHO_AM_I = 0x70` (MPU6500-compatible, previously confirmed) and `0x68` (MPU6050).
- **Reserved / Do Not Reuse**: `GPIO13` (former servo), `GPIO32`, `GPIO33` (reserved ADC), `GPIO1`/`GPIO3` (`UART0` micro-ROS USB serial).

## 3. Independent physical-inhibit feedback circuit

The existing series switch in the `GPIO23`/driver-enable path cannot provide
feedback while `GPIO23` is LOW: the MCU is driving the same enable net and a
low command masks the switch position. Do not connect `GPIO4` to that net.

Use a second, electrically independent pole on the inhibit switch (DPST/DPDT)
or a separately rated auxiliary contact:

1. Keep the existing switch pole in series with the motor-driver enable bus.
2. Connect the auxiliary contact so it connects `GPIO4` to the ESP32 **3.3 V**
   rail only in the physical RUN/enable position. In the physical
   INHIBIT/OFF position the contact is open.
3. Fit an external 10 kOhm pulldown from `GPIO4` to ESP32 ground. The firmware
   also enables the ESP32 internal pulldown when feedback is enabled.
4. Use the ESP32 logic ground as the reference. GPIO4 must see only 0–3.3 V;
   it must not see the traction-battery voltage, driver-enable voltage, or a
   5 V logic rail.

This preserves the default `KARV2_INHIBIT_ACTIVE_LOW=y` meaning: LOW is
`ASSERTED_STOP`, HIGH is `RELEASED_RUN`. A broken/open feedback wire therefore
fails low to STOP. Leave `CONFIG_KARV2_INHIBIT_GPIO_ENABLED=n` until the
operator has verified the auxiliary contact, resistor, common ground, and
logic voltage with motor/traction power disconnected.

## 4. Sensors & Measured Geometry

- **Encoders**: Four single-channel LM393 optical encoders (rising edge PCNT, `1000 ns` glitch filter). Single-channel encoders cannot detect true direction during coasting, external spin, or reversal; firmware reports `dir_estimate = UNKNOWN` and withholds `measured_rpm` (`NaN`) whenever direction is ambiguous.
- **Geometry (`config/robot_profile.yaml`)**:
  - Frame: `0.340 x 0.240 x 0.150 m` (`length x width x height`), measured
  - Approximate frame-platform underside: `0.090 m` above ground; this is not verified minimum obstacle clearance
  - Wheel diameter/radius: `0.070 / 0.035 m`, measured geometry
  - Axle-centre wheelbase: `0.220 m`, measured
  - Tyre width: `0.040 m`, measured
  - Physical wheel-centre track: `0.310 m`, measured from `0.270 m` inner tyre gap plus two `0.020 m` half-widths
  - Effective skid-steer track: `0.300 m`, still provisional until the gated rotation test
  - Nominal wheel envelope: `0.290 x 0.350 m`; nominal robot envelope: `0.340 x 0.350 m`, with accessory protrusions still unverified
  - `base_footprint` is ground-centred; `base_link` is axle-centred at `z=0.035 m`; wheel joints use FL `(0.110, +0.155)`, FR `(0.110, -0.155)`, RL `(-0.110, +0.155)`, RR `(-0.110, -0.155)` m
- **IMU mounting remains provisional**: the board measurements imply board front edge `x=+0.095 m`, centre `y=-0.010 m`, and approximate sensor height `z=0.065 m` relative to `base_link`; the actual chip x-offset is not known, so the profile keeps an explicitly provisional x proxy and must not be treated as a measured chip transform.
- **LiDAR mounting remains provisional**: the profile now uses the measured approximate central placement and `z=0.215 m` relative to `base_link` (`0.250 m` above ground), but scan-plane height, yaw, roll, and pitch still require physical verification.

## 4. Power & Grounding Blockers

- Motor battery historical: 3S 11.1 V 2200 mAh 30C LiPo; electronics pack: 3S ICR18650 + buck converter.
- **Release blocker**: Verify Pi 5 5V/5A rail stability under simultaneous RPLIDAR A1M8 + ESP32 USB load (`vcgencmd get_throttled == 0x0`). Use rated fuses, common signal ground, and anti-backfeed protection. Do not disable Pi USB current limits.
