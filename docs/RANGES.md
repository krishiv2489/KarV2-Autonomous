# B6 · Optional range sensors

Both firmware options default off. The standard launch does not run karv2_ranges.
Its startup parameters sonar and tof also default false. No range input has
motion authority. A missing topic, stale sample or invalid range never proves a
clear path. Do not use these streams for navigation until validated.

## Electrical review remains open

The [GPIO contract](../firmware/core/include/karv2/hw_pins.h) reserves 13 for
the servo and 32 and 33 for ADC. None are released. The proposed GPIO5 echo
and GPIO15 trigger are [ESP32 strapping pins](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32/schematic-checklist.html).
External levels during reset can affect boot configuration.

| Channel | Candidate for compile tests | Unresolved before wiring |
| --- | --- | --- |
| HC-SR04 A | TRIG 13, ECHO 32 | Servo and ADC reservations |
| HC-SR04 B | TRIG 15, ECHO 33 | GPIO15 reset state and ADC reservation. GPIO5 excluded |
| VL53L0X | SDA 21, SCL 22 | Shared IMU bus at 100 kHz, 7-bit address 0x29 |

These are candidates only. KARV2_SONAR requires KARV2_SONAR_PINS_REVIEWED.
CI exercises both flags in a disposable build. It provides no electrical approval.
Confirm actual carrier routing, boot levels on cold start and reset, trigger
thresholds and ground reference. Never connect 5 V echo directly. Verify both
dividers and worst-case logic levels with instruments. Verify breakout supply,
pull-up voltage, combined pull-ups, address and rise time on the shared bus.
Keep GPIO4, enable, motor, encoder and serial assignments unchanged.
Use a different carrier or dedicated sensor controller if these conflicts remain.

## Data path

- The [HC-SR04](https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf)
  pair alternates 12 µs RMT triggers at least 65 ms apart by scheduler target.
  GPIO interrupts capture echo edges. A 30 ms deadline, stuck-high echo or
  transmit failure yields invalid data. Conversion assumes 343 m/s.
- The optical task uses [Pololu VL53L0X](https://github.com/pololu/vl53l0x-arduino/tree/9f3773cb48d4e4e844d689cfc529a06f96d1d264)
  with an ESP-IDF adapter. Only KARV2_TOF pulls that dependency. Initialization
  may wait in this separate task. Continuous mode targets 100 ms. The task
  polls ready every 20 ms with a 5 ms driver timeout per bus operation.
  Only raw device status 11 passes the initial gate. This is a basic check,
  without the full ST quality calculations. No result for 200 ms yields
  invalid data. A bus error latches invalid until restart. Resource allocation
  failure may leave a stream absent.
- Neither control nor IMU loop waits for a range conversion. Shared bus
  contention remains possible. One latest result per channel is retained.
  The executor takes at most one per pass, round robin, dropping samples
  aged 200 ms or more. The MCU stamp marks result recording, including
  polling delay. Rebuild the shared interface on both ends.
- The optional ROS node maps each stream to ROS time anchored at first
  reception. It drops zero timestamps, repeats, older timestamps within
  a boot, retired boots and unknown IDs. Zero or out-of-policy distance
  becomes NaN. The beam points along local +X. Nominal full fields of view
  are provisional. Mounting poses are UNKNOWN. No TF is fabricated.
  Supply surveyed base_link transforms before spatial fusion.

## Verification

Run the native test_control_core suite including test_optional_range_boundaries.
test_range_limits_and_invalid and test_range_clock_rejects_stale_and_retired_boot
check conversion and sequencing. test_isolated_optional_range_topics runs with
synthetic samples on localhost domain 94 in CI. It verifies default silence,
all three topics, metres, beam metadata and invalid values. The two ESP-IDF
jobs build default and dual-option configurations without a device.

Physical acceptance is UNKNOWN. After separate electrical review, with motor
power isolated, compare known targets, no return, stuck echo, optical dropout,
cross-talk and I²C faults. Measure trigger spacing and timeouts. Compare
[IMU timing](IMU.md), control deadlines, errors and serial traffic before
and after with representative traffic. Reject any timing regression or
unexplained loss. No physical observations are claimed here.
