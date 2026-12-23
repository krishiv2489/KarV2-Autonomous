# KarV2 engineering decisions

Accepted 2026-12-23 after [Stage A](AUDIT.md). These are requirements for upcoming changes. B1 records the decisions and tests existing software. The current firmware still contains the exceptions listed in [Interfaces](INTERFACES.md#motion-authority).

## Delivery order

| Stage | Deliverable |
|---|---|
| B1 | Interfaces, handoff, decisions, native C and Jazzy CI |
| S1 | One safety policy for every output path |
| B2 | Profile validation and feasible wheel speeds |
| B4 | Canonical wheel order and direction |
| B5 | Gazebo Harmonic with matching ROS interfaces |
| B3 | IMU identification, bias calibration and timing |
| B6 | Optional range sensors, disabled by default |

Each stage needs its own branch, tests and review before the next stage. No live motion is authorized here.

## S1 · Non-negotiable bounds

| Quantity | Bound | Allowed runtime tightening |
|---|---:|---|
| Absolute applied duty, either polarity | 35% maximum | Lower ceiling only |
| Watchdog / keepalive expiry | 300 ms maximum | Shorter only |
| Reversal deadtime | 80 ms minimum | Longer only |
| Sustained no-progress stall timeout | 600 ms maximum | Shorter only |

Use **one compile-time constant** for the temporary 35% ceiling. No profile, persisted configuration, session, calibration or test may raise it. Remove the 100% duty exception from the default build. Reconsider the ceiling only after the owner confirms fuses and E-stop, through a separate review.

Every motion path, including finite wheel and direct-duty tests, requires genuine released GPIO4 feedback, the same duty ceiling and a keepalive within 300 ms. UNKNOWN, missing or asserted feedback cannot grant motion. A finite duration is not a keepalive. GPIO23 is an output and cannot prove release.

Every mode applying duty must fault if encoder pulses are missing. Invalid feedback cannot reset the monitor or count as progress. Preserve and document the bounded startup allowance for the first pulse. The existing RPM calculation uses the greater of the configured timeout and one expected pulse interval plus 100 ms grace and 50 ms margin, with a 5 s absolute bound. This is a one-time acquisition allowance. It must not extend tracking, restart on invalid samples or relax the watchdog. Document how startup is bounded when there is no RPM target. Remove the unused two-count setting consistently across the profile, schemas, interfaces, firmware and tools, with explicit compatibility handling for stored configurations.

## B2 · Feasible commands

The robot profile owns reviewed operating limits, units, reasons and measurement provenance within the firmware bounds. Each wheel must be deliberately stopped or within its validated nonzero RPM range for the active limit and conditions. Account for breakaway, sustained pulse timing and the weakest wheel. Do not infer a loaded limit from a lifted average.

Preserve curvature with a common scale on linear and angular velocity when feasible. Reject incompatible limit combinations and commands for which no common feasible solution exists. Do not silently zero one wheel, clip sides independently, increase duty or extend the stall timeout to make a command fit. Missing calibration remains UNKNOWN.
