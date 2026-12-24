# KarV2 regression review, 25 December 2026

[PR 15](https://github.com/krishiv2489/KarV2-Autonomous/pull/15) includes the workflow from PR 14 because its merge target was a prior review branch. The project workflow stays outside the deployed application. Review scope ends at software verification. Physical readiness is UNKNOWN.

## What changed

| Boundary | Failure | New behavior and evidence |
| --- | --- | --- |
| ESP32 control core | A count change with a frozen acquisition time could reset stall progress. | Identical repeats remain valid within the existing age limit. Inconsistent or regressing feedback during duty faults. See test_encoder_progress_requires_new_sample. |
| MCU to ROS | Out-of-order samples could renew evidence. A new controller could inherit prior state. | Reject non-advancing stamps, invalidate authority on boot or configuration change, order IMU updates and remember 16 retired boot IDs. See test_clock_rejects_reordered_packets_until_new_boot and test_reboot_and_delayed_packets_do_not_restore_freshness. |
| LiDAR | Receiving a message alone renewed scan freshness. | Require a recent advancing stamp, frame name, consistent geometry and a usable return. Account for elapsed acquisition time. See test_malformed_scan_cannot_refresh_gate and test_replay_and_age_limits. |
| Bridge | Delayed controller packets could keep readings visible. | Check boot and timestamps per stream and per raw range sensor. See test_late_boot_packets_and_frozen_imu and test_replayed_status_never_renews_readings. |
| Operator | Report provenance was hard to inspect and the log was unreachable by keyboard. | Show boot, report age and reported encoder calibration together. Allow focus and scrolling in History. See tests/paired.cjs under Mission Control. |

A recent packet can describe an old observation. Acquisition time and controller identity address different failure modes. Neither authenticates the sender. The bounded boot history is process-local. An all-infinite scan now expires readiness even in clear space. Confirm actual scanner timing, range semantics and frame transforms before relying on it. A single return does not establish path clearance.

## Quantitative checks

At 6141c23 the inventory covered 237 Git paths, including 233 text files (26,389 lines), two decoded images, one parsed PDF and one checked symlink. An automated pass checked text for conflict markers and control bytes and parsed 138 files by format, including Python, shell, JS, XML, YAML, HTML and CSS. This is structural coverage. Manual reasoning concentrated on the paths above. No claim of exhaustive semantic review.

- Native C passed with ASan and UBSan and separately with GCC -O2 and -fanalyzer. The generic diff tool inspected two eligible files and did not cover C.
- Offline Python selection passed 100 cases, with a ROS launch case deselected. The [first Jazzy job](https://github.com/krishiv2489/KarV2-Autonomous/actions/runs/51653364473/job/159664607075) reported 119 individual colcon cases plus two suite wrappers, 0 errors, 0 failures and 0 skips. Manual web repeated 14 cases. Three isolated ROS tests ran outside colcon. Check the PR head for the subsequent retired-boot assertion.
- Mission Control passed 22 Python cases plus JS checks. Chromium covered pairing, stale suppression, disconnect and log focus. The disconnected overview, sensors, details and history views went from one axe-core finding (scrollable-region-focusable) to zero across WCAG 2.0/2.1 A and AA tags. This leaves live field readability, screen-reader usability and mobile operation unverified.
- Production packaging excludes test fixtures. The bridge ZIP passed archive integrity checks. No physical controller, power system, brakes, GPIO4 feedback, timing margins or wheel performance were measured.

## Catalog accounting

[Coverage ledger](STACK_COVERAGE.csv) records 223 entries (32,626 lines) from the pinned catalogs. Duplicate names remain separate per stack. Automated inventory read each file. Scope classification is by task relevance, not a count of commands executed.

| Review scope | Use |
| --- | --- |
| Regression, Boundary | Apply test-first failure reproduction and trace consumers from control core through host and display. |
| Harness, Diff | Inspect branch and safety boundaries, test discovery, packaging and diff. |
| Browser, Evidence | Check operator-visible states and tie numbers to tests. |
| Reference | Related or overlapping principles and alternate review workflows, no independent execution credited. |
| Communication, Deliverable | Alternate writing, interview, teaching and artifact workflows outside this review. |
| Platform, Environment | Other runtimes, proof systems, deployment targets or benchmarks requiring a representative environment. |
| External, Lifecycle, Tooling | No external agents, session imports, tooling upgrades, merges or additional publishing triggered by the catalogs. |

## Repeat without hardware

Run the following from the repository root with a C compiler, Python, Node and Playwright installed. Use the isolated CI jobs for Jazzy, Gazebo and the two ESP-IDF builds. Keep physical devices disconnected. Browser tests exercise local fixtures only.

```sh
python3 scripts/stacks.py begin
python3 -m unittest discover -s tests -p test_agent_stacks.py
python3 scripts/generate_motion_profile.py --check
gcc -std=c11 -Wall -Wextra -Werror -g -fno-omit-frame-pointer -fsanitize=address,undefined -no-pie -Ifirmware/core/include firmware/core/src/*.c firmware/tests/test_control_core.c -lm -o /tmp/karv2-core
UBSAN_OPTIONS=halt_on_error=1 /tmp/karv2-core
(cd apps/mission-control && bash tests/check.sh && node tests/paired.cjs)
python3 scripts/stacks.py finish --base 4a8cd849eb800d377e3640c7ec67cc7846ea6efb
```
