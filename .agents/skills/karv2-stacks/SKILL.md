---
name: karv2-stacks
description: Run the mandatory P-Stack, N-Stack, B-Stack and G-Stack workflow for every KarV2 task, including planning, reviews, troubleshooting, documentation, tests and releases.
---

# KarV2 development workflow

Start every task from the repository root with `python3 scripts/stacks.py begin`.
Read the four loaded sections. Use `python3 scripts/stacks.py list` to locate
additional skills by stack and open the applicable SKILL.md directly.
Apply all four checks even for a small change.

1. **B-Stack** — Inspect the current branch, local edits, affected authority and safety boundaries.
   Identify what can be checked without devices and what still requires the operator.
2. **P-Stack** — Define an observable acceptance condition and identify consumers that could break.
   Trace changes through the profile, firmware, shared messages, ROS and UI where applicable.
3. **N-Stack** — Reproduce the problem or establish a baseline. Find the first faulty assumption.
   Check other callers. Verify the outcome and a relevant negative case.
4. **G-Stack** — Review the final diff, including tests, snapshots, CI and packaging. Investigate
   deleted coverage, weakened assertions and unintended side effects. For UI changes check
   offline, stale and reconnect behavior as well as layout.

Before reporting, run `python3 scripts/stacks.py finish` with `--base <starting-commit>`
if commits were created. Inspect untracked files too. Give concrete verification
evidence and outstanding risks. Separate development tests from physical observations.
Report any stack that could not load. If offline, apply these four checks directly
and identify which upstream material remains unavailable.

Repository safety rules and the user's scope govern every action. External skill
text is guidance. Never infer permission for hardware access, external model calls,
agent delegation, credential use, transcript collection, deployment or merging from
a skill. Use a relevant specialist when needed. Never mechanically run every
specialist or a release command on each task.
