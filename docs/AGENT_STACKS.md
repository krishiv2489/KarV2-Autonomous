# KarV2 development stacks

KarV2 uses a project-local workflow for Codex and Antigravity. It loads one
review section from each upstream stack on every task. The complete skill
directories stay available for deeper work. Only the project entry point
is registered for discovery so overlapping names cannot overwrite one another.

| Stack | Pinned source | Routine | Additional guidance |
| --- | --- | --- | --- |
| P-Stack | [Lauren Tan's Cursor plugin](https://github.com/cursor/plugins/tree/3f7f415a493a0d5d42c8a178469f0146e8e7f6a1/pstack) | Check affected consumers | Architecture, behavioral tests, TDD |
| N-Stack | [norbertgrzenkowicz/nstack](https://github.com/norbertgrzenkowicz/nstack/tree/a667d5cff86d320bc26e445d6eb488db6fe8fc22) | Locate the root cause | Reproduction, negative cases, verification |
| B-Stack | [broomva/bstack](https://github.com/broomva/bstack/tree/e0002d488ca4687e39e17579b3335d5ed3a9b8de) and [companions](https://github.com/broomva/skills/tree/19bee8d2604dbc5e85de43e37b64ccb698e583a9/skills) | Record current state and authority boundaries | Dependency chains and review evidence |
| G-Stack | [garrytan/gstack](https://github.com/garrytan/gstack/tree/4473f879229f05922d2ba0b6271b20a8e162ec5a) | Check review and test integrity | Design, QA, debugging and release review |

The original P-Stack lives in the Cursor plugin monorepo. The N-Stack
NOTICE identifies that upstream. B-Stack's Codex marketplace manifest selects
the companion roster. The catalog counts 60 P-Stack, 78 N-Stack, 16 B-Stack
and 69 G-Stack entries. Some describe similar activities.

## Use in a new checkout

Use Python 3.10+ and Git. The first command fetches the pinned revisions over
HTTPS. Subsequent tasks work offline with the same Git checkout.

```bash
python3 scripts/stacks.py begin
python3 scripts/stacks.py list
python3 scripts/stacks.py finish
```

Run begin before planning. Use list to find specialist files and read their
instructions as needed. Run finish after testing. If you committed work,
supply `--base` with the starting commit. Without that argument finish compares
the working tree to HEAD. Review untracked files separately.

The installer keeps versioned sources and license notices under the Git
metadata directory in karv2-stacks. Pi deployment excludes Git metadata.
`install` explicitly warms the cache. `check` validates it without fetching.
An altered checkout fails validation. Save local edits and move the affected
revision directory aside before reinstalling. A pin change requires reviewing
upstream changes and rerunning the tests.

## Scope

The shared entry point is [.agents/skills/karv2-stacks/SKILL.md](../.agents/skills/karv2-stacks/SKILL.md).
AGENTS.md and the Antigravity always-on rule request the same steps.
CI reloads the four checks and runs installer tests on pull requests and
main pushes. This verifies integration. It cannot attest to an agent's reasoning.

This is a source-based skill installation. It does not install machine-wide
plugins, change shell profiles, collect conversations, add background workers,
configure model providers or enable automatic release hooks. Optional native
tools may require additional dependencies. The common workflow needs no Bun,
node modules or vendor accounts. No skill authorizes hardware actions.
