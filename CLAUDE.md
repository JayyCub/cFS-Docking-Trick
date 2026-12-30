# CLAUDE.md

Guidance for Claude Code (and its subagents) working in this repository. The
human-facing docs are [README.md](README.md), [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md),
[docs/OPERATIONS.md](docs/OPERATIONS.md) and [docs/DEV_REFERENCE.md](docs/DEV_REFERENCE.md).

## What this is

A Crew Dragon / ISS rendezvous and docking simulator. NASA cFS flight software
(in Docker) flies the chaser; a NASA Trick + JEOD simulation (native, on the
host) is the world; they meet over SimLink, a lock-step UDP link. Python ground
tools and a browser console command the vehicle and show its telemetry; a
three.js viewer draws the scene.

| Path | What | Who owns it |
|---|---|---|
| `fsw/apps/{gnc_app,nav,rcs,sim_io}` | the four mission apps (C) | this project |
| `fsw/rpod_defs` | mission configuration: tables, MIDs, startup, FDIR (`MISSIONCONFIG=rpod`) | this project (derived from NASA's template) |
| `fsw/cfe`, `fsw/osal`, `fsw/psp`, the other `fsw/apps/*`, `fsw/tools/*` | NASA submodules, pinned | NASA: **never modify** |
| `sim/SIM_rpod`, `sim/models/rpod` | Trick S_define, input files, C++ models | this project |
| `ground/` | mission database, console server and pages, viewer, link libraries | this project |
| `tools/` | smoke test, closed loop, Monte Carlo, diagnostics, checkers | this project |
| `tests/` | Python unit and flight/ground parity tests; `tests/mc_baseline/` | this project |

## Commands

| Task | Command | Time |
|---|---|---|
| Build flight software (`-Werror`) | `CFS_NO_PORTS=1 CFS_CONTAINER=fsw-build scripts/cfs-dev.sh make` | 2-5 min |
| FSW unit tests (UT-Assert, 195) | `CFS_NO_PORTS=1 CFS_CONTAINER=fsw-ut scripts/cfs-dev.sh make unit-test` | ~10 min |
| One app's unit tests, rebuilt | `CFS_NO_PORTS=1 CFS_CONTAINER=fsw-ut scripts/cfs-dev.sh bash -c 'make O=build-ut UT=TRUE install && cd build-ut/native/default_cpu1 && ctest -R coverage-<app>-'` | 1-3 min |
| Run cFS alone, ports published | `CFS_CONTAINER=fsw-tooltest scripts/cfs-dev.sh bash -c 'cd build/exe/cpu1 && exec ./core-cpu1'` | - |
| SimLink smoke test (cFS running) | `python3 tools/simlink_smoke.py` | 1 min |
| Table integrity (cFS running) | `python3 tools/table_integrity_check.py` | 30 s |
| Ground + tool tests | `python3 -m unittest discover -s tests/ground` and `-s tests/tools` | seconds |
| Viewer, console and score tests | `node --test tests/viewer/*.test.mjs` | seconds |
| Markdown links | `python3 tools/check_docs_links.py` | seconds |
| Sim vs FSW model check | `python3 tools/check_consistency.py` | seconds |
| shellcheck, as CI's 0.9.0 | `docker run --rm -v "$PWD":/mnt -w /mnt --entrypoint sh koalaman/shellcheck-alpine:v0.9.0 -c 'shellcheck -x run.sh scripts/*.sh tools/*.sh sim/build.sh ground/viewer/tools/*.sh fsw/rpod_defs/cpu1/container-start'` | seconds |
| Repeated cFS starts in one container | `docker compose run --rm rpod tools/reboot_check.sh` | 1 min |
| Build the sim | `sim/build.sh` (`--clean` after header layout changes; it detects most itself) | 1-5 min |
| One closed loop (docks or not) | `tools/closed_loop.sh` | ~4 min |
| World-model checks | `python3 tools/check_world.py` | a few minutes |
| Monte Carlo regression gate | `MC_BASELINE=tests/mc_baseline/seeds_1_20.jsonl tools/monte_carlo.sh 1 20` | ~45 min |
| Watch a Monte Carlo (read-only; `--lan` for a phone) | `python3 tools/mc_dashboard.py` | - |
| Thruster failures, flown and judged | `python3 tools/thruster_failures.py` (`--list`, or names) | ~1 min a flight |
| Mission requirements over a Monte Carlo | `python3 tools/mc_verify.py run_logs/mc_<stamp>/results.jsonl` | seconds |
| NAV against truth over a Monte Carlo | `python3 tools/nav_accuracy.py run_logs/mc_<stamp>` | ~1 min |
| Verification matrix (write / CI check) | `python3 tools/trace_matrix.py` / `--check` | seconds |
| Everything, interactively | `./run.sh` | - |
| Everything in one container (no Trick needed) | `docker compose up`; `docker compose run --rm rpod tools/closed_loop.sh` | first build 30+ min |

CI (`.github/workflows/ci.yml`) runs the ground and tool tests on Python 3.10 and
3.12, the viewer tests, the link check, the verification matrix check and
shellcheck; builds the FSW and runs the smoke test, table integrity, MM/FM tools
and a CFDP downlink inside an Ubuntu 22.04 container; the FSW unit tests;
cppcheck; and CodeQL. `closed-loop.yml` builds the all-in-one image and flies one
docking in it. The Monte Carlo runs locally.

## Rules

**Realism and functionality.** Nothing may lose functionality or realism in
the flight software or the sim. When a cleanup and a behaviour change are both
needed, make them separate commits.

**Verification gate.**
- Comment, doc or ground-only changes: build what they touch, run the tests above.
- Any change to FSW behaviour (`fsw/apps/{gnc_app,nav,rcs,sim_io}`, `fsw/rpod_defs`
  tables) or to sim models/inputs: the 20-seed Monte Carlo against
  `tests/mc_baseline/seeds_1_20.jsonl` must pass `tools/mc_compare.py`.
  Closed-loop runs are **not bit-repeatable** (wall-clock schedule interleaves
  with the lock-step), so never gate on same-seed equality. When a change is
  meant to move the results, say so, show the comparison, and replace the
  baseline in the same commit.

**Two vehicle models, on purpose.** The sim's as-built vehicle
(`sim/SIM_rpod/Modified_data`) and the flight software's belief
(`fsw/apps/*/fsw/tables`) are deliberately separate copies; the difference is
modelling error the GNC must absorb. Never merge or sync them.
`tools/check_consistency.py` fails only on what must match.

**One ground definition.** `ground/mission_db.py` is the ground's only source of
MIDs, packet layouts, commands, events and limits. Change it together with the
FSW header it mirrors; `tests/ground/test_fsw_parity.py` checks them against
the headers and tables. Add a parity test for anything new.

**NASA code.** Never edit a NASA submodule. Configure NASA apps through
`fsw/rpod_defs` (tables, `*_platform_cfg.h`, `*_mission_cfg.h`).

**Ports: one cFS at a time.** Published ports: 1234 CI_LAB (commands), 5005
SIM_STATE in; the host side uses 2234 TO_LAB telemetry, 2235 the console's
telemetry tap, 5006 SimLink commands, 7777 Trick's variable server, 8080 the
console, 8090 the Monte Carlo dashboard. Only one cFS may publish ports. Parallel builds and unit tests use
`CFS_NO_PORTS=1` and a unique `CFS_CONTAINER` name. Never run ground tools
against localhost while a closed loop or Monte Carlo is running, except
`tools/mc_dashboard.py`, which only reads files.

**Running scripts.** Bash reads a script as it runs: never edit
`tools/monte_carlo.sh`, `tools/closed_loop.sh` or `scripts/lib.sh` while one is
running. Never stop a process or container you did not start.

**Compatibility.** Python must run on 3.10 (no backslashes inside f-string
expressions, no 3.11+ stdlib). Shell must pass shellcheck 0.9.0 and the latest.
TO_LAB's telemetry destination from the container is `host.docker.internal`
(`db.resolve_tlm_dest`), not 127.0.0.1, except in CI where cFS runs in the job's
own container (`RPOD_TLM_DEST=127.0.0.1`).

**Host quirks (macOS, Intel, Docker Desktop).** The user's shell is zsh: it does
not word-split unquoted variables, a glob with no match is an error, and
`path` is tied to `PATH` (never use it as a variable name). Put multi-step
logic in a Python script or `bash -c '...'`. A sleeping Mac steps the Docker
VM clock and fails OSAL's `timer-test`: rerun it awake. HS's CPU monitor
does not work under Docker Desktop (documented).

## Conventions

- New source files start with an `SPDX-License-Identifier: Apache-2.0` line
  (after the shebang, before a Trick header comment).
- Every Python tool uses argparse, with the module docstring as its help.
- A test, smoke step, CI step or analysis that verifies a requirement in
  `docs/REQUIREMENTS.md` carries a `Verifies: <ID>` tag (`#`, `/* */` or
  `<!-- -->`); regenerate `docs/VERIFICATION_MATRIX.md` with
  `tools/trace_matrix.py` in the same commit.
- Record user-visible changes in `CHANGELOG.md` under `[Unreleased]`, and keep
  ARCHITECTURE / OPERATIONS / DEV_REFERENCE true to the code in the same change.
- Commits: a short imperative subject naming the area (`gnc:`, `CI:`,
  `docs:` ...), a body saying why and how it was verified. One logical change
  per commit.
- Branches: work on a feature branch and open a PR into `main`. Pushing,
  merging, and anything on GitHub settings or other repositories need the
  owner's go-ahead.

## Subagents

Agent definitions live in `.claude/agents/`. Use them for self-contained work,
and keep design decisions, FSW/sim behaviour changes and the Monte Carlo
gate in the main session.

| Agent | Model | Use for |
|---|---|---|
| `log-digest` | Haiku | build, test, CI and Monte Carlo logs, reduced to a verdict plus the lines that matter |
| `code-auditor` | Haiku | checking docs, READMEs and requirements against the code; traceability sweeps; every finding with file:line evidence |
| `fsw-unit-tester` | Sonnet | UT-Assert unit tests for one mission app, from a written spec, in its own worktree |

- Give each agent a complete spec: files, the goal, the commands to run, and
  what to report. It starts with no memory of the conversation.
- At most three agents that build at once (4-core host); only the main session
  runs cFS with ports, closed loops or Monte Carlo. A worktree agent first runs
  `git submodule update --init --recursive` (about a minute) and needs about
  550 MB of disk (submodules, checkout, `fsw/build-ut`).
- Agents never push, merge, publish ports, edit NASA submodules, or change
  FSW behaviour to make a test pass: they report bugs, and the main session
  decides.
- Verify an agent's claims before relying on them, and review its diff
  before merging it.
