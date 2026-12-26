# Plan: long approach

Status: the first version is built and flown (20 of 20 dock, [VV_REPORT.md §4](../VV_REPORT.md#4-mission-results-against-the-idss-contact-conditions)); [ARCHITECTURE.md](../ARCHITECTURE.md) describes it. Differences: event 34 reports the hold point, and the Memory Dwell table, already full at 16 entries, does not. The second version is not started. Written 24 December 2026 against `b18bc72` plus the uncommitted GO-interlock and propellant-alert work then on `gnc/go-interlock`. Line numbers will drift; symbols are given so they can be found again. Read [CLAUDE.md](../../CLAUDE.md) first: its rules on the Monte Carlo gate, ports, commits and pushing apply here.

How sure each statement is: **[read]** seen in the code, **[recorded]** taken from an existing flight recording, **[calculated]** by hand, **[inferred]** reasoning not yet tested. Nothing was built or flown for this plan.

## Goal

Start Dragon a few hundred metres out, stop at a hold point, wait for GO, then fly in through the existing 20 m and 3 m holds. The nominal 25 m start and its Monte Carlo baseline stay exactly as they are.

### In the first version

- A `long_approach` scenario: start about 235 m from the port, on the docking axis.
- A third, outer hold point at 220 m.
- Per-scenario stop time and propellant limit in the test tools.
- Its own Monte Carlo baseline.

### Not in the first version

- Starting beyond LIDAR range (see [Second version](#second-version-400-m-with-a-gps-to-lidar-handover)).
- Closing faster than 0.30 m/s.
- R-bar approaches, altitude changes, anything past 1 km.
- Go/no-go rules based on the approach ellipsoid, communications or lighting.

## What limits range today

| Item | Today | Evidence | Effect |
|---|---|---|---|
| LIDAR range | 0.3 to 250 m, 35° half-angle | [read] `hardware.py:43-50`; gate in `chaser_sensors.cc:268` | **Hard limit for the first version** |
| LIDAR pose | Only within 30 m | [read] `chaser_sensors.cc:276` | NAV cannot estimate the error in the station's broadcast attitude (0.02°) beyond 30 m. The docking axis is then uncertain by about 7-8 cm at 220 m (1σ) [calculated], inside FSW-NAV-009 |
| LIDAR accuracy | 5 mm + 0.1 %, 0.5 mrad | [read] same file | About 0.24 m range and 0.12 m sideways per reading at 235 m; NAV averages it down |
| Relative GPS | 0.5 m independent error per receiver, correlated over 300 s | [read] `hardware.py:52-55` | NAV assumes 1 m **white** noise each cycle (`nav_filter.c`, section 4b; `nav_cfg_tbl.c:33`), so it is overconfident. Harmless with LIDAR, blocks the second version |
| NAV validity | σ ≤ 0.5 m and ≤ 5 mm/s | [read] `nav_cfg_tbl.c:48-51`, end of `NAV_Step` | Met with LIDAR in about 10 s [calculated] |
| Clohessy-Wiltshire model | Linear, in NAV and in GNC feed-forward | [read] `gnc_app.c`, translation feed-forward | Error at 400 m about 1e-7 m/s², against 2e-5 of modelled noise [calculated]. Not a limit |
| Closing envelope | 0.36 m/s, flat from 20 m to 1000 m | [read] `gnc_param_tbl.c:151-155` | Already covers the range |
| Speed cap | 0.30 m/s until hold point 1 fires, then 0.10 m/s | [read] `gnc_app.c:935`, `gnc_param_tbl.c:29-32` | Sets the flight time |
| Hold points | Two: 20 m and 3 m | [read] `gnc_app.c:568-582`, `gnc_param_tbl.c:77-78` | **Needs code for a third** |
| Corridor | 15° cone; only counted inside 20 m | [read] `gnc_param_tbl.c`, `CorridorCheckRange_m` | At 220 m the cone is 59 m wide. Not a limit |
| Drift check | Free drift, 120-5600 s, 10 m clearance | [read] `GNC_APP_DriftSafeRange` | Reports only. Works at any range |
| Sideways speed | 0.05 m/s maximum | [read] `gnc_app.c`, lateral channel | A start far off axis is slow: `far_start` spent about 275 s removing 7 m [recorded] |
| SimLink | Floats in metres, doubles for GPS | [read] `simlink_icd.h` | **No change needed** |
| Console | Charts autoscale; limits come from `mission_db.py` | [read] `charts.js:75-86` | No change needed |
| 3D viewer | Corridor cone drawn 30 m long (`viewer.js:161-171`) | [read] | Cosmetic. The overview camera sits a fixed 45 m from the midpoint of the vehicles (`viewer.js:372`), so at 235 m neither is likely in frame [inferred] |
| Stop times | Monte Carlo 1100 s, `run_scenarios.py` 1300 s, `RUN_nominal` 3600 s, `closed_loop.sh` 2400 s | [read] `monte_carlo.sh`, `run_scenarios.py:93` | The first two are too short |
| Propellant | MSN-010 allows 30 kg | [read] `REQUIREMENTS.md:46`, `mc_verify.py:38` | Will be exceeded. Tanks hold 1000 kg |

### Reachable without code, and with it

| Change | Reach | What you get |
|---|---|---|
| Scenario row only | About 235 m (250 m less start dispersion and margin) | Flies in at 0.30 m/s, stops only at 20 m and 3 m |
| Table changes only | The same 235 m | **Not usable for an outer hold.** Setting `HoldPoint1_m` to 220 also applies to the nominal flight: at 25 m it fires immediately, the 20 m hold is lost, and the slower inner speed cap applies from the start. That breaks the baseline |
| New hold point (code) | 235 m with a hold at 220 m | The first version |
| Honest GPS noise and range-dependent NAV validity (code) | About 400 m | The second version |

## Estimate

Measured on the recorded `far_start` flight: 0.30 m/s cruise used 0.0325 kg/s, or 0.108 kg per metre, mostly attitude and position limit cycling. The nominal 20-seed baseline averages 523 s and 19.8 kg to contact.

| Start | Extra cruise | Time to contact | Propellant to contact |
|---|---|---|---|
| 25 m (today) | none | 523 s | 19.8 kg |
| 235 m, hold at 220 m | 210 m: +700 s, +23 kg | about 1300 s | about 50 kg |
| 400 m, hold at 220 m | 375 m: +1250 s, +41 kg | about 1850 s | about 68 kg |

The long rows are [calculated], ±30 %. They add about 5 kg and 60 s for the extra stop and restart, and assume GO arrives promptly. Waiting at 220 m costs little against orbital drift (about 0.2 kg per 1000 s), but `far_start` suggests limit cycling costs more. Measure it.

## Design

### 1. Start point

"On the V-bar" needs care. The station flies pitched -3.5° and yawed -2° (`geometry.py:88-90`), so the docking axis leaves V-bar by about 4°. At 220 m the axis is roughly 13 m below V-bar and 7 m to port. The flight software steers to the docking axis, so the hold is **on the docking axis, near the V-bar**. Say that in the docs.

Start on the axis, or sideways correction at 0.05 m/s dominates the flight. Extrapolating the settled part of `far_start` gives this starting offset (LVLH, added to the nominal start):

```python
"start": {"offset_m": [210.0, -7.8, 13.9]}
```

This is [calculated] from a recording. Recompute it from `geometry.py` when implementing, and add a unit test that the start lies within 1 m of the docking axis.

### 2. Outer hold point

New table field `HoldPoint0_m = 220.0`; 0 disables it. `GNC_CheckParams` requires it to exceed `HoldPoint1_m` when both are used.

**It must not fire on a 25 m start.** The existing test is "range is at or below the point", which is already true at 25 m. So hold point 0 has three states:

1. **Undecided** at power-up and after GO releases an abort.
2. On the first guidance cycle with valid relative navigation: **armed** if range exceeds the point plus braking distance, otherwise **skipped**.
3. **Skipped** once it fires, so it stops Dragon at most once per approach.

Do not re-arm whenever range rises above the point: station-keeping around 220 m would trigger the hold again.

Firing copies hold point 1: capture `HoldRange_m`, go to HOLD, send an event. Use a new event ID and keep the words "awaiting GO", because `tools/auto_go.py` matches them. The speed cap depends on `HoldPt1Armed`, so it stays 0.30 m/s until 20 m and needs no change.

All eight bits of the GNC flags byte are used [read]. Report the state through the event and one new Memory Dwell entry (`md_dw01.c`, mirrored by `MD_GNC_DWELL` in `mission_db.py`). Do not widen the packet.

### 3. Tools

- Optional `stop_s` and `max_prop_kg` per scenario in `scenarios.py`, read by `run_scenarios.py`. `long_approach`: 1700 s and 75 kg.
- `MC_STOP` for `monte_carlo.sh`, default 1100. `RPOD_SCENARIO` already passes through.
- `mc_verify.py` takes the propellant limit from the scenario, default 30 kg.

### 4. Viewer

Take the corridor length from the starting range, with 30 m as the minimum, and scale the overview camera's distance with separation.

## Order of work

Each commit leaves the tests passing.

1. **Tools**: per-scenario stop time and propellant limit, `MC_STOP`, unit tests. No change to any flight.
2. **Scenario only**: `long_approach` from 235 m with today's two holds. Fly it once, then correct the estimates in this file.
3. **Outer hold point**: table field, validation, logic, event, dwell entry, parity, unit tests. Run the nominal gate.
4. **Viewer** scaling.
5. **Baseline and documents**: 20 seeds of `long_approach`, requirements, docs, changelog, matrix.

Commits 1 and 2 are the smallest thing worth having. Commit 3 makes it a realistic rendezvous.

## Tests

| Test | Where |
|---|---|
| Start inside the point: never fires, phases and commands identical to today | `gnc_app_phase_tests.c` |
| Start outside: fires once, brakes early, holds, GO continues | same |
| Range wandering around 220 m after GO does not fire again | same |
| Abort outside then GO: armed. Abort inside then GO: skipped | same |
| Navigation invalid on the first cycles: decision waits | same |
| Validation: negative, not finite, not above hold point 1, zero allowed | `gnc_app_param_tests.c` (also update its count of float fields) |
| Table, dwell list and event parity | `tests/ground/test_fsw_parity.py` |
| Scenario start on the docking axis and inside LIDAR range | `tests/ground/test_scenarios.py` |
| Outer hold point below the LIDAR's maximum range | `tools/check_consistency.py` |

**Monte Carlo gate**

- **Nominal, 20 seeds: must MATCH the existing baseline. Do not replace it.** Hold point 0 is skipped at 25 m, so any shift means the logic is wrong.
- **Long approach, 20 seeds:** all dock, under 75 kg, FSW-NAV-009 met. Save as `tests/mc_baseline/long_approach_seeds_1_20.jsonl`. The nominal gate takes about 17 minutes for 1100 s flights on this laptop, so expect about 26 minutes at 1700 s [calculated].

## Documents and requirements

IDs were free on 24 December, counting the uncommitted work. Check again.

| Document | Change |
|---|---|
| `REQUIREMENTS.md` | MSN-001 (start range): add the long approach. MSN-010: limit it to the nominal start. New MSN-012: long approach within 75 kg. FSW-GNC-006: three hold points. New FSW-GNC-018: hold point 0 only applies to approaches that start outside it |
| `ARCHITECTURE.md` | Hold points; docking axis against V-bar; what NAV cannot see beyond 30 m |
| `OPERATIONS.md` | Scenario table, extra GO, `MC_STOP` |
| `VV_REPORT.md` | Long-approach results |
| `CHANGELOG.md`, `VERIFICATION_MATRIX.md` | Entry; regenerate the matrix with `tools/trace_matrix.py` |

## Decisions for the owner

| Question | Recommendation |
|---|---|
| Start at 235 m or 400 m? | 235 m first. 400 m needs navigation work |
| Hold at 220 m? | Yes. From general knowledge, not this repository, it resembles real Crew Dragon waypoints (about 400, 220 and 20 m) |
| Close faster than 0.30 m/s? | Not yet. It adds a speed schedule and new braking cases. Raising the cap also changes the nominal 24-20 m leg |
| Separate propellant limit? | Yes. Raising MSN-010 would weaken the nominal check |
| Make it the default? | No |

## Risks, most serious first

1. **The new hold logic disturbs the nominal flight.** Covered by the skipped state, unit tests and the gate.
2. **Dragon does not settle at 220 m.** GO passes through CORRECT, which needs under 5 cm sideways error plus low rates. The 0.002° jitter in the broadcast attitude moves the axis by about 8 mm there, and its slow drift by several centimetres [calculated]. If it struggles, consider an entry threshold that grows with range, as a separate change with its own gate.
3. **Propellant** is an extrapolation from one flight.
4. **LIDAR lost at long range.** NAV falls back to relative GPS and is overconfident. See [CAMERA_NAV.md](CAMERA_NAV.md); its first fix helps here too.
5. **Little margin to the LIDAR limit**: 15 m at the start.
6. **Conflicts with other work** on GO handling in `gnc_app.c` and on `auto_go.py`. Rebase before commit 3.

## Second version: 400 m with a GPS-to-LIDAR handover

Start at 400 m on relative GPS, pick up the LIDAR at 250 m, hold at 220 m. Starting offset about [375, -14, 23] m [calculated]. It needs:

- **Honest GPS noise first** (commit 1 of [CAMERA_NAV.md](CAMERA_NAV.md)). Without it NAV would declare itself valid on GPS alone in about 45-100 s [calculated] with errors far above its claimed 5-6 cm.
- **Range-dependent validity**, for example 0.5 m + 0.5 % of range, and a longer allowance for navigating without LIDAR when far out.
- **A separate accuracy requirement** for GPS navigation. FSW-NAV-009 allows 1.2 m at 400 m, which correlated GPS error can approach.
- **A handover test**: the first LIDAR fix must be accepted, not rejected ten times and then forced through a filter restart.
