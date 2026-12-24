# Plan: thruster health panel

Status: first version built, flown and through the Monte Carlo gate (24 December
2026); the flights' results are finding F-8 of [VV_REPORT.md](../VV_REPORT.md). The
second version is not started. Written so that a new session
can build it without other context. Read [CLAUDE.md](../../CLAUDE.md) first: its
rules on the Monte Carlo gate, ports, commits and pushing apply here.

## Goal

While a flight is running, the operator can unlock a panel in the ground
console and set each Draco thruster's maximum thrust to 0–100 %. At 0 % the
thruster is dead. The point is to play with failures mid-approach and see how
the flight software copes.

The flight software is **not told**. It has to notice from how the vehicle
moves, as it would in flight.

### In the first version

- A health value per thruster in the simulation, changeable at any time.
- A locked-by-default panel in the console.
- Marks on weak or dead thrusters in the 3D view, live and in replays.
- The values in the flight recording.

### Not in the first version

- Telling the flight software to stop using a dead thruster (see
  [Second version](#second-version-tell-the-flight-software)).
- Thrusters stuck open, wrong pointing, or slow valves.
- New fault detection in the flight software. If the panel shows a gap, record
  it as a finding; fixing it is separate work.

## What exists today

**On/off only, from a terminal.** `tools/sim_set.py` sets any simulation
variable through Trick's variable server (port 7777). In zsh, quote the name:

```bash
tools/sim_set.py "hw.rcs.enabled[5]" 0    # T05 dies
tools/sim_set.py "hw.rcs.enabled[5]" 1    # and comes back
```

**The `thruster_out` scenario** sets `hw.rcs.enabled[4]` to 0 at 300 s
([scenarios.py](../../sim/SIM_rpod/Modified_data/scenarios.py)). In the flight
checked on 24 December, the flight software noticed about 7 s after the approach
restarted and went to HOLD.

**The 16 thrusters** (`DRACO` in
[geometry.py](../../sim/SIM_rpod/Modified_data/geometry.py)):

| Thrusters | Job | Panel |
|---|---|---|
| T00–T03 | Aft-facing deorbit thrusters, disabled in the sim and in flight software | Shown greyed out, not settable |
| T04–T07 | Approach group: push Dragon forward | Settable |
| T08–T11 | Brake-yaw group | Settable |
| T12–T15 | Brake-pitch group | Settable |

**What the flight software watches.** Only forward and backward thrust along the
docking axis, and only acts on it during APPROACH: three judged cycles in a row
with less than half the expected change in speed cause a HOLD
(`GNC_APP_CheckActuatorHealth` in
[gnc_app.c](../../fsw/apps/gnc_app/fsw/src/gnc_app.c), then LC actionpoint 1 and
SC RTS 3). Burns under 5 mm/s are not judged. Side thrust and turning are not
checked. A thruster at about 70 % may never trigger it.

## Design

### 1. Simulation: `DracoRcs`

Files: [draco_rcs.hh](../../sim/models/rpod/rcs/include/draco_rcs.hh),
[draco_rcs.cc](../../sim/models/rpod/rcs/src/draco_rcs.cc)

- Add `double health[RPOD_RCS_MAX_THRUSTERS]`, `trick_units(--)`, 0 to 1. The
  constructor sets every value to 1.
- In `update()`, multiply `level[i]` by the health value before the force is
  computed. Thrust, torque, propellant flow and the live view's plumes all
  follow from `level`, so nothing else needs changing. It takes effect at the
  next 5 ms step, even in the middle of a pulse.
- Clamp in the model as well: a value outside 0–1 is limited to it, and a
  non-finite value counts as 0. The variable server can write anything.
- Keep `enabled` and `thrust_scale` as they are. `enabled` is configuration and
  what the scenarios use; `thrust_scale` is the 2 % unit-to-unit error. Health
  is separate from both.
- With every health at 1, results must be unchanged.

A reduced thruster keeps its normal specific impulse, so propellant use drops in
proportion. A real weak thruster would also be less efficient. State this
simplification in the header's assumptions.

### 2. Recording and replay

- Add `hw.rcs.health[0..15]` to
  [logging.py](../../sim/SIM_rpod/Modified_data/logging.py).
- [make_replay.py](../../tools/make_replay.py) draws plumes from the on-times
  the flight software **commanded**, so a dead thruster would still show a full
  plume. Multiply by the recorded health.
- Older recordings have no health channel. Treat a missing value as 1
  everywhere (replay and viewer), or old replays will break.

### 3. Console server

File: [viewer_bridge.py](../../ground/viewer_bridge.py). It already holds the
connection to the variable server and sends the hand controllers through it.

- **Read:** add `"rcs_health": ("hw.rcs.health", 16)` and
  `"rcs_enabled": ("hw.rcs.enabled", 16)` to `_ARRAYS`. The values then arrive
  with every `/viewer/stream` message. The panel must show what the simulation
  reports, not what it last asked for.
- **Write:** add `POST /viewer/thrusters` to `handle_post`, next to
  `/viewer/hc`. Suggested bodies: `{"thruster": 4, "percent": 70}` and
  `{"restore": true}`.
- **Validate** as `parse_hc` does, but reject bad input instead of clamping it:
  an integer thruster from 4 to 15 (not a boolean) and a finite number from 0 to
  100. Never pass a variable name or text from the browser into `_send`.
- Setting one thruster per request means two open tabs cannot overwrite each
  other's changes.
- `console_server.py` already refuses requests from other sites and serves only
  this machine. Keep the new route behind the same checks.
- **No timeout.** The sticks are centred when the page goes quiet; failures must
  stay in place if the page closes. A new flight starts at 100 %.

### 4. Console panel

Files: `ground/web/console/` ([index.html](../../ground/web/console/index.html),
[console.js](../../ground/web/console/console.js),
[scenario.js](../../ground/web/console/scenario.js) as the pattern to follow).
Put the panel in its own module, `thrusters.js`.

- Opened by a button beside **Scenarios**.
- **Locked by default**, and locked again on every page load. Unlocking shows a
  clear "failures armed" banner. The lock only prevents accidents; it is not a
  security measure.
- One slider and one **Kill** button per settable thruster, grouped by job, and
  one **Restore all**.
- Locking the panel again leaves the failures in place. Any thruster below 100 %
  stays visible while the panel is locked or closed, for example "2 thrusters
  degraded" beside the button.
- Send a slider's value on release, or at most a few times a second.
- A thruster turned off by a scenario (`enabled` = 0) shows as "failed by
  scenario". **Restore all** changes health only.
- Disabled, with the reason shown, when the simulation is not connected.
- Usable by keyboard and readable by a screen reader; state never shown by
  colour alone.

### 5. 3D view

File: [viewer.js](../../ground/viewer/viewer.js)

- Mark each weak and dead thruster at its nozzle, with a different shape or
  label for the two, not only a colour.
- Live plumes shrink by themselves, because they use `hw.rcs.level`.

## Tests

| What | Where |
|---|---|
| Health 1 gives exactly the old thrust; 0.7 gives 70 % of force, torque and propellant; 0 stops a pulse part way through; bad values are clamped | New file in `tests/tools/`, compiling `draco_rcs.cc` on its own as [test_capsule_contact.py](../../tests/tools/test_capsule_contact.py) does. The model needs only `rpod_math.hh`, not Trick or JEOD |
| The route accepts good values and rejects bad ones (T00–T03, 16, −1, 101, NaN, text, booleans) without sending anything | [test_viewer_bridge.py](../../tests/ground/test_viewer_bridge.py) |
| The route is refused for other sites | [test_console_routes.py](../../tests/ground/test_console_routes.py) |
| Replays scale plumes by health, and still work without the channel | [test_make_replay.py](../../tests/tools/test_make_replay.py) |
| Panel starts locked, sends the right body, shows the reported values | [console_ui.test.mjs](../../tests/viewer/console_ui.test.mjs) |

Also run `tools/lint_sim.sh`, the full ground, tool and viewer tests, and the
document checks listed in CLAUDE.md.

**Then fly it:**

1. One normal flight, panel untouched: docks as usual.
2. T04 at 0 % during the approach (20 m to 3 m): expect a HOLD.
3. T04 at 70 %: see whether it is noticed, and how drift and propellant change.
4. One brake thruster at 0 %, then two: note what happens. The outcome is not
   known, and a poor one is a finding, not a failed test.
5. **Restore all**, then GO: the approach continues.
6. `tools/run_scenarios.py`: every scenario still ends as expected.

**Then the gate.** This touches a sim model, so CLAUDE.md requires the 20-seed
Monte Carlo against `tests/mc_baseline/seeds_1_20.jsonl` (about 17 minutes on
the owner's laptop). It must **match**: with every thruster at 100 % nothing
should move. Do not replace the baseline. Never use the panel or `sim_set.py`
while a Monte Carlo is running.

## Documents to update

- [CHANGELOG.md](../../CHANGELOG.md), under `[Unreleased]`.
- [OPERATIONS.md](../OPERATIONS.md): how to use the panel, and the existing
  fault-injection examples.
- [ARCHITECTURE.md](../ARCHITECTURE.md): §7.3 (the Draco model) and the viewer
  section.
- [REQUIREMENTS.md](../REQUIREMENTS.md): one new simulation and one new ground
  requirement (the next free IDs were SIM-008 and GND-008), with `Verifies:`
  tags on the tests. Then run `python3 tools/trace_matrix.py`.

## Order of work

Separate commits, each leaving the tests passing:

1. Simulation health value, recording and model test.
2. Console route and its tests.
3. Panel and its tests.
4. 3D view marks and replay scaling.
5. Documents.

**Start from `main` after pull request #17** (damping Dragon's swing on the
docking ring) is merged, because it replaces the Monte Carlo baseline. Check
that first.

Open a pull request and ask the owner before merging.

## Second version: tell the flight software

A switch that takes a dead thruster out of use in the flight software, so that
flights with and without that knowledge can be compared. The thruster table
already has an `Enabled` field per thruster
([rcs_thr_tbl.c](../../fsw/apps/rcs/fsw/tables/rcs_thr_tbl.c)), and `rcs`
allocates only to enabled thrusters. Two things to find out first:

- how the console can load and activate a changed table during a flight;
- whether the remaining thrusters can still push and turn in every direction
  with one or two missing.

Try the first version before deciding on this one.
