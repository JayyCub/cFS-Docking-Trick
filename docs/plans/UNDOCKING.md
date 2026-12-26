# Plan: undocking and departure

Status: being built on the branch `sim/undocking` (24 December 2026). Where this plan and the code differ, the code and [ARCHITECTURE.md](../ARCHITECTURE.md) are right: opening speeds, step numbers and the rule for lost navigation changed while it was built. Written so that a new session can build it without other context. Read [CLAUDE.md](../../CLAUDE.md) first: its rules on the Monte Carlo gate, ports, commits and pushing apply here.

**Evidence.** File and line references are to commit `b18bc72`. On 24 December another session had uncommitted changes in `gnc_app` and `rcs` (turn-rate limits, propellant estimate), which shift `gnc_app.c` by about 10 lines. Search by function name, and rebase on that work first. JEOD paths are relative to the local JEOD source that `scripts/env.sh` points at.

- **(inferred)** marks something reasoned or worked out by hand, not confirmed in code or by a run.
- Everything else was read in the code.

## Goal

From hard mate, on a two-step ground command, Dragon:

1. drives the hooks open;
2. is pushed off by springs, with no thrust close to the station;
3. backs away along the docking axis inside a corridor;
4. finishes with a burn onto a free drift that stays clear of the station for an orbit;
5. ends in IDLE.

### In the first version

- Hook release, a JEOD detach and separation springs in the simulation.
- A release request on SimLink (v7). [CAMERA_NAV.md](CAMERA_NAV.md) needs a new version too: whichever is built second takes v8.
- A new GNC phase, UNDOCK, with ARM and UNDOCK commands.
- A NAV restart when the capture switch clears.
- A `docked_start` option for scenarios, so an undocking test skips the approach.
- Commands and phase shown on the console, in the viewer and in replays.

### Not in the first version

See [Left out](#left-out). The main one: **no re-docking after an undocking**. The ring stays retracted, so GO is refused until the next flight.

## What exists today

### The mechanism ends at hard mate

- Modes are STOWED 0, COMPLIANT 1, SOFT_CAPTURE 2, RETRACTING 3 and HARD_MATED 4 (`docking_mechanism.hh:69-76`). The HARD_MATED case is empty (`docking_mechanism.cc:395-397`). The only command hook is `command_retract()` (`cc:119`).
- **What holds the vehicles together is a JEOD attach, not a spring.** At hard mate the mechanism records the poses reached and queues two `BodyAttachMatrix` actions: Dragon to ISS, and ring to Dragon (`cc:356-392`). The tree becomes ISS → Dragon → {ring, propellant}, one rigid body with one state.
- At HARD_MATED `compute_forces()` returns zero (`cc:455-458`) and the latches are cleared (`cc:383-386`). Nothing else has to be unwound.
- Switches: CAPTURE is set in modes 2, 3 and 4, HARD_MATE only in 4 (`cc:426-442`).

### Flight software treats DOCKED as terminal

| Item | Where |
|---|---|
| Capture forces DOCKED, from any phase | `gnc_app.c:409` |
| DOCKED is sticky, even if the switch then reads clear | `gnc_app.c:413` |
| DOCKED commands zero impulse (SAF-005) | `gnc_app.c:879` |
| HOLD and GO are refused; ABORT only sets the latch | `gnc_app.c:1708-1801` |
| ABORT then GO with the switch reading clear leaves DOCKED | Test marked FINDING, `gnc_app_phase_tests.c:1083-1102` |

### What the abort manoeuvre offers

DEPART retreats along −Z of the docking frame, holds attitude, counts the IMU-measured Δv and stops when the free drift is safe (`gnc_app.c:889-914`, `1485-1521`). Three pieces are reusable: `CamDirection`, the step logic, and `DriftSafeRange` (`gnc_app.c:637`).

It does no lateral control and has no corridor check, and it assumes thrust is allowed from the first cycle.

## Feasibility: detaching in JEOD

This is the main risk, so it comes first. **The code supports a clean run-time detach, but this project has never exercised one.**

What the JEOD source shows:

- `BodyDetach` is the counterpart of the attach already used (`models/dynamics/body_action/src/body_detach.cc`). **Its constructor sets `active = false`, and `is_ready()` returns `active`.** Without `active = true` it sits in the queue forever and nothing is reported.
- `DynBody::detach()` removes Dragon from the ISS's children, clears its parent, recomputes mass properties and re-propagates the ISS from its core-body state (`dyn_body_detach.cc:48-135`, `263-275`). Dragon becomes a root body carrying its last propagated state. The ring and propellant stay attached to Dragon.
- Queued actions run in an `environment` job each dynamics step (`lib/jeod/JEOD_S_modules/Base/dynamics.sm:81`), before that step's derivatives. A detach queued by `mech.update()` therefore takes effect at the start of the **next** 5 ms step (inferred from Trick's job order).
- **Attach resets the integrators (`dyn_body_attach.cc:851`, `862`); detach does not.** The sim uses Runge-Kutta 4 (`time_environment.py:30`), a single-step method with no history between steps, so this should be harmless (inferred). Resetting the group explicitly is the fallback.
- While attached, a child's forces pass to the root (`dyn_body_collect.cc:138-190`). Equal and opposite spring forces applied one step early cancel.
- Hull contact needs no work. JEOD skips pairs inside one mass tree, so it resumes by itself after the detach. By hand calculation the nearest hulls are about 1.2 m apart when docked (inferred).
- JEOD ships a verification sim for this: `models/dynamics/dyn_body/verif/SIM_verif_attach_detach`.

**Gate for the whole feature:** commit 1 is a world-only spike. If its checks fail, stop and redesign before touching flight software. The fallback is to hold the docked vehicles with a stiff spring-damper instead of an attach. That is much worse: it changes every nominal flight.

## Design

### 1. Simulation: `DockingMechanism`

New modes, appended so existing recordings and tools keep their numbers:

| Mode | Meaning | CAPTURE | HARD_MATE | Leaves when |
|---|---|---|---|---|
| 5 UNLATCHING | Hooks driving, still attached | 1 | 1 | Drive time over: queue the detach. Request withdrawn: back to 4 |
| 6 SEPARATING | Detached, springs pushing | 0 | 0 | Port gap past the petals (0.40 m) |
| 7 SEPARATED | Free flight, ring captive and retracted | 0 | 0 | End |

- **Detach handshake.** After queueing, stay in UNLATCHING until Dragon's root body is Dragon itself, then enter SEPARATING. The switches then never claim a release that has not happened. If it has not happened within 1 s, print an error and count it.
- **`S_define`:** include `body_detach.hh`, add `jeod::BodyDetach mate_detach` beside `mate_attach` (line 339) and pass it to `mech.update()`. In `docking.py`, set its subject to Dragon, `active = True` and `terminate_on_error = True`.
- **The ring stays attached to Dragon.** It is already captive, so no second detach or re-extension is needed. The early return in `compute_forces()` must cover every mode from 4 up, with only the spring force added; otherwise the ring attenuator would pull on a body that is now rigidly part of Dragon.
- **Springs.** An axial push at the port centres, `F = k (L − gap)` while `gap < L`, equal and opposite on Dragon and ISS. The capture damping (`cc:553-592`) is the pattern for applying a momentum-conserving pair. Put the force law in a small header that compiles alone, like `capsule_contact.hh`.
- **Sizing (inferred; not IDSS data).** Reduced mass is about 11 650 kg, so 0.05 m/s needs about 14.6 J. With a 5 cm stroke that is k ≈ 1.17e4 N/m and a 580 N peak. The natural frequency is about 1 rad/s, far inside what a 5 ms step handles.
- **Petals and rims.** Docked petals interleave within millimetres, and the mate tolerance is 6 mm. At `SCS_K` = 5e4 N/m, simply switching ring contact on at release could start with an overlap and kick. For the first version:
  - leave ring contact off during separation;
  - record the smallest petal/rim clearance and print it at SEPARATED;
  - make the test fail if the overlap grows beyond its value at release.
- **Release request.** `command_release(bool)`, fed by the bridge every cycle. It is ignored unless the mode is 4 or 5.
- **Recording:** append `release_t`, `separation_speed_mps` and `min_clearance_m` to `logging.py`.

### 2. SimLink v7

**There is no usable spare bit in the command direction.**

- `THRUSTER_CMD` is exactly NumThrusters, GncPhase and 16 on-times: 72 B, asserted (`simlink_icd.h:149-166`).
- The trailer's `Spare` comes after the CRC, so it is unprotected (`71-75`).
- `MechFlags` in the other direction uses 3 of 32 bits (`86-88`) and needs no change.

Add `uint32 MechCmd` at the end of `THRUSTER_CMD` (76 B), with bit 0 = release hooks, and raise the version to 7. The value travels the way GncPhase does: GNC → `RCS_ACT_REQ` (48 → 52 B) → RCS → `SIM_IO_THRUSTER_CMD` (120 → 124 B) → frame.

| Option | Verdict |
|---|---|
| New `MechCmd` field, v7 | **Recommended.** Explicit, CRC-protected, testable |
| Sim acts when GncPhase = UNDOCK | No layout change, but turns a field documented "for HUD display" into a hazardous command |
| Trailer spare | Outside the CRC |
| High bits of NumThrusters | The sim clamps that value; hides a command in a count |

**Sim-side interlocks:** 5 consecutive good frames with the bit set, only in HARD_MATED. A clear bit or a link loss withdraws the request (beside the valve closing at `simlink_bridge.cc:350-354`), and the hooks drive closed again if they have not yet released.

**Compatibility checks today.** Both sides reject a wrong sync, version, type, length or CRC (`simlink_bridge.cc:264-275`, `sim_io_link.c:32-70`). A stale build of either side therefore fails closed: no lock-step. Copies to change together:

- `simlink_icd.h`, `rcs_msg.h`, `rcs.c`, the `sim_io` messages and their unit tests;
- `ground/mission_db.py`: the `THRUSTER_CMD` format and size, and `RCS_ACT_REQ` if it is defined there;
- `tools/simlink_smoke.py`: `VERSION`, struct sizes, and a settable MechFlags (hard-coded to 0 today);
- `docs/SIMLINK_ICD.md`, and requirement IF-001, which names v6.

Side effect: `THRUSTER_CMD` packets in flight recordings made before v7 no longer decode with the new tools. Truth recordings and the Monte Carlo baseline are unaffected.

### 3. GNC: a new phase

**Use UNDOCK = 7, not DEPART.** `run_summary.py:114` calls any flight containing phase 6 an abort. `thruster_failures.py`, the viewer and the console do the same, and the event texts say "abort manoeuvre". An undocking is not an abort.

#### Commands

| Command | Code | Accepted when | Effect |
|---|---|---|---|
| UNDOCK_ARM | 5 | DOCKED and HARD_MATE sensed | Arms for 30 s of simulated time |
| UNDOCK | 6 | Armed, and HARD_MATE still sensed | Clears the abort latch, enters UNDOCK |

HOLD, GO, ABORT or expiry disarms. Each refusal gets its own event text. New event IDs start at 32.

#### Steps inside UNDOCK

Published in the housekeeping packet's existing `uint16 Spare` (`gnc_app_msg.h:77`), so no layout changes.

| Step | Thrust | Ends when |
|---|---|---|
| 1 Releasing | None. `MechCmd` set | Both switches clear. Not within 60 s: error event, back to DOCKED |
| 2 Coasting | None, attitude included | 10 s after release (about 0.5 m at 0.05 m/s) |
| 3 Backing away | Attitude, lateral and axial control; opening speed 0.05 → 0.15 m/s | Range 20 m |
| 4 Departure burn | Adds 0.10 m/s, then steps on until the drift is safe, up to `CamMaxDeltaV_ms` | `DriftSafe` |
| End | IDLE, abort latch set, `Departed` set | GO refused with a reason |

#### Rules

- **SAF-005 stays absolute while attached.** `SelectPhase`'s capture check gains one exception: in UNDOCK step 1, stay in UNDOCK. `ComputeControl` still returns zero whenever `Captured` is true, whatever the phase. Add that as its own guard, so a phase bug cannot fire thrusters on the stack.
- **Attitude hold without the LIDAR works already.** That channel needs only the star tracker and gyro (`gnc_app.c:1013-1029`). It is off in step 2 because of plumes, not navigation.
- **Plumes.** The retreat uses T08–T15, which push −Z, so their exhaust goes toward the station about 41–45° off axis (`rcs_thr_tbl.c`). The simulator models no plume load on the ISS. The springs and the 10 s without thrust are the mitigation; the numbers are design choices, not data.
- **Why control is needed in step 3.** Left alone at 0.05 m/s, orbital motion would carry Dragon about 9 m sideways over the 400 s to 20 m. Even at 0.15 m/s it is about 3 m (both inferred). Reuse the lateral and feed-forward channels as they are, with a negative axial target.
- **NAV not valid 30 s after release:** go to DEPART, whose no-navigation branch retreats with the full 0.30 m/s.
- **Doing nothing is also fairly safe.** A pure 0.05 m/s push along +V-bar rises and passes back over the port's position roughly 60 m above it (inferred, point-mass orbit model). But it fails `DriftSafe`, whose window starts at 120 s, when Dragon is only about 6 m out. That is why the burn is needed.

#### Fault protection and crew

| Item | In UNDOCK |
|---|---|
| ABORT with HARD_MATE still sensed | Withdraw the request, back to DOCKED |
| ABORT after release | DEPART, even inside the no-thrust distance |
| Switches clear just after a cancelled release | DEPART. Never sit in DOCKED while drifting. Applies only if a release had been commanded, so the "DOCKED holds if the switch drops" test stays valid |
| AP0 link loss | Live: it is masked only in DOCKED or with the abort latch set (`lc_def_adt.c:97`). RTS 2 ABORT then follows the rows above |
| AP1, AP2, AP3 (under-delivery, NAV lost, LIDAR rejects) | Inactive; they are gated on APPROACH. The 30 s NAV rule covers release |
| AP4 overspeed | Inactive; it counts closing speed in APPROACH and HOLD |
| AP5 corridor, AP7 attitude | Add UNDOCK from step 3 to the gating in GNC (`gnc_app.c:1527-1552`). AP5's 20 m limit and 15° cone fit as they are |
| AP6 table checksum | Unchanged |
| Hand controllers | Ignored while captured. After release they take over as in any phase (SAF-006) |
| HOLD, GO | Refused |

**No LC or SC table changes**, because the gating lives in GNC. After a NAV loss in step 3 the vehicle coasts outward and holds attitude; if it lasts 30 s, use the same exit to DEPART.

New table fields, each with a range check in `GNC_CheckParams` and a test: arm time-out, release time-out, coast time, NAV time-out, two opening speeds, end range, burn Δv.

### 4. NAV after separation

- **While docked** the LIDAR is below its 0.3 m minimum and NAV falls back to relative GPS. That error is correlated over about 300 s, but the filter treats it as white noise (`nav_filter.c:1079-1112`). NAV may therefore be off by decimetres with a small sigma, and could even report valid (inferred; ARCHITECTURE §17 says it goes invalid).
- **Without a change**, the first LIDAR fixes could be rejected. It takes 10 rejections in a row to re-initialise from the LIDAR (`1054-1071`).
- **Change:** when CAPTURE goes from set to clear, call the existing `NAV_ResetFilter` (`nav.c:218`) and send an event. NAV already receives `MechFlags` and ignores it. The filter restarts from GPS at 1 m sigma, which is invalid, and accepts the first LIDAR fix.
- **Attitude is not reset.** It runs on the star tracker and gyro throughout.
- **Timing (inferred):** 0.3 m is reached about 6 s after release, and the 5 mm/s velocity limit takes a few seconds of LIDAR. NAV should be valid around the end of the 10 s coast.
- **Risk to nominal flights:** CAPTURE must not flicker. It cannot, because modes only move forward (`cc:318-398`).

### 5. Starting docked

Not possible today, but a small addition. Add `"docked_start": True` to a scenario entry, handled in `docking.py` and the start pose:

1. Put Dragon at the exact docked pose from the ISS's starting attitude, at zero relative velocity.
2. Start the ring at zero extension. `_ring_rest` uses `RING_EXTEND` today (`docking.py:60`).
3. Set `mode = 3`, `gain_blend = 1` and `extend_now_m = 0`.

The first `update()` then takes the **existing** hard-mate path (`cc:356`), so the docked state is built by the same code as in a real docking. GNC sees CAPTURE and goes IDLE → DOCKED. `hard_mate_t` becomes about 0.

### 6. Ground

- **`mission_db.py`:** the two commands (UNDOCK marked CRITICAL), phase 7, step names, event IDs. The console buttons are generated from this.
- **Console:** phase colour (`layout.js:223`), and the step and Δv tile, which shows only in DEPART today (`console.js:394`). No command button has a confirm step; ARM then UNDOCK provides one.
- **Viewer and replay:** mode names and colours (`viewer.js:37`, `418`: `mech >= 2` is drawn as docked, which is wrong for 6 and 7). `make_replay.py` derives the ring and latches from the mode and trims the end after hard mate; both need the new modes.
- **`gnc_cmd.py`:** `undock-arm` and `undock`.
- **`run_summary.py`:** add `departed`, `release_t`, `separation_speed_mps` and `closest_after_release_m`. Leave `docked` and `aborted` alone.

## Tests

| Layer | What to check |
|---|---|
| Spring law, compiled alone | Zero at full stroke, equal and opposite, energy gives the intended speed |
| World only (`RPOD_NO_CFS=1`, docked start, release set directly), added to `check_world.py` | Position and velocity continuous across the detach; linear and angular momentum conserved; masses as before mating; 0.05 m/s ± 10 %; tip-off rate small; clearance never shrinks below its release value; free drift afterwards matches Clohessy-Wiltshire |
| RCS and SIM_IO unit tests | `MechCmd` passes through unchanged, including when RCS rejects a request; v6 frames refused |
| NAV unit tests | Reset on the falling edge only; attitude untouched; converges on LIDAR after a biased GPS start |
| GNC unit tests | Every row of the command, step and fault tables; arm expiry; **zero impulse in every cycle with CAPTURE set**, also in the fuzz test; both time-outs; GO refused after departure |
| Existing DOCKED tests | Must pass unedited. They are the SAF-005 regression check |
| Parity | `test_fsw_parity.py`: sizes, phase, commands, events. `check_consistency.py`: no-thrust distance greater than petal clearance |
| Smoke step 16 (last, needs no sim) | CAPTURE and HARD_MATE on: DOCKED. UNDOCK without ARM: refused. ARM, UNDOCK: `MechCmd` = 1, no valves. Flags cleared: no valves for 10 s, then brake group only, then IDLE |
| Scenario `undock`, `expect: "depart"` | Docked start; ends in IDLE, passively safe, no hull contact, no phase 6, always inside the corridor |

`auto_go.py` exits successfully as soon as it sees DOCKED, so it needs an `--undock` mode that sends ARM and UNDOCK and waits for the end. A docked start skips the roughly 600 s of simulated approach.

Also fly by hand, not automated at first: ABORT while the hooks drive, ABORT 2 s after release, LIDAR failed at release, link cut in step 1 and in step 3, a stick deflection in step 3.

**Flown on 25 December 2026**, one flight each, critical seconds in real time. Dragon never came closer to the station than when the fault struck.

| Case | Result |
|---|---|
| ABORT while the hooks drive | Release withdrawn; stays docked, no propellant used |
| ABORT 2 s after release | Retreats, drift passively safe |
| LIDAR dead at release | Goes on with the docking camera and completes the undocking |
| LIDAR and camera dead at release | Retreats after 30 s without relative navigation (event 33) |
| Link cut while backing away | LC ABORT; retreat completed when the link is back |
| Stick deflected while backing away | MANUAL at once |
| Link cut while the hooks open | Hooks close again; undocking given up after 60 s, still docked |

### The Monte Carlo gate

Every flight-software and simulator commit needs the 20-seed run against `tests/mc_baseline/seeds_1_20.jsonl`. **The baseline must not be replaced.** No nominal flight enters the new code, so expect:

- 20 of 20 docked, no aborts, link clean;
- contact speed, lateral offset and angle, mate alignment, peak ring load and propellant all inside `mc_compare.py`'s limits.

If anything moves, a nominal path was changed by mistake: find it, do not re-baseline. All existing scenarios must still end as expected.

## Order of work

Each commit leaves the unit, tool and smoke tests passing.

1. **sim: hook release, detach and springs**, docked start, world-only checks. Release is triggered only by a simulation variable. *Go/no-go for the feature.*
2. **simlink: v7 with `MechCmd`**, end to end and always 0 from GNC, with the sim-side interlocks.
3. **nav: restart the translation filter when capture clears.**
4. **gnc: UNDOCK phase and commands**, table fields and unit tests, with the phase and command names in `mission_db.py` that the parity tests require.
5. **ground: console, viewer, replay, command line.**
6. **tests: smoke step 16, `undock` scenario**, `auto_go.py`, `run_scenarios.py`, `run_summary.py`.
7. **docs and requirements.**

Run the Monte Carlo after commits 1, 2, 3 and 4. If time is short, run it after 1 and after 4, and hold the push until both pass. Commits 1 to 4 are the smallest version that works; 1 to 7 is the smallest worth shipping.

## Documents to update

- **REQUIREMENTS.md**
  - Reword SAF-005 to "While soft capture or hard mate is sensed, flight software shall command no thrust".
  - Reword FSW-GNC-014 (command list) and IF-001 (v7).
  - Next free IDs: MSN-011 (undock and depart passively safe), SAF-008 (two-step release, no thrust close in), FSW-GNC-019, FSW-NAV-015, SIM-011, GND-010 (the numbers before them are taken, or reserved by the other plans here). Check them again.
- **VERIFICATION_MATRIX.md:** regenerate with `tools/trace_matrix.py`; tests carry `Verifies:` tags.
- **ARCHITECTURE.md:** docking (§7), the phase diagram and table (§9.5), fault protection (§10), and the first item of §17.
- **SIMLINK_ICD.md, OPERATIONS.md** (commands, events, how to fly an undocking), **DEV_REFERENCE.md**, the app READMEs, **CHANGELOG** `[Unreleased]`.

## Left out

- Re-docking: ring re-extension and re-arming the hold points.
- Plume loads on the station.
- Failures of the mechanism: a stuck hook, or one weak spring causing tip-off.
- Petal contact forces during separation.
- Dispersed Monte Carlo of undockings. This is the best second step.
- Further departure burns, and anything beyond the first safe drift.
- HOLD during departure.
- Realistic hook gangs, leak checks and vestibule depressurisation.

## Decisions for the owner

| # | Decision | Recommendation |
|---|---|---|
| 1 | SimLink v7 field, or let the sim act on GncPhase? | v7. A hazardous command deserves its own field |
| 2 | New phase or reuse DEPART? | New phase; tools read DEPART as an abort |
| 3 | Springs or thrusters for first motion? | Springs, about 0.05 m/s |
| 4 | How long without thrust after release? | 10 s, about 0.5 m, attitude control included |
| 5 | May ABORT fire inside that distance? | Yes. An abort there means something is already wrong |
| 6 | May sticks fire inside it? | Yes, for consistency with SAF-006. The alternative is safer for the station but takes control from the crew |
| 7 | GO after departure? | Refused in the first version, because the ring is retracted |
| 8 | Where does departure end? | 20 m, then the burn. It matches hold point 1 and the corridor check |
| 9 | Hook drive time | 10 s in the simulator. Real timing is slower and adds nothing here |
| 10 | ARM time-out | 30 s |

Decisions 1, 2 and 5 to 7 shape the code. The others are table or input values that can change later.

## Risks, in order

1. **The run-time detach misbehaves** (state jump, stale mass properties, integrator). Never exercised here. Commit 1 answers it before anything else is built.
2. **Recontact of petals or rims.** Clearances are millimetres, and the first version measures overlap rather than resisting it. A poor result forces petal contact into the first version.
3. **Thrust while still attached.** Changing the capture rule in `SelectPhase` touches SAF-005. Mitigation: the separate guard in `ComputeControl`, the fuzz test, and the unedited DOCKED tests.
4. **NAV wrong but claiming valid just after release.** Mitigation: the reset, and the coast before translation control starts.
5. **The station turns after Dragon leaves.** Its attitude controller re-trims every 10 s from the mass it carries (`iss_attitude_control.cc:169-180`), so its target attitude shifts and the corridor turns with it. The size is unknown (inferred); look at it in commit 1's run.
6. **`DriftSafe` measures port to port only.** Dragon later passes over a large station. For the `undock` scenario, judge hull distance from the truth recording, as `thruster_failures.py` does.
7. **SimLink v7 touches many copies.** A missed one fails loudly, with no lock-step. Rebuild both sides together.
8. **Collision with work in progress** in `gnc_app` and `rcs`. Rebase before commit 2.

### Critical Files for Implementation

- sim/models/rpod/docking/src/docking_mechanism.cc
- sim/SIM_rpod/S_define
- fsw/apps/gnc_app/fsw/src/gnc_app.c
- fsw/apps/sim_io/fsw/inc/simlink_icd.h
- ground/mission_db.py
