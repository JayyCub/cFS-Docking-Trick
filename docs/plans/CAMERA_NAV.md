# Plan: camera navigation as a backup to the LIDAR

Status: step 0 is done and step 1 is built, on a branch of its own: `lidar_loss` was flown, the gap is real, and NAV now ends relative navigation 30 s after the last LIDAR fix (this plan proposed 60 s) so that Dragon aborts, from HOLD as well. The camera itself is not started. Written 24 December 2026 against `b18bc72` plus the uncommitted GO-interlock and propellant-alert work then on `gnc/go-interlock`. Line numbers will drift; symbols are given so they can be found again. Read [CLAUDE.md](../../CLAUDE.md) first: its rules on the Monte Carlo gate, ports, commits and pushing apply here.

How sure each statement is: **[read]** seen in the code, **[recorded]** taken from an existing flight recording, **[calculated]** by hand, **[inferred]** reasoning not yet tested. Nothing was built or flown for this plan.

## Goal

If the LIDAR fails for good during the approach, Dragon should keep docking on its camera. If the camera is lost too, it should notice and abort.

### In the first version

- NAV stops trusting relative GPS as if it were precise.
- A docking-camera model in the simulation, seeing known features on the station's port.
- SimLink v7 carrying the camera's measurements. [UNDOCKING.md](UNDOCKING.md) needs a new version too: whichever is built second takes v8.
- NAV using the camera whenever the LIDAR gives no usable fix.
- Scenarios showing the difference.

### Not in the first version

- Generating or processing images.
- Attitude from the camera. The star tracker, gyro and LIDAR pose keep that job.
- Using the camera to cross-check a healthy LIDAR.
- Eclipse, floodlights, dirt, partial obstruction, processing delay.

## Read this first: losing the LIDAR today

**The existing `lidar_dropout` scenario does not show a need for a camera.** It blinds the LIDAR for 15 s. In the recorded flight NAV stayed valid, was never more than 1.5 cm wrong, and docked 1.3 cm off centre [recorded].

**A permanent loss is a real gap.** Flown on 24 December 2026: Dragon went on to 2.9 m from the port and stayed there for 14 minutes, up to 3.2 m off the axis, with navigation called valid throughout. The reasoning that led to the flight:

- NAV treats relative GPS as fresh 1 m white noise every 0.2 s (`RelGpsSigma_m`, `nav_cfg_tbl.c:33`; `NAV_Step` section 4b). In the simulation the error drifts slowly, over 300 s (`hardware.py:52-55`), so averaging does not remove it.
- In recordings after docking, with the LIDAR inside its minimum range, NAV claimed 5.7 cm and stayed valid while it was 2-3 m wrong [recorded]. With no GPS either, it stayed valid for about 500 s while the error reached about 8 m [recorded]. The vehicle was docked, so this indicates the problem but is not a free-flight measurement.
- `ARCHITECTURE.md` sections 9.4 and 17 say relative navigation needs the LIDAR to become valid, and goes invalid without it. The recordings contradict that.

**Likely consequence [inferred, not flown]:** with the LIDAR dead, "NAV lost on approach → ABORT" (actionpoint 2) never fires. Dragon continues to the port with an error of metres. The corridor check would not catch it, because it uses the same wrong position.

So the first job is to fly this and, if confirmed, record it as a finding (F-11 was the next free number) and fix it. That is worth doing even if the camera is never built.

## What exists today

| Part | Where | Useful fact |
|---|---|---|
| Sensor models | `sim/models/rpod/sensors/src/chaser_sensors.cc` | Each device has its own random stream (lines 99-126), so a camera with a new stream leaves existing noise unchanged |
| LIDAR model | same, 254-293 | Range and two angles to a reflector at the port centre, plus an attitude measurement within 30 m. Statistical: no beams or images |
| Sun direction | same, 190-222 | Already used to blind the star tracker |
| Device settings | `Modified_data/hardware.py`, `geometry.py` | Where the as-built camera belongs |
| Fault switches | `scenarios.py`, `tools/sim_set.py` | `hw.sensors.rps_fail` exists; add `hw.sensors.cam_fail` |
| SimLink v6 | `fsw/apps/sim_io/fsw/inc/simlink_icd.h` | 232-byte payload, 260-byte frame, 512 maximum. Compile-time size and offset checks at 163-165. Sensor bit 0x40 is free |
| Both link ends | `simlink_bridge.cc:175-229`, `sim_io_link.c:43`, `tools/simlink_smoke.py:69-82` | All reject a wrong version. The smoke test has its own copy of the layout |
| LIDAR in NAV | `RpsFix` (`nav_filter.c:733`), `KalmanUpdate3` (323) | Turns a reading into a centre-of-mass position and covariance, then a gated 3-axis update. **A camera can use the same path** |
| Sensor choice | `NAV_Step`, sections 4 and 4b | GPS only on cycles without a LIDAR fix (FSW-NAV-006) |
| Fault protection | `lc_def_wdt.c`, `lc_def_adt.c` | AP 3: LIDAR rejected 5 times → HOLD. AP 2: navigation invalid in APPROACH → ABORT |

## Design

### 1. What the camera model represents

**Recommendation: do not simulate images or image processing.** Model the output of the processor: the position in the picture of each recognised feature. Rendering would add a heavy dependency, slow the 29x simulation, threaten repeatability, and test an image algorithm that is not part of this flight software.

| Represents | Does not represent |
|---|---|
| Pinhole geometry: precision falls with distance as a real camera's does | Pixels, exposure, blur, glare |
| Field of view, feature by feature | Features hidden behind structure |
| Random error in each feature's position | Features confused with each other |
| Fixed mounting and focal-length errors, unknown to NAV | Lens distortion left after calibration |
| Blinding when the Sun is near the camera axis | Darkness, floodlights, reflections |
| Total failure | Processing delay, wrong-but-plausible output |

Put this table in the model's header and in `ARCHITECTURE.md`.

**Settings.** These are assumptions, not data for a real camera.

| Setting | Value |
|---|---|
| Features | 8: four near the ring (about 0.6 m radius), four on a small centre target, one of them raised |
| Position noise | 0.2 mrad, about a third of a pixel |
| Field of view | 25° half-angle |
| Range | 0.3 to 50 m |
| Fixed errors, drawn per seed | Mounting 0.05°, focal length 0.1 % |
| Sun exclusion | 30° from the axis |

The outer four leave a 25° view at about 1.3 m [calculated], which is why the inner target is needed.

Random stream: `seed_seq{seed, 5}`, drawn **only** for the camera.

### 2. Bearings, not a ready-made position

Send each feature's direction (x/z and y/z in the camera frame) and a mask of visible features. Sending a position with an assumed accuracy would be simpler, but the accuracy would be a number we typed in. With directions, it follows from the geometry.

NAV already knows its attitude, so finding the position from directions to known points is a **3×3 linear least-squares problem**, with no iterative pose solver. For each visible feature, with `R` the target-to-camera rotation, `p` the feature and `c` the unknown camera position:

```
[1 0 -u]
[0 1 -v] R (p - c) = 0,   weighted by 1 / (depth x sigma)
```

Take depth from the current estimate, or from a first unweighted solution when the filter is not running. The same matrices give the covariance.

Single-frame range accuracy, 4 features at 0.6 m [calculated]:

| Range | 1σ |
|---|---|
| 3 m | 1.5 mm |
| 10 m | 1.7 cm |
| 20 m | 6.7 cm |
| 50 m | 42 cm |

The filter averages the random part at 5 Hz. It cannot average the fixed errors: 0.05° is about 1.7 cm at 20 m and 3 mm at 3 m. **Add an allowance for them to the covariance**, or NAV will be confidently wrong.

### 3. SimLink v7

Append to the end of `SIMLINK_SimState_t`, so no existing offset moves:

```c
float  CamXY[8][2];   /* x/z, y/z of each feature, camera frame */
uint32 CamMask;       /* bit i: feature i seen this cycle */
uint32 CamSpare;      /* keeps 8-byte alignment */
```

Payload 232 → 304 bytes, frame 260 → 332. New sensor bit `SIMLINK_SENSOR_CAM 0x40`. Change together: header and its checks, bridge, `sim_io` test helpers, `simlink_smoke.py` (version, struct, size), the NAV test fixture, `SIMLINK_ICD.md`. Truth still never crosses.

### 4. NAV

**`CamFix()`** beside `RpsFix()`: inputs are the bearings, attitudes and table; outputs are position `z` and covariance `Rm`. It requires finite inputs, at least 3 visible features and a well-conditioned matrix. Include attitude error as `RpsFix` does.

**Choice each cycle:** LIDAR if its fix is accepted; otherwise camera; otherwise relative GPS.

- Same 6σ gate, with its own rejection counter in the `Spare` field of `NAV_SolutionMsg_t`. The message size does not change and AP 3 stays LIDAR-only.
- The camera may restart the filter only when the LIDAR gives no reading. If the two disagree, a LIDAR that is still reporting keeps today's behaviour (AP 3, HOLD).
- New status bits `CAM_USED 0x1000` and `CAM_REJECTED 0x2000`, and one event when the active sensor changes.
- NAV's table holds its **own** camera geometry and noise. Never copy it automatically from the simulation.

### 5. Honest GPS, and validity

1. **Model GPS error as correlated.** The simplest way without new filter states is to inflate the per-cycle variance to `sigma² x 2 tau / dt`. The position uncertainty then settles near the real error of about 0.7 m [calculated], above the 0.5 m validity limit.
2. **Require a recent precise fix.** Relative navigation is valid only if a LIDAR or camera fix was accepted within `PreciseFixMaxAge_s`, proposed 60 s. The covariance alone is not enough: with no GPS at all, it stayed "valid" for minutes.

A 15 s dropout still passes. A permanent loss without a camera makes NAV invalid after 60 s and AP 2 aborts. At 0.10 m/s Dragon moves up to 6 m in that time. **Check the resulting closest approach in flight**, and shorten the limit if needed.

### 6. Fault protection

No new actionpoint. AP 0-7 fill the packed summary packet (`RPOD_SummaryTlm_t`), so an AP 8 would change telemetry layouts for little gain. AP 2 does the work once validity is honest.

| Case | After this plan |
|---|---|
| LIDAR blind 15 s | Camera fills in, docks |
| LIDAR dead, camera good | Event, status bit, approach continues, docks |
| LIDAR and camera dead | Coasts up to 60 s, then ABORT |
| LIDAR giving bad readings | HOLD, as today |

### 7. Ground

`mission_db.py`: status names, rejection counter, feature mask if added to `NAV_HK`. The console needs one indicator for the active sensor. Any `NAV_HK` layout change must also reach the size check and the parity test; check `hk_cpy_tbl.c`, which copies from that packet.

## Scenarios

| Scenario | Fault | Today | After GPS fix | With camera |
|---|---|---|---|---|
| `lidar_dropout` (unchanged) | 15 s from 300 s | Docks | Docks | Docks |
| `lidar_loss` (new) | LIDAR dead from 300 s | Unknown; probably continues with metres of error [inferred] | Abort | Docks |
| `lidar_camera_loss` (new) | Both dead from 300 s | - | - | Abort |

The middle row is the demonstration: the same failure flown three ways. Compare NAV's error and claimed σ against recorded truth, contact offset, and closest approach when aborting.

## Order of work

Each commit leaves the tests passing. A scenario's `expect` value changes in the commit that changes the behaviour.

0. **Fly `lidar_loss` on today's software** and write up the finding. No code beyond the scenario.
1. **Honest GPS and validity** in NAV, tests, nominal gate. `lidar_loss` now expects an abort.
2. **Camera model** in the simulation: settings, stream, fault switch, recording, model test, `check_world.py` statistics. Not sent to flight software.
3. **SimLink v7** at every end. NAV ignores the new fields. Build with `sim/build.sh --clean`.
4. **NAV camera fix** and sensor choice, tests, nominal gate. `lidar_loss` now expects a docking; add `lidar_camera_loss`.
5. **Ground display, documents, requirements, matrix.**

**Smallest version worth shipping:** commits 0 and 1. They close a likely safety gap without a camera. The smallest *camera* version is all of them.

## Tests

| Test | Where |
|---|---|
| LIDAR lost, GPS on: σ covers the real error; validity drops after the limit | `nav_filter_tests.c`, fixture `NAV_UT_MakeFrame` with correlated GPS error |
| Validity limit: just inside and outside; fix restores it; GPS alone never gives it | same |
| `CamFix` recovers an exact position from perfect bearings at several poses | same |
| Covariance matches the scatter over many noisy frames | same |
| 0, 2 and 3 features; NaN; features in a line; feature behind the camera | same |
| Order: LIDAR, camera, GPS; camera rejection never raises the LIDAR counter | same |
| Table validation for each new field | NAV table tests |
| Projection, field of view, range, Sun, failure, repeatability by seed | the simulation's model tests |
| Existing sensor output unchanged for a given seed | same |
| v6 frame refused, v7 accepted, fields arrive intact | `sim_io_link_tests.c`, `simlink_smoke.py` |
| Camera settings plausible between the two models | `tools/check_consistency.py`: compare, never copy |

NAV's unit tests cover nearly every line, so each new branch needs a test.

**Monte Carlo gate**

- **Commits 1, 3 and 4: 20 nominal seeds must MATCH, baseline not replaced.** The LIDAR works throughout a nominal approach, so GPS and camera are rarely used [inferred]. The LIDAR stops below 0.3 m, about where docking begins. Check that no nominal flight uses the camera or loses validity there.
- **`lidar_loss`, 20 seeds after commit 4:** all dock within the existing contact limits. Save a separate baseline.
- **`lidar_camera_loss`, 20 seeds:** all abort with no contact.

## Documents and requirements

IDs were free on 24 December, counting the uncommitted work. Check again.

| Document | Change |
|---|---|
| `REQUIREMENTS.md` | FSW-NAV-006: GPS only without a LIDAR or camera fix. FSW-NAV-013 (no valid relative navigation without a LIDAR fix for 30 s): count camera fixes too. New FSW-NAV-014: use the camera when the LIDAR gives no accepted fix. New SIM-012: camera model. IF-001: SimLink v7. FSW-NAV-009 applies to camera navigation too |
| `SIMLINK_ICD.md` | v7 layout, sensor bit, history |
| `ARCHITECTURE.md` | Correct sections 9.4 and 17; add the camera, sensor order and "does not represent" table |
| `OPERATIONS.md` | New scenarios, `cam_fail`, corrected note on `rps_fail` |
| `VV_REPORT.md` | The finding, before and after |
| `CHANGELOG.md`, `VERIFICATION_MATRIX.md` | Entry; regenerate the matrix with `tools/trace_matrix.py` |

## Decisions for the owner

| Question | Recommendation |
|---|---|
| Fix GPS overconfidence first, on its own? | Yes, if commit 0 confirms it |
| On the camera alone: continue, or HOLD for a GO? | Continue, with an event and a console indicator. HOLD is the cautious alternative and suits a crewed-vehicle story |
| Simulate images? | No |
| Lighting? | Sun blinding only |
| Bearings or a ready-made position? | Bearings |
| How long to coast without a precise fix? | 60 s to start; settle it from the abort flights |
| Camera as a check on a healthy LIDAR? | Later. It needs rules for which sensor to believe |

## Risks, most serious first

1. **The validity change aborts flights that dock today.** Commit 1 goes alone, through the gate and every scenario.
2. **The camera is confidently wrong near contact** because of its fixed errors. Hence the covariance allowance and the 20-seed `lidar_loss` run.
3. **Too few features in the last metre**, when Dragon is closest and least able to recover. Test the visible count from 2 m to contact, including off-centre and tilted.
4. **SimLink v7 breaks every link end at once.** Commit 3 changes nothing else. Stale builds are refused by the version check.
5. **A jump when switching sensors** could cause a thruster burst or a gate rejection. Test handover in both directions.
6. **Conflicts with other work** on NAV, SimLink or telemetry layouts. Rebase before commits 1 and 3.

## Second version

- Camera and LIDAR cross-check, with a HOLD on disagreement.
- Camera attitude, as a backup to the LIDAR pose.
- Wrong feature matches and processing delay.
- Eclipse and floodlight range.
- Shared with [LONG_APPROACH.md](LONG_APPROACH.md): commit 1 here is a prerequisite for starting that approach beyond LIDAR range.

### Critical Files for Implementation

- /Users/jacobthomsen/Documents/cFS-Docking-Trick/fsw/apps/nav/fsw/src/nav_filter.c
- /Users/jacobthomsen/Documents/cFS-Docking-Trick/fsw/apps/gnc_app/fsw/src/gnc_app.c
- /Users/jacobthomsen/Documents/cFS-Docking-Trick/fsw/apps/sim_io/fsw/inc/simlink_icd.h
- /Users/jacobthomsen/Documents/cFS-Docking-Trick/sim/models/rpod/sensors/src/chaser_sensors.cc
- /Users/jacobthomsen/Documents/cFS-Docking-Trick/sim/SIM_rpod/Modified_data/scenarios.py
