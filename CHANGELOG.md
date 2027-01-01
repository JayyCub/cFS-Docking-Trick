# Changelog

Notable changes to the project. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and releases use [Semantic Versioning](https://semver.org/). Before the first tagged release, milestones are listed by date.

## [Unreleased]

### Flight software

- **NAV estimates the error of the station's broadcast attitude.** NAV took the attitude the ISS sends as exact, so its slow drift went straight into Dragon's relative attitude and sideways position: in one flight of 200 (seed 116) the attitude error reached 0.113° against the 0.1° requirement. The attitude filter now tells the broadcast's error from Dragon's own, using the LIDAR pose and the star tracker, and corrects for it by up to 0.15° (new table fields `IssAttErrSigma_rad`, `IssAttErrTau_s`, `IssAttErrMax_rad`; new event NAV 18 at the limit). Seed 116 now peaks at 0.082°, and the typical error over 20 flights falls from 0.037° to 0.020°. The Monte Carlo matches the baseline, which is unchanged.
- **NAV learns how the LIDAR and the station's port are really aligned.** With hardware built slightly off the drawing, NAV held its attitude correction at the 0.15° limit in 13 of 20 flights, raised a false warning (NAV 18) and stayed up to 0.16° off. `IssAttErrSigma_rad`, `IssAttErrTau_s` and `IssAttErrMax_rad` (now 0.5°) cover building errors as well as drift: 0.046° at worst over 20 flights, and no warnings. FSW-NAV-009 and `tools/nav_accuracy.py` now judge NAV against the port as the drawings show it, and allow a wider position error until the LIDAR has shown the alignment (VV_REPORT F-13).
- **Automatic ABORT when attitude control is lost.** An attitude error above 12° for 5 cycles, once Dragon has settled after GO, now starts the ABORT retreat (new LC actionpoint 7, table field `AttLossThreshold_deg`, STATE field `AttLossStreak` in place of a spare; the console shows both). With the wrong two thrusters dead Dragon used to turn over and keep firing. A turn rate above 2.5°/s counts too, before the attitude has settled (`AttLossRate_rads`).
- **GO is refused while Dragon is turning** faster than 0.3°/s on any axis (new table field `GoMaxRate_rads`). GO after an abort with failed thrusters used to start guidance on a tumbling vehicle.
- **Propellant alert.** RCS estimates the propellant it commands, reports it in housekeeping (`PropUsed_kg`, `PropWindow_kg`, `PropAlert`; the packet grows from 52 bytes) and sends event 9 when 60 s take more than 9 kg. The console shows both numbers. New table fields `Isp_s` and `PropWindowLimit_kg`: older `rcs_thr_tbl` and `gnc_param_tbl` images no longer load.
- **Taking a failed thruster out of use.** New RCS command `SET_THRUSTER_USE` (`gnc_cmd.py thruster-out N` / `thruster-in N`, and a button per thruster on the console): the others share its work. RCS refuses if Dragon could not then be controlled. Housekeeping lists the thrusters out of use (64 bytes).
- **RCS notices weak and dead thrusters by itself.** It compares what the IMU feels each cycle with the valve commands and estimates the share of its thrust each thruster delivers (`rcs_health.c`). One that surely delivers less than 75 % raises event 11 and appears on the console; nothing is commanded. Replayed over recorded flights, it names every thruster at 50 % or less, usually within 4 to 15 s, and blames none in 220 healthy dispersed flights. RCS now also reads SIM_STATE. New table fields `Mass_kg`, `Inertia_kgm2`, `ImuPos_m`, `WeakLimit`; housekeeping grows to 80 bytes.
- **RCS recognises a thruster stuck open.** It used to blame the healthy ones around it. It now names the open one within about 3 s (event 12, `OpenMask` in housekeeping, which grows to 84 bytes, and the console) and goes on judging the others correctly.
- **Isolation valves shut off a stuck-open thruster.** Each thruster has one. RCS closes it in the cycle it names the thruster (event 13; table field `AutoIsolate`, so older `rcs_thr_tbl` images no longer load) and flies on without it. New command `SET_ISOLATION` (`gnc_cmd.py isolate N` / `deisolate N`, and a console button per thruster); housekeeping shows `IsolMask`. Before, Dragon hovered until its propellant was gone, or spun up after an ABORT.
- **A dead LIDAR now ends the approach.** With the LIDAR gone for good NAV carried on with relative GPS, trusted it far too much, and called the result valid: in a test flight Dragon closed to 2.9 m from the port and stayed there for 14 minutes, up to 3.2 m off the axis. NAV now weighs relative GPS as an error that drifts over minutes (`RelGpsTau_s`), and relative navigation ends 30 s after the last LIDAR fix (`RpsFixMaxAge_s`). LC actionpoint 2 now watches the new STATE field `NavLostStreak` and aborts from CORRECT and HOLD too (after 10 s), not only from APPROACH (after 2 s). A 15 s dropout is still ridden out. Older `nav_cfg_tbl` images no longer load.
- **Undocking.** `UNDOCK_ARM`, then `UNDOCK` within 30 s (console buttons, `gnc_cmd.py`), open the docking hooks; Dragon coasts off on the springs for 10 s, backs away to 20 m inside the corridor, burns onto a passively safe drift and ends in IDLE. New GNC phase UNDOCK, eight table fields, events 32 and 33, HK field `UndockStep`; NAV restarts its translation filter at release. No thruster can fire while the capture or hard-mate switch is set, whatever the phase. New scenario `undock` starts docked.
- **Long approach.** New scenario `long_approach` starts 235 m out. New hold point 0 at 220 m (table field `HoldPoint0_m`, event 34) applies only to an approach that starts outside it, so nothing changes from 25 m. Scenarios can set their own stop time and propellant limit; `MC_STOP` sets the Monte Carlo's, and `mc_verify.py --scenario` judges it. The viewer's corridor and overview camera grow with the distance.
- **Docking camera as the LIDAR's backup.** When the LIDAR gives no usable fix, NAV takes its position from a camera's directions to known marks on the station's port, so a dead LIDAR no longer ends the approach; losing both does, 30 s later. New event 20, NAV table fields `Cam*` and status bits; the console shows the position source. `ConsecCamRejects` replaces a spare in NAV_SOLUTION.
- **SimLink v9.** THRUSTER_CMD carries `IsolMask` (80 B, frame 108 B).
- **SimLink v8.** SIM_STATE carries the camera's readings (304 B, frame 332 B).
- **SimLink v7.** THRUSTER_CMD carries `MechCmd` (76 B, frame 104 B), the command to the docking hooks. Rebuild both sides together; `THRUSTER_CMD` packets in older flight recordings no longer decode.

### Verification

- **200-case Monte Carlo** (before the change above): 200 of 200 dock and meet every mission requirement, which shows at least 98.5 % at 95 % confidence.
- **Thruster failure flights:** `tools/thruster_failures.py` flies 32 kinds of thruster failure unattended and judges each flight from the truth recording: contact conditions, control of attitude and position, distance between the hulls, propellant use, and whether flight software noticed.

### Simulation

- **Docking ports to the real layout.** Dragon's three guide petals were turned 30° from where NASA photographs show them, with the latches between them. Petals now sit at 60/180/300° on both sides, with the docking standard's (IDSS) height, width and slope and a latch in each petal; the ring has its real diameter. The station's petals match NASA's ISS model.
- **Exact contact between the rings and petals** (`capsule_contact.hh`), in place of JEOD's line-to-line contact, which could miss contacts or report loads between parts that were not touching. JEOD still handles hull collisions. The simulation takes about half the CPU time it did, and runs at about 29× real time.
- All 20 Monte Carlo cases dock and meet every requirement. Peak ring load falls from 1.7 to 1.2 kN on average; hard mate is slightly looser, at worst 0.29 mm and 0.35° against tolerances of 6 mm and 0.6°. The Monte Carlo baseline is replaced.
- **Capture damping.** Once the three latches hold, the docking system damps Dragon's motion against the station. Dragon used to keep swinging on the ring, by up to 1.5°, and mated wherever the swing happened to be (0.5999° against the 0.6° limit in one flight of 60). It is now still when the hooks close, and no longer bounces back into the ring after capture: average peak ring load falls from 1.2 to 0.3 kN. The Monte Carlo baseline is replaced again.
- **Thruster health.** `hw.rcs.health[0..15]` (0 to 1, default 1) scales one Draco's thrust, torque and propellant flow, and can be changed at any moment of a flight, even in the middle of a pulse. Flight software is not told. The recording gains the 16 values.
- **Imperfect docking ports in the Monte Carlo.** Each seed now builds both ports, the LIDAR and the station's reflectors with small position and alignment errors of their own; flight software keeps the drawing's values. The other draws of each seed are unchanged.
- **Random failures in the Monte Carlo.** `RPOD_FAILURES=1 tools/monte_carlo.sh` adds one random hardware failure to each seed and ends with `tools/failure_report.py`: the share of flights that stayed safe, with its uncertainty.
- **Docking camera model** (`hw.sensors.cam_*`): directions to eight port features with noise, fixed mounting and focal-length errors, field of view, range, blinding by the Sun and `cam_fail`. New scenario `lidar_camera_loss`; `lidar_loss` now expects a docking.
- **Stuck-open and slow thruster valves.** `hw.rcs.stuck_open[0..15]` jams a Draco open; `open_delay_s` and `close_delay_s` make its valve up to 0.1 s late. `hw.rcs.isol_stuck[0..15]` jams an isolation valve. New scenarios `thruster_stuck_open`, `thruster_no_shutoff` and `thruster_slow`.

### Ground

- **NASA insignia on Dragon,** on the two pods between the flags, as on the real capsule. It is NASA's mark, not under this project's licence (`THIRD_PARTY.md`).
- **Dragon's flags match the real capsule.** There are two, over opposite SuperDraco pods, now with their stripes round the hull and their tops toward the nose; they lay on their sides before.
- **Thruster plumes are easier to see.** They are brighter, about twice as large, and one size whenever a valve opens: they used to shrink with the length of the pulse, as if the thrusters throttled. Only a weakened thruster's is smaller.
- **Replays of older flights show their thruster plumes again.** `tools/make_replay.py` skipped `THRUSTER_CMD` packets recorded before SimLink v9, because the packet has grown since; it now reads the part that every version shares.
- **Solar arrays that follow the Sun.** The station's eight wings turn on their real joints to face the sim's Sun, once round the truss each orbit.
- **The whole station in the 3D view.** The truss, solar arrays, radiators, Russian segment, robot arm and payloads join the modules, from NASA's full model. They are scenery: the sim has no hulls for them. The modules' small parts are thinned (755,000 to 267,000 triangles) except around the docking port, and hidden surfaces are no longer shaded. `?station=modules` shows the modules alone. The wide camera moved forward, clear of the arrays.
- **The ISS in its own colours.** The station's modules wear NASA's colour textures (panels, hatches, docking targets, markings) in place of one flat near-grey each.
- **The real Earth in the 3D view.** Land and sea come from NASA's Blue Marble, and the station flies over the place its orbit puts it, Earth's rotation included. Clouds, sun glint, terminator, city lights and fine detail are still generated. `?earth=generated` brings back the invented continents.
- **Manual docking score.** Flying by hand in the 3D view shows closing rate, offset, tilt and roll against the contact limits, and first contact opens a scorecard: each of the docking standard's limits with its measured value and points, a 0–100 score and grade (a fail outside any limit), propellant and flying time since takeover, and the best scores kept in the browser. Ground only: flight software is told nothing.
- **Thruster failures panel** on the console page: set any of T04–T15 to 0–100 % while flying, or restore them all. It is locked on every page load, and shows what the simulation reports. The 3D view marks weak and dead thrusters at their nozzles, live and in replays, and a replay's plumes shrink with the recorded health.
- **Viewer:** Dragon's petals, ring and latches are redrawn to match, and the ISS model moves 0.20 m forward so that its docking face, not the tips of its petals, is at the simulated port. The two vehicles used to be drawn 0.20 m apart when docked.
- **Dragon model reference images** in `docs/DRAGON_MODEL.md`: orthographic views to one scale, close-ups, and scenes from a recorded docking.

## [1.0.0] — 2026-12-23

The project becomes self-contained: the flight software lives here, the idle NASA apps do real jobs, and every layer has automated checks.

### Flight software

- **Moved into this repository** (`fsw/`). NASA's cFE, OSAL, PSP, each NASA app and the table tools are pinned as direct submodules and left unmodified; the mission's configuration is `fsw/rpod_defs` (`MISSIONCONFIG=rpod`), a single-CPU build with NASA's bundle demos removed. The flight software previously lived in the JayyCub/cFS-RPOD-Trick fork of NASA's cFS bundle.
- **CS** checksums the 20 tables that define the vehicle's behaviour. A miscompare raises LC **actionpoint 6** (monitor only: it alerts the ground and commands nothing).
- **HK** builds `RPOD_SUMMARY` (0x089C), a 1 Hz, 104-byte vehicle summary from eight apps' telemetry, with its copy offsets checked at compile time.
- **MD** dwells on 16 GNC internals by symbol name at 1 Hz. The power-on RTS loads, validates and activates the dwell table.
- **MM** can peek, poke and dump RAM by symbol (PSP RAM-direct mode enabled). **FM** lists the onboard files, and **CF** downlinks the flight-recorder files as CFDP class 1 transfers.
- **HS** also watches SCH_LAB, TO_LAB and CI_LAB.
- **GNC: HOLD under the abort latch** is recorded but nothing fires until GO, and a HOLD with no usable navigation solution captures its hold range once NAV becomes valid, instead of holding at a stale range.
- **GNC: measured orbit rate.** The CW feed-forward and the passive-safety drift prediction use the mean motion NAV derives from the ISS broadcast, with the nominal value as a bounded fallback.
- **GNC:** the remaining fixed thresholds moved into the parameter table, and every table field is checked before a load is accepted. Per-cycle error events are filtered. Phase-transition events name CORRECT as the console does (was LAT_CORR).
- **NAV:** the quaternion tolerance and the no-gyro rate sigma moved into the table. The quaternion helpers are shared with GNC.
- **SIM_IO** copies its link configuration at init and releases the table.
- Public `<app>_eventids.h` headers, ES performance markers around the NAV, GNC and RCS hot paths, the app version in each NOOP event, a README per mission app, and `CompileTimeAssert` layout checks.
- **GNC: soft-capture speed 0.08 m/s** (was 0.10), mid-band of the IDSS 0.05–0.10 m/s contact limit. At 0.10 exactly, 4 of 20 Monte Carlo cases touched at up to 0.101 m/s; now all 20 contact at 0.079–0.081 m/s, with no other metric moving. The Monte Carlo baseline is replaced.
- **Unit tests** (NASA UT-Assert) for all four mission apps, with near-complete line coverage. Defects they found are fixed:
  - RCS accepted a thruster table with a NaN direction or infinite thrust;
  - a non-finite request left a NaN residual in RCS housekeeping;
  - SIM_IO counted the simulation's start-up resends as restarts;
  - NAV let a non-finite innovation through its chi-square gate;
  - NAV dropped a malformed GPS reading without reporting it.

  SIM_IO also checks its destination-address conversion.
- RCS and SIM_IO messages have compile-time size checks.
- The FDIR tables share `dock_fdir.h` for actionpoint and RTS numbers and command checksums. TO_LAB's OUTPUT_ENABLE checksum now covers the whole packet.

### Simulation

- The sim compiles the SimLink ICD header straight from `fsw/apps/sim_io`.
- Independent sensor noise streams: one distribution per engine, and the ISS link on its own engine.
- Exact closed-form step-average thrust in the Draco model.
- **Side Draco positions corrected**, in the sim's vehicle and in the flight software's thruster table, to where photographs of Crew Dragon show them (0.26–0.50 m from before). Firing directions are unchanged. The nozzles sit closer to the centre of mass, so turning force about each axis drops 11–14 %. All 20 Monte Carlo cases still dock and meet every requirement; propellant rises 0.7 kg on average. The Monte Carlo baseline is replaced.
- LVLH and orbital-element derived states are computed at the display rate.
- An optional broad-phase distance gate for ISS hull contact (off by default).
- Docking events and link health are recorded in the `.trk` file.
- Hand-controller deflections can no longer stick.
- Comment and frame-convention pass; shared body-kinematics helpers.
- **Selectable scenarios:** `./run.sh --scenario <name>` changes the start pose or schedules a hardware failure (stuck-closed thruster, LIDAR, GPS or star tracker outage, IMU failure). `tools/run_scenarios.py` flies them all and checks each against its expected ending. A console started by `run.sh` can ask for another scenario, which restarts the flight software and the sim. The default flight is unchanged.

### Ground

- **One console page to fly from.** The 3D view sits among the boxes (sizeable, movable, removable), a scenario can be chosen and restarted there with a confirmation, and past Monte Carlo runs are at `/montecarlo/`. Every page has the same Fly / 3D view / Monte Carlo links. `tools/mc_dashboard.py` works as before and is still what to use during a Monte Carlo.
  - In the console's 3D view the hand controllers must be taken with a button; until then `G`, `H`, `A` and the other shortcuts still command. `Esc` or losing focus releases them and centres the sticks.
  - While a scenario restart is under way the console says so instead of showing the old flight's values as live.
  - A held shortcut key now sends its command once, and the server forbids other sites to frame its pages.
- **One mission database** (`ground/mission_db.py`) for MIDs, packet formats, the command dictionary, events and limits, checked against the flight-software headers and tables by parity tests.
- **Console rebuilt** (`ground/console_server.py`, `ground/web/console/`). Every command is verified from the target app's counters and events. New panels for thrusters, SimLink, SC, HS and DS. Charts run on simulation time. Limits come from the flight software's own values. There is a `--demo` mode that pushes real packets through the real decoders.
- **Console server:** local-only by default, and commands are accepted only from its own pages. One server-sent-events fan-out feeds both the console and the viewer.
- **Viewer:** GNC phase names come from the mission database, stars turn at the orbit rate, there are no per-frame allocations, and it says when telemetry goes stale.
- **New Dragon model, built in code** (`ground/viewer/crew_dragon.js`), replacing a mesh from a Kerbal Space Program mod that could not be redistributed. Capsule, trunk, hinged nose cone and docking mechanism; the Draco nozzles, port, ring, petals and latches come from the sim's geometry, and the ring's actuators and latches move with the simulated mechanism. Its outline is matched to NASA photographs, and its paint, panel lines, fasteners and soot are textures painted in code (`surface_paint.js`). `tests/viewer` checks it.
- **Viewer: an Earth instead of a blue ball** (`ground/viewer/earth.js`), generated in code: land, ocean and clouds, sun glint, a day/night terminator under the sim's Sun, night-side lights and a blue atmosphere limb, scrolling at the orbit rate.
- **Viewer: ISS colours** (`ground/viewer/iss_materials.js`). The modules, fittings and payloads have their own finishes and a faint panel tint in place of uniform grey. The geometry is unchanged.
- **Viewer: thruster plumes** (`ground/viewer/plumes.js`) are faint, short, flickering glows, brightest at the nozzle, in place of solid cones. They follow the same on-time levels.
- **Viewer lighting:** the sun casts shadows on Dragon and the station, and surfaces reflect Earth below and black space above.
- **Viewer:** the ISS port camera sits below the port, where Dragon's open nose cone does not block it, and Dragon's frame axes show only in the debug view.
- `gnc_cmd.py` is generated from the command dictionary (`--list`).
- The console relays every telemetry packet to a local tap port (2235), so the ground tools work while it runs, and shows CS's table-checksum state.
- **Replay page** (`tools/make_replay.py`, `ground/viewer/replay.js`). A recorded run becomes a static web page that plays the docking in the 3D view with play/pause, a scrub bar and 1×/5×/20× speeds, on a desktop or a phone, with no server code. Values the recording lacks are derived from recorded ones or left out. The live view is unchanged. One docking is published at <https://jayycub.github.io/cFS-Docking-Trick/>.

### Verification and tooling

- **Everything in Docker:** `docker compose up` runs the whole simulator, Trick and JEOD included, from one image built from source (`docker/sim.Dockerfile`). CI builds it and flies one docking (`closed-loop.yml`). The native install works as before.
- `tools/table_integrity_check.py`: MM corrupts a live table, and the check expects CS to detect it and LC to raise it.
- `tools/mm.py` (memory lookup, peek, dump, poke), `tools/fm.py` (directory listings, file info) and `tools/cfdp_get.py` (CFDP class 1 file downlink with size and checksum verification), on a shared link (`ground/cfs_link.py`) and CFDP receiver (`ground/cfdp.py`).
- `tools/mc_compare.py`: a Monte Carlo regression gate against a baseline run (`MC_BASELINE=`), with the current baseline committed as `tests/mc_baseline/seeds_1_20.jsonl`. The Monte Carlo builds both sides once and counts every seed.
- SimLink smoke test step 14: HOLD after an abort stays inhibited until GO.
- `tools/check_consistency.py` (sim vs flight-software vehicle model), `tools/lint_sim.sh` (strict warnings for the sim models), `tools/check_docs_links.py` (Markdown links).
- Ground unit tests (`tests/ground`, `tests/tools`): golden command bytes, decoder round trips, flight/ground parity.
- **CI** (`.github/workflows/ci.yml`): ground tests on Python 3.10 and 3.12, link check and shellcheck; a flight-software build that then runs the smoke test, the integrity check, MM reads, an FM listing and a CFDP downlink of the recorder files; cppcheck; and a separate CodeQL workflow.
- `tools/fdr_decode.py` runs on Python 3.10 again. Every Python tool answers `--help`, and checks its arguments before acting (`check_world.py --help` used to start the simulation).
- Every shell script passes shellcheck. A single `run.sh` launches on macOS and Linux; the helpers live in `scripts/`, the image in `docker/`.
- **Requirements and traceability.** `docs/REQUIREMENTS.md` (94 requirements; the docking contact conditions from the IDSS interface definition, Rev F) and a `Verifies:` tag on each test, smoke-test step, CI step and analysis that verifies one. `tools/trace_matrix.py` builds `docs/VERIFICATION_MATRIX.md` from them, and CI checks that it is current.
- **Monte Carlo dashboard** (`tools/mc_dashboard.py`, `ground/web/montecarlo`): a run's progress, estimated finish, current case, per-seed results against the requirement limits, and comparison with the baseline so far, in a browser. `--lan` serves it to a phone on the same network. It only reads the run's files. `tools/monte_carlo.sh` now records its seed range and baseline in `run.json`.
- `tools/mc_verify.py` checks every Monte Carlo case against the mission requirements. `tools/nav_accuracy.py` measures NAV against truth from a run's flight recorder. `tools/run_summary.py` adds lateral rate, pitch/yaw and roll misalignment, and their rates, at first contact, and the baseline carries them.

### Documentation

- `docs/` reorganised: `ARCHITECTURE.md` (was `PROJECT_OVERVIEW.md`), the operations and developer guides brought up to date, and a known-limitations section added. The RCS thruster tables were regenerated in the right-handed body frame. The Unity-era documents and the project journal moved to `docs/history/`.
- `docs/VV_REPORT.md`: a verification and validation report in the shape of NASA-STD-7009A. It covers intended use, results against the IDSS contact conditions, analyses, a credibility assessment and open findings. The closing rate at contact (4 of 20 cases at 0.1002–0.1010 m/s against the IDSS limit of 0.10) is finding F-1, now closed. An unusually wide spread of the alignment at hard mate in the last Monte Carlo before the release is finding F-7, open.
- NAV accuracy restated from measurement: within about 0.5 cm of truth inside 2 m, up to 6.5 cm at the 25 m start (was "1–3 cm over the whole approach"). The requirement scales with range.
- Licensing: Apache-2.0, with `NOTICE` and `THIRD_PARTY.md`. Each of the project's own source files carries an `SPDX-License-Identifier` line. NASA's files keep their own headers.

## 2026-12 — NASA Trick and JEOD

- Unity removed. The world is a NASA Trick simulation on NASA JEOD (`sim/SIM_rpod`): both vehicles in a real orbit, a CMG-controlled ISS, Draco valve dynamics, propellant as its own mass body, sensors that report what real ones do, and an IDSS-style docking system on JEOD contact.
- SimLink v6 with right-handed NASA frames. NAV builds LVLH from the ISS broadcast and models the broadcast's attitude jitter. A no-NAV abort retreats with the full delta-v, counted from RCS's achieved impulse.
- A three.js viewer fed by the Trick variable server.
- World-model verification (`tools/check_world.py`), the closed loop and a Monte Carlo on the Trick/JEOD world. The stand-alone C harnesses were retired.

## 2026-09 to 2026-10 — The realism overhaul

Five phases moved every decision out of Unity and into cFS:

1. `sim_io` and lock-step SimLink.
2. The `rcs` app: thruster allocation and PWM.
3. Fault protection in LC/SC, plus the per-cycle GNC state packet.
4. The `nav` app (attitude MEKF, sensor-bias estimation, NAV fault responses).
5. Guidance and control: the collision-avoidance abort, approach-envelope fault protection and the Monte Carlo.

## 2026-05 to 2026-08 — Unity era

`gnc_app` on cFS flying a Unity scene over UDP. See [docs/history/](docs/history/JOURNAL.md); that code lives in JayyCub/cFS_Project and JayyCub/cFS.
