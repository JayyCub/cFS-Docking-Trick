# cFS Spacecraft Docking Simulator

*A project by Jacob Thomsen*

A spacecraft rendezvous-and-docking simulator in which a Crew Dragon–style chaser docks to the International Space Station, flown by **real flight software** running on NASA's Core Flight System (cFS). The world it flies in is **NASA Trick** with **NASA JEOD** orbital dynamics: both vehicles in a real Earth orbit, with Earth's gravity field, the atmosphere, the Sun and Moon. Custom C flight apps inside cFS do the navigation, guidance, control, thruster selection and fault protection. The two run in lock-step over a framed, CRC-checked UDP link, and a three.js page shows what's happening.

The rule that governs everything: **the simulation is only the physical world. All decision-making is flight software.** The sim produces noisy sensor readings and opens valves; cFS has to work out where it is, decide what to do, pick thrusters, and notice when something is wrong.

This is a learning project. Every design decision is made to mirror how real flight software, and the simulations it is tested against, work.  
*(Well also I don't have an orbital spacecraft available to me)*

> **Earlier versions.** This repository is the NASA Trick/JEOD version. The Unity version lives on in [JayyCub/cFS_Project](https://github.com/JayyCub/cFS_Project) and its flight software in [JayyCub/cFS](https://github.com/JayyCub/cFS); this project's flight software is [JayyCub/cFS-RPOD-Trick](https://github.com/JayyCub/cFS-RPOD-Trick).

> **Want the full tour?** [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md) is the master guide to how every subsystem works. This README is the short version.

**Technologies used:**
- **C** — four custom cFS flight apps: `sim_io`, `nav`, `gnc_app`, `rcs`
- **NASA cFS / cFE 7 (Draco)** — Software Bus, scheduler, events, table manager, plus NASA's LC, SC, DS and HS apps for fault protection, flight recording and health monitoring
- **NASA Trick 25** — the simulation executive: scheduling, integration, data recording, Monte Carlo, the variable server that feeds the viewer
- **NASA JEOD 5.4** — orbital and rigid-body dynamics: GGM05C gravity, MET atmosphere, DE ephemerides, Earth rotation, mass trees, contact
- **C++** — the vehicle hardware models on top of JEOD: Draco thrusters, sensors, the docking mechanism, ISS attitude control, the SimLink bridge
- **Python** — Trick input files, browser ground console, command uplink, test drivers and analysis tools (standard library only)
- **JavaScript / three.js** — the 3D viewer (no physics; it draws what the simulation says is true)
- **Docker** — containerized cFS build and runtime environment

![Dragon retracting onto the ISS forward port, with simulation truth and flight-software belief side by side](Docs/Viewer_Wide_Retracting.png)

---

## Real-World Context

Spacecraft rendezvous and proximity operations (RPOD) require a flight computer to read its sensors, estimate where it is, run a control law, fire thrusters and protect the vehicle when something fails, all while being commanded and monitored from the ground. SpaceX Dragon, Boeing Starliner and NASA Orion all follow this pattern on final approach to a station. NASA's own engineering simulations for this work are built on Trick and JEOD.

| Real program | This project |
|-----------------|--------------|
| The universe (orbit, gravity, atmosphere, contact) | NASA Trick + JEOD: both vehicles as 6-DOF bodies in Earth orbit |
| Flight computer running an RTOS | Docker container running NASA cFS on Linux |
| Gyro, accelerometer, star tracker, docking LIDAR, GPS | `ChaserSensors`: JEOD truth degraded with noise, bias, fields of view, exclusion angles, range limits, correlated GPS errors |
| ISS state vector over the proximity link | 1 Hz broadcast of the ISS's own navigated state and attitude |
| Avionics bus and device driver | SimLink protocol (sync word, sequence numbers, CRC-16) owned by one device-I/O app, `sim_io` |
| Onboard navigation filter | `nav`: inertial attitude MEKF + 9-state translation Kalman filter in LVLH |
| Thruster control electronics | `rcs` computes valve on-times; the sim's Draco model opens and closes 16 valves |
| Docking system (IDSS / NDS) | Soft-capture ring with guide petals, load attenuation and three latches, then retraction and hard capture, all on JEOD's contact model |
| ISS attitude control | Control-moment-gyro hold of the gravity-gradient equilibrium attitude, with thruster desaturation |
| Onboard fault detection and response | LC (Limit Checker) watchpoints trigger SC (Stored Command) sequences: HOLD or a collision-avoidance ABORT |
| Flight data recorder | DS (Data Storage) recorder files, decoded on the ground by `tools/fdr_decode.py` |
| Onboard parameter tables (uplinked in-flight) | `CFE_TBL` tables with load-time validators for every gain, limit, noise model and geometry value |
| Mission control | `ground_console.py` browser console + `gnc_cmd.py` CCSDS command uplink + the 3D viewer |
| Dragon hold-and-proceed waypoints | Autonomous hold points at 20 m and 3 m, released by GO |

---

## System Architecture

```mermaid
flowchart LR
    subgraph SIM["NASA Trick + JEOD: the world + vehicle hardware"]
        DYN["JEOD dynamics<br/>ISS · Dragon · capture ring<br/>GGM05C · MET drag · Sun/Moon"]
        SENS["Sensors<br/>gyro · accel · star tracker<br/>LIDAR · GPS · ISS link"]
        RCSM["Draco RCS<br/>16 valves"]
        DOCK["Docking mechanism<br/>JEOD contact · latches · hooks"]
        ACS["ISS CMG attitude hold"]
        DYN --> SENS
        RCSM --> DYN
        DOCK --> DYN
        ACS --> DYN
    end

    subgraph CFS["cFS flight computer (Docker)"]
        SIMIO["sim_io<br/>device I/O"]
        NAV["nav<br/>MEKF + Kalman filter"]
        GNC["gnc_app<br/>phases · guidance · control"]
        RCS["rcs<br/>NNLS allocation + PWM"]
        FDIR["LC → SC<br/>fault protection"]
        DS["DS recorder · HS"]
        SIMIO -- SIM_STATE --> NAV -- NAV_SOLUTION --> GNC -- impulse --> RCS -- valve on-times --> SIMIO
        GNC --> FDIR -- HOLD / ABORT --> GNC
        GNC --> DS
    end

    subgraph GROUND["Ground (host)"]
        CONSOLE["ground_console.py<br/>browser console"]
        VIEW["three.js viewer"]
        CMD["gnc_cmd.py"]
    end

    SENS -- "SIM_STATE · UDP 5005" --> SIMIO
    SIMIO -- "THRUSTER_CMD · UDP 5006" --> RCSM
    CFS -- "telemetry · UDP 2234" --> CONSOLE
    SIM -- "truth · Trick variable server 7777" --> VIEW
    CMD -- "CCSDS commands · UDP 1234" --> CFS
```

Once every 0.2 s of simulation time:

1. The sim samples its sensors, sends one `SIM_STATE` frame, and **waits** until cFS answers.
2. `sim_io` validates the frame (sync, version, length, CRC) and publishes it on the Software Bus.
3. `nav` builds the LVLH frame from the ISS broadcast, estimates attitude and relative position and velocity, and publishes a `NAV_SOLUTION`.
4. `gnc_app` runs its phase logic and control law and requests an impulse.
5. `rcs` decides which thrusters fire and for how long.
6. `sim_io` sends the valve on-times back; the sim fires them and integrates the next 0.2 s (40 JEOD steps).

Because the arrival of `SIM_STATE` *is* the clock tick, runs are deterministic and repeatable. The sim runs as fast as cFS answers (about 18× real time), or paced to the wall clock for watching.

---

## Components

### The world: NASA Trick + JEOD (`sim/`)

`sim/SIM_rpod` is a Trick simulation built on JEOD. Both vehicles are full 6-DOF bodies integrated in J2000 at 200 Hz:

- **Environment:** GGM05C spherical-harmonic Earth gravity (8×8), Sun and Moon third-body gravity from the JPL DE ephemeris, Earth rotation (precession, nutation, sidereal), MET atmosphere drag with the solar flux of the day, gravity-gradient torque.
- **ISS:** JEOD's verification ISS mass properties (400 t), 1400 m² drag area, a control-moment-gyro attitude controller that holds the gravity-gradient equilibrium of the current stack (re-trimming after Dragon docks) and desaturates with thrusters.
- **Dragon:** 11 t dry plus propellant as its own JEOD mass body at the tank centroid, so the CoM and inertia move as it burns. 16 Draco thrusters with rise and tail-off, per-unit thrust and pointing errors, and step-exact impulse.
- **Sensors:** see [Docs/SIMLINK_ICD.md](Docs/SIMLINK_ICD.md). The star tracker has two heads that the Sun and Earth can blind; GPS errors are correlated in time and partly shared with the ISS receiver.
- **Docking:** the soft-capture ring is its own body. It touches the ISS only through JEOD contact geometry, IDSS-style guide petals and rims on both sides, so a misaligned chaser is physically cammed into line or knocked away. Contact load switches the ring from stowed to compliant attenuation; three latches engage only when their strikers enter the latch window; then the ring retracts and the hooks close (a JEOD mass-tree attach).

Flight software keeps its **own** copy of every geometry and sensor parameter in its tables. Where the two differ (the true CoM moves as propellant burns, every thruster is slightly off, the ISS attitude is only known to 0.02°), flight software has to cope, as on a real vehicle.

### Flight software (cFS / C)

| App | Origin | Job |
|-----|--------|-----|
| `sim_io` | this project | The only app that touches sockets, like a 1553 or SpaceWire driver app. Validates SimLink frames, counts bad CRCs, sequence gaps and stale answers |
| `nav` | this project | Builds LVLH from the ISS broadcast. Inertial attitude MEKF with gyro-bias estimation; 9-state translation Kalman filter (CW dynamics, accelerometer bias). Fuses gyro, accelerometer, star tracker, LIDAR range/bearing/pose and relative GPS. Chi-square gating, automatic re-initialisation, validity flags |
| `gnc_app` | this project | Phase state machine, docking-frame guidance, phase-plane attitude control, approach monitors and the abort manoeuvre |
| `rcs` | this project | Non-negative least squares thruster allocation over its own thruster table, then pulse-width modulation with a 20 ms minimum impulse bit |
| LC / SC | NASA | Limit Checker decides when a measurement is a fault; Stored Command responds with the same GO/HOLD/ABORT commands an operator would send |
| DS / HS | NASA | Onboard flight-data recorder; health monitor that alerts if a flight app stops running |
| CI_LAB / TO_LAB / SCH_LAB | NASA samples | Command uplink, telemetry downlink and 1 Hz housekeeping |

**GNC phases** (modelled on Dragon RPOD):

| Phase | What GNC does |
|-------|---------------|
| `IDLE` | Nothing fires. Boot state (guidance inhibited until GO), and after an abort manoeuvre |
| `CORRECT` | Holds range and drives the docking port onto the approach axis |
| `APPROACH` | Closes along the axis: 0.30 m/s cap before the 20 m hold point, 0.10 m/s after, never above 90 % of the approach envelope |
| `HOLD` | Station-keeps at the 20 m and 3 m hold points or on command; released by GO |
| `MANUAL` | Crew flies with the hand controllers (keyboard in the viewer), with rate hold on the rotation stick |
| `DEPART` | Abort: retreats along the docking axis until the free drift is passively safe, then coasts to IDLE |
| `DOCKED` | Soft capture sensed. Nothing fires; the mechanism retracts and hard-mates |

**Aborts are a manoeuvre, not a stop.** A chaser that just cuts thrust near a station can still drift into it. On ABORT, GNC backs away, then propagates its own state with the closed-form Clohessy-Wiltshire solution every cycle to confirm the free drift stays at least 10 m clear for a full orbit before it stops thrusting.

### Fault protection (measure → decide → act)

Flight apps only *measure* and publish counters; LC *decides* when a counter is a fault; SC *acts*. Every rule lives in a table, so it changes without touching flight code.

| Actionpoint | Fault | Response |
|-------------|-------|----------|
| AP0 | Sim link silent ≥ 2 s | ABORT |
| AP1 | Accelerometer sees < 50 % of the commanded thrust for 3 cycles | HOLD |
| AP2 | Navigation solution invalid on approach for 10 cycles | ABORT |
| AP3 | ≥ 5 LIDAR fixes rejected in a row | HOLD |
| AP4 | Closing faster than the approach envelope for 5 cycles | HOLD |
| AP5 | Outside the 15° approach cone inside 20 m for 5 cycles | ABORT |
| AP6 | A checksummed table no longer matches (CS) | Alert only |

After a response fires, its actionpoint goes passive; `gnc_cmd.py rearm` arms them all again.

### Ground segment

- **`ground_console.py`** — a browser console at http://localhost:8080 that decodes TO_LAB telemetry live: phase, range, closing speed, attitude errors, a navigation panel (filter status, sigmas, bias estimates, LIDAR accept/reject counts), an FDIR panel (each actionpoint armed/fired, fault streaks, predicted free-drift closest approach), the event log, and GO/HOLD/ABORT buttons.
- **The 3D viewer** — http://localhost:8080/viewer/: a three.js view of the ISS, Dragon, the moving capture ring, per-thruster plumes, the approach corridor and the Earth below, lit by the real Sun direction (with eclipses). Five cameras including Dragon's docking camera. Its HUD shows **simulation truth beside what cFS believes**; the gap is the navigation error. Keyboard sticks fly Dragon through cFS. `G` shows the actual contact geometry.
- **`gnc_cmd.py`** — CCSDS command uplink: `go`, `hold`, `abort`, `rearm`, `nav-reset`, `trace-on`/`trace-off`, `noop`, `reset`.
- **`tools/fdr_decode.py`** — splits DS flight-recorder files into per-packet CSVs for post-run analysis.

---

## Testing and Verification

1. **World-model checks** (`tools/check_world.py`). The Trick/JEOD world without flight software: free drift matches the closed-form Clohessy-Wiltshire solution (0.37 m over 10 minutes, the rest being J2, drag and eccentricity); the angular momentum of the spinning Dragon + ring pair changes only by the predicted gravity-gradient torque (5e-7 unexplained); every sensor's bias and noise matches its spec. 12/12 checks.
2. **Compile gates.** `-std=c99 -pedantic -Wall -Werror` for the flight code; `_Static_assert` on every interface struct, and the sim compiles the cFS interface header itself, so a layout mismatch can't build.
3. **SimLink smoke test** (`tools/simlink_smoke.py`). A fast Python stand-in for the world speaks SimLink v6 to the **real cFS executable** (all apps, LC, SC, real tables) and runs 13 sequenced scenarios with automatic pass/fail: crew sticks, GO, ABORT, a corrupt frame, link loss, re-arm, and fault injection for dead thrusters, a failed IMU, a LIDAR jump, overspeed and leaving the corridor.
4. **Closed loop** (`tools/closed_loop.sh`). cFS plus the full Trick/JEOD world, with a stand-in operator sending GO at each hold point. A docking from 25 m runs in about a minute.
5. **Monte Carlo** (`tools/monte_carlo.sh`). The closed loop again, once per seed, with dispersed start pose and attitude, mass and CoM, propellant load, orbit phase and plane (so Sun, eclipse and star-tracker blinding vary) and sensor/thruster unit errors. Each case gets a JSON verdict (`tools/run_summary.py`).
6. **Flight test.** `./run-mac.sh`, the viewer and the console, flown by hand.

**Typical docking** (nominal case, closed loop): contact at 0.100 m/s, under 1 cm lateral and under 1° misalignment; soft capture on first contact; hard mate within 0.5 mm and 0.2°; about 19 kg of propellant from 25 m. Navigation error against truth stays at 1–3 cm on the whole approach.

**Monte Carlo** (20 dispersed cases): 20/20 hard-mated with no aborts; contact lateral miss 1.1 cm mean, 1.9 cm worst; misalignment 0.92° worst; propellant 18.8 kg mean, 21.4 kg worst.

---

## How It Got Here

1. **Unity era (spring–summer 2026).** Unity did physics and rendering, and quietly a lot of the flight software's job.
2. **The realism overhaul (September–October 2026).** Five phases moved every decision into cFS: lock-step SimLink, the `rcs` allocator, LC/SC fault protection, the `nav` filters, the abort manoeuvre. Unity was reduced to sensors and valves.
3. **The Trick/JEOD overhaul (December 2026).** Unity is gone. The world is now NASA Trick + JEOD, the frames are right-handed NASA conventions, the sensors report what real ones do (inertial attitude, orbit-rate gyro, GPS, the ISS broadcast), docking is real contact physics, and flight software was adapted to the more realistic world rather than the other way round. See [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md#14-how-we-got-here).

---

## Getting Started

### Prerequisites

- macOS (Intel or Apple silicon) with Xcode command-line tools
- **Docker Desktop** (cFS runs in a container)
- **NASA Trick 25.1+** and **NASA JEOD 5.4+** built natively (Trick needs LLVM/clang ≥ 14, SWIG, Python 3, udunits); see [Docs/OPERATIONS.md](Docs/OPERATIONS.md#installing-trick-and-jeod)
- Python 3.10+ (standard library only)
- A modern browser for the console and viewer

`env.sh` points the build at Trick and JEOD (`~/Documents/NASA_Trick_Playground/{trick,jeod}` by default; override `TRICK_HOME` / `JEOD_HOME`).

### Run it

```bash
git clone --recurse-submodules https://github.com/JayyCub/cFS-Docking-Trick.git
cd cFS-Docking-Trick
./run-mac.sh            # cFS (Docker) + Trick/JEOD sim + console + viewer
```

`run-mac.sh` builds cFS and the sim if needed (the first JEOD build takes about 15 minutes), starts everything in order, waits for lock-step and a valid navigation solution, and opens the console and the viewer. Then:

1. **Press GO** on the console (or `python3 gnc_cmd.py go`). GNC corrects onto the axis, approaches, stops at the 20 m and 3 m hold points (press GO at each) and docks. Watch the capture ring take the load, the latches close and the ring retract in the viewer.
2. **Take the sticks** at any point: WASD/RF and the arrow keys in the viewer put GNC in MANUAL; GO hands control back.
3. **Break something** during the approach: `tools/sim_set.py hw.sensors.imu_fail 1` fails the IMU in the running sim; two seconds later flight software declares navigation lost and LC/SC command the retreat. Set it back to 0, then `rearm` and `go`.

`./run-mac.sh --fast` runs the sim as fast as cFS answers instead of in real time.

---

## Documentation

| Document | Contents |
|----------|----------|
| [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md) | The master guide: architecture, frames, every subsystem, testing, history |
| [Docs/OPERATIONS.md](Docs/OPERATIONS.md) | Installing Trick/JEOD, running, commands, events, troubleshooting |
| [Docs/DEV_REFERENCE.md](Docs/DEV_REFERENCE.md) | Control-law detail, parameters, how to change things |
| [Docs/SIMLINK_ICD.md](Docs/SIMLINK_ICD.md) | The simulation ⇄ cFS interface, byte by byte, and the sensor models |
| [Docs/RCS_THRUSTER_REFERENCE.md](Docs/RCS_THRUSTER_REFERENCE.md) | Thruster geometry |
| [Docs/ATTITUDE_AUTOPILOT_GUIDE.md](Docs/ATTITUDE_AUTOPILOT_GUIDE.md) | Attitude control walkthrough |
| [Docs/PROJECT.md](Docs/PROJECT.md) | Roadmap and phase history |

---

## Repository Layout

```
cFS_Project/
├── run-mac.sh                one-command launch
├── env.sh                    TRICK_HOME / JEOD_HOME
├── sim/
│   ├── build.sh              build SIM_rpod (auto-clean when headers change)
│   ├── SIM_rpod/             the Trick simulation: S_define, Modified_data/, RUN_*/
│   └── models/rpod/          vehicle hardware models: rcs, sensors, docking, iss, simlink, truth
├── viewer/                   three.js viewer (models, vendored three.js)
├── viewer_bridge.py          Trick variable server -> viewer
├── ground_console.py + console.html   browser ground console
├── gnc_cmd.py                command uplink
├── tools/                    smoke test, closed loop, Monte Carlo, run summary, .trk reader, FDR decoder
├── cfs-dev.sh, Dockerfile    cFS container
└── cFS/                      NASA cFS (submodule) with the sim_io, nav, gnc_app and rcs apps
```

---

## What's Next

- An undocking and departure phase (DOCKED is currently terminal).
- Plume impingement loads on the station; thruster failure injection from the console.
- Navigation behaviour after capture: NAV currently falls back to relative GPS once the LIDAR is inside its minimum range, which is harmless when docked but untidy.
- Dispersion sweeps over the docking-mechanism parameters and approach speeds with the Monte Carlo.
- UT-Assert unit tests for the cFS apps.

---

## Journal

Progress snapshots as the project develops.

**Unity scene with Crew Dragon and ISS models**

![Unity scene — front view](Docs/Unity_Scene_img1.png)

![Unity scene — approach view](Docs/Unity_Scene_img2.png)

**Blender shading work on the vehicle models**
I was able to import Kerbal Space Program models into Blender instead of creating 3D models from scratch. However, there was plenty of issues to still fix. For example, it took a while to figure out why part of the ship was completely chrome. Turns out a value in the shading configuration was set to max.

![Blender shading](Docs/Blender_Shading_Struggles.png)
Also next I need to figure out why my shading and surfaces didn't transfer to Unity.

**June 8th Update**
I think I finally fixed my git history and am now using Git LFS for large files.

The scene in Unity looks a lot better now with materials and textures (mostly) correctly added in

![Unity scene — close view](Docs/Unity_Scene_img3.png)

![Unity scene — far view](Docs/Unity_Scene_img4.png)

**June 23rd Update: RCS Plumes and Multi-Camera System**

I was getting tired of math and deep issues with GNC so I just went for two big visual and usability improvements.

First, proper RCS thruster plumes. Each of the 16 Draco thrusters now emits a particle-based exhaust plume driven live from the throttle state, plus a mesh-based glow cone that fades in and out smoothly when a thruster fires or cuts off. The thruster model was also updated to be physically accurate — Draco thrusters are binary (on/off at full thrust), so the pseudo-inverse allocator now snaps outputs to either full power or zero rather than fractional levels. Torque cancellation that was previously handled by proportional throttles is now left to the rate damping controller, which is more representative of how real Dragon GNC works.

Second, a multi-camera system. The sim now has four switchable cameras: the original nose/docking cam (key `1`), two manually-placed ISS robotic cameras that can pan and zoom (keys `2` and `3`), and a third-person chase cam that smoothly follows Dragon from behind (key `4`). A small HUD in the corner always shows which camera is active. The screenshot below is the ISS approach camera looking out at Dragon on final approach with plumes firing.

![ISS approach camera — Dragon on approach with RCS plumes](Docs/Unity_Scene_img5.png)

**July 21st Update: Dual-Mode Stream/Utility UI**

Replaced the old IMGUI debug overlay with a proper Canvas-based HUD with two modes. Stream mode is the compact overlay meant for recording — just the essentials plus a thruster-firing ring. Utility mode is for actually debugging a run: three collapsible slide-out panels (positional/attitude data with per-axis roll/pitch/yaw gauges, a detailed thruster-firing diagram, and a raw command/condition debug panel), each tucked out of the way behind a pull-tab when you don't need it.

CORRECT phase, 25.82 m out, station-keeping axially while killing lateral drift:

![Utility UI — CORRECT phase, 25.82m range](Docs/Utility_UI_Correct_Phase.png)

APPROACH phase, 5.34 m out, corridor confirmed:

![Utility UI — APPROACH phase, 5.34m range](Docs/Utility_UI_Approach_5m.png)

APPROACH phase, 2.91 m out, final closure with attitude gauges in frame:

![Utility UI — APPROACH phase, 2.91m range](Docs/Utility_UI_Approach_3m.png)

DOCKED:

![Utility UI — DOCKED](Docs/Utility_UI_Docked.png)

**August 29th Update: UI Toolkit Rewrite**

Spent today ripping out the Canvas-based HUD from the July 21st update and rebuilding it on Unity's UI Toolkit (UXML/USS) instead of hand-built RectTransform hierarchies constructed line-by-line in C#. Layout, colors, and spacing now live in stylesheet files that can be tweaked directly — including live in the Editor's UI Builder — without touching C# or recompiling. Also simplified the dual-mode Stream/Utility toggle down to a single always-visible layout, swapped the attitude gauges for plain roll/pitch/yaw + rate-of-change readouts, and moved the debug panel's show/hide from an on-screen tab to a keyboard shortcut (F3) after its position kept fighting the slide-out animation.

Also landed a scripted docking-alignment funnel (`DockingContactConstraint.cs`) that replaces real mesh contact between the chaser petals and the station port during final approach — removes the "glitching away" instability from convex-hull-vs-concave-mesh contact while still camming a slightly misaligned ship into alignment as it seats.

APPROACH phase, 2.99 m out, looking through the docking ring at Columbus with the rebuilt HUD:

![Docking-camera view through the ring, 2.99m out, new UI Toolkit HUD](Docs/Unity_Scene_POV_8_29.png)

APPROACH phase, 3.83 m out, RCS thrusters firing on final approach:

![Wide view of Dragon on approach with RCS plumes firing, new UI Toolkit HUD](Docs/Unity_Scene_Wide_8_29.png)

**September 26th – October 4th: The Realism Overhaul**

Up to this point, Unity was quietly doing a lot of the flight software's job: it computed navigation from perfect truth, picked which thrusters to fire, and raised the mode flags. Over five phases I moved every one of those jobs into cFS. Unity now only produces noisy sensor readings and opens valves, and the flight software has to navigate with Kalman filters, allocate its own thrusters, and protect itself with NASA's Limit Checker and Stored Command apps. Along the way I built a Python test harness that stands in for Unity against the real cFS executable, and a Monte Carlo harness that flies the flight code hundreds of times. The Monte Carlo found that 32 % of aborts drifted back into the station, so ABORT is now a real collision-avoidance manoeuvre, and 100 % of aborts stay clear. See [The Realism Overhaul](#the-realism-overhaul) and [PROJECT_OVERVIEW.md](PROJECT_OVERVIEW.md) for the details.

**December 1st: Unity Out, NASA Trick and JEOD In**

Unity is gone. The world Dragon flies in is now a NASA Trick simulation built on JEOD, NASA's orbital dynamics package: both vehicles in a real orbit with Earth's gravity field, the atmosphere, the Sun and Moon. That broke a lot of comfortable assumptions. The star tracker now reports attitude relative to the stars, the gyro reads orbit rate even when the chaser is "holding still", and flight software has to work out where LVLH is from a GPS state vector the ISS broadcasts. All of it right-handed now, so the flight software and its tables were converted too.

Docking is real contact physics now: the capture ring is its own body with guide petals that physically cam the vehicle into line, latches that only catch when they physically line up, then retraction and hard capture. The ISS pushes back through its control-moment gyros, and re-trims its attitude once Dragon's mass is hanging off the front.

The 3D view is a three.js page fed by Trick's variable server, with the simulation's truth on one side of the HUD and what the flight software believes on the other.

Final approach through Dragon's docking camera, latched on (soft capture):

![Docking camera at soft capture](Docs/Viewer_DockingCam_SoftCapture.png)

The models line up at the docked pose: Dragon's ring on PMA-2 / IDA-2 at Node 2 forward:

![Docked alignment of the Dragon and ISS models](Docs/Viewer_Docked_Alignment.png)

Debug view (`G`) with the contact geometry the simulation actually uses, and the approach corridor:

![Viewer debug geometry](Docs/Viewer_Debug_Geometry.png)
