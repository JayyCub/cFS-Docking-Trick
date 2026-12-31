# cFS Docking Simulator: Architecture

*The master guide to what this project is, how its parts fit together, and how each subsystem works.*

This document explains the whole system: the big picture, the design patterns behind it, every major subsystem in detail, how it's tested, and how it got here. For step-by-step instructions on running it, see [OPERATIONS.md](OPERATIONS.md). For tuning and "how do I change X" recipes, see [DEV_REFERENCE.md](DEV_REFERENCE.md). For the byte-level interface, see [SIMLINK_ICD.md](SIMLINK_ICD.md).

---

## Contents

1. [What this project is](#1-what-this-project-is)
2. [The big picture](#2-the-big-picture)
3. [Design patterns](#3-design-patterns)
4. [One control cycle, end to end](#4-one-control-cycle-end-to-end)
5. [Frames and conventions](#5-frames-and-conventions)
6. [SimLink: the simulation ⇄ cFS interface](#6-simlink-the-simulation--cfs-interface)
7. [The simulation (Trick + JEOD)](#7-the-simulation-trick--jeod)
8. [The sensors](#8-the-sensors)
9. [Flight software (cFS)](#9-flight-software-cfs)
10. [Fault protection](#10-fault-protection)
11. [Ground segment](#11-ground-segment)
12. [Configuration tables](#12-configuration-tables)
13. [Testing](#13-testing)
14. [How we got here](#14-how-we-got-here)
15. [Repository map](#15-repository-map)
16. [Quick start](#16-quick-start)
17. [What's next](#17-whats-next)

---

## 1. What this project is

A spacecraft **rendezvous-and-docking simulator** in which a SpaceX Crew Dragon–style chaser docks to the International Space Station, flown by **real flight software** running on **NASA's Core Flight System (cFS)**, in a world simulated by **NASA Trick** with **NASA JEOD** orbital dynamics.

The project splits the world the way a real spacecraft program does:

| Role | Real program | This project |
|---|---|---|
| The universe (orbits, gravity, atmosphere, contact) | Reality | **NASA Trick + JEOD**: both vehicles as 6-DOF bodies in Earth orbit, GGM05C gravity, MET drag, Sun/Moon, Earth rotation, contact |
| The vehicle hardware (sensors, valves, latches, CMGs) | Avionics boxes, mechanisms | **C++ models on JEOD** (`sim/models/rpod`): sensors, Draco RCS, docking mechanism, ISS attitude control |
| The flight computer | RTOS + flight software | **cFS** in a Docker container: the custom apps `sim_io`, `nav`, `gnc_app` and `rcs`, plus thirteen NASA apps for commands and telemetry, scheduling, fault protection, recording, health and safety, table integrity, housekeeping, memory diagnostics and file management |
| Mission control | Ground system | `ground/console_server.py` (browser console), the three.js viewer, `ground/gnc_cmd.py` (command uplink), `tools/fdr_decode.py` (recorder playback), all decoding through one mission database (`ground/mission_db.py`) |

The rule that governs everything: **the simulation is only the physical world. All decision-making is flight software.** The sim doesn't know where the docking port is from flight software's point of view. It produces noisy sensor readings, and cFS has to work out its own navigation solution, decide what to do, choose thrusters and command valves. It also has to notice when something is wrong. That separation makes this a flight-software project rather than a game.

A second rule came with the move to Trick: **when realism and convenience disagree, the world stays realistic and flight software adapts.** The Trick world is a real orbit, so the star tracker reports inertial attitude and the gyro reads orbit rate; flight software was changed to build its own LVLH frame from the ISS's state vector, not the world simplified to suit it.

**Technologies:** C (cFS flight apps), C++ (sim models on JEOD), Python (Trick input files, ground tools, tests), JavaScript/three.js (viewer), NASA cFS/cFE 7 (Draco), NASA Trick 25, NASA JEOD 5.4, Docker.

---

## 2. The big picture

```mermaid
flowchart LR
    subgraph SIM["NASA Trick + JEOD (sim/SIM_rpod) — the world + vehicle hardware"]
        direction TB
        JEOD["JEOD dynamics, J2000, RK4 @ 200 Hz<br/>ISS · Dragon (+ propellant body) · capture ring<br/>GGM05C 8×8 · Sun/Moon · MET drag · gravity-gradient torque"]
        SENS["ChaserSensors<br/>gyro · accel · 2-head star tracker · LIDAR · GPS · ISS link"]
        RCSM["DracoRcs<br/>16 valves, rise / tail-off, unit errors"]
        DOCK["DockingMechanism<br/>petals · rims · latches · retraction · hooks"]
        ACS["IssAttitudeControl<br/>CMG hold of the equilibrium attitude"]
        BR["SimLinkBridge<br/>lock-step master"]
        TRUTH["RpodTruth<br/>(viewer / logs only)"]
        JEOD --> SENS --> BR
        BR --> RCSM --> JEOD
        DOCK <--> JEOD
        ACS --> JEOD
        DOCK -- mechanism switches --> BR
        JEOD --> TRUTH
    end

    subgraph CFS["cFS flight computer (Docker)"]
        direction TB
        SIMIO["sim_io<br/>device I/O, sole socket owner"]
        NAV["nav<br/>LVLH from ISS broadcast · inertial MEKF · translation KF"]
        GNC["gnc_app<br/>phases · guidance · control"]
        RCS["rcs<br/>NNLS allocation + PWM"]
        LC["LC limit checker"]
        SC["SC stored commands"]
        DS["DS flight recorder"]
        HS["HS health monitor"]
        TO["TO_LAB downlink"]
        CI["CI_LAB uplink"]
        SIMIO -- SIM_STATE --> NAV
        SIMIO -- "SIM_STATE (sticks, switches)" --> GNC
        NAV -- NAV_SOLUTION --> GNC
        GNC -- ACT_REQ --> RCS
        RCS -- THRUSTER_CMD --> SIMIO
        RCS -. achieved impulse .-> GNC
        GNC -- STATE/HK --> LC
        NAV -- SOLUTION --> LC
        LC -- start RTS --> SC
        SC -- GO/HOLD/ABORT --> GNC
        GNC --> DS
        NAV --> DS
        GNC --> TO
        NAV --> TO
        LC --> TO
        CI --> GNC
        CI --> SC
        CI --> NAV
    end

    subgraph GROUND["Ground segment (host)"]
        CONSOLE["ground/console_server.py<br/>browser console :8080"]
        VIEW["ground/viewer (three.js)<br/>:8080/viewer/"]
        CMD["ground/gnc_cmd.py"]
        FDR["tools/fdr_decode.py"]
    end

    BR -- "SIM_STATE  UDP 5005" --> SIMIO
    SIMIO -- "THRUSTER_CMD  UDP 5006" --> BR
    TO -- "telemetry  UDP 2234" --> CONSOLE
    TRUTH -- "Trick variable server :7777" --> VIEW
    CMD -- "CCSDS commands  UDP 1234" --> CI
    CONSOLE -- "commands" --> CI
    DS -. "/cf/fdr_*.dat" .-> FDR
```

In words, once every 0.2 s of simulated time:

1. The sim samples its **sensors** from JEOD truth and sends one `SIM_STATE` frame, then **waits**.
2. `sim_io` validates the frame and publishes it on the cFS **Software Bus**.
3. `nav` builds LVLH from the ISS broadcast, estimates attitude and relative position and velocity, and publishes a `NAV_SOLUTION`.
4. `gnc_app` runs its phase logic and control law, and asks for an impulse (`ACT_REQ`).
5. `rcs` decides which thrusters fire and for how long (`THRUSTER_CMD`).
6. `sim_io` sends those valve on-times back; the sim opens the valves and JEOD integrates the next 0.2 s (40 steps of 5 ms).

Around that loop, NASA's standard apps record data (DS), watch for faults (LC), respond to them (SC), check the apps are alive (HS), checksum the tables and code (CS), build a vehicle summary packet (HK), sample flight-software internals (MD), and talk to the ground (TO_LAB/CI_LAB). See §9.7.

---

## 3. Design patterns

These patterns repeat throughout the codebase. Knowing them makes every part easier to read.

### 3.1 The hardware boundary
Everything the sim sends is something a real sensor or switch could report, and everything cFS sends back is something a real valve driver accepts. Truth never crosses the boundary. The sim's `RpodTruth` computes exact range and attitude errors, but only for logging, the viewer and pass/fail checks. Flight software has its own estimate, so **the viewer's truth column and flight software's column are allowed to disagree**, and the gap between them is the navigation error.

### 3.2 One device-I/O app owns the hardware
Only `sim_io` touches sockets, the way a 1553 or SpaceWire driver app does on a real vehicle. Every other app sees ordinary Software Bus messages, so `nav`, `gnc_app` and `rcs` would run unchanged against real avionics.

### 3.3 Publish/subscribe on the Software Bus
Apps never call each other. Each publishes messages with a message ID (MID), and anyone subscribes.

### 3.4 Lock-step on simulation time
cFS is never scheduled by a wall clock for control. **The arrival of a `SIM_STATE` is the clock tick.** The sim holds its integration until the answer comes back, so:
- a slow frame or a breakpoint never desynchronises the two sides;
- the simulation runs faster than real time (about 29×), or paced to the wall clock for watching;
- the world and its sensor noise are reproducible from the seed.

The wall-clock work is the background schedule (`sch_lab_table.c`): 1 Hz housekeeping, LC sampling and the link-loss watchdog (which has to work precisely when no `SIM_STATE` arrives), plus CS's 2 Hz checksum pass and CF's 10 Hz engine tick. Because that schedule and the host's UDP timing interleave with the lock-step cycle, a closed-loop run is not bit-for-bit repeatable: two runs of the same seed agree to well within the dispersions, not to the last digit. Flight-software changes are therefore judged statistically, with a 20-seed Monte Carlo compared against a baseline (`tools/mc_compare.py`, §13.4).

### 3.5 Separate copies of "the truth"
Flight software has its **own** model of the vehicle in configuration tables: thruster geometry (`rcs_thr_tbl.c`), mass and inertia (`gnc_param_tbl.c`), port and sensor mounting (`nav_cfg_tbl.c`). The sim's "as-built" values live in `sim/SIM_rpod/Modified_data/geometry.py` and the hardware models. They deliberately differ in the ways real ones do: the true CoM moves as propellant burns, each thruster has its own thrust and pointing error, the ISS attitude is only known to 0.02°. The Monte Carlo disperses all of these.

### 3.6 Measure → decide → act (fault protection)
Flight apps only **measure** and publish counters. **LC** decides when a measurement counts as a fault, and **SC** acts by sending the same GO/HOLD/ABORT commands an operator would. Fault rules live in tables.

### 3.7 Table-driven configuration
Every flight gain, limit, noise figure and geometry value lives in a cFE table (`CFE_TBL`) with a validator. On the sim side, every scenario and hardware number lives in a Trick input file, not in compiled code, so a Monte Carlo can disperse it.

### 3.8 Packets for data, events for news
Per-cycle state goes out as fixed-layout telemetry packets (GNC `STATE`, `NAV_SOLUTION`), which get recorded and plotted. Events (EVS) are reserved for things that happened, once per transition.

### 3.9 One interface definition
Every structure that crosses a boundary has `_Static_assert`s on its size. The Trick sim compiles the cFS SimLink header itself (through a two-line `common_types.h` shim), so the two ends cannot disagree; the Python test stand-in mirrors it with `struct` formats and its own size asserts.

### 3.10 Use NASA's frameworks to the max
Where NASA has a model, the project uses it rather than writing its own: JEOD for orbital and rigid-body dynamics, gravity, atmosphere, ephemerides, mass trees and contact; Trick for scheduling, integration, recording, the variable server and frame profiling; cFS's LC/SC/DS/HS/CS/HK/MD/MM/CF/FM for fault protection, recording, integrity checking, housekeeping, diagnostics and files. Custom code is limited to what NASA doesn't supply: the vehicle-specific hardware models and the flight apps.

---

## 4. One control cycle, end to end

```mermaid
sequenceDiagram
    autonumber
    participant B as Sim: SimLinkBridge
    participant S as sim_io
    participant N as nav
    participant G as gnc_app
    participant R as rcs
    participant L as LC / SC
    participant D as Sim: DracoRcs + JEOD

    Note over B: every 0.2 s of sim time (scheduled job)
    B->>B: ChaserSensors.sample() + sticks + mechanism switches
    B->>S: SIM_STATE frame (Seq n), UDP 5005
    Note over B: integration waits for Seq n
    S->>S: check sync / version / length / CRC
    S-->>N: SIM_STATE (SB)
    S-->>G: SIM_STATE (SB): sticks, switches, link alive
    N->>N: LVLH from the ISS broadcast (propagated to now)
    N->>N: inertial MEKF: propagate gyro, update star tracker + LIDAR pose
    N->>N: translation KF: propagate CW + IMU Δv, update LIDAR (or relative GPS)
    N-->>G: NAV_SOLUTION (Seq n)
    G->>G: phase state machine, then control law
    G-->>R: ACT_REQ (impulse wanted, body frame)
    G-->>L: STATE packet + "sample APs 1..5, 7"
    R->>R: NNLS allocation + PWM (min impulse bit, saturation)
    R-->>S: THRUSTER_CMD (16 valve on-times)
    R-->>G: achieved impulse (health check)
    S->>B: THRUSTER_CMD frame (Seq n), UDP 5006
    B->>D: open valves; step-average thrust per 5 ms step
    Note over B,D: JEOD integrates the next 0.2 s
    L-->>G: (only if a fault rule trips) HOLD / ABORT via an SC sequence
```

The round trip inside cFS typically takes 1–2 ms, Docker networking included.

---

## 5. Frames and conventions

All frames are right-handed (SimLink v6).

| Frame | Name | Definition |
|---|---|---|
| **I** | J2000 | Earth-centred inertial, mean equator and equinox of J2000 (JEOD's `Earth.inertial`, the integration frame) |
| **L** | LVLH | NASA convention, from the ISS centre of mass: **+X ≈ velocity (V-bar)**, **+Y negative orbit normal**, **+Z nadir** (R-bar down). Rotates at orbit rate. The viewer's world frame |
| **B** | Dragon body | Dragon structural axes: **+Z out the docking port**, **+Y crew up**, **+X = Y × Z** (crew left). Flight software's body frame has its origin at the CoM it believes in; the sim's structural origin is 4.0 m ahead of the dry CoM |
| **T** | ISS structural | ISS analysis axes: **+X forward**, **+Y starboard**, **+Z nadir**; origin at the centre of the S0 truss. In its torque-equilibrium attitude it sits within a few degrees of LVLH |
| **TP** | ISS port | IDA-2 port: +Z out of the port (forward), +Y zenith; origin on the mating face |
| **D** | Docking frame | TP turned 180° about its Y axis: **+Z into the station along the docking axis**, +Y zenith. The docked Dragon body lines up with D |
| **S** | Sensor | The LIDAR's own axes, boresight +Z (mounted at the Dragon port) |

- **Approach geometry.** Dragon starts about 25 m ahead of the station on **+V-bar** and closes in the −X (LVLH) direction onto the forward port, IDA-2 on PMA-2 at Node 2. That's the real Dragon approach.
- **Quaternions** are `(x, y, z, w)`, Hamilton product, and `q_A_B` rotates vectors from frame B into frame A with `v' = q v q*`. JEOD's own `Quaternion` class uses a different convention; the sim models work with JEOD's transformation matrices (`T_parent_this`) and convert at the boundary (`sim/models/rpod/common/rpod_math.hh`).
- **The docking roll index** is explicit in the NAV table: `DockedQuat_TP` = 180° about Y.
- **From Unity.** The earlier Unity world was left-handed (+Y radial, −Z along-track, +X cross-track) and its LVLH didn't rotate. The geometry was carried over by a reflection: Dragon body X was negated (so +Z stays out the port and +Y up), and the scene's start pose was re-expressed in NASA LVLH relative to the port. Torques transform as pseudovectors under that reflection; the conversion was checked numerically.

---

## 6. SimLink: the simulation ⇄ cFS interface

A small binary protocol with real-avionics framing. The full layout is in [SIMLINK_ICD.md](SIMLINK_ICD.md).

```
┌──────────────────────── Header (24 B) ─────────────────────────┐┌─ payload ─┐┌─ Trailer (4 B) ─┐
│ Sync 'SLK2' │ Version 6 │ Type │ Seq │ Length │ SimTime_s (f64) ││   ...     ││ CRC-16 │ spare  │
└─────────────────────────────────────────────────────────────────┘└───────────┘└─────────────────┘
```

| Direction | Frame | Port | Payload |
|---|---|---|---|
| sim → cFS | `SIM_STATE` (type 1) | 5005 | 304 B: raw sensor readings and valid bits, docking-camera feature directions, mechanism switches, hand controllers, GPS state, ISS broadcast |
| cFS → sim | `THRUSTER_CMD` (type 3) | 5006 | 80 B: GNC phase, 16 valve on-times (s), docking-mechanism command, isolation valves |

**Integrity.** The receiver drops any frame with a bad sync word, version, type, length or CRC-16/CCITT. It counts the drop and never applies the frame.

**Lock-step engagement.** The sim holds at t = 0 until cFS answers its first frame. Afterwards, if an answer takes more than 500 ms of real time, the bridge closes all valves, logs it, drops to free-running, and re-engages by itself when cFS catches up. Each `THRUSTER_CMD` echoes the `Seq` and `SimTime` it answers, so stale answers are detected and counted.

**Version history:** v2 lock-step and framing; v3 valve on-times and hand controllers; v4 raw sensors; v5 LIDAR pose; **v6** the Trick/JEOD world: right-handed frames, inertial star tracker and gyro, GPS and ISS-broadcast blocks, ring-contact and hard-mate switches. **v7** the docking-mechanism command (hook release). **v8** the docking camera's feature directions. **v9** the thrusters' isolation valves.

---

## 7. The simulation (Trick + JEOD)

`sim/SIM_rpod` is a Trick simulation (`S_define`) assembled from JEOD's standard sim modules plus the project's hardware models in `sim/models/rpod`. Every scenario and hardware number is set in Python input files (`Modified_data/`), not compiled in.

### 7.1 The environment (JEOD)

| Model | Setting |
|---|---|
| Epoch and time scales | 2026-12-01 18:00 UTC; TAI, UTC (37 leap seconds), UT1, TT, GMST |
| Earth gravity | GGM05C spherical harmonics, **8×8** on every body (the usual prox-ops truncation; identical on all, so no artificial relative acceleration or torque), with gravity gradient for the torque |
| Third bodies | Sun and Moon point masses from the JPL DE ephemeris |
| Earth orientation | Precession, nutation, sidereal rotation (RNP); polar motion off |
| Atmosphere | MET (Marshall Engineering Thermosphere), F10.7 = 130, Ap = 15, co-rotating wind |
| Integration | Runge-Kutta 4, 5 ms, J2000 inertial |

### 7.2 The vehicles

| Body | Mass properties | Forces and torques |
|---|---|---|
| **ISS** | 400 t, CoM (−3, −1.5, 4) m in T; principal moments from JEOD's verification ISS, with the principal axes placed at a representative +XVV torque-equilibrium attitude (JEOD's 2007-era products of inertia would put it 26° off in yaw) | drag (Cd 2.0, 1400 m²), gravity-gradient torque, CMG attitude control |
| **Dragon** | 11 t dry at (0, 0, −4) m; **propellant as its own JEOD mass body** (1000 kg at the tank centroid), drained at the Draco specific impulse, so the composite CoM and inertia move as it burns | drag (Cd 2.2, 13 m²), gravity-gradient torque, Draco RCS, docking-mechanism reactions, hull contact |
| **Capture ring** | 80 kg, its own body, starting at its extended rest pose 0.30 m ahead of Dragon's port | attenuator springs to Dragon, latch springs to the ISS, petal/rim contact |

The ISS is placed with orbital elements (418 km, 51.64°, e = 0.0004). Dragon starts relative to the ISS port in ISS LVLH, co-rotating with LVLH: about 25 m port to port and 24° off its docking attitude, the start pose of the old Unity scenario, converted.

### 7.3 Draco RCS (`DracoRcs`)
16 thrusters (400 N, 300 s Isp) at the nozzle positions and force directions of `geometry.py`. The 12 side nozzles are where photographs of Crew Dragon show them (estimates; SpaceX publishes none), and the directions are heritage values. T00–T03 are aft-facing deorbit thrusters (disabled), T04–T07 the approach group, T08–T15 the brake groups. Each `THRUSTER_CMD` opens a valve at the cycle start for its on-time. Thrust rises linearly over 4 ms and tails off over 8 ms, and every unit has its own thrust-scale (2 %) and pointing (0.3°) error drawn from a seed. The force and torque handed to JEOD for each 5 ms step are the exact average over that step, so a valve edge inside a step still delivers the right impulse; torque is taken about the live composite CoM. Burned propellant is removed from the propellant mass body each GNC cycle.

`health[i]` (0 dead to 1, the default) is for failures injected in flight: it scales a thruster's force, torque and propellant flow from the next 5 ms step, even in the middle of a pulse, and the model limits whatever is written to it. It is separate from `enabled` (configuration, and what scenarios switch off) and from the unit-to-unit thrust error. A weak thruster keeps its nominal specific impulse, a simplification. Flight software is not told.

Two more failures can be injected the same way. `stuck_open[i]` jams a valve open: the thruster fires at full thrust (times its health) whatever is commanded, and burns propellant all the while. `open_delay_s[i]` and `close_delay_s[i]` (0 to 0.1 s, limited by the model) make a valve open or close late; a pulse that runs past the end of its cycle is finished in the next one. With neither set, the thrust is bit for bit what it was without them.

Upstream of each thruster is an isolation valve that flight software commands through `IsolMask`. It takes 0.05 s to move (`isol_travel_s`), then stops the thrust and the propellant flow completely, and stays put until told otherwise. `isol_stuck[i]` jams it. Real Dracos are isolated in groups with their own propellant lines; one valve per thruster is an assumption.

### 7.4 ISS attitude control (`IssAttitudeControl`)
The ISS isn't locked in place. A control-moment-gyro style controller holds it at the **gravity-gradient equilibrium of the current stack**: its principal axes on the LVLH axes, re-computed every 10 s from the root body's composite inertia. When Dragon hard-mates, the stack inertia changes and the station slowly re-trims, as the real one does. Output torque is limited to 500 N·m per axis and stored momentum to 19,000 N·m·s (four CMGs). Above 80 % of capacity, thrusters desaturate it. Contact loads during docking really move the station, and it really pushes back.

### 7.5 The docking system (`DockingMechanism`)

```mermaid
stateDiagram-v2
    [*] --> STOWED: ring extended, held stiffly
    STOWED --> COMPLIANT: contact load > 10 N
    COMPLIANT --> SOFT_CAPTURE: all three latches engaged
    SOFT_CAPTURE --> RETRACTING: relative motion settled (≥ 20 s)
    RETRACTING --> HARD_MATED: ring retracted and interfaces inside<br/>guide-pin tolerances → JEOD mass attach
```

- **Contact geometry.** Both sides have the androgynous interface of the docking standard (IDSS IDD Rev F): a ring 1160–1220 mm across, and three guide petals 200 mm high that lean in at 45°, each 60° wide at the base. The petals sit at 60/180/300° in each side's own port frame (from ahead of the port: +Y up, +X to the right), so face to face one side's petals fill the other's gaps, within millimetres. Dragon's angles are from NASA photographs, the station's from NASA's ISS model. For contact, the ring is 24 capsule segments and a petal is its two side edges and its tip, set just inside the real outline.
- **Contact forces.** Ring and petal contact is this project's own (`capsule_contact.hh`): exact closest points between capsules, a spring whose damping grows with the overlap (Hunt–Crossley), and Coulomb friction. JEOD's line-to-line contact is approximate away from the middle of a segment; it can miss an overlap or report one that is not there, which matters with parts this close. Hull collisions are still JEOD's contact model: coarse capsules (Node 2, PMA-2, Lab, Columbus, Kibo, the truss) against spheres (Dragon capsule and trunk), penalty springs with damping and friction. Both are evaluated at every integration stage.
- **Load attenuation.** The ring is tied to Dragon by a six-DOF spring-damper relative to its rest pose: stiff (4e5 N/m) while stowed, compliant (3e3 N/m) once contact load is sensed, as the real system's force control does. End stops at ±0.12 m axial, 0.10 m lateral and 5° of tilt.
- **Capture latches.** Three latches, one in the face of each of the ring's petals, and three strikers in the gaps between the ISS's. A latch engages only when its striker is within 12 mm axially and 20 mm radially and moving slower than 0.2 m/s; then it holds as a stiff spring-damper. Soft capture means all three.
- **Capture damping.** Once all three latches hold, the ring moves with the station, and the attenuators damp Dragon's motion against the ISS: about 0.8 of critical for Dragon turning about the port, first on the compliant ring and then on the stiffened one. The damping acts between the two vehicles rather than on the 80 kg ring, where it would be unstable at the 5 ms step. The values are sized for this model; none are published. Without it, Dragon swings on the ring until the hooks close.
- **Retraction and hard capture.** After soft capture settles, the attenuators stiffen over 10 s and the ring retracts at 6 mm/s, pulling the vehicles together. When the interfaces are within 6 mm axially and laterally and 0.6° in angle, the hooks close: JEOD attaches Dragon to the ISS (and the ring to Dragon) at the pose actually reached. From then on the stack is one rigid body.
- **Switches to flight software:** soft capture, ring contact and hard mate, as the `MechFlags` bits of `SIM_STATE`.
- **Cost.** The ring's petal and rim pairs (1,089 of them, most rejected by a bounding-sphere test) are evaluated only from 1 m before ring contact until retraction starts; the latches carry the interface after that. The hull pairs (24) are evaluated the whole run, so a collision anywhere on the modelled station is caught. After hard mate JEOD skips pairs inside the joined stack.

### 7.6 Truth (`RpodTruth`)
Port-to-port position and rate in the ISS port frame, attitude error to the docked attitude, Dragon's pose in LVLH, the ISS's attitude in LVLH, the Sun direction, altitude and mean motion. Used by the recorder, the viewer and the pass/fail tools. Never by flight software.

### 7.7 Building and running
`sim/build.sh` builds the sim against JEOD's **trickified** library (JEOD compiled once into a reusable library; a first build takes about 15 minutes, later ones under two). It forces a clean build whenever a model header changes, because Trick's generated attribute tables hold member offsets that an incremental build does not regenerate. Run with `cd sim/SIM_rpod && ./S_main_*.exe RUN_nominal/input.py`; environment switches: `RPOD_NO_CFS`, `RPOD_REALTIME`, `RPOD_STOP`, `RPOD_SEED`, `RPOD_VS_PORT` (see the input file header).

---

## 8. The sensors

`ChaserSensors` samples JEOD truth once per GNC cycle and **degrades it the way the real device would**. What matters is the error model (noise, bias, fields of view, exclusion angles, range limits, correlation in time), because that's what flight software actually has to cope with.

| Sensor | Model (truth → reading) | Error model | Limits |
|---|---|---|---|
| **Gyro** | Structural angular velocity relative to **inertial** space + bias + noise. Holding still in LVLH reads orbit rate | 1e-5 rad/s per sample; bias 0.2–0.4 °/h per axis | none |
| **Accelerometer** | Non-gravitational acceleration **at the IMU** (0.5 m from the CoM, so ω×(ω×r) and α×r show up), integrated over the cycle + bias·dt + noise | 1e-5 m/s per cycle; bias 1.5–3 µg per axis | gravity is not sensed; after hard mate it senses the stack |
| **Star tracker** | Inertial attitude q_I_B × a small rotation, from the first unblinded of two heads | 5e-5 rad across the boresight, 4e-4 rad about it | a head is blind with the Sun within 26° or the Earth's limb within 20° of its boresight |
| **LIDAR range/bearing** | Sensor → ISS port reflector, from both bodies' JEOD states → range, az, el + noise | 5 mm + 0.1 % of range; 0.5 mrad | 0.3–250 m, 35° half-angle |
| **LIDAR pose** | ISS port axes in the sensor frame × a small rotation | 3e-3 rad | inside 30 m |
| **Docking camera** | Direction (x/z, y/z) from the camera to each of 8 known features on the ISS port: four on a 0.6 m circle, four on a small centre target, one of them raised | 0.2 mrad; fixed per flight: mounting 0.05° and 2 mm, focal length 0.1 % | 25° half-angle, 50 m; blind with the Sun within 30° of its axis |
| **GPS** | Chaser CoM J2000 position and velocity + Gauss-Markov errors (τ 300 s): 3 m shared with the ISS receiver + 0.5 m own | velocity 0.02 m/s | none |
| **ISS broadcast** | The ISS's own GPS state (same error model) and attitude (0.02° Gauss-Markov, τ 600 s, + 0.002° white), at 1 Hz | | |
| **Mechanism switches** | `DockingMechanism` state | none | none |

**Independent noise streams.** Each device has its own seeded generator, so turning one sensor off doesn't change another's noise.

**The camera is the output of an image processor, not images.** Its values are assumptions, not a real camera's data. Not represented: pixels, exposure, blur, glare, darkness and floodlights, features hidden or confused with each other, lens distortion, processing delay.

**Fault injection.** `hw.sensors.imu_fail`, `st_fail`, `rps_fail`, `cam_fail`, `gps_fail` and `iss_link_fail` drop a device's valid bit.

**Two copies of the spec.** The sim's values (`Modified_data/hardware.py`) are the hardware spec sheet. NAV's table holds flight software's model of the same sensors, sometimes deliberately conservative: the star tracker is modelled isotropically at 2.5e-4 rad because flight software doesn't know which head is in use or about its weak roll axis.

---

## 9. Flight software (cFS)

### 9.1 App lineup

| App | Origin | Job |
|---|---|---|
| `sim_io` | this project | Device I/O: UDP ⇄ Software Bus, frame validation, link statistics. Config table: ports and host |
| `nav` | this project (phase 4) | Navigation: attitude MEKF + 9-state translation Kalman filter → `NAV_SOLUTION` |
| `gnc_app` | this project | Phase state machine, guidance, control law, monitors, abort manoeuvre |
| `rcs` | this project (phase 2) | Thruster allocation (NNLS) + pulse-width modulation → valve on-times |
| LC | NASA | Limit Checker: watchpoints + actionpoints = fault detection |
| SC | NASA | Stored Command: relative-time sequences (RTSs) = fault responses |
| DS | NASA | Data Storage: onboard flight-data recorder files |
| HS | NASA | Health & Safety: alerts if a flight app (or the lab I/O apps) stops running; watches for critical events |
| CS | NASA | Checksum: background CRC of every mission table, the cFE core and the apps' code |
| HK | NASA | Housekeeping: copies fields from many packets into one 1 Hz vehicle summary |
| MD | NASA | Memory Dwell: samples `GNC_APP_Data` internals by symbol name |
| MM | NASA | Memory Manager: ground peek and poke by symbol or address |
| CF | NASA | CFDP file transfer engine |
| FM | NASA | File Manager: directory listings, copies, deletes, free space |
| SCH_LAB | NASA sample | The background schedule: housekeeping requests, LC wall-clock sampling, HS/SC/MD wakeups, CS and CF cycles (**not** the control cycle) |
| CI_LAB / TO_LAB | NASA sample | Command uplink (UDP 1234) / telemetry downlink (UDP 2234) |

### 9.2 Message map (custom apps)

| MID | Message | Producer → consumers |
|---|---|---|
| 0x0897 | `SIM_IO_SIM_STATE` | sim_io → nav (cycle trigger), gnc_app (sticks, mechanism switches, link watchdog) |
| 0x08D1 | `NAV_SOLUTION` | nav → gnc_app (cycle trigger), LC, DS |
| 0x08A2 | `RCS_ACT_REQ` | gnc_app → rcs |
| 0x0898 | `SIM_IO_THRUSTER_CMD` | rcs → sim_io (to the sim), gnc_app (achieved impulse), DS |
| 0x0895 | `GNC_STATE` (per cycle) | gnc_app → TO_LAB, DS, LC |
| 0x0893 / 0x0896 / 0x0899 / 0x08D0 | HK (1 Hz) | gnc_app / sim_io / rcs / nav → TO_LAB, DS, LC, HK |
| 0x089C | `RPOD_SUMMARY` (1 Hz) | HK (copy table `hk_cpy_tbl.c`) → TO_LAB |
| 0x0891 | MD dwell packet (1 Hz) | MD (dwell table `md_dw01.c`) → TO_LAB |
| 0x1893 / 0x1896 / 0x1899 / 0x18D0 | ground commands | CI_LAB or SC → each app |

### 9.3 `sim_io`: the device-interface app
A child task blocks on the UDP socket, validates frames and publishes `SIM_STATE`. The main task forwards `THRUSTER_CMD` back to the sim. HK counts good frames, bad frames, bad CRCs, sequence gaps, restarts and stale answers.

### 9.4 `nav`: navigation
The estimation maths is in `nav_filter.c`, which has no cFE dependencies. `nav.c` is the cFS shell around it: Software Bus, table, events, telemetry.

```mermaid
flowchart TB
    IN["SIM_STATE<br/>gyro · Δv · star tracker · LIDAR (r, az, el) · LIDAR pose<br/>GPS · ISS broadcast"]
    LV["LVLH from the ISS broadcast<br/>(two-body propagated over its age)"]
    subgraph ATT["Inertial attitude MEKF (9 error states: δθ, gyro bias, ISS attitude error)"]
        AP["Propagate: (gyro − bias) · dt<br/>trapezoidal between samples"]
        AU1["Update: star tracker quaternion"]
        AU2["Update: LIDAR pose → implied body attitude"]
        AP --> AU1 --> AU2
    end
    subgraph TR["Translation KF (9 states: r, v in LVLH; accel bias)"]
        TP["Propagate: CW dynamics + (Δv − bias·dt) rotated to LVLH"]
        TU["Update: LIDAR fix → CoM position<br/>(attitude + mounting geometry)<br/>else docking camera, else relative GPS"]
        TP --> TU
    end
    OUT["Docking-frame outputs<br/>port position · port velocity v + ω×r · range · closing speed<br/>lateral offset · quaternion attitude error · σ's · validity bits"]
    IN --> LV
    IN --> ATT
    IN --> TR
    LV -- "LVLH, n, ISS attitude" --> ATT
    LV --> TR
    ATT -- attitude --> TR
    ATT --> OUT
    TR --> OUT
```

**LVLH from the ISS broadcast (SimLink v6).** The ISS sends its own navigated state vector and attitude at 1 Hz. NAV holds the latest one, propagates it two-body over its age (at most 30 s) and builds the LVLH frame from it: +Z nadir, +Y negative orbit normal, +X completing (≈ velocity). The same state gives the mean motion n and the LVLH angular velocity, and the broadcast attitude gives q_L_T. Without a fresh enough broadcast LVLH is unknown, and NAV declares itself invalid rather than guess.

**Attitude filter (multiplicative EKF).**
- *State:* the **inertial** attitude q_I_B is kept as a quaternion, with a 9-state error vector: small rotation δθ (body), gyro bias, and the error δc of the broadcast ISS attitude. The gyro and the star tracker are both inertial instruments, so they feed it directly.
- *Propagation:* the bias-corrected gyro, integrated trapezoidally between this cycle's and the previous cycle's sample.
- *Process noise:* gyro noise on the angle, random walk on the bias.
- *Updates:* the star tracker, and the LIDAR pose. The pose becomes an inertial body-attitude measurement through the broadcast ISS attitude, LVLH, and the port and sensor geometry.
- *ISS attitude error:* the station's broadcast attitude drifts by about 0.02° per axis over ten minutes, and everything relative to the port inherits it. The star tracker sees only δθ, while the LIDAR pose sees δθ and δc together, so the filter can tell them apart. δc is a first-order Gauss-Markov state, and the broadcast is corrected by the estimate before use. How far the LIDAR and the station's port are from their drawings looks the same as a broadcast error, so δc takes that up too: its σ of 0.11° per axis covers it from the start, and its 20,000 s time constant adds no more noise than the drift alone needs. The correction is limited to 0.5°, and reaching the limit raises NAV event 18: a LIDAR knocked out of line, or a bad broadcast.
- *Outputs:* attitude in LVLH, q_L_B = conj(q_I_L) ⊗ q_I_B, and the body rate **relative to LVLH** (bias-corrected gyro minus the LVLH rate), which is what holding an LVLH-fixed docking attitude needs.
- *Rejection:* every fix passes a chi-square gate (6σ). After 10 consecutive star-tracker rejections the filter re-initialises from the star tracker.
- *Validity:* attitude is **valid** while its 1σ ≤ 0.005 rad. If the star tracker drops out, the gyro (with estimated bias) carries it; a 60 s outage drifts only about 0.003°.

**Translation filter (9-state Kalman filter).**
- *State:* chaser centre-of-mass position and velocity relative to the ISS centre of mass in LVLH, plus the accelerometer bias in body axes.
- *Propagation:* the Clohessy-Wiltshire transition matrix (third-order series) in NASA LVLH axes, a_x = 2n·v_z, a_y = −n²·y, a_z = 3n²·z − 2n·v_x, with n from the ISS broadcast, plus the bias-corrected IMU Δv rotated into LVLH. The Δv is applied as a mid-interval impulse, so position moves by Δv·dt/2. The real motion (JEOD) also has J2, differential drag, third bodies and nonlinear terms; the process noise covers them.
- *Measurement:* each LIDAR (range, az, el) reading is turned into a CoM position:
  ```
  p_S = range · (cos el · sin az,  sin el,  cos el · cos az)          reflector in sensor frame
  p_B = RpsPos_B + q_B_S · p_S                                       reflector relative to CoM
  z   = q_L_T · TargetPortPos_T − q_L_B · p_B                         CoM relative to ISS CoM
  ```
- *Measurement covariance:* built from the exact Jacobian of p_S(range, az, el), so range noise lies along the true line of sight. An early version put it along the boresight, and the gate then rejected good fixes inside 1 m. It also adds the attitude uncertainty swinging the lever arm, and the ISS attitude-broadcast jitter swinging the 18 m port lever arm (without that term the filter rejected good fixes inside 3 m).
- *Docking camera:* on cycles without a usable LIDAR fix, the directions to at least 3 port features give the CoM position by weighted least squares (attitude is already known, so the problem is linear). The covariance comes from the same geometry plus an allowance for the camera's fixed errors (`CamBiasSigma_rad`), which averaging cannot remove. It passes the same 6σ gate, with its own rejection count, and restarts the filter only while the LIDAR reports nothing.
- *Relative GPS:* on cycles without a LIDAR or camera fix, chaser GPS minus the ISS broadcast, rotated to LVLH, is a coarse position update (σ 1 m; the errors the two receivers share cancel). It can also initialise the filter, though relative nav only becomes valid once the LIDAR or the camera has tightened it. The error that is left drifts over minutes (`RelGpsTau_s`), so NAV gives each reading only the weight that a drifting error deserves; taken as fresh noise every cycle, a few seconds of readings would look good to centimetres. Relative nav also ends when the last LIDAR or camera fix used is older than `PreciseFixMaxAge_s` (30 s): a short loss of both is ridden out, a lasting one leads to ABORT.
- *Rejection and recovery:* the same 6σ gate. After **10 consecutive rejections** (for example after a scenario reset teleports the chaser) the filter trusts the sensor and re-initialises.
- *Validity:* relative nav is **valid** while position σ ≤ 0.5 m and velocity σ ≤ 5 mm/s.

**Outputs, in the docking frame D.** Chaser-port position, **port point velocity** (v + ω×r, which matters because the port is 3.9 m from the CoM), range, closing speed, lateral offset, and the **quaternion attitude error** to the docking attitude. Also the measured Δv, σ's, consecutive LIDAR rejections, and the docking-frame quaternion so GNC can rotate its commands.

**Accuracy against truth** (closed loop against the Trick/JEOD world, docking-port position in the docking frame): within 0.4 cm on every axis inside 2 m, growing with range to 5.3 cm worst at the 25 m start (20-seed Monte Carlo; requirement FSW-NAV-009 is 1 cm + 0.3 % of range); attitude within 0.046° from a minute after the first LIDAR pose, against a limit of 0.1°. Truth is the port as the drawings show it: against the port as built, attitude is up to 0.26° off, which no sensor can see ([VV_REPORT.md F-13](VV_REPORT.md#f-13-build-errors-that-navigation-cannot-see)). `tools/nav_accuracy.py` measures it from a run's flight recorder and truth log.

### 9.5 `gnc_app`: guidance, navigation-use and control

#### Phases
```mermaid
stateDiagram-v2
    [*] --> IDLE: boot (guidance inhibited)
    IDLE --> CORRECT: GO
    CORRECT --> APPROACH: on axis (< 5 cm), still,<br/>NAV valid, 15 cycles
    APPROACH --> CORRECT: drifts out of 90 % of the cone<br/>or attitude > 6°
    APPROACH --> HOLD: hold point 0 (220 m) / 1 (20 m) / 2 (3 m)<br/>or ground / FDIR HOLD
    HOLD --> CORRECT: GO
    APPROACH --> DOCKED: soft-capture switch
    CORRECT --> DEPART: ABORT
    APPROACH --> DEPART: ABORT
    HOLD --> DEPART: ABORT
    DEPART --> IDLE: retreat done +<br/>free drift passively safe
    IDLE --> CORRECT: GO (after abort)
    IDLE --> HOLD: HOLD (thrust inhibited<br/>until GO if ABORT is latched)
    DOCKED --> UNDOCK: UNDOCK_ARM, UNDOCK
    UNDOCK --> IDLE: 20 m out, burn done,<br/>drift passively safe
    UNDOCK --> DEPART: ABORT once released
    note right of DEPART: GO and HOLD are refused<br/>until the manoeuvre ends
    note left of IDLE: any undocked phase → MANUAL<br/>on a stick deflection; GO → CORRECT
```

| Phase | What GNC does |
|---|---|
| **IDLE** | Nothing fires. Boot state, and after an abort manoeuvre. |
| **CORRECT** | Holds range (axial station-keep), drives the port onto the docking axis. |
| **APPROACH** | Closes along the axis, holding the centreline. Speed = clamp(0.02 × range, 0.10, cap); cap 0.30 m/s before hold point 1, 0.10 after; never above 90 % of the approach envelope. |
| **HOLD** | Station-keeps at the range where it stopped (position + velocity feedback). Released by GO. Commanded while the ABORT latch is set (after an abort, or at boot), HOLD is recorded but nothing fires until GO. Commanded without a usable relative solution, the hold range is captured when NAV becomes valid, and the vehicle only damps its velocity until then. |
| **MANUAL** | Crew flies: translation stick = acceleration command; rotation stick = rate command with **rate hold** (released stick → damps to zero). |
| **DEPART** | Abort: collision-avoidance manoeuvre (below). |
| **UNDOCK** | Opens the hooks, backs away and burns onto a safe drift (below). |
| **DOCKED** | Soft capture sensed. Nothing fires; the mechanism retracts and hard-mates on its own. |

If NAV's relative solution isn't valid (still converging, or LIDAR lost long enough), GNC **coasts in translation**. It holds the phase, the gates wait, and attitude control continues on the star tracker and gyro alone.

#### Control law (per cycle, output = impulse)
GNC asks for an **impulse**, P = m·Δv and L = I·Δω, in body axes. Which thrusters fire is `rcs`'s job.

Translation is worked out in the **docking frame** and rotated to body axes with NAV's attitude:

| Channel | Law |
|---|---|
| Axial (D Z) | Δv = v_target − closing speed (targets per phase above) |
| Lateral (D X, Y) | v_target = clamp(−Kp·offset, ±0.05 m/s); Δv = error beyond a deadband. Kp 0.02 / deadband 0.35 mm/s in CORRECT, Kp 0.03 / deadband 1 mm/s in APPROACH. Velocity is the **port** point velocity. |
| CW feed-forward | The per-cycle gravity-gradient and Coriolis correction (~1e-5 m/s) is **accumulated** per axis and released at one minimum impulse bit (0.7 mm/s), outside any deadband. |
| Attitude (per axis) | **Phase-plane**: beyond the angle deadband (1°, ×0.5 in APPROACH, ×2 in CORRECT), target rate = min(Kp·e, √(2·α·e), 0.02 rad/s) toward zero, where α = 0.01 rad/s² is the planned braking deceleration. Rate errors under 0.0004 rad/s are left alone. Inside the deadband, only drifts faster than 0.003 rad/s are corrected. |

The √(2αe) term is the braking curve: the fastest rate from which the vehicle can still stop on target. That removes overshoot. The deadbands set the size of the classic RCS limit cycle, so it isn't left to chatter on the minimum impulse bit.

#### Monitors (GNC measures; LC decides)
- **Actuator health.** It compares the axial impulse RCS actually commanded last cycle with the Δv the **accelerometer** measured. Under 50 % for several cycles builds `UnderDeliveryStreak`.
- **Approach envelope.** A table of maximum closing speed against range: 0.36 m/s beyond 20 m, tapering to 0.15 m/s inside 10 m. Exceeding it in APPROACH or HOLD builds `OverspeedStreak`.
- **Corridor.** Inside 20 m, being outside the 15° approach cone builds `CorridorStreak`.
- **Attitude.** An error above 12° on any axis builds `AttLossStreak`, in CORRECT, APPROACH and HOLD. Flights start up to 24° off, so it counts only once the attitude has settled within 6° since GO. A turn rate above 2.5°/s counts from the start; no healthy flight turns faster than 1.2°/s.
- **Propellant.** RCS adds up what the commanded on-times would burn. More than 9 kg in 60 s raises an event and nothing else: high use says something is wrong, not what to do about it.

#### Hold points
APPROACH stops in HOLD and waits for GO at 20 m and 3 m, and on a long approach at 220 m first. Each point stops Dragon once.

- **Hold point 0 (220 m)** counts only if the approach starts outside it. GNC decides that once, on the first cycle with valid relative navigation after boot or after ABORT and GO, so a start from 25 m flies exactly as if it did not exist.
- **On the docking axis, not the V-bar.** The station flies pitched -3.5° and yawed -2°, so at 220 m the docking axis is about 13 m below the V-bar and 8 m to port of it. Guidance holds on the axis.
- **LIDAR limits.** It measures range and direction to 250 m but the port's attitude only within 30 m. Beyond that NAV has only the station's broadcast attitude for the direction of the docking axis, good to several centimetres at 220 m.

#### Undocking (UNDOCK)
Two commands: `UNDOCK_ARM`, accepted only at hard mate, then `UNDOCK` within 30 s. HOLD, GO or ABORT cancels the arming. The steps go out in HK as `UndockStep`:

| Step | What happens | Ends |
|---|---|---|
| Releasing | GNC asks for the hooks to open (`MechCmd`, through RCS and SIM_IO). No thrust. | Both switches clear; after 60 s it gives up and is back in DOCKED |
| Coasting | The springs carry Dragon off at 0.05 m/s. No thrust, attitude control included. | 10 s, about 0.5 m |
| Backing | Axial, lateral and attitude control; opening speed 0.05 m/s at the port, rising to 0.15 m/s | 20 m |
| Burn | As the abort manoeuvre: 0.10 m/s, then on until the drift is passively safe | Then IDLE, latch set |

- **Nothing fires while attached.** `ComputeControl` returns zero whenever the capture or hard-mate switch is set, whatever the phase.
- **ABORT** before release withdraws the request and stays docked; after it, DEPART, even inside the 10 s. If the hooks let go after an undocking was given up, GNC retreats: it never drifts in DOCKED.
- **Navigation.** NAV restarts its translation filter as the capture switch clears, because docked it had no LIDAR, and with the camera off only relative GPS. The LIDAR is back at 0.3 m, about 6 s later. Without relative navigation for 30 s, GNC starts DEPART; once it has been usable, LC's 10 s rule (AP 2) is quicker. The corridor and attitude monitors count from the Backing step on.
- **GO is refused** from UNDOCK on: the ring is retracted, so there is no second docking.

#### The abort manoeuvre (DEPART) and passive safety
Real proximity operations never "just stop" near a station. A chaser coasting at 0.1 m/s, or merely drifting under orbital mechanics, can still hit it. Before phase 5, ABORT did exactly that: it cut thrust. The Monte Carlo showed **32 % of aborts hit the station**.

Now ABORT, whether from the ground or from fault protection, starts **DEPART**:

```mermaid
flowchart LR
    A["ABORT"] --> B["Retreat along −Z of the docking frame<br/>(straight back along body −Z if attitude is unknown)<br/>attitude held"]
    B --> N{"NAV relative<br/>solution valid?"}
    N -- yes --> C{"≥ 0.10 m/s delivered?<br/>(IMU-measured)"}
    C -- no --> B
    C -- yes --> D{"Free drift passively safe?<br/>closest approach ≥ 10 m<br/>from 120 s to 1 orbit"}
    D -- no --> E["Keep stepping 0.02 m/s<br/>(cap 0.30 m/s)"] --> D
    D -- yes --> F["IDLE: coast<br/>GO required to resume"]
    N -- "no: safety can't be checked" --> M["Retreat the full 0.30 m/s<br/>(IMU-measured, or RCS achieved<br/>impulse if the IMU is out)"] --> F
```

**Passive safety check.** Every cycle, GNC propagates NAV's centre-of-mass state with the **closed-form Clohessy-Wiltshire (Hill) solution** (in NASA LVLH axes, at the mean motion NAV derives from the ISS broadcast; GNC falls back to its nominal 0.00113 rad/s when LVLH is invalid or the value is outside a LEO band), assuming every thruster stops now and attitude is held. It finds the closest the chaser port would come to the ISS port over the next orbit, and publishes that as `DriftSafeRange_m` (shown on the console's FDIR panel). A posigrade retreat from +V-bar rises and drifts behind the station, so a 0.1 m/s retreat is typically safe by tens of metres.

**When navigation is lost** (the usual reason for a fault-protection abort), the passive-safety check is impossible, so DEPART takes the conservative branch and delivers the full 0.30 m/s. Flying against JEOD showed why: with the IMU failed at 7 m, the old 0.10 m/s retreat only cancelled the 0.10 m/s approach, and orbital motion then carried Dragon past PMA-2 with 0.53 m to spare. With the full retreat the range grows steadily (27 m → 157 m over the next 11 minutes).

### 9.6 `rcs`: actuator management
GNC's impulse request becomes valve on-times in two steps:

1. **Allocation: non-negative least squares** (Lawson–Hanson, with a small Tikhonov term) over the enabled thrusters in the table. It solves B·J = [P; L] with J ≥ 0, because thrusters only push. When the request is outside what the thrusters can produce, it returns the closest achievable impulse.
2. **Pulse-width modulation.** On-time = J / 400 N. If any pulse would exceed **0.19 s**, the whole solution is scaled down, which preserves direction. Pulses shorter than the **20 ms minimum impulse bit** round up if they're at least half of it and are dropped otherwise.

`rcs` publishes the on-times plus the **achieved** impulse, so GNC's health check compares against what was really commanded.

### 9.7 Spacecraft services (NASA apps)
The four mission apps fly the vehicle; NASA's standard apps do what every cFS spacecraft also needs. Each is configured by a mission table in `fsw/rpod_defs`, not by changes to NASA's code.

| App | What it does here | Configured in |
|---|---|---|
| **LC / SC** | Fault protection (§10) | `lc_def_wdt.c`, `lc_def_adt.c`, `sc_rts001.c`–`sc_rts004.c` |
| **DS** | Flight recorder (§11.4) | `ds_file_tbl.c`, `ds_filter_tbl.c` |
| **HS** | Watches the four mission apps, LC, SC, DS and the SCH_LAB, TO_LAB and CI_LAB I/O apps; raises an event if one stops counting | `hs_amt.c` |
| **CS** | Background CRC of the 20 tables that define the vehicle's behaviour (every mission-app table and the LC, SC, HS, DS, CF, FM, HK, SCH_LAB and TO_LAB tables), worked through a slice at a time on a 2 Hz background cycle. A miscompare raises an event and trips LC AP 6 (§10) | `cs_tablestbl.c` |
| **HK** | Builds `RPOD_SUMMARY` (0x089C), a 104-byte, 1 Hz packet of the numbers a flight controller watches: phase, range, closing speed, lateral offset, NAV status and sigmas, link health, LC results, HS enables, CS and DS counters. One packet instead of ten for a thin downlink | `hk_cpy_tbl.c` (layout in `fsw/rpod_defs/inc/rpod_summary_tlm.h`, offsets checked at compile time) |
| **MD** | Samples 16 `GNC_APP_Data` internals by symbol name at 1 Hz (phase, latches, hold-point arming, `HoldRange_m`, under-delivery streak, the mean motion NAV supplied, …): state that no telemetry packet carries. RTS 1 loads and activates the dwell table at boot | `md_dw01.c` |
| **MM** | Ground peek, poke and dump of memory, by address or by symbol (the PSP's RAM-direct mode is enabled for it). `tools/mm.py` is the ground front end; `tools/table_integrity_check.py` uses it to corrupt a live table on purpose | — |
| **CF** | The CFDP file-transfer engine, ticked at 10 Hz. Downlinks the flight-recorder files to the ground as class 1 (unacknowledged) transfers, keeping the onboard copy; `tools/cfdp_get.py` is the receiving entity | NASA's default configuration table (spacecraft entity 25, ground 23) |
| **FM** | File management: directory listings, file information, copy, move, delete, free space. `tools/fm.py` lists `/cf` and reports on a file | NASA's default monitor table |

`ground/mission_db.py` decodes `RPOD_SUMMARY` and the MD dwell packet and holds the MM, FM, CF, CS and TBL command layouts the ground tools use; `tests/ground/test_fsw_parity.py` checks all of them against the C headers. The tools share one command-and-telemetry link, `ground/cfs_link.py`, and the CFDP receiver is `ground/cfdp.py`.

---

## 10. Fault protection

```mermaid
flowchart LR
    subgraph MEAS["Measure (flight apps)"]
        M0["GNC HK: TlmStaleSec"]
        M1["GNC STATE: UnderDeliveryStreak"]
        M2["GNC STATE: NavLostStreak"]
        M3["NAV SOLUTION: ConsecRpsRejects"]
        M4["GNC STATE: OverspeedStreak"]
        M5["GNC STATE: CorridorStreak"]
        M7["GNC STATE: AttLossStreak"]
        M6["CS HK: TablesCSErrCounter"]
    end
    subgraph DECIDE["Decide (LC watchpoints → actionpoints)"]
        A0["AP0 link loss"]
        A1["AP1 under-delivery"]
        A2["AP2 NAV lost"]
        A3["AP3 LIDAR rejects"]
        A4["AP4 overspeed"]
        A5["AP5 out of corridor"]
        A7["AP7 attitude lost"]
        A6["AP6 table checksum<br/>(monitor only)"]
    end
    subgraph ACT["Act (SC stored sequences)"]
        R2["RTS 2 → GNC ABORT<br/>(retreat manoeuvre)"]
        R3["RTS 3 → GNC HOLD"]
    end
    M0 --> A0 --> R2
    M1 --> A1 --> R3
    M2 --> A2 --> R2
    M3 --> A3 --> R3
    M4 --> A4 --> R3
    M5 --> A5 --> R2
    M7 --> A7 --> R2
    M6 --> A6 -. event to the ground .-> GROUNDALERT["ALERT"]
```

| AP | Fault | Trips when | Response |
|---|---|---|---|
| 0 | Sim link loss | No `SIM_STATE` for ≥ 2 s, not docked, not already aborted (sampled at 1 Hz wall clock, ~4 s end to end) | ABORT |
| 1 | Axial thruster under-delivery | Accelerometer sees < 50 % of the predicted Δv for 3 cycles, in APPROACH | HOLD |
| 2 | Relative navigation lost | NAV relative solution invalid for 10 cycles in APPROACH, or 50 in CORRECT/HOLD, after it was valid (a filter restart after a LIDAR jump takes about 20). A LIDAR and camera that both stay silent get here after 30 s | ABORT |
| 3 | LIDAR disagreement | ≥ 5 LIDAR fixes rejected in a row, in APPROACH | HOLD |
| 4 | Approach overspeed | Above the closing-speed envelope for 5 cycles (APPROACH/HOLD) | HOLD |
| 5 | Out of the corridor | Outside the cone inside 20 m for 5 cycles | ABORT |
| 6 | Table corrupted | CS reports a checksummed table no longer matches its reference (sampled at 1 Hz wall clock) | none: monitor only, alerts the ground |
| 7 | Attitude control lost | Attitude error above 12° for 5 cycles, once settled, or turning faster than 2.5°/s (CORRECT/APPROACH/HOLD) | ABORT |

AP6 stays PASSIVE by design. CS checksums the 20 tables that define the vehicle's behaviour (`fsw/rpod_defs/tables/cs_tablestbl.c`) in the background; a miscompare has no single safe automatic response, so LC reports it and the ground decides. `tools/table_integrity_check.py` flips one byte of a live table with MM and checks the whole chain.

**Two sampling rate groups.**
- AP0 and AP6 are sampled by SCH_LAB at 1 Hz of wall-clock time: AP0 because it must work while the simulation is silent, AP6 because CS runs in the background.
- APs 1–5 and 7 are sampled by `gnc_app` at the end of every lock-step cycle, so their persistence counts **simulation cycles**.

**Re-arming.**
- **RTS 1** runs at boot: it turns LC on and enables RTS 2–4.
- After a response fires, its actionpoint goes PASSIVE, so a persisting fault doesn't re-trigger every cycle. **RTS 4** (`gnc_cmd.py rearm`) sets them all ACTIVE again, then returns AP 6 to PASSIVE.
- The RTS numbers and the AP numbers live in one header, `fsw/rpod_defs/cpu1/tables/dock_fdir.h`, which the LC and SC tables include and the ground parity tests read.
- **HS** separately raises an event if any mission app stops running.

---

## 11. Ground segment

Everything on the ground decodes through one **mission database**, `ground/mission_db.py`: message IDs, packet formats, the command dictionary (with each command's hazard class and expected verification event), phase names, event IDs and limits. The console, the command line, the test drivers and the recorder decoder all import it, and `tests/ground/test_fsw_parity.py` checks it against the flight-software headers and tables, so the ground cannot drift from the flight software unnoticed.

### 11.1 Ground console (`ground/console_server.py`, http://localhost:8080)
A Python server (standard library only) receives TO_LAB telemetry (UDP 2234), decodes it and streams it to the browser page (`ground/web/console/`) over server-sent events. It is the one web server of a flight:

| Route | Serves |
|---|---|
| `/`, `/events`, `/state`, `/defs.json` | the console page, its event stream, a snapshot and the mission database |
| `/viewer/…` | the 3D view (§11.3); `?embed=1` is the form the console page frames |
| `/montecarlo/…` | the Monte Carlo dashboard: the handlers of `tools/mc_dashboard.py`, which also serves it alone on port 8090. Reads `run_logs/` only |
| `GET /scenarios`, `POST /scenario` | the scenario list and the request to `run.sh` to restart with one |
| `POST /cmd`, `POST /viewer/hc` | commands to CI_LAB, hand controllers to the sim |
| `POST /viewer/thrusters` | one thruster's health (`{"thruster": 4, "percent": 70}`), or `{"restore": true}`, to the sim. Bad values are refused, and unlike the sticks there is no timeout |

A POST is accepted only as same-origin JSON, a server bound to this machine answers only to its own names, and every response forbids framing by other sites. After a scenario request the server reports `restart` in the console state until the new flight's first GNC STATE packet, recognised by sim time going back or by the silence a flight software restart leaves (`scenarios.Restart`), so old values are never shown as live.

Panels:

| Panel | Shows |
|---|---|
| **Approach** | Phase, range, closing speed, lateral offset, corridor used, attitude errors (all from NAV, i.e. what flight software believes), GNC flags |
| **Attitude, Position & Velocity** | Strip charts of the approach |
| **Link & Commanding** | Telemetry staleness, SIM_STATE and cycle counts, command counters |
| **FDIR** | LC state, each actionpoint ARMED/FIRED and PASS/FAIL (AP 6 shown as a monitor), the under-delivery / overspeed / corridor streaks, the predicted free-drift closest approach, abort retreat Δv |
| **Navigation** | Relative nav and LVLH validity, attitude source, position / velocity / attitude σ, last innovation, LIDAR accept and reject counts, gyro and accelerometer bias estimates |
| **Thrusters & Sim Link** | RCS requests and saturation, SimLink frame counters |
| **Onboard Services** | SC sequences enabled and running, HS apps alive and CPU load, DS recorder state and counts |
| Scenario | The scenario being flown; the list, and a confirmed restart with another |
| Thruster failures | Each Draco's health as the simulation reports it, and, once unlocked, a slider and a Kill button for T04–T15 (`thrusters.js`) |
| 3D view | The viewer (§11.3) in a same-origin frame that can be sized, moved or removed |
| Events | The cFS event log |
| Commands | GO / HOLD / ABORT / NOOP / RESET / FDIR re-arm / TLM enable buttons, with keys G H A N R F T. Each command is verified: the console waits for the matching event or counter change and marks it accepted, rejected or unverified |

Click any tile for what it means, which packet it comes from and what its colours mean. `--demo` replays scripted telemetry with no cFS or sim. The console also writes every STATE packet to `run_logs/gnc_state_<time>.csv`.

> The console sends the "start telemetry" command to TO_LAB once, at startup. If you start it before cFS, press `T`.

### 11.2 Commands (`ground/gnc_cmd.py`)
`noop`, `reset`, `go`, `hold`, `abort`, `rearm` (re-arm fault protection), `trace-on` / `trace-off` (per-cycle GNC debug line), `nav-reset` (re-initialise NAV's translation filter), `tlm-enable`. `--list` prints the whole command dictionary.

### 11.3 The 3D viewer (`ground/viewer/`, http://localhost:8080/viewer/)
Inside the console page it leaves out the navigation links and the flight-software column, opens no telemetry stream of its own, and takes no hand-controller keys until the operator presses **Take hand controls**; until then letter keys are passed to the console's shortcuts (`ground/viewer/keys.js`, [OPERATIONS.md](OPERATIONS.md#the-console-page)).

A three.js page with no build step and no physics: it draws what the simulation says is true. `ground/viewer_bridge.py` (inside the ground console) subscribes to the Trick variable server on port 7777 and streams truth at 20 Hz on its own server-sent-event channel; the page also reads the console's telemetry stream, so its HUD puts **simulation truth beside flight software's belief**.

| Feature | Detail |
|---|---|
| World frame | ISS LVLH; vehicle poses arrive as structural-origin positions and q_L_body quaternions |
| Vehicles | Dragon, built in code (`crew_dragon.js`): its forward Draco nozzles, port, soft-capture ring, petals and latches are placed from the sim's geometry, and the ring, its six actuators and the latches move with the simulated mechanism. `surface_paint.js` paints its textures at start-up. The ISS is NASA's, in two meshopt GLBs built by `tools/build_station.mjs`: `iss.glb`, the US pressurized segment, with small parts thinned except within 3 m of the docking port, and `iss_outer.glb`, the truss, solar arrays, radiators, Russian segment, robot arm and payloads. The second is scenery: it shades the scene, but the sim has no hulls for it (`?station=modules` leaves it out). `solar_arrays.js` turns its solar arrays' alpha and beta joints to the sim's Sun. As for the first, it comes uniformly grey, so `iss_materials.js` gives each of its per-module materials a finish and, for 17 of the 21, NASA's own colour texture (`assets/iss/`); the rest keep a flat colour with a faint panel tint. A plume per Draco valve, at the drawn nozzle, is a soft flickering glow whose length and brightness follow its thrust level, drawn brighter than real exhaust, and short pulses more so, to be seen, and fading out over a moment (`plumes.js`). Weak and dead thrusters are marked at the nozzle with a triangle and percentage or a cross (`thruster_marks.js`) |
| Scene | Approach corridor, Earth below at the right altitude, real Sun direction with eclipse, shadows on both vehicles, and reflections of Earth and space |
| Earth | Drawn in the shader by `earth.js`: land and sea colours from NASA's Blue Marble (`assets/earth.jpg`), with generated fine detail, a cloud layer, sun glint, the day/night terminator under the sim's Sun, night-side lights and the atmosphere limb. The station is over the right place: `viewer_bridge.py` turns the sim's orbit and clock into `ground_q`, the LVLH-to-Earth-fixed rotation (precession and mean sidereal time; 0.2 km from JEOD's). Clouds and city lights are invented. Until the map has loaded, or with `?earth=generated`, land and sea are generated too |
| Cameras | chase, Dragon's docking camera, ISS port camera, wide, free orbit (keys 1–5) |
| Sticks | WASD/RF translate, arrows + Q/E rotate: sent to the sim, which passes them to cFS in `SIM_STATE` |
| Debug (`G`) | The contact geometry the sim actually uses (petals, rims, hull capsules) |
| Manual docking score | A live aid while the crew flies and a scorecard at first contact (`score.js` judges, `score_panel.js` draws; [OPERATIONS.md](OPERATIONS.md#manual-docking-score)). It uses the contact conditions the mechanism latches and the last frame before them, and the limits of `tools/mc_verify.py`, served as `/viewer/limits.json`. Nothing goes back to the sim or flight software. Live view only |

The vehicle geometry it draws comes from the sim's own `geometry.py` (`/viewer/geometry.json`), so the two cannot disagree. The ISS model's alignment is in `ground/viewer/model_align.js`. `tests/viewer/crew_dragon.test.mjs` checks the Dragon model against the sim's geometry, and `tests/viewer/scene.test.mjs` checks the Earth's noise and ground track, the plumes, the thruster marks and the ISS material names; `tests/viewer/score.test.mjs` checks the manual docking score.

### 11.4 Flight data recorder and file downlink
DS writes `/cf/fdr_gnc<seq>.dat` (GNC STATE, NAV solution, valve commands, all housekeeping) and `/cf/fdr_evs<seq>.dat` (every event) next to `core-cpu1`. They come to the ground the way a spacecraft's would: `tools/fm.py ls` lists them with FM, and `tools/cfdp_get.py --close-ds --fdr` has DS close them and CF send each one over the telemetry link as a CFDP class 1 transfer; the ground reassembles each file and checks it against the sender's size and modular checksum. `tools/fdr_decode.py` turns them into CSVs (`.gnc_state.csv`, `.nav_solution.csv`, `.thruster_cmd.csv`, `.nav_hk.csv`, …) and an events text file.

### 11.5 Diagnostics
`tools/mm.py` reads flight-software memory through MM by symbol name: `lookup GNC_APP_Data`, `peek GNC_APP_Data+0x10`, `dump NAV_Data 64`, and, with `--confirm`, `poke`.

---

## 12. Configuration tables

| Table | File | Holds |
|---|---|---|
| `GNC_APP.ParamTbl` | `fsw/apps/gnc_app/fsw/tables/gnc_param_tbl.c` | Mass and inertia; approach speeds and hold points; lateral and attitude gains and deadbands; phase-plane deceleration; CW accumulator release; approach envelope and corridor; abort Δv and passive-safety criteria; `LatVelAtPort` (port vs CoM velocity) |
| `NAV.CfgTbl` | `fsw/apps/nav/fsw/tables/nav_cfg_tbl.c` | Chaser port and LIDAR mounting; ISS port pose (relative to the ISS CoM) and docked roll index; ISS-broadcast age limit and attitude jitter; relative-GPS noise; sensor noise models; process noise; bias models; gates; validity limits |
| `RCS.ThrTbl` | `fsw/apps/rcs/fsw/tables/rcs_thr_tbl.c` | 16 thruster positions, directions (right-handed body frame), enables; thrust; min/max on-time |
| `SIM_IO.CfgTbl` | `fsw/apps/sim_io/fsw/tables/sim_io_cfg_tbl.c` | UDP ports and destination host |
| LC / SC / DS / HS / HK / MD | `fsw/rpod_defs/cpu1/tables/` | Watchpoints and actionpoints, RTS 1–4, recorder files and filters, app monitor, summary copy table, dwell table; `dock_fdir.h` numbers the APs and RTSs |
| CS / TO_LAB / SCH_LAB | `fsw/rpod_defs/tables/` | Checksummed-table list, downlink subscriptions, the background schedule |

Mission tables in `fsw/rpod_defs` replace the NASA apps' example tables by name at build time (`fsw/rpod_defs/cpu1/install_custom.cmake`), so the NASA submodules stay unmodified.

Every custom table has a load-time **validator**. An image that fails it (a non-unit quaternion, a negative sigma, a profile with ranges out of order, and so on) is rejected with an event, and the last good table stays active.

---

## 13. Testing

Every check below verifies requirements in [REQUIREMENTS.md](REQUIREMENTS.md). Each carries a `Verifies:` tag, and [VERIFICATION_MATRIX.md](VERIFICATION_MATRIX.md) is built from those tags. [VV_REPORT.md](VV_REPORT.md) weighs the evidence. Testing happens in layers, from fast and narrow to slow and complete:

```mermaid
flowchart BT
    L0["⓪ World-model checks<br/>dynamics vs closed form, momentum, sensor statistics"]
    L1["① Compile gates and unit tests<br/>-std=c99 -pedantic -Wall -Werror · _Static_assert layouts<br/>sim compiles the cFS ICD header itself<br/>UT-Assert tests of every mission app"]
    L2["② SimLink smoke test + table integrity<br/>real cFS (all apps, LC/SC/CS/MM) + Python world stand-in, 19 steps, ~4 min"]
    L3["③ Closed loop<br/>real cFS + full Trick/JEOD world + stand-in operator, ~1 min per docking"]
    L4["④ Monte Carlo<br/>closed loop × N dispersed seeds, JSON verdict per case,<br/>compared statistically against a baseline"]
    L5["⑤ Flight test<br/>run.sh + viewer + console, by hand"]
    L0 --> L1 --> L2 --> L3 --> L4 --> L5
```

### 13.0 World-model checks: `tools/check_world.py`
Runs `RUN_checks`, the Trick/JEOD world for 10 minutes with no flight software and Dragon spinning with its external torques off, then checks the physics and the sensors against independent expectations:

| Check | Expectation | Result |
|---|---|---|
| Free drift | closed-form Clohessy-Wiltshire from the same initial state | 0.37 m difference over 600 s (J2, ISS drag, eccentricity), threshold 0.5 m |
| Angular momentum of the Dragon + ring pair | changes only by the gravity-gradient torque across the ring's offset, integrated from the recorded positions | 5e-4 N·m·s unexplained of 966 N·m·s (5e-7) |
| Gyro, accelerometer | bias within 4 standard errors of spec, noise within 10 % | all axes pass |
| Star tracker | roll / cross-boresight noise within 15 % | 3.99e-4 / 5.07e-5 rad |
| LIDAR | range noise (normalized) and az / el noise within 10 % | pass |
| GPS | error size consistent with the correlated model | 4.8 m rms (3D) |

The momentum check earned its keep: it showed that giving the ring a coarser gravity field than Dragon (a speed shortcut) put a spurious ~5e-3 N·m torque on the vehicle, so every body now uses the same field.

### 13.1 Compile gates, static analysis and unit tests
The cFS build uses `-std=c99 -pedantic -Wall -Werror`, so any warning fails the build. Every interface struct has size asserts, and the Trick sim compiles the cFS SimLink header (the v6 GPS and ISS blocks also have offset asserts), so a mismatched layout can't build on either side. Mission tables that copy fields by offset (HK, MD, LC) are checked with `CompileTimeAssert`s on the structures they name. cppcheck and CodeQL run over the mission apps and tables in CI.

Each mission app has NASA UT-Assert unit tests in `fsw/apps/<app>/unit-test/`: 464 tests over the four apps, with 97–100 % line coverage. They drive the apps through their public entry points with cFE and OSAL stubbed, using the real flight tables as fixtures. They run with NASA's own tests (`make -C fsw unit-test`, 195 test programs), and [VV_REPORT.md §5.4](VV_REPORT.md#54-flight-software-unit-tests) lists the defects they found.

### 13.2 SimLink smoke test: `tools/simlink_smoke.py`
Runs against the **real cFS executable**: all apps, LC, SC and the real table files. A small Python world stands in for Trick, speaking SimLink v9: the ISS on a circular orbit (so the star tracker, gyro, GPS and ISS broadcast are all consistent), Dragon held at the docking attitude on the approach axis, CW gravity in NASA LVLH, thruster Δv from the RCS table directions. It can freeze the thrusters, kill the IMU or teleport the chaser on demand. Fast and deterministic, it's the first check after any flight-software change.

| # | Scenario | Expected |
|---|---|---|
| 1 | Boot, NAV converging | IDLE, valves closed |
| 2 | Crew translation stick +Z | MANUAL, approach group T04–T07 only |
| 3 | Sticks released | MANUAL, valves closed |
| 4 | GO while drifting in | CORRECT, braking pulses |
| 5 | ABORT | DEPART on the brake group, then IDLE once passively safe |
| 6 | Corrupt frame | Dropped, never answered |
| 7 | Link silent 5 s | LC AP0 → RTS 2 → retreat |
| 8 | Re-arm, silent again | Aborts again (re-arm worked) |
| 9 | Thrusters dead on approach | LC AP1 → RTS 3 → HOLD |
| 10 | IMU dead on approach | LC AP2 → ABORT; open-loop retreat completes |
| 11 | LIDAR jump on approach | LC AP3 → HOLD |
| 12 | Closing at 0.45 m/s, thrusters dead | LC AP4 → HOLD |
| 13 | 6 m off-axis at 15 m | LC AP5 → ABORT |
| 14 | HOLD after the abort, drifting in | HOLD recorded, valves closed until GO |
| 15 | Rolling at 2°/s, thrusters dead | LC AP7 → ABORT |
| 16 | GO while rolling; roll stopped; rolling at 3°/s | Refused; accepted; ABORT on the turn rate alone |
| 17 | T08 out of use during the retreat, then T13 | T08 stays closed; T13 refused |
| 17b | T09's isolation valve closed by command, then opened | `IsolMask` follows; T09 gets no on-time while closed |
| 18 | LIDAR dies in APPROACH; 38 s later the camera too | Approach goes on with the camera; then LC AP2 → ABORT |
| 19 | Docked: UNDOCK alone, then ARM and UNDOCK; hooks open | Refused; hooks asked for; no thrust for 10 s, backs away, burns, IDLE; GO refused |

```bash
scripts/cfs-dev.sh bash -c 'make && cd build/exe/cpu1 && exec ./core-cpu1'   # in one terminal
python3 tools/simlink_smoke.py                                              # in another
python3 tools/table_integrity_check.py                                      # CS → LC chain, below
```

**Table integrity** (`tools/table_integrity_check.py`) checks the CS → LC chain against the same running cFS: it asks cFE TBL where `GNC_APP.ParamTbl` lives, has MM flip one byte of it, and expects CS to report the miscompare, LC AP 6 to go from PASS to FAIL and CS's error counter to rise; then it restores the byte.

### 13.3 Closed loop: `tools/closed_loop.sh`
Starts cFS in Docker and the full Trick/JEOD sim, with `tools/auto_go.py` standing in for the operator (GO once NAV is valid and at each hold point). The sim runs as fast as cFS answers, so a docking from 25 m (approach, two holds, contact, soft capture, retraction, hard mate) takes one to two minutes. Logs land in `run_logs/closed_loop_<stamp>_{cfs,sim,auto_go}.log` and the truth recording in `sim/SIM_rpod/RUN_nominal/log_rpod.trk` (read it with `tools/trk.py`). `tools/run_summary.py` turns a run into a JSON verdict: docked or not, contact conditions, capture and mate times, mate alignment, propellant, aborts.

Nominal result: contact at 0.080 m/s, under 1 cm lateral and under 1° misalignment; all three latches on first contact; hard mate within 0.5 mm and 0.01°; about 20 kg of propellant from 25 m. NAV's docking-port estimate stays within a few centimetres of truth at 25 m and a few millimetres at contact.

### 13.4 Monte Carlo: `tools/monte_carlo.sh`
The closed loop once per seed, with `RPOD_SEED` turning on `Modified_data/dispersions.py`:

| Group | Dispersions |
|---|---|
| Start state | Position 0.6 m (1σ per axis) around nominal; extra attitude error 4° (1σ); residual drift 3 mm/s |
| Mass properties | Dry mass ±2 %, CoM 2 cm lateral / 5 cm axial, propellant load ±100 kg |
| Docking ports and LIDAR | Position and alignment of each part as built, 1σ per axis: Dragon's port 2 mm and 0.05°, the station's port 10 mm and 0.10°, its reflectors 1 mm and 0.03° more, the LIDAR 2 mm and 0.05° (assumed values) |
| Orbit | ISS true anomaly and orbit plane uniform: Sun angle, eclipses and star-tracker blinding all vary |
| Sensors | Gyro bias 2e-6 rad/s, accelerometer bias 3e-5 m/s² (1σ), IMU location 5 cm, independent noise seeds |
| Thrusters | Independent seed for the unit thrust (2 %) and pointing (0.3°) errors |

Flight software keeps its nominal tables throughout, so every dispersion is a modelling error it has to absorb.

**Results, 20 dispersed cases (seeds 1–20, December 2026, current flight software):**

| Metric | Result |
|---|---|
| Hard mate reached | **20 / 20**, no aborts |
| Closing speed at contact | 0.080 m/s mean (0.079–0.081; IDSS band 0.05–0.10) |
| Lateral miss at contact | 0.9 cm mean, 1.9 cm worst |
| Misalignment at contact | 0.62° mean, 0.87° worst |
| Soft capture | all three latches on first contact, every case |
| Hard-mate alignment | 0.003 mm lateral and 0.003° worst; the hard-mate model pulls the two port frames together exactly, so real ports would not line up this well |
| Propellant, 25 m to contact | 19.2 kg mean, 21.7 kg worst |
| Lock-step and link | no timeouts, no corrupt or rejected frames (an earlier 20-case run saw 7 single-cycle host/Docker stalls in ~110,000 cycles, each re-engaged on the next cycle) |
| Against the previous baseline | small port and LIDAR errors added to the dispersions: every metric's mean within 0.4 baseline sd, spread within 1.6× (`tools/mc_compare.py`). The misalignment at contact spreads more, 0.15° against 0.10° ([VV_REPORT.md §5](VV_REPORT.md#5-analyses)) |
| IDSS contact conditions | all met in every case (`tools/mc_verify.py`; [VV_REPORT.md §4](VV_REPORT.md#4-mission-results-against-the-idss-contact-conditions)) |

```bash
tools/monte_carlo.sh 1 20                                      # seeds 1..20, ~2 minutes each
MC_BASELINE=tests/mc_baseline/seeds_1_20.jsonl tools/monte_carlo.sh 1 20   # and compare with the baseline
python3 tools/mc_compare.py <baseline.jsonl> <candidate.jsonl>    # or compare two runs afterwards
```

The Monte Carlo builds the sim and cFS once and flies every case on that build. **Regression gate.** Because closed-loop runs are not bit-for-bit repeatable (§3.4), a change to flight software is judged against a baseline run of the same seeds (`tests/mc_baseline/seeds_1_20.jsonl`, the results in the table above): `tools/mc_compare.py` fails if any case loses docking, aborts or reports a link, lock-step or summary error, and flags any metric whose mean moved by more than one baseline standard deviation or whose spread more than doubled.

**With random failures.** `RPOD_FAILURES=1` gives each seed one hardware failure at a random time between 60 and 500 s as well: a thruster dead, weak, stuck open or slow, two thrusters dead, or a sensor or the ISS broadcast lost. `tools/failure_report.py` then judges each flight from the truth recording (docked, held, backed off, or unsafe) and gives the share that stayed safe with its 95 % interval. The mix of failures is chosen to exercise every response, not to match failure rates of real hardware. No GO is sent after an automatic stop, and there is no baseline.

This replaces the stand-alone C Monte Carlo (`dock_mc.c`) and NAV harness (`nav_filter_sim.c`) of the Unity era. Both carried their own simplified world in the old frames; the Trick/JEOD world is now the only truth model.

### 13.5 Continuous integration
`.github/workflows/ci.yml` runs on every pull request and every push to `main`:

| Job | Runs |
|---|---|
| `ground` | Python unit tests (`tests/ground`, `tests/tools`, including the flight/ground parity tests), the viewer's Dragon model, scenery, console and docking score tests (`tests/viewer`), byte-compilation, the Markdown link check (`tools/check_docs_links.py`), the verification-matrix check (`tools/trace_matrix.py --check`), shellcheck |
| `fsw` | The full flight-software build in Ubuntu 22.04, then the SimLink smoke test and the table-integrity check against the real executable |
| `unit-test` | The flight software built with UT-Assert, and every unit test run: NASA's and the four mission apps' |
| `static` | cppcheck over the mission apps and tables |

`codeql.yml` runs CodeQL's security-and-quality queries over the same code.

`closed-loop.yml` builds the all-in-one image (`docker/sim.Dockerfile`: Trick, JEOD, the sim and the flight software) and flies one unattended docking in it, on every push to `main` and on pull requests that touch flight, sim or container files. The Trick and JEOD layers are cached between runs. The world-model checks and the Monte Carlo take too long for CI and are run locally.

### 13.6 Profiling
`RUN_profile` is the nominal run with Trick's frame logging on. `log_frame_userjobs_main.trk` gives each job's time per frame. It showed gravity evaluation dominating, which led to the 8×8 truncation and the narrower petal/rim contact window (6× → 29× real time); keeping hull contact on for the whole run brought it to about 18×, and replacing JEOD's ring contact with this project's own to about 35× by CPU time (29× by the wall clock).

### 13.7 Flight test
`./run.sh`, the console and the viewer, flown by hand: GO, the sticks, faults.

---

## 14. How we got here

### 14.1 The realism phases (September–October 2026)
The project started with Unity doing most of the flight-software work: computing navigation from truth, allocating thrusters, choosing burn groups, raising mode flags. A design review on 2026-09-26 set out to move every one of those jobs into cFS, one phase at a time, each phase flight-tested before the next.

| Phase | Before | After |
|---|---|---|
| **1 — Lock-step** | GNC ran on a wall-clock timer; Unity and cFS drifted; plain UDP structs | Simulation time is the clock; framed, CRC-checked, sequence-numbered protocol; one app owns the sockets |
| **2 — Actuators** | Unity allocated thrusters and chose brake groups; GNC sent a wrench | GNC sends an impulse; cFS `rcs` allocates (NNLS) and pulse-modulates; the sim just opens valves; keyboard flies through cFS |
| **3 — Fault protection** | Auto-abort and anomaly checks hard-coded in GNC | Measure in GNC → decide in LC → act in SC, table-driven; flight data recorder; STATE packet replaces per-cycle event spam |
| **4a — Navigation** | Unity sent range, closing speed and attitude errors from truth | Raw sensor readings; cFS `nav` estimates everything; roll fudge replaced by an explicit table value |
| **4b — Better navigation** | Attitude = raw star tracker; no bias handling | MEKF with gyro bias; accelerometer bias state; LIDAR pose; NAV-loss and LIDAR-disagreement fault responses |
| **5 — Guidance & control** | ABORT coasted (32 % of Monte Carlo aborts hit the station); uncancelled V-bar drift | Collision-avoidance manoeuvre with passive-safety check; proper frames; CW accumulator; phase-plane attitude; approach envelope |

### 14.2 The Trick/JEOD overhaul (December 2026)
The planned "phase 6, physics realism" (real contact, a real capture sequence, CoM shift, ISS attitude motion, valve dynamics, propellant use) went further: Unity was replaced outright.

| Area | Unity | Trick / JEOD |
|---|---|---|
| World | Non-rotating left-handed LVLH box; Clohessy-Wiltshire force on the chaser; ISS fixed | Both vehicles in a real J2000 orbit: GGM05C gravity, Sun/Moon, Earth rotation, MET drag, gravity-gradient torque; ISS attitude actively controlled |
| Sensors | Star tracker in LVLH; gyro relative to LVLH | Inertial star tracker (two heads, Sun/Earth exclusion); inertial gyro; GPS; the ISS proximity-link broadcast |
| Thrusters | Ideal 400 N on/off | Rise/tail-off, per-unit thrust and pointing errors, propellant drain that moves the CoM |
| Docking | Envelope check, scripted alignment funnel, joint snap | Ring body on attenuators, petal/rim contact physics, physical latches, retraction, JEOD mass attach |
| Viewer | Unity scene, HUD, cameras | three.js page on the Trick variable server; truth vs flight-software HUD |
| Testing | Python stand-in + C harnesses with their own worlds | Smoke test, closed loop and Monte Carlo on the real world model |

### 14.3 Its own project (December 2026)
With Trick and JEOD settled, the flight software moved out of a fork of NASA's cFS bundle into this repository (`fsw/`), with cFE, OSAL, PSP and each NASA app as its own pinned submodule and the mission's configuration in `fsw/rpod_defs`. The remaining NASA apps (CS, HK, MD, MM, CF, FM) were put to work, the ground tools were rebuilt around one mission database, and CI was added. See [CHANGELOG.md](../CHANGELOG.md).

Flight software changed to match the more realistic world, never the reverse:
- **SimLink v6** with the GPS and ISS-broadcast blocks and right-handed frames.
- **NAV** estimates inertial attitude, builds LVLH from the ISS broadcast (with mean motion), runs CW in NASA LVLH axes, uses relative GPS as a fallback, reports rate relative to LVLH, and models the ISS-attitude jitter in its LIDAR fix noise.
- **GNC**'s CW feed-forward and passive-safety propagation moved to NASA LVLH axes.
- **Tables:** the RCS and NAV tables were re-expressed in right-handed frames.

Lessons that shaped the sim (each one a real bug found by flying the loop):
- A white-noise ISS attitude broadcast made NAV reject good LIDAR fixes inside 3 m. The fix was twofold: a slowly drifting error in the sim, and the jitter term in NAV.
- A hand-picked ISS attitude that wasn't a true gravity-gradient equilibrium saturated the CMGs in about 500 s. Now the controller holds the computed equilibrium and desaturates with thrusters.
- JEOD pairs contact facets of the same body unless every body gets its own material names.
- Trick's generated offset tables go stale silently after a header change (hence `sim/build.sh`).
- A flight-software finding: with navigation lost, the abort retreat stopped at its 0.10 m/s minimum (it couldn't prove safety, so it didn't try for more), and with the IMU out it counted the Δv it *asked for*, not what RCS could deliver. Dragon drifted past the station with 0.53 m to spare. GNC now retreats the full 0.30 m/s when it can't check passive safety, counted from RCS's achieved impulse.

---

## 15. Repository map

```
cFS-Docking-Trick/
├── README.md, CHANGELOG.md, LICENSE, NOTICE, THIRD_PARTY.md
├── run.sh                        one-command launch: cFS + sim + console + viewer
├── scripts/
│   ├── env.sh                    TRICK_HOME / JEOD_HOME / JAVA_HOME / MAKEFLAGS
│   ├── lib.sh                    shared launcher functions (cFS container, sim executable)
│   └── cfs-dev.sh                run a command in the flight-software container
├── compose.yaml                  the whole simulator in one container
├── docker/
│   ├── Dockerfile                the flight-software build and runtime image
│   └── sim.Dockerfile            the all-in-one image: Trick, JEOD, sim, cFS, ground
├── docs/                         this guide, OPERATIONS, DEV_REFERENCE, SIMLINK_ICD, RCS geometry,
│                                 GNC tuning log, REQUIREMENTS, VERIFICATION_MATRIX, VV_REPORT,
│                                 img/, history/ (the Unity era)
├── fsw/                          the flight software
│   ├── Makefile                  wrapper around the cFE mission build (build/exe/cpu1/core-cpu1)
│   ├── cfe, osal, psp            NASA cFS framework (submodules)
│   ├── apps/
│   │   ├── sim_io/               device I/O; simlink_icd.h is the interface definition
│   │   ├── nav/                  navigation (nav_filter.c has no cFE calls)
│   │   ├── gnc_app/              guidance & control
│   │   ├── rcs/                  thruster allocation + PWM
│   │   └── lc, sc, ds, hs, cs, hk, md, mm, cf, fm, ci_lab, to_lab, sch_lab   NASA apps (submodules)
│   ├── rpod_defs/                the mission: targets, platform config, startup script,
│   │   ├── inc/                  rpod_summary_tlm.h (the HK summary layout)
│   │   ├── cpu1/tables/          LC, SC, DS, HS, HK, MD tables; dock_fdir.h
│   │   └── tables/               CS, TO_LAB, SCH_LAB tables
│   └── tools/                    elf2cfetbl, tblCRCTool (submodules)
├── sim/
│   ├── build.sh                  build SIM_rpod (auto-clean when headers change)
│   ├── SIM_rpod/
│   │   ├── S_define              sim objects: JEOD environment, ISS, Dragon, ring, propellant,
│   │   │                         hardware, contact, docking; job ordering
│   │   ├── S_overrides.mk        JEOD trickified build, include paths
│   │   ├── Modified_data/        geometry.py (as-built geometry, shared with the viewer),
│   │   │                         time_environment.py, vehicles.py, hardware.py, docking.py,
│   │   │                         dispersions.py, logging.py, scenarios.py (selectable scenarios)
│   │   └── RUN_nominal/, RUN_profile/, RUN_checks/   run inputs
│   └── models/rpod/
│       ├── rcs/                  DracoRcs
│       ├── sensors/              ChaserSensors
│       ├── docking/              DockingMechanism
│       ├── iss/                  IssAttitudeControl
│       ├── simlink/              SimLinkBridge (+ shim/common_types.h)
│       ├── truth/                RpodTruth
│       └── common/rpod_math.hh   frame / quaternion helpers
├── ground/
│   ├── mission_db.py             the mission database: MIDs, packet formats, commands, events
│   ├── console_server.py         browser ground console (also serves the viewer)
│   ├── web/console/              the console page
│   ├── web/montecarlo/           the Monte Carlo dashboard page
│   ├── scenarios.py              lists scenarios and passes the console's restart request to run.sh
│   ├── viewer/                   three.js viewer: index.html, viewer.js, crew_dragon.js, surface_paint.js, earth.js, plumes.js, iss_materials.js, solar_arrays.js, model_align.js, keys.js, score.js and score_panel.js (manual docking score), replay.js (the replay page's player), assets/iss.glb
│   ├── viewer_bridge.py          Trick variable server → viewer; hand controllers, thruster failures → sim
│   ├── gnc_cmd.py                command uplink
│   ├── cfs_link.py, cfdp.py      command/telemetry link for tools; CFDP class 1 receiver
│   └── cmd_verify.py, sse.py, http_static.py, demo_tlm.py   console internals
├── tools/
│   ├── simlink_smoke.py          cFS-only end-to-end test (Python world stand-in)
│   ├── table_integrity_check.py  CS → LC chain test, with MM peek/poke
│   ├── mm.py, fm.py, cfdp_get.py   memory diagnostics, file listings, CFDP file downlink
│   ├── closed_loop.sh, auto_go.py   unattended cFS + sim run
│   ├── monte_carlo.sh, run_summary.py, mc_compare.py   Monte Carlo, verdicts, regression gate
│   ├── failure_report.py         random-failure Monte Carlo: how often Dragon stayed safe
│   ├── mc_dashboard.py           watch a Monte Carlo in a browser (read-only)
│   ├── run_scenarios.py          fly every scenario, check each against its expected ending
│   ├── thruster_failures.py      fly a list of thruster failures, judge how flight software coped
│   ├── make_replay.py            truth recording → static replay page
│   ├── reboot_check.sh           repeated cFS starts inside one container
│   ├── mc_verify.py, nav_accuracy.py   mission requirements over a Monte Carlo; NAV against truth
│   ├── trace_matrix.py           requirements → evidence matrix (docs/VERIFICATION_MATRIX.md)
│   ├── check_world.py            world-model checks (dynamics, momentum, sensor statistics)
│   ├── check_undocking.py        undocking without flight software: detach, springs, drift
│   ├── check_consistency.py      flight tables vs the sim's as-built values
│   ├── check_docs_links.py       Markdown link check
│   ├── lint_sim.sh               sim C++ lint
│   ├── sim_set.py                set / read sim variables live (fault injection)
│   ├── trk.py                    Trick recording reader
│   └── fdr_decode.py             flight data recorder → CSV
├── tests/                        ground/ and tools/ unit tests (python3 -m unittest); viewer/, the Dragon model test (node --test); mc_baseline/, the Monte Carlo baseline
└── .github/workflows/            CI and CodeQL
```

---

## 16. Quick start

Full detail is in [OPERATIONS.md](OPERATIONS.md).

1. **Install** Docker Desktop, and build NASA Trick and JEOD natively (see OPERATIONS). `scripts/env.sh` points at them.
2. **Launch:** `./run.sh`. It builds cFS and the sim if needed, starts cFS, the console and the sim in order, waits for lock-step and a valid NAV solution, and opens the console and the viewer.
3. **Fly:** press **GO** on the console, or run `python3 ground/gnc_cmd.py go`. GNC corrects, approaches, stops at the 20 m and 3 m hold points (press GO at each), and docks; watch the ring take the load, latch and retract in the viewer. The viewer's keyboard sticks take over at any time (MANUAL); GO gives control back.
4. **Try a fault** during the approach: `tools/sim_set.py hw.sensors.imu_fail 1`. Relative nav needs the IMU, so after 2 s it's "NAV lost" → LC → SC → retreat. Set it back to 0, then `rearm` and `go`. Others: `hw.sensors.rps_fail` (LIDAR blind: NAV goes on with the docking camera; with `hw.sensors.cam_fail` too, the approach aborts after 30 s), `hw.rcs.enabled[5] 0` (a Draco fails closed; flight software doesn't know, keeps allocating to it, and the delivered impulse falls short of the commanded one, which is what GNC's actuator-health check watches).

---

## 17. What's next

- **After an undocking:** a second docking (the ring would have to extend again), and undockings in the Monte Carlo.
- **Plume impingement** loads on the station, and thruster failure injection from the console.
- **Navigation after capture.** Inside the LIDAR's minimum range the docking camera carries on, so navigation stays valid while docked. After an approach flown on the camera alone, NAV can restart its filter once or twice while the ring draws Dragon in. Harmless (guidance has ended), but untidy.
- **Mechanism trade studies** with the Monte Carlo: approach speed, attenuator tuning and latch windows against capture margin.
- **UT-Assert unit tests** for the four mission apps, and requirements traceability with a verification report.
- **Console panels** for the files onboard (FM), the vehicle summary (HK) and the GNC internals (MD).
