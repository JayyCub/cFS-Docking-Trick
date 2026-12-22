# cFS Docking Simulator: System Overview

*The master guide to what this project is, how its parts fit together, and how each subsystem works, as of the Trick/JEOD overhaul (December 2026).*

This document explains the whole system: the big picture, the design patterns behind it, every major subsystem in detail, how it's tested, and how it got here. For step-by-step instructions on running it, see [Docs/OPERATIONS.md](Docs/OPERATIONS.md). For tuning and "how do I change X" recipes, see [Docs/DEV_REFERENCE.md](Docs/DEV_REFERENCE.md). For the byte-level interface, see [Docs/SIMLINK_ICD.md](Docs/SIMLINK_ICD.md).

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
| The flight computer | RTOS + flight software | **cFS** in a Docker container: the custom apps `sim_io`, `nav`, `gnc_app` and `rcs`, plus NASA's LC, SC, DS, HS and others |
| Mission control | Ground system | `ground_console.py` (browser console), the three.js viewer, `gnc_cmd.py` (command uplink), `tools/fdr_decode.py` (recorder playback) |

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
        DOCK["DockingMechanism + JEOD contact<br/>petals · rims · latches · retraction · hooks"]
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
        CONSOLE["ground_console.py<br/>browser console :8080"]
        VIEW["viewer/ (three.js)<br/>:8080/viewer/"]
        CMD["gnc_cmd.py"]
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

Around that loop, NASA's standard apps record data (DS), watch for faults (LC), respond to them (SC), check the apps are alive (HS), and talk to the ground (TO_LAB/CI_LAB).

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
- every run with the same inputs and seeds gives the same result;
- a slow frame or a breakpoint never desynchronises the two sides;
- the simulation runs faster than real time (about 18×), or paced to the wall clock for watching.

The only wall-clock work is housekeeping at 1 Hz, plus the link-loss watchdog, which has to work precisely when no `SIM_STATE` arrives.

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
Where NASA has a model, the project uses it rather than writing its own: JEOD for orbital and rigid-body dynamics, gravity, atmosphere, ephemerides, mass trees and contact; Trick for scheduling, integration, recording, the variable server and frame profiling; cFS's LC/SC/DS/HS for fault protection and recording. Custom code is limited to what NASA doesn't supply: the vehicle-specific hardware models and the flight apps.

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
    G-->>L: STATE packet + "sample APs 1..5"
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
- **From Unity.** The Unity world was left-handed (+Y radial, −Z along-track, +X cross-track) and its LVLH didn't rotate. The geometry was carried over by a reflection: Dragon body X was negated (so +Z stays out the port and +Y up), and the scene's start pose was re-expressed in NASA LVLH relative to the port. Torques transform as pseudovectors under that reflection; the conversion was checked numerically.

---

## 6. SimLink: the simulation ⇄ cFS interface

A small binary protocol with real-avionics framing. The full layout is in [Docs/SIMLINK_ICD.md](Docs/SIMLINK_ICD.md).

```
┌──────────────────────── Header (24 B) ─────────────────────────┐┌─ payload ─┐┌─ Trailer (4 B) ─┐
│ Sync 'SLK2' │ Version 6 │ Type │ Seq │ Length │ SimTime_s (f64) ││   ...     ││ CRC-16 │ spare  │
└─────────────────────────────────────────────────────────────────┘└───────────┘└─────────────────┘
```

| Direction | Frame | Port | Payload |
|---|---|---|---|
| sim → cFS | `SIM_STATE` (type 1) | 5005 | 232 B: raw sensor readings and valid bits, mechanism switches, hand controllers, GPS state, ISS broadcast |
| cFS → sim | `THRUSTER_CMD` (type 3) | 5006 | 72 B: GNC phase + 16 valve on-times (s) |

**Integrity.** The receiver drops any frame with a bad sync word, version, type, length or CRC-16/CCITT. It counts the drop and never applies the frame.

**Lock-step engagement.** The sim holds at t = 0 until cFS answers its first frame. Afterwards, if an answer takes more than 500 ms of real time, the bridge closes all valves, logs it, drops to free-running, and re-engages by itself when cFS catches up. Each `THRUSTER_CMD` echoes the `Seq` and `SimTime` it answers, so stale answers are detected and counted.

**Version history:** v2 lock-step and framing; v3 valve on-times and hand controllers; v4 raw sensors; v5 LIDAR pose; **v6** the Trick/JEOD world: right-handed frames, inertial star tracker and gyro, GPS and ISS-broadcast blocks, ring-contact and hard-mate switches.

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
16 thrusters (400 N, 300 s Isp) at the nozzle positions and force directions of `geometry.py`. T00–T03 are aft-facing deorbit thrusters (disabled), T04–T07 the approach group, T08–T15 the brake groups. Each `THRUSTER_CMD` opens a valve at the cycle start for its on-time. Thrust rises linearly over 4 ms and tails off over 8 ms, and every unit has its own thrust-scale (2 %) and pointing (0.3°) error drawn from a seed. The force and torque handed to JEOD for each 5 ms step are the exact average over that step, so a valve edge inside a step still delivers the right impulse; torque is taken about the live composite CoM. Burned propellant is removed from the propellant mass body each GNC cycle.

### 7.4 ISS attitude control (`IssAttitudeControl`)
The ISS isn't locked in place. A control-moment-gyro style controller holds it at the **gravity-gradient equilibrium of the current stack**: its principal axes on the LVLH axes, re-computed every 10 s from the root body's composite inertia. When Dragon hard-mates, the stack inertia changes and the station slowly re-trims, as the real one does. Output torque is limited to 500 N·m per axis and stored momentum to 19,000 N·m·s (four CMGs). Above 80 % of capacity, thrusters desaturate it. Contact loads during docking really move the station, and it really pushes back.

### 7.5 The docking system (`DockingMechanism` + JEOD contact)

```mermaid
stateDiagram-v2
    [*] --> STOWED: ring extended, held stiffly
    STOWED --> COMPLIANT: contact load > 10 N
    COMPLIANT --> SOFT_CAPTURE: all three latches engaged
    SOFT_CAPTURE --> RETRACTING: relative motion settled (≥ 20 s)
    RETRACTING --> HARD_MATED: ring retracted and interfaces inside<br/>guide-pin tolerances → JEOD mass attach
```

- **Contact geometry.** Each side has an IDSS-style interface: a rim (12 capsule segments, 0.60 m radius) and three guide petals that lean inward (each two capsule edges). Dragon's petals sit at 90/210/330° in its port frame, the ISS's at 30/150/270°, so aligned vehicles interleave and misaligned ones ride petal edge on petal edge. Coarse hull capsules (Node 2, PMA-2, Lab, Columbus, Kibo, the truss) and spheres (Dragon capsule and trunk) catch gross collisions. All of it is JEOD's contact model: penalty springs with damping and Coulomb friction, evaluated at every integration stage. Each body has its own material names, so only cross-body pairs interact.
- **Load attenuation.** The ring is tied to Dragon by a six-DOF spring-damper relative to its rest pose: stiff (4e5 N/m) while stowed, compliant (3e3 N/m, overdamped) once contact load is sensed, as the real system's force control does. End stops at ±0.12 m axial, 0.10 m lateral and 5° of tilt.
- **Capture latches.** Three latches on the ring and three strikers on the ISS. A latch engages only when its striker is within 12 mm axially and 20 mm radially and moving slower than 0.2 m/s; then it holds as a stiff spring-damper. Soft capture means all three.
- **Retraction and hard capture.** After soft capture settles, the attenuators stiffen over 10 s and the ring retracts at 6 mm/s, pulling the vehicles together. When the interfaces are within 6 mm axially and laterally and 0.6° in angle, the hooks close: JEOD attaches Dragon to the ISS (and the ring to Dragon) at the pose actually reached. From then on the stack is one rigid body.
- **Switches to flight software:** soft capture, ring contact and hard mate, as the `MechFlags` bits of `SIM_STATE`.
- **Cost.** The ring's petal and rim pairs (324 of them) are the most expensive part of the sim, so they are evaluated only from 1 m before ring contact until retraction starts; the latches carry the interface after that. The hull pairs (24) are evaluated the whole run, so a collision anywhere on the modelled station is caught. After hard mate JEOD skips pairs inside the joined stack.

### 7.6 Truth (`RpodTruth`)
Port-to-port position and rate in the ISS port frame, attitude error to the docked attitude, Dragon's pose in LVLH, the ISS's attitude in LVLH, the Sun direction, altitude and mean motion. Used by the recorder, the viewer and the pass/fail tools. Never by flight software.

### 7.7 Building and running
`sim/build.sh` builds the sim against JEOD's **trickified** library (JEOD compiled once into a reusable library; a first build takes about 15 minutes, later ones under two). It forces a clean build whenever a model header changes, because Trick's generated attribute tables hold member offsets that an incremental build does not regenerate. Run with `cd sim/SIM_rpod && ./S_main_*.exe RUN_nominal/input.py`; environment switches: `RPOD_NO_CFS`, `RPOD_REALTIME`, `RPOD_STOP`, `RPOD_SEED`, `RPOD_VS_PORT` (see the input file header).

---

## 8. The sensors

`ChaserSensors` samples JEOD truth once per GNC cycle and **degrades it the way the real device would**. What matters is the error model (noise, bias, fields of view, exclusion angles, range limits, correlation in time), because that's what flight software actually has to cope with.

| Sensor | Model (truth → reading) | Error model | Limits |
|---|---|---|---|
| **Gyro** | Structural angular velocity relative to **inertial** space + bias + noise. Holding still in LVLH reads orbit rate | 1e-5 rad/s per sample; bias ~0.3–0.4 °/h | none |
| **Accelerometer** | Non-gravitational acceleration **at the IMU** (0.5 m from the CoM, so ω×(ω×r) and α×r show up), integrated over the cycle + bias·dt + noise | 1e-5 m/s per cycle; bias 2–3 µg | gravity is not sensed; after hard mate it senses the stack |
| **Star tracker** | Inertial attitude q_I_B × a small rotation, from the first unblinded of two heads | 5e-5 rad across the boresight, 4e-4 rad about it | a head is blind with the Sun within 26° or the Earth's limb within 20° of its boresight |
| **LIDAR range/bearing** | Sensor → ISS port reflector, from both bodies' JEOD states → range, az, el + noise | 5 mm + 0.1 % of range; 0.5 mrad | 0.3–250 m, 35° half-angle |
| **LIDAR pose** | ISS port axes in the sensor frame × a small rotation | 3e-3 rad | inside 30 m |
| **GPS** | Chaser CoM J2000 position and velocity + Gauss-Markov errors (τ 300 s): 3 m shared with the ISS receiver + 0.5 m own | velocity 0.02 m/s | none |
| **ISS broadcast** | The ISS's own GPS state (same error model) and attitude (0.02° Gauss-Markov, τ 600 s, + 0.002° white), at 1 Hz | | |
| **Mechanism switches** | `DockingMechanism` state | none | none |

**Determinism.** Each device has its own seeded generator, so turning one sensor off doesn't change another's noise, and lock-stepped runs repeat exactly.

**Fault injection.** `hw.sensors.imu_fail`, `st_fail`, `rps_fail`, `gps_fail` and `iss_link_fail` drop a device's valid bit.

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
| HS | NASA | Health & Safety: alerts if a flight app stops running |
| SCH_LAB | NASA sample | 1 Hz housekeeping requests and LC wall-clock sampling (**not** the control cycle) |
| CI_LAB / TO_LAB | NASA sample | Command uplink (UDP 1234) / telemetry downlink (UDP 2234) |

### 9.2 Message map (custom apps)

| MID | Message | Producer → consumers |
|---|---|---|
| 0x0897 | `SIM_IO_SIM_STATE` | sim_io → nav (cycle trigger), gnc_app (sticks, mechanism switches, link watchdog) |
| 0x08D1 | `NAV_SOLUTION` | nav → gnc_app (cycle trigger), LC, DS |
| 0x08A2 | `RCS_ACT_REQ` | gnc_app → rcs |
| 0x0898 | `SIM_IO_THRUSTER_CMD` | rcs → sim_io (to the sim), gnc_app (achieved impulse), DS |
| 0x0895 | `GNC_STATE` (per cycle) | gnc_app → TO_LAB, DS, LC |
| 0x0893 / 0x0896 / 0x0899 / 0x08D0 | HK (1 Hz) | gnc_app / sim_io / rcs / nav → TO_LAB, DS, LC |
| 0x1893 / 0x1896 / 0x1899 / 0x18D0 | ground commands | CI_LAB or SC → each app |

### 9.3 `sim_io`: the device-interface app
A child task blocks on the UDP socket, validates frames and publishes `SIM_STATE`. The main task forwards `THRUSTER_CMD` back to the sim. HK counts good frames, bad frames, bad CRCs, sequence gaps, restarts and stale answers.

### 9.4 `nav`: navigation
The estimation maths is in `nav_filter.c`, which has no cFE dependencies. `nav.c` is the cFS shell around it: Software Bus, table, events, telemetry.

```mermaid
flowchart TB
    IN["SIM_STATE<br/>gyro · Δv · star tracker · LIDAR (r, az, el) · LIDAR pose<br/>GPS · ISS broadcast"]
    LV["LVLH from the ISS broadcast<br/>(two-body propagated over its age)"]
    subgraph ATT["Inertial attitude MEKF (6 error states: δθ, gyro bias)"]
        AP["Propagate: (gyro − bias) · dt<br/>trapezoidal between samples"]
        AU1["Update: star tracker quaternion"]
        AU2["Update: LIDAR pose → implied body attitude"]
        AP --> AU1 --> AU2
    end
    subgraph TR["Translation KF (9 states: r, v in LVLH; accel bias)"]
        TP["Propagate: CW dynamics + (Δv − bias·dt) rotated to LVLH"]
        TU["Update: LIDAR fix → CoM position<br/>(attitude + mounting geometry)<br/>or relative GPS when no LIDAR"]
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
- *State:* the **inertial** attitude q_I_B is kept as a quaternion, with a 6-state error vector: small rotation δθ (body) plus gyro bias. The gyro and the star tracker are both inertial instruments, so they feed it directly.
- *Propagation:* the bias-corrected gyro, integrated trapezoidally between this cycle's and the previous cycle's sample.
- *Process noise:* gyro noise on the angle, random walk on the bias.
- *Updates:* the star tracker, and the LIDAR pose. The pose becomes an inertial body-attitude measurement through the broadcast ISS attitude, LVLH, and the port and sensor geometry.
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
- *Relative GPS:* on cycles without a LIDAR fix, chaser GPS minus the ISS broadcast, rotated to LVLH, is a coarse position update (σ 1 m; the errors the two receivers share cancel). It can also initialise the filter, though relative nav only becomes valid once the LIDAR has tightened it.
- *Rejection and recovery:* the same 6σ gate. After **10 consecutive rejections** (for example after a scenario reset teleports the chaser) the filter trusts the sensor and re-initialises.
- *Validity:* relative nav is **valid** while position σ ≤ 0.5 m and velocity σ ≤ 5 mm/s.

**Outputs, in the docking frame D.** Chaser-port position, **port point velocity** (v + ω×r, which matters because the port is 3.9 m from the CoM), range, closing speed, lateral offset, and the **quaternion attitude error** to the docking attitude. Also the measured Δv, σ's, consecutive LIDAR rejections, and the docking-frame quaternion so GNC can rotate its commands.

**Accuracy against truth** (closed loop against the Trick/JEOD world, docking-port position in the docking frame): 1–3 cm on every axis over the whole approach; attitude error matches truth to within 0.05°.

### 9.5 `gnc_app`: guidance, navigation-use and control

#### Phases
```mermaid
stateDiagram-v2
    [*] --> IDLE: boot (guidance inhibited)
    IDLE --> CORRECT: GO
    CORRECT --> APPROACH: on axis (< 5 cm), still,<br/>NAV valid, 15 cycles
    APPROACH --> CORRECT: drifts out of 90 % of the cone<br/>or attitude > 6°
    APPROACH --> HOLD: hold point 1 (20 m) / 2 (3 m)<br/>or ground / FDIR HOLD
    HOLD --> CORRECT: GO
    APPROACH --> DOCKED: soft-capture switch
    CORRECT --> DEPART: ABORT
    APPROACH --> DEPART: ABORT
    HOLD --> DEPART: ABORT
    DEPART --> IDLE: retreat done +<br/>free drift passively safe
    IDLE --> CORRECT: GO (after abort)
    DOCKED --> [*]
    note right of DEPART: GO and HOLD are refused<br/>until the manoeuvre ends
    note left of IDLE: any undocked phase → MANUAL<br/>on a stick deflection; GO → CORRECT
```

| Phase | What GNC does |
|---|---|
| **IDLE** | Nothing fires. Boot state, and after an abort manoeuvre. |
| **CORRECT** | Holds range (axial station-keep), drives the port onto the docking axis. |
| **APPROACH** | Closes along the axis, holding the centreline. Speed = clamp(0.02 × range, 0.10, cap); cap 0.30 m/s before hold point 1, 0.10 after; never above 90 % of the approach envelope. |
| **HOLD** | Station-keeps at the range where it stopped (position + velocity feedback). Released by GO. |
| **MANUAL** | Crew flies: translation stick = acceleration command; rotation stick = rate command with **rate hold** (released stick → damps to zero). |
| **DEPART** | Abort: collision-avoidance manoeuvre (below). |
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

**Passive safety check.** Every cycle, GNC propagates NAV's centre-of-mass state with the **closed-form Clohessy-Wiltshire (Hill) solution** (in NASA LVLH axes), assuming every thruster stops now and attitude is held. It finds the closest the chaser port would come to the ISS port over the next orbit, and publishes that as `DriftSafeRange_m` (shown on the console's FDIR panel). A posigrade retreat from +V-bar rises and drifts behind the station, so a 0.1 m/s retreat is typically safe by tens of metres.

**When navigation is lost** (the usual reason for a fault-protection abort), the passive-safety check is impossible, so DEPART takes the conservative branch and delivers the full 0.30 m/s. Flying against JEOD showed why: with the IMU failed at 7 m, the old 0.10 m/s retreat only cancelled the 0.10 m/s approach, and orbital motion then carried Dragon past PMA-2 with 0.53 m to spare. With the full retreat the range grows steadily (27 m → 157 m over the next 11 minutes).

### 9.6 `rcs`: actuator management
GNC's impulse request becomes valve on-times in two steps:

1. **Allocation: non-negative least squares** (Lawson–Hanson, with a small Tikhonov term) over the enabled thrusters in the table. It solves B·J = [P; L] with J ≥ 0, because thrusters only push. When the request is outside what the thrusters can produce, it returns the closest achievable impulse.
2. **Pulse-width modulation.** On-time = J / 400 N. If any pulse would exceed **0.19 s**, the whole solution is scaled down, which preserves direction. Pulses shorter than the **20 ms minimum impulse bit** round up if they're at least half of it and are dropped otherwise.

`rcs` publishes the on-times plus the **achieved** impulse, so GNC's health check compares against what was really commanded.

---

## 10. Fault protection

```mermaid
flowchart LR
    subgraph MEAS["Measure (flight apps)"]
        M0["GNC HK: TlmStaleSec"]
        M1["GNC STATE: UnderDeliveryStreak"]
        M2["GNC STATE: NAV_INVALID flag"]
        M3["NAV SOLUTION: ConsecRpsRejects"]
        M4["GNC STATE: OverspeedStreak"]
        M5["GNC STATE: CorridorStreak"]
    end
    subgraph DECIDE["Decide (LC watchpoints → actionpoints)"]
        A0["AP0 link loss"]
        A1["AP1 under-delivery"]
        A2["AP2 NAV lost"]
        A3["AP3 LIDAR rejects"]
        A4["AP4 overspeed"]
        A5["AP5 out of corridor"]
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
```

| AP | Fault | Trips when | Response |
|---|---|---|---|
| 0 | Sim link loss | No `SIM_STATE` for ≥ 2 s, not docked, not already aborted (sampled at 1 Hz wall clock, ~4 s end to end) | ABORT |
| 1 | Axial thruster under-delivery | Accelerometer sees < 50 % of the predicted Δv for 3 cycles, in APPROACH | HOLD |
| 2 | Navigation lost on approach | NAV relative solution invalid for 10 cycles, in APPROACH | ABORT |
| 3 | LIDAR disagreement | ≥ 5 LIDAR fixes rejected in a row, in APPROACH | HOLD |
| 4 | Approach overspeed | Above the closing-speed envelope for 5 cycles (APPROACH/HOLD) | HOLD |
| 5 | Out of the corridor | Outside the cone inside 20 m for 5 cycles | ABORT |
| 6 | Table corrupted | CS reports a checksummed table no longer matches its reference (sampled at 1 Hz wall clock) | none: monitor only, alerts the ground |

AP6 stays PASSIVE by design. CS checksums the 20 tables that define the vehicle's behaviour (`fsw/rpod_defs/tables/cs_tablestbl.c`) in the background; a miscompare has no single safe automatic response, so LC reports it and the ground decides. `tools/table_integrity_check.py` flips one byte of a live table with MM and checks the whole chain.

**Two sampling rate groups.**
- AP0 is sampled by SCH_LAB at 1 Hz of wall-clock time, because it must work while the simulation is silent.
- APs 1–5 are sampled by `gnc_app` at the end of every lock-step cycle, so their persistence counts **simulation cycles**.

**Re-arming.**
- **RTS 1** runs at boot: it turns LC on and enables RTS 2–4.
- After a response fires, its actionpoint goes PASSIVE, so a persisting fault doesn't re-trigger every cycle. **RTS 4** (`gnc_cmd.py rearm`) sets them all ACTIVE again.
- **HS** separately raises an event if any mission app stops running.

---

## 11. Ground segment

### 11.1 Ground console (`ground_console.py`, http://localhost:8080)
A Python server receives TO_LAB telemetry (UDP 2234), decodes the packets, and streams them to a browser page (`console.html`) over server-sent events. Panels:

| Panel | Shows |
|---|---|
| Phase and status | Phase badge, flags, range, closing speed, lateral offset, attitude errors (all from NAV, i.e. what flight software believes) |
| **FDIR** | LC state, each actionpoint ARMED/FIRED and PASS/FAIL, the under-delivery / overspeed / corridor streaks, the predicted free-drift closest approach, abort retreat Δv, and a **RE-ARM** button |
| **NAV** | Relative nav valid/converging, attitude source (star tracker / + LIDAR pose / gyro-only), position, velocity and attitude σ, LIDAR fixes used / rejected / missing, last innovation, filter inits, live **gyro and accelerometer bias estimates** |
| Events | The cFS event log |
| Commands | GO / HOLD / ABORT / NOOP buttons and keyboard shortcuts |

The console also writes every STATE packet to `run_logs/gnc_state_<time>.csv`.

> The console sends the "start telemetry" command to TO_LAB once, at startup. If you start it before cFS, press `t` (Enable TO_LAB TLM).

### 11.2 Commands (`gnc_cmd.py`)
`noop`, `reset`, `go`, `hold`, `abort`, `rearm` (re-arm fault protection), `trace-on` / `trace-off` (per-cycle GNC debug line), `nav-reset` (re-initialise NAV's translation filter).

### 11.3 The 3D viewer (`viewer/`, http://localhost:8080/viewer/)
A three.js page with no build step and no physics: it draws what the simulation says is true. `viewer_bridge.py` (inside the ground console) subscribes to the Trick variable server on port 7777 and streams truth at 20 Hz on its own server-sent-event channel; the page also reads the console's telemetry stream, so its HUD puts **simulation truth beside flight software's belief**.

| Feature | Detail |
|---|---|
| World frame | ISS LVLH; vehicle poses arrive as structural-origin positions and q_L_body quaternions |
| Vehicles | Dragon and ISS models (converted from the old FBX files to meshopt/WebP GLB), the capture ring moving with the simulated ring displacement and retraction, a plume per Draco valve sized by its thrust level |
| Scene | Approach corridor, Earth below at the right altitude, real Sun direction with eclipse |
| Cameras | chase, Dragon's docking camera, ISS port camera, wide, free orbit (keys 1–5) |
| Sticks | WASD/RF translate, arrows + Q/E rotate: sent to the sim, which passes them to cFS in `SIM_STATE` |
| Debug (`G`) | The JEOD contact geometry the sim actually uses (petals, rims, hull capsules) |

The vehicle geometry it draws comes from the sim's own `geometry.py` (`/viewer/geometry.json`), so the two cannot disagree. Model alignment is in `viewer/model_align.js`.

### 11.4 Flight data recorder
DS writes `/cf/fdr_gnc<seq>.dat` (GNC STATE, NAV solution, valve commands, all housekeeping) and `/cf/fdr_evs<seq>.dat` (every event) next to `core-cpu1`. `tools/fdr_decode.py` turns them into CSVs (`.gnc_state.csv`, `.nav_solution.csv`, `.thruster_cmd.csv`, `.nav_hk.csv`, …) and an events text file.

---

## 12. Configuration tables

| Table | File | Holds |
|---|---|---|
| `GNC_APP.ParamTbl` | `cFS/apps/gnc_app/fsw/tables/gnc_param_tbl.c` | Mass and inertia; approach speeds and hold points; lateral and attitude gains and deadbands; phase-plane deceleration; CW accumulator release; approach envelope and corridor; abort Δv and passive-safety criteria; `LatVelAtPort` (port vs CoM velocity) |
| `NAV.CfgTbl` | `cFS/apps/nav/fsw/tables/nav_cfg_tbl.c` | Chaser port and LIDAR mounting; ISS port pose (relative to the ISS CoM) and docked roll index; ISS-broadcast age limit and attitude jitter; relative-GPS noise; sensor noise models; process noise; bias models; gates; validity limits |
| `RCS.ThrTbl` | `cFS/apps/rcs/fsw/tables/rcs_thr_tbl.c` | 16 thruster positions, directions (right-handed body frame), enables; thrust; min/max on-time |
| `SIM_IO.CfgTbl` | `cFS/apps/sim_io/fsw/tables/sim_io_cfg_tbl.c` | UDP ports and destination host |
| LC / SC / DS / HS | `cFS/sample_defs/cpu1/tables/` | Watchpoints and actionpoints, RTS 1–4, recorder files and filters, app monitor |
| TO_LAB / SCH_LAB | `cFS/sample_defs/tables/` | Downlink subscriptions, 1 Hz schedule |

Every custom table has a load-time **validator**. An image that fails it (a non-unit quaternion, a negative sigma, a profile with ranges out of order, and so on) is rejected with an event, and the last good table stays active.

---

## 13. Testing

Testing happens in layers, from fast and narrow to slow and complete:

```mermaid
flowchart BT
    L0["⓪ World-model checks<br/>dynamics vs closed form, momentum, sensor statistics"]
    L1["① Compile gates<br/>-std=c99 -pedantic -Wall -Werror · _Static_assert layouts<br/>sim compiles the cFS ICD header itself"]
    L2["② SimLink smoke test<br/>real cFS (all apps, LC/SC) + Python world stand-in, 13 steps, ~4 min"]
    L3["③ Closed loop<br/>real cFS + full Trick/JEOD world + stand-in operator, ~1 min per docking"]
    L4["④ Monte Carlo<br/>closed loop × N dispersed seeds, JSON verdict per case"]
    L5["⑤ Flight test<br/>run-mac.sh + viewer + console, by hand"]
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

### 13.1 Compile gates
The cFS build uses `-std=c99 -pedantic -Wall -Werror`, so any warning fails the build. Every interface struct has size asserts, and the Trick sim compiles the cFS SimLink header (the v6 GPS and ISS blocks also have offset asserts), so a mismatched layout can't build on either side.

### 13.2 SimLink smoke test: `tools/simlink_smoke.py`
Runs against the **real cFS executable**: all apps, LC, SC and the real table files. A small Python world stands in for Trick, speaking SimLink v6: the ISS on a circular orbit (so the star tracker, gyro, GPS and ISS broadcast are all consistent), Dragon held at the docking attitude on the approach axis, CW gravity in NASA LVLH, thruster Δv from the RCS table directions. It can freeze the thrusters, kill the IMU or teleport the chaser on demand. Fast and deterministic, it's the first check after any flight-software change.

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

```bash
./cfs-dev.sh bash -c 'cd build-native_std/exe/cpu1 && exec ./core-cpu1'   # in one terminal
python3 tools/simlink_smoke.py                                          # in another
```

### 13.3 Closed loop: `tools/closed_loop.sh`
Starts cFS in Docker and the full Trick/JEOD sim, with `tools/auto_go.py` standing in for the operator (GO once NAV is valid and at each hold point). The sim runs as fast as cFS answers, so a docking from 25 m (approach, two holds, contact, soft capture, retraction, hard mate) takes about a minute. Logs land in `run_logs/closed_loop_<stamp>_{cfs,sim,auto_go}.log` and the truth recording in `sim/SIM_rpod/RUN_nominal/log_rpod.trk` (read it with `tools/trk.py`). `tools/run_summary.py` turns a run into a JSON verdict: docked or not, contact conditions, capture and mate times, mate alignment, propellant, aborts.

Nominal result: contact at 0.100 m/s, under 1 cm lateral and under 1° misalignment; all three latches on first contact; hard mate within 0.5 mm and 0.2°; about 19 kg of propellant from 25 m. NAV's docking-port estimate stays within 1–3 cm of truth for the whole approach.

### 13.4 Monte Carlo: `tools/monte_carlo.sh`
The closed loop once per seed, with `RPOD_SEED` turning on `Modified_data/dispersions.py`:

| Group | Dispersions |
|---|---|
| Start state | Position 0.6 m (1σ per axis) around nominal; extra attitude error 4° (1σ); residual drift 3 mm/s |
| Mass properties | Dry mass ±2 %, CoM 2 cm lateral / 5 cm axial, propellant load ±100 kg |
| Orbit | ISS true anomaly and orbit plane uniform: Sun angle, eclipses and star-tracker blinding all vary |
| Sensors | Gyro bias 2e-6 rad/s, accelerometer bias 3e-5 m/s² (1σ), IMU location 5 cm, independent noise seeds |
| Thrusters | Independent seed for the unit thrust (2 %) and pointing (0.3°) errors |

Flight software keeps its nominal tables throughout, so every dispersion is a modelling error it has to absorb.

**Results, 20 dispersed cases (December 2026, final build):**

| Metric | Result |
|---|---|
| Hard mate reached | **20 / 20**, no aborts |
| Closing speed at contact | 0.100 m/s mean (0.099–0.101) |
| Lateral miss at contact | 1.1 cm mean, 1.9 cm worst |
| Misalignment at contact | 0.64° mean, 0.92° worst |
| Soft capture | all three latches on first contact, every case |
| Hard-mate alignment | 0.2 mm lateral and 0.57° worst |
| Propellant, 25 m to contact | 18.8 kg mean, 21.4 kg worst |
| Lock-step | no timeouts (an earlier 20-case run saw 7 single-cycle host/Docker stalls in ~110,000 cycles, each re-engaged on the next cycle) |

```bash
tools/monte_carlo.sh 1 20        # seeds 1..20, ~1 minute each
```

This replaces the stand-alone C Monte Carlo (`dock_mc.c`) and NAV harness (`nav_filter_sim.c`) of the Unity era. Both carried their own simplified world in the old frames; the Trick/JEOD world is now the only truth model.

### 13.5 Profiling
`RUN_profile` is the nominal run with Trick's frame logging on. `log_frame_userjobs_main.trk` gives each job's time per frame. It showed gravity evaluation dominating, which led to the 8×8 truncation and the narrower petal/rim contact window (6× → 29× real time); keeping hull contact on for the whole run brings it to about 18×.

### 13.6 Flight test
`./run-mac.sh`, the console and the viewer, flown by hand: GO, the sticks, faults.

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
| Testing | Python stand-in + C harnesses with their own worlds | Smoke test on v6, closed loop and Monte Carlo on the real world model |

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
cFS_Project/
├── README.md                     project introduction and journal
├── PROJECT_OVERVIEW.md           this document
├── run-mac.sh                    one-command launch: cFS + sim + console + viewer
├── env.sh                        TRICK_HOME / JEOD_HOME / JAVA_HOME / MAKEFLAGS
├── Docs/                         OPERATIONS, DEV_REFERENCE, SIMLINK_ICD, RCS, attitude guide, roadmap
├── sim/
│   ├── build.sh                  build SIM_rpod (auto-clean when headers change)
│   ├── SIM_rpod/
│   │   ├── S_define              sim objects: JEOD environment, ISS, Dragon, ring, propellant,
│   │   │                         hardware, contact, docking; job ordering
│   │   ├── S_overrides.mk        JEOD trickified build, include paths
│   │   ├── Modified_data/        geometry.py (as-built geometry, shared with the viewer),
│   │   │                         time_environment.py, vehicles.py, hardware.py, docking.py,
│   │   │                         dispersions.py, logging.py
│   │   └── RUN_nominal/, RUN_profile/, RUN_checks/   run inputs
│   └── models/rpod/
│       ├── rcs/                  DracoRcs
│       ├── sensors/              ChaserSensors
│       ├── docking/              DockingMechanism
│       ├── iss/                  IssAttitudeControl
│       ├── simlink/              SimLinkBridge (+ shim/common_types.h)
│       ├── truth/                RpodTruth
│       └── common/rpod_math.hh   frame / quaternion helpers
├── viewer/                       index.html, viewer.js, model_align.js, assets/*.glb, vendor/three
├── viewer_bridge.py              Trick variable server → viewer; hand controllers → sim
├── ground_console.py + console.html   browser ground console (also serves the viewer)
├── gnc_cmd.py                    command uplink
├── tools/
│   ├── simlink_smoke.py          cFS-only end-to-end test (Python world stand-in)
│   ├── closed_loop.sh, auto_go.py   unattended cFS + sim run
│   ├── monte_carlo.sh, run_summary.py   Monte Carlo and verdicts
│   ├── check_world.py            world-model checks (dynamics, momentum, sensor statistics)
│   ├── sim_set.py                set / read sim variables live (fault injection)
│   ├── trk.py                    Trick recording reader
│   └── fdr_decode.py             flight data recorder → CSV
├── cfs-dev.sh, Dockerfile        cFS container
└── cFS/                          NASA cFS (submodule)
    ├── apps/
    │   ├── sim_io/               device I/O; simlink_icd.h is the interface definition
    │   ├── nav/                  navigation (nav_filter.c has no cFE calls)
    │   ├── gnc_app/              guidance & control
    │   ├── rcs/                  thruster allocation + PWM
    │   └── lc, sc, ds, hs, ...   NASA apps
    └── sample_defs/              targets, LC/SC/DS/HS mission tables, TO_LAB/SCH_LAB tables
```

---

## 16. Quick start

Full detail is in [Docs/OPERATIONS.md](Docs/OPERATIONS.md).

1. **Install** Docker Desktop, and build NASA Trick and JEOD natively (see OPERATIONS). `env.sh` points at them.
2. **Launch:** `./run-mac.sh`. It builds cFS and the sim if needed, starts cFS, the console and the sim in order, waits for lock-step and a valid NAV solution, and opens the console and the viewer.
3. **Fly:** press **GO** on the console, or run `python3 gnc_cmd.py go`. GNC corrects, approaches, stops at the 20 m and 3 m hold points (press GO at each), and docks; watch the ring take the load, latch and retract in the viewer. The viewer's keyboard sticks take over at any time (MANUAL); GO gives control back.
4. **Try a fault** during the approach: `tools/sim_set.py hw.sensors.imu_fail 1`. Relative nav needs the IMU, so after 2 s it's "NAV lost" → LC → SC → retreat. Set it back to 0, then `rearm` and `go`. Others: `hw.sensors.rps_fail` (LIDAR blind: NAV dead-reckons, then relative GPS), `hw.rcs.enabled[5] 0` (a Draco fails closed; flight software doesn't know, keeps allocating to it, and the delivered impulse falls short of the commanded one, which is what GNC's actuator-health check watches).

---

## 17. What's next

- **Undocking and departure.** DOCKED is still terminal: add hook release, separation springs, a departure burn and its keep-out checks.
- **Plume impingement** loads on the station, and thruster failure injection from the console.
- **Navigation after capture.** Once the LIDAR is inside its minimum range, NAV falls back to relative GPS and goes invalid. Harmless when docked (GNC is in DOCKED, FDIR doesn't monitor it), but untidy; the mechanism switches could gate it.
- **Mechanism trade studies** with the Monte Carlo: approach speed, attenuator tuning and latch windows against capture margin.
- **UT-Assert unit tests** for the cFS apps.
