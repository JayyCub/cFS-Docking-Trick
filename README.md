# cFS Spacecraft Docking Simulator

*A project by Jacob Thomsen*

[![CI](https://github.com/JayyCub/cFS-Docking-Trick/actions/workflows/ci.yml/badge.svg)](https://github.com/JayyCub/cFS-Docking-Trick/actions/workflows/ci.yml)

A spacecraft rendezvous-and-docking simulator in which a Crew Dragon–style chaser docks to the International Space Station, flown by **real flight software** running on NASA's Core Flight System (cFS). The world it flies in is **NASA Trick** with **NASA JEOD** orbital dynamics: both vehicles in a real Earth orbit, with Earth's gravity field, the atmosphere, the Sun and Moon, and contact physics at the docking interface. Custom C flight apps inside cFS do the navigation, guidance, control and thruster selection; NASA's own apps do fault protection, recording, health monitoring and integrity checking. The two run in lock-step over a framed, CRC-checked UDP link, and a browser console and three.js viewer show what is happening.

The rule that governs everything: **the simulation is only the physical world. All decision-making is flight software.** The sim produces noisy sensor readings and opens valves; cFS has to work out where it is, decide what to do, pick thrusters, and notice when something is wrong.

**[Watch a recorded docking in your browser](https://jayycub.github.io/cFS-Docking-Trick/)**: a flight from a Monte Carlo run, played back in the 3D viewer on a desktop or a phone, with nothing to install.

![Dragon retracting onto the ISS forward port, with simulation truth and flight-software belief side by side](docs/img/Viewer_Wide_Retracting.png)

---

## Highlights

- **Flight software that would fly.** Four mission apps (`sim_io`, `nav`, `gnc_app`, `rcs`) on cFE 7, configured by validated, uplinkable tables. Ten NASA apps alongside them, each doing a real job through mission tables only: LC and SC (fault detection and stored responses), DS (flight recorder), HS (app health), CS (table checksums), HK (vehicle summary packet), MD (memory dwell of GNC internals), MM (memory peek and poke), CF and FM (files). NASA's CI_LAB, TO_LAB and SCH_LAB carry commands, telemetry and the schedule.
- **Navigation from raw sensors.** An inertial attitude MEKF with gyro-bias estimation and a 9-state translation Kalman filter in LVLH, fusing gyro, accelerometer, two-head star tracker, docking LIDAR, GPS and the ISS's state broadcast. Flight software builds its own LVLH frame from that broadcast.
- **A real world to fly in.** JEOD 6-DOF dynamics in J2000 at 200 Hz: GGM05C gravity, MET drag, Sun and Moon, Earth rotation, gravity-gradient torque. A control-moment-gyro ISS, Draco thrusters with rise, tail-off and per-unit errors, propellant that moves the centre of mass.
- **Docking is physics, not a trigger.** A soft-capture ring with guide petals to the docking standard's (IDSS) layout, touching through real contact geometry, load attenuation, three latches that only catch when they line up, then retraction and hard capture.
- **Aborts are a manoeuvre.** ABORT backs away until a closed-form Clohessy-Wiltshire prediction shows the free drift stays clear of the station for an orbit.
- **Verified in layers.** World-model checks against closed-form physics, a 14-step fault-injection smoke test against the real flight executable, a CS→LC integrity test, closed-loop dockings and a dispersed Monte Carlo with a statistical regression gate. CI builds the flight software and flies the smoke test on every pull request and every push to `main`.

---

## Architecture

```mermaid
flowchart LR
    subgraph SIM["NASA Trick + JEOD: the world + vehicle hardware"]
        DYN["JEOD dynamics<br/>ISS · Dragon · capture ring<br/>GGM05C · MET drag · Sun/Moon"]
        SENS["Sensors<br/>gyro · accel · star tracker<br/>LIDAR · GPS · ISS link"]
        RCSM["Draco RCS<br/>16 valves"]
        DOCK["Docking mechanism<br/>petal contact · latches · hooks"]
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
        SVC["DS · HS · CS · HK · MD · MM"]
        SIMIO -- SIM_STATE --> NAV -- NAV_SOLUTION --> GNC -- impulse --> RCS -- valve on-times --> SIMIO
        GNC --> FDIR -- HOLD / ABORT --> GNC
        GNC --> SVC
    end

    subgraph GROUND["Ground (host)"]
        CONSOLE["browser console"]
        VIEW["three.js viewer"]
        CMD["gnc_cmd.py"]
    end

    SENS -- "SIM_STATE · UDP 5005" --> SIMIO
    SIMIO -- "THRUSTER_CMD · UDP 5006" --> RCSM
    CFS -- "telemetry · UDP 2234" --> CONSOLE
    SIM -- "truth · Trick variable server 7777" --> VIEW
    CMD -- "CCSDS commands · UDP 1234" --> CFS
```

Every 0.2 s of simulated time the sim samples its sensors, sends one `SIM_STATE` frame and **waits**; `sim_io` validates it, `nav` estimates, `gnc_app` decides, `rcs` picks valve on-times, and the sim fires them and integrates the next 0.2 s. The arrival of `SIM_STATE` *is* the flight software's clock, so the sim runs as fast as cFS answers (about 29× real time) or paced to the wall clock for watching.

| Real program | This project |
|---|---|
| Flight computer running an RTOS | NASA cFS on Linux in a Docker container |
| Avionics bus and device driver | SimLink (sync word, sequence numbers, CRC-16), owned by one device-I/O app |
| Onboard fault detection and response | LC watchpoints and actionpoints start SC stored sequences: HOLD, or a collision-avoidance ABORT |
| Flight data recorder | DS recorder files, decoded on the ground by `tools/fdr_decode.py` |
| Mission control | A browser console that decodes telemetry and verifies every command, a command line, and the 3D viewer, all built on one mission database checked against the flight-software headers |
| Dragon hold-and-proceed waypoints | Autonomous hold points at 20 m and 3 m, released by GO |

The full tour is in **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**.

---

## Getting Started

### With Docker only

```bash
git clone --recurse-submodules https://github.com/JayyCub/cFS-Docking-Trick.git
cd cFS-Docking-Trick
docker compose up        # then open http://localhost:8080 and press GO
```

Everything runs in one container: the flight software, Trick and JEOD, the console and the viewer. The first start builds the image, which compiles Trick and JEOD from source; allow a while and about 10 GB of disk for it. Later starts take seconds. To work on the simulation, or for the fastest runs, install natively instead:

### Prerequisites for a native install

- macOS (Intel or Apple silicon) with the Xcode command-line tools, or Linux
- **Docker** (cFS runs in a container)
- **NASA Trick 25.1+** and **NASA JEOD 5.4+** built natively: see [docs/OPERATIONS.md](docs/OPERATIONS.md#installing-trick-and-jeod)
- Python 3.10+ (standard library only) and a modern browser

`scripts/env.sh` finds Trick and JEOD (`~/Documents/NASA_Trick_Playground/{trick,jeod}` by default; override with `TRICK_HOME` / `JEOD_HOME`).

### Run it

```bash
git clone --recurse-submodules https://github.com/JayyCub/cFS-Docking-Trick.git
cd cFS-Docking-Trick
./run.sh            # cFS (Docker) + Trick/JEOD sim + console + viewer
```

`run.sh` builds cFS and the sim if needed (the first JEOD build takes about 15 minutes), starts everything in order, waits for lock-step and a valid navigation solution, and opens the console (http://localhost:8080), which shows the 3D view (also on its own page, http://localhost:8080/viewer/). Then:

1. **Press GO** on the console (key `G`). GNC corrects onto the axis, approaches, stops at the 20 m and 3 m hold points (GO at each) and docks. Watch the capture ring take the load, the latches close and the ring retract.
2. **Take the sticks** at any point: WASD/RF and the arrow keys in the viewer put GNC in MANUAL; GO hands control back.
3. **Break something** during the approach: `tools/sim_set.py hw.sensors.imu_fail 1` fails the IMU in the running sim; two seconds later flight software declares navigation lost and LC/SC command the retreat. Set it back to 0, then press FDIR (re-arm) and GO.

`./run.sh --fast` runs the sim as fast as cFS answers. With no Trick install, `python3 ground/console_server.py --demo` shows the console on scripted telemetry at <http://localhost:8081>.

---

## Verification

| Layer | What it shows |
|---|---|
| World-model checks (`tools/check_world.py`) | Free drift matches closed-form Clohessy-Wiltshire to 0.37 m over 10 minutes; angular momentum changes only by the predicted gravity-gradient torque; every sensor's bias and noise matches its spec |
| Compile gates and static analysis | `-std=c99 -pedantic -Wall -Werror`; size and offset asserts on every interface struct, with the sim compiling the flight-software ICD header itself; cppcheck and CodeQL in CI |
| Flight/ground parity tests | The ground's mission database agrees with the flight-software headers and tables: message IDs, layouts, command codes, actionpoints |
| SimLink smoke test (`tools/simlink_smoke.py`) | The real cFS executable against a Python world: 14 steps including link loss, dead thrusters, a failed IMU, a LIDAR jump, overspeed, leaving the corridor, and HOLD after an abort |
| Table integrity (`tools/table_integrity_check.py`) | A byte flipped in a live table with MM is caught by CS and raised by LC |
| Closed loop and Monte Carlo (`tools/monte_carlo.sh`) | Full dockings against the Trick/JEOD world with dispersed start state, mass properties, orbit geometry and hardware errors; compared statistically against a baseline (`tools/mc_compare.py`) |

**Monte Carlo** (20 dispersed cases, December 2026): **20/20 hard-mated, no aborts**. Contact at 0.080 m/s, mid-band of the IDSS docking standard's 0.05–0.10 m/s; lateral miss 1.0 cm mean, 2.2 cm worst; misalignment 0.65° mean, 0.79° worst; hard mate within 0.01° (the model has no manufacturing tolerances); propellant 19.8 kg mean from 25 m. Every IDSS contact condition is met in every case. Details in [docs/ARCHITECTURE.md §13](docs/ARCHITECTURE.md#13-testing).

---

## Documentation

| Document | Contents |
|---|---|
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | The master guide: architecture, frames, every subsystem, fault protection, testing, history |
| [docs/OPERATIONS.md](docs/OPERATIONS.md) | Installing Trick/JEOD, running, commands, events, troubleshooting, known limitations |
| [docs/DEV_REFERENCE.md](docs/DEV_REFERENCE.md) | Control-law detail, parameters, how to change things |
| [docs/SIMLINK_ICD.md](docs/SIMLINK_ICD.md) | The simulation ⇄ cFS interface, byte by byte, and the sensor models |
| [docs/RCS_THRUSTER_REFERENCE.md](docs/RCS_THRUSTER_REFERENCE.md) | Thruster geometry and allocation |
| [docs/DRAGON_MODEL.md](docs/DRAGON_MODEL.md) | Reference images of the Dragon model: orthographic views, close-ups and in the scene |
| [docs/GNC_TUNING_LOG.md](docs/GNC_TUNING_LOG.md) | Why each GNC parameter has its value |
| [CHANGELOG.md](CHANGELOG.md) | What changed, release by release |
| [docs/history/](docs/history/JOURNAL.md) | The project journal and the Unity-era documents |

---

## Repository Layout

```
cFS-Docking-Trick/
├── run.sh          one-command launch
├── fsw/            flight software: cFE/OSAL/PSP and NASA apps (submodules), the four mission apps, rpod_defs (the mission)
├── sim/            the Trick/JEOD simulation and the vehicle hardware models
├── ground/         console server, mission database, command sender, three.js viewer
├── tools/          smoke test, integrity check, closed loop, Monte Carlo, analysis and fault-injection tools
├── tests/          ground and tool unit tests
├── scripts/        environment and container helpers
├── docker/         the flight-software container image
└── docs/           documentation
```

---

## How It Got Here

1. **Unity era (spring–summer 2026).** Unity did physics and rendering, and quietly a lot of the flight software's job.
2. **The realism overhaul (September–October 2026).** Five phases moved every decision into cFS: lock-step SimLink, the `rcs` allocator, LC/SC fault protection, the `nav` filters, the abort manoeuvre.
3. **The Trick/JEOD overhaul (December 2026).** Unity is gone. The world is NASA Trick + JEOD, the frames are right-handed NASA conventions, the sensors report what real ones do, docking is real contact physics, and flight software was adapted to the more realistic world rather than the other way round.
4. **Its own project (December 2026).** The flight software moved into this repository with every NASA component pinned as a submodule, the idle NASA apps were put to work, and CI was added.

The story, with pictures, is in the [project journal](docs/history/JOURNAL.md); the engineering detail in [docs/ARCHITECTURE.md §14](docs/ARCHITECTURE.md#14-how-we-got-here).

---

## License

Apache License 2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE). NASA cFS, Trick and JEOD components keep their own licences, and the 3D models have their own terms: see [THIRD_PARTY.md](THIRD_PARTY.md). The Dragon model's licence is not yet established.
