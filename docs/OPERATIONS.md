# Operations Guide

How to install, build, run and operate the cFS + NASA Trick/JEOD docking simulation.

---

## Everything in Docker

`compose.yaml` runs the whole simulator from one image (`docker/sim.Dockerfile`), with no Trick or JEOD install:

```bash
docker compose up                                                   # fly it: http://localhost:8080
docker compose run --rm rpod tools/closed_loop.sh                   # one unattended docking
docker compose run --rm -e MC_BASELINE=tests/mc_baseline/seeds_1_20.jsonl rpod tools/monte_carlo.sh 1 20
```

- The first command builds the image: Trick at a pinned commit, JEOD 5.4.2, the sim and the flight software, all from source. It needs about 10 GB of free disk. Every core compiles at once by default; `docker compose build --build-arg JOBS=4` leaves some for you.
- After a source change, `docker compose build` again. A ground or docs edit rebuilds no simulator code.
- Logs and results land in `run_logs/` on the host, and `python3 tools/mc_dashboard.py` on the host shows a Monte Carlo flown in the container.
- Inside the image cFS is a plain process beside the sim (`RPOD_NATIVE_CFS=1`), and the build scripts do nothing (`RPOD_PREBUILT=1`): there is no compiler in it.
- The console is published to this machine only. Don't run the container next to a native `./run.sh`: both want port 8080.

The rest of this guide covers the native install.

---

## Prerequisites

| Tool | Purpose |
|------|---------|
| macOS (Intel or Apple silicon) + Xcode command-line tools, or Linux | Host for the simulation, console and viewer |
| Docker Desktop | Runs cFS in a Linux container |
| NASA Trick 25.1+ | Simulation executive (built natively) |
| NASA JEOD 5.4+ | Orbital dynamics models (built by the first sim build) |
| Python 3.10+ | Ground console, tools, Trick input files (standard library only) |
| A modern browser | Ground console and 3D viewer |

### Installing Trick and JEOD

Both live outside this repository. `scripts/env.sh` expects them at `~/Documents/NASA_Trick_Playground/trick` and `~/Documents/NASA_Trick_Playground/jeod`; set `TRICK_HOME` / `JEOD_HOME` before sourcing it to use other locations.

**Trick** needs LLVM/clang ≥ 14 with its static libraries, SWIG 4, Python 3 with headers, and udunits (`brew install swig udunits`). Apple's clang doesn't ship the LLVM libraries Trick's code generator links against, so build or install a full LLVM (this machine uses LLVM 20 in `~/opt/llvm20`). Then:

```bash
git clone https://github.com/nasa/trick.git ~/Documents/NASA_Trick_Playground/trick
cd ~/Documents/NASA_Trick_Playground/trick
./configure --with-llvm=$HOME/opt/llvm20 --with-udunits=$(brew --prefix udunits) --without-x PYTHON_VERSION=3
make
```

Trick's Java tools (`trick-tv`, `trick-dp`) are optional; `scripts/env.sh` sets `JAVA_HOME` if a JDK is installed.

**JEOD** needs no separate build:

```bash
git clone --depth 1 --branch jeod_v5.4.2 https://github.com/nasa/jeod.git ~/Documents/NASA_Trick_Playground/jeod
```

The first `sim/build.sh` compiles JEOD once into its **trickified** library (about 15 minutes); every later sim build links against it (under two minutes for a clean build).

---

## Directory Layout

```
cFS-Docking-Trick/
├── run.sh            ← one-command launch
├── scripts/          ← env.sh (TRICK_HOME / JEOD_HOME), cfs-dev.sh (the cFS container), lib.sh
├── docker/           ← the cFS container image
├── fsw/              ← the flight software, bind-mounted into the container at /cfs
├── sim/              ← Trick/JEOD simulation (build with sim/build.sh)
├── ground/           ← console server, mission database, command sender, viewer
├── tools/            ← tests, Monte Carlo, fault injection, log readers
└── tests/            ← ground and tool unit tests
```

The full map is in [ARCHITECTURE.md §15](ARCHITECTURE.md#15-repository-map).

### Ports

| Port | Direction | Purpose |
|------|-----------|---------|
| 5005/udp | Mac → container | `SIM_STATE` (sensor readings) from the sim to cFS SIM_IO |
| 5006/udp | container → Mac | `THRUSTER_CMD` from cFS to the sim, via `host.docker.internal` |
| 1234/udp | Mac → container | Ground commands into CI_LAB |
| 2234/udp | container → Mac | TO_LAB telemetry to the ground console |
| 2235/udp | Mac, local | Copy of the telemetry the console relays to the ground tools while it runs |
| 7777/tcp | Mac | Trick variable server (viewer, `tools/sim_set.py`) |
| 8080/tcp | Mac | Ground console and viewer |
| 8090/tcp | Mac | Monte Carlo dashboard (`tools/mc_dashboard.py`) |

---

## Running: one command

```bash
./run.sh             # real time, for watching
./run.sh --fast      # as fast as cFS answers (~29x real time)
./run.sh --scenario thruster_out    # another start or a failure (below)
```

It runs, in order, waiting for a real signal from each stage:

1. **cFS** in Docker (builds it first: the Docker image once, then the flight software, about 1.5 minutes from scratch).
2. **The ground console**, then re-sends the telemetry-enable command until telemetry flows.
3. **The simulation**: `sim/build.sh` (a no-op if nothing changed), then `RUN_nominal`. The sim holds at t = 0 until cFS answers, so the vehicle never drifts off its start pose.
4. Waits for **lock-step** and a **valid NAV solution**. The console page, with the 3D view in it, opens at step 2.

Guidance stays inhibited until you send GO. Ctrl+C stops everything. Logs: `run_logs/run_<stamp>_{cfs,console,sim,sim_build}.log`. `RPOD_NO_BROWSER=1` skips opening browser tabs.

### Scenarios

A scenario sets where Dragon starts and which hardware fails on the way in. Flight software is told nothing: it has to notice and cope, or abort.

| Name | What happens | Expected |
|---|---|---|
| `nominal` | 25 m, everything working (the default) | Docks |
| `far_start` | Starts 55 m out and about 7 m off the docking axis | Docks |
| `long_approach` | Starts 235 m out on the docking axis; one more stop, at 220 m, needs GO. About 25 minutes | Docks |
| `thruster_out` | One of the four forward-pushing Dracos stops firing at 300 s, on the approach | Fault protection holds and waits for you |
| `thruster_stuck_open` | One of the Dracos that brake Dragon jams open at 300 s, on the approach | RCS names it (event 12), closes its isolation valve (event 13) and docks without it |
| `thruster_no_shutoff` | The same, with the isolation valve jammed too | Dragon hovers off the port, burning about 0.7 kg/s, until you send `abort` |
| `thruster_slow` | One of the forward-pushing Dracos opens and closes 0.1 s late, from 60 s | Docks |
| `lidar_dropout` | LIDAR blind for 15 s from 300 s, on the approach | Docks |
| `lidar_loss` | The LIDAR dies for good at 300 s, on the approach | Docks on the camera |
| `lidar_camera_loss` | LIDAR and docking camera both die for good at 300 s, on the approach | Aborts and retreats |
| `gps_outage` | Dragon's GPS receiver off from 60 s | Docks |
| `star_tracker_outage` | No star tracker from 250 s to 370 s, on the approach | Docks |
| `imu_failure` | The inertial unit dies at 300 s, on the approach | Aborts and retreats |
| `undock` | Starts docked; you arm and undock | Backs away and coasts clear of the station |

`./run.sh --list-scenarios` prints this list. A console started by `run.sh` can also pick one ([below](#the-console-page)): `run.sh` restarts the flight software and the simulation with it, and the console stays up. Each restart gets its own logs (`run_<stamp>_2_cfs.log` and so on).

`tools/run_scenarios.py` flies them all unattended and checks each against its expected ending. To add a scenario, add an entry to `sim/SIM_rpod/Modified_data/scenarios.py`; every tool reads that file.

## Running by hand

```bash
# 1. cFS
scripts/cfs-dev.sh bash -c 'make && cd build/exe/cpu1 && exec ./core-cpu1'

# 2. ground console (new terminal)
python3 ground/console_server.py           # http://localhost:8080, viewer at /viewer/
python3 ground/console_server.py --demo    # scripted telemetry, no cFS or sim needed; http://localhost:8081

# 3. simulation (new terminal)
source scripts/env.sh
sim/build.sh
cd sim/SIM_rpod && ./S_main_*.exe RUN_nominal/input.py
```

Simulation switches (environment variables, see the top of `RUN_nominal/input.py`):

| Variable | Effect |
|---|---|
| `RPOD_REALTIME=1` | Pace the sim to the wall clock |
| `RPOD_STOP=<s>` | Stop time (default 3600 s) |
| `RPOD_NO_CFS=1` | Run the world without flight software (valves closed): dynamics checks, viewer work |
| `RPOD_SEED=<n>` | Monte Carlo case: dispersed start, mass properties, orbit geometry, hardware errors |
| `RPOD_FAILURES=1` | With `RPOD_SEED`: one random hardware failure at a random time |
| `RPOD_SCENARIO=<name>` | Start pose and failures ([Scenarios](#scenarios)); combines with `RPOD_SEED` |
| `RPOD_CFS_HOST`, `RPOD_VS_PORT` | Where SIM_IO is; variable-server port |

**Rebuild the sim** with `sim/build.sh` after any change under `sim/`. It switches to a clean build by itself when a header or `S_define` changed (an incremental build would leave Trick's generated member offsets stale, and the sim would silently read and write the wrong memory). Input-file (`Modified_data/*.py`) changes need no rebuild. **Rebuild cFS** after C changes with `scripts/cfs-dev.sh make` (the flight build goes to `fsw/build/exe/cpu1`); table `.c` files are rebuilt the same way. `CFS_NO_PORTS=1 CFS_CONTAINER=cfs-build scripts/cfs-dev.sh make` builds next to a running cFS without fighting it for the ports.

---

## Flying

```bash
python3 ground/gnc_cmd.py go        # or press GO (key G) on the console
```

cFS logs:

```
GNC_APP: GO — guidance ENABLED, starting from CORRECT
GNC mode: CORRECT → APPROACH (lat=0.05m rng=24.31m ...)
```

GNC will:
1. Enter **CORRECT**: drive the docking port onto the approach axis, holding range.
2. Go to **APPROACH** once on the axis and steady; close at up to 0.3 m/s (0.1 m/s after the 20 m hold point). A start beyond 220 m also stops there and waits for GO.
3. **HOLD** automatically at 20 m and 3 m and wait for `go`.
4. Close to contact at about 0.08 m/s. The capture ring takes the load, the three latches catch (**soft capture**), and GNC goes **DOCKED** and stops firing.
5. The mechanism then settles, retracts the ring and closes the hooks (**hard mate**) on its own, about 80 s later. Watch it in the viewer: the `dock` badge goes CONTACT → SOFT CAPTURE → RETRACTING → HARD MATED.

### The console page

http://localhost:8080 is the one page to fly from. The links at the top of every page go to **Fly** (this page), **3D view** (the viewer by itself) and **Monte Carlo** (past runs).

| On the page | What it does |
|---|---|
| **Scenarios** | Names the scenario being flown and lists them all, each with its expected ending. **Restart with this scenario**, then **Yes, discard this flight**, replaces the flight. Until the new flight's telemetry arrives the badge reads RESTARTING, the numbers are dimmed and they are the old flight's: wait before commanding. Only a console started by `run.sh` can restart |
| **3D view** | The viewer as a box among the others: **S M L** sizes it, **▲ ▼** move it between the sections, **Hide** removes it (nothing is rendered while hidden), **Full page** opens `/viewer/`. The browser remembers the choice. It starts hidden on a phone-width screen |

**Thruster failures.** The **Thruster failures** button opens a panel that makes Draco thrusters weak or dead in the running simulation. Flight software is not told: it has to notice from how Dragon moves.

1. Press **Unlock**. The panel is locked on every page load, against accidents only.
2. Move a thruster's slider (sent when you let go), or press **Kill** for 0 %. T04–T07 push Dragon forward; T08–T15 brake it and turn it. T00–T03 are not used and cannot be set.
3. **Restore all** returns every thruster to 100 %. After an automatic HOLD, press GO to continue.

**Stop using** is the other half: a command to flight software to do without that thruster, which it cannot work out for itself. It spreads the work over the others and stops wasting propellant. It needs no unlocking, because it fails nothing, and **Use again** undoes it. Flight software refuses it if the other thrusters could not push and turn Dragon every way (12 pairs, such as T04 with T05); then the answer is ABORT. A restarted simulation starts with every thruster in use. From a terminal: `gnc_cmd.py thruster-out 8`, `thruster-in 8`.

**Close valve** shuts the thruster's isolation valve, which stops it even if its own valve is stuck open. Flight software does this by itself for a thruster it finds stuck open; **Open valve** undoes it.

Each row shows what the simulation reports, not what was asked for. Locking or closing the panel, or leaving the page, changes nothing in flight: degraded thrusters stay listed beside the button until they are restored or a new flight starts. A thruster turned off by a scenario reads "failed by scenario", and **Restore all** does not bring it back. Never use the panel while a Monte Carlo is running.

Flight software judges only thrust along the docking axis, and acts on it only in APPROACH: three judged cycles in a row with less than half the expected change in speed cause a HOLD. A thruster that is only weak may never be noticed.

**Many failures, unattended.** `tools/thruster_failures.py` flies a list of thruster failures one after another (about a minute each, 47 flights by default) and judges each one from the truth recording: UNSAFE, GAP (safe, but not noticed or wasting propellant), OK, or ERROR (the flight did not test the failure). `--list` shows them, names pick some of them, and `--runs 1` flies each once. The table goes to `run_logs/thruster_failures_<stamp>/report.md`, next to every flight's recording. `--report DIR` judges a finished set again without flying. To add a failure, add an entry to `CASES` in the script. Nothing else may be flying at the same time.

**Keys and the 3D view.** The console's shortcuts (`G` GO, `H` HOLD, `A` ABORT, …) work wherever the focus is, including after a click on the 3D view. The same letters fly the vehicle, so in the box the hand controllers have to be taken first:

| Focus | Letter keys | `1`–`5` | Arrows | `Esc` |
|---|---|---|---|---|
| Console page | console shortcuts | nothing | scroll | closes a tip or window |
| 3D box, controls **not** taken | console shortcuts | cameras | nothing | nothing |
| 3D box, **Take hand controls** pressed | fly Dragon (`G`: debug geometry). No console command is sent | cameras | pitch and yaw | releases the controls |

Releasing, clicking anywhere outside the box, switching tab or window, hiding the box or leaving the page centres the sticks and gives the shortcuts back. The command buttons work at all times. A held shortcut key sends its command once.

The full-page viewer (`/viewer/`) is unchanged: its keys always fly, and it has no console shortcuts.

### The viewer

http://localhost:8080/viewer/ (opened by `run.sh`), or the box on the console page.

| Key | Action |
|---|---|
| `1`–`5` | Cameras: chase, Dragon docking camera, ISS port camera, wide, free orbit (mouse) |
| `G` | Show the contact geometry the sim uses (petals, rims, hull capsules) and frame axes |
| `W` / `S` | Translate forward / aft (body ±Z) |
| `A` / `D` | Translate left / right (body ±X) |
| `R` / `F` | Translate up / down (body ±Y) |
| `↑` / `↓` | Pitch |
| `←` / `→` | Yaw |
| `Q` / `E` | Roll |

The flight keys are the **crew hand controllers**. They don't fire thrusters directly: the viewer sends the stick state to the sim, which sends it to cFS in every `SIM_STATE`, and any deflection hands control to the crew (GNC → **MANUAL**) from any undocked phase. Translation keys are an acceleration command; rotation keys are a rate command with **rate hold**. Send `go` to hand control back to the autopilot.

The left HUD panel is simulation truth; the right is flight software's belief (from telemetry; the console's box leaves it out, and its **truth** button shows or hides the left one). The top bar shows sim time, GNC phase, mechanism state, lock-step round-trip time, and whether the station is in sunlight or eclipse.

#### Manual docking score

A flight the crew is flying at first contact is scored, on the ground only: the score and the sim's truth never go to flight software.

While the GNC is in MANUAL and nothing has touched, a strip under the top bar (above the camera buttons on a narrow full page) shows closing rate, lateral offset, tilt (pitch/yaw) and roll against the limits at contact, each with `✓ OK`, `▲ HIGH`, `▼ LOW` or `▼ SLOW`. At first contact the scorecard opens. **close** or `Esc` closes it, and **score** in the top bar brings it back. A new flight clears it.

| At first contact | Limit | Points | Taken from |
|---|---|---|---|
| closing rate | 0.05–0.10 m/s | 30 | latched by the sim |
| lateral offset | 0.10 m | 25 | latched by the sim |
| lateral rate | 0.04 m/s | 15 | last streamed frame before contact |
| pitch/yaw angle | 4° | 10 | last frame |
| roll angle | 4° | 5 | last frame |
| pitch/yaw rate | 0.20°/s | 10 | last frame |
| roll rate | 0.20°/s | 5 | last frame |

The limits are `tools/mc_verify.py`'s. A criterion earns all its points at the ideal (zero, or 0.075 m/s for the closing rate), falling evenly to half at the limit, and none outside it. The score is the points earned as a share of 100. Outside any limit the flight is a **FAIL** (grade F), whatever the score; otherwise A from 90, B from 80, C from 70, else D. If the last frame is missing or more than 0.5 sim s old, its criteria are shown as not judged and the score is over the rest.

Flying time and propellant since the takeover are shown but not scored, since they depend on where the crew took over. GO hands the vehicle back and restarts them. They read "not known" if the page was opened after the takeover.

There is no score if the autopilot flew the contact, if the page was opened after contact, or in a replay. The five best passes with every criterion judged are kept in the browser (`localStorage`).

### Replaying a run as a web page

`tools/make_replay.py` turns a truth recording into a static page that plays the docking in the 3D view, with no sim, console or other server code behind it:

```bash
python3 tools/make_replay.py run_logs/mc_<stamp>/seed_1/log_rpod.trk --site /tmp/replay
python3 -m http.server -d /tmp/replay 8765      # then open http://localhost:8765/
```

`-o replay.json` writes only the data. The sim log and flight recorder files that `tools/closed_loop.sh` leaves beside a recording are used automatically (`--log` and `--fdr` name others). `--rate` sets the samples per sim second (5) and `--tail` how long after hard mate to keep (60 s; negative keeps everything). The site is about 12 MB, mostly the ISS model, with about 1 MB of replay data. It uses only relative URLs, so it works under a sub-path, and it carries the licence files its contents need. It must be served over HTTP: browsers do not load JavaScript modules from a file path. The tool only writes files; it publishes nothing.

The public copy, <https://jayycub.github.io/cFS-Docking-Trick/>, is GitHub Pages serving the `gh-pages` branch, which holds only a generated site. To update it, replace that branch's contents with a new `--site` folder and push.

On the page: play/pause (`Space` or `K`), the scrub bar, `←` / `→` to step 5 s (30 s with `Shift`), speeds 1×, 5× and 20×, the cameras (`1`–`5`) and `G`. On a narrow screen the truth panel is behind the **data** button. `?t=475` in the address opens paused at that sim time, `?speed=1` sets the speed and `?cam=wide` the camera.

The vehicle poses, ranges, rates, loads, docking mode and GNC phase are the recorded ones. A recording lacks some of what the live view receives:

| On the replay page | Source |
|---|---|
| Vehicle positions | derived from the recorded CoM position, attitudes and port offset |
| Ring retraction, capture latches | derived from the recorded docking mode and the mechanism's settings |
| Sunlight direction | computed for the sim's epoch in the recorded orbit frame (about half a degree) |
| Thruster plumes | the valve on-times flight software **commanded**, from the flight recorder, scaled by the recorded thruster health; none without it |
| Soft-capture ring deflection, ISS saturation and desaturation flags, hand controllers, the flight-software column | not shown |

The converter reads the geometry, docking settings and epoch from the checkout it runs in, so use the version of the repository that made the recording.

### Fault injection

`tools/sim_set.py` sets (or reads) any simulation variable in the running sim through the Trick variable server:

```bash
tools/sim_set.py hw.sensors.imu_fail 1     # IMU stops reporting  -> NAV lost -> LC AP2 -> ABORT
tools/sim_set.py hw.sensors.rps_fail 1     # LIDAR blind          -> NAV uses the docking camera
tools/sim_set.py hw.sensors.cam_fail 1     # camera off too       -> relative GPS; ABORT after 30 s
tools/sim_set.py hw.sensors.st_fail 1      # star trackers off    -> attitude on the gyro alone
tools/sim_set.py hw.sensors.iss_link_fail 1  # no ISS broadcast   -> LVLH lost after 30 s
tools/sim_set.py "hw.rcs.health[5]" 0.7    # Draco T05 at 70 % (0 = dead, 1 = healthy), as the console's panel does
tools/sim_set.py "hw.rcs.enabled[5]" 0     # Draco T05 fails closed (flight software doesn't know)
tools/sim_set.py "hw.rcs.stuck_open[8]" 1  # Draco T08 jams open; RCS closes its isolation valve
tools/sim_set.py "hw.rcs.isol_stuck[8]" 1  # ... unless that is jammed as well (set it first)
tools/sim_set.py "hw.rcs.open_delay_s[4]" 0.05   # Draco T04 opens 50 ms late (0 to 0.1; close_delay_s likewise)
tools/sim_set.py docking.mech.mode         # read a value
```

Set a fault back to 0 to clear it. After an automatic response, `rearm` and `go`.

---

## Ground Commands

Every command is a button on the console (with a key), or can be sent from a terminal with `ground/gnc_cmd.py`. cFS must be running. Both read the command dictionary in `ground/mission_db.py`; `python3 ground/gnc_cmd.py --list` prints it.

```bash
python3 ground/gnc_cmd.py <command>
```

| Command | Effect |
|---------|--------|
| `noop` | Heartbeat. Verifies the command link is alive. Increments CmdCount in HK. |
| `reset` | Zeros HK counters (CmdCount, CmdErrCount, SimStateCount). |
| `hold` | Freeze at the current range: GNC station-keeps, no axial closure. Refused while docked or during the abort manoeuvre. Sent while guidance is inhibited (at boot or after an abort) it is recorded, but nothing fires until `go`. Sent while NAV has no usable relative solution, the hold range is set once NAV becomes valid. |
| `go` | Release a `hold`, a hold point, MANUAL, or the ABORT latch (set at boot and by `abort`). Resumes guidance from CORRECT. |
| `abort` | **Collision-avoidance manoeuvre.** GNC enters DEPART: it backs away along the docking axis (at least 0.1 m/s, more if needed so the free drift stays clear of the station; the full 0.3 m/s if navigation can't check that), then coasts in IDLE. `go` is refused until the manoeuvre finishes; after that, nothing fires until you send `go`. |
| `undock-arm` | Docked at hard mate: allows `undock` for the next 30 s of simulated time. `hold`, `go` or `abort` cancels it. |
| `undock` | Opens the docking hooks. Springs push Dragon off; after 10 s without thrust it backs away to 20 m, burns, and coasts in IDLE. `abort` stops it: still docked before the hooks open, a retreat after. `go` is refused from then on, because the docking ring is retracted. |
| `rearm` | Re-arm fault protection (SC RTS 4) after an automatic ABORT or HOLD. See [Fault Protection](#fault-protection). |
| `trace-on` / `trace-off` | Show / hide the per-cycle `GNC #` line in the cFS console (EVS DEBUG events for GNC_APP). |
| `nav-reset` | Drop NAV's translation filter; it re-initialises from the next LIDAR fix (or relative GPS). NAV also does this by itself after 2 s of LIDAR fixes it disagrees with. |
| `thruster-out N` / `thruster-in N` | Stop using thruster N (4 to 15), or use it again. Refused if the rest could not control Dragon. |
| `isolate N` / `deisolate N` | Close thruster N's isolation valve, or open it again. RCS closes the one of a stuck-open thruster by itself. Closing is refused as above, unless the thruster is stuck open. |
| `tlm-enable` | Tell TO_LAB where to send telemetry (the console does this at start). |

The console verifies each command it sends: it watches for the matching event or counter change and marks the command accepted, rejected or unverified.

### Undocking

After a hard mate, or from the start with `./run.sh --scenario undock`:

1. Press **ARM** on the console (or `gnc_cmd.py undock-arm`). The line under the buttons says it is armed.
2. Press **UNDOCK** within 30 s. The hooks take 10 s to open; **ABORT** still stops it.
3. Watch it leave: released, no thrust for 10 s, backing away (about 4 minutes to 20 m), a short burn, IDLE. *Free-Drift Closest* shows it stays clear.

There is no second docking in the same flight.

### Typical Sequence

```bash
# Confirm command link
python3 ground/gnc_cmd.py noop

# Start guidance (required after every cFS restart)
python3 ground/gnc_cmd.py go

# Pause at any point during approach
python3 ground/gnc_cmd.py hold

# Resume
python3 ground/gnc_cmd.py go

# Emergency stop
python3 ground/gnc_cmd.py abort

# Resume after abort
python3 ground/gnc_cmd.py go
```

### What GO Accepts / Rejects

GO is valid in HOLD, in MANUAL, or when the ABORT latch is set (startup or after an abort manoeuvre). Otherwise it is rejected with an error event and GNC's command-error counter goes up:

```
GNC_APP: GO rejected — guidance already active (phase=2)
GNC_APP: GO rejected — abort manoeuvre in progress
GNC_APP: GO rejected — turning at 1.52 deg/s; stop the turn in MANUAL first
```

The last one means Dragon is turning faster than 0.3°/s on some axis, usually after an ABORT with failed thrusters. Take the hand controllers, let go of the sticks (MANUAL then holds a zero turn rate), and send GO once the rate is down. If the rate does not come down, Dragon has lost too many thrusters to be flown.

---

## EVS Log Reference

The cFS EVS log (printed to the terminal running `./core-cpu1`) is the primary diagnostic tool.

| Event | EID | Meaning |
|-------|-----|---------|
| `GNC_APP initialized...` | 1 | App started OK. Guidance is pre-latched. |
| `SIM_IO: listening for SimLink frames on port 5005` | SIM_IO 5 | Recv socket bound. Frames can now arrive from the sim. |
| `RCS initialized: ...` | RCS 1 | Thruster table loaded; allocation ready. |
| `GNC #N [PHASE] Rng=... P=... L=...` | 2 | One per lock-step cycle, only after `trace-on` (DEBUG). Phase, nav state, and the impulse requested from RCS. |
| `GNC mode: X → Y` | 11 | Phase transition. Includes lateral offset and range at the moment of transition. |
| `GNC_APP: NOOP` | 12 | NOOP received and accepted. |
| `GNC_APP: counters reset` | 13 | RESET_COUNTERS accepted. |
| `GNC_APP: HOLD — station-keep at X m (await GO)` | 14 | HOLD accepted. Range shown for reference. Variants: `no usable relative nav; hold range set when NAV is valid`, then `relative nav usable, station-keep at X m`; and `HOLD with guidance inhibited — no thrust until GO` when the ABORT latch is set. |
| `GNC_APP: GO — guidance ENABLED` | 15 | GO accepted. |
| `GNC_APP: *** ABORT *** collision-avoidance manoeuvre …` | 16 | ABORT accepted: DEPART phase, retreating. Severity = CRITICAL. |
| `GNC_APP: abort manoeuvre complete — X m/s …, free drift passively safe` | 31 | The retreat is done and the predicted free drift stays at least 10 m from the port for an orbit. GNC is now IDLE; send `go` to start over. |
| `GNC_APP: undocking ARMED`, `UNDOCK — opening the hooks`, `released`, `backing away`, `departure burn`, `undocking complete` | 32 | The steps of an undocking, in order. |
| `GNC_APP: HOLD POINT 0 — braking to ...` | 34 | Far hold point (220 m), only on an approach that started outside it. |
| `GNC_APP: UNDOCK rejected — …`, `hooks not open after 60 s`, `released after the undocking was given up` | 33 | The undocking was refused, timed out, or ended in a retreat. |
| `GNC_APP: cmd len err` | 17 | Command packet had wrong byte count. |
| `GNC_APP: invalid command code` | 18 | Unknown function code received. |
| `GNC_APP: parameter table updated` | 19 | An uplinked table image was activated — new gains are live. |
| `GNC_APP: HOLD POINT 1 — braking to ...` | 21 | Autonomous outer hold point (20 m default) reached during APPROACH. |
| `GNC_APP: HOLD POINT 2 — braking to ...` | 22 | Autonomous inner hold point (3 m default) reached during APPROACH. |
| `SIM_IO: rejected N-byte frame (bad ...)` | 6 | The sim and cFS disagree on the SimLink format — rebuild both (`sim/build.sh`, `scripts/cfs-dev.sh make`) from the same commit. |
| `NAV: translation filter initialised from LIDAR at range X m` | NAV 9 | First LIDAR fix (or after `nav-reset`); NAV can also initialise from relative GPS. Relative nav becomes VALID a few seconds later, once the velocity estimate has converged. |
| `NAV: relative nav VALID / INVALID …` | NAV 11 | Whether GNC may steer on NAV's position and velocity. INVALID = translation coasts (attitude is still held). |
| `NAV: filter disagreed with LIDAR … re-initialised` | NAV 10 | 10 LIDAR fixes in a row failed the innovation gate, so NAV trusted the sensor again. Should not happen in a nominal run; look for a sensor fault or a bad ISS broadcast. |
| `NAV: LIDAR tracking / lost the target port` | NAV 13 | Target port entered or left the LIDAR's field of view or range (0.3–250 m). Inside 0.3 m NAV dead-reckons on the IMU. |
| `GNC_APP: NAV relative solution NOT usable — translation coasts` | 30 | GNC's side of NAV 11. Its `usable` partner follows when NAV recovers. |
| `GNC_APP: CREW MANUAL TAKEOVER (hand controller)` | 29 | A hand-controller key was pressed in the viewer; GNC is flying the sticks (MANUAL) until GO. |
| `GNC_APP: sim link restored at Seq N after N s` | 28 | SIM_STATEs are flowing again after a gap. Guidance stays however FDIR left it. |
| `SC 73: RTS Number 001 Started` … `LC 28: Set LC state command: new state = 1` | — | Boot: fault protection armed. If these are missing, FDIR is off. |
| `LC 1000: GNC sim link loss: ABORT : AP = 0 …` | LC 1000 | Fault protection saw ≥ 2 s of sim silence and started RTS 2 (GNC ABORT). |
| `LC 1001: Axial under-delivery: HOLD : AP = 1 …` | LC 1001 | Axial burns delivered < 50 % of predicted Δv for 3 cycles on approach; RTS 3 (GNC HOLD). |
| `LC 1002: Relative navigation lost: ABORT …` | LC 1002 | NAV's relative solution was good, then unusable for 2 s in APPROACH or 10 s in CORRECT or HOLD; RTS 2 (GNC ABORT). 30 s without a LIDAR or camera fix has this effect. |
| `LC 1003: LIDAR fixes rejected: HOLD …` | LC 1003 | 5 LIDAR fixes in a row failed NAV's gate during APPROACH; RTS 3 (GNC HOLD). |
| `NAV: no LIDAR fix — navigating on the docking camera …` / `NAV: back on the LIDAR` | NAV 20 | The LIDAR gave no usable fix, so the camera supplies the position; or the LIDAR is back. The console shows it as Position Source. |
| `NAV: ISS attitude correction at its limit …` | NAV 18 | The LIDAR and the station's broadcast attitude disagree by more than the 0.5° NAV will correct. Drift and building errors do not reach it; look for a misaligned LIDAR or a bad ISS broadcast. |
| `NAV: attitude filter initialised from the star tracker` | NAV 16 | First attitude fix. The gyro bias estimate settles over the first minute or two. |
| `LC 1004: Approach overspeed: HOLD …` | LC 1004 | Closing faster than the approach envelope for 5 cycles; RTS 3 (GNC HOLD). |
| `LC 1005: Out of corridor: ABORT …` | LC 1005 | Outside the approach cone for 5 cycles while inside 20 m; RTS 2 (GNC ABORT → retreat). |
| `LC 1006: Table checksum miscompare …` | LC 1006 | AP 6, the CS chain below. Monitor only: nothing is commanded. |
| `LC 1007: Attitude control lost: ABORT …` | LC 1007 | Attitude error above 12° for 5 cycles after settling, or turning faster than 2.5°/s; RTS 2 (GNC ABORT → retreat). Usually failed thrusters. GNC refuses GO while Dragon is turning faster than 0.3°/s; find out why before you send it. |
| `RCS: high propellant use — X kg in the last 300 cycles …` | RCS 9 | More than 9 kg commanded in 60 s; healthy flights stay under 6.4 kg. An alert only: nothing is commanded. Usually the thrusters are fighting a failed one. A second event 9 says when use is back to normal. If you know which one failed, take it out of use. |
| `RCS: T08 out of use (out of use: 0x0100)` | RCS 10 | `thruster-out` accepted. `RCS: T05 not changed — the rest could not control the vehicle` is a refusal. |
| `RCS: T08 looks weak — delivers about 3 % of its commanded thrust` | RCS 11 | Flight software's own finding, from the IMU. An alert only. Take the thruster out of use with `thruster-out 8`, then GO if Dragon is holding. It cannot judge a thruster that does not fire, while Dragon turns faster than 2°/s, or during contact, and may miss one at 70 % or more. `RCS: T08 delivers its thrust again` clears it. |
| `RCS: T08 looks stuck open — it fires without being commanded` | RCS 12 | Found from the IMU, usually within 3 s. RCS closes the thruster's isolation valve in the same cycle (event 13). `RCS: T08 no longer fires by itself` follows about a second later: the valve worked. If it does not follow, guidance is fighting the thruster and may hold off the station until the tank is empty: decide on `abort` early, and expect Dragon to spin up after the retreat. |
| `RCS: T08 isolation valve CLOSED — flying on without it (isolated: 0x0100)` | RCS 13 | Closed by RCS after event 12, or by you (`isolate 8`). The others share its work. It stays closed until `deisolate 8`; if the thruster is still stuck open, RCS closes it again. `isolation valve not moved — the rest could not control the vehicle` is a refusal. |
| `LC 60: AP failed while passive` | LC 60 | The fault is still present but the response already ran. Run `rearm` once recovered. For AP = 6 this is the table-checksum alert, which is always passive. |
| `CS 29: Checksum Failure: Table T, Expected …, Calculated …` | CS 29 | Table T changed in memory without a table load (corruption). LC AP6 reports it. If you loaded T on purpose, send CS "Recompute Table" for it: CS keeps the old reference until then. |
| `HS …: App Monitor Failure: APP:(NAME): Action: Event Only` | HS | A flight app stopped running (hung), not just a paused sim. |
| `HS …: Error in system monitor initialization` | HS | Expected under Docker Desktop: see [Known limitations](#known-limitations). |

---

## Fault Protection

cFS watches for these faults on its own (LC decides, SC responds). The response is the same command you would send, and it arrives as an event in the log and on the ground console's FDIR panel:

| Fault | Detected when | Automatic response |
|-------|---------------|--------------------|
| Sim link loss | No SIM_STATE for 2 s while not docked and not already aborted (fires about 4 s after the sim stops) | **ABORT** |
| Axial thruster under-delivery | During APPROACH, 3 cycles in a row where the accelerometer measures less than half the Δv the axial burns should have given | **HOLD** |
| Relative navigation lost | NAV's relative solution, once good, unusable for 10 cycles (2 s) in a row in APPROACH, or 50 (10 s) in CORRECT or HOLD. NAV also calls it unusable 30 s after the last LIDAR or camera fix | **ABORT** |
| LIDAR disagreeing on approach | During APPROACH, 5 LIDAR fixes in a row rejected by NAV's innovation gate | **HOLD** |
| Approach overspeed | During APPROACH or HOLD, closing faster than the approach envelope (0.36 m/s beyond 20 m, tapering to 0.15 m/s inside 10 m) for 5 cycles | **HOLD** |
| Out of the approach corridor | Inside 20 m, outside the 15° approach cone for 5 cycles | **ABORT** |
| Attitude control lost | During CORRECT, APPROACH or HOLD, an attitude error above 12° for 5 cycles, once Dragon has been within 6° since GO; or, at any time in those phases, a turn rate above 2.5°/s for 5 cycles | **ABORT** |
| High propellant use | More than 9 kg commanded in the last 60 s | none: an alert for the ground (RCS event 9, red tile on the console) |
| Table corrupted | CS finds a checksummed table that no longer matches its reference | none: an alert for the ground (AP 6 is monitor-only) |

Every ABORT, automatic or yours, is now an active **collision-avoidance manoeuvre** (DEPART on the console): the vehicle backs away along the docking axis and only then coasts. Watch the FDIR panel's *Free drift: closest approach*. It's GNC's prediction of how close the port would come if every thruster stopped now, and the retreat continues until it reads 10 m or more.

After an automatic response, recover the way you would from your own ABORT or HOLD (fix the cause, then `go`), **and** send `python3 ground/gnc_cmd.py rearm`. A response only fires once until it is re-armed. The ground console's FDIR panel shows each response as `ACTIVE` (armed) or `PASSIVE` (fired, needs re-arm). Stopping or freezing the sim for more than a few seconds while guidance is active counts as link loss by design. Expect an ABORT when it resumes.

How it works and how to change it: [DEV_REFERENCE.md, *Fault Protection*](DEV_REFERENCE.md#fault-protection).

---

## Navigation

cFS does its own navigation. The sim sends raw sensor readings (gyro, accelerometer Δv, two-head star tracker, LIDAR range/bearing/pose, GPS, the ISS state broadcast, mechanism switches) and the cFS **NAV** app works out everything else, starting with where LVLH is: it builds the LVLH frame from the ISS's broadcast state vector. Consequences for flying:

- **GNC needs a few seconds after start.** NAV initialises attitude from the star tracker and position from the first LIDAR fix, and reports relative nav VALID once its velocity estimate has converged (a few seconds at 25 m). Until then a GO only holds attitude.
- **The viewer shows both sides.** Its truth column is the simulation; its flight-software column is what NAV believes. They agree to 1–3 cm on approach.
- **Star tracker heads get blinded.** Depending on where the station is in its orbit, the Sun can fall inside a head's 26° exclusion cone. The sensor switches heads; if both are blind, NAV carries attitude on the gyro with its estimated bias. The viewer shows which head is in use.
- **After capture** the LIDAR is inside its 0.3 m minimum range, so NAV uses the docking camera (NAV event 20 can come and go around 0.3 m). Without the camera it goes invalid, which is harmless once docked. It restarts its filter at an undocking.

The ground console's NAV panel shows validity, the σ's, LIDAR fixes used/rejected, the last innovation (under about 3 σ is normal), and NAV's bias estimates. The sim's true biases are about 0.3–0.4 °/h and 2–3 µg; NAV's estimates drift toward them over a few minutes. To test degraded modes, fail a sensor in the running sim (see [Fault injection](#fault-injection)).

---

## Flight Data

- **Ground console** (`python3 ground/console_server.py`, http://localhost:8080) writes every per-cycle STATE packet to `run_logs/gnc_state_<time>.csv`.
- **Onboard recorder (DS)** writes `/cf/fdr_gnc<seq>.dat` (STATE, NAV solution, valve commands, GNC/NAV/RCS/SIM_IO/LC/SC HK) and `/cf/fdr_evs<seq>.dat` (all events). Each run overwrites the previous one, so fetch the files first to keep them. Downlink them the flight way, over the telemetry link with CFDP, then decode:

```bash
python3 tools/fm.py ls                          # what is onboard (FM)
python3 tools/cfdp_get.py --close-ds --fdr      # DS closes its files, CF sends each one -> run_logs/downlink/
python3 tools/fdr_decode.py run_logs/downlink/fdr_gnc00000001.dat
# -> .gnc_state.csv, .nav_solution.csv, .thruster_cmd.csv, .gnc_hk.csv, .nav_hk.csv  (fdr_evs -> .events.txt)
```

  The files are also visible on the host in `fsw/build/exe/cpu1/cf/`, since the container mounts `fsw/`.
- **Flight-software memory** can be read by symbol through MM: `python3 tools/mm.py peek GNC_APP_Data+0x10`, `dump NAV_Data 64`, `lookup RCS_Data`. `poke` writes to the running flight software and needs `--confirm`.

- **Vehicle summary and GNC internals.** TO_LAB also downlinks HK's 1 Hz `RPOD_SUMMARY` packet (0x089C) and MD's 1 Hz dwell of `GNC_APP_Data` internals (0x0891); `ground/mission_db.py` decodes both (`decode_md_gnc_dwell`).
- **Simulation truth** goes to `sim/SIM_rpod/RUN_nominal/log_rpod.trk` (Trick binary recording at 5 Hz: port-to-port state, attitude errors, RCS forces, sensor readings, ISS controller, propellant, link status). Read it with `tools/trk.py` (list channels, or dump chosen channels as CSV), or in Python with `from trk import read_trk`. `tools/run_summary.py <sim log>` prints a one-line JSON verdict for a run.

---

## Testing

| Test | Command | Takes |
|---|---|---|
| Ground and tool unit tests (mission database, flight/ground parity, console, Monte Carlo gate) | `python3 -m unittest discover -s tests/ground` and `-s tests/tools` | seconds |
| Markdown link check | `python3 tools/check_docs_links.py` | seconds |
| Flight vs sim table consistency | `python3 tools/check_consistency.py` | seconds |
| World-model checks (no cFS): free drift vs closed-form CW, angular momentum vs predicted tidal torque, every sensor's bias and noise vs spec | `tools/check_world.py` | ~1 min |
| Undocking model checks (no cFS): nothing jumps at release, momentum kept, separation speed, petal clearance, drift vs CW | `tools/check_undocking.py` | under a minute |
| SimLink smoke test (cFS + Python world stand-in, 19 steps) | start cFS, then `python3 tools/simlink_smoke.py` | ~4 min |
| Table integrity (CS → LC AP 6, with an MM poke into a live table) | start cFS, then `python3 tools/table_integrity_check.py` | ~1 min |
| File downlink (FM listing, CF class 1 transfer, checksum) | start cFS, then `python3 tools/cfdp_get.py --close-ds --fdr` | seconds |
| Closed-loop docking (cFS + full sim + stand-in operator) | `tools/closed_loop.sh [RUN_dir] [stop_s]` | 1–2 min |
| Monte Carlo | `tools/monte_carlo.sh 1 20` | ~2 min per case |
| Monte Carlo with random failures | `RPOD_FAILURES=1 tools/monte_carlo.sh 1 100`: how often Dragon stays safe (`tools/failure_report.py`, also run on its own over an earlier run) | ~2 min per case |
| Watch a Monte Carlo in the browser | `python3 tools/mc_dashboard.py`, or `--lan` for a phone (below) | - |
| Monte Carlo regression gate | `MC_BASELINE=tests/mc_baseline/seeds_1_20.jsonl tools/monte_carlo.sh 1 20`, or `python3 tools/mc_compare.py <baseline> <candidate>` | seconds after the run |
| Profiling (Trick per-job timing) | `tools/closed_loop.sh RUN_profile 1100`, then read `RUN_profile/log_frame_userjobs_main.trk` | ~1 min |

`closed_loop.sh` exits 0 when GNC reports DOCKED, 2 on an ABORT, 1 on a timeout, 3 if something failed to build or start. Monte Carlo results land in `run_logs/mc_<stamp>/results.jsonl`, with each case's logs and truth recording beside it. Closed-loop runs are not bit-for-bit repeatable (cFS's background schedule and the host's UDP timing interleave with the lock-step cycle), so compare Monte Carlo runs statistically with `mc_compare.py`, not case by case.

### Watching a Monte Carlo

`python3 tools/mc_dashboard.py` serves http://localhost:8090. Start it in a second terminal at any time; it follows the newest run and can open earlier ones. It shows seeds done and the estimated finish, the case being flown, each metric per seed against its limit, the requirement checks, and the baseline comparison. That comparison starts at 10 seeds, because fewer give too many false warnings, and until the run ends it is provisional: `mc_compare.py` at the end is the gate. It only reads files in `run_logs/`, so it cannot disturb the run.

The ground console serves the same page at http://localhost:8080/montecarlo/, for reading past runs while you have it open. **Do not use that during a Monte Carlo:** the console listens on ports the run's flight software needs, so stop it (and `run.sh`) first and use `tools/mc_dashboard.py`.

To watch from a phone, run `python3 tools/mc_dashboard.py --lan` and open the address it prints, on the same Wi-Fi. macOS may ask whether Python may accept incoming connections: allow it. Everyone on that network can read the results, and nobody can change anything, but use it only on a network you trust. Keep the Mac awake for a long run, for example with `caffeinate -i tools/monte_carlo.sh 1 200`.

---

## Troubleshooting

### The sim never prints "lock-step engaged"
It is holding at t = 0, resending its first frame until cFS answers (`SimLinkBridge: still waiting for cFS`).
1. Is cFS up? Its log should show `SIM_IO: listening for SimLink frames on port 5005`.
2. Is the container mapping port 5005? `docker ps` should show `0.0.0.0:5005->5005/udp`.
3. Look for `SIM_IO: rejected ... frame` in the cFS log: the two sides were built from different SimLink versions. Rebuild both.
4. Is something else bound to UDP 5006 on the Mac (an older sim)? `lsof -nP -iUDP:5006`.

### The sim won't start: "Could not bind ... 7777" or 5006
An earlier simulation is still running. `pkill -f "S_main_.*exe"` (the closed-loop and Monte Carlo scripts do this for you).

### Settings in the input file seem to have no effect, or recorded values look like another variable
Trick's generated member offsets are stale after a header change. Run `sim/build.sh --clean`. (`sim/build.sh` normally detects this itself.)

### Docker Desktop stops responding during the cFS build
It happened once on this Intel Mac with the full unit-test build: the engine returned HTTP 500 afterwards. Quit Docker Desktop completely, start it again, and rerun.

### `make unit-test`: OSAL's `timer-test` fails with low timer counts
The computer slept while the tests ran. Docker Desktop's VM steps its clock forward on wake, so the test measures minutes that its timers never ran through (for example "Timer 0 count >= 871" with about 60 counted). Rerun the timer tests while it stays awake: `scripts/cfs-dev.sh bash -c 'cd build-ut/native/default_cpu1 && ctest -R timer'`.

### Commands not reaching cFS
1. Is cFS running? The container must be up with port 1234 mapped.
2. Send `python3 ground/gnc_cmd.py noop` and look for `GNC_APP: NOOP` in the EVS log.

### No telemetry in the console
The console sends the TO_LAB enable once at start. If cFS started later, press `T` on the console (or restart it). `run.sh` resends it until telemetry flows.

### The viewer says "Waiting for the simulation"
The console's viewer bridge can't reach the Trick variable server on port 7777. Is the sim running? It reconnects by itself every two seconds.

### Vehicle behaves differently from its tables
Flight software's model of the vehicle (`gnc_param_tbl.c`, `rcs_thr_tbl.c`, `nav_cfg_tbl.c`) is deliberately separate from the sim's as-built values (`sim/SIM_rpod/Modified_data/geometry.py`, `hardware.py`). Small differences are realistic and absorbed by the closed loop. After deliberately changing the vehicle (moving a thruster, a new port location), update both, then rebuild cFS (or uplink a new table image).

---

## Known limitations

- **HS CPU and system monitoring under Docker Desktop.** HS's Linux system monitor reads `/proc/schedstat`, which Docker Desktop's VM kernel doesn't provide. HS logs `Error in system monitor initialization` at boot and reports no CPU load (the console shows `---`). Application monitoring, event monitoring and everything else in HS work normally. On a Linux host with a standard kernel the monitor works.
- **Closed-loop runs are statistically, not bitwise, repeatable.** See [Testing](#testing).
- **Trick and JEOD are a native install.** The flight software and ground tools run anywhere Docker and Python do; the simulation needs Trick and JEOD built on the host (macOS or Linux). CI therefore builds and tests the flight software against the Python world stand-in, not against Trick.
- **After capture** NAV runs on the docking camera (the LIDAR is inside its minimum range), or reports invalid if the camera is off. Harmless once docked.
- **The Dragon 3D model's licence is unknown** (see [THIRD_PARTY.md](../THIRD_PARTY.md)); it is a visual asset only.
