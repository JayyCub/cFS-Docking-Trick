# Requirements

What the simulator and its flight software must do, each requirement with an
ID, a source and a verification method. [VERIFICATION_MATRIX.md](VERIFICATION_MATRIX.md)
traces every requirement to the tests and analyses that verify it, and
[VV_REPORT.md](VV_REPORT.md) assesses how far the results can be trusted.

## Conventions

- **Shall** marks a requirement that is verified. Rationale and notes are not requirements.
- **IDs** are `<area>-<nnn>` and are never reused. Areas: `MSN` mission performance,
  `SAF` safety, `FSW-SIO`, `FSW-NAV`, `FSW-GNC`, `FSW-RCS` the mission apps, `FSW-FDP` fault
  protection, `FSW-SVC` spacecraft services, `FSW-GEN` all flight software, `IF` interfaces,
  `GND` ground segment, `SIM` simulation (the world model).
- **Method:** **T** test (an automated check with a pass/fail verdict), **A** analysis
  (computation or review of recorded results), **I** inspection (of code, tables or
  configuration), **D** demonstration (operation observed by a person).
- **Source:** the standard or design decision the requirement comes from. *IDSS* is the
  International Docking System Standard Interface Definition Document, Revision F (NASA,
  July 2022). *Design* is a decision of this project, explained in [ARCHITECTURE.md](ARCHITECTURE.md).
- **Tracing:** a test or analysis declares what it verifies with a `Verifies: <ID>, <ID>` tag
  next to it. `tools/trace_matrix.py` collects the tags into the verification matrix and
  fails if a tag names an unknown ID or if a requirement has no evidence.
- **Dispersed conditions** means the 20 seeds of the Monte Carlo (`tools/monte_carlo.sh 1 20`,
  dispersions in `sim/SIM_rpod/Modified_data/dispersions.py`): start offset, start attitude,
  vehicle mass and propellant, orbit geometry, every sensor's bias and noise stream, each
  thruster's thrust and pointing error.

## Mission performance (MSN)

The first-contact limits are IDSS Table 3.3.1.1-2, *Initial Contact Conditions*: the envelope
an IDSS-compatible passive interface is designed to capture. They apply simultaneously, at the
moment the guide petals first touch.

| ID | Requirement | Source | Method |
|---|---|---|---|
| MSN-001 | Under dispersed conditions, the system shall fly the chaser from its start pose (about 25 m from the ISS forward port, IDA-2, on +V-bar) to hard mate, with no operator action other than GO at each hold point. | Design | T |
| MSN-002 | The closing (axial) rate at first contact shall be between 0.05 and 0.10 m/s. | IDSS | T |
| MSN-003 | The lateral (radial) rate at first contact shall not exceed 0.04 m/s. | IDSS | T |
| MSN-004 | The pitch/yaw rate at first contact (vector sum) shall not exceed 0.20 °/s. | IDSS | T |
| MSN-005 | The roll rate at first contact shall not exceed 0.20 °/s. | IDSS | T |
| MSN-006 | The lateral (radial) misalignment at first contact shall not exceed 0.10 m. | IDSS | T |
| MSN-007 | The pitch/yaw misalignment at first contact (vector sum) shall not exceed 4.0°. | IDSS | T |
| MSN-008 | The roll misalignment at first contact shall not exceed 4.0°. | IDSS | T |
| MSN-009 | Soft capture (all three latches) shall follow first contact without a second approach. | Design | T |
| MSN-010 | The approach from the start pose to first contact shall use no more than 30 kg of propellant. | Design: allocation from 25 m; the vehicle carries 1000 kg of propellant (11 000 kg dry) | T |
| MSN-011 | From hard mate, on ground command, the vehicle shall undock, back away inside the 15° approach corridor, and end on a free drift that stays at least 10 m from the ISS port for one orbit. | Design: undocking | T |
| MSN-012 | From a dispersed start about 235 m out on the docking axis, the system shall meet MSN-001 to MSN-009, using no more than 75 kg of propellant to first contact. | Design: long approach | T |

## Safety (SAF)

| ID | Requirement | Source | Method |
|---|---|---|---|
| SAF-001 | After boot, flight software shall command no thrust until the first GO. | Design: guidance inhibited at power-on | T |
| SAF-002 | ABORT, from the ground or from fault protection, shall start a collision-avoidance retreat (DEPART) from any undocked phase. | Design | T |
| SAF-003 | DEPART shall end at the first of: (a) at least 0.10 m/s of retreat delivered with relative navigation valid and the free drift predicted from the current state staying at least 10 m from the ISS port from 120 s ahead to one orbit; (b) 0.30 m/s delivered; (c) 300 cycles (60 s). Ending by (b) or (c) without a passively safe drift shall raise an error event. | Design: passive safety, with the burn bounded in Δv and time | T |
| SAF-004 | After an abort, flight software shall command no approach thrust until GO; a HOLD received in that state shall be recorded and inhibited until GO. | Design: abort latch | T |
| SAF-005 | While soft capture or hard mate is sensed, flight software shall command no thrust. | Design | T |
| SAF-006 | A hand-controller deflection beyond the takeover threshold in any undocked phase shall put flight software in crew manual control. | Design | T |
| SAF-007 | Flight software shall publish, every cycle, the closest approach to the ISS port of a free drift starting now. | Design | T |
| SAF-008 | Undocking shall take two commands, UNDOCK_ARM and then UNDOCK within 30 s, accepted only while hard mate is sensed. After release, flight software shall fire no thruster for 10 s, except for an ABORT or a hand-controller takeover. | Design: hazardous command; plumes near the station | T |

## Flight software: device interface, `sim_io` (FSW-SIO)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-SIO-001 | `sim_io` shall be the only flight application that exchanges data with the simulation. | Design: hardware boundary | I |
| FSW-SIO-002 | `sim_io` shall discard, count and never apply a received frame with a bad sync word, version, type, length or CRC. | Design | T |
| FSW-SIO-003 | `sim_io` shall publish each valid `SIM_STATE` frame it receives on the Software Bus once. A frame the simulation resends (same sequence number) shall be published again but counted as neither a gap nor a restart. | Design | T |
| FSW-SIO-004 | `sim_io` shall send each `THRUSTER_CMD` to the simulation, echoing the sequence number it answers and, when that is the latest frame received, its simulation time; an answer to an older frame shall be counted as stale. | ICD | T |
| FSW-SIO-005 | `sim_io` housekeeping shall report good frames, bad frames, CRC errors, sequence gaps, restarts and stale answers. | Design | T |
| FSW-SIO-006 | `sim_io` shall reject a configuration table with a zero port or an empty or unterminated destination host; a destination that does not resolve to an address shall disable commands to the simulation with an error event. | Design | T |

## Flight software: navigation, `nav` (FSW-NAV)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-NAV-001 | NAV shall publish exactly one `NAV_SOLUTION` for each `SIM_STATE`, valid or not, echoing its sequence number. | Design: lock-step | T |
| FSW-NAV-002 | NAV shall build LVLH from the ISS state broadcast propagated over its age, and shall declare the solution invalid when the broadcast is older than `IssLinkMaxAge_s` (30 s) or absent. | Design | T |
| FSW-NAV-003 | NAV shall estimate inertial attitude and gyro bias from the gyro, star tracker and LIDAR pose, and shall flag attitude valid only while its 1σ is at most 0.005 rad. | Design | T |
| FSW-NAV-004 | NAV shall estimate the chaser's position and velocity relative to the ISS in LVLH, with the accelerometer bias, and shall flag relative navigation valid only while position 1σ ≤ 0.5 m and velocity 1σ ≤ 5 mm/s (see also FSW-NAV-013). | Design | T |
| FSW-NAV-005 | NAV shall reject any fix outside a 6σ chi-square gate, and shall re-initialise a filter after 10 consecutive rejections. | Design | T |
| FSW-NAV-006 | NAV shall use relative GPS only on cycles where neither a LIDAR nor a camera fix was used (none received, or rejected by the gate). | Design | T |
| FSW-NAV-007 | NAV shall discard non-finite or malformed sensor readings and shall never publish a non-finite estimate. | Design | T |
| FSW-NAV-008 | NAV shall output, in the docking frame, the chaser-port position, the port point velocity (v + ω×r), range, closing speed, lateral offset and the attitude error to the docking attitude. | Design | T |
| FSW-NAV-009 | In the closed loop, while NAV declares relative navigation and attitude valid and before first contact, NAV's docking-port position shall agree with truth to within 1 cm + 0.3 % of range on each docking-frame axis, and its attitude error to within 0.1°, from 60 s after the first LIDAR pose it uses; before that, its position to within 1 cm + 1.2 % of range. Truth here is the port as a perfect LIDAR would show it to someone holding the drawings: the building errors of the ports, reflectors and LIDAR do not count against NAV. | Design: a relative sensor's error grows with range; MSN-006 needs centimetres at contact. No sensor shows the building errors ([F-13](VV_REPORT.md#f-13-build-errors-that-navigation-cannot-see)); MSN-006 to MSN-008 judge their effect at contact | A |
| FSW-NAV-010 | NAV shall report each validity transition (relative nav, attitude, LIDAR, filter initialisation) with one event. | Design | T |
| FSW-NAV-011 | NAV shall reject a configuration table with any field out of range. | Design | T |
| FSW-NAV-012 | NAV shall estimate the error of the broadcast ISS attitude from the LIDAR pose and the star tracker, shall correct the broadcast by it by no more than 0.5°, and shall report when that limit is reached. | Design: the broadcast drifts, the hardware is not built exactly to the drawing, and FSW-NAV-009 has no margin for it ([F-2](VV_REPORT.md#f-2-attitude-navigation-margin)) | T |
| FSW-NAV-013 | NAV shall not flag relative navigation valid before the first LIDAR or camera fix, nor when the last such fix it used is more than 30 s old. | Design: relative GPS is good to a metre, docking needs centimetres | T |
| FSW-NAV-014 | On cycles without a usable LIDAR fix, NAV shall estimate relative position from the docking camera's directions to at least 3 known features of the ISS port, and shall report when it changes between the two sensors. | Design: backup for the LIDAR | T |
| FSW-NAV-015 | When the capture switch clears, NAV shall restart its translation filter and keep its attitude estimate. | Design: docked, NAV runs on relative GPS alone | T |

## Flight software: guidance and control, `gnc_app` (FSW-GNC)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-GNC-001 | GNC shall boot in IDLE with the abort latch set. | Design | T |
| FSW-GNC-002 | GO shall move GNC from IDLE or HOLD to CORRECT. | Design | T |
| FSW-GNC-003 | GNC shall move from CORRECT to APPROACH only after the port is within 5 cm of the docking axis, lateral velocity below 0.01 m/s, body rates below 0.01 rad/s and relative navigation valid, all for 15 consecutive cycles. | Design | T |
| FSW-GNC-004 | GNC shall return from APPROACH to CORRECT when the port leaves 90 % of the approach cone or an attitude error exceeds 6°. | Design | T |
| FSW-GNC-005 | In APPROACH, GNC shall command a closing speed of `AxialKp` × range, bounded below by `MinCloseSpeed` and above by 0.30 m/s before hold point 1 and 0.10 m/s after it, and never above 90 % of the approach envelope. | Design | T |
| FSW-GNC-006 | GNC shall stop in HOLD at hold point 0 (220 m, long approaches only), hold point 1 (20 m) and hold point 2 (3 m), each at most once per approach, beginning to brake early enough to stop at the point. | Design | T |
| FSW-GNC-007 | In HOLD, GNC shall station-keep at the range captured on entry; if relative navigation is invalid on entry, it shall capture the range once navigation becomes valid. | Design | T |
| FSW-GNC-008 | While relative navigation is invalid, GNC shall command no translation and continue attitude control. | Design | T |
| FSW-GNC-009 | GNC shall send exactly one impulse request per `NAV_SOLUTION`, echoing its sequence number, including a zero request when the cycle length is out of range or the parameter table cannot be read. | Design: lock-step | T |
| FSW-GNC-010 | Every impulse request shall be finite. | Design | T |
| FSW-GNC-011 | GNC shall detect axial under-delivery (accelerometer below 50 % of the Δv RCS reported achievable, after saturation), approach-envelope overspeed and corridor exits inside 20 m (15° cone), and shall publish each as a consecutive-cycle streak. | Design | T |
| FSW-GNC-012 | GNC shall publish the seconds since the last `SIM_STATE` in its housekeeping. | Design | T |
| FSW-GNC-013 | GNC shall ask LC to sample its cycle-rate actionpoints once per control cycle. | Design | T |
| FSW-GNC-014 | GNC shall accept NOOP, RESET_COUNTERS, HOLD, GO, ABORT, UNDOCK_ARM and UNDOCK, shall refuse GO and HOLD during DEPART, and shall reject commands with an invalid function code or length, counting and reporting each. | Design | T |
| FSW-GNC-015 | GNC shall reject a parameter table with any field non-finite, out of range or out of order. | Design | T |
| FSW-GNC-016 | In CORRECT, APPROACH and HOLD, GNC shall count, as a consecutive-cycle streak, the cycles with a valid attitude whose error exceeds 12° on any axis, once every axis has been within 6° since guidance last started, and the cycles, settled or not, with a measured body rate above 2.5°/s on any axis. | Design: F-9; flights start up to 24° off attitude, healthy ones turn at 1.2°/s at most | T |
| FSW-GNC-017 | GNC shall refuse GO while the measured body rate exceeds 0.3°/s on any axis, leaving its phase and the abort latch as they were. | Design: F-9 | T |
| FSW-GNC-018 | Hold point 0 shall apply only to an approach that starts outside it. GNC shall decide that once, on the first cycle with valid relative navigation after boot or after a GO that follows an ABORT. | Design: long approach; closer starts must not change | T |
| FSW-GNC-019 | In UNDOCK, GNC shall command the hooks open until both mechanism switches clear (60 s at most), back away along the docking axis to 20 m with its opening speed rising from 0.05 to 0.15 m/s, burn at least 0.10 m/s until the free drift is passively safe, and end in IDLE. It shall start DEPART after 30 s without relative navigation, and refuse HOLD during an undocking and GO after one. | Design: undocking | T |

## Flight software: actuator management, `rcs` (FSW-RCS)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-RCS-001 | RCS shall allocate each impulse request to non-negative thrusts of the enabled thrusters only, returning the closest achievable impulse when the request cannot be met. | Design | T |
| FSW-RCS-002 | RCS shall limit every valve on-time to 0.19 s by scaling the whole solution, preserving its direction. | Design | T |
| FSW-RCS-003 | RCS shall round a pulse shorter than the 20 ms minimum impulse bit up to it when at least half of it, and drop it otherwise. | Design | T |
| FSW-RCS-004 | RCS shall publish one `THRUSTER_CMD` per impulse request, with the valve on-times, the achieved impulse and the request's sequence number. | Design | T |
| FSW-RCS-005 | RCS shall reject a thruster table with any invalid field. | Design | T |
| FSW-RCS-006 | RCS shall estimate the propellant used from the commanded on-times, and shall alert the ground once when the last 300 control cycles (60 s) took more than 9 kg. | Design: F-8 | T |
| FSW-RCS-007 | On command, RCS shall stop or resume allocating to one thruster, and shall refuse to stop if the remaining thrusters would keep less than 10 % of the strength in any pure push or turn. | Design: F-8 | T |
| FSW-RCS-008 | From the IMU and the commanded on-times, RCS shall estimate the share of its commanded thrust each thruster delivers, shall alert the ground to one delivering 50 % or less within 60 control cycles (12 s) in which it fires, shall not blame a healthy one, and shall not act on it. | Design: F-10 | T |
| FSW-RCS-009 | RCS shall alert the ground to a single thruster firing at full thrust without being commanded, within 15 control cycles (3 s), and shall not call healthy thrusters weak because of it. | Design: F-12 | T |
| FSW-RCS-010 | RCS shall command the isolation valve of a thruster it finds stuck open closed in the cycle it names it, and stop allocating to it. On command it shall close or open any thruster's isolation valve, and shall refuse to close one if the remaining thrusters would keep less than 10 % of the strength in any pure push or turn, unless that thruster is stuck open. | Design: F-12 | T |

## Flight software: fault protection (FSW-FDP)

Detection is LC's, response SC's; the flight apps only measure ([ARCHITECTURE.md §10](ARCHITECTURE.md#10-fault-protection)).

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-FDP-001 | Loss of `SIM_STATE` for 2 s or more while undocked and not aborted shall command ABORT. | Design | T |
| FSW-FDP-002 | Axial under-delivery for 3 consecutive cycles in APPROACH shall command HOLD. | Design | T |
| FSW-FDP-003 | Loss of a relative navigation solution that was valid, for 10 consecutive cycles in APPROACH or 50 in CORRECT or HOLD, shall command ABORT. | Design | T |
| FSW-FDP-004 | Five or more consecutive rejected LIDAR fixes in APPROACH shall command HOLD. | Design | T |
| FSW-FDP-005 | Closing faster than the approach envelope for 5 consecutive cycles in APPROACH or HOLD shall command HOLD. | Design | T |
| FSW-FDP-006 | Being outside the approach cone inside 20 m for 5 consecutive cycles shall command ABORT. | Design | T |
| FSW-FDP-007 | A miscompare of a checksummed table shall alert the ground and command nothing. | Design | T |
| FSW-FDP-008 | After a response fires, its actionpoint shall not fire again until fault protection is re-armed by RTS 4. | Design | T |
| FSW-FDP-009 | At boot, RTS 1 shall enable LC and RTS 2–4, and load, validate and activate the MD dwell table. | Design | T |
| FSW-FDP-010 | HS shall monitor the four mission apps, LC, SC, DS and the lab I/O apps, and raise an event if one stops running. | Design | I |
| FSW-FDP-011 | Loss of attitude control (FSW-GNC-016) for 5 consecutive cycles shall command ABORT. | Design: F-9 | T |

## Flight software: spacecraft services (FSW-SVC)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-SVC-001 | CS shall checksum, in the background, the 20 tables that define the vehicle's behaviour. | Design | T |
| FSW-SVC-002 | DS shall record GNC STATE, the NAV solution, valve commands, housekeeping and all events to onboard files. | Design | T |
| FSW-SVC-003 | The recorder files shall be downlinkable by CFDP class 1 and verifiable on the ground by size and checksum. | Design | T |
| FSW-SVC-004 | FM shall list onboard files and report a file's state and CRC on command. | Design | T |
| FSW-SVC-005 | MM shall read and write flight-software memory by symbol name on ground command. | Design | T |
| FSW-SVC-006 | HK shall publish a 104-byte vehicle summary (`RPOD_SUMMARY`) at 1 Hz. | Design | T |
| FSW-SVC-007 | MD shall sample the GNC internals listed in its dwell table at 1 Hz, starting at boot. | Design | T |

## Flight software: general (FSW-GEN)

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-GEN-001 | The mission apps shall compile without warnings under `-std=c99 -pedantic -Wall -Werror`. | Design | T |
| FSW-GEN-002 | Every structure that crosses an interface shall have a compile-time size check. | Design | I |
| FSW-GEN-003 | NASA's cFS components shall be used unmodified; mission behaviour shall be configured through `fsw/rpod_defs`. | Design | I |
| FSW-GEN-004 | Every mission table shall be validated before it becomes active, and an image that fails shall be rejected with an event, leaving the previous table active. | Design | T |
| FSW-GEN-005 | Each mission app shall report its version in its NOOP event. | Design | T |

## Interfaces (IF)

| ID | Requirement | Source | Method |
|---|---|---|---|
| IF-001 | The simulation and flight software shall exchange SimLink v9 frames as defined in [SIMLINK_ICD.md](SIMLINK_ICD.md), built from one shared C header. | ICD | T |
| IF-002 | The simulation shall hold its integration at each cycle until flight software answers; an answer later than 500 ms of real time shall close all valves, and the link shall re-engage by itself. | ICD | I |
| IF-003 | Under dispersed conditions, the closed loop shall complete with no lock-step timeouts, corrupt frames or rejected commands. | Design | T |
| IF-004 | The ground's message IDs, packet layouts, command codes, events and limits shall match the flight software's headers and tables. | Design | T |

## Ground segment (GND)

| ID | Requirement | Source | Method |
|---|---|---|---|
| GND-001 | The console shall decode every mission telemetry packet and drop, without failing, a packet that is short or unknown. | Design | T |
| GND-002 | The console shall verify each command it sends against the target app's counters and events and report it accepted, rejected or unverified. | Design | T |
| GND-003 | Every command the ground builds shall match its reference bytes, with a valid checksum. | Design | T |
| GND-004 | The console shall serve only this machine by default. | Design | T |
| GND-005 | The ground shall receive CFDP class 1 transfers, detect gaps and checksum mismatches, and reassemble complete files. | Design | T |
| GND-006 | The ground shall decode the flight recorder files into per-packet CSV files and an event log. | Design | T |
| GND-007 | The viewer shall pass the operator's hand-controller deflections to the simulation, and centre a deflection that stops being refreshed. | Design | T |
| GND-008 | The console shall set the health of one thruster (T04 to T15, 0 to 100 %) or restore all of them in the running simulation at the operator's request, refuse any other value, and show the health the simulation reports. | Design: failure injection | T |
| GND-009 | When a flight the crew is flying by hand reaches first contact, the viewer shall score the contact against the initial contact limits, mark it failed if any is exceeded, name what it could not judge, and give no score for a contact the autopilot flew. | Design: crew training | T |

## Simulation: the world model (SIM)

| ID | Requirement | Source | Method |
|---|---|---|---|
| SIM-001 | A chaser coasting near the ISS shall agree with the Clohessy-Wiltshire solution to within 0.5 m over 10 minutes. | Design: dynamics sanity | T |
| SIM-002 | The chaser and capture ring's angular momentum shall change only by the integrated gravity-gradient torque, to 1 part in 10⁴. | Design | T |
| SIM-003 | Each simulated sensor's bias and noise shall match its specification ([ARCHITECTURE.md §8](ARCHITECTURE.md#8-the-sensors)). | Design | T |
| SIM-004 | Truth shall never be sent to flight software; flight software shall receive only sensor readings, switches and hand controllers. | Design: hardware boundary | I |
| SIM-005 | The simulation's and flight software's vehicle models shall agree on thruster count, order, enables and directions and link ports; the simulation's cycle shall lie within the range flight software accepts, and its ISS broadcast period within NAV's maximum broadcast age; their mass properties, geometry and sensor models shall be separate copies. | Design | T |
| SIM-006 | Each Draco thruster shall deliver its commanded impulse with its own thrust-scale and pointing error, and the propellant used shall be removed from the vehicle's mass. | Design | I |
| SIM-007 | The docking mechanism shall latch only when a striker is within 12 mm axially and 20 mm radially and moving slower than 0.2 m/s, and hard-mate only within 6 mm and 0.6°. | Design | I |
| SIM-008 | Each Draco thruster shall deliver the share of its thrust, torque and propellant flow given by its injected health (0 to 1), from the next 5 ms step after a change; flight software shall not be told. | Design: failure injection | T |
| SIM-009 | A Draco thruster set stuck open shall fire at full thrust whatever is commanded, and one with a slow valve shall open and close late by its set delays (0 to 0.1 s); with neither set, its thrust shall be unchanged. | Design: failure injection | T |
| SIM-010 | Each Monte Carlo seed shall build the docking ports, the LIDAR and its reflectors with position and alignment errors of their own, and with `RPOD_FAILURES=1` shall add one random hardware failure; flight software shall not be told of either. | Design: dispersions | T |
| SIM-011 | On command, a hard-mated docking mechanism shall drive its hooks open, release Dragon and push it off with springs at 0.05 m/s ± 10 %, conserving momentum; a command withdrawn before the hooks are open shall close them again. | Design: undocking | T |
| SIM-012 | The docking camera model shall report the direction to each port feature inside its 25° half field of view and 50 m range, with 0.2 mrad (1σ) noise plus fixed mounting and focal-length errors, and shall report none with the Sun within 30° of its axis unless eclipsed. | Design | T |
| SIM-013 | Each Draco thruster shall have an isolation valve that, 0.05 s after flight software commands it closed, stops the thruster's thrust and propellant flow whatever its own valve does, until it is commanded open; a jammed one shall not move. | Design | T |
