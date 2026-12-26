# SimLink ICD: simulation ⇄ cFS interface (v9)

SimLink is the interface between the simulated world (NASA Trick + JEOD: orbital dynamics and the vehicle hardware) and cFS (the flight software). On the cFS side, only the **SIM_IO** app talks to it. Every other app sees ordinary Software Bus messages, the same way flight apps see device data that a hardware I/O app publishes.

| Item | Source of truth |
|---|---|
| Definition (C) | `fsw/apps/sim_io/fsw/inc/simlink_icd.h`, compiled unchanged into both sides |
| cFS endpoint | `fsw/apps/sim_io` (config table `SIM_IO.CfgTbl`) |
| Simulation endpoint | `sim/models/rpod/simlink/` (`SimLinkBridge`, the lock-step master) |
| Simulation sensor models | `sim/models/rpod/sensors/` (`ChaserSensors`) |
| Python mirror (test stand-in) | `tools/simlink_smoke.py` |

There is one C definition. The Trick sim includes the cFS header through a two-line `common_types.h` shim, so the layouts cannot drift apart. The header has `_Static_assert`s on every struct size and on the offsets of the v6 blocks.

## Transport

| Direction | Frame | UDP port | Rate |
|---|---|---|---|
| sim → cFS | `SIM_STATE` | 5005 (`SIM_IO.CfgTbl.ListenPort`) | once per GNC cycle (0.2 s sim time) |
| cFS → sim | `THRUSTER_CMD` | 5006 (`SIM_IO.CfgTbl.DestPort`, host `DestHost`) | one per `SIM_STATE` |

cFS runs in Docker and reaches the sim on the Mac through `host.docker.internal`.

## Framing

All fields are little-endian with no padding (every field is naturally aligned).

```
Header (24 B) | payload | Trailer (4 B)
```

**Header**

| Offset | Type | Field | Notes |
|---|---|---|---|
| 0 | u32 | Sync | `0x324B4C53`, the ASCII bytes `SLK2` on the wire |
| 4 | u16 | Version | `6` |
| 6 | u16 | Type | `1` = SIM_STATE, `3` = THRUSTER_CMD (`2`, the v2 WRENCH_CMD, is retired) |
| 8 | u32 | Seq | The sim's GNC-cycle counter, starting at 1. A THRUSTER_CMD echoes the Seq of the SIM_STATE it answers |
| 12 | u32 | Length | Total frame length in bytes, including header and trailer |
| 16 | f64 | SimTime_s | Simulation time at the cycle boundary. A THRUSTER_CMD echoes it |

**Trailer**

| Offset | Type | Field |
|---|---|---|
| Length−4 | u16 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection) over every preceding byte |
| Length−2 | u16 | spare (0) |

The receiver drops any frame whose sync word, version, type, length or CRC is wrong. It counts the drop (SIM_IO HK `RxBadFrame`/`RxBadCrc`; sim `hw.simlink.rx_bad`) and never applies the frame.

## Frames (all right-handed)

| Frame | Definition |
|---|---|
| **B** body | Dragon structural axes: +Z out the docking port, +Y crew "up", +X = Y × Z; origin at the centre of mass. Same frame as the RCS thruster table |
| **I** J2000 | Earth-centred inertial, mean equator and equinox of J2000 (JEOD's `Earth.inertial`) |
| **T** ISS | ISS structural (analysis) axes: +X forward, +Y starboard, +Z nadir |
| **L** LVLH | NASA convention, from the ISS centre-of-mass state: +X ≈ velocity (V-bar), +Y negative orbit normal, +Z nadir (R-bar down). Not on the wire; flight software builds it from the ISS broadcast |
| **S** sensor | The LIDAR's own axes, boresight +Z |
| **TP** target port | IDA-2 port axes: +Z out of the port, +Y zenith |

Quaternions are `(x, y, z, w)`, Hamilton product, and `q_A_B` rotates B-frame vectors into frame A: `v_A = q ⊗ v_B ⊗ q*`.

v5 used Unity's left-handed world axes (+Y radial, −Z along-track) and a non-rotating LVLH. v6 is a real orbit: the star tracker reports inertial attitude, the gyro measures inertial rate (an LVLH-held vehicle reads orbit rate), and flight software works out where LVLH is from the ISS state vector.

## SIM_STATE payload (304 B, frame 332 B)

Raw sensor readings, sampled at the cycle boundary by `ChaserSensors`. Nothing computed from truth goes to flight software: the cFS **NAV** app turns these readings into the navigation solution GNC flies on.

| Offset | Type | Field | Units / frame |
|---|---|---|---|
| 0 | f32 | CycleDt_s | Sim seconds one GNC cycle covers |
| 4 | u32 | SensorValid | bit 0 IMU, bit 1 star tracker, bit 2 LIDAR, bit 3 LIDAR pose, bit 4 GPS, bit 5 ISS link (fresh broadcast this cycle), bit 6 docking camera (at least one feature seen) |
| 8 | f32×3 | GyroRate_B | Body angular rate **relative to inertial space** (rad/s) |
| 20 | f32×3 | DeltaV_B | Non-gravitational Δv at the IMU over the cycle that just ended (m/s): thrust, contact, drag, lever-arm terms; free fall reads ≈ 0 |
| 32 | f32×4 | StQuat | Star tracker attitude **q_I_B** (x, y, z, w) |
| 48 | f32 | RpsRange_m | LIDAR range from its mount to the target port reflector |
| 52 | f32 | RpsAz_rad | Azimuth, atan2(x, z) in the sensor frame (boresight +Z) |
| 56 | f32 | RpsEl_rad | Elevation, asin(y / range) |
| 60 | f32×4 | RpsQuat | LIDAR pose solution q_S_TP (x, y, z, w): the target port's axes in the sensor frame |
| 76 | u32 | MechFlags | bit 0 soft capture (all three latches), bit 1 ring contact (ring loaded / deflected), bit 2 hard mate (hooks closed) |
| 80 | f32×3 | Thc | Crew translation hand controller, body X/Y/Z, −1..+1 |
| 92 | f32×3 | Rhc | Crew rotation hand controller, body X/Y/Z (pitch/yaw/roll), −1..+1 |
| 104 | f64 | GpsTime_s | TT seconds since the J2000 epoch of the GPS fix |
| 112 | f64×3 | GpsPos_I | Chaser CoM position, J2000 (m) |
| 136 | f64×3 | GpsVel_I | Chaser CoM velocity, J2000 (m/s) |
| 160 | f64 | IssTime_s | TT seconds since J2000 the ISS broadcast applies at |
| 168 | f64×3 | IssPos_I | ISS CoM position as the ISS navigates it, J2000 (m) |
| 192 | f64×3 | IssVel_I | ISS CoM velocity, J2000 (m/s) |
| 216 | f32×4 | IssQuat | ISS structural attitude q_I_T as the ISS knows it (x, y, z, w) |
| 232 | f32×8×2 | CamXY (v8) | Docking camera: x/z and y/z of each known feature on the ISS port, camera frame (optical axis +Z); 0 if not seen |
| 296 | u32 | CamMask (v8) | bit i = feature i seen |
| 300 | u32 | CamSpare | 0 |

The GPS and ISS blocks are double precision: a float can't hold an orbit radius to better than about half a metre.

**Sensor models** (`sim/SIM_rpod/Modified_data/hardware.py`; cFS `nav_cfg_tbl.c` holds flight software's own model of the same sensors):

| Sensor | Error model (1-sigma unless noted) | Limits |
|---|---|---|
| Gyro | 1e-5 rad/s white per sample; constant bias (1.5, −1.0, 2.0)e-6 rad/s | none |
| Accelerometer Δv | 1e-5 m/s per cycle; constant bias (2.0, −1.5, 3.0)e-5 m/s²; IMU 0.5 m from the CoM, so rotation adds ω×(ω×r) + α×r | gravity is not sensed |
| Star tracker | two heads; 5e-5 rad across the boresight, 4e-4 rad about it | a head is blind with the Sun inside 26° or the Earth's limb inside 20° of its boresight |
| LIDAR | range 5 mm + 0.1 % of range; az/el 0.5 mrad | 0.3–250 m, 35° half-angle field of view |
| LIDAR pose | 3e-3 rad per axis | inside 30 m |
| Docking camera | each feature 0.2 mrad in x/z and y/z; per Monte Carlo seed, fixed errors of its mounting (3 mm, 0.05°) and focal length (0.1 %) | 50 m, 25° half-angle, feature by feature; blind with the Sun within 30° of its axis |
| GPS (chaser) | first-order Gauss-Markov, τ 300 s: 3 m shared with the ISS receiver + 0.5 m own; velocity 0.02 m/s white | none |
| ISS broadcast | the ISS's own GPS error (same model); attitude 0.02° Gauss-Markov (τ 600 s) + 0.002° white | 1 Hz |

The constant biases and the shared GPS error are unknown to flight software: NAV estimates the gyro and accelerometer biases, and the shared GPS error largely cancels in relative GPS.

Noise comes from seeded generators, one per device, so lock-stepped runs repeat. `hw.sensors.imu_fail`, `st_fail`, `rps_fail`, `cam_fail`, `gps_fail` and `iss_link_fail` drop a device's valid bit for fault testing.

## THRUSTER_CMD payload (80 B, frame 108 B)

Valve on-times computed by the cFS **RCS** app. RCS turns GNC's impulse request into on-times: it solves a non-negative least-squares allocation over its thruster table, then applies pulse-width modulation with a minimum impulse bit.

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | NumThrusters (16) |
| 4 | i32 | GncPhase (0 IDLE, 1 CORRECT, 2 APPROACH, 3 DOCKED, 4 HOLD, 5 MANUAL, 6 DEPART) |
| 8 | f32×16 | OnTime_s[i]: how long valve i stays open from the start of this cycle (0 = closed) |
| 72 | u32 | MechCmd (v7): bit 0 = open the docking hooks |
| 76 | u32 | IsolMask (v9): bit i = hold thruster i's isolation valve closed |

The sim opens every commanded valve when the frame is applied and closes each one after its own on-time. Thrust rises over 4 ms and tails off over 8 ms; each Draco has its own thrust-scale and pointing error (2 %, 0.3°). The force handed to JEOD is the exact average over each 5 ms integration step, so a valve edge inside a step still delivers the right impulse. Every newton-second burned drains a propellant mass body at 300 s specific impulse. A negative or non-finite on-time is rejected.

An isolation valve sits upstream of each thruster's own valve and shuts off its propellant. It follows its bit 0.05 s late and stays where it is if frames stop.

The sim opens the hooks only from hard mate, and only after 5 answers in a row with bit 0 set (`SIMLINK_RELEASE_FRAMES`). The hooks then take 10 s to drive open. One answer with the bit clear, or a lost link, before they are open closes them again.

## Lock-step protocol

```
Sim (GNC-cycle boundary, scheduled job)     cFS
───────────────────────────────────────     ───────────────────────────────────────
sample sensors; Seq++; send SIM_STATE ─────▶ SIM_IO rx task: validate, publish SIM_STATE (SB)
block in await_command(Seq)                  NAV: wakes on SIM_STATE, runs the filters,
                                                  publishes NAV_SOLUTION(Seq) (SB)
                                             GNC: wakes on NAV_SOLUTION, runs the cycle,
                                                  publishes ACT_REQ(Seq) = impulse wanted (SB)
                                             RCS: allocation + PWM, publishes THRUSTER_CMD(Seq) (SB)
open valves for the coming steps ◀────────── SIM_IO main task: frame and send THRUSTER_CMD(Seq)
integrate 0.2 s of dynamics (40 steps), repeat
```

- **The sim clock is the master.** cFS never schedules the control cycle from a wall-clock timer: `SCH_LAB` only sends the 1 Hz HK requests. Given the same initial conditions and seeds, every run produces the same result. The sim runs as fast as cFS answers (round trip ~1–2 ms), or paced to wall-clock time with `RPOD_REALTIME=1`.
- **Start-up hold.** The sim resends its first frame until cFS answers, so the vehicle cannot drift off its start pose before flight software is running (`hold_until_cfs`, `hold_max_s`).
- **Engage and disengage.** If an answer takes longer than `timeout_ms` (500 ms wall time), the bridge closes all valves, logs it and free-runs. It re-engages as soon as cFS answers the current cycle within `resync_wait_ms`.
- **Link loss in cFS.** If GNC sees no SIM_STATE for `TlmLossTimeoutSec` of wall time, measured on the 1 Hz HK tick, LC fires the link-loss actionpoint and the abort sequence. When the link returns, GNC reports it but stays inhibited until the operator sends GO.
- **Sequence accounting.** SIM_IO HK counts `RxSeqGaps` (the sim ran free or a datagram was lost), `RxSeqRestarts` (the sim restarted) and `TxStaleSeq` (flight software answered an older cycle). The sim counts `rx_stale`, `timeouts` and `last_rtt_ms`.

## cFS Software Bus messages

| MID | Name | Producer → consumer |
|---|---|---|
| 0x1896 | SIM_IO_CMD | ground → SIM_IO (NOOP=0, RESET_COUNTERS=1) |
| 0x1897 | SIM_IO_SEND_HK | SCH_LAB (1 Hz) → SIM_IO |
| 0x0896 | SIM_IO_HK_TLM | SIM_IO → TO_LAB |
| 0x0897 | SIM_IO_SIM_STATE | SIM_IO → NAV (raw sensors; the NAV cycle trigger) and → GNC (hand controllers, mechanism switches, link watchdog) |
| 0x08D1 | NAV_SOLUTION | NAV → GNC (the GNC cycle trigger) and → DS recorder |
| 0x18D0 | NAV_CMD | ground → NAV (NOOP=0, RESET_COUNTERS=1, RESET_FILTER=2) |
| 0x18D1 | NAV_SEND_HK | SCH_LAB (1 Hz) → NAV (also where the NAV table is managed) |
| 0x08D0 | NAV_HK_TLM | NAV → TO_LAB (LIDAR fixes used / rejected / missing, filter inits, sigmas, biases) |
| 0x08A2 | RCS_ACT_REQ | GNC → RCS: linear/angular impulse wanted this cycle (body frame) |
| 0x0898 | SIM_IO_THRUSTER_CMD | RCS → SIM_IO (valve on-times) and → GNC (achieved impulse, for the actuator-health check) |
| 0x1899 | RCS_CMD | ground → RCS (NOOP=0, RESET_COUNTERS=1) |
| 0x18A2 | RCS_SEND_HK | SCH_LAB (1 Hz) → RCS (also where the RCS table is managed) |
| 0x0899 | RCS_HK_TLM | RCS → TO_LAB (requests, saturations, minimum-impulse drops/rounds, residual, fired mask, propellant estimate, thrusters out of use, weak thrusters and their estimated thrust, stuck-open thrusters, isolation valves closed) |

NAV status bits (in `NAV_SOLUTION` and `NAV_HK`) gained `LVLH_VALID` (0x400: an ISS broadcast is held and fresh enough) and `GPS_USED` (0x800: a relative-GPS fix was accepted) in v6.

## Version history

| Version | Change |
|---|---|
| v2 | Lock-step, framing, CRC, sequence numbers |
| v3 | Valve on-times replace the wrench command; crew hand controllers |
| v4 | Raw sensor readings replace truth navigation |
| v5 | LIDAR pose solution |
| v6 | Trick/JEOD world: right-handed frames, inertial star tracker and gyro, GPS block, ISS proximity-link block, ring-contact and hard-mate mechanism flags |
| v7 | `MechCmd` in THRUSTER_CMD: flight software can open the docking hooks |
| v8 | Docking camera (`CamXY`, `CamMask`, sensor bit 6) at the end of SIM_STATE |
| v9 | `IsolMask` at the end of THRUSTER_CMD: thruster isolation valves |
