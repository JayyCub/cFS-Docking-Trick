# GNC_APP: guidance and control

GNC flies the chaser from its start point to soft capture on the ISS port. Each
NAV_SOLUTION is one control cycle. GNC runs its phase machine, computes the
impulse to impart this cycle, and publishes it as an ACT_REQ for the RCS app to
allocate to thrusters. GNC owns no sockets, no sensors and no thruster data.

```
SIM_IO --SIM_STATE--> NAV --NAV_SOLUTION--> GNC --ACT_REQ--> RCS --THRUSTER_CMD--> SIM_IO
```

GNC answers every NAV_SOLUTION, coasting when the cycle length is out of range
or the parameter table cannot be read, so the lock-step is never left waiting.

## Phases

| Phase | Behaviour | Left by |
|---|---|---|
| IDLE | no thrust; GNC boots here with the abort latch set | GO |
| CORRECT | lateral correction onto the approach axis, axial station-keeping | lateral gate plus settle gate, to APPROACH |
| APPROACH | axial closure on the speed profile, lateral hold in the corridor | capture (DOCKED); corridor or attitude revert to CORRECT; hold point (HOLD) |
| HOLD | station-keep at the range captured on entry (ground HOLD, SC RTS 3, or a hold point) | GO or ABORT |
| MANUAL | crew hand-controller flight (THC acceleration, RHC rate command with rate hold); entered from any undocked phase when a stick passes `HcTakeoverThreshold` | GO or ABORT |
| DEPART | collision-avoidance manoeuvre: retreat until the free drift is passively safe, then IDLE | completion, `CamMaxCycles` or the delta-v cap |
| DOCKED | capture latches engaged; all thrust inhibited | UNDOCK_ARM then UNDOCK, or a cFS restart |
| UNDOCK | undocking: hooks commanded open, 10 s without thrust, backs away to 20 m, burns onto a passively safe drift, then IDLE | completion; ABORT (back to DOCKED while attached, DEPART once free); sticks |

UNDOCK runs through the steps in `GNC_APP_UNDOCK_*` (HK `UndockStep`). The
request to open the hooks goes out as `MechCmd` in ACT_REQ. No phase can fire a
thruster while the capture or hard-mate switch is set. After UNDOCK, GO is
refused: the ring is retracted.

An approach that starts outside `HoldPoint0_m` (220 m) stops there once for a GO.
Two autonomous hold points (`HoldPoint1_m`, `HoldPoint2_m`) stop the approach
for a GO. A braking lookahead starts the stop early enough to halt at the point.

The control law has three channels:
- **axial**: speed profile with hold-point caps; in HOLD, range hold;
- **lateral**: P-law on the port offset, with a velocity deadband;
- **attitude**: phase-plane law with angle and rate deadbands.

A Clohessy-Wiltshire feed-forward accumulator releases its correction once it
is worth about one minimum impulse bit. Every request is rotated from the
docking frame into body axes with NAV's attitude and checked to be finite
before it is sent.

## FDIR role

GNC only measures. LC decides and SC responds:

| GNC output | LC watchpoint / actionpoint | Response |
|---|---|---|
| HK `TlmStaleSec` (sim link silent) | WP 0 / AP 0 | RTS 2: ABORT |
| STATE `UnderDeliveryStreak` (axial burn under-delivered vs IMU) | WP 3 / AP 1 | RTS 3: HOLD |
| STATE `NavLostStreak` (relative solution lost after it was usable) | WP 5, 11 / AP 2 | RTS 2: ABORT |
| STATE `OverspeedStreak` (above the approach envelope) | WP 7 / AP 4 | RTS 3: HOLD |
| STATE `CorridorStreak` (outside the cone inside 20 m) | WP 8 / AP 5 | RTS 2: ABORT |
| STATE `AttLossStreak` (attitude error above 12° once settled, or turning above 2.5°/s) | WP 10 / AP 7 | RTS 2: ABORT |

At the end of every cycle GNC sends LC the request to sample the cycle-rate
actionpoints (APs 1-5 and 7), so persistence counts simulation cycles, not wall
seconds. The tables are in `fsw/rpod_defs/cpu1/tables/` (`lc_def_wdt.c`,
`lc_def_adt.c`, `sc_rts00N.c`, `dock_fdir.h`).

## Interfaces

| MID | Name | Direction |
|---|---|---|
| `0x08D1` | `NAV_SOLUTION_MID` | vehicle state in; the cycle trigger |
| `0x0897` | `SIM_IO_SIM_STATE_MID` | hand controllers, mechanism switches, link watchdog |
| `0x0898` | `SIM_IO_THRUSTER_CMD_MID` | achieved impulse, for the actuator-health check |
| `0x1893` | `GNC_APP_CMD_MID` | ground and SC RTS commands in |
| `0x1894` | `GNC_APP_SEND_HK_MID` | SCH_LAB 1 Hz HK request in (also manages the table) |
| `0x08A2` | `RCS_ACT_REQ_MID` | impulse request out, echoing the cycle's `Seq` |
| `0x0895` | `GNC_APP_STATE_TLM_MID` | per-cycle state out (`GNC_APP_StateTlm_t`) |
| `0x0893` | `GNC_APP_HK_TLM_MID` | 1 Hz HK out (`GNC_APP_HkTlm_t`) |

Commands (`fsw/inc/gnc_app_msg.h`): `NOOP` (0, reports the version),
`RESET_COUNTERS` (1, also re-arms the EVS filters), `HOLD` (2), `GO` (3),
`ABORT` (4). SC RTS 2 and RTS 3 send ABORT and HOLD.

## Table

`GNC_APP.ParamTbl` (`fsw/tables/gnc_param_tbl.c`, `fsw/inc/gnc_app_tbl.h`)
holds every gain, limit and threshold. It also holds flight software's model
of the vehicle mass and inertia, which is deliberately separate from the
simulation's as-built values. Each value carries its rationale in the table
source, and the tuning history is in `docs/GNC_TUNING_LOG.md`. `GNC_CheckParams`
checks every field on load (finite, physically sensible, consistently ordered).
GNC holds the table address only while one cycle runs, and calls
`CFE_TBL_Manage` from the HK wakeup, so a new image is activated between
cycles.

## Events

IDs are in `fsw/inc/gnc_app_eventids.h`. Phase changes, hold points, ABORT,
manual takeover and NAV usable or lost are reported once per transition. The
per-cycle line ("GNC #...") is a DEBUG event and is off unless enabled.
`tools/auto_go.py` and `tools/closed_loop.sh` match the init, hold-point,
phase-change and ABORT text, so change those strings only together with the
tools. `GNC_APP_BAD_DT_EID` and `GNC_APP_TBL_ERR_EID` are binary-filtered: the
first 8 are sent, and `RESET_COUNTERS` re-arms them.

## Files

| File | Contents |
|---|---|
| `fsw/src/gnc_app.c` | the whole app: phase machine, control law, monitors, commands |
| `fsw/src/gnc_app.h` | app data, frames and fixed constants |
| `fsw/src/gnc_app_version.h` | app version (reported by NOOP) |

The quaternion rotate and conjugate helpers are shared with NAV in
`fsw/rpod_defs/inc/rpod_math.h`. `GNC_APP_ComputeControl` is bracketed by the
ES performance marker `GNC_APP_CONTROL_PERF_ID` (65).
