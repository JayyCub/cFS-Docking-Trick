# RCS: reaction control system manager

RCS is the flight-software half of the thruster chain. Each cycle GNC says what
impulse it wants (ACT_REQ: linear and angular impulse, body frame). RCS decides
how to deliver it with this vehicle's thrusters and publishes the valve
on-times (THRUSTER_CMD), which SIM_IO forwards to the valve drivers. The
hardware side only opens and closes valves.

```
GNC --ACT_REQ--> RCS --THRUSTER_CMD--> SIM_IO --> vehicle
```

## Allocation and PWM (`fsw/src/rcs_alloc.c`)

1. **Allocation.** A non-negative least-squares solve (Lawson-Hanson active
   set) of `B J = y`, `J >= 0`, over the enabled thrusters. Column `i` of `B`
   is thruster `i`'s unit-thrust force and torque `[d_i; r_i x d_i]`. Thrusters
   push only, so `J >= 0` is a hard constraint rather than a clip afterwards.
   This keeps force and torque cancellation between thrusters exact, and gives
   the closest achievable impulse when a request is outside what the thruster
   set can produce.
2. **PWM.** On-time = `J_i / Thrust_N`. If any pulse would exceed `MaxOnTime_s`,
   the whole solution is scaled down to keep its direction. A pulse below
   `MinOnTime_s` (the minimum impulse bit) is rounded up if it is at least half
   the minimum, and dropped otherwise.

THRUSTER_CMD also carries the impulse actually commanded after saturation and
the minimum impulse bit. GNC uses it for its actuator-health check and to count
abort delta-v when there is no accelerometer.

If the thruster table cannot be read, RCS still answers the request, with every
valve closed, so the lock-step keeps running.

## Interfaces

| MID | Name | Direction |
|---|---|---|
| `0x08A2` | `RCS_ACT_REQ_MID` | impulse request from GNC in, one per cycle |
| `0x1899` | `RCS_CMD_MID` | ground commands in |
| `0x0897` | `SIM_IO_SIM_STATE_MID` | IMU readings in, for the weak-thruster monitor |
| `0x18A2` | `RCS_SEND_HK_MID` | SCH_LAB 1 Hz HK request in (also manages the table) |
| `0x0898` | `SIM_IO_THRUSTER_CMD_MID` | valve on-times out, echoing the request's `Seq` |
| `0x0899` | `RCS_HK_TLM_MID` | HK telemetry out (`RCS_HkTlm_t`) |

Commands (`fsw/inc/rcs_msg.h`): `NOOP` (0, reports the version) and
`RESET_COUNTERS` (1, also re-arms the EVS filters) and `SET_THRUSTER_USE` (2: a
thruster number, and 0 to stop using it or 1 to use it again) and
`SET_ISOLATION` (3: a thruster number, and 1 to close its isolation valve or 0 to
open it).

`SET_THRUSTER_USE` works on top of the table's `Enabled` flags and leaves the
table alone. It is refused if any of the 12 pure pushes and turns would keep less
than `RCS_MIN_AUTHORITY` (10 %) of its strength. HK lists the thrusters out of use
in `OutOfUseMask`. A simulation restart (`Seq` going backwards) puts them all back.

`SET_ISOLATION` is refused in the same way when closing, counting thrusters out of use
as gone too, unless the thruster is stuck open at that moment; opening is always
accepted. HK shows the closed valves in `IsolMask`, and a simulation restart opens
them.

HK reports requests processed, saturated solves, minimum-impulse drops and
round-ups, plus the last solve's residual, longest pulse and fired-thruster mask.

HK also carries a propellant estimate, from the commanded on-times at rated
thrust and `Isp_s`: the total since the link (re)started and the last
`RCS_PROP_WINDOW_CYCLES` (60 s). Above the table's `PropWindowLimit_kg` RCS sends
event `RCS_PROP_EID` once and sets `PropAlert`, until use falls below 80 % of the
limit. Dead thrusters count, because RCS cannot tell; nothing is commanded.

## Weak and stuck-open thrusters (`fsw/src/rcs_health.c`)

A Kalman filter estimates the share of its commanded thrust each thruster
delivers. Each cycle's IMU delta-v and change of body rate (SIM_STATE `Seq` n+1)
belong to the on-times commanded the cycle before (`Seq` n), so what the vehicle
did can be set against what the table says those pulses should do. When a
thruster is below `WeakLimit` with 3-sigma confidence for 5 firing cycles, RCS
sends `RCS_THR_WEAK_EID`, sets its bit in HK's `WeakMask`, and goes on using it:
the operator decides (`SET_THRUSTER_USE`). HK also carries every estimate in
percent (`Thrust_pct`).

It learns only while a thruster fires, and rests while the body turns faster than
2 deg/s, without IMU data, when a cycle was missed, and from the first contact of
the docking ring.

**Stuck open.** Thrust that nobody commanded cannot be explained by any share of
the commanded thrust, and the filter would blame healthy thrusters for it. So
each cycle's unexplained motion is first compared with every thruster firing
through the time it was told to be shut. When the same one, at 70 to 130 % of
full thrust, explains 90 % of it for 5 cycles, RCS sends `RCS_THR_OPEN_EID` and
sets its bit in HK's `OpenMask`; from then on the filter counts it as always
firing. One thruster at a time.

**Isolation valves.** With the table's `AutoIsolate` set (the default), RCS closes
the stuck thruster's isolation valve in the same cycle: its bit goes up in
THRUSTER_CMD's `IsolMask`, `RCS_THR_ISOL_EID` is sent, and the allocator stops using
it. RCS does this whatever the remaining authority, since a thruster firing all the
time is worse than a missing one. The filter waits until the unexplained thrust stops, which clears
`OpenMask` and shows that the valve worked. If it stays set, the valve failed. Like
the rest of the monitor, the search rests above 2 deg/s and during contact, so a
thruster that sticks open then is not isolated until Dragon is steady again.

## Table

`RCS.ThrTbl` (`fsw/tables/rcs_thr_tbl.c`, `fsw/inc/rcs_tbl.h`) holds each
thruster's position relative to the CoM, its push direction and an enable flag,
plus rated thrust, the minimum and maximum on-times, the specific impulse, the
propellant alert limit, and for the weak-thruster monitor the vehicle's mass,
inertia, IMU position and the limit (`WeakLimit`). It is flight software's
own copy of the geometry, deliberately separate from the simulation's as-built
thrusters (`sim/SIM_rpod/Modified_data/geometry.py`). Mismatches are realistic
misalignment and CoM error. A load is rejected unless the thruster count fits,
the timing is positive and ordered, the propellant fields are positive, every enabled direction is a unit vector,
and at least 6 thrusters are enabled (6-DOF). A thruster can be removed from
allocation for good by clearing `Enabled` with a table load, or in flight with
`SET_THRUSTER_USE`. RCS holds the table address
only for one solve, and calls `CFE_TBL_Manage` from the HK wakeup.

Thruster numbering and groups: `docs/RCS_THRUSTER_REFERENCE.md`.

## Events

IDs are in `fsw/inc/rcs_eventids.h`. `RCS_TBL_ERR_EID` and `RCS_REQ_ERR_EID`
are binary-filtered: the first 8 are sent, and `RESET_COUNTERS` re-arms them.

## Files

| File | Contents |
|---|---|
| `fsw/src/rcs.c` | app shell: SB, table, commands, HK |
| `fsw/src/rcs_alloc.c` | NNLS allocation, PWM, table validation |
| `fsw/src/rcs_health.c` | the weak-thruster monitor |
| `fsw/src/rcs_version.h` | app version (reported by NOOP) |

`RCS_Allocate` is bracketed by the ES performance marker `RCS_ALLOC_PERF_ID`
(66).
