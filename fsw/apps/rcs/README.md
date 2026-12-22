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
| `0x18A2` | `RCS_SEND_HK_MID` | SCH_LAB 1 Hz HK request in (also manages the table) |
| `0x0898` | `SIM_IO_THRUSTER_CMD_MID` | valve on-times out, echoing the request's `Seq` |
| `0x0899` | `RCS_HK_TLM_MID` | HK telemetry out (`RCS_HkTlm_t`) |

Commands (`fsw/inc/rcs_msg.h`): `NOOP` (0, reports the version) and
`RESET_COUNTERS` (1, also re-arms the EVS filters).

HK reports requests processed, saturated solves, minimum-impulse drops and
round-ups, plus the last solve's residual, longest pulse and fired-thruster mask.

## Table

`RCS.ThrTbl` (`fsw/tables/rcs_thr_tbl.c`, `fsw/inc/rcs_tbl.h`) holds each
thruster's position relative to the CoM, its push direction and an enable flag,
plus rated thrust and the minimum and maximum on-times. It is flight software's
own copy of the geometry, deliberately separate from the simulation's as-built
thrusters (`sim/SIM_rpod/Modified_data/geometry.py`). Mismatches are realistic
misalignment and CoM error. A load is rejected unless the thruster count fits,
the timing is positive and ordered, every enabled direction is a unit vector,
and at least 6 thrusters are enabled (6-DOF). A thruster can be removed from
allocation by clearing `Enabled` with a table load. RCS holds the table address
only for one solve, and calls `CFE_TBL_Manage` from the HK wakeup.

Thruster numbering and groups: `Docs/RCS_THRUSTER_REFERENCE.md`.

## Events

IDs are in `fsw/inc/rcs_eventids.h`. `RCS_TBL_ERR_EID` and `RCS_REQ_ERR_EID`
are binary-filtered: the first 8 are sent, and `RESET_COUNTERS` re-arms them.

## Files

| File | Contents |
|---|---|
| `fsw/src/rcs.c` | app shell: SB, table, commands, HK |
| `fsw/src/rcs_alloc.c` | NNLS allocation, PWM, table validation |
| `fsw/src/rcs_version.h` | app version (reported by NOOP) |

`RCS_Allocate` is bracketed by the ES performance marker `RCS_ALLOC_PERF_ID`
(66).
