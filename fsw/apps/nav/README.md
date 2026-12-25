# NAV: relative navigation

NAV turns the raw sensor readings in each SIM_STATE (IMU, star tracker, LIDAR
range/bearing and pose, relative GPS, the ISS state and attitude broadcast) into
the navigation solution GNC flies on. It publishes one NAV_SOLUTION per
SIM_STATE, valid or not, because GNC answers every one and the lock-step waits
for that answer.

```
SIM_IO --SIM_STATE--> NAV --NAV_SOLUTION--> GNC --ACT_REQ--> RCS --THRUSTER_CMD--> SIM_IO
```

## Estimation (`fsw/src/nav_filter.c`)

The estimation core makes no cFE calls, so it can be built and tested on a host.
Each cycle `NAV_Step` runs:

0. **LVLH** from the ISS state-vector broadcast, propagated two-body over its
   age (at most `IssLinkMaxAge_s`). This gives the LVLH frame, its angular rate
   and the mean motion. With no fresh broadcast, LVLH is unknown and the
   solution is invalid.
1. **Attitude**: a multiplicative EKF on the inertial attitude, the gyro bias
   and the error of the broadcast ISS attitude, which drifts slowly. It
   propagates on the bias-corrected gyro and updates on the star tracker and
   the LIDAR pose solution. The pose is measured against the ISS, so it sees the
   chaser's attitude error and the broadcast's together; the star tracker sees
   only the chaser's, and that separates them. The broadcast is corrected by the
   estimate, up to `IssAttErrMax_rad`, before anything uses it. Every fix goes through a chi-square gate, and the
   filter re-initialises after `MaxConsecRejects` rejections in a row.
2. **Translation**: a 9-state Kalman filter (chaser CoM relative to the ISS CoM
   in LVLH, plus accelerometer bias). It propagates with Clohessy-Wiltshire
   dynamics and the IMU delta-v, and updates on LIDAR range, azimuth and
   elevation, with the same gate and re-initialisation as the attitude filter.
   Without a usable LIDAR fix it takes the docking camera's: the directions to at
   least 3 known port features, solved for position by least squares (`CamFix`),
   with an allowance for the camera's fixed errors. Relative GPS is used only on
   cycles with neither, weighted for an error
   that drifts over `RelGpsTau_s`: repeated readings hardly improve on one. The
   solution is valid only within `PreciseFixMaxAge_s` of the last LIDAR or camera fix used. When the
   capture switch clears (undocking), the filter restarts. The
   covariance is in double precision with a Joseph-form update.

From those it forms the docking-port quantities in the docking frame D: port
offset and velocity (including omega x r), range, closing speed, lateral offset,
and the attitude error to the docking attitude. Non-finite or malformed sensor
readings are discarded before they reach a filter.

## Interfaces

| MID | Name | Direction |
|---|---|---|
| `0x0897` | `SIM_IO_SIM_STATE_MID` | sensor readings in; also the cycle trigger |
| `0x18D0` | `NAV_CMD_MID` | ground commands in |
| `0x18D1` | `NAV_SEND_HK_MID` | SCH_LAB 1 Hz HK request in (also manages the table) |
| `0x08D1` | `NAV_SOLUTION_MID` | navigation solution out (`NAV_SolutionMsg_t`); LC watches `ConsecRpsRejects` |
| `0x08D0` | `NAV_HK_TLM_MID` | HK telemetry out (`NAV_HkTlm_t`) |

`NAV_SOLUTION.Status` carries the `NAV_STATUS_*` validity bits
(`fsw/inc/nav_status.h`). Check them before using a group of fields.

Commands (`fsw/inc/nav_msg.h`): `NOOP` (0, reports the version),
`RESET_COUNTERS` (1, also re-arms the EVS filters), `RESET_FILTER` (2, drops the
translation filter so it re-initialises on the next LIDAR fix).

## Table

`NAV.CfgTbl` (`fsw/tables/nav_cfg_tbl.c`, `fsw/inc/nav_tbl.h`) holds flight
software's own model of the chaser and target port geometry and the sensor
mounting, plus the sensor noise model, filter tuning, gates and validity limits.
It is deliberately a separate copy from the simulation's as-built geometry
(`sim/SIM_rpod/Modified_data/geometry.py`): the difference between the two is
modelling error the filters have to cope with. `NAV_CheckConfig` validates every
load. NAV holds the table address only while one cycle runs, and calls
`CFE_TBL_Manage` from the HK wakeup.

## Events

IDs are in `fsw/inc/nav_eventids.h`. Events are sent on transitions only
(relative nav valid or lost, attitude valid or lost, LIDAR acquired or lost,
docking camera taking over or LIDAR back,
filter initialised or recovered, ISS attitude correction at its limit). `tools/auto_go.py` waits for
"relative nav VALID". `NAV_TBL_ERR_EID`, `NAV_BAD_DT_EID` and `NAV_MSG_ERR_EID`
are binary-filtered: the first 8 are sent, and `RESET_COUNTERS` re-arms them.

## Files

| File | Contents |
|---|---|
| `fsw/src/nav.c` | app shell: SB, table, commands, HK, transition events |
| `fsw/src/nav_filter.c`, `nav_filter.h` | estimation core (no cFE calls) |
| `fsw/inc/nav_msg.h` | NAV_SOLUTION and HK layouts (decoded by the ground console and `tools/fdr_decode.py`) |
| `fsw/src/nav_version.h` | app version (reported by NOOP) |

The quaternion rotate and conjugate helpers are shared with GNC in
`fsw/rpod_defs/inc/rpod_math.h`. `NAV_Step` is bracketed by the ES performance
marker `NAV_FILTER_PERF_ID` (64).
