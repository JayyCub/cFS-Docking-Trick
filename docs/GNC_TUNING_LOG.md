# GNC tuning log

The GNC parameter table (`fsw/apps/gnc_app/fsw/tables/gnc_param_tbl.c`,
layout in `fsw/apps/gnc_app/fsw/inc/gnc_app_tbl.h`) now says, for each field,
only what it means, its units and why it has its current value. This file
keeps the tuning history behind those values: what was tried, what the
telemetry showed and why each value moved.

The section "Source comments" holds the original comments verbatim, as they
stood in the source before they were trimmed. They were written against the
project's first simulator, a Unity scene, so they name its parts:
`DockingDetector` (the Unity contact and capture check, with its 10° attitude
limit), `ApproachCorridor` (the drawn approach cone), `ThrusterDiagnostic`
(a Unity thrust-measurement tool), the Unity `Rigidbody` mass and
`ClohessyWiltshire.cs`. The Trick/JEOD simulation replaced all of them: the
docking mechanism is `sim/models/rpod/docking` (physical petal and latch
contact, `sim/SIM_rpod/Modified_data/docking.py`) and the corridor cone is
drawn by `viewer/viewer.js`. Dates are the development dates of each change.
"LAT_CORR" is the former name of the CORRECT phase (console and event text until v1.0).

## Summary of the changes

| Parameter | History | Current |
|---|---|---|
| `MinCloseSpeed` | Floor raised so the final stretch holds a constant soft-capture speed instead of tapering to zero. Lowered from 0.10 to 0.08 m/s on 2026-12-22: at 0.10 exactly, 4 of 20 Monte Carlo cases touched at up to 0.101 m/s, over the IDSS 0.05–0.10 m/s limit; at 0.08 all 20 contact at 0.079–0.081, with no other metric moving (`tools/mc_compare.py`). | 0.08 m/s |
| `MaxCloseSpeed`, `MaxCloseSpeed_Inner` | Outer and inner caps chosen to follow the Dragon docking profile (about 0.3 m/s outside the first hold point, 0.1 m/s inside). | 0.30 / 0.10 m/s |
| `LatKp`, `MaxLatSpeed` | Reduced from 0.05 / 0.10 to cut the axial coupling of lateral burns. | 0.02 / 0.05 m/s |
| `LatKp_Approach` | Was 0.006 with a 2 mm/s deadband; a 60-runs-per-point Monte Carlo trade moved it to 0.03 with 1 mm/s once NAV port velocity and the phase-plane attitude loop removed the limit cycle. | 0.03 |
| `ConeHalfAngle_deg`, `CorridorMarginOut` | The APPROACH revert gate became corridor-relative (cone radius at the current range) after a fixed 1.5 m gate let the vehicle drift 0.86 m off-axis. | 15°, 0.9 |
| `LatEntryThreshold_m` | Fixed absolute entry gate (a corridor-relative entry gate handed off 4.46 m off-axis at 33 m), tightened 0.3 -> 0.1 -> 0.05 m on 2026-07-18. | 0.05 m |
| `LatEntryVelMax_ms`, `AttEntryRateMax_rads`, `EntrySettleCycles` | Settle gate added 2026-07-18 after APPROACH committed while attitude was still drifting; `EntrySettleCycles` raised 10 -> 15. | 0.01 m/s, 0.01 rad/s, 15 |
| `AttRevertThreshold_deg` | Added so a vehicle centred laterally but badly pointed reverts to CORRECT. | 6° |
| `AttKp`, `MaxAttRate` | AttKp reduced to limit overshoot; MaxAttRate was 0.20 rad/s before the phase-plane controller bounded slews. | 0.25, 0.02 rad/s |
| `AttDeadband_deg` | Halved 2.0 -> 1.0 on 2026-07-25 after the thruster-cant fix removed most lateral-burn attitude coupling. | 1.0° |
| `SpinThreshold_rads` | Raised 0.003 -> 0.006 on 2026-07-18 (residual roll rate straddled the threshold), halved back to 0.003 on 2026-07-25 with the deadband. | 0.003 rad/s |
| `LatVelDeadband_ms`, `LatVelDeadband_Approach_ms` | Split by phase after a shared 0.015 m/s left a 0.75 m dead zone; CORRECT tightened with the entry gate (0.0007 -> 0.00035); APPROACH 0.002 -> 0.001 with the `LatKp_Approach` trade. | 0.00035 / 0.001 m/s |
| `AxialBrakeAccel_mss` | Brake-group deceleration measured 2026-07-11 (1.0 s burn on T08-T15 at 12000 kg). | 0.189 m/s² |

## Source comments

### gnc_param_tbl.c (default values)

```c
GNC_ParamTbl_t GNC_ParamTbl =
{
    /* Axial guidance */
    .AxialKp         = 0.02f,   /* target closing speed = KP × range            */
    .MinCloseSpeed   = 0.10f,   /* floor on approach speed (m/s) — holds a constant
                                   ~0.1 m/s soft-capture speed for the final stretch
                                   instead of tapering toward zero (matches observed
                                   SpaceX Dragon terminal closing rate)               */
    .MaxCloseSpeed   = 0.30f,   /* outer cap, before HoldPoint1_m (m/s)          */
    .MaxCloseSpeed_Inner = 0.10f, /* inner cap, after HoldPoint1_m fires (m/s)   */
    /* Mirrors observed SpaceX Dragon docking profile: ~0.3 m/s outside the first
       hold point, dropping to ~0.1 m/s once past it and re-commanded to GO.      */

    /* Vehicle mass properties — FSW's model of the chaser (Unity: Rigidbody mass
       12000 kg; VehicleState solid-cylinder inertia, r = 2 m, l = 6 m):
         pitch/yaw I = m(3r² + l²)/12 = 48000 kg·m²,  roll I = m r²/2 = 24000 kg·m²
       The 2:1 pitch-to-roll ratio matches the old ThrusterDiagnostic measurement
       (roll accelerated ~2x faster than pitch/yaw for the same torque), which the
       single RotAccel constant this replaced could not represent. */
    .VehicleMass     = 12000.0f,
    .Inertia_kgm2    = { 48000.0f, 48000.0f, 24000.0f },

    /* Lateral position controller */
    .LatKp           = 0.02f,   /* lateral speed = KP × position error           */
    .MaxLatSpeed     = 0.05f,   /* lateral speed cap (m/s)                       */
    /* Reduced from 0.05/0.10 — slower lateral correction means less thruster     */
    /* force per cycle, which reduces the axial-coupling drift that was causing   */
    /* the vehicle to recede from the ISS during lateral correction.              */

    /* APPROACH lateral position gain — see doc comment in gnc_app_tbl.h.
       Both phases now hold the centerline continuously; APPROACH uses a
       softer gain to keep burns small enough to avoid the lateral/attitude
       coupling limit cycle under APPROACH's tighter attitude deadband. */
    .LatKp_Approach    = 0.03f,  /* phase 5 (Monte Carlo trade, 60 runs per point): 0.006 with
                                    a 2 mm/s deadband left lateral uncontrolled within 0.33 m
                                    of the axis (deadband / Kp) — contact lateral 5.0 cm mean,
                                    9 cm worst against a 10 cm limit. With NAV port velocity and
                                    the phase-plane attitude loop the lateral/attitude limit
                                    cycle that motivated it is gone: 0.03 / 1 mm/s gives 1.1 cm
                                    mean, 2.3 cm worst, for ~5 % more propellant.             */

    /* Corridor-relative phase gate for the APPROACH -> CORRECT revert only
       (replaces the old fixed-meter LatCorrectGate — see doc comment in
       gnc_app_tbl.h). Must track the physical corridor cone (Unity
       ApproachCorridor.coneHalfAngle) instead of a constant that goes stale
       as range changes. */
    .ConeHalfAngle_deg   = 15.0f, /* deg — must match Unity ApproachCorridor.coneHalfAngle   */
    .MinAllowedLateral_m =  0.15f,/* m — floor so the gate doesn't collapse to 0 near contact */
    .CorridorMarginOut   =  0.9f, /* revert to CORRECT just inside the actual cone edge       */

    /* CORRECT -> APPROACH entry gate: fixed absolute convergence target,
       independent of range (replaces the old CorridorMarginIn fraction, which
       let LAT_CORR hand off to APPROACH 4.46 m off-axis at 33 m range — half
       the corridor cone there, but nowhere near converged). */
    .LatEntryThreshold_m = 0.05f, /* m — LAT_CORR must reach this before entering APPROACH.
                                      Tightened from 0.3 -> 0.1 -> 0.05 over the course of
                                      2026-07-18. 0.05m sits with margin under real docking
                                      capture envelopes (IDSS/NDS-class mechanical capture
                                      tolerates several cm to ~10cm laterally, several degrees
                                      angularly — the ring's own guide petals do final
                                      centering, GNC only needs to deliver into that envelope
                                      reliably) — deliberately tighter than strictly required
                                      so APPROACH has margin against CW drift/noise, while
                                      still being clearly above the observed ~0.01-0.02m
                                      sensor/actuator noise floor so the gate stays reachable.
                                      See LatVelDeadband_ms below — tightened to match, same
                                      proportion as the 0.3->0.1 step. */

    /* CORRECT -> APPROACH settle gate — see doc comment in gnc_app_tbl.h. Added
       2026-07-18: a run that hit LatEntryThreshold_m still had attitude visibly
       drifting on all three axes at the exact cycle APPROACH committed, so axial
       closure and residual attitude motion fought each other from the first
       APPROACH cycle. These three add "stopped and steady," not just "position
       crossed a line," to the entry condition.
       LatEntryVelMax_ms / AttEntryRateMax_rads: left UNCHANGED when
         LatEntryThreshold_m tightened to 0.05 — unlike LatVelDeadband_ms, these
         aren't mathematically tied to the position threshold (they're "is it
         genuinely stopped," not "how small is the position error"), and they're
         already only ~2x the observed 0.004-0.006 rad/s / ~0.01 m/s noise floor.
         Tightening them further risked the settle gate never being satisfiable
         at all given real sensor/actuator noise — the same failure mode that
         motivated adding EntrySettleCycles in the first place.
       EntrySettleCycles: raised 10 -> 15 (3s @ 5Hz, was 2s) — a tighter position
         target benefits from a longer hold to confirm it's a real convergence
         and not one lucky low-noise sample, now that LatEntryThreshold_m gives
         less room for a spurious pass. */
    .LatEntryVelMax_ms    = 0.01f,  /* m/s — |Vel_X|,|Vel_Y| must both be below this   */
    .AttEntryRateMax_rads = 0.01f,  /* rad/s — |AngVel_X/Y/Z| must all be below this   */
    .EntrySettleCycles    = 15,     /* consecutive cycles all conditions must hold     */

    /* APPROACH -> CORRECT attitude revert — see doc comment in gnc_app_tbl.h.
       6.0 sits with 4° of margin below DockingDetector's 10° capture requirement
       (Assets/DockingDetector.cs maxAttitudeError) and well above AttDeadband_deg's
       1° APPROACH operating band (2.0 x 0.5), so normal correction transients
       don't trip it. */
    .AttRevertThreshold_deg = 6.0f, /* deg — revert APPROACH->CORRECT if any axis exceeds this */

    /* Autonomous hold-point waypoints — set to 0.0 to disable */
    .HoldPoint1_m    = 20.0f,   /* m — outer waypoint; GNC pauses here for GO    */
    .HoldPoint2_m    =  3.0f,   /* m — inner waypoint; GNC pauses here for GO    */

    /* Attitude PD controller */
    .AttKp           =  0.25f,  /* (rad/s)/rad — reduced to limit overshoot      */
    .MaxAttRate      =  0.02f,  /* rad/s — cap per axis (~1.1 deg/s; was 0.20 before the
                                   phase-5 phase-plane controller bounded slews itself) */

    /* Attitude deadband — breaks the lateral↔attitude coupling limit cycle      */
    /* HALVED 2026-07-25 (2.0 -> 1.0) after the RCS thruster-cant fix: the 2.0°
       baseline was sized for the ~0.5-1° lateral-burn coupling measured with the
       old (misangled) thruster geometry. Post-fix ThrusterDiagnostic data shows
       ~0 coupling on pure translation commands, so the disturbance this deadband
       was protecting against should be much smaller now. Unverified in closed-
       loop flight — if the old lateral<->attitude limit cycle (chatter every
       cycle, correction burns feeding back into lateral motion) reappears in
       AngVel_X/Y/Z telemetry, revert to 2.0. */
    .AttDeadband_deg =  1.0f,   /* deg — skip correction when all errors < this  */
    /* In APPROACH phase the code tightens this to 0.5× (0.5°) automatically so
       attitude is held more precisely as the vehicle closes on the port.          */

    /* Spin-rate override — see doc comment in gnc_app_tbl.h.
       RETUNED 2026-07-18 using the AngVel_X/Y/Z telemetry added for exactly this
       purpose. A 2026-07-18 LAT_CORR run showed sustained roll rate sitting at
       W_Z=0.001-0.003 rad/s for ~130 consecutive cycles (26s) — right on top of
       the old 0.003 threshold, so it never reliably cleared `> spin_th` and the
       roll error was left to drift on AttDeadband_deg alone, climbing from 0° to
       4° unpunished before the angle deadband finally caught it (by which point
       the correction was a large, near-saturated multi-axis burn — see the
       LAT_CORR +Fz coupling feedforward comment below for what that triggered).
       Raised to 0.006 rad/s — a clear 2x margin above the observed 0.003 rad/s
       noise floor — so a genuine sustained residual rate reliably trips the
       override instead of straddling it.

       HALVED BACK 2026-07-25 (0.006 -> 0.003) alongside AttDeadband_deg, same
       rationale: the 0.001-0.003 rad/s noise floor above was measured with the
       old thruster geometry, which fed real coupling noise into AngVel. If the
       post-fix noise floor hasn't actually dropped, this value will straddle it
       again exactly like the pre-07-18 setting did — watch for W_Z sitting flat
       at 0.001-0.003 rad/s for many consecutive cycles without ever tripping
       `> spin_th`, and revert to 0.006 if so. */
    .SpinThreshold_rads = 0.003f, /* rad/s — fires correction even inside AttDeadband_deg */

    /* Lateral velocity deadband — see doc comment in gnc_app_tbl.h. Now split
       by phase so CORRECT's convergence precision and APPROACH's anti-chatter
       margin don't have to share one value.

       CORRECT: tightened again, 0.0007 -> 0.00035, tracking LatEntryThreshold_m's
       0.1m -> 0.05m drop with the same proportion as the previous 0.3->0.1 step
       (dead zone = deadband/LatKp(0.02), so halving the deadband when the entry
       gate also halves holds the dead-zone-to-gate ratio at ~35%, the same
       comfortable margin used each time this has been tightened — see the
       LAT_CORR-stuck-at-0.75m history in the header doc comment for what
       happens when that margin isn't kept).

       APPROACH: kept at 0.002, unchanged since the original phase split —
       this tightening pass is CORRECT-only, same as last time. */
    .LatVelDeadband_ms          = 0.00035f, /* m/s — CORRECT: coast below this */
    .LatVelDeadband_Approach_ms = 0.001f,   /* m/s — APPROACH: coast below this (phase 5:
                                               was 0.002, see LatKp_Approach) */
    /* The limit cycle: lateral burn disturbs roll ~0.5–1°; at AttKp=0.50 that   */
    /* fires a correction every cycle; the correction couples back into lateral.  */
    /* With a 2° deadband, sub-2° perturbations coast rather than being fought.  */

    /* Axial braking capability — guidance planning estimate for the hold-point
    ** lookahead only (no longer sizes burns). 0.189 m/s² is the brake-group
    ** deceleration last measured by ThrusterDiagnostic (2026-07-11, 1.0 s burn
    ** on T08-T15 at 12000 kg). */
    .AxialBrakeAccel_mss = 0.189f,

    /* Axial hold-position controller (HOLD phase) — same magnitude as LatKp/
    ** MaxLatSpeed; gentle enough not to fight the brake burn's own overshoot
    ** while still walking accumulated range drift back to HoldRange_m. */
    .AxialHoldKp     = 0.02f,   /* target closing speed = KP × range error (m/s per m) */
    .MaxHoldSpeed    = 0.05f,   /* cap on hold-correction closing speed (m/s)          */

    /* Crew manual flight (MANUAL phase). Full THC ≈ 240 N of net thrust at
       12000 kg; full RHC = 1 °/s. The rate-hold deadband sits above the RCS
       minimum angular impulse bit (~14 N·m·s ≈ 3e-4 rad/s in pitch/yaw, 6e-4 in
       roll) so rate hold doesn't limit-cycle one impulse bit either side of 0. */
    .ManualAccel_mss         = 0.02f,
    .ManualRate_rads         = 0.0175f,
    .ManualRateDeadband_rads = 0.0008f,

    /* Lateral channel steers on the docking-port point velocity (NAV), the
       derivative of the port offset it controls. 0 = old CoM velocity. */
    .LatVelAtPort = 1,

    /* Phase-plane attitude (phase 5). α = 0.01 rad/s² is about a third of what
       two pitch/yaw thrusters deliver on 48000 kg·m², leaving authority for
       translation. MaxAttRate (above) caps slews; the rate deadband sits just
       over the minimum angular impulse bit (~3e-4 rad/s). */
    .AttCtrlAccel_rads2   = 0.01f,
    .AttRateDeadband_rads = 0.0004f,

    /* ≈ one minimum impulse bit: 8 N·s / 12000 kg */
    .FfReleaseDv_ms = 0.0007f,

    /* Approach envelope: 0.36 m/s out to 20 m (outer cap 0.30 + margin), 0.15 m/s
       inside 10 m (inner cap 0.10 + margin); linear in between. */
    .ProfileCount         = 4,
    .ProfileRange_m       = {0.0f, 10.0f, 20.0f, 1000.0f},
    .ProfileMaxClose_ms   = {0.15f, 0.15f, 0.36f, 0.36f},
    .ProfileGuideFrac     = 0.9f,
    .CorridorCheckRange_m = 20.0f,

    /* Collision-avoidance manoeuvre. 0.1 m/s posigrade from +V-bar rises ~180 m
       and drifts behind the station: passively safe for an orbit. */
    .CamDeltaV_ms         = 0.10f,
    .CamMaxDeltaV_ms      = 0.30f,
    .PassiveSafeRange_m   = 10.0f,
    .PassiveSafeStart_s   = 120.0f,
    .PassiveSafeHorizon_s = 5600.0f, /* one ISS orbit */
};
```

### gnc_app_tbl.h (field documentation)

```c
/*
** GNC parameter table — all gains and physical constants in one loadable struct.
**
** Moving these values out of #define constants into a CFE_TBL struct means
** ground operators can uplink a new gain set at any time without recompiling cFS.
** The table service validates the incoming image, then swaps it in on the next
** GNC wakeup cycle.  This is the standard cFS mechanism for on-orbit gain tuning.
**
** VehicleMass / Inertia_kgm2 are flight software's MODEL of the vehicle. If they
** differ from the Unity Rigidbody (the "real" vehicle) the controller simply
** over/under-corrects a little and closes the loop next cycle — a realistic
** mass-property uncertainty, not a coupling bug. Thruster data lives in the
** RCS app's table (rcs_thr_tbl.c), not here.
**
** Layout: all 4-byte floats, naturally aligned; no padding required.
*/
typedef struct
{
    /*
    ** Axial guidance channel
    */
    float AxialKp;          /* target closing speed = KP × range  (m/s per m) */
    float MinCloseSpeed;    /* floor on approach speed             (m/s)        */
    float MaxCloseSpeed;    /* outer cap on approach speed, before HoldPoint1_m is passed (m/s) */
    float MaxCloseSpeed_Inner; /* tighter cap once HoldPoint1_m has fired (m/s) — models the
                                ** real-world profile of a faster outer approach speed and a
                                ** slower, more cautious speed once inside the first hold point. */

    /*
    ** Vehicle mass properties — FSW's model of the vehicle, used to turn the
    ** control law's Δv/Δω into impulse requests (P = m·Δv, L = I·Δω).
    ** Thruster force, geometry and burn timing live in the RCS app's table.
    */
    float VehicleMass;      /* kg                                               */
    float Inertia_kgm2[3];  /* principal inertia about body X (pitch), Y (yaw),
                            ** Z (roll), kg·m²                                  */

    /*
    ** Lateral position controller
    */
    float LatKp;            /* lateral speed = KP × position error (m/s per m) */
    float MaxLatSpeed;      /* lateral speed cap                   (m/s)        */

    /*
    ** APPROACH lateral position gain.
    **
    ** APPROACH holds the centerline continuously, same as CORRECT, but with a
    ** gentler gain. The attitude deadband tightens to 0.5× in APPROACH (nose-
    ** on-port precision), leaving less headroom to absorb the attitude
    ** disturbance each lateral burn causes before it trips a correction and
    ** couples back into lateral (the limit cycle documented on AttDeadband_deg
    ** below). A softer gain means smaller, more frequent corrective nudges
    ** instead of CORRECT's stronger pull — still always tracking the axis,
    ** just less likely to kick off that coupling.
    */
    float LatKp_Approach;    /* lateral speed = KP × position error (m/s per m),
                              ** used in place of LatKp during APPROACH           */

    /*
    ** Corridor-relative phase gate (APPROACH → CORRECT revert only).
    **
    ** The physical docking corridor (Unity ApproachCorridor.cs) is a cone of
    ** half-angle ConeHalfAngle_deg from the target port, so the *absolute*
    ** lateral offset it tolerates shrinks with range: allowed_m = Range_m *
    ** tan(ConeHalfAngle_deg). A fixed-meter gate doesn't scale with that — a
    ** threshold loose enough to avoid nuisance re-entries at long range becomes
    ** far looser than the real corridor at short range. That mismatch is what
    ** let the vehicle drift to 0.86 m off-axis while still reading as "inside
    ** the gate" at a fixed 1.5 m threshold.
    **
    ** ConeHalfAngle_deg must match Unity's ApproachCorridor.coneHalfAngle.
    **
    ** This pair only governs the *revert* to CORRECT once APPROACH is already
    ** underway — the physical corridor is the right reference for "has this
    ** gotten dangerously off-axis for the current range." The CORRECT → APPROACH
    ** *entry* gate is LatEntryThreshold_m below instead: a fixed absolute value,
    ** because "is initial convergence good enough to commit to closure" is a
    ** mission-precision choice, not a function of how forgiving the corridor
    ** happens to be at long range (a corridor-relative entry gate let LAT_CORR
    ** hand off to APPROACH 4.46 m off-axis at 33 m range — technically inside
    ** half the cone, but nowhere near "converged").
    */
    float ConeHalfAngle_deg;   /* deg — must match Unity ApproachCorridor.coneHalfAngle        */
    float MinAllowedLateral_m; /* m — floor on the corridor radius so the gate doesn't vanish
                                ** to zero right at the port                                   */
    float LatEntryThreshold_m; /* m — fixed absolute offset LAT_CORR must converge to before
                                ** entering APPROACH, independent of range                     */
    float CorridorMarginOut;   /* fraction (0-1) of corridor radius — revert to CORRECT once
                                ** offset exceeds this fraction                                */

    /*
    ** CORRECT -> APPROACH settle gate (rate + duration).
    **
    ** LatEntryThreshold_m alone is a single-sample position check: the instant
    ** LateralOffset_m crosses it, APPROACH commits and Channel 1 immediately
    ** starts axial closure — even if lateral velocity or attitude rate are
    ** still actively changing at that exact instant. These three fields add a
    ** real "stopped and steady" requirement on top of the position check:
    ** lateral speed and attitude rate must also be under their own thresholds,
    ** and all three conditions must hold simultaneously for EntrySettleCycles
    ** consecutive wakeup cycles (tracked by GNC_APP_Data.SettleCounter) before
    ** the transition actually fires. Any cycle where any condition fails resets
    ** the counter to zero — no partial credit across a blip.
    */
    float LatEntryVelMax_ms;    /* m/s — |Vel_X| and |Vel_Y| must both be below this   */
    float AttEntryRateMax_rads; /* rad/s — |AngVel_X/Y/Z| must all be below this       */
    uint32 EntrySettleCycles;   /* consecutive cycles all conditions must hold         */

    /*
    ** APPROACH -> CORRECT attitude revert threshold.
    **
    ** The lateral corridor gate above will pull the vehicle back to CORRECT if
    ** it drifts too far off-axis, but nothing previously checked attitude
    ** during APPROACH — a vehicle that stayed laterally centered while tilting
    ** or yawing hard would sail through unchecked until DockingDetector's
    ** one-shot maxAttitudeError (10°, checked only at contact) failed capture.
    ** This mirrors the corridor check for the rotational axes: if the worst of
    ** |PitchError_deg|, |YawError_deg|, |RollError_deg| exceeds this during
    ** APPROACH, revert to CORRECT (whose wider AttDeadband_deg and station-kept
    ** axial channel give the attitude loop room to actually recover) instead of
    ** continuing to close range while pointed the wrong way. Set clearly below
    ** the 10° capture requirement so there's real margin to correct before
    ** contact, but well above AttDeadband_deg's 1° APPROACH operating band so
    ** normal correction transients don't trigger nuisance reverts.
    */
    float AttRevertThreshold_deg; /* deg — revert APPROACH->CORRECT if any axis exceeds this */

    /*
    ** Autonomous hold-point waypoints (range thresholds, approach axis).
    ** SelectPhase transitions to HOLD when range drops to or below each
    ** threshold during APPROACH.  Each hold point fires at most once per
    ** approach sequence; re-armed only when an ABORT+GO is received.
    ** Set to 0.0 to disable a hold point.
    */
    float HoldPoint1_m;     /* m — outer proximity-ops waypoint (e.g. 10 m)    */
    float HoldPoint2_m;     /* m — inner proximity-ops waypoint (e.g.  3 m)    */

    /*
    ** Attitude PD controller
    ** AttKp: target angular rate = AttKp × attitude error (rad).
    ** MaxAttRate: clamp on commanded angular rate (rad/s) per axis.
    */
    float AttKp;            /* (rad/s)/rad — attitude proportional gain         */
    float MaxAttRate;       /* rad/s — max commanded angular rate per axis      */

    /*
    ** Attitude deadband
    ** Attitude corrections are suppressed on all axes when ALL three errors
    ** (pitch, yaw, roll) are within this threshold in degrees AND the vehicle
    ** is not spinning fast (SpinThreshold_rads below).  This breaks the limit
    ** cycle caused by lateral correction burns disturbing attitude, which then
    ** triggers corrective burns that themselves couple back into lateral — the
    ** core feedback loop.  Set to 0.0 to disable (always correct attitude, old
    ** behaviour).
    */
    float AttDeadband_deg;  /* deg — skip attitude correction below this error  */

    /*
    ** Spin-rate override.
    **
    ** Even inside AttDeadband_deg, a nonzero angular rate this small or larger
    ** still fires a correction — otherwise a small *sustained* residual rate
    ** (e.g. left over from an earlier correction's overshoot) can silently
    ** accumulate into a large angle error over many seconds before the angle
    ** deadband itself ever notices. Deliberately tighter than it looks: with
    ** angle error near zero (that's the only time this override matters — a
    ** large angle error already fires unconditionally), AttitudeAxis's own
    ** omega_tgt = AttKp × error comes out near zero too, so the resulting
    ** correction is naturally a small rate-damping nudge, not a large shove —
    ** this does not reintroduce the angle-deadband's chatter problem, it only
    ** catches drift the angle deadband was never meant to allow indefinitely.
    */
    float SpinThreshold_rads; /* rad/s — fires correction even inside AttDeadband_deg
                               ** once |AngVel| on any axis reaches this              */

    /*
    ** Lateral velocity deadband — split by phase.
    **
    ** Only fire a lateral correction burn when the velocity error exceeds this
    ** threshold.  Without it, 400 N thrusters create a bang-bang limit cycle:
    ** each impulse overshoots the target lateral velocity, the next cycle
    ** fires the opposite direction, and so on — visible as F_x alternating
    ** sign every cycle.  A small deadband lets the vehicle coast through tiny
    ** velocity errors instead of chasing them.
    **
    ** MUST stay well below Kp × (smallest lateral offset still worth actively
    ** correcting) for the phase it applies to — GNC_APP_LateralAxis's target
    ** velocity is v_tgt = -Kp × pos, so if the deadband exceeds that product
    ** the controller never clears it and does nothing at all below
    ** pos = deadband / Kp. At the old shared 0.015, that floor was
    ** 0.015/0.02 = 0.75 m — larger than LatEntryThreshold_m, so LAT_CORR could
    ** get stuck orbiting the edge of that dead zone forever, never converging
    ** enough to hand off to APPROACH (confirmed in telemetry: F=(0,0,0) for
    ** 80+ consecutive cycles while Lat climbed freely from 0.67 m to 0.85 m).
    **
    ** CORRECT needs a tight deadband so it can actually converge to
    ** LatEntryThreshold_m (dead zone must sit comfortably inside that gate).
    ** APPROACH wants a looser one: LatKp_Approach is already halved so its
    ** burns stay small, but constantly re-firing on sub-centimeter noise still
    ** disturbs attitude and feeds the lateral/attitude limit cycle documented
    ** on AttDeadband_deg — a wider dead zone here lets it coast through that
    ** noise instead of chasing it. A single shared value could not satisfy
    ** both constraints at once, hence the split.
    */
    float LatVelDeadband_ms;          /* m/s — CORRECT phase deadband */
    float LatVelDeadband_Approach_ms; /* m/s — APPROACH phase deadband (looser) */

    /*
    ** Axial braking capability — a GUIDANCE PLANNING estimate only, used by the
    ** hold-point lookahead (braking distance v²/a). It does not size any burn:
    ** the RCS app computes on-times from its thruster table.
    */
    float AxialBrakeAccel_mss;  /* m/s² — sustained axial deceleration the RCS can deliver */

    /*
    ** Axial hold-position controller (HOLD phase only)
    ** Velocity-only station-keep (target closing speed = 0) cancels drift rate
    ** but never corrects accumulated range drift once it has occurred. This adds
    ** proportional position feedback toward the range captured when HOLD was
    ** entered (GNC_APP_Data.HoldRange_m), identical in structure to LatKp/MaxLatSpeed.
    */
    float AxialHoldKp;       /* target closing speed = KP × (Range_m - HoldRange_m) (m/s per m) */
    float MaxHoldSpeed;      /* cap on hold-correction closing speed                (m/s)        */

    /*
    ** (Telemetry-loss timeout removed in realism phase 3: the threshold is now
    ** the LC link-loss watchpoint in sample_defs/cpu1/tables/lc_def_wdt.c.)
    */

    /*
    ** Crew manual flight (MANUAL phase, hand controllers).
    **   THC: acceleration command — ManualAccel_mss × deflection while held.
    **   RHC: rate command with rate hold — target rate ManualRate_rads ×
    **        deflection; stick released = hold zero rate. Rate errors below
    **        ManualRateDeadband_rads are ignored so the minimum impulse bit
    **        doesn't chatter back and forth around zero.
    */
    float ManualAccel_mss;         /* m/s² at full THC deflection            */
    float ManualRate_rads;         /* rad/s at full RHC deflection           */
    float ManualRateDeadband_rads; /* rad/s — rate-hold deadband             */

    /*
    ** Lateral channel velocity source (realism phase 4).
    **   1 = docking-port point velocity, v_cm + ω×r_port, in the docking frame —
    **       the true time derivative of the port lateral offset the channel
    **       steers on. Rotation that swings the port sideways now shows up as
    **       lateral velocity (at 3.9 m from the CoM, 0.003 rad/s is 1.2 cm/s).
    **   0 = centre-of-mass velocity (LVLH X/Y) — the pre-phase-4 behaviour,
    **       which mixed a port position with a CoM velocity.
    ** A flight-test lever: if 1 couples badly with the attitude loop, 0 puts
    ** the old behaviour back without a code change.
    */
    uint32 LatVelAtPort;

    /*
    ** Phase-plane attitude control (realism phase 5). Outside the angle
    ** deadband the target rate follows the slower of a linear law (AttKp × e)
    ** and the braking curve sqrt(2·α·e) — the rate the RCS can still stop from
    ** at a planned deceleration α — capped at MaxAttRate (e = error beyond the
    ** deadband). A rate error under AttRateDeadband_rads is left alone so the
    ** minimum impulse bit doesn't chatter; inside the angle deadband only a
    ** drift faster than SpinThreshold_rads is corrected.
    */
    float AttCtrlAccel_rads2;   /* rad/s² — planned braking deceleration (well under RCS authority) */
    float AttRateDeadband_rads; /* rad/s — ignored rate error outside the angle deadband            */

    /*
    ** CW feed-forward accumulator: the per-cycle gravity-gradient / Coriolis
    ** correction (~1e-5 m/s) is far below the minimum impulse bit, so it is
    ** accumulated per axis and released as one request once it reaches
    ** FfReleaseDv_ms — outside the velocity deadband, so drift is actually
    ** cancelled instead of silently absorbed (the V-bar lateral drift).
    */
    float FfReleaseDv_ms;

    /*
    ** Approach envelope: maximum closing speed vs range (piecewise linear over
    ** ProfileCount breakpoints, ranges ascending). Guidance targets stay at or
    ** below ProfileGuideFrac of it; above the limit in APPROACH/HOLD counts
    ** OverspeedStreak (LC -> HOLD). Inside CorridorCheckRange_m, a lateral
    ** offset outside the approach cone counts CorridorStreak (LC -> ABORT).
    */
    uint32 ProfileCount;
    float  ProfileRange_m[GNC_PROFILE_MAX];
    float  ProfileMaxClose_ms[GNC_PROFILE_MAX];
    float  ProfileGuideFrac;
    float  CorridorCheckRange_m;

    /*
    ** Abort = collision-avoidance manoeuvre (DEPART phase): retreat along the
    ** docking axis (away from the port) for at least CamDeltaV_ms, then keep
    ** burning — up to CamMaxDeltaV_ms — until the predicted free-drift (CW)
    ** trajectory stays at least PassiveSafeRange_m from the port between
    ** PassiveSafeStart_s and PassiveSafeHorizon_s from now. Then coast (IDLE).
    */
    float CamDeltaV_ms;
    float CamMaxDeltaV_ms;
    float PassiveSafeRange_m;
    float PassiveSafeStart_s;
    float PassiveSafeHorizon_s;

} GNC_ParamTbl_t;
```

### gnc_app.c, GNC_APP_SelectPhase (entry and revert gates)

```c
    /*
    ** Lateral offset gate with hysteresis.
    **
    ** Entry (CORRECT -> APPROACH) uses a fixed absolute threshold: initial
    ** convergence should mean actually near the axis, not just "within some
    ** fraction of however forgiving the corridor happens to be at this range"
    ** (a corridor-relative entry gate let LAT_CORR hand off to APPROACH 4.46 m
    ** off-axis at 33 m range).
    **
    ** RETUNED 2026-07-18: position-only was a single-sample check — the instant
    ** LateralOffset_m ticked under the threshold, APPROACH committed and started
    ** axial closure (Channel 1 floors at MinCloseSpeed) even though lateral
    ** velocity and attitude rate were often still actively changing at that
    ** exact moment (a 2026-07-18 run entered APPROACH at Lat=0.10m while attitude
    ** was still visibly drifting on all three axes). That's what "slow and smooth
    ** to the centerline, get still, THEN approach" was asking for and position-only
    ** couldn't deliver — closure and residual attitude motion ended up fighting
    ** each other from the first APPROACH cycle. Entry now also requires lateral
    ** speed and attitude rate under their own thresholds, held for
    ** EntrySettleCycles consecutive cycles (SettleCounter below) — a real
    ** "stopped and steady," not just "position happened to cross a line."
    **
    ** Revert (APPROACH -> CORRECT) stays corridor-relative: "allowed" is the
    ** radius of the real docking corridor cone at the current range, so once
    ** underway, the gate tightens automatically as the vehicle closes in
    ** instead of using one constant across the whole approach.
    */
```
