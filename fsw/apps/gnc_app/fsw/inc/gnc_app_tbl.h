/* SPDX-License-Identifier: Apache-2.0 */
#ifndef GNC_APP_TBL_H
#define GNC_APP_TBL_H

#include "cfe.h"

/*
** GNC_APP parameter table name and default load path.
** The cFS table service installs compiled table binaries to /cf/ at build time.
** This path must match the CFE_TBL_FILEDEF() declaration in gnc_param_tbl.c.
*/
#define GNC_APP_PARAM_TBL_NAME "ParamTbl"
#define GNC_APP_PARAM_TBL_FILE "/cf/gnc_param_tbl.tbl"

#define GNC_PROFILE_MAX 6 /* approach-envelope breakpoints */

/*
** GNC parameter table — every gain, limit and threshold of the guidance and
** control law in one loadable struct, so operators can uplink a new set
** through the cFE table service without rebuilding the flight software. The
** load-time validator (gnc_app.c) rejects a bad image and keeps the last good
** one.
**
** VehicleMass / Inertia_kgm2 are flight software's MODEL of the vehicle,
** deliberately separate from the simulation's as-built mass properties
** (sim/SIM_rpod/Modified_data/geometry.py): the mismatch is a realistic
** mass-property uncertainty the closed loop absorbs. Thruster data lives in
** the RCS app's table (rcs_thr_tbl.c), not here.
**
** Frames: D docking frame (+Z along the docking axis toward the port, X/Y
** lateral), body B (+Z out the docking port). The values and the reason for
** each are in gnc_param_tbl.c; their tuning history is in
** docs/GNC_TUNING_LOG.md.
**
** Layout: all 4-byte fields, naturally aligned; no padding.
*/
typedef struct
{
    /*
    ** Axial guidance (APPROACH): target closing speed = AxialKp × range,
    ** clamped to [MinCloseSpeed, cap], cap = MaxCloseSpeed until hold point 1
    ** has fired and MaxCloseSpeed_Inner after it.
    */
    float AxialKp;             /* (m/s) per m of range                              */
    float MinCloseSpeed;       /* floor on the approach speed (m/s)                 */
    float MaxCloseSpeed;       /* cap before HoldPoint1_m has fired (m/s)           */
    float MaxCloseSpeed_Inner; /* cap after HoldPoint1_m has fired (m/s)            */

    /*
    ** Vehicle mass properties — FSW's model of the vehicle, used to turn the
    ** control law's Δv/Δω into impulse requests (P = m·Δv, L = I·Δω).
    */
    float VehicleMass;     /* kg                                                    */
    float Inertia_kgm2[3]; /* principal inertia about body X (pitch), Y (yaw),
                           ** Z (roll), kg·m²                                       */

    /* Lateral position controller (CORRECT): target lateral speed = LatKp ×
    ** port offset, capped at MaxLatSpeed (both phases use the cap). */
    float LatKp;       /* (m/s) per m of offset                                     */
    float MaxLatSpeed; /* m/s                                                       */

    /* Lateral gain used in place of LatKp during APPROACH: gentler, so the
    ** corrections stay small under APPROACH's tighter attitude deadband. */
    float LatKp_Approach; /* (m/s) per m of offset                                  */

    /*
    ** Phase gates. CORRECT -> APPROACH needs the port within the fixed
    ** LatEntryThreshold_m (plus the settle gate below). APPROACH -> CORRECT
    ** reverts on the approach corridor, a cone of ConeHalfAngle_deg out of the
    ** target port: the allowed offset is range × tan(ConeHalfAngle_deg), never
    ** less than MinAllowedLateral_m, and the revert fires above
    ** CorridorMarginOut of it. The cone also feeds the IN_CORRIDOR flag and
    ** the corridor monitor (CorridorStreak).
    */
    float ConeHalfAngle_deg;   /* deg                                               */
    float MinAllowedLateral_m; /* floor on the corridor radius near the port (m)   */
    float LatEntryThreshold_m; /* port offset to reach before APPROACH (m)          */
    float CorridorMarginOut;   /* fraction (0-1] of the corridor radius             */

    /*
    ** CORRECT -> APPROACH settle gate: the position check, lateral speed and
    ** attitude rate must all hold for EntrySettleCycles consecutive cycles
    ** (GNC_APP_Data.SettleCounter); any failing cycle restarts the count.
    */
    float  LatEntryVelMax_ms;    /* |lateral velocity| on both axes below this (m/s) */
    float  AttEntryRateMax_rads; /* |body rate| on all axes below this (rad/s)       */
    uint32 EntrySettleCycles;    /* consecutive cycles                               */

    /* APPROACH -> CORRECT if the attitude error on any axis exceeds this, so
    ** the vehicle doesn't keep closing while pointed the wrong way. */
    float AttRevertThreshold_deg; /* deg                                            */

    /*
    ** Autonomous hold points on the approach (range, m). SelectPhase enters
    ** HOLD (await GO) when the braking distance would carry the vehicle to the
    ** point; each fires once per approach and is re-armed by ABORT + GO.
    ** 0 disables a hold point.
    */
    float HoldPoint0_m; /* far hold point (m); only for an approach that starts     */
                        /* outside it, so a start closer in is not affected         */
    float HoldPoint1_m; /* outer hold point (m)                                     */
    float HoldPoint2_m; /* inner hold point (m)                                     */

    /*
    ** Attitude controller (phase-plane, see AttCtrlAccel_rads2): target rate
    ** = AttKp × error beyond the deadband, capped at MaxAttRate per axis.
    */
    float AttKp;      /* (rad/s) per rad                                            */
    float MaxAttRate; /* rad/s                                                      */

    /*
    ** Attitude angle deadband. The applied deadband is scaled by phase:
    ** × AttDbApproachScale in APPROACH, × AttDbCorrectScale in CORRECT, ×1 in
    ** HOLD, DEPART and UNDOCK. Inside it no correction is made unless the rate exceeds
    ** SpinThreshold_rads; it breaks the limit cycle of lateral burns
    ** disturbing attitude and attitude burns disturbing lateral. 0 disables it.
    */
    float AttDeadband_deg;    /* deg                                                */
    float AttDbApproachScale; /* APPROACH multiplier on AttDeadband_deg             */
    float AttDbCorrectScale;  /* CORRECT multiplier on AttDeadband_deg              */

    /*
    ** Rate above which a correction fires even inside the angle deadband, so a
    ** small sustained rate can't drift into a large angle error unnoticed.
    ** With the angle error near zero the resulting correction is a small
    ** rate-damping nudge.
    */
    float SpinThreshold_rads; /* rad/s, any axis                                    */

    /*
    ** Lateral velocity deadband, per phase: a velocity error below it is left
    ** alone so the minimum impulse bit doesn't bang-bang across the target.
    ** It must stay well below Kp × the smallest offset still worth correcting:
    ** the channel does nothing below an offset of deadband / Kp. CORRECT needs
    ** that dead zone well inside LatEntryThreshold_m; APPROACH can be looser.
    */
    float LatVelDeadband_ms;          /* CORRECT (m/s)                              */
    float LatVelDeadband_Approach_ms; /* APPROACH (m/s)                             */

    /*
    ** Axial braking capability — a GUIDANCE PLANNING estimate only, used by the
    ** hold-point lookahead (braking distance v²/2a). It does not size any burn:
    ** the RCS app computes on-times from its thruster table.
    */
    float AxialBrakeAccel_mss; /* m/s², sustained axial deceleration                */

    /*
    ** HOLD: target closing speed = AxialHoldKp × (Range_m - HoldRange_m),
    ** capped at ±MaxHoldSpeed, so drift accumulated during the hold is walked
    ** back to the range captured at HOLD entry, not just velocity-damped.
    */
    float AxialHoldKp;  /* (m/s) per m of range error                               */
    float MaxHoldSpeed; /* m/s                                                      */

    /*
    ** Crew manual flight (MANUAL phase, hand controllers).
    **   THC: acceleration command — ManualAccel_mss × deflection while held.
    **   RHC: rate command with rate hold — target rate ManualRate_rads ×
    **        deflection; stick released = hold zero rate. Rate errors below
    **        ManualRateDeadband_rads are ignored so the minimum impulse bit
    **        doesn't chatter back and forth around zero.
    */
    float ManualAccel_mss;         /* m/s² at full THC deflection               */
    float ManualRate_rads;         /* rad/s at full RHC deflection              */
    float ManualRateDeadband_rads; /* rad/s                                     */

    /* Hand-controller deflection (either stick, any axis, fraction of full
    ** scale) above which the crew takes over from any other phase (MANUAL). */
    float HcTakeoverThreshold; /* fraction (0-1]                                    */

    /*
    ** Lateral channel velocity source:
    **   1 = docking-port point velocity, v_cm + ω×r_port, in the docking frame —
    **       the time derivative of the port offset the channel steers on, so
    **       rotation that swings the port sideways shows up as lateral velocity
    **   0 = centre-of-mass velocity (LVLH X/Y)
    ** A flight-test lever: 0 removes the attitude coupling without a code change.
    */
    uint32 LatVelAtPort;

    /*
    ** Phase-plane attitude control. Outside the angle deadband the target rate
    ** follows the slower of the linear law (AttKp × e) and the braking curve
    ** sqrt(2·α·e) — the rate the RCS can still stop from at the planned
    ** deceleration α — capped at MaxAttRate (e = error beyond the deadband). A
    ** rate error under AttRateDeadband_rads is left alone so the minimum
    ** impulse bit doesn't chatter.
    */
    float AttCtrlAccel_rads2;   /* α, planned braking deceleration (rad/s²)        */
    float AttRateDeadband_rads; /* rad/s                                            */

    /*
    ** CW feed-forward accumulator: the per-cycle gravity-gradient / Coriolis
    ** correction (~1e-5 m/s) is far below the minimum impulse bit, so it is
    ** accumulated per docking-frame axis and released as one request once it
    ** reaches FfReleaseDv_ms — outside the velocity deadband, so the drift is
    ** cancelled instead of silently absorbed.
    */
    float FfReleaseDv_ms; /* m/s                                                    */

    /*
    ** Actuator health (UnderDeliveryStreak, LC -> HOLD): each cycle the
    ** previous cycle's commanded axial Δv is compared with the Δv the IMU
    ** measured. Commands below HealthMinDv_ms are skipped (lost in sensor and
    ** dynamics noise); delivery below HealthMinFraction of the command counts
    ** as under-delivery.
    */
    float HealthMinDv_ms;    /* m/s                                                 */
    float HealthMinFraction; /* fraction (0-1)                                      */

    /*
    ** Approach envelope: maximum closing speed vs range (piecewise linear over
    ** ProfileCount breakpoints, ranges ascending). Guidance targets stay at or
    ** below ProfileGuideFrac of it; above the limit in APPROACH/HOLD counts
    ** OverspeedStreak (LC -> HOLD). Inside CorridorCheckRange_m, a lateral
    ** offset outside the approach cone counts CorridorStreak (LC -> ABORT).
    */
    uint32 ProfileCount;
    float  ProfileRange_m[GNC_PROFILE_MAX];     /* m                                */
    float  ProfileMaxClose_ms[GNC_PROFILE_MAX]; /* m/s                              */
    float  ProfileGuideFrac;                    /* fraction (0-1]                   */
    float  CorridorCheckRange_m;                /* m                                */

    /*
    ** Loss of attitude control: under guidance, an error above this on any
    ** axis counts AttLossStreak (LC -> ABORT). A flight may start well off
    ** attitude, so it counts only once every axis has been within
    ** AttRevertThreshold_deg since guidance (re)started.
    */
    float  AttLossThreshold_deg;                /* deg                              */

    /*
    ** Turn rates (any body axis) no controlled flight reaches. Under guidance,
    ** a rate above AttLossRate_rads counts AttLossStreak whether or not the
    ** attitude has settled. GO is refused above GoMaxRate_rads: guidance must
    ** not start on a vehicle that is tumbling (stop the turn in MANUAL first).
    */
    float  AttLossRate_rads;                    /* rad/s, above MaxAttRate          */
    float  GoMaxRate_rads;                      /* rad/s                            */

    /*
    ** Abort = collision-avoidance manoeuvre (DEPART phase): retreat along the
    ** docking axis (away from the port) for at least CamDeltaV_ms, then keep
    ** burning — up to CamMaxDeltaV_ms — until the predicted free-drift (CW)
    ** trajectory stays at least PassiveSafeRange_m from the port between
    ** PassiveSafeStart_s and PassiveSafeHorizon_s from now. Then coast (IDLE).
    */
    float CamDeltaV_ms;         /* m/s                                              */
    float CamMaxDeltaV_ms;      /* m/s                                              */
    float PassiveSafeRange_m;   /* m                                                */
    float PassiveSafeStart_s;   /* s                                                */
    float PassiveSafeHorizon_s; /* s                                                */

    /*
    ** Abort manoeuvre limits and the free-drift prediction grid. DEPART ends
    ** after CamMaxCycles even if the Δv or safety goal is not met; while it
    ** burns on for passive safety it requests CamStep_ms per cycle. The
    ** passive-safety check samples the CW drift every DriftStep_s between
    ** PassiveSafeStart_s and PassiveSafeHorizon_s.
    */
    uint32 CamMaxCycles; /* control cycles                                          */
    float  CamStep_ms;   /* m/s per cycle                                           */
    float  DriftStep_s;  /* s                                                       */

    /*
    ** Undocking (UNDOCK phase). UNDOCK must follow UNDOCK_ARM within
    ** UndockArmTime_s. The hooks get UndockReleaseTime_s to open, or GNC goes
    ** back to DOCKED. Once free, nothing fires for UndockCoastTime_s, while the
    ** springs carry the vehicle off. It then backs away on the docking axis, at
    ** UndockSpeedMin_ms by the port rising linearly to UndockSpeedMax_ms at
    ** UndockRange_m, and there burns as an abort does: UndockBurnDv_ms, and on
    ** (up to CamMaxDeltaV_ms) until the free drift is passively safe.
    ** UndockNavTime_s without a usable relative solution, from release on,
    ** turns the undocking into the abort manoeuvre. Times in simulated seconds.
    */
    float UndockArmTime_s;     /* s                                                 */
    float UndockReleaseTime_s; /* s                                                 */
    float UndockCoastTime_s;   /* s                                                 */
    float UndockNavTime_s;     /* s, more than UndockCoastTime_s                    */
    float UndockSpeedMin_ms;   /* m/s                                               */
    float UndockSpeedMax_ms;   /* m/s                                               */
    float UndockRange_m;       /* m                                                 */
    float UndockBurnDv_ms;     /* m/s, at most CamMaxDeltaV_ms                      */

} GNC_ParamTbl_t;

#endif /* GNC_APP_TBL_H */
