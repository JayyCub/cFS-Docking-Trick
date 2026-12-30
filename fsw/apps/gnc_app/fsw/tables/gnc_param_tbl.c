/* SPDX-License-Identifier: Apache-2.0 */
#include "cfe_tbl_filedef.h"
#include "gnc_app_tbl.h"

/*
** Default GNC parameter table.
**
** Field meanings are in gnc_app_tbl.h; each value below carries the reason it
** has that value. How the values got there (what was tried, what telemetry
** and the Monte Carlo runs showed) is in docs/GNC_TUNING_LOG.md.
**
** To change gains without recompiling the application:
**   1. Edit the values below.
**   2. Rebuild: scripts/cfs-dev.sh make (from the repository root)
**   3. The new gnc_param_tbl.tbl is installed to /cf/ automatically.
**   4. Restart cFS — the table is loaded from /cf/ at GNC_APP_Init time.
**
** For a running system, the table can also be uplinked via the cFS table
** service (CFE_TBL) over the ground command link without restarting cFS.
*/
GNC_ParamTbl_t GNC_ParamTbl =
{
    /* Axial guidance — the Dragon docking profile: ~0.3 m/s outside the first
       hold point, ~0.1 m/s inside it, and a constant soft-capture speed for
       the final 4 m instead of tapering toward zero. The soft-capture speed
       sits inside the IDSS contact band (0.05–0.10 m/s, IDD Rev F Table
       3.3.1.1-2) with room for control noise: at 0.10 exactly, 4 of 20
       Monte Carlo cases touched at up to 0.101 m/s. */
    .AxialKp         = 0.02f,   /* target closing speed = KP × range            */
    .MinCloseSpeed   = 0.08f,   /* soft-capture closing speed (m/s)             */
    .MaxCloseSpeed   = 0.30f,   /* outer cap, before HoldPoint1_m (m/s)          */
    .MaxCloseSpeed_Inner = 0.10f, /* inner cap, after HoldPoint1_m fires (m/s)   */

    /* Vehicle mass properties — FSW's model of the chaser as a solid cylinder,
       m = 12000 kg, r = 2 m, l = 6 m: pitch/yaw I = m(3r² + l²)/12 =
       48000 kg·m², roll I = m r²/2 = 24000 kg·m². */
    .VehicleMass     = 12000.0f,
    .Inertia_kgm2    = { 48000.0f, 48000.0f, 24000.0f },

    /* Lateral position controller — gentle, so lateral burns couple little
       into the axial channel. */
    .LatKp           = 0.02f,   /* lateral speed = KP × position error           */
    .MaxLatSpeed     = 0.05f,   /* lateral speed cap (m/s)                       */

    /* Monte Carlo trade (60 runs per point): 0.03 with a 1 mm/s APPROACH
       deadband gives 1.1 cm mean / 2.3 cm worst lateral offset at contact for
       ~5 % more propellant; 0.006 / 2 mm/s left the vehicle uncontrolled within
       0.33 m of the axis (5.0 cm mean, 9 cm worst against a 10 cm limit). */
    .LatKp_Approach    = 0.03f,

    /* Phase gates. The 15° cone is the approach corridor (also drawn by
       viewer/viewer.js); this table is its source of truth. */
    .ConeHalfAngle_deg   = 15.0f, /* deg                                                     */
    .MinAllowedLateral_m =  0.15f,/* m — floor so the gate doesn't collapse to 0 near contact */
    .CorridorMarginOut   =  0.9f, /* revert to CORRECT just inside the actual cone edge       */

    /* 5 cm: inside an IDSS-class soft-capture envelope (the guide petals cam
       several cm to ~10 cm of lateral offset into line) with margin for CW
       drift and noise during APPROACH, yet clearly above the ~1-2 cm
       sensor/actuator noise floor so the gate stays reachable. */
    .LatEntryThreshold_m = 0.05f, /* m */

    /* Settle gate: about twice the observed noise floor (~0.01 m/s lateral,
       0.004-0.006 rad/s attitude) so it means "stopped" yet stays satisfiable;
       15 cycles = 3 s at 5 Hz confirms a real convergence, not one quiet
       sample. */
    .LatEntryVelMax_ms    = 0.01f,  /* m/s — |Vel_X|,|Vel_Y| must both be below this   */
    .AttEntryRateMax_rads = 0.01f,  /* rad/s — |AngVel_X/Y/Z| must all be below this   */
    .EntrySettleCycles    = 15,     /* consecutive cycles all conditions must hold     */

    /* Well above APPROACH's 0.5° operating deadband (AttDeadband_deg × 0.5), so
       normal correction transients don't trip it, and about the ~5° angular
       stroke of the docking ring, the most misalignment it can take up. */
    .AttRevertThreshold_deg = 6.0f, /* deg */

    /* Autonomous hold-point waypoints — set to 0.0 to disable */
    .HoldPoint0_m    = 220.0f,  /* m — long approaches only; GNC pauses here for GO */
    .HoldPoint1_m    = 20.0f,   /* m — outer waypoint; GNC pauses here for GO    */
    .HoldPoint2_m    =  3.0f,   /* m — inner waypoint; GNC pauses here for GO    */

    /* Attitude controller */
    .AttKp           =  0.25f,  /* (rad/s)/rad — low enough to limit overshoot   */
    .MaxAttRate      =  0.02f,  /* rad/s — ~1.1 deg/s slew cap per axis          */

    /* 1° (0.5° in APPROACH, 2° in CORRECT): sized for the small attitude
       disturbance the canted RCS still couples into pure translation. If the
       lateral/attitude limit cycle (a correction every cycle, AngVel chatter)
       appears in telemetry, 2.0 is the earlier value to fall back on. */
    .AttDeadband_deg =  1.0f,   /* deg — skip correction when all errors < this  */

    /* Wide in CORRECT, where lateral burns disturb attitude; tight in
       APPROACH for nose-on-port precision. */
    .AttDbApproachScale = 0.5f,
    .AttDbCorrectScale  = 2.0f,

    /* 0.003 rad/s (0.17 deg/s) would cross the 1° deadband in ~6 s. If W_Z sits
       at 0.001-0.003 rad/s for many cycles without tripping it (straddling the
       noise floor), use 0.006. */
    .SpinThreshold_rads = 0.003f, /* rad/s — fires correction even inside AttDeadband_deg */

    /* CORRECT: dead zone = deadband / LatKp = 1.75 cm, about 35 % of
       LatEntryThreshold_m, so CORRECT can always converge into the gate.
       APPROACH: looser, so it coasts through sub-millimetre-per-second noise
       (see LatKp_Approach for the trade). */
    .LatVelDeadband_ms          = 0.00035f, /* m/s — CORRECT: coast below this  */
    .LatVelDeadband_Approach_ms = 0.001f,   /* m/s — APPROACH: coast below this */

    /* Brake-group deceleration measured with a 1.0 s burn on T08-T15 at
       12000 kg; a planning number for the hold-point lookahead only. */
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

    /* Half deflection: a deliberate input, not a brushed stick. */
    .HcTakeoverThreshold = 0.5f,

    /* Lateral channel steers on the docking-port point velocity (NAV), the
       derivative of the port offset it controls. 0 = CoM velocity. */
    .LatVelAtPort = 1,

    /* Phase-plane attitude. α = 0.01 rad/s² is about a third of what two
       pitch/yaw thrusters deliver on 48000 kg·m², leaving authority for
       translation. MaxAttRate (above) caps slews; the rate deadband sits just
       over the minimum angular impulse bit (~3e-4 rad/s). */
    .AttCtrlAccel_rads2   = 0.01f,
    .AttRateDeadband_rads = 0.0004f,

    /* ≈ one minimum impulse bit: 8 N·s / 12000 kg */
    .FfReleaseDv_ms = 0.0007f,

    /* Below 5 mm/s (about seven minimum impulse bits) a burn is too small to
       measure above sensor and dynamics noise, so it is not judged. Under
       half the commanded Δv points at a failed thruster rather than ordinary
       thrust dispersion. */
    .HealthMinDv_ms    = 0.005f,
    .HealthMinFraction = 0.5f,

    /* Approach envelope: 0.36 m/s out to 20 m (outer cap 0.30 + margin), 0.15 m/s
       inside 10 m (inner cap 0.10 + margin); linear in between. */
    .ProfileCount         = 4,
    .ProfileRange_m       = {0.0f, 10.0f, 20.0f, 1000.0f},
    .ProfileMaxClose_ms   = {0.15f, 0.15f, 0.36f, 0.36f},
    .ProfileGuideFrac     = 0.9f,
    .CorridorCheckRange_m = 20.0f,

    /* Twice what healthy flights reach once settled (5.8 deg; VV_REPORT F-9);
       flights that coped with a failed thruster stayed under 7 deg. */
    .AttLossThreshold_deg = 12.0f,
    /* 2.5 deg/s: 30 healthy flights peaked at 1.2 deg/s, tumbling ones at 4.7 or more.
       0.3 deg/s: healthy flights got their GO at 0.11 deg/s or less, and coast at
       0.09 deg/s or less after an abort (0.23 with T08 dead, still controllable). */
    .AttLossRate_rads     = 0.0436f,
    .GoMaxRate_rads       = 0.0052f,

    /* Collision-avoidance manoeuvre. 0.1 m/s posigrade from +V-bar rises ~180 m
       and drifts behind the station: passively safe for an orbit. */
    .CamDeltaV_ms         = 0.10f,
    .CamMaxDeltaV_ms      = 0.30f,
    .PassiveSafeRange_m   = 10.0f,
    .PassiveSafeStart_s   = 120.0f,
    .PassiveSafeHorizon_s = 5600.0f, /* one ISS orbit */

    /* 300 cycles = 60 s at 5 Hz, ample for 0.3 m/s from the brake group
       (~0.04 m/s per cycle). 0.02 m/s steps let the burn stop soon after the
       drift becomes safe. A 20 s grid resolves the CW drift (period ~93 min)
       at 275 samples per check. */
    .CamMaxCycles = 300,
    .CamStep_ms   = 0.02f,
    .DriftStep_s  = 20.0f,

    /* Undocking. The springs give about 0.05 m/s, so the 10 s without thrust
       (attitude control included) put about 0.5 m between the ports before any
       plume; the first speed asked for is the one it already has. NAV has the
       LIDAR back about 6 s after release (0.3 m), so 30 s without it is a
       fault. 20 m is hold point 1 and the corridor check's range. */
    .UndockArmTime_s     = 30.0f,
    .UndockReleaseTime_s = 60.0f,
    .UndockCoastTime_s   = 10.0f,
    .UndockNavTime_s     = 30.0f,
    .UndockSpeedMin_ms   = 0.05f,
    .UndockSpeedMax_ms   = 0.15f,
    .UndockRange_m       = 20.0f,
    .UndockBurnDv_ms     = 0.10f,
};

/*
** CFE_TBL_FILEDEF — registers this table with the cFS table service at build time.
**
** Arguments:
**   1. C variable name of the table data struct (above)
**   2. "APP_NAME.TblName" — must match GNC_APP_PARAM_TBL_NAME with "GNC_APP." prefix
**   3. Human-readable description embedded in the .tbl file header
**   4. Output .tbl binary filename (installed to /cf/ by the build system)
*/
CFE_TBL_FILEDEF(GNC_ParamTbl, GNC_APP.ParamTbl, GNC Guidance Parameter Table, gnc_param_tbl.tbl)
