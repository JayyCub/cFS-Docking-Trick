/* SPDX-License-Identifier: Apache-2.0 */
#include "cfe_tbl_filedef.h"
#include "rcs_tbl.h"

/*
** Dragon RCS geometry as FSW models it: body frame (+Z out the docking port,
** +Y up, right-handed), relative to the CoM FSW believes in. The simulation's
** "as-built" thrusters (sim/SIM_rpod/Modified_data/geometry.py) also carry
** per-unit thrust and pointing errors FSW does not know about.
**
**   T00-T03  aft-facing deorbit thrusters — disabled for proximity ops
**   T04-T07  approach group (+Z, canted)
**   T08-T11  brake-yaw group (-Z, strongly canted outboard)
**   T12-T15  brake-pitch group (-Z, canted outboard)
*/
RCS_ThrTbl_t RCS_ThrTbl = {
    .NumThrusters = 16,
    .Thrust_N     = 400.0f,  /* Draco; nominal; the real units vary ~2 % */
    .MinOnTime_s  = 0.020f,  /* 8 N·s minimum impulse bit        */
    .MaxOnTime_s  = 0.190f,  /* inside the 0.2 s lock-step GNC cycle                     */
    .Isp_s        = 300.0f,  /* Draco, vacuum                    */
    /* 0.15 kg/s over 60 s. Healthy flights peak at 0.106 kg/s; holding with
       T08 and T12 dead takes 0.3 kg/s and more. */
    .PropWindowLimit_kg = 9.0f,
    /* The same vehicle as gnc_param_tbl.c; tools/check_consistency.py compares them */
    .Mass_kg      = 12000.0f,
    .Inertia_kgm2 = { 48000.0f, 48000.0f, 24000.0f },
    .ImuPos_m     = { 0.25f, 0.30f, 0.30f }, /* avionics bay         */
    /* Healthy thrusters were estimated at 0.83 or more in 220 dispersed flights */
    .WeakLimit    = 0.75f,
    .AutoIsolate  = 1,
    .Thruster = {
        /*   Pos_m (x, y, z)                  Dir (x, y, z)                   Enabled */
        { { -0.6819f, +0.3990f, +3.5945f }, { +0.0000f, +0.0000f, -1.0000f }, 0 }, /* T00 */
        { { +0.6819f, +0.3990f, +3.5945f }, { +0.0000f, +0.0000f, -1.0000f }, 0 }, /* T01 */
        { { +0.6819f, -0.3990f, +3.5945f }, { +0.0000f, +0.0000f, -1.0000f }, 0 }, /* T02 */
        { { -0.6819f, -0.3990f, +3.5945f }, { +0.0000f, +0.0000f, -1.0000f }, 0 }, /* T03 */
        { { -1.0406f, +1.4972f, +0.8400f }, { +0.2241f, -0.5000f, +0.8365f }, 1 }, /* T04 */
        { { +1.0406f, +1.4972f, +0.8400f }, { -0.2241f, -0.5000f, +0.8365f }, 1 }, /* T05 */
        { { +1.0406f, -1.4972f, +0.8400f }, { -0.2241f, +0.5000f, +0.8365f }, 1 }, /* T06 */
        { { -1.0406f, -1.4972f, +0.8400f }, { +0.2241f, +0.5000f, +0.8365f }, 1 }, /* T07 */
        { { -0.8668f, +1.5074f, +1.1400f }, { +0.7071f, +0.0000f, -0.7071f }, 1 }, /* T08 */
        { { +0.8668f, +1.5074f, +1.1400f }, { -0.7071f, +0.0000f, -0.7071f }, 1 }, /* T09 */
        { { +0.8668f, -1.5074f, +1.1400f }, { -0.7071f, +0.0000f, -0.7071f }, 1 }, /* T10 */
        { { -0.8668f, -1.5074f, +1.1400f }, { +0.7071f, +0.0000f, -0.7071f }, 1 }, /* T11 */
        { { -0.7838f, +1.4803f, +1.3700f }, { -0.4330f, -0.5000f, -0.7500f }, 1 }, /* T12 */
        { { +0.7838f, +1.4803f, +1.3700f }, { +0.4330f, -0.5000f, -0.7500f }, 1 }, /* T13 */
        { { +0.7838f, -1.4803f, +1.3700f }, { +0.4330f, +0.5000f, -0.7500f }, 1 }, /* T14 */
        { { -0.7838f, -1.4803f, +1.3700f }, { -0.4330f, +0.5000f, -0.7500f }, 1 }, /* T15 */
    },
};

CFE_TBL_FILEDEF(RCS_ThrTbl, RCS.ThrTbl, RCS thruster table, rcs_thr_tbl.tbl)
