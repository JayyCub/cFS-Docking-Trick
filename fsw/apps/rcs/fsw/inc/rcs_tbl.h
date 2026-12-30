/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RCS_TBL_H
#define RCS_TBL_H

#include "common_types.h"

#define RCS_THR_TBL_NAME "ThrTbl"
#define RCS_THR_TBL_FILE "/cf/rcs_thr_tbl.tbl"

#define RCS_MAX_THRUSTERS 16

/* Control cycles the propellant alert looks back over: 60 s of 0.2 s cycles */
#define RCS_PROP_WINDOW_CYCLES 300

/*
** One thruster, chaser body frame B (+Z out the docking port, +Y up,
** right-handed), relative to the centre of mass FSW believes in.
*/
typedef struct
{
    float  Pos_m[3];   /* nozzle position relative to CoM (m)                   */
    float  Dir[3];     /* unit vector the vehicle is PUSHED (opposite exhaust)   */
    uint32 Enabled;    /* 0 = never allocated (e.g. deorbit thrusters, failed)   */
} RCS_ThrusterDef_t;

/*
** RCS configuration table — this vehicle's thruster geometry as flight software
** believes it to be. It is deliberately a separate copy from the simulation's
** as-built thrusters (sim/SIM_rpod/Modified_data/geometry.py, the "real
** hardware"): where the two disagree, that's a realistic modelling error
** (misalignment, CoM estimate) for FSW to cope with, not a silent coupling bug.
*/
typedef struct
{
    uint32            NumThrusters;   /* <= RCS_MAX_THRUSTERS                                 */
    float             Thrust_N;       /* rated thrust per thruster (all identical, Draco)     */
    float             MinOnTime_s;    /* minimum valve pulse — sets the minimum impulse bit   */
    float             MaxOnTime_s;    /* longest pulse per GNC cycle (must end before the next) */
    float             Isp_s;          /* specific impulse, for the propellant estimate (s)     */
    float             PropWindowLimit_kg; /* propellant commanded over the last
                                      ** RCS_PROP_WINDOW_CYCLES cycles that raises the alert   */
    float             Mass_kg;        /* vehicle mass and principal inertia: how the vehicle   */
    float             Inertia_kgm2[3]; /* should answer a thruster (weak-thruster monitor only) */
    float             ImuPos_m[3];    /* IMU position relative to the CoM, body axes (m)       */
    float             WeakLimit;      /* a thruster surely delivering less than this share of
                                      ** its commanded thrust is reported                      */
    uint32            AutoIsolate;    /* 1 = close the isolation valve of a thruster found
                                      ** stuck open; 0 = only report it                        */
    RCS_ThrusterDef_t Thruster[RCS_MAX_THRUSTERS];
} RCS_ThrTbl_t;

#endif /* RCS_TBL_H */
