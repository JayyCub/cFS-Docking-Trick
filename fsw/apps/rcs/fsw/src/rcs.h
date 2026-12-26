/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RCS_H
#define RCS_H

/*
** RCS — reaction control system manager.
**
** Flight-software half of the thruster chain: GNC publishes WHAT impulse it
** wants each cycle (RCS_ACT_REQ); this app decides HOW to get it:
**   1. allocation — non-negative least squares over the enabled thrusters in the
**      RCS table (unidirectional thrusters: push only)
**   2. PWM        — convert each thruster's impulse into a valve on-time at rated
**      thrust, scale the whole solution down if any pulse would overrun the
**      cycle, and enforce the minimum impulse bit
** and publishes the on-times as SIM_IO_THRUSTER_CMD for the valve drivers
** (SIM_IO -> the vehicle). The hardware side only opens and closes valves.
*/

#include "cfe.h"
#include "cfe_perfids.h"
#include "rcs_msgids.h"
#include "rcs_msg.h"
#include "rcs_tbl.h"
#include "rcs_eventids.h"
#include "rcs_version.h"
#include "sim_io_msgids.h"
#include "sim_io_msg.h"

#define RCS_PIPE_NAME  "RCS_PIPE"
#define RCS_PIPE_DEPTH 16

#define RCS_TBL_VALIDATE_ERR (0xc0000012)

/* Every push and turn must keep this fraction of its strength when a thruster
** is taken out of use. For this vehicle the pairs that would leave Dragon out of
** control keep under 1 %, every other pair at least 21 %. */
#define RCS_MIN_AUTHORITY   0.10

#define RCS_G0_MSS          9.80665f /* standard gravity, in the definition of Isp       */
#define RCS_PROP_ALERT_CLEAR 0.8f    /* the alert clears below this fraction of the limit */

/* Result of one allocation + PWM pass */
typedef struct
{
    float  OnTime_s[RCS_MAX_THRUSTERS];
    float  AchievedLin_Ns[3];
    float  AchievedAng_Nms[3];
    float  ResidualNorm;
    float  MaxOnTime_s;
    bool   Saturated;
    uint32 Drops;
    uint32 Rounds;
    uint16 FiredMask;
} RCS_AllocResult_t;

/* The weak-thruster monitor (rcs_health.c) */
typedef struct
{
    double Eff[RCS_MAX_THRUSTERS];                     /* share of commanded thrust delivered   */
    double P[RCS_MAX_THRUSTERS][RCS_MAX_THRUSTERS];    /* its covariance                        */
    uint32 Streak[RCS_MAX_THRUSTERS];                  /* cycles in a row that would change ... */
    uint16 Suspect;                                    /* ... this: bit i = thruster i is weak   */

    /* Stuck open */
    uint32 LeakBest;                                   /* the thruster that explains it best    */
    uint32 LeakStreak;                                 /* cycles in a row that would change ... */
    uint16 Open;                                       /* ... this: bit i = i fires uncommanded */
} RCS_Health_t;

typedef struct
{
    uint32          RunStatus;
    CFE_SB_PipeId_t CmdPipe;
    RCS_HkTlm_t     HkTlm;

    CFE_TBL_Handle_t ThrTblHandle;

    SIM_IO_ThrusterCmdMsg_t ThrCmdMsg;

    /* Propellant bookkeeping: kg commanded in each of the latest cycles */
    bool   HaveSeq;
    uint32 LastSeq;
    uint32 PropIdx;
    float  PropCycle_kg[RCS_PROP_WINDOW_CYCLES];

    /* Weak-thruster monitor. The last command is in ThrCmdMsg. */
    RCS_Health_t Health;
    bool         HaveRate;     /* Rate_B is the body rate when the command for RateSeq went out */
    uint32       RateSeq;
    float        Rate_B[3];
} RCS_Data_t;

extern RCS_Data_t RCS_Data;

void         RCS_Main(void);
CFE_Status_t RCS_Init(void);

/* rcs_alloc.c */
void  RCS_Column(const RCS_ThrusterDef_t *T, double c[6]);
void  RCS_Allocate(const RCS_ThrTbl_t *Tbl, const float Lin[3], const float Ang[3], RCS_AllocResult_t *Out);
bool  RCS_KeepsControl(const RCS_ThrTbl_t *All, const RCS_ThrTbl_t *Left);
int32 RCS_ValidateThrTbl(void *TblPtr);

/* rcs_health.c */
void RCS_HealthReset(RCS_Health_t *H);
void RCS_HealthUpdate(RCS_Health_t *H, const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS],
                      uint16 Isolated, float CycleDt_s, const float DeltaV[3], const float Before[3],
                      const float After[3]);

#endif /* RCS_H */
