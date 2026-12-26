/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RCS_MSG_H
#define RCS_MSG_H

#include "cfe.h"

/*
** ACT_REQ — GNC's actuator request for one control cycle, published in response
** to each SIM_STATE. GNC states WHAT it wants (impulse to impart this cycle, body
** frame); the RCS app decides HOW (which thrusters, for how long).
**
** Impulse rather than force: GNC's control law naturally produces a velocity /
** rate change for this cycle (m·Δv, I·Δω); how long the valves stay open to
** deliver it is an actuator-management decision that depends on thruster
** geometry, rated thrust and the minimum impulse bit — all RCS table data.
*/
typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;
    uint32                    Seq;                   /* SIM_STATE Seq being answered   */
    int32                     GncPhase;              /* passed through for HUD display */
    float                     LinImpulse_Ns[3];      /* body frame, N·s                */
    float                     AngImpulse_Nms[3];     /* body frame, N·m·s              */
    uint32                    MechCmd;               /* SIMLINK_MECH_CMD_*, passed through to the sim */
} RCS_ActReqMsg_t;

/* Ground command codes */
#define RCS_NOOP_CC           0
#define RCS_RESET_COUNTERS_CC 1
#define RCS_SET_THRUSTER_USE_CC 2 /* stop (or resume) allocating to one thruster */
#define RCS_SET_ISOLATION_CC    3 /* close (or open) one thruster's isolation valve */

typedef struct
{
    CFE_MSG_CommandHeader_t CmdHeader;
} RCS_NoArgsCmd_t;

/*
** SET_THRUSTER_USE — the ground's answer to a failed thruster. It works on top
** of the table's Enabled flags: it can leave out a thruster the table enables,
** never add one it disables. Refused if the rest could no longer push and turn
** the vehicle every way. Cleared when the simulation restarts.
*/
typedef struct
{
    CFE_MSG_CommandHeader_t CmdHeader;
    uint8                   Thruster; /* table index                  */
    uint8                   InUse;    /* 0 = out of use, 1 = in use    */
    uint16                  Spare;
} RCS_SetThrusterUseCmd_t;

/*
** SET_ISOLATION — the valve upstream of one thruster, which stops it whatever
** its own valve does. RCS closes it by itself for a thruster it finds stuck
** open; this is for the ground to close one early or open it again. An isolated
** thruster is never allocated to. Closing is refused if the rest could not
** control the vehicle, unless the thruster is stuck open: that is worse.
*/
typedef struct
{
    CFE_MSG_CommandHeader_t CmdHeader;
    uint8                   Thruster; /* table index       */
    uint8                   Closed;   /* 1 = close, 0 = open */
    uint16                  Spare;
} RCS_SetIsolationCmd_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t TelemetryHeader;
    uint32                    CmdCount;
    uint32                    CmdErrCount;
    uint32                    RequestCount;     /* ACT_REQ messages processed                       */
    uint32                    SaturatedCount;   /* requests scaled down to fit MaxOnTime_s          */
    uint32                    MinImpulseDrops;  /* thruster pulses dropped below the impulse bit    */
    uint32                    MinImpulseRounds; /* thruster pulses rounded UP to the impulse bit    */
    float                     LastResidualNorm; /* |request - achieved| of the last solve (mixed    */
                                                /* N·s / N·m·s units — trend it, don't compare it)  */
    float                     LastMaxOnTime_s;
    uint16                    LastFiredMask;    /* bit i = thruster i commanded open last cycle     */
    uint16                    PropAlert;        /* 1 = PropWindow_kg went over the table's limit    */
    float                     PropUsed_kg;      /* propellant estimate since the link (re)started,  */
                                                /* from the commanded on-times                      */
    float                     PropWindow_kg;    /* the same over the last RCS_PROP_WINDOW_CYCLES    */
    uint16                    OutOfUseMask;     /* bit i = thruster i taken out of use by command   */
    uint16                    WeakMask;         /* bit i = thruster i found weak, from the IMU      */
    uint8                     Thrust_pct[16];   /* share of its commanded thrust each thruster is   */
                                                /* estimated to deliver, % (0-255; 100 until it has */
                                                /* fired)                                           */
    uint16                    OpenMask;         /* bit i = thruster i fires without being commanded */
    uint16                    IsolMask;         /* bit i = thruster i's isolation valve told to close */
} RCS_HkTlm_t;

/* Layout checks: GNC and RCS exchange ACT_REQ on the Software Bus, and the
** ground (ground/mission_db.py) decodes RCS_HK with a fixed struct format. */
CompileTimeAssert(sizeof(RCS_ActReqMsg_t) == 52, RCS_ActReqLayoutChanged);
CompileTimeAssert(sizeof(RCS_NoArgsCmd_t) == 8, RCS_NoArgsCmdLayoutChanged);
CompileTimeAssert(sizeof(RCS_SetThrusterUseCmd_t) == 12, RCS_SetThrusterUseCmdLayoutChanged);
CompileTimeAssert(sizeof(RCS_SetIsolationCmd_t) == 12, RCS_SetIsolationCmdLayoutChanged);
CompileTimeAssert(sizeof(RCS_HkTlm_t) == 84, RCS_HkLayoutChanged);

#endif /* RCS_MSG_H */
