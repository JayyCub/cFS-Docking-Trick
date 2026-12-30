/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_H
#define NAV_H

/*
** NAV — relative navigation.
**
** Turns raw sensor readings (SIM_IO SIM_STATE: IMU, star tracker, LIDAR) into
** the navigation solution GNC flies on (NAV_SOLUTION), one per lock-step
** cycle:
**
**   SIM_IO --SIM_STATE--> NAV --NAV_SOLUTION--> GNC --ACT_REQ--> RCS --THRUSTER_CMD--> SIM_IO
**
** The estimation itself is in nav_filter.c (no cFE dependencies); this file is
** the cFS app around it: SB plumbing, the configuration table, events,
** telemetry.
*/

#include "cfe.h"
#include "cfe_perfids.h"
#include "nav_msgids.h"
#include "nav_msg.h"
#include "nav_tbl.h"
#include "nav_eventids.h"
#include "nav_version.h"
#include "nav_filter.h"
#include "sim_io_msgids.h"
#include "sim_io_msg.h"

#define NAV_PIPE_NAME  "NAV_PIPE"
#define NAV_PIPE_DEPTH 16

/* Same cycle-length sanity range GNC applies */
#define NAV_MIN_CYCLE_DT_S 0.01f
#define NAV_MAX_CYCLE_DT_S 1.0f

#define NAV_TBL_VALIDATE_ERR (0xc0000013)

typedef struct
{
    uint32          RunStatus;
    CFE_SB_PipeId_t CmdPipe;
    NAV_HkTlm_t     HkTlm;

    CFE_TBL_Handle_t CfgTblHandle;

    NAV_State_t       State;
    NAV_SolutionMsg_t SolutionMsg;

    /* Previous cycle's status and events, for transition-only EVS messages */
    uint32 PrevStatus;
    bool   PrevRpsAvailable;
    bool   OnCamera;     /* the last LIDAR or camera fix used was the camera's */
    bool   PrevCaptured; /* capture switch in the previous SIM_STATE */
    bool   SensorRejectLatched;
} NAV_Data_t;

extern NAV_Data_t NAV_Data;

void         NAV_Main(void);
CFE_Status_t NAV_Init(void);

#endif /* NAV_H */
