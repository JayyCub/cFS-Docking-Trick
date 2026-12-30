/* SPDX-License-Identifier: Apache-2.0 */
#ifndef GNC_APP_TEST_UTILS_H
#define GNC_APP_TEST_UTILS_H

/*
** Shared fixtures for the GNC_APP unit tests: a capture of everything GNC
** sends (events, ACT_REQ, STATE, HK, LC sample request), a test copy of the
** flight parameter table behind the CFE_TBL_GetAddress stub, message
** builders, and a small scenario driver that runs lock-step control cycles.
*/

#include "gnc_app.h"
#include "uttest.h"
#include "utassert.h"
#include "utstubs.h"

/* ------------------------------------------------------------------ */
/* Captured events                                                     */
/* ------------------------------------------------------------------ */
#define GNC_T_MAX_EVENTS   1024
#define GNC_T_EVENT_TEXT   200
#define GNC_T_MAX_EID      64

typedef struct
{
    uint16 EventID;
    uint16 EventType;
    char   Text[GNC_T_EVENT_TEXT];
} GNC_T_Event_t;

extern GNC_T_Event_t GNC_T_Events[GNC_T_MAX_EVENTS];
extern uint32        GNC_T_EventTotal;              /* every event sent since the last reset      */
extern uint32        GNC_T_EventCountById[GNC_T_MAX_EID];
extern char          GNC_T_LastTextById[GNC_T_MAX_EID][GNC_T_EVENT_TEXT];
extern uint16        GNC_T_LastTypeById[GNC_T_MAX_EID];

/* ------------------------------------------------------------------ */
/* Captured Software Bus output                                        */
/* ------------------------------------------------------------------ */
#define GNC_T_MAX_LOG 1024

extern RCS_ActReqMsg_t    GNC_T_ActLog[GNC_T_MAX_LOG];
extern GNC_APP_StateTlm_t GNC_T_StateLog[GNC_T_MAX_LOG];
extern uint32             GNC_T_ActCount;
extern uint32             GNC_T_StateCount;
extern uint32             GNC_T_HkCount;
extern uint32             GNC_T_LcCount;
extern uint32             GNC_T_OtherTxCount;
extern GNC_APP_HkTlm_t    GNC_T_LastHk;
extern LC_SampleAPCmd_t   GNC_T_LastLc;
extern LC_SampleAPCmd_t   GNC_T_PrevLc; /* the request before it */
extern uint32             GNC_T_TxOrder[GNC_T_MAX_LOG]; /* 1 = ACT_REQ 2 = STATE 3 = HK 4 = LC sample */
extern uint32             GNC_T_TxTotal;

/* ------------------------------------------------------------------ */
/* Parameter table behind CFE_TBL_GetAddress                           */
/* ------------------------------------------------------------------ */
extern GNC_ParamTbl_t GNC_T_Tbl;        /* the table GNC reads; tests may edit it            */
extern int32          GNC_T_TblStatus;  /* return code of CFE_TBL_GetAddress                 */

/* ------------------------------------------------------------------ */
/* Captured Init calls                                                 */
/* ------------------------------------------------------------------ */
#define GNC_T_MAX_SUBS 8
extern uint32                 GNC_T_SubMids[GNC_T_MAX_SUBS]; /* message IDs passed to CFE_SB_Subscribe */
extern uint32                 GNC_T_SubCount;
extern CFE_EVS_BinFilter_t    GNC_T_EvsFilters[4];           /* filters passed to CFE_EVS_Register     */
extern uint16                 GNC_T_EvsFilterCount;
extern uint16                 GNC_T_EvsScheme;
extern char                   GNC_T_TblName[32];             /* CFE_TBL_Register arguments             */
extern size_t                 GNC_T_TblSize;
extern uint16                 GNC_T_TblOpts;
extern CFE_TBL_CallbackFuncPtr_t GNC_T_TblValidator;
extern char                   GNC_T_TblLoadFile[64];         /* CFE_TBL_Load source file               */
extern uint32                 GNC_T_TblLoadSrcType;

/* ------------------------------------------------------------------ */
/* Message and command queue behind CFE_SB_ReceiveBuffer (Main loop)   */
/* ------------------------------------------------------------------ */
#define GNC_T_MAX_QUEUE 16

typedef union
{
    CFE_SB_Buffer_t         Buf;
    SIM_IO_SimStateMsg_t    SimState;
    NAV_SolutionMsg_t       Nav;
    SIM_IO_ThrusterCmdMsg_t Thr;
    GNC_APP_NoArgsCmd_t     Cmd;
    uint8                   Raw[512];
} GNC_T_Buf_t;

typedef struct
{
    uint32        Mid;      /* message ID value reported by CFE_MSG_GetMsgId   */
    size_t        Size;     /* size reported by CFE_MSG_GetSize                */
    uint16        FcnCode;  /* function code reported by CFE_MSG_GetFcnCode    */
    int32         RcvStatus;/* CFE_SB_ReceiveBuffer return code                */
    GNC_T_Buf_t   Body;
} GNC_T_QueueEntry_t;

extern GNC_T_QueueEntry_t GNC_T_Queue[GNC_T_MAX_QUEUE];
extern uint32             GNC_T_QueueLen;
extern uint32             GNC_T_QueuePos;

/* ------------------------------------------------------------------ */
/* Scenario: a lock-step stream of NAV_SOLUTIONs                       */
/* ------------------------------------------------------------------ */
extern NAV_SolutionMsg_t GNC_T_Nav;     /* the solution sent each cycle; tests edit it     */
extern float             GNC_T_Thc[3];  /* hand controllers in each SIM_STATE              */
extern float             GNC_T_Rhc[3];
extern uint32            GNC_T_Mech;    /* SIMLINK_MECH_* in each SIM_STATE                */
extern uint32            GNC_T_Seq;     /* Seq of the last cycle run                       */

#define GNC_T_ALL_VALID \
    (NAV_STATUS_ATT_VALID | NAV_STATUS_RATE_VALID | NAV_STATUS_RELNAV_VALID | NAV_STATUS_DV_VALID | \
     NAV_STATUS_LVLH_VALID)

/* Reset every capture, the UT framework state, the handlers, the table
** (nominal flight values) and the scenario (identity attitude, 100 m out on
** the docking axis, all NAV groups valid). GNC_APP_Data is not touched. */
void GNC_T_Setup(void);
/* GNC_T_Setup, then a real GNC_APP_Init (asserted to succeed); captures
** are cleared afterwards, so a test sees only what happens next. */
void GNC_T_SetupInit(void);
void GNC_T_ClearCaptures(void);
/* Run GNC_APP_Main over the first Messages entries of GNC_T_Queue */
void GNC_T_RunMain(uint32 Messages);

/* Restore the nominal NAV solution of the scenario at the given range */
void GNC_T_NavNominal(NAV_SolutionMsg_t *Nav, float Range_m);

/* Deliver one SIM_STATE (sticks, mechanism flags) to GNC_APP_ProcessSimState */
void GNC_T_SendSimState(uint32 Seq, const float Thc[3], const float Rhc[3], uint32 Mech);
/* One lock-step cycle: the next Seq's SIM_STATE and then GNC_T_Nav */
void GNC_T_Step(void);
void GNC_T_StepN(uint32 N);
/* RCS's answer to the last cycle: THRUSTER_CMD with the achieved impulse */
void GNC_T_SendThrusterCmd(uint32 Seq, float Px, float Py, float Pz);

/* Ground command with the right length (and with the given size) */
void GNC_T_Command(uint16 FcnCode);
void GNC_T_CommandSized(uint16 FcnCode, size_t Size);

/* Event helpers */
uint32      GNC_T_EventCount(uint16 EventID);
const char *GNC_T_LastText(uint16 EventID);
/* Position in the event log of the Nth event (0-based) with this ID, or -1 */
int32       GNC_T_FindEvent(uint16 EventID, uint32 Nth);

/* Put GNC into a phase by the ground-command and NAV path, not by poking
** the globals: IDLE -> GO -> CORRECT, then enough settled cycles for APPROACH. */
void GNC_T_GoToCorrect(void);
void GNC_T_GoToApproach(void);

/* The last ACT_REQ (zeroed if none) */
const RCS_ActReqMsg_t    *GNC_T_LastAct(void);
const GNC_APP_StateTlm_t *GNC_T_LastState(void);

/* True when every component of the request is exactly zero */
bool GNC_T_ActIsZero(const RCS_ActReqMsg_t *Act);
/* True when every component of the request is finite */
bool GNC_T_ActIsFinite(const RCS_ActReqMsg_t *Act);
/* Disable both autonomous hold points in the test table (0 = disabled) */
void GNC_T_NoHoldPoints(void);
/* Set range on the scenario's NAV solution (PortPos_D Z and Range_m) */
void GNC_T_SetRange(float Range_m);

/* Registration of the test groups (one function per test file) */
void GNC_T_AddInitTests(void);
void GNC_T_AddParamTests(void);
void GNC_T_AddPhaseTests(void);
void GNC_T_AddControlTests(void);
void GNC_T_AddMonitorTests(void);
void GNC_T_AddCommandTests(void);
void GNC_T_AddUndockTests(void);

#endif /* GNC_APP_TEST_UTILS_H */
