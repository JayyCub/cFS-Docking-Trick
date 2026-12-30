/* SPDX-License-Identifier: Apache-2.0 */
/*
 * RCS unit test utilities: fixtures (the flight thruster table), a scripted
 * software-bus pipe, and capture of events and published messages.
 */
#ifndef RCS_TEST_UTILS_H
#define RCS_TEST_UTILS_H

#include "rcs.h"
#include "uttest.h"
#include "utassert.h"
#include "utstubs.h"

#define RCS_UT_MAX_EVENTS   64
#define RCS_UT_MAX_PUBS     1024
#define RCS_UT_MAX_QUEUE    1024
#define RCS_UT_MAX_SUBS     8
#define RCS_UT_EVENT_TEXT   256
#define RCS_UT_MSG_BYTES    512

/* One captured CFE_EVS_SendEvent call (Text is the formatted message) */
typedef struct
{
    uint16 EventID;
    uint16 EventType;
    char   Text[RCS_UT_EVENT_TEXT];
} RCS_UT_Event_t;

typedef enum
{
    RCS_UT_PUB_THRUSTER_CMD = 1,
    RCS_UT_PUB_HK           = 2,
    RCS_UT_PUB_OTHER        = 3
} RCS_UT_PubKind_t;

/* One captured CFE_SB_TransmitMsg call: a copy of the message at that moment */
typedef struct
{
    RCS_UT_PubKind_t        Kind;
    SIM_IO_ThrusterCmdMsg_t Cmd; /* valid when Kind == THRUSTER_CMD */
    RCS_HkTlm_t             Hk;  /* valid when Kind == HK */
} RCS_UT_Pub_t;

/* What the app handed to the table and event services at init */
typedef struct
{
    char                      TblName[32];
    size_t                    TblSize;
    CFE_TBL_CallbackFuncPtr_t TblValidator;
    uint16                    NumFilters;
    uint16                    FilterScheme;
    CFE_EVS_BinFilter_t       Filters[4];
    uint32                    SubscribedMids[RCS_UT_MAX_SUBS];
    uint32                    NumSubs;
    char                      PipeName[32];
    uint16                    PipeDepth;
    uint32                    InitMids[4]; /* message IDs given to CFE_MSG_Init, in call order */
    uint32                    NumInitMids;
    char                      TblFile[64]; /* source file given to CFE_TBL_Load */
} RCS_UT_InitCapture_t;

extern RCS_ThrTbl_t         RCS_UT_Tbl; /* what CFE_TBL_GetAddress hands out; a copy of the flight table */
extern RCS_ThrTbl_t         RCS_UT_FlightTbl;
extern RCS_UT_Event_t       RCS_UT_Events[RCS_UT_MAX_EVENTS];
extern uint32               RCS_UT_NumEvents;
extern RCS_UT_Pub_t         RCS_UT_Pubs[RCS_UT_MAX_PUBS];
extern uint32               RCS_UT_NumPubs;
extern RCS_UT_InitCapture_t RCS_UT_Init;
extern uint32               RCS_UT_ExitStatus; /* argument of the last CFE_ES_ExitApp */

/* Reset every stub, clear the captures, restore the flight table, install the hooks */
void RCS_UT_Setup(void);
void RCS_UT_Teardown(void);

/* Events */
uint32                RCS_UT_CountEvents(uint16 EventID);
const RCS_UT_Event_t *RCS_UT_FindEvent(uint16 EventID); /* first match or NULL */

/* Publications */
uint32              RCS_UT_CountPubs(RCS_UT_PubKind_t Kind);
const RCS_UT_Pub_t *RCS_UT_NthPub(RCS_UT_PubKind_t Kind, uint32 N); /* N-th of that kind or NULL */

/*
 * Scripted pipe: each queued item is returned by one CFE_SB_ReceiveBuffer call.
 * The CFE_ES_RunLoop stub returns true while the app is running and items
 * remain, so the app's main loop ends when the script is exhausted.
 */
void RCS_UT_QueueActReq(uint32 Seq, int32 Phase, const float Lin[3], const float Ang[3]);
void RCS_UT_QueueActReqSized(size_t Size);
void RCS_UT_QueueCmd(uint16 FcnCode, size_t Size);
void RCS_UT_QueueThrusterUse(uint8 Thruster, uint8 InUse);
void RCS_UT_QueueIsolation(uint8 Thruster, uint8 Closed);
void RCS_UT_QueueSimState(uint32 Seq, uint32 SensorValid, uint32 MechFlags, const float DeltaV[3], const float Rate[3]);
void RCS_UT_QueueMsg(uint32 MsgIdValue, size_t Size);
void RCS_UT_QueueRecvError(int32 Status);

/* If set, called as each SIM_STATE is received, to fill it from what RCS has commanded so far (a closed loop) */
extern void (*RCS_UT_Plant)(SIM_IO_SimStateMsg_t *Msg);

/* Physics checks from the table geometry, independent of the allocator */
void RCS_UT_Achieved(const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS], double Force[3],
                     double Torque[3]);

/* What an IMU at ImuPos_m feels when thruster i delivers Share[i] of its commanded thrust (the vehicle of the table) */
void RCS_UT_Imu(const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS],
                const double Share[RCS_MAX_THRUSTERS], float DeltaV[3], float DeltaRate[3]);

#endif /* RCS_TEST_UTILS_H */
