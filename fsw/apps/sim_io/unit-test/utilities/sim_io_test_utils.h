/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SIM_IO unit test utilities: the flight configuration table, SimLink frame
 * builders, scripted socket and software-bus inputs, and capture of events,
 * published messages and frames sent to the simulation.
 */
#ifndef SIM_IO_TEST_UTILS_H
#define SIM_IO_TEST_UTILS_H

#include "sim_io.h"
#include "uttest.h"
#include "utassert.h"
#include "utstubs.h"

#define SIO_UT_MAX_EVENTS 64
#define SIO_UT_MAX_PUBS   32
#define SIO_UT_MAX_QUEUE  16
#define SIO_UT_MAX_SENT   16
#define SIO_UT_TEXT       256
#define SIO_UT_BYTES      512

typedef struct
{
    uint16 EventID;
    uint16 EventType;
    char   Text[SIO_UT_TEXT];
} SIO_UT_Event_t;

typedef enum
{
    SIO_UT_PUB_SIM_STATE = 1,
    SIO_UT_PUB_HK        = 2,
    SIO_UT_PUB_OTHER     = 3
} SIO_UT_PubKind_t;

typedef struct
{
    SIO_UT_PubKind_t     Kind;
    SIM_IO_SimStateMsg_t State; /* when SIM_STATE */
    SIM_IO_HkTlm_t       Hk;    /* when HK */
} SIO_UT_Pub_t;

/* A datagram handed to OS_SocketSendTo */
typedef struct
{
    uint32        Len;
    uint8         Bytes[SIO_UT_BYTES];
    osal_id_t     Socket;
    const void   *Addr;
} SIO_UT_Sent_t;

/* What init handed to the services */
typedef struct
{
    char                      TblName[32];
    size_t                    TblSize;
    CFE_TBL_CallbackFuncPtr_t TblValidator;
    char                      TblFile[64];
    uint16                    NumFilters;
    uint16                    FilterScheme;
    CFE_EVS_BinFilter_t       Filters[4];
    uint32                    SubscribedMids[8];
    uint32                    NumSubs;
    char                      PipeName[32];
    uint16                    PipeDepth;
    uint32                    InitMids[4];
    uint32                    NumInitMids;
    char                      TaskName[32];
    CFE_ES_ChildTaskMainFuncPtr_t TaskEntry;
    size_t                    TaskStackSize;
    uint16                    TaskPriority;
    char                      MutexName[32];
    char                      FromString[32]; /* last OS_SocketAddrFromString text */
    uint16                    Ports[8];       /* every OS_SocketAddrSetPort call, in order */
    uint32                    NumPorts;
    void                    (*DeleteHandler)(void);
} SIO_UT_InitCapture_t;

extern SIM_IO_CfgTbl_t      SIO_UT_Tbl; /* what CFE_TBL_GetAddress hands out; flight table copy */
extern SIM_IO_CfgTbl_t      SIO_UT_FlightTbl;
extern SIO_UT_Event_t       SIO_UT_Events[SIO_UT_MAX_EVENTS];
extern uint32               SIO_UT_NumEvents;
extern SIO_UT_Pub_t         SIO_UT_Pubs[SIO_UT_MAX_PUBS];
extern uint32               SIO_UT_NumPubs;
extern SIO_UT_Sent_t        SIO_UT_Sent[SIO_UT_MAX_SENT];
extern uint32               SIO_UT_NumSent;
extern SIO_UT_InitCapture_t SIO_UT_Init;
extern uint32               SIO_UT_ExitStatus;
extern int32                SIO_UT_Delays[8]; /* OS_TaskDelay arguments */
extern uint32               SIO_UT_NumDelays;
extern uint32               SIO_UT_MaxDelays; /* the rx task is aborted at this many delays (default 2) */
extern int32                SIO_UT_SendResult; /* OS_SocketSendTo return; INT32_MIN means "all bytes" */

/* Reset every stub and capture, restore SIM_IO_Data and the flight table, and clear the
 * "bad frame already reported" latch that lives inside the link layer. */
void SIO_UT_Setup(void);
void SIO_UT_Teardown(void);

uint32                 SIO_UT_CountEvents(uint16 EventID);
const SIO_UT_Event_t  *SIO_UT_FindEvent(uint16 EventID);
uint32                 SIO_UT_CountPubs(SIO_UT_PubKind_t Kind);
const SIO_UT_Pub_t    *SIO_UT_NthPub(SIO_UT_PubKind_t Kind, uint32 N);

/* SimLink frames */
uint32 SIO_UT_BuildSimState(uint8 *Buf, uint32 Seq, double SimTime_s, const SIMLINK_SimState_t *State);
void   SIO_UT_FixCrc(uint8 *Buf, uint32 Len); /* recompute the trailer CRC over Buf[0..Len-4) */
void   SIO_UT_FillState(SIMLINK_SimState_t *State, uint32 Salt); /* distinct, recognisable content */

/* Scripted rx socket: each item is one OS_SocketRecvFrom result. Running past the script aborts the rx task. */
void SIO_UT_QueueFrame(const uint8 *Buf, uint32 Len);
void SIO_UT_QueueRxError(int32 Status);
void SIO_UT_RunRxTask(void); /* SIM_IO_RxTask until the script or the delay budget is used up */

/* Scripted pipe for SIM_IO_Main, as in RCS */
void SIO_UT_QueueThrusterCmd(uint32 Seq, int32 Phase, const float OnTime_s[SIMLINK_NUM_THRUSTERS]);
void SIO_UT_QueueThrusterCmdSized(size_t Size);
void SIO_UT_QueueCmd(uint16 FcnCode, size_t Size);
void SIO_UT_QueueMsg(uint32 MsgIdValue, size_t Size);
void SIO_UT_QueueRecvError(int32 Status);

/* HK path: make CFE_TBL_Manage (the first call in the HK handler) look like the rx task stored a frame identity */
void SIO_UT_SimulateRxOnManage(uint32 Seq, double SimTime_s);

/* Preload the HK counters (as if the rx task had been counting) at the app's first CFE_SB_ReceiveBuffer */
void SIO_UT_InjectCountersOnFirstReceive(const SIM_IO_HkTlm_t *Hk);

#endif /* SIM_IO_TEST_UTILS_H */
