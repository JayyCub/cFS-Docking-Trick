/* SPDX-License-Identifier: Apache-2.0 */
#include <setjmp.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Fixture: the real flight configuration table, included so the tests run on what flies. */
#include "../../fsw/tables/sim_io_cfg_tbl.c"

#include "sim_io_test_utils.h"

SIM_IO_CfgTbl_t      SIO_UT_Tbl;
SIM_IO_CfgTbl_t      SIO_UT_FlightTbl;
SIO_UT_Event_t       SIO_UT_Events[SIO_UT_MAX_EVENTS];
uint32               SIO_UT_NumEvents;
SIO_UT_Pub_t         SIO_UT_Pubs[SIO_UT_MAX_PUBS];
uint32               SIO_UT_NumPubs;
SIO_UT_Sent_t        SIO_UT_Sent[SIO_UT_MAX_SENT];
uint32               SIO_UT_NumSent;
SIO_UT_InitCapture_t SIO_UT_Init;
uint32               SIO_UT_ExitStatus;
int32                SIO_UT_Delays[8];
uint32               SIO_UT_NumDelays;
uint32               SIO_UT_MaxDelays = 2;
int32                SIO_UT_SendResult = INT32_MIN;

typedef struct
{
    int32  Status;
    uint32 MsgId;
    size_t Size;
    CFE_MSG_FcnCode_t Fc;
    uint64 Storage[SIO_UT_BYTES / sizeof(uint64)];
} SIO_UT_PipeItem_t;

typedef struct
{
    int32  Status; /* >= 0: frame length */
    uint8  Bytes[SIO_UT_BYTES];
} SIO_UT_Frame_t;

static SIO_UT_PipeItem_t        Pipe[SIO_UT_MAX_QUEUE];
static uint32                   PipeHead, PipeTail;
static const SIO_UT_PipeItem_t *PipeCurrent;
static SIO_UT_Frame_t           Frames[SIO_UT_MAX_QUEUE];
static uint32                   FrameHead, FrameTail;
static jmp_buf                  RxEscape;
static bool                     RxArmed;
static bool                     ManageSetsRx;
static uint32                   ManageSeq;
static double                   ManageTime;
static bool                     InjectPending;
static SIM_IO_HkTlm_t           InjectHk;

static void ResetAll(void);

static void Escape(void)
{
    if (RxArmed)
    {
        RxArmed = false;
        longjmp(RxEscape, 1);
    }
}

/* ------------------------------------------------------------------ hooks */

static int32 Hook_SendEvent(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context, va_list va)
{
    if (SIO_UT_NumEvents < SIO_UT_MAX_EVENTS)
    {
        SIO_UT_Event_t *E = &SIO_UT_Events[SIO_UT_NumEvents++];
        E->EventID        = UT_Hook_GetArgValueByName(Context, "EventID", uint16);
        E->EventType      = (uint16)UT_Hook_GetArgValueByName(Context, "EventType", CFE_EVS_EventType_Enum_t);
        vsnprintf(E->Text, sizeof(E->Text), UT_Hook_GetArgValueByName(Context, "Spec", const char *), va);
    }
    return Rc;
}

static int32 Hook_RunLoop(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    uint32 *RunStatus = UT_Hook_GetArgValueByName(Context, "RunStatus", uint32 *);
    return (*RunStatus == CFE_ES_RunStatus_APP_RUN && PipeHead < PipeTail) ? 1 : 0;
}

static int32 Hook_ReceiveBuffer(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    CFE_SB_Buffer_t **BufPtr = UT_Hook_GetArgValueByName(Context, "BufPtr", CFE_SB_Buffer_t **);

    if (PipeHead >= PipeTail)
    {
        UtAssert_Failed("CFE_SB_ReceiveBuffer called with the scripted pipe empty");
        return CFE_SB_NO_MESSAGE;
    }
    PipeCurrent = &Pipe[PipeHead++];
    if (InjectPending)
    {
        InjectPending = false;
        SIM_IO_Data.HkTlm.RxGood = InjectHk.RxGood;
        SIM_IO_Data.HkTlm.RxBadFrame = InjectHk.RxBadFrame;
        SIM_IO_Data.HkTlm.RxBadCrc = InjectHk.RxBadCrc;
        SIM_IO_Data.HkTlm.RxSeqGaps = InjectHk.RxSeqGaps;
        SIM_IO_Data.HkTlm.RxSeqRestarts = InjectHk.RxSeqRestarts;
    }
    if (PipeCurrent->Status == CFE_SUCCESS)
        *BufPtr = (CFE_SB_Buffer_t *)(void *)PipeCurrent->Storage;
    return PipeCurrent->Status;
}

static void Hook_GetMsgId(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    *UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t *) = CFE_SB_ValueToMsgId(PipeCurrent->MsgId);
}

static void Hook_GetSize(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    *UT_Hook_GetArgValueByName(Context, "Size", CFE_MSG_Size_t *) = PipeCurrent->Size;
}

static void Hook_GetFcnCode(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    *UT_Hook_GetArgValueByName(Context, "FcnCode", CFE_MSG_FcnCode_t *) = PipeCurrent->Fc;
}

static int32 Hook_TransmitMsg(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    const void *Msg = UT_Hook_GetArgValueByName(Context, "MsgPtr", const void *);

    if (SIO_UT_NumPubs < SIO_UT_MAX_PUBS)
    {
        SIO_UT_Pub_t *P = &SIO_UT_Pubs[SIO_UT_NumPubs++];
        memset(P, 0, sizeof(*P));
        if (Msg == (const void *)&SIM_IO_Data.SimStateMsg)
        {
            P->Kind  = SIO_UT_PUB_SIM_STATE;
            P->State = SIM_IO_Data.SimStateMsg;
        }
        else if (Msg == (const void *)&SIM_IO_Data.HkTlm)
        {
            P->Kind = SIO_UT_PUB_HK;
            P->Hk   = SIM_IO_Data.HkTlm;
        }
        else
        {
            P->Kind = SIO_UT_PUB_OTHER;
        }
    }
    return Rc;
}

static int32 Hook_GetAddress(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    *UT_Hook_GetArgValueByName(Context, "TblPtr", void **) = &SIO_UT_Tbl;
    return Rc;
}

static int32 Hook_Manage(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    if (ManageSetsRx)
    {
        SIM_IO_Data.LastRxSeq       = ManageSeq;
        SIM_IO_Data.LastRxSimTime_s = ManageTime;
    }
    return Rc;
}

static int32 Hook_EvsRegister(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    const CFE_EVS_BinFilter_t *F = UT_Hook_GetArgValueByName(Context, "Filters", const CFE_EVS_BinFilter_t *);

    SIO_UT_Init.NumFilters   = UT_Hook_GetArgValueByName(Context, "NumEventFilters", uint16);
    SIO_UT_Init.FilterScheme = UT_Hook_GetArgValueByName(Context, "FilterScheme", uint16);
    if (F != NULL && SIO_UT_Init.NumFilters <= 4)
        memcpy(SIO_UT_Init.Filters, F, SIO_UT_Init.NumFilters * sizeof(CFE_EVS_BinFilter_t));
    return Rc;
}

static int32 Hook_MsgInit(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    if (SIO_UT_Init.NumInitMids < 4)
        SIO_UT_Init.InitMids[SIO_UT_Init.NumInitMids++] =
            CFE_SB_MsgIdToValue(UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t));
    return Rc;
}

static int32 Hook_CreatePipe(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    SIO_UT_Init.PipeDepth = UT_Hook_GetArgValueByName(Context, "Depth", uint16);
    strncpy(SIO_UT_Init.PipeName, UT_Hook_GetArgValueByName(Context, "PipeName", const char *),
            sizeof(SIO_UT_Init.PipeName) - 1);
    return Rc;
}

static int32 Hook_Subscribe(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    if (SIO_UT_Init.NumSubs < 8)
        SIO_UT_Init.SubscribedMids[SIO_UT_Init.NumSubs++] =
            CFE_SB_MsgIdToValue(UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t));
    return Rc;
}

static int32 Hook_TblRegister(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    strncpy(SIO_UT_Init.TblName, UT_Hook_GetArgValueByName(Context, "Name", const char *),
            sizeof(SIO_UT_Init.TblName) - 1);
    SIO_UT_Init.TblSize      = UT_Hook_GetArgValueByName(Context, "Size", size_t);
    SIO_UT_Init.TblValidator = UT_Hook_GetArgValueByName(Context, "TblValidationFuncPtr", CFE_TBL_CallbackFuncPtr_t);
    return Rc;
}

static int32 Hook_TblLoad(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    strncpy(SIO_UT_Init.TblFile, UT_Hook_GetArgValueByName(Context, "SrcDataPtr", const char *),
            sizeof(SIO_UT_Init.TblFile) - 1);
    return Rc;
}

static int32 Hook_ExitApp(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    SIO_UT_ExitStatus = UT_Hook_GetArgValueByName(Context, "ExitStatus", uint32);
    return Rc;
}

static int32 Hook_CreateChildTask(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    strncpy(SIO_UT_Init.TaskName, UT_Hook_GetArgValueByName(Context, "TaskName", const char *),
            sizeof(SIO_UT_Init.TaskName) - 1);
    SIO_UT_Init.TaskEntry     = UT_Hook_GetArgValueByName(Context, "FunctionPtr", CFE_ES_ChildTaskMainFuncPtr_t);
    SIO_UT_Init.TaskStackSize = UT_Hook_GetArgValueByName(Context, "StackSize", size_t);
    SIO_UT_Init.TaskPriority  = UT_Hook_GetArgValueByName(Context, "Priority", CFE_ES_TaskPriority_Atom_t);
    return Rc;
}

static int32 Hook_MutSemCreate(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    strncpy(SIO_UT_Init.MutexName, UT_Hook_GetArgValueByName(Context, "sem_name", const char *),
            sizeof(SIO_UT_Init.MutexName) - 1);
    return Rc;
}

static int32 Hook_AddrFromString(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    strncpy(SIO_UT_Init.FromString, UT_Hook_GetArgValueByName(Context, "string", const char *),
            sizeof(SIO_UT_Init.FromString) - 1);
    return Rc;
}

static int32 Hook_AddrSetPort(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    if (SIO_UT_Init.NumPorts < 8)
        SIO_UT_Init.Ports[SIO_UT_Init.NumPorts++] = UT_Hook_GetArgValueByName(Context, "PortNum", uint16);
    return Rc;
}

static int32 Hook_InstallDeleteHandler(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    SIO_UT_Init.DeleteHandler = (void (*)(void))UT_Hook_GetArgValueByName(Context, "function_pointer", osal_task_entry);
    return Rc;
}

static int32 Hook_TaskDelay(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    if (SIO_UT_NumDelays < 8)
        SIO_UT_Delays[SIO_UT_NumDelays] = (int32)UT_Hook_GetArgValueByName(Context, "millisecond", uint32);
    SIO_UT_NumDelays++;
    if (SIO_UT_NumDelays >= SIO_UT_MaxDelays)
        Escape();
    return Rc;
}

/* A handler, not a hook: the default OS_SocketRecvFrom handler would overwrite the buffer with fill data */
static void Handler_RecvFrom(void *U, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    void  *Buf    = UT_Hook_GetArgValueByName(Context, "buffer", void *);
    size_t BufLen = UT_Hook_GetArgValueByName(Context, "buflen", size_t);
    const SIO_UT_Frame_t *F;
    int32  Result;

    if (FrameHead >= FrameTail)
    {
        Escape(); /* script used up: end the rx task */
        Result = OS_ERROR;
        UT_Stub_SetReturnValue(FuncKey, Result);
        return;
    }
    F = &Frames[FrameHead++];
    if (F->Status < 0)
    {
        Result = F->Status;
    }
    else
    {
        uint32 Len = (uint32)F->Status;
        if (Len > BufLen)
            Len = (uint32)BufLen; /* a datagram bigger than the buffer is truncated, as by the socket layer */
        memcpy(Buf, F->Bytes, Len);
        Result = (int32)Len;
    }
    UT_Stub_SetReturnValue(FuncKey, Result);
}

static int32 Hook_SendTo(void *U, int32 Rc, uint32 N, const UT_StubContext_t *Context)
{
    const void *Buf = UT_Hook_GetArgValueByName(Context, "buffer", const void *);
    size_t      Len = UT_Hook_GetArgValueByName(Context, "buflen", size_t);

    if (SIO_UT_NumSent < SIO_UT_MAX_SENT && Len <= SIO_UT_BYTES)
    {
        SIO_UT_Sent_t *S = &SIO_UT_Sent[SIO_UT_NumSent++];
        S->Len           = (uint32)Len;
        memcpy(S->Bytes, Buf, Len);
        S->Socket = UT_Hook_GetArgValueByName(Context, "sock_id", osal_id_t);
        S->Addr   = UT_Hook_GetArgValueByName(Context, "RemoteAddr", const void *);
    }
    return (SIO_UT_SendResult == INT32_MIN) ? (int32)Len : SIO_UT_SendResult;
}

/* ------------------------------------------------------------- public API */

static void ResetAll(void)
{
    UT_ResetState(0);

    memset(SIO_UT_Events, 0, sizeof(SIO_UT_Events));
    memset(SIO_UT_Pubs, 0, sizeof(SIO_UT_Pubs));
    memset(SIO_UT_Sent, 0, sizeof(SIO_UT_Sent));
    memset(&SIO_UT_Init, 0, sizeof(SIO_UT_Init));
    memset(Pipe, 0, sizeof(Pipe));
    memset(Frames, 0, sizeof(Frames));
    SIO_UT_NumEvents  = 0;
    SIO_UT_NumPubs    = 0;
    SIO_UT_NumSent    = 0;
    SIO_UT_NumDelays  = 0;
    SIO_UT_MaxDelays  = 2;
    SIO_UT_SendResult = INT32_MIN;
    SIO_UT_ExitStatus = 0xFFFFFFFFu;
    PipeHead = PipeTail = 0;
    FrameHead = FrameTail = 0;
    PipeCurrent  = NULL;
    RxArmed      = false;
    ManageSetsRx = false;
    InjectPending = false;

    SIO_UT_FlightTbl = SIM_IO_CfgTbl;
    SIO_UT_Tbl       = SIM_IO_CfgTbl;
    memset(&SIM_IO_Data, 0, sizeof(SIM_IO_Data));
    SIM_IO_Data.Cfg = SIM_IO_CfgTbl;

    UT_SetVaHookFunction(UT_KEY(CFE_EVS_SendEvent), Hook_SendEvent, NULL);
    UT_SetHookFunction(UT_KEY(CFE_ES_RunLoop), Hook_RunLoop, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_ReceiveBuffer), Hook_ReceiveBuffer, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetMsgId), Hook_GetMsgId, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetSize), Hook_GetSize, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetFcnCode), Hook_GetFcnCode, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_TransmitMsg), Hook_TransmitMsg, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_GetAddress), Hook_GetAddress, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Manage), Hook_Manage, NULL);
    UT_SetHookFunction(UT_KEY(CFE_EVS_Register), Hook_EvsRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_MSG_Init), Hook_MsgInit, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_CreatePipe), Hook_CreatePipe, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_Subscribe), Hook_Subscribe, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Register), Hook_TblRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Load), Hook_TblLoad, NULL);
    UT_SetHookFunction(UT_KEY(CFE_ES_ExitApp), Hook_ExitApp, NULL);
    UT_SetHookFunction(UT_KEY(CFE_ES_CreateChildTask), Hook_CreateChildTask, NULL);
    UT_SetHookFunction(UT_KEY(OS_MutSemCreate), Hook_MutSemCreate, NULL);
    UT_SetHookFunction(UT_KEY(OS_SocketAddrFromString), Hook_AddrFromString, NULL);
    UT_SetHookFunction(UT_KEY(OS_SocketAddrSetPort), Hook_AddrSetPort, NULL);
    UT_SetHookFunction(UT_KEY(OS_TaskInstallDeleteHandler), Hook_InstallDeleteHandler, NULL);
    UT_SetHookFunction(UT_KEY(OS_TaskDelay), Hook_TaskDelay, NULL);
    UT_SetHandlerFunction(UT_KEY(OS_SocketRecvFrom), Handler_RecvFrom, NULL);
    UT_SetHookFunction(UT_KEY(OS_SocketSendTo), Hook_SendTo, NULL);
}

void SIO_UT_Setup(void)
{
    SIMLINK_SimState_t State;
    uint8              Buf[SIMLINK_MAX_FRAME_BYTES];
    uint32             Len;

    ResetAll();

    /* SIM_IO_HandleFrame keeps a function-static "bad frame already reported" latch that no code outside the
     * link layer can clear. One good frame clears it, so every test starts from the same state. */
    SIO_UT_FillState(&State, 0);
    Len = SIO_UT_BuildSimState(Buf, 1, 0.0, &State);
    SIO_UT_QueueFrame(Buf, Len);
    SIO_UT_RunRxTask();

    ResetAll();
}

void SIO_UT_Teardown(void)
{
    UT_ResetState(0);
}

uint32 SIO_UT_CountEvents(uint16 EventID)
{
    uint32 i, n = 0;
    for (i = 0; i < SIO_UT_NumEvents; i++)
        if (SIO_UT_Events[i].EventID == EventID)
            n++;
    return n;
}

const SIO_UT_Event_t *SIO_UT_FindEvent(uint16 EventID)
{
    uint32 i;
    for (i = 0; i < SIO_UT_NumEvents; i++)
        if (SIO_UT_Events[i].EventID == EventID)
            return &SIO_UT_Events[i];
    return NULL;
}

uint32 SIO_UT_CountPubs(SIO_UT_PubKind_t Kind)
{
    uint32 i, n = 0;
    for (i = 0; i < SIO_UT_NumPubs; i++)
        if (SIO_UT_Pubs[i].Kind == Kind)
            n++;
    return n;
}

const SIO_UT_Pub_t *SIO_UT_NthPub(SIO_UT_PubKind_t Kind, uint32 N)
{
    uint32 i;
    for (i = 0; i < SIO_UT_NumPubs; i++)
        if (SIO_UT_Pubs[i].Kind == Kind && N-- == 0)
            return &SIO_UT_Pubs[i];
    return NULL;
}

void SIO_UT_FixCrc(uint8 *Buf, uint32 Len)
{
    SIMLINK_Trailer_t Trl;

    Trl.Crc   = SIMLINK_Crc16(Buf, Len - (uint32)sizeof(Trl));
    Trl.Spare = 0;
    memcpy(Buf + Len - sizeof(Trl), &Trl, sizeof(Trl));
}

uint32 SIO_UT_BuildSimState(uint8 *Buf, uint32 Seq, double SimTime_s, const SIMLINK_SimState_t *State)
{
    SIMLINK_Header_t Hdr;
    uint32           Len = (uint32)SIMLINK_SIM_STATE_FRAME_BYTES;

    memset(Buf, 0, Len);
    Hdr.Sync      = SIMLINK_SYNC_WORD;
    Hdr.Version   = SIMLINK_VERSION;
    Hdr.Type      = SIMLINK_TYPE_SIM_STATE;
    Hdr.Seq       = Seq;
    Hdr.Length    = Len;
    Hdr.SimTime_s = SimTime_s;
    memcpy(Buf, &Hdr, sizeof(Hdr));
    memcpy(Buf + sizeof(Hdr), State, sizeof(*State));
    SIO_UT_FixCrc(Buf, Len);
    return Len;
}

void SIO_UT_FillState(SIMLINK_SimState_t *State, uint32 Salt)
{
    uint8 *p = (uint8 *)State;
    uint32 i;

    memset(State, 0, sizeof(*State));
    /* a pattern, applied to the bytes so that every field (and no padding gap) differs */
    for (i = 0; i < sizeof(*State); i++)
        p[i] = (uint8)(0x11 + 7 * i + Salt);
    /* keep the floating-point fields ordinary numbers */
    State->CycleDt_s    = 0.2f;
    State->SensorValid  = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_ST | SIMLINK_SENSOR_GPS;
    State->GyroRate_B[0] = 0.001f * (float)(Salt + 1);
    State->DeltaV_B[2]   = -0.002f;
    State->StQuat[3]     = 1.0f;
    State->MechFlags     = SIMLINK_MECH_CAPTURE;
    State->GpsTime_s     = 1.0e8 + Salt;
    State->GpsPos_I[0]   = 6.78e6;
    State->IssQuat[3]    = 1.0f;
}

void SIO_UT_QueueFrame(const uint8 *Buf, uint32 Len)
{
    SIO_UT_Frame_t *F;

    if (FrameTail >= SIO_UT_MAX_QUEUE)
        UtAssert_Abort("SIO_UT: frame script full");
    F         = &Frames[FrameTail++];
    F->Status = (int32)Len;
    memcpy(F->Bytes, Buf, Len > SIO_UT_BYTES ? SIO_UT_BYTES : Len);
}

void SIO_UT_QueueRxError(int32 Status)
{
    if (FrameTail >= SIO_UT_MAX_QUEUE)
        UtAssert_Abort("SIO_UT: frame script full");
    Frames[FrameTail++].Status = Status;
}

void SIO_UT_RunRxTask(void)
{
    if (setjmp(RxEscape) == 0)
    {
        RxArmed = true;
        SIM_IO_RxTask();
        UtAssert_Failed("SIM_IO_RxTask returned (it must loop forever)");
    }
    RxArmed = false;
}

static SIO_UT_PipeItem_t *NextPipe(void)
{
    if (PipeTail >= SIO_UT_MAX_QUEUE)
        UtAssert_Abort("SIO_UT: pipe script full");
    return &Pipe[PipeTail++];
}

void SIO_UT_QueueThrusterCmd(uint32 Seq, int32 Phase, const float OnTime_s[SIMLINK_NUM_THRUSTERS])
{
    SIO_UT_PipeItem_t       *Item = NextPipe();
    SIM_IO_ThrusterCmdMsg_t *Msg  = (SIM_IO_ThrusterCmdMsg_t *)(void *)Item->Storage;

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = SIM_IO_THRUSTER_CMD_MID;
    Item->Size   = sizeof(*Msg);
    Msg->Seq     = Seq;
    Msg->Cmd.NumThrusters = SIMLINK_NUM_THRUSTERS;
    Msg->Cmd.GncPhase     = Phase;
    memcpy(Msg->Cmd.OnTime_s, OnTime_s, sizeof(Msg->Cmd.OnTime_s));
}

void SIO_UT_QueueThrusterCmdSized(size_t Size)
{
    SIO_UT_PipeItem_t *Item = NextPipe();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = SIM_IO_THRUSTER_CMD_MID;
    Item->Size   = Size;
}

void SIO_UT_QueueCmd(uint16 FcnCode, size_t Size)
{
    SIO_UT_PipeItem_t *Item = NextPipe();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = SIM_IO_CMD_MID;
    Item->Size   = Size;
    Item->Fc     = FcnCode;
}

void SIO_UT_QueueMsg(uint32 MsgIdValue, size_t Size)
{
    SIO_UT_PipeItem_t *Item = NextPipe();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = MsgIdValue;
    Item->Size   = Size;
}

void SIO_UT_QueueRecvError(int32 Status)
{
    NextPipe()->Status = Status;
}

void SIO_UT_SimulateRxOnManage(uint32 Seq, double SimTime_s)
{
    ManageSetsRx = true;
    ManageSeq    = Seq;
    ManageTime   = SimTime_s;
}

void SIO_UT_InjectCountersOnFirstReceive(const SIM_IO_HkTlm_t *Hk)
{
    InjectHk      = *Hk;
    InjectPending = true;
}
