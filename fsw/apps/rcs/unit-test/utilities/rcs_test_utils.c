/* SPDX-License-Identifier: Apache-2.0 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/*
 * Fixture: the real flight thruster table. The file is included, not copied,
 * so the tests always run on what flies.
 */
#include "../../fsw/tables/rcs_thr_tbl.c"

#include "rcs_test_utils.h"

RCS_ThrTbl_t         RCS_UT_Tbl;
RCS_ThrTbl_t         RCS_UT_FlightTbl;
RCS_UT_Event_t       RCS_UT_Events[RCS_UT_MAX_EVENTS];
uint32               RCS_UT_NumEvents;
RCS_UT_Pub_t         RCS_UT_Pubs[RCS_UT_MAX_PUBS];
uint32               RCS_UT_NumPubs;
RCS_UT_InitCapture_t RCS_UT_Init;
uint32               RCS_UT_ExitStatus;
void (*RCS_UT_Plant)(SIM_IO_SimStateMsg_t *Msg);

typedef struct
{
    int32 Status;
    uint32 MsgId;
    size_t Size;
    CFE_MSG_FcnCode_t Fc;
    uint64 Storage[RCS_UT_MSG_BYTES / sizeof(uint64)]; /* 8-byte aligned message body */
} RCS_UT_QueueItem_t;

static RCS_UT_QueueItem_t RCS_UT_Queue[RCS_UT_MAX_QUEUE];
static uint32             RCS_UT_QueueHead;
static uint32             RCS_UT_QueueTail;
static const RCS_UT_QueueItem_t *RCS_UT_Current;

/* ------------------------------------------------------------------ hooks */

static int32 RCS_UT_Hook_SendEvent(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context,
                                   va_list va)
{
    if (RCS_UT_NumEvents < RCS_UT_MAX_EVENTS)
    {
        RCS_UT_Event_t *E = &RCS_UT_Events[RCS_UT_NumEvents++];
        E->EventID        = UT_Hook_GetArgValueByName(Context, "EventID", uint16);
        E->EventType      = (uint16)UT_Hook_GetArgValueByName(Context, "EventType", CFE_EVS_EventType_Enum_t);
        vsnprintf(E->Text, sizeof(E->Text), UT_Hook_GetArgValueByName(Context, "Spec", const char *), va);
    }
    return StubRetcode;
}

static int32 RCS_UT_Hook_RunLoop(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    uint32 *RunStatus = UT_Hook_GetArgValueByName(Context, "RunStatus", uint32 *);

    /* Like the real service: false once the app has asked to stop, and here also once the script is used up */
    return (*RunStatus == CFE_ES_RunStatus_APP_RUN && RCS_UT_QueueHead < RCS_UT_QueueTail) ? 1 : 0;
}

static int32 RCS_UT_Hook_ReceiveBuffer(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                       const UT_StubContext_t *Context)
{
    CFE_SB_Buffer_t **BufPtr = UT_Hook_GetArgValueByName(Context, "BufPtr", CFE_SB_Buffer_t **);

    if (RCS_UT_QueueHead >= RCS_UT_QueueTail)
    {
        UtAssert_Failed("CFE_SB_ReceiveBuffer called with the scripted pipe empty");
        return CFE_SB_NO_MESSAGE;
    }
    RCS_UT_Current = &RCS_UT_Queue[RCS_UT_QueueHead++];
    if (RCS_UT_Current->Status == CFE_SUCCESS)
    {
        *BufPtr = (CFE_SB_Buffer_t *)(void *)RCS_UT_Current->Storage;
        if (RCS_UT_Current->MsgId == SIM_IO_SIM_STATE_MID && RCS_UT_Plant != NULL)
            RCS_UT_Plant((SIM_IO_SimStateMsg_t *)(void *)RCS_UT_Current->Storage);
    }
    return RCS_UT_Current->Status;
}

static void RCS_UT_Hook_GetMsgId(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_SB_MsgId_t *MsgId = UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t *);

    *MsgId = CFE_SB_ValueToMsgId(RCS_UT_Current->MsgId);
}

static void RCS_UT_Hook_GetSize(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_Size_t *Size = UT_Hook_GetArgValueByName(Context, "Size", CFE_MSG_Size_t *);

    *Size = RCS_UT_Current->Size;
}

static void RCS_UT_Hook_GetFcnCode(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_FcnCode_t *Fc = UT_Hook_GetArgValueByName(Context, "FcnCode", CFE_MSG_FcnCode_t *);

    *Fc = RCS_UT_Current->Fc;
}

static int32 RCS_UT_Hook_TransmitMsg(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                     const UT_StubContext_t *Context)
{
    const void *Msg = UT_Hook_GetArgValueByName(Context, "MsgPtr", const void *);

    if (RCS_UT_NumPubs < RCS_UT_MAX_PUBS)
    {
        RCS_UT_Pub_t *P = &RCS_UT_Pubs[RCS_UT_NumPubs++];
        memset(P, 0, sizeof(*P));
        if (Msg == (const void *)&RCS_Data.ThrCmdMsg)
        {
            P->Kind = RCS_UT_PUB_THRUSTER_CMD;
            P->Cmd  = RCS_Data.ThrCmdMsg;
        }
        else if (Msg == (const void *)&RCS_Data.HkTlm)
        {
            P->Kind = RCS_UT_PUB_HK;
            P->Hk   = RCS_Data.HkTlm;
        }
        else
        {
            P->Kind = RCS_UT_PUB_OTHER;
        }
    }
    return StubRetcode;
}

static int32 RCS_UT_Hook_GetAddress(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                    const UT_StubContext_t *Context)
{
    void **TblPtr = UT_Hook_GetArgValueByName(Context, "TblPtr", void **);

    *TblPtr = &RCS_UT_Tbl;
    return StubRetcode;
}

static int32 RCS_UT_Hook_EvsRegister(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                     const UT_StubContext_t *Context)
{
    const CFE_EVS_BinFilter_t *Filters = UT_Hook_GetArgValueByName(Context, "Filters", const CFE_EVS_BinFilter_t *);

    RCS_UT_Init.NumFilters   = UT_Hook_GetArgValueByName(Context, "NumEventFilters", uint16);
    RCS_UT_Init.FilterScheme = UT_Hook_GetArgValueByName(Context, "FilterScheme", uint16);
    if (Filters != NULL && RCS_UT_Init.NumFilters <= 4)
    {
        memcpy(RCS_UT_Init.Filters, Filters, RCS_UT_Init.NumFilters * sizeof(CFE_EVS_BinFilter_t));
    }
    return StubRetcode;
}

static int32 RCS_UT_Hook_MsgInit(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    if (RCS_UT_Init.NumInitMids < 4)
    {
        RCS_UT_Init.InitMids[RCS_UT_Init.NumInitMids++] =
            CFE_SB_MsgIdToValue(UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t));
    }
    return StubRetcode;
}

static int32 RCS_UT_Hook_CreatePipe(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                    const UT_StubContext_t *Context)
{
    const char *Name = UT_Hook_GetArgValueByName(Context, "PipeName", const char *);

    RCS_UT_Init.PipeDepth = UT_Hook_GetArgValueByName(Context, "Depth", uint16);
    strncpy(RCS_UT_Init.PipeName, Name, sizeof(RCS_UT_Init.PipeName) - 1);
    return StubRetcode;
}

static int32 RCS_UT_Hook_Subscribe(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    if (RCS_UT_Init.NumSubs < RCS_UT_MAX_SUBS)
    {
        RCS_UT_Init.SubscribedMids[RCS_UT_Init.NumSubs++] =
            CFE_SB_MsgIdToValue(UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t));
    }
    return StubRetcode;
}

static int32 RCS_UT_Hook_TblRegister(void *UserObj, int32 StubRetcode, uint32 CallCount,
                                     const UT_StubContext_t *Context)
{
    const char *Name = UT_Hook_GetArgValueByName(Context, "Name", const char *);

    strncpy(RCS_UT_Init.TblName, Name, sizeof(RCS_UT_Init.TblName) - 1);
    RCS_UT_Init.TblSize      = UT_Hook_GetArgValueByName(Context, "Size", size_t);
    RCS_UT_Init.TblValidator = UT_Hook_GetArgValueByName(Context, "TblValidationFuncPtr", CFE_TBL_CallbackFuncPtr_t);
    return StubRetcode;
}

static int32 RCS_UT_Hook_TblLoad(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    const char *File = UT_Hook_GetArgValueByName(Context, "SrcDataPtr", const char *);

    strncpy(RCS_UT_Init.TblFile, File, sizeof(RCS_UT_Init.TblFile) - 1);
    return StubRetcode;
}

static int32 RCS_UT_Hook_ExitApp(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    RCS_UT_ExitStatus = UT_Hook_GetArgValueByName(Context, "ExitStatus", uint32);
    return StubRetcode;
}

/* ------------------------------------------------------------ public API */

void RCS_UT_Setup(void)
{
    UT_ResetState(0);

    memset(RCS_UT_Events, 0, sizeof(RCS_UT_Events));
    memset(RCS_UT_Pubs, 0, sizeof(RCS_UT_Pubs));
    memset(&RCS_UT_Init, 0, sizeof(RCS_UT_Init));
    memset(RCS_UT_Queue, 0, sizeof(RCS_UT_Queue));
    RCS_UT_NumEvents = 0;
    RCS_UT_NumPubs   = 0;
    RCS_UT_QueueHead = 0;
    RCS_UT_QueueTail = 0;
    RCS_UT_Current   = NULL;
    RCS_UT_Plant     = NULL;
    RCS_UT_ExitStatus = 0xFFFFFFFFu;

    RCS_UT_FlightTbl = RCS_ThrTbl;
    RCS_UT_Tbl       = RCS_ThrTbl;
    memset(&RCS_Data, 0, sizeof(RCS_Data));

    UT_SetVaHookFunction(UT_KEY(CFE_EVS_SendEvent), RCS_UT_Hook_SendEvent, NULL);
    UT_SetHookFunction(UT_KEY(CFE_ES_RunLoop), RCS_UT_Hook_RunLoop, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_ReceiveBuffer), RCS_UT_Hook_ReceiveBuffer, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetMsgId), RCS_UT_Hook_GetMsgId, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetSize), RCS_UT_Hook_GetSize, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetFcnCode), RCS_UT_Hook_GetFcnCode, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_TransmitMsg), RCS_UT_Hook_TransmitMsg, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_GetAddress), RCS_UT_Hook_GetAddress, NULL);
    UT_SetHookFunction(UT_KEY(CFE_EVS_Register), RCS_UT_Hook_EvsRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_MSG_Init), RCS_UT_Hook_MsgInit, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_CreatePipe), RCS_UT_Hook_CreatePipe, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_Subscribe), RCS_UT_Hook_Subscribe, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Register), RCS_UT_Hook_TblRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Load), RCS_UT_Hook_TblLoad, NULL);
    UT_SetHookFunction(UT_KEY(CFE_ES_ExitApp), RCS_UT_Hook_ExitApp, NULL);
}

void RCS_UT_Teardown(void)
{
    UT_ResetState(0);
}

uint32 RCS_UT_CountEvents(uint16 EventID)
{
    uint32 i, n = 0;
    for (i = 0; i < RCS_UT_NumEvents; i++)
        if (RCS_UT_Events[i].EventID == EventID)
            n++;
    return n;
}

const RCS_UT_Event_t *RCS_UT_FindEvent(uint16 EventID)
{
    uint32 i;
    for (i = 0; i < RCS_UT_NumEvents; i++)
        if (RCS_UT_Events[i].EventID == EventID)
            return &RCS_UT_Events[i];
    return NULL;
}

uint32 RCS_UT_CountPubs(RCS_UT_PubKind_t Kind)
{
    uint32 i, n = 0;
    for (i = 0; i < RCS_UT_NumPubs; i++)
        if (RCS_UT_Pubs[i].Kind == Kind)
            n++;
    return n;
}

const RCS_UT_Pub_t *RCS_UT_NthPub(RCS_UT_PubKind_t Kind, uint32 N)
{
    uint32 i;
    for (i = 0; i < RCS_UT_NumPubs; i++)
        if (RCS_UT_Pubs[i].Kind == Kind && N-- == 0)
            return &RCS_UT_Pubs[i];
    return NULL;
}

static RCS_UT_QueueItem_t *RCS_UT_NextSlot(void)
{
    if (RCS_UT_QueueTail >= RCS_UT_MAX_QUEUE)
    {
        UtAssert_Abort("RCS_UT: scripted pipe full");
    }
    return &RCS_UT_Queue[RCS_UT_QueueTail++];
}

void RCS_UT_QueueActReq(uint32 Seq, int32 Phase, const float Lin[3], const float Ang[3])
{
    RCS_UT_QueueItem_t *Item = RCS_UT_NextSlot();
    RCS_ActReqMsg_t    *Req  = (RCS_ActReqMsg_t *)(void *)Item->Storage;

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = RCS_ACT_REQ_MID;
    Item->Size   = sizeof(RCS_ActReqMsg_t);
    Req->Seq      = Seq;
    Req->GncPhase = Phase;
    Req->MechCmd  = 0xA5000001u + Seq; /* RCS must hand it on unread */
    memcpy(Req->LinImpulse_Ns, Lin, sizeof(Req->LinImpulse_Ns));
    memcpy(Req->AngImpulse_Nms, Ang, sizeof(Req->AngImpulse_Nms));
}

void RCS_UT_QueueActReqSized(size_t Size)
{
    RCS_UT_QueueItem_t *Item = RCS_UT_NextSlot();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = RCS_ACT_REQ_MID;
    Item->Size   = Size;
}

void RCS_UT_QueueCmd(uint16 FcnCode, size_t Size)
{
    RCS_UT_QueueItem_t *Item = RCS_UT_NextSlot();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = RCS_CMD_MID;
    Item->Size   = Size;
    Item->Fc     = FcnCode;
}

void RCS_UT_QueueThrusterUse(uint8 Thruster, uint8 InUse)
{
    RCS_SetThrusterUseCmd_t *Cmd;

    RCS_UT_QueueCmd(RCS_SET_THRUSTER_USE_CC, sizeof(RCS_SetThrusterUseCmd_t));
    Cmd           = (RCS_SetThrusterUseCmd_t *)(void *)RCS_UT_Queue[RCS_UT_QueueTail - 1].Storage;
    Cmd->Thruster = Thruster;
    Cmd->InUse    = InUse;
}

void RCS_UT_QueueIsolation(uint8 Thruster, uint8 Closed)
{
    RCS_SetIsolationCmd_t *Cmd;

    RCS_UT_QueueCmd(RCS_SET_ISOLATION_CC, sizeof(RCS_SetIsolationCmd_t));
    Cmd           = (RCS_SetIsolationCmd_t *)(void *)RCS_UT_Queue[RCS_UT_QueueTail - 1].Storage;
    Cmd->Thruster = Thruster;
    Cmd->Closed   = Closed;
}

void RCS_UT_QueueSimState(uint32 Seq, uint32 SensorValid, uint32 MechFlags, const float DeltaV[3], const float Rate[3])
{
    RCS_UT_QueueItem_t   *Item = RCS_UT_NextSlot();
    SIM_IO_SimStateMsg_t *Msg  = (SIM_IO_SimStateMsg_t *)(void *)Item->Storage;

    Item->Status           = CFE_SUCCESS;
    Item->MsgId            = SIM_IO_SIM_STATE_MID;
    Item->Size             = sizeof(SIM_IO_SimStateMsg_t);
    Msg->Seq               = Seq;
    Msg->State.CycleDt_s   = 0.2f;
    Msg->State.SensorValid = SensorValid;
    Msg->State.MechFlags   = MechFlags;
    memcpy(Msg->State.DeltaV_B, DeltaV, sizeof(Msg->State.DeltaV_B));
    memcpy(Msg->State.GyroRate_B, Rate, sizeof(Msg->State.GyroRate_B));
}

void RCS_UT_QueueMsg(uint32 MsgIdValue, size_t Size)
{
    RCS_UT_QueueItem_t *Item = RCS_UT_NextSlot();

    Item->Status = CFE_SUCCESS;
    Item->MsgId  = MsgIdValue;
    Item->Size   = Size;
}

void RCS_UT_QueueRecvError(int32 Status)
{
    RCS_UT_NextSlot()->Status = Status;
}

void RCS_UT_Achieved(const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS], double Force[3],
                     double Torque[3])
{
    uint32 i;
    int    k;

    for (k = 0; k < 3; k++)
    {
        Force[k]  = 0.0;
        Torque[k] = 0.0;
    }
    for (i = 0; i < Tbl->NumThrusters; i++)
    {
        const double  Imp = (double)OnTime_s[i] * Tbl->Thrust_N;
        const float  *r   = Tbl->Thruster[i].Pos_m;
        const float  *d   = Tbl->Thruster[i].Dir;

        Force[0] += d[0] * Imp;
        Force[1] += d[1] * Imp;
        Force[2] += d[2] * Imp;
        Torque[0] += ((double)r[1] * d[2] - (double)r[2] * d[1]) * Imp;
        Torque[1] += ((double)r[2] * d[0] - (double)r[0] * d[2]) * Imp;
        Torque[2] += ((double)r[0] * d[1] - (double)r[1] * d[0]) * Imp;
    }
}

void RCS_UT_Imu(const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS],
                const double Share[RCS_MAX_THRUSTERS], float DeltaV[3], float DeltaRate[3])
{
    float        Real[RCS_MAX_THRUSTERS];
    double       F[3], T[3], w[3];
    const float *r = Tbl->ImuPos_m;
    int          i;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        Real[i] = (float)(OnTime_s[i] * Share[i]);
    RCS_UT_Achieved(Tbl, Real, F, T);
    for (i = 0; i < 3; i++)
    {
        w[i]         = T[i] / Tbl->Inertia_kgm2[i];
        DeltaRate[i] = (float)w[i];
    }
    DeltaV[0] = (float)(F[0] / Tbl->Mass_kg + w[1] * r[2] - w[2] * r[1]);
    DeltaV[1] = (float)(F[1] / Tbl->Mass_kg + w[2] * r[0] - w[0] * r[2]);
    DeltaV[2] = (float)(F[2] / Tbl->Mass_kg + w[0] * r[1] - w[1] * r[0]);
}
