/* SPDX-License-Identifier: Apache-2.0 */
#include "gnc_app_test_utils.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/*
** The nominal parameter table is the flight table itself: the table source is
** compiled into the test runner, so the fixture is the file that ships (a
** retuned flight table is picked up by the next unit-test build). Its only
** other content is the CFE_TBL_FILEDEF descriptor, which nothing here uses.
*/
#include "gnc_param_tbl.c"

GNC_T_Event_t GNC_T_Events[GNC_T_MAX_EVENTS];
uint32        GNC_T_EventTotal;
uint32        GNC_T_EventCountById[GNC_T_MAX_EID];
char          GNC_T_LastTextById[GNC_T_MAX_EID][GNC_T_EVENT_TEXT];
uint16        GNC_T_LastTypeById[GNC_T_MAX_EID];

RCS_ActReqMsg_t    GNC_T_ActLog[GNC_T_MAX_LOG];
GNC_APP_StateTlm_t GNC_T_StateLog[GNC_T_MAX_LOG];
uint32             GNC_T_ActCount;
uint32             GNC_T_StateCount;
uint32             GNC_T_HkCount;
uint32             GNC_T_LcCount;
uint32             GNC_T_OtherTxCount;
GNC_APP_HkTlm_t    GNC_T_LastHk;
LC_SampleAPCmd_t   GNC_T_LastLc;
LC_SampleAPCmd_t   GNC_T_PrevLc;
uint32             GNC_T_TxOrder[GNC_T_MAX_LOG];
uint32             GNC_T_TxTotal;

uint32                    GNC_T_SubMids[GNC_T_MAX_SUBS];
uint32                    GNC_T_SubCount;
CFE_EVS_BinFilter_t       GNC_T_EvsFilters[4];
uint16                    GNC_T_EvsFilterCount;
uint16                    GNC_T_EvsScheme;
char                      GNC_T_TblName[32];
size_t                    GNC_T_TblSize;
uint16                    GNC_T_TblOpts;
CFE_TBL_CallbackFuncPtr_t GNC_T_TblValidator;
char                      GNC_T_TblLoadFile[64];
uint32                    GNC_T_TblLoadSrcType;

GNC_ParamTbl_t GNC_T_Tbl;
int32          GNC_T_TblStatus;

GNC_T_QueueEntry_t GNC_T_Queue[GNC_T_MAX_QUEUE];
uint32             GNC_T_QueueLen;
uint32             GNC_T_QueuePos;

NAV_SolutionMsg_t GNC_T_Nav;
float             GNC_T_Thc[3];
float             GNC_T_Rhc[3];
uint32            GNC_T_Mech;
uint32            GNC_T_Seq;

static GNC_T_Buf_t CmdBuf;

/* ------------------------------------------------------------------ */
/* Stub handlers                                                       */
/* ------------------------------------------------------------------ */
static void GNC_T_Handler_SendEvent(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context, va_list va)
{
    uint16      id   = UT_Hook_GetArgValueByName(Context, "EventID", uint16);
    uint16      type = UT_Hook_GetArgValueByName(Context, "EventType", uint16);
    const char *spec = UT_Hook_GetArgValueByName(Context, "Spec", const char *);
    char        text[GNC_T_EVENT_TEXT];

    vsnprintf(text, sizeof(text), spec, va);

    if (GNC_T_EventTotal < GNC_T_MAX_EVENTS)
    {
        GNC_T_Events[GNC_T_EventTotal].EventID   = id;
        GNC_T_Events[GNC_T_EventTotal].EventType = type;
        memcpy(GNC_T_Events[GNC_T_EventTotal].Text, text, sizeof(text));
    }
    GNC_T_EventTotal++;
    if (id < GNC_T_MAX_EID)
    {
        GNC_T_EventCountById[id]++;
        memcpy(GNC_T_LastTextById[id], text, sizeof(text));
        GNC_T_LastTypeById[id] = type;
    }
}

static void GNC_T_Handler_TransmitMsg(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    const CFE_MSG_Message_t *msg = UT_Hook_GetArgValueByName(Context, "MsgPtr", const CFE_MSG_Message_t *);
    uint32                   kind;

    /* CFE_MSG_Init is a stub, so the header carries no ID: identify the
    ** packet by which of GNC's own message buffers was handed over. */
    if ((const void *)msg == (const void *)&GNC_APP_Data.ActReqMsg)
    {
        GNC_T_ActLog[GNC_T_ActCount % GNC_T_MAX_LOG] = GNC_APP_Data.ActReqMsg;
        GNC_T_ActCount++;
        kind = 1;
    }
    else if ((const void *)msg == (const void *)&GNC_APP_Data.StateTlm)
    {
        GNC_T_StateLog[GNC_T_StateCount % GNC_T_MAX_LOG] = GNC_APP_Data.StateTlm;
        GNC_T_StateCount++;
        kind = 2;
    }
    else if ((const void *)msg == (const void *)&GNC_APP_Data.HkTlm)
    {
        GNC_T_LastHk = GNC_APP_Data.HkTlm;
        GNC_T_HkCount++;
        kind = 3;
    }
    else if ((const void *)msg == (const void *)&GNC_APP_Data.LcSampleCmd)
    {
        GNC_T_PrevLc = GNC_T_LastLc;
        GNC_T_LastLc = GNC_APP_Data.LcSampleCmd;
        GNC_T_LcCount++;
        kind = 4;
    }
    else
    {
        GNC_T_OtherTxCount++;
        kind = 0;
    }
    if (GNC_T_TxTotal < GNC_T_MAX_LOG)
        GNC_T_TxOrder[GNC_T_TxTotal] = kind;
    GNC_T_TxTotal++;
}

/* Capture hooks: record the arguments, leave the stub's return code alone */
static int32 GNC_T_Hook_Subscribe(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    CFE_SB_MsgId_t Id = UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t);

    if (GNC_T_SubCount < GNC_T_MAX_SUBS)
        GNC_T_SubMids[GNC_T_SubCount] = (uint32)CFE_SB_MsgIdToValue(Id);
    GNC_T_SubCount++;
    return StubRetcode;
}

static int32 GNC_T_Hook_EvsRegister(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    const CFE_EVS_BinFilter_t *f = UT_Hook_GetArgValueByName(Context, "Filters", const void *);

    GNC_T_EvsFilterCount = UT_Hook_GetArgValueByName(Context, "NumEventFilters", uint16);
    GNC_T_EvsScheme      = UT_Hook_GetArgValueByName(Context, "FilterScheme", uint16);
    if (f != NULL)
        memcpy(GNC_T_EvsFilters, f, sizeof(CFE_EVS_BinFilter_t) * (GNC_T_EvsFilterCount < 4 ? GNC_T_EvsFilterCount : 4));
    return StubRetcode;
}

static int32 GNC_T_Hook_TblRegister(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    const char *name = UT_Hook_GetArgValueByName(Context, "Name", const char *);

    snprintf(GNC_T_TblName, sizeof(GNC_T_TblName), "%s", name);
    GNC_T_TblSize      = UT_Hook_GetArgValueByName(Context, "Size", size_t);
    GNC_T_TblOpts      = UT_Hook_GetArgValueByName(Context, "TblOptionFlags", uint16);
    GNC_T_TblValidator = UT_Hook_GetArgValueByName(Context, "TblValidationFuncPtr", CFE_TBL_CallbackFuncPtr_t);
    return StubRetcode;
}

static int32 GNC_T_Hook_TblLoad(void *UserObj, int32 StubRetcode, uint32 CallCount, const UT_StubContext_t *Context)
{
    const char *file = UT_Hook_GetArgValueByName(Context, "SrcDataPtr", const void *);

    GNC_T_TblLoadSrcType = (uint32)UT_Hook_GetArgValueByName(Context, "SrcType", CFE_TBL_SrcEnum_t);
    snprintf(GNC_T_TblLoadFile, sizeof(GNC_T_TblLoadFile), "%s", file);
    return StubRetcode;
}

static void GNC_T_Handler_GetAddress(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    void **TblPtr = UT_Hook_GetArgValueByName(Context, "TblPtr", void **);

    *TblPtr = (GNC_T_TblStatus >= 0) ? (void *)&GNC_T_Tbl : NULL;
    UT_Stub_SetReturnValue(FuncKey, GNC_T_TblStatus);
}

static void GNC_T_Handler_ReceiveBuffer(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_SB_Buffer_t **BufPtr = UT_Hook_GetArgValueByName(Context, "BufPtr", CFE_SB_Buffer_t **);

    /* the Nth call returns the Nth queued message */
    GNC_T_QueuePos = UT_GetStubCount(FuncKey) - 1;
    if (GNC_T_QueuePos >= GNC_T_QueueLen)
        GNC_T_QueuePos = GNC_T_QueueLen - 1; /* defensive: test queued too few */
    *BufPtr = &GNC_T_Queue[GNC_T_QueuePos].Body.Buf;
    UT_Stub_SetReturnValue(FuncKey, GNC_T_Queue[GNC_T_QueuePos].RcvStatus);
}

static void GNC_T_Handler_GetMsgId(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_SB_MsgId_t *MsgId = UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t *);

    *MsgId = CFE_SB_ValueToMsgId(GNC_T_Queue[GNC_T_QueuePos].Mid);
}

static void GNC_T_Handler_GetSize(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_Size_t *Size = UT_Hook_GetArgValueByName(Context, "Size", CFE_MSG_Size_t *);

    *Size = GNC_T_Queue[GNC_T_QueuePos].Size;
}

static void GNC_T_Handler_GetFcnCode(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_FcnCode_t *Fc = UT_Hook_GetArgValueByName(Context, "FcnCode", CFE_MSG_FcnCode_t *);

    *Fc = GNC_T_Queue[GNC_T_QueuePos].FcnCode;
}

/* ------------------------------------------------------------------ */
/* Setup                                                               */
/* ------------------------------------------------------------------ */
void GNC_T_ClearCaptures(void)
{
    memset(GNC_T_Events, 0, sizeof(GNC_T_Events));
    GNC_T_EventTotal = 0;
    memset(GNC_T_EventCountById, 0, sizeof(GNC_T_EventCountById));
    memset(GNC_T_LastTextById, 0, sizeof(GNC_T_LastTextById));
    memset(GNC_T_LastTypeById, 0, sizeof(GNC_T_LastTypeById));
    memset(GNC_T_ActLog, 0, sizeof(GNC_T_ActLog));
    memset(GNC_T_StateLog, 0, sizeof(GNC_T_StateLog));
    GNC_T_ActCount = GNC_T_StateCount = GNC_T_HkCount = GNC_T_LcCount = GNC_T_OtherTxCount = 0;
    memset(&GNC_T_LastHk, 0, sizeof(GNC_T_LastHk));
    memset(&GNC_T_LastLc, 0, sizeof(GNC_T_LastLc));
    memset(&GNC_T_PrevLc, 0, sizeof(GNC_T_PrevLc));
    memset(GNC_T_TxOrder, 0, sizeof(GNC_T_TxOrder));
    GNC_T_TxTotal = 0;
}

void GNC_T_NavNominal(NAV_SolutionMsg_t *Nav, float Range_m)
{
    memset(Nav, 0, sizeof(*Nav));
    Nav->Seq             = GNC_T_Seq;
    Nav->SimTime_s       = 0.2 * (double)GNC_T_Seq;
    Nav->CycleDt_s       = 0.2f;
    Nav->Status          = GNC_T_ALL_VALID;
    Nav->AttQuat_L[3]    = 1.0f;       /* body = LVLH: identity attitude */
    Nav->DockFrameQuat_L[3] = 1.0f;    /* docking frame = LVLH            */
    Nav->MeanMotion_rads = 0.00113f;
    Nav->PortPos_D[2]    = -Range_m;   /* short of the port, on the axis  */
    Nav->Range_m         = Range_m;
}

static void GNC_T_InstallHandlers(void)
{
    UT_SetVaHandlerFunction(UT_KEY(CFE_EVS_SendEvent), GNC_T_Handler_SendEvent, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_SB_TransmitMsg), GNC_T_Handler_TransmitMsg, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_TBL_GetAddress), GNC_T_Handler_GetAddress, NULL);
    UT_SetHookFunction(UT_KEY(CFE_SB_Subscribe), GNC_T_Hook_Subscribe, NULL);
    UT_SetHookFunction(UT_KEY(CFE_EVS_Register), GNC_T_Hook_EvsRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Register), GNC_T_Hook_TblRegister, NULL);
    UT_SetHookFunction(UT_KEY(CFE_TBL_Load), GNC_T_Hook_TblLoad, NULL);
}

void GNC_T_Setup(void)
{
    UT_ResetState(0);
    GNC_T_ClearCaptures();
    GNC_T_SubCount = 0;
    GNC_T_EvsFilterCount = 0;
    GNC_T_EvsScheme = 0;
    memset(GNC_T_EvsFilters, 0, sizeof(GNC_T_EvsFilters));
    memset(GNC_T_TblName, 0, sizeof(GNC_T_TblName));
    GNC_T_TblSize = 0;
    GNC_T_TblOpts = 0;
    GNC_T_TblValidator = NULL;
    memset(GNC_T_TblLoadFile, 0, sizeof(GNC_T_TblLoadFile));
    GNC_T_TblLoadSrcType = 0;

    memcpy(&GNC_T_Tbl, &GNC_ParamTbl, sizeof(GNC_T_Tbl));
    GNC_T_TblStatus = CFE_SUCCESS;

    memset(GNC_T_Queue, 0, sizeof(GNC_T_Queue));
    GNC_T_QueueLen = 0;
    GNC_T_QueuePos = 0;
    memset(&CmdBuf, 0, sizeof(CmdBuf));

    memset(GNC_T_Thc, 0, sizeof(GNC_T_Thc));
    memset(GNC_T_Rhc, 0, sizeof(GNC_T_Rhc));
    GNC_T_Mech = 0;
    GNC_T_Seq  = 1000;
    GNC_T_NavNominal(&GNC_T_Nav, 100.0f);

    GNC_T_InstallHandlers();
}

/* Route the Main loop's pipe reads through GNC_T_Queue; each entry also sets
** what CFE_MSG_GetMsgId / GetSize / GetFcnCode report for it */
void GNC_T_RunMain(uint32 Messages)
{
    uint32 i;

    GNC_T_QueueLen = Messages;
    UT_SetHandlerFunction(UT_KEY(CFE_SB_ReceiveBuffer), GNC_T_Handler_ReceiveBuffer, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetMsgId), GNC_T_Handler_GetMsgId, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetSize), GNC_T_Handler_GetSize, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetFcnCode), GNC_T_Handler_GetFcnCode, NULL);
    /* the loop runs once per queued message, then RunLoop reports false */
    for (i = 0; i < Messages; i++)
        UT_SetDeferredRetcode(UT_KEY(CFE_ES_RunLoop), 1, true);
    GNC_APP_Main();
}

void GNC_T_SetupInit(void)
{
    GNC_T_Setup();
    if (GNC_APP_Init() != CFE_SUCCESS)
        UtAssert_Failed("GNC_APP_Init failed in the test fixture");
    /* count only what the test itself causes */
    GNC_T_ClearCaptures();
    UT_ResetState(UT_KEY(CFE_EVS_SendEvent));
    UT_ResetState(UT_KEY(CFE_SB_TransmitMsg));
    UT_ResetState(UT_KEY(CFE_TBL_GetAddress));
    UT_ResetState(UT_KEY(CFE_TBL_ReleaseAddress));
    GNC_T_InstallHandlers();
}

/* ------------------------------------------------------------------ */
/* Message drivers                                                     */
/* ------------------------------------------------------------------ */
void GNC_T_SendSimState(uint32 Seq, const float Thc[3], const float Rhc[3], uint32 Mech)
{
    SIM_IO_SimStateMsg_t m;

    memset(&m, 0, sizeof(m));
    m.Seq = Seq;
    memcpy(m.State.Thc, Thc, sizeof(m.State.Thc));
    memcpy(m.State.Rhc, Rhc, sizeof(m.State.Rhc));
    m.State.MechFlags = Mech;
    GNC_APP_ProcessSimState(&m);
}

void GNC_T_Step(void)
{
    GNC_T_Seq++;
    GNC_T_Nav.Seq       = GNC_T_Seq;
    GNC_T_Nav.SimTime_s = 0.2 * (double)GNC_T_Seq;
    GNC_T_SendSimState(GNC_T_Seq, GNC_T_Thc, GNC_T_Rhc, GNC_T_Mech);
    GNC_APP_ProcessNavSolution(&GNC_T_Nav);
}

void GNC_T_StepN(uint32 N)
{
    uint32 i;
    for (i = 0; i < N; i++)
        GNC_T_Step();
}

void GNC_T_SendThrusterCmd(uint32 Seq, float Px, float Py, float Pz)
{
    SIM_IO_ThrusterCmdMsg_t m;

    memset(&m, 0, sizeof(m));
    m.Seq                      = Seq;
    m.AchievedLinImpulse_Ns[0] = Px;
    m.AchievedLinImpulse_Ns[1] = Py;
    m.AchievedLinImpulse_Ns[2] = Pz;
    GNC_APP_ProcessThrusterCmd(&m);
}

void GNC_T_CommandSized(uint16 FcnCode, size_t Size)
{
    /* the stubs report what the test queues: slot 0 of the queue is the command */
    GNC_T_QueuePos = 0;
    memset(&GNC_T_Queue[0], 0, sizeof(GNC_T_Queue[0]));
    GNC_T_Queue[0].Mid     = GNC_APP_CMD_MID;
    GNC_T_Queue[0].Size    = Size;
    GNC_T_Queue[0].FcnCode = FcnCode;
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetSize), GNC_T_Handler_GetSize, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetFcnCode), GNC_T_Handler_GetFcnCode, NULL);
    GNC_APP_ProcessCmd(&GNC_T_Queue[0].Body.Buf);
}

void GNC_T_Command(uint16 FcnCode)
{
    GNC_T_CommandSized(FcnCode, sizeof(GNC_APP_NoArgsCmd_t));
}

/* ------------------------------------------------------------------ */
/* Queries                                                             */
/* ------------------------------------------------------------------ */
uint32 GNC_T_EventCount(uint16 EventID)
{
    return (EventID < GNC_T_MAX_EID) ? GNC_T_EventCountById[EventID] : 0;
}

const char *GNC_T_LastText(uint16 EventID)
{
    return (EventID < GNC_T_MAX_EID) ? GNC_T_LastTextById[EventID] : "";
}

int32 GNC_T_FindEvent(uint16 EventID, uint32 Nth)
{
    uint32 i, seen = 0;

    for (i = 0; i < GNC_T_EventTotal && i < GNC_T_MAX_EVENTS; i++)
    {
        if (GNC_T_Events[i].EventID == EventID)
        {
            if (seen == Nth)
                return (int32)i;
            seen++;
        }
    }
    return -1;
}

const RCS_ActReqMsg_t *GNC_T_LastAct(void)
{
    static const RCS_ActReqMsg_t Zero;
    return (GNC_T_ActCount > 0) ? &GNC_T_ActLog[(GNC_T_ActCount - 1) % GNC_T_MAX_LOG] : &Zero;
}

const GNC_APP_StateTlm_t *GNC_T_LastState(void)
{
    static const GNC_APP_StateTlm_t Zero;
    return (GNC_T_StateCount > 0) ? &GNC_T_StateLog[(GNC_T_StateCount - 1) % GNC_T_MAX_LOG] : &Zero;
}

/* ------------------------------------------------------------------ */
/* Phase drivers (through the public command and cycle path only)      */
/* ------------------------------------------------------------------ */
void GNC_T_GoToCorrect(void)
{
    GNC_T_Command(GNC_APP_GO_CC);
}

void GNC_T_GoToApproach(void)
{
    /* GO, then the settle gate (EntrySettleCycles consecutive quiet cycles)
    ** with the vehicle on the axis and at rest */
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(GNC_T_Tbl.EntrySettleCycles + 2);
}

bool GNC_T_ActIsZero(const RCS_ActReqMsg_t *a)
{
    return a->LinImpulse_Ns[0] == 0.0f && a->LinImpulse_Ns[1] == 0.0f && a->LinImpulse_Ns[2] == 0.0f &&
           a->AngImpulse_Nms[0] == 0.0f && a->AngImpulse_Nms[1] == 0.0f && a->AngImpulse_Nms[2] == 0.0f;
}

bool GNC_T_ActIsFinite(const RCS_ActReqMsg_t *a)
{
    return isfinite(a->LinImpulse_Ns[0]) && isfinite(a->LinImpulse_Ns[1]) && isfinite(a->LinImpulse_Ns[2]) &&
           isfinite(a->AngImpulse_Nms[0]) && isfinite(a->AngImpulse_Nms[1]) && isfinite(a->AngImpulse_Nms[2]);
}

void GNC_T_NoHoldPoints(void)
{
    GNC_T_Tbl.HoldPoint0_m = 0.0f;
    GNC_T_Tbl.HoldPoint1_m = 0.0f;
    GNC_T_Tbl.HoldPoint2_m = 0.0f;
}

void GNC_T_SetRange(float Range_m)
{
    GNC_T_Nav.Range_m       = Range_m;
    GNC_T_Nav.PortPos_D[2]  = -Range_m;
}
