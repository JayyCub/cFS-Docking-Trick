/* SPDX-License-Identifier: Apache-2.0 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "nav_app_test_utils.h"
#include "nav_test_fixture.h"

NAV_UT_Event_t NAV_UT_Events[NAV_UT_MAX_EVENTS];
uint32         NAV_UT_EventCount;
NAV_UT_Tx_t    NAV_UT_Txs[NAV_UT_MAX_TX];
uint32         NAV_UT_TxCount;
uint32         NAV_UT_SolCount;
uint32         NAV_UT_HkCount;
char           NAV_UT_SysLog[160];
uint32         NAV_UT_ExitStatus;
uint32         NAV_UT_ExitCount;

uint32                    NAV_UT_SubscribedMids[8];
uint32                    NAV_UT_SubscribeCount;
CFE_EVS_BinFilter_t       NAV_UT_Filters[8];
uint32                    NAV_UT_NumFilters;
uint32                    NAV_UT_FilterScheme;
CFE_TBL_CallbackFuncPtr_t NAV_UT_Validator;
char                      NAV_UT_TblName[40];
size_t                    NAV_UT_TblSize;
const char               *NAV_UT_TblFile;

NAV_Output_t       NAV_UT_StepOut[NAV_UT_MAX_MSGS];
uint32             NAV_UT_StepOutCount;
SIMLINK_SimState_t NAV_UT_StepIn[NAV_UT_MAX_MSGS];
NAV_CfgTbl_t       NAV_UT_Table;
const NAV_CfgTbl_t *NAV_UT_StepCfg;
NAV_State_t       *NAV_UT_StepState;

/* Queue of messages and the storage behind them */
static NAV_UT_Msg_t           Queue[NAV_UT_MAX_MSGS];
static uint32                 QueueCount;
static uint32                 QueueNext; /* messages handed out so far */
static SIM_IO_SimStateMsg_t   SimStateStore[NAV_UT_MAX_MSGS];
static NAV_NoArgsCmd_t        CmdStore[NAV_UT_MAX_MSGS];
static CFE_SB_Buffer_t        HkStore;
static const char            *CheckConfigReason;

/* ---------------------------------------------------------------------- */
/* Handlers                                                                */
/* ---------------------------------------------------------------------- */

static void Handler_SendEvent(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context, va_list va)
{
    va_list ap;
    if (NAV_UT_EventCount >= NAV_UT_MAX_EVENTS)
    {
        UtAssert_Failed("NAV_UT_MAX_EVENTS exceeded");
        return;
    }
    NAV_UT_Events[NAV_UT_EventCount].EventID   = UT_Hook_GetArgValueByName(Context, "EventID", uint16);
    NAV_UT_Events[NAV_UT_EventCount].EventType = UT_Hook_GetArgValueByName(Context, "EventType", uint16);
    va_copy(ap, va);
    vsnprintf(NAV_UT_Events[NAV_UT_EventCount].Text, NAV_UT_EVT_TEXT,
              UT_Hook_GetArgValueByName(Context, "Spec", const char *), ap);
    va_end(ap);
    NAV_UT_EventCount++;
}

static void Handler_WriteToSysLog(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context, va_list va)
{
    va_list ap;
    va_copy(ap, va);
    vsnprintf(NAV_UT_SysLog, sizeof(NAV_UT_SysLog), UT_Hook_GetArgValueByName(Context, "SpecStringPtr", const char *),
              ap);
    va_end(ap);
}

static void Handler_TransmitMsg(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    const void *Msg = UT_Hook_GetArgValueByName(Context, "MsgPtr", const CFE_MSG_Message_t *);

    if (NAV_UT_TxCount >= NAV_UT_MAX_TX)
    {
        UtAssert_Failed("NAV_UT_MAX_TX exceeded");
        return;
    }
    memset(&NAV_UT_Txs[NAV_UT_TxCount], 0, sizeof(NAV_UT_Txs[0]));
    if (Msg == (const void *)&NAV_Data.SolutionMsg)
    {
        NAV_UT_Txs[NAV_UT_TxCount].Kind = NAV_UT_TX_SOLUTION;
        NAV_UT_Txs[NAV_UT_TxCount].Sol  = NAV_Data.SolutionMsg;
        NAV_UT_SolCount++;
    }
    else if (Msg == (const void *)&NAV_Data.HkTlm)
    {
        NAV_UT_Txs[NAV_UT_TxCount].Kind = NAV_UT_TX_HK;
        NAV_UT_Txs[NAV_UT_TxCount].Hk   = NAV_Data.HkTlm;
        NAV_UT_HkCount++;
    }
    else
    {
        UtAssert_Failed("NAV transmitted a message that is neither NAV_SOLUTION nor NAV HK");
        return;
    }
    NAV_UT_TxCount++;
}

static void Handler_RunLoop(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    uint32 *RunStatus = UT_Hook_GetArgValueByName(Context, "RunStatus", uint32 *);
    bool    Result    = (*RunStatus == CFE_ES_RunStatus_APP_RUN) && (QueueNext < QueueCount);

    UT_Stub_SetReturnValue(FuncKey, Result);
}

static void Handler_ReceiveBuffer(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_SB_Buffer_t **BufPtr = UT_Hook_GetArgValueByName(Context, "BufPtr", CFE_SB_Buffer_t **);
    int32             Status = Queue[QueueNext].RecvStatus;

    *BufPtr = (CFE_SB_Buffer_t *)Queue[QueueNext].Buf;
    QueueNext++;
    UT_Stub_SetReturnValue(FuncKey, Status);
}

static void Handler_GetMsgId(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_SB_MsgId_t *MsgId = UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t *);
    *MsgId                = CFE_SB_ValueToMsgId(Queue[QueueNext - 1].MsgId);
}

static void Handler_GetSize(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_Size_t *Size = UT_Hook_GetArgValueByName(Context, "Size", CFE_MSG_Size_t *);
    *Size                = Queue[QueueNext - 1].Size;
}

static void Handler_GetFcnCode(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_MSG_FcnCode_t *Fc = UT_Hook_GetArgValueByName(Context, "FcnCode", CFE_MSG_FcnCode_t *);
    *Fc                   = (CFE_MSG_FcnCode_t)Queue[QueueNext - 1].FcnCode;
}

static void Handler_GetAddress(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    void **TblPtr = UT_Hook_GetArgValueByName(Context, "TblPtr", void **);
    int32  Status = CFE_SUCCESS;

    UT_Stub_GetInt32StatusCode(Context, &Status);
    if (Status >= 0)
        *TblPtr = &NAV_UT_Table;
}

static void Handler_TblRegister(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    CFE_TBL_Handle_t *H = UT_Hook_GetArgValueByName(Context, "TblHandlePtr", CFE_TBL_Handle_t *);

    *H = 1;
    strncpy(NAV_UT_TblName, UT_Hook_GetArgValueByName(Context, "Name", const char *), sizeof(NAV_UT_TblName) - 1);
    NAV_UT_TblSize   = UT_Hook_GetArgValueByName(Context, "Size", size_t);
    NAV_UT_Validator = UT_Hook_GetArgValueByName(Context, "TblValidationFuncPtr", CFE_TBL_CallbackFuncPtr_t);
}

static void Handler_TblLoad(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    NAV_UT_TblFile = UT_Hook_GetArgValueByName(Context, "SrcDataPtr", const char *);
}

static void Handler_EvsRegister(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    const CFE_EVS_BinFilter_t *F = UT_Hook_GetArgValueByName(Context, "Filters", const CFE_EVS_BinFilter_t *);
    uint32                     n = UT_Hook_GetArgValueByName(Context, "NumEventFilters", uint16);

    NAV_UT_NumFilters   = n;
    NAV_UT_FilterScheme = UT_Hook_GetArgValueByName(Context, "FilterScheme", uint16);
    if (n > 8)
        n = 8;
    memcpy(NAV_UT_Filters, F, n * sizeof(NAV_UT_Filters[0]));
}

static void Handler_Subscribe(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    if (NAV_UT_SubscribeCount < 8)
        NAV_UT_SubscribedMids[NAV_UT_SubscribeCount] =
            CFE_SB_MsgIdToValue(UT_Hook_GetArgValueByName(Context, "MsgId", CFE_SB_MsgId_t));
    NAV_UT_SubscribeCount++;
}

static void Handler_ExitApp(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    NAV_UT_ExitStatus = UT_Hook_GetArgValueByName(Context, "ExitStatus", uint32);
    NAV_UT_ExitCount++;
}

static void Handler_NavStep(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    uint32                   Call = UT_GetStubCount(FuncKey); /* 1-based */
    NAV_Output_t            *Out  = UT_Hook_GetArgValueByName(Context, "Out", NAV_Output_t *);
    const SIMLINK_SimState_t *In  = UT_Hook_GetArgValueByName(Context, "In", const SIMLINK_SimState_t *);
    uint32                   Idx  = Call - 1;

    NAV_UT_StepCfg   = UT_Hook_GetArgValueByName(Context, "Cfg", const NAV_CfgTbl_t *);
    NAV_UT_StepState = UT_Hook_GetArgValueByName(Context, "S", NAV_State_t *);

    if (Idx < NAV_UT_MAX_MSGS)
        NAV_UT_StepIn[Idx] = *In;
    if (NAV_UT_StepOutCount > 0)
        *Out = NAV_UT_StepOut[(Idx < NAV_UT_StepOutCount) ? Idx : NAV_UT_StepOutCount - 1];
}

static void Handler_CheckConfig(void *UserObj, UT_EntryKey_t FuncKey, const UT_StubContext_t *Context)
{
    const char *Why = CheckConfigReason;
    UT_Stub_SetReturnValue(FuncKey, Why);
}

/* ---------------------------------------------------------------------- */
/* Setup                                                                   */
/* ---------------------------------------------------------------------- */

void NAV_UT_Setup(void)
{
    UT_ResetState(0);

    memset(NAV_UT_Events, 0, sizeof(NAV_UT_Events));
    NAV_UT_EventCount = 0;
    memset(NAV_UT_Txs, 0, sizeof(NAV_UT_Txs));
    NAV_UT_TxCount = NAV_UT_SolCount = NAV_UT_HkCount = 0;
    memset(NAV_UT_SysLog, 0, sizeof(NAV_UT_SysLog));
    NAV_UT_ExitStatus = 0xDEAD;
    NAV_UT_ExitCount  = 0;
    memset(NAV_UT_SubscribedMids, 0, sizeof(NAV_UT_SubscribedMids));
    NAV_UT_SubscribeCount = 0;
    memset(NAV_UT_Filters, 0, sizeof(NAV_UT_Filters));
    NAV_UT_NumFilters   = 0;
    NAV_UT_FilterScheme = 0xFFFF;
    NAV_UT_Validator    = NULL;
    memset(NAV_UT_TblName, 0, sizeof(NAV_UT_TblName));
    NAV_UT_TblSize = 0;
    NAV_UT_TblFile = NULL;

    memset(NAV_UT_StepOut, 0, sizeof(NAV_UT_StepOut));
    NAV_UT_StepOutCount = 0;
    NAV_UT_StepCfg      = NULL;
    NAV_UT_StepState    = NULL;
    memset(NAV_UT_StepIn, 0, sizeof(NAV_UT_StepIn));
    NAV_UT_GetFlightCfg(&NAV_UT_Table);

    memset(Queue, 0, sizeof(Queue));
    QueueCount = QueueNext = 0;
    memset(SimStateStore, 0, sizeof(SimStateStore));
    memset(CmdStore, 0, sizeof(CmdStore));
    memset(&HkStore, 0, sizeof(HkStore));
    CheckConfigReason = NULL;

    memset(&NAV_Data, 0, sizeof(NAV_Data));

    UT_SetVaHandlerFunction(UT_KEY(CFE_EVS_SendEvent), Handler_SendEvent, NULL);
    UT_SetVaHandlerFunction(UT_KEY(CFE_ES_WriteToSysLog), Handler_WriteToSysLog, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_SB_TransmitMsg), Handler_TransmitMsg, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_ES_RunLoop), Handler_RunLoop, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_SB_ReceiveBuffer), Handler_ReceiveBuffer, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetMsgId), Handler_GetMsgId, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetSize), Handler_GetSize, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_MSG_GetFcnCode), Handler_GetFcnCode, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_TBL_GetAddress), Handler_GetAddress, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_TBL_Register), Handler_TblRegister, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_TBL_Load), Handler_TblLoad, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_EVS_Register), Handler_EvsRegister, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_SB_Subscribe), Handler_Subscribe, NULL);
    UT_SetHandlerFunction(UT_KEY(CFE_ES_ExitApp), Handler_ExitApp, NULL);
    UT_SetHandlerFunction(UT_KEY(NAV_Step), Handler_NavStep, NULL);
}

void NAV_UT_TearDown(void)
{
}

/* ---------------------------------------------------------------------- */
/* Queueing                                                                */
/* ---------------------------------------------------------------------- */

static NAV_UT_Msg_t *NextSlot(void)
{
    if (QueueCount >= NAV_UT_MAX_MSGS)
    {
        UtAssert_Failed("NAV_UT_MAX_MSGS exceeded");
        return &Queue[NAV_UT_MAX_MSGS - 1];
    }
    return &Queue[QueueCount++];
}

void NAV_UT_QueueSimState(uint32 Seq, double SimTime, float CycleDt_s)
{
    NAV_UT_Msg_t         *M = NextSlot();
    SIM_IO_SimStateMsg_t *S = &SimStateStore[QueueCount - 1];
    NAV_UT_Scenario_t     Sc;

    NAV_UT_ScenarioInit(&Sc, &NAV_UT_Table, 30.0);
    NAV_UT_MakeFrame(&Sc, &NAV_UT_Table, SimTime, &S->State, NULL);
    S->Seq          = Seq;
    S->SimTime_s    = SimTime;
    S->State.CycleDt_s = CycleDt_s;
    M->MsgId  = SIM_IO_SIM_STATE_MID;
    M->Size   = sizeof(*S);
    M->Buf    = S;
    M->RecvStatus = CFE_SUCCESS;
}

void NAV_UT_QueueSimStateWithMech(uint32 Seq, uint32 MechFlags)
{
    NAV_UT_QueueSimState(Seq, 0.2 * Seq, 0.2f);
    SimStateStore[QueueCount - 1].State.MechFlags = MechFlags;
}

void NAV_UT_QueueSimStateWithSize(uint32 Seq, size_t Size)
{
    NAV_UT_QueueSimState(Seq, 0.0, 0.2f);
    Queue[QueueCount - 1].Size = Size;
}

void NAV_UT_QueueCmd(uint32 FcnCode, size_t Size)
{
    NAV_UT_Msg_t *M = NextSlot();

    M->MsgId      = NAV_CMD_MID;
    M->FcnCode    = FcnCode;
    M->Size       = Size;
    M->Buf        = &CmdStore[QueueCount - 1];
    M->RecvStatus = CFE_SUCCESS;
}

void NAV_UT_QueueHkRequest(void)
{
    NAV_UT_Msg_t *M = NextSlot();

    M->MsgId      = NAV_SEND_HK_MID;
    M->Size       = sizeof(NAV_NoArgsCmd_t);
    M->Buf        = &HkStore;
    M->RecvStatus = CFE_SUCCESS;
}

void NAV_UT_QueueOther(uint32 MsgId)
{
    NAV_UT_Msg_t *M = NextSlot();

    M->MsgId      = MsgId;
    M->Size       = sizeof(NAV_NoArgsCmd_t);
    M->Buf        = &HkStore;
    M->RecvStatus = CFE_SUCCESS;
}

void NAV_UT_QueueRecvError(CFE_Status_t Status)
{
    NAV_UT_Msg_t *M = NextSlot();

    M->RecvStatus = Status;
    M->Buf        = NULL;
}

void NAV_UT_ScriptStep(const NAV_Output_t *Out)
{
    if (NAV_UT_StepOutCount >= NAV_UT_MAX_MSGS)
    {
        UtAssert_Failed("NAV_UT_StepOut full");
        return;
    }
    NAV_UT_StepOut[NAV_UT_StepOutCount++] = *Out;
}

void NAV_UT_FailTableAddress(CFE_Status_t Status)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), Status);
}

void NAV_UT_CheckConfigReturns(const char *Why)
{
    CheckConfigReason = Why;
    UT_SetHandlerFunction(UT_KEY(NAV_CheckConfig), Handler_CheckConfig, NULL);
}

/* ---------------------------------------------------------------------- */
/* Queries                                                                 */
/* ---------------------------------------------------------------------- */

uint32 NAV_UT_CountEvents(uint16 EventID)
{
    uint32 i, n = 0;
    for (i = 0; i < NAV_UT_EventCount; i++)
        if (NAV_UT_Events[i].EventID == EventID)
            n++;
    return n;
}

const NAV_UT_Event_t *NAV_UT_FindEvent(uint16 EventID, uint32 Nth)
{
    uint32 i;
    for (i = 0; i < NAV_UT_EventCount; i++)
    {
        if (NAV_UT_Events[i].EventID == EventID)
        {
            if (Nth == 0)
                return &NAV_UT_Events[i];
            Nth--;
        }
    }
    return NULL;
}

bool NAV_UT_TextHas(const NAV_UT_Event_t *Evt, const char *Needle)
{
    return Evt != NULL && strstr(Evt->Text, Needle) != NULL;
}

const NAV_UT_Tx_t *NAV_UT_LastTx(NAV_UT_TxKind_t Kind)
{
    uint32 i;
    for (i = NAV_UT_TxCount; i > 0; i--)
        if (NAV_UT_Txs[i - 1].Kind == Kind)
            return &NAV_UT_Txs[i - 1];
    return NULL;
}
