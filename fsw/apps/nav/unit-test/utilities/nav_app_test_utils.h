/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_APP_TEST_UTILS_H
#define NAV_APP_TEST_UTILS_H

/*
** Test harness for nav.c: captures events and published messages, scripts the
** messages NAV_Main receives (one RunLoop pass per queued message), and
** scripts the outputs of the stubbed estimation core.
*/

#include "nav.h"
#include "uttest.h"
#include "utassert.h"
#include "utstubs.h"

#define NAV_UT_MAX_EVENTS 48
#define NAV_UT_MAX_TX     24
#define NAV_UT_MAX_MSGS   24
#define NAV_UT_EVT_TEXT   160

typedef struct
{
    uint16 EventID;
    uint16 EventType;
    char   Text[NAV_UT_EVT_TEXT]; /* formatted */
} NAV_UT_Event_t;

typedef enum
{
    NAV_UT_TX_SOLUTION = 1,
    NAV_UT_TX_HK       = 2
} NAV_UT_TxKind_t;

typedef struct
{
    NAV_UT_TxKind_t   Kind;
    NAV_SolutionMsg_t Sol;
    NAV_HkTlm_t       Hk;
} NAV_UT_Tx_t;

/* What NAV_Main sees on its pipe */
typedef struct
{
    uint32       MsgId;
    uint32       FcnCode;
    size_t       Size;
    void        *Buf;
    CFE_Status_t RecvStatus;
} NAV_UT_Msg_t;

/* Captures */
extern NAV_UT_Event_t NAV_UT_Events[NAV_UT_MAX_EVENTS];
extern uint32         NAV_UT_EventCount;
extern NAV_UT_Tx_t    NAV_UT_Txs[NAV_UT_MAX_TX];
extern uint32         NAV_UT_TxCount;
extern uint32         NAV_UT_SolCount;
extern uint32         NAV_UT_HkCount;
extern char           NAV_UT_SysLog[160];
extern uint32         NAV_UT_ExitStatus;
extern uint32         NAV_UT_ExitCount;

extern uint32                 NAV_UT_SubscribedMids[8];
extern uint32                 NAV_UT_SubscribeCount;
extern CFE_EVS_BinFilter_t    NAV_UT_Filters[8];
extern uint32                 NAV_UT_NumFilters;
extern uint32                 NAV_UT_FilterScheme;
extern CFE_TBL_CallbackFuncPtr_t NAV_UT_Validator;
extern char                   NAV_UT_TblName[40];
extern size_t                 NAV_UT_TblSize;
extern const char            *NAV_UT_TblFile;

/* NAV_Step stub: output for call N (1-based) is NAV_UT_StepOut[N-1]; the last one repeats */
extern NAV_Output_t          NAV_UT_StepOut[NAV_UT_MAX_MSGS];
extern uint32                NAV_UT_StepOutCount;
extern SIMLINK_SimState_t    NAV_UT_StepIn[NAV_UT_MAX_MSGS]; /* the In each call saw */
extern const NAV_CfgTbl_t   *NAV_UT_StepCfg;  /* the table pointer NAV_Step was given */
extern NAV_State_t          *NAV_UT_StepState;
extern NAV_CfgTbl_t          NAV_UT_Table;                   /* what CFE_TBL_GetAddress returns */

/* Reset all captures, queues and stub state, and register the handlers */
void NAV_UT_Setup(void);
void NAV_UT_TearDown(void);

/* Queue a message for NAV_Main */
void NAV_UT_QueueSimState(uint32 Seq, double SimTime, float CycleDt_s);
void NAV_UT_QueueSimStateWithMech(uint32 Seq, uint32 MechFlags);
void NAV_UT_QueueSimStateWithSize(uint32 Seq, size_t Size);
void NAV_UT_QueueCmd(uint32 FcnCode, size_t Size);
void NAV_UT_QueueHkRequest(void);
void NAV_UT_QueueOther(uint32 MsgId);
void NAV_UT_QueueRecvError(CFE_Status_t Status);

/* Script the estimation core's output for the next unscripted NAV_Step call */
void NAV_UT_ScriptStep(const NAV_Output_t *Out);

/* Make CFE_TBL_GetAddress fail with Status */
void NAV_UT_FailTableAddress(CFE_Status_t Status);
/* Make NAV_CheckConfig return Why */
void NAV_UT_CheckConfigReturns(const char *Why);

/* Events: how many captured with this ID; is the n-th (0-based) captured one this ID */
uint32                NAV_UT_CountEvents(uint16 EventID);
const NAV_UT_Event_t *NAV_UT_FindEvent(uint16 EventID, uint32 Nth);
bool                  NAV_UT_TextHas(const NAV_UT_Event_t *Evt, const char *Needle);

/* The last captured solution / HK */
const NAV_UT_Tx_t *NAV_UT_LastTx(NAV_UT_TxKind_t Kind);

#endif
