/* SPDX-License-Identifier: Apache-2.0 */
/*
** Unit tests for nav.c (the NAV app shell: SB, table, commands, HK, events).
**
** The message handlers are static, so every test drives NAV_Main: the
** CFE_ES_RunLoop stub returns true once per queued message and then false,
** and CFE_SB_ReceiveBuffer hands out the queued messages (see
** utilities/nav_app_test_utils.c). The estimation core is stubbed
** (stubs/nav_filter_stubs.c); its output is scripted per cycle. Each test
** names the README (fsw/apps/nav/README.md) behaviour it checks.
*/

#include <math.h>
#include <string.h>

#include "nav_app_test_utils.h"
#include "nav_test_fixture.h"

#define SEQ0 700u

/* Output from the estimation core with a status, events and LIDAR flag */
static NAV_Output_t MakeOut(uint32 Status, uint32 Events, bool Rps)
{
    NAV_Output_t O;
    memset(&O, 0, sizeof(O));
    O.Status       = Status;
    O.Events       = Events;
    O.RpsAvailable = Rps;
    return O;
}

static void ScriptStatus(uint32 Status, uint32 Events, bool Rps)
{
    NAV_Output_t O = MakeOut(Status, Events, Rps);
    NAV_UT_ScriptStep(&O);
}

/* One SIM_STATE with a good dt per scripted output */
static void QueueCycles(uint32 n)
{
    uint32 i;
    for (i = 0; i < n; i++)
        NAV_UT_QueueSimState(SEQ0 + i, 10.0 + 0.2 * i, 0.2f);
}

/* The events after NAV_Init's own are exactly these IDs, in order */
static void ExpectEventsAfterInit(const uint16 *Ids, uint32 N)
{
    uint32 i;

    UtAssert_UINT32_EQ(NAV_UT_EventCount, N + 1);
    UtAssert_UINT32_EQ(NAV_UT_Events[0].EventID, NAV_INIT_INF_EID);
    for (i = 0; i < N && i + 1 < NAV_UT_EventCount; i++)
        UtAssert_True(NAV_UT_Events[i + 1].EventID == Ids[i], "event %u: ID %u, expected %u", (unsigned)i,
                      (unsigned)NAV_UT_Events[i + 1].EventID, (unsigned)Ids[i]);
}

#define ASSERT_EVENT_TYPE(idx, type) \
    UtAssert_UINT32_EQ(NAV_UT_Events[idx].EventType, type)

/* ======================================================================= */
/* NAV_Init                                                                 */
/* ======================================================================= */

/* README "Interfaces": subscribes to SIM_STATE, the HK request and the commands; publishes via SB */
/* Verifies: FSW-NAV-001 */
static void Test_NAV_Init_Success(void)
{
    UtAssert_INT32_EQ(NAV_Init(), CFE_SUCCESS);

    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_Events[0].EventID, NAV_INIT_INF_EID);
    UtAssert_UINT32_EQ(NAV_UT_Events[0].EventType, CFE_EVS_EventType_INFORMATION);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_CreatePipe)), 1);
    UtAssert_UINT32_EQ(NAV_UT_SubscribeCount, 3);
    UtAssert_UINT32_EQ(NAV_UT_SubscribedMids[0], SIM_IO_SIM_STATE_MID);
    UtAssert_UINT32_EQ(NAV_UT_SubscribedMids[1], NAV_SEND_HK_MID);
    UtAssert_UINT32_EQ(NAV_UT_SubscribedMids[2], NAV_CMD_MID);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_MSG_Init)), 2); /* HK and solution headers */
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Reset)), 1);
    UtAssert_UINT32_EQ(NAV_Data.RunStatus, CFE_ES_RunStatus_APP_RUN);
}

/* README "Table": NAV.CfgTbl is registered with a validator and loaded from its file */
/* Verifies: FSW-GEN-004 */
static void Test_NAV_Init_RegistersAndLoadsConfigTableWithValidator(void)
{
    UtAssert_INT32_EQ(NAV_Init(), CFE_SUCCESS);

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Register)), 1);
    UtAssert_StrCmp(NAV_UT_TblName, NAV_CFG_TBL_NAME, "table name");
    UtAssert_True(NAV_UT_TblSize == sizeof(NAV_CfgTbl_t), "table size");
    UtAssert_True(NAV_UT_Validator != NULL, "validation callback registered");
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Load)), 1);
    UtAssert_NOT_NULL(NAV_UT_TblFile);
    UtAssert_StrCmp(NAV_UT_TblFile, NAV_CFG_TBL_FILE, "table file");
}

/* README "Events": the three repeating error events are binary-filtered, first 8 sent */
/* Verifies: */
static void Test_NAV_Init_RegistersBinaryFiltersForRepeatingErrors(void)
{
    uint32 i;
    bool   have3 = false, have15 = false, have8 = false;

    UtAssert_INT32_EQ(NAV_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(NAV_UT_NumFilters, 3);
    UtAssert_UINT32_EQ(NAV_UT_FilterScheme, CFE_EVS_EventFilter_BINARY);
    for (i = 0; i < NAV_UT_NumFilters; i++)
    {
        UtAssert_UINT32_EQ(NAV_UT_Filters[i].Mask, CFE_EVS_FIRST_8_STOP);
        have3  = have3 || NAV_UT_Filters[i].EventID == NAV_TBL_ERR_EID;
        have15 = have15 || NAV_UT_Filters[i].EventID == NAV_BAD_DT_EID;
        have8  = have8 || NAV_UT_Filters[i].EventID == NAV_MSG_ERR_EID;
    }
    UtAssert_BOOL_TRUE(have3 && have15 && have8);
}

/* Verifies: */
static void Test_NAV_Init_EvsRegisterFailureStopsInit(void)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_EVS_Register), CFE_EVS_APP_NOT_REGISTERED);

    UtAssert_INT32_EQ(NAV_Init(), CFE_EVS_APP_NOT_REGISTERED);
    UtAssert_True(strstr(NAV_UT_SysLog, "CFE_EVS_Register failed") != NULL, "syslog: %s", NAV_UT_SysLog);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_CreatePipe)), 0);
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 0); /* EVS is unusable */
}

/* Verifies: */
static void Test_NAV_Init_CreatePipeFailureReportsPipeError(void)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_SB_CreatePipe), CFE_SB_BAD_ARGUMENT);

    UtAssert_INT32_EQ(NAV_Init(), CFE_SB_BAD_ARGUMENT);
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_Events[0].EventID, NAV_PIPE_ERR_EID);
    UtAssert_UINT32_EQ(NAV_UT_Events[0].EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(NAV_UT_SubscribeCount, 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Register)), 0);
}

/* Verifies: */
static void Test_NAV_Init_EachSubscribeFailureReportsPipeError(void)
{
    uint32 call;

    for (call = 1; call <= 3; call++)
    {
        NAV_UT_Setup();
        UT_SetDeferredRetcode(UT_KEY(CFE_SB_Subscribe), call, CFE_SB_BAD_ARGUMENT);

        UtAssert_INT32_EQ(NAV_Init(), CFE_SB_BAD_ARGUMENT);
        UtAssert_UINT32_EQ(NAV_UT_SubscribeCount, call); /* later subscriptions are skipped */
        UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_PIPE_ERR_EID), 1);
        UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Register)), 0);
    }
}

/* Verifies: FSW-GEN-004 */
static void Test_NAV_Init_TableRegisterFailureReportsTableError(void)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_Register), CFE_TBL_ERR_INVALID_NAME);

    UtAssert_INT32_EQ(NAV_Init(), CFE_TBL_ERR_INVALID_NAME);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_TBL_ERR_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Load)), 0);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_INIT_INF_EID), 0);
}

/* Verifies: FSW-GEN-004 */
static void Test_NAV_Init_TableLoadFailureReportsTableError(void)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_Load), CFE_TBL_ERR_NEVER_LOADED);

    UtAssert_INT32_EQ(NAV_Init(), CFE_TBL_ERR_NEVER_LOADED);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_INIT_INF_EID), 0);
}

/* ======================================================================= */
/* NAV_Main                                                                 */
/* ======================================================================= */

/* Verifies: */
static void Test_NAV_Main_InitFailureExitsWithError(void)
{
    UT_SetDefaultReturnValue(UT_KEY(CFE_EVS_Register), CFE_EVS_APP_NOT_REGISTERED);
    QueueCycles(1); /* never read */

    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_ReceiveBuffer)), 0);
    UtAssert_UINT32_EQ(NAV_UT_ExitCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(NAV_UT_TxCount, 0);
}

/* Verifies: */
static void Test_NAV_Main_NormalExitReportsRunStatus(void)
{
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_ExitCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_ExitStatus, CFE_ES_RunStatus_APP_RUN);
}

/* Verifies: */
static void Test_NAV_Main_ReceiveErrorEndsTheLoopWithError(void)
{
    NAV_UT_QueueRecvError(CFE_SB_PIPE_RD_ERR);
    QueueCycles(1); /* never reached: the loop ends after the error */

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_PIPE_ERR_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_PIPE_ERR_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(NAV_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 0);
}

/* Verifies: */
static void Test_NAV_Main_UnknownMessageIdIsIgnored(void)
{
    NAV_UT_QueueOther(0x1234);
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1); /* only the init event */
    UtAssert_UINT32_EQ(NAV_UT_TxCount, 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 0);
}

/* ======================================================================= */
/* SIM_STATE -> NAV_SOLUTION                                                */
/* ======================================================================= */

/* README intro: exactly one NAV_SOLUTION per SIM_STATE, echoing the sequence number */
/* Verifies: FSW-NAV-001 */
static void Test_NAV_Main_PublishesOneSolutionPerSimStateEchoingSeq(void)
{
    uint32 i;

    ScriptStatus(NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID, 0, true);
    ScriptStatus(0, 0, false); /* an invalid solution is published too */
    ScriptStatus(NAV_STATUS_ATT_VALID, 0, true);
    NAV_UT_QueueSimState(41, 100.0, 0.2f);
    NAV_UT_QueueSimState(42, 100.2, 0.2f);
    NAV_UT_QueueSimState(1000000, 100.4, 0.25f);

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_SolCount, 3);
    UtAssert_UINT32_EQ(NAV_UT_HkCount, 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_TransmitMsg)), 3);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_TimeStampMsg)), 3);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 3);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Sol.Seq, 41);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Sol.Seq, 42);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Sol.Seq, 1000000);
    UtAssert_True(NAV_UT_Txs[0].Sol.SimTime_s == 100.0, "SimTime echoed");
    UtAssert_True(NAV_UT_Txs[2].Sol.CycleDt_s == 0.25f, "CycleDt echoed");
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Sol.Status, NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Sol.Status, 0);
    for (i = 0; i < 3; i++)
        UtAssert_UINT32_EQ(NAV_UT_Txs[i].Kind, NAV_UT_TX_SOLUTION);
    /* each cycle is bracketed by the performance marker */
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_ES_PerfLogAdd)), 6);
}

/* README "Estimation": the SIM_STATE sensor readings reach NAV_Step with the state and the loaded table */
/* Verifies: FSW-NAV-001 */
static void Test_NAV_Main_PassesSensorFrameAndTableToEstimator(void)
{
    SIM_IO_SimStateMsg_t Expect;
    NAV_UT_Scenario_t    Sc;

    NAV_UT_ScenarioInit(&Sc, &NAV_UT_Table, 30.0);
    NAV_UT_MakeFrame(&Sc, &NAV_UT_Table, 12.0, &Expect.State, NULL);
    Expect.State.CycleDt_s = 0.2f;

    NAV_UT_QueueSimState(5, 12.0, 0.2f);
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 1);
    UtAssert_MemCmp(&NAV_UT_StepIn[0], &Expect.State, sizeof(Expect.State), "sensor frame passed through");
    UtAssert_True(NAV_UT_StepCfg == &NAV_UT_Table, "table from CFE_TBL_GetAddress");
    UtAssert_True(NAV_UT_StepState == &NAV_Data.State, "NAV's own filter state");
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_GetAddress)), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 1); /* held for one cycle only */
}

/* README "Interfaces": every NAV_Output_t field reaches the NAV_SOLUTION */
/* Verifies: FSW-NAV-001, FSW-NAV-008 */
static void Test_NAV_Main_SolutionCarriesEveryEstimatorOutputField(void)
{
    NAV_Output_t       O = MakeOut(0x5DF, 0, true);
    int                i;
    NAV_SolutionMsg_t *S;

    for (i = 0; i < 4; i++)
    {
        O.AttQuat_L[i]      = 0.10f + (float)i;
        O.DockFrameQuat_L[i] = 0.50f + (float)i;
    }
    for (i = 0; i < 3; i++)
    {
        O.AngRate_B[i]  = 1.0f + (float)i;
        O.AttErr_B[i]   = 2.0f + (float)i;
        O.CmPos_L[i]    = 3.0f + (float)i;
        O.CmVel_L[i]    = 4.0f + (float)i;
        O.PortPos_D[i]  = 5.0f + (float)i;
        O.PortVel_D[i]  = 6.0f + (float)i;
        O.DeltaV_B[i]   = 7.0f + (float)i;
    }
    O.Range_m          = 8.5f;
    O.ClosingSpeed_ms  = 9.5f;
    O.LateralOffset_m  = 10.5f;
    O.PosSigma_m       = 11.5f;
    O.VelSigma_ms      = 12.5f;
    O.AttSigma_rad     = 13.5f;
    O.MeanMotion_rads  = 14.5f;
    O.ConsecRpsRejects = 7;
    O.ConsecCamRejects = 5;
    NAV_UT_ScriptStep(&O);
    NAV_UT_QueueSimState(9, 1.0, 0.2f);

    NAV_Main();

    S = &NAV_UT_Txs[0].Sol;
    UtAssert_MemCmp(S->AttQuat_L, O.AttQuat_L, sizeof(O.AttQuat_L), "AttQuat_L");
    UtAssert_MemCmp(S->AngRate_B, O.AngRate_B, sizeof(O.AngRate_B), "AngRate_B");
    UtAssert_MemCmp(S->AttErr_B, O.AttErr_B, sizeof(O.AttErr_B), "AttErr_B");
    UtAssert_MemCmp(S->CmPos_L, O.CmPos_L, sizeof(O.CmPos_L), "CmPos_L");
    UtAssert_MemCmp(S->CmVel_L, O.CmVel_L, sizeof(O.CmVel_L), "CmVel_L");
    UtAssert_MemCmp(S->PortPos_D, O.PortPos_D, sizeof(O.PortPos_D), "PortPos_D");
    UtAssert_MemCmp(S->PortVel_D, O.PortVel_D, sizeof(O.PortVel_D), "PortVel_D");
    UtAssert_MemCmp(S->DeltaV_B, O.DeltaV_B, sizeof(O.DeltaV_B), "DeltaV_B");
    UtAssert_MemCmp(S->DockFrameQuat_L, O.DockFrameQuat_L, sizeof(O.DockFrameQuat_L), "DockFrameQuat_L");
    UtAssert_True(S->Range_m == 8.5f && S->ClosingSpeed_ms == 9.5f && S->LateralOffset_m == 10.5f, "docking-frame scalars");
    UtAssert_True(S->PosSigma_m == 11.5f && S->VelSigma_ms == 12.5f && S->AttSigma_rad == 13.5f, "sigmas");
    UtAssert_True(S->MeanMotion_rads == 14.5f, "mean motion");
    UtAssert_UINT32_EQ(S->ConsecRpsRejects, 7);
    UtAssert_UINT32_EQ(S->ConsecCamRejects, 5);
    UtAssert_UINT32_EQ(S->Status, 0x5DF);
}

/* README "Interfaces": LC watches ConsecRpsRejects, a 16-bit field; a larger count saturates, not wraps */
/* Verifies: */
static void Test_NAV_Main_ConsecRpsRejectsSaturatesAtSixteenBits(void)
{
    NAV_Output_t O = MakeOut(0, 0, true);

    O.ConsecRpsRejects = 70000;
    NAV_UT_ScriptStep(&O);
    O.ConsecRpsRejects = 0xFFFF;
    NAV_UT_ScriptStep(&O);
    O.ConsecRpsRejects = 65534;
    NAV_UT_ScriptStep(&O);
    QueueCycles(3);

    NAV_Main();
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Sol.ConsecRpsRejects, 0xFFFF);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Sol.ConsecRpsRejects, 0xFFFF);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Sol.ConsecRpsRejects, 65534);
}

/* README "Events": one event when the camera takes over from the LIDAR and one when it is back, not one a cycle */
/* Verifies: FSW-NAV-014 */
static void Test_NAV_Main_CameraTakeoverAndReturnAreReportedOnce(void)
{
    const uint32 St[] = {NAV_STATUS_RPS_USED, NAV_STATUS_CAM_USED, NAV_STATUS_CAM_USED,
                         0, /* neither: no change */
                         NAV_STATUS_CAM_USED, NAV_STATUS_RPS_USED, NAV_STATUS_RPS_USED};
    uint32       i;

    for (i = 0; i < sizeof(St) / sizeof(St[0]); i++)
        ScriptStatus(St[i], 0, true);
    QueueCycles(sizeof(St) / sizeof(St[0]));
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_CAM_INF_EID), 2);
    UtAssert_True(strstr(NAV_UT_FindEvent(NAV_CAM_INF_EID, 0)->Text, "docking camera") != NULL, "to the camera first");
    UtAssert_True(strstr(NAV_UT_FindEvent(NAV_CAM_INF_EID, 1)->Text, "back on the LIDAR") != NULL, "then back");
}

/* README "Interfaces" / app: a SIM_STATE of the wrong length is dropped with an event; no solution */
/* Verifies: */
static void Test_NAV_Main_WrongLengthSimStateIsRejectedWithEvent(void)
{
    NAV_UT_QueueSimStateWithSize(3, sizeof(SIM_IO_SimStateMsg_t) - 4);
    NAV_UT_QueueSimStateWithSize(4, sizeof(SIM_IO_SimStateMsg_t) + 4);
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_MSG_ERR_EID), 2);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_MSG_ERR_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 0);
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 0);
}

/* README "Events": CycleDt_s outside [0.01, 1.0] s: event, no estimation, an invalid solution still published */
/* Verifies: FSW-NAV-001 */
static void Test_NAV_Main_BadCycleDtGivesInvalidSolutionAndEvent(void)
{
    const float bad[] = {0.0f, 0.005f, 1.5f, NAN, -0.2f, INFINITY};
    uint32      i;

    ScriptStatus(NAV_STATUS_ATT_VALID, 0, true); /* would be returned if NAV_Step were called */
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        NAV_UT_QueueSimState(60 + i, 5.0, bad[i]);

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_BAD_DT_EID), 6);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_BAD_DT_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 0);
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 6);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 6); /* the table is never kept */
    for (i = 0; i < 6; i++)
    {
        UtAssert_UINT32_EQ(NAV_UT_Txs[i].Sol.Seq, 60 + i);
        UtAssert_UINT32_EQ(NAV_UT_Txs[i].Sol.Status, 0);
    }
}

/* README "Events": the limits of the accepted cycle length are inclusive */
/* Verifies: */
static void Test_NAV_Main_CycleDtLimitsAreAccepted(void)
{
    NAV_UT_QueueSimState(1, 1.0, 0.01f);
    NAV_UT_QueueSimState(2, 2.0, 1.0f);
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 2);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_BAD_DT_EID), 0);
}

/* README "Events": no table: event, no estimation, an invalid solution still published */
/* Verifies: FSW-NAV-001 */
static void Test_NAV_Main_MissingConfigTableGivesInvalidSolutionAndEvent(void)
{
    NAV_UT_FailTableAddress(CFE_TBL_ERR_UNREGISTERED);
    ScriptStatus(NAV_STATUS_ATT_VALID, 0, true);
    NAV_UT_QueueSimState(21, 3.0, 0.2f);
    NAV_UT_QueueSimState(22, 3.2, 0.2f);

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_TBL_ERR_EID), 2);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_TBL_ERR_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 0); /* nothing was taken */
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Sol.Seq, 21);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Sol.Seq, 22);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Sol.Status, 0);
}

/* README "Table": a table updated since the last cycle (CFE_TBL_INFO_UPDATED) is used normally */
/* Verifies: FSW-GEN-004 */
static void Test_NAV_Main_UpdatedConfigTableIsUsed(void)
{
    NAV_UT_FailTableAddress(CFE_TBL_INFO_UPDATED);
    NAV_UT_QueueSimState(1, 1.0, 0.2f);
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Step)), 1);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_TBL_ERR_EID), 0);
}

/* ======================================================================= */
/* Housekeeping                                                             */
/* ======================================================================= */

/* README "Table": CFE_TBL_Manage is called from the HK wakeup, between cycles */
/* Verifies: FSW-GEN-004 */
static void Test_NAV_Main_HkRequestManagesTableAndPublishesHk(void)
{
    NAV_UT_QueueHkRequest();
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Manage)), 1);
    UtAssert_UINT32_EQ(NAV_UT_HkCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_TimeStampMsg)), 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Kind, NAV_UT_TX_HK);
}

/* README "Interfaces": HK carries the latest status, sigmas and sensor bias estimates */
/* Verifies: */
static void Test_NAV_Main_HkReportsLatestSolutionState(void)
{
    NAV_Output_t O = MakeOut(NAV_STATUS_ATT_VALID | NAV_STATUS_RPS_USED, 0, true);

    O.PosSigma_m       = 0.125f;
    O.VelSigma_ms      = 0.0025f;
    O.AttSigma_rad     = 0.001f;
    O.GyroBias_rads[0] = 1e-6f;
    O.GyroBias_rads[1] = 2e-6f;
    O.GyroBias_rads[2] = 3e-6f;
    O.AccelBias_mss[0] = 4e-5f;
    O.AccelBias_mss[1] = 5e-5f;
    O.AccelBias_mss[2] = 6e-5f;
    NAV_UT_ScriptStep(&O);
    QueueCycles(1);
    NAV_UT_QueueHkRequest();

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_TxCount, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Kind, NAV_UT_TX_HK);
    UtAssert_UINT32_EQ(NAV_UT_Txs[1].Hk.Status, NAV_STATUS_ATT_VALID | NAV_STATUS_RPS_USED);
    UtAssert_True(NAV_UT_Txs[1].Hk.PosSigma_m == 0.125f, "PosSigma");
    UtAssert_True(NAV_UT_Txs[1].Hk.VelSigma_ms == 0.0025f, "VelSigma");
    UtAssert_True(NAV_UT_Txs[1].Hk.AttSigma_rad == 0.001f, "AttSigma");
    UtAssert_MemCmp(NAV_UT_Txs[1].Hk.GyroBias_rads, O.GyroBias_rads, sizeof(O.GyroBias_rads), "gyro bias");
    UtAssert_MemCmp(NAV_UT_Txs[1].Hk.AccelBias_mss, O.AccelBias_mss, sizeof(O.AccelBias_mss), "accel bias");
}

/* README "Interfaces": HK counts the LIDAR, filter and sensor-reject outcomes of each cycle */
/* Verifies: */
static void Test_NAV_Main_HkCountsLidarFilterAndSensorOutcomes(void)
{
    NAV_Output_t O;

    O = MakeOut(NAV_STATUS_RPS_USED, NAV_EVT_FILTER_INIT, true);
    O.InnovSigma = 1.5f;
    NAV_UT_ScriptStep(&O);
    O = MakeOut(NAV_STATUS_RPS_REJECTED | NAV_STATUS_ATT_REJECTED, 0, true);
    O.InnovSigma = 9.0f;
    NAV_UT_ScriptStep(&O);
    O = MakeOut(0, NAV_EVT_SENSOR_REJECT | NAV_EVT_FILTER_REINIT, false);
    O.InnovSigma = 77.0f; /* no LIDAR reading: not recorded */
    NAV_UT_ScriptStep(&O);
    QueueCycles(3);
    NAV_UT_QueueHkRequest();

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Kind, NAV_UT_TX_HK);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.CycleCount, 3);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsAccepted, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsRejected, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsUnavailable, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.FilterInits, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.SensorRejects, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.AttRejected, 1);
    UtAssert_True(NAV_UT_Txs[3].Hk.LastInnovSigma == 9.0f, "last LIDAR innovation: %g", NAV_UT_Txs[3].Hk.LastInnovSigma);
}

/* ======================================================================= */
/* Commands                                                                 */
/* ======================================================================= */

/* README "Commands": NOOP reports the version */
/* Verifies: FSW-GEN-005 */
static void Test_NAV_Cmd_NoopReportsVersion(void)
{
    char                  Expect[32];
    const NAV_UT_Event_t *E;

    snprintf(Expect, sizeof(Expect), "ver %d.%d.%d", NAV_MAJOR_VERSION, NAV_MINOR_VERSION, NAV_REVISION);
    NAV_UT_QueueCmd(NAV_NOOP_CC, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueHkRequest();
    NAV_Main();

    E = NAV_UT_FindEvent(NAV_NOOP_INF_EID, 0);
    UtAssert_NOT_NULL(E);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_NOOP_INF_EID), 1);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(E, Expect));
    if (E != NULL)
    {
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_INFORMATION);
    }
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdErrCount, 0);
}

/* README "Commands": RESET_COUNTERS clears the counters and re-arms the filtered events */
/* Verifies: */
static void Test_NAV_Cmd_ResetCountersClearsCountersAndRearmsEvents(void)
{
    NAV_Output_t O = MakeOut(NAV_STATUS_RPS_USED | NAV_STATUS_ATT_REJECTED, NAV_EVT_FILTER_INIT | NAV_EVT_SENSOR_REJECT, false);

    NAV_UT_ScriptStep(&O);
    QueueCycles(2);
    NAV_UT_QueueCmd(NAV_NOOP_CC, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueCmd(99, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueHkRequest();
    NAV_UT_QueueCmd(NAV_RESET_COUNTERS_CC, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueHkRequest();

    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_EVS_ResetAllFilters)), 1);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RESET_INF_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_RESET_INF_EID, 0)->EventType, CFE_EVS_EventType_INFORMATION);

    /* before: counters non-zero */
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.CmdCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.CmdErrCount, 1);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.CycleCount, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.RpsAccepted, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.RpsUnavailable, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.FilterInits, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.SensorRejects, 2);
    UtAssert_UINT32_EQ(NAV_UT_Txs[2].Hk.AttRejected, 2);
    /* after: all cleared (RESET_COUNTERS does not count itself) */
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.CmdCount, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.CmdErrCount, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.CycleCount, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsAccepted, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsRejected, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.RpsUnavailable, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.FilterInits, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.SensorRejects, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[3].Hk.AttRejected, 0);
}

/* README "Commands": RESET_FILTER drops the translation filter */
/* Verifies: */
static void Test_NAV_Cmd_ResetFilterDropsTranslationFilter(void)
{
    NAV_UT_QueueCmd(NAV_RESET_FILTER_CC, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueHkRequest();
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_ResetFilter)), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Reset)), 1); /* only NAV_Init's */
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RESET_INF_EID), 1);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(NAV_UT_FindEvent(NAV_RESET_INF_EID, 0), "translation filter reset"));
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdCount, 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_EVS_ResetAllFilters)), 0);
}

/* Release from the station restarts the translation filter, once per release
** and at no other change of the switches */
/* Verifies: FSW-NAV-015 */
static void Test_NAV_Release_RestartsTranslationFilterOnce(void)
{
    static const uint32 mech[] = {0, SIMLINK_MECH_RING_CONTACT, SIMLINK_MECH_CAPTURE, /* docking */
                                  SIMLINK_MECH_CAPTURE | SIMLINK_MECH_HARD_MATE,
                                  SIMLINK_MECH_CAPTURE, 0, 0};
    uint32 i;

    for (i = 0; i < sizeof(mech) / sizeof(mech[0]); i++)
        NAV_UT_QueueSimStateWithMech(i + 1, mech[i]);
    NAV_Main();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_ResetFilter)), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_Reset)), 1); /* only NAV_Init's: attitude is kept */
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RELEASE_INF_EID), 1);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(NAV_UT_FindEvent(NAV_RELEASE_INF_EID, 0), "(Seq 6)"));
}

/* README "Commands": an unknown function code is an error */
/* Verifies: */
static void Test_NAV_Cmd_InvalidFunctionCodeIsRejected(void)
{
    NAV_UT_QueueCmd(77, sizeof(NAV_NoArgsCmd_t));
    NAV_UT_QueueHkRequest();
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_CMD_ERR_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_FindEvent(NAV_CMD_ERR_EID, 0)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(NAV_UT_FindEvent(NAV_CMD_ERR_EID, 0), "77"));
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdCount, 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdErrCount, 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_ResetFilter)), 0);
}

/* README "Commands": a command of the wrong length is an error and does nothing, for every code */
/* Verifies: */
static void Test_NAV_Cmd_WrongLengthIsRejectedWithoutAction(void)
{
    NAV_UT_QueueCmd(NAV_NOOP_CC, sizeof(NAV_NoArgsCmd_t) + 4);
    NAV_UT_QueueCmd(NAV_RESET_COUNTERS_CC, sizeof(NAV_NoArgsCmd_t) - 1);
    NAV_UT_QueueCmd(NAV_RESET_FILTER_CC, sizeof(NAV_NoArgsCmd_t) + 8);
    NAV_UT_QueueHkRequest();
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_CMD_ERR_EID), 3);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(NAV_UT_FindEvent(NAV_CMD_ERR_EID, 0), "length"));
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_NOOP_INF_EID), 0);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RESET_INF_EID), 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_ResetFilter)), 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_EVS_ResetAllFilters)), 0);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdErrCount, 3);
    UtAssert_UINT32_EQ(NAV_UT_Txs[0].Hk.CmdCount, 0);
}

/* ======================================================================= */
/* Table validation                                                         */
/* ======================================================================= */

/* README "Table": a load that passes NAV_CheckConfig is accepted, silently */
/* Verifies: FSW-GEN-004 */
static void Test_NAV_ValidateCfgTbl_AcceptsGoodTable(void)
{
    UtAssert_INT32_EQ(NAV_Init(), CFE_SUCCESS);
    NAV_UT_EventCount = 0;

    UtAssert_INT32_EQ(NAV_UT_Validator(&NAV_UT_Table), CFE_SUCCESS);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(NAV_CheckConfig)), 1);
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 0);
}

/* README "Table": NAV_CheckConfig validates every load; a rejected image is reported and refused,
** so cFE keeps the last good one */
/* Verifies: FSW-GEN-004, FSW-NAV-011 */
static void Test_NAV_ValidateCfgTbl_RejectsBadTableWithReasonInEvent(void)
{
    const NAV_UT_Event_t *E;

    UtAssert_INT32_EQ(NAV_Init(), CFE_SUCCESS);
    NAV_UT_EventCount = 0;
    NAV_UT_CheckConfigReturns("GateSigma or MaxConsecRejects not positive");

    UtAssert_INT32_EQ(NAV_UT_Validator(&NAV_UT_Table), (int32)NAV_TBL_VALIDATE_ERR);
    E = NAV_UT_FindEvent(NAV_TBL_VAL_ERR_EID, 0);
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1);
    UtAssert_NOT_NULL(E);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(E, "GateSigma or MaxConsecRejects not positive"));
    if (E != NULL)
    {
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_ERROR);
    }
}

/* ======================================================================= */
/* Transition events                                                        */
/* ======================================================================= */

/* README "Events": relative nav valid / lost is reported once per transition */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_RelativeNavValidAndLostReportedOncePerTransition(void)
{
    const uint16 Ids[] = {NAV_RELNAV_INF_EID, NAV_RELNAV_INF_EID};
    NAV_Output_t O;

    ScriptStatus(0, 0, false);
    O = MakeOut(NAV_STATUS_RELNAV_VALID, 0, false);
    O.Range_m = 12.34f;
    NAV_UT_ScriptStep(&O);
    NAV_UT_ScriptStep(&O);
    NAV_UT_ScriptStep(&O);
    ScriptStatus(0, 0, false);
    ScriptStatus(0, 0, false);
    QueueCycles(6);

    NAV_Main();

    ExpectEventsAfterInit(Ids, 2);
    ASSERT_EVENT_TYPE(1, CFE_EVS_EventType_INFORMATION);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "relative nav VALID"));
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "range 12.34 m"));
    ASSERT_EVENT_TYPE(2, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[2], "relative nav INVALID"));
}

/* README "Events": attitude valid / lost is reported once per transition */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_AttitudeValidAndLostReportedOncePerTransition(void)
{
    const uint16 Ids[] = {NAV_ATT_INF_EID, NAV_ATT_INF_EID, NAV_ATT_INF_EID};

    ScriptStatus(NAV_STATUS_ATT_VALID, 0, false);
    ScriptStatus(NAV_STATUS_ATT_VALID, 0, false);
    ScriptStatus(0, 0, false);
    ScriptStatus(0, 0, false);
    ScriptStatus(NAV_STATUS_ATT_VALID, 0, false);
    QueueCycles(5);

    NAV_Main();

    ExpectEventsAfterInit(Ids, 3);
    ASSERT_EVENT_TYPE(1, CFE_EVS_EventType_INFORMATION);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "attitude VALID"));
    ASSERT_EVENT_TYPE(2, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[2], "attitude LOST"));
    ASSERT_EVENT_TYPE(3, CFE_EVS_EventType_INFORMATION);
}

/* README "Events": LIDAR acquired / lost is reported once per transition */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_LidarAcquiredAndLostReportedOncePerTransition(void)
{
    const uint16 Ids[] = {NAV_RPS_INF_EID, NAV_RPS_INF_EID, NAV_RPS_INF_EID};

    ScriptStatus(0, 0, true);
    ScriptStatus(0, 0, true);
    ScriptStatus(0, 0, false);
    ScriptStatus(0, 0, false);
    ScriptStatus(0, 0, true);
    QueueCycles(5);

    NAV_Main();

    ExpectEventsAfterInit(Ids, 3);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "tracking"));
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[2], "lost"));
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[3], "tracking"));
}

/* README "Events": a quiet cycle with no change sends nothing */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_NoChangeSendsNoEvents(void)
{
    ScriptStatus(NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID, 0, true);
    QueueCycles(1);
    NAV_Main();
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1 + 3); /* init + attitude + LIDAR + relative nav */

    NAV_UT_Setup();
    ScriptStatus(0, 0, false);
    QueueCycles(4);
    NAV_Main();
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1); /* init only */
    UtAssert_UINT32_EQ(NAV_UT_SolCount, 4);
}

/* README "Events": translation filter initialised / recovered, attitude filter initialised / recovered */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_FilterInitialisedAndRecovered(void)
{
    const uint16 Ids[] = {NAV_FILTER_INF_EID, NAV_FILTER_ERR_EID, NAV_ATT_FILTER_INF_EID, NAV_ATT_FILTER_INF_EID,
                          NAV_ATT_FILTER_ERR_EID};
    NAV_Output_t O;

    O = MakeOut(NAV_STATUS_RPS_USED, NAV_EVT_FILTER_INIT, true);
    O.Range_m = 25.5f;
    O.Status |= 0; /* attitude not valid: only the filter events */
    NAV_UT_ScriptStep(&O);
    O = MakeOut(NAV_STATUS_RPS_USED, NAV_EVT_FILTER_REINIT, true);
    O.InnovSigma = 8.5f;
    NAV_UT_ScriptStep(&O);
    O = MakeOut(NAV_STATUS_ST_USED, NAV_EVT_ATT_INIT, true);
    NAV_UT_ScriptStep(&O);
    O = MakeOut(NAV_STATUS_POSE_USED, NAV_EVT_ATT_INIT, true);
    NAV_UT_ScriptStep(&O);
    O = MakeOut(NAV_STATUS_ST_USED, NAV_EVT_ATT_REINIT, true);
    O.AttInnovSigma = 14.5f;
    NAV_UT_ScriptStep(&O);
    QueueCycles(5);

    NAV_Main();

    /* the LIDAR-acquired event comes once, on the first cycle, after the filter event */
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RPS_INF_EID), 1);
    UtAssert_UINT32_EQ(NAV_UT_EventCount, 1 + 5 + 1);
    UtAssert_UINT32_EQ(NAV_UT_Events[1].EventID, Ids[0]);
    UtAssert_UINT32_EQ(NAV_UT_Events[1].EventType, CFE_EVS_EventType_INFORMATION);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "range 25.50 m"));
    UtAssert_UINT32_EQ(NAV_UT_Events[2].EventID, NAV_RPS_INF_EID);
    UtAssert_UINT32_EQ(NAV_UT_Events[3].EventID, Ids[1]);
    UtAssert_UINT32_EQ(NAV_UT_Events[3].EventType, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[3], "8.5 sigma"));
    UtAssert_UINT32_EQ(NAV_UT_Events[4].EventID, Ids[2]);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[4], "star tracker"));
    UtAssert_UINT32_EQ(NAV_UT_Events[5].EventID, Ids[3]);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[5], "LIDAR pose"));
    UtAssert_UINT32_EQ(NAV_UT_Events[6].EventID, Ids[4]);
    UtAssert_UINT32_EQ(NAV_UT_Events[6].EventType, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[6], "14.5 sigma"));
}

/* README "Events": the ISS attitude correction reaching its limit is reported */
/* Verifies: FSW-NAV-012 */
static void Test_NAV_Events_IssAttitudeCorrectionLimitReported(void)
{
    NAV_Output_t O = MakeOut(NAV_STATUS_POSE_USED, NAV_EVT_ISS_ATT_LIMIT, true);

    NAV_UT_ScriptStep(&O);
    QueueCycles(1);

    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_ISS_ATT_LIM_EID), 1);
}

/* README "Events": a malformed-reading event is sent when the condition starts, not on every cycle of it */
/* Verifies: */
static void Test_NAV_Events_SensorRejectReportedOncePerEpisode(void)
{
    const uint16 Ids[] = {NAV_SENSOR_ERR_EID, NAV_SENSOR_ERR_EID};

    ScriptStatus(0, NAV_EVT_SENSOR_REJECT, false);
    ScriptStatus(0, NAV_EVT_SENSOR_REJECT, false);
    ScriptStatus(0, NAV_EVT_SENSOR_REJECT, false);
    ScriptStatus(0, 0, false);
    ScriptStatus(0, NAV_EVT_SENSOR_REJECT, false);
    QueueCycles(5);

    NAV_Main();

    ExpectEventsAfterInit(Ids, 2);
    ASSERT_EVENT_TYPE(1, CFE_EVS_EventType_ERROR);
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[1], "Seq 700"));
    UtAssert_BOOL_TRUE(NAV_UT_TextHas(&NAV_UT_Events[2], "Seq 704"));
}

/* README "Events": events are sent on transitions only, even when a cycle is skipped for a bad CycleDt_s:
** the invalid solution counts as a transition */
/* Verifies: FSW-NAV-010 */
static void Test_NAV_Events_SkippedCycleReportsLossOfValidity(void)
{
    ScriptStatus(NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID, 0, true);
    NAV_UT_QueueSimState(1, 1.0, 0.2f);
    NAV_UT_QueueSimState(2, 1.2, 0.0f); /* bad dt: nothing valid this cycle */
    NAV_Main();

    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_ATT_INF_EID), 2); /* VALID then LOST */
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RELNAV_INF_EID), 2);
    UtAssert_UINT32_EQ(NAV_UT_CountEvents(NAV_RPS_INF_EID), 2);
}

/* ======================================================================= */
/* Registration                                                             */
/* ======================================================================= */

#define ADD(fn) UtTest_Add(fn, NAV_UT_Setup, NAV_UT_TearDown, #fn)

void UtTest_Setup(void)
{
    ADD(Test_NAV_Init_Success);
    ADD(Test_NAV_Init_RegistersAndLoadsConfigTableWithValidator);
    ADD(Test_NAV_Init_RegistersBinaryFiltersForRepeatingErrors);
    ADD(Test_NAV_Init_EvsRegisterFailureStopsInit);
    ADD(Test_NAV_Init_CreatePipeFailureReportsPipeError);
    ADD(Test_NAV_Init_EachSubscribeFailureReportsPipeError);
    ADD(Test_NAV_Init_TableRegisterFailureReportsTableError);
    ADD(Test_NAV_Init_TableLoadFailureReportsTableError);

    ADD(Test_NAV_Main_InitFailureExitsWithError);
    ADD(Test_NAV_Main_NormalExitReportsRunStatus);
    ADD(Test_NAV_Main_ReceiveErrorEndsTheLoopWithError);
    ADD(Test_NAV_Main_UnknownMessageIdIsIgnored);

    ADD(Test_NAV_Main_PublishesOneSolutionPerSimStateEchoingSeq);
    ADD(Test_NAV_Main_PassesSensorFrameAndTableToEstimator);
    ADD(Test_NAV_Main_SolutionCarriesEveryEstimatorOutputField);
    ADD(Test_NAV_Main_ConsecRpsRejectsSaturatesAtSixteenBits);
    ADD(Test_NAV_Main_CameraTakeoverAndReturnAreReportedOnce);
    ADD(Test_NAV_Main_WrongLengthSimStateIsRejectedWithEvent);
    ADD(Test_NAV_Main_BadCycleDtGivesInvalidSolutionAndEvent);
    ADD(Test_NAV_Main_CycleDtLimitsAreAccepted);
    ADD(Test_NAV_Main_MissingConfigTableGivesInvalidSolutionAndEvent);
    ADD(Test_NAV_Main_UpdatedConfigTableIsUsed);

    ADD(Test_NAV_Main_HkRequestManagesTableAndPublishesHk);
    ADD(Test_NAV_Main_HkReportsLatestSolutionState);
    ADD(Test_NAV_Main_HkCountsLidarFilterAndSensorOutcomes);

    ADD(Test_NAV_Cmd_NoopReportsVersion);
    ADD(Test_NAV_Cmd_ResetCountersClearsCountersAndRearmsEvents);
    ADD(Test_NAV_Cmd_ResetFilterDropsTranslationFilter);
    ADD(Test_NAV_Release_RestartsTranslationFilterOnce);
    ADD(Test_NAV_Cmd_InvalidFunctionCodeIsRejected);
    ADD(Test_NAV_Cmd_WrongLengthIsRejectedWithoutAction);

    ADD(Test_NAV_ValidateCfgTbl_AcceptsGoodTable);
    ADD(Test_NAV_ValidateCfgTbl_RejectsBadTableWithReasonInEvent);

    ADD(Test_NAV_Events_RelativeNavValidAndLostReportedOncePerTransition);
    ADD(Test_NAV_Events_AttitudeValidAndLostReportedOncePerTransition);
    ADD(Test_NAV_Events_LidarAcquiredAndLostReportedOncePerTransition);
    ADD(Test_NAV_Events_NoChangeSendsNoEvents);
    ADD(Test_NAV_Events_FilterInitialisedAndRecovered);
    ADD(Test_NAV_Events_IssAttitudeCorrectionLimitReported);
    ADD(Test_NAV_Events_SensorRejectReportedOncePerEpisode);
    ADD(Test_NAV_Events_SkippedCycleReportsLossOfValidity);
}
