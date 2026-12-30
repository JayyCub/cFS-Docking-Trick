/* SPDX-License-Identifier: Apache-2.0 */
/*
** GNC_APP_Init, GNC_APP_Main (the pipe dispatch), the table validator
** callback and GNC_APP_SendHk.
*/
#include "gnc_app_test_utils.h"

#include <stdio.h>
#include <string.h>

#define GNC_T_FLAGS_BOOT (GNC_APP_FLAG_ABORT_LATCH | GNC_APP_FLAG_HOLDPT1_ARMED | GNC_APP_FLAG_HOLDPT2_ARMED)

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

/* README "Phases": IDLE, boots with the abort latch set. Init registers EVS
** filters, subscribes to five MIDs, registers and loads the table, sends one
** INFORMATION event. */
/* Verifies: FSW-GNC-001, SAF-001 */
static void Test_Init_Nominal(void)
{
    GNC_T_Setup();

    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);

    UtAssert_UINT32_EQ(GNC_APP_Data.RunStatus, CFE_ES_RunStatus_APP_RUN);
    UtAssert_UINT32_EQ(GNC_APP_Data.Phase, GNC_PHASE_IDLE);
    UtAssert_True(GNC_APP_Data.AbortLatch, "abort latch set at boot");
    UtAssert_True(GNC_APP_Data.HoldPt1Armed && GNC_APP_Data.HoldPt2Armed, "both hold points armed at boot");
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_INIT_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventTotal, 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_INIT_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_NULL(GNC_APP_Data.ParamTblPtr);

    /* the first HK reports IDLE with the latch and both hold points armed */
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags, GNC_T_FLAGS_BOOT);
}

/* README "Interfaces": the five subscriptions */
/* Verifies: */
static void Test_Init_SubscribesToAllInputs(void)
{
    uint32 i, found = 0;
    uint32 want[5] = {GNC_APP_SEND_HK_MID, GNC_APP_CMD_MID, SIM_IO_SIM_STATE_MID, SIM_IO_THRUSTER_CMD_MID,
                      NAV_SOLUTION_MID};

    GNC_T_Setup();
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(GNC_T_SubCount, 5);
    for (i = 0; i < 5; i++)
    {
        uint32 j;
        for (j = 0; j < GNC_T_SubCount && j < GNC_T_MAX_SUBS; j++)
            if (GNC_T_SubMids[j] == want[i])
                found++;
    }
    UtAssert_UINT32_EQ(found, 5);
}

/* README "Table", "Events": the table is registered under its name, loaded from
** the installed file, and the two repeating errors are binary-filtered */
/* Verifies: FSW-GEN-004 */
static void Test_Init_RegistersTableAndEventFilters(void)
{
    GNC_T_Setup();
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);

    UtAssert_STRINGBUF_EQ(GNC_T_TblName, sizeof(GNC_T_TblName), GNC_APP_PARAM_TBL_NAME, sizeof(GNC_APP_PARAM_TBL_NAME));
    UtAssert_UINT32_EQ(GNC_T_TblSize, sizeof(GNC_ParamTbl_t));
    UtAssert_UINT32_EQ(GNC_T_TblOpts, CFE_TBL_OPT_DEFAULT);
    UtAssert_True(GNC_T_TblValidator != NULL, "validator registered with CFE_TBL");
    UtAssert_UINT32_EQ(GNC_T_TblLoadSrcType, CFE_TBL_SRC_FILE);
    UtAssert_STRINGBUF_EQ(GNC_T_TblLoadFile, sizeof(GNC_T_TblLoadFile), GNC_APP_PARAM_TBL_FILE,
                          sizeof(GNC_APP_PARAM_TBL_FILE));

    UtAssert_UINT32_EQ(GNC_T_EvsScheme, CFE_EVS_EventFilter_BINARY);
    UtAssert_UINT32_EQ(GNC_T_EvsFilterCount, 2);
    UtAssert_UINT32_EQ(GNC_T_EvsFilters[0].EventID, GNC_APP_BAD_DT_EID);
    UtAssert_UINT32_EQ(GNC_T_EvsFilters[0].Mask, CFE_EVS_FIRST_8_STOP);
    UtAssert_UINT32_EQ(GNC_T_EvsFilters[1].EventID, GNC_APP_TBL_ERR_EID);
    UtAssert_UINT32_EQ(GNC_T_EvsFilters[1].Mask, CFE_EVS_FIRST_8_STOP);
}

/* Init reads the table once to prove it is usable and gives the address back */
/* Verifies: */
static void Test_Init_ReleasesTableAddress(void)
{
    GNC_T_Setup();
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_GetAddress)), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 1);
    UtAssert_NULL(GNC_APP_Data.ParamTblPtr);
}

/* The initial load may report "updated" instead of success: that is fine */
/* Verifies: */
static void Test_Init_AcceptsTableInfoUpdated(void)
{
    GNC_T_Setup();
    GNC_T_TblStatus = CFE_TBL_INFO_UPDATED;
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_INIT_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 0);
}

/* The LC sample requests GNC sends at the end of each cycle name APs 1-5, then 7,
** never SCH_LAB's AP 6 */
/* Verifies: FSW-GNC-013 */
static void Test_Init_PreparesLcSampleRequestForCycleRateAps(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_PrevLc.Payload.StartIndex, GNC_APP_LC_CYCLE_AP_FIRST);
    UtAssert_UINT32_EQ(GNC_T_PrevLc.Payload.EndIndex, GNC_APP_LC_CYCLE_AP_LAST);
    UtAssert_UINT32_EQ(GNC_T_LastLc.Payload.StartIndex, GNC_APP_LC_ATT_LOSS_AP);
    UtAssert_UINT32_EQ(GNC_T_LastLc.Payload.EndIndex, GNC_APP_LC_ATT_LOSS_AP);
    UtAssert_UINT32_EQ(GNC_T_LastLc.Payload.UpdateAge, 0);
    UtAssert_UINT32_EQ(GNC_APP_LC_CYCLE_AP_FIRST, 1);
    UtAssert_UINT32_EQ(GNC_APP_LC_CYCLE_AP_LAST, 5);
    UtAssert_UINT32_EQ(GNC_APP_LC_ATT_LOSS_AP, 7);
}

/* Init failure: every cFE call it checks, with the status it must return and
** the event it must send (none for EVS_Register, which logs to the syslog) */
/* Verifies: */
static void Test_Init_EvsRegisterFails(void)
{
    GNC_T_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_EVS_Register), CFE_EVS_APP_NOT_REGISTERED);
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_EVS_APP_NOT_REGISTERED);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_ES_WriteToSysLog)), 1);
    UtAssert_UINT32_EQ(GNC_T_SubCount, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_INIT_INF_EID), 0);
}

/* Verifies: */
static void Test_Init_CreatePipeFails(void)
{
    GNC_T_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_SB_CreatePipe), CFE_SB_BAD_ARGUMENT);
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SB_BAD_ARGUMENT);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PIPE_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_PIPE_ERR_EID], CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(GNC_T_SubCount, 0);
}

/* One test per subscription: the Nth CFE_SB_Subscribe fails, Init stops there */
static void InitSubscribeFailsAt(uint32 N)
{
    GNC_T_Setup();
    UT_SetDeferredRetcode(UT_KEY(CFE_SB_Subscribe), (int32)N, CFE_SB_BAD_ARGUMENT);
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SB_BAD_ARGUMENT);
    UtAssert_UINT32_EQ(GNC_T_SubCount, N);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_SUB_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_SUB_ERR_EID], CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_INIT_INF_EID), 0);
}

/* Verifies: */
static void Test_Init_SubscribeSendHkFails(void) { InitSubscribeFailsAt(1); }
/* Verifies: */
static void Test_Init_SubscribeCmdFails(void) { InitSubscribeFailsAt(2); }
/* Verifies: */
static void Test_Init_SubscribeSimStateFails(void) { InitSubscribeFailsAt(3); }
/* Verifies: */
static void Test_Init_SubscribeThrusterCmdFails(void) { InitSubscribeFailsAt(4); }
/* Verifies: */
static void Test_Init_SubscribeNavSolutionFails(void) { InitSubscribeFailsAt(5); }

/* Verifies: */
static void Test_Init_TblRegisterFails(void)
{
    GNC_T_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_Register), CFE_TBL_ERR_INVALID_SIZE);
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_TBL_ERR_INVALID_SIZE);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Load)), 0);
}

/* Verifies: */
static void Test_Init_TblLoadFails(void)
{
    GNC_T_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_Load), CFE_TBL_ERR_ACCESS);
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_TBL_ERR_ACCESS);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_GetAddress)), 0);
}

/* Verifies: */
static void Test_Init_TblGetAddressFails(void)
{
    GNC_T_Setup();
    GNC_T_TblStatus = CFE_TBL_ERR_NEVER_LOADED;
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_TBL_ERR_NEVER_LOADED);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_INIT_INF_EID), 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 0);
}

/* ------------------------------------------------------------------ */
/* Table validator callback registered with CFE_TBL                    */
/* ------------------------------------------------------------------ */

/* The cFE table service calls the validator before a loaded image becomes
** active; a bad one is refused with an event and the old table stays. */
/* Verifies: FSW-GEN-004, FSW-GNC-015 */
static void Test_Validator_AcceptsNominalTable(void)
{
    GNC_T_Setup();
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);
    GNC_T_ClearCaptures();

    UtAssert_INT32_EQ(GNC_T_TblValidator(&GNC_T_Tbl), CFE_SUCCESS);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_VAL_ERR_EID), 0);
}

/* Verifies: FSW-GEN-004, FSW-GNC-015 */
static void Test_Validator_RejectsBadTableWithEvent(void)
{
    GNC_ParamTbl_t bad;

    GNC_T_Setup();
    UtAssert_INT32_EQ(GNC_APP_Init(), CFE_SUCCESS);
    GNC_T_ClearCaptures();

    memcpy(&bad, &GNC_T_Tbl, sizeof(bad));
    bad.VehicleMass = 0.0f;
    UtAssert_UINT32_EQ((uint32)GNC_T_TblValidator(&bad), GNC_APP_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_VAL_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_TBL_VAL_ERR_EID], CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_TBL_VAL_ERR_EID), "VehicleMass") != NULL,
                  "event names the offending field: %s", GNC_T_LastText(GNC_APP_TBL_VAL_ERR_EID));
}

/* A rejected image does not disturb the table GNC is using: the control law
** keeps reading the previous (good) table through CFE_TBL_GetAddress. */
/* Verifies: FSW-GEN-004 */
static void Test_Validator_RejectedImageLeavesActiveTableInUse(void)
{
    GNC_ParamTbl_t bad;

    GNC_T_SetupInit();
    memcpy(&bad, &GNC_T_Tbl, sizeof(bad));
    bad.MaxCloseSpeed = -1.0f;
    UtAssert_UINT32_EQ((uint32)GNC_T_TblValidator(&bad), GNC_APP_TBL_VALIDATE_ERR);

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(GNC_T_Tbl.EntrySettleCycles);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_APPROACH);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * GNC_T_Tbl.MaxCloseSpeed, 0.01,
                          "axial request still from the good table");
}

/* ------------------------------------------------------------------ */
/* Main loop                                                           */
/* ------------------------------------------------------------------ */

static void Queue(uint32 Idx, uint32 Mid, size_t Size, uint16 Fc)
{
    GNC_T_Queue[Idx].Mid     = Mid;
    GNC_T_Queue[Idx].Size    = Size;
    GNC_T_Queue[Idx].FcnCode = Fc;
}

/* Main routes each MID to its handler: SIM_STATE and NAV_SOLUTION run a full
** lock-step cycle, HK wakeup publishes HK, a command is executed, and an
** unknown MID is ignored. */
/* Verifies: FSW-GNC-009 */
static void Test_Main_DispatchesEveryMessageType(void)
{
    GNC_T_Setup();

    GNC_T_NavNominal(&GNC_T_Nav, 100.0f);
    GNC_T_Nav.Seq = 7;

    Queue(0, SIM_IO_SIM_STATE_MID, sizeof(SIM_IO_SimStateMsg_t), 0);
    GNC_T_Queue[0].Body.SimState.Seq = 7;
    Queue(1, NAV_SOLUTION_MID, sizeof(NAV_SolutionMsg_t), 0);
    GNC_T_Queue[1].Body.Nav = GNC_T_Nav;
    Queue(2, SIM_IO_THRUSTER_CMD_MID, sizeof(SIM_IO_ThrusterCmdMsg_t), 0);
    GNC_T_Queue[2].Body.Thr.Seq = 7;
    Queue(3, GNC_APP_CMD_MID, sizeof(GNC_APP_NoArgsCmd_t), GNC_APP_NOOP_CC);
    Queue(4, GNC_APP_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t), 0);
    Queue(5, 0x1FFF, 8, 0); /* a MID GNC does not know */

    GNC_T_RunMain(6);

    UtAssert_UINT32_EQ(GNC_T_ActCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->Seq, 7);
    UtAssert_UINT32_EQ(GNC_T_StateCount, 1);
    UtAssert_UINT32_EQ(GNC_T_HkCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.SimStateCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CycleCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdCount, 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_NOOP_INF_EID), 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_ES_ExitApp)), 1);
    UtAssert_UINT32_EQ(GNC_APP_Data.RunStatus, CFE_ES_RunStatus_APP_RUN);
}

/* A SIM_STATE, NAV_SOLUTION or THRUSTER_CMD of the wrong size is dropped */
/* Verifies: */
static void Test_Main_DropsWrongSizedDataMessages(void)
{
    GNC_T_Setup();

    Queue(0, SIM_IO_SIM_STATE_MID, sizeof(SIM_IO_SimStateMsg_t) - 4, 0);
    Queue(1, NAV_SOLUTION_MID, sizeof(NAV_SolutionMsg_t) + 4, 0);
    Queue(2, SIM_IO_THRUSTER_CMD_MID, sizeof(SIM_IO_ThrusterCmdMsg_t) - 4, 0);
    Queue(3, GNC_APP_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t), 0);

    GNC_T_RunMain(4);

    UtAssert_UINT32_EQ(GNC_T_ActCount, 0);
    UtAssert_UINT32_EQ(GNC_T_StateCount, 0);
    UtAssert_UINT32_EQ(GNC_T_LastHk.SimStateCount, 0);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CycleCount, 0);
}

/* A pipe read error ends the app with an ERROR event and APP_ERROR status */
/* Verifies: */
static void Test_Main_PipeReadErrorStopsApp(void)
{
    GNC_T_Setup();

    Queue(0, GNC_APP_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t), 0);
    GNC_T_Queue[0].RcvStatus = CFE_SB_PIPE_RD_ERR;

    GNC_T_RunMain(1);

    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PIPE_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_APP_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(GNC_T_HkCount, 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_ES_ExitApp)), 1);
}

/* An Init failure sets APP_ERROR and the app exits without reading the pipe */
/* Verifies: */
static void Test_Main_InitFailureExitsWithAppError(void)
{
    GNC_T_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_SB_CreatePipe), CFE_SB_BAD_ARGUMENT);

    GNC_APP_Main();

    UtAssert_UINT32_EQ(GNC_APP_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_ReceiveBuffer)), 0);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_ES_ExitApp)), 1);
}

/* ------------------------------------------------------------------ */
/* HK                                                                  */
/* ------------------------------------------------------------------ */

/* README "Table": CFE_TBL_Manage is called from the HK wakeup, between cycles */
/* Verifies: FSW-GEN-004 */
static void Test_SendHk_PublishesHkAndManagesTable(void)
{
    GNC_T_SetupInit();

    GNC_APP_SendHk();

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_Manage)), 1);
    UtAssert_UINT32_EQ(GNC_T_HkCount, 1);
    UtAssert_UINT32_EQ(GNC_T_TxTotal, 1);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_TimeStampMsg)), 1);
    /* no table address is held while HK runs */
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_GetAddress)), 0);
}

/* HK carries the counters, the phase and the flags of the moment */
/* Verifies: */
static void Test_SendHk_ReportsCountersPhaseAndFlags(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_NOOP_CC);
    GNC_T_Command(99); /* invalid: counts an error */
    GNC_T_Step();

    GNC_APP_SendHk();

    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdErrCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CycleCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.SimStateCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_T_FLAGS_BOOT, GNC_T_FLAGS_BOOT);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_LINK_UP, GNC_APP_FLAG_LINK_UP);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_CONTACT, 0);
}

void GNC_T_AddInitTests(void)
{
    UtTest_Add(Test_Init_Nominal, NULL, NULL, "Init: success, IDLE with abort latch, init event");
    UtTest_Add(Test_Init_SubscribesToAllInputs, NULL, NULL, "Init: subscribes to the five input MIDs");
    UtTest_Add(Test_Init_RegistersTableAndEventFilters, NULL, NULL, "Init: registers/loads the table, filters BAD_DT and TBL_ERR to first 8");
    UtTest_Add(Test_Init_ReleasesTableAddress, NULL, NULL, "Init: releases the table address it took");
    UtTest_Add(Test_Init_AcceptsTableInfoUpdated, NULL, NULL, "Init: table INFO_UPDATED on first read is success");
    UtTest_Add(Test_Init_PreparesLcSampleRequestForCycleRateAps, NULL, NULL, "Init: LC sample request covers APs 1-5");
    UtTest_Add(Test_Init_EvsRegisterFails, NULL, NULL, "Init: EVS register failure returns its status");
    UtTest_Add(Test_Init_CreatePipeFails, NULL, NULL, "Init: pipe creation failure");
    UtTest_Add(Test_Init_SubscribeSendHkFails, NULL, NULL, "Init: SEND_HK subscription failure");
    UtTest_Add(Test_Init_SubscribeCmdFails, NULL, NULL, "Init: CMD subscription failure");
    UtTest_Add(Test_Init_SubscribeSimStateFails, NULL, NULL, "Init: SIM_STATE subscription failure");
    UtTest_Add(Test_Init_SubscribeThrusterCmdFails, NULL, NULL, "Init: THRUSTER_CMD subscription failure");
    UtTest_Add(Test_Init_SubscribeNavSolutionFails, NULL, NULL, "Init: NAV_SOLUTION subscription failure");
    UtTest_Add(Test_Init_TblRegisterFails, NULL, NULL, "Init: table register failure");
    UtTest_Add(Test_Init_TblLoadFails, NULL, NULL, "Init: table load failure");
    UtTest_Add(Test_Init_TblGetAddressFails, NULL, NULL, "Init: table get-address failure");
    UtTest_Add(Test_Validator_AcceptsNominalTable, NULL, NULL, "Validator: nominal table accepted");
    UtTest_Add(Test_Validator_RejectsBadTableWithEvent, NULL, NULL, "Validator: bad table rejected with event naming the field");
    UtTest_Add(Test_Validator_RejectedImageLeavesActiveTableInUse, NULL, NULL, "Validator: rejected image leaves the active table in use");
    UtTest_Add(Test_Main_DispatchesEveryMessageType, NULL, NULL, "Main: dispatches SIM_STATE, NAV, THRUSTER_CMD, HK, CMD, ignores unknown MID");
    UtTest_Add(Test_Main_DropsWrongSizedDataMessages, NULL, NULL, "Main: wrong-sized data messages are dropped");
    UtTest_Add(Test_Main_PipeReadErrorStopsApp, NULL, NULL, "Main: pipe read error ends the app");
    UtTest_Add(Test_Main_InitFailureExitsWithAppError, NULL, NULL, "Main: init failure exits with APP_ERROR");
    UtTest_Add(Test_SendHk_PublishesHkAndManagesTable, NULL, NULL, "SendHk: publishes HK and calls CFE_TBL_Manage");
    UtTest_Add(Test_SendHk_ReportsCountersPhaseAndFlags, NULL, NULL, "SendHk: counters, phase and flags");
}
