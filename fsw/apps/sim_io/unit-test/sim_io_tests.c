/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Unit tests for sim_io.c, driven through SIM_IO_Init and SIM_IO_Main with the
 * real link layer (sim_io_link.c) behind it. The configuration table
 * validation callback is static: it is reached through the pointer the app
 * hands to CFE_TBL_Register, as the table service would call it.
 *
 * The scripted pipe feeds CFE_SB_ReceiveBuffer; CFE_ES_RunLoop returns true
 * until the script is used up. The README behaviour each test checks is named
 * in its comment.
 */
#include <stdio.h>
#include <string.h>

#include "sim_io_test_utils.h"

static uint16 NoArgsCmdSize(void)
{
    return (uint16)sizeof(SIM_IO_NoArgsCmd_t);
}

/* Init against a table that resolves without a name server, so the transmit socket comes up */
static void UseLoopbackHost(void)
{
    strcpy(SIO_UT_Tbl.DestHost, "127.0.0.1");
}

/* ================================================================ init */

/* README Tasks/Interfaces/Table/Events: init registers the filters, creates the pipe, subscribes to commands, HK
 * and THRUSTER_CMD, loads the table and copies it, opens the tx socket and starts the rx child task */
void Test_Init_Success(void)
{
    const SIO_UT_Event_t *E;

    UseLoopbackHost();
    SIO_UT_Tbl.ListenPort = 6001;
    SIO_UT_Tbl.DestPort   = 6002;

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(SIM_IO_Data.RunStatus, CFE_ES_RunStatus_APP_RUN);

    UtAssert_UINT32_EQ(SIO_UT_Init.NumFilters, 2);
    UtAssert_UINT32_EQ(SIO_UT_Init.FilterScheme, CFE_EVS_EventFilter_BINARY);
    UtAssert_UINT32_EQ(SIO_UT_Init.Filters[0].EventID, SIM_IO_SOCKET_ERR_EID);
    UtAssert_UINT32_EQ(SIO_UT_Init.Filters[0].Mask, CFE_EVS_FIRST_8_STOP);
    UtAssert_UINT32_EQ(SIO_UT_Init.Filters[1].EventID, SIM_IO_TX_ERR_EID);
    UtAssert_UINT32_EQ(SIO_UT_Init.Filters[1].Mask, CFE_EVS_FIRST_8_STOP);

    UtAssert_UINT32_EQ(SIO_UT_Init.NumInitMids, 2);
    UtAssert_UINT32_EQ(SIO_UT_Init.InitMids[0], SIM_IO_HK_TLM_MID);
    UtAssert_UINT32_EQ(SIO_UT_Init.InitMids[1], SIM_IO_SIM_STATE_MID);
    UtAssert_UINT32_EQ(SIO_UT_Init.InitMids[1], 0x0897);

    UtAssert_StrCmp(SIO_UT_Init.PipeName, "SIM_IO_PIPE", "pipe name");
    UtAssert_UINT32_EQ(SIO_UT_Init.PipeDepth, SIM_IO_PIPE_DEPTH);
    UtAssert_UINT32_EQ(SIO_UT_Init.NumSubs, 3);
    UtAssert_UINT32_EQ(SIO_UT_Init.SubscribedMids[0], 0x1896);
    UtAssert_UINT32_EQ(SIO_UT_Init.SubscribedMids[1], 0x1897);
    UtAssert_UINT32_EQ(SIO_UT_Init.SubscribedMids[2], 0x0898);

    UtAssert_StrCmp(SIO_UT_Init.TblName, "CfgTbl", "table name");
    UtAssert_UINT32_EQ(SIO_UT_Init.TblSize, sizeof(SIM_IO_CfgTbl_t));
    UtAssert_StrCmp(SIO_UT_Init.TblFile, "/cf/sim_io_cfg_tbl.tbl", "table file");
    UtAssert_True(SIO_UT_Init.TblValidator != NULL, "validation callback registered");

    /* the table is copied and released, never held */
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.ListenPort, 6001);
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.DestPort, 6002);
    UtAssert_StrCmp(SIM_IO_Data.Cfg.DestHost, "127.0.0.1", "host copied");
    UtAssert_STUB_COUNT(CFE_TBL_GetAddress, 1);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 1);

    UtAssert_StrCmp(SIO_UT_Init.MutexName, "SIM_IO_RX_MTX", "mutex name");
    UtAssert_True(SIM_IO_Data.TxReady, "tx socket ready");
    UtAssert_UINT32_EQ(SIO_UT_Init.Ports[0], 6002);
    UtAssert_StrCmp(SIO_UT_Init.TaskName, "SIM_IO_RX", "rx task name");
    UtAssert_True(SIO_UT_Init.TaskEntry == SIM_IO_RxTask, "rx task entry point");
    UtAssert_UINT32_EQ(SIO_UT_Init.TaskStackSize, SIM_IO_RX_STACK_SIZE);
    UtAssert_UINT32_EQ(SIO_UT_Init.TaskPriority, SIM_IO_RX_TASK_PRIO);

    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_INIT_INF_EID), 1);
    E = SIO_UT_FindEvent(SIM_IO_INIT_INF_EID);
    UtAssert_True(E != NULL && strstr(E->Text, "rx port 6001") != NULL && strstr(E->Text, "127.0.0.1:6002") != NULL,
                  "init event reports the link: %s", E != NULL ? E->Text : "(none)");
}

/* README Table: with the flight table, init copies 5005 / 5006 / host.docker.internal */
void Test_Init_FlightTableValuesCopied(void)
{
    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.ListenPort, 5005);
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.DestPort, 5006);
    UtAssert_StrCmp(SIM_IO_Data.Cfg.DestHost, "host.docker.internal", "host");
}

/* README Table: "SIM_IO copies it at init ... and does not hold the table"; a later load does not move the sockets */
void Test_Init_ConfigIsSnapshotNotLiveTable(void)
{
    UseLoopbackHost();
    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);

    SIO_UT_Tbl.ListenPort = 9999;
    SIO_UT_Tbl.DestPort   = 9998;
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.ListenPort, 5005);
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.DestPort, 5006);
}

/* Init failure: event services refuse registration */
void Test_Init_EvsRegisterFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_EVS_Register), 1, -1);

    UtAssert_INT32_EQ(SIM_IO_Init(), -1);
    UtAssert_STUB_COUNT(CFE_ES_WriteToSysLog, 1);
    UtAssert_STUB_COUNT(CFE_SB_CreatePipe, 0);
}

/* Init failure: pipe cannot be created */
void Test_Init_CreatePipeFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_SB_CreatePipe), 1, CFE_SB_BAD_ARGUMENT);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SB_BAD_ARGUMENT);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_PIPE_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_SB_Subscribe, 0);
}

/* Init failure: any of the three subscriptions fails and stops init at that point */
void Test_Init_EachSubscribeFailureStopsInit(void)
{
    int call;

    for (call = 1; call <= 3; call++)
    {
        SIO_UT_Setup();
        UT_SetDeferredRetcode(UT_KEY(CFE_SB_Subscribe), call, CFE_SB_MAX_MSGS_MET);

        UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SB_MAX_MSGS_MET);
        UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_PIPE_ERR_EID), 1);
        UtAssert_STUB_COUNT(CFE_SB_Subscribe, call);
        UtAssert_STUB_COUNT(CFE_TBL_Register, 0);
    }
}

/* Init failure: the configuration table cannot be registered */
void Test_Init_TableRegisterFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_Register), 1, CFE_TBL_ERR_INVALID_NAME);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_TBL_ERR_INVALID_NAME);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_TBL_Load, 0);
}

/* Init failure: the table file cannot be loaded (including a failed validation) */
/* Verifies: FSW-GEN-004 */
void Test_Init_TableLoadFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_Load), 1, SIM_IO_TBL_VALIDATE_ERR);

    UtAssert_INT32_EQ(SIM_IO_Init(), SIM_IO_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_TBL_GetAddress, 0);
    UtAssert_STUB_COUNT(OS_MutSemCreate, 0);
}

/* Init failure: the table address cannot be obtained after loading */
void Test_Init_TableGetAddressFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_GetAddress), 1, CFE_TBL_ERR_NO_ACCESS);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_TBL_ERR_NO_ACCESS);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 0);
}

/* README Table: a table that reports "updated" at first access is still good */
void Test_Init_TableInfoUpdatedIsNotAnError(void)
{
    UseLoopbackHost();
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_GetAddress), 1, CFE_TBL_INFO_UPDATED);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);
    UtAssert_UINT32_EQ(SIM_IO_Data.Cfg.ListenPort, 5005);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 1);
}

/* Init failure: the mutex for the rx identity cannot be created */
void Test_Init_MutexCreateFails(void)
{
    UT_SetDefaultReturnValue(UT_KEY(OS_MutSemCreate), OS_ERROR);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_STATUS_EXTERNAL_RESOURCE_FAIL);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TASK_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_ES_CreateChildTask, 0);
}

/* Init failure: the rx child task cannot be created */
void Test_Init_ChildTaskCreateFails(void)
{
    UseLoopbackHost();
    UT_SetDeferredRetcode(UT_KEY(CFE_ES_CreateChildTask), 1, CFE_ES_ERR_CHILD_TASK_CREATE);

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_ES_ERR_CHILD_TASK_CREATE);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TASK_ERR_EID), 1);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_INIT_INF_EID), 0);
}

/* README intro: a transmit socket that cannot be set up is not fatal to init (reported, TX disabled, rx still starts) */
void Test_Init_TxFailureIsNotFatal(void)
{
    strcpy(SIO_UT_Tbl.DestHost, "no-such-host.invalid");

    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);
    UtAssert_True(!SIM_IO_Data.TxReady, "TX disabled");
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_SOCKET_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_ES_CreateChildTask, 1);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_INIT_INF_EID), 1);
}

/* Main: a failed init ends the app with an error status without entering the loop */
void Test_Main_InitFailureExitsWithError(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_SB_CreatePipe), 1, CFE_SB_BAD_ARGUMENT);

    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIM_IO_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(SIO_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_STUB_COUNT(CFE_SB_ReceiveBuffer, 0);
}

/* Main: an idle run initialises and exits normally */
void Test_Main_NominalIdleRunExitsCleanly(void)
{
    UseLoopbackHost();
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_INIT_INF_EID), 1);
    UtAssert_UINT32_EQ(SIO_UT_ExitStatus, CFE_ES_RunStatus_APP_RUN);
}

/* A software-bus receive error is reported and ends the app */
void Test_Main_ReceiveErrorExitsWithError(void)
{
    UseLoopbackHost();
    SIO_UT_QueueRecvError(CFE_SB_PIPE_RD_ERR);
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_PIPE_ERR_EID), 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(SIO_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
}

/* ================================================ table validation */

static int32 Validate(const SIM_IO_CfgTbl_t *Tbl)
{
    UtAssert_INT32_EQ(SIM_IO_Init(), CFE_SUCCESS);
    UtAssert_True(SIO_UT_Init.TblValidator != NULL, "validator captured");
    SIO_UT_NumEvents = 0;
    return SIO_UT_Init.TblValidator((void *)(uintptr_t)Tbl);
}

/* README Table: the flight table passes validation */
/* Verifies: FSW-SIO-006, FSW-GEN-004 */
void Test_Validate_FlightTableAccepted(void)
{
    UseLoopbackHost(); /* init only; the flight image is validated unmodified below */
    UtAssert_INT32_EQ(Validate(&SIO_UT_FlightTbl), CFE_SUCCESS);
    UtAssert_UINT32_EQ(SIO_UT_NumEvents, 0);
}

/* Table validation: a zero listen port is rejected with an event */
/* Verifies: FSW-SIO-006, FSW-GEN-004 */
void Test_Validate_ZeroListenPortRejected(void)
{
    SIM_IO_CfgTbl_t Bad = SIO_UT_FlightTbl;

    UseLoopbackHost();
    Bad.ListenPort = 0;
    UtAssert_INT32_EQ(Validate(&Bad), SIM_IO_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_VAL_ERR_EID), 1);
    UtAssert_UINT32_EQ(SIO_UT_FindEvent(SIM_IO_TBL_VAL_ERR_EID)->EventType, CFE_EVS_EventType_ERROR);
}

/* Table validation: a zero destination port is rejected with an event */
/* Verifies: FSW-SIO-006, FSW-GEN-004 */
void Test_Validate_ZeroDestPortRejected(void)
{
    SIM_IO_CfgTbl_t Bad = SIO_UT_FlightTbl;

    UseLoopbackHost();
    Bad.DestPort = 0;
    UtAssert_INT32_EQ(Validate(&Bad), SIM_IO_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_VAL_ERR_EID), 1);
}

/* Table validation: an empty destination host is rejected with an event */
/* Verifies: FSW-SIO-006, FSW-GEN-004 */
void Test_Validate_EmptyHostRejected(void)
{
    SIM_IO_CfgTbl_t Bad = SIO_UT_FlightTbl;

    UseLoopbackHost();
    Bad.DestHost[0] = '\0';
    UtAssert_INT32_EQ(Validate(&Bad), SIM_IO_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_VAL_ERR_EID), 1);
}

/* Table validation: a host name filling the field with no terminator is rejected; 63 characters plus NUL is accepted */
/* Verifies: FSW-SIO-006, FSW-GEN-004 */
void Test_Validate_UnterminatedHostRejectedAndMaxLengthAccepted(void)
{
    SIM_IO_CfgTbl_t Tbl = SIO_UT_FlightTbl;

    UseLoopbackHost();
    memset(Tbl.DestHost, 'a', sizeof(Tbl.DestHost));
    UtAssert_INT32_EQ(Validate(&Tbl), SIM_IO_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_TBL_VAL_ERR_EID), 1);

    Tbl.DestHost[sizeof(Tbl.DestHost) - 1] = '\0';
    UtAssert_INT32_EQ(SIO_UT_Init.TblValidator(&Tbl), CFE_SUCCESS);
}

/* Table validation: the smallest and largest port numbers are accepted */
/* Verifies: FSW-SIO-006 */
void Test_Validate_PortLimitsAccepted(void)
{
    SIM_IO_CfgTbl_t Tbl = SIO_UT_FlightTbl;

    UseLoopbackHost();
    Tbl.ListenPort = 1;
    Tbl.DestPort   = 65535;
    UtAssert_INT32_EQ(Validate(&Tbl), CFE_SUCCESS);
}

/* ================================================= THRUSTER_CMD path */

/* README Tasks/Interfaces: a THRUSTER_CMD from RCS on the pipe is framed and sent to the simulation */
/* Verifies: FSW-SIO-004 */
void Test_Main_ThrusterCmdForwardedToSimulation(void)
{
    float        OnTime[SIMLINK_NUM_THRUSTERS];
    SIMLINK_Header_t Hdr;
    uint32       i;

    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        OnTime[i] = 0.01f * (float)i;
    UseLoopbackHost();
    SIO_UT_QueueThrusterCmd(77, 2, OnTime);
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_NumSent, 1);
    memcpy(&Hdr, SIO_UT_Sent[0].Bytes, sizeof(Hdr));
    UtAssert_UINT32_EQ(Hdr.Seq, 77);
    UtAssert_UINT32_EQ(Hdr.Type, SIMLINK_TYPE_THRUSTER_CMD);
    UtAssert_MemCmp(SIO_UT_Sent[0].Bytes + sizeof(Hdr) + 8, OnTime, sizeof(OnTime), "valve on-times are sent as RCS computed them");
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 1);
}

/* README HK: a THRUSTER_CMD of the wrong size is counted as a tx error and not sent */
/* Verifies: FSW-SIO-005 */
void Test_Main_WrongLengthThrusterCmdCountedNotSent(void)
{
    UseLoopbackHost();
    SIO_UT_QueueThrusterCmdSized(sizeof(SIM_IO_ThrusterCmdMsg_t) - 4);
    SIO_UT_QueueThrusterCmdSized(sizeof(SIM_IO_ThrusterCmdMsg_t) + 4);
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_NumSent, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 2);
}

/* ============================================================ commands */

/* README Commands: NOOP counts and reports the app version and the SimLink version in an event */
/* Verifies: FSW-GEN-005 */
void Test_Cmd_NoopReportsVersion(void)
{
    char                  Expected[96];
    const SIO_UT_Event_t *E;

    UseLoopbackHost();
    SIO_UT_QueueCmd(SIM_IO_NOOP_CC, NoArgsCmdSize());
    SIM_IO_Main();

    snprintf(Expected, sizeof(Expected), "SIM_IO: NOOP (ver %d.%d.%d, SimLink v%u)", SIM_IO_MAJOR_VERSION,
             SIM_IO_MINOR_VERSION, SIM_IO_REVISION, (unsigned int)SIMLINK_VERSION);
    E = SIO_UT_FindEvent(SIM_IO_NOOP_INF_EID);
    UtAssert_True(E != NULL, "NOOP event sent");
    if (E != NULL)
    {
        UtAssert_StrCmp(E->Text, Expected, "NOOP event text");
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_INFORMATION);
    }
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdCount, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdErrCount, 0);
}

/* README Commands: RESET_COUNTERS zeroes every command, rx and tx counter and re-arms the EVS filters */
/* Verifies: FSW-SIO-005 */
void Test_Cmd_ResetCountersClearsCountersAndFilters(void)
{
    SIM_IO_HkTlm_t Pre;

    memset(&Pre, 0, sizeof(Pre));
    Pre.RxGood = 5;
    Pre.RxBadFrame = 4;
    Pre.RxBadCrc = 3;
    Pre.RxSeqGaps = 2;
    Pre.RxSeqRestarts = 1;
    UseLoopbackHost();
    SIO_UT_InjectCountersOnFirstReceive(&Pre);
    SIO_UT_QueueCmd(SIM_IO_NOOP_CC, NoArgsCmdSize());
    SIO_UT_QueueCmd(77, NoArgsCmdSize());
    SIO_UT_QueueThrusterCmdSized(4); /* a tx error */
    SIO_UT_QueueCmd(SIM_IO_RESET_COUNTERS_CC, NoArgsCmdSize());
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdCount, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdErrCount, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxGood, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadFrame, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxBadCrc, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqGaps, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.RxSeqRestarts, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxCount, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxStaleSeq, 0);
    UtAssert_STUB_COUNT(CFE_EVS_ResetAllFilters, 1);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_RESET_INF_EID), 1);
}

/* README Commands: an unknown function code is a command error with an event */
void Test_Cmd_InvalidFunctionCodeRejected(void)
{
    const SIO_UT_Event_t *E;

    UseLoopbackHost();
    SIO_UT_QueueCmd(2, NoArgsCmdSize());
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdErrCount, 1);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdCount, 0);
    E = SIO_UT_FindEvent(SIM_IO_CMD_ERR_EID);
    UtAssert_True(E != NULL, "error event");
    if (E != NULL)
        UtAssert_StrCmp(E->Text, "SIM_IO: invalid command code 2", "event text");
}

/* README Commands: a command of the wrong length is an error whatever its code, and does nothing */
void Test_Cmd_WrongLengthRejected(void)
{
    UseLoopbackHost();
    SIO_UT_QueueCmd(SIM_IO_NOOP_CC, NoArgsCmdSize() + 4);
    SIO_UT_QueueCmd(SIM_IO_RESET_COUNTERS_CC, NoArgsCmdSize() - 2);
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdErrCount, 2);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdCount, 0);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_CMD_ERR_EID), 2);
    UtAssert_UINT32_EQ(SIO_UT_CountEvents(SIM_IO_NOOP_INF_EID), 0);
    UtAssert_STUB_COUNT(CFE_EVS_ResetAllFilters, 0);
}

/* A message the app did not subscribe to is ignored */
void Test_Main_UnknownMessageIgnored(void)
{
    UseLoopbackHost();
    SIO_UT_QueueMsg(0x1FFF, 16);
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_NumPubs, 0);
    UtAssert_UINT32_EQ(SIO_UT_NumSent, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.CmdErrCount, 0);
    UtAssert_UINT32_EQ(SIM_IO_Data.HkTlm.TxErrors, 0);
}

/* ================================================================== HK */

/* README Interfaces/Table: the HK wakeup manages the table and publishes the counters, the last Seq and sim time */
/* Verifies: FSW-SIO-005 */
void Test_Hk_ManagesTableAndPublishesCountersAndLastRx(void)
{
    const SIO_UT_Pub_t *Hk;

    UseLoopbackHost();
    SIO_UT_SimulateRxOnManage(42, 8.4); /* as if the rx task had stored frame 42 */
    SIO_UT_QueueCmd(SIM_IO_NOOP_CC, NoArgsCmdSize());
    SIO_UT_QueueThrusterCmdSized(4);
    SIO_UT_QueueMsg(SIM_IO_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    SIM_IO_Main();

    UtAssert_STUB_COUNT(CFE_TBL_Manage, 1);
    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_HK), 1);
    Hk = SIO_UT_NthPub(SIO_UT_PUB_HK, 0);
    UtAssert_UINT32_EQ(Hk->Hk.CmdCount, 1);
    UtAssert_UINT32_EQ(Hk->Hk.TxErrors, 1);
    UtAssert_UINT32_EQ(Hk->Hk.LastRxSeq, 42);
    UtAssert_DoubleCmpAbs(Hk->Hk.LastSimTime_s, 8.4, 1.0e-6, "LastSimTime_s");
    UtAssert_STUB_COUNT(OS_MutSemTake, 1);
    UtAssert_STUB_COUNT(OS_MutSemGive, 1);
    UtAssert_STUB_COUNT(CFE_SB_TimeStampMsg, 1);
}

/* README Interfaces: every HK request produces one HK packet and one table management call */
void Test_Hk_EveryRequestPublishes(void)
{
    UseLoopbackHost();
    SIO_UT_QueueMsg(SIM_IO_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    SIO_UT_QueueMsg(SIM_IO_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    SIM_IO_Main();

    UtAssert_UINT32_EQ(SIO_UT_CountPubs(SIO_UT_PUB_HK), 2);
    UtAssert_STUB_COUNT(CFE_TBL_Manage, 2);
}

#define T(fn) UtTest_Add(Test_##fn, SIO_UT_Setup, SIO_UT_Teardown, #fn)

void UtTest_Setup(void)
{
    T(Init_Success);
    T(Init_FlightTableValuesCopied);
    T(Init_ConfigIsSnapshotNotLiveTable);
    T(Init_EvsRegisterFails);
    T(Init_CreatePipeFails);
    T(Init_EachSubscribeFailureStopsInit);
    T(Init_TableRegisterFails);
    T(Init_TableLoadFails);
    T(Init_TableGetAddressFails);
    T(Init_TableInfoUpdatedIsNotAnError);
    T(Init_MutexCreateFails);
    T(Init_ChildTaskCreateFails);
    T(Init_TxFailureIsNotFatal);
    T(Main_InitFailureExitsWithError);
    T(Main_NominalIdleRunExitsCleanly);
    T(Main_ReceiveErrorExitsWithError);
    T(Validate_FlightTableAccepted);
    T(Validate_ZeroListenPortRejected);
    T(Validate_ZeroDestPortRejected);
    T(Validate_EmptyHostRejected);
    T(Validate_UnterminatedHostRejectedAndMaxLengthAccepted);
    T(Validate_PortLimitsAccepted);
    T(Main_ThrusterCmdForwardedToSimulation);
    T(Main_WrongLengthThrusterCmdCountedNotSent);
    T(Cmd_NoopReportsVersion);
    T(Cmd_ResetCountersClearsCountersAndFilters);
    T(Cmd_InvalidFunctionCodeRejected);
    T(Cmd_WrongLengthRejected);
    T(Main_UnknownMessageIgnored);
    T(Hk_ManagesTableAndPublishesCountersAndLastRx);
    T(Hk_EveryRequestPublishes);
}
