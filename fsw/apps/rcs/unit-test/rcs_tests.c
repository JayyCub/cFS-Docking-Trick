/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Unit tests for rcs.c, driven through RCS_Init and RCS_Main with the real
 * allocator (rcs_alloc.c) behind it, so an ACT_REQ is followed all the way to
 * the THRUSTER_CMD that would be published.
 *
 * How the loop is driven: the scripted pipe (RCS_UT_Queue*) feeds
 * CFE_SB_ReceiveBuffer; CFE_ES_RunLoop returns true until the script is used
 * up. The README behaviour each test checks is named in the comment above it.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rcs_test_utils.h"

static const float Zero3[3] = {0.0f, 0.0f, 0.0f};

static uint16 NoArgsCmdSize(void)
{
    return (uint16)sizeof(RCS_NoArgsCmd_t);
}

static const SIM_IO_ThrusterCmdMsg_t *OnlyCmd(void)
{
    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_THRUSTER_CMD), 1);
    return &RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 0)->Cmd;
}

static bool AllClosed(const SIM_IO_ThrusterCmdMsg_t *Cmd)
{
    uint32 i;
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        if (Cmd->Cmd.OnTime_s[i] != 0.0f)
            return false;
    return true;
}

/* ============================================================== init */

/* README Interfaces/Table/Events: init registers filters, makes the pipe, subscribes the four inputs,
 * registers and loads the thruster table with the validation callback, and reports success */
void Test_Init_Success(void)
{
    UtAssert_INT32_EQ(RCS_Init(), CFE_SUCCESS);

    UtAssert_UINT32_EQ(RCS_Data.RunStatus, CFE_ES_RunStatus_APP_RUN);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_INIT_INF_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_NumEvents, 1);

    /* EVS: the two repeatable error events are binary-filtered, first 8 sent (README Events) */
    UtAssert_UINT32_EQ(RCS_UT_Init.NumFilters, 2);
    UtAssert_UINT32_EQ(RCS_UT_Init.FilterScheme, CFE_EVS_EventFilter_BINARY);
    UtAssert_UINT32_EQ(RCS_UT_Init.Filters[0].EventID, RCS_TBL_ERR_EID);
    UtAssert_UINT32_EQ(RCS_UT_Init.Filters[0].Mask, CFE_EVS_FIRST_8_STOP);
    UtAssert_UINT32_EQ(RCS_UT_Init.Filters[1].EventID, RCS_REQ_ERR_EID);
    UtAssert_UINT32_EQ(RCS_UT_Init.Filters[1].Mask, CFE_EVS_FIRST_8_STOP);

    /* Outgoing messages are initialised with the HK and THRUSTER_CMD message IDs */
    UtAssert_UINT32_EQ(RCS_UT_Init.NumInitMids, 2);
    UtAssert_UINT32_EQ(RCS_UT_Init.InitMids[0], RCS_HK_TLM_MID);
    UtAssert_UINT32_EQ(RCS_UT_Init.InitMids[1], SIM_IO_THRUSTER_CMD_MID);
    UtAssert_UINT32_EQ(RCS_UT_Init.InitMids[1], 0x0898);

    /* Pipe and subscriptions: ACT_REQ, SEND_HK, ground commands, SIM_STATE */
    UtAssert_StrCmp(RCS_UT_Init.PipeName, "RCS_PIPE", "pipe name");
    UtAssert_UINT32_EQ(RCS_UT_Init.PipeDepth, RCS_PIPE_DEPTH);
    UtAssert_UINT32_EQ(RCS_UT_Init.NumSubs, 4);
    UtAssert_UINT32_EQ(RCS_UT_Init.SubscribedMids[0], 0x08A2);
    UtAssert_UINT32_EQ(RCS_UT_Init.SubscribedMids[1], 0x18A2);
    UtAssert_UINT32_EQ(RCS_UT_Init.SubscribedMids[2], 0x1899);
    UtAssert_UINT32_EQ(RCS_UT_Init.SubscribedMids[3], SIM_IO_SIM_STATE_MID);

    /* Table: name, size, file, and the validation callback */
    UtAssert_StrCmp(RCS_UT_Init.TblName, "ThrTbl", "table name");
    UtAssert_UINT32_EQ(RCS_UT_Init.TblSize, sizeof(RCS_ThrTbl_t));
    UtAssert_StrCmp(RCS_UT_Init.TblFile, "/cf/rcs_thr_tbl.tbl", "table file");
    UtAssert_True(RCS_UT_Init.TblValidator == RCS_ValidateThrTbl, "table validation callback is RCS_ValidateThrTbl");
}

/* README Table: the callback the app gives the table service accepts the flight table and rejects a bad one */
/* Verifies: FSW-RCS-005, FSW-GEN-004 */
void Test_Init_TableValidationCallbackWorks(void)
{
    UtAssert_INT32_EQ(RCS_Init(), CFE_SUCCESS);
    UtAssert_INT32_EQ(RCS_UT_Init.TblValidator(&RCS_UT_FlightTbl), CFE_SUCCESS);

    RCS_UT_Tbl.Thruster[5].Dir[2] = 3.0f;
    UtAssert_INT32_EQ(RCS_UT_Init.TblValidator(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 1);
}

/* Init failure: event services refuse registration; reported to the system log, nothing else is set up */
void Test_Init_EvsRegisterFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_EVS_Register), 1, -1);

    UtAssert_INT32_EQ(RCS_Init(), -1);
    UtAssert_STUB_COUNT(CFE_ES_WriteToSysLog, 1);
    UtAssert_STUB_COUNT(CFE_SB_CreatePipe, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_INIT_INF_EID), 0);
}

/* Init failure: pipe cannot be created */
void Test_Init_CreatePipeFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_SB_CreatePipe), 1, CFE_SB_BAD_ARGUMENT);

    UtAssert_INT32_EQ(RCS_Init(), CFE_SB_BAD_ARGUMENT);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_PIPE_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_SB_Subscribe, 0);
    UtAssert_STUB_COUNT(CFE_TBL_Register, 0);
}

/* Init failure: each of the four subscriptions can fail, and stops init there */
void Test_Init_EachSubscribeFailureStopsInit(void)
{
    int call;

    for (call = 1; call <= 4; call++)
    {
        RCS_UT_Setup();
        UT_SetDeferredRetcode(UT_KEY(CFE_SB_Subscribe), call, CFE_SB_MAX_MSGS_MET);

        UtAssert_INT32_EQ(RCS_Init(), CFE_SB_MAX_MSGS_MET);
        UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_PIPE_ERR_EID), 1);
        UtAssert_STUB_COUNT(CFE_SB_Subscribe, call);
        UtAssert_STUB_COUNT(CFE_TBL_Register, 0);
    }
}

/* Init failure: thruster table cannot be registered */
void Test_Init_TableRegisterFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_Register), 1, CFE_TBL_ERR_INVALID_NAME);

    UtAssert_INT32_EQ(RCS_Init(), CFE_TBL_ERR_INVALID_NAME);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_ERR_EID), 1);
    UtAssert_STUB_COUNT(CFE_TBL_Load, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_INIT_INF_EID), 0);
}

/* Init failure: thruster table file cannot be loaded (or fails validation on load) */
/* Verifies: FSW-GEN-004 */
void Test_Init_TableLoadFails(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_TBL_Load), 1, RCS_TBL_VALIDATE_ERR);

    UtAssert_INT32_EQ(RCS_Init(), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_INIT_INF_EID), 0);
}

/* Main: a failed init ends the app with an error status without entering the loop */
void Test_Main_InitFailureExitsWithError(void)
{
    UT_SetDeferredRetcode(UT_KEY(CFE_SB_CreatePipe), 1, CFE_SB_BAD_ARGUMENT);

    RCS_Main();

    UtAssert_UINT32_EQ(RCS_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(RCS_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_STUB_COUNT(CFE_SB_ReceiveBuffer, 0);
    UtAssert_STUB_COUNT(CFE_ES_ExitApp, 1);
}

/* Main: an idle run initialises and exits normally */
void Test_Main_NominalIdleRunExitsCleanly(void)
{
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_INIT_INF_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_ExitStatus, CFE_ES_RunStatus_APP_RUN);
    UtAssert_UINT32_EQ(RCS_UT_NumPubs, 0);
}

/* A software-bus receive error is reported and ends the app */
void Test_Main_ReceiveErrorExitsWithError(void)
{
    RCS_UT_QueueRecvError(CFE_SB_PIPE_RD_ERR);

    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_PIPE_ERR_EID), 1);
    UtAssert_UINT32_EQ(RCS_Data.RunStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_UINT32_EQ(RCS_UT_ExitStatus, CFE_ES_RunStatus_APP_ERROR);
    UtAssert_STUB_COUNT(CFE_SB_ReceiveBuffer, 1);
}

/* =============================================================== ACT_REQ */

/* README intro/Allocation/Interfaces: one ACT_REQ gives exactly one THRUSTER_CMD that echoes Seq, GncPhase and MechCmd,
 * with on-times in [0, MaxOnTime_s], deliverable by the table, and the achieved impulse reported */
/* Verifies: FSW-RCS-004, FSW-RCS-001 */
void Test_ActReq_PublishesOneThrusterCmdEchoingSeq(void)
{
    const float                    Lin[3] = {0.0f, 0.0f, 100.0f};
    const float                    Ang[3] = {0.0f, 0.0f, 0.0f};
    const SIM_IO_ThrusterCmdMsg_t *Cmd;
    double                         F[3], T[3];
    uint32                         i;

    RCS_UT_QueueActReq(4242, 3, Lin, Ang);
    RCS_Main();

    Cmd = OnlyCmd();
    UtAssert_UINT32_EQ(Cmd->Seq, 4242);
    UtAssert_UINT32_EQ(Cmd->Cmd.NumThrusters, SIMLINK_NUM_THRUSTERS);
    UtAssert_INT32_EQ(Cmd->Cmd.GncPhase, 3);
    UtAssert_UINT32_EQ(Cmd->Cmd.MechCmd, 0xA5000001u + 4242);
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
    {
        UtAssert_True(isfinite(Cmd->Cmd.OnTime_s[i]) && Cmd->Cmd.OnTime_s[i] >= 0.0f &&
                          Cmd->Cmd.OnTime_s[i] <= RCS_UT_FlightTbl.MaxOnTime_s,
                      "on-time %u = %g within [0, MaxOnTime]", (unsigned)i, (double)Cmd->Cmd.OnTime_s[i]);
    }
    UtAssert_True(Cmd->Cmd.OnTime_s[0] == 0.0f && Cmd->Cmd.OnTime_s[3] == 0.0f, "disabled thrusters closed");

    RCS_UT_Achieved(&RCS_UT_FlightTbl, Cmd->Cmd.OnTime_s, F, T);
    UtAssert_DoubleCmpAbs(F[2], 100.0, 2.0, "force +Z delivered");
    UtAssert_DoubleCmpAbs(T[1], 0.0, 2.0, "no stray torque");
    UtAssert_DoubleCmpAbs(Cmd->AchievedLinImpulse_Ns[2], F[2], 0.01, "achieved linear impulse reported");
    UtAssert_DoubleCmpAbs(Cmd->AchievedAngImpulse_Nms[1], T[1], 0.01, "achieved angular impulse reported");

    UtAssert_UINT32_EQ(RCS_Data.HkTlm.RequestCount, 1);
    UtAssert_STUB_COUNT(CFE_SB_TimeStampMsg, 1);
    UtAssert_STUB_COUNT(CFE_SB_TransmitMsg, 1);
    UtAssert_STUB_COUNT(CFE_ES_PerfLogAdd, 2); /* entry and exit markers around the solve */
    UtAssert_STUB_COUNT(CFE_TBL_GetAddress, 1);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 1); /* the table is held only for the solve */
}

/* README Interfaces: every request in a stream is answered, in order, each echoing its own Seq */
/* Verifies: FSW-RCS-004 */
void Test_ActReq_EachRequestAnsweredInOrder(void)
{
    const float Lin[3]  = {10.0f, 0.0f, 0.0f};
    uint32      Seqs[4] = {7, 8, 100, 4000000000u};
    uint32      i;

    for (i = 0; i < 4; i++)
        RCS_UT_QueueActReq(Seqs[i], (int32)i, Lin, Zero3);
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_THRUSTER_CMD), 4);
    for (i = 0; i < 4; i++)
    {
        const RCS_UT_Pub_t *P = RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, i);
        UtAssert_UINT32_EQ(P->Cmd.Seq, Seqs[i]);
        UtAssert_INT32_EQ(P->Cmd.Cmd.GncPhase, (int32)i);
    }
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.RequestCount, 4);
}

/* README Allocation: a zero request is answered with all valves closed, and a coast clears the previous cycle's thrusters */
/* Verifies: FSW-RCS-004 */
void Test_ActReq_ZeroRequestAllValvesClosed(void)
{
    const float Lin[3] = {0.0f, 0.0f, 30.0f};

    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueActReq(2, 0, Zero3, Zero3);
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_THRUSTER_CMD), 2);
    UtAssert_True(!AllClosed(&RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 0)->Cmd), "first cycle fires");
    UtAssert_True(AllClosed(&RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 1)->Cmd), "coast cycle: all closed");
    UtAssert_UINT32_EQ(RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 1)->Cmd.Seq, 2);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.LastFiredMask, 0);
    UtAssert_True(RCS_Data.HkTlm.LastMaxOnTime_s == 0.0f, "no pulse in the last cycle");
}

/* README PWM/HK: a request too big for the cycle is scaled; the pulse is capped at MaxOnTime_s and SaturatedCount counts it */
/* Verifies: FSW-RCS-002 */
void Test_ActReq_SaturatedRequestCounted(void)
{
    const float                    Lin[3] = {1.0e5f, 0.0f, 0.0f};
    const SIM_IO_ThrusterCmdMsg_t *Cmd;
    float                          Max = 0.0f;
    uint32                         i;

    RCS_UT_QueueActReq(9, 0, Lin, Zero3);
    RCS_Main();

    Cmd = OnlyCmd();
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        if (Cmd->Cmd.OnTime_s[i] > Max)
            Max = Cmd->Cmd.OnTime_s[i];
    UtAssert_DoubleCmpAbs(Max, RCS_UT_FlightTbl.MaxOnTime_s, 1.0e-6, "longest pulse is the cycle limit");
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.SaturatedCount, 1);
    UtAssert_DoubleCmpAbs(RCS_Data.HkTlm.LastMaxOnTime_s, Max, 1.0e-9, "HK LastMaxOnTime_s");
}

/* README PWM/HK: pulses below half the minimum impulse bit are dropped and counted; the command carries no pulse */
/* Verifies: FSW-RCS-003 */
void Test_ActReq_SubMinimumImpulseDroppedAndCounted(void)
{
    const float Lin[3] = {0.0f, 0.0f, 1.0f};

    RCS_UT_QueueActReq(5, 0, Lin, Zero3);
    RCS_Main();

    UtAssert_True(AllClosed(OnlyCmd()), "all valves closed");
    UtAssert_True(RCS_Data.HkTlm.MinImpulseDrops > 0, "MinImpulseDrops = %u", (unsigned)RCS_Data.HkTlm.MinImpulseDrops);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.MinImpulseRounds, 0);
    UtAssert_DoubleCmpAbs(RCS_Data.HkTlm.LastResidualNorm, 1.0, 1.0e-3, "residual is the whole request");
    UtAssert_True(OnlyCmd()->AchievedLinImpulse_Ns[2] == 0.0f, "achieved impulse reported as zero");
}

/* README PWM/HK: pulses of at least half the minimum are rounded up to it and counted */
/* Verifies: FSW-RCS-003 */
void Test_ActReq_RoundedUpPulseCounted(void)
{
    const float                    Lin[3] = {0.0f, 0.0f, 20.0f};
    const SIM_IO_ThrusterCmdMsg_t *Cmd;
    uint32                         i, Fired = 0;

    RCS_UT_QueueActReq(6, 0, Lin, Zero3);
    RCS_Main();

    Cmd = OnlyCmd();
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        if (Cmd->Cmd.OnTime_s[i] > 0.0f)
        {
            Fired++;
            UtAssert_DoubleCmpAbs(Cmd->Cmd.OnTime_s[i], RCS_UT_FlightTbl.MinOnTime_s, 1.0e-6, "pulse at the minimum");
        }
    UtAssert_True(Fired > 0, "some thrusters fire");
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.MinImpulseRounds, Fired);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.MinImpulseDrops, 0);
}

/* README HK: last-solve fields (fired mask) describe the last request */
void Test_ActReq_HkLastSolveFieldsFollowLastRequest(void)
{
    const float                    Lin[3] = {0.0f, 0.0f, 30.0f};
    const SIM_IO_ThrusterCmdMsg_t *Cmd;
    uint16                         Mask = 0;
    uint32                         i;

    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_Main();

    Cmd = OnlyCmd();
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        if (Cmd->Cmd.OnTime_s[i] > 0.0f)
            Mask |= (uint16)(1u << i);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.LastFiredMask, Mask);
    UtAssert_True(Mask != 0, "mask non-zero");
}

/* README intro: if the thruster table cannot be read RCS still answers, every valve closed, so the lock-step runs */
void Test_ActReq_NoTableStillAnswersAllClosed(void)
{
    const float                    Lin[3] = {0.0f, 0.0f, 30.0f};
    const SIM_IO_ThrusterCmdMsg_t *Cmd;

    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), CFE_TBL_ERR_UNREGISTERED);
    RCS_UT_QueueActReq(77, 2, Lin, Zero3);
    RCS_Main();

    Cmd = OnlyCmd();
    UtAssert_UINT32_EQ(Cmd->Seq, 77);
    UtAssert_INT32_EQ(Cmd->Cmd.GncPhase, 2);
    UtAssert_UINT32_EQ(Cmd->Cmd.MechCmd, 0xA5000001u + 77);
    UtAssert_UINT32_EQ(Cmd->Cmd.NumThrusters, SIMLINK_NUM_THRUSTERS);
    UtAssert_True(AllClosed(Cmd), "all valves closed");
    UtAssert_True(Cmd->AchievedLinImpulse_Ns[2] == 0.0f, "no impulse claimed");
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.RequestCount, 1);
    UtAssert_STUB_COUNT(CFE_ES_PerfLogAdd, 0);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 0); /* nothing was acquired */
}

/* README Table: a pending table update (GetAddress reports INFO_UPDATED) is not an error: the solve runs */
void Test_ActReq_TableUpdatedStatusIsNotAnError(void)
{
    const float Lin[3] = {0.0f, 0.0f, 30.0f};

    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), CFE_TBL_INFO_UPDATED);
    RCS_UT_QueueActReq(3, 0, Lin, Zero3);
    RCS_Main();

    UtAssert_True(!AllClosed(OnlyCmd()), "solution produced");
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_ERR_EID), 0);
    UtAssert_STUB_COUNT(CFE_TBL_ReleaseAddress, 1);
}

/* README Table: a table load with a thruster cleared changes what RCS commands (the table is read every solve) */
/* Verifies: FSW-RCS-001 */
void Test_ActReq_DisabledThrusterInTableNotCommanded(void)
{
    const float Lin[3] = {0.0f, 0.0f, 30.0f};

    RCS_UT_Tbl.Thruster[5].Enabled = 0;
    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_Main();

    UtAssert_True(OnlyCmd()->Cmd.OnTime_s[5] == 0.0f, "T05 never fires after the table clears it");
}

/* A wrong-length ACT_REQ is rejected with an event; no THRUSTER_CMD is produced and nothing is counted as processed */
void Test_ActReq_WrongLengthRejected(void)
{
    RCS_UT_QueueActReqSized(sizeof(RCS_ActReqMsg_t) - 4);
    RCS_UT_QueueActReqSized(sizeof(RCS_ActReqMsg_t) + 4);
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_REQ_ERR_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_NumPubs, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.RequestCount, 0);
    UtAssert_STUB_COUNT(CFE_TBL_GetAddress, 0);
}

/* ========================================================== propellant */

/* Queue Cycles requests for Pz N s, Seq counting up from First, then an HK request */
static void QueueBurn(uint32 First, uint32 Cycles, float Pz)
{
    const float Lin[3] = {0.0f, 0.0f, Pz};
    uint32      i;

    for (i = 0; i < Cycles; i++)
        RCS_UT_QueueActReq(First + i, 0, Lin, Zero3);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
}

static const RCS_HkTlm_t *NthHk(uint32 N)
{
    return &RCS_UT_NthPub(RCS_UT_PUB_HK, N)->Hk;
}

/* The estimate is on-time x rated thrust / (Isp g0), summed over the thrusters */
/* Verifies: FSW-RCS-006 */
void Test_Prop_EstimateFollowsOnTimes(void)
{
    const float Lin[3] = {0.0f, 0.0f, 100.0f};
    double      On     = 0.0;
    uint32      i;

    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueActReq(2, 0, Zero3, Zero3);
    RCS_Main();
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        On += RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 0)->Cmd.Cmd.OnTime_s[i];
    UtAssert_True(On > 0.0, "the first request fires");
    UtAssert_DoubleCmpAbs(RCS_Data.HkTlm.PropUsed_kg, On * 400.0 / (300.0 * 9.80665), 1.0e-6, "kg used");
    UtAssert_DoubleCmpAbs(RCS_Data.HkTlm.PropWindow_kg, RCS_Data.HkTlm.PropUsed_kg, 1.0e-6, "kg in the window");
}

/* Sustained use over the limit raises one ERROR event; it clears once, below 80 %, when the use stops.
 * The total keeps counting, and a restarted simulation (Seq goes back) starts from zero. */
/* Verifies: FSW-RCS-006 */
void Test_Prop_AlertRaisedOnceAndCleared(void)
{
    QueueBurn(1, 100, 1.0e5f); /* flat out */
    QueueBurn(101, 200, 0.0f); /* the burn is still inside the window */
    QueueBurn(301, 100, 0.0f);
    QueueBurn(1, 1, 0.0f);
    RCS_Main();

    UtAssert_UINT32_EQ(NthHk(0)->PropAlert, 1);
    UtAssert_True(NthHk(0)->PropWindow_kg > RCS_UT_FlightTbl.PropWindowLimit_kg, "%.2f kg in the window",
                  (double)NthHk(0)->PropWindow_kg);
    UtAssert_UINT32_EQ(NthHk(1)->PropAlert, 1);
    UtAssert_UINT32_EQ(NthHk(2)->PropAlert, 0);
    UtAssert_DoubleCmpAbs(NthHk(2)->PropWindow_kg, 0.0, 1.0e-6, "window empty");
    UtAssert_DoubleCmpAbs(NthHk(2)->PropUsed_kg, NthHk(0)->PropUsed_kg, 1.0e-6, "total kept");
    UtAssert_True(NthHk(3)->PropUsed_kg == 0.0f, "new flight: full tanks");

    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_PROP_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_FindEvent(RCS_PROP_EID)->EventType, CFE_EVS_EventType_ERROR);
}

/* A steady use near the healthy peak (0.106 kg/s, 6.4 kg in the window) does not alert */
/* Verifies: FSW-RCS-006 */
void Test_Prop_HealthyUseDoesNotAlert(void)
{
    QueueBurn(1, 600, 52.0f);
    RCS_Main();

    UtAssert_True(NthHk(0)->PropWindow_kg > 5.5f && NthHk(0)->PropWindow_kg < 8.0f, "window %.2f kg",
                  (double)NthHk(0)->PropWindow_kg);
    UtAssert_UINT32_EQ(NthHk(0)->PropAlert, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_PROP_EID), 0);
}

/* ============================================================ commands */

/* README Commands: NOOP counts, reports the app version in an event */
/* Verifies: FSW-GEN-005 */
void Test_Cmd_NoopReportsVersion(void)
{
    char                  Expected[64];
    const RCS_UT_Event_t *E;

    RCS_UT_QueueCmd(RCS_NOOP_CC, NoArgsCmdSize());
    RCS_Main();

    snprintf(Expected, sizeof(Expected), "RCS: NOOP (ver %d.%d.%d)", RCS_MAJOR_VERSION, RCS_MINOR_VERSION,
             RCS_REVISION);
    E = RCS_UT_FindEvent(RCS_NOOP_INF_EID);
    UtAssert_True(E != NULL, "NOOP event sent");
    if (E != NULL)
    {
        UtAssert_StrCmp(E->Text, Expected, "NOOP event text carries the version");
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_INFORMATION);
    }
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
}

/* README Commands: RESET_COUNTERS zeroes the command and request counters and re-arms the EVS filters */
void Test_Cmd_ResetCountersClearsCountersAndFilters(void)
{
    const float Lin[3] = {0.0f, 0.0f, 1.0f}; /* sub-minimum: bumps Drops */

    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueCmd(RCS_NOOP_CC, NoArgsCmdSize());
    RCS_UT_QueueCmd(99, NoArgsCmdSize()); /* error counter */
    RCS_UT_QueueCmd(RCS_RESET_COUNTERS_CC, NoArgsCmdSize());
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.RequestCount, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.SaturatedCount, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.MinImpulseDrops, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.MinImpulseRounds, 0);
    UtAssert_STUB_COUNT(CFE_EVS_ResetAllFilters, 1);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_RESET_INF_EID), 1);
}

/* README Commands: an unknown function code is counted as a command error with an event, and is not executed */
void Test_Cmd_InvalidFunctionCodeRejected(void)
{
    const RCS_UT_Event_t *E;

    RCS_UT_QueueCmd(4, NoArgsCmdSize());
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 0);
    E = RCS_UT_FindEvent(RCS_CMD_ERR_EID);
    UtAssert_True(E != NULL, "error event sent");
    if (E != NULL)
    {
        UtAssert_StrCmp(E->Text, "RCS: invalid command code 4", "event names the code");
        UtAssert_UINT32_EQ(E->EventType, CFE_EVS_EventType_ERROR);
    }
}

/* README Commands: a thruster out of use is not fired, the request is still met; back in use it fires again */
/* Verifies: FSW-RCS-007 */
void Test_Cmd_ThrusterUseChangesAllocation(void)
{
    const float                    Lin[3] = {0.0f, 0.0f, 100.0f};
    const SIM_IO_ThrusterCmdMsg_t *C;
    double                         F[3], Tq[3];

    RCS_UT_QueueThrusterUse(5, 0);
    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueThrusterUse(5, 1);
    RCS_UT_QueueActReq(2, 0, Lin, Zero3);
    RCS_Main();

    C = &RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 0)->Cmd;
    UtAssert_True(C->Cmd.OnTime_s[5] == 0.0f, "T05 out of use");
    RCS_UT_Achieved(&RCS_UT_FlightTbl, C->Cmd.OnTime_s, F, Tq);
    UtAssert_DoubleCmpAbs(F[2], 100.0, 5.0, "push still delivered");
    UtAssert_UINT32_EQ(NthHk(0)->OutOfUseMask, 1u << 5);
    UtAssert_True(RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, 1)->Cmd.Cmd.OnTime_s[5] > 0.0f, "T05 fires again");
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 2);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_USE_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_Tbl.Thruster[5].Enabled, 1); /* the table itself is untouched (CS checks it) */
}

/* README Commands: every single thruster and every pair: refused exactly when the rest cannot control the vehicle.
 * The 12 pairs come from an independent linear-programming solve of the same geometry. */
/* Verifies: FSW-RCS-007 */
void Test_Cmd_ThrusterUseRefusedWithoutControl(void)
{
    static const uint8 Bad[12][2] = {{4, 5},   {4, 7},   {5, 6},  {6, 7},  {8, 13}, {9, 12},
                                     {10, 15}, {11, 14}, {4, 13}, {5, 12}, {6, 15}, {7, 14}};
    uint8              a, b;
    uint32             i;

    for (a = 4; a < 16; a++)
    {
        for (b = (uint8)(a + 1); b < 16; b++)
        {
            bool Refused = false;
            for (i = 0; i < 12; i++)
                Refused |= (Bad[i][0] == a && Bad[i][1] == b);

            RCS_UT_Setup();
            RCS_UT_QueueThrusterUse(a, 0);
            RCS_UT_QueueThrusterUse(b, 0);
            RCS_Main();
            UtAssert_True(RCS_Data.HkTlm.CmdErrCount == (Refused ? 1u : 0u) &&
                              RCS_Data.HkTlm.OutOfUseMask == (Refused ? 1u << a : (1u << a | 1u << b)),
                          "T%02u then T%02u out of use: %s", a, b, Refused ? "second one refused" : "accepted");
        }
    }
}

/* README Commands: bad arguments, a thruster the table disables, and no table are refused */
/* Verifies: FSW-RCS-007 */
void Test_Cmd_ThrusterUseBadRequests(void)
{
    RCS_UT_QueueThrusterUse(16, 0);
    RCS_UT_QueueThrusterUse(4, 2);
    RCS_UT_QueueThrusterUse(0, 0); /* T00: disabled in the table */
    RCS_UT_QueueCmd(RCS_SET_THRUSTER_USE_CC, NoArgsCmdSize());
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 4);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_FindEvent(RCS_THR_USE_EID)->EventType, CFE_EVS_EventType_ERROR);

    RCS_UT_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), CFE_TBL_ERR_UNREGISTERED);
    RCS_UT_QueueThrusterUse(4, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
}

/* A restarted simulation is a new flight: every thruster is back in use */
/* Verifies: FSW-RCS-007 */
void Test_Cmd_ThrusterUseClearedByNewFlight(void)
{
    RCS_UT_QueueActReq(50, 0, Zero3, Zero3);
    RCS_UT_QueueThrusterUse(8, 0);
    RCS_UT_QueueActReq(51, 0, Zero3, Zero3);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueActReq(1, 0, Zero3, Zero3);
    RCS_Main();
    UtAssert_UINT32_EQ(NthHk(0)->OutOfUseMask, 1u << 8);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_USE_EID), 2);
}

/* ================================================ weak-thruster monitor */

/* A push every cycle with the IMU's answer after it. Thruster Weak (if any) delivers nothing, and Jammed
 * (if any) fires all the time. */
static int Jammed = -1;

static void QueueFlight(uint32 FirstSeq, uint32 Cycles, int Weak, uint32 Valid, uint32 Mech)
{
    const float       Lin[3] = {0.0f, 0.0f, 100.0f};
    double            Share[RCS_MAX_THRUSTERS];
    float             dv[3], dw[3], Rate[3] = {0.0f, 0.0f, 0.0f};
    RCS_AllocResult_t Res;
    uint32            k;
    int               i;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        Share[i] = (i == Weak) ? 0.0 : 1.0;
    RCS_Allocate(&RCS_UT_FlightTbl, Lin, Zero3, &Res);
    if (Jammed >= 0)
        Res.OnTime_s[Jammed] = 0.2f;
    RCS_UT_Imu(&RCS_UT_FlightTbl, Res.OnTime_s, Share, dv, dw);
    RCS_UT_QueueSimState(FirstSeq, Valid, Mech, Zero3, Rate);
    for (k = 0; k < Cycles; k++)
    {
        RCS_UT_QueueActReq(FirstSeq + k, 2, Lin, Zero3);
        for (i = 0; i < 3; i++)
            Rate[i] += dw[i];
        RCS_UT_QueueSimState(FirstSeq + k + 1, Valid, Mech, dv, Rate);
    }
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
}

/* README Weak thrusters: a dead one is reported once, by event and in HK, and nothing else happens to it */
/* Verifies: FSW-RCS-008 */
void Test_Weak_ReportedOnceAndLeftInUse(void)
{
    QueueFlight(1, 60, 5, SIMLINK_SENSOR_IMU, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 1u << 5);
    UtAssert_UINT32_LT(NthHk(0)->Thrust_pct[5], 20);
    UtAssert_UINT32_EQ(NthHk(0)->Thrust_pct[8], 100);
    UtAssert_UINT32_EQ(NthHk(0)->OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_WEAK_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_FindEvent(RCS_THR_WEAK_EID)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(RCS_UT_FindEvent(RCS_THR_WEAK_EID)->Text, "T05") != NULL, "the event names T05");
}

/* README Weak and stuck-open thrusters: one stuck open is reported once, and no thruster is called weak */
/* Verifies: FSW-RCS-009 */
void Test_StuckOpen_ReportedOnce(void)
{
    Jammed = 8;
    QueueFlight(1, 40, -1, SIMLINK_SENSOR_IMU, 0);
    Jammed = -1;
    RCS_Main();
    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 0);
    UtAssert_UINT32_EQ(NthHk(0)->OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_OPEN_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_FindEvent(RCS_THR_OPEN_EID)->EventType, CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(RCS_UT_FindEvent(RCS_THR_OPEN_EID)->Text, "T08") != NULL, "the event names T08");
}

/* README Weak thrusters: a healthy flight reports nothing */
void Test_Weak_HealthyFlightQuiet(void)
{
    QueueFlight(1, 60, -1, SIMLINK_SENSOR_IMU, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 0);
    UtAssert_UINT32_EQ(NthHk(0)->Thrust_pct[5], 100);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_WEAK_EID), 0);
}

/* README Weak thrusters: without an IMU, in contact, or with no table the monitor rests; so it does when a cycle is
 * missing and the readings do not belong to the last command */
void Test_Weak_RestsWithoutMatchingReadings(void)
{
    uint32 k;

    QueueFlight(1, 60, 5, 0, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.Health.Suspect, 0);

    RCS_UT_Setup();
    QueueFlight(1, 60, 5, SIMLINK_SENSOR_IMU, SIMLINK_MECH_RING_CONTACT);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.Health.Suspect, 0);

    RCS_UT_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), CFE_TBL_ERR_UNREGISTERED);
    QueueFlight(1, 60, 5, SIMLINK_SENSOR_IMU, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.Health.Suspect, 0);

    RCS_UT_Setup();
    for (k = 0; k < 60; k++) /* every second frame lost */
    {
        RCS_UT_QueueSimState(2 * k + 1, SIMLINK_SENSOR_IMU, 0, Zero3, Zero3);
        RCS_UT_QueueActReq(2 * k + 1, 2, (const float[3]) {0.0f, 0.0f, 100.0f}, Zero3);
    }
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.Health.Suspect, 0);
}

/* A restarted simulation starts the monitor afresh. A SIM_STATE that overtakes a late request is no restart. */
void Test_Weak_NewFlightStartsAfresh(void)
{
    QueueFlight(100, 60, 5, SIMLINK_SENSOR_IMU, 0);
    RCS_UT_QueueActReq(1, 0, Zero3, Zero3);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 1u << 5);
    UtAssert_UINT32_EQ(NthHk(1)->WeakMask, 0);
    UtAssert_UINT32_EQ(NthHk(1)->Thrust_pct[5], 100);

    RCS_UT_Setup();
    RCS_UT_QueueThrusterUse(8, 0);
    RCS_UT_QueueActReq(10, 0, Zero3, Zero3);
    RCS_UT_QueueSimState(12, SIMLINK_SENSOR_IMU, 0, Zero3, Zero3);
    RCS_UT_QueueActReq(11, 0, Zero3, Zero3);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 1u << 8);
}

/* ===================================================== isolation valves */

static float  PlantRate[3];
static uint32 PlantLate; /* cycles with a thruster named open whose valve THRUSTER_CMD did not yet close */

/* The vehicle of the closed loop: it feels what RCS commanded for the cycle. Jammed fires all through it
 * unless its isolation valve is told to close. */
static void Plant(SIM_IO_SimStateMsg_t *Msg)
{
    double Share[RCS_MAX_THRUSTERS];
    float  On[RCS_MAX_THRUSTERS], dv[3], dw[3];
    int    i;

    if (!(Msg->State.SensorValid & SIMLINK_SENSOR_IMU))
    {
        memset(PlantRate, 0, sizeof(PlantRate));
        return;
    }
    if (RCS_Data.ThrCmdMsg.Seq == 0 || RCS_Data.ThrCmdMsg.Seq + 1 != Msg->Seq)
        return; /* no command for this cycle */
    if (RCS_Data.Health.Open & ~RCS_Data.ThrCmdMsg.Cmd.IsolMask)
        PlantLate++;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        Share[i] = 1.0;
        On[i]    = RCS_Data.ThrCmdMsg.Cmd.OnTime_s[i];
    }
    if (Jammed >= 0 && !(RCS_Data.ThrCmdMsg.Cmd.IsolMask & (1u << Jammed)))
        On[Jammed] = 0.2f;
    RCS_UT_Imu(&RCS_UT_FlightTbl, On, Share, dv, dw);
    for (i = 0; i < 3; i++)
        PlantRate[i] += dw[i];
    memcpy(Msg->State.DeltaV_B, dv, sizeof(Msg->State.DeltaV_B));
    memcpy(Msg->State.GyroRate_B, PlantRate, sizeof(Msg->State.GyroRate_B));
}

/* Queue Cycles closed-loop cycles of a +Z push, Seq counting up from First */
static void QueueLoop(uint32 First, uint32 Cycles)
{
    const float Lin[3] = {0.0f, 0.0f, 100.0f};
    uint32      k;

    RCS_UT_Plant = Plant;
    if (First == 1)
    {
        memset(PlantRate, 0, sizeof(PlantRate));
        PlantLate = 0;
        RCS_UT_QueueSimState(1, SIMLINK_SENSOR_IMU, 0, Zero3, Zero3);
    }
    for (k = 0; k < Cycles; k++)
    {
        RCS_UT_QueueActReq(First + k, 2, Lin, Zero3);
        RCS_UT_QueueSimState(First + k + 1, SIMLINK_SENSOR_IMU, 0, Zero3, Zero3);
    }
}

/* A request that is just what thruster T does in 0.1 s: a healthy allocation fires T for it */
static void QueueRequestFor(uint32 Seq, uint32 T)
{
    float  On[RCS_MAX_THRUSTERS] = {0.0f};
    float  Lin[3], Ang[3];
    double F[3], Tq[3];
    int    k;

    On[T] = 0.1f;
    RCS_UT_Achieved(&RCS_UT_FlightTbl, On, F, Tq);
    for (k = 0; k < 3; k++)
    {
        Lin[k] = (float)F[k];
        Ang[k] = (float)Tq[k];
    }
    RCS_UT_QueueActReq(Seq, 2, Lin, Ang);
}

static const SIM_IO_ThrusterCmdMsg_t *NthCmd(uint32 N)
{
    return &RCS_UT_NthPub(RCS_UT_PUB_THRUSTER_CMD, N)->Cmd;
}

static uint32 CountTyped(uint16 EventID, uint16 Type)
{
    uint32 i, n = 0;

    for (i = 0; i < RCS_UT_NumEvents; i++)
        if (RCS_UT_Events[i].EventID == EventID && RCS_UT_Events[i].EventType == Type)
            n++;
    return n;
}

/* README Stuck-open thrusters: its valve is closed in the cycle it is named, THRUSTER_CMD says so from then on,
 * it is never allocated to again, one event says so, and the open finding then clears */
/* Verifies: FSW-RCS-010 */
void Test_Isol_StuckOpenClosedAtOnce(void)
{
    uint32 k, FirstClosed = 0;

    QueueRequestFor(1000, 8); /* before anything is wrong this fires T08 */
    Jammed = 8;
    QueueLoop(1, 40);
    QueueRequestFor(41, 8);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();
    Jammed = -1;

    UtAssert_True(NthCmd(0)->Cmd.OnTime_s[8] > 0.0f, "the request fires T08 while it is healthy");
    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_THRUSTER_CMD), 42);
    UtAssert_UINT32_EQ(PlantLate, 0);
    for (k = 1; k < 42; k++)
    {
        if (NthCmd(k)->Cmd.IsolMask != 0 && FirstClosed == 0)
            FirstClosed = k;
        if (FirstClosed != 0)
        {
            UtAssert_UINT32_EQ(NthCmd(k)->Cmd.IsolMask, 1u << 8);
            UtAssert_True(NthCmd(k)->Cmd.OnTime_s[8] == 0.0f, "T08 not commanded once isolated (cycle %u)",
                          (unsigned)k);
        }
    }
    UtAssert_True(FirstClosed > 0 && FirstClosed < 16, "closed within 3 s: command %u", (unsigned)FirstClosed);
    UtAssert_UINT32_EQ(NthHk(0)->IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 0);
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 0);
    UtAssert_UINT32_EQ(NthHk(0)->OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_ISOL_EID), 1);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR), 1);
    UtAssert_True(strstr(RCS_UT_FindEvent(RCS_THR_ISOL_EID)->Text, "T08") != NULL, "the event names T08");
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_OPEN_EID, CFE_EVS_EventType_ERROR), 1);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_OPEN_EID, CFE_EVS_EventType_INFORMATION), 1);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_WEAK_EID), 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 0); /* nothing was commanded from the ground */
}

/* README Stuck-open thrusters: if it goes on firing with the valve told to close, that is said once, not every cycle */
/* Verifies: FSW-RCS-010 */
void Test_Isol_ValveThatDoesNotStopItSaidOnce(void)
{
    Jammed = 8;
    QueueFlight(1, 60, -1, SIMLINK_SENSOR_IMU, 0); /* the readings never change */
    Jammed = -1;
    RCS_Main();

    UtAssert_UINT32_EQ(NthHk(0)->IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->WeakMask, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_ISOL_EID), 1);
}

/* README Table: with AutoIsolate 0 a stuck-open thruster is only reported */
/* Verifies: FSW-RCS-010 */
void Test_Isol_AutoIsolateOffOnlyReports(void)
{
    uint32 k;

    RCS_UT_Tbl.AutoIsolate = 0;
    Jammed                 = 8;
    QueueLoop(1, 20);
    QueueRequestFor(21, 8);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();
    Jammed = -1;

    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->IsolMask, 0);
    for (k = 0; k < 21; k++)
        UtAssert_UINT32_EQ(NthCmd(k)->Cmd.IsolMask, 0);
    UtAssert_True(NthCmd(20)->Cmd.OnTime_s[8] > 0.0f, "T08 is still allocated to");
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_OPEN_EID), 1);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_ISOL_EID), 0);
}

/* README Commands: close and open by command: counted, reported, in HK and THRUSTER_CMD; a closed thruster is not
 * fired and fires again once open */
/* Verifies: FSW-RCS-010 */
void Test_Cmd_IsolationCloseAndOpen(void)
{
    RCS_UT_QueueIsolation(8, 1);
    QueueRequestFor(1, 8);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueIsolation(8, 0);
    QueueRequestFor(2, 8);
    RCS_Main();

    UtAssert_UINT32_EQ(NthCmd(0)->Cmd.IsolMask, 1u << 8);
    UtAssert_True(NthCmd(0)->Cmd.OnTime_s[8] == 0.0f, "T08 isolated");
    UtAssert_UINT32_EQ(NthHk(0)->IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(NthCmd(1)->Cmd.IsolMask, 0);
    UtAssert_True(NthCmd(1)->Cmd.OnTime_s[8] > 0.0f, "T08 fires again");
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 2);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_INFORMATION), 2);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_ISOL_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_Tbl.Thruster[8].Enabled, 1);
}

/* README Commands: closing is refused if the rest could not control the vehicle; opening is always accepted */
/* Verifies: FSW-RCS-010 */
void Test_Cmd_IsolationRefusedWithoutControl(void)
{
    RCS_UT_QueueIsolation(4, 1);
    RCS_UT_QueueIsolation(5, 1); /* {4, 5} leaves no control */
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 1u << 4);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR), 1);

    /* opening needs no table */
    RCS_UT_Setup();
    UT_SetDefaultReturnValue(UT_KEY(CFE_TBL_GetAddress), CFE_TBL_ERR_UNREGISTERED);
    RCS_UT_QueueIsolation(5, 0);
    RCS_UT_QueueIsolation(5, 1); /* closing cannot be checked without one */
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
}

/* README Commands: no such thruster, a setting other than 0 or 1, and a wrong length are refused */
/* Verifies: FSW-RCS-010 */
void Test_Cmd_IsolationBadRequests(void)
{
    RCS_UT_QueueIsolation(16, 1);
    RCS_UT_QueueIsolation(255, 0);
    RCS_UT_QueueIsolation(4, 2);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 3);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR), 3);

    RCS_UT_Setup();
    RCS_UT_QueueCmd(RCS_SET_ISOLATION_CC, NoArgsCmdSize());
    RCS_UT_QueueCmd(RCS_SET_ISOLATION_CC, sizeof(RCS_SetIsolationCmd_t) + 4);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 2);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_CMD_ERR_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_ISOL_EID), 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
}

/* README Commands: a thruster stuck open may be isolated even if the rest cannot then control the vehicle */
/* Verifies: FSW-RCS-010 */
void Test_Cmd_IsolationStuckOpenNotRefused(void)
{
    RCS_UT_Tbl.AutoIsolate = 0;
    RCS_UT_QueueIsolation(13, 1); /* {8, 13} leaves no control */
    Jammed = 8;
    QueueLoop(1, 20);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueIsolation(8, 1);
    RCS_Main();
    Jammed = -1;

    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 1u << 8);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, (1u << 8) | (1u << 13));
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 2);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
}

/* README Commands: thrusters out of use and isolated ones both count as gone, whichever command comes second */
/* Verifies: FSW-RCS-010, FSW-RCS-007 */
void Test_Cmd_IsolationAndOutOfUseCountTogether(void)
{
    const float Lin[3] = {0.0f, 0.0f, 100.0f};

    RCS_UT_QueueThrusterUse(4, 0);
    RCS_UT_QueueIsolation(5, 1);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 1u << 4);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);

    RCS_UT_Setup();
    RCS_UT_QueueIsolation(4, 1);
    RCS_UT_QueueThrusterUse(5, 0);
    RCS_Main();
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 1u << 4);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 1);

    /* Both accepted: neither is fired; back "in use" does not open the valve */
    RCS_UT_Setup();
    RCS_UT_QueueIsolation(8, 1);
    RCS_UT_QueueThrusterUse(5, 0);
    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueThrusterUse(8, 1);
    QueueRequestFor(2, 8);
    RCS_Main();
    UtAssert_True(NthCmd(0)->Cmd.OnTime_s[8] == 0.0f && NthCmd(0)->Cmd.OnTime_s[5] == 0.0f, "neither fires");
    UtAssert_UINT32_EQ(NthCmd(0)->Cmd.IsolMask, 1u << 8); /* out of use closes no valve */
    UtAssert_True(NthCmd(1)->Cmd.OnTime_s[8] == 0.0f, "T08 still isolated");
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
}

/* A restarted simulation is a new flight: every isolation valve is open again, said in one event */
/* Verifies: FSW-RCS-010 */
void Test_Cmd_IsolationClearedByNewFlight(void)
{
    uint32 Both;

    for (Both = 0; Both < 2; Both++)
    {
        RCS_UT_Setup();
        RCS_UT_QueueActReq(50, 0, Zero3, Zero3);
        RCS_UT_QueueIsolation(8, 1);
        if (Both)
            RCS_UT_QueueThrusterUse(5, 0);
        RCS_UT_QueueActReq(51, 0, Zero3, Zero3);
        RCS_UT_QueueActReq(1, 0, Zero3, Zero3);
        RCS_Main();
        UtAssert_UINT32_EQ(NthCmd(1)->Cmd.IsolMask, 1u << 8);
        UtAssert_UINT32_EQ(NthCmd(2)->Cmd.IsolMask, 0);
        UtAssert_UINT32_EQ(RCS_Data.HkTlm.IsolMask, 0);
        UtAssert_UINT32_EQ(RCS_Data.HkTlm.OutOfUseMask, 0);
        UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_THR_USE_EID), 1 + Both); /* the command's, and one restart */
    }
}

/* README Stuck-open thrusters: the ground opens the valve of one still stuck: found again, closed again */
/* Verifies: FSW-RCS-010, FSW-RCS-009 */
void Test_Isol_OpenedWhileStillStuckClosedAgain(void)
{
    Jammed = 8;
    QueueLoop(1, 30);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueIsolation(8, 0);
    /* GNC would have held the body rate down: a frame without the IMU lets the loop start again from rest */
    RCS_UT_QueueSimState(31, 0, 0, Zero3, Zero3);
    QueueLoop(31, 30);
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();
    Jammed = -1;

    UtAssert_UINT32_EQ(NthHk(0)->IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(0)->OpenMask, 0);
    UtAssert_UINT32_EQ(NthCmd(30)->Cmd.IsolMask, 0); /* the first after the command */
    UtAssert_UINT32_EQ(NthHk(1)->IsolMask, 1u << 8);
    UtAssert_UINT32_EQ(NthHk(1)->OpenMask, 0);
    UtAssert_UINT32_EQ(NthHk(1)->WeakMask, 0);
    UtAssert_UINT32_EQ(PlantLate, 0);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR), 2);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_ISOL_EID, CFE_EVS_EventType_INFORMATION), 1);
    UtAssert_UINT32_EQ(CountTyped(RCS_THR_OPEN_EID, CFE_EVS_EventType_ERROR), 2);
}

/* README Commands: a command of the wrong length is an error whatever its code, and does nothing */
void Test_Cmd_WrongLengthRejected(void)
{
    RCS_UT_QueueCmd(RCS_NOOP_CC, NoArgsCmdSize() + 4);
    RCS_UT_QueueCmd(RCS_RESET_COUNTERS_CC, NoArgsCmdSize() - 2);
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 2);
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdCount, 0);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_CMD_ERR_EID), 2);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_NOOP_INF_EID), 0);
    UtAssert_STUB_COUNT(CFE_EVS_ResetAllFilters, 0);
}

/* A message the app did not subscribe to is ignored without side effects */
void Test_Main_UnknownMessageIgnored(void)
{
    RCS_UT_QueueMsg(0x1FFF, 16);
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_NumPubs, 0);
    UtAssert_UINT32_EQ(RCS_UT_NumEvents, 1); /* init event only */
    UtAssert_UINT32_EQ(RCS_Data.HkTlm.CmdErrCount, 0);
}

/* ================================================================== HK */

/* README Interfaces/Table: the HK wakeup manages the table (between cycles) and publishes RCS_HkTlm_t with the counters */
void Test_Hk_ManagesTableAndPublishesCounters(void)
{
    const float         Lin[3] = {0.0f, 0.0f, 30.0f};
    const RCS_UT_Pub_t *Hk;

    RCS_UT_QueueActReq(1, 0, Lin, Zero3);
    RCS_UT_QueueCmd(RCS_NOOP_CC, NoArgsCmdSize());
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();

    UtAssert_STUB_COUNT(CFE_TBL_Manage, 1);
    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_HK), 1);
    Hk = RCS_UT_NthPub(RCS_UT_PUB_HK, 0);
    UtAssert_UINT32_EQ(Hk->Hk.RequestCount, 1);
    UtAssert_UINT32_EQ(Hk->Hk.CmdCount, 1);
    UtAssert_UINT32_EQ(Hk->Hk.CmdErrCount, 0);
    UtAssert_True(Hk->Hk.LastFiredMask != 0, "HK carries the last solve's fired mask");
    UtAssert_STUB_COUNT(CFE_SB_TimeStampMsg, 2); /* THRUSTER_CMD and HK */
}

/* README Interfaces: every HK request produces one HK packet and one table management call */
void Test_Hk_EveryRequestPublishes(void)
{
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_UT_QueueMsg(RCS_SEND_HK_MID, sizeof(CFE_MSG_CommandHeader_t));
    RCS_Main();

    UtAssert_UINT32_EQ(RCS_UT_CountPubs(RCS_UT_PUB_HK), 3);
    UtAssert_STUB_COUNT(CFE_TBL_Manage, 3);
}

#define T(fn) UtTest_Add(Test_##fn, RCS_UT_Setup, RCS_UT_Teardown, #fn)

void UtTest_Setup(void)
{
    T(Init_Success);
    T(Init_TableValidationCallbackWorks);
    T(Init_EvsRegisterFails);
    T(Init_CreatePipeFails);
    T(Init_EachSubscribeFailureStopsInit);
    T(Init_TableRegisterFails);
    T(Init_TableLoadFails);
    T(Main_InitFailureExitsWithError);
    T(Main_NominalIdleRunExitsCleanly);
    T(Main_ReceiveErrorExitsWithError);
    T(ActReq_PublishesOneThrusterCmdEchoingSeq);
    T(ActReq_EachRequestAnsweredInOrder);
    T(ActReq_ZeroRequestAllValvesClosed);
    T(ActReq_SaturatedRequestCounted);
    T(ActReq_SubMinimumImpulseDroppedAndCounted);
    T(ActReq_RoundedUpPulseCounted);
    T(ActReq_HkLastSolveFieldsFollowLastRequest);
    T(ActReq_NoTableStillAnswersAllClosed);
    T(ActReq_TableUpdatedStatusIsNotAnError);
    T(ActReq_DisabledThrusterInTableNotCommanded);
    T(ActReq_WrongLengthRejected);
    T(Prop_EstimateFollowsOnTimes);
    T(Prop_AlertRaisedOnceAndCleared);
    T(Prop_HealthyUseDoesNotAlert);
    T(Cmd_NoopReportsVersion);
    T(Cmd_ResetCountersClearsCountersAndFilters);
    T(Cmd_InvalidFunctionCodeRejected);
    T(Cmd_WrongLengthRejected);
    T(Cmd_ThrusterUseChangesAllocation);
    T(Cmd_ThrusterUseRefusedWithoutControl);
    T(Cmd_ThrusterUseBadRequests);
    T(Cmd_ThrusterUseClearedByNewFlight);
    T(Weak_ReportedOnceAndLeftInUse);
    T(StuckOpen_ReportedOnce);
    T(Weak_HealthyFlightQuiet);
    T(Weak_RestsWithoutMatchingReadings);
    T(Weak_NewFlightStartsAfresh);
    T(Isol_StuckOpenClosedAtOnce);
    T(Isol_ValveThatDoesNotStopItSaidOnce);
    T(Isol_AutoIsolateOffOnlyReports);
    T(Isol_OpenedWhileStillStuckClosedAgain);
    T(Cmd_IsolationCloseAndOpen);
    T(Cmd_IsolationRefusedWithoutControl);
    T(Cmd_IsolationBadRequests);
    T(Cmd_IsolationStuckOpenNotRefused);
    T(Cmd_IsolationAndOutOfUseCountTogether);
    T(Cmd_IsolationClearedByNewFlight);
    T(Main_UnknownMessageIgnored);
    T(Hk_ManagesTableAndPublishesCounters);
    T(Hk_EveryRequestPublishes);
}
