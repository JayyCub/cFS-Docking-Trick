/* SPDX-License-Identifier: Apache-2.0 */
#include <string.h>
#include "rcs.h"

RCS_Data_t RCS_Data;

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static bool RCS_VerifyLength(const CFE_MSG_Message_t *MsgPtr, size_t Expected)
{
    size_t Actual = 0;
    CFE_MSG_GetSize(MsgPtr, &Actual);
    return Actual == Expected;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_HealthToHk(void)
{
    uint32 i;

    RCS_Data.HkTlm.WeakMask = RCS_Data.Health.Suspect;
    RCS_Data.HkTlm.OpenMask = RCS_Data.Health.Open;
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        double Pct = 100.0 * RCS_Data.Health.Eff[i] + 0.5;

        RCS_Data.HkTlm.Thrust_pct[i] = (uint8)(Pct < 0.0 ? 0.0 : Pct > 255.0 ? 255.0 : Pct);
    }
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_ResetHealth(void)
{
    RCS_HealthReset(&RCS_Data.Health);
    RCS_Data.HaveRate = false;
    RCS_HealthToHk();
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* A Seq that goes backwards means the simulation restarted: a new flight,  */
/* with full tanks, every thruster in use and no isolation valve closed.    */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_CheckNewFlight(uint32 Seq)
{
    if (RCS_Data.HaveSeq && Seq < RCS_Data.LastSeq)
    {
        memset(RCS_Data.PropCycle_kg, 0, sizeof(RCS_Data.PropCycle_kg));
        RCS_Data.PropIdx             = 0;
        RCS_Data.HkTlm.PropUsed_kg   = 0.0f;
        RCS_Data.HkTlm.PropWindow_kg = 0.0f;
        RCS_Data.HkTlm.PropAlert     = 0;
        RCS_ResetHealth();
        if (RCS_Data.HkTlm.OutOfUseMask != 0 || RCS_Data.HkTlm.IsolMask != 0)
        {
            RCS_Data.HkTlm.OutOfUseMask = 0;
            RCS_Data.HkTlm.IsolMask     = 0;
            CFE_EVS_SendEvent(RCS_THR_USE_EID, CFE_EVS_EventType_INFORMATION,
                              "RCS: simulation restarted — every thruster back in use");
        }
    }
    RCS_Data.HaveSeq = true;
    RCS_Data.LastSeq = Seq;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* Propellant bookkeeping. FSW has no tank gauge, so this is the propellant */
/* the commanded on-times would use at rated thrust. A dead thruster counts */
/* too, which is the point: control that fights a failure shows up here.    */
/* The alert has no automatic response; the ground decides.                 */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_TrackPropellant(const RCS_ThrTbl_t *Tbl, const RCS_AllocResult_t *Res)
{
    RCS_HkTlm_t *Hk     = &RCS_Data.HkTlm;
    float        OnTime = 0.0f;
    float        Window = 0.0f;
    uint32       i;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        OnTime += Res->OnTime_s[i];

    RCS_Data.PropCycle_kg[RCS_Data.PropIdx] = OnTime * Tbl->Thrust_N / (Tbl->Isp_s * RCS_G0_MSS);
    Hk->PropUsed_kg += RCS_Data.PropCycle_kg[RCS_Data.PropIdx];
    RCS_Data.PropIdx = (RCS_Data.PropIdx + 1) % RCS_PROP_WINDOW_CYCLES;

    /* Summed afresh each cycle, so rounding cannot build up */
    for (i = 0; i < RCS_PROP_WINDOW_CYCLES; i++)
        Window += RCS_Data.PropCycle_kg[i];
    Hk->PropWindow_kg = Window;

    if (!Hk->PropAlert && Window > Tbl->PropWindowLimit_kg)
    {
        Hk->PropAlert = 1;
        CFE_EVS_SendEvent(RCS_PROP_EID, CFE_EVS_EventType_ERROR,
                          "RCS: high propellant use — %.1f kg in the last %u cycles (limit %.1f), %.1f kg used",
                          (double)Window, (unsigned int)RCS_PROP_WINDOW_CYCLES, (double)Tbl->PropWindowLimit_kg,
                          (double)Hk->PropUsed_kg);
    }
    else if (Hk->PropAlert && Window < RCS_PROP_ALERT_CLEAR * Tbl->PropWindowLimit_kg)
    {
        Hk->PropAlert = 0;
        CFE_EVS_SendEvent(RCS_PROP_EID, CFE_EVS_EventType_INFORMATION,
                          "RCS: propellant use back to normal — %.1f kg used", (double)Hk->PropUsed_kg);
    }
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* What the IMU felt over the last cycle, against what the valves were told */
/* to do in it. Weak thrusters are only reported: the operator decides. One */
/* stuck open is isolated at once if the table says so, because nothing     */
/* else stops it. Contact and capture push the vehicle too, so the monitor   */
/* rests from the first touch of the docking ring.                          */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_ProcessSimState(const SIM_IO_SimStateMsg_t *Msg)
{
    const SIMLINK_SimState_t *S    = &Msg->State;
    RCS_ThrTbl_t             *Tbl  = NULL;
    bool                      Imu  = (S->SensorValid & SIMLINK_SENSOR_IMU) != 0;
    uint16                    Was, WasOpen, Found;
    bool                      Auto;
    uint32                    i;
    CFE_Status_t              Status;

    /* No RCS_CheckNewFlight here: after a link timeout this can overtake the
    ** request before it, which would then look like a restart. */
    if (Imu && S->MechFlags == 0 && RCS_Data.HaveRate && Msg->Seq == RCS_Data.RateSeq + 1 &&
        RCS_Data.ThrCmdMsg.Seq == RCS_Data.RateSeq)
    {
        Status = CFE_TBL_GetAddress((void **)&Tbl, RCS_Data.ThrTblHandle);
        if (Status == CFE_SUCCESS || Status == CFE_TBL_INFO_UPDATED)
        {
            Was     = RCS_Data.Health.Suspect;
            WasOpen = RCS_Data.Health.Open;
            RCS_HealthUpdate(&RCS_Data.Health, Tbl, RCS_Data.ThrCmdMsg.Cmd.OnTime_s, RCS_Data.HkTlm.IsolMask,
                             S->CycleDt_s, S->DeltaV_B, RCS_Data.Rate_B, S->GyroRate_B);
            Auto = (Tbl->AutoIsolate != 0);
            CFE_TBL_ReleaseAddress(RCS_Data.ThrTblHandle);
            RCS_HealthToHk();

            for (i = 0; i < RCS_MAX_THRUSTERS; i++)
            {
                if ((RCS_Data.Health.Open & ~WasOpen) & (1u << i))
                    CFE_EVS_SendEvent(RCS_THR_OPEN_EID, CFE_EVS_EventType_ERROR,
                                      "RCS: T%02u looks stuck open — it fires without being commanded", (unsigned int)i);
                else if ((WasOpen & ~RCS_Data.Health.Open) & (1u << i))
                    CFE_EVS_SendEvent(RCS_THR_OPEN_EID, CFE_EVS_EventType_INFORMATION,
                                      "RCS: T%02u no longer fires by itself", (unsigned int)i);

                /* Every cycle it still fires, so that a valve the ground opened too early closes again */
                Found = (uint16)(RCS_Data.Health.Open & ~RCS_Data.HkTlm.IsolMask & (1u << i));
                if (Auto && Found)
                {
                    RCS_Data.HkTlm.IsolMask = (uint16)(RCS_Data.HkTlm.IsolMask | Found);
                    CFE_EVS_SendEvent(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR,
                                      "RCS: T%02u isolation valve CLOSED — flying on without it (isolated: 0x%04X)",
                                      (unsigned int)i, (unsigned int)RCS_Data.HkTlm.IsolMask);
                }

                if (!((Was ^ RCS_Data.Health.Suspect) & (1u << i)))
                    continue;
                if (RCS_Data.Health.Suspect & (1u << i))
                    CFE_EVS_SendEvent(RCS_THR_WEAK_EID, CFE_EVS_EventType_ERROR,
                                      "RCS: T%02u looks weak — delivers about %u %% of its commanded thrust",
                                      (unsigned int)i, (unsigned int)RCS_Data.HkTlm.Thrust_pct[i]);
                else
                    CFE_EVS_SendEvent(RCS_THR_WEAK_EID, CFE_EVS_EventType_INFORMATION,
                                      "RCS: T%02u delivers its thrust again (about %u %%)", (unsigned int)i,
                                      (unsigned int)RCS_Data.HkTlm.Thrust_pct[i]);
            }
        }
    }

    RCS_Data.HaveRate = Imu;
    RCS_Data.RateSeq  = Msg->Seq;
    memcpy(RCS_Data.Rate_B, S->GyroRate_B, sizeof(RCS_Data.Rate_B));
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* The table as the allocator should see it: without the thrusters in Mask  */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_WithoutThrusters(const RCS_ThrTbl_t *Tbl, uint16 Mask, RCS_ThrTbl_t *Out)
{
    uint32 i;

    *Out = *Tbl;
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        if (Mask & (1u << i))
            Out->Thruster[i].Enabled = 0;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* One GNC request -> allocation + PWM -> THRUSTER_CMD                      */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_ProcessActReq(const RCS_ActReqMsg_t *Req)
{
    SIM_IO_ThrusterCmdMsg_t *Out = &RCS_Data.ThrCmdMsg;
    RCS_ThrTbl_t            *Tbl = NULL;
    RCS_ThrTbl_t             InUse;
    RCS_AllocResult_t        Res;
    CFE_Status_t             Status;
    uint32                   i;

    RCS_CheckNewFlight(Req->Seq);

    /* Hold the table only for the duration of this solve so a ground table
    ** load can be activated by CFE_TBL_Manage between cycles. */
    Status = CFE_TBL_GetAddress((void **)&Tbl, RCS_Data.ThrTblHandle);
    if (Status != CFE_SUCCESS && Status != CFE_TBL_INFO_UPDATED)
    {
        CFE_EVS_SendEvent(RCS_TBL_ERR_EID, CFE_EVS_EventType_ERROR,
                          "RCS: no thruster table (RC=0x%08lX) — commanding all valves closed",
                          (unsigned long)Status);
        memset(&Res, 0, sizeof(Res));
    }
    else
    {
        CFE_ES_PerfLogEntry(RCS_ALLOC_PERF_ID);
        RCS_WithoutThrusters(Tbl, RCS_Data.HkTlm.OutOfUseMask | RCS_Data.HkTlm.IsolMask, &InUse);
        RCS_Allocate(&InUse, Req->LinImpulse_Ns, Req->AngImpulse_Nms, &Res);
        CFE_ES_PerfLogExit(RCS_ALLOC_PERF_ID);
        RCS_TrackPropellant(Tbl, &Res);
        CFE_TBL_ReleaseAddress(RCS_Data.ThrTblHandle);
    }

    RCS_Data.HkTlm.RequestCount++;
    if (Res.Saturated)
        RCS_Data.HkTlm.SaturatedCount++;
    RCS_Data.HkTlm.MinImpulseDrops += Res.Drops;
    RCS_Data.HkTlm.MinImpulseRounds += Res.Rounds;
    RCS_Data.HkTlm.LastResidualNorm = Res.ResidualNorm;
    RCS_Data.HkTlm.LastMaxOnTime_s  = Res.MaxOnTime_s;
    RCS_Data.HkTlm.LastFiredMask    = Res.FiredMask;

    Out->Seq              = Req->Seq;
    Out->Cmd.NumThrusters = SIMLINK_NUM_THRUSTERS;
    Out->Cmd.GncPhase     = Req->GncPhase;
    Out->Cmd.MechCmd      = Req->MechCmd;
    Out->Cmd.IsolMask     = RCS_Data.HkTlm.IsolMask;
    for (i = 0; i < SIMLINK_NUM_THRUSTERS; i++)
        Out->Cmd.OnTime_s[i] = (i < RCS_MAX_THRUSTERS) ? Res.OnTime_s[i] : 0.0f;
    for (i = 0; i < 3; i++)
    {
        Out->AchievedLinImpulse_Ns[i]  = Res.AchievedLin_Ns[i];
        Out->AchievedAngImpulse_Nms[i] = Res.AchievedAng_Nms[i];
    }

    CFE_SB_TimeStampMsg(CFE_MSG_PTR(Out->TelemetryHeader));
    CFE_SB_TransmitMsg(CFE_MSG_PTR(Out->TelemetryHeader), true);
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* SET_THRUSTER_USE. NULL if done, otherwise why not                        */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static const char *RCS_SetThrusterUse(uint8 Thruster, uint8 InUse)
{
    RCS_ThrTbl_t *Tbl = NULL;
    RCS_ThrTbl_t  Left;
    const char   *Why = NULL;
    CFE_Status_t  Status;
    uint16        Mask = RCS_Data.HkTlm.OutOfUseMask;

    if (Thruster >= RCS_MAX_THRUSTERS || InUse > 1)
        return "no such thruster or setting";

    if (InUse)
    {
        RCS_Data.HkTlm.OutOfUseMask = (uint16)(Mask & ~(1u << Thruster));
        return NULL;
    }

    Status = CFE_TBL_GetAddress((void **)&Tbl, RCS_Data.ThrTblHandle);
    if (Status != CFE_SUCCESS && Status != CFE_TBL_INFO_UPDATED)
        return "no thruster table";

    Mask = (uint16)(Mask | (1u << Thruster));
    if (Thruster >= Tbl->NumThrusters || !Tbl->Thruster[Thruster].Enabled)
        Why = "the table does not use it";
    else
    {
        RCS_WithoutThrusters(Tbl, Mask | RCS_Data.HkTlm.IsolMask, &Left);
        if (!RCS_KeepsControl(Tbl, &Left))
            Why = "the rest could not control the vehicle";
    }
    CFE_TBL_ReleaseAddress(RCS_Data.ThrTblHandle);

    if (Why == NULL)
        RCS_Data.HkTlm.OutOfUseMask = Mask;
    return Why;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* SET_ISOLATION. NULL if done, otherwise why not                           */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static const char *RCS_SetIsolation(uint8 Thruster, uint8 Closed)
{
    RCS_ThrTbl_t *Tbl = NULL;
    RCS_ThrTbl_t  Left;
    CFE_Status_t  Status;
    uint16        Mask = RCS_Data.HkTlm.IsolMask;
    bool          Ok;

    if (Thruster >= RCS_MAX_THRUSTERS || Closed > 1)
        return "no such thruster or setting";

    if (!Closed)
    {
        RCS_Data.HkTlm.IsolMask = (uint16)(Mask & ~(1u << Thruster));
        return NULL;
    }

    Mask = (uint16)(Mask | (1u << Thruster));
    if (!(RCS_Data.Health.Open & (1u << Thruster)))
    {
        Status = CFE_TBL_GetAddress((void **)&Tbl, RCS_Data.ThrTblHandle);
        if (Status != CFE_SUCCESS && Status != CFE_TBL_INFO_UPDATED)
            return "no thruster table";
        RCS_WithoutThrusters(Tbl, Mask | RCS_Data.HkTlm.OutOfUseMask, &Left);
        Ok = RCS_KeepsControl(Tbl, &Left);
        CFE_TBL_ReleaseAddress(RCS_Data.ThrTblHandle);
        if (!Ok)
            return "the rest could not control the vehicle";
    }
    RCS_Data.HkTlm.IsolMask = Mask;
    return NULL;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_ProcessGroundCmd(const CFE_SB_Buffer_t *BufPtr)
{
    CFE_MSG_FcnCode_t Fc = 0;
    CFE_MSG_GetFcnCode(&BufPtr->Msg, &Fc);

    if (!RCS_VerifyLength(&BufPtr->Msg, Fc == RCS_SET_THRUSTER_USE_CC ? sizeof(RCS_SetThrusterUseCmd_t)
                                        : Fc == RCS_SET_ISOLATION_CC  ? sizeof(RCS_SetIsolationCmd_t)
                                                                      : sizeof(RCS_NoArgsCmd_t)))
    {
        RCS_Data.HkTlm.CmdErrCount++;
        CFE_EVS_SendEvent(RCS_CMD_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: cmd length error, fc %u",
                          (unsigned int)Fc);
        return;
    }

    switch (Fc)
    {
        case RCS_NOOP_CC:
            RCS_Data.HkTlm.CmdCount++;
            CFE_EVS_SendEvent(RCS_NOOP_INF_EID, CFE_EVS_EventType_INFORMATION, "RCS: NOOP (ver %d.%d.%d)",
                              RCS_MAJOR_VERSION, RCS_MINOR_VERSION, RCS_REVISION);
            break;

        case RCS_RESET_COUNTERS_CC:
            RCS_Data.HkTlm.CmdCount         = 0;
            RCS_Data.HkTlm.CmdErrCount      = 0;
            RCS_Data.HkTlm.RequestCount     = 0;
            RCS_Data.HkTlm.SaturatedCount   = 0;
            RCS_Data.HkTlm.MinImpulseDrops  = 0;
            RCS_Data.HkTlm.MinImpulseRounds = 0;
            CFE_EVS_ResetAllFilters();
            CFE_EVS_SendEvent(RCS_RESET_INF_EID, CFE_EVS_EventType_INFORMATION, "RCS: counters reset");
            break;

        case RCS_SET_THRUSTER_USE_CC:
        {
            const RCS_SetThrusterUseCmd_t *Cmd = (const RCS_SetThrusterUseCmd_t *)BufPtr;
            const char                    *Why = RCS_SetThrusterUse(Cmd->Thruster, Cmd->InUse);

            if (Why == NULL)
            {
                RCS_Data.HkTlm.CmdCount++;
                CFE_EVS_SendEvent(RCS_THR_USE_EID, CFE_EVS_EventType_INFORMATION, "RCS: T%02u %s use (out of use: 0x%04X)",
                                  (unsigned int)Cmd->Thruster, Cmd->InUse ? "back in" : "out of",
                                  (unsigned int)RCS_Data.HkTlm.OutOfUseMask);
            }
            else
            {
                RCS_Data.HkTlm.CmdErrCount++;
                CFE_EVS_SendEvent(RCS_THR_USE_EID, CFE_EVS_EventType_ERROR, "RCS: T%02u not changed — %s",
                                  (unsigned int)Cmd->Thruster, Why);
            }
            break;
        }

        case RCS_SET_ISOLATION_CC:
        {
            const RCS_SetIsolationCmd_t *Cmd = (const RCS_SetIsolationCmd_t *)BufPtr;
            const char                  *Why = RCS_SetIsolation(Cmd->Thruster, Cmd->Closed);

            if (Why == NULL)
            {
                RCS_Data.HkTlm.CmdCount++;
                CFE_EVS_SendEvent(RCS_THR_ISOL_EID, CFE_EVS_EventType_INFORMATION,
                                  "RCS: T%02u isolation valve %s by command (isolated: 0x%04X)",
                                  (unsigned int)Cmd->Thruster, Cmd->Closed ? "closed" : "opened",
                                  (unsigned int)RCS_Data.HkTlm.IsolMask);
            }
            else
            {
                RCS_Data.HkTlm.CmdErrCount++;
                CFE_EVS_SendEvent(RCS_THR_ISOL_EID, CFE_EVS_EventType_ERROR,
                                  "RCS: T%02u isolation valve not moved — %s", (unsigned int)Cmd->Thruster, Why);
            }
            break;
        }

        default:
            RCS_Data.HkTlm.CmdErrCount++;
            CFE_EVS_SendEvent(RCS_CMD_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: invalid command code %u",
                              (unsigned int)Fc);
            break;
    }
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_SendHk(void)
{
    /* Table management happens between control cycles, never mid-solve */
    CFE_TBL_Manage(RCS_Data.ThrTblHandle);

    CFE_SB_TimeStampMsg(CFE_MSG_PTR(RCS_Data.HkTlm.TelemetryHeader));
    CFE_SB_TransmitMsg(CFE_MSG_PTR(RCS_Data.HkTlm.TelemetryHeader), true);
}

/*
** EVS binary filters for the error events that can repeat on every cycle
** while their condition lasts (no thruster table, wrong-length ACT_REQ). EVS
** sends the first 8 of each and then drops them, so a persistent fault
** cannot flood EVS and the DS event log. RESET_COUNTERS re-arms them.
*/
static const CFE_EVS_BinFilter_t RCS_EventFilters[] = {
    {RCS_TBL_ERR_EID, CFE_EVS_FIRST_8_STOP},
    {RCS_REQ_ERR_EID, CFE_EVS_FIRST_8_STOP},
};

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
CFE_Status_t RCS_Init(void)
{
    CFE_Status_t Status;

    memset(&RCS_Data, 0, sizeof(RCS_Data));
    RCS_Data.RunStatus = CFE_ES_RunStatus_APP_RUN;
    RCS_ResetHealth();

    Status = CFE_EVS_Register(RCS_EventFilters, sizeof(RCS_EventFilters) / sizeof(RCS_EventFilters[0]),
                              CFE_EVS_EventFilter_BINARY);
    if (Status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("RCS: CFE_EVS_Register failed, RC=0x%08lX\n", (unsigned long)Status);
        return Status;
    }

    CFE_MSG_Init(CFE_MSG_PTR(RCS_Data.HkTlm.TelemetryHeader), CFE_SB_ValueToMsgId(RCS_HK_TLM_MID),
                 sizeof(RCS_Data.HkTlm));
    CFE_MSG_Init(CFE_MSG_PTR(RCS_Data.ThrCmdMsg.TelemetryHeader), CFE_SB_ValueToMsgId(SIM_IO_THRUSTER_CMD_MID),
                 sizeof(RCS_Data.ThrCmdMsg));

    Status = CFE_SB_CreatePipe(&RCS_Data.CmdPipe, RCS_PIPE_DEPTH, RCS_PIPE_NAME);
    if (Status == CFE_SUCCESS)
        Status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(RCS_ACT_REQ_MID), RCS_Data.CmdPipe);
    if (Status == CFE_SUCCESS)
        Status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(RCS_SEND_HK_MID), RCS_Data.CmdPipe);
    if (Status == CFE_SUCCESS)
        Status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(RCS_CMD_MID), RCS_Data.CmdPipe);
    if (Status == CFE_SUCCESS)
        Status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(SIM_IO_SIM_STATE_MID), RCS_Data.CmdPipe);
    if (Status != CFE_SUCCESS)
    {
        CFE_EVS_SendEvent(RCS_PIPE_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: pipe create/subscribe failed, RC=0x%08lX",
                          (unsigned long)Status);
        return Status;
    }

    Status = CFE_TBL_Register(&RCS_Data.ThrTblHandle, RCS_THR_TBL_NAME, sizeof(RCS_ThrTbl_t), CFE_TBL_OPT_DEFAULT,
                              RCS_ValidateThrTbl);
    if (Status == CFE_SUCCESS)
        Status = CFE_TBL_Load(RCS_Data.ThrTblHandle, CFE_TBL_SRC_FILE, RCS_THR_TBL_FILE);
    if (Status != CFE_SUCCESS)
    {
        CFE_EVS_SendEvent(RCS_TBL_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: thruster table register/load failed, RC=0x%08lX",
                          (unsigned long)Status);
        return Status;
    }

    CFE_EVS_SendEvent(RCS_INIT_INF_EID, CFE_EVS_EventType_INFORMATION,
                      "RCS initialized: NNLS allocation + PWM over table %s", RCS_THR_TBL_FILE);
    return CFE_SUCCESS;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
void RCS_Main(void)
{
    CFE_Status_t     Status;
    CFE_SB_Buffer_t *BufPtr;
    CFE_SB_MsgId_t   MsgId;

    if (RCS_Init() != CFE_SUCCESS)
        RCS_Data.RunStatus = CFE_ES_RunStatus_APP_ERROR;

    while (CFE_ES_RunLoop(&RCS_Data.RunStatus))
    {
        Status = CFE_SB_ReceiveBuffer(&BufPtr, RCS_Data.CmdPipe, CFE_SB_PEND_FOREVER);
        if (Status != CFE_SUCCESS)
        {
            CFE_EVS_SendEvent(RCS_PIPE_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: SB receive error 0x%08lX, exiting",
                              (unsigned long)Status);
            RCS_Data.RunStatus = CFE_ES_RunStatus_APP_ERROR;
            continue;
        }

        CFE_MSG_GetMsgId(&BufPtr->Msg, &MsgId);
        switch (CFE_SB_MsgIdToValue(MsgId))
        {
            case RCS_ACT_REQ_MID:
                if (RCS_VerifyLength(&BufPtr->Msg, sizeof(RCS_ActReqMsg_t)))
                    RCS_ProcessActReq((const RCS_ActReqMsg_t *)BufPtr);
                else
                    CFE_EVS_SendEvent(RCS_REQ_ERR_EID, CFE_EVS_EventType_ERROR, "RCS: ACT_REQ length error");
                break;

            case SIM_IO_SIM_STATE_MID:
                if (RCS_VerifyLength(&BufPtr->Msg, sizeof(SIM_IO_SimStateMsg_t)))
                    RCS_ProcessSimState((const SIM_IO_SimStateMsg_t *)BufPtr);
                break;

            case RCS_SEND_HK_MID:
                RCS_SendHk();
                break;

            case RCS_CMD_MID:
                RCS_ProcessGroundCmd(BufPtr);
                break;

            default:
                break;
        }
    }

    CFE_ES_ExitApp(RCS_Data.RunStatus);
}
