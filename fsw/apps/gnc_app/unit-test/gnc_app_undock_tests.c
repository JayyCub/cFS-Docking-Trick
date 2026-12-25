/* SPDX-License-Identifier: Apache-2.0 */
/*
** Undocking (README "Undocking"): the two commands, each step of the UNDOCK
** phase, and every way out of it. Driven like the phase tests: NAV_SOLUTION
** cycles, mechanism switches and ground commands. One cycle is 0.2 s.
*/
#include "gnc_app_test_utils.h"

#include <string.h>

#define MATED (SIMLINK_MECH_CAPTURE | SIMLINK_MECH_HARD_MATE)

static uint32 StatePhase(void)
{
    return GNC_T_LastState()->Phase;
}

static uint32 Step(void)
{
    GNC_APP_SendHk();
    return GNC_T_LastHk.UndockStep;
}

static uint32 Cycles(float Seconds)
{
    return (uint32)(Seconds / 0.2f + 0.5f);
}

static void ExpectText(uint16 Eid, const char *Text)
{
    UtAssert_True(strstr(GNC_T_LastText(Eid), Text) != NULL, "event %u: \"%s\" has \"%s\"", (unsigned int)Eid,
                  GNC_T_LastText(Eid), Text);
}

/* Hard mated, 0 m from the port */
static void Docked(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_SetRange(0.0f);
    GNC_T_Mech = MATED;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
}

static void Releasing(void)
{
    Docked();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    GNC_T_Step();
}

static void Coasting(void)
{
    Releasing();
    GNC_T_Mech = 0;
    GNC_T_Nav.ClosingSpeed_ms = -0.05f;
    GNC_T_Step();
}

static void Backing(void)
{
    Coasting();
    GNC_T_SetRange(0.5f);
    GNC_T_StepN(Cycles(GNC_T_Tbl.UndockCoastTime_s) + 1); /* the sum of 0.2 s cycles rounds down */
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_BACKING);
}

static void Burning(void)
{
    Backing();
    GNC_T_SetRange(GNC_T_Tbl.UndockRange_m);
    GNC_T_Nav.ClosingSpeed_ms = -0.15f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_BURN);
}

/* A free drift that stays far from the port: 100 m out, opening */
static void DriftSafe(void)
{
    GNC_T_SetRange(100.0f);
}

/* ---------------------------------------------------------------- */
/* Commands                                                          */
/* ---------------------------------------------------------------- */

/* UNDOCK_ARM needs DOCKED and the hard-mate switch */
/* Verifies: SAF-008 */
static void Test_Arm_OnlyWhenHardMated(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "UNDOCK_ARM rejected — not docked");
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_NONE);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdErrCount, 1);

    GNC_T_Mech = SIMLINK_MECH_CAPTURE; /* soft capture only */
    GNC_T_Step();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "hard mate not sensed");

    GNC_T_Mech = MATED;
    GNC_T_Step();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_ARMED);
    ExpectText(GNC_APP_UNDOCK_INF_EID, "ARMED");
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);
}

/* UNDOCK without ARM does nothing; with it, the hooks are commanded open */
/* Verifies: SAF-008, FSW-GNC-019 */
static void Test_Undock_NeedsArm(void)
{
    Docked();
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "not armed");
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);

    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_UNDOCK);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, SIMLINK_MECH_CMD_RELEASE);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_UNDOCK);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_RELEASING);
}

/* The hard-mate switch must still read at UNDOCK */
/* Verifies: SAF-008 */
static void Test_Undock_RefusedIfHardMateGone(void)
{
    Docked();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "UNDOCK rejected — hard mate not sensed");
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);
}

/* The arming expires in simulated time, and HOLD, GO and ABORT cancel it */
/* Verifies: SAF-008 */
static void Test_Arm_ExpiresAndIsCancelled(void)
{
    static const uint16 cancel[] = {GNC_APP_HOLD_CC, GNC_APP_GO_CC, GNC_APP_ABORT_CC};
    uint32 i;

    Docked();
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_StepN(Cycles(GNC_T_Tbl.UndockArmTime_s) - 2);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_ARMED);
    GNC_T_StepN(4);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_NONE);
    ExpectText(GNC_APP_UNDOCK_INF_EID, "disarmed");
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "not armed");

    for (i = 0; i < 3; i++)
    {
        Docked();
        GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
        GNC_T_Command(cancel[i]);
        GNC_T_Command(GNC_APP_UNDOCK_CC);
        GNC_T_Step();
        UtAssert_True(GNC_T_LastAct()->MechCmd == 0 && StatePhase() == GNC_APP_PHASE_DOCKED,
                      "command code %u cancels the arming", (unsigned int)cancel[i]);
    }
}

static void Test_Commands_WrongLength(void)
{
    Docked();
    GNC_T_CommandSized(GNC_APP_UNDOCK_ARM_CC, sizeof(GNC_APP_NoArgsCmd_t) + 4);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_NONE);
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_CommandSized(GNC_APP_UNDOCK_CC, sizeof(GNC_APP_NoArgsCmd_t) + 4);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_ARMED);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CMD_LEN_ERR_EID), 2);
}

/* ---------------------------------------------------------------- */
/* Steps                                                             */
/* ---------------------------------------------------------------- */

/* Attached: no thrust whatever NAV and the sticks say, until both switches clear */
/* Verifies: SAF-005, SAF-008 */
static void Test_Releasing_NoThrustUntilBothSwitchesClear(void)
{
    uint32 i;

    Releasing();
    GNC_T_Nav.PortPos_D[0]    = 0.5f;
    GNC_T_Nav.AttErr_B[1]     = 0.2f;
    GNC_T_Nav.ClosingSpeed_ms = 0.2f;
    GNC_T_Thc[2]              = 1.0f;
    for (i = 0; i < 20; i++)
    {
        GNC_T_Mech = i < 10 ? MATED : i % 2 ? SIMLINK_MECH_CAPTURE : SIMLINK_MECH_HARD_MATE;
        GNC_T_Step();
        UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()) && StatePhase() == GNC_APP_PHASE_UNDOCK &&
                          GNC_T_LastAct()->MechCmd == SIMLINK_MECH_CMD_RELEASE,
                      "cycle %u: no thrust, still releasing", (unsigned int)i);
    }
}

/* Hooks that do not open: back to DOCKED, the request withdrawn */
/* Verifies: SAF-008 */
static void Test_Releasing_TimesOutToDocked(void)
{
    Releasing();
    GNC_T_StepN(Cycles(GNC_T_Tbl.UndockReleaseTime_s) + 1);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "hooks not open");
    /* and it can be tried again */
    GNC_T_Command(GNC_APP_UNDOCK_ARM_CC);
    GNC_T_Command(GNC_APP_UNDOCK_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, SIMLINK_MECH_CMD_RELEASE);
}

/* After release nothing fires for the coast time, attitude control included */
/* Verifies: SAF-008, FSW-GNC-019 */
static void Test_Coasting_NoThrustForTheCoastTime(void)
{
    uint32 i, n, fired = 0;

    Coasting();
    n = Cycles(GNC_T_Tbl.UndockCoastTime_s);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);
    ExpectText(GNC_APP_UNDOCK_INF_EID, "released");
    GNC_T_Nav.PortPos_D[0] = 0.1f;
    GNC_T_Nav.AttErr_B[1]  = 0.1f;
    for (i = 0; i < n - 1; i++)
    {
        GNC_T_Step();
        fired += !GNC_T_ActIsZero(GNC_T_LastAct());
    }
    UtAssert_UINT32_EQ(fired, 0);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_COASTING);
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_BACKING);
    UtAssert_True(!GNC_T_ActIsZero(GNC_T_LastAct()), "control starts once clear");
}

/* The opening speed asked for grows from Min at the port to Max at UndockRange_m */
/* Verifies: FSW-GNC-019 */
static void Test_Backing_OpeningSpeedGrowsWithRange(void)
{
    Backing();
    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_SetRange(0.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * 0.05, 0.5, "0.05 m/s at the port");
    GNC_T_SetRange(10.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * 0.10, 0.5, "0.10 m/s half way");
    /* at the speed wanted, nothing along the axis; the lateral channel still steers */
    GNC_T_Nav.ClosingSpeed_ms = -0.10f;
    GNC_T_Nav.PortPos_D[0]    = 0.5f;
    GNC_T_Nav.LateralOffset_m = 0.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 0.0, 0.5, "no axial request");
    UtAssert_True(GNC_T_LastAct()->LinImpulse_Ns[0] < -1.0f, "pushes back to the axis");
}

/* Without relative nav translation coasts, attitude is held */
/* Verifies: FSW-GNC-019 */
static void Test_Backing_WithoutNavHoldsAttitudeOnly(void)
{
    Backing();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Nav.AttErr_B[0] = 0.1f;
    GNC_T_SetRange(GNC_T_Tbl.UndockRange_m + 5.0f); /* not to be believed */
    GNC_T_Step();
    UtAssert_True(GNC_T_LastAct()->LinImpulse_Ns[2] == 0.0f, "no translation");
    UtAssert_True(GNC_T_LastAct()->AngImpulse_Nms[0] != 0.0f, "attitude held");
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_BACKING);
}

/* The departure burn runs until its Δv is delivered and the drift is safe,
** then IDLE with the latch set: guidance cannot start by itself */
/* Verifies: MSN-011, FSW-GNC-019 */
static void Test_Burn_EndsInIdleWhenDriftIsSafe(void)
{
    uint32 i;

    Burning();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * GNC_T_Tbl.UndockBurnDv_ms, 0.5, "burn");
    DriftSafe();
    GNC_T_Nav.DeltaV_B[2] = -0.05f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_UNDOCK);
    UtAssert_DoubleCmpAbs(GNC_T_LastState()->CamDv_ms, 0.05, 1e-6, "delivered so far");
    GNC_T_Nav.DeltaV_B[2] = -0.06f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    ExpectText(GNC_APP_UNDOCK_INF_EID, "passively safe");
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_DEPARTED);
    GNC_T_Nav.DeltaV_B[2] = 0.0f;
    for (i = 0; i < 50; i++)
    {
        GNC_T_Step();
        if (StatePhase() != GNC_APP_PHASE_IDLE || !GNC_T_ActIsZero(GNC_T_LastAct()))
            break;
    }
    UtAssert_UINT32_EQ(i, 50);
    UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_DEPARTED);
}

/* A drift that never gets safe stops at CamMaxDeltaV_ms and says so */
/* Verifies: FSW-GNC-019 */
static void Test_Burn_StopsAtTheCapAndReportsUnsafe(void)
{
    Burning();
    GNC_T_SetRange(5.0f); /* standing still here is not safe */
    GNC_T_Nav.DeltaV_B[2] = -0.10f;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_UNDOCK);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * GNC_T_Tbl.CamStep_ms, 0.5, "steps on");
    GNC_T_Nav.DeltaV_B[2] = -0.11f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    ExpectText(GNC_APP_UNDOCK_INF_EID, "NOT SAFE");
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_UNDOCK_INF_EID], CFE_EVS_EventType_ERROR);
}

/* ---------------------------------------------------------------- */
/* Ways out                                                          */
/* ---------------------------------------------------------------- */

/* ABORT with the hooks still engaged withdraws the request and stays docked */
/* Verifies: SAF-005, SAF-008 */
static void Test_Abort_WhileAttachedStaysDocked(void)
{
    Releasing();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->MechCmd, 0);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust");

    /* they let go all the same: never drift beside the station in DOCKED */
    GNC_T_Mech = SIMLINK_MECH_HARD_MATE;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    GNC_T_Mech = 0;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_True(GNC_T_LastAct()->LinImpulse_Ns[2] < 0.0f, "retreats");
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "released after");
}

/* ABORT once free retreats at once, even inside the no-thrust time */
/* Verifies: SAF-002, FSW-GNC-019 */
static void Test_Abort_AfterReleaseRetreats(void)
{
    void (*const from[])(void) = {Coasting, Backing, Burning};
    uint32 i;

    for (i = 0; i < 3; i++)
    {
        from[i]();
        GNC_T_Command(GNC_APP_ABORT_CC);
        GNC_T_Step();
        UtAssert_True(StatePhase() == GNC_APP_PHASE_DEPART && GNC_T_LastAct()->LinImpulse_Ns[2] < 0.0f,
                      "step %u: ABORT retreats", (unsigned int)i);
        UtAssert_UINT32_EQ(Step(), GNC_APP_UNDOCK_NONE);
    }
}

/* NAV that never comes back after release: the abort manoeuvre */
/* Verifies: FSW-GNC-019 */
static void Test_NavNeverValid_Retreats(void)
{
    Coasting();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(Cycles(GNC_T_Tbl.UndockNavTime_s) - 2);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_UNDOCK);
    GNC_T_StepN(4);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    ExpectText(GNC_APP_UNDOCK_ERR_EID, "without relative nav");
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_ABORT_LATCH, GNC_APP_FLAG_ABORT_LATCH);
}

/* The crew's sticks take over once free */
/* Verifies: SAF-006 */
static void Test_Sticks_TakeOverAfterRelease(void)
{
    Coasting();
    GNC_T_Thc[0] = 0.9f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_MANUAL);
    UtAssert_True(GNC_T_LastAct()->LinImpulse_Ns[0] > 0.0f, "stick obeyed");
}

/* HOLD is refused, and GO from the UNDOCK command on: the ring is retracted */
/* Verifies: FSW-GNC-019 */
static void Test_HoldAndGo_Refused(void)
{
    Backing();
    GNC_T_Command(GNC_APP_HOLD_CC);
    ExpectText(GNC_APP_HOLD_INF_EID, "HOLD rejected — undocking in progress");
    GNC_T_Command(GNC_APP_GO_CC);
    ExpectText(GNC_APP_GO_INF_EID, "no second approach");
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_UNDOCK);

    GNC_T_Thc[0] = 0.9f;
    GNC_T_Step();
    GNC_T_Thc[0] = 0.0f;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_MANUAL);

    /* given up while attached, latch set: GO must not start guidance either */
    Releasing();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Mech = 0;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
}

/* Corridor and attitude monitors count once control has started, not before */
/* Verifies: FSW-GNC-019 */
static void Test_Monitors_CountFromBackingOn(void)
{
    Coasting();
    GNC_T_Nav.LateralOffset_m = 2.0f;
    GNC_T_Nav.AngRate_B[0]    = 0.1f;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(GNC_T_LastState()->CorridorStreak, 0);
    UtAssert_UINT32_EQ(GNC_T_LastState()->AttLossStreak, 0);

    Backing();
    GNC_T_Nav.LateralOffset_m = 2.0f;
    GNC_T_Nav.AngRate_B[0]    = 0.1f;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(GNC_T_LastState()->CorridorStreak, 3);
    UtAssert_UINT32_EQ(GNC_T_LastState()->AttLossStreak, 3);
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(GNC_T_LastState()->NavLostStreak, 3);
}

/* 20000 pseudo-random cycles of switches, sticks, commands and NAV states: never
** an impulse while a switch reads attached, never the release command unless
** UNDOCK is releasing, never guidance after an undocking */
/* Verifies: SAF-005, SAF-008 */
static void Test_Sweep_NeverThrustWhileAttached(void)
{
    static const uint16 cmds[] = {GNC_APP_UNDOCK_ARM_CC, GNC_APP_UNDOCK_CC, GNC_APP_ABORT_CC, GNC_APP_GO_CC,
                                  GNC_APP_HOLD_CC, GNC_APP_UNDOCK_ARM_CC, GNC_APP_UNDOCK_CC, GNC_APP_UNDOCK_CC};
    uint32 s = 4711, i, thrust = 0, release = 0, guided = 0, undocks = 0, free_ = 0;
    bool   undocked = false;

    for (i = 0; i < 20000; i++)
    {
        const RCS_ActReqMsg_t *a;
        uint32                 r;

        if (i % 1000 == 0)
        {
            Docked();
            undocked = false;
        }
        s = s * 1664525u + 1013904223u;
        r = s >> 8;
        if (r % 23 == 0)
            GNC_T_Mech = ((r >> 5) % 3 == 0) ? 0 : (r >> 7) & MATED;
        if (r % 17 == 0)
            GNC_T_Command(cmds[(r >> 9) % 8]);
        GNC_T_Thc[0] = (r % 101 == 0) ? 1.0f : 0.0f;
        GNC_T_Nav.Status = (r % 13 == 0) ? GNC_T_ALL_VALID & ~NAV_STATUS_RELNAV_VALID : GNC_T_ALL_VALID;
        GNC_T_Nav.AttErr_B[0] = 0.1f * (float)((r >> 4) % 3);
        GNC_T_SetRange((float)((r >> 6) % 30));
        GNC_T_Step();

        a = GNC_T_LastAct();
        if (GNC_T_Mech != 0 && !GNC_T_ActIsZero(a))
            thrust++;
        if (a->MechCmd != 0 && (a->GncPhase != GNC_APP_PHASE_UNDOCK || GNC_T_Mech == 0))
            release++;
        if (a->GncPhase == GNC_APP_PHASE_UNDOCK)
        {
            undocks += !undocked;
            undocked = true;
        }
        if (undocked && (a->GncPhase == GNC_APP_PHASE_CORRECT || a->GncPhase == GNC_APP_PHASE_APPROACH))
            guided++;
        free_ += undocked && !GNC_T_ActIsZero(a);
    }
    UtAssert_UINT32_EQ(thrust, 0);
    UtAssert_UINT32_EQ(release, 0);
    UtAssert_UINT32_EQ(guided, 0);
    UtAssert_True(undocks > 5 && free_ > 100, "the sweep undocked %u times and fired in %u cycles",
                  (unsigned int)undocks, (unsigned int)free_);
}

void GNC_T_AddUndockTests(void)
{
    UtTest_Add(Test_Arm_OnlyWhenHardMated, NULL, NULL, "Undock: ARM only when docked at hard mate");
    UtTest_Add(Test_Undock_NeedsArm, NULL, NULL, "Undock: UNDOCK needs ARM, then commands the hooks open");
    UtTest_Add(Test_Undock_RefusedIfHardMateGone, NULL, NULL, "Undock: UNDOCK refused without the hard-mate switch");
    UtTest_Add(Test_Arm_ExpiresAndIsCancelled, NULL, NULL, "Undock: the arming expires; HOLD, GO and ABORT cancel it");
    UtTest_Add(Test_Commands_WrongLength, NULL, NULL, "Undock: commands of the wrong length do nothing");
    UtTest_Add(Test_Releasing_NoThrustUntilBothSwitchesClear, NULL, NULL, "Undock: no thrust until both switches clear");
    UtTest_Add(Test_Releasing_TimesOutToDocked, NULL, NULL, "Undock: hooks that do not open time out to DOCKED");
    UtTest_Add(Test_Coasting_NoThrustForTheCoastTime, NULL, NULL, "Undock: no thrust for the coast time after release");
    UtTest_Add(Test_Backing_OpeningSpeedGrowsWithRange, NULL, NULL, "Undock: the opening speed grows with range");
    UtTest_Add(Test_Backing_WithoutNavHoldsAttitudeOnly, NULL, NULL, "Undock: without nav only attitude is held");
    UtTest_Add(Test_Burn_EndsInIdleWhenDriftIsSafe, NULL, NULL, "Undock: the burn ends in IDLE on a safe drift");
    UtTest_Add(Test_Burn_StopsAtTheCapAndReportsUnsafe, NULL, NULL, "Undock: the burn stops at the cap and reports it");
    UtTest_Add(Test_Abort_WhileAttachedStaysDocked, NULL, NULL, "Undock: ABORT while attached stays docked");
    UtTest_Add(Test_Abort_AfterReleaseRetreats, NULL, NULL, "Undock: ABORT after release retreats at once");
    UtTest_Add(Test_NavNeverValid_Retreats, NULL, NULL, "Undock: no relative nav after release retreats");
    UtTest_Add(Test_Sticks_TakeOverAfterRelease, NULL, NULL, "Undock: sticks take over after release");
    UtTest_Add(Test_HoldAndGo_Refused, NULL, NULL, "Undock: HOLD and GO refused");
    UtTest_Add(Test_Monitors_CountFromBackingOn, NULL, NULL, "Undock: monitors count once control has started");
    UtTest_Add(Test_Sweep_NeverThrustWhileAttached, NULL, NULL, "Undock: sweep, never thrust while attached");
}
