/* SPDX-License-Identifier: Apache-2.0 */
/*
** The phase machine (README "Phases"), driven only by NAV_SOLUTION cycles,
** SIM_STATE hardware readings and ground commands.
*/
#include "gnc_app_test_utils.h"

#include <string.h>

/* STATE carries the phase that was in effect for the cycle */
static uint32 StatePhase(void)
{
    return GNC_T_LastState()->Phase;
}

static void AssertPhaseEvent(const char *Text, const char *Label)
{
    uint32 i;
    bool   found = false;

    for (i = 0; i < GNC_T_EventTotal && i < GNC_T_MAX_EVENTS; i++)
        if (GNC_T_Events[i].EventID == GNC_APP_PHASE_INF_EID && strstr(GNC_T_Events[i].Text, Text) != NULL)
            found = true;
    UtAssert_True(found, "phase event \"%s\" sent (%s)", Text, Label);
}

/* ---------------------------------------------------------------- */
/* IDLE and GO                                                       */
/* ---------------------------------------------------------------- */

/* README "Phases": IDLE: no thrust; boots with the abort latch set. Nothing a
** NAV solution says (range, speed, offset, attitude error) produces thrust. */
/* Verifies: SAF-001, FSW-GNC-001, FSW-GNC-009 */
static void Test_Idle_AfterBootCommandsNoThrust(void)
{
    uint32 i;

    GNC_T_SetupInit();
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_Nav.LateralOffset_m = 3.0f;
    GNC_T_Nav.PortPos_D[0]    = 3.0f;
    GNC_T_Nav.AttErr_B[0]     = 0.2f;
    GNC_T_Nav.AngRate_B[1]    = 0.05f;

    for (i = 0; i < 20; i++)
    {
        GNC_T_Step();
        UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "cycle %u ACT_REQ is zero in IDLE", (unsigned int)i);
        UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_IDLE);
    }
    UtAssert_UINT32_EQ(GNC_T_ActCount, 20);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 0);
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_ABORT_LATCH, GNC_APP_FLAG_ABORT_LATCH);
}

/* README "Phases": IDLE, left by GO */
/* Verifies: FSW-GNC-002, SAF-001 */
static void Test_Go_FromIdleEntersCorrect(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();

    GNC_T_Command(GNC_APP_GO_CC);

    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_ABORT_LATCH, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_GO_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_GO_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdCount, 1);

    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_CORRECT);
}

/* ---------------------------------------------------------------- */
/* CORRECT -> APPROACH                                               */
/* ---------------------------------------------------------------- */

/* README: CORRECT, left by "lateral gate plus settle gate, to APPROACH" */
/* Verifies: FSW-GNC-003 */
static void Test_Correct_ToApproachAfterSettleGate(void)
{
    uint32 n;

    GNC_T_SetupInit();
    n = GNC_T_Tbl.EntrySettleCycles;
    GNC_T_Command(GNC_APP_GO_CC);

    GNC_T_StepN(n - 1);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(GNC_T_LastState()->SettleCounter, n - 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 0);

    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_LastState()->SettleCounter, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 1);
    AssertPhaseEvent("CORRECT \xe2\x86\x92 APPROACH", "settle gate met");
}

/* The gate follows the table, not a fixed number of cycles */
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleCyclesComeFromTable(void)
{
    GNC_T_SetupInit();
    GNC_T_Tbl.EntrySettleCycles = 3;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
}

static void SpoilLateral(NAV_SolutionMsg_t *n)  { n->LateralOffset_m = 0.06f; n->PortPos_D[0] = 0.06f; }
static void SpoilLateralAtLimit(NAV_SolutionMsg_t *n) { n->LateralOffset_m = 0.05f; n->PortPos_D[0] = 0.05f; }
static void SpoilVelX(NAV_SolutionMsg_t *n)     { n->PortVel_D[0] = 0.02f; }
static void SpoilVelY(NAV_SolutionMsg_t *n)     { n->PortVel_D[1] = -0.02f; }
static void SpoilRateX(NAV_SolutionMsg_t *n)    { n->AngRate_B[0] = 0.02f; }
static void SpoilRateY(NAV_SolutionMsg_t *n)    { n->AngRate_B[1] = -0.02f; }
static void SpoilRateZ(NAV_SolutionMsg_t *n)    { n->AngRate_B[2] = 0.02f; }
static void SpoilRelNav(NAV_SolutionMsg_t *n)   { n->Status &= ~NAV_STATUS_RELNAV_VALID; }
static void SpoilAtt(NAV_SolutionMsg_t *n)      { n->Status &= ~NAV_STATUS_ATT_VALID; }
static void SpoilRate(NAV_SolutionMsg_t *n)     { n->Status &= ~NAV_STATUS_RATE_VALID; }

/* One bad cycle restarts the count; the gate then needs the full run again */
static void SettleRestartsAfter(void (*Spoil)(NAV_SolutionMsg_t *), const char *What)
{
    NAV_SolutionMsg_t good;
    uint32            n;

    GNC_T_SetupInit();
    n = GNC_T_Tbl.EntrySettleCycles;
    GNC_T_Command(GNC_APP_GO_CC);
    good = GNC_T_Nav;

    GNC_T_StepN(n - 2);
    UtAssert_UINT32_EQ(GNC_T_LastState()->SettleCounter, n - 2);

    Spoil(&GNC_T_Nav);
    GNC_T_Step();
    UtAssert_True(GNC_T_LastState()->SettleCounter == 0, "%s: settle count restarted", What);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);

    GNC_T_Nav = good;
    GNC_T_StepN(n - 1);
    UtAssert_True(StatePhase() == GNC_APP_PHASE_CORRECT, "%s: still CORRECT after %u good cycles", What,
                  (unsigned int)(n - 1));
    GNC_T_Step();
    UtAssert_True(StatePhase() == GNC_APP_PHASE_APPROACH, "%s: APPROACH after the full run", What);
}

/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnLateralOffset(void)    { SettleRestartsAfter(SpoilLateral, "lateral offset 6 cm"); }
/* the gate is strict: exactly 5 cm is not "within 5 cm" */
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnLateralOffsetAtLimit(void) { SettleRestartsAfter(SpoilLateralAtLimit, "lateral offset 5 cm"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnLateralVelocityX(void) { SettleRestartsAfter(SpoilVelX, "lateral velocity X"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnLateralVelocityY(void) { SettleRestartsAfter(SpoilVelY, "lateral velocity Y"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnBodyRateX(void)        { SettleRestartsAfter(SpoilRateX, "body rate X"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnBodyRateY(void)        { SettleRestartsAfter(SpoilRateY, "body rate Y"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsOnBodyRateZ(void)        { SettleRestartsAfter(SpoilRateZ, "body rate Z"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsWhenRelNavInvalid(void)  { SettleRestartsAfter(SpoilRelNav, "relative nav invalid"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsWhenAttitudeInvalid(void){ SettleRestartsAfter(SpoilAtt, "attitude invalid"); }
/* Verifies: FSW-GNC-003 */
static void Test_Correct_SettleRestartsWhenRateInvalid(void)    { SettleRestartsAfter(SpoilRate, "rate invalid"); }

/* ---------------------------------------------------------------- */
/* APPROACH -> CORRECT                                               */
/* ---------------------------------------------------------------- */

/* README: APPROACH, "corridor ... revert to CORRECT". Allowed offset is
** range x tan(15 deg); the revert fires beyond 90 % of it. At 10 m that is
** 2.41 m. */
/* Verifies: FSW-GNC-004 */
static void Test_Approach_RevertsToCorrectOutsideCorridor(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    GNC_T_SetRange(10.0f);
    GNC_T_Nav.LateralOffset_m = 2.3f; /* inside 0.9 x 2.68 = 2.41 m */
    GNC_T_Nav.PortPos_D[0]    = 2.3f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    GNC_T_Nav.LateralOffset_m = 2.5f; /* outside */
    GNC_T_Nav.PortPos_D[0]    = 2.5f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    AssertPhaseEvent("APPROACH \xe2\x86\x92 CORRECT", "corridor exit");
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_CORRECT);
}

/* The corridor never collapses below MinAllowedLateral_m near the port: at
** 0.2 m range the allowed radius is 0.15 m (x0.9 = 0.135) */
/* Verifies: FSW-GNC-004 */
static void Test_Approach_CorridorHasMinimumRadiusNearPort(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();

    GNC_T_SetRange(0.2f);
    GNC_T_Nav.LateralOffset_m = 0.12f; /* beyond 0.2*tan(15)=0.054 but inside the 0.15 m floor */
    GNC_T_Nav.PortPos_D[0]    = 0.12f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    GNC_T_Nav.LateralOffset_m = 0.14f;
    GNC_T_Nav.PortPos_D[0]    = 0.14f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
}

/* README: "corridor or attitude revert to CORRECT": 6 deg on any axis */
static void AttitudeRevertOnAxis(uint32 Axis)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();

    GNC_T_Nav.AttErr_B[Axis] = 0.1f; /* 5.73 deg: inside */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    GNC_T_Nav.AttErr_B[Axis] = -0.12f; /* 6.88 deg, either sign: outside */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    AssertPhaseEvent("APPROACH \xe2\x86\x92 CORRECT", "attitude error");
}

/* Verifies: FSW-GNC-004 */
static void Test_Approach_RevertsOnPitchError(void) { AttitudeRevertOnAxis(0); }
/* Verifies: FSW-GNC-004 */
static void Test_Approach_RevertsOnYawError(void)   { AttitudeRevertOnAxis(1); }
/* Verifies: FSW-GNC-004 */
static void Test_Approach_RevertsOnRollError(void)  { AttitudeRevertOnAxis(2); }

/* After a revert, the settle gate has to be passed again */
/* Verifies: FSW-GNC-004, FSW-GNC-003 */
static void Test_Approach_RevertThenResettleReturnsToApproach(void)
{
    uint32 n;

    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    n = GNC_T_Tbl.EntrySettleCycles;

    GNC_T_Nav.AttErr_B[0] = 0.12f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);

    GNC_T_Nav.AttErr_B[0] = 0.0f;
    GNC_T_StepN(n - 1);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
}

/* ---------------------------------------------------------------- */
/* Hold points                                                       */
/* ---------------------------------------------------------------- */

/* README: two autonomous hold points stop the approach for a GO. The braking
** lookahead v^2/(2a) + 2 v dt (0.189 m/s^2) starts the stop early: at 0.3 m/s
** the trigger is 20 m + 0.358 m. */
/* Verifies: FSW-GNC-006 */
static void Test_HoldPoint1_StopsApproachWithBrakingLookahead(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;

    GNC_T_SetRange(25.0f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    GNC_T_SetRange(20.5f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 0);

    GNC_T_SetRange(20.3f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT2_INF_EID), 0);
    AssertPhaseEvent("APPROACH \xe2\x86\x92 HOLD", "hold point 1");
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLDPT1_INF_EID), "HOLD POINT 1") != NULL, "event text: %s",
                  GNC_T_LastText(GNC_APP_HOLDPT1_INF_EID));
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_HOLDPT1_ARMED, 0);
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_HOLDPT2_ARMED, GNC_APP_FLAG_HOLDPT2_ARMED);

    /* the stop is commanded on the cycle the hold is entered: -0.3 m/s x 12000 kg */
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -3600.0, 0.5, "braking impulse");
}

/* A faster approach starts braking farther out */
/* Verifies: FSW-GNC-006 */
static void Test_HoldPoint1_LookaheadGrowsWithClosingSpeed(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();

    GNC_T_SetRange(21.0f);
    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    GNC_T_Nav.ClosingSpeed_ms = 0.6f; /* 0.952 + 0.24 m of braking distance */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
}

/* A receding vehicle (negative closing speed) has no braking distance */
/* Verifies: FSW-GNC-006 */
static void Test_HoldPoint1_NegativeClosingSpeedAddsNoLookahead(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    GNC_T_SetRange(19.9f);
    GNC_T_Nav.ClosingSpeed_ms = -0.5f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD); /* inside the point: stops */

    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    GNC_T_SetRange(20.1f);
    GNC_T_Nav.ClosingSpeed_ms = -0.5f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
}

/* An approach from outside hold point 0 stops there once, then at hold point 1 as usual */
/* Verifies: FSW-GNC-006, FSW-GNC-018 */
static void Test_HoldPoint0_StopsALongApproachOnce(void)
{
    uint32 n;

    GNC_T_SetupInit();
    n = GNC_T_Tbl.EntrySettleCycles;
    GNC_T_SetRange(235.0f);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(n + 1);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_SetRange(220.5f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    GNC_T_SetRange(220.3f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT0_INF_EID), 1);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLDPT0_INF_EID), "awaiting GO") != NULL, "auto_go.py can answer it");

    /* Drifting out and back in while GO settles does not arm it again */
    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_SetRange(222.0f);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(n + 1);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    GNC_T_SetRange(219.0f);
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT0_INF_EID), 1);
    /* still the outer speed cap */
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * GNC_T_Tbl.MaxCloseSpeed, 0.5, "outer cap");

    GNC_T_SetRange(19.9f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 1);
}

/* An approach that starts inside it never stops there, and waits for navigation before deciding */
/* Verifies: FSW-GNC-018 */
static void Test_HoldPoint0_SkippedWhenStartedInside(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    UtAssert_UINT32_EQ(GNC_APP_Data.HoldPt0, GNC_HOLDPT0_SKIPPED);
    GNC_T_StepN(20);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT0_INF_EID), 0);

    GNC_T_SetupInit();
    GNC_T_SetRange(235.0f);
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(GNC_APP_Data.HoldPt0, GNC_HOLDPT0_UNDECIDED);
    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_APP_Data.HoldPt0, GNC_HOLDPT0_ARMED);

    /* ABORT then GO starts a new approach, decided where Dragon is then */
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_APP_Data.Phase = GNC_PHASE_IDLE; /* the retreat is over */
    GNC_T_SetRange(100.0f);
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_UINT32_EQ(GNC_APP_Data.HoldPt0, GNC_HOLDPT0_UNDECIDED);
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_APP_Data.HoldPt0, GNC_HOLDPT0_SKIPPED);
}

/* GO releases the hold; hold point 1 does not fire again in the same approach */
/* Verifies: FSW-GNC-006, FSW-GNC-002, FSW-GNC-005 */
static void Test_HoldPoint1_FiresAtMostOncePerApproach(void)
{
    uint32 n;

    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    n = GNC_T_Tbl.EntrySettleCycles;
    GNC_T_SetRange(20.3f);
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);

    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_CORRECT);
    /* GO from HOLD does not re-arm the hold points (only ABORT + GO does) */
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_HOLDPT1_ARMED, 0);

    GNC_T_StepN(n);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    /* inner cap after hold point 1: 0.10 m/s, not the 0.30 m/s outer cap, at 20.3 m */
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * GNC_T_Tbl.MaxCloseSpeed_Inner, 0.5, "inner cap");
    GNC_T_StepN(10);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 1);
}

/* After hold point 1, the inner cap (0.10 m/s) applies at 20 m */
/* Verifies: FSW-GNC-005, FSW-GNC-006 */
static void Test_HoldPoint2_StopsAtInnerPointAndOnlyOnce(void)
{
    uint32 n;

    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    n = GNC_T_Tbl.EntrySettleCycles;
    GNC_T_SetRange(20.3f);
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_Step();
    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(n);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);

    /* hold point 2 at 3 m, speed 0.1 m/s: trigger 3 + 0.0265 + 0.04 = 3.0665 m */
    GNC_T_Nav.ClosingSpeed_ms = 0.1f;
    GNC_T_SetRange(3.2f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    GNC_T_SetRange(3.05f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT2_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_HOLDPT2_ARMED, 0);

    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(n + 5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT2_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 1);
}

/* A hold point of 0 is disabled */
/* Verifies: FSW-GNC-006 */
static void Test_HoldPoints_ZeroDisablesThem(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    GNC_T_SetRange(1.0f);
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_APPROACH);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT1_INF_EID), 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLDPT2_INF_EID), 0);
}

/* ABORT + GO is a scenario reset: both hold points are armed again */
/* Verifies: FSW-GNC-006, SAF-002 */
static void Test_HoldPoints_RearmedByAbortThenGo(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();
    GNC_T_SetRange(20.3f);
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);

    GNC_T_Command(GNC_APP_ABORT_CC);
    /* let DEPART finish: 0.1 m/s delivered, free drift safe at 20 m */
    GNC_T_Nav.DeltaV_B[2] = -0.12f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & (GNC_APP_FLAG_HOLDPT1_ARMED | GNC_APP_FLAG_HOLDPT2_ARMED),
                       GNC_APP_FLAG_HOLDPT1_ARMED | GNC_APP_FLAG_HOLDPT2_ARMED);
}

/* ---------------------------------------------------------------- */
/* HOLD                                                              */
/* ---------------------------------------------------------------- */

/* README: HOLD is left only by GO or ABORT; autonomous gates do not override it */
/* Verifies: FSW-GNC-002 */
static void Test_Hold_StaysUntilGo(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_HOLD_CC);

    GNC_T_StepN(40); /* a settled vehicle that would pass every APPROACH gate */
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 0);

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
}

/* README "Phases": HOLD station-keeps at the range captured on entry */
/* Verifies: FSW-GNC-007 */
static void Test_Hold_StationKeepsAtRangeCapturedOnEntry(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_SetRange(50.0f);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 1);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "station-keep at 50.00 m") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));

    /* on station: nothing to do */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 0.0, 0.001, "on station");

    /* 2 m too far out: close at AxialHoldKp x 2 m = 0.04 m/s */
    GNC_T_SetRange(52.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * 0.04, 0.5, "walk back in");
    /* 2 m too close: back off */
    GNC_T_SetRange(48.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * 0.04, 0.5, "walk back out");
    /* far off: capped at MaxHoldSpeed */
    GNC_T_SetRange(80.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * GNC_T_Tbl.MaxHoldSpeed, 0.5, "capped closing");
    GNC_T_SetRange(10.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * GNC_T_Tbl.MaxHoldSpeed, 0.5, "capped opening");
    /* drifting at 0.1 m/s toward the port: damp it as well */
    GNC_T_SetRange(50.0f);
    GNC_T_Nav.ClosingSpeed_ms = 0.1f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -1200.0, 0.5, "damp drift");
}

/* HOLD commanded while NAV has no usable relative solution: the range is
** captured once NAV becomes valid, and nothing translates meanwhile */
/* Verifies: FSW-GNC-007, FSW-GNC-008 */
static void Test_Hold_WithInvalidNavCapturesRangeWhenNavBecomesValid(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();

    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "no usable relative nav") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 1);

    GNC_T_Nav.ClosingSpeed_ms = 0.2f;
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 1); /* nothing captured yet */
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 0.0, 0.001, "no translation without relative nav");

    /* NAV converges at 70 m: that is the hold range */
    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_SetRange(70.0f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 2);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "station-keep at 70.00 m") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 0.0, 0.001, "on the captured range");

    GNC_T_SetRange(72.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 12000.0 * 0.04, 0.5, "holds 70 m");
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 2); /* captured once only */
}

/* ---------------------------------------------------------------- */
/* ABORT and DEPART                                                  */
/* ---------------------------------------------------------------- */

static void ToCorrect(void)  { GNC_T_Command(GNC_APP_GO_CC); GNC_T_StepN(3); }
static void ToApproach(void) { GNC_T_GoToApproach(); }
static void ToHold(void)     { GNC_T_Command(GNC_APP_GO_CC); GNC_T_Step(); GNC_T_Command(GNC_APP_HOLD_CC); GNC_T_Step(); }
static void ToManual(void)   { GNC_T_Command(GNC_APP_GO_CC); GNC_T_Step(); GNC_T_Thc[2] = 0.9f; GNC_T_Step(); GNC_T_Thc[2] = 0.0f; }

/* README: ABORT "from any undocked phase goes to DEPART" */
static void AbortFrom(void (*Enter)(void), uint32 ExpectPhase, const char *Label)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    Enter();
    UtAssert_True(StatePhase() == ExpectPhase, "%s: entered phase %u", Label, (unsigned int)ExpectPhase);

    GNC_T_Command(GNC_APP_ABORT_CC);

    GNC_APP_SendHk();
    UtAssert_True(GNC_T_LastHk.Phase == GNC_APP_PHASE_DEPART, "%s: phase DEPART after ABORT", Label);
    UtAssert_True((GNC_T_LastHk.Flags & GNC_APP_FLAG_ABORT_LATCH) != 0, "%s: abort latched", Label);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_ABORT_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_ABORT_INF_EID], CFE_EVS_EventType_CRITICAL);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_ABORT_INF_EID), "collision-avoidance") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_ABORT_INF_EID));

    /* and the next cycle really retreats: along -Z of the docking frame */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_True(GNC_T_LastAct()->LinImpulse_Ns[2] < 0.0f, "%s: retreat along -Z", Label);
}

/* Verifies: SAF-002 */
static void Test_Abort_FromCorrectStartsDepart(void)  { AbortFrom(ToCorrect, GNC_APP_PHASE_CORRECT, "CORRECT"); }
/* Verifies: SAF-002 */
static void Test_Abort_FromApproachStartsDepart(void) { AbortFrom(ToApproach, GNC_APP_PHASE_APPROACH, "APPROACH"); }
/* Verifies: SAF-002 */
static void Test_Abort_FromHoldStartsDepart(void)     { AbortFrom(ToHold, GNC_APP_PHASE_HOLD, "HOLD"); }
/* Verifies: SAF-002 */
static void Test_Abort_FromManualStartsDepart(void)   { AbortFrom(ToManual, GNC_APP_PHASE_MANUAL, "MANUAL"); }

/* ABORT in IDLE only latches; ABORT during DEPART lets the manoeuvre continue */
/* Verifies: SAF-002, SAF-004 */
static void Test_Abort_InIdleAndDepartOnlyLatch(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_ABORT_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_ABORT_INF_EID), "thrust inhibited") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_ABORT_INF_EID));
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_IDLE);

    ToCorrect();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    GNC_T_Command(GNC_APP_ABORT_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_ABORT_INF_EID), "manoeuvre continues") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_ABORT_INF_EID));
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
}

/* ABORT with the parameter table unreadable still starts DEPART (event
** without the retreat figure) */
/* Verifies: SAF-002 */
static void Test_Abort_WithTableUnavailableStillStartsDepart(void)
{
    GNC_T_SetupInit();
    ToApproach();
    GNC_T_TblStatus = CFE_TBL_ERR_NEVER_LOADED;
    GNC_T_Command(GNC_APP_ABORT_CC);

    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_ABORT_INF_EID), 1);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_ABORT_INF_EID), "retreat") == NULL, "no retreat figure: %s",
                  GNC_T_LastText(GNC_APP_ABORT_INF_EID));
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_DEPART);
}

/* README "Phases": DEPART is left by completion; here the nominal case: 0.10 m/s
** delivered and the free drift passively safe (>= 10 m) -> IDLE, latch kept */
/* Verifies: SAF-003, SAF-002, SAF-004 */
static void Test_Depart_EndsInIdleWhenRetreatDeliveredAndDriftSafe(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToApproach();
    GNC_T_Command(GNC_APP_ABORT_CC);

    /* first retreat cycle: nothing delivered yet, so the full CamDeltaV is requested */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * 0.10, 0.5, "0.10 m/s retreat");
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[0], 0.0, 0.001, "straight back");

    /* 0.09 m/s measured: not enough */
    GNC_T_Nav.DeltaV_B[2] = -0.09f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 0);
    /* the remainder (0.01) is below one step: a step is requested instead */
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * GNC_T_Tbl.CamStep_ms, 0.5, "minimum step");

    GNC_T_Nav.DeltaV_B[2] = -0.02f; /* 0.11 delivered in total */
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_CAM_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_CAM_INF_EID), "passively safe") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_CAM_INF_EID));
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "coast once the manoeuvre is done");

    /* SAF-004: no approach thrust until GO */
    GNC_T_Nav.DeltaV_B[2] = 0.0f;
    GNC_T_Nav.ClosingSpeed_ms = 0.2f;
    GNC_T_StepN(10);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust after the abort until GO");
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_ABORT_LATCH, GNC_APP_FLAG_ABORT_LATCH);

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    UtAssert_True(!GNC_T_ActIsZero(GNC_T_LastAct()), "thrust resumes after GO");
}

/* Passive safety is judged on the predicted free drift: 5 m from the port is
** not safe, so the retreat keeps stepping past 0.10 m/s */
/* Verifies: SAF-003 */
static void Test_Depart_ContinuesWhileDriftNotSafe(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_SetRange(5.0f);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_ABORT_CC);

    GNC_T_Step();
    GNC_T_Nav.DeltaV_B[2] = -0.12f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 0);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * GNC_T_Tbl.CamStep_ms, 0.5, "keeps stepping");
    UtAssert_DoubleCmpAbs(GNC_T_LastState()->DriftSafeRange_m, 5.0, 0.01, "drift stays 5 m off");

    /* the 0.30 m/s cap ends it, reported as an ERROR (not safe) */
    GNC_T_Nav.DeltaV_B[2] = -0.2f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_CAM_INF_EID], CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_CAM_INF_EID), "NOT SAFE") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_CAM_INF_EID));
}

/* Relative nav invalid: passive safety cannot be judged, so the retreat is the
** full CamMaxDeltaV (0.30 m/s) and ends only when that has been delivered */
/* Verifies: SAF-003 */
static void Test_Depart_WithoutRelativeNavRetreatsFullCapThenEnds(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    GNC_T_Command(GNC_APP_ABORT_CC);

    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -12000.0 * 0.30, 0.5, "0.30 m/s requested");

    GNC_T_Nav.DeltaV_B[2] = -0.15f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART); /* 0.15 m/s: past CamDeltaV, but nav is blind */
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 0);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE); /* 0.30 m/s delivered */
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_CAM_INF_EID), "unknown (no NAV)") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_CAM_INF_EID));
    UtAssert_DoubleCmpAbs(GNC_T_LastState()->DriftSafeRange_m, 0.0, 0.0001, "no drift estimate without NAV");
}

/* FINDING (SAF-003 says DEPART ends "only when" the delivered-dv conditions
** hold): gnc_app.c also ends DEPART after CamMaxCycles (300 cycles = 60 s)
** whatever has been delivered. With the IMU giving no dv and no retreat
** achieved the manoeuvre is cut at 300 cycles, reported as an ERROR.
** The test documents the code. */
static void Test_Depart_EndsAtCamMaxCyclesWhateverWasDelivered(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Tbl.CamMaxCycles = 4;
    ToCorrect();
    GNC_T_Command(GNC_APP_ABORT_CC);

    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
}

/* Without an accelerometer (DvValid false) the retreat is counted from the
** impulse RCS reports it commanded */
/* Verifies: SAF-003 */
static void Test_Depart_CountsAchievedImpulseWhenImuInvalid(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Nav.Status &= ~NAV_STATUS_DV_VALID;
    GNC_T_Command(GNC_APP_ABORT_CC);

    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    GNC_T_SendThrusterCmd(GNC_T_Seq, 0.0f, 0.0f, -600.0f); /* only 0.05 m/s achieved */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DEPART);
    GNC_T_SendThrusterCmd(GNC_T_Seq, 0.0f, 0.0f, -720.0f); /* 0.06 more: 0.11 total */
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CAM_INF_EID), 1);
    UtAssert_DoubleCmpAbs(GNC_T_LastState()->CamDv_ms, 0.11, 0.001, "delivered retreat in STATE");
}

/* The retreat direction follows the attitude when it is known (180 deg about X
** turns body -Z docking-axis retreat into +Z of the body), and is straight
** back along body -Z when attitude is not valid */
/* Verifies: SAF-002 */
static void Test_Depart_DirectionUsesAttitudeOnlyWhenValid(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Nav.AttQuat_L[0] = 1.0f;
    GNC_T_Nav.AttQuat_L[3] = 0.0f;
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], +1200.0, 1.0, "body +Z with a flipped attitude");

    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Nav.AttQuat_L[0] = 1.0f;
    GNC_T_Nav.AttQuat_L[3] = 0.0f;
    GNC_T_Nav.Status &= ~NAV_STATUS_ATT_VALID;
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], -1200.0, 1.0, "body -Z without attitude");
}

/* GO and HOLD are refused during DEPART; a retreat is never silently cancelled */
/* Verifies: FSW-GNC-014 */
static void Test_Depart_RefusesGoAndHold(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();

    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_GO_INF_EID), "GO rejected") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_GO_INF_EID));
    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "HOLD rejected") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.CmdErrCount, 2);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_DEPART);
}

/* ---------------------------------------------------------------- */
/* HOLD while the abort latch is set                                 */
/* ---------------------------------------------------------------- */

/* After boot (latch set) a HOLD is recorded but nothing fires until GO */
/* Verifies: SAF-004, SAF-001 */
static void Test_Hold_WhileAbortLatchedRecordsHoldButInhibitsThrust(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    GNC_T_Command(GNC_APP_HOLD_CC);

    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 2); /* the hold, then "inhibited until GO" */
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "no thrust until GO") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_HOLD);

    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_Nav.AttErr_B[1]     = 0.05f;
    GNC_T_StepN(10);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust in HOLD while the latch is set");

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    UtAssert_True(!GNC_T_ActIsZero(GNC_T_LastAct()), "GO authorises thrust");
}

/* The same after an ABORT has run its course */
/* Verifies: SAF-004 */
static void Test_Hold_AfterAbortRecordsHoldButInhibitsThrust(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Nav.DeltaV_B[2] = -0.12f;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_IDLE);

    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_Nav.DeltaV_B[2]     = 0.0f;
    GNC_T_Nav.ClosingSpeed_ms = 0.2f;
    GNC_T_StepN(5);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_HOLD);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "HOLD after ABORT does not thrust");
}

/* ---------------------------------------------------------------- */
/* MANUAL                                                            */
/* ---------------------------------------------------------------- */

static void ToIdle(void) { GNC_T_Step(); }
static void ToDepart(void) { GNC_T_Command(GNC_APP_GO_CC); GNC_T_Step(); GNC_T_Command(GNC_APP_ABORT_CC); GNC_T_Step(); }

static void TakeoverFrom(void (*Enter)(void), const char *Label, float *Stick, float Value)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    Enter();
    GNC_T_ClearCaptures();

    *Stick = Value;
    GNC_T_Step();
    UtAssert_True(StatePhase() == GNC_APP_PHASE_MANUAL, "%s: MANUAL at deflection %.2f", Label, (double)Value);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_MANUAL_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_MANUAL_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 1);
    AssertPhaseEvent("\xe2\x86\x92 MANUAL", Label);
}

/* Verifies: SAF-006 */
static void Test_Manual_TakeoverFromIdleOnThc(void)     { TakeoverFrom(ToIdle, "IDLE", &GNC_T_Thc[0], 0.6f); }
/* Verifies: SAF-006 */
static void Test_Manual_TakeoverFromCorrectOnThc(void)  { TakeoverFrom(ToCorrect, "CORRECT", &GNC_T_Thc[1], -0.6f); }
/* Verifies: SAF-006 */
static void Test_Manual_TakeoverFromApproachOnThc(void) { TakeoverFrom(ToApproach, "APPROACH", &GNC_T_Thc[2], 0.9f); }
/* Verifies: SAF-006 */
static void Test_Manual_TakeoverFromHoldOnRhc(void)     { TakeoverFrom(ToHold, "HOLD", &GNC_T_Rhc[0], 0.7f); }
/* Verifies: SAF-006 */
static void Test_Manual_TakeoverFromDepartOnRhc(void)   { TakeoverFrom(ToDepart, "DEPART", &GNC_T_Rhc[1], -0.7f); }
/* Verifies: SAF-006 */
static void Test_Manual_TakeoverOnRollStick(void)       { TakeoverFrom(ToCorrect, "CORRECT roll", &GNC_T_Rhc[2], 1.0f); }

/* The threshold is HcTakeoverThreshold (0.5): at it, no takeover; beyond it, yes */
/* Verifies: SAF-006 */
static void Test_Manual_ThresholdIsStrict(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Thc[0] = 0.5f;
    GNC_T_Rhc[2] = -0.5f;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
    GNC_T_Thc[0] = 0.51f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_MANUAL);
}

/* A deflection reported with a different Seq than the NAV solution is stale
** and is not acted on */
/* Verifies: SAF-006 */
static void Test_Manual_IgnoresSticksFromAnotherCycle(void)
{
    const float thc[3] = {0.9f, 0.0f, 0.0f};
    const float zero[3] = {0.0f, 0.0f, 0.0f};

    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_SendSimState(GNC_T_Seq + 1, thc, zero, 0);
    GNC_T_Seq++;
    GNC_T_Nav.Seq = GNC_T_Seq + 7; /* the NAV solution answers a different SIM_STATE */
    GNC_APP_ProcessNavSolution(&GNC_T_Nav);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);
}

/* MANUAL is latched: releasing the sticks keeps it until GO (to CORRECT) or ABORT */
/* Verifies: SAF-006, FSW-GNC-002 */
static void Test_Manual_StaysLatchedUntilGoOrAbort(void)
{
    GNC_T_SetupInit();
    ToManual();
    GNC_T_StepN(10);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_MANUAL);

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT);

    GNC_T_Thc[0] = -0.9f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_MANUAL);
}

/* ---------------------------------------------------------------- */
/* DOCKED                                                            */
/* ---------------------------------------------------------------- */

/* README: DOCKED: capture latches engaged; all thrust inhibited */
/* Verifies: SAF-005 */
static void Test_Docked_CaptureInhibitsAllThrust(void)
{
    uint32 i;

    GNC_T_SetupInit();
    ToApproach();

    GNC_T_SetRange(0.3f);
    GNC_T_Nav.ClosingSpeed_ms = 0.1f;
    GNC_T_Nav.AttErr_B[0]     = 0.05f;
    GNC_T_Nav.PortPos_D[0]    = 0.02f;
    GNC_T_Nav.LateralOffset_m = 0.02f;
    GNC_T_Mech                = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();

    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_DOCKED);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust on capture");
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_CONTACT, GNC_APP_FLAG_CONTACT);
    AssertPhaseEvent("APPROACH \xe2\x86\x92 DOCKED", "capture");

    /* DOCKED holds even if the switch reading drops and a stick is moved */
    GNC_T_Mech   = 0;
    GNC_T_Thc[0] = 1.0f;
    for (i = 0; i < 10; i++)
    {
        GNC_T_Step();
        UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust while DOCKED");
    }
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_MANUAL_INF_EID), 0);
}

/* Capture is sensed from any phase, IDLE (latched) and HOLD included */
/* Verifies: SAF-005 */
static void Test_Docked_CaptureFromIdleAndHold(void)
{
    GNC_T_SetupInit();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);

    GNC_T_SetupInit();
    ToHold();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust");
}

/* Capture outranks a hand-controller deflection on the same cycle */
/* Verifies: SAF-005 */
static void Test_Docked_CaptureOutranksManualTakeover(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Mech   = SIMLINK_MECH_CAPTURE;
    GNC_T_Thc[0] = 1.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
}

/* HOLD and GO do not leave DOCKED */
/* Verifies: SAF-005, FSW-GNC-014 */
static void Test_Docked_HoldAndGoDoNotLeaveDocked(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();

    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "HOLD rejected") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_GO_INF_EID), "GO rejected") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_GO_INF_EID));
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
}

/* ABORT while captured only latches: the mechanism holds the vehicle */
/* Verifies: SAF-005, SAF-002 */
static void Test_Docked_AbortWhileCapturedOnlyLatches(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();

    GNC_T_Command(GNC_APP_ABORT_CC);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_ABORT_INF_EID), "while captured") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_ABORT_INF_EID));
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no retreat from a captured vehicle");
}

/* ABORT then GO on a docked vehicle with the capture switch still engaged:
** guidance is enabled for one command, but the next cycle senses the capture
** and returns to DOCKED with no thrust */
/* Verifies: SAF-005 */
static void Test_Docked_AbortThenGoWithCaptureStillEngagedReturnsToDocked(void)
{
    GNC_T_SetupInit();
    ToCorrect();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Command(GNC_APP_GO_CC);

    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "no thrust");
}

/* FINDING (README: DOCKED is "left by: cFS restart"): ABORT then GO sets the
** phase to CORRECT directly (gnc_app.c, GNC_APP_GO_CC branch of
** GNC_APP_ProcessCmd), so DOCKED is not sticky across ABORT+GO. If the
** capture switch reading is clear at that moment (it is latched in the real
** mechanism, so this needs a sensor dropout) GNC leaves DOCKED and flies the
** autopilot again. The test asserts the observed behaviour. */
static void Test_Docked_AbortThenGoWithCaptureReadingClearLeavesDocked(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    ToCorrect();
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_DOCKED);

    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Mech = 0;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(StatePhase(), GNC_APP_PHASE_CORRECT); /* observed: leaves DOCKED */
}

void GNC_T_AddPhaseTests(void)
{
    UtTest_Add(Test_Idle_AfterBootCommandsNoThrust, NULL, NULL, "Phase IDLE: no thrust after boot whatever NAV says");
    UtTest_Add(Test_Go_FromIdleEntersCorrect, NULL, NULL, "Phase: GO from IDLE enters CORRECT");
    UtTest_Add(Test_Correct_ToApproachAfterSettleGate, NULL, NULL, "Phase: CORRECT to APPROACH after the settle gate, with event");
    UtTest_Add(Test_Correct_SettleCyclesComeFromTable, NULL, NULL, "Phase: settle gate length comes from the table");
    UtTest_Add(Test_Correct_SettleRestartsOnLateralOffset, NULL, NULL, "Phase: settle gate restarts on lateral offset");
    UtTest_Add(Test_Correct_SettleRestartsOnLateralOffsetAtLimit, NULL, NULL, "Phase: settle gate lateral limit is strict");
    UtTest_Add(Test_Correct_SettleRestartsOnLateralVelocityX, NULL, NULL, "Phase: settle gate restarts on lateral velocity X");
    UtTest_Add(Test_Correct_SettleRestartsOnLateralVelocityY, NULL, NULL, "Phase: settle gate restarts on lateral velocity Y");
    UtTest_Add(Test_Correct_SettleRestartsOnBodyRateX, NULL, NULL, "Phase: settle gate restarts on body rate X");
    UtTest_Add(Test_Correct_SettleRestartsOnBodyRateY, NULL, NULL, "Phase: settle gate restarts on body rate Y");
    UtTest_Add(Test_Correct_SettleRestartsOnBodyRateZ, NULL, NULL, "Phase: settle gate restarts on body rate Z");
    UtTest_Add(Test_Correct_SettleRestartsWhenRelNavInvalid, NULL, NULL, "Phase: settle gate restarts when relative nav invalid");
    UtTest_Add(Test_Correct_SettleRestartsWhenAttitudeInvalid, NULL, NULL, "Phase: settle gate restarts when attitude invalid");
    UtTest_Add(Test_Correct_SettleRestartsWhenRateInvalid, NULL, NULL, "Phase: settle gate restarts when rate invalid");
    UtTest_Add(Test_Approach_RevertsToCorrectOutsideCorridor, NULL, NULL, "Phase: APPROACH reverts to CORRECT outside 90 percent of the cone");
    UtTest_Add(Test_Approach_CorridorHasMinimumRadiusNearPort, NULL, NULL, "Phase: corridor radius floor near the port");
    UtTest_Add(Test_Approach_RevertsOnPitchError, NULL, NULL, "Phase: APPROACH reverts on pitch error above 6 deg");
    UtTest_Add(Test_Approach_RevertsOnYawError, NULL, NULL, "Phase: APPROACH reverts on yaw error above 6 deg");
    UtTest_Add(Test_Approach_RevertsOnRollError, NULL, NULL, "Phase: APPROACH reverts on roll error above 6 deg");
    UtTest_Add(Test_Approach_RevertThenResettleReturnsToApproach, NULL, NULL, "Phase: after a revert APPROACH needs the settle gate again");
    UtTest_Add(Test_HoldPoint0_StopsALongApproachOnce, NULL, NULL, "Hold point 0: stops a long approach, once");
    UtTest_Add(Test_HoldPoint0_SkippedWhenStartedInside, NULL, NULL, "Hold point 0: skipped by a start inside it");
    UtTest_Add(Test_HoldPoint1_StopsApproachWithBrakingLookahead, NULL, NULL, "Hold point 1: stops in HOLD with braking lookahead");
    UtTest_Add(Test_HoldPoint1_LookaheadGrowsWithClosingSpeed, NULL, NULL, "Hold point 1: lookahead grows with closing speed");
    UtTest_Add(Test_HoldPoint1_NegativeClosingSpeedAddsNoLookahead, NULL, NULL, "Hold point 1: no lookahead for a receding vehicle");
    UtTest_Add(Test_HoldPoint1_FiresAtMostOncePerApproach, NULL, NULL, "Hold point 1: fires at most once per approach, GO resumes");
    UtTest_Add(Test_HoldPoint2_StopsAtInnerPointAndOnlyOnce, NULL, NULL, "Hold point 2: stops at 3 m, once");
    UtTest_Add(Test_HoldPoints_ZeroDisablesThem, NULL, NULL, "Hold points: 0 disables them");
    UtTest_Add(Test_HoldPoints_RearmedByAbortThenGo, NULL, NULL, "Hold points: re-armed by ABORT then GO");
    UtTest_Add(Test_Hold_StaysUntilGo, NULL, NULL, "Phase HOLD: stays until GO");
    UtTest_Add(Test_Hold_StationKeepsAtRangeCapturedOnEntry, NULL, NULL, "Phase HOLD: station-keeps at the captured range");
    UtTest_Add(Test_Hold_WithInvalidNavCapturesRangeWhenNavBecomesValid, NULL, NULL, "Phase HOLD: range captured when NAV becomes valid");
    UtTest_Add(Test_Abort_FromCorrectStartsDepart, NULL, NULL, "ABORT: CORRECT goes to DEPART");
    UtTest_Add(Test_Abort_FromApproachStartsDepart, NULL, NULL, "ABORT: APPROACH goes to DEPART");
    UtTest_Add(Test_Abort_FromHoldStartsDepart, NULL, NULL, "ABORT: HOLD goes to DEPART");
    UtTest_Add(Test_Abort_FromManualStartsDepart, NULL, NULL, "ABORT: MANUAL goes to DEPART");
    UtTest_Add(Test_Abort_InIdleAndDepartOnlyLatch, NULL, NULL, "ABORT: in IDLE or DEPART only latches");
    UtTest_Add(Test_Abort_WithTableUnavailableStillStartsDepart, NULL, NULL, "ABORT: starts DEPART with the table unreadable");
    UtTest_Add(Test_Depart_EndsInIdleWhenRetreatDeliveredAndDriftSafe, NULL, NULL, "DEPART: ends in IDLE after 0.10 m/s with safe drift; no thrust until GO");
    UtTest_Add(Test_Depart_ContinuesWhileDriftNotSafe, NULL, NULL, "DEPART: continues while drift unsafe, ends at 0.30 m/s");
    UtTest_Add(Test_Depart_WithoutRelativeNavRetreatsFullCapThenEnds, NULL, NULL, "DEPART: no relative nav retreats 0.30 m/s");
    UtTest_Add(Test_Depart_EndsAtCamMaxCyclesWhateverWasDelivered, NULL, NULL, "DEPART: ends at CamMaxCycles (FINDING vs SAF-003)");
    UtTest_Add(Test_Depart_CountsAchievedImpulseWhenImuInvalid, NULL, NULL, "DEPART: counts achieved impulse when IMU invalid");
    UtTest_Add(Test_Depart_DirectionUsesAttitudeOnlyWhenValid, NULL, NULL, "DEPART: direction uses attitude only when valid");
    UtTest_Add(Test_Depart_RefusesGoAndHold, NULL, NULL, "DEPART: GO and HOLD refused");
    UtTest_Add(Test_Hold_WhileAbortLatchedRecordsHoldButInhibitsThrust, NULL, NULL, "HOLD while latched: recorded, no thrust until GO");
    UtTest_Add(Test_Hold_AfterAbortRecordsHoldButInhibitsThrust, NULL, NULL, "HOLD after abort: recorded, no thrust until GO");
    UtTest_Add(Test_Manual_TakeoverFromIdleOnThc, NULL, NULL, "MANUAL: takeover from IDLE on THC");
    UtTest_Add(Test_Manual_TakeoverFromCorrectOnThc, NULL, NULL, "MANUAL: takeover from CORRECT on negative THC");
    UtTest_Add(Test_Manual_TakeoverFromApproachOnThc, NULL, NULL, "MANUAL: takeover from APPROACH on THC");
    UtTest_Add(Test_Manual_TakeoverFromHoldOnRhc, NULL, NULL, "MANUAL: takeover from HOLD on RHC");
    UtTest_Add(Test_Manual_TakeoverFromDepartOnRhc, NULL, NULL, "MANUAL: takeover from DEPART on RHC");
    UtTest_Add(Test_Manual_TakeoverOnRollStick, NULL, NULL, "MANUAL: takeover on the roll stick");
    UtTest_Add(Test_Manual_ThresholdIsStrict, NULL, NULL, "MANUAL: deflection at the threshold does not take over");
    UtTest_Add(Test_Manual_IgnoresSticksFromAnotherCycle, NULL, NULL, "MANUAL: sticks from another Seq are ignored");
    UtTest_Add(Test_Manual_StaysLatchedUntilGoOrAbort, NULL, NULL, "MANUAL: latched until GO");
    UtTest_Add(Test_Docked_CaptureInhibitsAllThrust, NULL, NULL, "DOCKED: capture inhibits all thrust");
    UtTest_Add(Test_Docked_CaptureFromIdleAndHold, NULL, NULL, "DOCKED: capture from IDLE and HOLD");
    UtTest_Add(Test_Docked_CaptureOutranksManualTakeover, NULL, NULL, "DOCKED: capture outranks manual takeover");
    UtTest_Add(Test_Docked_HoldAndGoDoNotLeaveDocked, NULL, NULL, "DOCKED: HOLD and GO rejected");
    UtTest_Add(Test_Docked_AbortWhileCapturedOnlyLatches, NULL, NULL, "DOCKED: ABORT only latches");
    UtTest_Add(Test_Docked_AbortThenGoWithCaptureStillEngagedReturnsToDocked, NULL, NULL, "DOCKED: ABORT+GO with capture engaged returns to DOCKED");
    UtTest_Add(Test_Docked_AbortThenGoWithCaptureReadingClearLeavesDocked, NULL, NULL, "DOCKED: ABORT+GO with capture reading clear leaves DOCKED (FINDING)");
}
