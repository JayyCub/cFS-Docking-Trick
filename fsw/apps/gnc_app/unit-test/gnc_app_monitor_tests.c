/* SPDX-License-Identifier: Apache-2.0 */
/*
** Cycle robustness (bad cycle length, unreadable table) and the FDIR
** outputs README "FDIR role" lists: TlmStaleSec, UnderDeliveryStreak,
** OverspeedStreak, CorridorStreak, AttLossStreak, the NAV_INVALID flag, and the LC sample
** request that closes each cycle.
*/
#include "gnc_app_test_utils.h"

#include <math.h>
#include <string.h>

static const GNC_APP_StateTlm_t *St(void) { return GNC_T_LastState(); }

/* ---------------------------------------------------------------- */
/* Bad cycle length                                                  */
/* ---------------------------------------------------------------- */

/* README: GNC answers every NAV_SOLUTION, coasting when the cycle length is
** out of range, so the lock-step is never left waiting */
/* Verifies: FSW-GNC-009 */
static void Test_BadDt_AnswersWithOneZeroRequestAndEvent(void)
{
    const float bad[] = {0.0f, 0.005f, 0.0099f, 1.01f, 5.0f, -0.2f, NAN, INFINITY};
    uint32      i;

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    for (i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
    {
        uint32 before = GNC_T_ActCount;

        GNC_T_Nav.CycleDt_s       = bad[i];
        GNC_T_Nav.ClosingSpeed_ms = 0.3f; /* would command a brake if the cycle were flown */
        GNC_T_Step();
        UtAssert_True(GNC_T_ActCount == before + 1, "case %u: exactly one ACT_REQ", (unsigned int)i);
        UtAssert_True(GNC_T_LastAct()->Seq == GNC_T_Seq, "case %u: Seq echoed", (unsigned int)i);
        UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "case %u: coast", (unsigned int)i);
        UtAssert_True(GNC_T_LastAct()->GncPhase == GNC_APP_PHASE_CORRECT, "case %u: phase echoed", (unsigned int)i);
    }
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_DT_EID), 8);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_BAD_DT_EID], CFE_EVS_EventType_ERROR);
    /* the skipped cycles publish no STATE and no LC request (documented behaviour) */
    UtAssert_UINT32_EQ(GNC_T_StateCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LcCount, 2);
}

/* The limits themselves are valid cycle lengths */
/* Verifies: FSW-GNC-009 */
static void Test_BadDt_LimitsAreAccepted(void)
{
    GNC_T_SetupInit();
    GNC_T_Nav.CycleDt_s = 0.01f;
    GNC_T_Step();
    GNC_T_Nav.CycleDt_s = 1.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_DT_EID), 0);
    UtAssert_UINT32_EQ(GNC_T_StateCount, 2);
}

/* GNC sends the BAD_DT event every time; EVS's first-8 filter (registered in
** Init, checked in the Init tests) is what silences the 9th and later */
/* Verifies: FSW-GNC-009 */
static void Test_BadDt_EveryBadCycleSendsEventForEvsToFilter(void)
{
    GNC_T_SetupInit();
    GNC_T_Nav.CycleDt_s = 0.0f;
    GNC_T_StepN(12);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_DT_EID), 12);
    UtAssert_UINT32_EQ(GNC_T_ActCount, 12);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->Seq, GNC_T_Seq);
}

/* ---------------------------------------------------------------- */
/* Table unavailable                                                 */
/* ---------------------------------------------------------------- */

/* README: coasting when "the parameter table cannot be read" */
/* Verifies: FSW-GNC-009 */
static void Test_TableUnreadable_AnswersWithOneZeroRequest(void)
{
    uint32 i;

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(3);
    UT_ResetState(UT_KEY(CFE_TBL_ReleaseAddress));

    GNC_T_TblStatus = CFE_TBL_ERR_NEVER_LOADED;
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    for (i = 0; i < 12; i++)
    {
        uint32 before = GNC_T_ActCount;
        GNC_T_Step();
        UtAssert_True(GNC_T_ActCount == before + 1, "cycle %u: one ACT_REQ", (unsigned int)i);
        UtAssert_True(GNC_T_LastAct()->Seq == GNC_T_Seq && GNC_T_ActIsZero(GNC_T_LastAct()), "cycle %u: zero, Seq echoed",
                      (unsigned int)i);
    }
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 12);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_TBL_ERR_EID], CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 0);
    UtAssert_NULL(GNC_APP_Data.ParamTblPtr);
    UtAssert_UINT32_EQ(GNC_APP_Data.HkTlm.CycleCount, 15);

    /* the table comes back: control resumes at once */
    GNC_T_TblStatus = CFE_SUCCESS;
    GNC_T_Step();
    UtAssert_True(!GNC_T_ActIsZero(GNC_T_LastAct()), "control resumes");
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 1);
}

/* A table update activated by CFE_TBL_Manage is reported once and flown at once */
/* Verifies: FSW-GEN-004 */
static void Test_TableUpdated_ReportedOnceAndUsed(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Tbl.MaxLatSpeed = 0.01f; /* "the new image" */
    GNC_T_TblStatus       = CFE_TBL_INFO_UPDATED;
    GNC_T_Nav.PortPos_D[0]    = 2.5f;
    GNC_T_Nav.LateralOffset_m = 2.5f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_UPD_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_TBL_ERR_EID), 0);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[0], -12000.0 * (0.01 - 0.00035), 0.5, "new gain in use");
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_TBL_ReleaseAddress)), 1);
}

/* ---------------------------------------------------------------- */
/* HK: TlmStaleSec and link events                                   */
/* ---------------------------------------------------------------- */

/* README FDIR table: HK TlmStaleSec counts 1 Hz periods with no SIM_STATE, only
** once the link has been up */
/* Verifies: FSW-GNC-012 */
static void Test_TlmStaleSec_CountsHkPeriodsWithoutSimState(void)
{
    GNC_T_SetupInit();

    /* a cFS that boots before the simulation is not an outage */
    GNC_APP_SendHk();
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 0);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_LINK_UP, 0);

    GNC_T_Step();
    GNC_APP_SendHk(); /* a SIM_STATE arrived in this period */
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 0);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_LINK_UP, GNC_APP_FLAG_LINK_UP);

    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 1);
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 2);
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 3);

    GNC_T_Step(); /* link back */
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 0);
}

/* HK keeps being published with no SIM_STATE at all (it is LC's input) */
/* Verifies: FSW-GNC-012 */
static void Test_TlmStaleSec_HkStillPublishedWithoutSimState(void)
{
    uint32 i;

    GNC_T_SetupInit();
    GNC_T_Step();
    for (i = 0; i < 6; i++)
        GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_HkCount, 6);
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 5);
}

/* A returning SIM_STATE after 2 s or more of silence is reported once; a
** one-second blip is not */
/* Verifies: FSW-GNC-012 */
static void Test_LinkRestored_EventOnlyAfterTwoSecondsOrMore(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    GNC_APP_SendHk();
    GNC_APP_SendHk(); /* stale = 1 */
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_LINK_INF_EID), 0);

    GNC_APP_SendHk();
    GNC_APP_SendHk();
    GNC_APP_SendHk(); /* stale = 2 */
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_LINK_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_LINK_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_LINK_INF_EID), "after 2 s") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_LINK_INF_EID));
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_LINK_INF_EID), 1);
}

/* The staleness counter stops at its maximum instead of wrapping to zero
** (white-box: seeds the counter in GNC_APP_Data, which gnc_app.h exports) */
/* Verifies: FSW-GNC-012 */
static void Test_TlmStaleSec_SaturatesInsteadOfWrapping(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    GNC_APP_Data.HkTlm.TlmStaleSec = 0xFFFFFFFFu;
    GNC_APP_SendHk();
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.TlmStaleSec, 0xFFFFFFFFu);
}

/* ---------------------------------------------------------------- */
/* Overspeed streak                                                  */
/* ---------------------------------------------------------------- */

/* README FDIR: STATE OverspeedStreak, cycles above the approach envelope
** (0.36 m/s at 50 m) in APPROACH or HOLD */
/* Verifies: FSW-GNC-011 */
static void Test_OverspeedStreak_CountsConsecutiveCyclesAboveEnvelope(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    GNC_T_SetRange(50.0f);

    GNC_T_Nav.ClosingSpeed_ms = 0.30f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 0);

    GNC_T_Nav.ClosingSpeed_ms = 0.40f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 1);
    GNC_T_StepN(4);
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 5);

    GNC_T_Nav.ClosingSpeed_ms = 0.35f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 0);
}

/* The envelope is range dependent: 0.15 m/s inside 10 m */
/* Verifies: FSW-GNC-011 */
static void Test_OverspeedStreak_EnvelopeTightensWithRange(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    GNC_T_SetRange(5.0f);
    GNC_T_Nav.ClosingSpeed_ms = 0.2f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 1);
    GNC_T_Nav.ClosingSpeed_ms = 0.14f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 0);

    /* beyond the last breakpoint the limit stays flat at 0.36 m/s; at/below the first it is 0.15 m/s */
    GNC_T_SetRange(5000.0f);
    GNC_T_Nav.ClosingSpeed_ms = 0.37f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 1);
    GNC_T_SetRange(0.0f);
    GNC_T_Nav.ClosingSpeed_ms = 0.16f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 2); /* 0.16 > 0.15 m/s at the first breakpoint, second cycle in a row */
}

/* In HOLD the streak counts too; in CORRECT, and without relative nav, it is zero */
/* Verifies: FSW-GNC-011 */
static void Test_OverspeedStreak_CountsInHoldNotInCorrectNorWithoutNav(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Nav.ClosingSpeed_ms = 0.5f;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 0);

    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 3);

    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->OverspeedStreak, 0);
}

/* ---------------------------------------------------------------- */
/* Corridor streak and IN_CORRIDOR                                   */
/* ---------------------------------------------------------------- */

/* README FDIR: STATE CorridorStreak, cycles outside the 15 deg cone inside 20 m */
/* Verifies: FSW-GNC-011 */
static void Test_CorridorStreak_CountsCyclesOutsideConeInsideCheckRange(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);

    /* 15 m: cone radius 4.02 m. 5 m offset is outside. */
    GNC_T_SetRange(15.0f);
    GNC_T_Nav.PortPos_D[0]    = 5.0f;
    GNC_T_Nav.LateralOffset_m = 5.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->CorridorStreak, 1);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_IN_CORRIDOR, 0);
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->CorridorStreak, 4);

    /* back in the cone */
    GNC_T_Nav.PortPos_D[0]    = 3.0f;
    GNC_T_Nav.LateralOffset_m = 3.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->CorridorStreak, 0);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_IN_CORRIDOR, GNC_APP_FLAG_IN_CORRIDOR);

    /* out again, but at 25 m the check does not apply (range >= 20 m) */
    GNC_T_SetRange(25.0f);
    GNC_T_Nav.PortPos_D[0]    = 8.0f;
    GNC_T_Nav.LateralOffset_m = 8.0f;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->CorridorStreak, 0);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_IN_CORRIDOR, 0); /* 25 m cone radius is 6.7 m: still outside it */
}

/* Not counted in IDLE (guidance inhibited) nor without relative nav */
/* Verifies: FSW-GNC-011 */
static void Test_CorridorStreak_NotCountedInIdleOrWithoutNav(void)
{
    GNC_T_SetupInit();
    GNC_T_SetRange(15.0f);
    GNC_T_Nav.PortPos_D[0]    = 5.0f;
    GNC_T_Nav.LateralOffset_m = 5.0f;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->CorridorStreak, 0);

    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->CorridorStreak, 1);
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->CorridorStreak, 0);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_IN_CORRIDOR, 0);
}

/* ---------------------------------------------------------------- */
/* Loss of attitude control                                          */
/* ---------------------------------------------------------------- */

#define ATT_RAD(deg) ((deg)*0.01745329f)

/* STATE AttLossStreak: cycles with any axis, either sign, above 12 deg */
/* Verifies: FSW-GNC-016 */
static void Test_AttLossStreak_CountsOnAnyAxisOnceSettled(void)
{
    uint32 axis;

    for (axis = 0; axis < 3; axis++)
    {
        GNC_T_SetupInit();
        GNC_T_Command(GNC_APP_GO_CC);
        GNC_T_Step(); /* on attitude: settled */

        GNC_T_Nav.AttErr_B[axis] = ATT_RAD(11.9f);
        GNC_T_StepN(3);
        UtAssert_UINT32_EQ(St()->AttLossStreak, 0);

        GNC_T_Nav.AttErr_B[axis] = ATT_RAD(-12.1f);
        GNC_T_StepN(4);
        UtAssert_UINT32_EQ(St()->AttLossStreak, 4);
        GNC_T_Nav.AttErr_B[axis] = ATT_RAD(170.0f);
        GNC_T_Step();
        UtAssert_UINT32_EQ(St()->AttLossStreak, 5);

        GNC_T_Nav.AttErr_B[axis] = ATT_RAD(8.0f); /* back under the limit, still armed */
        GNC_T_Step();
        UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
        GNC_T_Nav.AttErr_B[axis] = ATT_RAD(13.0f);
        GNC_T_Step();
        UtAssert_UINT32_EQ(St()->AttLossStreak, 1);
    }
}

/* A flight starts up to 24 deg off: nothing counts until it is within 6 deg */
/* Verifies: FSW-GNC-016 */
static void Test_AttLossStreak_NotCountedBeforeAttitudeSettles(void)
{
    GNC_T_SetupInit();
    GNC_T_Nav.AttErr_B[0] = ATT_RAD(24.0f);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(20);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
    GNC_T_Nav.AttErr_B[0] = ATT_RAD(5.9f);
    GNC_T_Step();
    GNC_T_Nav.AttErr_B[0] = ATT_RAD(24.0f);
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 2);
}

/* A turn rate above 2.5 deg/s counts under guidance before the attitude settles too */
/* Verifies: FSW-GNC-016 */
static void Test_AttLossStreak_CountsTurnRateBeforeSettling(void)
{
    uint32 axis;

    for (axis = 0; axis < 3; axis++)
    {
        GNC_T_SetupInit();
        GNC_T_Nav.AttErr_B[0] = ATT_RAD(24.0f);
        GNC_T_Command(GNC_APP_GO_CC);
        GNC_T_Nav.AngRate_B[axis] = ATT_RAD(2.4f);
        GNC_T_StepN(3);
        UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
        GNC_T_Nav.AngRate_B[axis] = ATT_RAD(-2.6f);
        GNC_T_StepN(5);
        UtAssert_UINT32_EQ(St()->AttLossStreak, 5);
        GNC_T_Command(GNC_APP_ABORT_CC);
        GNC_T_Step();
        UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
    }
}

/* Verifies: FSW-GNC-016 */
static void Test_AttLossStreak_InvalidAttitudeRestartsButKeepsArmed(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Nav.AttErr_B[1] = ATT_RAD(40.0f);
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 3);
    GNC_T_Nav.Status &= ~NAV_STATUS_ATT_VALID;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
    GNC_T_Nav.Status |= NAV_STATUS_ATT_VALID;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 2);
}

/* Counted in HOLD; not after an ABORT, and a GO then has to settle again */
/* Verifies: FSW-GNC-016 */
static void Test_AttLossStreak_DisarmedOutsideGuidance(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_Nav.AttErr_B[2] = ATT_RAD(30.0f);
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 2);

    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
    GNC_APP_Data.Phase = GNC_PHASE_IDLE; /* the retreat is over */
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(St()->AttLossStreak, 0);
}

/* Losing a relative solution that was good counts, on approach and in HOLD; one good cycle ends it */
/* Verifies: FSW-FDP-003, FSW-GNC-011 */
static void Test_NavLostStreak_CountsUnderGuidance(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->NavLostStreak, 0);

    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->NavLostStreak, 3);
    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(St()->NavLostStreak, 5);

    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->NavLostStreak, 0);

    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(2);
    UtAssert_UINT32_EQ(St()->NavLostStreak, 2);
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->NavLostStreak, 0);
}

/* GO before NAV has converged is no loss: nothing counts until the solution has been good once */
/* Verifies: FSW-FDP-003 */
static void Test_NavLostStreak_NotBeforeFirstSolution(void)
{
    GNC_T_SetupInit();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(St()->NavLostStreak, 0);
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(15);
    UtAssert_UINT32_EQ(St()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(St()->NavLostStreak, 0);
}

/* ---------------------------------------------------------------- */
/* Under-delivery streak                                             */
/* ---------------------------------------------------------------- */

/* One cycle of the health check: RCS reports it commanded Pz for the last
** cycle, the IMU then measures dv over this one */
static void HealthCycle(float AchievedPz, float MeasuredDv)
{
    GNC_T_SendThrusterCmd(GNC_T_Seq, 0.0f, 0.0f, AchievedPz);
    GNC_T_Nav.DeltaV_B[2] = MeasuredDv;
    GNC_T_Step();
}

/* README FDIR: UnderDeliveryStreak, consecutive cycles where the measured axial dv
** came in under 50 % of what RCS commanded the cycle before */
/* Verifies: FSW-GNC-011 */
static void Test_UnderDelivery_StreakCountsAndRecovers(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();

    HealthCycle(3600.0f, 0.05f); /* 0.30 m/s predicted, 0.05 measured */
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);
    HealthCycle(3600.0f, 0.14f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 2);
    HealthCycle(3600.0f, 0.00f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 3);
    HealthCycle(3600.0f, 0.16f); /* 53 %: healthy */
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
    HealthCycle(3600.0f, 0.30f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
}

/* A retreat (negative) burn is judged the same way, and the wrong sign counts as none */
/* Verifies: FSW-GNC-011 */
static void Test_UnderDelivery_NegativeBurnsAndWrongSign(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    HealthCycle(-3600.0f, -0.30f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
    HealthCycle(-3600.0f, 0.10f); /* thrusters pushed the wrong way */
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);
}

/* A burn under 5 mm/s is not judged; no THRUSTER_CMD, a gap in Seq, a missing
** IMU measurement or an answer for another Seq all drop the baseline */
/* Verifies: FSW-GNC-011 */
static void Test_UnderDelivery_NotJudgedWithoutAUsableBaseline(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);

    HealthCycle(36.0f, 0.0f); /* 3 mm/s predicted: too small */
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);

    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);
    GNC_T_Step(); /* RCS never answered this cycle */
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);

    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);
    GNC_T_SendThrusterCmd(GNC_T_Seq, 0.0f, 0.0f, 3600.0f);
    GNC_T_Seq += 5; /* sim time passed that no command covered */
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);

    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 1);
    GNC_T_Nav.Status &= ~NAV_STATUS_DV_VALID;
    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
    GNC_T_Nav.Status |= NAV_STATUS_DV_VALID;

    GNC_T_SendThrusterCmd(GNC_T_Seq + 9, 0.0f, 0.0f, 3600.0f); /* answers some other cycle */
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
}

/* A THRUSTER_CMD before any cycle has run is ignored */
/* Verifies: FSW-GNC-011 */
static void Test_UnderDelivery_ThrusterCmdBeforeFirstCycleIgnored(void)
{
    GNC_T_SetupInit();
    GNC_T_SendThrusterCmd(0, 0.0f, 0.0f, 3600.0f);
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0);
}

/* The published streak is 16 bits and saturates at 65535 */
/* Verifies: FSW-GNC-011 */
static void Test_UnderDelivery_StreakSaturatesAt65535(void)
{
    uint32 i;

    GNC_T_SetupInit();
    GNC_T_Step();
    for (i = 0; i < 65545; i++)
        HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0xFFFF);
    HealthCycle(3600.0f, 0.0f);
    UtAssert_UINT32_EQ(St()->UnderDeliveryStreak, 0xFFFF);
}

/* ---------------------------------------------------------------- */
/* NAV_INVALID flag and event                                        */
/* ---------------------------------------------------------------- */

/* README FDIR: STATE Flags NAV_INVALID; "NAV usable or lost reported once per transition" */
/* Verifies: FSW-GNC-008, FSW-GNC-011 */
static void Test_NavInvalid_FlagAndOneEventPerTransition(void)
{
    GNC_T_SetupInit();
    GNC_T_Step();
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_NAV_INVALID, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_NAV_INF_EID), 0);

    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(4);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_NAV_INVALID, GNC_APP_FLAG_NAV_INVALID);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_NAV_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_NAV_INF_EID], CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_NAV_INF_EID), "NOT usable") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_NAV_INF_EID));

    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(4);
    UtAssert_UINT32_EQ(St()->Flags & GNC_APP_FLAG_NAV_INVALID, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_NAV_INF_EID), 2);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_NAV_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_NAV_INF_EID), "usable") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_NAV_INF_EID));
}

/* The same flag in HK, and the CONTACT flag once capture is sensed */
/* Verifies: FSW-GNC-011 */
static void Test_HkFlags_NavInvalidAndContact(void)
{
    GNC_T_SetupInit();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_NAV_INVALID, GNC_APP_FLAG_NAV_INVALID);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_CONTACT, 0);

    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_Step();
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.Flags & GNC_APP_FLAG_CONTACT, GNC_APP_FLAG_CONTACT);
    UtAssert_UINT32_EQ(GNC_T_LastHk.Phase, GNC_APP_PHASE_DOCKED);
}

/* ---------------------------------------------------------------- */
/* LC sample request                                                 */
/* ---------------------------------------------------------------- */

/* Each cycle-rate actionpoint is requested once per control cycle in every phase, after ACT_REQ and STATE */
/* Verifies: FSW-GNC-013 */
static void Test_LcSample_OncePerCycleInEveryPhase(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_StepN(2); /* IDLE */
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_StepN(2); /* CORRECT */
    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_StepN(2); /* HOLD */
    GNC_T_Command(GNC_APP_ABORT_CC);
    GNC_T_StepN(2); /* DEPART (-> IDLE) */
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    GNC_T_StepN(2); /* DOCKED */

    UtAssert_UINT32_EQ(GNC_T_LcCount, 20);
    UtAssert_UINT32_EQ(GNC_T_ActCount, 10);
    UtAssert_UINT32_EQ(GNC_T_StateCount, 10);
    UtAssert_UINT32_EQ(GNC_T_PrevLc.Payload.StartIndex, 1);
    UtAssert_UINT32_EQ(GNC_T_PrevLc.Payload.EndIndex, 5);
    UtAssert_UINT32_EQ(GNC_T_LastLc.Payload.StartIndex, 7);
    UtAssert_UINT32_EQ(GNC_T_LastLc.Payload.EndIndex, 7);
}

/* HK wakeups and commands do not send LC requests */
/* Verifies: FSW-GNC-013 */
static void Test_LcSample_NotSentByHkOrCommands(void)
{
    GNC_T_SetupInit();
    GNC_APP_SendHk();
    GNC_T_Command(GNC_APP_NOOP_CC);
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_UINT32_EQ(GNC_T_LcCount, 0);
}

/* ---------------------------------------------------------------- */
/* SIM_STATE and THRUSTER_CMD bookkeeping                            */
/* ---------------------------------------------------------------- */

/* STATE carries DriftSafeRange_m every cycle, in every phase: the closest
** approach of a free drift to the target port. At rest it is the current
** port distance; with relative motion it is the CW-propagated minimum; it is
** 0 when NAV cannot support the estimate. */
/* Verifies: SAF-007 */
static void Test_DriftSafeRange_PublishedEveryCycle(void)
{
    uint32 i;

    GNC_T_SetupInit();
    GNC_T_SetRange(50.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(St()->DriftSafeRange_m, 50.0, 0.01, "at rest: the port distance");
    GNC_T_SetRange(12.0f);
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(St()->DriftSafeRange_m, 12.0, 0.01, "tracks the range");

    /* 0.1 m/s along the V-bar: the free drift moves the port; the closest approach is a finite, positive number */
    GNC_T_Nav.CmVel_L[0] = 0.1f;
    GNC_T_Step();
    UtAssert_True(isfinite(St()->DriftSafeRange_m) && St()->DriftSafeRange_m > 0.0f && St()->DriftSafeRange_m != 12.0f,
                  "drifting: %.2f m", (double)St()->DriftSafeRange_m);

    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(St()->DriftSafeRange_m, 0.0, 1e-6, "0 without relative nav");
    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_Nav.Status &= ~NAV_STATUS_ATT_VALID;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(St()->DriftSafeRange_m, 0.0, 1e-6, "0 without attitude");

    GNC_T_Nav.Status |= NAV_STATUS_ATT_VALID;
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Mech = SIMLINK_MECH_CAPTURE;
    for (i = 0; i < 3; i++)
    {
        GNC_T_Step();
        UtAssert_True(St()->DriftSafeRange_m > 0.0f, "published in DOCKED too");
    }
    UtAssert_UINT32_EQ(GNC_T_StateCount, 8);
}

/* HK SimStateCount counts SIM_STATEs, CycleCount counts NAV solutions run */
/* Verifies: FSW-GNC-012 */
static void Test_Hk_CountsSimStatesAndCycles(void)
{
    const float z[3] = {0, 0, 0};

    GNC_T_SetupInit();
    GNC_T_SendSimState(5, z, z, 0);
    GNC_T_SendSimState(6, z, z, 0);
    GNC_T_Step();
    GNC_APP_SendHk();
    UtAssert_UINT32_EQ(GNC_T_LastHk.SimStateCount, 3);
    UtAssert_UINT32_EQ(GNC_T_LastHk.CycleCount, 1);
}

void GNC_T_AddMonitorTests(void)
{
    UtTest_Add(Test_BadDt_AnswersWithOneZeroRequestAndEvent, NULL, NULL, "Robustness: out-of-range cycle length yields one zero ACT_REQ and a BAD_DT event");
    UtTest_Add(Test_BadDt_LimitsAreAccepted, NULL, NULL, "Robustness: cycle length limits 0.01 s and 1.0 s accepted");
    UtTest_Add(Test_BadDt_EveryBadCycleSendsEventForEvsToFilter, NULL, NULL, "Robustness: every bad cycle sends BAD_DT (EVS filters after 8)");
    UtTest_Add(Test_TableUnreadable_AnswersWithOneZeroRequest, NULL, NULL, "Robustness: unreadable table yields one zero ACT_REQ and TBL_ERR");
    UtTest_Add(Test_TableUpdated_ReportedOnceAndUsed, NULL, NULL, "Table: update reported once and used");
    UtTest_Add(Test_TlmStaleSec_CountsHkPeriodsWithoutSimState, NULL, NULL, "HK: TlmStaleSec counts periods without SIM_STATE");
    UtTest_Add(Test_TlmStaleSec_HkStillPublishedWithoutSimState, NULL, NULL, "HK: published with no SIM_STATE");
    UtTest_Add(Test_LinkRestored_EventOnlyAfterTwoSecondsOrMore, NULL, NULL, "HK: link-restored event only after 2 s");
    UtTest_Add(Test_TlmStaleSec_SaturatesInsteadOfWrapping, NULL, NULL, "HK: TlmStaleSec saturates");
    UtTest_Add(Test_OverspeedStreak_CountsConsecutiveCyclesAboveEnvelope, NULL, NULL, "FDIR: OverspeedStreak counts cycles above the envelope");
    UtTest_Add(Test_OverspeedStreak_EnvelopeTightensWithRange, NULL, NULL, "FDIR: OverspeedStreak envelope follows range");
    UtTest_Add(Test_OverspeedStreak_CountsInHoldNotInCorrectNorWithoutNav, NULL, NULL, "FDIR: OverspeedStreak in HOLD, not CORRECT or without nav");
    UtTest_Add(Test_CorridorStreak_CountsCyclesOutsideConeInsideCheckRange, NULL, NULL, "FDIR: CorridorStreak inside 20 m outside the cone");
    UtTest_Add(Test_CorridorStreak_NotCountedInIdleOrWithoutNav, NULL, NULL, "FDIR: CorridorStreak not counted in IDLE or without nav");
    UtTest_Add(Test_AttLossStreak_CountsOnAnyAxisOnceSettled, NULL, NULL, "FDIR: AttLossStreak on any axis once settled");
    UtTest_Add(Test_AttLossStreak_NotCountedBeforeAttitudeSettles, NULL, NULL, "FDIR: AttLossStreak not counted before settling");
    UtTest_Add(Test_AttLossStreak_CountsTurnRateBeforeSettling, NULL, NULL, "FDIR: AttLossStreak on turn rate before settling");
    UtTest_Add(Test_AttLossStreak_InvalidAttitudeRestartsButKeepsArmed, NULL, NULL, "FDIR: AttLossStreak and invalid attitude");
    UtTest_Add(Test_AttLossStreak_DisarmedOutsideGuidance, NULL, NULL, "FDIR: AttLossStreak disarmed outside guidance");
    UtTest_Add(Test_UnderDelivery_StreakCountsAndRecovers, NULL, NULL, "FDIR: UnderDeliveryStreak counts and recovers");
    UtTest_Add(Test_UnderDelivery_NegativeBurnsAndWrongSign, NULL, NULL, "FDIR: UnderDeliveryStreak negative burns, wrong sign");
    UtTest_Add(Test_UnderDelivery_NotJudgedWithoutAUsableBaseline, NULL, NULL, "FDIR: UnderDeliveryStreak not judged without a baseline");
    UtTest_Add(Test_UnderDelivery_ThrusterCmdBeforeFirstCycleIgnored, NULL, NULL, "FDIR: THRUSTER_CMD before the first cycle ignored");
    UtTest_Add(Test_UnderDelivery_StreakSaturatesAt65535, NULL, NULL, "FDIR: UnderDeliveryStreak saturates at 65535");
    UtTest_Add(Test_NavLostStreak_CountsUnderGuidance, NULL, NULL, "FDIR: NavLostStreak counts a lost solution under guidance");
    UtTest_Add(Test_NavLostStreak_NotBeforeFirstSolution, NULL, NULL, "FDIR: NavLostStreak waits for a first good solution");
    UtTest_Add(Test_NavInvalid_FlagAndOneEventPerTransition, NULL, NULL, "FDIR: NAV_INVALID flag, one event per transition");
    UtTest_Add(Test_HkFlags_NavInvalidAndContact, NULL, NULL, "HK flags: NAV_INVALID and CONTACT");
    UtTest_Add(Test_LcSample_OncePerCycleInEveryPhase, NULL, NULL, "LC: one sample request per cycle in every phase");
    UtTest_Add(Test_LcSample_NotSentByHkOrCommands, NULL, NULL, "LC: none from HK or commands");
    UtTest_Add(Test_DriftSafeRange_PublishedEveryCycle, NULL, NULL, "STATE: DriftSafeRange_m published every cycle");
    UtTest_Add(Test_Hk_CountsSimStatesAndCycles, NULL, NULL, "HK: SimStateCount and CycleCount");
}
