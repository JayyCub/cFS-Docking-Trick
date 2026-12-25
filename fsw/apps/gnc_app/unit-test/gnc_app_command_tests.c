/* SPDX-License-Identifier: Apache-2.0 */
/*
** Ground and RTS commands (README "Interfaces"): NOOP, RESET_COUNTERS, HOLD,
** GO, ABORT; an invalid function code; a wrong length for each.
*/
#include "gnc_app_test_utils.h"

#include <stdio.h>
#include <string.h>

static const GNC_APP_HkTlm_t *Hk(void)
{
    GNC_APP_SendHk();
    return &GNC_T_LastHk;
}

/* NOOP: counted, one INFORMATION event carrying the app version */
/* Verifies: FSW-GNC-014, FSW-GEN-005 */
static void Test_Noop_CountsAndReportsVersion(void)
{
    char want[64];

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_NOOP_CC);

    snprintf(want, sizeof(want), "GNC_APP: NOOP (ver %d.%d.%d)", GNC_APP_MAJOR_VERSION, GNC_APP_MINOR_VERSION,
             GNC_APP_REVISION);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_NOOP_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_NOOP_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_STRINGBUF_EQ(GNC_T_LastText(GNC_APP_NOOP_INF_EID), 64, want, sizeof(want));
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 0);
}

/* NOOP changes nothing else */
/* Verifies: FSW-GNC-014 */
static void Test_Noop_ChangesNoState(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_NOOP_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_PHASE_INF_EID), 0);
}

/* RESET_COUNTERS: zeroes the command counters and SimStateCount, keeps CycleCount,
** re-arms the EVS binary filters (BAD_DT and TBL_ERR) and reports */
/* Verifies: FSW-GNC-014, FSW-GNC-009 */
static void Test_ResetCounters_ZeroesCountersAndRearmsEventFilters(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_NOOP_CC);
    GNC_T_Command(99);
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 1);
    UtAssert_UINT32_EQ(Hk()->SimStateCount, 3);

    GNC_T_Command(GNC_APP_RESET_COUNTERS_CC);

    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_EVS_ResetAllFilters)), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_RST_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_RST_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 0);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 0);
    UtAssert_UINT32_EQ(Hk()->SimStateCount, 0);
    UtAssert_UINT32_EQ(Hk()->CycleCount, 3);
}

/* HOLD from a flying phase: accepted, phase HOLD, range captured, event */
/* Verifies: FSW-GNC-014, FSW-GNC-007 */
static void Test_Hold_AcceptedInFlyingPhaseCapturesRange(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_SetRange(42.0f);
    GNC_T_Step();

    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 2); /* GO and HOLD */
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 0);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_HOLD_INF_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_HOLD_INF_EID], CFE_EVS_EventType_INFORMATION);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_HOLD_INF_EID), "42.00 m") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_HOLD_INF_EID));
}

/* HOLD is refused only in DEPART and DOCKED (tested with those phases); it is
** accepted from MANUAL, HOLD and IDLE */
/* Verifies: FSW-GNC-014 */
static void Test_Hold_AcceptedFromManualAndFromHold(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Thc[0] = 0.9f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_MANUAL);

    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_HOLD);
    GNC_T_Command(GNC_APP_HOLD_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_HOLD);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 0);
}

/* GO: from HOLD and from MANUAL resumes at CORRECT; with guidance already active it is refused */
/* Verifies: FSW-GNC-014, FSW-GNC-002 */
static void Test_Go_AcceptedFromHoldAndManualRefusedWhenActive(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1);

    GNC_T_Command(GNC_APP_GO_CC); /* already in CORRECT */
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 1);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_GO_INF_EID], CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_GO_INF_EID), "already active (phase=1)") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_GO_INF_EID));

    GNC_T_Command(GNC_APP_HOLD_CC);
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 1);

    GNC_T_Thc[1] = -0.9f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_MANUAL);
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 1);
}

/* GO is refused while the vehicle turns faster than 0.3 deg/s on any axis, either
** sign, and whatever it would have released (abort latch, HOLD, MANUAL) stays.
** Once the turn stops, or with no valid rate to judge by, GO is accepted. */
/* Verifies: FSW-GNC-017 */
static void Test_Go_RefusedWhileTurning(void)
{
    uint32 axis;

    for (axis = 0; axis < 3; axis++)
    {
        GNC_T_SetupInit();
        GNC_T_Nav.AngRate_B[axis] = (axis == 1) ? -0.0056f : 0.0056f;
        GNC_T_Step();
        GNC_T_Command(GNC_APP_GO_CC);
        UtAssert_UINT32_EQ(Hk()->CmdErrCount, 1);
        UtAssert_UINT32_EQ(Hk()->CmdCount, 0);
        UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_IDLE);
        UtAssert_BOOL_TRUE(GNC_APP_Data.AbortLatch);
        UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_GO_INF_EID], CFE_EVS_EventType_ERROR);
        UtAssert_True(strstr(GNC_T_LastText(GNC_APP_GO_INF_EID), "turning at 0.32 deg/s") != NULL, "event: %s",
                      GNC_T_LastText(GNC_APP_GO_INF_EID));

        GNC_T_Nav.AngRate_B[axis] = 0.0048f;
        GNC_T_Step();
        GNC_T_Command(GNC_APP_GO_CC);
        UtAssert_UINT32_EQ(Hk()->CmdCount, 1);
        UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);

        GNC_T_Command(GNC_APP_HOLD_CC);
        GNC_T_Nav.AngRate_B[axis] = 0.02f;
        GNC_T_Step();
        GNC_T_Command(GNC_APP_GO_CC);
        UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_HOLD);
        UtAssert_UINT32_EQ(Hk()->CmdErrCount, 2);
    }

    GNC_T_SetupInit();
    GNC_T_Nav.AngRate_B[0] = 0.02f;
    GNC_T_Nav.Status &= ~NAV_STATUS_RATE_VALID;
    GNC_T_Step();
    GNC_T_Command(GNC_APP_GO_CC);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
}

/* ABORT counts as an accepted command in every phase */
/* Verifies: FSW-GNC-014, SAF-002 */
static void Test_Abort_IsCountedAndSetsLatch(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_ABORT_CC);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 2);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 0);
    UtAssert_UINT32_EQ(Hk()->Flags & GNC_APP_FLAG_ABORT_LATCH, GNC_APP_FLAG_ABORT_LATCH);
}

/* An undefined function code is counted and reported; nothing else happens */
/* Verifies: FSW-GNC-014 */
static void Test_InvalidFunctionCode_CountedAndReported(void)
{
    const uint16 codes[] = {5, 6, 99, 255};
    uint32       i;

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    for (i = 0; i < sizeof(codes) / sizeof(codes[0]); i++)
    {
        GNC_T_Command(codes[i]);
        UtAssert_True(GNC_T_EventCount(GNC_APP_CMD_CODE_ERR_EID) == i + 1, "event for code %u", codes[i]);
        UtAssert_True(Hk()->CmdErrCount == i + 1, "error counter for code %u", codes[i]);
    }
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_CMD_CODE_ERR_EID], CFE_EVS_EventType_ERROR);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_CMD_CODE_ERR_EID), "255") != NULL, "event: %s",
                  GNC_T_LastText(GNC_APP_CMD_CODE_ERR_EID));
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1); /* only the GO */
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
}

/* Wrong length: counted as an error, reported with the expected and actual size,
** and the command has no effect (checked on the state each command would change) */
static void WrongLength(uint16 Cc, size_t Size)
{
    char want[48];

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_Command(GNC_APP_GO_CC); /* active: error 1, a known baseline */
    GNC_T_ClearCaptures();

    GNC_T_CommandSized(Cc, Size);

    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CMD_LEN_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_CMD_LEN_ERR_EID], CFE_EVS_EventType_ERROR);
    snprintf(want, sizeof(want), "expected %zu got %zu", sizeof(GNC_APP_NoArgsCmd_t), Size);
    UtAssert_True(strstr(GNC_T_LastText(GNC_APP_CMD_LEN_ERR_EID), want) != NULL, "event \"%s\" has \"%s\"",
                  GNC_T_LastText(GNC_APP_CMD_LEN_ERR_EID), want);
    UtAssert_UINT32_EQ(Hk()->CmdErrCount, 2);
    UtAssert_UINT32_EQ(Hk()->CmdCount, 1);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_UINT32_EQ(Hk()->Flags & GNC_APP_FLAG_ABORT_LATCH, 0);
}

/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_Noop(void)    { WrongLength(GNC_APP_NOOP_CC, sizeof(GNC_APP_NoArgsCmd_t) + 4); }
/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_Reset(void)   { WrongLength(GNC_APP_RESET_COUNTERS_CC, sizeof(GNC_APP_NoArgsCmd_t) - 1); }
/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_Hold(void)    { WrongLength(GNC_APP_HOLD_CC, sizeof(GNC_APP_NoArgsCmd_t) + 1); }
/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_Go(void)      { WrongLength(GNC_APP_GO_CC, 0); }
/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_Abort(void)   { WrongLength(GNC_APP_ABORT_CC, sizeof(GNC_APP_NoArgsCmd_t) + 8); }

/* A GO of the wrong length must not clear the abort latch */
/* Verifies: FSW-GNC-014, SAF-001 */
static void Test_WrongLength_GoDoesNotReleaseAbortLatch(void)
{
    GNC_T_SetupInit();
    GNC_T_CommandSized(GNC_APP_GO_CC, sizeof(GNC_APP_NoArgsCmd_t) + 4);
    UtAssert_UINT32_EQ(Hk()->Flags & GNC_APP_FLAG_ABORT_LATCH, GNC_APP_FLAG_ABORT_LATCH);
    UtAssert_UINT32_EQ(Hk()->Phase, GNC_APP_PHASE_IDLE);
    GNC_T_Nav.ClosingSpeed_ms = 0.3f;
    GNC_T_StepN(3);
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "still no thrust");
}

/* An ABORT of the wrong length does not start a retreat */
/* Verifies: FSW-GNC-014 */
static void Test_WrongLength_AbortDoesNotStartDepart(void)
{
    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
    GNC_T_CommandSized(GNC_APP_ABORT_CC, 3);
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastState()->Phase, GNC_APP_PHASE_CORRECT);
}

/* The one wrong-size case for an unknown code: the code error wins (no length check) */
/* Verifies: FSW-GNC-014 */
static void Test_InvalidCodeWithWrongLengthReportsCodeError(void)
{
    GNC_T_SetupInit();
    GNC_T_CommandSized(77, 3);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CMD_CODE_ERR_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_CMD_LEN_ERR_EID), 0);
}

void GNC_T_AddCommandTests(void)
{
    UtTest_Add(Test_Noop_CountsAndReportsVersion, NULL, NULL, "Command NOOP: counted, event carries the version");
    UtTest_Add(Test_Noop_ChangesNoState, NULL, NULL, "Command NOOP: no state change");
    UtTest_Add(Test_ResetCounters_ZeroesCountersAndRearmsEventFilters, NULL, NULL, "Command RESET_COUNTERS: zeroes counters, re-arms EVS filters");
    UtTest_Add(Test_Hold_AcceptedInFlyingPhaseCapturesRange, NULL, NULL, "Command HOLD: accepted, captures range");
    UtTest_Add(Test_Hold_AcceptedFromManualAndFromHold, NULL, NULL, "Command HOLD: accepted from MANUAL and HOLD");
    UtTest_Add(Test_Go_AcceptedFromHoldAndManualRefusedWhenActive, NULL, NULL, "Command GO: from HOLD/MANUAL ok, refused when active");
    UtTest_Add(Test_Abort_IsCountedAndSetsLatch, NULL, NULL, "Command ABORT: counted, latch set");
    UtTest_Add(Test_InvalidFunctionCode_CountedAndReported, NULL, NULL, "Command: invalid function code counted and reported");
    UtTest_Add(Test_WrongLength_Noop, NULL, NULL, "Command NOOP: wrong length rejected");
    UtTest_Add(Test_WrongLength_Reset, NULL, NULL, "Command RESET_COUNTERS: wrong length rejected");
    UtTest_Add(Test_WrongLength_Hold, NULL, NULL, "Command HOLD: wrong length rejected");
    UtTest_Add(Test_Go_RefusedWhileTurning, NULL, NULL, "Command GO: refused while turning");
    UtTest_Add(Test_WrongLength_Go, NULL, NULL, "Command GO: wrong length rejected");
    UtTest_Add(Test_WrongLength_Abort, NULL, NULL, "Command ABORT: wrong length rejected");
    UtTest_Add(Test_WrongLength_GoDoesNotReleaseAbortLatch, NULL, NULL, "Command GO: wrong length does not release the latch");
    UtTest_Add(Test_WrongLength_AbortDoesNotStartDepart, NULL, NULL, "Command ABORT: wrong length does not start DEPART");
    UtTest_Add(Test_InvalidCodeWithWrongLengthReportsCodeError, NULL, NULL, "Command: invalid code with wrong length reports the code error");
}
