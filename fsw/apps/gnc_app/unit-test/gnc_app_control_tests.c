/* SPDX-License-Identifier: Apache-2.0 */
/*
** What GNC requests from RCS (ACT_REQ): direction and size of the impulse in
** simple cases, the frame rotation, the CW feed-forward, the attitude law,
** MANUAL, and the "always finite, always one per cycle" guarantees.
** README "Phases" and "the control law has three channels".
*/
#include "gnc_app_test_utils.h"

#include <math.h>
#include <string.h>

#define MASS 12000.0 /* flight table VehicleMass (kg) */

static double Px(void) { return (double)GNC_T_LastAct()->LinImpulse_Ns[0]; }
static double Py(void) { return (double)GNC_T_LastAct()->LinImpulse_Ns[1]; }
static double Pz(void) { return (double)GNC_T_LastAct()->LinImpulse_Ns[2]; }
static double Lx(void) { return (double)GNC_T_LastAct()->AngImpulse_Nms[0]; }
static double Ly(void) { return (double)GNC_T_LastAct()->AngImpulse_Nms[1]; }
static double Lz(void) { return (double)GNC_T_LastAct()->AngImpulse_Nms[2]; }

/* Fixture: APPROACH at 100 m, hold points off, vehicle at rest on the axis */
static void ApproachFixture(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
}

/* Fixture: CORRECT, a few cycles in */
static void CorrectFixture(void)
{
    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Step();
}

/* ---------------------------------------------------------------- */
/* Axial channel                                                     */
/* ---------------------------------------------------------------- */

/* README: APPROACH requests closing impulse along the docking axis; with an
** identity attitude the docking axis is body +Z: 0.30 m/s x 12000 kg */
/* Verifies: FSW-GNC-005 */
static void Test_Approach_FarFromPortRequestsClosingImpulseAlongBodyZ(void)
{
    GNC_T_SetupInit();
    GNC_T_GoToApproach();

    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_APPROACH);
    UtAssert_DoubleCmpAbs(Pz(), MASS * 0.30, 0.5, "axial closing impulse");
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "no lateral X");
    UtAssert_DoubleCmpAbs(Py(), 0.0, 0.001, "no lateral Y");
    UtAssert_True(Lx() == 0.0 && Ly() == 0.0 && Lz() == 0.0, "no torque when pointed correctly");
}

/* Target closing speed = clamp(AxialKp x range, MinCloseSpeed, cap), and at
** most ProfileGuideFrac x the envelope (piecewise linear: 0.15 m/s to 10 m,
** 0.36 m/s from 20 m). Request = mass x (target - closing). */
typedef struct
{
    float  Range;
    double Target; /* expected target closing speed (m/s) */
    const char *Why;
} Profile_t;

/* Verifies: FSW-GNC-005 */
static void Test_Approach_TargetSpeedFollowsKpFloorCapAndEnvelope(void)
{
    static const Profile_t Cases[] = {
        {2000.0f, 0.30, "outer cap (guide 0.324 is higher)"},
        {100.0f, 0.30, "outer cap"},
        {20.0f, 0.30, "cap = 0.30; guide 0.9*0.36 = 0.324"},
        {15.0f, 0.2295, "envelope 0.255 at 15 m x 0.9"},
        {12.0f, 0.1728, "envelope 0.192 at 12 m x 0.9"},
        {10.0f, 0.135, "envelope 0.15 at 10 m x 0.9"},
        {5.0f, 0.10, "AxialKp x 5 m = 0.10 = floor, envelope 0.135"},
        {4.0f, 0.08, "AxialKp x 4 m = 0.08 = floor"},
        {1.0f, 0.08, "floor MinCloseSpeed (AxialKp x 1 m = 0.02)"},
        {0.0f, 0.08, "floor at zero range"},
    };
    uint32 i;

    ApproachFixture();
    for (i = 0; i < sizeof(Cases) / sizeof(Cases[0]); i++)
    {
        GNC_T_SetRange(Cases[i].Range);
        GNC_T_Step();
        UtAssert_True(fabs(Pz() - MASS * Cases[i].Target) < 0.5, "range %.1f m: request %.2f N.s, expect %.2f (%s)",
                      (double)Cases[i].Range, Pz(), MASS * Cases[i].Target, Cases[i].Why);
    }
}

/* Faster than the target: the request brakes (negative), proportional to the excess */
/* Verifies: FSW-GNC-005 */
static void Test_Approach_BrakesWhenClosingTooFast(void)
{
    ApproachFixture();
    GNC_T_Nav.ClosingSpeed_ms = 0.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Pz(), MASS * (0.30 - 0.5), 0.5, "brake by 0.2 m/s");
}

/* The cap is the table's: halving MaxCloseSpeed halves the request */
/* Verifies: FSW-GNC-005 */
static void Test_Approach_CapComesFromTable(void)
{
    ApproachFixture();
    GNC_T_Tbl.MaxCloseSpeed = 0.2f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Pz(), MASS * 0.2, 0.5, "table cap");
}

/* CORRECT holds the axis: it cancels any axial speed */
static void Test_Correct_StationKeepsAxially(void)
{
    CorrectFixture();
    GNC_T_Nav.ClosingSpeed_ms = 0.05f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_CORRECT);
    UtAssert_DoubleCmpAbs(Pz(), -MASS * 0.05, 0.5, "cancel 0.05 m/s");
}

/* ---------------------------------------------------------------- */
/* Lateral channel                                                   */
/* ---------------------------------------------------------------- */

/* CORRECT: target lateral speed = -LatKp x offset (capped at 0.05 m/s); the
** request is the error beyond the 0.35 mm/s deadband. 2.5 m out is capped:
** (0.05 - 0.00035) x 12000 = 595.8 N.s back toward the axis. */
static void Test_Correct_LateralOffsetRequestsImpulseTowardAxis(void)
{
    CorrectFixture();
    GNC_T_Nav.PortPos_D[0]    = 2.5f;
    GNC_T_Nav.LateralOffset_m = 2.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -595.8, 0.5, "offset +X: push -X");
    UtAssert_DoubleCmpAbs(Py(), 0.0, 0.001, "no Y");

    GNC_T_Nav.PortPos_D[0]    = 0.0f;
    GNC_T_Nav.PortPos_D[1]    = -2.5f;
    GNC_T_Nav.LateralOffset_m = 2.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Py(), +595.8, 0.5, "offset -Y: push +Y");
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "no X");
}

/* Proportional region and deadband (inside 0.35 mm/s of target: no request) */
static void Test_Correct_LateralDeadbandAndProportionalRegion(void)
{
    CorrectFixture();
    GNC_T_Nav.PortPos_D[0]    = 0.01f; /* target -0.0002 m/s: inside the deadband */
    GNC_T_Nav.LateralOffset_m = 0.01f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "inside deadband");

    GNC_T_Nav.PortPos_D[0]    = 1.0f; /* target -0.02 m/s */
    GNC_T_Nav.LateralOffset_m = 1.0f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -MASS * (0.02 - 0.00035), 0.5, "proportional");

    GNC_T_Nav.PortPos_D[0]    = 0.0f;
    GNC_T_Nav.LateralOffset_m = 0.0f;
    GNC_T_Nav.PortVel_D[0]    = 0.01f; /* drifting: damp it */
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -MASS * (0.01 - 0.00035), 0.5, "velocity damping, positive drift");
    GNC_T_Nav.PortVel_D[0] = -0.01f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), +MASS * (0.01 - 0.00035), 0.5, "velocity damping, negative drift");
}

/* APPROACH uses the gentler gain (0.03) and the looser deadband (1 mm/s):
** 0.1 m off gives target -0.003, error beyond deadband 0.002 m/s */
static void Test_Approach_LateralHoldUsesGentlerGainAndDeadband(void)
{
    ApproachFixture();
    GNC_T_SetRange(50.0f);
    GNC_T_Nav.PortPos_D[0]    = 0.1f;
    GNC_T_Nav.LateralOffset_m = 0.1f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_APPROACH);
    UtAssert_DoubleCmpAbs(Px(), -MASS * 0.002, 0.5, "APPROACH lateral request");
}

/* LatVelAtPort selects the velocity the lateral channel steers on:
** 1 = port point velocity (PortVel_D), 0 = CoM velocity (CmVel_L X/Y) */
static void Test_Lateral_VelocitySourceFollowsLatVelAtPort(void)
{
    CorrectFixture();
    GNC_T_Nav.PortVel_D[0] = 0.01f;
    GNC_T_Nav.CmVel_L[0]   = 0.02f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -MASS * (0.01 - 0.00035), 0.5, "port velocity used");

    GNC_T_Tbl.LatVelAtPort = 0;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -MASS * (0.02 - 0.00035), 1.0, "CoM velocity used");
}

/* ---------------------------------------------------------------- */
/* Frames                                                            */
/* ---------------------------------------------------------------- */

/* Every request is rotated from the docking frame into body axes: docking
** frame turned 90 deg about LVLH Z maps a +X (docking) request onto body +Y */
static void Test_Frames_DockingFrameRotatedIntoBodyAxes(void)
{
    CorrectFixture();
    GNC_T_Nav.DockFrameQuat_L[2] = 0.70710678f;
    GNC_T_Nav.DockFrameQuat_L[3] = 0.70710678f;
    GNC_T_Nav.PortPos_D[0]       = 2.5f;
    GNC_T_Nav.LateralOffset_m    = 2.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.5, "docking X is no longer body X");
    UtAssert_DoubleCmpAbs(Py(), -595.8, 0.5, "docking X request lands on body Y");
}

/* ... and the body attitude: a body turned +90 deg about Z sees the same
** request on body +Y with the opposite sign */
static void Test_Frames_BodyAttitudeAppliedToRequest(void)
{
    CorrectFixture();
    GNC_T_Nav.AttQuat_L[2]    = 0.70710678f;
    GNC_T_Nav.AttQuat_L[3]    = 0.70710678f;
    GNC_T_Nav.PortPos_D[0]    = 2.5f;
    GNC_T_Nav.LateralOffset_m = 2.5f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.5, "body X");
    UtAssert_DoubleCmpAbs(Py(), +595.8, 0.5, "request lands on body +Y");
}

/* ---------------------------------------------------------------- */
/* CW feed-forward                                                   */
/* ---------------------------------------------------------------- */

/* The per-cycle CW correction is far below an impulse bit, so it is
** accumulated and released at FfReleaseDv_ms (0.7 mm/s): with CoM velocity
** +0.5 m/s along LVLH Z the Coriolis term is -2 n vz dt = -0.000226 m/s per
** cycle on LVLH X, released on the fourth cycle as 12000 x -0.000904 N.s. */
static void Test_FeedForward_AccumulatesThenReleasesOnce(void)
{
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2] = 0.5f;

    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "accumulating");
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), MASS * -0.000904, 0.05, "released on cycle 4");
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "accumulator cleared");
}

/* A measured mean motion inside the LEO band is used (0.0012: released one
** cycle earlier); outside the band, or without NAV_STATUS_LVLH_VALID, the
** nominal 0.00113 is used. */
static void Test_FeedForward_UsesNavMeanMotionOnlyInBandAndValid(void)
{
    /* in band and valid: n = 0.0012: 3 cycles x 0.00024 = 0.00072 >= 0.0007 */
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2]     = 0.5f;
    GNC_T_Nav.MeanMotion_rads = 0.0012f;
    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), MASS * -0.00072, 0.05, "released on cycle 3");

    /* above the band: fallback */
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2]     = 0.5f;
    GNC_T_Nav.MeanMotion_rads = 0.0013f;
    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "out of band: nominal n, not released at cycle 3");
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), MASS * -0.000904, 0.05, "out of band: released at cycle 4");

    /* NaN is not in the band */
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2]     = 0.5f;
    GNC_T_Nav.MeanMotion_rads = NAN;
    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "NaN: nominal n");

    /* in band but LVLH not flagged valid: fallback */
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2]     = 0.5f;
    GNC_T_Nav.MeanMotion_rads = 0.0012f;
    GNC_T_Nav.Status &= ~NAV_STATUS_LVLH_VALID;
    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "LVLH invalid: nominal n");
}

/* Losing the relative solution drops what was accumulated */
/* Verifies: FSW-GNC-008 */
static void Test_FeedForward_RelativeNavLossClearsAccumulator(void)
{
    CorrectFixture();
    GNC_T_Nav.CmVel_L[2] = 0.5f;
    GNC_T_StepN(3);
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "no translation while invalid");
    GNC_T_Nav.Status |= NAV_STATUS_RELNAV_VALID;
    GNC_T_StepN(3);
    UtAssert_DoubleCmpAbs(Px(), 0.0, 0.001, "count restarted");
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), MASS * -0.000904, 0.05, "released 4 cycles after recovery");
}

/* ---------------------------------------------------------------- */
/* Relative nav invalid                                              */
/* ---------------------------------------------------------------- */

/* README "FDIR role": NAV_INVALID flag; translation coasts, attitude is held */
/* Verifies: FSW-GNC-008 */
static void Test_RelNavInvalid_TranslationCoastsAttitudeContinues(void)
{
    ApproachFixture();
    GNC_T_Nav.Status &= ~NAV_STATUS_RELNAV_VALID;
    GNC_T_Nav.ClosingSpeed_ms = 0.4f;
    GNC_T_Nav.PortPos_D[0]    = 1.0f;
    GNC_T_Nav.AttErr_B[0]     = 0.05f; /* 2.86 deg: beyond the 0.5 deg approach deadband */
    GNC_T_Step();

    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_APPROACH);
    UtAssert_True(Px() == 0.0 && Py() == 0.0 && Pz() == 0.0, "no translation request");
    UtAssert_True(Lx() > 0.0, "attitude still corrected (Lx = %.1f)", Lx());
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_NAV_INVALID, GNC_APP_FLAG_NAV_INVALID);
}

/* ---------------------------------------------------------------- */
/* Attitude channel                                                  */
/* ---------------------------------------------------------------- */

/* Phase-plane law, saturated: a 6.9 deg error in CORRECT (deadband 2 deg) asks
** for the 0.02 rad/s slew cap: L = I x 0.02 per axis (pitch/yaw 48000, roll 24000) */
static void Test_Attitude_LargeErrorSlewsAtRateCapOnEachAxis(void)
{
    CorrectFixture();
    GNC_T_Nav.AttErr_B[0] = 0.12f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 48000.0 * 0.02, 1.0, "pitch +");
    GNC_T_Nav.AttErr_B[0] = -0.12f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), -48000.0 * 0.02, 1.0, "pitch -");

    GNC_T_Nav.AttErr_B[0] = 0.0f;
    GNC_T_Nav.AttErr_B[1] = 0.12f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Ly(), 48000.0 * 0.02, 1.0, "yaw");

    GNC_T_Nav.AttErr_B[1] = 0.0f;
    GNC_T_Nav.AttErr_B[2] = -0.12f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lz(), -24000.0 * 0.02, 1.0, "roll");
}

/* Near the deadband edge the linear law (AttKp x e) applies: 2.5 deg error in
** CORRECT, e = 0.5 deg = 0.008727 rad, rate target 0.25 x e = 0.002182 rad/s */
static void Test_Attitude_LinearRegionNearDeadbandEdge(void)
{
    CorrectFixture();
    GNC_T_Nav.AttErr_B[0] = 2.5f / 57.29578f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 48000.0 * 0.25 * (0.5 * 0.01745329), 0.5, "linear region");
}

/* A very large error (40 deg) takes the braking-curve branch, then the cap */
static void Test_Attitude_VeryLargeErrorStillCappedAtSlewRate(void)
{
    CorrectFixture();
    GNC_T_Nav.AttErr_B[1] = 0.7f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Ly(), 48000.0 * 0.02, 1.0, "capped");
}

/* Angle deadband scales with the phase: 1 deg x 2 in CORRECT, x 0.5 in APPROACH.
** A 1.5 deg error is inside the CORRECT deadband and outside the APPROACH one. */
static void Test_Attitude_DeadbandIsScaledByPhase(void)
{
    CorrectFixture();
    GNC_T_Nav.AttErr_B[0] = 1.5f / 57.29578f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 0.0, 0.001, "inside the CORRECT deadband");

    ApproachFixture();
    GNC_T_Nav.AttErr_B[0] = 1.5f / 57.29578f;
    GNC_T_Step();
    UtAssert_True(Lx() > 0.0, "outside the APPROACH deadband (Lx = %.2f)", Lx());
}

/* Inside the deadband a rate above SpinThreshold (0.003 rad/s) is still damped,
** a smaller one is left alone */
static void Test_Attitude_SpinThresholdInsideDeadband(void)
{
    CorrectFixture();
    GNC_T_Nav.AngRate_B[0] = 0.005f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), -48000.0 * 0.005, 0.5, "damp 0.005 rad/s");
    GNC_T_Nav.AngRate_B[0] = 0.002f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 0.0, 0.001, "below the spin threshold");
}

/* Outside the angle deadband the rate-error deadband (0.4 mrad/s) applies */
static void Test_Attitude_RateErrorDeadbandOutsideAngleDeadband(void)
{
    CorrectFixture();
    GNC_T_Nav.AttErr_B[0]  = 2.5f / 57.29578f;
    GNC_T_Nav.AngRate_B[0] = 0.002182f; /* already at the target rate */
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 0.0, 0.001, "on target rate: no request");
}

/* Without a valid attitude only rates are damped; without a valid rate there is
** no attitude command at all */
/* Verifies: FSW-GNC-008 */
static void Test_Attitude_FallbacksWithoutAttitudeOrRate(void)
{
    CorrectFixture();
    GNC_T_Nav.Status &= ~NAV_STATUS_ATT_VALID;
    GNC_T_Nav.AttErr_B[0]  = 0.5f; /* meaningless without attitude */
    GNC_T_Nav.AngRate_B[1] = 0.01f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lx(), 0.0, 0.001, "no angle correction");
    UtAssert_DoubleCmpAbs(Ly(), -48000.0 * 0.01, 0.5, "rate damped");

    GNC_T_Nav.Status |= NAV_STATUS_ATT_VALID;
    GNC_T_Nav.Status &= ~NAV_STATUS_RATE_VALID;
    GNC_T_Nav.AttErr_B[0] = 0.12f;
    GNC_T_Step();
    UtAssert_True(Lx() == 0.0 && Ly() == 0.0 && Lz() == 0.0, "no gyro: no attitude command");
}

/* ---------------------------------------------------------------- */
/* MANUAL                                                            */
/* ---------------------------------------------------------------- */

/* THC is an acceleration command: deflection x 0.02 m/s^2 x dt (0.2 s), body
** axes; the stick is clamped to +-1 */
/* Verifies: SAF-006 */
static void Test_Manual_ThcRequestsAccelerationOnBodyAxes(void)
{
    CorrectFixture();
    GNC_T_Thc[0] = 0.6f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_MANUAL);
    UtAssert_DoubleCmpAbs(Px(), MASS * 0.6 * 0.02 * 0.2, 0.05, "THC X");
    UtAssert_DoubleCmpAbs(Pz(), 0.0, 0.001, "other axes free");

    GNC_T_Thc[0] = 2.0f; /* beyond full scale */
    GNC_T_Thc[2] = -1.0f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), MASS * 1.0 * 0.02 * 0.2, 0.05, "clamped to full scale");
    UtAssert_DoubleCmpAbs(Pz(), -MASS * 0.02 * 0.2, 0.05, "THC -Z");

    GNC_T_Thc[0] = -5.0f;
    GNC_T_Thc[2] = 0.0f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Px(), -MASS * 0.02 * 0.2, 0.05, "clamped at -1");
}

/* RHC is a rate command with rate hold: target = 0.0175 rad/s x deflection; a
** released stick commands zero rate; errors under 0.8 mrad/s are ignored */
/* Verifies: SAF-006 */
static void Test_Manual_RhcCommandsRateWithRateHold(void)
{
    CorrectFixture();
    GNC_T_Rhc[1] = 0.8f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_MANUAL);
    UtAssert_DoubleCmpAbs(Ly(), 48000.0 * 0.8 * 0.0175, 0.5, "RHC yaw");

    GNC_T_Rhc[1]           = 0.0f;
    GNC_T_Nav.AngRate_B[1] = 0.01f; /* released stick: damp the rotation */
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Ly(), -48000.0 * 0.01, 0.5, "rate hold");

    GNC_T_Nav.AngRate_B[1] = 0.0005f; /* under the deadband */
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Ly(), 0.0, 0.001, "rate-hold deadband");

    GNC_T_Rhc[2]           = 1.0f;
    GNC_T_Nav.AngRate_B[1] = 0.0f;
    GNC_T_Step();
    UtAssert_DoubleCmpAbs(Lz(), 24000.0 * 0.0175, 0.5, "RHC roll uses roll inertia");
}

/* Rate hold needs the gyro */
/* Verifies: SAF-006 */
static void Test_Manual_RhcNeedsValidRate(void)
{
    CorrectFixture();
    GNC_T_Nav.Status &= ~NAV_STATUS_RATE_VALID;
    GNC_T_Rhc[0] = 1.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_MANUAL);
    UtAssert_True(Lx() == 0.0 && Ly() == 0.0 && Lz() == 0.0, "no angular request without a rate");
}

/* ---------------------------------------------------------------- */
/* Finite, one per cycle, Seq echo                                   */
/* ---------------------------------------------------------------- */

/* PublishCommand is the one place a request leaves GNC: one message, fields
** copied, the phase echoed, the Seq as given */
/* Verifies: FSW-GNC-009 */
static void Test_PublishCommand_SendsOneRequestWithSeqAndPhase(void)
{
    GNC_Control_t c = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};

    GNC_T_SetupInit();
    GNC_APP_PublishCommand(&c, 0xFFFFFFFFu);

    UtAssert_UINT32_EQ(GNC_T_ActCount, 1);
    UtAssert_UINT32_EQ(GNC_T_TxTotal, 1);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->Seq, 0xFFFFFFFFu);
    UtAssert_UINT32_EQ(GNC_T_LastAct()->GncPhase, GNC_APP_PHASE_IDLE);
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[0], 1.0, 1e-6, "Px");
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->LinImpulse_Ns[2], 3.0, 1e-6, "Pz");
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->AngImpulse_Nms[0], 4.0, 1e-6, "Lx");
    UtAssert_DoubleCmpAbs(GNC_T_LastAct()->AngImpulse_Nms[2], 6.0, 1e-6, "Lz");
    UtAssert_UINT32_EQ(UT_GetStubCount(UT_KEY(CFE_SB_TimeStampMsg)), 1);
}

/* Every cycle: ACT_REQ first, then STATE, then the LC sample request, and the
** Seq of the NAV solution comes back in all of them */
/* Verifies: FSW-GNC-009, FSW-GNC-013 */
static void Test_Cycle_PublishesActReqStateAndLcSampleOnceEach(void)
{
    uint32 i;

    GNC_T_SetupInit();
    for (i = 0; i < 5; i++)
    {
        GNC_T_Step();
        UtAssert_UINT32_EQ(GNC_T_LastAct()->Seq, GNC_T_Seq);
        UtAssert_UINT32_EQ(GNC_T_LastState()->Seq, GNC_T_Seq);
    }
    UtAssert_UINT32_EQ(GNC_T_ActCount, 5);
    UtAssert_UINT32_EQ(GNC_T_StateCount, 5);
    UtAssert_UINT32_EQ(GNC_T_LcCount, 10);
    UtAssert_UINT32_EQ(GNC_T_TxTotal, 20);
    UtAssert_UINT32_EQ(GNC_T_OtherTxCount, 0);
    for (i = 0; i < 20; i += 4)
    {
        UtAssert_UINT32_EQ(GNC_T_TxOrder[i], 1);
        UtAssert_UINT32_EQ(GNC_T_TxOrder[i + 1], 2);
        UtAssert_UINT32_EQ(GNC_T_TxOrder[i + 2], 4);
        UtAssert_UINT32_EQ(GNC_T_TxOrder[i + 3], 4);
    }
}

/* STATE mirrors the cycle: NAV values (attitude error in degrees), the request, SimTime and Seq */
/* Verifies: FSW-GNC-009 */
static void Test_State_MirrorsNavInputAndRequest(void)
{
    const GNC_APP_StateTlm_t *s;

    GNC_T_SetupInit();
    GNC_T_Command(GNC_APP_GO_CC);
    GNC_T_Nav.ClosingSpeed_ms = 0.04f;
    GNC_T_Nav.PortPos_D[0]    = 0.5f;
    GNC_T_Nav.PortPos_D[1]    = -0.25f;
    GNC_T_Nav.LateralOffset_m = 0.559f;
    GNC_T_Nav.AttErr_B[0]     = 0.01f;
    GNC_T_Nav.AttErr_B[1]     = 0.02f;
    GNC_T_Nav.AttErr_B[2]     = 0.03f;
    GNC_T_Nav.AngRate_B[2]    = 0.004f;
    GNC_T_Nav.CmPos_L[0]      = 1.0f;
    GNC_T_Nav.CmPos_L[1]      = 2.0f;
    GNC_T_Nav.CmPos_L[2]      = 3.0f;
    GNC_T_Nav.CmVel_L[0]      = 0.001f;
    GNC_T_Nav.CmVel_L[1]      = 0.002f;
    GNC_T_Nav.CmVel_L[2]      = 0.003f;
    GNC_T_Step();

    s = GNC_T_LastState();
    UtAssert_DoubleCmpAbs(s->SimTime_s, 0.2 * (double)GNC_T_Seq, 1e-9, "SimTime");
    UtAssert_UINT32_EQ(s->Seq, GNC_T_Seq);
    UtAssert_UINT32_EQ(s->Phase, GNC_APP_PHASE_CORRECT);
    UtAssert_DoubleCmpAbs(s->Range_m, 100.0, 1e-4, "Range");
    UtAssert_DoubleCmpAbs(s->ClosingSpeed_ms, 0.04, 1e-6, "closing speed");
    UtAssert_DoubleCmpAbs(s->LateralOffset_m, 0.559, 1e-5, "lateral offset");
    UtAssert_DoubleCmpAbs(s->LatOffset_m[0], 0.5, 1e-6, "lat X");
    UtAssert_DoubleCmpAbs(s->LatOffset_m[1], -0.25, 1e-6, "lat Y");
    UtAssert_DoubleCmpAbs(s->AttErr_deg[0], 0.5729578, 1e-4, "pitch err deg");
    UtAssert_DoubleCmpAbs(s->AttErr_deg[1], 1.1459156, 1e-4, "yaw err deg");
    UtAssert_DoubleCmpAbs(s->AttErr_deg[2], 1.7188734, 1e-4, "roll err deg");
    UtAssert_DoubleCmpAbs(s->AngVel_rads[2], 0.004, 1e-6, "rate Z");
    UtAssert_DoubleCmpAbs(s->RelPos_m[1], 2.0, 1e-6, "RelPos Y");
    UtAssert_DoubleCmpAbs(s->RelVel_ms[2], 0.003, 1e-6, "RelVel Z");
    UtAssert_DoubleCmpAbs(s->LinImpulseReq_Ns[2], GNC_T_LastAct()->LinImpulse_Ns[2], 1e-6, "request mirrored");
    UtAssert_DoubleCmpAbs(s->LinImpulseReq_Ns[0], GNC_T_LastAct()->LinImpulse_Ns[0], 1e-6, "request mirrored X");
    UtAssert_DoubleCmpAbs(s->AngImpulseReq_Nms[1], GNC_T_LastAct()->AngImpulse_Nms[1], 1e-6, "angular request mirrored");
}

/* Non-finite control output is replaced by a zero request, reported once per
** episode, flagged in STATE, and cleared when the input is good again */
/* Verifies: FSW-GNC-010 */
static void Test_NonFiniteControlOutputIsZeroedAndReportedOnce(void)
{
    CorrectFixture();
    GNC_T_Nav.ClosingSpeed_ms = NAN;
    GNC_T_Step();
    UtAssert_True(GNC_T_ActIsFinite(GNC_T_LastAct()), "request is finite");
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "request is zero");
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_CTRL_EID), 1);
    UtAssert_UINT32_EQ(GNC_T_LastTypeById[GNC_APP_BAD_CTRL_EID], CFE_EVS_EventType_ERROR);
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_BAD_CTRL, GNC_APP_FLAG_BAD_CTRL);

    GNC_T_Nav.ClosingSpeed_ms = INFINITY;
    GNC_T_StepN(3);
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_CTRL_EID), 1); /* same episode */
    UtAssert_True(GNC_T_ActIsZero(GNC_T_LastAct()), "still zero");

    GNC_T_Nav.ClosingSpeed_ms = 0.0f;
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_LastState()->Flags & GNC_APP_FLAG_BAD_CTRL, 0);

    GNC_T_Nav.ClosingSpeed_ms = NAN; /* a new episode is reported again */
    GNC_T_Step();
    UtAssert_UINT32_EQ(GNC_T_EventCount(GNC_APP_BAD_CTRL_EID), 2);
}

/* Non-finite input from NAV never reaches RCS, in every phase GNC can fly in */
/* Verifies: FSW-GNC-010 */
static void Test_NonFiniteNavFieldsNeverReachActReq(void)
{
    uint32 i;
    float  nanv = NAN, infv = INFINITY;

    GNC_T_SetupInit();
    GNC_T_NoHoldPoints();
    GNC_T_GoToApproach();
    for (i = 0; i < 14; i++)
    {
        NAV_SolutionMsg_t good = GNC_T_Nav;
        switch (i)
        {
            case 0:  GNC_T_Nav.Range_m = nanv; break;
            case 1:  GNC_T_Nav.PortPos_D[0] = infv; break;
            case 2:  GNC_T_Nav.PortPos_D[1] = nanv; break;
            case 3:  GNC_T_Nav.LateralOffset_m = nanv; break;
            case 4:  GNC_T_Nav.AngRate_B[1] = infv; break;
            case 5:  GNC_T_Nav.AttErr_B[2] = nanv; break;
            case 6:  GNC_T_Nav.CmPos_L[2] = infv; break;
            case 7:  GNC_T_Nav.CmVel_L[0] = nanv; break;
            case 8:  GNC_T_Nav.PortVel_D[0] = nanv; break;
            case 9:  GNC_T_Nav.DeltaV_B[2] = nanv; break;
            case 10: GNC_T_Nav.AttQuat_L[3] = nanv; break;
            case 11: GNC_T_Nav.DockFrameQuat_L[0] = infv; break;
            case 12: GNC_T_Nav.ClosingSpeed_ms = infv; break;
            default: GNC_T_Nav.MeanMotion_rads = infv; break;
        }
        GNC_T_Step();
        UtAssert_True(GNC_T_ActIsFinite(GNC_T_LastAct()), "case %u: ACT_REQ finite", (unsigned int)i);
        GNC_T_Nav = good;
    }
}

/* A tiny deterministic generator (no rand(), no clock) for the sweep below */
static uint32 Lcg(uint32 *s)
{
    *s = *s * 1664525u + 1013904223u;
    return *s >> 8;
}

static float Frand(uint32 *s, float Lo, float Hi)
{
    return Lo + (Hi - Lo) * ((float)(Lcg(s) & 0xFFFF) / 65535.0f);
}

/* 3000 pseudo-random cycles across all phases, bad cycle lengths, unreadable
** table, sticks, capture, NaN fields and random commands: exactly one request
** per NAV_SOLUTION, always finite, always echoing the Seq. */
/* Verifies: FSW-GNC-009, FSW-GNC-010, SAF-001 */
static void Test_Sweep_EveryCycleYieldsOneFiniteSeqEchoingRequest(void)
{
    static const float quats[3][4] = {{0, 0, 0, 1}, {0, 0, 0.70710678f, 0.70710678f}, {0.5f, 0.5f, 0.5f, 0.5f}};
    uint32 s = 12345, i, notOne = 0, wrongSeq = 0, nonFinite = 0, thrustBeforeGo = 0;
    bool   goSent = false;

    GNC_T_SetupInit();
    for (i = 0; i < 3000; i++)
    {
        uint32 r = Lcg(&s);
        uint32 before = GNC_T_ActCount;
        uint32 q;

        GNC_T_NavNominal(&GNC_T_Nav, Frand(&s, 0.0f, 150.0f));
        {
            static const uint32 bits[5] = {NAV_STATUS_ATT_VALID, NAV_STATUS_RATE_VALID, NAV_STATUS_RELNAV_VALID,
                                           NAV_STATUS_DV_VALID, NAV_STATUS_LVLH_VALID};
            if (Lcg(&s) % 4 == 0)
                GNC_T_Nav.Status &= ~bits[Lcg(&s) % 5];
        }
        GNC_T_Nav.ClosingSpeed_ms  = Frand(&s, -0.6f, 0.6f);
        GNC_T_Nav.PortPos_D[0]     = Frand(&s, -4.0f, 4.0f) * (Lcg(&s) % 3 == 0);
        GNC_T_Nav.PortPos_D[1]     = Frand(&s, -4.0f, 4.0f) * (Lcg(&s) % 3 == 0);
        GNC_T_Nav.LateralOffset_m  = sqrtf(GNC_T_Nav.PortPos_D[0] * GNC_T_Nav.PortPos_D[0] +
                                           GNC_T_Nav.PortPos_D[1] * GNC_T_Nav.PortPos_D[1]);
        GNC_T_Nav.PortVel_D[0]     = Frand(&s, -0.05f, 0.05f);
        GNC_T_Nav.AttErr_B[0]      = Frand(&s, -0.3f, 0.3f) * (Lcg(&s) % 2);
        GNC_T_Nav.AttErr_B[1]      = Frand(&s, -0.3f, 0.3f) * (Lcg(&s) % 2);
        GNC_T_Nav.AngRate_B[2]     = Frand(&s, -0.03f, 0.03f);
        GNC_T_Nav.DeltaV_B[2]      = Frand(&s, -0.4f, 0.4f);
        GNC_T_Nav.CmPos_L[0]       = Frand(&s, -50.0f, 50.0f);
        GNC_T_Nav.CmVel_L[2]       = Frand(&s, -0.5f, 0.5f);
        q = Lcg(&s) % 3;
        memcpy(GNC_T_Nav.AttQuat_L, quats[q], sizeof(GNC_T_Nav.AttQuat_L));
        memcpy(GNC_T_Nav.DockFrameQuat_L, quats[(q + 1) % 3], sizeof(GNC_T_Nav.DockFrameQuat_L));
        GNC_T_Nav.MeanMotion_rads = (Lcg(&s) % 4 == 0) ? 0.002f : 0.00113f;
        GNC_T_Thc[0]              = (Lcg(&s) % 40 == 0) ? 1.0f : 0.0f;
        GNC_T_Rhc[1]              = (Lcg(&s) % 40 == 0) ? -1.0f : 0.0f;
        GNC_T_Mech                = (Lcg(&s) % 2500 == 0) ? SIMLINK_MECH_CAPTURE : 0;
        if (Lcg(&s) % 97 == 0)  GNC_T_Nav.CycleDt_s = (Lcg(&s) % 2) ? 0.0f : 5.0f;
        if (Lcg(&s) % 61 == 0)  GNC_T_Nav.ClosingSpeed_ms = NAN;
        if (Lcg(&s) % 71 == 0)  GNC_T_Nav.AttErr_B[2] = INFINITY;
        GNC_T_TblStatus = (Lcg(&s) % 53 == 0) ? CFE_TBL_ERR_NEVER_LOADED : CFE_SUCCESS;

        if (r % 29 == 0)
        {
            static const uint16 cmds[] = {GNC_APP_GO_CC, GNC_APP_HOLD_CC, GNC_APP_ABORT_CC, GNC_APP_GO_CC};
            uint16 cc = cmds[(r >> 5) % 4];
            if (cc == GNC_APP_GO_CC)
                goSent = true;
            GNC_T_Command(cc);
        }

        GNC_T_Step();

        if (GNC_T_ActCount != before + 1)
            notOne++;
        else
        {
            if (GNC_T_LastAct()->Seq != GNC_T_Seq)
                wrongSeq++;
            if (!GNC_T_ActIsFinite(GNC_T_LastAct()))
                nonFinite++;
            if (!goSent && !GNC_T_ActIsZero(GNC_T_LastAct()) && GNC_T_LastAct()->GncPhase != GNC_APP_PHASE_MANUAL)
                thrustBeforeGo++;
        }
    }
    UtAssert_UINT32_EQ(notOne, 0);
    UtAssert_UINT32_EQ(wrongSeq, 0);
    UtAssert_UINT32_EQ(nonFinite, 0);
    UtAssert_UINT32_EQ(thrustBeforeGo, 0);
}

void GNC_T_AddControlTests(void)
{
    UtTest_Add(Test_Approach_FarFromPortRequestsClosingImpulseAlongBodyZ, NULL, NULL, "ACT_REQ: APPROACH far out closes along body +Z");
    UtTest_Add(Test_Approach_TargetSpeedFollowsKpFloorCapAndEnvelope, NULL, NULL, "ACT_REQ: APPROACH target speed (Kp, floor, cap, envelope)");
    UtTest_Add(Test_Approach_BrakesWhenClosingTooFast, NULL, NULL, "ACT_REQ: APPROACH brakes when too fast");
    UtTest_Add(Test_Approach_CapComesFromTable, NULL, NULL, "ACT_REQ: APPROACH cap comes from the table");
    UtTest_Add(Test_Correct_StationKeepsAxially, NULL, NULL, "ACT_REQ: CORRECT cancels axial speed");
    UtTest_Add(Test_Correct_LateralOffsetRequestsImpulseTowardAxis, NULL, NULL, "ACT_REQ: CORRECT lateral offset pushes toward the axis");
    UtTest_Add(Test_Correct_LateralDeadbandAndProportionalRegion, NULL, NULL, "ACT_REQ: CORRECT lateral deadband and proportional region");
    UtTest_Add(Test_Approach_LateralHoldUsesGentlerGainAndDeadband, NULL, NULL, "ACT_REQ: APPROACH lateral hold gain and deadband");
    UtTest_Add(Test_Lateral_VelocitySourceFollowsLatVelAtPort, NULL, NULL, "ACT_REQ: lateral velocity source follows LatVelAtPort");
    UtTest_Add(Test_Frames_DockingFrameRotatedIntoBodyAxes, NULL, NULL, "ACT_REQ: docking frame rotated into body axes");
    UtTest_Add(Test_Frames_BodyAttitudeAppliedToRequest, NULL, NULL, "ACT_REQ: body attitude applied to the request");
    UtTest_Add(Test_FeedForward_AccumulatesThenReleasesOnce, NULL, NULL, "ACT_REQ: CW feed-forward accumulates then releases");
    UtTest_Add(Test_FeedForward_UsesNavMeanMotionOnlyInBandAndValid, NULL, NULL, "ACT_REQ: CW mean motion from NAV only in band and valid");
    UtTest_Add(Test_FeedForward_RelativeNavLossClearsAccumulator, NULL, NULL, "ACT_REQ: relative nav loss clears the feed-forward accumulator");
    UtTest_Add(Test_RelNavInvalid_TranslationCoastsAttitudeContinues, NULL, NULL, "ACT_REQ: relative nav invalid coasts translation, attitude continues");
    UtTest_Add(Test_Attitude_LargeErrorSlewsAtRateCapOnEachAxis, NULL, NULL, "ACT_REQ: attitude error slews at the rate cap on each axis");
    UtTest_Add(Test_Attitude_LinearRegionNearDeadbandEdge, NULL, NULL, "ACT_REQ: attitude linear region");
    UtTest_Add(Test_Attitude_VeryLargeErrorStillCappedAtSlewRate, NULL, NULL, "ACT_REQ: attitude very large error capped");
    UtTest_Add(Test_Attitude_DeadbandIsScaledByPhase, NULL, NULL, "ACT_REQ: attitude deadband scaled by phase");
    UtTest_Add(Test_Attitude_SpinThresholdInsideDeadband, NULL, NULL, "ACT_REQ: spin threshold inside the deadband");
    UtTest_Add(Test_Attitude_RateErrorDeadbandOutsideAngleDeadband, NULL, NULL, "ACT_REQ: rate-error deadband outside the angle deadband");
    UtTest_Add(Test_Attitude_FallbacksWithoutAttitudeOrRate, NULL, NULL, "ACT_REQ: attitude fallbacks without attitude or rate");
    UtTest_Add(Test_Manual_ThcRequestsAccelerationOnBodyAxes, NULL, NULL, "ACT_REQ: MANUAL THC acceleration, clamped");
    UtTest_Add(Test_Manual_RhcCommandsRateWithRateHold, NULL, NULL, "ACT_REQ: MANUAL RHC rate command with rate hold");
    UtTest_Add(Test_Manual_RhcNeedsValidRate, NULL, NULL, "ACT_REQ: MANUAL RHC needs a valid rate");
    UtTest_Add(Test_PublishCommand_SendsOneRequestWithSeqAndPhase, NULL, NULL, "PublishCommand: one request with Seq and phase");
    UtTest_Add(Test_Cycle_PublishesActReqStateAndLcSampleOnceEach, NULL, NULL, "Cycle: ACT_REQ, STATE and LC sample once each, in order");
    UtTest_Add(Test_State_MirrorsNavInputAndRequest, NULL, NULL, "STATE: mirrors NAV input and the request");
    UtTest_Add(Test_NonFiniteControlOutputIsZeroedAndReportedOnce, NULL, NULL, "ACT_REQ: non-finite output zeroed, reported once");
    UtTest_Add(Test_NonFiniteNavFieldsNeverReachActReq, NULL, NULL, "ACT_REQ: non-finite NAV fields never reach RCS");
    UtTest_Add(Test_Sweep_EveryCycleYieldsOneFiniteSeqEchoingRequest, NULL, NULL, "ACT_REQ: 3000-cycle sweep, one finite Seq-echoing request each");
}
