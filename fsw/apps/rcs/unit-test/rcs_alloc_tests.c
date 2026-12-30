/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Unit tests for rcs_alloc.c: table validation (RCS_ValidateThrTbl) and the
 * NNLS allocation + PWM (RCS_Allocate), on the real flight thruster table.
 *
 * README behaviours ("Allocation and PWM", "Table") are named in the comment
 * above each test.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "rcs_test_utils.h"

#define AXES 3

static const float Zero3[3] = {0.0f, 0.0f, 0.0f};

/* ------------------------------------------------------------- helpers */

static double Norm6(const float Lin[3], const float Ang[3])
{
    double s = 0.0;
    int    k;
    for (k = 0; k < 3; k++)
        s += (double)Lin[k] * Lin[k] + (double)Ang[k] * Ang[k];
    return sqrt(s);
}

/* The solution is physically sane on this table: every on-time finite, in [0, MaxOnTime_s], disabled
 * thrusters closed, FiredMask consistent with the on-times, and the pulses never in the forbidden zone
 * below the minimum impulse bit. */
static bool OutputsSane(const RCS_ThrTbl_t *Tbl, const RCS_AllocResult_t *Out)
{
    uint32 i;
    uint16 Mask = 0;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        float t = Out->OnTime_s[i];
        if (!isfinite(t) || t < 0.0f)
            return false;
        if (i < Tbl->NumThrusters)
        {
            if (t > Tbl->MaxOnTime_s * 1.000001f)
                return false;
            if (t > 0.0f && t < Tbl->MinOnTime_s * 0.999999f)
                return false;
            if (!Tbl->Thruster[i].Enabled && t != 0.0f)
                return false;
        }
        else if (t != 0.0f)
        {
            return false;
        }
        if (t > 0.0f)
            Mask |= (uint16)(1u << i);
    }
    return Mask == Out->FiredMask && isfinite(Out->ResidualNorm) && isfinite(Out->MaxOnTime_s);
}

/* |delivered - requested| (6-vector), delivered computed from the on-times and the table geometry */
static double DeliveryError(const RCS_ThrTbl_t *Tbl, const RCS_AllocResult_t *Out, const float Lin[3],
                            const float Ang[3])
{
    double F[3], T[3], s = 0.0;
    int    k;

    RCS_UT_Achieved(Tbl, Out->OnTime_s, F, T);
    for (k = 0; k < 3; k++)
    {
        s += (F[k] - Lin[k]) * (F[k] - Lin[k]);
        s += (T[k] - Ang[k]) * (T[k] - Ang[k]);
    }
    return sqrt(s);
}

/*
 * Allocate and expect the request to be delivered to within TolFrac of its size. The solve is exact (a few
 * 0.1 %), but the minimum impulse bit drops any pulse below half of it and rounds the rest, so a solution that
 * spreads over many thrusters loses a few percent of the request to that quantisation (README PWM). So:
 * no saturation, TolFrac overall, and the tight 2 % bound whenever the PWM stage had nothing to drop or round.
 */
static void ExpectDelivered(const char *What, const float Lin[3], const float Ang[3], double TolFrac)
{
    RCS_AllocResult_t Out;
    double            Err;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Ang, &Out);
    Err = DeliveryError(&RCS_UT_Tbl, &Out, Lin, Ang);

    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "%s: outputs sane (finite, >=0, <=Max, disabled closed)", What);
    UtAssert_True(!Out.Saturated, "%s: not saturated", What);
    if (Out.Drops == 0 && Out.Rounds == 0)
        UtAssert_True(Err <= 0.02 * Norm6(Lin, Ang), "%s: no PWM quantisation, so within 2%% (error %.4f)", What, Err);
    UtAssert_True(Err <= TolFrac * Norm6(Lin, Ang), "%s: delivered within %.1f%% (error %.4f of %.2f)", What,
                  TolFrac * 100.0, Err, Norm6(Lin, Ang));
}

/* Deterministic pseudo-random in [-1, 1] */
static uint32 Lcg = 12345u;
static float  Rand1(void)
{
    Lcg = Lcg * 1664525u + 1013904223u;
    return ((float)(Lcg >> 8) / 8388608.0f) - 1.0f;
}

/* ================================================== RCS_ValidateThrTbl */

/* README Table: the propellant estimate needs a real Isp and alert limit */
/* Verifies: FSW-RCS-005 */
void Test_Validate_BadPropellantFieldsRejected(void)
{
    const float Bad[4] = {0.0f, -1.0f, NAN, INFINITY};
    uint32      i;

    for (i = 0; i < 4; i++)
    {
        RCS_UT_Tbl       = RCS_UT_FlightTbl;
        RCS_UT_Tbl.Isp_s = Bad[i];
        UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
        RCS_UT_Tbl                    = RCS_UT_FlightTbl;
        RCS_UT_Tbl.PropWindowLimit_kg = Bad[i];
        UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    }
}

/* README Table: AutoIsolate is 0 or 1 */
/* Verifies: FSW-RCS-010 */
void Test_Validate_AutoIsolateRange(void)
{
    uint32 v;

    for (v = 0; v < 2; v++)
    {
        RCS_UT_Tbl.AutoIsolate = v;
        UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
    }
    UtAssert_UINT32_EQ(RCS_UT_NumEvents, 0);
    RCS_UT_Tbl.AutoIsolate = 2;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 1);
}

/* README Table: the flight table is accepted */
/* Verifies: FSW-RCS-005, FSW-GEN-004 */
void Test_Validate_FlightTableAccepted(void)
{
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_FlightTbl), CFE_SUCCESS);
    UtAssert_UINT32_EQ(RCS_UT_NumEvents, 0);
}

/* README Table: "the thruster count fits" - zero thrusters rejected */
/* Verifies: FSW-RCS-005, FSW-GEN-004 */
void Test_Validate_ZeroThrustersRejected(void)
{
    RCS_UT_Tbl.NumThrusters = 0;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 1);
}

/* README Table: more thrusters than RCS_MAX_THRUSTERS rejected; the maximum itself accepted */
/* Verifies: FSW-RCS-005 */
void Test_Validate_TooManyThrustersRejected(void)
{
    RCS_UT_Tbl.NumThrusters = RCS_MAX_THRUSTERS + 1;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 1);

    RCS_UT_Tbl.NumThrusters = RCS_MAX_THRUSTERS;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* README Table: "the timing is positive and ordered" - each timing field, including NaN */
/* Verifies: FSW-RCS-005 */
void Test_Validate_BadTimingRejected(void)
{
    static const float Bad[] = {0.0f, -1.0f, NAN};
    uint32             i;

    for (i = 0; i < sizeof(Bad) / sizeof(Bad[0]); i++)
    {
        RCS_UT_Tbl          = RCS_UT_FlightTbl;
        RCS_UT_Tbl.Thrust_N = Bad[i];
        UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

        RCS_UT_Tbl             = RCS_UT_FlightTbl;
        RCS_UT_Tbl.MinOnTime_s = Bad[i];
        UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    }

    RCS_UT_Tbl             = RCS_UT_FlightTbl;
    RCS_UT_Tbl.MaxOnTime_s = RCS_UT_Tbl.MinOnTime_s * 0.5f; /* Max below Min */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl             = RCS_UT_FlightTbl;
    RCS_UT_Tbl.MaxOnTime_s = NAN;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 8);
}

/* README Table: Max == Min is "ordered" and accepted (boundary) */
void Test_Validate_MaxEqualMinAccepted(void)
{
    RCS_UT_Tbl.MaxOnTime_s = RCS_UT_Tbl.MinOnTime_s;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* README Table: "every enabled direction is a unit vector" - too long and too short rejected */
/* Verifies: FSW-RCS-005 */
void Test_Validate_NonUnitEnabledDirectionRejected(void)
{
    RCS_UT_Tbl.Thruster[7].Dir[2] = 1.05f; /* long */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl = RCS_UT_FlightTbl;
    memset(RCS_UT_Tbl.Thruster[9].Dir, 0, sizeof(RCS_UT_Tbl.Thruster[9].Dir)); /* zero vector */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 2);
    UtAssert_True(strstr(RCS_UT_Events[1].Text, "T09") != NULL, "event names the offending thruster: %s",
                  RCS_UT_Events[1].Text);
}

/* README Table: the unit-vector tolerance is 0.01 - inside accepted */
void Test_Validate_DirectionWithinToleranceAccepted(void)
{
    RCS_UT_Tbl.Thruster[4].Dir[0] *= 1.005f;
    RCS_UT_Tbl.Thruster[4].Dir[1] *= 1.005f;
    RCS_UT_Tbl.Thruster[4].Dir[2] *= 1.005f;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* README Table: only ENABLED directions are checked; a disabled thruster may hold anything */
void Test_Validate_DisabledThrusterDirectionIgnored(void)
{
    memset(RCS_UT_Tbl.Thruster[0].Dir, 0, sizeof(RCS_UT_Tbl.Thruster[0].Dir));
    RCS_UT_Tbl.Thruster[0].Enabled = 0;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* README Table: "at least 6 thrusters are enabled (6-DOF)" - 5 rejected, 6 accepted */
/* Verifies: FSW-RCS-005 */
void Test_Validate_FewerThanSixEnabledRejected(void)
{
    uint32 i;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        RCS_UT_Tbl.Thruster[i].Enabled = (i >= 4 && i < 9) ? 1 : 0; /* five */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 1);

    RCS_UT_Tbl.Thruster[9].Enabled = 1; /* six */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* README Table: thrusters beyond NumThrusters are not counted as enabled */
/* Verifies: FSW-RCS-005 */
void Test_Validate_EnabledCountLimitedToNumThrusters(void)
{
    RCS_UT_Tbl.NumThrusters = 8; /* T04..T07 enabled = 4 */
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
}

/* README Table: every field of an enabled thruster, and the timing and thrust, must be finite */
/* Verifies: FSW-RCS-005 */
void Test_Validate_NonFiniteFieldsRejected(void)
{
    RCS_UT_Tbl.Thruster[5].Dir[0] = NAN;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl                      = RCS_UT_FlightTbl;
    RCS_UT_Tbl.Thruster[5].Dir[2]   = INFINITY;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl                      = RCS_UT_FlightTbl;
    RCS_UT_Tbl.Thruster[5].Pos_m[1] = NAN;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl          = RCS_UT_FlightTbl;
    RCS_UT_Tbl.Thrust_N = INFINITY;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);

    RCS_UT_Tbl             = RCS_UT_FlightTbl;
    RCS_UT_Tbl.MaxOnTime_s = INFINITY;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), RCS_TBL_VALIDATE_ERR);
    UtAssert_UINT32_EQ(RCS_UT_CountEvents(RCS_TBL_VAL_ERR_EID), 5);
}

/* README Table: a disabled thruster's fields are never used, so they are not checked */
/* Verifies: FSW-RCS-005 */
void Test_Validate_DisabledThrusterNonFiniteIgnored(void)
{
    RCS_UT_Tbl.Thruster[0].Enabled  = 0;
    RCS_UT_Tbl.Thruster[0].Pos_m[0] = NAN;
    RCS_UT_Tbl.Thruster[0].Dir[0]   = NAN;
    UtAssert_INT32_EQ(RCS_ValidateThrTbl(&RCS_UT_Tbl), CFE_SUCCESS);
}

/* ===================================================== RCS_Allocate */

/* README Allocation: nothing requested, nothing fired (coast) */
void Test_Allocate_ZeroDemandGivesAllZero(void)
{
    RCS_AllocResult_t Out;
    RCS_AllocResult_t Zeros;

    memset(&Zeros, 0, sizeof(Zeros));
    memset(&Out, 0xA5, sizeof(Out)); /* the result must be fully overwritten */
    RCS_Allocate(&RCS_UT_Tbl, Zero3, Zero3, &Out);
    UtAssert_MemCmp(&Out, &Zeros, sizeof(Out), "zero demand: result structure all zero");
}

/* README Allocation: below the zero-request threshold (|y|^2 < 1e-9) is a coast too */
void Test_Allocate_TinyDemandTreatedAsCoast(void)
{
    const float       Tiny[3] = {1.0e-6f, -1.0e-6f, 1.0e-6f};
    RCS_AllocResult_t Out;

    RCS_Allocate(&RCS_UT_Tbl, Tiny, Tiny, &Out);
    UtAssert_UINT32_EQ(Out.FiredMask, 0);
    UtAssert_True(Out.ResidualNorm == 0.0f && Out.MaxOnTime_s == 0.0f, "coast reports no residual");
}

/* README Allocation: pure force demands along each body axis, both signs, are delivered (torque-free) */
/* Verifies: FSW-RCS-001 */
void Test_Allocate_PureForceEachAxisBothSigns(void)
{
    static const char *Names[6] = {"+X force", "-X force", "+Y force", "-Y force", "+Z force", "-Z force"};
    int                axis, sgn, n = 0;

    for (axis = 0; axis < AXES; axis++)
    {
        for (sgn = 1; sgn >= -1; sgn -= 2)
        {
            float Lin[3] = {0.0f, 0.0f, 0.0f};
            Lin[axis]    = 100.0f * (float)sgn;
            ExpectDelivered(Names[n++], Lin, Zero3, 0.05);
        }
    }
}

/* README Allocation: pure torque demands about each body axis, both signs, are delivered (force-free) */
/* Verifies: FSW-RCS-001 */
void Test_Allocate_PureTorqueEachAxisBothSigns(void)
{
    static const char *Names[6] = {"+X torque", "-X torque", "+Y torque", "-Y torque", "+Z torque", "-Z torque"};
    int                axis, sgn, n = 0;

    for (axis = 0; axis < AXES; axis++)
    {
        for (sgn = 1; sgn >= -1; sgn -= 2)
        {
            float Ang[3] = {0.0f, 0.0f, 0.0f};
            Ang[axis]    = 100.0f * (float)sgn;
            ExpectDelivered(Names[n++], Zero3, Ang, 0.12);
        }
    }
}

/* README Allocation: force and torque together, with the cancellation between thrusters kept exact */
/* Verifies: FSW-RCS-001 */
void Test_Allocate_CombinedForceAndTorqueDelivered(void)
{
    const float Lin[3] = {40.0f, -30.0f, 50.0f};
    const float Ang[3] = {-25.0f, 35.0f, 45.0f};

    ExpectDelivered("combined 6-DOF demand", Lin, Ang, 0.12);
}

/* README Allocation: the achieved impulse reported in the result equals what the on-times deliver per the table */
void Test_Allocate_ReportedAchievedMatchesGeometry(void)
{
    const float       Lin[3] = {10.0f, 20.0f, -15.0f};
    const float       Ang[3] = {5.0f, -12.0f, 9.0f};
    RCS_AllocResult_t Out;
    double            F[3], T[3], Res2 = 0.0;
    int               k;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Ang, &Out);
    RCS_UT_Achieved(&RCS_UT_Tbl, Out.OnTime_s, F, T);
    for (k = 0; k < 3; k++)
    {
        UtAssert_DoubleCmpAbs(Out.AchievedLin_Ns[k], F[k], 1.0e-2, "AchievedLin_Ns[%d]", k);
        UtAssert_DoubleCmpAbs(Out.AchievedAng_Nms[k], T[k], 1.0e-2, "AchievedAng_Nms[%d]", k);
        Res2 += (Lin[k] - F[k]) * (Lin[k] - F[k]) + (Ang[k] - T[k]) * (Ang[k] - T[k]);
    }
    UtAssert_DoubleCmpAbs(Out.ResidualNorm, sqrt(Res2), 1.0e-2, "ResidualNorm is |request - achieved|");
}

/* README Allocation: a thruster cleared in the table is never used, and the rest still deliver */
/* Verifies: FSW-RCS-001 */
void Test_Allocate_DisabledThrusterNeverUsed(void)
{
    const float       Lin[3] = {0.0f, 0.0f, 30.0f};
    RCS_AllocResult_t Out;
    uint32            i;

    /* with the full set +Z uses T04..T07; take T04 out and ask again */
    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    UtAssert_True(Out.OnTime_s[4] > 0.0f, "precondition: T04 is used for +Z with the flight table");

    RCS_UT_Tbl.Thruster[4].Enabled = 0;
    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    UtAssert_True(Out.OnTime_s[4] == 0.0f, "T04 disabled: never fired");
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "T04 disabled: outputs sane");

    /* the aft deorbit thrusters T00..T03 are disabled in the flight table: no demand fires them */
    RCS_UT_Tbl = RCS_UT_FlightTbl;
    for (i = 0; i < 20; i++)
    {
        float L[3] = {30.0f * Rand1(), 30.0f * Rand1(), 30.0f * Rand1()};
        float A[3] = {30.0f * Rand1(), 30.0f * Rand1(), 30.0f * Rand1()};
        RCS_Allocate(&RCS_UT_Tbl, L, A, &Out);
        if (Out.OnTime_s[0] != 0.0f || Out.OnTime_s[1] != 0.0f || Out.OnTime_s[2] != 0.0f ||
            Out.OnTime_s[3] != 0.0f)
        {
            UtAssert_Failed("deorbit thruster fired on demand %u", (unsigned)i);
        }
    }
}

/* README Allocation: every output of the solve is non-negative, finite and within [0, MaxOnTime_s] over a sweep of demands */
/* Verifies: FSW-RCS-001, FSW-RCS-002 */
void Test_Allocate_SweepOutputsAlwaysSane(void)
{
    uint32 i, Bad = 0, Sat = 0;

    for (i = 0; i < 400; i++)
    {
        const float       Scale = (i % 4 == 0) ? 400.0f : (i % 4 == 1) ? 60.0f : (i % 4 == 2) ? 8.0f : 1.0f;
        float             L[3]  = {Scale * Rand1(), Scale * Rand1(), Scale * Rand1()};
        float             A[3]  = {Scale * Rand1(), Scale * Rand1(), Scale * Rand1()};
        RCS_AllocResult_t Out;

        RCS_Allocate(&RCS_UT_Tbl, L, A, &Out);
        if (!OutputsSane(&RCS_UT_Tbl, &Out))
            Bad++;
        if (Out.Saturated)
            Sat++;
    }
    UtAssert_UINT32_EQ(Bad, 0);
    UtAssert_True(Sat > 0, "sweep reaches the saturated regime (%u saturated of 400)", (unsigned)Sat);
}

/* README PWM: a request too big for the cycle is scaled down whole, so the longest pulse is exactly MaxOnTime_s and the direction is kept */
/* Verifies: FSW-RCS-001, FSW-RCS-002 */
void Test_Allocate_LargeDemandSaturatesKeepingDirection(void)
{
    const float       Lin[3] = {1.0e5f, 0.0f, 0.0f};
    RCS_AllocResult_t Out;
    double            F[3], T[3], Dot, Nf;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);

    UtAssert_True(Out.Saturated, "saturated flag set");
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "bounded, finite outputs");
    UtAssert_DoubleCmpAbs(Out.MaxOnTime_s, RCS_UT_Tbl.MaxOnTime_s, 1.0e-6, "longest pulse is MaxOnTime_s");

    RCS_UT_Achieved(&RCS_UT_Tbl, Out.OnTime_s, F, T);
    Nf  = sqrt(F[0] * F[0] + F[1] * F[1] + F[2] * F[2]);
    Dot = F[0] / Nf; /* cosine against +X */
    UtAssert_True(Nf > 0.0, "some impulse is delivered");
    UtAssert_True(Dot > 0.95, "best-effort direction: cos(achieved, +X) = %.3f", Dot);
}

/* README PWM: scaling is direction-preserving - 10x the request saturates and its on-times are proportional to the unsaturated solution of the same direction */
/* Verifies: FSW-RCS-002 */
void Test_Allocate_SaturationScalesWholeSolution(void)
{
    const float       Lin[3]  = {0.0f, 100.0f, 0.0f}; /* spreads over 8 thrusters, longest 0.161 s */
    const float       Lin2[3] = {0.0f, 400.0f, 0.0f};
    RCS_AllocResult_t Base, Big;
    uint32            i;
    double            Ratio = 0.0;
    bool              Proportional = true;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Base);
    RCS_Allocate(&RCS_UT_Tbl, Lin2, Zero3, &Big);
    UtAssert_True(!Base.Saturated, "base request not saturated");
    UtAssert_True(Big.Saturated, "4x request saturated");
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Big), "saturated outputs sane");

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        if (Base.OnTime_s[i] > 0.0f)
        {
            double r = (double)Big.OnTime_s[i] / Base.OnTime_s[i];
            if (Ratio == 0.0)
                Ratio = r;
            else if (fabs(r - Ratio) > 0.02 * Ratio)
                Proportional = false;
        }
        else if (Big.OnTime_s[i] != 0.0f)
        {
            Proportional = false;
        }
    }
    UtAssert_True(Proportional && Ratio > 1.0, "saturated on-times are the base on-times times one factor (%.3f)", Ratio);
    UtAssert_DoubleCmpAbs(Big.MaxOnTime_s, RCS_UT_Tbl.MaxOnTime_s, 1.0e-6, "longest pulse at the limit");
}

/* README PWM: a pulse below half the minimum impulse bit is dropped, and the loss shows in the residual */
/* Verifies: FSW-RCS-003 */
void Test_Allocate_SubHalfMinimumPulsesDropped(void)
{
    const float       Lin[3] = {0.0f, 0.0f, 1.0f}; /* ~0.3 N.s per thruster, 0.0007 s */
    RCS_AllocResult_t Out;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    UtAssert_True(Out.Drops > 0, "drops counted (%u)", (unsigned)Out.Drops);
    UtAssert_UINT32_EQ(Out.Rounds, 0);
    UtAssert_UINT32_EQ(Out.FiredMask, 0);
    UtAssert_DoubleCmpAbs(Out.ResidualNorm, 1.0, 1.0e-4, "residual equals the whole request");
    UtAssert_True(Out.AchievedLin_Ns[2] == 0.0f, "nothing delivered");
}

/* README PWM: a pulse between half the minimum and the minimum is rounded UP to the minimum impulse bit */
/* Verifies: FSW-RCS-003 */
void Test_Allocate_PulsesAtLeastHalfMinimumRoundedUp(void)
{
    const float       Lin[3] = {0.0f, 0.0f, 20.0f}; /* ~6 N.s per +Z thruster = 0.015 s, between 0.010 and 0.020 */
    RCS_AllocResult_t Out;
    uint32            i, Fired = 0;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    UtAssert_True(Out.Rounds > 0, "round-ups counted (%u)", (unsigned)Out.Rounds);
    UtAssert_UINT32_EQ(Out.Drops, 0);
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        if (Out.OnTime_s[i] > 0.0f)
        {
            Fired++;
            UtAssert_DoubleCmpAbs(Out.OnTime_s[i], RCS_UT_Tbl.MinOnTime_s, 1.0e-6, "T%02u pulse is the minimum", (unsigned)i);
        }
    }
    UtAssert_UINT32_EQ(Out.Rounds, Fired);
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "outputs sane");
}

/* README Allocation: when no enabled thruster can push the requested way, the result is all-closed, not garbage */
/* Verifies: FSW-RCS-001 */
void Test_Allocate_InfeasibleDirectionGivesZeroNotGarbage(void)
{
    const float       Lin[3] = {0.0f, 0.0f, -20.0f};
    RCS_AllocResult_t Out;
    uint32            i;

    /* only T04..T07 enabled: all push +Z, none can push -Z */
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        RCS_UT_Tbl.Thruster[i].Enabled = (i >= 4 && i < 8) ? 1 : 0;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "outputs sane");
    UtAssert_UINT32_EQ(Out.FiredMask, 0);
    UtAssert_DoubleCmpAbs(Out.ResidualNorm, 20.0, 1.0e-3, "the whole request is residual");
}

/* README Allocation: a table with a subset of thrusters (NumThrusters < 16) never fires beyond its count */
void Test_Allocate_OnlyFirstNumThrustersUsed(void)
{
    const float       Lin[3] = {0.0f, 0.0f, 30.0f};
    RCS_AllocResult_t Out;
    uint32            i;

    RCS_UT_Tbl.NumThrusters = 6; /* T04, T05 enabled only */
    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    for (i = 6; i < RCS_MAX_THRUSTERS; i++)
        UtAssert_True(Out.OnTime_s[i] == 0.0f, "T%02u beyond NumThrusters stays closed", (unsigned)i);
    UtAssert_True(OutputsSane(&RCS_UT_Tbl, &Out), "outputs sane");
}

/* Robustness: a NaN in the request must not make a valve command non-finite */
void Test_Allocate_NanRequestGivesFiniteOnTimes(void)
{
    const float       Lin[3] = {NAN, 5.0f, 0.0f};
    const float       Ang[3] = {0.0f, NAN, 3.0f};
    RCS_AllocResult_t Out;
    uint32            i;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Ang, &Out);
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        UtAssert_True(isfinite(Out.OnTime_s[i]) && Out.OnTime_s[i] >= 0.0f &&
                          Out.OnTime_s[i] <= RCS_UT_Tbl.MaxOnTime_s,
                      "NaN request: on-time %u is %g", (unsigned)i, (double)Out.OnTime_s[i]);
    UtAssert_UINT32_EQ(Out.FiredMask, 0);
}

/* Robustness: an infinite request must not make a valve command non-finite */
void Test_Allocate_InfiniteRequestGivesFiniteOnTimes(void)
{
    const float       Lin[3] = {INFINITY, 0.0f, 0.0f};
    RCS_AllocResult_t Out;
    uint32            i;

    RCS_Allocate(&RCS_UT_Tbl, Lin, Zero3, &Out);
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        UtAssert_True(isfinite(Out.OnTime_s[i]) && Out.OnTime_s[i] >= 0.0f &&
                          Out.OnTime_s[i] <= RCS_UT_Tbl.MaxOnTime_s,
                      "Inf request: on-time %u is %g", (unsigned)i, (double)Out.OnTime_s[i]);
}

/* Robustness: a non-finite request is a coast - nothing fired, every output zero and finite */
void Test_Allocate_NonFiniteRequestCoasts(void)
{
    const float       Nan3[3] = {NAN, 0.0f, 0.0f};
    const float       Inf3[3] = {0.0f, -INFINITY, 0.0f};
    RCS_AllocResult_t Out;
    RCS_AllocResult_t Zeros;

    memset(&Zeros, 0, sizeof(Zeros));
    RCS_Allocate(&RCS_UT_Tbl, Nan3, Zero3, &Out);
    UtAssert_MemCmp(&Out, &Zeros, sizeof(Out), "NaN request: result all zero");
    RCS_Allocate(&RCS_UT_Tbl, Zero3, Inf3, &Out);
    UtAssert_MemCmp(&Out, &Zeros, sizeof(Out), "Inf request: result all zero");
}

void UtTest_Setup(void)
{
    UtTest_Add(Test_Validate_FlightTableAccepted, RCS_UT_Setup, RCS_UT_Teardown, "Validate_FlightTableAccepted");
    UtTest_Add(Test_Validate_BadPropellantFieldsRejected, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_BadPropellantFieldsRejected");
    UtTest_Add(Test_Validate_AutoIsolateRange, RCS_UT_Setup, RCS_UT_Teardown, "Validate_AutoIsolateRange");
    UtTest_Add(Test_Validate_ZeroThrustersRejected, RCS_UT_Setup, RCS_UT_Teardown, "Validate_ZeroThrustersRejected");
    UtTest_Add(Test_Validate_TooManyThrustersRejected, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_TooManyThrustersRejected");
    UtTest_Add(Test_Validate_BadTimingRejected, RCS_UT_Setup, RCS_UT_Teardown, "Validate_BadTimingRejected");
    UtTest_Add(Test_Validate_MaxEqualMinAccepted, RCS_UT_Setup, RCS_UT_Teardown, "Validate_MaxEqualMinAccepted");
    UtTest_Add(Test_Validate_NonUnitEnabledDirectionRejected, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_NonUnitEnabledDirectionRejected");
    UtTest_Add(Test_Validate_DirectionWithinToleranceAccepted, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_DirectionWithinToleranceAccepted");
    UtTest_Add(Test_Validate_DisabledThrusterDirectionIgnored, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_DisabledThrusterDirectionIgnored");
    UtTest_Add(Test_Validate_FewerThanSixEnabledRejected, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_FewerThanSixEnabledRejected");
    UtTest_Add(Test_Validate_EnabledCountLimitedToNumThrusters, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_EnabledCountLimitedToNumThrusters");
    UtTest_Add(Test_Validate_NonFiniteFieldsRejected, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_NonFiniteFieldsRejected");
    UtTest_Add(Test_Validate_DisabledThrusterNonFiniteIgnored, RCS_UT_Setup, RCS_UT_Teardown,
               "Validate_DisabledThrusterNonFiniteIgnored");

    UtTest_Add(Test_Allocate_ZeroDemandGivesAllZero, RCS_UT_Setup, RCS_UT_Teardown, "Allocate_ZeroDemandGivesAllZero");
    UtTest_Add(Test_Allocate_TinyDemandTreatedAsCoast, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_TinyDemandTreatedAsCoast");
    UtTest_Add(Test_Allocate_PureForceEachAxisBothSigns, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_PureForceEachAxisBothSigns");
    UtTest_Add(Test_Allocate_PureTorqueEachAxisBothSigns, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_PureTorqueEachAxisBothSigns");
    UtTest_Add(Test_Allocate_CombinedForceAndTorqueDelivered, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_CombinedForceAndTorqueDelivered");
    UtTest_Add(Test_Allocate_ReportedAchievedMatchesGeometry, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_ReportedAchievedMatchesGeometry");
    UtTest_Add(Test_Allocate_DisabledThrusterNeverUsed, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_DisabledThrusterNeverUsed");
    UtTest_Add(Test_Allocate_SweepOutputsAlwaysSane, RCS_UT_Setup, RCS_UT_Teardown, "Allocate_SweepOutputsAlwaysSane");
    UtTest_Add(Test_Allocate_LargeDemandSaturatesKeepingDirection, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_LargeDemandSaturatesKeepingDirection");
    UtTest_Add(Test_Allocate_SaturationScalesWholeSolution, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_SaturationScalesWholeSolution");
    UtTest_Add(Test_Allocate_SubHalfMinimumPulsesDropped, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_SubHalfMinimumPulsesDropped");
    UtTest_Add(Test_Allocate_PulsesAtLeastHalfMinimumRoundedUp, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_PulsesAtLeastHalfMinimumRoundedUp");
    UtTest_Add(Test_Allocate_InfeasibleDirectionGivesZeroNotGarbage, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_InfeasibleDirectionGivesZeroNotGarbage");
    UtTest_Add(Test_Allocate_OnlyFirstNumThrustersUsed, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_OnlyFirstNumThrustersUsed");
    UtTest_Add(Test_Allocate_NanRequestGivesFiniteOnTimes, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_NanRequestGivesFiniteOnTimes");
    UtTest_Add(Test_Allocate_InfiniteRequestGivesFiniteOnTimes, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_InfiniteRequestGivesFiniteOnTimes");
    UtTest_Add(Test_Allocate_NonFiniteRequestCoasts, RCS_UT_Setup, RCS_UT_Teardown,
               "Allocate_NonFiniteRequestCoasts");
}
