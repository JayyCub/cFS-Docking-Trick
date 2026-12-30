/* SPDX-License-Identifier: Apache-2.0 */
/*
** Unit tests for nav_filter.c (the NAV estimation core, no cFE calls).
**
** Truth and sensors come from utilities/nav_test_fixture.c: the ISS on a
** circular orbit, the chaser on the docking axis at a fixed range, noise-free
** sensors, the flight configuration table. Each test names the README
** (fsw/apps/nav/README.md) behaviour it checks.
*/

#include <math.h>
#include <string.h>

#include "nav_filter.h"
#include "nav_status.h"
#include "nav_test_fixture.h"
#include "rpod_math.h"
#include "uttest.h"
#include "utassert.h"

#define DT 0.2 /* cycle length (s); Sc.CycleDt_s is the same value as a float */

static NAV_CfgTbl_t       Cfg;
static NAV_UT_Scenario_t  Sc;
static NAV_State_t        St;
static NAV_Output_t       Out;
static SIMLINK_SimState_t In;
static NAV_UT_Truth_t     Tr;

static void Test_Setup(void)
{
    NAV_UT_GetFlightCfg(&Cfg);
    NAV_UT_ScenarioInit(&Sc, &Cfg, 30.0);
    NAV_Reset(&St);
    memset(&Out, 0, sizeof(Out));
    memset(&In, 0, sizeof(In));
    memset(&Tr, 0, sizeof(Tr));
}

static void Test_TearDown(void)
{
}

/* The frame for cycle k (time k * DT), without stepping */
static void MakeIn(uint32 k)
{
    NAV_UT_MakeFrame(&Sc, &Cfg, (double)k * DT, &In, &Tr);
}

/* Run cycles [from, from + count); returns the next cycle number. In, Tr and Out hold the last one. */
static uint32 Run(uint32 from, uint32 count)
{
    uint32 k;
    for (k = from; k < from + count; k++)
    {
        MakeIn(k);
        NAV_Step(&St, &Cfg, &In, &Out);
    }
    return k;
}

#define ASSERT_NEAR(actual, expected, tol, what) \
    UtAssert_DoubleCmpAbs((double)(actual), (double)(expected), (tol), what)

#define ASSERT_VEC3_NEAR(a, b, tol, what) UtAssert_True(NAV_UT_Dist3((a), (b)) <= (tol), "%s: |err| = %g", what, NAV_UT_Dist3((a), (b)))

static bool AllZero(const float *f, int n)
{
    int i;
    for (i = 0; i < n; i++)
        if (f[i] != 0.0f)
            return false;
    return true;
}

/* Cycles of settled estimation used by most tests (20 s) */
#define SETTLE 100u

/* ======================================================================= */
/* NAV_CheckConfig                                                          */
/* ======================================================================= */

/* One rejection case: mutate a good table and expect the message */
typedef struct
{
    const char *What;
    void (*Mutate)(NAV_CfgTbl_t *);
} CfgCase_t;

static void CheckCases(const CfgCase_t *Cases, size_t N, const char *Expected)
{
    size_t       i;
    NAV_CfgTbl_t T;
    const char  *Why;

    for (i = 0; i < N; i++)
    {
        T = Cfg;
        Cases[i].Mutate(&T);
        Why = NAV_CheckConfig(&T);
        UtAssert_NOT_NULL(Why);
        if (Why != NULL)
            UtAssert_True(strcmp(Why, Expected) == 0, "%s -> \"%s\" (want \"%s\")", Cases[i].What, Why, Expected);
    }
}

#define CASE(name, stmt)                      \
    static void Mut_##name(NAV_CfgTbl_t *T)   \
    {                                         \
        stmt;                                 \
    }
#define ENTRY(name) {#name, Mut_##name}

/* README "Table": NAV_CheckConfig validates every load */
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_AcceptsFlightTable(void)
{
    UtAssert_NULL(NAV_CheckConfig(&Cfg));
}

CASE(ChaserPortQuatScaled, T->ChaserPortQuat_B[3] = 1.1f)
CASE(RpsQuatZero, memset(T->RpsQuat_B, 0, sizeof(T->RpsQuat_B)))
CASE(TargetPortQuatNaN, T->TargetPortQuat_T[0] = NAN)
CASE(DockedQuatInf, T->DockedQuat_TP[1] = INFINITY)
/* README "Table": geometry quaternions must be unit length */
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonUnitGeometryQuaternion(void)
{
    static const CfgCase_t C[] = {ENTRY(ChaserPortQuatScaled), ENTRY(RpsQuatZero), ENTRY(TargetPortQuatNaN),
                                  ENTRY(DockedQuatInf)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "a geometry quaternion is not unit length");
}

CASE(ChaserPortPosNaN, T->ChaserPortPos_B[2] = NAN)
CASE(RpsPosInf, T->RpsPos_B[0] = INFINITY)
CASE(TargetPortPosNaN, T->TargetPortPos_T[1] = NAN)
/* README "Table": geometry positions must be finite */
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonFiniteGeometryPosition(void)
{
    static const CfgCase_t C[] = {ENTRY(ChaserPortPosNaN), ENTRY(RpsPosInf), ENTRY(TargetPortPosNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "a geometry position is not finite");
}

CASE(AgeZero, T->IssLinkMaxAge_s = 0.0f)
CASE(AgeNegative, T->IssLinkMaxAge_s = -1.0f)
CASE(AgeTooLong, T->IssLinkMaxAge_s = 600.5f)
CASE(AgeNaN, T->IssLinkMaxAge_s = NAN)
/* README "Estimation" step 0: IssLinkMaxAge_s bounds how long a broadcast is held */
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsIssLinkMaxAgeOutOfRange(void)
{
    static const CfgCase_t C[] = {ENTRY(AgeZero), ENTRY(AgeNegative), ENTRY(AgeTooLong), ENTRY(AgeNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "IssLinkMaxAge_s outside (0, 600]");

    T.IssLinkMaxAge_s = 600.0f; /* the limit itself is allowed */
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(GpsSigmaZero, T->RelGpsSigma_m = 0.0f)
CASE(GpsSigmaNaN, T->RelGpsSigma_m = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonPositiveRelGpsSigma(void)
{
    static const CfgCase_t C[] = {ENTRY(GpsSigmaZero), ENTRY(GpsSigmaNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "RelGpsSigma_m is not positive");
}

CASE(GpsTauZero, T->RelGpsTau_s = 0.0f)
CASE(GpsTauHuge, T->RelGpsTau_s = 1.1e5f)
CASE(GpsTauNaN, T->RelGpsTau_s = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsRelGpsTauOutOfRange(void)
{
    static const CfgCase_t C[] = {ENTRY(GpsTauZero), ENTRY(GpsTauHuge), ENTRY(GpsTauNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "RelGpsTau_s outside (0, 1e5]");
}

CASE(FixAgeZero, T->PreciseFixMaxAge_s = 0.0f)
CASE(FixAgeTooLong, T->PreciseFixMaxAge_s = 601.0f)
CASE(FixAgeNaN, T->PreciseFixMaxAge_s = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsPreciseFixMaxAgeOutOfRange(void)
{
    static const CfgCase_t C[] = {ENTRY(FixAgeZero), ENTRY(FixAgeTooLong), ENTRY(FixAgeNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "PreciseFixMaxAge_s outside (0, 600]");
}

CASE(IssAttNoiseNegative, T->IssAttNoise_rad = -1.0e-6f)
CASE(IssAttNoiseNaN, T->IssAttNoise_rad = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNegativeIssAttNoise(void)
{
    static const CfgCase_t C[] = {ENTRY(IssAttNoiseNegative), ENTRY(IssAttNoiseNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "IssAttNoise_rad is negative");
    T.IssAttNoise_rad = 0.0f; /* zero jitter is a valid model */
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(RangeSigmaZero, T->RpsRangeSigma_m = 0.0f)
CASE(RangeFracNegative, T->RpsRangeSigmaFrac = -0.1f)
CASE(AngleSigmaZero, T->RpsAngleSigma_rad = 0.0f)
CASE(AttSigmaZero, T->AttSigma_rad = 0.0f)
CASE(PoseSigmaNaN, T->RpsPoseSigma_rad = NAN)
/* README "Table": the sensor noise model must be positive */
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonPositiveMeasurementSigma(void)
{
    static const CfgCase_t C[] = {ENTRY(RangeSigmaZero), ENTRY(RangeFracNegative), ENTRY(AngleSigmaZero),
                                  ENTRY(AttSigmaZero), ENTRY(PoseSigmaNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "a measurement sigma is not positive");
    T.RpsRangeSigmaFrac = 0.0f; /* the proportional term may be zero */
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(AccelNoiseNegative, T->AccelNoise_mss = -1.0f)
CASE(DvNoiseNegative, T->DeltaVNoise_ms = -1.0f)
CASE(BothNoisesZero, T->AccelNoise_mss = 0.0f; T->DeltaVNoise_ms = 0.0f)
CASE(GyroNoiseZero, T->GyroNoise_rads = 0.0f)
CASE(AccelBiasWalkNegative, T->AccelBiasWalk_mss = -1.0f)
CASE(GyroBiasWalkNegative, T->GyroBiasWalk_rads = -1.0f)
CASE(AccelNoiseNaN, T->AccelNoise_mss = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsBadProcessNoise(void)
{
    static const CfgCase_t C[] = {ENTRY(AccelNoiseNegative),  ENTRY(DvNoiseNegative),       ENTRY(BothNoisesZero),
                                  ENTRY(GyroNoiseZero),       ENTRY(AccelBiasWalkNegative), ENTRY(GyroBiasWalkNegative),
                                  ENTRY(AccelNoiseNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "process noise must be positive");

    /* one of the two Δv noise terms may be zero, as long as the other is not */
    T.AccelNoise_mss = 0.0f;
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(InitVelSigmaZero, T->InitVelSigma_ms = 0.0f)
CASE(InitAccelBiasSigmaZero, T->InitAccelBiasSigma_mss = 0.0f)
CASE(InitGyroBiasSigmaNaN, T->InitGyroBiasSigma_rads = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonPositiveInitialSigma(void)
{
    static const CfgCase_t C[] = {ENTRY(InitVelSigmaZero), ENTRY(InitAccelBiasSigmaZero), ENTRY(InitGyroBiasSigmaNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "an initial sigma is not positive");
}

CASE(GateZero, T->GateSigma = 0.0f)
CASE(MaxRejectsZero, T->MaxConsecRejects = 0)
/* README "Estimation": chi-square gate and re-initialisation after MaxConsecRejects */
/* Verifies: FSW-NAV-011, FSW-NAV-005 */
static void Test_NAV_CheckConfig_RejectsBadGateOrRejectLimit(void)
{
    static const CfgCase_t C[] = {ENTRY(GateZero), ENTRY(MaxRejectsZero)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "GateSigma or MaxConsecRejects not positive");
}

CASE(MaxPosZero, T->MaxPosSigma_m = 0.0f)
CASE(MaxVelNegative, T->MaxVelSigma_ms = -1.0f)
CASE(MaxAttNaN, T->MaxAttSigma_rad = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNonPositiveValiditySigmaLimit(void)
{
    static const CfgCase_t C[] = {ENTRY(MaxPosZero), ENTRY(MaxVelNegative), ENTRY(MaxAttNaN)};
    CheckCases(C, sizeof(C) / sizeof(C[0]), "a validity sigma limit is not positive");
}

CASE(NormTolZero, T->QuatNormTol = 0.0f)
CASE(NormTolTooLarge, T->QuatNormTol = 0.11f)
CASE(NormTolNaN, T->QuatNormTol = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsQuatNormTolOutOfRange(void)
{
    static const CfgCase_t C[] = {ENTRY(NormTolZero), ENTRY(NormTolTooLarge), ENTRY(NormTolNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "QuatNormTol outside (0, 0.1]");
    T.QuatNormTol = 0.1f;
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(NoGyroZero, T->NoGyroRateSigma_rads = 0.0)
CASE(NoGyroTooLarge, T->NoGyroRateSigma_rads = 1.5)
CASE(NoGyroNaN, T->NoGyroRateSigma_rads = NAN)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsNoGyroRateSigmaOutOfRange(void)
{
    static const CfgCase_t C[] = {ENTRY(NoGyroZero), ENTRY(NoGyroTooLarge), ENTRY(NoGyroNaN)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "NoGyroRateSigma_rads outside (0, 1]");
    T.NoGyroRateSigma_rads = 1.0;
    UtAssert_NULL(NAV_CheckConfig(&T));
}

CASE(IssErrSigmaNegative, T->IssAttErrSigma_rad = -1.0e-6f)
CASE(IssErrSigmaTooLarge, T->IssAttErrSigma_rad = 0.2f)
CASE(IssErrTauZero, T->IssAttErrTau_s = 0.0f)
CASE(IssErrTauNaN, T->IssAttErrTau_s = NAN)
CASE(IssErrMaxNegative, T->IssAttErrMax_rad = -1.0e-6f)
CASE(IssErrMaxTooLarge, T->IssAttErrMax_rad = 0.2f)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsBadIssAttErrModel(void)
{
    static const CfgCase_t C[] = {ENTRY(IssErrSigmaNegative), ENTRY(IssErrSigmaTooLarge), ENTRY(IssErrTauZero),
                                  ENTRY(IssErrTauNaN),        ENTRY(IssErrMaxNegative),   ENTRY(IssErrMaxTooLarge)};
    NAV_CfgTbl_t           T = Cfg;

    CheckCases(C, sizeof(C) / sizeof(C[0]), "the ISS attitude error model is out of range");
    T.IssAttErrSigma_rad = 0.0f; /* trust the broadcast as it is */
    T.IssAttErrMax_rad   = 0.0f;
    UtAssert_NULL(NAV_CheckConfig(&T));
}

/* ======================================================================= */
/* Quaternion helpers                                                       */
/* ======================================================================= */

/* README "Files": shared quaternion helpers; identity is the neutral element */
/* Verifies: */
static void Test_NAV_QuatMul_IdentityIsNeutral(void)
{
    const float id[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    const float q[4]  = {0.1f, -0.2f, 0.3f, 0.9273618f};
    float       out[4];

    NAV_QuatMul(id, q, out);
    UtAssert_MemCmp(out, q, sizeof(q), "identity (x) q = q");
    NAV_QuatMul(q, id, out);
    UtAssert_MemCmp(out, q, sizeof(q), "q (x) identity = q");
}

/* Verifies: */
static void Test_NAV_QuatMul_HamiltonUnitProducts(void)
{
    const float i[4] = {1, 0, 0, 0}, j[4] = {0, 1, 0, 0}, k[4] = {0, 0, 1, 0}, one[4] = {0, 0, 0, 1};
    const float mi[4] = {-1, 0, 0, 0}, mj[4] = {0, -1, 0, 0}, mk[4] = {0, 0, -1, 0}, mone[4] = {0, 0, 0, -1};
    float       o[4];

    NAV_QuatMul(i, j, o);
    UtAssert_MemCmp(o, k, sizeof(o), "i j = k");
    NAV_QuatMul(j, k, o);
    UtAssert_MemCmp(o, i, sizeof(o), "j k = i");
    NAV_QuatMul(k, i, o);
    UtAssert_MemCmp(o, j, sizeof(o), "k i = j");
    NAV_QuatMul(j, i, o);
    UtAssert_MemCmp(o, mk, sizeof(o), "j i = -k (not commutative)");
    NAV_QuatMul(k, j, o);
    UtAssert_MemCmp(o, mi, sizeof(o), "k j = -i");
    NAV_QuatMul(i, k, o);
    UtAssert_MemCmp(o, mj, sizeof(o), "i k = -j");
    NAV_QuatMul(i, i, o);
    UtAssert_MemCmp(o, mone, sizeof(o), "i i = -1");
    (void)one;
}

/* Rotation composition: the product a (x) b rotates like a applied after b */
/* Verifies: */
static void Test_NAV_QuatMul_MatchesHandComputedRotation(void)
{
    const float s    = 0.70710678f;
    const float qz90[4] = {0, 0, s, s}; /* +90 deg about z */
    const float qx90[4] = {s, 0, 0, s}; /* +90 deg about x */
    const float v[3]    = {1.0f, 0.0f, 0.0f};
    float       q[4], r[3], t[3];

    /* z90 alone: x -> y (by hand: rotating (1,0,0) 90 deg counter-clockwise about z) */
    RPOD_QuatRotatef(qz90, v, r);
    ASSERT_NEAR(r[0], 0.0, 1e-6, "z90 x.x");
    ASSERT_NEAR(r[1], 1.0, 1e-6, "z90 x.y");
    ASSERT_NEAR(r[2], 0.0, 1e-6, "z90 x.z");

    /* (x90 (x) z90) v = x90 (z90 v) = x90 (0,1,0) = (0,0,1), by hand */
    NAV_QuatMul(qx90, qz90, q);
    RPOD_QuatRotatef(q, v, r);
    ASSERT_NEAR(r[0], 0.0, 1e-6, "composed x");
    ASSERT_NEAR(r[1], 0.0, 1e-6, "composed y");
    ASSERT_NEAR(r[2], 1.0, 1e-6, "composed z");

    /* and the same step by step */
    RPOD_QuatRotatef(qz90, v, t);
    RPOD_QuatRotatef(qx90, t, r);
    ASSERT_NEAR(r[2], 1.0, 1e-6, "sequential rotation agrees");

    /* reversed order gives a different rotation: (z90 (x) x90) v = z90 v = (0,1,0) */
    NAV_QuatMul(qz90, qx90, q);
    RPOD_QuatRotatef(q, v, r);
    ASSERT_NEAR(r[1], 1.0, 1e-6, "reversed order y");
    ASSERT_NEAR(r[2], 0.0, 1e-6, "reversed order z");
}

/* Verifies: */
static void Test_NAV_QuatMul_AllowsOutputAliasingInput(void)
{
    const float s = 0.70710678f;
    float       a[4] = {0, 0, s, s}, b[4] = {s, 0, 0, s}, expect[4], c[4];

    NAV_QuatMul(a, b, expect);
    memcpy(c, a, sizeof(c));
    NAV_QuatMul(c, b, c);
    UtAssert_MemCmp(c, expect, sizeof(c), "out aliases a");
    memcpy(c, b, sizeof(c));
    NAV_QuatMul(a, c, c);
    UtAssert_MemCmp(c, expect, sizeof(c), "out aliases b");
}

/* README "Estimation": a slightly off-norm sensor quaternion is renormalised */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_QuatNormalize_RenormalisesWithinTolerance(void)
{
    float  q[4] = {0.0f, 0.0f, 0.0f, 1.005f};
    float  u[4] = {0.0f, 0.6f, 0.0f, 0.8f};
    double n;

    UtAssert_BOOL_TRUE(NAV_QuatNormalize(q, 0.01f));
    n = sqrt((double)q[0] * q[0] + (double)q[1] * q[1] + (double)q[2] * q[2] + (double)q[3] * q[3]);
    ASSERT_NEAR(n, 1.0, 1e-6, "unit norm after normalise");
    ASSERT_NEAR(q[3], 1.0, 1e-6, "direction kept");

    UtAssert_BOOL_TRUE(NAV_QuatNormalize(u, 0.01f));
    ASSERT_NEAR(u[1], 0.6, 1e-6, "already unit: unchanged y");
    ASSERT_NEAR(u[3], 0.8, 1e-6, "already unit: unchanged w");
}

/* README "Estimation": a corrupt quaternion (norm off by more than the tolerance) is discarded */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_QuatNormalize_RejectsOutsideToleranceAndLeavesInputAlone(void)
{
    float q[4]    = {0.0f, 0.0f, 0.0f, 1.05f};
    float keep[4] = {0.0f, 0.0f, 0.0f, 1.05f};
    float low[4]  = {0.0f, 0.0f, 0.0f, 0.9f};

    UtAssert_BOOL_FALSE(NAV_QuatNormalize(q, 0.01f));
    UtAssert_MemCmp(q, keep, sizeof(q), "rejected quaternion not modified");
    UtAssert_BOOL_FALSE(NAV_QuatNormalize(low, 0.01f));
    UtAssert_BOOL_TRUE(NAV_QuatNormalize(low, 0.11f));
}

/* Verifies: FSW-NAV-007 */
static void Test_NAV_QuatNormalize_RejectsNonFinite(void)
{
    float nan_q[4] = {NAN, 0.0f, 0.0f, 1.0f};
    float inf_q[4] = {0.0f, INFINITY, 0.0f, 1.0f};
    float zero[4]  = {0.0f, 0.0f, 0.0f, 0.0f};

    UtAssert_BOOL_FALSE(NAV_QuatNormalize(nan_q, 0.01f));
    UtAssert_BOOL_FALSE(NAV_QuatNormalize(inf_q, 0.01f));
    UtAssert_BOOL_FALSE(NAV_QuatNormalize(zero, 0.01f));
}

/* ======================================================================= */
/* NAV_Reset / NAV_ResetFilter                                              */
/* ======================================================================= */

/* README "Commands": RESET_FILTER drops only the translation filter */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_ResetFilter_DropsOnlyTranslationFilter(void)
{
    uint32      k = Run(0, 20);
    NAV_State_t before = St;

    UtAssert_BOOL_TRUE(St.Filter.Initialized);
    NAV_ResetFilter(&St);
    UtAssert_BOOL_FALSE(St.Filter.Initialized);
    UtAssert_MemCmpValue(&St.Filter, 0, sizeof(St.Filter), "filter zeroed");
    UtAssert_MemCmp(&St.Att, &before.Att, sizeof(St.Att), "attitude filter untouched");
    UtAssert_MemCmp(&St.Iss, &before.Iss, sizeof(St.Iss), "ISS link state untouched");

    /* the next LIDAR fix initialises it again, attitude is still valid */
    k = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_INIT);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_FILTER_INIT | NAV_STATUS_ATT_VALID);
    UtAssert_BITMASK_UNSET(Out.Events, NAV_EVT_ATT_INIT);
}

/* README "Commands" / app init: NAV_Reset clears everything */
/* Verifies: FSW-NAV-003 */
static void Test_NAV_Reset_ClearsAllFilters(void)
{
    uint32 k = Run(0, 20);

    UtAssert_BOOL_TRUE(St.Att.Initialized);
    UtAssert_BOOL_TRUE(St.Iss.Have);
    NAV_Reset(&St);
    UtAssert_MemCmpValue(&St, 0, sizeof(St), "whole state zero");

    /* attitude, translation and the ISS link all start over */
    (void)Run(k, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_INIT | NAV_EVT_FILTER_INIT);
}

/* ======================================================================= */
/* NAV_Step: ISS link and LVLH                                              */
/* ======================================================================= */

/* README "Estimation" step 0: no broadcast, LVLH unknown, solution invalid */
/* Verifies: FSW-NAV-002 */
static void Test_NAV_Step_NoIssBroadcastLeavesSolutionInvalid(void)
{
    Sc.SensorValid &= ~SIMLINK_SENSOR_ISS_LINK;
    (void)Run(0, 10);

    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID);
    UtAssert_BOOL_FALSE(St.Iss.Lvlh);
    ASSERT_NEAR(Out.MeanMotion_rads, 0.0, 0.0, "mean motion is 0 without LVLH");
    UtAssert_BOOL_TRUE(AllZero(Out.DockFrameQuat_L, 4));
    UtAssert_BOOL_TRUE(AllZero(Out.AttQuat_L, 4));
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
}

/* README "Estimation" step 0: a broadcast is held and propagated two-body for IssLinkMaxAge_s, then LVLH is lost */
/* Verifies: FSW-NAV-002 */
static void Test_NAV_Step_IssBroadcastOlderThanMaxAgeInvalidatesSolution(void)
{
    uint32 k = Run(0, SETTLE);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_RELNAV_VALID);

    /* broadcast stops: still usable at ~25 s of age ... */
    Sc.SensorValid &= ~SIMLINK_SENSOR_ISS_LINK;
    k = Run(k, 125);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID);

    /* ... and gone at ~35 s */
    k = Run(k, 50);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_FILTER_INIT);
    UtAssert_BOOL_FALSE(St.Filter.Initialized);
    ASSERT_NEAR(Out.MeanMotion_rads, 0.0, 0.0, "mean motion 0");
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    /* a fresh broadcast restores it (the translation filter re-initialises) */
    Sc.SensorValid |= SIMLINK_SENSOR_ISS_LINK;
    (void)Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_ATT_VALID | NAV_STATUS_FILTER_INIT);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_INIT);
}

/* README "Estimation" step 0: the held broadcast is propagated over its age */
/* Verifies: FSW-NAV-002 */
static void Test_NAV_Step_HeldBroadcastIsPropagatedTwoBody(void)
{
    uint32 k = Run(0, SETTLE);
    double n = Tr.MeanMotion_rads;

    Sc.SensorValid &= ~SIMLINK_SENSOR_ISS_LINK;
    (void)Run(k, 125); /* 25 s without a broadcast: the ISS moved 25 s along its orbit */

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_LVLH_VALID);
    ASSERT_NEAR(Out.MeanMotion_rads / n, 1.0, 1e-6, "mean motion");
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 1e-5, "attitude in LVLH still right: %g",
                  NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B));
    UtAssert_True(NAV_UT_QuatAngle(Out.DockFrameQuat_L, Tr.DockFrameQuat_L) < 1e-6, "docking frame in LVLH");
    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 2e-3, "position in LVLH");
}

/* README "Estimation" step 0: LVLH from the state vector, anywhere on any orbit */
/* Verifies: FSW-NAV-002 */
static void Test_NAV_Step_LvlhFrameCorrectAroundOrbitsAndInclinations(void)
{
    static const double incl_deg[] = {0.0, 51.6, 90.0, 130.0};
    size_t              i;
    int                 j, m;
    uint32              worst_ok = 0, total = 0;

    for (i = 0; i < sizeof(incl_deg) / sizeof(incl_deg[0]); i++)
    {
        for (j = 0; j < 24; j++)
        for (m = 0; m < 6; m++)
        {
            NAV_UT_ScenarioInit(&Sc, &Cfg, 30.0);
            Sc.Incl_rad   = incl_deg[i] * 3.14159265358979323846 / 180.0;
            Sc.Theta0_rad = j * 2.0 * 3.14159265358979323846 / 24.0;
            Sc.Raan_rad   = m * 2.0 * 3.14159265358979323846 / 6.0;
            NAV_Reset(&St);
            (void)Run(0, 5);
            total++;
            if ((Out.Status & NAV_STATUS_ATT_VALID) && NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 1e-5 &&
                NAV_UT_QuatAngle(Out.DockFrameQuat_L, Tr.DockFrameQuat_L) < 1e-6 &&
                fabs(Out.MeanMotion_rads / Tr.MeanMotion_rads - 1.0) < 1e-6)
                worst_ok++;
        }
    }
    UtAssert_UINT32_EQ(worst_ok, total);
}

/* ======================================================================= */
/* NAV_Step: nominal estimation                                             */
/* ======================================================================= */

/* README "Estimation": with consistent sensors the solution becomes valid */
/* Verifies: FSW-NAV-003, FSW-NAV-004 */
static void Test_NAV_Step_ConsistentSensorsGiveValidSolution(void)
{
    uint32 k = Run(0, 1);

    /* first cycle: attitude and translation filters initialise, relative nav is not yet confident */
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID | NAV_STATUS_RATE_VALID | NAV_STATUS_FILTER_INIT |
                                         NAV_STATUS_RPS_USED | NAV_STATUS_DV_VALID | NAV_STATUS_ST_USED |
                                         NAV_STATUS_POSE_USED | NAV_STATUS_LVLH_VALID);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID | NAV_STATUS_RPS_REJECTED | NAV_STATUS_ATT_REJECTED |
                                           NAV_STATUS_GPS_USED);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_INIT | NAV_EVT_FILTER_INIT);
    UtAssert_BOOL_TRUE(Out.VelSigma_ms > Cfg.MaxVelSigma_ms);
    UtAssert_BOOL_TRUE(Out.RpsAvailable);

    /* and valid within a few seconds */
    while (k < 100 && !(Out.Status & NAV_STATUS_RELNAV_VALID))
        k = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID);
    UtAssert_BOOL_TRUE(k <= 60);
    UtAssert_BOOL_TRUE(Out.PosSigma_m <= Cfg.MaxPosSigma_m);
    UtAssert_BOOL_TRUE(Out.VelSigma_ms <= Cfg.MaxVelSigma_ms);
}

/* README "Estimation": position, velocity, range, closing speed and attitude error converge to truth */
/* Verifies: FSW-NAV-003, FSW-NAV-004, FSW-NAV-008 */
static void Test_NAV_Step_EstimateConvergesToTruth(void)
{
    (void)Run(0, SETTLE);

    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 2e-4, "CoM position, LVLH");
    ASSERT_VEC3_NEAR(Out.CmVel_L, Tr.CmVel_L, 2e-4, "CoM velocity, LVLH");
    ASSERT_VEC3_NEAR(Out.PortPos_D, Tr.PortPos_D, 2e-4, "port position, docking frame");
    ASSERT_VEC3_NEAR(Out.PortVel_D, Tr.PortVel_D, 2e-4, "port velocity, docking frame");
    ASSERT_NEAR(Out.Range_m, Tr.Range_m, 2e-4, "range");
    ASSERT_NEAR(Out.ClosingSpeed_ms, Tr.ClosingSpeed_ms, 2e-4, "closing speed");
    ASSERT_NEAR(Out.LateralOffset_m, Tr.LateralOffset_m, 2e-4, "lateral offset");
    ASSERT_VEC3_NEAR(Out.AttErr_B, Tr.AttErr_B, 1e-5, "attitude error to the docking attitude");
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 1e-5, "attitude in LVLH: %g",
                  NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B));
    UtAssert_True(NAV_UT_QuatAngle(Out.DockFrameQuat_L, Tr.DockFrameQuat_L) < 1e-6, "docking frame in LVLH");
    ASSERT_NEAR(Out.MeanMotion_rads / Tr.MeanMotion_rads, 1.0, 1e-6, "mean motion");
    /* a chaser held in LVLH has no rate relative to LVLH: the gyro reads orbit rate, NAV removes it */
    ASSERT_NEAR(Out.AngRate_B[0], 0.0, 2e-6, "rate rel. LVLH x");
    ASSERT_NEAR(Out.AngRate_B[1], 0.0, 2e-6, "rate rel. LVLH y");
    ASSERT_NEAR(Out.AngRate_B[2], 0.0, 2e-6, "rate rel. LVLH z");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID | NAV_STATUS_ATT_VALID);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
}

/* README "Estimation": range, lateral offset and closing speed are derived from the port quantities */
/* Verifies: FSW-NAV-008 */
static void Test_NAV_Step_DockingFrameQuantitiesAreSelfConsistent(void)
{
    double r, lat;

    (void)Run(0, SETTLE);
    r   = sqrt((double)Out.PortPos_D[0] * Out.PortPos_D[0] + (double)Out.PortPos_D[1] * Out.PortPos_D[1] +
             (double)Out.PortPos_D[2] * Out.PortPos_D[2]);
    lat = sqrt((double)Out.PortPos_D[0] * Out.PortPos_D[0] + (double)Out.PortPos_D[1] * Out.PortPos_D[1]);
    ASSERT_NEAR(Out.Range_m, r, 1e-5, "range = |port position|");
    ASSERT_NEAR(Out.LateralOffset_m, lat, 1e-5, "lateral = |xy|");
    ASSERT_NEAR(Out.ClosingSpeed_ms, Out.PortVel_D[2], 0.0, "closing speed = port velocity z");
    /* short of the port: Z < 0 */
    UtAssert_BOOL_TRUE(Out.PortPos_D[2] < 0.0f);
    ASSERT_NEAR(Out.PortPos_D[2], -30.0, 0.05, "30 m short of the port along the docking axis");
}

/* README "Estimation": the port point velocity includes omega x r */
/* Verifies: FSW-NAV-008 */
static void Test_NAV_Step_PortVelocityIncludesRotationTerm(void)
{
    float  w[3] = {0.0f, 0.0f, 0.0f}, wxr_B[3], wxr_L[3], expect[3], q_D_L[4];
    float  vel_L[3];
    int    i;
    uint32 k = Run(0, SETTLE);

    /* spin the chaser about its body Y at 0.01 rad/s on top of the held attitude: the gyro reads it */
    w[1] = 0.01f;
    MakeIn(k);
    In.GyroRate_B[1] += w[1];
    NAV_Step(&St, &Cfg, &In, &Out);

    /* expected: port point velocity = v_cm + omega x r_port, in D */
    RPOD_Cross3f(Out.AngRate_B, Cfg.ChaserPortPos_B, wxr_B);
    RPOD_QuatRotatef(Out.AttQuat_L, wxr_B, wxr_L);
    for (i = 0; i < 3; i++)
        vel_L[i] = Out.CmVel_L[i] + wxr_L[i];
    RPOD_QuatConjf(Out.DockFrameQuat_L, q_D_L);
    RPOD_QuatRotatef(q_D_L, vel_L, expect);

    ASSERT_NEAR(Out.AngRate_B[1], 0.01, 5e-5, "body rate relative to LVLH reflects the spin");
    ASSERT_VEC3_NEAR(Out.PortPos_D, Tr.PortPos_D, 5e-3, "position barely moves in one cycle");
    ASSERT_VEC3_NEAR(Out.PortVel_D, expect, 1e-5, "port velocity = v + w x r");
    UtAssert_BOOL_TRUE(NAV_UT_Dist3(Out.PortVel_D, Out.CmVel_L) > 0.01); /* the omega x r term is 3.9 m * 0.01 rad/s */
}

/* README "Estimation": the reported sigmas shrink as fixes accumulate */
/* Verifies: FSW-NAV-003, FSW-NAV-004 */
static void Test_NAV_Step_SigmasShrinkWithFixes(void)
{
    float pos0, vel0, att0;

    (void)Run(0, 1);
    pos0 = Out.PosSigma_m;
    vel0 = Out.VelSigma_ms;
    att0 = Out.AttSigma_rad;
    (void)Run(1, SETTLE);
    UtAssert_BOOL_TRUE(Out.PosSigma_m < pos0 / 3.0f);
    UtAssert_BOOL_TRUE(Out.VelSigma_ms < vel0 / 10.0f);
    UtAssert_BOOL_TRUE(Out.AttSigma_rad < att0);
}

/* README "Estimation": the translation filter pulls an initial state error back to the LIDAR solution */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_Step_TranslationFilterCorrectsInitialErrors(void)
{
    int i;

    (void)Run(0, 1);
    for (i = 0; i < 3; i++)
    {
        St.Filter.X[i] += 0.05;
        St.Filter.X[3 + i] += 0.02;
    }
    (void)Run(1, 300);
    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 2e-3, "position error removed (from 0.087 m)");
    ASSERT_VEC3_NEAR(Out.CmVel_L, Tr.CmVel_L, 2e-3, "velocity error removed (from 0.035 m/s)");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
}

/* README "Estimation": the DeltaV output is the IMU delta-v less the estimated bias */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_Step_ReportsDeltaVAndAccelerometerBias(void)
{
    (void)Run(0, SETTLE);
    ASSERT_VEC3_NEAR(Out.DeltaV_B, In.DeltaV_B, 1e-6, "delta-v (bias is ~0 for an unbiased accelerometer)");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_DV_VALID);
    UtAssert_BOOL_TRUE(fabsf(Out.AccelBias_mss[0]) < 1e-5f && fabsf(Out.AccelBias_mss[1]) < 1e-5f &&
                       fabsf(Out.AccelBias_mss[2]) < 1e-5f);
}

/* README "Estimation": the gyro bias estimate converges for a constant injected bias */
/* Verifies: FSW-NAV-003 */
static void Test_NAV_Step_GyroBiasConvergesForConstantBias(void)
{
    uint32 k;
    int    i;

    Sc.GyroBias_rads[0] = 4.0e-6f;
    Sc.GyroBias_rads[1] = -3.0e-6f;
    Sc.GyroBias_rads[2] = 2.0e-6f;
    k = Run(0, 5);
    UtAssert_BOOL_TRUE(fabsf(Out.GyroBias_rads[0] - 4.0e-6f) > 2.0e-6f); /* not yet known */
    (void)Run(k, 6000);
    for (i = 0; i < 3; i++)
        ASSERT_NEAR(Out.GyroBias_rads[i], Sc.GyroBias_rads[i], 5.0e-7, "gyro bias estimate");
    /* the bias-corrected rate relative to LVLH is back to zero */
    ASSERT_NEAR(Out.AngRate_B[0], 0.0, 1e-6, "rate x");
    ASSERT_NEAR(Out.AngRate_B[1], 0.0, 1e-6, "rate y");
    ASSERT_NEAR(Out.AngRate_B[2], 0.0, 1e-6, "rate z");
}

/* README "Estimation" step 1: attitude from the LIDAR pose solution alone */
/* Verifies: FSW-NAV-003 */
static void Test_NAV_Step_AttitudeInitialisesFromLidarPoseWithoutStarTracker(void)
{
    uint32 k;

    Sc.SensorValid &= ~SIMLINK_SENSOR_ST;
    k = Run(0, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_INIT);
    (void)Run(k, 4);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_POSE_USED | NAV_STATUS_ATT_VALID);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 1e-5, "attitude from the LIDAR pose: %g",
                  NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B));
}

/*
** As Run, with the broadcast ISS attitude off by the rotation vector c (small,
** ISS structural axes): q_broadcast = q_I_T (x) dq(c). Returns the number of
** ISS-attitude-limit events.
*/
static uint32 RunWithIssAttError(uint32 from, uint32 count, const float c[3])
{
    const float dq[4] = {0.5f * c[0], 0.5f * c[1], 0.5f * c[2], 1.0f};
    uint32      k, events = 0;

    for (k = from; k < from + count; k++)
    {
        MakeIn(k);
        NAV_QuatMul(In.IssQuat, dq, In.IssQuat);
        NAV_Step(&St, &Cfg, &In, &Out);
        events += (Out.Events & NAV_EVT_ISS_ATT_LIMIT) != 0;
    }
    return events;
}

#define ISS_ERR_CYCLES 3000 /* 10 minutes */

/* README "Estimation" step 1: the LIDAR pose and the star tracker together show the broadcast's error */
/* Verifies: FSW-NAV-012, FSW-NAV-009 */
static void Test_NAV_Step_IssAttitudeErrorIsEstimatedAndRemoved(void)
{
    const float c[3] = {0.0010f, -0.0012f, 0.0008f}; /* 0.1 deg */
    const float zero[3] = {0.0f, 0.0f, 0.0f};
    const double mag = NAV_UT_Dist3(c, zero);
    float       est[3];
    double      lateral;
    int         i;

    UtAssert_UINT32_EQ(RunWithIssAttError(0, ISS_ERR_CYCLES, c), 0);
    for (i = 0; i < 3; i++)
        est[i] = (float)St.Att.IssErr[i];
    UtAssert_True(NAV_UT_Dist3(est, c) < 0.25 * mag, "estimate off by %g of %g rad", NAV_UT_Dist3(est, c), mag);
    UtAssert_True(NAV_UT_Dist3(Out.AttErr_B, Tr.AttErr_B) < 0.25 * mag, "attitude error off by %g of %g rad",
                  NAV_UT_Dist3(Out.AttErr_B, Tr.AttErr_B), mag);
    /* the chaser's own attitude is not what gets corrected */
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 0.05 * mag, "own attitude off by %g rad",
                  NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B));
    lateral = NAV_UT_Dist3(Out.PortPos_D, Tr.PortPos_D);

    /* without the estimate the whole error reaches the solution, and swings the port by range x angle */
    Cfg.IssAttErrSigma_rad = 0.0f;
    NAV_Reset(&St);
    UtAssert_UINT32_EQ(RunWithIssAttError(0, ISS_ERR_CYCLES, c), 0);
    UtAssert_True(NAV_UT_Dist3(Out.AttErr_B, Tr.AttErr_B) > 0.9 * mag, "uncorrected: off by %g of %g rad",
                  NAV_UT_Dist3(Out.AttErr_B, Tr.AttErr_B), mag);
    UtAssert_True(lateral < 0.4 * NAV_UT_Dist3(Out.PortPos_D, Tr.PortPos_D), "port position error %g m, was %g m",
                  lateral, NAV_UT_Dist3(Out.PortPos_D, Tr.PortPos_D));
}

/* README "Estimation" step 1: with no LIDAR pose there is nothing to check the broadcast against */
/* Verifies: FSW-NAV-012 */
static void Test_NAV_Step_IssAttitudeErrorNeedsLidarPose(void)
{
    const float c[3] = {0.0010f, -0.0012f, 0.0008f};

    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS_POSE;
    (void)RunWithIssAttError(0, ISS_ERR_CYCLES, c);
    UtAssert_True(fabs(St.Att.IssErr[0]) + fabs(St.Att.IssErr[1]) + fabs(St.Att.IssErr[2]) < 1e-9, "no estimate");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
}

/* README "Estimation" step 1: the correction is held within IssAttErrMax_rad, with one event per episode */
/* Verifies: FSW-NAV-012 */
static void Test_NAV_Step_IssAttitudeCorrectionIsLimited(void)
{
    const float c[3] = {0.0f, 0.0150f, 0.0f}; /* 0.86 deg: no drift, nor a building error */
    const float none[3] = {0.0f, 0.0f, 0.0f};
    float       est[3];
    int         i;

    UtAssert_UINT32_EQ(RunWithIssAttError(0, ISS_ERR_CYCLES, c), 1);
    for (i = 0; i < 3; i++)
        est[i] = (float)St.Att.IssErr[i];
    ASSERT_NEAR(NAV_UT_Dist3(est, none), Cfg.IssAttErrMax_rad, 1e-7, "held at the limit");
    UtAssert_BOOL_TRUE(St.Att.IssErrLimited);

    /* and released when the disagreement goes away */
    UtAssert_UINT32_EQ(RunWithIssAttError(ISS_ERR_CYCLES, ISS_ERR_CYCLES, none), 0);
    UtAssert_BOOL_FALSE(St.Att.IssErrLimited);
}

/* README "Estimation" step 1: started from the pose alone, the attitude carries the broadcast's error; the
** first star tracker fixes move it out of the attitude and into the ISS estimate */
/* Verifies: FSW-NAV-003, FSW-NAV-012 */
static void Test_NAV_Step_StarTrackerSeparatesIssErrorAfterPoseStart(void)
{
    const float c[3] = {0.0010f, -0.0012f, 0.0008f};
    uint32      sensors = Sc.SensorValid;

    Sc.SensorValid &= ~SIMLINK_SENSOR_ST;
    (void)RunWithIssAttError(0, 50, c);
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) > 1e-3, "attitude off with the broadcast");
    UtAssert_True(NAV_UT_Dist3(Out.AttErr_B, Tr.AttErr_B) < 1e-4, "but right relative to the ISS");

    Sc.SensorValid = sensors;
    (void)RunWithIssAttError(50, 50, c);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B) < 2e-4, "own attitude: %g",
                  NAV_UT_QuatAngle(Out.AttQuat_L, Tr.Q_L_B));
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
}

/* README "Estimation" step 1: attitude is held (growing uncertainty) with no gyro and goes invalid past MaxAttSigma_rad */
/* Verifies: FSW-NAV-003 */
static void Test_NAV_Step_AttitudeInvalidWhenSigmaExceedsLimitWithoutGyro(void)
{
    uint32 k = Run(0, 1);
    float  prev;

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
    Sc.SensorValid &= ~(SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_ST | SIMLINK_SENSOR_RPS_POSE);
    k    = Run(k, 20);
    prev = Out.AttSigma_rad;
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RATE_VALID | NAV_STATUS_DV_VALID);
    k = Run(k, 100);
    UtAssert_BOOL_TRUE(Out.AttSigma_rad > prev);
    UtAssert_BOOL_TRUE(Out.AttSigma_rad > Cfg.MaxAttSigma_rad);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ATT_VALID);
    UtAssert_BOOL_TRUE(AllZero(Out.AttQuat_L, 4));
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
}

/* README "Estimation": relative nav is valid only with a valid IMU measurement */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_Step_RelNavNeedsImuMeasurement(void)
{
    uint32 k = Run(0, SETTLE);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID);
    Sc.SensorValid &= ~SIMLINK_SENSOR_IMU;
    (void)Run(k, 1);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID | NAV_STATUS_RATE_VALID | NAV_STATUS_DV_VALID);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_FILTER_INIT | NAV_STATUS_ATT_VALID);
    UtAssert_BOOL_TRUE(AllZero(Out.DeltaV_B, 3));
    UtAssert_BOOL_TRUE(AllZero(Out.AngRate_B, 3));
}

/* README "Estimation": relative nav valid only while the sigmas are within the table limits */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_Step_RelNavValidityFollowsTableSigmaLimits(void)
{
    uint32 k = Run(0, SETTLE);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID);
    Cfg.MaxPosSigma_m = Out.PosSigma_m * 0.5f;
    k                 = Run(k, 1);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
    Cfg.MaxPosSigma_m = 0.5f;
    k                 = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID);
    Cfg.MaxVelSigma_ms = Out.VelSigma_ms * 0.5f;
    (void)Run(k, 1);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
}

/* README "Estimation": a LIDAR fix needs the attitude; without it the filter is not initialised from it */
/* Verifies: FSW-NAV-004 */
static void Test_NAV_Step_LidarFixIgnoredWithoutAttitude(void)
{
    Sc.SensorValid &= ~(SIMLINK_SENSOR_ST | SIMLINK_SENSOR_RPS_POSE | SIMLINK_SENSOR_GPS);
    (void)Run(0, 10);
    UtAssert_BOOL_FALSE(St.Att.Initialized);
    UtAssert_BOOL_FALSE(St.Filter.Initialized);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_FILTER_INIT | NAV_STATUS_RPS_USED | NAV_STATUS_ATT_VALID);
    UtAssert_BOOL_FALSE(Out.RpsAvailable);
}

/* ======================================================================= */
/* NAV_Step: chi-square gates and re-initialisation                         */
/* ======================================================================= */

/* README "Estimation" step 2: a LIDAR fix far outside the gate is rejected and the estimate is unchanged */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_LidarFixOutsideGateIsRejected(void)
{
    float  before[3];
    uint32 k = Run(0, SETTLE);

    memcpy(before, Out.CmPos_L, sizeof(before));
    MakeIn(k);
    In.RpsRange_m += 5.0f;
    NAV_Step(&St, &Cfg, &In, &Out);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BOOL_TRUE(Out.InnovSigma > Cfg.GateSigma);
    UtAssert_UINT32_EQ(Out.ConsecRpsRejects, 1);
    UtAssert_UINT32_EQ(Out.Events, 0);
    ASSERT_VEC3_NEAR(Out.CmPos_L, before, 1e-3, "estimate unchanged by a rejected fix");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID);

    /* a good fix afterwards is accepted and clears the count */
    (void)Run(k + 1, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_UINT32_EQ(Out.ConsecRpsRejects, 0);
}

/* README "Estimation" step 2: a fix inside the gate (a few sigma) is accepted */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_LidarFixInsideGateIsAccepted(void)
{
    uint32 k = Run(0, SETTLE);

    MakeIn(k);
    In.RpsRange_m += 0.01f; /* ~2-3 sigma of the combined range noise and position uncertainty */
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_REJECTED);
    UtAssert_BOOL_TRUE(Out.InnovSigma > 0.0f && Out.InnovSigma <= Cfg.GateSigma);
}

/* README "Estimation": MaxConsecRejects rejections in a row re-initialise the translation filter */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_ConsecutiveLidarRejectsReinitialiseFilter(void)
{
    uint32 k = Run(0, SETTLE);
    uint32 i;
    float  truth[3];

    memcpy(truth, Tr.CmPos_L, sizeof(truth));
    UtAssert_UINT32_EQ(Cfg.MaxConsecRejects, 10);
    for (i = 1; i < Cfg.MaxConsecRejects; i++)
    {
        MakeIn(k++);
        In.RpsRange_m += 5.0f;
        NAV_Step(&St, &Cfg, &In, &Out);
        UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED);
        UtAssert_UINT32_EQ(Out.ConsecRpsRejects, i);
        UtAssert_UINT32_EQ(Out.Events & NAV_EVT_FILTER_REINIT, 0);
    }
    ASSERT_VEC3_NEAR(Out.CmPos_L, truth, 1e-3, "still the old estimate before the last reject");

    MakeIn(k++);
    In.RpsRange_m += 5.0f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_REINIT);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_UINT32_EQ(Out.ConsecRpsRejects, 0);
    /* the filter now sits where the (wrong) LIDAR says: about 5 m along the line of sight */
    UtAssert_BOOL_TRUE(NAV_UT_Dist3(Out.CmPos_L, truth) > 4.0);
    UtAssert_BOOL_TRUE(NAV_UT_Dist3(Out.CmPos_L, truth) < 6.0);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
}

/* README "Estimation" step 1: every attitude fix goes through the gate */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_StarTrackerFixOutsideGateIsRejected(void)
{
    float  bad[4], rot[4] = {0.0f, 0.0249979f, 0.0f, 0.9996875f}; /* 0.05 rad about y */
    float  before[4];
    uint32 k = Run(0, SETTLE);

    memcpy(before, Out.AttQuat_L, sizeof(before));
    MakeIn(k);
    NAV_QuatMul(In.StQuat, rot, bad);
    memcpy(In.StQuat, bad, sizeof(bad));
    NAV_Step(&St, &Cfg, &In, &Out);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_REJECTED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_BOOL_TRUE(Out.AttInnovSigma > Cfg.GateSigma);
    UtAssert_UINT32_EQ(St.Att.ConsecRejects, 1);
    UtAssert_True(NAV_UT_QuatAngle(Out.AttQuat_L, before) < 1e-5, "attitude estimate unchanged");
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
}

/* README "Estimation" step 1: the attitude filter re-initialises after MaxConsecRejects rejections */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_ConsecutiveStarTrackerRejectsReinitialiseAttitude(void)
{
    float  rot[4] = {0.0f, 0.0249979f, 0.0f, 0.9996875f};
    uint32 k      = Run(0, SETTLE);
    uint32 i;

    St.Att.Bias[0] = 1.0e-6; /* the re-initialisation keeps the gyro bias estimate */
    for (i = 1; i <= Cfg.MaxConsecRejects; i++)
    {
        float bad[4];
        MakeIn(k++);
        NAV_QuatMul(In.StQuat, rot, bad);
        memcpy(In.StQuat, bad, sizeof(bad));
        NAV_Step(&St, &Cfg, &In, &Out);
        if (i < Cfg.MaxConsecRejects)
            UtAssert_UINT32_EQ(Out.Events & NAV_EVT_ATT_REINIT, 0);
    }
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_REINIT);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_UINT32_EQ(St.Att.ConsecRejects, 0);
    ASSERT_NEAR(St.Att.Bias[0], 1.0e-6, 1.0e-8, "gyro bias kept across the re-initialisation");
}

/* README "Estimation" step 1: the LIDAR pose goes through the same gate */
/* Verifies: FSW-NAV-005 */
static void Test_NAV_Step_LidarPoseOutsideGateIsRejected(void)
{
    float  rot[4] = {0.0249979f, 0.0f, 0.0f, 0.9996875f}, bad[4];
    uint32 k      = Run(0, SETTLE);

    MakeIn(k);
    NAV_QuatMul(In.RpsQuat, rot, bad);
    memcpy(In.RpsQuat, bad, sizeof(bad));
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_REJECTED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_POSE_USED);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ST_USED);
}

/* ======================================================================= */
/* NAV_Step: relative GPS                                                   */
/* ======================================================================= */

/* README "Estimation" step 2: relative GPS is used only on cycles without a LIDAR fix */
/* Verifies: FSW-NAV-006 */
static void Test_NAV_Step_GpsUsedOnlyOnCyclesWithoutLidarFix(void)
{
    uint32 k = Run(0, 20);

    /* LIDAR and GPS both valid: LIDAR only */
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_GPS_USED);

    /* no LIDAR reading: GPS fills in */
    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    k = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED | NAV_STATUS_RPS_REJECTED);
    UtAssert_BOOL_FALSE(Out.RpsAvailable);

    /* a LIDAR fix that fails the gate is not a fix used either: GPS is used on that cycle */
    Sc.SensorValid |= SIMLINK_SENSOR_RPS;
    MakeIn(k);
    In.RpsRange_m += 5.0f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED | NAV_STATUS_GPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED);

    /* back to a good LIDAR fix: GPS unused again */
    (void)Run(k + 1, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_GPS_USED);
}

/* README "Estimation": with only relative GPS the translation filter initialises from it */
/* Verifies: FSW-NAV-006 */
static void Test_NAV_Step_GpsAloneInitialisesTranslationFilter(void)
{
    Sc.SensorValid = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_GPS | SIMLINK_SENSOR_ISS_LINK;
    (void)Run(0, 1);

    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED | NAV_STATUS_FILTER_INIT | NAV_STATUS_LVLH_VALID);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_INIT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED | NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID);
    {
        float x[3] = {(float)St.Filter.X[0], (float)St.Filter.X[1], (float)St.Filter.X[2]};
        ASSERT_VEC3_NEAR(x, Tr.CmPos_L, 1e-3, "position from relative GPS (state, LVLH)");
    }
    /* GPS is much coarser than LIDAR */
    UtAssert_BOOL_TRUE(sqrt(St.Filter.P[0][0]) >= 0.9 * Cfg.RelGpsSigma_m);
}

/* README "Estimation": the relative GPS error drifts over minutes, so many readings are hardly better than one */
/* Verifies: FSW-NAV-006 */
static void Test_NAV_Step_GpsReadingsDoNotAverageAway(void)
{
    Sc.SensorValid = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_GPS | SIMLINK_SENSOR_ISS_LINK | SIMLINK_SENSOR_ST;
    (void)Run(0, 300); /* 60 s, a fifth of the correlation time */

    UtAssert_BOOL_TRUE(St.Filter.P[0][0] > 0.0 && sqrt(St.Filter.P[0][0]) >= 0.7 * Cfg.RelGpsSigma_m);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
}

/* README "Estimation": a short LIDAR dropout is ridden out, a lasting loss ends the valid solution */
/* Verifies: FSW-NAV-013 */
static void Test_NAV_Step_RelNavEndsWhenLidarFixIsTooOld(void)
{
    uint32 k   = Run(0, SETTLE);
    uint32 max = (uint32)(Cfg.PreciseFixMaxAge_s / DT + 0.5);

    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    k = Run(k, 75); /* 15 s */
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID | NAV_STATUS_GPS_USED);

    k = Run(k, max + 1 - 75);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);

    /* the limit is on the age itself, whatever the sigmas say */
    Cfg.MaxPosSigma_m = Cfg.MaxVelSigma_ms = 1.0e3f;
    k = Run(k, 1);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);

    Sc.SensorValid |= SIMLINK_SENSOR_RPS;
    (void)Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED | NAV_STATUS_RELNAV_VALID);
}

/* A solution that has only ever had GPS is not good enough to fly on */
/* Verifies: FSW-NAV-013 */
static void Test_NAV_Step_RelNavNeedsAFirstLidarFix(void)
{
    Cfg.MaxPosSigma_m = Cfg.MaxVelSigma_ms = 1.0e3f;
    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    (void)Run(0, 5);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);
}

/* ======================================================================= */
/* NAV_Step: docking camera                                                 */
/* ======================================================================= */

CASE(CamQuatZero, memset(T->CamQuat_B, 0, sizeof(T->CamQuat_B)))
CASE(CamPosNaN, T->CamPos_B[1] = NAN)
CASE(CamFeatureInf, T->CamFeature_TP[7][2] = INFINITY)
CASE(CamSigmaZero, T->CamSigma = 0.0f)
CASE(CamSigmaNaN, T->CamSigma = NAN)
CASE(CamBiasNegative, T->CamBiasSigma_rad = -0.001f)
CASE(CamTooMany, T->CamNumFeatures = SIMLINK_CAM_FEATURES + 1)
/* Verifies: FSW-NAV-011 */
static void Test_NAV_CheckConfig_RejectsBadCamera(void)
{
    static const CfgCase_t G[] = {ENTRY(CamQuatZero), ENTRY(CamPosNaN), ENTRY(CamFeatureInf)};
    static const CfgCase_t S[] = {ENTRY(CamSigmaZero), ENTRY(CamSigmaNaN), ENTRY(CamBiasNegative)};
    static const CfgCase_t N[] = {ENTRY(CamTooMany)};
    CheckCases(G, sizeof(G) / sizeof(G[0]), "the camera geometry is not usable");
    CheckCases(S, sizeof(S) / sizeof(S[0]), "a camera sigma is out of range");
    CheckCases(N, 1, "CamNumFeatures is over the limit");
}

/* README "Estimation": LIDAR, else camera, else relative GPS; on the camera the solution stays valid */
/* Verifies: FSW-NAV-014, FSW-NAV-006, FSW-NAV-013 */
static void Test_NAV_Step_CameraTakesOverFromLidar(void)
{
    uint32 k;

    Sc.SensorValid |= SIMLINK_SENSOR_CAM;
    k = Run(0, SETTLE);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_CAM_USED | NAV_STATUS_GPS_USED);

    Sc.SensorValid &= ~(SIMLINK_SENSOR_RPS | SIMLINK_SENSOR_RPS_POSE);
    k = Run(k, (uint32)(3.0 * Cfg.PreciseFixMaxAge_s / DT));
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_CAM_USED | NAV_STATUS_RELNAV_VALID);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_GPS_USED);
    ASSERT_VEC3_NEAR(Out.PortPos_D, Tr.PortPos_D, 0.02, "port position on the camera");

    /* the camera goes too */
    Sc.SensorValid &= ~SIMLINK_SENSOR_CAM;
    k = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED | NAV_STATUS_RELNAV_VALID);
    k = Run(k, (uint32)(Cfg.PreciseFixMaxAge_s / DT + 0.5) + 1);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RELNAV_VALID);

    Sc.SensorValid |= SIMLINK_SENSOR_RPS;
    (void)Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_USED | NAV_STATUS_RELNAV_VALID);
}

/* Error of the first camera fix, by itself, and what NAV says it is good to */
static double FirstCameraFix(double Range_m, double Noise, uint32 Trial, double *Sigma)
{
    NAV_State_t Ready;
    float       x[3];
    int         i;

    NAV_UT_ScenarioInit(&Sc, &Cfg, Range_m);
    Sc.SensorValid = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_ST | SIMLINK_SENSOR_ISS_LINK;
    NAV_Reset(&St);
    (void)Run(0, SETTLE);
    Ready = St;
    Sc.SensorValid |= SIMLINK_SENSOR_CAM;
    MakeIn(SETTLE);
    for (i = 0; i < SIMLINK_CAM_FEATURES; i++)
    {
        /* +1 or -1 sigma, a different pattern each trial */
        In.CamXY[i][0] += (float)(((Trial * 2654435761u) >> (i + 8)) & 1u ? Noise : -Noise);
        In.CamXY[i][1] += (float)(((Trial * 2654435761u) >> (i + 16)) & 1u ? Noise : -Noise);
    }
    St = Ready;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_CAM_USED);
    for (i = 0; i < 3; i++)
        x[i] = (float)St.Filter.X[i];
    *Sigma = sqrt(St.Filter.P[0][0]);
    return NAV_UT_Dist3(x, Tr.CmPos_L);
}

/* Perfect directions give the position; noisy ones err by about what the covariance says, more with distance */
/* Verifies: FSW-NAV-014 */
static void Test_NAV_Step_CameraFixIsExactAndHonest(void)
{
    static const double R[] = {0.05, 0.3, 1.0, 3.0, 10.0, 20.0, 40.0};
    double              Sigma, Last = 0.0;
    uint32              i, t;

    for (i = 0; i < sizeof(R) / sizeof(R[0]); i++)
    {
        double sum = 0.0;

        /* star tracker float rounding over the lever arm leaves a little */
        UtAssert_DoubleCmpAbs(FirstCameraFix(R[i], 0.0, 0, &Sigma), 0.0, 1.0e-3 + 2.0e-5 * R[i] * R[i], "exact at %g m", R[i]);
        UtAssert_BOOL_TRUE(Sigma >= Last);
        Last = Sigma;
        for (t = 1; t <= 40; t++)
        {
            double e = FirstCameraFix(R[i], Cfg.CamSigma, t, &Sigma);
            sum += e * e;
        }
        /* The range axis dominates; the fixed-error allowance keeps sigma on the safe side */
        UtAssert_True(sqrt(sum / 40.0) < 2.0 * Sigma, "rms %g within 2 sigma (%g) at %g m", sqrt(sum / 40.0), Sigma, R[i]);
    }
}

/* Verifies: FSW-NAV-014, FSW-NAV-007 */
static void Test_NAV_Step_CameraNeedsThreeGoodFeatures(void)
{
    uint32 k;

    Sc.SensorValid = (Sc.SensorValid | SIMLINK_SENSOR_CAM) & ~SIMLINK_SENSOR_RPS;
    k = Run(0, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_CAM_USED);

    MakeIn(k);
    In.CamMask = 0x3; /* two */
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_CAM_USED | NAV_STATUS_CAM_REJECTED);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED);

    MakeIn(k + 1);
    In.CamXY[2][1] = NAN;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_CAM_USED);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    MakeIn(k + 2);
    for (uint32 i = 0; i < SIMLINK_CAM_FEATURES; i++) /* mirrored: the port would be behind the camera */
    {
        In.CamXY[i][0] = -In.CamXY[i][0];
        In.CamXY[i][1] = -In.CamXY[i][1];
    }
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_CAM_USED);
}

/* All features seen Shift further along x/z: a camera that points somewhere else */
static void StepShifted(uint32 k, float Shift)
{
    int i;

    MakeIn(k);
    for (i = 0; i < SIMLINK_CAM_FEATURES; i++)
        In.CamXY[i][0] += Shift;
    NAV_Step(&St, &Cfg, &In, &Out);
}

/* A wrong camera beside a rejected LIDAR: each has its own count, and the camera restarts nothing */
/* Verifies: FSW-NAV-014 */
static void Test_NAV_Step_CameraRejectsNeverCountAgainstLidar(void)
{
    uint32 k, i;

    Sc.SensorValid |= SIMLINK_SENSOR_CAM;
    k = Run(0, SETTLE);
    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    for (i = 0; i < 3; i++)
        StepShifted(k++, 0.2f);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_CAM_REJECTED);
    UtAssert_UINT32_EQ(Out.ConsecCamRejects, 3);
    UtAssert_UINT32_EQ(Out.ConsecRpsRejects, 0);
}

/* Verifies: FSW-NAV-014 */
static void Test_NAV_Step_CameraRestartsFilterOnlyWithoutLidar(void)
{
    uint32 k, i;

    Sc.SensorValid = (Sc.SensorValid | SIMLINK_SENSOR_CAM) & ~SIMLINK_SENSOR_GPS;
    k = Run(0, SETTLE);
    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    for (i = 1; i < Cfg.MaxConsecRejects; i++)
        StepShifted(k++, 0.2f);
    UtAssert_BITMASK_UNSET(Out.Events, NAV_EVT_FILTER_REINIT);

    /* The LIDAR reports again, but far off, so it is rejected too: no restart from the camera */
    Sc.SensorValid |= SIMLINK_SENSOR_RPS;
    MakeIn(k++);
    In.RpsRange_m += 5.0f;
    for (i = 0; i < SIMLINK_CAM_FEATURES; i++)
        In.CamXY[i][0] += 0.2f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED | NAV_STATUS_CAM_REJECTED);
    UtAssert_BITMASK_UNSET(Out.Events, NAV_EVT_FILTER_REINIT);

    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    StepShifted(k, 0.2f);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_REINIT);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_CAM_USED);
}

/* ======================================================================= */
/* NAV_Step: malformed and non-finite sensor readings                       */
/* ======================================================================= */

/* README "Interfaces": non-finite or malformed sensor readings are discarded before they reach a filter */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_NonFiniteGyroOrDeltaVDiscardsImu(void)
{
    uint32 k = Run(0, SETTLE);

    MakeIn(k);
    In.GyroRate_B[1] = NAN;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RATE_VALID | NAV_STATUS_DV_VALID | NAV_STATUS_RELNAV_VALID);
    UtAssert_BOOL_TRUE(AllZero(Out.AngRate_B, 3));
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    MakeIn(k + 1);
    In.DeltaV_B[2] = INFINITY;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RATE_VALID | NAV_STATUS_DV_VALID);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    /* and the next good cycle carries on from the unharmed state */
    (void)Run(k + 2, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RATE_VALID | NAV_STATUS_RELNAV_VALID);
    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 5e-4, "position after a discarded IMU frame");
}

/* README "Interfaces": star tracker quaternions off unit norm by more than QuatNormTol are discarded */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_MalformedStarTrackerQuaternionIsDiscarded(void)
{
    int    i;
    uint32 k = Run(0, SETTLE);

    /* norm 1.05: corrupt */
    MakeIn(k);
    for (i = 0; i < 4; i++)
        In.StQuat[i] *= 1.05f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ST_USED | NAV_STATUS_ATT_REJECTED);

    /* NaN */
    MakeIn(k + 1);
    In.StQuat[2] = NAN;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    /* norm 1.005: renormalised and used, no sensor-reject event */
    MakeIn(k + 2);
    for (i = 0; i < 4; i++)
        In.StQuat[i] *= 1.005f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ST_USED);
    UtAssert_BITMASK_UNSET(Out.Events, NAV_EVT_SENSOR_REJECT);
}

/* README "Interfaces": malformed LIDAR readings are discarded */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_MalformedLidarReadingIsDiscarded(void)
{
    uint32 k = Run(0, SETTLE);
    int    c;

    for (c = 0; c < 5; c++)
    {
        MakeIn(k + (uint32)c);
        switch (c)
        {
            case 0:
                In.RpsRange_m = NAN;
                break;
            case 1:
                In.RpsAz_rad = INFINITY;
                break;
            case 2:
                In.RpsEl_rad = NAN;
                break;
            case 3:
                In.RpsRange_m = 0.0f;
                break;
            default:
                In.RpsRange_m = -10.0f;
                break;
        }
        NAV_Step(&St, &Cfg, &In, &Out);
        UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
        UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED | NAV_STATUS_RPS_REJECTED);
        UtAssert_BOOL_FALSE(Out.RpsAvailable);
        UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_GPS_USED); /* no LIDAR fix this cycle */
        UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    }
}

/* README "Interfaces": a malformed ISS broadcast is discarded (the previous one is kept) */
/* Verifies: FSW-NAV-007, FSW-NAV-002 */
static void Test_NAV_Step_MalformedIssBroadcastIsDiscarded(void)
{
    uint32 k = Run(0, SETTLE);
    int    c;

    for (c = 0; c < 6; c++)
    {
        MakeIn(k + (uint32)c);
        switch (c)
        {
            case 0:
                In.IssPos_I[0] = NAN;
                break;
            case 1:
                In.IssVel_I[1] = INFINITY;
                break;
            case 2:
                In.IssQuat[0] *= 1.2f;
                In.IssQuat[3] *= 1.2f;
                break;
            case 3:
                memset(In.IssPos_I, 0, sizeof(In.IssPos_I)); /* inside the Earth */
                break;
            case 4:
                memcpy(In.IssVel_I, In.IssPos_I, sizeof(In.IssVel_I)); /* radial velocity: no orbit plane */
                break;
            default:
                In.IssQuat[1] = NAN;
                break;
        }
        NAV_Step(&St, &Cfg, &In, &Out);
        UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
        UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_RELNAV_VALID); /* held broadcast still good */
        UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    }

    /* with no good broadcast ever, a malformed one gives no LVLH */
    NAV_Reset(&St);
    MakeIn(0);
    In.IssPos_I[2] = NAN;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_LVLH_VALID | NAV_STATUS_ATT_VALID);
}

/* README "Interfaces": a malformed LIDAR pose quaternion is discarded */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_MalformedLidarPoseQuaternionIsDiscarded(void)
{
    uint32 k = Run(0, SETTLE);

    MakeIn(k);
    In.RpsQuat[3] = 3.0f;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_POSE_USED | NAV_STATUS_ATT_REJECTED);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
}

/* README "Interfaces": a non-finite relative GPS position is discarded and reported, like every other sensor */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_NonFiniteGpsPositionIsRejected(void)
{
    uint32 k = Run(0, SETTLE);

    Sc.SensorValid &= ~SIMLINK_SENSOR_RPS;
    MakeIn(k);
    In.GpsPos_I[1] = NAN;
    NAV_Step(&St, &Cfg, &In, &Out);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_GPS_USED | NAV_STATUS_RPS_USED);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
}

/* README "Interfaces": no non-finite value reaches the output, whatever the frame holds */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_AllNonFiniteFrameGivesFiniteOutputAndRecovers(void)
{
    SIMLINK_SimState_t bad;
    uint32             k = Run(0, SETTLE);

    memset(&bad, 0xFF, sizeof(bad)); /* every float and double is NaN */
    bad.CycleDt_s   = (float)DT;
    bad.SensorValid = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_ST | SIMLINK_SENSOR_RPS | SIMLINK_SENSOR_RPS_POSE |
                      SIMLINK_SENSOR_GPS | SIMLINK_SENSOR_ISS_LINK;
    NAV_Step(&St, &Cfg, &bad, &Out);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_SENSOR_REJECT);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RATE_VALID | NAV_STATUS_ST_USED | NAV_STATUS_RPS_USED |
                                           NAV_STATUS_GPS_USED | NAV_STATUS_POSE_USED);

    (void)Run(k, 5);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RELNAV_VALID | NAV_STATUS_ATT_VALID);
    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 5e-4, "estimate intact after the bad frame");
}

/* README "Interfaces": a state that has gone non-finite is reset rather than published */
/* Verifies: FSW-NAV-007 */
static void Test_NAV_Step_NonFiniteFilterStateIsResetAndReinitialised(void)
{
    uint32 k = Run(0, SETTLE);

    St.Filter.X[1] = NAN;
    k              = Run(k, 1);
    /* the NaN innovation fails the chi-square gate: the LIDAR fix is rejected, never applied */
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_RPS_USED);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_REINIT);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    UtAssert_BOOL_FALSE(St.Filter.Initialized);
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_FILTER_INIT | NAV_STATUS_RELNAV_VALID);

    k = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_INIT);
    ASSERT_VEC3_NEAR(Out.CmPos_L, Tr.CmPos_L, 2e-3, "re-initialised from the LIDAR");

    St.Att.Q[2] = NAN;
    k           = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_REINIT);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    UtAssert_BITMASK_UNSET(Out.Status, NAV_STATUS_ATT_VALID);

    (void)Run(k, 1);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_INIT);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_VALID);
}

/* README "Interfaces": a covariance that has gone non-finite fails the gate and is reset, never published */
/* Verifies: FSW-NAV-007, FSW-NAV-005 */
static void Test_NAV_Step_NonFiniteCovarianceFailsGateAndIsReset(void)
{
    uint32 k = Run(0, SETTLE);

    St.Filter.P[0][0] = NAN;
    k                 = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_RPS_REJECTED);
    UtAssert_BOOL_TRUE(Out.InnovSigma >= 1e30f); /* reported as a huge finite number, not infinity */
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_FILTER_REINIT);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));

    St.Att.P[0][0] = NAN;
    k              = Run(k, 1);
    UtAssert_BITMASK_SET(Out.Status, NAV_STATUS_ATT_REJECTED);
    UtAssert_BOOL_TRUE(Out.AttInnovSigma >= 1e30f);
    UtAssert_BITMASK_SET(Out.Events, NAV_EVT_ATT_REINIT);
    UtAssert_BOOL_TRUE(NAV_UT_OutputFinite(&Out));
    (void)k;
}

/* ======================================================================= */
/* Registration                                                             */
/* ======================================================================= */

#define ADD(fn) UtTest_Add(fn, Test_Setup, Test_TearDown, #fn)

void UtTest_Setup(void)
{
    ADD(Test_NAV_CheckConfig_AcceptsFlightTable);
    ADD(Test_NAV_CheckConfig_RejectsNonUnitGeometryQuaternion);
    ADD(Test_NAV_CheckConfig_RejectsNonFiniteGeometryPosition);
    ADD(Test_NAV_CheckConfig_RejectsIssLinkMaxAgeOutOfRange);
    ADD(Test_NAV_CheckConfig_RejectsNonPositiveRelGpsSigma);
    ADD(Test_NAV_CheckConfig_RejectsRelGpsTauOutOfRange);
    ADD(Test_NAV_CheckConfig_RejectsPreciseFixMaxAgeOutOfRange);
    ADD(Test_NAV_CheckConfig_RejectsNegativeIssAttNoise);
    ADD(Test_NAV_CheckConfig_RejectsNonPositiveMeasurementSigma);
    ADD(Test_NAV_CheckConfig_RejectsBadProcessNoise);
    ADD(Test_NAV_CheckConfig_RejectsNonPositiveInitialSigma);
    ADD(Test_NAV_CheckConfig_RejectsBadGateOrRejectLimit);
    ADD(Test_NAV_CheckConfig_RejectsNonPositiveValiditySigmaLimit);
    ADD(Test_NAV_CheckConfig_RejectsQuatNormTolOutOfRange);
    ADD(Test_NAV_CheckConfig_RejectsNoGyroRateSigmaOutOfRange);
    ADD(Test_NAV_CheckConfig_RejectsBadIssAttErrModel);

    ADD(Test_NAV_QuatMul_IdentityIsNeutral);
    ADD(Test_NAV_QuatMul_HamiltonUnitProducts);
    ADD(Test_NAV_QuatMul_MatchesHandComputedRotation);
    ADD(Test_NAV_QuatMul_AllowsOutputAliasingInput);
    ADD(Test_NAV_QuatNormalize_RenormalisesWithinTolerance);
    ADD(Test_NAV_QuatNormalize_RejectsOutsideToleranceAndLeavesInputAlone);
    ADD(Test_NAV_QuatNormalize_RejectsNonFinite);

    ADD(Test_NAV_ResetFilter_DropsOnlyTranslationFilter);
    ADD(Test_NAV_Reset_ClearsAllFilters);

    ADD(Test_NAV_Step_NoIssBroadcastLeavesSolutionInvalid);
    ADD(Test_NAV_Step_IssBroadcastOlderThanMaxAgeInvalidatesSolution);
    ADD(Test_NAV_Step_HeldBroadcastIsPropagatedTwoBody);
    ADD(Test_NAV_Step_LvlhFrameCorrectAroundOrbitsAndInclinations);

    ADD(Test_NAV_Step_ConsistentSensorsGiveValidSolution);
    ADD(Test_NAV_Step_EstimateConvergesToTruth);
    ADD(Test_NAV_Step_DockingFrameQuantitiesAreSelfConsistent);
    ADD(Test_NAV_Step_PortVelocityIncludesRotationTerm);
    ADD(Test_NAV_Step_SigmasShrinkWithFixes);
    ADD(Test_NAV_Step_TranslationFilterCorrectsInitialErrors);
    ADD(Test_NAV_Step_ReportsDeltaVAndAccelerometerBias);
    ADD(Test_NAV_Step_GyroBiasConvergesForConstantBias);
    ADD(Test_NAV_Step_AttitudeInitialisesFromLidarPoseWithoutStarTracker);
    ADD(Test_NAV_Step_IssAttitudeErrorIsEstimatedAndRemoved);
    ADD(Test_NAV_Step_IssAttitudeErrorNeedsLidarPose);
    ADD(Test_NAV_Step_IssAttitudeCorrectionIsLimited);
    ADD(Test_NAV_Step_StarTrackerSeparatesIssErrorAfterPoseStart);
    ADD(Test_NAV_Step_AttitudeInvalidWhenSigmaExceedsLimitWithoutGyro);
    ADD(Test_NAV_Step_RelNavNeedsImuMeasurement);
    ADD(Test_NAV_Step_RelNavValidityFollowsTableSigmaLimits);
    ADD(Test_NAV_Step_LidarFixIgnoredWithoutAttitude);

    ADD(Test_NAV_Step_LidarFixOutsideGateIsRejected);
    ADD(Test_NAV_Step_LidarFixInsideGateIsAccepted);
    ADD(Test_NAV_Step_ConsecutiveLidarRejectsReinitialiseFilter);
    ADD(Test_NAV_Step_StarTrackerFixOutsideGateIsRejected);
    ADD(Test_NAV_Step_ConsecutiveStarTrackerRejectsReinitialiseAttitude);
    ADD(Test_NAV_Step_LidarPoseOutsideGateIsRejected);

    ADD(Test_NAV_Step_GpsUsedOnlyOnCyclesWithoutLidarFix);
    ADD(Test_NAV_Step_GpsAloneInitialisesTranslationFilter);
    ADD(Test_NAV_Step_GpsReadingsDoNotAverageAway);
    ADD(Test_NAV_Step_RelNavEndsWhenLidarFixIsTooOld);
    ADD(Test_NAV_Step_RelNavNeedsAFirstLidarFix);
    ADD(Test_NAV_CheckConfig_RejectsBadCamera);
    ADD(Test_NAV_Step_CameraTakesOverFromLidar);
    ADD(Test_NAV_Step_CameraFixIsExactAndHonest);
    ADD(Test_NAV_Step_CameraNeedsThreeGoodFeatures);
    ADD(Test_NAV_Step_CameraRejectsNeverCountAgainstLidar);
    ADD(Test_NAV_Step_CameraRestartsFilterOnlyWithoutLidar);

    ADD(Test_NAV_Step_NonFiniteGyroOrDeltaVDiscardsImu);
    ADD(Test_NAV_Step_MalformedStarTrackerQuaternionIsDiscarded);
    ADD(Test_NAV_Step_MalformedLidarReadingIsDiscarded);
    ADD(Test_NAV_Step_MalformedIssBroadcastIsDiscarded);
    ADD(Test_NAV_Step_MalformedLidarPoseQuaternionIsDiscarded);
    ADD(Test_NAV_Step_NonFiniteGpsPositionIsRejected);
    ADD(Test_NAV_Step_AllNonFiniteFrameGivesFiniteOutputAndRecovers);
    ADD(Test_NAV_Step_NonFiniteFilterStateIsResetAndReinitialised);
    ADD(Test_NAV_Step_NonFiniteCovarianceFailsGateAndIsReset);
}
