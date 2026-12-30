/* SPDX-License-Identifier: Apache-2.0 */
/*
** GNC_CheckParams: the nominal flight table passes; every rejection branch
** returns its own message. README "Table": finite, physically sensible,
** consistently ordered.
*/
#include "gnc_app_test_utils.h"

#include <math.h>
#include <string.h>

typedef void (*Mutator_t)(GNC_ParamTbl_t *p);

typedef struct
{
    const char *Label;
    Mutator_t   Mutate;
    const char *Expect; /* exact message GNC_CheckParams must return */
} Reject_t;

#define MUT(name, stmt) static void name(GNC_ParamTbl_t *p) { stmt; }

static const float NAN_F = NAN;
static const float INF_F = INFINITY;

/* ---- mass properties */
MUT(m_mass0, p->VehicleMass = 0.0f)
MUT(m_massNan, p->VehicleMass = NAN_F)
MUT(m_massInf, p->VehicleMass = INF_F)
MUT(m_massNeg, p->VehicleMass = -1.0f)
MUT(m_inertia0, p->Inertia_kgm2[0] = 0.0f)
MUT(m_inertia1, p->Inertia_kgm2[1] = -5.0f)
MUT(m_inertia2, p->Inertia_kgm2[2] = NAN_F)
/* ---- axial */
MUT(m_axialKp0, p->AxialKp = 0.0f)
MUT(m_minClose0, p->MinCloseSpeed = 0.0f)
MUT(m_maxCloseNan, p->MaxCloseSpeed = NAN_F)
MUT(m_maxCloseBelowMin, p->MaxCloseSpeed = p->MinCloseSpeed * 0.5f)
MUT(m_maxCloseInnerBelowMin, p->MaxCloseSpeed_Inner = p->MinCloseSpeed * 0.5f)
MUT(m_maxCloseInnerInf, p->MaxCloseSpeed_Inner = INF_F)
MUT(m_brake0, p->AxialBrakeAccel_mss = 0.0f)
/* ---- lateral */
MUT(m_latKp0, p->LatKp = 0.0f)
MUT(m_latKpApprNan, p->LatKp_Approach = NAN_F)
MUT(m_maxLat0, p->MaxLatSpeed = 0.0f)
MUT(m_latDbNeg, p->LatVelDeadband_ms = -0.001f)
MUT(m_latDbApprNan, p->LatVelDeadband_Approach_ms = NAN_F)
MUT(m_latAtPort2, p->LatVelAtPort = 2)
/* ---- corridor and gates */
MUT(m_cone0, p->ConeHalfAngle_deg = 0.0f)
MUT(m_cone61, p->ConeHalfAngle_deg = 61.0f)
MUT(m_coneNan, p->ConeHalfAngle_deg = NAN_F)
MUT(m_minLatNeg, p->MinAllowedLateral_m = -0.1f)
MUT(m_margin0, p->CorridorMarginOut = 0.0f)
MUT(m_margin2, p->CorridorMarginOut = 1.5f)
MUT(m_latEntry0, p->LatEntryThreshold_m = 0.0f)
MUT(m_latEntryVel0, p->LatEntryVelMax_ms = 0.0f)
MUT(m_attEntryRateNan, p->AttEntryRateMax_rads = NAN_F)
MUT(m_settle65536, p->EntrySettleCycles = 65536)
MUT(m_attRevert0, p->AttRevertThreshold_deg = 0.0f)
MUT(m_attRevert181, p->AttRevertThreshold_deg = 181.0f)
MUT(m_corrRangeNeg, p->CorridorCheckRange_m = -1.0f)
MUT(m_attLossBelowRevert, p->AttLossThreshold_deg = 5.9f)
MUT(m_attLoss181, p->AttLossThreshold_deg = 181.0f)
MUT(m_attLossNan, p->AttLossThreshold_deg = NAN_F)
MUT(m_attLossRateSlew, p->AttLossRate_rads = p->MaxAttRate)
MUT(m_attLossRateInf, p->AttLossRate_rads = INF_F)
MUT(m_goRate0, p->GoMaxRate_rads = 0.0f)
MUT(m_goRateNan, p->GoMaxRate_rads = NAN_F)
/* ---- hold points */
MUT(m_hp0Neg, p->HoldPoint0_m = -1.0f)
MUT(m_hp0Inside, p->HoldPoint0_m = 20.0f)
MUT(m_hp0Inside2, p->HoldPoint1_m = 0.0f; p->HoldPoint0_m = 3.0f)
MUT(m_hp1Neg, p->HoldPoint1_m = -1.0f)
MUT(m_hp2Nan, p->HoldPoint2_m = NAN_F)
MUT(m_hpMisordered, p->HoldPoint1_m = 3.0f; p->HoldPoint2_m = 20.0f)
MUT(m_hpEqual, p->HoldPoint1_m = 10.0f; p->HoldPoint2_m = 10.0f)
MUT(m_holdKp0, p->AxialHoldKp = 0.0f)
MUT(m_holdSpeedInf, p->MaxHoldSpeed = INF_F)
/* ---- attitude */
MUT(m_attKp0, p->AttKp = 0.0f)
MUT(m_maxAtt0, p->MaxAttRate = 0.0f)
MUT(m_attDbNeg, p->AttDeadband_deg = -1.0f)
MUT(m_attDb91, p->AttDeadband_deg = 91.0f)
MUT(m_attDbApprScale0, p->AttDbApproachScale = 0.0f)
MUT(m_attDbApprScale11, p->AttDbApproachScale = 11.0f)
MUT(m_attDbCorrScale0, p->AttDbCorrectScale = 0.0f)
MUT(m_attDbCorrScale11, p->AttDbCorrectScale = 11.0f)
MUT(m_spinNeg, p->SpinThreshold_rads = -0.001f)
MUT(m_attAccel0, p->AttCtrlAccel_rads2 = 0.0f)
MUT(m_attRateDbNeg, p->AttRateDeadband_rads = -1e-4f)
MUT(m_ff0, p->FfReleaseDv_ms = 0.0f)
/* ---- manual */
MUT(m_manAccelNeg, p->ManualAccel_mss = -0.01f)
MUT(m_manRateNan, p->ManualRate_rads = NAN_F)
MUT(m_manDbNeg, p->ManualRateDeadband_rads = -1.0f)
MUT(m_hc0, p->HcTakeoverThreshold = 0.0f)
MUT(m_hc1, p->HcTakeoverThreshold = 1.0f)
MUT(m_hcNan, p->HcTakeoverThreshold = NAN_F)
/* ---- actuator health */
MUT(m_healthDv0, p->HealthMinDv_ms = 0.0f)
MUT(m_healthFrac0, p->HealthMinFraction = 0.0f)
MUT(m_healthFrac1, p->HealthMinFraction = 1.0f)
/* ---- profile */
MUT(m_profCount0, p->ProfileCount = 0)
MUT(m_profCount7, p->ProfileCount = GNC_PROFILE_MAX + 1)
MUT(m_profRangeNeg, p->ProfileRange_m[0] = -1.0f)
MUT(m_profRangeEqual, p->ProfileRange_m[2] = p->ProfileRange_m[1])
MUT(m_profRangeNan, p->ProfileRange_m[3] = NAN_F)
MUT(m_profSpeed0, p->ProfileMaxClose_ms[1] = 0.0f)
MUT(m_guide0, p->ProfileGuideFrac = 0.0f)
MUT(m_guide2, p->ProfileGuideFrac = 1.5f)
/* ---- CAM */
MUT(m_camDv0, p->CamDeltaV_ms = 0.0f)
MUT(m_camMaxBelowDv, p->CamMaxDeltaV_ms = p->CamDeltaV_ms * 0.5f)
MUT(m_psRangeNeg, p->PassiveSafeRange_m = -1.0f)
MUT(m_psStartNeg, p->PassiveSafeStart_s = -1.0f)
MUT(m_psHorizonBelowStart, p->PassiveSafeHorizon_s = p->PassiveSafeStart_s)
MUT(m_psHorizonNan, p->PassiveSafeHorizon_s = NAN_F)
MUT(m_camCycles0, p->CamMaxCycles = 0)
MUT(m_camStep0, p->CamStep_ms = 0.0f)
MUT(m_camStepAboveMax, p->CamStep_ms = p->CamMaxDeltaV_ms * 2.0f)
MUT(m_drift0, p->DriftStep_s = 0.0f)
MUT(m_driftTooFine, p->DriftStep_s = 1.0f) /* (5600-120)/1 = 5480 samples */
/* ---- undocking */
MUT(m_undockArm0, p->UndockArmTime_s = 0.0f)
MUT(m_undockRel0, p->UndockReleaseTime_s = 0.0f)
MUT(m_undockCoast0, p->UndockCoastTime_s = 0.0f)
MUT(m_undockNavBelowCoast, p->UndockNavTime_s = p->UndockCoastTime_s)
MUT(m_undockSpeedMin0, p->UndockSpeedMin_ms = 0.0f)
MUT(m_undockSpeedMaxBelowMin, p->UndockSpeedMax_ms = p->UndockSpeedMin_ms * 0.5f)
MUT(m_undockRange0, p->UndockRange_m = 0.0f)
MUT(m_undockBurn0, p->UndockBurnDv_ms = 0.0f)
MUT(m_undockBurnAboveMax, p->UndockBurnDv_ms = p->CamMaxDeltaV_ms * 2.0f)

#define R(m, msg) {#m, m, msg}

static const Reject_t Rejects[] = {
    R(m_mass0, "VehicleMass must be finite and > 0"),
    R(m_massNan, "VehicleMass must be finite and > 0"),
    R(m_massInf, "VehicleMass must be finite and > 0"),
    R(m_massNeg, "VehicleMass must be finite and > 0"),
    R(m_inertia0, "Inertia_kgm2 must be finite and > 0 on every axis"),
    R(m_inertia1, "Inertia_kgm2 must be finite and > 0 on every axis"),
    R(m_inertia2, "Inertia_kgm2 must be finite and > 0 on every axis"),
    R(m_axialKp0, "AxialKp must be finite and > 0"),
    R(m_minClose0, "MinCloseSpeed must be finite and > 0"),
    R(m_maxCloseNan, "MaxCloseSpeed and MaxCloseSpeed_Inner must be finite and >= MinCloseSpeed"),
    R(m_maxCloseBelowMin, "MaxCloseSpeed and MaxCloseSpeed_Inner must be finite and >= MinCloseSpeed"),
    R(m_maxCloseInnerBelowMin, "MaxCloseSpeed and MaxCloseSpeed_Inner must be finite and >= MinCloseSpeed"),
    R(m_maxCloseInnerInf, "MaxCloseSpeed and MaxCloseSpeed_Inner must be finite and >= MinCloseSpeed"),
    R(m_brake0, "AxialBrakeAccel_mss must be finite and > 0"),
    R(m_latKp0, "LatKp and LatKp_Approach must be finite and > 0"),
    R(m_latKpApprNan, "LatKp and LatKp_Approach must be finite and > 0"),
    R(m_maxLat0, "MaxLatSpeed must be finite and > 0"),
    R(m_latDbNeg, "LatVelDeadband_ms and LatVelDeadband_Approach_ms must be finite and >= 0"),
    R(m_latDbApprNan, "LatVelDeadband_ms and LatVelDeadband_Approach_ms must be finite and >= 0"),
    R(m_latAtPort2, "LatVelAtPort must be 0 or 1"),
    R(m_cone0, "ConeHalfAngle_deg outside (0, 60]"),
    R(m_cone61, "ConeHalfAngle_deg outside (0, 60]"),
    R(m_coneNan, "ConeHalfAngle_deg outside (0, 60]"),
    R(m_minLatNeg, "MinAllowedLateral_m must be finite and >= 0"),
    R(m_margin0, "CorridorMarginOut outside (0, 1]"),
    R(m_margin2, "CorridorMarginOut outside (0, 1]"),
    R(m_latEntry0, "LatEntryThreshold_m, LatEntryVelMax_ms and AttEntryRateMax_rads must be finite and > 0"),
    R(m_latEntryVel0, "LatEntryThreshold_m, LatEntryVelMax_ms and AttEntryRateMax_rads must be finite and > 0"),
    R(m_attEntryRateNan, "LatEntryThreshold_m, LatEntryVelMax_ms and AttEntryRateMax_rads must be finite and > 0"),
    R(m_settle65536, "EntrySettleCycles > 65535"),
    R(m_attRevert0, "AttRevertThreshold_deg outside (0, 180]"),
    R(m_attRevert181, "AttRevertThreshold_deg outside (0, 180]"),
    R(m_corrRangeNeg, "CorridorCheckRange_m must be finite and >= 0"),
    R(m_attLossBelowRevert, "AttLossThreshold_deg outside [AttRevertThreshold_deg, 180]"),
    R(m_attLoss181, "AttLossThreshold_deg outside [AttRevertThreshold_deg, 180]"),
    R(m_attLossNan, "AttLossThreshold_deg outside [AttRevertThreshold_deg, 180]"),
    R(m_attLossRateSlew, "AttLossRate_rads must be finite and > MaxAttRate"),
    R(m_attLossRateInf, "AttLossRate_rads must be finite and > MaxAttRate"),
    R(m_goRate0, "GoMaxRate_rads must be finite and > 0"),
    R(m_goRateNan, "GoMaxRate_rads must be finite and > 0"),
    R(m_hp0Neg, "HoldPoint0_m must be finite and >= 0"),
    R(m_hp0Inside, "HoldPoint0_m must be greater than HoldPoint1_m and HoldPoint2_m"),
    R(m_hp0Inside2, "HoldPoint0_m must be greater than HoldPoint1_m and HoldPoint2_m"),
    R(m_hp1Neg, "HoldPoint1_m and HoldPoint2_m must be finite and >= 0"),
    R(m_hp2Nan, "HoldPoint1_m and HoldPoint2_m must be finite and >= 0"),
    R(m_hpMisordered, "HoldPoint1_m must be greater than HoldPoint2_m"),
    R(m_hpEqual, "HoldPoint1_m must be greater than HoldPoint2_m"),
    R(m_holdKp0, "AxialHoldKp and MaxHoldSpeed must be finite and > 0"),
    R(m_holdSpeedInf, "AxialHoldKp and MaxHoldSpeed must be finite and > 0"),
    R(m_attKp0, "AttKp and MaxAttRate must be finite and > 0"),
    R(m_maxAtt0, "AttKp and MaxAttRate must be finite and > 0"),
    R(m_attDbNeg, "AttDeadband_deg outside [0, 90]"),
    R(m_attDb91, "AttDeadband_deg outside [0, 90]"),
    R(m_attDbApprScale0, "AttDbApproachScale and AttDbCorrectScale outside (0, 10]"),
    R(m_attDbApprScale11, "AttDbApproachScale and AttDbCorrectScale outside (0, 10]"),
    R(m_attDbCorrScale0, "AttDbApproachScale and AttDbCorrectScale outside (0, 10]"),
    R(m_attDbCorrScale11, "AttDbApproachScale and AttDbCorrectScale outside (0, 10]"),
    R(m_spinNeg, "SpinThreshold_rads must be finite and >= 0"),
    R(m_attAccel0, "AttCtrlAccel_rads2 must be > 0 and AttRateDeadband_rads >= 0 (finite)"),
    R(m_attRateDbNeg, "AttCtrlAccel_rads2 must be > 0 and AttRateDeadband_rads >= 0 (finite)"),
    R(m_ff0, "FfReleaseDv_ms must be finite and > 0"),
    R(m_manAccelNeg, "a manual-control limit is negative or not finite"),
    R(m_manRateNan, "a manual-control limit is negative or not finite"),
    R(m_manDbNeg, "a manual-control limit is negative or not finite"),
    R(m_hc0, "HcTakeoverThreshold outside (0, 1)"),
    R(m_hc1, "HcTakeoverThreshold outside (0, 1)"),
    R(m_hcNan, "HcTakeoverThreshold outside (0, 1)"),
    R(m_healthDv0, "HealthMinDv_ms must be finite and > 0"),
    R(m_healthFrac0, "HealthMinFraction outside (0, 1)"),
    R(m_healthFrac1, "HealthMinFraction outside (0, 1)"),
    R(m_profCount0, "ProfileCount outside 1..GNC_PROFILE_MAX"),
    R(m_profCount7, "ProfileCount outside 1..GNC_PROFILE_MAX"),
    R(m_profRangeNeg, "ProfileRange_m must start >= 0 and strictly ascend"),
    R(m_profRangeEqual, "ProfileRange_m must start >= 0 and strictly ascend"),
    R(m_profRangeNan, "ProfileRange_m must start >= 0 and strictly ascend"),
    R(m_profSpeed0, "ProfileMaxClose_ms must be finite and > 0"),
    R(m_guide0, "ProfileGuideFrac outside (0, 1]"),
    R(m_guide2, "ProfileGuideFrac outside (0, 1]"),
    R(m_camDv0, "CamDeltaV_ms must be > 0 and CamMaxDeltaV_ms >= CamDeltaV_ms (finite)"),
    R(m_camMaxBelowDv, "CamDeltaV_ms must be > 0 and CamMaxDeltaV_ms >= CamDeltaV_ms (finite)"),
    R(m_psRangeNeg, "PassiveSafeRange_m must be finite and >= 0"),
    R(m_psStartNeg, "PassiveSafeStart_s must be >= 0 and PassiveSafeHorizon_s > PassiveSafeStart_s (finite)"),
    R(m_psHorizonBelowStart, "PassiveSafeStart_s must be >= 0 and PassiveSafeHorizon_s > PassiveSafeStart_s (finite)"),
    R(m_psHorizonNan, "PassiveSafeStart_s must be >= 0 and PassiveSafeHorizon_s > PassiveSafeStart_s (finite)"),
    R(m_camCycles0, "CamMaxCycles must be at least 1"),
    R(m_camStep0, "CamStep_ms must be > 0 and <= CamMaxDeltaV_ms"),
    R(m_camStepAboveMax, "CamStep_ms must be > 0 and <= CamMaxDeltaV_ms"),
    R(m_drift0, "DriftStep_s must be > 0 and give at most GNC_DRIFT_MAX_SAMPLES drift samples"),
    R(m_driftTooFine, "DriftStep_s must be > 0 and give at most GNC_DRIFT_MAX_SAMPLES drift samples"),
    R(m_undockArm0, "UndockArmTime_s and UndockReleaseTime_s must be finite and > 0"),
    R(m_undockRel0, "UndockArmTime_s and UndockReleaseTime_s must be finite and > 0"),
    R(m_undockCoast0, "UndockCoastTime_s must be > 0 and UndockNavTime_s > UndockCoastTime_s (finite)"),
    R(m_undockNavBelowCoast, "UndockCoastTime_s must be > 0 and UndockNavTime_s > UndockCoastTime_s (finite)"),
    R(m_undockSpeedMin0, "UndockSpeedMin_ms must be > 0 and UndockSpeedMax_ms >= UndockSpeedMin_ms (finite)"),
    R(m_undockSpeedMaxBelowMin, "UndockSpeedMin_ms must be > 0 and UndockSpeedMax_ms >= UndockSpeedMin_ms (finite)"),
    R(m_undockRange0, "UndockRange_m must be finite and > 0"),
    R(m_undockBurn0, "UndockBurnDv_ms must be > 0 and <= CamMaxDeltaV_ms"),
    R(m_undockBurnAboveMax, "UndockBurnDv_ms must be > 0 and <= CamMaxDeltaV_ms"),
};

/* The flight table itself passes */
/* Verifies: FSW-GNC-015 */
static void Test_CheckParams_AcceptsNominalFlightTable(void)
{
    GNC_T_Setup();
    UtAssert_NULL(GNC_CheckParams(&GNC_T_Tbl));
}

/* Every mutation of the nominal table is rejected with its own message */
/* Verifies: FSW-GNC-015 */
static void Test_CheckParams_RejectsEveryBadField(void)
{
    size_t         i;
    GNC_ParamTbl_t t;

    GNC_T_Setup();
    for (i = 0; i < sizeof(Rejects) / sizeof(Rejects[0]); i++)
    {
        const char *why;

        memcpy(&t, &GNC_T_Tbl, sizeof(t));
        Rejects[i].Mutate(&t);
        why = GNC_CheckParams(&t);
        if (why == NULL)
            UtAssert_Failed("%s: table accepted, expected \"%s\"", Rejects[i].Label, Rejects[i].Expect);
        else if (strcmp(why, Rejects[i].Expect) != 0)
            UtAssert_Failed("%s: got \"%s\", expected \"%s\"", Rejects[i].Label, why, Rejects[i].Expect);
    }
    UtAssert_True(i == sizeof(Rejects) / sizeof(Rejects[0]), "%u rejection cases checked", (unsigned int)i);
}

/* The README says non-finite values are rejected: check one NaN and one Inf in
** every float field, by walking the struct (all fields are 4-byte, so the
** table is an array of 32-bit words). Integer fields are skipped by offset. */
/* Verifies: FSW-GNC-015 */
static void Test_CheckParams_RejectsNanInEveryFloatField(void)
{
    GNC_ParamTbl_t t;
    uint32         w, n = sizeof(t) / sizeof(uint32);
    uint32         tested = 0;
    const size_t   skip[] = {offsetof(GNC_ParamTbl_t, EntrySettleCycles), offsetof(GNC_ParamTbl_t, LatVelAtPort),
                             offsetof(GNC_ParamTbl_t, ProfileCount), offsetof(GNC_ParamTbl_t, CamMaxCycles)};

    GNC_T_Setup();
    for (w = 0; w < n; w++)
    {
        uint32 k;
        bool   isInt = false;
        float  nanv  = NAN;
        float  infv  = INFINITY;

        for (k = 0; k < sizeof(skip) / sizeof(skip[0]); k++)
            if (skip[k] == w * sizeof(uint32))
                isInt = true;
        /* profile entries beyond ProfileCount are never read: not rejected by design */
        if (w * sizeof(uint32) >= offsetof(GNC_ParamTbl_t, ProfileRange_m) + 4 * sizeof(float) &&
            w * sizeof(uint32) < offsetof(GNC_ParamTbl_t, ProfileMaxClose_ms))
            isInt = true;
        if (w * sizeof(uint32) >= offsetof(GNC_ParamTbl_t, ProfileMaxClose_ms) + 4 * sizeof(float) &&
            w * sizeof(uint32) < offsetof(GNC_ParamTbl_t, ProfileGuideFrac))
            isInt = true;
        if (isInt)
            continue;

        memcpy(&t, &GNC_T_Tbl, sizeof(t));
        memcpy((uint8 *)&t + w * sizeof(uint32), &nanv, sizeof(float));
        if (GNC_CheckParams(&t) == NULL)
            UtAssert_Failed("NaN in table word %u accepted", (unsigned int)w);

        memcpy(&t, &GNC_T_Tbl, sizeof(t));
        memcpy((uint8 *)&t + w * sizeof(uint32), &infv, sizeof(float));
        if (GNC_CheckParams(&t) == NULL)
            UtAssert_Failed("+Inf in table word %u accepted", (unsigned int)w);
        tested++;
    }
    UtAssert_True(tested == 69, "non-finite value rejected in %u float fields", (unsigned int)tested);
}

/* Boundary values inside the allowed range are accepted */
/* Verifies: FSW-GNC-015 */
static void Test_CheckParams_AcceptsBoundaryValues(void)
{
    GNC_ParamTbl_t t;

    GNC_T_Setup();

    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.HoldPoint1_m = 0.0f; /* a disabled hold point is allowed, with the inner one still set */
    UtAssert_NULL(GNC_CheckParams(&t));

    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.HoldPoint1_m = 0.0f;
    t.HoldPoint2_m = 0.0f;
    UtAssert_NULL(GNC_CheckParams(&t));

    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.EntrySettleCycles = 65535;
    t.ConeHalfAngle_deg = 60.0f;
    t.CorridorMarginOut = 1.0f;
    t.AttRevertThreshold_deg = 180.0f;
    t.AttLossThreshold_deg = 180.0f;
    t.AttDeadband_deg = 0.0f;
    t.AttDbApproachScale = 10.0f;
    t.LatVelAtPort = 0;
    t.MaxCloseSpeed = t.MinCloseSpeed;
    UtAssert_NULL(GNC_CheckParams(&t));

    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.ProfileCount = 1;
    t.ProfileRange_m[1] = NAN; /* entries past ProfileCount are not read */
    UtAssert_NULL(GNC_CheckParams(&t));

    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.DriftStep_s = 5.5f; /* 996 samples, just inside GNC_DRIFT_MAX_SAMPLES */
    UtAssert_NULL(GNC_CheckParams(&t));
}

/* The first bad field is reported when several are bad */
/* Verifies: FSW-GNC-015 */
static void Test_CheckParams_ReportsFirstBadField(void)
{
    GNC_ParamTbl_t t;

    GNC_T_Setup();
    memcpy(&t, &GNC_T_Tbl, sizeof(t));
    t.CamMaxCycles = 0;
    t.VehicleMass  = -1.0f;
    UtAssert_STRINGBUF_EQ(GNC_CheckParams(&t), 100, "VehicleMass must be finite and > 0", 100);
}

void GNC_T_AddParamTests(void)
{
    UtTest_Add(Test_CheckParams_AcceptsNominalFlightTable, NULL, NULL, "CheckParams: the flight table passes");
    UtTest_Add(Test_CheckParams_RejectsEveryBadField, NULL, NULL, "CheckParams: every rejection branch returns its message");
    UtTest_Add(Test_CheckParams_RejectsNanInEveryFloatField, NULL, NULL, "CheckParams: NaN and Inf rejected in every float field");
    UtTest_Add(Test_CheckParams_AcceptsBoundaryValues, NULL, NULL, "CheckParams: boundary values accepted");
    UtTest_Add(Test_CheckParams_ReportsFirstBadField, NULL, NULL, "CheckParams: first bad field reported");
}
