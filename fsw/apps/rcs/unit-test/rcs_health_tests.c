/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Unit tests for rcs_health.c, the weak-thruster monitor. A small vehicle model
 * (RCS_UT_Imu) answers the allocator's own on-times for a stream of changing
 * requests, with thrusters that deliver less than commanded and an IMU with
 * noise, and the monitor has to say which.
 */
#include <math.h>
#include <string.h>

#include "rcs_test_utils.h"

static RCS_Health_t H;
static double       Share[RCS_MAX_THRUSTERS];
static uint32       Rand;
static int          Jammed; /* fires through every cycle, -1 = none */
static uint16       Isolated; /* valves told to close: not allocated to, and said to the monitor */

static double Uniform(void) /* -1..1, the same sequence every time */
{
    Rand = Rand * 1664525u + 1013904223u;
    return (double)(Rand >> 8) / 8388608.0 - 1.0;
}

static void Start(void)
{
    uint32 i;
    RCS_UT_Setup();
    RCS_HealthReset(&H);
    Rand   = 7;
    Jammed = -1;
    Isolated = 0;
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        Share[i] = 1.0;
}

/* Cycles of small pushes and turns; returns the first cycle with a thruster weak or open, or Cycles */
static uint32 Fly(uint32 Cycles, float BodyRate)
{
    uint32 k, i, First = Cycles;

    for (k = 0; k < Cycles; k++)
    {
        RCS_AllocResult_t Res;
        float             Lin[3], Ang[3], dv[3], dw[3], After[3];
        float             Before[3] = {BodyRate, 0.0f, 0.0f};
        float             Real[RCS_MAX_THRUSTERS];

        for (i = 0; i < 3; i++)
        {
            Lin[i] = (float)(60.0 * Uniform());
            Ang[i] = (float)(60.0 * Uniform());
        }
        RCS_UT_Tbl = RCS_UT_FlightTbl;
        for (i = 0; i < RCS_MAX_THRUSTERS; i++)
            if (Isolated & (1u << i))
                RCS_UT_Tbl.Thruster[i].Enabled = 0;
        RCS_Allocate(&RCS_UT_Tbl, Lin, Ang, &Res);
        memcpy(Real, Res.OnTime_s, sizeof(Real));
        if (Jammed >= 0)
            Real[Jammed] = 0.2f;
        RCS_UT_Imu(&RCS_UT_FlightTbl, Real, Share, dv, dw);
        for (i = 0; i < 3; i++)
        {
            dv[i] += (float)(1.5e-5 * Uniform());
            After[i] = Before[i] + dw[i] + (float)(1.5e-5 * Uniform());
        }
        RCS_HealthUpdate(&H, &RCS_UT_FlightTbl, Res.OnTime_s, Isolated, 0.2f, dv, Before, After);
        if ((H.Suspect | H.Open) != 0 && First == Cycles)
            First = k;
    }
    return First;
}

/* A new monitor trusts every thruster */
void Test_Reset(void)
{
    uint32 i;

    memset(&H, 0xFF, sizeof(H));
    RCS_HealthReset(&H);
    UtAssert_UINT32_EQ(H.Suspect, 0);
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        UtAssert_True(H.Eff[i] == 1.0 && H.P[i][i] > 0.0 && H.Streak[i] == 0, "T%02u starts at 100 %%", (unsigned)i);
}

/* As-built spread (thrust 2 % 1 sigma) and a vehicle 5 % off the table's mass must not raise anything */
/* Verifies: FSW-RCS-008 */
void Test_HealthyVehicleIsNotBlamed(void)
{
    uint32 i;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        Share[i] = 1.05 + 0.04 * Uniform();
    UtAssert_UINT32_EQ(Fly(3000, 0.0f), 3000);
    for (i = 4; i < RCS_MAX_THRUSTERS; i++)
        UtAssert_DoubleCmpAbs(H.Eff[i], Share[i], 0.03, "T%02u share", (unsigned)i);
}

/* Every single thruster, dead or at half thrust, is named within 60 cycles (12 s), and no other */
/* Verifies: FSW-RCS-008 */
void Test_EverySingleFailureIsNamed(void)
{
    uint32 i, Half;

    for (Half = 0; Half < 2; Half++)
    {
        for (i = 4; i < RCS_MAX_THRUSTERS; i++)
        {
            Start();
            UtAssert_UINT32_EQ(Fly(300, 0.0f), 300);
            Share[i] = 0.5 * Half;
            UtAssert_UINT32_LT(Fly(60, 0.0f), 60);
            UtAssert_UINT32_EQ(H.Suspect, 1u << i);
            UtAssert_DoubleCmpAbs(H.Eff[i], Share[i], 0.1, "T%02u share", (unsigned)i);
        }
    }
}

/* Two at once, including pairs that leave Dragon without control */
/* Verifies: FSW-RCS-008 */
void Test_PairsAreNamed(void)
{
    static const uint8 Pair[5][2] = {{4, 5}, {8, 13}, {8, 12}, {4, 6}, {11, 14}};
    uint32             p;

    for (p = 0; p < 5; p++)
    {
        Start();
        Fly(300, 0.0f);
        Share[Pair[p][0]] = Share[Pair[p][1]] = 0.0;
        Fly(80, 0.0f);
        UtAssert_UINT32_EQ(H.Suspect, (1u << Pair[p][0]) | (1u << Pair[p][1]));
    }
}

/* A restored thruster is cleared; one at 78 %, just above the limit, is not enough to clear it */
/* Verifies: FSW-RCS-008 */
void Test_RecoveryClears(void)
{
    Fly(100, 0.0f);
    Share[9] = 0.0;
    Fly(80, 0.0f);
    UtAssert_UINT32_EQ(H.Suspect, 1u << 9);
    Share[9] = 0.78;
    Fly(400, 0.0f);
    UtAssert_UINT32_EQ(H.Suspect, 1u << 9);
    Share[9] = 1.0;
    Fly(400, 0.0f);
    UtAssert_UINT32_EQ(H.Suspect, 0);
}

/* Cycles that say nothing about the thrusters change nothing: valves shut, fast turning, unusable readings */
void Test_UninformativeCyclesIgnored(void)
{
    const float  Zero[3] = {0.0f, 0.0f, 0.0f}, Push[3] = {0.1f, 0.1f, 0.1f};
    float        Bad[3]  = {0.0f, NAN, 0.0f};
    float        On[RCS_MAX_THRUSTERS] = {0.0f};
    RCS_Health_t Before = H;

    RCS_HealthUpdate(&H, &RCS_UT_FlightTbl, On, 0, 0.2f, Push, Zero, Push);
    On[4] = On[6] = 0.1f;
    RCS_HealthUpdate(&H, &RCS_UT_FlightTbl, On, 0, 0.2f, Bad, Zero, Zero);
    RCS_HealthUpdate(&H, &RCS_UT_FlightTbl, On, 0, 0.2f, Zero, Bad, Zero);
    RCS_HealthUpdate(&H, &RCS_UT_FlightTbl, On, 0, 0.2f, Zero, Zero, Bad);
    Share[4] = Share[5] = 0.0;
    UtAssert_UINT32_EQ(Fly(200, 0.05f), 200); /* 2.9 deg/s */
    UtAssert_MemCmp(&H, &Before, sizeof(H), "monitor unchanged");
}

/* Any thruster jammed open is named within 15 cycles (3 s), and no healthy one is called weak. Shut, it is cleared. */
/* Verifies: FSW-RCS-009 */
void Test_StuckOpenIsNamed(void)
{
    uint32 i;

    for (i = 4; i < RCS_MAX_THRUSTERS; i++)
    {
        Start();
        UtAssert_UINT32_EQ(Fly(100, 0.0f), 100);
        Jammed = (int)i;
        UtAssert_UINT32_LT(Fly(15, 0.0f), 15);
        UtAssert_UINT32_EQ(H.Open, 1u << i);
        Fly(500, 0.0f);
        UtAssert_UINT32_EQ(H.Open, 1u << i);
        UtAssert_UINT32_EQ(H.Suspect, 0);
        Jammed = -1;
        Fly(60, 0.0f);
        UtAssert_UINT32_EQ(H.Open, 0);
        UtAssert_UINT32_EQ(H.Suspect, 0);
    }
}

/* With its isolation valve told to close, the monitor learns nothing while the thruster still fires, clears the
 * finding within 5 cycles of it stopping, and calls nobody weak: not the isolated one, not a neighbour */
/* Verifies: FSW-RCS-010 */
void Test_IsolatedWaitsThenClearsBlamingNobody(void)
{
    uint32 i, k;

    for (i = 4; i < RCS_MAX_THRUSTERS; i++)
    {
        RCS_Health_t Found;

        Start();
        Fly(100, 0.0f);
        Jammed = (int)i;
        for (k = 0; k < 15 && H.Open == 0; k++)
            Fly(1, 0.0f);
        UtAssert_UINT32_EQ(H.Open, 1u << i);

        Isolated = (uint16)(1u << i);
        Found    = H;
        Fly(20, 0.0f); /* a slow valve: it still fires */
        UtAssert_UINT32_EQ(H.Open, 1u << i);
        UtAssert_MemCmp(H.Eff, Found.Eff, sizeof(H.Eff), "T%02u: no share learnt while it stops", (unsigned)i);
        UtAssert_MemCmp(H.P, Found.P, sizeof(H.P), "T%02u: no variance changed while it stops", (unsigned)i);

        Jammed = -1;
        for (k = 0; k < 20 && H.Open != 0; k++)
        {
            Fly(1, 0.0f);
            UtAssert_UINT32_EQ(H.Suspect, 0);
        }
        UtAssert_True(H.Open == 0 && k <= 5, "T%02u: open finding cleared after %u quiet cycles", (unsigned)i,
                      (unsigned)k);
        UtAssert_UINT32_EQ(Fly(500, 0.0f), 500);
    }
}

/* A second thruster that dies while one is jammed open is still found */
/* Verifies: FSW-RCS-009 */
void Test_WeakFoundBesideStuckOpen(void)
{
    Fly(100, 0.0f);
    Jammed = 8;
    Fly(30, 0.0f);
    Share[5] = 0.0;
    Fly(80, 0.0f);
    UtAssert_UINT32_EQ(H.Open, 1u << 8);
    UtAssert_UINT32_EQ(H.Suspect, 1u << 5);
}

#define T(fn) UtTest_Add(Test_##fn, Start, RCS_UT_Teardown, #fn)

void UtTest_Setup(void)
{
    T(Reset);
    T(HealthyVehicleIsNotBlamed);
    T(EverySingleFailureIsNamed);
    T(PairsAreNamed);
    T(RecoveryClears);
    T(UninformativeCyclesIgnored);
    T(StuckOpenIsNamed);
    T(WeakFoundBesideStuckOpen);
    T(IsolatedWaitsThenClearsBlamingNobody);
}
