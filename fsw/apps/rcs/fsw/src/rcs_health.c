/* SPDX-License-Identifier: Apache-2.0 */
/*
** Which thruster is weak? A Kalman filter over the share of its commanded
** thrust each thruster delivers (1 = all of it), from what the IMU felt over
** the cycle the valves were commanded for.
**
**   state        Eff[i], one per thruster, starting at 1
**   prediction   unchanged, plus a little variance for each thruster that fired
**   measurement  [delta-V (3); change of body rate (3)] = sum of Eff[i] * H[:,i]
**                H[:,i] = what thruster i's on-time does at rated thrust
**
** The measurement's six components have independent errors, so they go in one at
** a time and nothing has to be inverted. The error grows with the thrust
** commanded, because it is mostly model error: each thruster's own thrust and
** pointing, the mass, the centre of mass.
**
** A failure is sudden, and by then the filter is sure of itself. Readings far
** outside what it expected reopen the variance of the thrusters that fired.
**
** The constants were chosen by replaying recorded flights through this file: in
** 43 failure campaign flights it named every thruster at 50 % or less and no
** other (one at 70 % was missed), and none in 220 dispersed Monte Carlo flights,
** where the lowest estimate was 0.83.
*/
#include <math.h>
#include <string.h>
#include "rcs.h"

#define RCS_HEALTH_AXES      6
#define RCS_HEALTH_SIGMA0    0.05   /* unit-to-unit thrust, and the mass, 1 sigma            */
#define RCS_HEALTH_WALK      0.004  /* drift per cycle fired                                 */
#define RCS_HEALTH_NOISE     3.0e-5 /* IMU and disturbances over a cycle (m/s and rad/s)     */
#define RCS_HEALTH_MODEL     0.05   /* model error, share of what each thruster should do    */
#define RCS_HEALTH_SURPRISE  60.0   /* squared innovations, 6 axes: expected 6               */
#define RCS_HEALTH_REOPEN    0.15   /* 1 sigma added to the fired thrusters after a surprise */
#define RCS_HEALTH_SIGMAS    3.0    /* confidence needed for either verdict                  */
#define RCS_HEALTH_CYCLES    5      /* and for this many firing cycles in a row              */
#define RCS_HEALTH_GOOD      0.05   /* cleared only this far above the limit                 */
#define RCS_HEALTH_MAX_RATE  0.035  /* rad/s (2 deg/s): faster, the rate change is not only  */
                                    /* the thrusters'                                        */

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
void RCS_HealthReset(RCS_Health_t *H)
{
    uint32 i;

    memset(H, 0, sizeof(*H));
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        H->Eff[i]  = 1.0;
        H->P[i][i] = RCS_HEALTH_SIGMA0 * RCS_HEALTH_SIGMA0;
    }
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* What thruster T does to the IMU in OnTime seconds at rated thrust        */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static void RCS_HealthColumn(const RCS_ThrTbl_t *Tbl, const RCS_ThrusterDef_t *T, double OnTime,
                             double Col[RCS_HEALTH_AXES])
{
    const double J = OnTime * Tbl->Thrust_N;
    double       u[RCS_HEALTH_AXES];
    double      *dw = &Col[3];
    uint32       i;

    RCS_Column(T, u);
    for (i = 0; i < 3; i++)
        dw[i] = J * u[3 + i] / Tbl->Inertia_kgm2[i];

    /* The IMU sits off the centre of mass, so turning moves it too: dw x r */
    Col[0] = J * u[0] / Tbl->Mass_kg + dw[1] * Tbl->ImuPos_m[2] - dw[2] * Tbl->ImuPos_m[1];
    Col[1] = J * u[1] / Tbl->Mass_kg + dw[2] * Tbl->ImuPos_m[0] - dw[0] * Tbl->ImuPos_m[2];
    Col[2] = J * u[2] / Tbl->Mass_kg + dw[0] * Tbl->ImuPos_m[1] - dw[1] * Tbl->ImuPos_m[0];
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
static bool RCS_HealthSlow(const float w[3])
{
    /* False for NaN as well */
    return (double)w[0] * w[0] + (double)w[1] * w[1] + (double)w[2] * w[2] < RCS_HEALTH_MAX_RATE * RCS_HEALTH_MAX_RATE;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
/* One cycle. Before and After are the body rates at its two ends, DeltaV   */
/* the IMU's over it. Updates H->Suspect.                                   */
/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */
void RCS_HealthUpdate(RCS_Health_t *H, const RCS_ThrTbl_t *Tbl, const float OnTime_s[RCS_MAX_THRUSTERS],
                      const float DeltaV[3], const float Before[3], const float After[3])
{
    double Hm[RCS_MAX_THRUSTERS][RCS_HEALTH_AXES];
    double PHt[RCS_MAX_THRUSTERS];
    double Surprise = 0.0;
    uint16 Fired    = 0;
    uint32 a, i, j;

    memset(Hm, 0, sizeof(Hm));
    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        if (OnTime_s[i] > 0.0f)
        {
            Fired = (uint16)(Fired | (1u << i));
            RCS_HealthColumn(Tbl, &Tbl->Thruster[i], OnTime_s[i], Hm[i]);
        }
    }
    if (Fired == 0 || !RCS_HealthSlow(Before) || !RCS_HealthSlow(After) ||
        !isfinite(DeltaV[0] + DeltaV[1] + DeltaV[2]))
        return;

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        if (Fired & (1u << i))
            H->P[i][i] += RCS_HEALTH_WALK * RCS_HEALTH_WALK;

    for (a = 0; a < RCS_HEALTH_AXES; a++)
    {
        double Innov = (a < 3) ? DeltaV[a] : (double)After[a - 3] - Before[a - 3];
        double Var   = RCS_HEALTH_NOISE * RCS_HEALTH_NOISE;

        for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        {
            Innov -= H->Eff[i] * Hm[i][a];
            Var += RCS_HEALTH_MODEL * RCS_HEALTH_MODEL * Hm[i][a] * Hm[i][a];
            PHt[i] = 0.0;
            for (j = 0; j < RCS_MAX_THRUSTERS; j++)
                PHt[i] += H->P[i][j] * Hm[j][a];
        }
        for (i = 0; i < RCS_MAX_THRUSTERS; i++)
            Var += Hm[i][a] * PHt[i];

        Surprise += Innov * Innov / Var;
        for (i = 0; i < RCS_MAX_THRUSTERS; i++)
        {
            H->Eff[i] += PHt[i] * Innov / Var;
            for (j = 0; j < RCS_MAX_THRUSTERS; j++)
                H->P[i][j] -= PHt[i] * PHt[j] / Var;
        }
    }

    for (i = 0; i < RCS_MAX_THRUSTERS; i++)
    {
        const uint16 Bit = (uint16)(1u << i);
        double       Sure;
        bool         Weak, Good;

        if (!(Fired & Bit))
            continue;
        if (Surprise > RCS_HEALTH_SURPRISE)
            H->P[i][i] += RCS_HEALTH_REOPEN * RCS_HEALTH_REOPEN;

        Sure = RCS_HEALTH_SIGMAS * sqrt(H->P[i][i] > 0.0 ? H->P[i][i] : 0.0);
        Weak = H->Eff[i] + Sure < Tbl->WeakLimit;
        Good = H->Eff[i] - Sure > Tbl->WeakLimit + RCS_HEALTH_GOOD;
        if ((H->Suspect & Bit) ? Good : Weak)
        {
            if (++H->Streak[i] >= RCS_HEALTH_CYCLES)
            {
                H->Suspect ^= Bit;
                H->Streak[i] = 0;
            }
        }
        else
            H->Streak[i] = 0;
    }
}
