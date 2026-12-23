/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_TEST_FIXTURE_H
#define NAV_TEST_FIXTURE_H

/*
** Shared fixtures for the NAV unit tests: the flight configuration table, and
** a generator of noise-free SIM_STATE sensor frames from a known truth.
**
** Truth (see NAV_UT_Scenario_t):
**   - the ISS on a circular two-body orbit (400 km, 51.6 deg), holding a fixed
**     attitude in its LVLH frame;
**   - the chaser on the docking axis at a fixed range from the target port,
**     held at a fixed attitude in LVLH, zero velocity relative to the ISS in
**     LVLH (the IMU reads the thrust that holds it there against the
**     Clohessy-Wiltshire acceleration, so the truth is self-consistent);
**   - noise-free sensors consistent with that truth and with the mounting in
**     the configuration table.
**
** The generator is written independently of nav_filter.c (double precision,
** its own quaternion code) so it can serve as the reference.
*/

#include <stdbool.h>

#include "nav_filter.h"
#include "nav_tbl.h"
#include "simlink_icd.h"

typedef struct
{
    double OrbitRadius_m;
    double Incl_rad;
    double Theta0_rad;  /* ISS orbit angle at t = 0                                   */
    double Raan_rad;    /* right ascension of the ascending node (rotation about J2000 z) */
    float  Q_L_T[4];    /* ISS attitude in LVLH (held)                                */
    float  Q_L_B[4];    /* chaser attitude in LVLH (held)                             */
    float  CmPos_L[3];  /* chaser CoM relative to the ISS CoM, LVLH (m)               */
    double Range_m;     /* port-to-port range along the docking axis                  */
    float  CycleDt_s;
    float  GyroBias_rads[3]; /* constant bias added to the gyro reading               */
    uint32 SensorValid;      /* SIMLINK_SENSOR_* bits the frame reports               */
} NAV_UT_Scenario_t;

typedef struct
{
    double MeanMotion_rads;
    double IssPos_I[3];
    double IssVel_I[3];
    float  Q_I_L[4];
    float  Q_L_B[4];       /* truth chaser attitude in LVLH                           */
    float  DockFrameQuat_L[4];
    float  AttErr_B[3];    /* rotation vector, body axes, to the docking attitude     */
    float  CmPos_L[3];
    float  CmVel_L[3];
    float  PortPos_D[3];
    float  PortVel_D[3];
    float  Range_m;
    float  LateralOffset_m;
    float  ClosingSpeed_ms;
} NAV_UT_Truth_t;

/* Copy of the flight table (fsw/tables/nav_cfg_tbl.c, included, not duplicated) */
void NAV_UT_GetFlightCfg(NAV_CfgTbl_t *Cfg);

/* Default scenario: 30 m on the docking axis, 5 Hz, all sensors valid */
void NAV_UT_ScenarioInit(NAV_UT_Scenario_t *Sc, const NAV_CfgTbl_t *Cfg, double Range_m);

/* The SIM_STATE the sensors would produce at time t, and the truth behind it.
** Either output pointer may be NULL. */
void NAV_UT_MakeFrame(const NAV_UT_Scenario_t *Sc, const NAV_CfgTbl_t *Cfg, double t, SIMLINK_SimState_t *In,
                      NAV_UT_Truth_t *Tr);

/* Every float in the output is finite */
bool NAV_UT_OutputFinite(const NAV_Output_t *Out);

/* Angle (rad) between two unit-quaternion attitudes, sign-agnostic, computed in double */
double NAV_UT_QuatAngle(const float a[4], const float b[4]);

/* Euclidean distance between two float 3-vectors */
double NAV_UT_Dist3(const float a[3], const float b[3]);

/* The same quaternion product, rotation and normalisation, in double (reference) */
void NAV_UT_RotateD(const float q[4], const double v[3], double out[3]);

#endif
