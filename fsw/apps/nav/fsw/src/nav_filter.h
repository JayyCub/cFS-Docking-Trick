/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_FILTER_H
#define NAV_FILTER_H

/*
** NAV estimation core — pure math, no cFE calls, so it can be built and
** tested on the host without the cFE.
**
** Two filters run each cycle (NAV_Step):
**
**   0. LVLH — from the ISS state vector broadcast over the proximity link
**      (SimLink v6), propagated two-body over its age: the LVLH frame q_I_L,
**      its angular velocity and the mean motion n. The ISS attitude in the
**      same broadcast gives q_L_T.
**
**   1. Attitude — multiplicative extended Kalman filter (MEKF).
**      State: INERTIAL attitude q_I_B (kept as a quaternion) + gyro bias +
**      the error of the broadcast ISS attitude; the filter's 9-state error
**      vector is [δθ (body), δb_gyro, δc (ISS structural)].
**        propagate: bias-corrected gyro (inertial rate), trapezoidal
**        update:    star tracker quaternion (inertial), and the LIDAR pose
**                   solution (target port orientation) turned into a body
**                   attitude through the broadcast ISS attitude and the port
**                   geometry: it sees δθ and δc together, the star tracker
**                   only δθ, so the two sensors tell them apart
**      The broadcast's error c is a slow first-order Gauss-Markov process
**      (IssAttErrSigma_rad, IssAttErrTau_s). Everything measured against the
**      ISS (port, docking frame) uses the broadcast corrected by the estimate,
**      which is held within IssAttErrMax_rad.
**      Chi-square gate on every fix; re-initialise from the star tracker
**      after MaxConsecRejects rejections.
**
**   2. Translation — 9-state Kalman filter, chaser CoM relative to the ISS
**      CoM in LVLH, plus the accelerometer bias (body):
**        propagate: Clohessy-Wiltshire dynamics (same equations as the GNC
**                   feed-forward) plus the bias-corrected IMU Δv, rotated
**                   to LVLH
**        update:    LIDAR range / azimuth / elevation to the target port
**                   reflector, turned into a CoM position fix through the
**                   attitude and the table geometry; chi-square gate;
**                   re-initialise after MaxConsecRejects rejections.
**                   On cycles without a LIDAR fix: the docking camera's
**                   directions to known features on the port, turned into a
**                   position fix by least squares; without that either,
**                   relative GPS (chaser GPS minus the ISS broadcast), much
**                   coarser.
**
** Then the docking-port quantities in the docking frame D: port position,
** port point velocity v_cm + ω×r, range, closing speed, lateral offset, and the
** quaternion attitude error to the docking attitude.
*/

#include "common_types.h"
#include "nav_status.h"
#include "nav_tbl.h"
#include "simlink_icd.h"

#define NAV_NX 9 /* translation filter: r_L (3), v_L (3), accelerometer bias b_a (3, body) */
#define NAV_NA 9 /* attitude filter error state: δθ (3, body), gyro bias δb (3), ISS attitude
                 ** broadcast error δc (3, ISS structural) */

/* Event bits NAV_Step reports to the app (turned into EVS events there) */
#define NAV_EVT_FILTER_INIT   0x01u /* translation: first initialisation, or after a reset command */
#define NAV_EVT_FILTER_REINIT 0x02u /* translation: divergence recovery / non-finite state reset   */
#define NAV_EVT_SENSOR_REJECT 0x04u /* a reading flagged valid was malformed and discarded         */
#define NAV_EVT_ATT_INIT      0x08u /* attitude: first initialisation                              */
#define NAV_EVT_ATT_REINIT    0x10u /* attitude: divergence recovery / non-finite state reset      */
#define NAV_EVT_ISS_ATT_LIMIT 0x20u /* the ISS attitude correction reached IssAttErrMax_rad        */

typedef struct
{
    bool   Initialized;
    double X[NAV_NX];         /* r_L (m), v_L (m/s): chaser CoM - ISS CoM; b_a (m/s², body)    */
    double P[NAV_NX][NAV_NX]; /* covariance */
    uint32 ConsecRejects;
    uint32 ConsecCamRejects;
    double FixAge_s;          /* since the last LIDAR or camera fix used; HUGE_VAL before the first */
} NAV_Filter_t;

typedef struct
{
    bool   Initialized;
    float  Q[4];              /* q_I_B estimate (inertial, J2000)     */
    double Bias[3];           /* gyro bias estimate (rad/s)           */
    double IssErr[3];         /* estimated error of the broadcast ISS attitude: rotation
                              ** vector, ISS structural axes, q_broadcast = q_I_T ⊗ δq(c) (rad) */
    bool   IssErrLimited;     /* IssErr is being held at IssAttErrMax_rad */
    double P[NAV_NA][NAV_NA]; /* covariance of [δθ, δb, δc]           */
    float  PrevGyro[3];       /* raw gyro of the previous cycle       */
    bool   HavePrevGyro;
    uint32 ConsecRejects;
} NAV_AttFilter_t;

/* The ISS as last heard over the proximity link, and the LVLH frame from it */
typedef struct
{
    bool   Have;         /* a broadcast has been received                               */
    double Pos_I[3];     /* ISS CoM at the broadcast (m, J2000)                         */
    double Vel_I[3];     /* (m/s)                                                       */
    float  Q_L_T[4];     /* ISS attitude in its LVLH at the broadcast (held ~constant)  */
    double Age_s;        /* time since the broadcast                                    */

    /* This cycle (valid when Lvlh is true) */
    bool   Lvlh;
    double PosNow_I[3];  /* ISS CoM propagated to now                                   */
    double VelNow_I[3];
    float  Q_I_L[4];     /* LVLH axes in J2000                                          */
    double W_LI_I[3];    /* LVLH angular velocity w.r.t. inertial, J2000 (rad/s)        */
    double MeanMotion;   /* |W_LI_I| (rad/s)                                            */
} NAV_Iss_t;

typedef struct
{
    NAV_Filter_t    Filter;
    NAV_AttFilter_t Att;
    NAV_Iss_t       Iss;
} NAV_State_t;

typedef struct
{
    uint32 Status; /* NAV_STATUS_* (nav_status.h) */
    uint32 Events; /* NAV_EVT_*                   */
    float  AttQuat_L[4];       /* q_L_B                                                    */
    float  AngRate_B[3];       /* body rate RELATIVE TO LVLH, bias-corrected (rad/s)       */
    float  AttErr_B[3];
    float  CmPos_L[3];
    float  CmVel_L[3];
    float  PortPos_D[3];
    float  PortVel_D[3];
    float  Range_m;
    float  ClosingSpeed_ms;
    float  LateralOffset_m;
    float  DeltaV_B[3];
    float  PosSigma_m;
    float  VelSigma_ms;
    float  AttSigma_rad;
    float  DockFrameQuat_L[4]; /* q_L_D from the ISS attitude and the table geometry */
    float  MeanMotion_rads;    /* ISS orbit mean motion from the broadcast (0 if unknown) */
    float  GyroBias_rads[3];
    float  AccelBias_mss[3];
    float  InnovSigma;      /* Mahalanobis distance of this cycle's LIDAR fix (0 if none) */
    float  AttInnovSigma;   /* largest Mahalanobis distance of this cycle's attitude fixes */
    uint32 ConsecRpsRejects;
    uint32 ConsecCamRejects;
    bool   RpsAvailable;
} NAV_Output_t;

/* Quaternion helpers, (x, y, z, w), Hamilton product. Conjugate and vector
** rotation are the shared RPOD_QuatConjf / RPOD_QuatRotatef (rpod_math.h). */
void NAV_QuatMul(const float a[4], const float b[4], float out[4]);
bool NAV_QuatNormalize(float q[4], float tolerance);

/* Table sanity check behind the CFE_TBL validator (cFE-free, so host tests can
** call it too); returns NULL when OK, otherwise a short description of the
** first problem. */
const char *NAV_CheckConfig(const NAV_CfgTbl_t *Cfg);

void NAV_Reset(NAV_State_t *S);
void NAV_ResetFilter(NAV_State_t *S); /* translation filter only */

/* One navigation cycle. dt has already been range-checked by the caller. */
void NAV_Step(NAV_State_t *S, const NAV_CfgTbl_t *Cfg, const SIMLINK_SimState_t *In, NAV_Output_t *Out);

#endif /* NAV_FILTER_H */
