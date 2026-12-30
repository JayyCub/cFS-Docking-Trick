/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NAV_TBL_H
#define NAV_TBL_H

#include "common_types.h"
#include "simlink_icd.h" /* SIMLINK_CAM_FEATURES */

#define NAV_CFG_TBL_NAME "CfgTbl"
#define NAV_CFG_TBL_FILE "/cf/nav_cfg_tbl.tbl"

/*
** NAV configuration table: vehicle and target geometry as flight software
** believes it to be, the sensor noise model, and filter tuning.
**
** Like the RCS thruster table, this is deliberately a separate copy of the
** geometry, not read from the simulation's vehicle models (the "real
** hardware", sim/SIM_rpod/Modified_data/geometry.py). A mismatch is a
** realistic modelling error for FSW to cope with.
**
** All frames are right-handed. Quaternions are (x, y, z, w), Hamilton, and
** q_A_B rotates B-frame vectors into frame A.
**
** The docking frame D and the docking attitude follow from the target rows and
** the ISS attitude broadcast over the proximity link (q_I_T):
**   q_L_T    = conj(q_I_L) ⊗ q_I_T          (LVLH from the ISS state vector)
**   q_L_D    = q_L_T ⊗ TargetPortQuat_T ⊗ DockedQuat_TP
**   q_L_Bdes = q_L_D ⊗ conj(ChaserPortQuat_B)
** DockedQuat_TP is the petal / roll indexing.
*/
typedef struct
{
    /* Chaser, body frame B (RCS-table axes, origin at the centre of mass) */
    float ChaserPortPos_B[3];  /* docking port face centre (m)                          */
    float ChaserPortQuat_B[4]; /* q_B_CP: port axes in body                              */
    float RpsPos_B[3];         /* relative-pose sensor optical centre (m)                */
    float RpsQuat_B[4];        /* q_B_S: sensor axes (boresight +Z) in body              */

    /* Target, ISS structural frame T (+X forward, +Y starboard, +Z nadir), origin
    ** at the ISS centre of mass: the point the ISS state-vector broadcast refers
    ** to and the origin of the LVLH frame NAV builds from it. The ISS attitude is
    ** not a table constant any more: it comes over the proximity link. */
    float TargetPortPos_T[3];  /* target docking port face centre = LIDAR reflector (m)  */
    float TargetPortQuat_T[4]; /* q_T_TP: target port axes                               */
    float DockedQuat_TP[4];    /* q_TP_CP: chaser port axes in the target port frame when
                               ** correctly docked                                       */

    /* ISS proximity link and relative GPS (SimLink v6) */
    float IssLinkMaxAge_s; /* propagate the last ISS state vector at most this long;
                           ** older than this, LVLH is unknown and nav goes invalid  */
    float RelGpsSigma_m;   /* chaser GPS minus ISS GPS, position error per axis (m):
                           ** used only on cycles without a LIDAR fix                */
    float RelGpsTau_s;     /* its correlation time: the error drifts, so readings
                           ** closer together than this tell the filter little new   */
    float IssAttNoise_rad; /* broadcast ISS attitude jitter, per axis (rad): swings the
                           ** port position (lever arm |TargetPortPos_T|) in each fix */

    /* Measurement noise model, 1-sigma */
    float RpsRangeSigma_m;   /* LIDAR range noise floor (m)                              */
    float RpsRangeSigmaFrac; /* plus this fraction of range                              */
    float RpsAngleSigma_rad; /* LIDAR azimuth / elevation noise (rad)                    */
    float AttSigma_rad;      /* star tracker attitude noise, per axis (rad)             */
    float RpsPoseSigma_rad;  /* LIDAR pose solution orientation noise, per axis (rad)    */

    /* Filter tuning */
    float  AccelNoise_mss;   /* unmodelled acceleration (process noise), 1-sigma (m/s²)  */
    float  DeltaVNoise_ms;   /* accelerometer Δv noise per cycle, 1-sigma (m/s)          */
    float  InitVelSigma_ms;  /* velocity uncertainty at initialisation (m/s)             */
    float  GateSigma;        /* reject a LIDAR fix whose innovation Mahalanobis distance
                             ** exceeds this                                             */
    uint32 MaxConsecRejects; /* re-initialise from the LIDAR after this many consecutive
                             ** rejected fixes (divergence recovery)                     */
    float  MaxPosSigma_m;    /* relative nav VALID only while position sigma <= this     */
    float  MaxVelSigma_ms;   /*   ... and velocity sigma <= this                         */
    float  PreciseFixMaxAge_s;   /*   ... and a LIDAR or camera fix was used no longer
                             ** ago than this                                            */

    /* Sensor errors the filters estimate */
    float AccelBiasWalk_mss;      /* accelerometer bias random walk (m/s² per sqrt s)     */
    float InitAccelBiasSigma_mss; /* accelerometer bias uncertainty at initialisation     */
    float GyroNoise_rads;         /* gyro rate noise per sample, 1-sigma (rad/s)          */
    float GyroBiasWalk_rads;      /* gyro bias random walk (rad/s per sqrt s)             */
    float InitGyroBiasSigma_rads; /* gyro bias uncertainty at initialisation              */
    float MaxAttSigma_rad;        /* attitude VALID only while its sigma <= this          */

    /* Sensor quaternion screening and attitude without a gyro */
    float  QuatNormTol;          /* reject an ISS-broadcast, star-tracker or LIDAR-pose
                                 ** quaternion whose norm is off 1 by more than this     */

    /* Error of the broadcast ISS attitude, estimated from the LIDAR pose against the
    ** star tracker (first-order Gauss-Markov, per axis). It also takes up how far the
    ** LIDAR and the station's port are from their drawings, which looks the same. With
    ** QuatNormTol these are four 32-bit words: the double below stays aligned. */
    float IssAttErrSigma_rad; /* its steady-state 1-sigma; 0 trusts the broadcast as it is */
    float IssAttErrTau_s;     /* its correlation time                                     */
    float IssAttErrMax_rad;   /* largest correction applied, so a LIDAR out of line cannot
                              ** pull a good broadcast further off than this              */

    /* Docking camera (SimLink v8), used on cycles without a LIDAR fix. 34 words:
    ** the double below stays aligned. */
    float  CamPos_B[3];              /* optical centre (m)                               */
    float  CamQuat_B[4];             /* q_B_S: camera axes (optical axis +Z) in body     */
    uint32 CamNumFeatures;           /* 0 = no camera navigation                         */
    float  CamFeature_TP[SIMLINK_CAM_FEATURES][3]; /* what it recognises, target port axes (m) */
    float  CamSigma;                 /* noise of each x/z and y/z                         */
    float  CamBiasSigma_rad;         /* mounting and focal length: moves the whole fix by
                                     ** this times the distance                          */

    double NoGyroRateSigma_rads; /* attitude sigma growth with no gyro (rad/s, an unseen
                                 ** slow tumble); double, as the covariance it feeds     */
} NAV_CfgTbl_t;

#endif /* NAV_TBL_H */
