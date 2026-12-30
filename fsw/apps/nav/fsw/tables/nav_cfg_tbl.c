/* SPDX-License-Identifier: Apache-2.0 */
#include "cfe_tbl_filedef.h"
#include "nav_tbl.h"

/*
** NAV configuration: flight software's own model of the geometry and sensors.
**
** Deliberately a separate copy of the "as-built" values the simulation uses
** (sim/SIM_rpod/Modified_data/geometry.py): where they differ, that is a
** modelling error FSW has to tolerate. Right-handed frames (SimLink v6):
**   B   Dragon body: +Z out the docking port, +Y up, origin at the CoM FSW
**       believes in (4.0 m aft of the structural origin; the real one moves as
**       propellant burns)
**   T   ISS structural: +X forward, +Y starboard, +Z nadir, origin at the ISS CoM
**   TP  IDA-2 port: +Z out of the port (forward), +Y zenith
**   D   docking frame = TP turned 180 deg about Y: +Z into the station along
**       the docking axis, +Y zenith; the docked chaser body lines up with D
*/
NAV_CfgTbl_t NAV_CfgTbl = {
    /* Chaser */
    .ChaserPortPos_B  = {0.0f, 0.0f, 3.93f},
    .ChaserPortQuat_B = {0.0f, 0.0f, 0.0f, 1.0f},
    .RpsPos_B         = {0.0f, 0.0f, 3.93f}, /* LIDAR at the docking port, looking along it */
    .RpsQuat_B        = {0.0f, 0.0f, 0.0f, 1.0f},

    /* Target (ISS), relative to the ISS CoM */
    .TargetPortPos_T  = {17.8f, 1.5f, 0.5f},
    .TargetPortQuat_T = {-0.5f, 0.5f, -0.5f, 0.5f},
    .DockedQuat_TP    = {0.0f, 1.0f, 0.0f, 0.0f},

    /* ISS proximity link / relative GPS */
    .IssLinkMaxAge_s = 30.0f, /* broadcast is 1 Hz; ride through a short dropout   */
    .RelGpsSigma_m   = 1.0f,  /* common-mode GPS errors mostly cancel               */
    .RelGpsTau_s     = 300.0f, /* what is left drifts over minutes                  */
    .IssAttNoise_rad = 5.0e-5f, /* ~0.003 deg broadcast-to-broadcast                */

    /* Measurement noise (1-sigma) */
    .RpsRangeSigma_m   = 0.005f,  /* 5 mm ...                     */
    .RpsRangeSigmaFrac = 0.001f,  /* ... + 0.1 % of range          */
    .RpsAngleSigma_rad = 0.0005f, /* 0.03 deg az / el              */
    .AttSigma_rad      = 0.00025f, /* star tracker, isotropic stand-in: ~10 arcsec across the boresight but
                                   ** ~80 arcsec about it, and FSW does not model which head is in use */
    .RpsPoseSigma_rad  = 0.004f,  /* LIDAR pose, ~0.23 deg         */

    /* Filter tuning */
    .AccelNoise_mss   = 0.00002f, /* unmodelled acceleration (accel bias is now a state)   */
    .DeltaVNoise_ms   = 0.00002f, /* accelerometer Δv noise per cycle                      */
    .InitVelSigma_ms  = 0.1f,
    .GateSigma        = 6.0f,     /* 3-DOF chi-square: a 6-sigma fix is ~1e-7 likely       */
    .MaxConsecRejects = 10,       /* 2 s of disagreement at 5 Hz -> re-initialise          */
    .MaxPosSigma_m    = 0.5f,
    .MaxVelSigma_ms   = 0.005f,   /* half GNC's LatEntryVelMax_ms                          */
    .PreciseFixMaxAge_s   = 30.0f,    /* rides out a dropout; 3 m of approach at 0.1 m/s       */

    /* Sensor errors estimated by the filters */
    .AccelBiasWalk_mss      = 1e-7f,   /* m/s² per sqrt(s)                                  */
    .InitAccelBiasSigma_mss = 1e-4f,   /* ~10 micro-g                                       */
    .GyroNoise_rads         = 2e-5f,   /* 2x the hardware spec: also covers the trapezoidal
                                          integration error during thruster pulses           */
    .GyroBiasWalk_rads      = 1e-8f,   /* rad/s per sqrt(s)                                 */
    .InitGyroBiasSigma_rads = 1e-5f,   /* ~2 deg/h                                          */
    .MaxAttSigma_rad        = 0.005f,  /* 0.3 deg: attitude VALID limit                     */

    /* A 1 % norm error is far beyond sensor noise or float rounding: such a
       quaternion is corrupt, not noisy, so it is dropped (smaller errors are
       renormalised). With no gyro, 0.003 rad/s (0.17 deg/s) of unseen
       tumble grows the attitude sigma until MaxAttSigma_rad declares the
       attitude invalid, rather than trusting a held attitude indefinitely. */
    .QuatNormTol          = 0.01f,

    /* What the LIDAR pose shows against the broadcast is mostly fixed: how far the
       LIDAR, the station's port and its reflectors are from their drawings, ~0.12 deg
       per axis together. On top the broadcast drifts, by ~0.02 deg over ~10 min.
       Sigma covers the fixed part from the start; tau is set so that the noise added
       per second (2 sigma^2 / tau) is that of the drift alone. The limit is about
       4 sigma: sound hardware does not reach it, a LIDAR knocked out of line does. */
    .IssAttErrSigma_rad = 2.0e-3f,
    .IssAttErrTau_s     = 20000.0f,
    .IssAttErrMax_rad   = 8.7e-3f, /* 0.5 deg */

    /* Docking camera: behind the hatch window, 0.4 m inside the port */
    .CamPos_B       = {0.05f, 0.0f, 3.53f},
    .CamQuat_B      = {0.0f, 0.0f, 0.0f, 1.0f},
    .CamNumFeatures = 8,
    .CamFeature_TP  = {{+0.424f, +0.424f, 0.0f},   {-0.424f, +0.424f, 0.0f}, /* ring marks       */
                       {-0.424f, -0.424f, 0.0f},   {+0.424f, -0.424f, 0.0f},
                       {+0.100f, 0.0f, -0.10f},    {-0.050f, +0.087f, -0.10f}, /* hatch target  */
                       {-0.050f, -0.087f, -0.10f}, {0.0f, 0.0f, 0.0f}},        /* raised centre */
    .CamSigma         = 0.0003f,
    .CamBiasSigma_rad = 0.0015f, /* 1.5 sigma or so of a 0.05 deg mount and 0.1 % of focal length */

    .NoGyroRateSigma_rads = 0.003,
};

CFE_TBL_FILEDEF(NAV_CfgTbl, NAV.CfgTbl, NAV configuration, nav_cfg_tbl.tbl)
