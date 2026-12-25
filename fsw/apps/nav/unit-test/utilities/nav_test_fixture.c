/* SPDX-License-Identifier: Apache-2.0 */
#include <math.h>
#include <string.h>

#include "nav_test_fixture.h"

/* The flight table itself: the tests run on the values flight software flies with. */
#include "../../fsw/tables/nav_cfg_tbl.c"

#define MU_EARTH 3.986004418e14

/* -------- double-precision reference math (independent of nav_filter.c) -------- */

static void QMulD(const double a[4], const double b[4], double o[4])
{
    o[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    o[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    o[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    o[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
}

static void QConjD(const double a[4], double o[4])
{
    o[0] = -a[0];
    o[1] = -a[1];
    o[2] = -a[2];
    o[3] = a[3];
}

/* v' = q v q*  computed as the product of three quaternions */
static void QRotD(const double q[4], const double v[3], double o[3])
{
    double vq[4] = {v[0], v[1], v[2], 0.0}, qc[4], t[4], r[4];
    QConjD(q, qc);
    QMulD(q, vq, t);
    QMulD(t, qc, r);
    o[0] = r[0];
    o[1] = r[1];
    o[2] = r[2];
}

static void ToD4(const float f[4], double d[4])
{
    int i;
    for (i = 0; i < 4; i++)
        d[i] = f[i];
}

static void ToF4(const double d[4], float f[4])
{
    int i;
    for (i = 0; i < 4; i++)
        f[i] = (float)d[i];
}

void NAV_UT_RotateD(const float q[4], const double v[3], double out[3])
{
    double qd[4];
    ToD4(q, qd);
    QRotD(qd, v, out);
}

static void CrossD3(const double a[3], const double b[3], double o[3])
{
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}

static void Unit3(const double a[3], double o[3])
{
    double n = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    o[0]     = a[0] / n;
    o[1]     = a[1] / n;
    o[2]     = a[2] / n;
}

/* Quaternion for the rotation matrix with the given COLUMNS (images of x, y, z) */
static void ColsToQuat(const double cx[3], const double cy[3], const double cz[3], double q[4])
{
    double m00 = cx[0], m10 = cx[1], m20 = cx[2];
    double m01 = cy[0], m11 = cy[1], m21 = cy[2];
    double m02 = cz[0], m12 = cz[1], m22 = cz[2];
    double cand[4], best, n;
    int    i, k = 0;

    /* squared components from the diagonal; take the largest, the rest follow */
    cand[3] = 1.0 + m00 + m11 + m22;
    cand[0] = 1.0 + m00 - m11 - m22;
    cand[1] = 1.0 - m00 + m11 - m22;
    cand[2] = 1.0 - m00 - m11 + m22;
    best    = cand[0];
    for (i = 0; i < 4; i++)
    {
        if (cand[i] > best)
        {
            best = cand[i];
            k    = i;
        }
    }
    best = 0.5 * sqrt(cand[k]);
    switch (k)
    {
        case 3:
            q[3] = best;
            q[0] = (m21 - m12) / (4.0 * best);
            q[1] = (m02 - m20) / (4.0 * best);
            q[2] = (m10 - m01) / (4.0 * best);
            break;
        case 0:
            q[0] = best;
            q[1] = (m01 + m10) / (4.0 * best);
            q[2] = (m02 + m20) / (4.0 * best);
            q[3] = (m21 - m12) / (4.0 * best);
            break;
        case 1:
            q[1] = best;
            q[0] = (m01 + m10) / (4.0 * best);
            q[2] = (m12 + m21) / (4.0 * best);
            q[3] = (m02 - m20) / (4.0 * best);
            break;
        default:
            q[2] = best;
            q[0] = (m02 + m20) / (4.0 * best);
            q[1] = (m12 + m21) / (4.0 * best);
            q[3] = (m10 - m01) / (4.0 * best);
            break;
    }
    n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (i = 0; i < 4; i++)
        q[i] /= n;
    if (q[3] < 0.0)
    {
        for (i = 0; i < 4; i++)
            q[i] = -q[i];
    }
}

static void QuatFromRotVec(const double rv[3], double q[4])
{
    double th = sqrt(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]);
    double s  = (th > 1e-15) ? sin(0.5 * th) / th : 0.5;
    q[0]      = rv[0] * s;
    q[1]      = rv[1] * s;
    q[2]      = rv[2] * s;
    q[3]      = cos(0.5 * th);
}

static void RotVecFromQuat(const double q[4], double rv[3])
{
    double s   = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    double sgn = (q[3] < 0.0) ? -1.0 : 1.0;
    double k   = (s < 1e-15) ? 2.0 * sgn : 2.0 * atan2(s, fabs(q[3])) / s * sgn;
    rv[0]      = k * q[0];
    rv[1]      = k * q[1];
    rv[2]      = k * q[2];
}

double NAV_UT_QuatAngle(const float a[4], const float b[4])
{
    double ad[4], bd[4], ac[4], e[4];
    ToD4(a, ad);
    ToD4(b, bd);
    QConjD(ad, ac);
    QMulD(ac, bd, e);
    return 2.0 * atan2(sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]), fabs(e[3]));
}

double NAV_UT_Dist3(const float a[3], const float b[3])
{
    double dx = (double)a[0] - b[0], dy = (double)a[1] - b[1], dz = (double)a[2] - b[2];
    return sqrt(dx * dx + dy * dy + dz * dz);
}

bool NAV_UT_OutputFinite(const NAV_Output_t *Out)
{
    const float *f[] = {Out->AttQuat_L,     Out->AngRate_B,    Out->AttErr_B,     Out->CmPos_L,
                        Out->CmVel_L,       Out->PortPos_D,    Out->PortVel_D,    Out->DeltaV_B,
                        Out->DockFrameQuat_L, Out->GyroBias_rads, Out->AccelBias_mss};
    const int    n[] = {4, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3};
    const float  s[] = {Out->Range_m,     Out->ClosingSpeed_ms, Out->LateralOffset_m, Out->PosSigma_m,
                        Out->VelSigma_ms, Out->AttSigma_rad,    Out->MeanMotion_rads, Out->InnovSigma,
                        Out->AttInnovSigma};
    size_t       i;
    int          j;

    for (i = 0; i < sizeof(n) / sizeof(n[0]); i++)
        for (j = 0; j < n[i]; j++)
            if (!isfinite(f[i][j]))
                return false;
    for (i = 0; i < sizeof(s) / sizeof(s[0]); i++)
        if (!isfinite(s[i]))
            return false;
    return true;
}

/* -------- fixtures -------- */

void NAV_UT_GetFlightCfg(NAV_CfgTbl_t *Cfg)
{
    *Cfg = NAV_CfgTbl;
}

void NAV_UT_ScenarioInit(NAV_UT_Scenario_t *Sc, const NAV_CfgTbl_t *Cfg, double Range_m)
{
    double ax[3]    = {0.3, 0.5, 0.8};
    double rvT[3], rvB[3], qT[4], qDelta[4], qD[4], qTp[4], qCp[4], qB[4], qTmp[4];
    double tpT[3], z[3] = {0.0, 0.0, 1.0}, tpz_T[3], tpz_L[3], tp_L[3], face_L[3], portB_L[3], cm[3];
    double qT_d[4], qL_Bal[4];
    int    i;

    memset(Sc, 0, sizeof(*Sc));
    Sc->OrbitRadius_m = 6778137.0;
    Sc->Incl_rad      = 51.6 * 3.14159265358979323846 / 180.0;
    Sc->Theta0_rad    = 0.7;
    Sc->Range_m       = Range_m;
    Sc->CycleDt_s     = 0.2f;
    Sc->SensorValid   = SIMLINK_SENSOR_IMU | SIMLINK_SENSOR_ST | SIMLINK_SENSOR_RPS | SIMLINK_SENSOR_RPS_POSE |
                      SIMLINK_SENSOR_GPS | SIMLINK_SENSOR_ISS_LINK;

    /* ISS attitude: 0.02 rad away from the nominal (T = L) */
    Unit3(ax, ax);
    for (i = 0; i < 3; i++)
        rvT[i] = 0.02 * ax[i];
    QuatFromRotVec(rvT, qT);
    ToF4(qT, Sc->Q_L_T);
    ToD4(Sc->Q_L_T, qT_d);

    /* Docking frame D in LVLH: q_L_D = q_L_T (x) q_T_TP (x) q_TP_CP(docked) */
    ToD4(Cfg->TargetPortQuat_T, qTp);
    ToD4(Cfg->DockedQuat_TP, qD);
    QMulD(qT_d, qTp, qTmp);
    QMulD(qTmp, qD, qDelta);

    /* Chaser body when aligned: q_L_B = q_L_D (x) conj(q_B_CP) */
    ToD4(Cfg->ChaserPortQuat_B, qCp);
    QConjD(qCp, qCp);
    QMulD(qDelta, qCp, qL_Bal);

    /* Port-to-port range along the TP +Z axis: port face of the chaser at
    ** target port + Range * (TP z axis), CoM = face - q_L_B * ChaserPortPos_B */
    tpT[0] = Cfg->TargetPortPos_T[0];
    tpT[1] = Cfg->TargetPortPos_T[1];
    tpT[2] = Cfg->TargetPortPos_T[2];
    QRotD(qTp, z, tpz_T);
    QRotD(qT_d, tpz_T, tpz_L);
    QRotD(qT_d, tpT, tp_L);
    for (i = 0; i < 3; i++)
        face_L[i] = tp_L[i] + Range_m * tpz_L[i];
    {
        double pb[3] = {Cfg->ChaserPortPos_B[0], Cfg->ChaserPortPos_B[1], Cfg->ChaserPortPos_B[2]};
        QRotD(qL_Bal, pb, portB_L);
    }
    for (i = 0; i < 3; i++)
    {
        cm[i]          = face_L[i] - portB_L[i];
        Sc->CmPos_L[i] = (float)cm[i];
    }

    /* Held attitude: aligned, plus a small known offset (about 0.6 deg) */
    rvB[0] = 0.006;
    rvB[1] = -0.004;
    rvB[2] = 0.008;
    QuatFromRotVec(rvB, qDelta);
    QMulD(qL_Bal, qDelta, qB);
    ToF4(qB, Sc->Q_L_B);
}

void NAV_UT_MakeFrame(const NAV_UT_Scenario_t *Sc, const NAV_CfgTbl_t *Cfg, double t, SIMLINK_SimState_t *In,
                      NAV_UT_Truth_t *Tr)
{
    SIMLINK_SimState_t S;
    NAV_UT_Truth_t     T;
    double r0 = Sc->OrbitRadius_m, v0 = sqrt(MU_EARTH / r0), n = v0 / r0;
    double th = Sc->Theta0_rad + n * t, ci = cos(Sc->Incl_rad), si = sin(Sc->Incl_rad);
    double cr = cos(Sc->Raan_rad), sr = sin(Sc->Raan_rad);
    double rp[3] = {r0 * cos(th), r0 * sin(th) * ci, r0 * sin(th) * si};
    double vp[3] = {-v0 * sin(th), v0 * cos(th) * ci, v0 * cos(th) * si};
    double r[3]  = {cr * rp[0] - sr * rp[1], sr * rp[0] + cr * rp[1], rp[2]};
    double v[3]  = {cr * vp[0] - sr * vp[1], sr * vp[0] + cr * vp[1], vp[2]};
    double h[3], xL[3], yL[3], zL[3], qIL[4], qLT[4], qLB[4], qIT[4], qIB[4], qTmp[4];
    double cmL[3], cmI[3], hat[3], wI[3], gI[3], vrelI[3];
    double tpT[3], tpL[3], pL[3], pB[3], pS[3], rng, qRps[4], qRpsC[4];
    double wL[3] = {0.0, -n, 0.0}, wB[3], aL[3], dvL[3], dvB[3];
    double qTP[4], qIS[4], qITP[4], qSTP[4], qIScj[4], qBd[4];
    double portB[3], portL[3], posL[3], qLD[4], qDL[4], posD[3];
    double qCp[4], qLBdes[4], qErr[4], qLBc[4], rvErr[3];
    int    i, k;

    memset(&S, 0, sizeof(S));
    memset(&T, 0, sizeof(T));

    /* LVLH from the ISS state: Z nadir, Y negative orbit normal, X = Y x Z */
    CrossD3(r, v, h);
    Unit3(h, hat);
    for (i = 0; i < 3; i++)
    {
        zL[i] = -r[i] / r0;
        yL[i] = -hat[i];
    }
    CrossD3(yL, zL, xL);
    ColsToQuat(xL, yL, zL, qIL);
    ToD4(Sc->Q_L_T, qLT);
    ToD4(Sc->Q_L_B, qLB);
    QMulD(qIL, qLT, qIT);
    QMulD(qIL, qLB, qIB);

    /* Sensor readings */
    S.CycleDt_s   = Sc->CycleDt_s;
    S.SensorValid = Sc->SensorValid;

    /* IMU: gyro = inertial rate of a body held in LVLH; delta-v holds the CoM static in LVLH */
    {
        double qLBcj[4];
        QConjD(qLB, qLBcj);
        QRotD(qLBcj, wL, wB);
        for (i = 0; i < 3; i++)
            S.GyroRate_B[i] = (float)(wB[i] + Sc->GyroBias_rads[i]);
        for (i = 0; i < 3; i++)
            cmL[i] = Sc->CmPos_L[i];
        aL[0] = 0.0;
        aL[1] = -n * n * cmL[1];
        aL[2] = 3.0 * n * n * cmL[2];
        for (i = 0; i < 3; i++)
            dvL[i] = -aL[i] * (double)Sc->CycleDt_s;
        QRotD(qLBcj, dvL, dvB);
        for (i = 0; i < 3; i++)
            S.DeltaV_B[i] = (float)dvB[i];
    }

    /* Star tracker */
    for (i = 0; i < 4; i++)
        S.StQuat[i] = (float)qIB[i];

    /* LIDAR: the target port reflector, seen from the sensor */
    ToD4(Cfg->RpsQuat_B, qRps);
    QConjD(qRps, qRpsC);
    tpT[0] = Cfg->TargetPortPos_T[0];
    tpT[1] = Cfg->TargetPortPos_T[1];
    tpT[2] = Cfg->TargetPortPos_T[2];
    QRotD(qLT, tpT, tpL);
    for (i = 0; i < 3; i++)
        pL[i] = tpL[i] - cmL[i]; /* reflector relative to the CoM, LVLH */
    {
        double qLBcj[4], tmp[3];
        QConjD(qLB, qLBcj);
        QRotD(qLBcj, pL, pB);
        for (i = 0; i < 3; i++)
            tmp[i] = pB[i] - Cfg->RpsPos_B[i];
        QRotD(qRpsC, tmp, pS);
    }
    rng        = sqrt(pS[0] * pS[0] + pS[1] * pS[1] + pS[2] * pS[2]);
    S.RpsRange_m = (float)rng;
    S.RpsAz_rad  = (float)atan2(pS[0], pS[2]);
    S.RpsEl_rad  = (float)asin(pS[1] / rng);

    /* LIDAR pose: q_S_TP = conj(q_I_S) (x) q_I_TP */
    ToD4(Cfg->TargetPortQuat_T, qTP);
    QMulD(qIT, qTP, qITP);
    QMulD(qIB, qRps, qIS);
    QConjD(qIS, qIScj);
    QMulD(qIScj, qITP, qSTP);
    for (i = 0; i < 4; i++)
        S.RpsQuat[i] = (float)qSTP[i];

    /* Docking camera: directions to the table's features on the port */
    {
        double qCam[4], qCamC[4], qLBcj[4], camB[3], fT[3], fL[3], tmp[3];

        ToD4(Cfg->CamQuat_B, qCam);
        QConjD(qCam, qCamC);
        QConjD(qLB, qLBcj);
        for (k = 0; k < (int)Cfg->CamNumFeatures; k++)
        {
            double f[3] = {Cfg->CamFeature_TP[k][0], Cfg->CamFeature_TP[k][1], Cfg->CamFeature_TP[k][2]};
            QRotD(qTP, f, fT);
            for (i = 0; i < 3; i++)
                fT[i] += tpT[i];
            QRotD(qLT, fT, fL);
            for (i = 0; i < 3; i++)
                tmp[i] = fL[i] - cmL[i];
            QRotD(qLBcj, tmp, camB);
            for (i = 0; i < 3; i++)
                camB[i] -= Cfg->CamPos_B[i];
            QRotD(qCamC, camB, pS);
            if (pS[2] > 0.0 && sqrt(pS[0] * pS[0] + pS[1] * pS[1]) < 0.4663 * pS[2]) /* 25 deg */
            {
                S.CamXY[k][0] = (float)(pS[0] / pS[2]);
                S.CamXY[k][1] = (float)(pS[1] / pS[2]);
                S.CamMask |= 1u << k;
            }
        }
    }

    /* GPS: the chaser's own state in J2000 */
    QRotD(qIL, cmL, cmI);
    for (i = 0; i < 3; i++)
        gI[i] = r[i] + cmI[i];
    for (i = 0; i < 3; i++)
        wI[i] = n * hat[i];
    CrossD3(wI, cmI, vrelI);
    S.GpsTime_s = t;
    S.IssTime_s = t;
    for (i = 0; i < 3; i++)
    {
        S.GpsPos_I[i] = gI[i];
        S.GpsVel_I[i] = v[i] + vrelI[i];
        S.IssPos_I[i] = r[i];
        S.IssVel_I[i] = v[i];
    }
    for (i = 0; i < 4; i++)
        S.IssQuat[i] = (float)qIT[i];

    /* Truth outputs */
    T.MeanMotion_rads = n;
    for (i = 0; i < 3; i++)
    {
        T.IssPos_I[i] = r[i];
        T.IssVel_I[i] = v[i];
        T.CmPos_L[i]  = (float)cmL[i];
        T.CmVel_L[i]  = 0.0f;
    }
    ToF4(qIL, T.Q_I_L);
    ToF4(qLB, T.Q_L_B);

    /* q_L_D, the docking attitude q_L_Bdes = q_L_D (x) conj(q_B_CP), and the attitude error */
    QMulD(qLT, qTP, qTmp);
    ToD4(Cfg->DockedQuat_TP, qBd);
    QMulD(qTmp, qBd, qLD);
    ToF4(qLD, T.DockFrameQuat_L);
    ToD4(Cfg->ChaserPortQuat_B, qCp);
    QConjD(qCp, qCp);
    QMulD(qLD, qCp, qLBdes);
    QConjD(qLB, qLBc);
    QMulD(qLBc, qLBdes, qErr);
    RotVecFromQuat(qErr, rvErr);
    for (i = 0; i < 3; i++)
        T.AttErr_B[i] = (float)rvErr[i];

    /* Port position in the docking frame: (chaser port - target port), D axes */
    for (i = 0; i < 3; i++)
        portB[i] = Cfg->ChaserPortPos_B[i];
    QRotD(qLB, portB, portL);
    for (i = 0; i < 3; i++)
        posL[i] = cmL[i] + portL[i] - tpL[i];
    QConjD(qLD, qDL);
    QRotD(qDL, posL, posD);
    for (i = 0; i < 3; i++)
        T.PortPos_D[i] = (float)posD[i];
    /* zero velocity relative to LVLH, body fixed in LVLH: the port point has no velocity in L */
    T.Range_m         = (float)sqrt(posD[0] * posD[0] + posD[1] * posD[1] + posD[2] * posD[2]);
    T.LateralOffset_m = (float)sqrt(posD[0] * posD[0] + posD[1] * posD[1]);
    T.ClosingSpeed_ms = 0.0f;

    if (In != NULL)
        *In = S;
    if (Tr != NULL)
        *Tr = T;
}
