/* SPDX-License-Identifier: Apache-2.0 */
/*
** NAV estimation core — see nav_filter.h for the algorithm overview.
**
** All frames are right-handed (SimLink v6). Quaternions use the Hamilton
** product and rotate vectors with q v q*.
**   I  J2000 inertial (star tracker, GPS, ISS broadcast)
**   L  LVLH, NASA convention, from the ISS state vector: +X ~velocity (V-bar),
**      +Y negative orbit normal, +Z nadir (R-bar down); origin the ISS CoM
**   B  chaser body, T ISS structural, S LIDAR sensor, TP target port, D docking
**
** Attitude error convention (MEKF): the true attitude is q̂ ⊗ δq(δθ), δθ a small
** rotation in body axes. With the bias-corrected rate ω, δθ' = -ω×δθ - δb.
**
** The filters run in double precision: position variances span ~1e-6 m²
** (LIDAR at close range) to ~1e2 m² (after a long LIDAR outage).
*/
#include <math.h>
#include <string.h>

#include "nav_filter.h"
#include "rpod_math.h" /* RPOD_Cross3f, RPOD_QuatConjf, RPOD_QuatRotatef */

/* ======================================================================= */
/* Small vector / quaternion helpers (the ones GNC also needs are in        */
/* rpod_math.h)                                                             */
/* ======================================================================= */

static float Norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static bool Finite(const float *v, int n)
{
    int i;
    for (i = 0; i < n; i++)
    {
        if (!isfinite(v[i]))
            return false;
    }
    return true;
}

void NAV_QuatMul(const float a[4], const float b[4], float out[4])
{
    float x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    float y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    float z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    float w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    out[0]  = x;
    out[1]  = y;
    out[2]  = z;
    out[3]  = w;
}

bool NAV_QuatNormalize(float q[4], float tolerance)
{
    float n;

    if (!Finite(q, 4))
        return false;
    n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (fabsf(n - 1.0f) > tolerance)
        return false;
    q[0] /= n;
    q[1] /= n;
    q[2] /= n;
    q[3] /= n;
    return true;
}

/* Rotation vector (rad) of a unit quaternion, shortest way round */
static void QuatToRotVec(const float q[4], float rv[3])
{
    float s   = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    float sgn = (q[3] < 0.0f) ? -1.0f : 1.0f;
    float k;

    if (s < 1e-9f)
    {
        k = 2.0f * sgn;
    }
    else
    {
        k = 2.0f * atan2f(s, fabsf(q[3])) / s * sgn;
    }
    rv[0] = k * q[0];
    rv[1] = k * q[1];
    rv[2] = k * q[2];
}

/* q ← q ⊗ δq(θ), θ a rotation vector in the frame q rotates from (body) */
static void QuatApplyRotVec(float q[4], double tx, double ty, double tz)
{
    double th = sqrt(tx * tx + ty * ty + tz * tz);
    float  dq[4];

    if (th < 1e-12)
        return;
    {
        double s = sin(0.5 * th) / th;
        dq[0]    = (float)(tx * s);
        dq[1]    = (float)(ty * s);
        dq[2]    = (float)(tz * s);
        dq[3]    = (float)cos(0.5 * th);
    }
    NAV_QuatMul(q, dq, q);
    (void)NAV_QuatNormalize(q, 0.5f);
}

/* Rotation matrix of q (columns = rotated basis vectors), row-major 3×3 */
static void QuatToDcm(const float q[4], double m[9])
{
    static const float E[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    float              c[3];
    int                i, j;

    for (j = 0; j < 3; j++)
    {
        RPOD_QuatRotatef(q, E[j], c);
        for (i = 0; i < 3; i++)
            m[i * 3 + j] = c[i];
    }
}

/* Quaternion q_A_B from a row-major DCM whose columns are B's axes in A */
static void DcmToQuat(const double m[9], float q[4])
{
    double tr = m[0] + m[4] + m[8];
    double x, y, z, w, s;

    if (tr > 0.0)
    {
        s = sqrt(tr + 1.0) * 2.0;
        w = 0.25 * s;
        x = (m[7] - m[5]) / s;
        y = (m[2] - m[6]) / s;
        z = (m[3] - m[1]) / s;
    }
    else if (m[0] > m[4] && m[0] > m[8])
    {
        s = sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        w = (m[7] - m[5]) / s;
        x = 0.25 * s;
        y = (m[1] + m[3]) / s;
        z = (m[2] + m[6]) / s;
    }
    else if (m[4] > m[8])
    {
        s = sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        w = (m[2] - m[6]) / s;
        x = (m[1] + m[3]) / s;
        y = 0.25 * s;
        z = (m[5] + m[7]) / s;
    }
    else
    {
        s = sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        w = (m[3] - m[1]) / s;
        x = (m[2] + m[6]) / s;
        y = (m[5] + m[7]) / s;
        z = 0.25 * s;
    }
    if (w < 0.0)
    {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    q[0] = (float)x;
    q[1] = (float)y;
    q[2] = (float)z;
    q[3] = (float)w;
}

static void CrossD(const double a[3], const double b[3], double out[3])
{
    double x = a[1] * b[2] - a[2] * b[1];
    double y = a[2] * b[0] - a[0] * b[2];
    double z = a[0] * b[1] - a[1] * b[0];
    out[0]   = x;
    out[1]   = y;
    out[2]   = z;
}

static double NormD(const double v[3])
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

/*
** LVLH from an inertial position / velocity:
**   Z = -r̂ (nadir), Y = -ĥ (negative orbit normal), X = Y × Z (≈ velocity)
** q_I_L (columns of the DCM are the LVLH axes in J2000), and the LVLH angular
** velocity w.r.t. inertial, ω = h / r² (exact for the instantaneous orbit plane).
*/
static bool LvlhFromState(const double r[3], const double v[3], float q_I_L[4], double w_LI_I[3])
{
    double h[3], x[3], y[3], z[3], m[9], rn, hn, r2;
    int    i;

    CrossD(r, v, h);
    rn = NormD(r);
    hn = NormD(h);
    if (!(rn > 1.0e5) || !(hn > 0.0) || !isfinite(rn) || !isfinite(hn))
        return false;
    for (i = 0; i < 3; i++)
    {
        z[i] = -r[i] / rn;
        y[i] = -h[i] / hn;
    }
    CrossD(y, z, x);
    for (i = 0; i < 3; i++)
    {
        m[i * 3 + 0] = x[i];
        m[i * 3 + 1] = y[i];
        m[i * 3 + 2] = z[i];
    }
    DcmToQuat(m, q_I_L);
    r2 = rn * rn;
    for (i = 0; i < 3; i++)
        w_LI_I[i] = h[i] / r2;
    return true;
}

/* Two-body (point-mass Earth) leapfrog over t seconds, steps of at most 1 s.
** Good to centimetres over the tens of seconds a broadcast is ever held. */
#define NAV_EARTH_MU 3.986004418e14 /* m³/s² */
static void TwoBodyPropagate(double r[3], double v[3], double t)
{
    int    steps = (int)ceil(t / 1.0);
    double h, a[3], rn3;
    int    k, i;

    if (steps < 1)
        return;
    h = t / steps;
    for (k = 0; k < steps; k++)
    {
        rn3 = pow(NormD(r), 3.0);
        for (i = 0; i < 3; i++)
            a[i] = -NAV_EARTH_MU * r[i] / rn3;
        for (i = 0; i < 3; i++)
        {
            v[i] += 0.5 * h * a[i];
            r[i] += h * v[i];
        }
        rn3 = pow(NormD(r), 3.0);
        for (i = 0; i < 3; i++)
            v[i] += 0.5 * h * (-NAV_EARTH_MU * r[i] / rn3);
    }
}

/* ======================================================================= */
/* Matrix helpers — row-major flat arrays, n <= NAV_NX                      */
/* ======================================================================= */

/* C(n×m) = A(n×k) · B(k×m); C must not alias A or B */
static void MatMul(const double *A, const double *B, double *C, int n, int k, int m)
{
    int i, j, l;
    for (i = 0; i < n; i++)
        for (j = 0; j < m; j++)
        {
            double s = 0.0;
            for (l = 0; l < k; l++)
                s += A[i * k + l] * B[l * m + j];
            C[i * m + j] = s;
        }
}

/* C(n×m) = A(n×k) · B(m×k)ᵀ; C must not alias A or B */
static void MatMulT(const double *A, const double *B, double *C, int n, int k, int m)
{
    int i, j, l;
    for (i = 0; i < n; i++)
        for (j = 0; j < m; j++)
        {
            double s = 0.0;
            for (l = 0; l < k; l++)
                s += A[i * k + l] * B[j * k + l];
            C[i * m + j] = s;
        }
}

/* P ← Φ P Φᵀ (n×n) */
static void CovPropagate(double *P, const double *Phi, int n)
{
    double T[NAV_NX * NAV_NX];
    MatMul(Phi, P, T, n, n, n);
    MatMulT(T, Phi, P, n, n, n);
}

static bool Inverse3(const double *m, double *inv)
{
    double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
                 m[2] * (m[3] * m[7] - m[4] * m[6]);

    if (!(fabs(det) > 1e-300) || !isfinite(det))
        return false;

    inv[0] = (m[4] * m[8] - m[5] * m[7]) / det;
    inv[1] = (m[2] * m[7] - m[1] * m[8]) / det;
    inv[2] = (m[1] * m[5] - m[2] * m[4]) / det;
    inv[3] = (m[5] * m[6] - m[3] * m[8]) / det;
    inv[4] = (m[0] * m[8] - m[2] * m[6]) / det;
    inv[5] = (m[2] * m[3] - m[0] * m[5]) / det;
    inv[6] = (m[3] * m[7] - m[4] * m[6]) / det;
    inv[7] = (m[1] * m[6] - m[0] * m[7]) / det;
    inv[8] = (m[0] * m[4] - m[1] * m[3]) / det;
    return true;
}

/*
** Kalman update for a 3-vector measurement of the first three states, plus,
** when M is given, of M times states 6..8 (H = [I 0 M]; M NULL: H = [I 0]),
** Joseph form. x is the state (translation) or the error state
** (attitude) the correction K·y is added to. Returns false and leaves x, P
** untouched if the innovation fails the chi-square gate.
*/
static bool KalmanUpdate3(int n, double *x, double *P, const double y[3], const double Rm[9], const double *M,
                          double gate, double *mahal)
{
    double S[9], Si[9], K[NAV_NX * 3], IKH[NAV_NX * NAV_NX], T[NAV_NX * NAV_NX], Pn[NAV_NX * NAV_NX];
    double KR[NAV_NX * 3], PHt[NAV_NX * 3], d2 = 0.0;
    int    i, j, k;

    for (i = 0; i < n; i++)
        for (j = 0; j < 3; j++)
        {
            PHt[i * 3 + j] = P[i * n + j];
            for (k = 0; M != NULL && k < 3; k++)
                PHt[i * 3 + j] += P[i * n + 6 + k] * M[j * 3 + k];
        }
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
        {
            S[i * 3 + j] = PHt[i * 3 + j] + Rm[i * 3 + j];
            for (k = 0; M != NULL && k < 3; k++)
                S[i * 3 + j] += M[i * 3 + k] * PHt[(6 + k) * 3 + j];
        }
    if (!Inverse3(S, Si))
    {
        *mahal = INFINITY;
        return false;
    }
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
            d2 += y[i] * Si[i * 3 + j] * y[j];
    if (!isfinite(d2))
    {
        *mahal = INFINITY; /* a non-finite innovation never passes the gate */
        return false;
    }
    *mahal = sqrt(d2 > 0.0 ? d2 : 0.0);
    if (!(*mahal <= gate))
        return false;

    /* K = P Hᵀ S⁻¹ */
    for (i = 0; i < n; i++)
        for (j = 0; j < 3; j++)
            K[i * 3 + j] = PHt[i * 3 + 0] * Si[0 * 3 + j] + PHt[i * 3 + 1] * Si[1 * 3 + j] + PHt[i * 3 + 2] * Si[2 * 3 + j];
    for (i = 0; i < n; i++)
        x[i] += K[i * 3 + 0] * y[0] + K[i * 3 + 1] * y[1] + K[i * 3 + 2] * y[2];

    /* P = (I - KH) P (I - KH)ᵀ + K R Kᵀ */
    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
        {
            IKH[i * n + j] = (i == j ? 1.0 : 0.0) - (j < 3 ? K[i * 3 + j] : 0.0);
            for (k = 0; M != NULL && j >= 6 && k < 3; k++)
                IKH[i * n + j] -= K[i * 3 + k] * M[k * 3 + j - 6];
        }
    MatMul(IKH, P, T, n, n, n);
    MatMulT(T, IKH, Pn, n, n, n);
    MatMul(K, Rm, KR, n, 3, 3);
    MatMulT(KR, K, T, n, 3, n);
    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            P[i * n + j] = 0.5 * ((Pn[i * n + j] + T[i * n + j]) + (Pn[j * n + i] + T[j * n + i]));
    return true;
}

static bool AllFinite(const double *v, int n)
{
    int i;
    for (i = 0; i < n; i++)
        if (!isfinite(v[i]))
            return false;
    return true;
}

static double MaxDiagSigma(const double *P, int n, int first, int count)
{
    double m = 0.0;
    int    i;
    for (i = first; i < first + count; i++)
        if (P[i * n + i] > m)
            m = P[i * n + i];
    return sqrt(m);
}

/* ======================================================================= */
/* Configuration check                                                      */
/* ======================================================================= */

static bool UnitQuat(const float q[4])
{
    float n2;
    if (!Finite(q, 4))
        return false;
    n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return fabsf(n2 - 1.0f) < 2e-3f;
}

const char *NAV_CheckConfig(const NAV_CfgTbl_t *Cfg)
{
    if (!UnitQuat(Cfg->ChaserPortQuat_B) || !UnitQuat(Cfg->RpsQuat_B) || !UnitQuat(Cfg->TargetPortQuat_T) ||
        !UnitQuat(Cfg->DockedQuat_TP))
        return "a geometry quaternion is not unit length";
    if (!Finite(Cfg->ChaserPortPos_B, 3) || !Finite(Cfg->RpsPos_B, 3) || !Finite(Cfg->TargetPortPos_T, 3))
        return "a geometry position is not finite";
    if (!(Cfg->IssLinkMaxAge_s > 0.0f && Cfg->IssLinkMaxAge_s <= 600.0f))
        return "IssLinkMaxAge_s outside (0, 600]";
    if (!(Cfg->RelGpsSigma_m > 0.0f))
        return "RelGpsSigma_m is not positive";
    if (!(Cfg->RelGpsTau_s > 0.0f && Cfg->RelGpsTau_s <= 1.0e5f))
        return "RelGpsTau_s outside (0, 1e5]";
    if (!(Cfg->PreciseFixMaxAge_s > 0.0f && Cfg->PreciseFixMaxAge_s <= 600.0f))
        return "PreciseFixMaxAge_s outside (0, 600]";
    if (!(Cfg->IssAttNoise_rad >= 0.0f))
        return "IssAttNoise_rad is negative";
    if (!(Cfg->RpsRangeSigma_m > 0.0f) || !(Cfg->RpsRangeSigmaFrac >= 0.0f) || !(Cfg->RpsAngleSigma_rad > 0.0f) ||
        !(Cfg->AttSigma_rad > 0.0f) || !(Cfg->RpsPoseSigma_rad > 0.0f))
        return "a measurement sigma is not positive";
    if (!(Cfg->AccelNoise_mss >= 0.0f) || !(Cfg->DeltaVNoise_ms >= 0.0f) ||
        !(Cfg->AccelNoise_mss > 0.0f || Cfg->DeltaVNoise_ms > 0.0f) || !(Cfg->GyroNoise_rads > 0.0f) ||
        !(Cfg->AccelBiasWalk_mss >= 0.0f) || !(Cfg->GyroBiasWalk_rads >= 0.0f))
        return "process noise must be positive";
    if (!(Cfg->InitVelSigma_ms > 0.0f) || !(Cfg->InitAccelBiasSigma_mss > 0.0f) ||
        !(Cfg->InitGyroBiasSigma_rads > 0.0f))
        return "an initial sigma is not positive";
    if (!(Cfg->GateSigma > 0.0f) || Cfg->MaxConsecRejects < 1)
        return "GateSigma or MaxConsecRejects not positive";
    if (!(Cfg->MaxPosSigma_m > 0.0f) || !(Cfg->MaxVelSigma_ms > 0.0f) || !(Cfg->MaxAttSigma_rad > 0.0f))
        return "a validity sigma limit is not positive";
    if (!(Cfg->QuatNormTol > 0.0f && Cfg->QuatNormTol <= 0.1f))
        return "QuatNormTol outside (0, 0.1]";
    if (!(Cfg->IssAttErrSigma_rad >= 0.0f && Cfg->IssAttErrSigma_rad <= 0.1f) || !(Cfg->IssAttErrTau_s > 0.0f) ||
        !(Cfg->IssAttErrMax_rad >= 0.0f && Cfg->IssAttErrMax_rad <= 0.1f))
        return "the ISS attitude error model is out of range";
    if (!UnitQuat(Cfg->CamQuat_B) || !Finite(Cfg->CamPos_B, 3) || !Finite(&Cfg->CamFeature_TP[0][0], 3 * SIMLINK_CAM_FEATURES))
        return "the camera geometry is not usable";
    if (Cfg->CamNumFeatures > SIMLINK_CAM_FEATURES)
        return "CamNumFeatures is over the limit";
    if (!(Cfg->CamSigma > 0.0f && Cfg->CamSigma <= 0.1f) ||
        !(Cfg->CamBiasSigma_rad >= 0.0f && Cfg->CamBiasSigma_rad <= 0.1f))
        return "a camera sigma is out of range";
    if (!(Cfg->NoGyroRateSigma_rads > 0.0 && Cfg->NoGyroRateSigma_rads <= 1.0))
        return "NoGyroRateSigma_rads outside (0, 1]";
    return NULL;
}

/* ======================================================================= */
/* State resets                                                             */
/* ======================================================================= */

void NAV_ResetFilter(NAV_State_t *S)
{
    memset(&S->Filter, 0, sizeof(S->Filter));
}

void NAV_Reset(NAV_State_t *S)
{
    memset(S, 0, sizeof(*S));
}

/* ======================================================================= */
/* Attitude filter (MEKF)                                                   */
/* ======================================================================= */

/*
** Start (or restart, keepBias) from one attitude fix. The gyro and the ISS are
** the same ones after a restart, so their estimated errors are kept. M is given
** when the fix came through the ISS broadcast (the LIDAR pose): its error is
** then in the attitude too, δθ = -(M δc + noise).
*/
static void AttInit(NAV_AttFilter_t *A, const NAV_CfgTbl_t *Cfg, const float q[4], double sigma, const double *M,
                    bool keepBias)
{
    double b[3] = {0.0, 0.0, 0.0}, c[3] = {0.0, 0.0, 0.0};
    double sc   = Cfg->IssAttErrSigma_rad;
    double sb   = Cfg->InitGyroBiasSigma_rads;
    int    i, j;

    if (keepBias && A->Initialized)
    {
        memcpy(b, A->Bias, sizeof(b));
        memcpy(c, A->IssErr, sizeof(c));
    }
    memset(A->P, 0, sizeof(A->P));
    memcpy(A->Q, q, sizeof(A->Q));
    memcpy(A->Bias, b, sizeof(A->Bias));
    memcpy(A->IssErr, c, sizeof(A->IssErr));
    for (i = 0; i < 3; i++)
    {
        A->P[i][i]         = sigma * sigma + (M != NULL ? sc * sc : 0.0); /* M is a rotation */
        A->P[i + 3][i + 3] = sb * sb;
        A->P[i + 6][i + 6] = sc * sc;
        for (j = 0; M != NULL && j < 3; j++)
            A->P[i][j + 6] = A->P[j + 6][i] = -M[i * 3 + j] * sc * sc;
    }
    A->Initialized   = true;
    A->ConsecRejects = 0;
}

/*
** Propagate over dt with the bias-corrected gyro, trapezoidal between this
** cycle's and the previous cycle's sample. Error-state transition (first order):
**   Φ = [ I - [θ×]   -I·dt ]      θ = ω·dt
**       [ 0           I    ]
** and the ISS broadcast error decays on its own, δc' = δc·exp(-dt/τ), with the
** noise that keeps its steady-state sigma.
** Process noise: gyro noise on the angle, random walk on the bias. With no
** gyro the attitude is held and its uncertainty grows at NoGyroRateSigma_rads.
*/
static void AttPropagate(NAV_AttFilter_t *A, const NAV_CfgTbl_t *Cfg, double dt, bool imu, const float gyro[3])
{
    double Phi[NAV_NA * NAV_NA];
    double qa, qb = (double)Cfg->GyroBiasWalk_rads * Cfg->GyroBiasWalk_rads * dt;
    double phi_c = exp(-dt / Cfg->IssAttErrTau_s);
    double qc    = (double)Cfg->IssAttErrSigma_rad * Cfg->IssAttErrSigma_rad * (1.0 - phi_c * phi_c);
    int    i;

    memset(Phi, 0, sizeof(Phi));
    for (i = 0; i < NAV_NA; i++)
        Phi[i * NAV_NA + i] = (i < 6) ? 1.0 : phi_c;
    for (i = 0; i < 3; i++)
        A->IssErr[i] *= phi_c;

    if (imu)
    {
        double w[3], th[3];
        for (i = 0; i < 3; i++)
        {
            double g = A->HavePrevGyro ? 0.5 * ((double)A->PrevGyro[i] + gyro[i]) : gyro[i];
            w[i]     = g - A->Bias[i];
            th[i]    = w[i] * dt;
        }
        QuatApplyRotVec(A->Q, th[0], th[1], th[2]);

        /* I - [θ×] */
        Phi[0 * NAV_NA + 1] = th[2];
        Phi[0 * NAV_NA + 2] = -th[1];
        Phi[1 * NAV_NA + 0] = -th[2];
        Phi[1 * NAV_NA + 2] = th[0];
        Phi[2 * NAV_NA + 0] = th[1];
        Phi[2 * NAV_NA + 1] = -th[0];
        for (i = 0; i < 3; i++)
            Phi[i * NAV_NA + i + 3] = -dt;
        qa = (double)Cfg->GyroNoise_rads * Cfg->GyroNoise_rads * dt * dt;
    }
    else
    {
        qa = Cfg->NoGyroRateSigma_rads * Cfg->NoGyroRateSigma_rads * dt * dt;
    }

    CovPropagate(&A->P[0][0], Phi, NAV_NA);
    for (i = 0; i < 3; i++)
    {
        A->P[i][i] += qa;
        A->P[i + 3][i + 3] += qb;
        A->P[i + 6][i + 6] += qc;
    }
}

/* One attitude fix: star tracker (M NULL), or the LIDAR pose turned into a body
** attitude through the ISS broadcast (M: ISS structural axes -> body) */
static bool AttUpdate(NAV_AttFilter_t *A, const NAV_CfgTbl_t *Cfg, const float q_meas[4], double sigma,
                      const double *M, double *mahal)
{
    float  q_e[4], q_c[4], rv[3];
    double y[3], Rm[9], dx[NAV_NA];
    int    i;

    RPOD_QuatConjf(A->Q, q_c);
    NAV_QuatMul(q_c, q_meas, q_e);
    QuatToRotVec(q_e, rv);
    for (i = 0; i < 3; i++)
        y[i] = rv[i];
    memset(Rm, 0, sizeof(Rm));
    Rm[0] = Rm[4] = Rm[8] = sigma * sigma;
    memset(dx, 0, sizeof(dx));

    if (!KalmanUpdate3(NAV_NA, dx, &A->P[0][0], y, Rm, M, Cfg->GateSigma, mahal))
        return false;

    QuatApplyRotVec(A->Q, dx[0], dx[1], dx[2]);
    for (i = 0; i < 3; i++)
    {
        A->Bias[i] += dx[i + 3];
        A->IssErr[i] += dx[i + 6];
    }
    return true;
}

/* Hold the ISS attitude correction within its limit; true when it first gets there */
static bool IssErrLimit(NAV_AttFilter_t *A, const NAV_CfgTbl_t *Cfg)
{
    double mag = NormD(A->IssErr), max = Cfg->IssAttErrMax_rad;
    bool   was = A->IssErrLimited;
    int    i;

    if (mag > max)
    {
        for (i = 0; i < 3; i++)
            A->IssErr[i] *= max / mag;
        A->IssErrLimited = true;
    }
    else if (mag < 0.9 * max) /* hysteresis: one event per episode */
    {
        A->IssErrLimited = false;
    }
    return A->IssErrLimited && !was;
}

/* The ISS attitude in LVLH: the broadcast less its estimated error */
static void IssAttitude(const NAV_Iss_t *Iss, const NAV_AttFilter_t *A, float q_L_T[4])
{
    memcpy(q_L_T, Iss->Q_L_T, sizeof(Iss->Q_L_T));
    QuatApplyRotVec(q_L_T, -A->IssErr[0], -A->IssErr[1], -A->IssErr[2]);
}

/* ======================================================================= */
/* Translation filter                                                       */
/* ======================================================================= */

/*
** Propagate over dt: Clohessy-Wiltshire, x' = A x, in NASA LVLH axes
** (+X V-bar, +Y negative orbit normal, +Z nadir):
**   a_x =  2n v_z
**   a_y = -n² r_y
**   a_z =  3n² r_z - 2n v_x
** (the Hill equations with x_h = -z, y_h = x, z_h = -y). This is FSW's model;
** the real motion (JEOD) also has J2, drag, third bodies and nonlinear terms,
** which the process noise has to cover.
** Φ = exp(A dt) by its series to third order (n·dt ~ 2e-4 per cycle, so the
** truncation is far below float precision). The IMU's Δv over the cycle,
** less the estimated bias, is added as an impulse at mid-interval: it moves
** the position by Δv·dt/2. The bias state enters through that same path.
**
** Process noise: unmodelled acceleration (σ_a) and accelerometer noise (σ_dv)
** both enter like that mid-interval impulse, per axis
**   q = σ_a² dt² + σ_dv²,   Q = q [[dt²/4, dt/2], [dt/2, 1]]
** and the bias random-walks.
*/
static void FilterPropagate(NAV_Filter_t *F, const NAV_CfgTbl_t *Cfg, double dt, double n, const float *q_L_B,
                            const float *dv_B)
{
    double A[36], M2[36], M3[36], Phi[NAV_NX * NAV_NX], X[NAV_NX], dv_L[3] = {0.0, 0.0, 0.0};
    double q;
    int    i, j, k;

    memset(A, 0, sizeof(A));
    for (i = 0; i < 3; i++)
        A[i * 6 + i + 3] = dt;
    A[3 * 6 + 5] = 2.0 * n * dt;      /* a_x =  2n v_z         */
    A[4 * 6 + 1] = -n * n * dt;       /* a_y = -n² r_y         */
    A[5 * 6 + 2] = 3.0 * n * n * dt;  /* a_z =  3n² r_z ...    */
    A[5 * 6 + 3] = -2.0 * n * dt;     /*       ... - 2n v_x    */
    MatMul(A, A, M2, 6, 6, 6);
    MatMul(M2, A, M3, 6, 6, 6);

    memset(Phi, 0, sizeof(Phi));
    for (i = 0; i < 6; i++)
        for (j = 0; j < 6; j++)
            Phi[i * NAV_NX + j] = (i == j ? 1.0 : 0.0) + A[i * 6 + j] + M2[i * 6 + j] / 2.0 + M3[i * 6 + j] / 6.0;
    for (i = 6; i < NAV_NX; i++)
        Phi[i * NAV_NX + i] = 1.0;

    if (q_L_B != NULL && dv_B != NULL)
    {
        double R[9], dvc[3];
        QuatToDcm(q_L_B, R);
        for (i = 0; i < 3; i++)
            dvc[i] = dv_B[i] - F->X[6 + i] * dt;
        for (i = 0; i < 3; i++)
        {
            dv_L[i] = R[i * 3 + 0] * dvc[0] + R[i * 3 + 1] * dvc[1] + R[i * 3 + 2] * dvc[2];
            for (j = 0; j < 3; j++)
            {
                Phi[i * NAV_NX + 6 + j]       = -R[i * 3 + j] * dt * dt / 2.0;
                Phi[(i + 3) * NAV_NX + 6 + j] = -R[i * 3 + j] * dt;
            }
        }
    }

    /* State: the CW block with the measured impulse; the bias is constant */
    for (i = 0; i < 6; i++)
    {
        X[i] = 0.0;
        for (k = 0; k < 6; k++)
            X[i] += Phi[i * NAV_NX + k] * F->X[k];
    }
    for (i = 0; i < 3; i++)
    {
        X[i] += dv_L[i] * dt / 2.0;
        X[i + 3] += dv_L[i];
        X[i + 6] = F->X[i + 6];
    }
    memcpy(F->X, X, sizeof(X));

    CovPropagate(&F->P[0][0], Phi, NAV_NX);
    q = (double)Cfg->AccelNoise_mss * Cfg->AccelNoise_mss * dt * dt +
        (double)Cfg->DeltaVNoise_ms * Cfg->DeltaVNoise_ms;
    for (i = 0; i < 3; i++)
    {
        F->P[i][i] += q * dt * dt / 4.0;
        F->P[i][i + 3] += q * dt / 2.0;
        F->P[i + 3][i] += q * dt / 2.0;
        F->P[i + 3][i + 3] += q;
        F->P[i + 6][i + 6] += (double)Cfg->AccelBiasWalk_mss * Cfg->AccelBiasWalk_mss * dt;
    }
}

/*
** LIDAR fix -> chaser CoM position in LVLH, with its covariance.
**
**   p_S = range · (cos el sin az, sin el, cos el cos az)   reflector, sensor frame
**   p_B = RpsPos_B + q_B_S p_S                             reflector rel. CoM, body
**   z   = q_L_T TargetPortPos_T - q_L_B p_B                CoM rel. ISS CoM, LVLH
** (q_L_T from the ISS attitude broadcast)
**
** Noise: range σ_r = RangeSigma + Frac·range and angle σ_a on az and el,
** mapped to position through the Jacobian of p_S(range, az, el) — so the
** range noise lies along the actual line of sight, which is well off the
** boresight at close range or with the chaser rotated. Plus the attitude
** uncertainty swinging the whole lever arm |p_B|, and the ISS attitude
** broadcast jitter swinging |TargetPortPos_T| (both isotropic, slightly
** conservative).
*/
static void RpsFix(const NAV_CfgTbl_t *Cfg, const float q_L_B[4], const float q_L_T[4], double attSigma, float range,
                   float az, float el, double z[3], double Rm[9])
{
    float  p_S[3], p_B[3], p_L[3], tp_L[3], q_L_S[4];
    double M[9], J[9], G[9], D[3];
    double s_r = (double)Cfg->RpsRangeSigma_m + (double)Cfg->RpsRangeSigmaFrac * range;
    double s_a = Cfg->RpsAngleSigma_rad;
    double ce = cos(el), se = sin(el), ca = cos(az), sa = sin(az);
    double s_att;
    int    i, j, k;

    p_S[0] = range * cosf(el) * sinf(az);
    p_S[1] = range * sinf(el);
    p_S[2] = range * cosf(el) * cosf(az);
    RPOD_QuatRotatef(Cfg->RpsQuat_B, p_S, p_B);
    for (i = 0; i < 3; i++)
        p_B[i] += Cfg->RpsPos_B[i];
    RPOD_QuatRotatef(q_L_B, p_B, p_L);
    RPOD_QuatRotatef(q_L_T, Cfg->TargetPortPos_T, tp_L);
    for (i = 0; i < 3; i++)
        z[i] = (double)tp_L[i] - p_L[i];

    /* Jacobian columns ∂p_S/∂range, ∂p_S/∂az, ∂p_S/∂el (sensor frame) */
    J[0] = ce * sa;
    J[3] = se;
    J[6] = ce * ca;
    J[1] = range * ce * ca;
    J[4] = 0.0;
    J[7] = -range * ce * sa;
    J[2] = -range * se * sa;
    J[5] = range * ce;
    J[8] = -range * se * ca;

    NAV_QuatMul(q_L_B, Cfg->RpsQuat_B, q_L_S);
    QuatToDcm(q_L_S, M);
    MatMul(M, J, G, 3, 3, 3);
    D[0]  = s_r * s_r;
    D[1]  = s_a * s_a;
    D[2]  = s_a * s_a;
    s_att = hypot(attSigma * Norm3(p_B), (double)Cfg->IssAttNoise_rad * Norm3(Cfg->TargetPortPos_T));
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
        {
            Rm[i * 3 + j] = (i == j) ? s_att * s_att : 0.0;
            for (k = 0; k < 3; k++)
                Rm[i * 3 + j] += G[i * 3 + k] * D[k] * G[j * 3 + k];
        }
}

/*
** Docking camera -> chaser CoM position in LVLH, with its covariance.
**
** The attitudes are known, so each direction (u, v) = (x/z, y/z) to a known
** feature gives two linear equations in the CoM position r alone:
**   p_S = R_S_L (f_L - r) - R_S_B CamPos_B        the feature, camera frame
**   [1 0 -u] p_S = 0,  [0 1 -v] p_S = 0
** Solved by least squares, twice: the first pass finds how deep each feature
** lies, the second weights each equation by 1 / (depth · CamSigma). The normal
** matrix of that pass is the inverse of the noise covariance, so range
** precision falls with distance as the geometry says. Added to it, isotropic:
** the attitude uncertainty over the lever arm, as in RpsFix, and the camera's
** fixed errors over the distance.
**
** False if fewer than CAM_MIN_FEATURES are usable, one comes out behind the
** camera, or the position is not determined to better than CAM_MAX_SIGMA_M.
*/
#define CAM_MIN_FEATURES 3
#define CAM_MAX_SIGMA_M  1.0

static bool CamFix(const NAV_CfgTbl_t *Cfg, const float q_L_B[4], const float q_L_T[4], double attSigma,
                   const SIMLINK_SimState_t *In, double z[3], double Rm[9])
{
    float  q_L_S[4], q_L_TP[4], q[4], cam_S[3], tp_L[3];
    float  R[9]; /* rows: camera axes in LVLH */
    double f_S[SIMLINK_CAM_FEATURES][3], uv[SIMLINK_CAM_FEATURES][2], w[SIMLINK_CAM_FEATURES];
    double Nm[9], b[3], Cov[9], r_S[3] = {0.0, 0.0, 0.0}, s2, lever2 = 0.0, dist2 = 0.0;
    int    n = 0, i, j, k, pass;

    NAV_QuatMul(q_L_B, Cfg->CamQuat_B, q_L_S);
    NAV_QuatMul(q_L_T, Cfg->TargetPortQuat_T, q_L_TP);
    RPOD_QuatRotatef(q_L_T, Cfg->TargetPortPos_T, tp_L);
    RPOD_QuatConjf(Cfg->CamQuat_B, q);
    RPOD_QuatRotatef(q, Cfg->CamPos_B, cam_S);
    RPOD_QuatConjf(q_L_S, q);

    for (i = 0; i < (int)Cfg->CamNumFeatures; i++)
    {
        float f_L[3], f[3];

        if (!(In->CamMask & (1u << i)))
            continue;
        if (!Finite(In->CamXY[i], 2))
            return false;
        RPOD_QuatRotatef(q_L_TP, Cfg->CamFeature_TP[i], f_L);
        for (k = 0; k < 3; k++)
            f_L[k] += tp_L[k];
        RPOD_QuatRotatef(q, f_L, f);
        /* Work with r in camera axes: p_S = f_S - r_S, f_S including the camera's place */
        for (k = 0; k < 3; k++)
            f_S[n][k] = (double)f[k] - cam_S[k];
        uv[n][0] = In->CamXY[i][0];
        uv[n][1] = In->CamXY[i][1];
        w[n]     = 1.0;
        n++;
    }
    if (n < CAM_MIN_FEATURES)
        return false;

    for (pass = 0; pass < 2; pass++)
    {
        memset(Nm, 0, sizeof(Nm));
        memset(b, 0, sizeof(b));
        for (i = 0; i < n; i++)
        {
            for (k = 0; k < 2; k++)
            {
                const double a[3] = {k == 0 ? 1.0 : 0.0, k == 1 ? 1.0 : 0.0, -uv[i][k]};
                double       y    = a[0] * f_S[i][0] + a[1] * f_S[i][1] + a[2] * f_S[i][2];
                int          p, c;

                for (p = 0; p < 3; p++)
                {
                    b[p] += w[i] * a[p] * y;
                    for (c = 0; c < 3; c++)
                        Nm[p * 3 + c] += w[i] * a[p] * a[c];
                }
            }
        }
        if (!Inverse3(Nm, Cov))
            return false;
        for (k = 0; k < 3; k++)
            r_S[k] = Cov[k * 3 + 0] * b[0] + Cov[k * 3 + 1] * b[1] + Cov[k * 3 + 2] * b[2];
        for (i = 0; i < n; i++)
        {
            double depth = f_S[i][2] - r_S[2];
            if (!(depth > 0.0))
                return false;
            w[i] = 1.0 / ((depth * Cfg->CamSigma) * (depth * Cfg->CamSigma));
        }
    }

    /* Back to LVLH */
    for (k = 0; k < 3; k++)
    {
        float e[3] = {k == 0 ? 1.0f : 0.0f, k == 1 ? 1.0f : 0.0f, k == 2 ? 1.0f : 0.0f};
        RPOD_QuatRotatef(q_L_S, e, &R[k * 3]);
    }
    for (i = 0; i < 3; i++)
    {
        z[i] = R[0 + i] * r_S[0] + R[3 + i] * r_S[1] + R[6 + i] * r_S[2];
        lever2 += (z[i] - tp_L[i]) * (z[i] - tp_L[i]);
        dist2 += (f_S[0][i] - r_S[i]) * (f_S[0][i] - r_S[i]);
    }
    s2 = attSigma * attSigma * lever2 + (double)Cfg->CamBiasSigma_rad * Cfg->CamBiasSigma_rad * dist2 +
         pow((double)Cfg->IssAttNoise_rad * Norm3(Cfg->TargetPortPos_T), 2.0);
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++)
        {
            int c, p;
            Rm[i * 3 + j] = (i == j) ? s2 : 0.0;
            for (p = 0; p < 3; p++)
                for (c = 0; c < 3; c++)
                    Rm[i * 3 + j] += R[p * 3 + i] * Cov[p * 3 + c] * R[c * 3 + j];
        }
    return AllFinite(z, 3) && AllFinite(Rm, 9) && MaxDiagSigma(Rm, 3, 0, 3) <= CAM_MAX_SIGMA_M;
}

static void FilterInit(NAV_Filter_t *F, const NAV_CfgTbl_t *Cfg, const double z[3], const double Rm[9])
{
    double b[3] = {0.0, 0.0, 0.0};
    double sb   = Cfg->InitAccelBiasSigma_mss;
    int    i, j;

    if (F->Initialized) /* re-initialisation: the accelerometer is the same one */
        memcpy(b, &F->X[6], sizeof(b));
    memset(F, 0, sizeof(*F));
    for (i = 0; i < 3; i++)
    {
        F->X[i]     = z[i];
        F->X[i + 6] = b[i];
        for (j = 0; j < 3; j++)
            F->P[i][j] = Rm[i * 3 + j];
        F->P[i + 3][i + 3] = (double)Cfg->InitVelSigma_ms * Cfg->InitVelSigma_ms;
        F->P[i + 6][i + 6] = sb * sb;
    }
    F->FixAge_s    = HUGE_VAL; /* the caller clears it when z is a LIDAR or camera fix */
    F->Initialized = true;
}

/* ======================================================================= */
/* One navigation cycle                                                     */
/* ======================================================================= */

/*
** ISS proximity-link handling: hold the last broadcast and propagate it to now.
** Q_L_T is computed once per broadcast (the ISS holds a fixed attitude in LVLH,
** so q_L_T barely changes while q_I_T turns at orbit rate).
*/
static void IssUpdate(NAV_Iss_t *Iss, const NAV_CfgTbl_t *Cfg, const SIMLINK_SimState_t *In, double dt,
                      NAV_Output_t *Out)
{
    bool fresh = false;

    if (In->SensorValid & SIMLINK_SENSOR_ISS_LINK)
    {
        float  q_I_T[4], q_I_Lb[4], q_c[4];
        double w[3];
        bool   ok = isfinite(In->IssPos_I[0]) && isfinite(In->IssPos_I[1]) && isfinite(In->IssPos_I[2]) &&
                  isfinite(In->IssVel_I[0]) && isfinite(In->IssVel_I[1]) && isfinite(In->IssVel_I[2]);

        memcpy(q_I_T, In->IssQuat, sizeof(q_I_T));
        ok = ok && NAV_QuatNormalize(q_I_T, Cfg->QuatNormTol) && LvlhFromState(In->IssPos_I, In->IssVel_I, q_I_Lb, w);
        if (ok)
        {
            memcpy(Iss->Pos_I, In->IssPos_I, sizeof(Iss->Pos_I));
            memcpy(Iss->Vel_I, In->IssVel_I, sizeof(Iss->Vel_I));
            RPOD_QuatConjf(q_I_Lb, q_c);
            NAV_QuatMul(q_c, q_I_T, Iss->Q_L_T);
            Iss->Age_s = 0.0;
            Iss->Have  = true;
            fresh      = true;
        }
        else
        {
            Out->Events |= NAV_EVT_SENSOR_REJECT;
        }
    }
    if (Iss->Have && !fresh)
        Iss->Age_s += dt;

    Iss->Lvlh = false;
    if (Iss->Have && Iss->Age_s <= Cfg->IssLinkMaxAge_s)
    {
        memcpy(Iss->PosNow_I, Iss->Pos_I, sizeof(Iss->PosNow_I));
        memcpy(Iss->VelNow_I, Iss->Vel_I, sizeof(Iss->VelNow_I));
        TwoBodyPropagate(Iss->PosNow_I, Iss->VelNow_I, Iss->Age_s);
        Iss->Lvlh = LvlhFromState(Iss->PosNow_I, Iss->VelNow_I, Iss->Q_I_L, Iss->W_LI_I);
        Iss->MeanMotion = Iss->Lvlh ? NormD(Iss->W_LI_I) : 0.0;
    }
}

void NAV_Step(NAV_State_t *S, const NAV_CfgTbl_t *Cfg, const SIMLINK_SimState_t *In, NAV_Output_t *Out)
{
    NAV_AttFilter_t *A    = &S->Att;
    NAV_Filter_t    *F    = &S->Filter;
    NAV_Iss_t       *Iss  = &S->Iss;
    float            dt   = In->CycleDt_s;
    bool             imu  = false;
    bool             st   = false;
    bool             pose = false;
    bool             att  = false;
    bool             rpsUsedThisCycle = false;
    bool             camUsedThisCycle = false;
    float            gyro[3] = {0.0f, 0.0f, 0.0f};
    float            dv_B[3] = {0.0f, 0.0f, 0.0f};
    float            q_st[4], q_pose[4], q_L_B[4], q_L_T[4];
    double           attSigma = 0.0;
    double           M_B_T[9]; /* ISS structural -> body axes */
    int              i;

    memset(Out, 0, sizeof(*Out));

    /* --- 0. ISS link -> LVLH ---------------------------------------------- */
    IssUpdate(Iss, Cfg, In, dt, Out);
    if (Iss->Lvlh)
    {
        Out->Status |= NAV_STATUS_LVLH_VALID;
        Out->MeanMotion_rads = (float)Iss->MeanMotion;
        IssAttitude(Iss, A, q_L_T);
    }

    /* --- 1. Sensor sanity ----------------------------------------------- */
    if (In->SensorValid & SIMLINK_SENSOR_IMU)
    {
        if (Finite(In->GyroRate_B, 3) && Finite(In->DeltaV_B, 3))
        {
            imu = true;
            memcpy(gyro, In->GyroRate_B, sizeof(gyro));
            memcpy(dv_B, In->DeltaV_B, sizeof(dv_B));
            Out->Status |= NAV_STATUS_RATE_VALID | NAV_STATUS_DV_VALID;
        }
        else
        {
            Out->Events |= NAV_EVT_SENSOR_REJECT;
        }
    }
    if (In->SensorValid & SIMLINK_SENSOR_ST)
    {
        memcpy(q_st, In->StQuat, sizeof(q_st));
        st = NAV_QuatNormalize(q_st, Cfg->QuatNormTol);
        if (!st)
            Out->Events |= NAV_EVT_SENSOR_REJECT;
    }
    if ((In->SensorValid & SIMLINK_SENSOR_RPS_POSE) && Iss->Lvlh)
    {
        float q_S_TP[4];
        memcpy(q_S_TP, In->RpsQuat, sizeof(q_S_TP));
        if (NAV_QuatNormalize(q_S_TP, Cfg->QuatNormTol))
        {
            /* inertial body attitude implied by the pose:
            ** q_I_B = q_I_L ⊗ q_L_T ⊗ q_T_TP ⊗ q_TP_S ⊗ q_S_B */
            float q_I_TP[4], q_tmp[4], q_I_S[4];
            NAV_QuatMul(Iss->Q_I_L, q_L_T, q_tmp);
            NAV_QuatMul(q_tmp, Cfg->TargetPortQuat_T, q_I_TP);
            RPOD_QuatConjf(q_S_TP, q_tmp);
            NAV_QuatMul(q_I_TP, q_tmp, q_I_S);
            RPOD_QuatConjf(Cfg->RpsQuat_B, q_tmp);
            NAV_QuatMul(q_I_S, q_tmp, q_pose);
            /* and how an error of the ISS attitude turns it: M = R(q_B_T), from the
            ** same measurement, q_B_T = q_B_S ⊗ q_S_TP ⊗ q_TP_T */
            NAV_QuatMul(Cfg->RpsQuat_B, q_S_TP, q_I_S);
            RPOD_QuatConjf(Cfg->TargetPortQuat_T, q_tmp);
            NAV_QuatMul(q_I_S, q_tmp, q_I_TP);
            QuatToDcm(q_I_TP, M_B_T);
            pose = true;
        }
        else
        {
            Out->Events |= NAV_EVT_SENSOR_REJECT;
        }
    }

    /* --- 2. Attitude filter (inertial) ---------------------------------- */
    if (A->Initialized)
        AttPropagate(A, Cfg, dt, imu, gyro);

    if (st)
    {
        double mahal = 0.0;
        if (!A->Initialized)
        {
            AttInit(A, Cfg, q_st, Cfg->AttSigma_rad, NULL, false);
            Out->Events |= NAV_EVT_ATT_INIT;
            Out->Status |= NAV_STATUS_ST_USED;
        }
        else if (AttUpdate(A, Cfg, q_st, Cfg->AttSigma_rad, NULL, &mahal))
        {
            A->ConsecRejects = 0;
            Out->Status |= NAV_STATUS_ST_USED;
        }
        else
        {
            Out->Status |= NAV_STATUS_ATT_REJECTED;
            if (++A->ConsecRejects >= Cfg->MaxConsecRejects)
            {
                AttInit(A, Cfg, q_st, Cfg->AttSigma_rad, NULL, true);
                Out->Events |= NAV_EVT_ATT_REINIT;
                Out->Status |= NAV_STATUS_ST_USED;
            }
        }
        if (mahal > Out->AttInnovSigma)
            Out->AttInnovSigma = isfinite(mahal) ? (float)mahal : 1e30f;
    }
    if (pose)
    {
        double mahal = 0.0;
        if (!A->Initialized)
        {
            AttInit(A, Cfg, q_pose, Cfg->RpsPoseSigma_rad, M_B_T, false);
            Out->Events |= NAV_EVT_ATT_INIT;
            Out->Status |= NAV_STATUS_POSE_USED;
        }
        else if (AttUpdate(A, Cfg, q_pose, Cfg->RpsPoseSigma_rad, M_B_T, &mahal))
        {
            Out->Status |= NAV_STATUS_POSE_USED;
        }
        else
        {
            Out->Status |= NAV_STATUS_ATT_REJECTED;
        }
        if (mahal > Out->AttInnovSigma)
            Out->AttInnovSigma = isfinite(mahal) ? (float)mahal : 1e30f;
    }

    if (imu)
        memcpy(A->PrevGyro, gyro, sizeof(gyro));
    A->HavePrevGyro = imu;

    if (A->Initialized && (!Finite(A->Q, 4) || !AllFinite(A->Bias, 3) || !AllFinite(A->IssErr, 3) ||
                           !AllFinite(&A->P[0][0], NAV_NA * NAV_NA)))
    {
        memset(A, 0, sizeof(*A));
        Out->Events |= NAV_EVT_ATT_REINIT;
    }
    if (IssErrLimit(A, Cfg))
        Out->Events |= NAV_EVT_ISS_ATT_LIMIT;
    if (Iss->Lvlh)
        IssAttitude(Iss, A, q_L_T); /* with this cycle's estimate */
    if (A->Initialized)
    {
        attSigma = MaxDiagSigma(&A->P[0][0], NAV_NA, 0, 3);
        Out->AttSigma_rad = (float)attSigma;
        for (i = 0; i < 3; i++)
            Out->GyroBias_rads[i] = (float)A->Bias[i];
        /* Attitude in LVLH needs both the inertial attitude and LVLH. */
        att = (attSigma <= Cfg->MaxAttSigma_rad) && Iss->Lvlh;
    }
    if (att)
    {
        float q_L_I[4];
        RPOD_QuatConjf(Iss->Q_I_L, q_L_I);
        NAV_QuatMul(q_L_I, A->Q, q_L_B);
        Out->Status |= NAV_STATUS_ATT_VALID;
    }

    /* --- 3. Translation filter: propagate -------------------------------- */
    if (F->Initialized)
    {
        if (Iss->Lvlh)
            FilterPropagate(F, Cfg, dt, Iss->MeanMotion, att ? q_L_B : NULL, imu ? dv_B : NULL);
        else
            NAV_ResetFilter(S); /* without LVLH the relative state has no frame to live in */
    }

    /* --- 4. LIDAR update ------------------------------------------------- */
    if (In->SensorValid & SIMLINK_SENSOR_RPS)
    {
        bool ok = isfinite(In->RpsRange_m) && isfinite(In->RpsAz_rad) && isfinite(In->RpsEl_rad) &&
                  In->RpsRange_m > 0.0f;
        if (!ok)
        {
            Out->Events |= NAV_EVT_SENSOR_REJECT;
        }
        else if (att) /* the fix needs attitude to become an LVLH position */
        {
            double z[3], Rm[9], y[3], mahal = 0.0;

            Out->RpsAvailable = true;
            RpsFix(Cfg, q_L_B, q_L_T, attSigma, In->RpsRange_m, In->RpsAz_rad, In->RpsEl_rad, z, Rm);

            if (!F->Initialized)
            {
                FilterInit(F, Cfg, z, Rm);
                Out->Events |= NAV_EVT_FILTER_INIT;
                Out->Status |= NAV_STATUS_RPS_USED;
                rpsUsedThisCycle = true;
            }
            else
            {
                for (i = 0; i < 3; i++)
                    y[i] = z[i] - F->X[i];
                if (KalmanUpdate3(NAV_NX, F->X, &F->P[0][0], y, Rm, NULL, Cfg->GateSigma, &mahal))
                {
                    F->ConsecRejects = 0;
                    Out->Status |= NAV_STATUS_RPS_USED;
                    rpsUsedThisCycle = true;
                }
                else
                {
                    Out->Status |= NAV_STATUS_RPS_REJECTED;
                    if (++F->ConsecRejects >= Cfg->MaxConsecRejects)
                    {
                        /* The filter and the sensor disagree persistently: trust the
                        ** sensor (scenario reset, missed thrust, a bad propagation). */
                        FilterInit(F, Cfg, z, Rm);
                        Out->Events |= NAV_EVT_FILTER_REINIT;
                        Out->Status |= NAV_STATUS_RPS_USED;
                        rpsUsedThisCycle = true;
                    }
                }
            }
            Out->InnovSigma = isfinite(mahal) ? (float)mahal : 1e30f;
        }
    }

    /* --- 4a. Docking camera, only when no LIDAR fix was used this cycle ------- */
    if (!rpsUsedThisCycle && att && (In->SensorValid & SIMLINK_SENSOR_CAM))
    {
        double z[3], Rm[9], y[3], mahal = 0.0;

        if (!CamFix(Cfg, q_L_B, q_L_T, attSigma, In, z, Rm))
        {
            /* too few features in view, or malformed: no fix */
        }
        else if (!F->Initialized)
        {
            FilterInit(F, Cfg, z, Rm);
            Out->Events |= NAV_EVT_FILTER_INIT;
            Out->Status |= NAV_STATUS_CAM_USED;
            camUsedThisCycle = true;
        }
        else
        {
            for (i = 0; i < 3; i++)
                y[i] = z[i] - F->X[i];
            if (KalmanUpdate3(NAV_NX, F->X, &F->P[0][0], y, Rm, NULL, Cfg->GateSigma, &mahal))
            {
                F->ConsecCamRejects = 0;
                Out->Status |= NAV_STATUS_CAM_USED;
                camUsedThisCycle = true;
            }
            else
            {
                Out->Status |= NAV_STATUS_CAM_REJECTED;
                /* As for the LIDAR, but not against it: while the LIDAR still
                ** reports, which of the two is wrong is not for NAV to say */
                if (++F->ConsecCamRejects >= Cfg->MaxConsecRejects && !Out->RpsAvailable)
                {
                    FilterInit(F, Cfg, z, Rm);
                    Out->Events |= NAV_EVT_FILTER_REINIT;
                    Out->Status |= NAV_STATUS_CAM_USED;
                    Out->InnovSigma = isfinite(mahal) ? (float)mahal : 1e30f;
                    camUsedThisCycle = true;
                }
            }
        }
    }

    /* --- 4b. Relative GPS, only without a LIDAR or camera fix this cycle ------ */
    const bool gps   = (In->SensorValid & SIMLINK_SENSOR_GPS) != 0;
    const bool gpsOk = gps && isfinite(In->GpsPos_I[0]) && isfinite(In->GpsPos_I[1]) && isfinite(In->GpsPos_I[2]);
    if (gps && !gpsOk)
        Out->Events |= NAV_EVT_SENSOR_REJECT; /* malformed, like every other sensor */
    if (!rpsUsedThisCycle && !camUsedThisCycle && Iss->Lvlh && gpsOk)
    {
        double dr_I[3], z[3], Rm[9], y[3], mahal = 0.0;
        float  dr_If[3], dr_Lf[3], q_L_I[4];

        for (i = 0; i < 3; i++)
            dr_I[i] = In->GpsPos_I[i] - Iss->PosNow_I[i];
        for (i = 0; i < 3; i++)
            dr_If[i] = (float)dr_I[i];
        RPOD_QuatConjf(Iss->Q_I_L, q_L_I);
        RPOD_QuatRotatef(q_L_I, dr_If, dr_Lf);
        memset(Rm, 0, sizeof(Rm));
        Rm[0] = Rm[4] = Rm[8] = (double)Cfg->RelGpsSigma_m * Cfg->RelGpsSigma_m; /* of one reading by itself */
        for (i = 0; i < 3; i++)
            z[i] = dr_Lf[i];

        if (!F->Initialized)
        {
            FilterInit(F, Cfg, z, Rm);
            Out->Events |= NAV_EVT_FILTER_INIT;
            Out->Status |= NAV_STATUS_GPS_USED;
        }
        else
        {
            /* The error barely changes between readings. As if it were fresh noise
            ** every cycle, the filter would average it away and call a solution that
            ** is metres off good to centimetres. White noise of this variance per
            ** cycle carries the same information as the drifting error. */
            if (2.0 * Cfg->RelGpsTau_s > dt)
                Rm[0] = Rm[4] = Rm[8] = Rm[0] * 2.0 * Cfg->RelGpsTau_s / dt;
            for (i = 0; i < 3; i++)
                y[i] = z[i] - F->X[i];
            if (KalmanUpdate3(NAV_NX, F->X, &F->P[0][0], y, Rm, NULL, Cfg->GateSigma, &mahal))
                Out->Status |= NAV_STATUS_GPS_USED;
        }
    }

    if (F->Initialized && (!AllFinite(F->X, NAV_NX) || !AllFinite(&F->P[0][0], NAV_NX * NAV_NX)))
    {
        NAV_ResetFilter(S);
        Out->Events |= NAV_EVT_FILTER_REINIT;
    }

    F->FixAge_s = (rpsUsedThisCycle || camUsedThisCycle) ? 0.0 : F->FixAge_s + dt;

    /* --- 5. Outputs ------------------------------------------------------ */
    Out->ConsecRpsRejects = F->ConsecRejects;
    Out->ConsecCamRejects = F->ConsecCamRejects;
    for (i = 0; i < 3; i++)
    {
        Out->DeltaV_B[i] = imu ? (float)(dv_B[i] - (F->Initialized ? F->X[6 + i] * dt : 0.0)) : 0.0f;
        if (F->Initialized)
            Out->AccelBias_mss[i] = (float)F->X[6 + i];
    }

    /* Body rate relative to LVLH: what holding an LVLH-fixed docking attitude
    ** needs. ω_B/L = (gyro - bias) - q_B_I ω_L/I */
    if (imu)
    {
        float w_LI_B[3] = {0.0f, 0.0f, 0.0f};
        if (A->Initialized && Iss->Lvlh)
        {
            float w_LI_If[3] = {(float)Iss->W_LI_I[0], (float)Iss->W_LI_I[1], (float)Iss->W_LI_I[2]};
            float q_B_I[4];
            RPOD_QuatConjf(A->Q, q_B_I);
            RPOD_QuatRotatef(q_B_I, w_LI_If, w_LI_B);
        }
        for (i = 0; i < 3; i++)
            Out->AngRate_B[i] = (float)(gyro[i] - (A->Initialized ? A->Bias[i] : 0.0)) - w_LI_B[i];
    }

    if (Iss->Lvlh)
    {
        float q_tmp[4];
        NAV_QuatMul(q_L_T, Cfg->TargetPortQuat_T, q_tmp);
        NAV_QuatMul(q_tmp, Cfg->DockedQuat_TP, Out->DockFrameQuat_L);
    }

    if (att)
    {
        float q_L_D[4], q_L_Bdes[4], q_tmp[4], q_e[4];

        memcpy(Out->AttQuat_L, q_L_B, sizeof(q_L_B));

        /* Docking frame and docking attitude from the ISS attitude and table geometry */
        memcpy(q_L_D, Out->DockFrameQuat_L, sizeof(q_L_D));
        RPOD_QuatConjf(Cfg->ChaserPortQuat_B, q_tmp);
        NAV_QuatMul(q_L_D, q_tmp, q_L_Bdes);

        /* Attitude error: q_e = conj(q_L_B) ⊗ q_L_Bdes, as a body-axis rotation vector */
        RPOD_QuatConjf(q_L_B, q_tmp);
        NAV_QuatMul(q_tmp, q_L_Bdes, q_e);
        QuatToRotVec(q_e, Out->AttErr_B);

        if (F->Initialized)
        {
            float r_port_L[3], wxr_B[3], wxr_L[3], tp_L[3], pos_L[3], vel_L[3], q_D_L[4];

            RPOD_QuatRotatef(q_L_B, Cfg->ChaserPortPos_B, r_port_L);
            RPOD_Cross3f(Out->AngRate_B, Cfg->ChaserPortPos_B, wxr_B);
            RPOD_QuatRotatef(q_L_B, wxr_B, wxr_L);
            RPOD_QuatRotatef(q_L_T, Cfg->TargetPortPos_T, tp_L);

            for (i = 0; i < 3; i++)
            {
                Out->CmPos_L[i] = (float)F->X[i];
                Out->CmVel_L[i] = (float)F->X[i + 3];
                pos_L[i]        = (float)F->X[i] + r_port_L[i] - tp_L[i];
                vel_L[i]        = (float)F->X[i + 3] + wxr_L[i];
            }
            RPOD_QuatConjf(q_L_D, q_D_L);
            RPOD_QuatRotatef(q_D_L, pos_L, Out->PortPos_D);
            RPOD_QuatRotatef(q_D_L, vel_L, Out->PortVel_D);

            Out->Range_m         = Norm3(Out->PortPos_D);
            Out->ClosingSpeed_ms = Out->PortVel_D[2];
            Out->LateralOffset_m = sqrtf(Out->PortPos_D[0] * Out->PortPos_D[0] + Out->PortPos_D[1] * Out->PortPos_D[1]);
            Out->PosSigma_m      = (float)MaxDiagSigma(&F->P[0][0], NAV_NX, 0, 3);
            Out->VelSigma_ms     = (float)MaxDiagSigma(&F->P[0][0], NAV_NX, 3, 3);

            Out->Status |= NAV_STATUS_FILTER_INIT;
            /* The sigmas alone are not enough: they are what the filter believes, and
            ** they grow slowly while it coasts on the IMU */
            if (imu && Out->PosSigma_m <= Cfg->MaxPosSigma_m && Out->VelSigma_ms <= Cfg->MaxVelSigma_ms &&
                F->FixAge_s <= Cfg->PreciseFixMaxAge_s)
                Out->Status |= NAV_STATUS_RELNAV_VALID;
        }
    }
    else if (F->Initialized)
    {
        Out->Status |= NAV_STATUS_FILTER_INIT;
    }
}
