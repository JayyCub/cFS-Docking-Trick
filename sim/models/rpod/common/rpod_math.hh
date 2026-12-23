/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Small vector / rotation helpers shared by the RPOD models.

     Convention used throughout these models (and on the SimLink wire):
       - T_a_b  is a 3x3 TRANSFORMATION matrix taking b-frame components to
                a-frame components:  v_a = T_a_b * v_b.
       - JEOD's RefFrameRot::T_parent_this is a transformation from parent to
         this frame, i.e. T_this_parent in the notation above.
       - Quaternions here are Hamilton (x, y, z, w) and q_a_b rotates b-frame
         vectors into the a frame: v_a = q (x) v_b (x) q*, so it corresponds to
         T_a_b. JEOD's own Quaternion class uses a different (left, scalar-
         first) convention and is deliberately not used at the boundary.)

ICG: (No)

LIBRARY DEPENDENCY:
    ()
*******************************************************************************/

#ifndef RPOD_MATH_HH
#define RPOD_MATH_HH

#ifndef SWIG
#include <cmath>

namespace rpod
{

/* WGS-84 equatorial radius (m). */
static const double RPOD_R_EARTH_EQ = 6378137.0;

inline void v_copy(const double a[3], double out[3])
{
    out[0] = a[0];
    out[1] = a[1];
    out[2] = a[2];
}
inline void v_add(const double a[3], const double b[3], double out[3])
{
    out[0] = a[0] + b[0];
    out[1] = a[1] + b[1];
    out[2] = a[2] + b[2];
}
inline void v_sub(const double a[3], const double b[3], double out[3])
{
    out[0] = a[0] - b[0];
    out[1] = a[1] - b[1];
    out[2] = a[2] - b[2];
}
inline void v_scale(const double a[3], double s, double out[3])
{
    out[0] = a[0] * s;
    out[1] = a[1] * s;
    out[2] = a[2] * s;
}
inline double v_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline double v_mag(const double a[3])
{
    return std::sqrt(v_dot(a, a));
}
inline void v_cross(const double a[3], const double b[3], double out[3])
{
    const double x = a[1] * b[2] - a[2] * b[1];
    const double y = a[2] * b[0] - a[0] * b[2];
    const double z = a[0] * b[1] - a[1] * b[0];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}
inline void v_unit(const double a[3], double out[3])
{
    const double m = v_mag(a);
    if(m > 0.0)
    {
        v_scale(a, 1.0 / m, out);
    }
    else
    {
        out[0] = out[1] = out[2] = 0.0;
    }
}

/* out = M * v */
inline void m_xv(const double M[3][3], const double v[3], double out[3])
{
    const double x = M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2];
    const double y = M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2];
    const double z = M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}
/* out = M^T * v */
inline void mt_xv(const double M[3][3], const double v[3], double out[3])
{
    const double x = M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2];
    const double y = M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2];
    const double z = M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
}
/* out = A * B */
inline void m_xm(const double A[3][3], const double B[3][3], double out[3][3])
{
    double r[3][3];
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            r[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            out[i][j] = r[i][j];
        }
    }
}
/* out = A^T * B */
inline void mt_xm(const double A[3][3], const double B[3][3], double out[3][3])
{
    double r[3][3];
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            r[i][j] = A[0][i] * B[0][j] + A[1][i] * B[1][j] + A[2][i] * B[2][j];
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            out[i][j] = r[i][j];
        }
    }
}
/* out = A * B^T */
inline void m_xmt(const double A[3][3], const double B[3][3], double out[3][3])
{
    double r[3][3];
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            r[i][j] = A[i][0] * B[j][0] + A[i][1] * B[j][1] + A[i][2] * B[j][2];
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            out[i][j] = r[i][j];
        }
    }
}
inline void m_transpose(const double A[3][3], double out[3][3])
{
    double r[3][3];
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            r[i][j] = A[j][i];
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            out[i][j] = r[i][j];
        }
    }
}
inline void m_identity(double out[3][3])
{
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            out[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

/* Hamilton quaternion (x, y, z, w) from a transformation matrix T_a_b (q_a_b). */
inline void q_from_T(const double T[3][3], double q[4])
{
    const double tr = T[0][0] + T[1][1] + T[2][2];
    double x, y, z, w;
    if(tr > 0.0)
    {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        w = 0.25 * s;
        x = (T[2][1] - T[1][2]) / s;
        y = (T[0][2] - T[2][0]) / s;
        z = (T[1][0] - T[0][1]) / s;
    }
    else if(T[0][0] > T[1][1] && T[0][0] > T[2][2])
    {
        const double s = std::sqrt(1.0 + T[0][0] - T[1][1] - T[2][2]) * 2.0;
        w = (T[2][1] - T[1][2]) / s;
        x = 0.25 * s;
        y = (T[0][1] + T[1][0]) / s;
        z = (T[0][2] + T[2][0]) / s;
    }
    else if(T[1][1] > T[2][2])
    {
        const double s = std::sqrt(1.0 + T[1][1] - T[0][0] - T[2][2]) * 2.0;
        w = (T[0][2] - T[2][0]) / s;
        x = (T[0][1] + T[1][0]) / s;
        y = 0.25 * s;
        z = (T[1][2] + T[2][1]) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + T[2][2] - T[0][0] - T[1][1]) * 2.0;
        w = (T[1][0] - T[0][1]) / s;
        x = (T[0][2] + T[2][0]) / s;
        y = (T[1][2] + T[2][1]) / s;
        z = 0.25 * s;
    }
    /* Keep the scalar part non-negative so the wire value is unique. */
    const double sgn = (w < 0.0) ? -1.0 : 1.0;
    q[0] = sgn * x;
    q[1] = sgn * y;
    q[2] = sgn * z;
    q[3] = sgn * w;
}

/* Transformation matrix T_a_b from a Hamilton quaternion q_a_b (x, y, z, w). */
inline void T_from_q(const double q[4], double T[3][3])
{
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    T[0][0] = 1.0 - 2.0 * (y * y + z * z);
    T[0][1] = 2.0 * (x * y - z * w);
    T[0][2] = 2.0 * (x * z + y * w);
    T[1][0] = 2.0 * (x * y + z * w);
    T[1][1] = 1.0 - 2.0 * (x * x + z * z);
    T[1][2] = 2.0 * (y * z - x * w);
    T[2][0] = 2.0 * (x * z - y * w);
    T[2][1] = 2.0 * (y * z + x * w);
    T[2][2] = 1.0 - 2.0 * (x * x + y * y);
}

/* Rotation matrix for a small rotation vector (axis * angle, rad): T = exp([theta x]).
** Applied as T_true_noisy it perturbs an attitude by theta. */
inline void T_from_rotvec(const double theta[3], double T[3][3])
{
    const double ang = v_mag(theta);
    if(ang < 1e-12)
    {
        m_identity(T);
        return;
    }
    double q[4];
    const double s = std::sin(0.5 * ang) / ang;
    q[0] = theta[0] * s;
    q[1] = theta[1] * s;
    q[2] = theta[2] * s;
    q[3] = std::cos(0.5 * ang);
    T_from_q(q, T);
}

/* Rotation vector (axis * angle) of T, i.e. log(T). Angle in [0, pi]. */
inline void rotvec_from_T(const double T[3][3], double out[3])
{
    double q[4];
    q_from_T(T, q);
    const double s = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    if(s < 1e-12)
    {
        out[0] = out[1] = out[2] = 0.0;
        return;
    }
    const double ang = 2.0 * std::atan2(s, q[3]);
    out[0] = q[0] / s * ang;
    out[1] = q[1] / s * ang;
    out[2] = q[2] / s * ang;
}

/* LVLH frame (NASA / JEOD convention) from an inertial position and velocity:
**   Z = -r_hat (nadir), Y = -h_hat (negative orbit normal), X = Y x Z (≈ velocity).
** Returns T_I_L (columns are the LVLH axes in inertial components). */
inline void lvlh_T_I_L(const double r[3], const double v[3], double T[3][3])
{
    double h[3], x[3], y[3], z[3];
    v_cross(r, v, h);
    v_unit(r, z);
    v_scale(z, -1.0, z);
    v_unit(h, y);
    v_scale(y, -1.0, y);
    v_cross(y, z, x);
    for(int i = 0; i < 3; ++i)
    {
        T[i][0] = x[i];
        T[i][1] = y[i];
        T[i][2] = z[i];
    }
}

/* Angular velocity of the LVLH frame relative to inertial, inertial
** components, from an inertial position and velocity: h / |r|^2. */
inline void lvlh_rate_I(const double r[3], const double v[3], double w_I[3])
{
    double h[3];
    v_cross(r, v, h);
    const double r2 = v_dot(r, r);
    v_scale(h, 1.0 / r2, w_I);
}

} // namespace rpod
#endif /* SWIG */

#endif /* RPOD_MATH_HH */
