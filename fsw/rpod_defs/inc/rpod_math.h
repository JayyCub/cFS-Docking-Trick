/* SPDX-License-Identifier: Apache-2.0 */
#ifndef RPOD_MATH_H
#define RPOD_MATH_H

/*
** Vector and quaternion helpers shared by the NAV and GNC apps.
**
** Header-only (static inline), single precision, no cFE dependency, so the
** pure-math parts of NAV can include it too. fsw/rpod_defs/inc is on every
** app's include path (global_build_options.cmake).
**
** Quaternions are (x, y, z, w) with the Hamilton product; q_A_B rotates
** B-frame vectors into frame A: v_A = q_A_B v_B q_A_B*.
**
** The order of the floating-point operations in each function is fixed on
** purpose: NAV and GNC results are compared bit for bit between builds, so
** rearranging the arithmetic is a behaviour change, not a refactor.
*/

/* out = a × b. out may alias a or b. */
static inline void RPOD_Cross3f(const float a[3], const float b[3], float out[3])
{
    float x = a[1] * b[2] - a[2] * b[1];
    float y = a[2] * b[0] - a[0] * b[2];
    float z = a[0] * b[1] - a[1] * b[0];
    out[0]  = x;
    out[1]  = y;
    out[2]  = z;
}

/* out = q* (the inverse rotation of a unit quaternion) */
static inline void RPOD_QuatConjf(const float q[4], float out[4])
{
    out[0] = -q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = q[3];
}

/* out = q v q*, for a unit quaternion q. out may alias v. */
static inline void RPOD_QuatRotatef(const float q[4], const float v[3], float out[3])
{
    /* v' = v + w t + u × t, t = 2 u × v  (u = vector part) */
    float t[3], ut[3];
    RPOD_Cross3f(q, v, t);
    t[0] *= 2.0f;
    t[1] *= 2.0f;
    t[2] *= 2.0f;
    RPOD_Cross3f(q, t, ut);
    out[0] = v[0] + q[3] * t[0] + ut[0];
    out[1] = v[1] + q[3] * t[1] + ut[1];
    out[2] = v[2] + q[3] * t[2] + ut[2];
}

#endif /* RPOD_MATH_H */
