/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Contact between two capsules (line segments with a radius), for the
     docking ring and petals. Closest points are exact, ends included.

     JEOD's own line-line contact (LineContactPair) is approximate where the
     closest point is away from the middle of a segment: it can miss an overlap
     or report one that is not there. Petals that fit within millimetres, with
     corners beside the mated ring, need the exact answer. JEOD still does the
     hull contact.)

ASSUMPTIONS AND LIMITATIONS:
    ((The overlap is small against the radii: past the segments themselves the
      normal would flip.))
*******************************************************************************/

#ifndef RPOD_CAPSULE_CONTACT_HH
#define RPOD_CAPSULE_CONTACT_HH

#include "../../common/rpod_math.hh"

#ifndef SWIG
#include <algorithm>
#include <cmath>

namespace rpod
{

/* Closest points a (on p1-p2) and b (on q1-q2) of two segments. */
inline void closest_points(const double p1[3],
                           const double p2[3],
                           const double q1[3],
                           const double q2[3],
                           double a[3],
                           double b[3])
{
    double d1[3], d2[3], r[3];
    v_sub(p2, p1, d1);
    v_sub(q2, q1, d2);
    v_sub(p1, q1, r);
    const double A = v_dot(d1, d1), E = v_dot(d2, d2), F = v_dot(d2, r);
    const double B = v_dot(d1, d2), C = v_dot(d1, r);
    const double tiny = 1.0e-18;
    auto clamp01 = [](double x) { return std::min(1.0, std::max(0.0, x)); };

    double s = 0.0, t = 0.0;
    if(A <= tiny)
    {
        t = (E <= tiny) ? 0.0 : clamp01(F / E);
    }
    else if(E <= tiny)
    {
        s = clamp01(-C / A);
    }
    else
    {
        const double den = A * E - B * B; // 0 when parallel: any s will do
        s = (den > 1.0e-12 * A * E) ? clamp01((B * F - C * E) / den) : 0.5;
        t = (B * s + F) / E;
        if(t < 0.0 || t > 1.0)
        {
            t = clamp01(t);
            s = clamp01((B * t - C) / A);
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        a[i] = p1[i] + s * d1[i];
        b[i] = q1[i] + t * d2[i];
    }
}

/* Overlap of two capsules (<= 0: apart), the unit normal from the second to
** the first, and the point midway through the overlap. */
inline double capsule_overlap(const double p1[3],
                              const double p2[3],
                              double rp,
                              const double q1[3],
                              const double q2[3],
                              double rq,
                              double normal[3],
                              double point[3])
{
    double a[3], b[3], d[3];
    closest_points(p1, p2, q1, q2, a, b);
    v_sub(a, b, d);
    const double dist = v_mag(d), overlap = rp + rq - dist;
    if(overlap <= 0.0 || dist < 1.0e-9)
    {
        return std::min(overlap, 0.0);
    }
    v_scale(d, 1.0 / dist, normal);
    for(int i = 0; i < 3; ++i)
    {
        point[i] = b[i] + normal[i] * (rq - 0.5 * overlap);
    }
    return overlap;
}

/* Force on the first body at a contact, given its velocity relative to the
** second. Normal: k * overlap * (1 - damping * separation rate), never pulling
** (Hunt-Crossley: no jump in force at first touch). Friction: Coulomb, eased in
** below slip_ref. */
inline void contact_force(double overlap,
                          const double normal[3],
                          const double v_rel[3],
                          double k,
                          double damping,
                          double mu,
                          double slip_ref,
                          double force[3])
{
    const double vn = v_dot(v_rel, normal);
    const double fn = std::max(0.0, k * overlap * (1.0 - damping * vn));
    double vt[3];
    for(int i = 0; i < 3; ++i)
    {
        vt[i] = v_rel[i] - vn * normal[i];
    }
    const double ft = mu * fn / std::max(v_mag(vt), slip_ref);
    for(int i = 0; i < 3; ++i)
    {
        force[i] = fn * normal[i] - ft * vt[i];
    }
}

} // namespace rpod
#endif // SWIG

#endif
