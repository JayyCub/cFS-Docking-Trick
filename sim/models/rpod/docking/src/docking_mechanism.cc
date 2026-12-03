/*******************************************************************************
PURPOSE:
    (Dragon docking mechanism; see docking_mechanism.hh.)
*******************************************************************************/

#include "../include/docking_mechanism.hh"
#include "../../common/rpod_math.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>

/* Must match SIMLINK_MECH_* in cFS/apps/sim_io/fsw/inc/simlink_icd.h */
#define RPOD_MECH_CAPTURE      0x1u
#define RPOD_MECH_RING_CONTACT 0x2u
#define RPOD_MECH_HARD_MATE    0x4u

namespace rpod
{

static const char * const MODE_NAMES[] = {"STOWED", "COMPLIANT", "SOFT_CAPTURE", "RETRACTING", "HARD_MATED"};

DockingMechanism::DockingMechanism()
    : ring_extend_m(0.30),
      stroke_axial_m(0.12),
      stroke_lateral_m(0.10),
      stroke_angle_rad(0.09),
      stop_k(2.0e5),
      stop_kr(2.0e4),
      latch_k(1.0e5),
      latch_c(3000.0),
      latch_axial_window_m(0.012),
      latch_radial_window_m(0.020),
      latch_max_speed(0.20),
      contact_detect_N(10.0),
      contact_enable_range_m(3.0),
      settle_time_s(20.0),
      settle_rate_mps(0.005),
      settle_max_s(120.0),
      gain_ramp_s(10.0),
      retract_rate_mps(0.006),
      hard_lateral_tol_m(0.006),
      hard_axial_tol_m(0.006),
      hard_angle_tol_rad(0.0105),
      auto_retract(1),
      mode(DOCK_STOWED),
      mode_time(0.0),
      extend_now_m(0.30),
      gain_blend(1.0),
      ring_load_N(0.0),
      peak_ring_load_N(0.0),
      first_contact_t(-1.0),
      soft_capture_t(-1.0),
      hard_mate_t(-1.0),
      contact_speed_mps(0.0),
      contact_lateral_m(0.0),
      contact_angle_rad(0.0),
      mech_flags(0),
      ring_contact_on(-1),
      retract_requested(false)
{
    for(int i = 0; i < 3; ++i)
    {
        chaser_port_pos[i] = target_port_pos[i] = 0.0;
        lock_k[i] = 4.0e5;
        lock_c[i] = 8.0e3;
        lock_kr[i] = 4.0e4;
        lock_cr[i] = 1.1e3;
        att_k[i] = 3.0e3;
        att_c[i] = 1.5e3;
        att_kr[i] = 1.0e3;
        att_cr[i] = 4.0e2;
        ring_disp[i] = ring_tilt[i] = 0.0;
        ring_force[i] = ring_torque[i] = dragon_force[i] = dragon_torque[i] = iss_force[i] = iss_torque[i] = 0.0;
    }
    m_identity(chaser_port_T);
    m_identity(target_port_T);
    for(int l = 0; l < RPOD_NUM_LATCHES; ++l)
    {
        latched[l] = 0;
        latch_dist[l] = 1.0e9;
        for(int i = 0; i < 3; ++i)
        {
            latch_pos_ring[l][i] = striker_pos_iss[l][i] = 0.0;
        }
    }
}

void DockingMechanism::command_retract()
{
    retract_requested = true;
}

/* ---------------------------------------------------------------------------
** Kinematics helpers
** ------------------------------------------------------------------------- */

/* Inertial position / velocity of a point fixed in a body (structural coords). */
static void point_state(const jeod::DynBody & b, const double p[3], double pos_I[3], double vel_I[3])
{
    const double(*T)[3] = b.structure.state.rot.T_parent_this;
    double d[3], w_I[3], wxr[3];
    mt_xv(T, p, d);
    v_add(b.structure.state.trans.position, d, pos_I);
    mt_xv(T, b.structure.state.rot.ang_vel_this, w_I);
    v_cross(w_I, d, wxr);
    v_add(b.structure.state.trans.velocity, wxr, vel_I);
}

/* Torque about the composite CoM (structural) of a force F (structural)
** applied at point p (structural). */
static void moment_about_cm(const jeod::DynBody & b, const double p[3], const double F[3], double out[3])
{
    double r[3];
    v_sub(p, b.mass.composite_properties.position, r);
    v_cross(r, F, out);
}

void DockingMechanism::current_gains(double k[3], double c[3], double kr[3], double cr[3]) const
{
    const double s = std::max(0.0, std::min(1.0, gain_blend));
    for(int i = 0; i < 3; ++i)
    {
        k[i] = att_k[i] + s * (lock_k[i] - att_k[i]);
        c[i] = att_c[i] + s * (lock_c[i] - att_c[i]);
        kr[i] = att_kr[i] + s * (lock_kr[i] - att_kr[i]);
        cr[i] = att_cr[i] + s * (lock_cr[i] - att_cr[i]);
    }
}

/* Dragon port relative to the ISS port: axial gap, lateral miss, angle from the
** docked attitude, relative speed. */
void DockingMechanism::port_alignment(const jeod::DynBody & dragon,
                                      const jeod::DynBody & iss,
                                      double & axial,
                                      double & lateral,
                                      double & angle,
                                      double & rel_speed) const
{
    double cp_I[3], cp_v[3], tp_I[3], tp_v[3], dr[3], dv[3], r_tp[3];
    point_state(dragon, chaser_port_pos, cp_I, cp_v);
    point_state(iss, target_port_pos, tp_I, tp_v);
    v_sub(cp_I, tp_I, dr);
    v_sub(cp_v, tp_v, dv);
    /* Rate as seen from the (rotating) ISS: remove w_T x dr. */
    {
        double wT_I[3], wxr[3];
        mt_xv(iss.structure.state.rot.T_parent_this, iss.structure.state.rot.ang_vel_this, wT_I);
        v_cross(wT_I, dr, wxr);
        v_sub(dv, wxr, dv);
    }
    double T_TP_I[3][3];
    mt_xm(target_port_T, iss.structure.state.rot.T_parent_this, T_TP_I);
    m_xv(T_TP_I, dr, r_tp);
    axial = r_tp[2];
    lateral = std::hypot(r_tp[0], r_tp[1]);
    rel_speed = v_mag(dv);

    /* T_TP_CP vs docked diag(-1, 1, -1) */
    double T_I_CP[3][3], T_TP_CP[3][3], T_D_CP[3][3], rv[3];
    mt_xm(dragon.structure.state.rot.T_parent_this, chaser_port_T, T_I_CP);
    m_xm(T_TP_I, T_I_CP, T_TP_CP);
    for(int j = 0; j < 3; ++j)
    {
        T_D_CP[0][j] = -T_TP_CP[0][j];
        T_D_CP[1][j] = T_TP_CP[1][j];
        T_D_CP[2][j] = -T_TP_CP[2][j];
    }
    rotvec_from_T(T_D_CP, rv);
    angle = v_mag(rv);
}

/* ---------------------------------------------------------------------------
** Sequencing (once per dynamics step)
** ------------------------------------------------------------------------- */
void DockingMechanism::update(double t,
                              double dt,
                              jeod::DynBody & dragon,
                              jeod::DynBody & ring,
                              jeod::DynBody & iss,
                              const double ring_contact_force[3],
                              jeod::Contact & contact,
                              jeod::ContactSurface & ring_surface,
                              jeod::DynManager & dyn_manager,
                              jeod::BodyAttachMatrix & mate_attach,
                              jeod::BodyAttachMatrix & ring_attach)
{
    const int prev_mode = mode;

    double axial, lateral, angle, rel_speed;
    port_alignment(dragon, iss, axial, lateral, angle, rel_speed);

    ring_load_N = v_mag(ring_contact_force);
    peak_ring_load_N = std::max(peak_ring_load_N, ring_load_N);

    /* Contact is always on: the hull pairs (a few dozen) catch a collision
    ** anywhere on the station. The ring's petal / rim facets (hundreds of
    ** pairs, the most expensive part of the sim) are only evaluated from just
    ** before the ring reaches the ISS interface until the latches carry it
    ** (retraction onward). A pair is active only if both its facets are, and
    ** JEOD skips pairs inside one mass tree, so after hard mate the stack
    ** doesn't collide with itself. */
    contact.active = true;
    const bool near_port = (std::fabs(axial) < contact_enable_range_m + ring_extend_m) && (lateral < 5.0);
    const bool want_ring =
        near_port && (mode == DOCK_STOWED || mode == DOCK_COMPLIANT || mode == DOCK_SOFT_CAPTURE);
    if((want_ring ? 1 : 0) != ring_contact_on)
    {
        ring_contact_on = want_ring ? 1 : 0;
        for(unsigned int i = 0; i < ring_surface.facets_size; ++i)
        {
            ring_surface.contact_facets[i]->active = want_ring;
        }
    }

    /* Latch engagement: striker inside the latch window, slow enough. */
    if(mode == DOCK_COMPLIANT || mode == DOCK_SOFT_CAPTURE)
    {
        const double(*T_R_I)[3] = ring.structure.state.rot.T_parent_this;
        for(int l = 0; l < RPOD_NUM_LATCHES; ++l)
        {
            double L_I[3], L_v[3], S_I[3], S_v[3], d_I[3], d_R[3], dv_I[3];
            point_state(ring, latch_pos_ring[l], L_I, L_v);
            point_state(iss, striker_pos_iss[l], S_I, S_v);
            v_sub(S_I, L_I, d_I);
            v_sub(S_v, L_v, dv_I);
            m_xv(T_R_I, d_I, d_R);
            latch_dist[l] = v_mag(d_I);
            if(!latched[l] && std::fabs(d_R[2]) < latch_axial_window_m &&
               std::hypot(d_R[0], d_R[1]) < latch_radial_window_m && v_mag(dv_I) < latch_max_speed)
            {
                latched[l] = 1;
                std::printf("DockingMechanism: t=%.2f latch %d engaged (axial %.4f m, radial %.4f m)\n",
                            t,
                            l,
                            d_R[2],
                            std::hypot(d_R[0], d_R[1]));
            }
        }
    }

    switch(mode)
    {
        case DOCK_STOWED:
            if(ring_load_N > contact_detect_N)
            {
                mode = DOCK_COMPLIANT;
                first_contact_t = t;
                contact_speed_mps = rel_speed;
                contact_lateral_m = lateral;
                contact_angle_rad = angle;
            }
            break;

        case DOCK_COMPLIANT:
            if(latched[0] && latched[1] && latched[2])
            {
                mode = DOCK_SOFT_CAPTURE;
                soft_capture_t = t;
            }
            break;

        case DOCK_SOFT_CAPTURE:
        {
            const double since = t - soft_capture_t;
            const bool settled = since >= settle_time_s && rel_speed < settle_rate_mps;
            if((auto_retract && (settled || since >= settle_max_s)) || retract_requested)
            {
                mode = DOCK_RETRACTING;
            }
            break;
        }

        case DOCK_RETRACTING:
            gain_blend = std::min(1.0, gain_blend + dt / std::max(gain_ramp_s, 1e-6));
            if(gain_blend >= 1.0)
            {
                extend_now_m = std::max(0.0, extend_now_m - retract_rate_mps * dt);
            }
            if(extend_now_m <= 0.0 && std::fabs(axial) < hard_axial_tol_m && lateral < hard_lateral_tol_m &&
               angle < hard_angle_tol_rad)
            {
                /* Hooks close at the pose reached: attach Dragon to the ISS, and
                ** the (now captive) ring to Dragon. */
                const double(*T_D_I)[3] = dragon.structure.state.rot.T_parent_this;
                const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;
                const double(*T_R_I)[3] = ring.structure.state.rot.T_parent_this;
                double d[3];

                v_sub(dragon.structure.state.trans.position, iss.structure.state.trans.position, d);
                m_xv(T_T_I, d, mate_attach.offset_pstr_cstr_pstr);
                mate_attach.pstr_cstr.data_source = jeod::Orientation::InputMatrix;
                m_xmt(T_D_I, T_T_I, mate_attach.pstr_cstr.trans); // T_D_T = T_D_I * T_I_T
                dyn_manager.add_body_action(mate_attach);

                v_sub(ring.structure.state.trans.position, dragon.structure.state.trans.position, d);
                m_xv(T_D_I, d, ring_attach.offset_pstr_cstr_pstr);
                ring_attach.pstr_cstr.data_source = jeod::Orientation::InputMatrix;
                m_xmt(T_R_I, T_D_I, ring_attach.pstr_cstr.trans); // T_R_D
                dyn_manager.add_body_action(ring_attach);

                mode = DOCK_HARD_MATED;
                hard_mate_t = t;
                for(int l = 0; l < RPOD_NUM_LATCHES; ++l)
                {
                    latched[l] = 0; /* the hooks carry the load now */
                }
                std::printf("DockingMechanism: t=%.2f HARD MATE (axial %.4f m, lateral %.4f m, angle %.3f deg)\n",
                            t,
                            axial,
                            lateral,
                            angle * 57.29578);
            }
            break;

        case DOCK_HARD_MATED:
        default:
            break;
    }

    /* Compliant once contact is sensed; stiff while stowed (blend handled for
    ** retraction above). */
    if(mode == DOCK_STOWED)
    {
        gain_blend = 1.0;
    }
    else if(mode == DOCK_COMPLIANT || mode == DOCK_SOFT_CAPTURE)
    {
        gain_blend = 0.0;
    }

    if(mode != prev_mode)
    {
        mode_time = t;
        std::printf("DockingMechanism: t=%.2f %s -> %s (port axial %.3f m, lateral %.3f m, angle %.2f deg, rel speed "
                    "%.4f m/s, ring load %.1f N)\n",
                    t,
                    MODE_NAMES[prev_mode],
                    MODE_NAMES[mode],
                    axial,
                    lateral,
                    angle * 57.29578,
                    rel_speed,
                    ring_load_N);
    }

    mech_flags = 0;
    if(mode == DOCK_SOFT_CAPTURE || mode == DOCK_RETRACTING || mode == DOCK_HARD_MATED)
    {
        mech_flags |= RPOD_MECH_CAPTURE;
    }
    if(mode != DOCK_STOWED && mode != DOCK_HARD_MATED &&
       (ring_load_N > contact_detect_N || v_mag(ring_disp) > 0.005 || v_mag(ring_tilt) > 0.005))
    {
        mech_flags |= RPOD_MECH_RING_CONTACT;
    }
    if(mode == DOCK_HARD_MATED)
    {
        mech_flags |= RPOD_MECH_HARD_MATE;
    }
}

/* ---------------------------------------------------------------------------
** Forces (every derivative evaluation)
** ------------------------------------------------------------------------- */
void DockingMechanism::compute_forces(const jeod::DynBody & dragon, const jeod::DynBody & ring, const jeod::DynBody & iss)
{
    for(int i = 0; i < 3; ++i)
    {
        ring_force[i] = ring_torque[i] = dragon_force[i] = dragon_torque[i] = iss_force[i] = iss_torque[i] = 0.0;
    }
    if(mode == DOCK_HARD_MATED)
    {
        return;
    }

    const double(*T_D_I)[3] = dragon.structure.state.rot.T_parent_this;
    const double(*T_R_I)[3] = ring.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;

    /* ---- attenuation: ring vs its rest pose on Dragon ---- */
    {
        /* Rest pose: ring origin on the port axis, extend_now_m out; ring axes =
        ** port axes. Work in the rest frame (= port axes). */
        double rest_p[3], ax[3] = {0.0, 0.0, extend_now_m}, ax_D[3];
        m_xv(chaser_port_T, ax, ax_D);
        v_add(chaser_port_pos, ax_D, rest_p);

        double rest_I[3], rest_v[3], ring_o[3] = {0.0, 0.0, 0.0}, ring_I[3], ring_v[3];
        point_state(dragon, rest_p, rest_I, rest_v);
        point_state(ring, ring_o, ring_I, ring_v);

        double T_Rest_I[3][3]; // T_rest_D * T_D_I with T_rest_D = chaser_port_T^T
        mt_xm(chaser_port_T, T_D_I, T_Rest_I);

        double e_I[3], ev_I[3], e[3], ev[3];
        v_sub(ring_I, rest_I, e_I);
        v_sub(ring_v, rest_v, ev_I);
        m_xv(T_Rest_I, e_I, e);
        m_xv(T_Rest_I, ev_I, ev);

        double T_Rest_R[3][3], rot[3]; // rotation rest -> ring, rest axes
        m_xmt(T_Rest_I, T_R_I, T_Rest_R);
        rotvec_from_T(T_Rest_R, rot);
        double wR_I[3], wD_I[3], wrel_I[3], wrel[3];
        mt_xv(T_R_I, ring.structure.state.rot.ang_vel_this, wR_I);
        mt_xv(T_D_I, dragon.structure.state.rot.ang_vel_this, wD_I);
        v_sub(wR_I, wD_I, wrel_I);
        m_xv(T_Rest_I, wrel_I, wrel);

        v_copy(e, ring_disp);
        v_copy(rot, ring_tilt);

        double k[3], c[3], kr[3], cr[3];
        current_gains(k, c, kr, cr);

        double F[3], M[3];
        for(int i = 0; i < 3; ++i)
        {
            F[i] = -k[i] * e[i] - c[i] * ev[i];
            M[i] = -kr[i] * rot[i] - cr[i] * wrel[i];
        }
        /* End stops */
        if(std::fabs(e[2]) > stroke_axial_m)
        {
            F[2] -= stop_k * (e[2] - std::copysign(stroke_axial_m, e[2]));
        }
        const double rad = std::hypot(e[0], e[1]);
        if(rad > stroke_lateral_m)
        {
            const double f = stop_k * (rad - stroke_lateral_m) / rad;
            F[0] -= f * e[0];
            F[1] -= f * e[1];
        }
        const double tilt = std::hypot(rot[0], rot[1]);
        if(tilt > stroke_angle_rad)
        {
            const double m = stop_kr * (tilt - stroke_angle_rad) / tilt;
            M[0] -= m * rot[0];
            M[1] -= m * rot[1];
        }

        /* rest frame -> inertial -> each body */
        double F_I[3], M_I[3];
        mt_xv(T_Rest_I, F, F_I);
        mt_xv(T_Rest_I, M, M_I);

        double F_R[3], M_R[3], tq[3];
        m_xv(T_R_I, F_I, F_R);
        m_xv(T_R_I, M_I, M_R);
        moment_about_cm(ring, ring_o, F_R, tq);
        v_add(ring_force, F_R, ring_force);
        v_add(ring_torque, M_R, ring_torque);
        v_add(ring_torque, tq, ring_torque);

        double F_D[3], M_D[3];
        m_xv(T_D_I, F_I, F_D);
        m_xv(T_D_I, M_I, M_D);
        v_scale(F_D, -1.0, F_D);
        v_scale(M_D, -1.0, M_D);
        moment_about_cm(dragon, rest_p, F_D, tq);
        v_add(dragon_force, F_D, dragon_force);
        v_add(dragon_torque, M_D, dragon_torque);
        v_add(dragon_torque, tq, dragon_torque);
    }

    /* ---- latches: ring <-> ISS ---- */
    for(int l = 0; l < RPOD_NUM_LATCHES; ++l)
    {
        if(!latched[l])
        {
            continue;
        }
        double L_I[3], L_v[3], S_I[3], S_v[3], d[3], dv[3], F_I[3];
        point_state(ring, latch_pos_ring[l], L_I, L_v);
        point_state(iss, striker_pos_iss[l], S_I, S_v);
        v_sub(S_I, L_I, d);
        v_sub(S_v, L_v, dv);
        for(int i = 0; i < 3; ++i)
        {
            F_I[i] = latch_k * d[i] + latch_c * dv[i]; // on the ring, toward the striker
        }
        double F_R[3], F_T[3], tq[3];
        m_xv(T_R_I, F_I, F_R);
        moment_about_cm(ring, latch_pos_ring[l], F_R, tq);
        v_add(ring_force, F_R, ring_force);
        v_add(ring_torque, tq, ring_torque);

        m_xv(T_T_I, F_I, F_T);
        v_scale(F_T, -1.0, F_T);
        moment_about_cm(iss, striker_pos_iss[l], F_T, tq);
        v_add(iss_force, F_T, iss_force);
        v_add(iss_torque, tq, iss_torque);
    }
}

} // namespace rpod
