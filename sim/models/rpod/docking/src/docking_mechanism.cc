/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Dragon docking mechanism; see docking_mechanism.hh.)
*******************************************************************************/

#include "../include/docking_mechanism.hh"
#include "interactions/contact/include/contact_facet.hh"
#include "interactions/contact/include/contact_params.hh"
#include "../../common/rpod_body.hh"
#include "../../common/rpod_math.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>

/* The cFS ICD header, compiled unchanged (common_types.h comes from
** rpod/simlink/shim): mech_flags carries the SimLink SIMLINK_MECH_* bits. */
#include "simlink_icd.h"

namespace rpod
{

static const char * const MODE_NAMES[] = {"STOWED", "COMPLIANT", "SOFT_CAPTURE", "RETRACTING", "HARD_MATED",
                                          "UNLATCHING", "SEPARATING", "SEPARATED"};

DockingMechanism::DockingMechanism()
    : ring_extend_m(0.30),
      scs_ring_n(0),
      scs_iss_n(0),
      scs_k(5.0e4),
      scs_damping(12.0),
      scs_mu(0.10),
      scs_slip_ref(0.002),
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
      release_cmd(0),
      unlatch_time_s(10.0),
      sep_k(1.17e4),
      sep_stroke_m(0.05),
      sep_clear_m(0.40),
      hull_gate(0),
      hull_gate_material("hull_iss"),
      hull_gate_on_m(1.0),
      hull_gate_off_m(2.0),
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
      mate_axial_m(0.0),
      mate_lateral_m(0.0),
      mate_angle_rad(0.0),
      release_t(-1.0),
      separation_speed_mps(0.0),
      separation_rate_rads(0.0),
      release_clearance_m(0.0),
      min_clearance_m(0.0),
      detach_errors(0),
      mech_flags(0),
      ring_contact_on(0),
      hull_facets_active(-1),
      hull_reach_m(0.0),
      retract_requested(false),
      detach_queued(false),
      hull_gate_ready(false)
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
        cap_att_c[i] = cap_lock_c[i] = 6.0e3;
        cap_att_cr[i] = (i < 2) ? 2.5e4 : 1.0e4;
        cap_lock_cr[i] = (i < 2) ? 1.2e5 : 4.0e4;
        ring_disp[i] = ring_tilt[i] = ring_contact_force[i] = 0.0;
        hull_ref_struct[i] = 0.0;
        ring_force[i] = ring_torque[i] = dragon_force[i] = dragon_torque[i] = iss_force[i] = iss_torque[i] = 0.0;
    }
    for(int i = 0; i < RPOD_SCS_MAX; ++i)
    {
        for(int c = 0; c < 7; ++c)
        {
            scs_ring[i][c] = scs_iss[i][c] = 0.0;
        }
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
    PortRelState p;
    port_relative_state(dragon, iss, chaser_port_pos, chaser_port_T, target_port_pos, target_port_T, p);
    axial = p.pos_tp[2];
    lateral = std::hypot(p.pos_tp[0], p.pos_tp[1]);
    rel_speed = v_mag(p.dv_I);
    angle = v_mag(p.att_rotvec);
}

/* ---------------------------------------------------------------------------
** Hull contact broad phase (once per dynamics step)
**
** Every active hull pair costs JEOD a relative-state update and a narrow-phase
** test at each derivative evaluation (the contact model's own range limit is
** off: contact_limit_factor 0). Most ISS hull elements are tens of metres from
** Dragon for the whole approach, so with hull_gate set an ISS hull facet is
** active only while Dragon's hull could reach it.
**
** Bound: a capsule facet F (radius r_F, length L_F, position = its midpoint)
** and a Dragon hull sphere D (radius r_D) can touch only if
**   |mid_F - c_D| < r_F + L_F/2 + r_D <= max_dim_F + max_dim_D
** (JEOD's max_dimension: r + L for a capsule, r for a sphere). With
** hull_reach_m = max over D of (|c_D - ref| + max_dim_D) about a fixed point
** ref of Dragon's structure, any possible contact of F needs
**   |mid_F - ref| < hull_reach_m + max_dim_F.
** F is switched on once it is within hull_gate_on_m of that bound and off
** only beyond hull_gate_off_m. The gate is re-evaluated every 5 ms step, so a
** contact could be missed only if the facet closed more than hull_gate_on_m
** (1 m) on Dragon within one step: 200 m/s, against approach speeds of
** 0.1-0.3 m/s and rotation-induced speeds of centimetres per second.
** ------------------------------------------------------------------------- */
void DockingMechanism::gate_hull(const jeod::DynBody & dragon,
                                 const jeod::DynBody & iss,
                                 jeod::ContactSurface & iss_surface,
                                 const jeod::ContactSurface & dragon_surface)
{
    if(!hull_gate)
    {
        if(hull_facets_active >= 0)
        {
            /* Gate switched off at run time: evaluate every hull facet again. */
            for(unsigned int i = 0; i < iss_surface.facets_size; ++i)
            {
                jeod::ContactFacet * f = iss_surface.contact_facets[i];
                if(f->surface_type && f->surface_type->name == hull_gate_material)
                {
                    f->active = true;
                }
            }
            hull_facets_active = -1;
        }
        return;
    }
    if(!hull_gate_ready)
    {
        const unsigned int n = dragon_surface.facets_size;
        for(unsigned int i = 0; i < n; ++i)
        {
            v_add(hull_ref_struct, dragon_surface.contact_facets[i]->position, hull_ref_struct);
        }
        if(n > 0)
        {
            v_scale(hull_ref_struct, 1.0 / n, hull_ref_struct);
        }
        hull_reach_m = 0.0;
        for(unsigned int i = 0; i < n; ++i)
        {
            const jeod::ContactFacet * d = dragon_surface.contact_facets[i];
            double r[3];
            v_sub(d->position, hull_ref_struct, r);
            hull_reach_m = std::max(hull_reach_m, v_mag(r) + d->max_dimension);
        }
        hull_gate_ready = true;
    }

    double ref_I[3];
    point_position(dragon, hull_ref_struct, ref_I);
    int on = 0;
    for(unsigned int i = 0; i < iss_surface.facets_size; ++i)
    {
        jeod::ContactFacet * f = iss_surface.contact_facets[i];
        if(!f->surface_type || f->surface_type->name != hull_gate_material)
        {
            continue;
        }
        double f_I[3], d[3];
        point_position(iss, f->position, f_I);
        v_sub(f_I, ref_I, d);
        const double dist = v_mag(d);
        const double bound = hull_reach_m + f->max_dimension;
        if(f->active ? (dist > bound + hull_gate_off_m) : (dist < bound + hull_gate_on_m))
        {
            f->active = !f->active;
        }
        on += f->active ? 1 : 0;
    }
    hull_facets_active = on;
}

/* ---------------------------------------------------------------------------
** Sequencing (once per dynamics step)
** ------------------------------------------------------------------------- */
void DockingMechanism::update(double t,
                              double dt,
                              jeod::DynBody & dragon,
                              jeod::DynBody & ring,
                              jeod::DynBody & iss,
                              jeod::Contact & contact,
                              jeod::ContactSurface & iss_surface,
                              const jeod::ContactSurface & dragon_surface,
                              jeod::DynManager & dyn_manager,
                              jeod::BodyAttachMatrix & mate_attach,
                              jeod::BodyAttachMatrix & ring_attach,
                              jeod::BodyDetach & mate_detach)
{
    const int prev_mode = mode;

    double axial, lateral, angle, rel_speed;
    port_alignment(dragon, iss, axial, lateral, angle, rel_speed);

    ring_load_N = v_mag(ring_contact_force);
    peak_ring_load_N = std::max(peak_ring_load_N, ring_load_N);

    /* JEOD's contact is always on: the hull pairs (a few dozen) catch a
    ** collision anywhere on the station. It skips pairs inside one mass tree,
    ** so after hard mate the stack doesn't collide with itself. The ring's
    ** petal / rim contact (ring_contact) is evaluated from just before the ring
    ** reaches the ISS interface until the latches carry it (retraction on). */
    contact.active = true;
    const bool near_port = (std::fabs(axial) < contact_enable_range_m + ring_extend_m) && (lateral < 5.0);
    const bool want_ring =
        near_port && (mode == DOCK_STOWED || mode == DOCK_COMPLIANT || mode == DOCK_SOFT_CAPTURE);
    ring_contact_on = want_ring ? 1 : 0;

    gate_hull(dragon, iss, iss_surface, dragon_surface);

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
                mate_axial_m = axial;
                mate_lateral_m = lateral;
                mate_angle_rad = angle;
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
            if(release_cmd)
            {
                mode = DOCK_UNLATCHING;
                detach_queued = false;
            }
            break;

        case DOCK_UNLATCHING:
            /* Still joined until JEOD has carried out the detach, at the start of
            ** the next step: the switches must not report a release before it. */
            if(detach_queued)
            {
                if(dragon.get_root_body() == &dragon)
                {
                    mode = DOCK_SEPARATING;
                    release_t = t;
                    release_clearance_m = min_clearance_m = ring_clearance(ring, iss);
                }
                else if(t - mode_time > unlatch_time_s + 1.0 && detach_errors == 0)
                {
                    ++detach_errors;
                    std::printf("DockingMechanism: ERROR t=%.2f hooks open but the vehicles are still joined\n", t);
                }
            }
            else if(!release_cmd)
            {
                mode = DOCK_HARD_MATED; /* withdrawn in time: the hooks close again */
            }
            else if(t - mode_time >= unlatch_time_s)
            {
                /* The ring stays captive on Dragon. A detach is not performed
                ** unless marked active. */
                mate_detach.active = true;
                dyn_manager.add_body_action(mate_detach);
                detach_queued = true;
            }
            break;

        case DOCK_SEPARATING:
            min_clearance_m = std::min(min_clearance_m, ring_clearance(ring, iss));
            if(separation_speed_mps <= 0.0 && axial >= sep_stroke_m)
            {
                double wD_I[3], wT_I[3], w[3];
                mt_xv(dragon.structure.state.rot.T_parent_this, dragon.structure.state.rot.ang_vel_this, wD_I);
                mt_xv(iss.structure.state.rot.T_parent_this, iss.structure.state.rot.ang_vel_this, wT_I);
                v_sub(wD_I, wT_I, w);
                separation_speed_mps = rel_speed;
                separation_rate_rads = v_mag(w);
            }
            if(axial >= sep_clear_m)
            {
                mode = DOCK_SEPARATED;
                std::printf("DockingMechanism: t=%.2f SEPARATED (%.4f m/s, %.4f deg/s, clearance %.4f m at release, "
                            "%.4f m at least)\n",
                            t,
                            separation_speed_mps,
                            separation_rate_rads * 57.29578,
                            release_clearance_m,
                            min_clearance_m);
            }
            break;

        case DOCK_SEPARATED:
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

    /* Mechanism switches reported to flight software (SIMLINK_MECH_*). Ring
    ** contact: the ring is loaded or deflected off its rest pose, between first
    ** contact and hard mate. */
    mech_flags = 0;
    const bool hooked = mode == DOCK_HARD_MATED || mode == DOCK_UNLATCHING;
    if(mode == DOCK_SOFT_CAPTURE || mode == DOCK_RETRACTING || hooked)
    {
        mech_flags |= SIMLINK_MECH_CAPTURE;
    }
    if(mode != DOCK_STOWED && mode < DOCK_HARD_MATED &&
       (ring_load_N > contact_detect_N || v_mag(ring_disp) > 0.005 || v_mag(ring_tilt) > 0.005))
    {
        mech_flags |= SIMLINK_MECH_RING_CONTACT;
    }
    if(hooked)
    {
        mech_flags |= SIMLINK_MECH_HARD_MATE;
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
    v_scale(ring_contact_force, 0.0, ring_contact_force);
    if(mode >= DOCK_HARD_MATED)
    {
        /* The ring is part of Dragon from here on */
        if(mode == DOCK_SEPARATING)
        {
            separation_springs(dragon, iss);
        }
        return;
    }
    if(ring_contact_on)
    {
        ring_contact(ring, iss);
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

        /* ---- capture damping: Dragon vs the ISS, at the ring's rest point ----
        ** Equal and opposite at one point, so momentum is conserved. */
        if(mode == DOCK_SOFT_CAPTURE || mode == DOCK_RETRACTING)
        {
            double r_I[3], rest_T[3], T_I[3], T_v[3], u_I[3], u[3], wT_I[3], w_I[3], w[3];
            v_sub(rest_I, iss.structure.state.trans.position, r_I);
            m_xv(T_T_I, r_I, rest_T);
            point_state(iss, rest_T, T_I, T_v);
            v_sub(rest_v, T_v, u_I);
            m_xv(T_Rest_I, u_I, u);
            mt_xv(T_T_I, iss.structure.state.rot.ang_vel_this, wT_I);
            v_sub(wD_I, wT_I, w_I);
            m_xv(T_Rest_I, w_I, w);

            const double s = std::max(0.0, std::min(1.0, gain_blend));
            for(int i = 0; i < 3; ++i)
            {
                F[i] = -(cap_att_c[i] + s * (cap_lock_c[i] - cap_att_c[i])) * u[i];
                M[i] = -(cap_att_cr[i] + s * (cap_lock_cr[i] - cap_att_cr[i])) * w[i];
            }
            mt_xv(T_Rest_I, F, F_I); // on Dragon
            mt_xv(T_Rest_I, M, M_I);

            m_xv(T_D_I, F_I, F_D);
            m_xv(T_D_I, M_I, M_D);
            moment_about_cm(dragon, rest_p, F_D, tq);
            v_add(dragon_force, F_D, dragon_force);
            v_add(dragon_torque, M_D, dragon_torque);
            v_add(dragon_torque, tq, dragon_torque);

            double F_T[3], M_T[3];
            m_xv(T_T_I, F_I, F_T);
            m_xv(T_T_I, M_I, M_T);
            v_scale(F_T, -1.0, F_T);
            v_scale(M_T, -1.0, M_T);
            moment_about_cm(iss, rest_T, F_T, tq);
            v_add(iss_force, F_T, iss_force);
            v_add(iss_torque, M_T, iss_torque);
            v_add(iss_torque, tq, iss_torque);
        }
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

/* ---------------------------------------------------------------------------
** Separation springs: a push along the station's port axis, at Dragon's port
** centre, on both vehicles. Equal and opposite at one point, so momentum is
** conserved.
** ------------------------------------------------------------------------- */
void DockingMechanism::separation_springs(const jeod::DynBody & dragon, const jeod::DynBody & iss)
{
    const double(*T_D_I)[3] = dragon.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;

    double p_I[3], r_I[3], p_T[3], from_port[3], p_tp[3];
    point_position(dragon, chaser_port_pos, p_I);
    v_sub(p_I, iss.structure.state.trans.position, r_I);
    m_xv(T_T_I, r_I, p_T);
    v_sub(p_T, target_port_pos, from_port);
    mt_xv(target_port_T, from_port, p_tp);
    const double left = sep_stroke_m - p_tp[2];
    if(left <= 0.0)
    {
        return;
    }

    double push[3] = {0.0, 0.0, sep_k * left}, F_T[3], F_I[3];
    m_xv(target_port_T, push, F_T);
    mt_xv(T_T_I, F_T, F_I);
    m_xv(T_D_I, F_I, dragon_force);
    moment_about_cm(dragon, chaser_port_pos, dragon_force, dragon_torque);
    v_scale(F_T, -1.0, iss_force);
    moment_about_cm(iss, p_T, iss_force, iss_torque);
}

/* Smallest gap between the ring's capsules and the station's (< 0: overlap) */
double DockingMechanism::ring_clearance(const jeod::DynBody & ring, const jeod::DynBody & iss) const
{
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;
    const int nr = std::min(std::max(scs_ring_n, 0), RPOD_SCS_MAX);
    const int ni = std::min(std::max(scs_iss_n, 0), RPOD_SCS_MAX);
    double best = 1.0e9;
    for(int i = 0; i < nr; ++i)
    {
        double a[2][3], n[3], x[3];
        for(int e = 0; e < 2; ++e)
        {
            double p_I[3], d_I[3];
            point_position(ring, &scs_ring[i][3 * e], p_I);
            v_sub(p_I, iss.structure.state.trans.position, d_I);
            m_xv(T_T_I, d_I, a[e]);
        }
        for(int j = 0; j < ni; ++j)
        {
            const double * b = scs_iss[j];
            best = std::min(best, -capsule_overlap(a[0], a[1], scs_ring[i][6], b, b + 3, b[6], n, x));
        }
    }
    return best;
}

/* ---------------------------------------------------------------------------
** Soft-capture contact: every ring capsule against every ISS interface capsule
** ------------------------------------------------------------------------- */
void DockingMechanism::ring_contact(const jeod::DynBody & ring, const jeod::DynBody & iss)
{
    const double(*T_R_I)[3] = ring.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;
    const double * iss_o = iss.structure.state.trans.position;

    /* Ring capsules in ISS structural */
    const int nr = std::min(std::max(scs_ring_n, 0), RPOD_SCS_MAX);
    const int ni = std::min(std::max(scs_iss_n, 0), RPOD_SCS_MAX);
    double a[RPOD_SCS_MAX][2][3];
    for(int i = 0; i < nr; ++i)
    {
        for(int e = 0; e < 2; ++e)
        {
            double p_I[3], d_I[3];
            point_position(ring, &scs_ring[i][3 * e], p_I);
            v_sub(p_I, iss_o, d_I);
            m_xv(T_T_I, d_I, a[i][e]);
        }
    }

    for(int i = 0; i < nr; ++i)
    {
        double mid_a[3], half_a[3];
        for(int c = 0; c < 3; ++c)
        {
            mid_a[c] = 0.5 * (a[i][0][c] + a[i][1][c]);
            half_a[c] = a[i][1][c] - mid_a[c];
        }
        const double reach_a = v_mag(half_a) + scs_ring[i][6];
        for(int j = 0; j < ni; ++j)
        {
            const double * b = scs_iss[j];
            /* Quick reject: bounding spheres apart */
            double gap[3], half_b[3];
            for(int c = 0; c < 3; ++c)
            {
                gap[c] = mid_a[c] - 0.5 * (b[c] + b[c + 3]);
                half_b[c] = 0.5 * (b[c + 3] - b[c]);
            }
            const double reach = reach_a + v_mag(half_b) + b[6];
            if(v_dot(gap, gap) > reach * reach)
            {
                continue;
            }

            double n_T[3], x_T[3];
            const double overlap = capsule_overlap(a[i][0], a[i][1], scs_ring[i][6], b, b + 3, b[6], n_T, x_T);
            if(overlap <= 0.0)
            {
                continue;
            }

            /* The same point on both bodies, and its relative velocity */
            double x_I[3], vi_I[3], d_I[3], x_R[3], xr_I[3], vr_I[3], v_I[3], v_T[3];
            point_state(iss, x_T, x_I, vi_I);
            v_sub(x_I, ring.structure.state.trans.position, d_I);
            m_xv(T_R_I, d_I, x_R);
            point_state(ring, x_R, xr_I, vr_I);
            v_sub(vr_I, vi_I, v_I);
            m_xv(T_T_I, v_I, v_T);

            double F_T[3], F_I[3], F_R[3], tq[3];
            contact_force(overlap, n_T, v_T, scs_k, scs_damping, scs_mu, scs_slip_ref, F_T); // on the ring
            mt_xv(T_T_I, F_T, F_I);
            m_xv(T_R_I, F_I, F_R);
            moment_about_cm(ring, x_R, F_R, tq);
            v_add(ring_force, F_R, ring_force);
            v_add(ring_torque, tq, ring_torque);
            v_add(ring_contact_force, F_R, ring_contact_force);

            v_scale(F_T, -1.0, F_T);
            moment_about_cm(iss, x_T, F_T, tq);
            v_add(iss_force, F_T, iss_force);
            v_add(iss_torque, tq, iss_torque);
        }
    }
}

} // namespace rpod
