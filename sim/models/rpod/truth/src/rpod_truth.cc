/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (RPOD truth quantities; see rpod_truth.hh.)
*******************************************************************************/

#include "../include/rpod_truth.hh"
#include "../../common/rpod_body.hh"
#include "../../common/rpod_math.hh"

#include <cmath>

namespace rpod
{

RpodTruth::RpodTruth()
    : axial_m(0.0),
      lateral_m(0.0),
      closing_mps(0.0),
      lateral_rate_mps(0.0),
      att_err_mag(0.0),
      mean_motion(0.0),
      altitude_m(0.0)
{
    for(int i = 0; i < 3; ++i)
    {
        chaser_port_pos[i] = target_port_pos[i] = 0.0;
        cp_pos_tp[i] = cp_vel_tp[i] = att_err[i] = rel_rate_cp[i] = 0.0;
        chaser_cm_L[i] = chaser_cm_vel_L[i] = chaser_origin_L[i] = iss_origin_L[i] = sun_dir_L[i] = 0.0;
    }
    m_identity(chaser_port_T);
    m_identity(target_port_T);
    for(int i = 0; i < 4; ++i)
    {
        q_L_B[i] = q_L_T[i] = (i == 3) ? 1.0 : 0.0;
    }
}

void RpodTruth::update(const jeod::DynBody & chaser, const jeod::DynBody & iss, const double sun_pos_I[3])
{
    const double(*T_B_I)[3] = chaser.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;

    /* ---------- port to port ---------- */
    PortRelState p;
    port_relative_state(chaser, iss, chaser_port_pos, chaser_port_T, target_port_pos, target_port_T, p);

    v_copy(p.pos_tp, cp_pos_tp);
    v_copy(p.vel_tp, cp_vel_tp);
    axial_m = cp_pos_tp[2];
    lateral_m = std::hypot(cp_pos_tp[0], cp_pos_tp[1]);
    closing_mps = -cp_vel_tp[2];
    lateral_rate_mps = (lateral_m > 1e-9) ? (cp_pos_tp[0] * cp_vel_tp[0] + cp_pos_tp[1] * cp_vel_tp[1]) / lateral_m : 0.0;

    v_copy(p.att_rotvec, att_err); // expressed in D (= CP when aligned)
    att_err_mag = v_mag(att_err);

    double wB_I[3], wrel_I[3];
    mt_xv(T_B_I, chaser.structure.state.rot.ang_vel_this, wB_I);
    v_sub(wB_I, p.w_target_I, wrel_I);
    double T_CP_I[3][3];
    m_transpose(p.T_I_CP, T_CP_I);
    m_xv(T_CP_I, wrel_I, rel_rate_cp);

    /* ---------- LVLH ---------- */
    const double * r_iss = iss.composite_body.state.trans.position;
    const double * v_iss = iss.composite_body.state.trans.velocity;
    double T_I_L[3][3], T_L_I[3][3];
    lvlh_T_I_L(r_iss, v_iss, T_I_L);
    m_transpose(T_I_L, T_L_I);

    double w_L_I[3];
    lvlh_rate_I(r_iss, v_iss, w_L_I);
    mean_motion = v_mag(w_L_I);
    altitude_m = std::sqrt(v_dot(r_iss, r_iss)) - RPOD_R_EARTH_EQ;

    double dcm[3], dcv[3], wxdr[3];
    v_sub(chaser.composite_body.state.trans.position, r_iss, dcm);
    v_sub(chaser.composite_body.state.trans.velocity, v_iss, dcv);
    v_cross(w_L_I, dcm, wxdr);
    v_sub(dcv, wxdr, dcv);
    m_xv(T_L_I, dcm, chaser_cm_L);
    m_xv(T_L_I, dcv, chaser_cm_vel_L);

    double T_L_B[3][3], T_L_T[3][3];
    m_xmt(T_L_I, T_B_I, T_L_B); // T_L_I * T_I_B, and T_I_B = (T_B_I)^T
    m_xmt(T_L_I, T_T_I, T_L_T);
    q_from_T(T_L_B, q_L_B);
    q_from_T(T_L_T, q_L_T);

    double d[3];
    v_sub(chaser.structure.state.trans.position, r_iss, d);
    m_xv(T_L_I, d, chaser_origin_L);
    v_sub(iss.structure.state.trans.position, r_iss, d);
    m_xv(T_L_I, d, iss_origin_L);

    double to_sun[3];
    v_sub(sun_pos_I, r_iss, to_sun);
    v_unit(to_sun, to_sun);
    m_xv(T_L_I, to_sun, sun_dir_L);
}

} // namespace rpod
