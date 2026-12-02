/*******************************************************************************
PURPOSE:
    (RPOD truth quantities; see rpod_truth.hh.)
*******************************************************************************/

#include "../include/rpod_truth.hh"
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

/* Inertial position and velocity of a point fixed in a body (structural coords). */
static void point_state(const jeod::DynBody & b, const double p_struct[3], double pos_I[3], double vel_I[3])
{
    const double(*T)[3] = b.structure.state.rot.T_parent_this;
    double d_I[3], w_I[3], wxr[3];
    mt_xv(T, p_struct, d_I);
    v_add(b.structure.state.trans.position, d_I, pos_I);
    mt_xv(T, b.structure.state.rot.ang_vel_this, w_I);
    v_cross(w_I, d_I, wxr);
    v_add(b.structure.state.trans.velocity, wxr, vel_I);
}

void RpodTruth::update(const jeod::DynBody & chaser, const jeod::DynBody & iss, const double sun_pos_I[3])
{
    const double(*T_B_I)[3] = chaser.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;

    /* ---------- port to port ---------- */
    double cp_I[3], cp_v_I[3], tp_I[3], tp_v_I[3];
    point_state(chaser, chaser_port_pos, cp_I, cp_v_I);
    point_state(iss, target_port_pos, tp_I, tp_v_I);

    double T_TP_I[3][3];
    mt_xm(target_port_T, T_T_I, T_TP_I); // T_tp_isss * T_isss_I

    double dr_I[3], dv_I[3];
    v_sub(cp_I, tp_I, dr_I);
    v_sub(cp_v_I, tp_v_I, dv_I);
    /* Rate seen from the rotating ISS: subtract w_T x dr. */
    double wT_I[3], wxr[3];
    mt_xv(T_T_I, iss.structure.state.rot.ang_vel_this, wT_I);
    v_cross(wT_I, dr_I, wxr);
    v_sub(dv_I, wxr, dv_I);

    m_xv(T_TP_I, dr_I, cp_pos_tp);
    m_xv(T_TP_I, dv_I, cp_vel_tp);
    axial_m = cp_pos_tp[2];
    lateral_m = std::hypot(cp_pos_tp[0], cp_pos_tp[1]);
    closing_mps = -cp_vel_tp[2];
    lateral_rate_mps = (lateral_m > 1e-9) ? (cp_pos_tp[0] * cp_vel_tp[0] + cp_pos_tp[1] * cp_vel_tp[1]) / lateral_m : 0.0;

    /* Attitude error: T_D_CP with D = TP rotated 180 deg about Y. */
    double T_I_CP[3][3], T_TP_CP[3][3];
    mt_xm(T_B_I, chaser_port_T, T_I_CP); // T_I_B * T_B_cp
    m_xm(T_TP_I, T_I_CP, T_TP_CP);
    double T_D_CP[3][3];
    for(int j = 0; j < 3; ++j)
    {
        T_D_CP[0][j] = -T_TP_CP[0][j];
        T_D_CP[1][j] = T_TP_CP[1][j];
        T_D_CP[2][j] = -T_TP_CP[2][j];
    }
    rotvec_from_T(T_D_CP, att_err); // expressed in D (= CP when aligned)
    att_err_mag = v_mag(att_err);

    double wB_I[3], wrel_I[3];
    mt_xv(T_B_I, chaser.structure.state.rot.ang_vel_this, wB_I);
    v_sub(wB_I, wT_I, wrel_I);
    double T_CP_I[3][3];
    m_transpose(T_I_CP, T_CP_I);
    m_xv(T_CP_I, wrel_I, rel_rate_cp);

    /* ---------- LVLH ---------- */
    const double * r_iss = iss.composite_body.state.trans.position;
    const double * v_iss = iss.composite_body.state.trans.velocity;
    double T_I_L[3][3], T_L_I[3][3];
    lvlh_T_I_L(r_iss, v_iss, T_I_L);
    m_transpose(T_I_L, T_L_I);

    double h[3], w_L_I[3];
    v_cross(r_iss, v_iss, h);
    const double r2 = v_dot(r_iss, r_iss);
    v_scale(h, 1.0 / r2, w_L_I);
    mean_motion = v_mag(w_L_I);
    altitude_m = std::sqrt(r2) - 6378137.0;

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
