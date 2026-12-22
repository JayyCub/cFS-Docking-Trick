/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Rigid-body kinematics shared by the RPOD models that read JEOD body
     states: points fixed in a body, and the chaser docking port relative to
     the target docking port.

     Frames and conventions as in rpod_math.hh. Port frames (both right-handed,
     origin on the docking interface plane):
       TP  target port:  +Z out of the port, toward an approaching chaser
       CP  chaser port:  +Z out of the chaser's port
     Docked means CP coincides with TP rotated 180 deg about Y (frame D):
       X_CP = -X_TP, Y_CP = Y_TP, Z_CP = -Z_TP.)

ICG: (No)

LIBRARY DEPENDENCY:
    ()
*******************************************************************************/

#ifndef RPOD_BODY_HH
#define RPOD_BODY_HH

#ifndef SWIG
#include "dynamics/dyn_body/include/dyn_body.hh"

#include "rpod_math.hh"

namespace rpod
{

/* Inertial position of a point fixed in a body (structural coordinates). */
inline void point_position(const jeod::DynBody & b, const double p_struct[3], double pos_I[3])
{
    double d_I[3];
    mt_xv(b.structure.state.rot.T_parent_this, p_struct, d_I);
    v_add(b.structure.state.trans.position, d_I, pos_I);
}

/* Inertial position and velocity of a point fixed in a body (structural coords). */
inline void point_state(const jeod::DynBody & b, const double p_struct[3], double pos_I[3], double vel_I[3])
{
    const double(*T)[3] = b.structure.state.rot.T_parent_this;
    double d_I[3], w_I[3], wxr[3];
    mt_xv(T, p_struct, d_I);
    v_add(b.structure.state.trans.position, d_I, pos_I);
    mt_xv(T, b.structure.state.rot.ang_vel_this, w_I);
    v_cross(w_I, d_I, wxr);
    v_add(b.structure.state.trans.velocity, wxr, vel_I);
}

/* Chaser port relative to the target port. */
struct PortRelState
{
    double dr_I[3];        /* CP origin - TP origin, inertial components (m)                    */
    double dv_I[3];        /* its rate of change seen from the rotating target, inertial (m/s)   */
    double w_target_I[3];  /* target body angular velocity, inertial components (rad/s)          */
    double T_TP_I[3][3];   /* inertial -> target port axes                                       */
    double T_I_CP[3][3];   /* chaser port axes -> inertial                                       */
    double pos_tp[3];      /* dr_I in TP axes (m)                                                */
    double vel_tp[3];      /* dv_I in TP axes (m/s)                                              */
    double att_rotvec[3];  /* rotation vector, docked attitude D -> CP, in D (= CP when aligned)  */
};

inline void port_relative_state(const jeod::DynBody & chaser,
                                const jeod::DynBody & target,
                                const double cp_pos_struct[3],
                                const double T_struct_cp[3][3],
                                const double tp_pos_struct[3],
                                const double T_struct_tp[3][3],
                                PortRelState & out)
{
    const double(*T_B_I)[3] = chaser.structure.state.rot.T_parent_this;
    const double(*T_T_I)[3] = target.structure.state.rot.T_parent_this;

    double cp_I[3], cp_v_I[3], tp_I[3], tp_v_I[3];
    point_state(chaser, cp_pos_struct, cp_I, cp_v_I);
    point_state(target, tp_pos_struct, tp_I, tp_v_I);

    mt_xm(T_struct_tp, T_T_I, out.T_TP_I); // T_tp_struct * T_struct_I

    v_sub(cp_I, tp_I, out.dr_I);
    v_sub(cp_v_I, tp_v_I, out.dv_I);
    /* Rate seen from the rotating target: subtract w_T x dr. */
    double wxr[3];
    mt_xv(T_T_I, target.structure.state.rot.ang_vel_this, out.w_target_I);
    v_cross(out.w_target_I, out.dr_I, wxr);
    v_sub(out.dv_I, wxr, out.dv_I);

    m_xv(out.T_TP_I, out.dr_I, out.pos_tp);
    m_xv(out.T_TP_I, out.dv_I, out.vel_tp);

    /* Attitude error: T_D_CP with D = TP rotated 180 deg about Y. */
    double T_TP_CP[3][3], T_D_CP[3][3];
    mt_xm(T_B_I, T_struct_cp, out.T_I_CP); // T_I_B * T_B_cp
    m_xm(out.T_TP_I, out.T_I_CP, T_TP_CP);
    for(int j = 0; j < 3; ++j)
    {
        T_D_CP[0][j] = -T_TP_CP[0][j];
        T_D_CP[1][j] = T_TP_CP[1][j];
        T_D_CP[2][j] = -T_TP_CP[2][j];
    }
    rotvec_from_T(T_D_CP, out.att_rotvec);
}

} // namespace rpod
#endif /* SWIG */

#endif /* RPOD_BODY_HH */
