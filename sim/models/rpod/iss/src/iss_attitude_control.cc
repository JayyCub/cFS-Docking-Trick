/*******************************************************************************
PURPOSE:
    (ISS CMG attitude hold; see iss_attitude_control.hh.)
*******************************************************************************/

#include "../include/iss_attitude_control.hh"
#include "../../common/rpod_math.hh"

#include <algorithm>
#include <cmath>

namespace rpod
{

IssAttitudeControl::IssAttitudeControl()
    : active(1),
      torque_max(500.0),
      momentum_max(19000.0),
      saturated(0)
{
    m_identity(tea_T_L_T);
    for(int i = 0; i < 3; ++i)
    {
        /* ~0.01 rad/s bandwidth, ~0.7 damping on a 1e8 kg m^2 axis. */
        kp[i] = 1.0e4;
        kd[i] = 1.4e6;
        torque_struct[i] = att_err[i] = rate_err[i] = cmg_momentum[i] = 0.0;
    }
}

void IssAttitudeControl::set_tea_ypr(double yaw, double pitch, double roll)
{
    /* T_L_T for a 3-2-1 (yaw, pitch, roll) rotation from LVLH to the body. */
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cr = std::cos(roll), sr = std::sin(roll);
    /* T_T_L (LVLH -> body) */
    double T_T_L[3][3] = {{cp * cy, cp * sy, -sp},
                          {sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp},
                          {cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp}};
    m_transpose(T_T_L, tea_T_L_T);
}

void IssAttitudeControl::update(const jeod::DynBody & iss, double dt)
{
    saturated = 0;
    if(!active)
    {
        torque_struct[0] = torque_struct[1] = torque_struct[2] = 0.0;
        return;
    }

    const jeod::DynBody & root = *iss.get_root_body();
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;

    /* LVLH from the station's own CoM state (after docking: the stack's). */
    double T_I_L[3][3];
    lvlh_T_I_L(root.composite_body.state.trans.position, root.composite_body.state.trans.velocity, T_I_L);

    /* Held attitude: T_I_Tdes = T_I_L * T_L_T */
    double T_I_Tdes[3][3];
    m_xm(T_I_L, tea_T_L_T, T_I_Tdes);

    /* Error rotation from current to held, in body axes: T_T_Tdes = T_T_I * T_I_Tdes */
    double T_T_Tdes[3][3];
    m_xm(T_T_I, T_I_Tdes, T_T_Tdes);
    rotvec_from_T(T_T_Tdes, att_err);

    /* LVLH angular velocity (orbit rate about the orbit normal), body axes. */
    double h[3], w_LI_I[3], w_des[3];
    v_cross(root.composite_body.state.trans.position, root.composite_body.state.trans.velocity, h);
    const double r2 = v_dot(root.composite_body.state.trans.position, root.composite_body.state.trans.position);
    v_scale(h, 1.0 / r2, w_LI_I);
    m_xv(T_T_I, w_LI_I, w_des);

    const double * w = iss.structure.state.rot.ang_vel_this;
    v_sub(w_des, w, rate_err);

    /* Gyroscopic feed-forward w x (I w), with the stack's inertia about its CoM
    ** (good enough in structural axes: the ISS structural and composite axes
    ** are parallel). */
    double Iw[3], gyro[3];
    m_xv(root.mass.composite_properties.inertia, w, Iw);
    v_cross(w, Iw, gyro);

    double tq[3];
    for(int i = 0; i < 3; ++i)
    {
        tq[i] = kp[i] * att_err[i] + kd[i] * rate_err[i] + gyro[i];
        if(std::fabs(tq[i]) > torque_max)
        {
            tq[i] = std::copysign(torque_max, tq[i]);
            saturated = 1;
        }
    }

    /* The CMGs absorb the opposite of the torque they put on the vehicle. Once
    ** they are full they can't push any further in that direction. */
    double h_next[3];
    for(int i = 0; i < 3; ++i)
    {
        h_next[i] = cmg_momentum[i] - tq[i] * dt;
    }
    if(v_mag(h_next) > momentum_max)
    {
        saturated = 1;
        /* Only allow torque components that unload the CMGs. */
        for(int i = 0; i < 3; ++i)
        {
            if(tq[i] * cmg_momentum[i] < 0.0)
            {
                tq[i] = 0.0;
            }
            h_next[i] = cmg_momentum[i] - tq[i] * dt;
        }
    }
    v_copy(h_next, cmg_momentum);
    v_copy(tq, torque_struct);
}

} // namespace rpod
