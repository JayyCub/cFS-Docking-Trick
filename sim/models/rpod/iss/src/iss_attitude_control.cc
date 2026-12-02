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
      auto_tea(1),
      tea_update_s(10.0),
      desat_start(0.8),
      desat_gain(0.01),
      desat_torque_max(200.0),
      saturated(0),
      desat_active(0),
      tea_age(1.0e30)
{
    m_identity(tea_T_L_T);
    for(int i = 0; i < 3; ++i)
    {
        /* ~0.01 rad/s bandwidth, ~0.7 damping on a 1e8 kg m^2 axis. */
        kp[i] = 1.0e4;
        kd[i] = 1.4e6;
        torque_struct[i] = att_err[i] = rate_err[i] = cmg_momentum[i] = desat_torque[i] = 0.0;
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

/* Symmetric 3x3 eigen-decomposition by cyclic Jacobi rotations. Columns of V
** are the eigenvectors. */
static void jacobi3(const double A_in[3][3], double V[3][3], double w[3])
{
    double A[3][3];
    for(int i = 0; i < 3; ++i)
    {
        for(int j = 0; j < 3; ++j)
        {
            A[i][j] = A_in[i][j];
            V[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for(int sweep = 0; sweep < 50; ++sweep)
    {
        const double off = std::fabs(A[0][1]) + std::fabs(A[0][2]) + std::fabs(A[1][2]);
        if(off < 1e-12 * (std::fabs(A[0][0]) + std::fabs(A[1][1]) + std::fabs(A[2][2])))
        {
            break;
        }
        for(int p = 0; p < 2; ++p)
        {
            for(int q = p + 1; q < 3; ++q)
            {
                if(A[p][q] == 0.0)
                {
                    continue;
                }
                const double theta = 0.5 * std::atan2(2.0 * A[p][q], A[q][q] - A[p][p]);
                const double c = std::cos(theta), s = std::sin(theta);
                for(int k = 0; k < 3; ++k)
                {
                    const double akp = A[k][p], akq = A[k][q];
                    A[k][p] = c * akp - s * akq;
                    A[k][q] = s * akp + c * akq;
                }
                for(int k = 0; k < 3; ++k)
                {
                    const double apk = A[p][k], aqk = A[q][k];
                    A[p][k] = c * apk - s * aqk;
                    A[q][k] = s * apk + c * aqk;
                }
                for(int k = 0; k < 3; ++k)
                {
                    const double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    for(int i = 0; i < 3; ++i)
    {
        w[i] = A[i][i];
    }
}

/* Gravity-gradient (and orbit-rate gyroscopic) equilibrium in LVLH: the
** principal axes on the LVLH axes. Each structural axis is matched with the
** principal axis nearest to the current target, so the station never "flips"
** to a different but equivalent ordering. */
void IssAttitudeControl::retrim_tea(const double inertia[3][3])
{
    double V[3][3], w[3];
    jacobi3(inertia, V, w);

    /* Current target body axes of LVLH x, y, z: columns of T_T_L = tea^T */
    double T_T_L[3][3];
    m_transpose(tea_T_L_T, T_T_L);

    double R[3][3]; // columns: principal axis assigned to LVLH x, y, z (body components)
    bool used[3] = {false, false, false};
    for(int a = 0; a < 3; ++a)
    {
        int best = -1;
        double bestdot = -1.0;
        for(int e = 0; e < 3; ++e)
        {
            if(used[e])
            {
                continue;
            }
            const double d = std::fabs(T_T_L[0][a] * V[0][e] + T_T_L[1][a] * V[1][e] + T_T_L[2][a] * V[2][e]);
            if(d > bestdot)
            {
                bestdot = d;
                best = e;
            }
        }
        used[best] = true;
        const double sgn =
            (T_T_L[0][a] * V[0][best] + T_T_L[1][a] * V[1][best] + T_T_L[2][a] * V[2][best]) < 0.0 ? -1.0 : 1.0;
        for(int i = 0; i < 3; ++i)
        {
            R[i][a] = sgn * V[i][best];
        }
    }
    /* Keep it a proper rotation. */
    double c[3];
    double x[3] = {R[0][0], R[1][0], R[2][0]}, y[3] = {R[0][1], R[1][1], R[2][1]};
    v_cross(x, y, c);
    for(int i = 0; i < 3; ++i)
    {
        R[i][2] = c[i];
    }
    m_transpose(R, tea_T_L_T); // T_L_T = (T_T_L)^T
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

    if(auto_tea)
    {
        tea_age += dt;
        if(tea_age >= tea_update_s)
        {
            retrim_tea(root.mass.composite_properties.inertia);
            tea_age = 0.0;
        }
    }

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

    /* Thruster desaturation: the thrusters torque the vehicle by -k h; the
    ** attitude loop answers with the opposite CMG torque, which is what drains
    ** the stored momentum. */
    const double hmag = v_mag(cmg_momentum);
    desat_active = (hmag > desat_start * momentum_max) || (desat_active && hmag > 0.5 * desat_start * momentum_max);
    for(int i = 0; i < 3; ++i)
    {
        double d = desat_active ? -desat_gain * cmg_momentum[i] : 0.0;
        if(std::fabs(d) > desat_torque_max)
        {
            d = std::copysign(desat_torque_max, d);
        }
        desat_torque[i] = d;
        torque_struct[i] = tq[i] + d;
    }
}

} // namespace rpod
