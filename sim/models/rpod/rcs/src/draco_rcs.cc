/*******************************************************************************
PURPOSE:
    (Dragon Draco RCS hardware model; see draco_rcs.hh.)
*******************************************************************************/

#include "../include/draco_rcs.hh"
#include "../../common/rpod_math.hh"

#include <algorithm>
#include <cmath>
#include <random>

namespace rpod
{

static const double G0 = 9.80665; // m/s^2, standard gravity (Isp definition)

DracoRcs::DracoRcs()
    : num_thrusters(16),
      thrust_N(400.0),
      isp_s(300.0),
      rise_time_s(0.004),
      tail_off_s(0.008),
      seed(1),
      thrust_scale_sigma(0.0),
      misalign_sigma_rad(0.0),
      commands_received(0),
      commands_rejected(0),
      mdot_kgs(0.0),
      prop_used_kg(0.0),
      impulse_Ns(0.0)
{
    for(int i = 0; i < RPOD_RCS_MAX_THRUSTERS; ++i)
    {
        pos_struct[i][0] = pos_struct[i][1] = pos_struct[i][2] = 0.0;
        dir_struct[i][0] = dir_struct[i][1] = 0.0;
        dir_struct[i][2] = 1.0;
        enabled[i] = 1;
        thrust_scale[i] = 1.0;
        dir_actual[i][0] = dir_actual[i][1] = 0.0;
        dir_actual[i][2] = 1.0;
        valve_open_t[i] = -1.0e9;
        valve_close_t[i] = -1.0e9;
        level[i] = 0.0;
    }
    force_struct[0] = force_struct[1] = force_struct[2] = 0.0;
    torque_struct[0] = torque_struct[1] = torque_struct[2] = 0.0;
}

void DracoRcs::initialize()
{
    num_thrusters = std::max(0, std::min(num_thrusters, RPOD_RCS_MAX_THRUSTERS));

    std::mt19937 rng(seed);
    std::normal_distribution<double> n01(0.0, 1.0);

    for(int i = 0; i < num_thrusters; ++i)
    {
        double d[3];
        v_unit(dir_struct[i], d);

        thrust_scale[i] = 1.0 + thrust_scale_sigma * n01(rng);

        /* Misalign: rotate the nozzle axis by a small random rotation about an
        ** axis perpendicular to it. */
        double tilt_axis[3] = {n01(rng), n01(rng), n01(rng)};
        double along = v_dot(tilt_axis, d);
        double perp[3] = {tilt_axis[0] - along * d[0], tilt_axis[1] - along * d[1], tilt_axis[2] - along * d[2]};
        v_unit(perp, perp);
        const double tilt = misalign_sigma_rad * n01(rng);
        double rv[3];
        v_scale(perp, tilt, rv);
        double R[3][3];
        T_from_rotvec(rv, R);
        m_xv(R, d, dir_actual[i]);
    }
}

void DracoRcs::command(const double on_time_s[RPOD_RCS_MAX_THRUSTERS], double t_now)
{
    ++commands_received;
    for(int i = 0; i < num_thrusters; ++i)
    {
        const double on = on_time_s[i];
        if(!std::isfinite(on) || on < 0.0)
        {
            ++commands_rejected;
            continue;
        }
        if(on <= 0.0 || !enabled[i])
        {
            /* A zero on-time does not cut short a pulse that is still tailing off. */
            continue;
        }
        valve_open_t[i] = t_now;
        valve_close_t[i] = t_now + on;
    }
}

void DracoRcs::close_all(double t_now)
{
    for(int i = 0; i < num_thrusters; ++i)
    {
        if(valve_close_t[i] > t_now)
        {
            valve_close_t[i] = std::max(t_now, valve_open_t[i]);
        }
    }
}

/* Thrust fraction at time t for thruster i: linear rise after open, linear tail
** off after close (from whatever level it had reached). */
static double level_at(double t, double t_open, double t_close, double rise, double tail)
{
    if(t < t_open)
    {
        return 0.0;
    }
    auto rising = [&](double tt) { return (rise > 0.0) ? std::min(1.0, (tt - t_open) / rise) : 1.0; };
    if(t <= t_close)
    {
        return rising(t);
    }
    const double at_close = rising(t_close);
    if(tail <= 0.0)
    {
        return 0.0;
    }
    return std::max(0.0, at_close * (1.0 - (t - t_close) / tail));
}

double DracoRcs::average_level(int i, double t0, double t1) const
{
    /* The profile is piecewise linear, so Simpson on a fine grid is exact to
    ** well below a micro-newton-second; 16 panels per step. */
    const int n = 16;
    const double h = (t1 - t0) / n;
    double sum = 0.0;
    for(int k = 0; k <= n; ++k)
    {
        const double w = (k == 0 || k == n) ? 1.0 : ((k % 2) ? 4.0 : 2.0);
        sum += w * level_at(t0 + k * h, valve_open_t[i], valve_close_t[i], rise_time_s, tail_off_s);
    }
    return sum * h / 3.0 / (t1 - t0);
}

void DracoRcs::update(double t, double dt, const double com_struct[3])
{
    force_struct[0] = force_struct[1] = force_struct[2] = 0.0;
    torque_struct[0] = torque_struct[1] = torque_struct[2] = 0.0;
    double total_thrust = 0.0;

    for(int i = 0; i < num_thrusters; ++i)
    {
        level[i] = (dt > 0.0 && enabled[i]) ? average_level(i, t, t + dt) : 0.0;
        if(level[i] <= 0.0)
        {
            continue;
        }
        const double f = thrust_N * thrust_scale[i] * level[i];
        double F[3], r[3], tq[3];
        v_scale(dir_actual[i], f, F);
        v_sub(pos_struct[i], com_struct, r);
        v_cross(r, F, tq);
        v_add(force_struct, F, force_struct);
        v_add(torque_struct, tq, torque_struct);
        total_thrust += f;
    }

    mdot_kgs = total_thrust / (isp_s * G0);
    prop_used_kg += mdot_kgs * dt;
    impulse_Ns += total_thrust * dt;
}

} // namespace rpod
