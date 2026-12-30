/* SPDX-License-Identifier: Apache-2.0 */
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
static const double MAX_VALVE_DELAY = 0.1; // s, half a command cycle: at most two pulses overlap
static const double LONG_AGO = -1.0e9;     // s, no pulse

/* The variable server can write anything, so limit what it wrote. */
static double limited(double v, double hi)
{
    return std::isfinite(v) ? std::max(0.0, std::min(hi, v)) : 0.0;
}

DracoRcs::DracoRcs()
    : num_thrusters(16),
      thrust_N(400.0),
      isp_s(300.0),
      rise_time_s(0.004),
      tail_off_s(0.008),
      isol_travel_s(0.05),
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
        health[i] = 1.0;
        thrust_scale[i] = 1.0;
        dir_actual[i][0] = dir_actual[i][1] = 0.0;
        dir_actual[i][2] = 1.0;
        stuck_open[i] = 0;
        isol_stuck[i] = isol_closed[i] = 0;
        isol_move_t[i] = LONG_AGO;
        open_delay_s[i] = close_delay_s[i] = 0.0;
        valve_open_t[i] = valve_close_t[i] = LONG_AGO;
        prev_open_t[i] = prev_close_t[i] = LONG_AGO;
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
        const double open_delay = limited(open_delay_s[i], MAX_VALVE_DELAY);
        const double close_delay = limited(close_delay_s[i], MAX_VALVE_DELAY);
        const double t_open = t_now + open_delay;
        const double t_close = t_now + on + close_delay;
        if(t_close <= t_open)
        {
            continue; // told to close before it had opened
        }
        prev_open_t[i] = prev_close_t[i] = LONG_AGO;
        if(open_delay > 0.0 || close_delay > 0.0)
        {
            if(valve_close_t[i] >= t_open)
            {
                valve_close_t[i] = std::max(valve_close_t[i], t_close); // it never shut
                continue;
            }
            prev_open_t[i] = valve_open_t[i];
            prev_close_t[i] = valve_close_t[i];
        }
        valve_open_t[i] = t_open;
        valve_close_t[i] = t_close;
    }
}

void DracoRcs::isolate(unsigned int mask, double t_now)
{
    for(int i = 0; i < num_thrusters; ++i)
    {
        const int closed = static_cast<int>((mask >> i) & 1u);
        if(closed != isol_closed[i] && !isol_stuck[i])
        {
            isol_closed[i] = closed;
            isol_move_t[i] = t_now + std::max(0.0, isol_travel_s);
        }
    }
}

bool DracoRcs::isolated(int i, double t) const
{
    return (t >= isol_move_t[i]) ? isol_closed[i] != 0 : isol_closed[i] == 0;
}

void DracoRcs::close_all(double t_now)
{
    for(int i = 0; i < num_thrusters; ++i)
    {
        const double t_shut = t_now + limited(close_delay_s[i], MAX_VALVE_DELAY);
        if(valve_close_t[i] > t_shut)
        {
            valve_close_t[i] = std::max(t_shut, valve_open_t[i]);
        }
    }
}

/* Integral over [a, b] of the straight line through (x0, l0) and (x1, l1),
** restricted to [x0, x1]. */
static double line_integral(double a, double b, double x0, double x1, double l0, double l1)
{
    const double lo = std::max(a, x0);
    const double hi = std::min(b, x1);
    if(hi <= lo)
    {
        return 0.0;
    }
    const double slope = (l1 - l0) / (x1 - x0);
    return (hi - lo) * (l0 + slope * (0.5 * (lo + hi) - x0));
}

/* Average thrust fraction of one pulse over [t0, t1], exactly.
**
** The thrust profile of one pulse is piecewise linear: a linear rise from
** valve open (reaching full thrust after rise_time_s, or the level reached
** if the valve closes first), full thrust until close, then a linear tail-off
** from that level to zero over tail_off_s. The integral is the sum of each
** linear piece's integral over its overlap with the step.
**
** (Earlier versions used a 16-panel Simpson rule per step. Simpson is not
** exact across the slope kinks at rise end, close and tail end: up to about
** 1.4e-3 N s per pulse, ~0.02 % of the 8 N s minimum impulse bit, and 17
** profile evaluations per thruster per step, valves closed or not.) */
double DracoRcs::average_level(double t_open, double t_close, double t0, double t1) const
{
    const double rise = rise_time_s;
    const double tail = tail_off_s;
    const double t_end = (tail > 0.0) ? t_close + tail : t_close;
    if(t1 <= t_open || t0 >= t_end)
    {
        return 0.0; // valve shut and thrust gone for the whole step
    }

    double sum = 0.0;
    /* rise, up to full thrust or to close */
    double plateau_start = t_open;
    double level_close = 1.0;
    if(rise > 0.0)
    {
        const double rise_end = std::min(t_open + rise, t_close);
        level_close = std::min(1.0, (t_close - t_open) / rise);
        if(rise_end > t_open)
        {
            sum += line_integral(t0, t1, t_open, rise_end, 0.0, (rise_end - t_open) / rise);
        }
        plateau_start = t_open + rise;
    }
    /* full thrust */
    if(t_close > plateau_start)
    {
        sum += line_integral(t0, t1, plateau_start, t_close, 1.0, 1.0);
    }
    /* tail-off from the level reached at close */
    if(tail > 0.0)
    {
        sum += line_integral(t0, t1, t_close, t_end, level_close, 0.0);
    }
    return sum / (t1 - t0);
}

void DracoRcs::update(double t, double dt, const double com_struct[3])
{
    force_struct[0] = force_struct[1] = force_struct[2] = 0.0;
    torque_struct[0] = torque_struct[1] = torque_struct[2] = 0.0;
    double total_thrust = 0.0;

    for(int i = 0; i < num_thrusters; ++i)
    {
        /* Keep the limited values: what is reported is what is flown. */
        health[i] = limited(health[i], 1.0);
        open_delay_s[i] = limited(open_delay_s[i], MAX_VALVE_DELAY);
        close_delay_s[i] = limited(close_delay_s[i], MAX_VALVE_DELAY);
        double open = 0.0;
        if(dt > 0.0 && enabled[i] && !isolated(i, t))
        {
            open = stuck_open[i] ? 1.0
                                 : std::min(1.0, average_level(prev_open_t[i], prev_close_t[i], t, t + dt) +
                                                     average_level(valve_open_t[i], valve_close_t[i], t, t + dt));
        }
        level[i] = health[i] * open;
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
