/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Chaser sensor hardware models; see chaser_sensors.hh.)
*******************************************************************************/

#include "../include/chaser_sensors.hh"
#include "../../common/rpod_body.hh"
#include "../../common/rpod_math.hh"

#include <algorithm>
#include <cmath>

/* The cFS ICD header, compiled unchanged (common_types.h comes from
** rpod/simlink/shim): the valid bits are the SimLink SIMLINK_SENSOR_* bits. */
#include "simlink_icd.h"

static_assert(RPOD_CAM_FEATURES == SIMLINK_CAM_FEATURES, "camera features: model and SimLink differ");

namespace rpod
{

ChaserSensors::ChaserSensors()
    : seed(1),
      gyro_noise(1.0e-5),
      dv_noise(1.0e-5),
      imu_fail(0),
      st_noise_cross(5.0e-5),
      st_noise_roll(4.0e-4),
      st_sun_excl(0.45),   // ~26 deg
      st_earth_excl(0.35), // ~20 deg beyond the limb
      st_fail(0),
      rps_range_min(0.3),
      rps_range_max(250.0),
      rps_fov_half(0.61), // 35 deg
      rps_pose_range(30.0),
      rps_range_sigma(0.005),
      rps_range_sigma_frac(0.001),
      rps_angle_sigma(5.0e-4),
      rps_pose_sigma(3.0e-3),
      rps_fail(0),
      cam_num_features(0),
      cam_sigma(2.0e-4),
      cam_focal_error(0.0),
      cam_fov_half(0.4363), // 25 deg
      cam_range_max(50.0),
      cam_sun_excl(0.5236), // 30 deg
      cam_fail(0),
      gps_common_sigma(3.0),
      gps_indep_sigma(0.5),
      gps_tau(300.0),
      gps_vel_sigma(0.02),
      gps_fail(0),
      iss_link_period(1.0),
      iss_att_sigma(3.5e-4),
      iss_att_tau(600.0),
      iss_att_white(3.5e-5),
      iss_link_fail(0),
      valid(0),
      st_head_used(-1),
      rps_range(0.0),
      rps_az(0.0),
      rps_el(0.0),
      cam_mask(0),
      cam_blind(0),
      gps_time(0.0),
      iss_time(0.0),
      true_range(0.0),
      true_az(0.0),
      true_el(0.0),
      last_iss_t(-1.0e30),
      next_iss_bcast(-1.0e30),
      last_gps_t(-1.0e30),
      n_imu(0.0, 1.0),
      n_st(0.0, 1.0),
      n_rps(0.0, 1.0),
      n_gps(0.0, 1.0),
      n_iss(0.0, 1.0),
      n_cam(0.0, 1.0)
{
    for(int i = 0; i < 3; ++i)
    {
        imu_pos_struct[i] = 0.0;
        gyro_bias[i] = 0.0;
        accel_bias[i] = 0.0;
        rps_pos_struct[i] = 0.0;
        cam_pos_struct[i] = 0.0;
        reflector_pos_iss[i] = 0.0;
        gyro_B[i] = dv_B[i] = true_dv_B[i] = 0.0;
        gps_pos_I[i] = gps_vel_I[i] = iss_pos_I[i] = iss_vel_I[i] = 0.0;
        dv_accum_B[i] = 0.0;
        gps_common_err[i] = gps_chaser_err[i] = gps_iss_err[i] = 0.0;
        iss_att_err[i] = 0.0;
    }
    m_identity(rps_T_struct_sensor);
    m_identity(cam_T_struct_sensor);
    for(int f = 0; f < RPOD_CAM_FEATURES; ++f)
    {
        cam_feature_iss[f][0] = cam_feature_iss[f][1] = cam_feature_iss[f][2] = 0.0;
        cam_xy[f][0] = cam_xy[f][1] = 0.0;
    }
    m_identity(target_port_T_iss_port);
    for(int h = 0; h < RPOD_ST_HEADS; ++h)
    {
        st_boresight_struct[h][0] = 0.0;
        st_boresight_struct[h][1] = 1.0;
        st_boresight_struct[h][2] = 0.0;
        st_head_blind[h] = 0;
    }
    st_q_I_B[0] = st_q_I_B[1] = st_q_I_B[2] = 0.0;
    st_q_I_B[3] = 1.0;
    rps_q_S_TP[0] = rps_q_S_TP[1] = rps_q_S_TP[2] = 0.0;
    rps_q_S_TP[3] = 1.0;
    iss_q_I_T[0] = iss_q_I_T[1] = iss_q_I_T[2] = 0.0;
    iss_q_I_T[3] = 1.0;
}

void ChaserSensors::initialize()
{
    /* Independent streams per device (each engine with its own
    ** distribution), so a fault, a blind star-tracker head or a change to one
    ** sensor's draws does not change another's noise sequence. The ISS link
    ** is seeded through a seed sequence so its stream cannot coincide with an
    ** integer-seeded device engine of another Monte Carlo seed. */
    rng_imu.seed(seed * 4u + 0u);
    rng_st.seed(seed * 4u + 1u);
    rng_rps.seed(seed * 4u + 2u);
    rng_gps.seed(seed * 4u + 3u);
    std::seed_seq iss_seq{seed, 4u};
    rng_iss.seed(iss_seq);
    std::seed_seq cam_seq{seed, 5u};
    rng_cam.seed(cam_seq);
    n_imu.reset();
    n_st.reset();
    n_rps.reset();
    n_gps.reset();
    n_iss.reset();
    n_cam.reset();

    /* Start the Gauss-Markov processes in steady state. */
    for(int i = 0; i < 3; ++i)
    {
        gps_common_err[i] = gps_common_sigma * n_gps(rng_gps);
        gps_chaser_err[i] = gps_indep_sigma * n_gps(rng_gps);
        gps_iss_err[i] = gps_indep_sigma * n_gps(rng_gps);
        iss_att_err[i] = iss_att_sigma * n_iss(rng_iss);
    }
}

void ChaserSensors::accumulate(const jeod::DynBody & chaser, double dt)
{
    /* After hard mate the chaser is a child in the ISS mass tree; the stack's
    ** root body carries the composite accelerations. */
    const jeod::DynBody & root = *chaser.get_root_body();

    const double(*T_B_I)[3] = chaser.structure.state.rot.T_parent_this;

    /* Non-gravitational acceleration at the stack CoM, inertial. */
    double a_I[3];
    v_copy(root.derivs.non_grav_accel, a_I);

    /* Rotation terms at the IMU: alpha x r + w x (w x r), about the stack CoM. */
    double w_B[3], w_I[3], alpha_I[3];
    v_copy(chaser.structure.state.rot.ang_vel_this, w_B);
    mt_xv(T_B_I, w_B, w_I);
    double alpha_root[3];
    mt_xv(root.composite_body.state.rot.T_parent_this, root.derivs.rot_accel, alpha_root);
    v_copy(alpha_root, alpha_I);

    double imu_I[3], r_I[3];
    point_position(chaser, imu_pos_struct, imu_I);
    v_sub(imu_I, root.composite_body.state.trans.position, r_I);

    double axr[3], wxr[3], wxwxr[3];
    v_cross(alpha_I, r_I, axr);
    v_cross(w_I, r_I, wxr);
    v_cross(w_I, wxr, wxwxr);
    v_add(a_I, axr, a_I);
    v_add(a_I, wxwxr, a_I);

    double a_B[3];
    m_xv(T_B_I, a_I, a_B);
    for(int i = 0; i < 3; ++i)
    {
        dv_accum_B[i] += a_B[i] * dt;
    }
}

void ChaserSensors::sample(double tt, double cycle_dt, const jeod::DynBody & chaser, const jeod::DynBody & iss,
                           const double sun_pos_I[3])
{
    valid = 0;

    const double(*T_B_I)[3] = chaser.structure.state.rot.T_parent_this; // inertial -> chaser structural
    const double(*T_T_I)[3] = iss.structure.state.rot.T_parent_this;    // inertial -> ISS structural
    double T_I_B[3][3];
    m_transpose(T_B_I, T_I_B);

    /* ---------------- IMU ---------------- */
    for(int i = 0; i < 3; ++i)
    {
        true_dv_B[i] = dv_accum_B[i];
        gyro_B[i] = chaser.structure.state.rot.ang_vel_this[i] + gyro_bias[i] + gyro_noise * n_imu(rng_imu);
        dv_B[i] = dv_accum_B[i] + accel_bias[i] * cycle_dt + dv_noise * n_imu(rng_imu);
        dv_accum_B[i] = 0.0;
    }
    if(!imu_fail)
    {
        valid |= SIMLINK_SENSOR_IMU;
    }

    /* ---------------- Star tracker ---------------- */
    {
        double chaser_I[3];
        v_copy(chaser.composite_body.state.trans.position, chaser_I);
        double to_sun[3], nadir[3];
        v_sub(sun_pos_I, chaser_I, to_sun);
        v_unit(to_sun, to_sun);
        v_unit(chaser_I, nadir);
        v_scale(nadir, -1.0, nadir);
        const double earth_ang_radius = std::asin(std::min(1.0, RPOD_R_EARTH_EQ / v_mag(chaser_I)));

        st_head_used = -1;
        for(int h = 0; h < RPOD_ST_HEADS; ++h)
        {
            double b_B[3], b_I[3];
            v_unit(st_boresight_struct[h], b_B);
            m_xv(T_I_B, b_B, b_I);
            const double sun_ang = std::acos(std::max(-1.0, std::min(1.0, v_dot(b_I, to_sun))));
            const double earth_ang = std::acos(std::max(-1.0, std::min(1.0, v_dot(b_I, nadir))));
            st_head_blind[h] = 0;
            if(sun_ang < st_sun_excl)
            {
                st_head_blind[h] = 1;
            }
            else if(earth_ang < earth_ang_radius + st_earth_excl)
            {
                st_head_blind[h] = 2;
            }
            if(!st_head_blind[h] && st_head_used < 0)
            {
                st_head_used = h;
            }
        }

        if(st_head_used >= 0 && !st_fail)
        {
            /* Noise: small about the cross-boresight axes, larger about the
            ** boresight (a star tracker's roll is its weak axis). */
            double bz[3], tmp[3] = {1.0, 0.0, 0.0}, bx[3], by[3];
            v_unit(st_boresight_struct[st_head_used], bz);
            if(std::fabs(v_dot(bz, tmp)) > 0.9)
            {
                tmp[0] = 0.0;
                tmp[1] = 1.0;
            }
            v_cross(tmp, bz, bx);
            v_unit(bx, bx);
            v_cross(bz, bx, by);
            const double nx = st_noise_cross * n_st(rng_st);
            const double ny = st_noise_cross * n_st(rng_st);
            const double nz = st_noise_roll * n_st(rng_st);
            double theta[3];
            for(int i = 0; i < 3; ++i)
            {
                theta[i] = nx * bx[i] + ny * by[i] + nz * bz[i];
            }
            double R[3][3], T_meas[3][3];
            T_from_rotvec(theta, R);
            m_xm(T_I_B, R, T_meas);
            q_from_T(T_meas, st_q_I_B);
            valid |= SIMLINK_SENSOR_ST;
        }
    }

    /* ---------------- LIDAR ---------------- */
    {
        double sensor_I[3], refl_I[3], los_I[3], los_B[3], los_S[3];
        point_position(chaser, rps_pos_struct, sensor_I);
        point_position(iss, reflector_pos_iss, refl_I);
        v_sub(refl_I, sensor_I, los_I);
        m_xv(T_B_I, los_I, los_B);
        mt_xv(rps_T_struct_sensor, los_B, los_S); // T_sensor_struct = T_struct_sensor^T
        const double range = v_mag(los_S);
        true_range = range;
        true_az = std::atan2(los_S[0], los_S[2]);
        true_el = (range > 0.0) ? std::asin(los_S[1] / range) : 0.0;
        const double off_axis = (range > 0.0) ? std::acos(std::max(-1.0, std::min(1.0, los_S[2] / range))) : M_PI;

        if(!rps_fail && range >= rps_range_min && range <= rps_range_max && off_axis <= rps_fov_half)
        {
            const double rs = std::hypot(rps_range_sigma, rps_range_sigma_frac * range);
            rps_range = range + rs * n_rps(rng_rps);
            rps_az = std::atan2(los_S[0], los_S[2]) + rps_angle_sigma * n_rps(rng_rps);
            rps_el = std::asin(los_S[1] / range) + rps_angle_sigma * n_rps(rng_rps);
            valid |= SIMLINK_SENSOR_RPS;

            if(range <= rps_pose_range)
            {
                /* T_S_TP = T_S_struct * T_struct_I * T_I_T * T_T_TP */
                double T_S_B[3][3], A[3][3], B[3][3], T_S_TP[3][3];
                m_transpose(rps_T_struct_sensor, T_S_B);
                m_xm(T_S_B, T_B_I, A);       // T_S_I
                mt_xm(T_T_I, target_port_T_iss_port, B); // T_I_TP = T_I_T * T_T_TP
                m_xm(A, B, T_S_TP);
                double theta[3] = {rps_pose_sigma * n_rps(rng_rps), rps_pose_sigma * n_rps(rng_rps),
                                   rps_pose_sigma * n_rps(rng_rps)};
                double R[3][3], T_meas[3][3];
                T_from_rotvec(theta, R);
                m_xm(T_S_TP, R, T_meas);
                q_from_T(T_meas, rps_q_S_TP);
                valid |= SIMLINK_SENSOR_RPS_POSE;
            }
        }
    }

    /* ---------------- Docking camera ---------------- */
    {
        double T_S_I[3][3], T_S_B[3][3], sensor_I[3], chaser_I[3], to_sun[3], sun_S[3], nadir[3];
        m_transpose(cam_T_struct_sensor, T_S_B);
        m_xm(T_S_B, T_B_I, T_S_I);
        point_position(chaser, cam_pos_struct, sensor_I);

        /* The Sun near the axis, unless the Earth hides it */
        v_copy(chaser.composite_body.state.trans.position, chaser_I);
        v_sub(sun_pos_I, chaser_I, to_sun);
        v_unit(to_sun, to_sun);
        v_unit(chaser_I, nadir);
        v_scale(nadir, -1.0, nadir);
        const double earth_radius = std::asin(std::min(1.0, RPOD_R_EARTH_EQ / v_mag(chaser_I)));
        const bool eclipsed = std::acos(std::max(-1.0, std::min(1.0, v_dot(to_sun, nadir)))) < earth_radius;
        m_xv(T_S_I, to_sun, sun_S);
        cam_blind = (!eclipsed && sun_S[2] > std::cos(cam_sun_excl)) ? 1 : 0;

        cam_mask = 0;
        for(int f = 0; f < RPOD_CAM_FEATURES; ++f)
        {
            /* Drawn for every feature every cycle, seen or not, so what is in
            ** view does not change the noise that follows */
            const double nx = cam_sigma * n_cam(rng_cam);
            const double ny = cam_sigma * n_cam(rng_cam);
            cam_xy[f][0] = cam_xy[f][1] = 0.0;
            if(f >= cam_num_features || cam_fail || cam_blind)
            {
                continue;
            }
            double feature_I[3], los_I[3], p[3];
            point_position(iss, cam_feature_iss[f], feature_I);
            v_sub(feature_I, sensor_I, los_I);
            m_xv(T_S_I, los_I, p);
            const double range = v_mag(p);
            if(range > 0.0 && range <= cam_range_max && p[2] >= range * std::cos(cam_fov_half))
            {
                cam_xy[f][0] = (1.0 + cam_focal_error) * p[0] / p[2] + nx;
                cam_xy[f][1] = (1.0 + cam_focal_error) * p[1] / p[2] + ny;
                cam_mask |= 1u << f;
            }
        }
        if(cam_mask != 0)
        {
            valid |= SIMLINK_SENSOR_CAM;
        }
    }

    /* ---------------- GPS (chaser) ---------------- */
    {
        const double dt = (last_gps_t > -1.0e29) ? std::max(0.0, tt - last_gps_t) : 0.0;
        last_gps_t = tt;
        const double phi = (gps_tau > 0.0) ? std::exp(-dt / gps_tau) : 0.0;
        const double q = std::sqrt(std::max(0.0, 1.0 - phi * phi));
        for(int i = 0; i < 3; ++i)
        {
            gps_common_err[i] = phi * gps_common_err[i] + q * gps_common_sigma * n_gps(rng_gps);
            gps_chaser_err[i] = phi * gps_chaser_err[i] + q * gps_indep_sigma * n_gps(rng_gps);
            gps_iss_err[i] = phi * gps_iss_err[i] + q * gps_indep_sigma * n_gps(rng_gps);
        }
        /* Drawn whether or not the receiver has a fix, so a GPS fault does not
        ** shift the GPS error stream (which the ISS broadcast shares). */
        double vel_noise[3];
        for(int i = 0; i < 3; ++i)
        {
            vel_noise[i] = gps_vel_sigma * n_gps(rng_gps);
        }
        if(!gps_fail)
        {
            gps_time = tt;
            for(int i = 0; i < 3; ++i)
            {
                gps_pos_I[i] = chaser.composite_body.state.trans.position[i] + gps_common_err[i] + gps_chaser_err[i];
                gps_vel_I[i] = chaser.composite_body.state.trans.velocity[i] + vel_noise[i];
            }
            valid |= SIMLINK_SENSOR_GPS;
        }
    }

    /* ---------------- ISS proximity-link broadcast ---------------- */
    if(tt >= next_iss_bcast - 1.0e-9)
    {
        next_iss_bcast = (next_iss_bcast < -1.0e29) ? tt + iss_link_period : next_iss_bcast + iss_link_period;
        if(!iss_link_fail)
        {
            iss_time = tt;
            for(int i = 0; i < 3; ++i)
            {
                iss_pos_I[i] = iss.composite_body.state.trans.position[i] + gps_common_err[i] + gps_iss_err[i];
                iss_vel_I[i] = iss.composite_body.state.trans.velocity[i] + gps_vel_sigma * n_iss(rng_iss);
            }
            /* The ISS's attitude knowledge error drifts slowly (its own
            ** estimator), with a little white noise on each broadcast. */
            const double dt_b = (last_iss_t > -1.0e29) ? std::max(0.0, tt - last_iss_t) : 0.0;
            last_iss_t = tt;
            const double phi_a = (iss_att_tau > 0.0) ? std::exp(-dt_b / iss_att_tau) : 0.0;
            const double q_a = std::sqrt(std::max(0.0, 1.0 - phi_a * phi_a));
            double T_I_T[3][3], R[3][3], T_meas[3][3], theta[3];
            for(int i = 0; i < 3; ++i)
            {
                iss_att_err[i] = phi_a * iss_att_err[i] + q_a * iss_att_sigma * n_iss(rng_iss);
                theta[i] = iss_att_err[i] + iss_att_white * n_iss(rng_iss);
            }
            m_transpose(T_T_I, T_I_T);
            T_from_rotvec(theta, R);
            m_xm(T_I_T, R, T_meas);
            q_from_T(T_meas, iss_q_I_T);
            valid |= SIMLINK_SENSOR_ISS_LINK;
        }
    }
}

} // namespace rpod
