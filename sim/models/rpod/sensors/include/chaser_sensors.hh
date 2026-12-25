/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Chaser avionics sensor "hardware" models, sampled from JEOD truth once per
     GNC cycle, plus the ISS proximity-link broadcast.

       IMU          gyro (inertial rate + constant bias + white noise) and
                    accelerometer delta-v integrated over the cycle at the IMU
                    location (non-gravitational acceleration, lever-arm terms
                    included, bias + white noise per cycle)
       Star tracker two optical heads; a head is blind while the Sun or the
                    Earth's limb is inside its exclusion cone; the assembly
                    reports inertial attitude q_I_B from a valid head
       LIDAR        range / azimuth / elevation to the ISS port reflector, and
                    a 6-DOF pose solution of the target port inside its pose
                    range; field of view and range limits
       Camera       docking camera: the direction to each of up to eight known
                    features on the ISS port, as an image processor would
                    report them. Pinhole geometry with per-feature noise, a
                    fixed focal-length error, field of view, range, and
                    blinding by the Sun. Represents neither images nor image
                    processing: no pixels, exposure, lens distortion left
                    after calibration, darkness, processing delay, hidden or
                    confused features
       GPS          chaser CoM J2000 position / velocity with first-order
                    Gauss-Markov errors (part common with the ISS receiver,
                    so relative GPS is better than absolute)
       ISS link     the ISS's own navigated state vector and attitude,
                    broadcast at a fixed rate

     Every random process uses its own seeded generator, so runs repeat.

     Configuration: Modified_data/hardware.py (and dispersions.py) set every
     configuration value and are the source of truth; the constructor values
     are only fallbacks for a bare instance and are not kept in step with
     them.)

ASSUMPTIONS AND LIMITATIONS:
    ((GPS is modelled as a navigation-solution output, not pseudoranges.)
     (No LIDAR occlusion by structure; no GPS multipath near the ISS.))

LIBRARY DEPENDENCY:
    ((../src/chaser_sensors.cc))
*******************************************************************************/

#ifndef RPOD_CHASER_SENSORS_HH
#define RPOD_CHASER_SENSORS_HH

#include "dynamics/dyn_body/include/dyn_body.hh"

#ifndef SWIG
#include <random>
#endif

namespace rpod
{

#define RPOD_ST_HEADS 2
#define RPOD_CAM_FEATURES 8 /* SIMLINK_CAM_FEATURES; the .cc checks */

class ChaserSensors
{
public:
    ChaserSensors();

    /* ===== configuration ===== */
    unsigned int seed; //!< trick_units(--)

    /* IMU */
    double imu_pos_struct[3];      //!< trick_units(m) IMU location, chaser structural
    double gyro_bias[3];           //!< trick_units(rad/s) constant, unknown to FSW
    double gyro_noise;             //!< trick_units(rad/s) 1-sigma per sample
    double accel_bias[3];          //!< trick_units(m/s2) constant, unknown to FSW
    double dv_noise;               //!< trick_units(m/s) 1-sigma per cycle
    int imu_fail;                  //!< trick_units(--) fault injection: 1 = no output

    /* Star tracker heads (boresight +Z of each head frame) */
    double st_boresight_struct[RPOD_ST_HEADS][3]; //!< trick_units(--)
    double st_noise_cross;                        //!< trick_units(rad) 1-sigma, about cross-boresight axes
    double st_noise_roll;                         //!< trick_units(rad) 1-sigma, about the boresight
    double st_sun_excl;                           //!< trick_units(rad) Sun exclusion half-angle
    double st_earth_excl;                         //!< trick_units(rad) Earth-limb exclusion margin
    int st_fail;                                  //!< trick_units(--) fault injection

    /* LIDAR (relative-pose sensor), boresight +Z of its frame */
    double rps_pos_struct[3];          //!< trick_units(m) sensor origin, chaser structural
    double rps_T_struct_sensor[3][3];  //!< trick_units(--) T_struct_sensor
    double reflector_pos_iss[3];       //!< trick_units(m) port reflector, ISS structural
    double target_port_T_iss_port[3][3]; //!< trick_units(--) T_isss_tp: target port axes in ISS structural
    double rps_range_min;              //!< trick_units(m)
    double rps_range_max;              //!< trick_units(m)
    double rps_fov_half;               //!< trick_units(rad)
    double rps_pose_range;             //!< trick_units(m) pose solution only inside this
    double rps_range_sigma;            //!< trick_units(m)
    double rps_range_sigma_frac;       //!< trick_units(--)
    double rps_angle_sigma;            //!< trick_units(rad)
    double rps_pose_sigma;             //!< trick_units(rad)
    int rps_fail;                      //!< trick_units(--)

    /* Docking camera, optical axis +Z of its frame */
    double cam_pos_struct[3];         //!< trick_units(m) optical centre, chaser structural
    double cam_T_struct_sensor[3][3]; //!< trick_units(--) T_struct_sensor
    int cam_num_features;             //!< trick_units(--)
    double cam_feature_iss[RPOD_CAM_FEATURES][3]; //!< trick_units(m) features on the port, ISS structural
    double cam_sigma;                 //!< trick_units(--) 1-sigma of x/z and y/z of a feature
    double cam_focal_error;           //!< trick_units(--) fixed scale error of every x/z and y/z
    double cam_fov_half;              //!< trick_units(rad)
    double cam_range_max;             //!< trick_units(m) to the feature
    double cam_sun_excl;              //!< trick_units(rad) blind with the Sun this close to the axis
    int cam_fail;                     //!< trick_units(--) fault injection

    /* GPS (chaser) and ISS broadcast */
    double gps_common_sigma;    //!< trick_units(m) shared constellation/ephemeris error
    double gps_indep_sigma;     //!< trick_units(m) receiver-specific error
    double gps_tau;             //!< trick_units(s) Gauss-Markov correlation time
    double gps_vel_sigma;       //!< trick_units(m/s) white velocity noise
    int gps_fail;               //!< trick_units(--)
    double iss_link_period;     //!< trick_units(s) broadcast interval
    double iss_att_sigma;       //!< trick_units(rad) ISS attitude knowledge error, slowly varying (1-sigma)
    double iss_att_tau;         //!< trick_units(s) its correlation time
    double iss_att_white;       //!< trick_units(rad) plus white noise per broadcast
    int iss_link_fail;          //!< trick_units(--)

    /* ===== outputs (latest sample) ===== */
    unsigned int valid;         //!< trick_units(--) SIMLINK_SENSOR_* bits
    double gyro_B[3];           //!< trick_units(rad/s)
    double dv_B[3];             //!< trick_units(m/s) over the cycle that just ended
    double st_q_I_B[4];         //!< trick_units(--) Hamilton x,y,z,w
    int st_head_used;           //!< trick_units(--) -1 none
    int st_head_blind[RPOD_ST_HEADS]; //!< trick_units(--) 1 sun, 2 earth
    double rps_range;           //!< trick_units(m)
    double rps_az;              //!< trick_units(rad)
    double rps_el;              //!< trick_units(rad)
    double rps_q_S_TP[4];       //!< trick_units(--)
    double cam_xy[RPOD_CAM_FEATURES][2]; //!< trick_units(--) x/z, y/z of each feature seen, 0 otherwise
    unsigned int cam_mask;      //!< trick_units(--) bit i = feature i seen
    int cam_blind;              //!< trick_units(--) 1 = the Sun is too close to the axis
    double gps_time;            //!< trick_units(s) TT since J2000
    double gps_pos_I[3];        //!< trick_units(m)
    double gps_vel_I[3];        //!< trick_units(m/s)
    double iss_time;            //!< trick_units(s) TT since J2000
    double iss_pos_I[3];        //!< trick_units(m)
    double iss_vel_I[3];        //!< trick_units(m/s)
    double iss_q_I_T[4];        //!< trick_units(--)

    /* Truth bookkeeping (for logging / plots) */
    double true_dv_B[3];        //!< trick_units(m/s) noiseless delta-v of the last cycle
    double true_range;          //!< trick_units(m)
    double true_az;             //!< trick_units(rad)
    double true_el;             //!< trick_units(rad)

    /* Draw biases etc. Call once, after configuration. */
    void initialize();

    /* Every integration step: integrate the IMU delta-v over [t, t + dt] using
    ** the chaser's current external force and rotation state. */
    void accumulate(const jeod::DynBody & chaser, double dt);

    /* Once per GNC cycle: produce a full sensor frame.
    **   tt_j2000_s  TT seconds since J2000 of this sample
    **   sun_pos_I   Sun position relative to the Earth, J2000 (m) */
    void sample(double tt_j2000_s,
                double cycle_dt,
                const jeod::DynBody & chaser,
                const jeod::DynBody & iss,
                const double sun_pos_I[3]);

private:
    double dv_accum_B[3];       //!< trick_units(m/s)
    double gps_common_err[3];   //!< trick_units(m)
    double gps_chaser_err[3];   //!< trick_units(m)
    double gps_iss_err[3];      //!< trick_units(m)
    double iss_att_err[3];      //!< trick_units(rad) Gauss-Markov ISS attitude knowledge error
    double last_iss_t;          //!< trick_units(s)
    double next_iss_bcast;      //!< trick_units(s)
    double last_gps_t;          //!< trick_units(s)

#ifndef SWIG
    /* One engine and one standard-normal distribution per device. A
    ** normal_distribution caches the second value of each pair it generates,
    ** so a distribution shared between engines would hand one device's draw
    ** to another. */
    std::mt19937 rng_imu; //!< trick_io(**)
    std::mt19937 rng_st; //!< trick_io(**)
    std::mt19937 rng_rps; //!< trick_io(**)
    std::mt19937 rng_gps; //!< trick_io(**) GPS errors (both receivers' Gauss-Markov terms) and chaser velocity
    std::mt19937 rng_iss; //!< trick_io(**) ISS broadcast: velocity noise and attitude knowledge error
    std::mt19937 rng_cam; //!< trick_io(**)
    std::normal_distribution<double> n_imu; //!< trick_io(**)
    std::normal_distribution<double> n_st; //!< trick_io(**)
    std::normal_distribution<double> n_rps; //!< trick_io(**)
    std::normal_distribution<double> n_gps; //!< trick_io(**)
    std::normal_distribution<double> n_iss; //!< trick_io(**)
    std::normal_distribution<double> n_cam; //!< trick_io(**)
#endif
};

} // namespace rpod

#endif
