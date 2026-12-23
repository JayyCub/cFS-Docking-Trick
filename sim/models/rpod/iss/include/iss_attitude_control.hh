/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (ISS attitude control: a control-moment-gyro (CMG) style controller that
     holds the station in a fixed attitude relative to LVLH (its torque
     equilibrium attitude, TEA). Output torque is limited to what the four
     double-gimbal CMGs can deliver, and the momentum they absorb is tracked so
     a saturation (which would need a desaturation / thruster assist on the real
     ISS) is visible in the logs.

     The held attitude is the gravity-gradient equilibrium of the current
     stack (its principal axes on LVLH), re-trimmed periodically, so a vehicle
     docking changes it slightly as on the real ISS. If the CMGs fill anyway,
     thrusters desaturate them.

     The point of modelling this rather than locking the ISS in place: contact
     loads during docking, gravity-gradient and aerodynamic torques really do
     move the station, and the control system really does push back slowly.

     Configuration: Modified_data/hardware.py sets every configuration value
     and is the source of truth; the constructor values are only fallbacks
     for a bare instance.)

REFERENCE:
    (((ISS CMG: 4 x 4760 N*m*s, ~258 N*m output torque per CMG)))

ASSUMPTIONS AND LIMITATIONS:
    ((PD law with gyroscopic feed-forward stands in for the ISS's full
      momentum-management controller.)
     (CMG gimbal dynamics and singularities are not modelled; the torque and
      momentum envelopes are.))

LIBRARY DEPENDENCY:
    ((../src/iss_attitude_control.cc))
*******************************************************************************/

#ifndef RPOD_ISS_ATTITUDE_CONTROL_HH
#define RPOD_ISS_ATTITUDE_CONTROL_HH

#include "dynamics/dyn_body/include/dyn_body.hh"

namespace rpod
{

class IssAttitudeControl
{
public:
    IssAttitudeControl();

    /* configuration */
    int active;                  //!< trick_units(--)
    double tea_T_L_T[3][3];      //!< trick_units(--) T_lvlh_iss: the held attitude relative to LVLH
    double kp[3];                //!< trick_units(N*m/rad) per ISS structural axis
    double kd[3];                //!< trick_units(N*m*s/rad)
    double torque_max;           //!< trick_units(N*m) per axis
    double momentum_max;         //!< trick_units(N*m*s) total CMG capacity (magnitude)
    int auto_tea;                //!< trick_units(--) 1 = hold the gravity-gradient equilibrium of the
                                 //!<   current stack inertia (principal axes on LVLH), re-trimmed every
                                 //!<   tea_update_s, e.g. after a vehicle docks
    double tea_update_s;         //!< trick_units(s)
    double desat_start;          //!< trick_units(--) thruster desaturation above this fraction of momentum_max
    double desat_gain;           //!< trick_units(1/s) desat torque = -gain * h ...
    double desat_torque_max;     //!< trick_units(N*m) ... limited to this per axis

    /* outputs */
    double torque_struct[3];     //!< trick_units(N*m) applied to the ISS, structural frame
    double att_err[3];           //!< trick_units(rad) rotation vector, current -> held attitude
    double rate_err[3];          //!< trick_units(rad/s)
    double cmg_momentum[3];      //!< trick_units(N*m*s) momentum stored in the CMGs, ISS structural
    int saturated;               //!< trick_units(--) 1 = torque or momentum limit hit this step
    int desat_active;            //!< trick_units(--) 1 = thrusters unloading the CMGs
    double desat_torque[3];      //!< trick_units(N*m) thruster torque this step (included in torque_struct)
    double tea_age;              //!< trick_units(s) time since the target was last re-trimmed

    /* Set the held attitude from roll/pitch/yaw offsets (rad) relative to LVLH,
    ** in the ISS's standard yaw-pitch-roll (3-2-1) order. */
    void set_tea_ypr(double yaw, double pitch, double roll);

    void update(const jeod::DynBody & iss, double dt);

private:
    void retrim_tea(const double inertia[3][3]);
};

} // namespace rpod

#endif
