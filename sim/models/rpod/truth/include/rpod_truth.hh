/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Truth relative-motion quantities for logging, the 3D viewer's "truth" HUD
     and pass/fail checks. Flight software never sees these: it gets sensor
     readings only, and the difference between this and the NAV solution is
     the navigation error.

     Port frames (both right-handed, origin on the docking interface plane):
       TP  target (ISS) port:  +Z out of the port, toward an approaching chaser
       CP  chaser port:        +Z out of the chaser's port
     Docked means CP coincides with TP rotated 180 deg about Y:
       X_CP = -X_TP, Y_CP = Y_TP, Z_CP = -Z_TP.
     LVLH (L): NASA convention from the ISS CoM state: +X ~velocity, +Y negative
     orbit normal, +Z nadir.)

LIBRARY DEPENDENCY:
    ((../src/rpod_truth.cc))
*******************************************************************************/

#ifndef RPOD_TRUTH_HH
#define RPOD_TRUTH_HH

#include "dynamics/dyn_body/include/dyn_body.hh"

namespace rpod
{

class RpodTruth
{
public:
    RpodTruth();

    /* configuration */
    double chaser_port_pos[3];        //!< trick_units(m) chaser structural
    double chaser_port_T[3][3];       //!< trick_units(--) T_struct_cp
    double target_port_pos[3];        //!< trick_units(m) ISS structural
    double target_port_T[3][3];       //!< trick_units(--) T_isss_tp

    /* port to port (in TP axes, rotating with the ISS) */
    double cp_pos_tp[3];              //!< trick_units(m) chaser port origin rel. target port
    double cp_vel_tp[3];              //!< trick_units(m/s) its rate of change seen from the ISS
    double axial_m;                   //!< trick_units(m) cp_pos_tp[2]: distance out from the port
    double lateral_m;                 //!< trick_units(m) radial miss from the docking axis
    double closing_mps;               //!< trick_units(m/s) -cp_vel_tp[2] (positive = closing)
    double lateral_rate_mps;          //!< trick_units(m/s)
    double att_err[3];                //!< trick_units(rad) rotation vector, docked attitude -> chaser port (CP axes)
    double att_err_mag;               //!< trick_units(rad)
    double rel_rate_cp[3];            //!< trick_units(rad/s) chaser angular rate rel. ISS, CP axes

    /* LVLH (rotating) */
    double chaser_cm_L[3];            //!< trick_units(m) chaser CoM rel. ISS CoM
    double chaser_cm_vel_L[3];        //!< trick_units(m/s)
    double q_L_B[4];                  //!< trick_units(--) chaser attitude in LVLH (Hamilton x,y,z,w)
    double q_L_T[4];                  //!< trick_units(--) ISS attitude in LVLH
    double chaser_origin_L[3];        //!< trick_units(m) chaser structural origin (viewer)
    double iss_origin_L[3];           //!< trick_units(m) ISS structural origin (viewer)
    double mean_motion;               //!< trick_units(rad/s) of the ISS orbit
    double altitude_m;                //!< trick_units(m) ISS geodetic-ish altitude (spherical)
    double sun_dir_L[3];              //!< trick_units(--) unit vector to the Sun in LVLH (viewer lighting)

    void update(const jeod::DynBody & chaser, const jeod::DynBody & iss, const double sun_pos_I[3]);
};

} // namespace rpod

#endif
