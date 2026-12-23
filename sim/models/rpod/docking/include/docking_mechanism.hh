/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Dragon's IDSS-compatible docking system (soft capture + hard capture)
     against the ISS IDA-2 passive interface.

     The soft-capture ring is its own JEOD body. It touches the ISS only
     through real contact geometry (JEOD contact model: guide petals and ring
     rims as capsule facets, defined in the input file), so a misaligned
     vehicle is cammed into line by the petals or knocked away, never
     snapped into place. This model supplies the rest of the mechanism:

       ring <-> Dragon   six-DOF spring-damper "load attenuation" with stroke
                         limits. Stowed / before contact the ring is held
                         stiffly; first contact (sensed load) switches it to
                         compliant attenuation, as the real system's force
                         control does.
       ring <-> ISS      three capture latches. A latch engages only when its
                         striker physically enters the latch window (axial
                         and radial tolerance, closing speed); it then holds
                         as a stiff spring-damper. Soft capture = all three.
       retraction        after soft capture settles, the ring stiffens and
                         retracts, pulling the vehicles together.
       hard capture      when the interfaces are within the guide-pin
                         tolerances the hooks close: JEOD mass-tree attach of
                         Dragon to the ISS (and the ring to Dragon) at the
                         pose actually reached. After that the stack is one
                         rigid body.

     Frames: ring structural = Dragon port axes (+Z toward the ISS), origin
     at the ring's mating-face centre. Latch / striker positions are in ring
     structural and ISS structural respectively.

     Configuration: Modified_data/docking.py sets every configuration value
     and is the source of truth; the constructor values are only fallbacks
     for a bare instance and are not kept in step with it.)

ASSUMPTIONS AND LIMITATIONS:
    ((The attenuation system is a linear six-DOF spring-damper per axis, a
      common analysis stand-in for the active load-sensing system.)
     (Hard-capture hook dynamics and seal compression are not modelled.))

LIBRARY DEPENDENCY:
    ((../src/docking_mechanism.cc))
*******************************************************************************/

#ifndef RPOD_DOCKING_MECHANISM_HH
#define RPOD_DOCKING_MECHANISM_HH

#include "dynamics/body_action/include/body_attach_matrix.hh"
#include "dynamics/dyn_body/include/dyn_body.hh"
#include "dynamics/dyn_manager/include/dyn_manager.hh"
#include "interactions/contact/include/contact.hh"
#include "interactions/contact/include/contact_surface.hh"

#include <string>

namespace rpod
{

#define RPOD_NUM_LATCHES 3

enum DockMode
{
    DOCK_STOWED = 0,     ///< ring held stiffly at its extended rest pose
    DOCK_COMPLIANT = 1,  ///< contact sensed, load attenuation active
    DOCK_SOFT_CAPTURE = 2, ///< all three latches engaged
    DOCK_RETRACTING = 3, ///< ring stiffening and retracting
    DOCK_HARD_MATED = 4  ///< hooks closed: one rigid stack
};

class DockingMechanism
{
public:
    DockingMechanism();

    /* ---- geometry ---- */
    double chaser_port_pos[3];        //!< trick_units(m) Dragon port interface centre, Dragon structural
    double chaser_port_T[3][3];       //!< trick_units(--) T_struct_port
    double target_port_pos[3];        //!< trick_units(m) ISS port interface centre, ISS structural
    double target_port_T[3][3];       //!< trick_units(--) T_isss_tp
    double ring_extend_m;             //!< trick_units(m) ring face ahead of the port when extended
    double latch_pos_ring[RPOD_NUM_LATCHES][3];  //!< trick_units(m) ring structural
    double striker_pos_iss[RPOD_NUM_LATCHES][3]; //!< trick_units(m) ISS structural

    /* ---- attenuation (ring <-> Dragon), per ring axis x, y, z ---- */
    double lock_k[3];                 //!< trick_units(N/m) stowed / retracted stiffness
    double lock_c[3];                 //!< trick_units(N*s/m)
    double lock_kr[3];                //!< trick_units(N*m/rad)
    double lock_cr[3];                //!< trick_units(N*m*s/rad)
    double att_k[3];                  //!< trick_units(N/m) compliant attenuation
    double att_c[3];                  //!< trick_units(N*s/m)
    double att_kr[3];                 //!< trick_units(N*m/rad)
    double att_cr[3];                 //!< trick_units(N*m*s/rad)
    double stroke_axial_m;            //!< trick_units(m) +/- axial travel before the stop
    double stroke_lateral_m;          //!< trick_units(m) radial travel before the stop
    double stroke_angle_rad;          //!< trick_units(rad) tilt before the stop
    double stop_k;                    //!< trick_units(N/m) end-stop stiffness
    double stop_kr;                   //!< trick_units(N*m/rad)

    /* ---- latches ---- */
    double latch_k;                   //!< trick_units(N/m)
    double latch_c;                   //!< trick_units(N*s/m)
    double latch_axial_window_m;      //!< trick_units(m)
    double latch_radial_window_m;     //!< trick_units(m)
    double latch_max_speed;           //!< trick_units(m/s) relative speed above which a latch bounces off

    /* ---- sequencing ---- */
    double contact_detect_N;          //!< trick_units(N) ring load that switches to compliant
    double contact_enable_range_m;    //!< trick_units(m) evaluate the ring's petal / rim contact once it is this
                                      //!<   close to the ISS interface (until retraction starts); hull
                                      //!<   contact is evaluated all the time
    double settle_time_s;             //!< trick_units(s) wait after soft capture before retracting
    double settle_rate_mps;           //!< trick_units(m/s) ...or once relative motion is below this
    double settle_max_s;              //!< trick_units(s) ...but no longer than this
    double gain_ramp_s;               //!< trick_units(s) compliant -> stiff blend time
    double retract_rate_mps;          //!< trick_units(m/s)
    double hard_lateral_tol_m;        //!< trick_units(m) guide-pin tolerances for hook closure
    double hard_axial_tol_m;          //!< trick_units(m)
    double hard_angle_tol_rad;        //!< trick_units(rad)
    int auto_retract;                 //!< trick_units(--) 1 = retract and hard-mate automatically

    /* ---- hull contact broad phase ---- */
    int hull_gate;                    //!< trick_units(--) 1 = evaluate an ISS hull facet only while Dragon's
                                      //!<   hull could reach it (see update()); 0 = always
    std::string hull_gate_material;   //!< trick_units(--) contact material of the gated ISS hull facets
    double hull_gate_on_m;            //!< trick_units(m) activate a facet this far outside its reach bound
    double hull_gate_off_m;           //!< trick_units(m) ...and deactivate it only beyond this (hysteresis)

    /* ---- state / outputs ---- */
    int mode;                         //!< trick_units(--) DockMode
    int latched[RPOD_NUM_LATCHES];    //!< trick_units(--)
    double mode_time;                 //!< trick_units(s) sim time the current mode began
    double extend_now_m;              //!< trick_units(m) current rest extension (retraction)
    double gain_blend;                //!< trick_units(--) 0 compliant .. 1 stiff
    double ring_disp[3];              //!< trick_units(m) ring origin displacement from rest, ring axes
    double ring_tilt[3];              //!< trick_units(rad) ring rotation from rest
    double ring_load_N;               //!< trick_units(N) contact load on the ring (last step)
    double peak_ring_load_N;          //!< trick_units(N)
    double latch_dist[RPOD_NUM_LATCHES]; //!< trick_units(m) striker distance from latch
    double first_contact_t;           //!< trick_units(s) -1 until contact
    double soft_capture_t;            //!< trick_units(s) -1 until soft capture
    double hard_mate_t;               //!< trick_units(s) -1 until hard mate
    double contact_speed_mps;         //!< trick_units(m/s) closing speed at first contact
    double contact_lateral_m;         //!< trick_units(m) lateral miss at first contact
    double contact_angle_rad;         //!< trick_units(rad) misalignment at first contact
    double mate_axial_m;              //!< trick_units(m) port axial gap at hard mate
    double mate_lateral_m;            //!< trick_units(m) port lateral offset at hard mate
    double mate_angle_rad;            //!< trick_units(rad) misalignment at hard mate
    unsigned int mech_flags;          //!< trick_units(--) SIMLINK_MECH_* bits: CAPTURE from soft capture on,
                                      //!<   RING_CONTACT while the ring is loaded or deflected off its rest
                                      //!<   pose (before hard mate), HARD_MATE once the hooks close
    int ring_contact_on;              //!< trick_units(--) ring petal / rim facets being evaluated
    int hull_facets_active;           //!< trick_units(--) gated ISS hull facets being evaluated
    double hull_reach_m;              //!< trick_units(m) Dragon hull reach about hull_ref_struct (incl. facet sizes)

    /* Forces / torques for the coming evaluation, each in its body's structural
    ** frame, torques about that body's composite CoM. */
    double ring_force[3];             //!< trick_units(N)
    double ring_torque[3];            //!< trick_units(N*m)
    double dragon_force[3];           //!< trick_units(N)
    double dragon_torque[3];          //!< trick_units(N*m)
    double iss_force[3];              //!< trick_units(N)
    double iss_torque[3];             //!< trick_units(N*m)

    /* Every dynamics step (scheduled): sequencing, latch engagement, contact
    ** enable, hard-mate attach. */
    void update(double t,
                double dt,
                jeod::DynBody & dragon,
                jeod::DynBody & ring,
                jeod::DynBody & iss,
                const double ring_contact_force[3],
                jeod::Contact & contact,
                jeod::ContactSurface & ring_surface,
                jeod::ContactSurface & iss_surface,
                const jeod::ContactSurface & dragon_surface,
                jeod::DynManager & dyn_manager,
                jeod::BodyAttachMatrix & mate_attach,
                jeod::BodyAttachMatrix & ring_attach);

    /* Every derivative evaluation: mechanism forces. */
    void compute_forces(const jeod::DynBody & dragon, const jeod::DynBody & ring, const jeod::DynBody & iss);

    /* Ground / test command: start retraction now (when auto_retract = 0). */
    void command_retract();

private:
    bool retract_requested; //!< trick_units(--)
    bool hull_gate_ready;   //!< trick_units(--) hull_ref_struct / hull_reach_m computed
    double hull_ref_struct[3]; //!< trick_units(m) Dragon structural point the reach is measured from
    void gate_hull(const jeod::DynBody & dragon,
                   const jeod::DynBody & iss,
                   jeod::ContactSurface & iss_surface,
                   const jeod::ContactSurface & dragon_surface);
    void current_gains(double k[3], double c[3], double kr[3], double cr[3]) const;
    void port_alignment(const jeod::DynBody & dragon,
                        const jeod::DynBody & iss,
                        double & axial,
                        double & lateral,
                        double & angle,
                        double & rel_speed) const;
};

} // namespace rpod

#endif
