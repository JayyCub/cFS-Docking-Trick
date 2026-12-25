/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Dragon's IDSS-compatible docking system (soft capture + hard capture)
     against the ISS IDA-2 passive interface.

     The soft-capture ring is its own JEOD body. It touches the ISS only
     through real contact geometry (guide petals and ring rims as capsules,
     defined in the input file; capsule_contact.hh), so a misaligned vehicle
     is cammed into line by the petals or knocked away, never snapped into
     place. Hull contact is JEOD's contact model. The mechanism:

       ring <-> Dragon   six-DOF spring-damper "load attenuation" with stroke
                         limits. Stowed / before contact the ring is held
                         stiffly; first contact (sensed load) switches it to
                         compliant attenuation, as the real system's force
                         control does.
       ring <-> ISS      three capture latches. A latch engages only when its
                         striker physically enters the latch window (axial
                         and radial tolerance, closing speed); it then holds
                         as a stiff spring-damper. Soft capture = all three.
                         Once all three hold, the ring moves with the ISS and
                         the attenuators damp Dragon's motion against it
                         (capture damping), so Dragon stops swinging on the
                         ring before the hooks close.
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
#include "dynamics/body_action/include/body_detach.hh"
#include "dynamics/dyn_body/include/dyn_body.hh"
#include "dynamics/dyn_manager/include/dyn_manager.hh"
#include "interactions/contact/include/contact.hh"
#include "interactions/contact/include/contact_surface.hh"
#include "capsule_contact.hh"

#include <string>

namespace rpod
{

#define RPOD_NUM_LATCHES 3
#define RPOD_SCS_MAX 64

enum DockMode
{
    DOCK_STOWED = 0,     ///< ring held stiffly at its extended rest pose
    DOCK_COMPLIANT = 1,  ///< contact sensed, load attenuation active
    DOCK_SOFT_CAPTURE = 2, ///< all three latches engaged
    DOCK_RETRACTING = 3, ///< ring stiffening and retracting
    DOCK_HARD_MATED = 4, ///< hooks closed: one rigid stack
    DOCK_UNLATCHING = 5, ///< hooks driving open, still one stack
    DOCK_SEPARATING = 6, ///< apart; springs pushing, petals still beside each other
    DOCK_SEPARATED = 7   ///< clear of the petals; the ring stays retracted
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

    /* ---- soft-capture contact (ring <-> ISS interface): rim and petal capsules, each two end points
    ** and a radius (x1 y1 z1 x2 y2 z2 r) ---- */
    int scs_ring_n;                   //!< trick_units(--) capsules on the ring
    int scs_iss_n;                    //!< trick_units(--) capsules on the ISS
    double scs_ring[RPOD_SCS_MAX][7]; //!< trick_units(m) ring structural
    double scs_iss[RPOD_SCS_MAX][7];  //!< trick_units(m) ISS structural
    double scs_k;                     //!< trick_units(N/m) stiffness of one capsule pair
    double scs_damping;               //!< trick_units(s/m) force grows by this fraction per m/s of closing
    double scs_mu;                    //!< trick_units(--) friction
    double scs_slip_ref;              //!< trick_units(m/s) sliding speed at which friction is fully developed

    /* ---- attenuation (ring <-> Dragon), per ring axis x, y, z ---- */
    double lock_k[3];                 //!< trick_units(N/m) stowed / retracted stiffness
    double lock_c[3];                 //!< trick_units(N*s/m)
    double lock_kr[3];                //!< trick_units(N*m/rad)
    double lock_cr[3];                //!< trick_units(N*m*s/rad)
    double att_k[3];                  //!< trick_units(N/m) compliant attenuation
    double att_c[3];                  //!< trick_units(N*s/m)
    double att_kr[3];                 //!< trick_units(N*m/rad)
    double att_cr[3];                 //!< trick_units(N*m*s/rad)
    /* Capture damping: with all three latches engaged, the attenuators also damp Dragon's motion
    ** relative to the ISS, at the ring. It acts between the two vehicles, not on the ring, whose small
    ** inertia (14 kg m^2) would make damping of this size unstable at the 5 ms step. */
    double cap_att_c[3];              //!< trick_units(N*s/m) while compliant
    double cap_att_cr[3];             //!< trick_units(N*m*s/rad)
    double cap_lock_c[3];             //!< trick_units(N*s/m) once stiffened for retraction
    double cap_lock_cr[3];            //!< trick_units(N*m*s/rad)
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

    /* ---- undocking ---- */
    int release_cmd;                  //!< trick_units(--) 1 = open the hooks (only from hard mate); back to 0
                                      //!<   before they are open closes them again
    double unlatch_time_s;            //!< trick_units(s) hook drive time
    double sep_k;                     //!< trick_units(N/m) separation springs, all together
    double sep_stroke_m;              //!< trick_units(m) port gap at which they let go
    double sep_clear_m;               //!< trick_units(m) port gap at which the petals are clear of each other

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
    double release_t;                 //!< trick_units(s) -1 until the vehicles come apart
    double separation_speed_mps;      //!< trick_units(m/s) port opening speed when the springs let go
    double separation_rate_rads;      //!< trick_units(rad/s) relative turn rate then (tip-off)
    double release_clearance_m;       //!< trick_units(m) smallest ring / station capsule gap at release
                                      //!<   (negative: overlap; not resisted while separating)
    double min_clearance_m;           //!< trick_units(m) ...and the smallest while separating
    int detach_errors;                //!< trick_units(--) the hooks opened but the vehicles stayed joined
    unsigned int mech_flags;          //!< trick_units(--) SIMLINK_MECH_* bits: CAPTURE from soft capture on,
                                      //!<   RING_CONTACT while the ring is loaded or deflected off its rest
                                      //!<   pose (before hard mate), HARD_MATE once the hooks close
    int ring_contact_on;              //!< trick_units(--) ring petal / rim contact being evaluated
    double ring_contact_force[3];     //!< trick_units(N) contact force on the ring, ring structural (last evaluation)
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
                jeod::Contact & contact,
                jeod::ContactSurface & iss_surface,
                const jeod::ContactSurface & dragon_surface,
                jeod::DynManager & dyn_manager,
                jeod::BodyAttachMatrix & mate_attach,
                jeod::BodyAttachMatrix & ring_attach,
                jeod::BodyDetach & mate_detach);

    /* Every derivative evaluation: mechanism forces. */
    void compute_forces(const jeod::DynBody & dragon, const jeod::DynBody & ring, const jeod::DynBody & iss);

    /* Ground / test command: start retraction now (when auto_retract = 0). */
    void command_retract();

private:
    bool retract_requested; //!< trick_units(--)
    bool detach_queued;     //!< trick_units(--)
    bool hull_gate_ready;   //!< trick_units(--) hull_ref_struct / hull_reach_m computed
    double hull_ref_struct[3]; //!< trick_units(m) Dragon structural point the reach is measured from
    void gate_hull(const jeod::DynBody & dragon,
                   const jeod::DynBody & iss,
                   jeod::ContactSurface & iss_surface,
                   const jeod::ContactSurface & dragon_surface);
    void ring_contact(const jeod::DynBody & ring, const jeod::DynBody & iss);
    void separation_springs(const jeod::DynBody & dragon, const jeod::DynBody & iss);
    double ring_clearance(const jeod::DynBody & ring, const jeod::DynBody & iss) const;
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
