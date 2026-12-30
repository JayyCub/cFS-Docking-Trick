/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (Dragon reaction control system "hardware": 16 Draco thrusters driven by
     valve on-time commands from the cFS RCS app.

     Each command opens a valve at the cycle start and closes it after its own
     on-time. Thrust rises and tails off linearly over the configured times
     (real bipropellant thrusters do not step), each thruster has its own thrust
     scale error and pointing misalignment (seeded, so runs repeat), and every
     newton-second burned drains the propellant mass body at the specific
     impulse, which moves the vehicle's centre of mass and inertia in JEOD.

     The force and torque handed to JEOD are the exact averages over the coming
     integration step (the thrust profile is integrated in closed form), so a
     valve edge that falls inside a step still delivers the right impulse.

     Configuration: Modified_data/hardware.py sets every configuration value
     and is the source of truth; the constructor values are only fallbacks
     for a bare instance.)

REFERENCE:
    (((Draco thruster: 400 N vacuum thrust, ~300 s Isp, SpaceX Dragon user guide)))

ASSUMPTIONS AND LIMITATIONS:
    ((Thrust is applied at the nozzle location along the (misaligned) nozzle axis.)
     (Plume impingement on the target is not modelled.)
     (Thrust does not depend on tank pressure / blowdown.)
     (A thruster stuck open fires at its full thrust times its health until the
      fault is removed or its isolation valve closes.)
     (Each thruster has an isolation valve of its own. It latches: it stays where
      it was last sent, also without commands. It cuts the flow at once after its
      travel time; the propellant between the two valves is neglected.)
     (A slow valve is a pure delay on opening and on closing.)
     (A thruster with health below 1 keeps the nominal specific impulse, so its
      propellant flow drops in proportion to its thrust. A real weak thruster
      would also burn less efficiently.))

LIBRARY DEPENDENCY:
    ((../src/draco_rcs.cc))
*******************************************************************************/

#ifndef RPOD_DRACO_RCS_HH
#define RPOD_DRACO_RCS_HH

namespace rpod
{

#define RPOD_RCS_MAX_THRUSTERS 16

class DracoRcs
{
public:
    DracoRcs();

    /* ---- configuration (set from the input file) ---- */
    int num_thrusters;                             //!< trick_units(--)
    double thrust_N;                               //!< trick_units(N) nominal vacuum thrust
    double isp_s;                                  //!< trick_units(s) specific impulse
    double rise_time_s;                            //!< trick_units(s) 0 -> full thrust after valve open
    double tail_off_s;                             //!< trick_units(s) full -> 0 after valve close
    double pos_struct[RPOD_RCS_MAX_THRUSTERS][3];  //!< trick_units(m) nozzle, structural frame
    double dir_struct[RPOD_RCS_MAX_THRUSTERS][3];  //!< trick_units(--) force direction on the vehicle
    int enabled[RPOD_RCS_MAX_THRUSTERS];           //!< trick_units(--) 0 = failed closed

    /* ---- failure injection (may be changed at any time while running) ---- */
    double health[RPOD_RCS_MAX_THRUSTERS];         //!< trick_units(--) share of its thrust a thruster delivers, 0 (dead) to 1; update() limits it
    int stuck_open[RPOD_RCS_MAX_THRUSTERS];        //!< trick_units(--) 1 = fires whatever is commanded (enabled thrusters only)
    double open_delay_s[RPOD_RCS_MAX_THRUSTERS];   //!< trick_units(s) slow valve: opens this late, 0 to 0.1; update() limits it
    double close_delay_s[RPOD_RCS_MAX_THRUSTERS];  //!< trick_units(s) slow valve: closes this late, 0 to 0.1; update() limits it

    int isol_stuck[RPOD_RCS_MAX_THRUSTERS];        //!< trick_units(--) 1 = the isolation valve does not move
    double isol_travel_s;                          //!< trick_units(s) from the command until an isolation valve has moved

    /* Hardware dispersions (1-sigma), drawn once at initialization */
    unsigned int seed;              //!< trick_units(--)
    double thrust_scale_sigma;      //!< trick_units(--) fractional thrust error per thruster
    double misalign_sigma_rad;      //!< trick_units(rad) nozzle pointing error per thruster

    /* ---- state ---- */
    double thrust_scale[RPOD_RCS_MAX_THRUSTERS];  //!< trick_units(--) drawn at init
    double dir_actual[RPOD_RCS_MAX_THRUSTERS][3]; //!< trick_units(--) misaligned unit vectors
    double valve_open_t[RPOD_RCS_MAX_THRUSTERS];  //!< trick_units(s) sim time valve opened
    double valve_close_t[RPOD_RCS_MAX_THRUSTERS]; //!< trick_units(s) sim time valve closes
    int isol_closed[RPOD_RCS_MAX_THRUSTERS];      //!< trick_units(--) isolation valve: 1 = closed, or closing
    double isol_move_t[RPOD_RCS_MAX_THRUSTERS];   //!< trick_units(s) sim time it gets there
    unsigned int commands_received;               //!< trick_units(--)
    unsigned int commands_rejected;               //!< trick_units(--) negative / non-finite on-times

    /* ---- outputs for the coming integration step ---- */
    double level[RPOD_RCS_MAX_THRUSTERS]; //!< trick_units(--) average thrust fraction (0..1), for plumes
    double force_struct[3];               //!< trick_units(N) total, structural frame
    double torque_struct[3];              //!< trick_units(N*m) about the composite CoM, structural
    double mdot_kgs;                      //!< trick_units(kg/s) propellant flow this step
    double prop_used_kg;                  //!< trick_units(kg) cumulative
    double impulse_Ns;                    //!< trick_units(N*s) cumulative total impulse magnitude

    /* Draw the hardware dispersions. Call once, after configuration. */
    void initialize();

    /* Apply a THRUSTER_CMD: valve i opens at t_now for on_time_s[i] seconds. */
    void command(const double on_time_s[RPOD_RCS_MAX_THRUSTERS], double t_now);

    /* Send the isolation valves to where the mask says: bit i set = closed. */
    void isolate(unsigned int mask, double t_now);

    /* Close every thruster valve now (link lost, safing). The isolation valves stay. */
    void close_all(double t_now);

    /* Compute the step-average force/torque/flow over [t, t + dt] about the given
    ** composite centre of mass (structural frame). */
    void update(double t, double dt, const double com_struct[3]);

private:
    /* The pulse before the current one: a slow valve can still be delivering it. */
    double prev_open_t[RPOD_RCS_MAX_THRUSTERS];  //!< trick_units(s)
    double prev_close_t[RPOD_RCS_MAX_THRUSTERS]; //!< trick_units(s)

    bool isolated(int i, double t) const;
    double average_level(double t_open, double t_close, double t0, double t1) const;
};

} // namespace rpod

#endif
