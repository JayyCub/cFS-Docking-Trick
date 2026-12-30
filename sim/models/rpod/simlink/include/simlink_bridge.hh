/* SPDX-License-Identifier: Apache-2.0 */
/*******************************************************************************
PURPOSE:
    (SimLink endpoint on the simulation side: the lock-step master that couples
     this Trick sim to the cFS flight software over UDP.

     Once per GNC cycle (sim time) it packs the sensor readings, hand
     controllers and mechanism switches into a SIM_STATE frame, sends it to
     cFS SIM_IO, and blocks until the THRUSTER_CMD answering that same Seq comes
     back, then opens the Draco valves. The sim clock is therefore the master:
     cFS is never scheduled by wall time for control, so runs repeat exactly.

     If cFS does not answer within timeout_ms (wall time) the bridge drops to
     free-running (valves closed) and re-engages by itself once an answer for
     the current cycle arrives in time. At start-up it can hold the sim until
     cFS is up, so the vehicle doesn't drift away from its start pose.

     Wire format: fsw/apps/sim_io/fsw/inc/simlink_icd.h (compiled into this
     model, so there is one definition) and docs/SIMLINK_ICD.md.

     Configuration: Modified_data/hardware.py sets every configuration value
     and is the source of truth; the constructor values are only fallbacks
     for a bare instance.)

LIBRARY DEPENDENCY:
    ((../src/simlink_bridge.cc))
*******************************************************************************/

#ifndef RPOD_SIMLINK_BRIDGE_HH
#define RPOD_SIMLINK_BRIDGE_HH

#include "rpod/rcs/include/draco_rcs.hh"
#include "rpod/sensors/include/chaser_sensors.hh"

#include <string>

namespace rpod
{

class SimLinkBridge
{
public:
    SimLinkBridge();
    ~SimLinkBridge();

    /* configuration */
    int enabled;                 //!< trick_units(--) 0 = no cFS (valves stay closed)
    std::string cfs_host;        //!< trick_units(--) where SIM_IO listens
    int cfs_port;                //!< trick_units(--) SIM_IO ListenPort (5005)
    int listen_port;             //!< trick_units(--) SIM_IO DestPort (5006)
    double timeout_ms;           //!< trick_units(ms) wall-time wait for an answer while engaged
    double resync_wait_ms;       //!< trick_units(ms) wall-time wait per cycle while free-running
    int hold_until_cfs;          //!< trick_units(--) 1 = the first cycle waits for cFS
    double hold_max_s;           //!< trick_units(s) give up holding after this much wall time
    int verbose;                 //!< trick_units(--)

    /* inputs from other models (set every cycle by the S_define glue / variable server) */
    double thc[3];               //!< trick_units(--) crew translation hand controller, -1..+1
    double rhc[3];               //!< trick_units(--) crew rotation hand controller, -1..+1
    unsigned int mech_flags;     //!< trick_units(--) SIMLINK_MECH_* from the docking mechanism

    /* status */
    unsigned int seq;            //!< trick_units(--) last Seq sent
    int engaged;                 //!< trick_units(--) 1 = lock-stepped with cFS
    int gnc_phase;               //!< trick_units(--) GncPhase from the last command
    int release_cmd;             //!< trick_units(--) 1 = flight software has asked the hooks to open, long enough
    double on_time_s[RPOD_RCS_MAX_THRUSTERS]; //!< trick_units(s) last applied command
    unsigned int tx_frames;      //!< trick_units(--)
    unsigned int rx_frames;      //!< trick_units(--) good commands applied
    unsigned int rx_bad;         //!< trick_units(--) sync/version/type/length/CRC failures
    unsigned int rx_stale;       //!< trick_units(--) answers to an older Seq (discarded)
    unsigned int timeouts;       //!< trick_units(--)
    double last_rtt_ms;          //!< trick_units(ms) wall time from send to answer

    void initialize();
    void shutdown();

    /* One GNC cycle at sim time t. */
    void cycle(double t, double cycle_dt, const ChaserSensors & sensors, DracoRcs & rcs);

private:
    unsigned int release_frames; //!< trick_io(**) answers in a row that asked for the hooks to open
    int sock;                    //!< trick_io(**)
    unsigned int cfs_addr;       //!< trick_io(**) cfs_host's IPv4 address, network byte order
    std::string resolved_host;   //!< trick_io(**) the cfs_host cfs_addr was resolved from ("" = none)
    /* Resolve cfs_host into cfs_addr unless already done for this name. */
    bool resolve_host();
    bool send_state(double t, double cycle_dt, const ChaserSensors & sensors);
    /* Wait up to wait_ms for the command answering `seq`; true = applied. */
    bool await_command(double t, double wait_ms, DracoRcs & rcs);
};

} // namespace rpod

#endif
