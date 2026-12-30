# SPDX-License-Identifier: Apache-2.0
################################################################################
# Data recording: truth, actuator and sensor channels, docking events and link
# health at the GNC rate. tools/run_summary.py reads its verdict from here.
################################################################################

def log_rpod(cycle=0.2, name="rpod"):
    dr = trick.DRBinary(name)
    dr.set_freq(trick.DR_Always)
    dr.set_cycle(cycle)
    chans = []
    for i in range(3):
        chans += ["hw.truth.cp_pos_tp[%d]" % i, "hw.truth.cp_vel_tp[%d]" % i,
                  "hw.truth.att_err[%d]" % i, "hw.truth.rel_rate_cp[%d]" % i,
                  "hw.truth.chaser_cm_L[%d]" % i, "hw.truth.chaser_cm_vel_L[%d]" % i,
                  "hw.rcs.force_struct[%d]" % i, "hw.rcs.torque_struct[%d]" % i,
                  "hw.iss_acs.torque_struct[%d]" % i, "hw.iss_acs.att_err[%d]" % i,
                  "hw.iss_acs.cmg_momentum[%d]" % i,
                  "hw.sensors.gyro_B[%d]" % i, "hw.sensors.dv_B[%d]" % i, "hw.sensors.true_dv_B[%d]" % i,
                  "dragon.dyn_body.mass.composite_properties.position[%d]" % i,
                  "dragon.dyn_body.composite_body.state.trans.position[%d]" % i,
                  "iss.dyn_body.composite_body.state.trans.position[%d]" % i]
    for i in range(4):
        chans += ["hw.truth.q_L_B[%d]" % i, "hw.truth.q_L_T[%d]" % i]
    # Injected thruster failures (1 = healthy); tools/make_replay.py scales plumes by it.
    chans += ["hw.rcs.health[%d]" % i for i in range(16)]
    chans += ["hw.rcs.%s[%d]" % (what, i) for what in ("stuck_open", "isol_closed") for i in range(16)]
    chans += ["hw.rcs.%s_delay_s[%d]" % (way, i) for way in ("open", "close") for i in range(16)]
    chans += ["hw.sensors.%s_fail" % s for s in ("imu", "st", "rps", "cam", "gps", "iss_link")]
    chans += ["hw.sensors.cam_mask", "hw.sensors.cam_blind"]
    chans += ["hw.truth.axial_m", "hw.truth.lateral_m", "hw.truth.closing_mps", "hw.truth.att_err_mag",
              "hw.truth.mean_motion", "hw.truth.altitude_m",
              "hw.rcs.prop_used_kg", "hw.rcs.impulse_Ns",
              "hw.sensors.valid", "hw.sensors.st_head_used", "hw.sensors.true_range",
              "hw.simlink.seq", "hw.simlink.engaged", "hw.simlink.gnc_phase", "hw.simlink.timeouts",
              "hw.simlink.last_rtt_ms", "hw.simlink.mech_flags",
              "dragon.dyn_body.mass.composite_properties.mass",
              "iss.aero_drag.aero_force[0]", "dragon.aero_drag.aero_force[0]"]
    # Docking mechanism: mode and the conditions latched at each event
    # (-1 times until the event happens).
    chans += ["docking.mech.mode", "docking.mech.ring_load_N", "docking.mech.peak_ring_load_N",
              "docking.mech.first_contact_t", "docking.mech.contact_speed_mps",
              "docking.mech.contact_lateral_m", "docking.mech.contact_angle_rad",
              "docking.mech.soft_capture_t", "docking.mech.hard_mate_t",
              "docking.mech.mate_axial_m", "docking.mech.mate_lateral_m", "docking.mech.mate_angle_rad",
              "docking.mech.release_t", "docking.mech.separation_speed_mps", "docking.mech.min_clearance_m"]
    # Link and actuator health counters (cumulative).
    chans += ["hw.simlink.tx_frames", "hw.simlink.rx_frames", "hw.simlink.rx_bad", "hw.simlink.rx_stale",
              "hw.rcs.commands_received", "hw.rcs.commands_rejected"]
    for c in chans:
        dr.add_variable(c)
    trick.add_data_record_group(dr, trick.DR_Buffer)
    return dr
