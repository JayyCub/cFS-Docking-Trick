################################################################################
# Data recording: truth, actuator and sensor channels at the GNC rate.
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
    chans += ["hw.truth.axial_m", "hw.truth.lateral_m", "hw.truth.closing_mps", "hw.truth.att_err_mag",
              "hw.truth.mean_motion", "hw.truth.altitude_m",
              "hw.rcs.prop_used_kg", "hw.rcs.impulse_Ns",
              "hw.sensors.valid", "hw.sensors.st_head_used", "hw.sensors.true_range",
              "hw.simlink.seq", "hw.simlink.engaged", "hw.simlink.gnc_phase", "hw.simlink.timeouts",
              "hw.simlink.last_rtt_ms", "hw.simlink.mech_flags",
              "dragon.dyn_body.mass.composite_properties.mass",
              "iss.aero_drag.aero_force[0]", "dragon.aero_drag.aero_force[0]"]
    for c in chans:
        dr.add_variable(c)
    trick.add_data_record_group(dr, trick.DR_Buffer)
    return dr
