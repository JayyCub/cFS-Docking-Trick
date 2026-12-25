# SPDX-License-Identifier: Apache-2.0
################################################################################
# World-only verification run (no flight software), analysed by
# tools/check_world.py:
#   - free drift of Dragon vs the closed-form Clohessy-Wiltshire solution
#   - angular momentum of the torque-free Dragon + capture-ring system
#   - sensor error statistics vs the hardware spec (docs/SIMLINK_ICD.md)
#
#   cd sim/SIM_rpod && RPOD_NO_CFS=1 ./S_main_*.exe RUN_checks/input.py
################################################################################
import os
os.environ["RPOD_NO_CFS"] = "1"
os.environ.setdefault("RPOD_STOP", "600")
exec(compile(open("RUN_nominal/input.py", "rb").read(), "RUN_nominal/input.py", "exec"))

# Spin Dragon (relative to LVLH) and remove its external torques, so the
# Dragon + ring system is torque-free apart from gravity gradient across the
# ring's 4 m offset (a ~1e-3 N m effect).
dragon.lvlh_init.ang_velocity = [0.010, -0.015, 0.020]
dragon.grav_torque.active = False
dragon.aero_drag.active = False

dr = trick.DRBinary("checks")
dr.set_freq(trick.DR_Always)
dr.set_cycle(0.2)
ch = ["hw.truth.mean_motion", "dragon.dyn_body.mass.composite_properties.mass",
      "ring.dyn_body.mass.composite_properties.mass", "hw.sensors.valid", "hw.sensors.st_head_used",
      "hw.sensors.rps_range", "hw.sensors.rps_az", "hw.sensors.rps_el",
      "hw.sensors.true_range", "hw.sensors.true_az", "hw.sensors.true_el", "hw.sensors.gps_time"]
for i in range(3):
    ch += ["hw.truth.chaser_cm_L[%d]" % i, "hw.truth.chaser_cm_vel_L[%d]" % i,
           "hw.sensors.gyro_B[%d]" % i, "hw.sensors.dv_B[%d]" % i, "hw.sensors.true_dv_B[%d]" % i,
           "hw.sensors.gps_pos_I[%d]" % i, "hw.sensors.gps_vel_I[%d]" % i]
    for b in ("dragon", "ring"):
        ch += ["%s.dyn_body.structure.state.rot.ang_vel_this[%d]" % (b, i),
               "%s.dyn_body.composite_body.state.trans.position[%d]" % (b, i),
               "%s.dyn_body.composite_body.state.trans.velocity[%d]" % (b, i)]
        for j in range(3):
            ch += ["%s.dyn_body.structure.state.rot.T_parent_this[%d][%d]" % (b, i, j),
                   "%s.dyn_body.mass.composite_properties.inertia[%d][%d]" % (b, i, j)]
# docking camera: its readings, and the bodies' states the checker projects the port from
ch += ["hw.sensors.cam_mask", "hw.sensors.cam_blind"]
ch += ["hw.sensors.cam_xy[%d][%d]" % (f, k) for f in range(8) for k in range(2)]
for i in range(3):
    ch += ["%s.dyn_body.structure.state.trans.position[%d]" % (b, i) for b in ("dragon", "iss")]
    ch += ["iss.dyn_body.structure.state.rot.T_parent_this[%d][%d]" % (i, j) for j in range(3)]
for i in range(4):
    ch += ["hw.sensors.st_q_I_B[%d]" % i]
for c in ch:
    dr.add_variable(c)
trick.add_data_record_group(dr, trick.DR_Buffer)
