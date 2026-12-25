# SPDX-License-Identifier: Apache-2.0
################################################################################
# World-only undocking (no flight software), analysed by tools/check_undocking.py:
# starts docked, opens the hooks at 20 s, springs push Dragon off, free drift.
#
#   cd sim/SIM_rpod && ./S_main_*.exe RUN_undock/input.py
################################################################################
import os
os.environ["RPOD_NO_CFS"] = "1"
os.environ["RPOD_DOCKED"] = "1"
os.environ.setdefault("RPOD_STOP", "660")
exec(compile(open("RUN_nominal/input.py", "rb").read(), "RUN_nominal/input.py", "exec"))

trick.add_read(20.0, "docking.mech.release_cmd = 1")


def _record(name, cycle, channels):
    dr = trick.DRBinary(name)
    dr.set_freq(trick.DR_Always)
    dr.set_cycle(cycle)
    for c in channels:
        dr.add_variable(c)
    trick.add_data_record_group(dr, trick.DR_Buffer)
    return dr


# Every step through the separation, then only the drift
ch = ["docking.mech." + c for c in ("mode", "release_t", "separation_speed_mps", "separation_rate_rads",
                                    "release_clearance_m", "min_clearance_m", "detach_errors")]
ch += ["hw.truth.axial_m", "hw.truth.lateral_m"]
for b in ("dragon", "iss"):
    ch += ["%s.dyn_body.mass.composite_properties.mass" % b]
    for i in range(3):
        ch += ["%s.dyn_body.composite_body.state.trans.%s[%d]" % (b, what, i) for what in ("position", "velocity")]
        ch += ["%s.dyn_body.composite_body.state.rot.ang_vel_this[%d]" % (b, i)]
        for j in range(3):
            ch += ["%s.dyn_body.composite_body.state.rot.T_parent_this[%d][%d]" % (b, i, j),
                   "%s.dyn_body.mass.composite_properties.inertia[%d][%d]" % (b, i, j)]
undock_steps = _record("undock_steps", 0.005, ch)
trick.add_read(60.0, "undock_steps.disable()")
_record("undock_drift", 1.0, ["docking.mech.mode", "hw.truth.mean_motion", "hw.truth.axial_m", "hw.truth.lateral_m"] +
        ["hw.truth.chaser_cm_%s[%d]" % (w, i) for w in ("L", "vel_L") for i in range(3)])
