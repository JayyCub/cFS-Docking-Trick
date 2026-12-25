# SPDX-License-Identifier: Apache-2.0
################################################################################
# Nominal Dragon -> ISS IDA-2 approach from ~25 m, flown by cFS.
#
#   cd sim/SIM_rpod && ./S_main_*.exe RUN_nominal/input.py
#
# Environment switches:
#   RPOD_NO_CFS=1      run without flight software (valves stay closed)
#   RPOD_REALTIME=1    pace the sim to wall-clock time (for watching)
#   RPOD_STOP=<s>      stop time (default 3600 s)
#   RPOD_VS_PORT=<n>   Trick variable server port for the viewer (default 7777)
#   RPOD_SEED=<n>      Monte Carlo case: disperse start pose, mass properties,
#                      orbit geometry and hardware errors (Modified_data/dispersions.py)
#   RPOD_FAILURES=1    with RPOD_SEED: one random hardware failure as well
#   RPOD_DOCKED=1      start docked, for an undocking
#   RPOD_SCENARIO=<name>  start pose and failures (Modified_data/scenarios.py;
#                      default nominal)
################################################################################

import os

trick.sim_services.exec_set_trap_sigfpe(1)

def _exec(path):
    exec(compile(open(path, "rb").read(), path, "exec"), globals())

_exec("Modified_data/geometry.py")
_exec("Modified_data/time_environment.py")

_scenario = os.environ.get("RPOD_SCENARIO") or "nominal"
_exec("Modified_data/scenarios.py")
if _scenario not in SCENARIOS:
    raise SystemExit("RPOD_SCENARIO=%s: no such scenario (%s)" % (_scenario, ", ".join(SCENARIOS)))
DRAGON_CM_FROM_PORT_L, DRAGON_VEL_L = scenario_start(_scenario, DRAGON_CM_FROM_PORT_L, DRAGON_VEL_L)

_seed = os.environ.get("RPOD_SEED")
if _seed:
    import json, random
    _exec("Modified_data/dispersions.py")
    _rng = random.Random(int(_seed))
    disperse_geometry(_rng)
    disperse_ports(dispersion_rng("ports", int(_seed)))
    disperse_camera(dispersion_rng("camera", int(_seed)))

if os.environ.get("RPOD_DOCKED") == "1" or SCENARIOS[_scenario].get("docked"):
    DOCKED_START = True
    DRAGON_CM_FROM_PORT_L, T_L_B_START = docked_pose()
    DRAGON_VEL_L = [0.0, 0.0, 0.0]

_exec("Modified_data/vehicles.py")
_exec("Modified_data/hardware.py")
if _seed:
    disperse_hardware(_rng, int(_seed))
    print("RPOD_DISPERSIONS seed=%s %s" % (_seed, json.dumps(DISPERSION_LOG)))
_exec("Modified_data/docking.py")
_exec("Modified_data/logging.py")

log_rpod(0.2)

print("RPOD_SCENARIO %s" % _scenario)
for _t, _event in scenario_events(_scenario):
    trick.add_read(_t, _event)
if os.environ.get("RPOD_FAILURES") == "1":
    if not _seed:
        raise SystemExit("RPOD_FAILURES=1 draws the failure from RPOD_SEED: set it")
    _failure = random_failure(dispersion_rng("failure", int(_seed)))
    print("RPOD_FAILURE %s" % json.dumps(_failure))
    for _t, _event in _failure["events"]:
        trick.add_read(_t, _event)

# Variable server on a fixed port, so the viewer / ground console can find it.
trick.var_server_set_port(int(os.environ.get("RPOD_VS_PORT", "7777")))
trick.var_allow_connections()

if os.environ.get("RPOD_REALTIME"):
    trick.real_time_enable()
    trick.exec_set_software_frame(0.05)
else:
    trick.real_time_disable()

trick.exec_set_enable_freeze(True)
trick.exec_set_terminate_time(float(os.environ.get("RPOD_STOP", "3600")))
