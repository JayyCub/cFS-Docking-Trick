# SPDX-License-Identifier: Apache-2.0
################################################################################
# Selectable scenarios: where Dragon starts, and what fails on the way in.
#
#   RPOD_SCENARIO=<name>   (./run.sh --scenario <name>, or the console's picker)
#
# SCENARIOS is plain data, so the ground tools read it too (ground/scenarios.py).
# Each entry:
#   title, summary   for people
#   expect           what tools/run_scenarios.py requires of an unattended run:
#                    "dock" (hard mate, no abort), "hold" (fault protection
#                    stops the approach and waits for the operator) or "abort"
#                    (guidance retreats)
#   start            optional overrides of geometry.py's start pose: offset_m,
#                    added to Dragon's CoM position in ISS LVLH (x is away from
#                    the port along +V-bar, y to starboard, z down), and
#                    velocity_mps relative to LVLH
#   faults           [(variable, start s, duration s or None for good), ...]:
#                    the variable is a fault switch of the hardware models. The
#                    failed value is 1, except for a thruster's "enabled" (0).
#                    A nominal flight is on its long approach, 20 m to 3 m, from
#                    about 245 s to 420 s; most fault protection is armed only
#                    during an approach.
#
# Faults act on the simulated hardware only. Flight software is told nothing:
# it has to notice, as it would in flight. The default, "nominal", changes
# nothing, and RPOD_SEED's dispersions add to any scenario.
################################################################################

SCENARIOS = {
    "nominal": {
        "title": "Nominal approach",
        "summary": "From 25 m on the approach axis, everything working.",
        "expect": "dock",
    },
    "far_start": {
        "title": "Far, off-axis start",
        "summary": "Starts 55 m out and about 7 m off the docking axis, beyond the range "
                   "where the LIDAR can measure the port's attitude.",
        "expect": "dock",
        "start": {"offset_m": [30.0, 4.0, -2.0]},
    },
    "thruster_out": {
        "title": "Stuck-closed thruster",
        "summary": "One of the four Dracos that push Dragon forward stops firing during the "
                   "approach. Fault protection should notice the missing thrust and hold.",
        "expect": "hold",
        "faults": [("hw.rcs.enabled[4]", 300.0, None)],
    },
    "lidar_loss": {
        "title": "LIDAR lost for good",
        "summary": "The LIDAR dies during the approach and stays dead.",
        "expect": "abort",
        "faults": [("hw.sensors.rps_fail", 300.0, None)],
    },
    "lidar_dropout": {
        "title": "LIDAR dropout",
        "summary": "The LIDAR goes blind for 15 seconds during the approach, then recovers.",
        "expect": "dock",
        "faults": [("hw.sensors.rps_fail", 300.0, 15.0)],
    },
    "gps_outage": {
        "title": "GPS outage",
        "summary": "Dragon's GPS receiver stops a minute in and stays off. The LIDAR has to "
                   "carry relative navigation.",
        "expect": "dock",
        "faults": [("hw.sensors.gps_fail", 60.0, None)],
    },
    "star_tracker_outage": {
        "title": "Star tracker outage",
        "summary": "No star tracker for two minutes: attitude coasts on the gyros.",
        "expect": "dock",
        "faults": [("hw.sensors.st_fail", 250.0, 120.0)],
    },
    "imu_failure": {
        "title": "IMU failure",
        "summary": "The inertial unit dies during the approach. Fault protection should abort "
                   "and retreat.",
        "expect": "abort",
        "faults": [("hw.sensors.imu_fail", 300.0, None)],
    },
}


def scenario_start(name, cm_from_port, velocity):
    """The start position and velocity for a scenario, from the nominal ones."""
    start = SCENARIOS[name].get("start", {})
    offset = start.get("offset_m", [0.0, 0.0, 0.0])
    return ([cm_from_port[i] + offset[i] for i in range(3)],
            list(start.get("velocity_mps", velocity)))


def scenario_events(name):
    """[(time s, "variable = value"), ...] in time order."""
    events = []
    for variable, start, duration in SCENARIOS[name].get("faults", []):
        failed = 0 if ".enabled[" in variable else 1
        events.append((start, "%s = %d" % (variable, failed)))
        if duration is not None:
            events.append((start + duration, "%s = %d" % (variable, 1 - failed)))
    return sorted(events)
