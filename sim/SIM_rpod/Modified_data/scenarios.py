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
#                    stops the approach and waits for the operator), "abort"
#                    (guidance retreats), "hover" (stays off the port until
#                    the operator ends it) or "depart" (undocks and leaves on
#                    a passively safe drift)
#   docked           True: start hard mated instead of on the approach
#   start            optional overrides of geometry.py's start pose: offset_m,
#                    added to Dragon's CoM position in ISS LVLH (x is away from
#                    the port along +V-bar, y to starboard, z down), and
#                    velocity_mps relative to LVLH
#   stop_s           how long an unattended run flies, s (default: the tool's)
#   max_prop_kg      propellant allowed for a docking (default: MSN-010's 30)
#   faults           [(variable, start s, duration s or None for good), ...]:
#                    the variable is a fault switch of the hardware models. The
#                    failed value is 1, except for a thruster's "enabled" (0)
#                    and its valve delays (0.1 s).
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
    "long_approach": {
        "title": "Long approach",
        "summary": "Starts 235 m out on the docking axis, near the LIDAR's limit, and stops at 220 m "
                   "as well as 20 m and 3 m. About 25 minutes in real time.",
        "expect": "dock",
        "start": {"offset_m": [210.0, -7.7, 14.6]},
        "stop_s": 1900.0,
        "max_prop_kg": 75.0,
    },
    "thruster_out": {
        "title": "Stuck-closed thruster",
        "summary": "One of the four Dracos that push Dragon forward stops firing during the "
                   "approach. Fault protection should notice the missing thrust and hold.",
        "expect": "hold",
        "faults": [("hw.rcs.enabled[4]", 300.0, None)],
    },
    "thruster_stuck_open": {
        "title": "Stuck-open thruster",
        "summary": "One of the Dracos that brake Dragon jams open during the approach. "
                   "Flight software closes its isolation valve and flies on without it.",
        "expect": "dock",
        "faults": [("hw.rcs.stuck_open[8]", 300.0, None)],
    },
    "thruster_no_shutoff": {
        "title": "Stuck-open thruster, no shutoff",
        "summary": "The same Draco jams open and its isolation valve is jammed as well, so it fires "
                   "until its propellant is gone. Dragon hovers against it: end it with ABORT.",
        "expect": "hover",
        "faults": [("hw.rcs.isol_stuck[8]", 1.0, None), ("hw.rcs.stuck_open[8]", 300.0, None)],
    },
    "thruster_slow": {
        "title": "Slow thruster valve",
        "summary": "One of the Dracos that push Dragon forward opens and closes a tenth of a "
                   "second late.",
        "expect": "dock",
        "faults": [("hw.rcs.open_delay_s[4]", 60.0, None), ("hw.rcs.close_delay_s[4]", 60.0, None)],
    },
    "lidar_loss": {
        "title": "LIDAR lost for good",
        "summary": "The LIDAR dies during the approach and stays dead. Dragon docks on its camera.",
        "expect": "dock",
        "faults": [("hw.sensors.rps_fail", 300.0, None)],
    },
    "lidar_camera_loss": {
        "title": "LIDAR and camera lost",
        "summary": "Both relative sensors die during the approach. Dragon coasts for half a minute, "
                   "then fault protection should abort.",
        "expect": "abort",
        "faults": [("hw.sensors.rps_fail", 300.0, None), ("hw.sensors.cam_fail", 300.0, None)],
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
    "undock": {
        "title": "Undocking",
        "summary": "Starts docked. Arm, then undock: the hooks open, springs push Dragon off, and "
                   "it backs away onto a drift that stays clear of the station.",
        "expect": "depart",
        "docked": True,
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
        failed, good = ("0", "1") if ".enabled[" in variable else ("0.1", "0") if "_delay_s[" in variable else ("1", "0")
        events.append((start, "%s = %s" % (variable, failed)))
        if duration is not None:
            events.append((start + duration, "%s = %s" % (variable, good)))
    return sorted(events)
