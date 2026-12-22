# SPDX-License-Identifier: Apache-2.0
################################################################################
# Monte Carlo dispersions, driven by RPOD_SEED (see tools/monte_carlo.sh).
#
#   disperse_geometry(rng)  before vehicles.py: start pose, mass properties, orbit
#   disperse_hardware(rng, seed)
#                           after hardware.py: sensor and thruster unit errors;
#                           seed also reseeds the sensor and RCS generators
#
# Each draw is a plausible as-built / as-flown variation, not a fault. Flight
# software keeps its nominal tables, so every dispersion is a modelling error it
# has to absorb.
################################################################################

import math

DISPERSION_LOG = {}


def _unit_vec(rng):
    while True:
        v = [rng.gauss(0, 1) for _ in range(3)]
        n = math.sqrt(sum(x * x for x in v))
        if n > 1e-9:
            return [x / n for x in v]


def _rot_about(axis, ang):
    x, y, z = axis
    c, s, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def disperse_geometry(rng):
    global DRAGON_CM_FROM_PORT_L, DRAGON_VEL_L, T_L_B_START, DRAGON_DRY_MASS, DRAGON_DRY_CM
    global DRAGON_PROP_MASS, ISS_TANOM, ISS_RAAN
    # Start position: within ~1.5 m of nominal; small residual drift.
    d = [rng.gauss(0, 0.6) for _ in range(3)]
    DRAGON_CM_FROM_PORT_L = [DRAGON_CM_FROM_PORT_L[i] + d[i] for i in range(3)]
    DRAGON_VEL_L = [rng.gauss(0, 0.003) for _ in range(3)]
    # Start attitude: nominal (already 24 deg off) turned another few degrees.
    ang = math.radians(abs(rng.gauss(0, 4.0)))
    T_L_B_START = mat_mul(_rot_about(_unit_vec(rng), ang), T_L_B_START)
    # Mass properties
    DRAGON_DRY_MASS *= 1.0 + rng.gauss(0, 0.02)
    DRAGON_DRY_CM = [DRAGON_DRY_CM[0] + rng.gauss(0, 0.02), DRAGON_DRY_CM[1] + rng.gauss(0, 0.02),
                     DRAGON_DRY_CM[2] + rng.gauss(0, 0.05)]
    DRAGON_PROP_MASS = max(300.0, DRAGON_PROP_MASS + rng.gauss(0, 100.0))
    # Where in the orbit (Sun / eclipse / star tracker geometry) and orbit plane
    ISS_TANOM = rng.uniform(0, 2 * math.pi)
    ISS_RAAN = rng.uniform(0, 2 * math.pi)
    DISPERSION_LOG.update(start_offset_m=d, start_att_extra_deg=math.degrees(ang),
                          dry_mass=DRAGON_DRY_MASS, prop_mass=DRAGON_PROP_MASS,
                          true_anomaly_deg=math.degrees(ISS_TANOM), raan_deg=math.degrees(ISS_RAAN))


def disperse_hardware(rng, seed):
    s = hw.sensors
    s.seed = 1000 + seed
    hw.rcs.seed = 2000 + seed
    gb = [rng.gauss(0, 2.0e-6) for _ in range(3)]
    ab = [rng.gauss(0, 3.0e-5) for _ in range(3)]
    s.gyro_bias = gb
    s.accel_bias = ab
    s.imu_pos_struct = [IMU_POS[i] + rng.gauss(0, 0.05) for i in range(3)]
    DISPERSION_LOG.update(gyro_bias=gb, accel_bias=ab)   # (Trick array proxies don't list())
