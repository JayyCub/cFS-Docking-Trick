# SPDX-License-Identifier: Apache-2.0
################################################################################
# Vehicle geometry: the "as-built hardware" the sim uses as truth.
#
# Flight software keeps its own, deliberately separate copy in its cFE tables
# (rcs_thr_tbl.c, nav_cfg_tbl.c, gnc_param_tbl.c). Differences between the two
# are modelling errors FSW has to tolerate, as on a real vehicle.
#
# Frames (right-handed):
#   Dragon structural (B): +Z out the docking port, +Y crew "up", +X = Y x Z.
#     Origin 4.0 m forward of the dry centre of mass, 0.07 m behind the port
#     interface plane (heritage: the origin of the Unity-era vehicle model
#     these coordinates were converted from).
#   ISS structural (T): +X forward, +Y starboard, +Z nadir (ISS analysis
#     coordinate system), origin at the centre of the S0 truss.
################################################################################

import math

# ---- Dragon -------------------------------------------------------------------
DRAGON_DRY_MASS = 11000.0                      # kg, everything but propellant
DRAGON_DRY_CM = [0.0, 0.0, -4.0]               # m, structural
DRAGON_DRY_INERTIA = [44000.0, 44000.0, 22000.0]  # kg m^2 about the dry CoM
DRAGON_PROP_MASS = 1000.0                      # kg loaded at the start of prox ops
DRAGON_PROP_CM = [0.0, 0.0, -4.3]              # m, tank centroid
DRAGON_PROP_INERTIA_PER_KG = [2.0, 2.0, 3.0]   # m^2 (fluid spread across the tanks)
DRAGON_DRAG_CD = 2.2
DRAGON_DRAG_AREA = 13.0                        # m^2, capsule + trunk side-on average

DRAGON_PORT_POS = [0.0, 0.0, -0.07]            # docking interface centre
DRAGON_PORT_T = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]  # port axes = structural axes

# Draco thrusters: nozzle position (structural) and force direction on the
# vehicle. Side-nozzle positions are estimated from photographs of Crew Dragon
# and lie on the hull ground/viewer/crew_dragon.js draws; SpaceX publishes none.
# Directions and the forward nozzles are heritage values (Unity-era model).
#   T00-T03 aft-facing deorbit thrusters (disabled for prox ops)
#   T04-T07 approach group, T08-T11 brake-yaw group, T12-T15 brake-pitch group
DRACO = [
    ([-0.6819, 0.3990, -0.4055], [0.0, 0.0, -1.0], 0),
    ([0.6819, 0.3990, -0.4055], [0.0, 0.0, -1.0], 0),
    ([0.6819, -0.3990, -0.4055], [0.0, 0.0, -1.0], 0),
    ([-0.6819, -0.3990, -0.4055], [0.0, 0.0, -1.0], 0),
    ([-1.0406, 1.4972, -3.1600], [0.2241, -0.5000, 0.8365], 1),
    ([1.0406, 1.4972, -3.1600], [-0.2241, -0.5000, 0.8365], 1),
    ([1.0406, -1.4972, -3.1600], [-0.2241, 0.5000, 0.8365], 1),
    ([-1.0406, -1.4972, -3.1600], [0.2241, 0.5000, 0.8365], 1),
    ([-0.8668, 1.5074, -2.8600], [0.7071, 0.0, -0.7071], 1),
    ([0.8668, 1.5074, -2.8600], [-0.7071, 0.0, -0.7071], 1),
    ([0.8668, -1.5074, -2.8600], [-0.7071, 0.0, -0.7071], 1),
    ([-0.8668, -1.5074, -2.8600], [0.7071, 0.0, -0.7071], 1),
    ([-0.7838, 1.4803, -2.6300], [-0.4330, -0.5000, -0.7500], 1),
    ([0.7838, 1.4803, -2.6300], [0.4330, -0.5000, -0.7500], 1),
    ([0.7838, -1.4803, -2.6300], [0.4330, 0.5000, -0.7500], 1),
    ([-0.7838, -1.4803, -2.6300], [-0.4330, 0.5000, -0.7500], 1),
]

IMU_POS = [0.25, 0.30, -3.70]                  # m, avionics bay, ~0.5 m from the CoM
LIDAR_POS = [0.0, 0.0, -0.07]                  # m, at the docking port, looking out of it
LIDAR_T = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
CAMERA_POS = [0.05, 0.0, -0.47]                # m, behind the hatch window, 0.4 m inside the port
CAMERA_T = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
CAMERA_FOCAL_ERROR = 0.0
ST_BORESIGHTS = [[0.6, 1.0, 0.0], [-0.6, 1.0, 0.0]]  # two heads, zenith-ish, 62 deg apart

# ---- ISS ----------------------------------------------------------------------
# Mass, centre of mass and principal moments: the JEOD verification ISS model
# (SIM_dyncomp). Its products of inertia (an earlier assembly stage) would put
# the gravity-gradient equilibrium ~26 deg off in yaw; today's ISS flies a TEA
# within a few degrees of LVLH, so the principal axes are placed at the TEA
# below (built further down, after the helpers).
ISS_MASS = 400000.0
ISS_CM = [-3.0, -1.5, 4.0]
JEOD_ISS_INERTIA = [[1.02e8, -6.96e6, -5.48e6],
                    [-6.96e6, 0.91e8, 5.90e5],
                    [-5.48e6, 5.90e5, 1.64e8]]
ISS_DRAG_CD = 2.0
ISS_DRAG_AREA = 1400.0                         # m^2 (JEOD dyncomp ISS value)

# IDA-2 on PMA-2, Node 2 forward. Docking interface plane centre, ISS
# structural. Lab (8.5 m) + Node 2 (7.2 m) + PMA-2 + IDA ahead of the S0 truss,
# on the Lab centreline ~4.5 m nadir of the truss centre. Approximate.
ISS_PORT_POS = [14.8, 0.0, 4.5]
# Port axes in ISS structural: +Z out of the port (forward), +Y zenith.
ISS_PORT_T = [[0.0, 0.0, 1.0],    # rows of T_isss_tp: columns are X_tp, Y_tp, Z_tp
              [-1.0, 0.0, 0.0],
              [0.0, -1.0, 0.0]]
ISS_REFLECTOR_POS = list(ISS_PORT_POS)         # LIDAR target at the port centre
ISS_REFLECTOR_T = [list(row) for row in ISS_PORT_T]  # and its axes: the port's

# What the docking camera recognises, station port axes (m): four marks on the
# ring and, for the last metre, a small target on the hatch 0.1 m behind it with
# a raised centre. Assumed: the layout is not a published one.
PORT_FEATURES_TP = [[0.424, 0.424, 0.0], [-0.424, 0.424, 0.0], [-0.424, -0.424, 0.0], [0.424, -0.424, 0.0],
                    [0.10, 0.0, -0.10], [-0.05, 0.087, -0.10], [-0.05, -0.087, -0.10], [0.0, 0.0, 0.0]]

# Torque equilibrium attitude the ISS flies (+XVV), relative to LVLH, rad.
ISS_TEA_YAW = math.radians(-2.0)
ISS_TEA_PITCH = math.radians(-3.5)
ISS_TEA_ROLL = math.radians(0.5)

# ---- ISS orbit at epoch ----------------------------------------------------------
ISS_SMA = 6378137.0 + 418000.0                 # m
ISS_ECC = 0.0004
ISS_INC = math.radians(51.64)
ISS_RAAN = math.radians(45.0)
ISS_ARGP = math.radians(80.0)
ISS_TANOM = math.radians(30.0)

# ---- Dragon start, relative to the ISS docking port, in ISS LVLH -----------------
# Heritage start pose from the Unity-era scenario (~25 m port to port, 24 deg
# off the docking attitude), converted to right-handed LVLH and to Dragon
# structural.
DRAGON_CM_FROM_PORT_L = [28.34006171, -0.6207294, -0.06392369]   # m
DRAGON_VEL_L = [0.0, 0.0, 0.0]                                   # m/s, rel. LVLH
T_L_B_START = [[-0.227316226, 0.268583203, -0.936050427],
               [0.945689524, -0.16848432, -0.278000653],
               [-0.232376122, -0.948407139, -0.215697104]]
DOCKED_START = False


def docked_pose():
    """(CoM from the station's port, body-to-LVLH axes) of a docked Dragon, with
    the station in the attitude it starts in."""
    T_L_T = transpose(ypr_T_T_L(ISS_TEA_YAW, ISS_TEA_PITCH, ISS_TEA_ROLL))
    facing = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]]     # port to port
    T_L_B = mat_mul(T_L_T, mat_mul(ISS_PORT_T, mat_mul(facing, transpose(DRAGON_PORT_T))))
    m = DRAGON_DRY_MASS + DRAGON_PROP_MASS
    cm = [(DRAGON_DRY_MASS * DRAGON_DRY_CM[i] + DRAGON_PROP_MASS * DRAGON_PROP_CM[i]) / m for i in range(3)]
    return mat_vec(T_L_B, [cm[i] - DRAGON_PORT_POS[i] for i in range(3)]), T_L_B


# ---- docking interface (IDSS-style), soft-capture ring ---------------------------
RING_NAME = "dragon_ring"
RING_MASS = 80.0
RING_CM = [0.0, 0.0, -0.03]                   # ring structural (face centre origin)
RING_INERTIA = [14.4, 14.4, 28.8]             # kg m^2, ~0.6 m radius ring

# Both sides follow the androgynous interface of the International Docking System
# Standard (IDSS IDD Rev F, 3.1.1.1 and 3.2.2): identical ports, which interleave
# face to face. Port angles run from port +X toward port +Y, seen from ahead of
# the port. Dragon's petals are where NASA photographs iss063e021563 and
# iss058e027548 show them (nose hinge at +Y); the station's are those of NASA's
# ISS model.
RIM_RADIUS = 0.595                             # capture ring 1160-1220 mm in diameter: the
RIM_TUBE = 0.015                               # centre and radius of its tube
RIM_SEGMENTS = 24
PETAL_BASE_R = 0.600                           # petal's outer face, on the mating plane
PETAL_HALF_SPAN = math.radians(30.0)           # half the petal's width at its base
PETAL_HEIGHT = 0.200                           # the face leans in at 45 deg, so the tips
PETAL_TIP_HALF_WIDTH = 0.080                   # leave an 800 mm passage (width: NASA's model)
PETAL_TUBE = 0.012                             # contact capsules, set inside the outline
PETAL_GAP = 0.003                              # clearance to the mated port (the many-sided rim takes some)
CHASER_PETALS_DEG = [60.0, 180.0, 300.0]       # Dragon port frame
TARGET_PETALS_DEG = [60.0, 180.0, 300.0]       # ISS port frame
# Each latch is in the face of a petal and catches a striker in the gap facing it
LATCH_RADIUS = 0.55
LATCH_HEIGHT = PETAL_BASE_R - LATCH_RADIUS     # ahead of the mating plane, on the face
CHASER_LATCH_DEG = list(CHASER_PETALS_DEG)     # Dragon port frame
# Docked: Dragon port angle a sits at ISS port angle 180 - a, and what is ahead
# of Dragon's mating plane is behind the station's.
TARGET_STRIKER_DEG = [(180.0 - a) % 360.0 for a in CHASER_LATCH_DEG]

# Soft-capture contact, for each pair of capsules (docking.py). The damping gives
# a rebound of about 0.3 of the closing speed at 0.08 m/s.
SCS_K = 5.0e4                                  # N/m
SCS_DAMPING = 12.0                             # s/m, fraction of the force per m/s of closing
SCS_MU = 0.10
SCS_SLIP_REF = 0.002                           # m/s
HULL_K = 2.0e5
HULL_C = 1.0e4
HULL_MU = 0.30


def _unit(v):
    m = math.sqrt(sum(x * x for x in v))
    return [x / m for x in v]


def interface_segments(petal_angles_deg):
    """Capsule segments (p0, p1, tube radius) of one IDSS-style interface in its
    port frame (+Z toward the other vehicle, origin at the mating face)."""
    segs = []
    z_rim = -RIM_TUBE        # rim tube centre sits behind the face, so faces meet when rims touch
    for i in range(RIM_SEGMENTS):
        a0 = 2.0 * math.pi * i / RIM_SEGMENTS
        a1 = 2.0 * math.pi * (i + 1) / RIM_SEGMENTS
        segs.append(([RIM_RADIUS * math.cos(a0), RIM_RADIUS * math.sin(a0), z_rim],
                     [RIM_RADIUS * math.cos(a1), RIM_RADIUS * math.sin(a1), z_rim], RIM_TUBE))
    # Petals: the two side edges and the tip. The capsules lie inside the real
    # outline, by as much as keeps them clear of the mated side: along the 45 deg
    # face to pass its rim, and across it at the base, where its petals start.
    base_r = RIM_RADIUS + RIM_TUBE - math.sqrt(2.0) * (RIM_TUBE + PETAL_TUBE + PETAL_GAP)
    tip_z = PETAL_HEIGHT - PETAL_TUBE
    tip_r = base_r - tip_z
    base_a = PETAL_HALF_SPAN - math.asin((PETAL_TUBE + 0.5 * PETAL_GAP) / base_r)
    tip_a = math.asin((PETAL_TIP_HALF_WIDTH - PETAL_TUBE) / tip_r)
    for ad in petal_angles_deg:
        a = math.radians(ad)
        base, tip = ([[r * math.cos(a + s * h), r * math.sin(a + s * h), z] for s in (-1.0, 1.0)]
                     for r, h, z in ((base_r, base_a, 0.0), (tip_r, tip_a, tip_z)))
        segs += [(base[0], tip[0], PETAL_TUBE), (base[1], tip[1], PETAL_TUBE), (tip[0], tip[1], PETAL_TUBE)]
    return segs



RING_EXTEND = 0.30                             # ring face ahead of the port when extended (m)

# (name, centre, axis, segment length, radius) in ISS structural. Approximate.
ISS_HULL = [
    ("node2",    [8.6, 0.0, 4.5],  [1, 0, 0], 2.6, 2.2),
    ("pma2",     [12.7, 0.0, 4.5], [1, 0, 0], 0.4, 0.95),
    ("lab",      [0.0, 0.0, 4.5],  [1, 0, 0], 4.1, 2.2),
    ("columbus", [8.6, 5.6, 4.5],  [0, 1, 0], 2.4, 2.2),
    ("kibo",     [8.6, -7.0, 4.5], [0, 1, 0], 6.8, 2.2),
    ("truss",    [0.0, 0.0, 0.0],  [0, 1, 0], 40.0, 1.2),
]

# Dragon hull spheres (name, centre, radius), Dragon structural; kept clear of
# the docking mechanism.
DRAGON_HULL = [
    ("nose",    [0.0, 0.0, -1.30], 0.95),
    ("capsule", [0.0, 0.0, -2.80], 1.60),
    ("shield",  [0.0, 0.0, -4.40], 1.85),
    ("trunk",   [0.0, 0.0, -6.60], 1.85),
]

# ---- small matrix helpers (no numpy in the input processor) ----------------------
def mat_vec(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(M):
    return [[M[j][i] for j in range(3)] for i in range(3)]


def ypr_T_T_L(yaw, pitch, roll):
    """T_body_lvlh for a 3-2-1 yaw-pitch-roll rotation from LVLH."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return [[cp * cy, cp * sy, -sp],
            [sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp],
            [cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp]]


def jacobi_eigen(A):
    """Eigenvalues / eigenvector columns of a symmetric 3x3 (cyclic Jacobi)."""
    A = [row[:] for row in A]
    V = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    for _ in range(50):
        if abs(A[0][1]) + abs(A[0][2]) + abs(A[1][2]) < 1e-12 * (abs(A[0][0]) + abs(A[1][1]) + abs(A[2][2])):
            break
        for p in range(2):
            for q in range(p + 1, 3):
                if A[p][q] == 0.0:
                    continue
                th = 0.5 * math.atan2(2.0 * A[p][q], A[q][q] - A[p][p])
                c, s_ = math.cos(th), math.sin(th)
                for k in range(3):
                    akp, akq = A[k][p], A[k][q]
                    A[k][p], A[k][q] = c * akp - s_ * akq, s_ * akp + c * akq
                for k in range(3):
                    apk, aqk = A[p][k], A[q][k]
                    A[p][k], A[q][k] = c * apk - s_ * aqk, s_ * apk + c * aqk
                for k in range(3):
                    vkp, vkq = V[k][p], V[k][q]
                    V[k][p], V[k][q] = c * vkp - s_ * vkq, s_ * vkp + c * vkq
    return [A[i][i] for i in range(3)], V


def _principal_at_tea():
    w, V = jacobi_eigen(JEOD_ISS_INERTIA)
    # principal moment nearest each structural axis
    moments = []
    for a in range(3):
        e = max(range(3), key=lambda k: abs(V[a][k]))
        moments.append(w[e])
    T_T_L = ypr_T_T_L(ISS_TEA_YAW, ISS_TEA_PITCH, ISS_TEA_ROLL)   # columns: LVLH axes in body
    D = [[moments[i] if i == j else 0.0 for j in range(3)] for i in range(3)]
    return mat_mul(mat_mul(T_T_L, D), transpose(T_T_L))


ISS_INERTIA = _principal_at_tea()


def port_to_struct(port_pos, port_T, p):
    q = mat_vec(port_T, p)
    return [port_pos[i] + q[i] for i in range(3)]
