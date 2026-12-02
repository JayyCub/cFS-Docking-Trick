################################################################################
# Docking system: soft-capture ring body, IDSS-style contact geometry, hull
# contact geometry, latches and mechanism settings.
# Requires geometry.py, time_environment.py and vehicles.py.
#
# IDSS-style interface (androgynous): each side has a rim and three guide
# petals that lean inward. Dragon's petals sit at 90/210/330 deg in its port
# frame and the ISS petals at 30/150/270 deg in the ISS port frame, so when the
# vehicles line up the petals interleave; when they don't, petal edges ride on
# each other and cam the chaser into line, or knock it away.
################################################################################

import math

RING_NAME = "dragon_ring"
RING_MASS = 80.0
RING_CM = [0.0, 0.0, -0.03]                   # ring structural (face centre origin)
RING_INERTIA = [14.4, 14.4, 28.8]             # kg m^2, ~0.6 m radius ring

RIM_RADIUS = 0.60
RIM_TUBE = 0.03                                # capsule radius
RIM_SEGMENTS = 12
PETAL_BASE_R = 0.50
PETAL_BASE_HALF_SPAN = math.radians(22.0)
PETAL_TIP_R = 0.33
PETAL_HEIGHT = 0.22
PETAL_TUBE = 0.02
CHASER_PETALS_DEG = [90.0, 210.0, 330.0]       # Dragon port frame
TARGET_PETALS_DEG = [30.0, 150.0, 270.0]       # ISS port frame
LATCH_RADIUS = 0.55
CHASER_LATCH_DEG = [30.0, 150.0, 270.0]        # Dragon port frame
# Docked: Dragon port angle a sits at ISS port angle 180 - a.
TARGET_STRIKER_DEG = [(180.0 - a) % 360.0 for a in CHASER_LATCH_DEG]

SCS_K = 1.0e5                                  # N/m  petal / rim contact stiffness
SCS_C = 2.5e3                                  # N s/m
SCS_MU = 0.10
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
    for ad in petal_angles_deg:
        a = math.radians(ad)
        tip = [PETAL_TIP_R * math.cos(a), PETAL_TIP_R * math.sin(a), PETAL_HEIGHT]
        for s in (-1.0, 1.0):
            b = a + s * PETAL_BASE_HALF_SPAN
            base = [PETAL_BASE_R * math.cos(b), PETAL_BASE_R * math.sin(b), 0.0]
            segs.append((base, tip, PETAL_TUBE))
    return segs


def add_capsule(model, name, body, param, p0, p1, radius):
    fp = trick.Cylinder()
    fp.thisown = 0
    fp.set_name(name)
    fp.position = [0.5 * (p0[i] + p1[i]) for i in range(3)]
    fp.normal = _unit([p1[i] - p0[i] for i in range(3)])
    fp.length = math.sqrt(sum((p1[i] - p0[i]) ** 2 for i in range(3)))
    fp.radius = radius
    fp.param_name = param
    fp.mass_body_name = body
    model.add_facet(fp)


def add_sphere(model, name, body, param, center, radius):
    fp = trick.FlatPlateCircular()
    fp.thisown = 0
    fp.set_name(name)
    fp.position = center
    fp.normal = [0.0, 0.0, 1.0]
    fp.radius = radius
    fp.param_name = param
    fp.mass_body_name = body
    model.add_facet(fp)


def port_to_struct(port_pos, port_T, p):
    q = mat_vec(port_T, p)
    return [port_pos[i] + q[i] for i in range(3)]


# ---- ring body ---------------------------------------------------------------------
ring.dyn_body.set_name(RING_NAME)
ring.mass_init.set_subject_body(ring.dyn_body.mass)
ring.mass_init.properties.mass = RING_MASS
ring.mass_init.properties.position = RING_CM
ring.mass_init.properties.inertia[0] = [RING_INERTIA[0], 0.0, 0.0]
ring.mass_init.properties.inertia[1] = [0.0, RING_INERTIA[1], 0.0]
ring.mass_init.properties.inertia[2] = [0.0, 0.0, RING_INERTIA[2]]
ring.mass_init.properties.pt_orientation.data_source = trick.Orientation.InputEigenRotation
ring.mass_init.properties.pt_orientation.eigen_angle = 0.0
ring.mass_init.properties.pt_orientation.eigen_axis = [0.0, 0.0, 1.0]
dynamics.dyn_manager.add_body_action(ring.mass_init)

# Start at the extended rest pose on Dragon, moving with it.
_dragon_cm = [(DRAGON_DRY_MASS * DRAGON_DRY_CM[i] + DRAGON_PROP_MASS * DRAGON_PROP_CM[i]) /
              (DRAGON_DRY_MASS + DRAGON_PROP_MASS) for i in range(3)]
RING_EXTEND = 0.30
_ring_rest = port_to_struct(DRAGON_PORT_POS, DRAGON_PORT_T, [0.0, 0.0, RING_EXTEND])
ring.trans_init.set_subject_body(ring.dyn_body)
ring.trans_init.action_name = "ring_trans_init"
ring.trans_init.reference_ref_frame_name = "dragon.composite_body"
ring.trans_init.body_frame_id = "structure"
ring.trans_init.position = [_ring_rest[i] - _dragon_cm[i] for i in range(3)]
ring.trans_init.velocity = [0.0, 0.0, 0.0]
dynamics.dyn_manager.add_body_action(ring.trans_init)

ring.rot_init.set_subject_body(ring.dyn_body)
ring.rot_init.action_name = "ring_rot_init"
ring.rot_init.reference_ref_frame_name = "dragon.composite_body"
ring.rot_init.body_frame_id = "structure"
ring.rot_init.orientation.data_source = trick.Orientation.InputMatrix
ring.rot_init.orientation.trans = transpose(DRAGON_PORT_T)
ring.rot_init.ang_velocity = [0.0, 0.0, 0.0]
dynamics.dyn_manager.add_body_action(ring.rot_init)

for _ctl, _src, _sph in ((ring.earth_grav_control, "Earth", False), (ring.sun_grav_control, "Sun", True),
                         (ring.moon_grav_control, "Moon", True)):
    _ctl.source_name = _src
    _ctl.active = True
    _ctl.spherical = _sph
    if not _sph:
        _ctl.degree = 20
        _ctl.order = 20
    _ctl.gradient = False
    ring.dyn_body.grav_interaction.add_control(_ctl)
ring.dyn_body.integ_frame_name = "Earth.inertial"
ring.dyn_body.translational_dynamics = True
ring.dyn_body.rotational_dynamics = True

# ---- contact parameters and interactions -------------------------------------------
# Off until the mechanism enables it near the port. (JEOD evaluates derivatives
# once during initialization, before the relative states are meaningful.)
contact.contact.active = False
# Every facet pair without a registered interaction (most of them, by design)
# produces this warning at initialization.
trick.MessageHandler.add_suppressed_code("interactions/contactinitialization_warns")

# Each body gets its own material names and only cross-body pairs interact:
# JEOD would otherwise pair facets of the same body (adjacent rim segments
# overlap by construction).
for _pname in ("scs_active", "scs_passive", "hull_dragon", "hull_iss"):
    _cp = trick.ContactParams()
    _cp.thisown = 0
    _cp.set_name(_pname)
    contact.factory.add_facet_params(_cp)

for _p1, _p2, _k, _c, _mu in (("scs_active", "scs_passive", SCS_K, SCS_C, SCS_MU),
                              ("hull_dragon", "hull_iss", HULL_K, HULL_C, HULL_MU)):
    _pi = trick.SpringPairInteraction()
    _pi.thisown = 0
    _pi.params_1 = _p1
    _pi.params_2 = _p2
    _pi.spring_k = _k
    _pi.damping_b = _c
    _pi.mu = _mu
    contact.contact.register_interaction(_pi)

# ---- ring (Dragon soft-capture system) geometry, ring structural = port axes --------
contact.ring_model.struct_body_name = RING_NAME
for _i, (_a, _b, _r) in enumerate(interface_segments(CHASER_PETALS_DEG)):
    add_capsule(contact.ring_model, "ring_scs_%02d" % _i, RING_NAME, "scs_active", _a, _b, _r)

# ---- ISS: IDA-2 passive interface + coarse hull, ISS structural ---------------------
contact.iss_model.struct_body_name = "iss"
for _i, (_a, _b, _r) in enumerate(interface_segments(TARGET_PETALS_DEG)):
    add_capsule(contact.iss_model, "ida2_scs_%02d" % _i, "iss", "scs_passive",
                port_to_struct(ISS_PORT_POS, ISS_PORT_T, _a), port_to_struct(ISS_PORT_POS, ISS_PORT_T, _b), _r)

# (name, centre, axis, segment length, radius) in ISS structural. Approximate.
ISS_HULL = [
    ("node2",    [8.6, 0.0, 4.5],  [1, 0, 0], 2.6, 2.2),
    ("pma2",     [12.7, 0.0, 4.5], [1, 0, 0], 0.4, 0.95),
    ("lab",      [0.0, 0.0, 4.5],  [1, 0, 0], 4.1, 2.2),
    ("columbus", [8.6, 5.6, 4.5],  [0, 1, 0], 2.4, 2.2),
    ("kibo",     [8.6, -7.0, 4.5], [0, 1, 0], 6.8, 2.2),
    ("truss",    [0.0, 0.0, 0.0],  [0, 1, 0], 40.0, 1.2),
]
for _n, _c, _ax, _len, _r in ISS_HULL:
    _h = [0.5 * _len * a for a in _ax]
    add_capsule(contact.iss_model, "iss_hull_" + _n, "iss", "hull_iss",
                [_c[i] - _h[i] for i in range(3)], [_c[i] + _h[i] for i in range(3)], _r)

# ---- Dragon hull, Dragon structural (kept clear of the docking mechanism) ----------
contact.dragon_model.struct_body_name = "dragon"
DRAGON_HULL = [
    ("nose",    [0.0, 0.0, -1.30], 0.95),
    ("capsule", [0.0, 0.0, -2.80], 1.60),
    ("shield",  [0.0, 0.0, -4.40], 1.85),
    ("trunk",   [0.0, 0.0, -6.60], 1.85),
]
for _n, _c, _r in DRAGON_HULL:
    add_sphere(contact.dragon_model, "dragon_hull_" + _n, "dragon", "hull_dragon", _c, _r)

# ---- mechanism ------------------------------------------------------------------------
m = docking.mech
m.chaser_port_pos = DRAGON_PORT_POS
m.chaser_port_T = DRAGON_PORT_T
m.target_port_pos = ISS_PORT_POS
m.target_port_T = ISS_PORT_T
m.ring_extend_m = RING_EXTEND
m.extend_now_m = RING_EXTEND
for _l in range(3):
    _a = math.radians(CHASER_LATCH_DEG[_l])
    m.latch_pos_ring[_l] = [LATCH_RADIUS * math.cos(_a), LATCH_RADIUS * math.sin(_a), 0.0]
    _b = math.radians(TARGET_STRIKER_DEG[_l])
    m.striker_pos_iss[_l] = port_to_struct(ISS_PORT_POS, ISS_PORT_T,
                                           [LATCH_RADIUS * math.cos(_b), LATCH_RADIUS * math.sin(_b), 0.0])

m.lock_k = [4.0e5, 4.0e5, 4.0e5]
m.lock_c = [8.0e3, 8.0e3, 8.0e3]
m.lock_kr = [4.0e4, 4.0e4, 4.0e4]
m.lock_cr = [1.1e3, 1.1e3, 1.1e3]
m.att_k = [3.0e3, 3.0e3, 3.0e3]
m.att_c = [1.5e3, 1.5e3, 1.5e3]
m.att_kr = [1.0e3, 1.0e3, 1.0e3]
m.att_cr = [4.0e2, 4.0e2, 4.0e2]
m.stroke_axial_m = 0.12
m.stroke_lateral_m = 0.10
m.stroke_angle_rad = math.radians(5.0)
m.latch_k = 1.0e5
m.latch_c = 3.0e3
m.latch_axial_window_m = 0.012
m.latch_radial_window_m = 0.020
m.latch_max_speed = 0.20
m.contact_detect_N = 10.0
m.contact_enable_range_m = 3.0
m.settle_time_s = 20.0
m.settle_rate_mps = 0.005
m.settle_max_s = 120.0
m.gain_ramp_s = 10.0
m.retract_rate_mps = 0.006
m.hard_lateral_tol_m = 0.006
m.hard_axial_tol_m = 0.006
m.hard_angle_tol_rad = math.radians(0.6)
m.auto_retract = 1

docking.mate_attach.set_subject_body(dragon.dyn_body)
docking.mate_attach.set_parent_body(iss.dyn_body)
docking.mate_attach.action_name = "hard_mate"
docking.ring_attach.set_subject_body(ring.dyn_body)
docking.ring_attach.set_parent_body(dragon.dyn_body)
docking.ring_attach.action_name = "ring_captive"
