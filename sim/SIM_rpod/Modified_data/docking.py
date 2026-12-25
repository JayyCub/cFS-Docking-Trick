# SPDX-License-Identifier: Apache-2.0
################################################################################
# Docking system: soft-capture ring body, IDSS-style contact geometry, hull
# contact geometry, latches and mechanism settings.
# Requires geometry.py, time_environment.py and vehicles.py.
#
# IDSS-style interface (androgynous): each side has a rim and three guide
# petals that lean inward, at 60/180/300 deg in its own port frame, with a latch
# in each petal and a striker in each gap. Face to face, one side's petals fill
# the other's gaps; when the vehicles are not lined up, petal edges ride on each
# other and cam the chaser into line, or knock it away.
################################################################################

import math

# Interface geometry constants and interface_segments() live in geometry.py
# (shared with the 3D viewer).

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
_ring_out = 0.0 if DOCKED_START else RING_EXTEND
_ring_rest = port_to_struct(DRAGON_PORT_POS, DRAGON_PORT_T, [0.0, 0.0, _ring_out])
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
        # Same field as Dragon. A lower degree only moves the ring a micrometre
        # on its springs, but the force difference on its 4 m lever arm is a
        # spurious ~5e-3 N m torque on the vehicle, as large as Dragon's real
        # gravity-gradient torque (tools/check_world.py's momentum check
        # caught it).
        _ctl.degree = VEHICLE_GRAVITY_DEGREE
        _ctl.order = VEHICLE_GRAVITY_DEGREE
    _ctl.gradient = False
    ring.dyn_body.grav_interaction.add_control(_ctl)
ring.dyn_body.integ_frame_name = "Earth.inertial"
ring.dyn_body.translational_dynamics = True
ring.dyn_body.rotational_dynamics = True

# ---- contact parameters and interactions -------------------------------------------
# Off until the mechanism's first update turns it on. (JEOD evaluates
# derivatives once during initialization, before the relative states are
# meaningful.) From then on hull contact is always evaluated.
contact.contact.active = False
# Every facet pair without a registered interaction (most of them, by design)
# produces this warning at initialization.
trick.MessageHandler.add_suppressed_code("interactions/contactinitialization_warns")

# Each body gets its own material names and only cross-body pairs interact:
# JEOD would otherwise pair facets of the same body.
for _pname in ("hull_dragon", "hull_iss"):
    _cp = trick.ContactParams()
    _cp.thisown = 0
    _cp.set_name(_pname)
    contact.factory.add_facet_params(_cp)

for _p1, _p2, _k, _c, _mu in (("hull_dragon", "hull_iss", HULL_K, HULL_C, HULL_MU),):
    _pi = trick.SpringPairInteraction()
    _pi.thisown = 0
    _pi.params_1 = _p1
    _pi.params_2 = _p2
    _pi.spring_k = _k
    _pi.damping_b = _c
    _pi.mu = _mu
    contact.contact.register_interaction(_pi)

# ---- ISS: coarse hull, ISS structural -----------------------------------------------
contact.iss_model.struct_body_name = "iss"
for _n, _c, _ax, _len, _r in ISS_HULL:
    _h = [0.5 * _len * a for a in _ax]
    add_capsule(contact.iss_model, "iss_hull_" + _n, "iss", "hull_iss",
                [_c[i] - _h[i] for i in range(3)], [_c[i] + _h[i] for i in range(3)], _r)

# ---- Dragon hull, Dragon structural (kept clear of the docking mechanism) ----------
contact.dragon_model.struct_body_name = "dragon"
for _n, _c, _r in DRAGON_HULL:
    add_sphere(contact.dragon_model, "dragon_hull_" + _n, "dragon", "hull_dragon", _c, _r)

# ---- mechanism ------------------------------------------------------------------------
m = docking.mech
m.chaser_port_pos = DRAGON_PORT_POS
m.chaser_port_T = DRAGON_PORT_T
m.target_port_pos = ISS_PORT_POS
m.target_port_T = ISS_PORT_T
m.ring_extend_m = RING_EXTEND
m.extend_now_m = _ring_out
for _l in range(3):
    _a = math.radians(CHASER_LATCH_DEG[_l])
    m.latch_pos_ring[_l] = [LATCH_RADIUS * math.cos(_a), LATCH_RADIUS * math.sin(_a), LATCH_HEIGHT]
    _b = math.radians(TARGET_STRIKER_DEG[_l])
    m.striker_pos_iss[_l] = port_to_struct(ISS_PORT_POS, ISS_PORT_T,
                                           [LATCH_RADIUS * math.cos(_b), LATCH_RADIUS * math.sin(_b), -LATCH_HEIGHT])

m.lock_k = [4.0e5, 4.0e5, 4.0e5]
m.lock_c = [8.0e3, 8.0e3, 8.0e3]
m.lock_kr = [4.0e4, 4.0e4, 4.0e4]
m.lock_cr = [1.1e3, 1.1e3, 1.1e3]
m.att_k = [3.0e3, 3.0e3, 3.0e3]
m.att_c = [1.5e3, 1.5e3, 1.5e3]
m.att_kr = [1.0e3, 1.0e3, 1.0e3]
m.att_cr = [4.0e2, 4.0e2, 4.0e2]
# Capture damping (Dragon against the ISS, once all three latches hold). Sized
# for this model, not from published data: about 0.8 of critical for Dragon
# turning about the port on the compliant ring, and again on the stiffened one.
# Without it Dragon was still swinging by up to 1.5 deg when the hooks closed.
m.cap_att_c = [6.0e3, 6.0e3, 6.0e3]
m.cap_att_cr = [2.5e4, 2.5e4, 1.0e4]
m.cap_lock_c = [6.0e3, 6.0e3, 6.0e3]
m.cap_lock_cr = [1.2e5, 1.2e5, 4.0e4]
m.stroke_axial_m = 0.12
m.stroke_lateral_m = 0.10
m.stroke_angle_rad = math.radians(5.0)
# Soft-capture contact: the ring's rim and petals (ring structural = port axes)
# against IDA-2's (ISS structural)
_segs = interface_segments(CHASER_PETALS_DEG)
m.scs_ring_n = len(_segs)
for _i, (_a, _b, _r) in enumerate(_segs):
    m.scs_ring[_i] = list(_a) + list(_b) + [_r]
_segs = interface_segments(TARGET_PETALS_DEG)
m.scs_iss_n = len(_segs)
for _i, (_a, _b, _r) in enumerate(_segs):
    m.scs_iss[_i] = (port_to_struct(ISS_PORT_POS, ISS_PORT_T, _a) +
                     port_to_struct(ISS_PORT_POS, ISS_PORT_T, _b) + [_r])
m.scs_k = SCS_K
m.scs_damping = SCS_DAMPING
m.scs_mu = SCS_MU
m.scs_slip_ref = SCS_SLIP_REF

m.latch_k = 1.0e5
m.latch_c = 3.0e3
m.latch_axial_window_m = 0.012
m.latch_radial_window_m = 0.020
m.latch_max_speed = 0.20
m.contact_detect_N = 10.0
m.contact_enable_range_m = 1.0
m.settle_time_s = 20.0
m.settle_rate_mps = 0.005
m.settle_max_s = 120.0
m.gain_ramp_s = 10.0
m.retract_rate_mps = 0.006
m.hard_lateral_tol_m = 0.006
m.hard_axial_tol_m = 0.006
m.hard_angle_tol_rad = math.radians(0.6)
m.auto_retract = 1
# Hull contact broad phase (DockingMechanism::gate_hull): evaluate an ISS hull
# facet only while Dragon's hull could reach it, switched on 1 m outside that
# bound and off 2 m outside it. Off until it has been checked against a forced
# hull strike (tools/sim_set.py can steer Dragon into Node 2) and profiled with
# RUN_profile; with it off, every hull pair is evaluated as before.
m.hull_gate = 0
m.hull_gate_material = "hull_iss"
m.hull_gate_on_m = 1.0
m.hull_gate_off_m = 2.0

docking.mate_attach.set_subject_body(dragon.dyn_body)
docking.mate_attach.set_parent_body(iss.dyn_body)
docking.mate_attach.action_name = "hard_mate"
docking.ring_attach.set_subject_body(ring.dyn_body)
docking.ring_attach.set_parent_body(dragon.dyn_body)
docking.ring_attach.action_name = "ring_captive"
docking.mate_detach.set_subject_body(dragon.dyn_body)
docking.mate_detach.action_name = "hooks_open"
docking.mate_detach.terminate_on_error = True

# Undocking. The springs are sized for 0.05 m/s: k = m v^2 / stroke^2 with the two
# vehicles' reduced mass, about 11.7 t. Assumed, like the hook drive time; the
# docking standard leaves separation to each vehicle.
m.unlatch_time_s = 10.0
m.sep_k = 1.17e4
m.sep_stroke_m = 0.05
m.sep_clear_m = 0.40        # both sides' petals, 0.20 m each

if DOCKED_START:
    # Ring in, vehicles lined up: the first update closes the hooks the usual way
    m.mode = 3              # DOCK_RETRACTING
    m.gain_blend = 1.0
