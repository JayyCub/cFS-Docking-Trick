# SPDX-License-Identifier: Apache-2.0
################################################################################
# ISS and Dragon: mass properties, initial states, gravity and drag.
# Requires geometry.py and time_environment.py to have been exec'd.
################################################################################

# ---- ISS --------------------------------------------------------------------------
iss.dyn_body.set_name("iss")

iss.mass_init.set_subject_body(iss.dyn_body.mass)
iss.mass_init.properties.mass = ISS_MASS
iss.mass_init.properties.position = ISS_CM
for _i in range(3):
    iss.mass_init.properties.inertia[_i] = ISS_INERTIA[_i]
iss.mass_init.properties.pt_orientation.data_source = trick.Orientation.InputEigenRotation
iss.mass_init.properties.pt_orientation.eigen_angle = 0.0
iss.mass_init.properties.pt_orientation.eigen_axis = [0.0, 0.0, 1.0]
dynamics.dyn_manager.add_body_action(iss.mass_init)

iss.orb_init.set_subject_body(iss.dyn_body)
iss.orb_init.action_name = "iss_orbit_init"
iss.orb_init.reference_ref_frame_name = "Earth.inertial"
iss.orb_init.body_frame_id = "composite_body"
iss.orb_init.set = trick.DynBodyInitOrbit.SmaEccIncAscnodeArgperTanom
iss.orb_init.orbit_frame_name = "Earth.inertial"
iss.orb_init.planet_name = "Earth"
iss.orb_init.semi_major_axis = ISS_SMA
iss.orb_init.eccentricity = ISS_ECC
iss.orb_init.inclination = ISS_INC
iss.orb_init.ascending_node = ISS_RAAN
iss.orb_init.arg_periapsis = ISS_ARGP
iss.orb_init.true_anomaly = ISS_TANOM
dynamics.dyn_manager.add_body_action(iss.orb_init)

# Attitude: the torque equilibrium attitude, co-rotating with LVLH.
_T_T_L = ypr_T_T_L(ISS_TEA_YAW, ISS_TEA_PITCH, ISS_TEA_ROLL)
iss.lvlh_rot_init.set_subject_body(iss.dyn_body)
iss.lvlh_rot_init.action_name = "iss_att_init"
iss.lvlh_rot_init.planet_name = "Earth"
iss.lvlh_rot_init.body_frame_id = "structure"
iss.lvlh_rot_init.orientation.data_source = trick.Orientation.InputMatrix
iss.lvlh_rot_init.orientation.trans = _T_T_L
iss.lvlh_rot_init.ang_velocity = [0.0, 0.0, 0.0]
dynamics.dyn_manager.add_body_action(iss.lvlh_rot_init)

configure_gravity(iss)
configure_drag(iss, ISS_DRAG_CD, ISS_DRAG_AREA)

# ---- Dragon (dry structure) --------------------------------------------------------
dragon.dyn_body.set_name("dragon")

dragon.mass_init.set_subject_body(dragon.dyn_body.mass)
dragon.mass_init.properties.mass = DRAGON_DRY_MASS
dragon.mass_init.properties.position = DRAGON_DRY_CM
dragon.mass_init.properties.inertia[0] = [DRAGON_DRY_INERTIA[0], 0.0, 0.0]
dragon.mass_init.properties.inertia[1] = [0.0, DRAGON_DRY_INERTIA[1], 0.0]
dragon.mass_init.properties.inertia[2] = [0.0, 0.0, DRAGON_DRY_INERTIA[2]]
dragon.mass_init.properties.pt_orientation.data_source = trick.Orientation.InputEigenRotation
dragon.mass_init.properties.pt_orientation.eigen_angle = 0.0
dragon.mass_init.properties.pt_orientation.eigen_axis = [0.0, 0.0, 1.0]
dynamics.dyn_manager.add_body_action(dragon.mass_init)

# ---- Dragon propellant: its own mass body, attached at the tank centroid -----------
prop.body.set_name("dragon_propellant")
prop.inertia_per_kg = DRAGON_PROP_INERTIA_PER_KG
prop.mass_init.set_subject_body(prop.body)
prop.mass_init.properties.mass = DRAGON_PROP_MASS
prop.mass_init.properties.position = [0.0, 0.0, 0.0]
prop.mass_init.properties.inertia[0] = [DRAGON_PROP_INERTIA_PER_KG[0] * DRAGON_PROP_MASS, 0.0, 0.0]
prop.mass_init.properties.inertia[1] = [0.0, DRAGON_PROP_INERTIA_PER_KG[1] * DRAGON_PROP_MASS, 0.0]
prop.mass_init.properties.inertia[2] = [0.0, 0.0, DRAGON_PROP_INERTIA_PER_KG[2] * DRAGON_PROP_MASS]
prop.mass_init.properties.pt_orientation.data_source = trick.Orientation.InputEigenRotation
prop.mass_init.properties.pt_orientation.eigen_angle = 0.0
prop.mass_init.properties.pt_orientation.eigen_axis = [0.0, 0.0, 1.0]
dynamics.dyn_manager.add_body_action(prop.mass_init)

prop.attach.set_subject_body(prop.body)
prop.attach.set_parent_body(dragon.dyn_body)
prop.attach.action_name = "attach_propellant"
prop.attach.offset_pstr_cstr_pstr = DRAGON_PROP_CM
prop.attach.pstr_cstr.data_source = trick.Orientation.InputMatrix
prop.attach.pstr_cstr.trans = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
dynamics.dyn_manager.add_body_action(prop.attach)

# ---- Dragon initial state, relative to the ISS LVLH frame --------------------------
# Port position relative to the ISS CoM, in LVLH (the ISS starts in its TEA).
_port_from_cm_T = [ISS_PORT_POS[i] - ISS_CM[i] for i in range(3)]
_port_from_cm_L = mat_vec(transpose(_T_T_L), _port_from_cm_T)
_dragon_cm_L = [_port_from_cm_L[i] + DRAGON_CM_FROM_PORT_L[i] for i in range(3)]

dragon.lvlh_init.set_subject_body(dragon.dyn_body)
dragon.lvlh_init.action_name = "dragon_lvlh_init"
dragon.lvlh_init.planet_name = "Earth"
dragon.lvlh_init.body_frame_id = "composite_body"
# The ISS LVLH frame object must be configured before the chaser init uses it.
iss.lvlh.lvlh_state.subject_name = "iss.composite_body"
iss.lvlh.lvlh_state.planet_name = "Earth"
dragon.lvlh_init.set_lvlh_frame_object(iss.lvlh.lvlh_state)
dragon.lvlh_init.position = _dragon_cm_L
dragon.lvlh_init.velocity = DRAGON_VEL_L
dragon.lvlh_init.orientation.data_source = trick.Orientation.InputMatrix
dragon.lvlh_init.orientation.trans = transpose(T_L_B_START)   # T_body_lvlh
dragon.lvlh_init.ang_velocity = [0.0, 0.0, 0.0]               # co-rotating with LVLH
dynamics.dyn_manager.add_body_action(dragon.lvlh_init)

configure_gravity(dragon)
configure_drag(dragon, DRAGON_DRAG_CD, DRAGON_DRAG_AREA)
