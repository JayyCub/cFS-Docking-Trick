# SPDX-License-Identifier: Apache-2.0
################################################################################
# Epoch, time scales, Earth environment and integration.
################################################################################

# ---- Epoch -------------------------------------------------------------------
jeod_time.time_manager_init.initializer = "UTC"
jeod_time.time_manager_init.sim_start_format = trick.TimeEnum.calendar
jeod_time.time_utc.set_date_and_time(2026, 12, 1, 18, 0, 0.0)

jeod_time.time_tai.initialize_from_name = "UTC"
jeod_time.time_ut1.initialize_from_name = "TAI"
jeod_time.time_tt.initialize_from_name = "TAI"
jeod_time.time_gmst.initialize_from_name = "UT1"
jeod_time.time_tai.update_from_name = "Dyn"
jeod_time.time_ut1.update_from_name = "TAI"
jeod_time.time_utc.update_from_name = "TAI"
jeod_time.time_tt.update_from_name = "TAI"
jeod_time.time_gmst.update_from_name = "UT1"

# TAI - UTC = 37 s (no leap second since 2017); UT1 - UTC ~ +0.05 s.
jeod_time.time_utc.true_utc = False
jeod_time.time_ut1.true_ut1 = False
jeod_time.time_converter_tai_utc.override_data_table = True
jeod_time.time_converter_tai_utc.leap_sec_override_val = 37
jeod_time.time_converter_tai_ut1.override_data_table = True
jeod_time.time_converter_tai_ut1.tai_to_ut1_override_val = -36.95

# ---- Integration ---------------------------------------------------------------
dynamics.dyn_manager_init.sim_integ_opt = trick.sim_services.Runge_Kutta_4
dynamics.dyn_manager.deriv_ephem_update = False

# ---- Earth ---------------------------------------------------------------------
# Earth orientation: precession / nutation / sidereal rotation; polar motion off
# (no current EOP table in the sim).
earth.rnp.enable_polar = False

# MET atmosphere, solar cycle 25 declining phase (Dec 2026): F10.7 ~ 130 sfu.
earth.atmos.geo_index_type = trick.METAtmosphere.ATMOS_MET_GI_AP
earth.atmos.geo_index = 15.0
earth.atmos.F10 = 130.0
earth.atmos.F10B = 130.0

# The atmosphere co-rotates with the Earth.
earth.wind_velocity.omega = earth.rnp.planet_omega
earth.wind_velocity.set_omega_scale_table(0.0, 1.0)


# GGM05C truncated to 8x8 for both vehicles: the usual choice for proximity-ops
# simulation (J2 and the low-degree terms dominate; both vehicles share the
# model, so it adds no artificial relative acceleration). Gravity evaluation is
# the single biggest cost in this sim, and 20x20 is ~5x the work of 8x8.
VEHICLE_GRAVITY_DEGREE = 8


def configure_gravity(veh, degree=VEHICLE_GRAVITY_DEGREE):
    """Earth GGM05C to the given degree/order, Sun and Moon point masses."""
    veh.earth_grav_control.source_name = "Earth"
    veh.earth_grav_control.active = True
    veh.earth_grav_control.spherical = False
    veh.earth_grav_control.degree = degree
    veh.earth_grav_control.order = degree
    veh.earth_grav_control.gradient = True   # needed for gravity-gradient torque

    veh.sun_grav_control.source_name = "Sun"
    veh.sun_grav_control.active = True
    veh.sun_grav_control.spherical = True
    veh.sun_grav_control.gradient = False

    veh.moon_grav_control.source_name = "Moon"
    veh.moon_grav_control.active = True
    veh.moon_grav_control.spherical = True
    veh.moon_grav_control.gradient = False

    veh.dyn_body.grav_interaction.add_control(veh.earth_grav_control)
    veh.dyn_body.grav_interaction.add_control(veh.sun_grav_control)
    veh.dyn_body.grav_interaction.add_control(veh.moon_grav_control)

    veh.dyn_body.integ_frame_name = "Earth.inertial"
    veh.dyn_body.translational_dynamics = True
    veh.dyn_body.rotational_dynamics = True
    veh.pfix.reference_name = "Earth"
    veh.lvlh.reference_name = "Earth"
    veh.orb_elem.reference_name = "Earth"
    veh.grav_torque.active = True


def configure_drag(veh, cd, area_m2):
    """Ballistic drag: constant Cd and reference area."""
    veh.aero_drag.active = True
    veh.aero_drag.ballistic_drag.option = trick.DefaultAero.DRAG_OPT_CD
    veh.aero_drag.ballistic_drag.Cd = cd
    veh.aero_drag.ballistic_drag.area = area_m2
