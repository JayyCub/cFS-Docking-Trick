# SPDX-License-Identifier: Apache-2.0
################################################################################
# Vehicle hardware: Draco RCS, sensors, ISS CMG control, truth geometry, and
# the SimLink connection to cFS. Requires geometry.py.
################################################################################

import os

# ---- Draco RCS -----------------------------------------------------------------------
hw.rcs.num_thrusters = len(DRACO)
hw.rcs.thrust_N = 400.0
hw.rcs.isp_s = 300.0
hw.rcs.rise_time_s = 0.004
hw.rcs.tail_off_s = 0.008
hw.rcs.isol_travel_s = 0.05                 # isolation valves (assumed)
for _i, (_pos, _dir, _en) in enumerate(DRACO):
    hw.rcs.pos_struct[_i] = _pos
    hw.rcs.dir_struct[_i] = _dir
    hw.rcs.enabled[_i] = _en
hw.rcs.seed = 11
hw.rcs.thrust_scale_sigma = 0.02            # 2 % thrust variation unit to unit
hw.rcs.misalign_sigma_rad = math.radians(0.3)

# ---- Sensors ---------------------------------------------------------------------------
s = hw.sensors
s.seed = 7
s.imu_pos_struct = IMU_POS
s.gyro_bias = [1.5e-6, -1.0e-6, 2.0e-6]     # rad/s, ~0.3-0.4 deg/h
s.gyro_noise = 1.0e-5                        # rad/s per sample
s.accel_bias = [2.0e-5, -1.5e-5, 3.0e-5]    # m/s^2, 2-3 micro-g
s.dv_noise = 1.0e-5                          # m/s per cycle

for _h, _b in enumerate(ST_BORESIGHTS):
    s.st_boresight_struct[_h] = _b
s.st_noise_cross = 5.0e-5                    # ~10 arcsec
s.st_noise_roll = 4.0e-4                     # ~80 arcsec about the boresight
s.st_sun_excl = math.radians(26.0)
s.st_earth_excl = math.radians(20.0)

s.rps_pos_struct = LIDAR_POS
s.rps_T_struct_sensor = LIDAR_T
s.reflector_pos_iss = ISS_REFLECTOR_POS
s.target_port_T_iss_port = ISS_REFLECTOR_T
s.rps_range_min = 0.3
s.rps_range_max = 250.0
s.rps_fov_half = math.radians(35.0)
s.rps_pose_range = 30.0
s.rps_range_sigma = 0.005
s.rps_range_sigma_frac = 0.001
s.rps_angle_sigma = 5.0e-4
s.rps_pose_sigma = 3.0e-3

# Docking camera: assumed values, not those of a real one
s.cam_pos_struct = CAMERA_POS
s.cam_T_struct_sensor = CAMERA_T
s.cam_num_features = len(PORT_FEATURES_TP)
for _i, _f in enumerate(PORT_FEATURES_TP):  # on the port as built
    s.cam_feature_iss[_i] = [ISS_PORT_POS[_k] + sum(ISS_PORT_T[_k][_j] * _f[_j] for _j in range(3)) for _k in range(3)]
s.cam_sigma = 2.0e-4                         # about a third of a pixel
s.cam_focal_error = CAMERA_FOCAL_ERROR
s.cam_fov_half = math.radians(25.0)
s.cam_range_max = 50.0
s.cam_sun_excl = math.radians(30.0)

s.gps_common_sigma = 3.0                     # m, shared by both receivers
s.gps_indep_sigma = 0.5                      # m, each receiver
s.gps_tau = 300.0
s.gps_vel_sigma = 0.02
s.iss_link_period = 1.0
s.iss_att_sigma = math.radians(0.02)       # ISS attitude knowledge: slowly drifting ...
s.iss_att_tau = 600.0
s.iss_att_white = math.radians(0.002)      # ... plus a little jitter per broadcast

# ---- ISS attitude control (CMGs) ---------------------------------------------------------
hw.iss_acs.active = True
hw.iss_acs.set_tea_ypr(ISS_TEA_YAW, ISS_TEA_PITCH, ISS_TEA_ROLL)
hw.iss_acs.kp = [1.0e4, 1.0e4, 1.6e4]
hw.iss_acs.kd = [1.4e6, 1.3e6, 2.3e6]
hw.iss_acs.torque_max = 500.0
hw.iss_acs.momentum_max = 19000.0
hw.iss_acs.auto_tea = 1             # hold the stack's gravity-gradient equilibrium (the TEA above
hw.iss_acs.tea_update_s = 10.0      #   seeds the axis matching); re-trims after docking
hw.iss_acs.desat_start = 0.8        # thruster desaturation above 80 % CMG momentum
hw.iss_acs.desat_gain = 0.01
hw.iss_acs.desat_torque_max = 200.0

# ---- Truth geometry ------------------------------------------------------------------------
hw.truth.chaser_port_pos = DRAGON_PORT_POS
hw.truth.chaser_port_T = DRAGON_PORT_T
hw.truth.target_port_pos = ISS_PORT_POS
hw.truth.target_port_T = ISS_PORT_T

# ---- SimLink (cFS) ---------------------------------------------------------------------------
# RPOD_NO_CFS=1 runs the world alone (valves closed), e.g. for dynamics checks.
hw.simlink.enabled = 0 if os.environ.get("RPOD_NO_CFS") else 1
hw.simlink.cfs_host = os.environ.get("RPOD_CFS_HOST", "127.0.0.1")
hw.simlink.cfs_port = 5005
hw.simlink.listen_port = 5006
hw.simlink.timeout_ms = 500.0
hw.simlink.resync_wait_ms = 50.0
hw.simlink.hold_until_cfs = 1
hw.simlink.hold_max_s = 1800.0
