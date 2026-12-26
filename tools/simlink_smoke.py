#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
SimLink smoke test — stands in for the Trick/JEOD sim to verify the cFS side end
to end, quickly and without the full world model:
SIM_IO (framing, lock-step) -> NAV (sensors -> navigation) -> GNC (phases, control law)
-> RCS (allocation, PWM) -> SIM_IO.

Sends SIM_STATE frames (Seq 1..N) exactly the way UdpTelemetrySender.cs does and checks
each is answered by a CRC-valid THRUSTER_CMD echoing the same Seq. Since SimLink v4 the
frames carry raw sensor readings, so a small truth model (class Truth) flies the chaser —
docking port on the approach axis, upright, CW gravity — and produces consistent IMU,
star tracker and LIDAR readings for NAV. It translates (no rotation) under the thruster
commands, from the RCS table directions; responds=False freezes the "hardware".

SimLink v6 on (right-handed frames): the ISS flies a circular orbit, so the star
tracker reports inertial attitude, the gyro reads orbit rate, GPS and the ISS
proximity-link broadcast carry J2000 state vectors, and CW gravity acts in NASA
LVLH axes (+X V-bar, +Y negative orbit normal, +Z nadir). The chaser is held
at the docking attitude, so its body axes are the docking frame D. Scenario:

  1. IDLE (guidance inhibited at boot)       -> all valves closed while NAV converges
  2. crew THC +Z (hand controller)           -> GNC MANUAL, approach group T04-T07 firing
  3. sticks released, still MANUAL           -> rate hold only (no translation)
  4. ground GO, chaser drifting in 5 cm/s    -> GNC CORRECT, braking pulses
  5. ground ABORT                            -> DEPART: retreat burn (brake group), then
                                                IDLE once the free drift is passively safe
  6. corrupt frame                           -> dropped, not answered

FDIR (realism phase 3 — LC watchpoints/actionpoints -> SC RTSs, wall-clock paced):
  7. GO, then sim silent 5 s                 -> LC AP 0 -> SC RTS 2 -> GNC ABORT (DEPART)
  8. re-arm (SC RTS 4), GO, silent again     -> aborts again (AP 0 was re-armed)
  9. re-arm, GO, reach APPROACH, then burns
     that change nothing (thrusters dead)    -> LC AP 1 -> SC RTS 3 -> GNC HOLD

NAV fault protection (realism phase 4b):
 10. GO, reach APPROACH, IMU fails           -> NAV invalid 2 s -> LC AP 2 -> RTS 2 ABORT
 11. GO, reach APPROACH, chaser jumps 2 m    -> LIDAR fixes rejected -> LC AP 3 -> RTS 3 HOLD

Approach envelope (realism phase 5):
 12. GO, reach APPROACH, closing at 0.45 m/s
     with the thrusters dead                 -> overspeed -> LC AP 4 -> RTS 3 HOLD
 13. re-arm; chaser 6 m off-axis at 15 m     -> out of corridor -> LC AP 5 -> RTS 2 ABORT

Command authority:
 14. HOLD after the abort, drifting in        -> HOLD recorded, valves closed (only GO
                                                clears the abort latch); GO -> pulses

 15. re-arm, GO, reach APPROACH, then a
     2 deg/s roll the thrusters don't stop    -> attitude lost -> LC AP 7 -> RTS 2 ABORT
 16. GO while still rolling                   -> refused; once the roll stops, accepted;
     rolling again at 3 deg/s, not settled    -> LC AP 7 -> ABORT on the turn rate alone
 17. T08 taken out of use mid-retreat         -> the others brake; T13 as well: refused;
     T09's isolation valve closed, then opened -> THRUSTER_CMD says so, T09 not fired

Camera navigation:
 18. re-arm, GO, reach APPROACH, LIDAR dies   -> approach goes on for 35 s on the camera;
     then the camera dies too                 -> no fix for 30 s -> LC AP 2 -> RTS 2 ABORT

Undocking:
 19. docked: UNDOCK refused, ARM then UNDOCK  -> MechCmd asks for the hooks, valves closed;
     hooks open                               -> valves closed 10 s, then backs away and
                                                 burns with the brake group, then IDLE;
                                                 GO refused

Usage (cFS running, SIM_IO DestHost resolving to this machine, CI_LAB on --ci-port):
    python3 tools/simlink_smoke.py [--host 127.0.0.1]

Wire format: docs/SIMLINK_ICD.md (mirrors fsw/apps/sim_io/fsw/inc/simlink_icd.h).
"""
import argparse
import math
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402

SYNC = 0x324B4C53
VERSION = 9
TYPE_SIM_STATE = 1
TYPE_THRUSTER_CMD = 3
N_THR = 16

HDR = struct.Struct("<IHHIId")                                   # 24 B
STATE = struct.Struct("<fI3f3f4f3f4fI3f3f" "d3d3d" "d3d3d4f" "16f2I")    # 304 B (v8)
THR = struct.Struct(f"<Ii{N_THR}f2I")                            # 80 B (v9)
TRL = struct.Struct("<HH")                                       # 4 B
assert HDR.size == 24 and STATE.size == 304 and THR.size == 80

SENSOR_IMU, SENSOR_ST, SENSOR_RPS, SENSOR_RPS_POSE = 0x1, 0x2, 0x4, 0x8
SENSOR_GPS, SENSOR_ISS_LINK, SENSOR_CAM = 0x10, 0x20, 0x40
POSE_MAX_RANGE = 30.0
LIDAR_MIN_RANGE = 0.3
MECH_CAPTURE, MECH_HARD_MATE = 0x1, 0x4
MECH_CMD_RELEASE = 0x1
CYCLE_DT = 0.2

# Geometry, as in cFS nav_cfg_tbl.c: target port (= LIDAR reflector) relative to the
# ISS CoM in ISS structural axes; the ISS flies with its axes on LVLH here.
TARGET_PORT_T = (17.8, 1.5, 0.5)
# Docking frame D in LVLH: X_D = +Y_L, Y_D = -Z_L (zenith), Z_D = -X_L (into the ISS)
D2L = ((0, 0, -1), (1, 0, 0), (0, -1, 0))          # rows: v_L = D2L * v_D
# Docking camera and what it looks for, as in cFS nav_cfg_tbl.c
CAM_FROM_PORT = (0.05, 0.0, -0.4)
CAM_FEATURES_TP = ((0.424, 0.424, 0.0), (-0.424, 0.424, 0.0), (-0.424, -0.424, 0.0), (0.424, -0.424, 0.0),
                   (0.10, 0.0, -0.10), (-0.05, 0.087, -0.10), (-0.05, -0.087, -0.10), (0.0, 0.0, 0.0))
Q_S_TP = (0.0, 1.0, 0.0, 0.0)                     # target port seen from the docked-attitude LIDAR

# Thruster push directions and enables from cFS rcs_thr_tbl.c; rated 400 N, 12000 kg
THRUST_N, MASS_KG = 400.0, 12000.0
THR_DIR = [(0, 0, -1)] * 4 + [
    (0.2241, -0.5, 0.8365), (-0.2241, -0.5, 0.8365), (-0.2241, 0.5, 0.8365), (0.2241, 0.5, 0.8365),
    (0.7071, 0, -0.7071), (-0.7071, 0, -0.7071), (-0.7071, 0, -0.7071), (0.7071, 0, -0.7071),
    (-0.4330, -0.5, -0.75), (0.4330, -0.5, -0.75), (0.4330, 0.5, -0.75), (-0.4330, 0.5, -0.75),
]
THR_ENABLED = [False] * 4 + [True] * 12

# ISS circular orbit (equatorial for simplicity; NAV only needs a consistent state)
MU = 3.986004418e14
ORBIT_R = 6378137.0 + 418000.0
MEAN_MOTION = math.sqrt(MU / ORBIT_R ** 3)
ORBIT_V = ORBIT_R * MEAN_MOTION


def mat_vec(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def mat_t_vec(M, v):
    return [sum(M[j][i] * v[j] for j in range(3)) for i in range(3)]


def quat_from_cols(x, y, z):
    """Hamilton (x, y, z, w) of the rotation whose matrix has columns x, y, z."""
    m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, 0.25 * s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = (0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s, (m[1][0] - m[0][1]) / s)
    return q if q[3] >= 0 else tuple(-c for c in q)


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


Q_L_D = quat_from_cols(*[[D2L[i][j] for i in range(3)] for j in range(3)])


def iss_state(t):
    """ISS CoM position / velocity (J2000) and its LVLH axes (columns, J2000)."""
    th = MEAN_MOTION * t
    r = (ORBIT_R * math.cos(th), ORBIT_R * math.sin(th), 0.0)
    v = (-ORBIT_V * math.sin(th), ORBIT_V * math.cos(th), 0.0)
    z = (-math.cos(th), -math.sin(th), 0.0)      # nadir
    y = (0.0, 0.0, -1.0)                          # -orbit normal
    x = (y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0])
    return r, v, (x, y, z)

PHASES = db.PHASES

GNC_CMD_MID = db.GNC_APP_CMD_MID
GNC_GO, GNC_ABORT = db.GNC_APP_GO_CC, db.GNC_APP_ABORT_CC
GNC_HOLD = db.GNC_APP_HOLD_CC
NAV_CMD_MID = db.NAV_CMD_MID
GNC_NAV_RESET = db.NAV_RESET_FILTER_CC

SC_CMD_MID = db.SC_CMD_MID
SC_START_RTS = db.SC_START_RTS_CC
RTS_FDIR_REARM = db.RTS_FDIR_REARM


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Truth:
    """Chaser held at the docking attitude (body = docking frame D). pos = chaser
    docking port minus target port, D axes (z < 0 while short of the port).
    Velocity changes through the thruster commands (thrust(), unless responds is
    False) and set_vel(); roll_rate turns it about the docking axis, untouched by
    thrusters (use it with responds False, as thrust() assumes no rotation); the IMU reports the sum as that cycle's Δv."""

    def __init__(self, gap=40.0, lat=(0.0, 0.0)):
        self.pos = [lat[0], lat[1], -gap]
        self.vel = [0.0, 0.0, 0.0]
        self.pending = None
        self.dv_cmd = [0.0, 0.0, 0.0]
        self.imu_ok = True
        self.lidar_ok = True
        self.camera_ok = False
        self.responds = True
        self.roll = 0.0                         # rad about the docking axis (body from D)
        self.roll_rate = 0.0                    # rad/s
        self.mech = 0                           # docking-mechanism switches (SIMLINK_MECH_*)

    def to_body(self, v):
        c, s = math.cos(self.roll), math.sin(self.roll)
        return [c * v[0] + s * v[1], c * v[1] - s * v[0], v[2]]

    def thrust(self, on_times):
        """Valve on-times for the coming cycle -> Δv (body = D, no rotation)."""
        if not self.responds or self.mech:      # docked: the station holds it
            return
        for t, d, en in zip(on_times, THR_DIR, THR_ENABLED):
            if en and t > 0:
                for i in range(3):
                    self.dv_cmd[i] += d[i] * THRUST_N * t / MASS_KG

    def set_vel(self, vx=None, vy=None, vz=None):
        v = list(self.vel)
        for i, x in enumerate((vx, vy, vz)):
            if x is not None:
                v[i] = x
        self.pending = v

    def cm_lvlh(self):
        """Chaser reference point relative to the ISS CoM, LVLH (the port-to-CoM offset
        along the docking axis doesn't change the CW accelerations meaningfully)."""
        p = mat_vec(D2L, self.pos)
        return [TARGET_PORT_T[i] + p[i] for i in range(3)]

    def step(self):
        """Advance one cycle; return the non-gravitational Δv (body)."""
        if self.mech:
            self.vel = [0.0, 0.0, 0.0]
            return [0.0, 0.0, 0.0]
        new = self.pending or list(self.vel)
        self.pending = None
        new = [new[i] + self.dv_cmd[i] for i in range(3)]
        self.dv_cmd = [0.0, 0.0, 0.0]
        dv = [new[i] - self.vel[i] for i in range(3)]
        # impulse at mid-interval (NAV's model): average old/new velocity over the cycle
        v = [(self.vel[i] + new[i]) / 2 for i in range(3)]
        n, sub = MEAN_MOTION, 10
        h = CYCLE_DT / sub
        for _ in range(sub):
            r_L = self.cm_lvlh()
            v_L = mat_vec(D2L, v)
            a_L = (2 * n * v_L[2], -n * n * r_L[1], 3 * n * n * r_L[2] - 2 * n * v_L[0])
            a = mat_t_vec(D2L, a_L)
            for i in range(3):
                v[i] += a[i] * h
                new[i] += a[i] * h
                self.pos[i] += v[i] * h
        self.vel = new
        self.roll += self.roll_rate * CYCLE_DT
        return self.to_body(dv)

    def lidar(self):
        """Range / az / el from the chaser port to the target port; sensor axes = body."""
        p = self.to_body([-x for x in self.pos])
        rng = math.sqrt(sum(x * x for x in p))
        return rng, math.atan2(p[0], p[2]), math.asin(p[1] / rng)

    def camera(self):
        """x/z, y/z of each port feature from the docking camera, and which it sees."""
        xy, mask = [], 0
        for i, (fx, fy, fz) in enumerate(CAM_FEATURES_TP):
            # target port axes to D: turned 180 deg about Y; the camera sits at CAM_FROM_PORT, body axes
            p = self.to_body([-fx - self.pos[0], fy - self.pos[1], -fz - self.pos[2]])
            p = [a - b for a, b in zip(p, CAM_FROM_PORT)]
            if p[2] > 0 and math.hypot(p[0], p[1]) < p[2] * math.tan(math.radians(25.0)):
                xy += [p[0] / p[2], p[1] / p[2]]
                mask |= 1 << i
            else:
                xy += [0.0, 0.0]
        return xy, mask


def sim_state_frame(seq, sim_time, truth, thc=(0, 0, 0), rhc=(0, 0, 0)):
    length = HDR.size + STATE.size + TRL.size
    dv = truth.step()
    rng, az, el = truth.lidar()
    r_iss, v_iss, (lx, ly, lz) = iss_state(sim_time)
    q_I_L = quat_from_cols(lx, ly, lz)
    q_D_B = (0.0, 0.0, math.sin(truth.roll / 2), math.cos(truth.roll / 2))
    q_I_B = quat_mul(quat_mul(q_I_L, Q_L_D), q_D_B)     # star tracker: attitude, inertial
    # gyro: the LVLH rate (orbit rate about the -orbit normal), seen in D
    w_B = truth.to_body(mat_t_vec(D2L, (0.0, -MEAN_MOTION, 0.0)))
    w_B[2] += truth.roll_rate
    q_S_TP = quat_mul((0.0, 0.0, -q_D_B[2], q_D_B[3]), Q_S_TP)
    # chaser GPS: ISS state plus the relative offset (velocity: LVLH-frame drift ignored)
    r_L = truth.cm_lvlh()
    cols = (lx, ly, lz)
    off = [sum(cols[j][i] * r_L[j] for j in range(3)) for i in range(3)]
    gps_p = [r_iss[i] + off[i] for i in range(3)]
    cam_xy, cam_mask = truth.camera() if truth.camera_ok else ([0.0] * 16, 0)
    lidar = 0 if rng < LIDAR_MIN_RANGE or not truth.lidar_ok else SENSOR_RPS | (SENSOR_RPS_POSE if rng <= POSE_MAX_RANGE else 0)
    imu = SENSOR_IMU if truth.imu_ok else 0
    body = HDR.pack(SYNC, VERSION, TYPE_SIM_STATE, seq, length, sim_time) + STATE.pack(
        CYCLE_DT,
        imu | SENSOR_ST | lidar | (SENSOR_CAM if cam_mask else 0) | SENSOR_GPS | SENSOR_ISS_LINK,
        *w_B,                                  # gyro: inertial rate (orbit rate)
        *dv,                                   # IMU Δv over the cycle
        *q_I_B,                                # star tracker q_I_B
        rng, az, el,                           # LIDAR
        *q_S_TP,                               # LIDAR pose (used only when flagged)
        truth.mech,
        *thc, *rhc,
        sim_time, *gps_p, *v_iss,              # GPS
        sim_time, *r_iss, *v_iss, *q_I_L,      # ISS broadcast (ISS axes on LVLH)
        *cam_xy, cam_mask, 0,                  # docking camera
    )
    return body + TRL.pack(crc16(body), 0)


def parse_thruster_cmd(data):
    if len(data) != HDR.size + THR.size + TRL.size:
        return None, f"length {len(data)}"
    sync, ver, typ, seq, length, sim_time = HDR.unpack_from(data, 0)
    if sync != SYNC or ver != VERSION or typ != TYPE_THRUSTER_CMD or length != len(data):
        return None, f"header sync={sync:#x} ver={ver} type={typ} len={length}"
    crc, _ = TRL.unpack_from(data, len(data) - TRL.size)
    if crc16(data[: len(data) - TRL.size]) != crc:
        return None, "CRC"
    n, phase, *on, mech_cmd, isolated = THR.unpack_from(data, HDR.size)
    return {"seq": seq, "sim_time": sim_time, "phase": phase, "on": on, "n": n, "mech_cmd": mech_cmd, "isolated": isolated}, None


ccsds_cmd = db.build_cmd


class Link:
    def __init__(self, a):
        self.a = a
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", a.listen))
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.rtts = []
        self.failures = 0
        self.truth = Truth()

    def fail(self, msg):
        print("FAIL " + msg)
        self.failures += 1

    def cycle(self, **sticks):
        self.seq += 1
        sim_time = (self.seq - 1) * CYCLE_DT
        t0 = time.perf_counter()
        self.tx.sendto(sim_state_frame(self.seq, sim_time, self.truth, **sticks), (self.a.host, self.a.port))
        self.rx.settimeout(self.a.timeout)
        try:
            while True:
                data, _ = self.rx.recvfrom(512)
                cmd, why = parse_thruster_cmd(data)
                if cmd is None:
                    self.fail(f"Seq {self.seq}: bad THRUSTER_CMD ({why})")
                    continue
                if cmd["seq"] < self.seq:
                    continue
                break
        except socket.timeout:
            self.fail(f"Seq {self.seq}: no answer within {self.a.timeout}s")
            return None
        self.rtts.append((time.perf_counter() - t0) * 1000)
        self.truth.thrust(cmd["on"])
        if cmd["seq"] != self.seq or abs(cmd["sim_time"] - sim_time) > 1e-9 or cmd["n"] != N_THR:
            self.fail(f"Seq {self.seq}: answered Seq {cmd['seq']} simTime {cmd['sim_time']} n {cmd['n']}")
        return cmd

    def ground(self, fc, mid=GNC_CMD_MID, payload=b""):
        """Uplink a command, then keep the lock-step cycling for 1.2 s while CI_LAB
        (which polls its socket) delivers it — a silent gap that long would itself
        count toward the LC link-loss watchpoint."""
        self.tx.sendto(ccsds_cmd(mid, fc, payload), (self.a.host, self.a.ci_port))
        return self.paced(6)

    def paced(self, n):
        """n cycles at the real-time 5 Hz cadence (LC/SC run on wall-clock rate groups)."""
        c = None
        for _ in range(n):
            c = self.cycle() or c
            time.sleep(0.2)
        return c

    def rearm_fdir(self):
        return self.ground(SC_START_RTS, mid=SC_CMD_MID, payload=db.sc_rts_payload(RTS_FDIR_REARM))

    def silent(self, sec):
        """Stop the sim (as a paused/crashed simulation would) and wait."""
        time.sleep(sec)


def wait_phase(L, phase, cycles, pace=0.0):
    """Cycle until GNC reports phase (or give up); return the last command."""
    c = None
    for _ in range(cycles):
        c = L.cycle() or c
        if pace:
            time.sleep(pace)
        if c and c["phase"] == phase:
            break
    return c


def approach(L):
    """Cycle until GNC reaches APPROACH (settle gate: 15 steady cycles). 80 cycles
    allows NAV to re-converge first when a previous step left a large velocity
    reset (e.g. after step 10's no-NAV abort, which retreats at the full 0.3 m/s)."""
    c = None
    for _ in range(80):
        c = L.cycle()
        if c and c["phase"] == 2:
            return c
    L.fail("never reached APPROACH (settle gate)")
    return None


def fired(cmd):
    return [i for i, t in enumerate(cmd["on"]) if t > 0]


def show(label, cmd):
    f = fired(cmd)
    ons = " ".join(f"T{i:02d}={cmd['on'][i]:.3f}" for i in f) or "all closed"
    print(f"  {label:<34} phase={PHASES.get(cmd['phase'], cmd['phase']):<8} {ons}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--listen", type=int, default=5006)
    ap.add_argument("--ci-port", type=int, default=1234)
    ap.add_argument("--timeout", type=float, default=1.0)
    a = ap.parse_args()
    L = Link(a)

    # Verifies: IF-001, FSW-SIO-003, FSW-SIO-004, FSW-NAV-001, FSW-GNC-009, FSW-RCS-004 (smoke: every SIM_STATE answered by one THRUSTER_CMD with its Seq)
    # Verifies: SAF-001, FSW-GNC-001 (smoke step 1: IDLE after boot, valves closed)
    # 1. IDLE — long enough for NAV to initialise from the LIDAR and its velocity
    #    uncertainty to converge (relative nav VALID), so GO in step 4 can steer
    for _ in range(15):
        c = L.cycle()
    if c:
        show("1 IDLE (NAV converging)", c)
        if c["phase"] != 0 or fired(c):
            L.fail("expected IDLE with all valves closed")

    # Verifies: SAF-006, FSW-RCS-001 (smoke step 2: hand-controller takeover, approach group only)
    # 2. Crew THC +Z (forward)
    for _ in range(3):
        c = L.cycle(thc=(0, 0, 1))
    if c:
        show("2 THC +Z (crew takeover)", c)
        if c["phase"] != 5:
            L.fail("expected MANUAL after hand-controller deflection")
        if not fired(c) or any(i not in (4, 5, 6, 7) for i in fired(c)):
            L.fail("expected only the approach group T04-T07 for pure +Z")
        if c["on"][4] < 0.02 or c["on"][4] > 0.19:
            L.fail(f"T04 on-time {c['on'][4]:.3f} outside [MinOnTime, MaxOnTime]")

    # 3. Sticks released, zero rates -> nothing to do
    for _ in range(3):
        c = L.cycle()
    if c:
        show("3 sticks released (rate hold)", c)
        if c["phase"] != 5 or fired(c):
            L.fail("expected MANUAL holding with valves closed (vehicle at rest)")

    # Verifies: FSW-GNC-002 (smoke step 4: GO from MANUAL/IDLE flies CORRECT)
    # 4. GO while drifting in at 5 cm/s -> CORRECT station-keeps axially: braking pulses
    L.truth.set_vel(vz=0.05)
    L.ground(GNC_GO)
    for _ in range(3):
        c = L.cycle()
    if c:
        show("4 GO, drifting in at 0.05 m/s", c)
        if c["phase"] not in (1, 2):
            L.fail("expected CORRECT/APPROACH after GO")
        if not fired(c):
            L.fail("expected corrective pulses")

    # Verifies: SAF-002, SAF-003, FSW-GNC-014 (smoke step 5: ABORT retreat, then IDLE when passively safe)
    # 5. ABORT -> DEPART (retreat on the brake group), then IDLE when passively safe
    L.tx.sendto(ccsds_cmd(GNC_CMD_MID, GNC_ABORT), (a.host, a.ci_port))
    c = wait_phase(L, 6, 10, pace=0.2)
    if c:
        show("5 ABORT (collision avoidance)", c)
        if c["phase"] != 6 or not fired(c) or any(i < 8 for i in fired(c)):
            L.fail("expected DEPART firing only the brake group T08-T15 (retreat)")
    c = wait_phase(L, 0, 40)
    if c:
        show("5b manoeuvre complete", c)
        if c["phase"] != 0 or fired(c):
            L.fail("expected IDLE with valves closed once the retreat was done")

    # Verifies: FSW-SIO-002 (smoke step 6: corrupt frame dropped, not answered)
    # 6. Corrupt frame must be dropped, not answered
    bad = bytearray(sim_state_frame(L.seq + 1, L.seq * CYCLE_DT, Truth()))
    bad[40] ^= 0xFF
    L.tx.sendto(bytes(bad), (a.host, a.port))
    L.rx.settimeout(0.5)
    try:
        data, _ = L.rx.recvfrom(512)
        L.fail(f"corrupt frame was answered ({len(data)} bytes)")
    except socket.timeout:
        print("  6 corrupt frame                     dropped (OK)")

    # Stop the retreat drift so later steps start from rest
    L.truth.set_vel(0.0, 0.0, 0.0)
    L.paced(2)

    # Verifies: FSW-FDP-001 (smoke step 7: link loss -> LC AP0 -> RTS 2 ABORT)
    # 7. Link loss while guidance is active -> LC/SC abort
    L.ground(GNC_GO)
    c = L.paced(3)
    if c and c["phase"] not in (1, 2):
        L.fail("expected guidance active after GO")
    L.silent(5.0)
    c = L.cycle()
    if c:
        show("7 link loss 5 s (LC AP0 -> RTS 2)", c)
        if c["phase"] != 6:
            L.fail("expected the FDIR ABORT's retreat (DEPART) when the link came back")
    wait_phase(L, 0, 40)
    L.truth.set_vel(0.0, 0.0, 0.0)

    # Verifies: FSW-FDP-008 (smoke step 8: AP0 fires again only after RTS 4 re-arms it)
    # 8. Re-arm, fly, lose the link again -> aborts again only if AP 0 was re-armed
    L.rearm_fdir()
    L.ground(GNC_GO)
    L.paced(3)
    L.silent(5.0)
    c = L.cycle()
    if c:
        show("8 re-armed, link loss again", c)
        if c["phase"] != 6:
            L.fail("expected a second FDIR ABORT — RTS 4 did not re-arm AP 0")
    wait_phase(L, 0, 40)
    L.truth.set_vel(0.0, 0.0, 0.0)

    # Verifies: FSW-FDP-002, FSW-GNC-011 (smoke step 9: axial under-delivery -> LC AP1 -> RTS 3 HOLD)
    # 9. Actuator anomaly on approach -> LC AP1 -> RTS 3 HOLD
    L.rearm_fdir()
    L.ground(GNC_GO)
    c = approach(L)
    if c:
        show("9a APPROACH (burning to close)", c)
        L.truth.responds = False                # thrusters dead: burns change nothing
        c = wait_phase(L, 4, 20, pace=0.2)
        if c:
            show("9b no IMU dv (LC AP1 -> RTS 3)", c)
        if not c or c["phase"] != 4:
            L.fail("expected FDIR HOLD after axial burns stopped delivering")
        L.truth.responds = True

    # Verifies: FSW-FDP-003, SAF-003 (smoke step 10: NAV lost -> LC AP2 -> ABORT, open-loop full retreat)
    # 10. NAV lost on approach -> LC AP 2 -> RTS 2 ABORT. AP 1 fired in step 9 and is
    #     not re-armed (PASSIVE).
    L.ground(GNC_GO)
    c = approach(L)
    if c:
        L.truth.imu_ok = False                  # RELNAV needs the IMU: NAV goes invalid
        c = wait_phase(L, 6, 20, pace=0.2)
        if c:
            show("10 IMU lost on approach (LC AP2)", c)
        if not c or c["phase"] != 6:
            L.fail("expected FDIR ABORT (DEPART) after NAV went invalid on approach")
        c = wait_phase(L, 0, 40)
        if not c or c["phase"] != 0:
            L.fail("expected the open-loop retreat to finish without the IMU")
        L.truth.imu_ok = True
        L.truth.set_vel(0.0, 0.0, 0.0)

    # Verifies: FSW-FDP-004, FSW-NAV-005 (smoke step 11: LIDAR jump rejected -> LC AP3 -> RTS 3 HOLD)
    # 11. LIDAR fixes rejected on approach -> LC AP 3 -> RTS 3 HOLD
    L.paced(5)                                  # IMU back: NAV valid again
    L.ground(GNC_GO)
    c = approach(L)
    if c:
        L.truth.pos[2] -= 2.0                   # chaser "teleports" 2 m back
        c = wait_phase(L, 4, 20, pace=0.2)
        if c:
            show("11 LIDAR jump on approach (LC AP3)", c)
        if not c or c["phase"] != 4:
            L.fail("expected FDIR HOLD after consecutive LIDAR rejections on approach")
    L.paced(15)                                 # NAV re-initialises and converges

    # Verifies: FSW-FDP-005, FSW-GNC-011 (smoke step 12: envelope overspeed -> LC AP4 -> RTS 3 HOLD)
    # 12. Overspeed on approach -> LC AP 4 -> RTS 3 HOLD (AP 1 and 3 are PASSIVE)
    L.ground(GNC_GO)
    c = approach(L)
    if c:
        L.truth.responds = False
        L.truth.set_vel(vz=0.45)                # above the 0.36 m/s envelope
        c = wait_phase(L, 4, 20, pace=0.2)
        if c:
            show("12 overspeed on approach (LC AP4)", c)
        if not c or c["phase"] != 4:
            L.fail("expected FDIR HOLD after closing above the approach envelope")
        L.truth.responds = True
        L.truth.set_vel(0.0, 0.0, 0.0)

    # Verifies: FSW-FDP-006, FSW-GNC-011 (smoke step 13: out of the corridor -> LC AP5 -> ABORT)
    # 13. Out of the corridor close in -> LC AP 5 -> RTS 2 ABORT
    L.rearm_fdir()
    L.truth.pos = [6.0, 0.0, -15.0]             # 6 m off-axis at 15 m: cone radius is 4 m
    L.ground(GNC_NAV_RESET, mid=NAV_CMD_MID)    # re-initialise NAV on the new position
    c = wait_phase(L, 6, 60, pace=0.2)
    if c:
        show("13 out of corridor at 15 m (LC AP5)", c)
    if not c or c["phase"] != 6:
        L.fail("expected FDIR ABORT (DEPART) outside the approach corridor")
    wait_phase(L, 0, 40)

    # Verifies: SAF-004 (smoke step 14: HOLD under the abort latch fires nothing until GO)
    # 14. HOLD while guidance is inhibited (the abort latch from step 13): accepted,
    #     but no thrust until GO — even with the chaser drifting toward the port
    L.truth.set_vel(0.0, 0.0, 0.0)
    L.truth.pos = [0.0, 0.0, -15.0]
    L.ground(GNC_NAV_RESET, mid=NAV_CMD_MID)
    for _ in range(20):                         # NAV converges on the new position (as step 1)
        L.cycle()
    L.truth.set_vel(vz=0.05)
    L.ground(GNC_HOLD)
    c = None
    for _ in range(10):
        c = L.cycle() or c
        if c and fired(c):
            break
    if c:
        show("14a HOLD after abort (latched)", c)
        if c["phase"] != 4 or fired(c):
            L.fail("expected HOLD with valves closed while the abort latch is set")
    c = L.ground(GNC_GO)
    for _ in range(20):
        c = L.cycle() or c
        if c and c["phase"] in (1, 2) and fired(c):
            break
    if c:
        show("14b GO from latched HOLD", c)
        if c["phase"] not in (1, 2) or not fired(c):
            L.fail("expected GO to clear the latch and fly CORRECT/APPROACH")
    L.tx.sendto(ccsds_cmd(GNC_CMD_MID, GNC_ABORT), (a.host, a.ci_port))
    wait_phase(L, 6, 10, pace=0.2)
    wait_phase(L, 0, 40)

    # Verifies: FSW-FDP-011, FSW-GNC-016 (smoke step 15: attitude lost -> LC AP7 -> ABORT)
    # 15. A roll the thrusters don't stop -> LC AP 7 -> RTS 2 ABORT. The chaser stays on
    #     the docking axis, so no other ABORT can be what fires.
    L.rearm_fdir()
    L.truth.set_vel(0.0, 0.0, 0.0)
    L.truth.pos = [0.0, 0.0, -15.0]
    L.ground(GNC_NAV_RESET, mid=NAV_CMD_MID)
    L.paced(15)
    L.ground(GNC_GO)
    c = approach(L)
    if c:
        L.truth.responds = False
        L.truth.roll_rate = math.radians(2.0)
        c = wait_phase(L, 6, 60, pace=0.2)
        if c:
            show("15 rolling at 2 deg/s (LC AP7)", c)
        if not c or c["phase"] != 6:
            L.fail("expected FDIR ABORT (DEPART) after losing attitude control")
        elif not 12.0 < math.degrees(L.truth.roll) < 40.0:
            L.fail(f"ABORT at {math.degrees(L.truth.roll):.0f} deg of roll, expected soon after 12")

        # Verifies: FSW-GNC-017 (smoke step 16: GO refused while rolling, accepted once the roll stops)
        # 16. The retreat ends (dead thrusters: at its cycle limit), still rolling
        wait_phase(L, 0, 400)
        c = L.ground(GNC_GO)
        if c:
            show("16a GO while rolling", c)
        if not c or c["phase"] != 0 or fired(c):
            L.fail("expected GO refused while turning at 2 deg/s")
        L.rearm_fdir()
        L.truth.roll_rate = 0.0
        L.paced(3)
        c = L.ground(GNC_GO)
        if c:
            show("16b GO, roll stopped", c)
        if not c or c["phase"] != 1:
            L.fail("expected GO accepted once the roll stopped")
        L.truth.roll_rate = math.radians(3.0)
        c = wait_phase(L, 6, 30, pace=0.2)
        if c:
            show("16c rolling at 3 deg/s, not settled", c)
        if not c or c["phase"] != 6:
            L.fail("expected ABORT on the turn rate before the attitude settled")

        # Verifies: FSW-RCS-007 (smoke step 17: thruster out of use by command, unsafe second one refused)
        # 17. RCS leaves T08 out; without T13 too it could not control Dragon, so that is refused
        L.truth.roll_rate = 0.0
        L.ground(db.RCS_SET_THRUSTER_USE_CC, mid=db.RCS_CMD_MID, payload=db.thruster_use_payload(8, 0))
        c = L.ground(db.RCS_SET_THRUSTER_USE_CC, mid=db.RCS_CMD_MID, payload=db.thruster_use_payload(13, 0))
        if c:
            show("17 retreat without T08", c)
        if not c or c["phase"] != 6 or 8 in fired(c) or 13 not in fired(c):
            L.fail("expected the retreat to go on with T13 and without T08")

        # Verifies: FSW-RCS-010, IF-001 (smoke step 17b: isolation valves closed and opened by command)
        c = L.ground(db.RCS_SET_ISOLATION_CC, mid=db.RCS_CMD_MID, payload=db.isolation_payload(9, 1))
        if c:
            show("17b T09 isolated by command", c)
        if not c or c["isolated"] != 1 << 9 or 9 in fired(c):
            L.fail("expected T09's isolation valve told to close, and T09 not fired")
        c = L.ground(db.RCS_SET_ISOLATION_CC, mid=db.RCS_CMD_MID, payload=db.isolation_payload(9, 0))
        if not c or c["isolated"]:
            L.fail("expected T09's isolation valve told to open again")

    # Verifies: FSW-NAV-014, FSW-NAV-013, IF-001 (smoke step 18: camera replaces a dead LIDAR; both dead -> ABORT)
    # 18. NAV calls relative navigation invalid 30 s after the last precise fix, so an
    #     approach still going after 35 s without the LIDAR is flying on the camera
    L.rearm_fdir()
    L.ground(db.RCS_SET_THRUSTER_USE_CC, mid=db.RCS_CMD_MID, payload=db.thruster_use_payload(8, 1))
    L.truth.responds = True
    L.truth.roll = L.truth.roll_rate = 0.0
    L.truth.set_vel(0.0, 0.0, 0.0)
    L.truth.pos = [0.0, 0.0, -15.0]
    L.truth.camera_ok = True
    L.ground(GNC_NAV_RESET, mid=NAV_CMD_MID)
    L.paced(15)
    L.ground(GNC_GO)
    if approach(L):
        wait_phase(L, 4, 10)                    # hold point 1 stops every approach once
        L.ground(GNC_GO)
    c = approach(L)
    if c:
        L.truth.lidar_ok = False
        for _ in range(175):
            c = L.cycle() or c
        L.paced(15)
        c = L.cycle() or c
        show("18a LIDAR dead, on the camera", c)
        if c["phase"] != 2:
            L.fail("expected the approach to go on with the docking camera")
        L.truth.camera_ok = False
        for _ in range(140):
            c = L.cycle() or c
        if c["phase"] != 2:
            L.fail("expected no ABORT within 28 s of the last camera fix")
        c = wait_phase(L, 6, 60, pace=0.2)
        if c:
            show("18b camera dead as well (LC AP2)", c)
        if not c or c["phase"] != 6:
            L.fail("expected FDIR ABORT (DEPART) with neither LIDAR nor camera")
    L.truth.lidar_ok = True

    # Verifies: MSN-011, SAF-005, SAF-008, FSW-GNC-019, FSW-NAV-015 (smoke step 19: undocking, end to end)
    # 19. Undocking. The chaser is put on the station first, everything back in use
    L.ground(db.RCS_SET_THRUSTER_USE_CC, mid=db.RCS_CMD_MID, payload=db.thruster_use_payload(8, 1))
    L.truth.responds, L.truth.roll, L.truth.roll_rate = True, 0.0, 0.0
    L.truth.pos, L.truth.mech = [0.0, 0.0, -0.01], MECH_CAPTURE | MECH_HARD_MATE
    L.paced(10)
    c = L.ground(db.GNC_APP_UNDOCK_CC)
    if c:
        show("19a docked, UNDOCK without ARM", c)
    if not c or c["phase"] != 3 or c["mech_cmd"] or fired(c):
        L.fail("expected DOCKED, and UNDOCK refused without UNDOCK_ARM")
    # The two together: unpaced cycles would run the arming out before the second arrives
    L.tx.sendto(ccsds_cmd(GNC_CMD_MID, db.GNC_APP_UNDOCK_ARM_CC), (a.host, a.ci_port))
    c = L.ground(db.GNC_APP_UNDOCK_CC)
    if c:
        show("19b ARM, UNDOCK: hooks asked for", c)
    if not c or c["phase"] != 7 or c["mech_cmd"] != MECH_CMD_RELEASE or fired(c):
        L.fail("expected UNDOCK asking for the hooks to open, with valves closed")
    L.truth.mech = 0
    L.truth.set_vel(0.0, 0.0, -0.05)
    early = [c for c in (L.cycle() for _ in range(49)) if c is None or fired(c) or c["phase"] != 7]
    if early:
        L.fail("expected no thrust for 10 s after the hooks opened")
    used, c = set(), None
    for _ in range(3000):
        c = L.cycle() or c
        if c and c["phase"] != 7:
            break
        used |= set(fired(c)) if c else set()
    if c:
        show("19c departed", c)
        print(f"  {'':<34} {-L.truth.pos[2]:.1f} m out, leaving at {-L.truth.vel[2]:.2f} m/s, "
              f"{math.hypot(*L.truth.pos[:2]):.2f} m off the axis")
    if not c or c["phase"] != 0 or fired(c) or not used & set(range(8, 16)):
        L.fail("expected the departure to end in IDLE after backing away on the brake group")
    if L.truth.pos[2] > -20.0 or L.truth.vel[2] > -0.2 or math.hypot(*L.truth.pos[:2]) > 1.0:
        L.fail("expected to be over 20 m out on the docking axis, leaving at 0.2 m/s or more")
    c = L.ground(GNC_GO)
    if not c or c["phase"] != 0 or fired(c):
        L.fail("expected GO refused after an undocking")

    if L.rtts:
        r = sorted(L.rtts)
        print(f"round trip ms: median {r[len(r) // 2]:.2f}, max {r[-1]:.2f} over {len(r)} cycles")
    print("PASS" if L.failures == 0 else f"FAILED ({L.failures})")
    return 0 if L.failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
