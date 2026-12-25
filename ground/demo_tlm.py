# SPDX-License-Identifier: Apache-2.0
"""
Scripted telemetry for console_server.py --demo: a 30-second approach,
looped, built as real CCSDS packets with mission_db and fed through the
same handle_packet() the UDP receiver uses, so the demo exercises the
decoders, the console state, the recorder-free STATE path and command
verification exactly as flight telemetry would.

The loop is compressed to touch every state the page can show, so its
numbers are not physical: CORRECT with the corridor streak counting,
APPROACH, a LIDAR fix rejected, closing too fast (LC AP4 fails and SC
runs the HOLD RTS), the sim link going stale (yellow, then red), resume,
DOCKED. Commands sent from the page reach a pretend vehicle here: each
app counts the ones addressed to it (an invalid checksum or a HOLD while
docked counts as an error), so verification shows ACCEPTED or REJECTED.
Nothing goes on the network.
"""

import math
import threading
import time

import mission_db as db

LOOP_S = 30.0
FRAME_S = 0.2       # STATE packets at 5 Hz, like the real GNC cycle
FRAMES = int(LOOP_S / FRAME_S)
HK_EVERY = 5        # 1 Hz housekeeping: GNC, NAV, LC, SIM_IO, RCS
HK_STAGE_S = 6      # the HK scripts below change every 6 s: 5 stages per loop

# Slower housekeeping, in frames, as sch_lab_table.c schedules it
SLOW_HK = {"evs": 21, "to_lab": 26, "hs": 30, "sc": 31, "ds": 34, "cs": 36}

PHASE_NUM = {name: n for n, name in db.PHASES.items()}
FLAG_BIT = {name: bit for bit, name in db.GNC_FLAGS.items()}
NAV_BIT = {name: bit for bit, name in db.NAV_STATUS.items()}
EVS_TYPE = {name: n for n, name in db.EVS_TYPES_SHORT.items()}

# time_s, range_m, closing_ms, lateral_m: interpolated between rows
KEYFRAMES = [
    (0.0,  30.0, 0.05, 0.75),
    (9.0,  22.0, 0.12, 0.30),
    (18.0, 10.0, 0.28, 0.08),
    (21.0,  8.0, 0.34, 0.12),
    (24.0,  3.0, 0.05, 0.06),
    (27.0,  0.0, 0.00, 0.02),
    (30.0,  0.0, 0.00, 0.02),
]

# frame -> (type, app, message)
EVENTS = {
    0:   ("INF", "GNC_APP", "Phase -> CORRECT: lateral correction started"),
    24:  ("DBG", "NAV", "Filter initialised from first LIDAR fix"),
    45:  ("INF", "GNC_APP", "Phase -> APPROACH: on centerline"),
    78:  ("INF", "LC", "A deliberately long event message to check how the log row handles "
                       "text that runs up to the EVS limit, wrapping included"),
    90:  ("ERR", "NAV", "LIDAR measurement rejected: innovation 5.2 sigma"),
    102: ("CRIT", "LC", "AP4 FAIL: approach overspeed -> HOLD"),
    108: ("INF", "GNC_APP", "Phase -> HOLD"),
    120: ("INF", "GNC_APP", "Phase -> APPROACH: resumed"),
    135: ("INF", "GNC_APP", "Phase -> DOCKED: contact confirmed"),
}

# Command MID -> the app that counts it, as its HK reports
CMD_TARGETS = {db.GNC_APP_CMD_MID: "gnc", db.NAV_CMD_MID: "nav", db.SC_CMD_MID: "sc",
               db.CFE_EVS_CMD_MID: "evs", db.TO_LAB_CMD_MID: "to_lab"}


def lerp_keyframes(t):
    for (t0, *a), (t1, *b) in zip(KEYFRAMES, KEYFRAMES[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0)
            return [x + (y - x) * f for x, y in zip(a, b)]
    return KEYFRAMES[-1][1:]


def phase_at(t):
    if t < 9.0:
        return "CORRECT"
    if t < 21.6:
        return "APPROACH"
    if t < 24.0:
        return "HOLD"
    return "APPROACH" if t < 27.0 else "DOCKED"


def attitude_at(t):
    """Pitch, yaw, roll error in degrees: decays from red through yellow to green."""
    amp = 0.0 if phase_at(t) == "DOCKED" else 7.0 * math.exp(-t * 0.12)
    return [amp * math.sin(t * 0.9 + 0.4), amp * 0.7 * math.cos(t * 0.7), amp * 0.4 * math.sin(t * 1.3)]


def position_at(t):
    """Relative position: Z is the approach axis, the chaser closes from -Z."""
    rng, _, lateral = lerp_keyframes(t)
    theta = t * 0.35
    return [lateral * math.cos(theta), lateral * math.sin(theta), -rng]


class DemoVehicle:
    """The pretend vehicle: its telemetry each frame and the commands it counts."""

    def __init__(self, sink):
        self.sink = sink                  # handle_packet
        self.cycle = 0
        self.frame = 0
        self.seq = {}
        self.lock = threading.Lock()          # command counters (the uplink runs on HTTP threads)
        self.tx_lock = threading.Lock()       # sequence counts and the sink
        self.cmds = {k: [0, 0] for k in CMD_TARGETS.values()}    # app -> [executed, refused]
        self.cmds["gnc"] = [3, 0]
        self.cmds["sc"] = [2, 0]          # the power-on RTS's two commands
        self.phase = "CORRECT"
        self.saturated = 0
        self.ds_writes = 0

    # -- uplink ---------------------------------------------------------------
    def uplink(self, pkt: bytes):
        """A command the console sent: counted by its app, never executed."""
        mid = db.packet_mid(pkt)
        app = CMD_TARGETS.get(mid)
        if app is None:
            return
        fc = pkt[6] & 0x7F if len(pkt) > 6 else -1
        bad = not db.checksum_ok(pkt) or (mid == db.GNC_APP_CMD_MID and fc == db.GNC_APP_HOLD_CC
                                          and self.phase in ("DOCKED", "DEPART", "UNDOCK"))
        with self.lock:
            if mid == db.GNC_APP_CMD_MID and fc == db.GNC_APP_RESET_COUNTERS_CC:
                self.cmds[app] = [0, 0]
            else:
                self.cmds[app][1 if bad else 0] += 1
        self.event("ERR" if bad else "INF", "DEMO",
                   f"0x{mid:04X} FC {fc} {'refused' if bad else 'counted'} by the demo vehicle (nothing executed)")

    # -- downlink -------------------------------------------------------------
    def send(self, pkt_def, **fields):
        with self.tx_lock:
            n = self.seq.get(pkt_def.mid, 0)
            self.seq[pkt_def.mid] = n + 1
            self.sink(pkt_def.pack(fields, seq=n))

    def event(self, etype, app, msg):
        self.send(db.EVS_LONG, app_name=app.encode(), event_id=0, event_type=EVS_TYPE[etype],
                  message=msg.encode()[:121])

    def step(self):
        t = self.frame * FRAME_S
        sim_time = self.cycle * FRAME_S
        self.state(t, sim_time)
        if self.frame % HK_EVERY == 0:
            stage = int(t) // HK_STAGE_S
            self.fast_hk(stage, sim_time)
        for name, every in SLOW_HK.items():
            if self.cycle % every == 0:
                getattr(self, name + "_hk")()
        if self.frame in EVENTS:
            self.event(*EVENTS[self.frame])
        self.cycle += 1
        self.frame = (self.frame + 1) % FRAMES

    def state(self, t, sim_time):
        rng, closing, lateral = lerp_keyframes(t)
        self.phase = phase = phase_at(t)
        overspeed = 19.2 <= t < 24.0
        flags = ["LINK_UP"]
        if lateral < 0.5:
            flags.append("IN_CORRIDOR")
        if t < 21.6:
            flags.append("HOLDPT1_ARMED")
        if t < 24.0:
            flags.append("HOLDPT2_ARMED")
        if phase == "DOCKED":
            flags.append("CONTACT")
        att = attitude_at(t)
        pos = position_at(t)
        rate = [math.radians(b - a) / FRAME_S for a, b in zip(att, attitude_at(t + FRAME_S))]
        lat_vel = [(b - a) / FRAME_S for a, b in zip(pos[:2], position_at(t + FRAME_S)[:2])]
        streak = self.frame - 95 if overspeed else 0
        if overspeed:
            self.saturated += 1
        self.send(db.GNC_STATE, sim_time=sim_time, seq=self.cycle, phase=PHASE_NUM[phase],
                  flags=sum(FLAG_BIT[f] for f in flags), under_delivery_streak=streak,
                  range_m=rng, closing_ms=closing, lateral_m=lateral, lat_x_m=pos[0], lat_y_m=pos[1],
                  pitch_err_deg=att[0], yaw_err_deg=att[1], roll_err_deg=att[2],
                  angvel_x=rate[0], angvel_y=rate[1], angvel_z=rate[2],
                  relpos_x=pos[0], relpos_y=pos[1], relpos_z=pos[2],
                  relvel_x=lat_vel[0], relvel_y=lat_vel[1], relvel_z=closing,
                  overspeed_streak=streak, corridor_streak=self.frame + 1 if t < 4.8 else 0,
                  drift_safe_range_m=rng * 0.8)

    def fast_hk(self, stage, sim_time):
        with self.lock:
            gnc, nav = list(self.cmds["gnc"]), list(self.cmds["nav"])
        self.send(db.GNC_HK, cmd_count=gnc[0], cmd_err_count=gnc[1], cycle_count=self.cycle,
                  sim_state_count=self.cycle, phase=PHASE_NUM[self.phase],
                  tlm_stale_sec=[0, 0, 2, 6, 0][stage])      # green, yellow, red: the stale escalation

        # converging on gyro, star tracker, adding LIDAR pose, dropout, recovered;
        # the ISS state vector (LVLH) is held throughout
        status = NAV_BIT["LVLH"] | [0x0B, 0x9F, 0x19F, 0x102F, 0x19F][stage]
        sigma = [[0.40, 0.021], [0.12, 0.008], [0.05, 0.004], [0.30, 0.015], [0.04, 0.003]][stage]
        self.send(db.NAV_HK, cmd_count=nav[0], cmd_err_count=nav[1], cycle_count=self.cycle,
                  rps_accepted=self.cycle, rps_rejected=stage // 3, filter_inits=1,
                  sensor_rejects=2 if stage >= 3 else 0, status=status,
                  last_innov_sigma=[1.1, 0.8, 1.6, 5.2, 0.9][stage],
                  pos_sigma_m=sigma[0], vel_sigma_ms=sigma[1], att_sigma_rad=0.0009 - stage * 0.0001,
                  gyro_bias_x=1.2e-5, gyro_bias_y=-0.8e-5, gyro_bias_z=0.3e-5,
                  accel_bias_x=2.1e-4, accel_bias_y=-1.3e-4, accel_bias_z=0.6e-4)

        # AP4 (overspeed) fails in stage 3, then goes PASSIVE once it has fired
        aps = {ap: (2 if ap in db.FDIR_MONITOR_APS else 1, 0) for ap in db.FDIR_APS}
        if stage == 3:
            aps[4] = (1, 1)
        elif stage == 4:
            aps[4] = (2, 0)
        self.send(db.LC_HK, lc_state=1, ap_results=db.lc_ap_results(aps), wps_in_use=11,
                  active_aps=len(db.FDIR_APS) - len(db.FDIR_MONITOR_APS))

        self.send(db.SIM_IO_HK, rx_good=self.cycle, rx_bad_crc=1 if stage >= 3 else 0,
                  rx_seq_gaps=1 if stage >= 3 else 0, tx_count=self.cycle, last_rx_seq=self.cycle,
                  last_sim_time_s=sim_time)
        fired = 0 if self.phase == "DOCKED" else (0x000F if self.phase == "HOLD" else 0x0F00 >> (self.cycle % 4))
        self.send(db.RCS_HK, request_count=self.cycle, saturated_count=self.saturated,
                  min_impulse_drops=self.cycle // 3, min_impulse_rounds=self.cycle // 9,
                  last_residual_norm=0.02 + 0.01 * stage, last_max_on_time_s=0.04 if fired else 0.0,
                  last_fired_mask=fired, prop_used_kg=0.02 * self.cycle,
                  prop_window_kg=min(0.02 * self.cycle, 4.0),
                  **{f"thrust_pct_T{i:02d}": 100 for i in range(db.N_THRUSTERS)})

    def evs_hk(self):
        with self.lock:
            c = list(self.cmds["evs"])
        self.send(db.EVS_HK, cmd_count=c[0] & 0xFF, cmd_err_count=c[1] & 0xFF)

    def to_lab_hk(self):
        with self.lock:
            c = list(self.cmds["to_lab"])
        self.send(db.TO_LAB_HK, cmd_count=c[0] & 0xFF, cmd_err_count=c[1] & 0xFF)

    def sc_hk(self):
        with self.lock:
            c = list(self.cmds["sc"])
        holding = self.phase == "HOLD"          # LC AP4 started RTS 3
        self.send(db.SC_HK, cmd_ctr=c[0] & 0xFF, cmd_err_ctr=c[1] & 0xFF, num_rts_active=int(holding),
                  rts_active_ctr=1 + self.cycle // FRAMES + (self.frame >= 108),   # power-on, then a HOLD a loop
                  rts_cmd_ctr=2, rts_num=3 if holding else 0,
                  rts_executing_bits=0b0100 if holding else 0, rts_disabled_bits=0b0001)

    def hs_hk(self):
        enables = sum(1 << bit for bit in db.HS_MONITORED_APPS)
        avg = 2350 + int(400 * math.sin(self.cycle / 40))
        self.send(db.HS_HK, app_mon_state=1, event_mon_state=1, aliveness_state=1, cpu_hog_state=1,
                  max_resets=10, app_mon_enables=enables, util_cpu_avg=avg, util_cpu_peak=4100)

    def ds_hk(self):
        self.ds_writes += 1
        self.send(db.DS_HK, app_enable_state=1, file_writes=self.ds_writes * 34, passed_pkts=self.cycle * 3,
                  filtered_pkts=self.cycle, filter_tbl_filename=b"/cf/ds_filter_tbl.tbl")

    def cs_hk(self):
        self.send(db.CS_HK, checksum_state=1, tables_state=1, pass_counter=self.cycle // 36)

    def run(self):
        while True:
            self.step()
            time.sleep(FRAME_S)


def start(sink) -> DemoVehicle:
    """Run the demo vehicle in a thread, feeding sink (handle_packet)."""
    v = DemoVehicle(sink)
    threading.Thread(target=v.run, daemon=True, name="demo-vehicle").start()
    return v
