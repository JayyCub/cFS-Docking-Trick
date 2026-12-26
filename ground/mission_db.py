# SPDX-License-Identifier: Apache-2.0
"""
RPOD mission command and telemetry database (ground side).

The one place the ground segment defines what goes over the cFS link:

  - message IDs and command function codes
  - the CCSDS command builder and its checksum
  - the command dictionary: every command the ground can send, with its
    mnemonic, MID, function code, payload, description and hazard class
  - telemetry packet layouts (struct formats, field names, total sizes)
  - enumerations and bit tables: GNC phases and flags, NAV status bits,
    LC states and results, the FDIR actionpoint labels, EVS event types
  - the ground link: CI_LAB and TO_LAB ports, where TO_LAB sends telemetry

Everything here mirrors a flight-software header or table; each block names
its source. tests/ground/ parses those C files and fails if a value here has
drifted, and the size asserts below mirror the CompileTimeAsserts in
gnc_app_msg.h and nav_msg.h.

Used by ground/console_server.py, ground/gnc_cmd.py and the tools/ scripts
(which add ground/ to sys.path). Standard library only.
"""

import ipaddress
import math
import socket
import struct
from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# Ground link (cpu1, no port offset)
# ---------------------------------------------------------------------------

CI_LAB_PORT = 1234        # CI_LAB uplink, UDP (ci_lab_interface_cfg.h: DEFAULT_CI_LAB_MISSION_BASE_UDP_PORT)
TO_LAB_TLM_PORT = 2234    # TO_LAB downlink, UDP (to_lab_interface_cfg.h: DEFAULT_TO_LAB_MISSION_TLM_PORT)
# TO_LAB sends to one port, which the ground console owns. The console relays
# every packet it receives to this local port, where ground tools listen while
# it runs (ground/cfs_link.py).
TLM_TAP_PORT = 2235

# Where TO_LAB sends telemetry: this machine as seen from inside the cFS
# container. Docker provides the name in some setups; Docker Desktop for Mac
# reaches the host at the fixed address otherwise.
TLM_DEST_HOST = "host.docker.internal"
TLM_DEST_FALLBACK = "192.168.65.254"


def resolve_tlm_dest(name: str | None = None) -> tuple[str, str]:
    """(IPv4 literal, how it was chosen) for TO_LAB OUTPUT_ENABLE, which takes
    only a literal address (16 chars, no DNS onboard). With no name: the
    Docker host name if it resolves to something other than loopback (the
    container's own loopback would swallow the telemetry), else the fallback.
    A name given explicitly must resolve: raises ValueError."""
    if name:
        try:
            return socket.gethostbyname(name), name
        except OSError as e:
            raise ValueError(f"cannot resolve {name!r}: {e}")
    try:
        ip = socket.gethostbyname(TLM_DEST_HOST)
        if not ipaddress.ip_address(ip).is_loopback:
            return ip, TLM_DEST_HOST
    except OSError:
        pass
    return TLM_DEST_FALLBACK, f"fallback: {TLM_DEST_HOST} does not resolve to a usable address here"

# ---------------------------------------------------------------------------
# CCSDS framing
# ---------------------------------------------------------------------------

CMD_HDR_LEN = 8     # primary header (6) + function code + checksum
TLM_HDR_LEN = 16    # CFE_MSG_TelemetryHeader_t: primary (6) + time (6) + spare (4)

CCSDS_SEQ_STANDALONE = 0xC000   # sequence flags 11 (unsegmented), count 0


def checksum(pkt: bytes) -> int:
    """cFE command checksum: the value for byte 7 that makes every byte of the
    packet, header and payload, XOR to 0xFF. Byte 7 itself is ignored.

    CI_LAB does not check it, but commands relayed by SC (the RTS tables in
    fsw/rpod_defs/cpu1/tables/sc_rts00N.c) must carry a valid one."""
    x = 0xFF
    for i, b in enumerate(pkt):
        if i != 7:
            x ^= b
    return x


def build_cmd(mid: int, cc: int, payload: bytes = b"") -> bytes:
    """A complete CCSDS command packet: big-endian primary header, function
    code (7 bits), checksum, then the payload as the flight software reads it
    (little-endian structs on this mission's native build)."""
    pkt = struct.pack(">HHHBB", mid, CCSDS_SEQ_STANDALONE, CMD_HDR_LEN - 7 + len(payload), cc & 0x7F, 0) + payload
    return pkt[:7] + bytes([checksum(pkt)]) + pkt[8:]


def checksum_ok(pkt: bytes) -> bool:
    x = 0
    for b in pkt:
        x ^= b
    return x == 0xFF


def packet_mid(data: bytes) -> int:
    """StreamId (the cFS message ID) of a CCSDS packet, 0 if too short."""
    if len(data) < 2:
        return 0
    return struct.unpack_from(">H", data, 0)[0]


# ---------------------------------------------------------------------------
# Message IDs. Default (non-EDS) cFS encoding on cpu1: command = 0x1800 | topic,
# telemetry = 0x0800 | topic (fsw/rpod_defs/inc/global_core_api_base_msgid_values.h).
# ---------------------------------------------------------------------------

# Commands
CFE_EVS_CMD_MID = 0x1801        # cfe_evs_topicids.h (topic 0x01)
TO_LAB_CMD_MID = 0x1880         # to_lab_topicids.h (topic 0x80)
GNC_APP_CMD_MID = 0x1893        # gnc_app_msgids.h
RCS_CMD_MID = 0x1899            # rcs_msgids.h
SC_CMD_MID = 0x18A9             # sc_topicids.h (topic 0xA9)
NAV_CMD_MID = 0x18D0            # nav_msgids.h

# Telemetry
CFE_EVS_HK_TLM_MID = 0x0801      # cfe_evs_topicids.h (topic 0x01)
CFE_EVS_LONG_EVENT_MID = 0x0808  # cfe_evs_topicids.h (topic 0x08)
TO_LAB_HK_TLM_MID = 0x0880      # to_lab_topicids.h (topic 0x80)
GNC_APP_HK_TLM_MID = 0x0893     # gnc_app_msgids.h
GNC_APP_STATE_TLM_MID = 0x0895
SIM_IO_HK_TLM_MID = 0x0896      # sim_io_msgids.h
SIM_IO_THRUSTER_CMD_MID = 0x0898
RCS_HK_TLM_MID = 0x0899         # rcs_msgids.h
SC_HK_TLM_MID = 0x08AA          # sc_topicids.h (topic 0xAA)
HS_HK_TLM_MID = 0x08AD          # hs_topicids.h (topic 0xAD)
LC_HK_TLM_MID = 0x08A7          # lc_topicids.h (topic 0xA7)
DS_HK_TLM_MID = 0x08B8          # ds_topicids.h (topic 0xB8)
NAV_HK_TLM_MID = 0x08D0         # nav_msgids.h
NAV_SOLUTION_MID = 0x08D1

# ---------------------------------------------------------------------------
# Command function codes and payloads
# ---------------------------------------------------------------------------

# gnc_app_msg.h
GNC_APP_NOOP_CC = 0
GNC_APP_RESET_COUNTERS_CC = 1
GNC_APP_HOLD_CC = 2
GNC_APP_GO_CC = 3
GNC_APP_ABORT_CC = 4
GNC_APP_UNDOCK_ARM_CC = 5
GNC_APP_UNDOCK_CC = 6

# nav_msg.h
NAV_NOOP_CC = 0
NAV_RESET_COUNTERS_CC = 1
NAV_RESET_FILTER_CC = 2

# rcs_msg.h
RCS_SET_THRUSTER_USE_CC = 2
RCS_SET_ISOLATION_CC = 3

# sc_fcncodes.h; the RTS numbers are fsw/rpod_defs/cpu1/tables/sc_rts00N.c
SC_START_RTS_CC = 4
RTS_POWER_ON = 1        # boot: LC ACTIVE, fault-response RTSs enabled
RTS_FDIR_ABORT = 2      # LC response: GNC ABORT
RTS_FDIR_HOLD = 3       # LC response: GNC HOLD
RTS_FDIR_REARM = 4      # operator: every LC actionpoint ACTIVE again

# cfe_evs_fcncodes.h
CFE_EVS_ENABLE_APP_EVENT_TYPE_CC = 5
CFE_EVS_DISABLE_APP_EVENT_TYPE_CC = 6
CFE_EVS_DEBUG_BIT = 0x01

# to_lab_fcncodes.h
TO_LAB_OUTPUT_ENABLE_CC = 6


def sc_rts_payload(rts: int) -> bytes:
    # SC_RtsCmd_Payload_t: RtsNum, Padding
    return struct.pack("<HH", rts, 0)


def thruster_use_payload(thruster, in_use: int) -> bytes:
    """RCS_SetThrusterUseCmd_t: Thruster, InUse, Spare. RCS decides whether it
    can do without the thruster; only the number's range is checked here."""
    n = int(thruster)
    if not 0 <= n < N_THRUSTERS:
        raise ValueError(f"no thruster {n}")
    return struct.pack("<BBH", n, in_use, 0)


def isolation_payload(thruster, closed: int) -> bytes:
    """RCS_SetIsolationCmd_t: Thruster, Closed, Spare. Same layout as the one above."""
    return thruster_use_payload(thruster, closed)


def evs_app_type_payload(app: str, bitmask: int) -> bytes:
    # CFE_EVS_AppNameBitMaskCmd_Payload_t: AppName[20], BitMask, Spare
    return struct.pack("<20sBB", app.encode("ascii"), bitmask, 0)


def to_enable_payload(dest_ip: str) -> bytes:
    """TO_LAB_EnableOutput_Payload_t: dest_IP[16], a NUL-terminated IPv4
    literal. TO_LAB cannot resolve host names, so resolve before calling."""
    enc = dest_ip.encode("ascii")
    return enc[:15] + b"\x00" * (16 - min(len(enc), 15))


# ---------------------------------------------------------------------------
# Command dictionary
# ---------------------------------------------------------------------------

# Hazard classes, in the sense of a flight rule: how much thought sending it needs.
ROUTINE = "routine"     # no effect on the vehicle's motion (no-op, counters, telemetry, tracing)
CAUTION = "caution"     # changes what the vehicle or its fault protection will do
CRITICAL = "critical"   # starts or stops vehicle motion toward the target


@dataclass(frozen=True)
class Command:
    mnemonic: str               # dictionary name, e.g. GNC_GO
    mid: int
    cc: int
    description: str
    hazard: str
    target: str                 # the app that executes it (and counts it in its HK)
    aliases: tuple = ()         # other accepted names: CLI verbs, console names
    payload: bytes = b""
    # for commands whose payload depends on an argument (TO_LAB's destination
    # address): a function of that argument returning the payload bytes
    payload_fn: object = field(default=None, compare=False)
    arg: str = ""               # what that argument is, if the sender has to give one
    # console presentation: command-rail group, button text, single-key
    # shortcut, button tone ("go", "danger" or "")
    group: str = ""
    label: str = ""
    key: str = ""
    tone: str = ""

    def build(self, arg=None) -> bytes:
        payload = self.payload_fn(arg) if self.payload_fn is not None else self.payload
        return build_cmd(self.mid, self.cc, payload)

    @property
    def names(self):
        return (self.mnemonic,) + self.aliases


COMMANDS = (
    Command("GNC_GO", GNC_APP_CMD_MID, GNC_APP_GO_CC,
            "Start or resume guidance: releases HOLD, MANUAL, a hold point or the ABORT latch", CRITICAL,
            "GNC_APP", aliases=("go", "gnc_go"),
            group="Guidance", label="\u25b6 GO", key="g", tone="go"),
    Command("GNC_HOLD", GNC_APP_CMD_MID, GNC_APP_HOLD_CC,
            "Stop closing and station-keep where the vehicle is; await GO", CAUTION, "GNC_APP",
            aliases=("hold", "gnc_hold"),
            group="Guidance", label="\u2759\u2759 HOLD", key="h"),
    Command("GNC_ABORT", GNC_APP_CMD_MID, GNC_APP_ABORT_CC,
            "Collision avoidance: retreat burn (DEPART) until the free drift is passively safe, "
            "then IDLE; latched until GO", CRITICAL, "GNC_APP", aliases=("abort", "gnc_abort"),
            group="Guidance", label="\u26a0 ABORT", key="a", tone="danger"),
    Command("GNC_UNDOCK_ARM", GNC_APP_CMD_MID, GNC_APP_UNDOCK_ARM_CC,
            "Docked at hard mate only: allow UNDOCK for the next 30 s; HOLD, GO or ABORT cancels", CAUTION,
            "GNC_APP", aliases=("undock-arm", "undock_arm"),
            group="Undocking", label="ARM"),
    Command("GNC_UNDOCK", GNC_APP_CMD_MID, GNC_APP_UNDOCK_CC,
            "Once armed: open the docking hooks, back away and burn onto a passively safe drift. "
            "There is no second docking", CRITICAL, "GNC_APP", aliases=("undock",),
            group="Undocking", label="UNDOCK", tone="danger"),
    Command("GNC_NOOP", GNC_APP_CMD_MID, GNC_APP_NOOP_CC,
            "GNC no-op: confirms the command path; bumps GNC's command counter", ROUTINE, "GNC_APP",
            aliases=("noop", "gnc_noop"),
            group="System", label="NOOP", key="n"),
    Command("GNC_RESET_COUNTERS", GNC_APP_CMD_MID, GNC_APP_RESET_COUNTERS_CC,
            "Zero GNC's command, error and SIM_STATE counters", ROUTINE, "GNC_APP",
            aliases=("reset", "gnc_reset"),
            group="System", label="RESET", key="r"),
    Command("SC_START_RTS_FDIR_REARM", SC_CMD_MID, SC_START_RTS_CC,
            "SC START_RTS 4: set every LC FDIR actionpoint ACTIVE again after a response fired", CAUTION,
            "SC", aliases=("rearm", "fdir_rearm"), payload=sc_rts_payload(RTS_FDIR_REARM),
            group="System", label="FDIR", key="f"),
    Command("TO_ENABLE_OUTPUT", TO_LAB_CMD_MID, TO_LAB_OUTPUT_ENABLE_CC,
            "TO_LAB: start downlinking telemetry to the given IPv4 address", ROUTINE, "TO_LAB",
            aliases=("tlm-enable", "to_enable"), payload_fn=to_enable_payload,
            group="System", label="TLM", key="t"),
    Command("NAV_RESET_FILTER", NAV_CMD_MID, NAV_RESET_FILTER_CC,
            "Drop NAV's translation filter; it re-initialises on the next LIDAR fix", CAUTION, "NAV",
            aliases=("nav-reset", "nav_reset"),
            group="Diagnostics", label="NAV RESET"),
    Command("RCS_THRUSTER_OUT", RCS_CMD_MID, RCS_SET_THRUSTER_USE_CC,
            "Stop using one thruster (its number, 4-15); refused if the rest could not control the vehicle",
            CAUTION, "RCS", aliases=("thruster-out",), payload_fn=lambda n: thruster_use_payload(n, 0),
            arg="thruster number"),
    Command("RCS_THRUSTER_IN", RCS_CMD_MID, RCS_SET_THRUSTER_USE_CC,
            "Use a thruster again (its number, 4-15)", CAUTION, "RCS", aliases=("thruster-in",),
            payload_fn=lambda n: thruster_use_payload(n, 1), arg="thruster number"),
    Command("RCS_ISOLATE", RCS_CMD_MID, RCS_SET_ISOLATION_CC,
            "Close one thruster's isolation valve (its number); refused if the rest could not control the vehicle",
            CAUTION, "RCS", aliases=("isolate",), payload_fn=lambda n: isolation_payload(n, 1), arg="thruster number"),
    Command("RCS_DEISOLATE", RCS_CMD_MID, RCS_SET_ISOLATION_CC,
            "Open one thruster's isolation valve again (its number)", CAUTION, "RCS", aliases=("deisolate",),
            payload_fn=lambda n: isolation_payload(n, 0), arg="thruster number"),
    Command("EVS_GNC_DEBUG_ON", CFE_EVS_CMD_MID, CFE_EVS_ENABLE_APP_EVENT_TYPE_CC,
            "EVS: enable GNC_APP DEBUG events (the per-cycle GNC # trace line)", ROUTINE, "CFE_EVS",
            aliases=("trace-on", "trace_on"), payload=evs_app_type_payload("GNC_APP", CFE_EVS_DEBUG_BIT),
            group="Diagnostics", label="TRACE ON"),
    Command("EVS_GNC_DEBUG_OFF", CFE_EVS_CMD_MID, CFE_EVS_DISABLE_APP_EVENT_TYPE_CC,
            "EVS: disable GNC_APP DEBUG events", ROUTINE, "CFE_EVS",
            aliases=("trace-off", "trace_off"), payload=evs_app_type_payload("GNC_APP", CFE_EVS_DEBUG_BIT),
            group="Diagnostics", label="TRACE OFF"),
)

_BY_NAME = {name.lower(): c for c in COMMANDS for name in c.names}


def command(name: str):
    """Look a command up by mnemonic or alias (case-insensitive); None if unknown."""
    return _BY_NAME.get(str(name).lower())


# ---------------------------------------------------------------------------
# Telemetry packets
# ---------------------------------------------------------------------------

class TlmPacket:
    """A fixed-layout telemetry packet: the little-endian payload after the
    16-byte telemetry header, with one field name per unpacked value."""

    def __init__(self, name, mid, fmt, fields, total_size=None):
        self.name = name
        self.mid = mid
        self.struct = struct.Struct(fmt)
        self.fields = tuple(fields)
        n_values = len(self.struct.unpack(bytes(self.struct.size)))
        assert n_values == len(self.fields), f"{name}: {n_values} values, {len(self.fields)} names"
        if total_size is not None:
            assert TLM_HDR_LEN + self.struct.size == total_size, f"{name}: layout changed"

    @property
    def size(self):
        """Whole packet, header included."""
        return TLM_HDR_LEN + self.struct.size

    def unpack(self, pkt: bytes):
        """Values (a tuple) from a whole packet, or None if it is too short."""
        if len(pkt) < self.size:
            return None
        return self.struct.unpack_from(pkt, TLM_HDR_LEN)

    def decode(self, pkt: bytes):
        """{field: value} from a whole packet, or None if it is too short."""
        values = self.unpack(pkt)
        return None if values is None else dict(zip(self.fields, values))

    def pack(self, values: dict | None = None, seq: int = 0, **fields) -> bytes:
        """A whole packet as the flight software would send it: primary header
        (sequence count seq), zero time and spare, then the payload. Fields
        not given are zero. For tests and the console's --demo."""
        v = dict(zip(self.fields, self.struct.unpack(bytes(self.struct.size))))
        given = {**(values or {}), **fields}
        unknown = set(given) - set(self.fields)
        if unknown:
            raise KeyError(f"{self.name}: no field {', '.join(sorted(unknown))}")
        v.update(given)
        payload = self.struct.pack(*(v[f] for f in self.fields))
        hdr = struct.pack(">HHH", self.mid, 0xC000 | (seq & 0x3FFF), TLM_HDR_LEN + len(payload) - 7)
        return hdr + bytes(TLM_HDR_LEN - 6) + payload


# GNC_APP_HkTlm_t (gnc_app_msg.h), 1 Hz
GNC_HK = TlmPacket(
    "GNC_HK", GNC_APP_HK_TLM_MID, "<IIIIBBHI",
    ["cmd_count", "cmd_err_count", "cycle_count", "sim_state_count", "phase", "flags", "undock_step",
     "tlm_stale_sec"],
    total_size=40)

# GNC_APP_StateTlm_t (gnc_app_msg.h), one per lock-step cycle
GNC_STATE = TlmPacket(
    "GNC_STATE", GNC_APP_STATE_TLM_MID, "<dIBBHHH23fHH2fHH",
    ["sim_time", "seq", "phase", "flags", "under_delivery_streak", "settle_counter", "att_loss_streak",
     "range_m", "closing_ms", "lateral_m", "lat_x_m", "lat_y_m",
     "pitch_err_deg", "yaw_err_deg", "roll_err_deg",
     "angvel_x", "angvel_y", "angvel_z",
     "relpos_x", "relpos_y", "relpos_z",
     "relvel_x", "relvel_y", "relvel_z",
     "px_ns", "py_ns", "pz_ns", "lx_nms", "ly_nms", "lz_nms",
     "overspeed_streak", "corridor_streak", "drift_safe_range_m", "cam_dv_ms", "nav_lost_streak", "spare2"],
    total_size=144)

# NAV_HkTlm_t (nav_msg.h), 1 Hz
NAV_HK = TlmPacket(
    "NAV_HK", NAV_HK_TLM_MID, "<9I4f3f3fI",
    ["cmd_count", "cmd_err_count", "cycle_count", "rps_accepted", "rps_rejected",
     "rps_unavailable", "filter_inits", "sensor_rejects", "status", "last_innov_sigma",
     "pos_sigma_m", "vel_sigma_ms", "att_sigma_rad", "gyro_bias_x", "gyro_bias_y", "gyro_bias_z",
     "accel_bias_x", "accel_bias_y", "accel_bias_z", "att_rejected"],
    total_size=96)

# NAV_SolutionMsg_t (nav_msg.h), one per cycle; recorded by DS, not downlinked
NAV_SOLUTION = TlmPacket(
    "NAV_SOLUTION", NAV_SOLUTION_MID, "<dIfIHH4f3f3f3f3f3f3f3f3f2ff4ff",
    ["sim_time", "seq", "cycle_dt", "status", "consec_rps_rejects", "consec_cam_rejects", "q_x", "q_y", "q_z", "q_w",
     "rate_x", "rate_y", "rate_z", "atterr_x_rad", "atterr_y_rad", "atterr_z_rad",
     "cm_pos_x", "cm_pos_y", "cm_pos_z", "cm_vel_x", "cm_vel_y", "cm_vel_z",
     "port_pos_x", "port_pos_y", "port_pos_z", "port_vel_x", "port_vel_y", "port_vel_z",
     "range_m", "closing_ms", "lateral_m", "dv_x", "dv_y", "dv_z", "pos_sigma_m", "vel_sigma_ms",
     "att_sigma_rad", "dock_q_x", "dock_q_y", "dock_q_z", "dock_q_w", "mean_motion_rads"],
    total_size=184)

# SIM_IO_ThrusterCmdMsg_t (sim_io_msg.h): Seq, Spare, SIMLINK_ThrusterCmd_t, achieved impulse
N_THRUSTERS = 16    # SIMLINK_NUM_THRUSTERS (simlink_icd.h)
THRUSTER_CMD = TlmPacket(
    "THRUSTER_CMD", SIM_IO_THRUSTER_CMD_MID, f"<IIIi{N_THRUSTERS}f2I3f3f",
    ["seq", "spare", "num_thrusters", "gnc_phase"]
    + [f"on_T{i:02d}" for i in range(N_THRUSTERS)]
    + ["mech_cmd", "isol_mask", "ach_px_ns", "ach_py_ns", "ach_pz_ns", "ach_lx_nms", "ach_ly_nms", "ach_lz_nms"],
    total_size=128)

# CFE_EVS_LongEventTlm_t: AppName[20] EventID EventType SpacecraftID ProcessorID Message[122]
EVS_LONG = TlmPacket(
    "EVS_LONG", CFE_EVS_LONG_EVENT_MID, "<20sHHII122s",
    ["app_name", "event_id", "event_type", "spacecraft_id", "processor_id", "message"],
    total_size=170)

# LC_HkTlm_t (lc_msgdefs.h / lc_msgstruct.h): CmdCount CmdErrCount CurrentLCState
# Pad8, WPResults[44] (2 bits per WP), APResults[88] (4 bits per AP), counters.
# 44 and 88 bytes follow from LC_MAX_WATCHPOINTS = LC_MAX_ACTIONPOINTS = 176.
LC_WP_RESULT_BYTES = 44
LC_AP_RESULT_BYTES = 88
LC_OFF_STATE = TLM_HDR_LEN + 2
LC_OFF_APRESULTS = TLM_HDR_LEN + 4 + LC_WP_RESULT_BYTES
LC_HK = TlmPacket(
    "LC_HK", LC_HK_TLM_MID, f"<BBBB{LC_WP_RESULT_BYTES}s{LC_AP_RESULT_BYTES}sHHHHIII",
    ["cmd_count", "cmd_err_count", "lc_state", "pad8", "wp_results", "ap_results",
     "passive_rts_exec_count", "wps_in_use", "active_aps", "pad16", "ap_sample_count",
     "monitored_msg_count", "rts_exec_count"],
    total_size=172)


def lc_ap_results(aps: dict) -> bytes:
    """APResults bytes from {ap: (state, result)} (LC_AP_STATES / LC_AP_RESULTS
    values): 4 bits per actionpoint, even AP in the low nibble, the state in
    the upper two bits of each nibble."""
    out = bytearray(LC_AP_RESULT_BYTES)
    for ap, (state, result) in aps.items():
        out[ap // 2] |= ((state & 0x3) << 2 | (result & 0x3)) << (4 * (ap % 2))
    return bytes(out)

# SIM_IO_HkTlm_t (sim_io_msg.h), 1 Hz: the SimLink UDP bridge to the sim
SIM_IO_HK = TlmPacket(
    "SIM_IO_HK", SIM_IO_HK_TLM_MID, "<11If",
    ["cmd_count", "cmd_err_count", "rx_good", "rx_bad_frame", "rx_bad_crc", "rx_seq_gaps",
     "rx_seq_restarts", "tx_count", "tx_errors", "tx_stale_seq", "last_rx_seq", "last_sim_time_s"],
    total_size=64)

# RCS_HkTlm_t (rcs_msg.h), 1 Hz: thruster allocation and the propellant estimate
RCS_HK = TlmPacket(
    "RCS_HK", RCS_HK_TLM_MID, "<6I2f2H2f2H16B2H",
    ["cmd_count", "cmd_err_count", "request_count", "saturated_count", "min_impulse_drops",
     "min_impulse_rounds", "last_residual_norm", "last_max_on_time_s", "last_fired_mask", "prop_alert",
     "prop_used_kg", "prop_window_kg", "out_of_use_mask", "weak_mask"]
    + [f"thrust_pct_T{i:02d}" for i in range(N_THRUSTERS)]
    + ["open_mask", "isol_mask"],
    total_size=84)

# SC_HkTlm_Payload_t (default_sc_msgdefs.h) with SC_NUMBER_OF_RTS = 4 and
# SC_NUMBER_OF_ATS = 2 (sc_interface_cfg.h): the status bit arrays are one byte each
SC_NUMBER_OF_RTS = 4
SC_HK = TlmPacket(
    "SC_HK", SC_HK_TLM_MID, "<6B13H4H5I2B2B",
    ["curr_ats_id", "atp_state", "continue_ats_on_failure", "cmd_err_ctr", "cmd_ctr", "padding1",
     "switch_pend_flag", "num_rts_active", "rts_num", "rts_active_ctr", "rts_active_err_ctr",
     "ats_cmd_ctr", "ats_cmd_err_ctr", "rts_cmd_ctr", "rts_cmd_err_ctr",
     "last_ats_err_seq", "last_ats_err_cmd", "last_rts_err_seq", "last_rts_err_cmd",
     "append_cmd_arg", "append_entry_count", "append_byte_count", "append_load_count",
     "atp_cmd_number", "atp_free_bytes_0", "atp_free_bytes_1", "next_rts_wakeup_cnt", "next_ats_time",
     "rts_executing_bits", "rts_disabled_bits", "padding2_0", "padding2_1"],
    total_size=80)

# HS_HkTlm_Payload_t (default_hs_msgstruct.h) with HS_MAX_MONITORED_APPS = 32
# (one AppMonEnables word) and HS_MAX_EXEC_CNT_SLOTS = 32 (hs_interface_cfg.h).
# CPU utilisation is in hundredths of a percent; 0xFFFFFFFF = not measured.
HS_MAX_EXEC_CNT_SLOTS = 32
HS_UTIL_UNAVAILABLE = 0xFFFFFFFF
HS_HK = TlmPacket(
    "HS_HK", HS_HK_TLM_MID, f"<8B2H2II3I{HS_MAX_EXEC_CNT_SLOTS}I",
    ["cmd_count", "cmd_err_count", "app_mon_state", "event_mon_state", "aliveness_state", "cpu_hog_state",
     "status_flags", "spare", "resets_performed", "max_resets", "events_monitored", "invalid_event_mon",
     "app_mon_enables", "msg_act_exec", "util_cpu_avg", "util_cpu_peak"]
    + [f"exe_count_{i}" for i in range(HS_MAX_EXEC_CNT_SLOTS)],
    total_size=180)

# Applications HS watches, by AppMonEnables bit (hs_amt.c). A cleared bit
# means HS saw that app stop counting and took the entry's action.
HS_MONITORED_APPS = {5: "GNC_APP", 6: "RCS", 7: "SIM_IO", 8: "LC", 9: "SC", 10: "DS", 11: "NAV",
                     12: "SCH_LAB", 13: "TO_LAB", 14: "CI_LAB"}

# DS_HkTlm_Payload_t (default_ds_msgdefs.h), CFE_MISSION_MAX_PATH_LEN = 64
DS_HK = TlmPacket(
    "DS_HK", DS_HK_TLM_MID, "<8B4H4I64s",
    ["cmd_accepted", "cmd_rejected", "dest_tbl_loads", "dest_tbl_errs", "filter_tbl_loads",
     "filter_tbl_errs", "app_enable_state", "padding", "file_writes", "file_write_errs",
     "file_updates", "file_update_errs", "disabled_pkts", "ignored_pkts", "filtered_pkts",
     "passed_pkts", "filter_tbl_filename"],
    total_size=112)

# RPOD_SummaryTlm_t (fsw/rpod_defs/inc/rpod_summary_tlm.h), 1 Hz: the vehicle
# summary HK assembles from the packets above (fsw/rpod_defs/cpu1/tables/hk_cpy_tbl.c)
HK_SUMMARY_TLM_MID = 0x089C     # HK_COMBINED_PKT1_MID (hk_topicids.h)
RPOD_SUMMARY = TlmPacket(
    "RPOD_SUMMARY", HK_SUMMARY_TLM_MID, "<d4B4fII3f3I2I4sI2H2I",
    ["sim_time", "phase", "flags", "lc_state", "spare", "range_m", "closing_ms", "lateral_m",
     "drift_safe_range_m", "tlm_stale_sec", "nav_status", "nav_pos_sigma_m", "nav_vel_sigma_ms",
     "nav_att_sigma_rad", "sim_rx_good", "sim_rx_bad_frame", "sim_rx_bad_crc", "rcs_request_count",
     "rcs_saturated_count", "lc_ap_results", "hs_app_mon_enables", "cs_tables_err", "ds_write_errs",
     "ds_filtered_pkts", "ds_passed_pkts"],
    total_size=104)

# MD dwell packet 1 (MD_DwellPkt_t, fsw/rpod_defs/cpu1/tables/md_dw01.c), 1 Hz:
# GNC_APP_Data fields read from RAM by Memory Dwell, packed back to back in
# table order. Header: TableId, AddrCount, ByteCount, Rate, Signature[32].
MD_DWELL_GNC_MID = 0x0891       # MD_DWELL_PKT_MID_BASE + 0
MD_DWELL_HDR = struct.Struct("<BBHI32s")
MD_GNC_DWELL = (("Phase", "I"), ("AbortLatch", "?"), ("HoldPt1Armed", "?"), ("HoldPt2Armed", "?"),
                ("HoldRangePending", "?"), ("BadCtrlLatched", "?"), ("DriftSafe", "?"),
                ("NavInvalidLatched", "?"), ("HoldRange_m", "f"), ("SettleCounter", "I"),
                ("UnderDeliveryStreak", "I"), ("PrevAchievedPz_Ns", "f"), ("CamCycles", "I"),
                ("CamLastCmd_ms", "f"), ("HwSeqMismatches", "I"), ("LatestIn.MeanMotion_rads", "f"))
MD_GNC_DWELL_STRUCT = struct.Struct("<" + "".join(f for _, f in MD_GNC_DWELL))


def decode_md_gnc_dwell(data: bytes):
    """GNC internals from MD dwell packet 1, or None if the packet does not
    carry exactly the table above (another table loaded, or a short packet)."""
    off = TLM_HDR_LEN + MD_DWELL_HDR.size
    if len(data) < off:
        return None
    table_id, count, nbytes, _rate, _sig = MD_DWELL_HDR.unpack_from(data, TLM_HDR_LEN)
    if (table_id, count, nbytes) != (1, len(MD_GNC_DWELL), MD_GNC_DWELL_STRUCT.size) or len(data) < off + nbytes:
        return None
    return dict(zip((n for n, _ in MD_GNC_DWELL), MD_GNC_DWELL_STRUCT.unpack_from(data, off)))


# Command counters only: the first two bytes of CFE_EVS_HousekeepingTlm_Payload_t
# (default_cfe_evs_msgdefs.h) and TO_LAB_HkTlm_Payload_t (default_to_lab_msgdefs.h)
EVS_HK = TlmPacket("EVS_HK", CFE_EVS_HK_TLM_MID, "<BB", ["cmd_count", "cmd_err_count"])
TO_LAB_HK = TlmPacket("TO_LAB_HK", TO_LAB_HK_TLM_MID, "<BB", ["cmd_count", "cmd_err_count"], total_size=18)

PACKETS = (GNC_HK, GNC_STATE, NAV_HK, NAV_SOLUTION, THRUSTER_CMD, EVS_LONG,
           SIM_IO_HK, RCS_HK, SC_HK, HS_HK, DS_HK, EVS_HK, TO_LAB_HK, LC_HK, RPOD_SUMMARY)
PACKETS_BY_MID = {p.mid: p for p in PACKETS}

# ---------------------------------------------------------------------------
# Enumerations and bit tables
# ---------------------------------------------------------------------------

# GNC_APP_PHASE_* (gnc_app_msg.h)
PHASES = {0: "IDLE", 1: "CORRECT", 2: "APPROACH", 3: "DOCKED", 4: "HOLD", 5: "MANUAL", 6: "DEPART",
          7: "UNDOCK"}

# GNC_APP_UNDOCK_* (gnc_app_msg.h): GNC HK's undock_step
UNDOCK_STEPS = {0: "NONE", 1: "ARMED", 2: "RELEASING", 3: "COASTING", 4: "BACKING", 5: "BURN", 6: "DEPARTED"}

# GNC_APP_FLAG_* (gnc_app_msg.h)
GNC_FLAGS = {
    0x01: "ABORT_LATCH",
    0x02: "HOLDPT1_ARMED",
    0x04: "HOLDPT2_ARMED",
    0x08: "IN_CORRIDOR",
    0x10: "CONTACT",
    0x20: "BAD_CTRL",
    0x40: "LINK_UP",
    0x80: "NAV_INVALID",
}

# NAV_STATUS_* (nav_status.h)
NAV_STATUS = {
    0x01: "ATT",
    0x02: "RATE",
    0x04: "RELNAV",
    0x08: "FILTER",
    0x10: "LIDAR_USED",
    0x20: "LIDAR_REJ",
    0x40: "DV",
    0x80: "ST",
    0x100: "POSE",
    0x200: "ATT_REJ",
    0x400: "LVLH",
    0x800: "GPS",
    0x1000: "CAMERA_USED",
    0x2000: "CAMERA_REJ",
}


def bit_names(value: int, table: dict):
    """Names of the bits set in value, in table order."""
    return [name for bit, name in table.items() if value & bit]


# LC application state and the packed HK result codes (lc_msgdefs.h)
LC_STATES = {1: "ACTIVE", 2: "PASSIVE", 3: "DISABLED"}
LC_AP_STATES = {0: "UNUSED", 1: "ACTIVE", 2: "PASSIVE", 3: "DISABLED"}
LC_AP_RESULTS = {0: "PASS", 1: "FAIL", 2: "ERROR", 3: "STALE"}

# The mission's FDIR actionpoints, "condition -> response" (lc_def_adt.c AP 0-7)
FDIR_APS = {0: "Link loss -> ABORT", 1: "Axial anomaly -> HOLD",
            2: "Relative nav lost -> ABORT", 3: "LIDAR rejects -> HOLD",
            4: "Approach overspeed -> HOLD", 5: "Out of corridor -> ABORT",
            6: "Table checksum -> ALERT", 7: "Attitude lost -> ABORT"}
# Actionpoints that only report (PASSIVE by design, no RTS): normal state PASSIVE
FDIR_MONITOR_APS = {6}

# CFE_EVS_EventType (cfe_evs_extern_typedefs.h): short names for the console
# log, full names for the recorder decode
EVS_TYPES_SHORT = {1: "DBG", 2: "INF", 3: "ERR", 4: "CRIT"}
EVS_TYPES = {1: "DEBUG", 2: "INFO", 3: "ERROR", 4: "CRIT"}


# ---------------------------------------------------------------------------
# Limits: the flight software's own thresholds, so the console colours a value
# red exactly when the vehicle's fault protection would act on it. Each names
# the table or header it mirrors; tests/ground/test_fsw_parity.py reads them.
# ---------------------------------------------------------------------------

LIMITS = {
    # gnc_param_tbl.c: approach envelope, max closing speed vs range (linear in
    # between, flat outside); guidance targets ProfileGuideFrac of it. Closing
    # above it in APPROACH/HOLD counts the OverspeedStreak.
    "envelope_range_m": [0.0, 10.0, 20.0, 1000.0],          # ProfileRange_m
    "envelope_max_close_ms": [0.15, 0.15, 0.36, 0.36],      # ProfileMaxClose_ms
    "envelope_guide_frac": 0.9,                             # ProfileGuideFrac
    # gnc_param_tbl.c: approach corridor, a cone out of the target port
    "cone_half_angle_deg": 15.0,                            # ConeHalfAngle_deg
    "cone_min_lateral_m": 0.15,                             # MinAllowedLateral_m
    "corridor_check_range_m": 20.0,                         # CorridorCheckRange_m
    "att_revert_deg": 6.0,                                  # AttRevertThreshold_deg
    "att_loss_deg": 12.0,                                   # AttLossThreshold_deg
    "att_loss_rate_rads": 0.0436,                           # AttLossRate_rads
    "go_max_rate_rads": 0.0052,                             # GoMaxRate_rads
    "passive_safe_range_m": 10.0,                           # PassiveSafeRange_m
    "lat_entry_m": 0.05,                                    # LatEntryThreshold_m: port
                                                            # offset to reach before APPROACH
    # lc_def_wdt.c watchpoint thresholds; the actionpoints fire on the first
    # failing sample (MaxFailsBeforeRTS = 1)
    "stale_abort_s": 2,                 # WP 0 TlmStaleSec >= 2 -> AP 0 -> RTS 2 ABORT
    "under_delivery_cycles": 3,         # WP 3 UnderDeliveryStreak >= 3 -> AP 1 -> HOLD
    "overspeed_cycles": 5,              # WP 7 OverspeedStreak >= 5 -> AP 4 -> HOLD
    "corridor_cycles": 5,               # WP 8 CorridorStreak >= 5 -> AP 5 -> ABORT
    "nav_lost_cycles": 10,              # WP 5 NavLostStreak >= 10 in APPROACH -> AP 2 -> ABORT
    "nav_lost_hold_cycles": 50,         # WP 11 NavLostStreak >= 50 in CORRECT or HOLD -> AP 2
    "att_loss_cycles": 5,               # WP 10 AttLossStreak >= 5 -> AP 7 -> ABORT
    # rcs_thr_tbl.c: propellant commanded over the last RCS_PROP_WINDOW_CYCLES
    # cycles (rcs_tbl.h) that raises the alert (RCS event 9, no response)
    "prop_window_limit_kg": 9.0,                            # PropWindowLimit_kg
    "prop_window_cycles": 300,
    # nav_cfg_tbl.c: LIDAR innovation gate and the relative-nav validity limits
    "nav_gate_sigma": 6.0,                                  # GateSigma
    "nav_max_pos_sigma_m": 0.5,                             # MaxPosSigma_m
    "nav_max_vel_sigma_ms": 0.005,                          # MaxVelSigma_ms
    "nav_fix_max_age_s": 30.0,                              # PreciseFixMaxAge_s
    "nav_max_att_sigma_rad": 0.005,                         # MaxAttSigma_rad
}


def envelope_limit(range_m: float) -> float:
    """Max closing speed at a range, as GNC_APP_ProfileLimit (gnc_app.c)
    computes it from the table above."""
    r, v = LIMITS["envelope_range_m"], LIMITS["envelope_max_close_ms"]
    if range_m <= r[0]:
        return v[0]
    for i in range(1, len(r)):
        if range_m <= r[i]:
            f = (range_m - r[i - 1]) / (r[i] - r[i - 1])
            return v[i - 1] + f * (v[i] - v[i - 1])
    return v[-1]


def cone_allowed_lateral(range_m: float) -> float:
    """Lateral offset the approach cone allows at a range (gnc_app.c InCorridor)."""
    return max(range_m * math.tan(math.radians(LIMITS["cone_half_angle_deg"])), LIMITS["cone_min_lateral_m"])


# ---------------------------------------------------------------------------
# Onboard services: cFE TBL, CS, MM, FM, CF, DS (ground tools in tools/)
# Native build, little-endian; CFE_MISSION_MAX_PATH_LEN = 64. The parity tests
# check every MID, code and layout below against the NASA headers.
# ---------------------------------------------------------------------------

PATH_LEN = 64                   # CFE_MISSION_MAX_PATH_LEN

# cFE Table Services: registry entry of one table (CFE_TBL_TblRegPacket_t)
CFE_TBL_CMD_MID = 0x1804        # cfe_tbl_topicids.h (topic 4)
CFE_TBL_REG_TLM_MID = 0x080C    # (topic 12)
CFE_TBL_SEND_REGISTRY_CC = 7
TBL_NAME_LEN = 40               # CFE_MISSION_TBL_MAX_FULL_NAME_LEN
TBL_REG_OFF_SIZE, TBL_REG_OFF_ADDR, TBL_REG_OFF_NAME = 16, 32, 76   # bytes into the packet

# CS: checksums (cs_topicids.h, cs_fcncode_values.h, CS_HkTlm_Payload_t)
CS_CMD_MID = 0x189F
CS_HK_TLM_MID = 0x08A4
CS_REPORT_BASELINE_TABLE_CC = 30
CS_HK_OFF_TABLES_ERR = 34       # TablesCSErrCounter, bytes into the packet
# CS_HkPacket_Payload_t (default_cs_msgdefs.h); states are CS_ChecksumState_*
CS_HK = TlmPacket(
    "CS_HK", CS_HK_TLM_MID, "<12B6H2H3IQ4I",
    ["cmd_count", "cmd_err_count", "checksum_state", "eeprom_state", "memory_state", "app_state",
     "tables_state", "os_state", "cfe_core_state", "recompute_in_progress", "oneshot_in_progress", "filler",
     "eeprom_err", "memory_err", "app_err", "tables_err", "cfe_core_err", "os_err",
     "current_table", "current_entry", "eeprom_baseline", "os_baseline", "cfe_core_baseline",
     "last_oneshot_addr", "last_oneshot_size", "last_oneshot_max_bytes", "last_oneshot_checksum", "pass_counter"],
    total_size=80)
CS_STATES = {0: "EMPTY", 1: "ENABLED", 2: "DISABLED", 3: "UNDEFINED"}

# MM: memory peek, poke, dump and symbol lookup (mm_topicids.h, mm_fcncode_values.h)
MM_CMD_MID = 0x1888
MM_HK_TLM_MID = 0x0887
MM_PEEK_CC, MM_POKE_CC, MM_DUMP_IN_EVENT_CC, MM_LOOKUP_SYM_CC = 2, 3, 7, 9
MM_MEM_RAM = 1                  # MM_MemType_RAM
MM_SYM_LEN = 64                 # MM_SymAddr_t.SymName: CFE_MISSION_MAX_PATH_LEN
MM_MAX_DUMP_IN_EVENT = 15       # (CFE_MISSION_EVS_MAX_MESSAGE_LENGTH - 46) / 5


def mm_sym_addr(symbol: str = "", offset: int = 0) -> bytes:
    """MM_SymAddr_t {uint64 Offset; char SymName[MM_SYM_LEN]}: an empty
    symbol makes the offset an absolute address."""
    name = symbol.encode("ascii")[: MM_SYM_LEN - 1]
    return struct.pack("<Q", offset) + name + bytes(MM_SYM_LEN - len(name))


def mm_peek_payload(bits: int, symbol: str = "", offset: int = 0) -> bytes:
    """MM_PeekCmd_Payload_t: DataSize (bits), MemType, SrcSymAddress."""
    return struct.pack("<II", bits, MM_MEM_RAM) + mm_sym_addr(symbol, offset)


def mm_poke_payload(bits: int, value: int, symbol: str = "", offset: int = 0) -> bytes:
    """MM_PokeCmd_Payload_t: DataSize (bits), MemType, Data, Padding2[4], DestSymAddress."""
    return struct.pack("<IIII", bits, MM_MEM_RAM, value, 0) + mm_sym_addr(symbol, offset)


def mm_dump_in_event_payload(nbytes: int, symbol: str = "", offset: int = 0) -> bytes:
    """MM_DumpInEventCmd_Payload_t: MemType, NumOfBytes, Padding[3], SrcSymAddress."""
    return struct.pack("<IB3x", MM_MEM_RAM, nbytes) + mm_sym_addr(symbol, offset)


def mm_lookup_payload(symbol: str) -> bytes:
    """MM_LookupSymCmd_Payload_t: char SymName[MM_SYM_LEN]."""
    return mm_sym_addr(symbol)[8:]


# FM: file manager (fm_topicids.h, fm_fcncode_values.h, default_fm_msgdefs.h)
FM_CMD_MID = 0x188C
FM_HK_TLM_MID = 0x088A
FM_FILE_INFO_TLM_MID = 0x088B
FM_DIR_LIST_TLM_MID = 0x088C
FM_GET_FILE_INFO_CC, FM_GET_DIR_LIST_PKT_CC = 10, 15
FM_DIR_LIST_PKT_ENTRIES = 20    # FM_INTERFACE_DIR_LIST_PKT_ENTRIES
FM_DIR_ENTRY = struct.Struct(f"<{PATH_LEN}sIII")         # EntryName, Size, ModifyTime, Permissions
FM_DIR_LIST_HDR = struct.Struct(f"<{PATH_LEN}sIII")      # DirectoryName, TotalFiles, FilesInPacket, FirstFileIndex
FM_FILE_INFO = struct.Struct(f"<BB2xIIII{PATH_LEN}s")    # Status, CRC_Computed, CRC, Size, LastModifiedTime, Permissions, Name
# FileInfo Status: FM_FileNameStates_Enum_t (default_fm_extern_typedefs.h)
FM_FILE_STATUS = {0: "invalid name", 1: "not found", 2: "open", 3: "closed", 4: "directory"}
# FileInfoCRC: CFE_ES_CrcType_Enum_t (cfe_es_api_typedefs.h). CRC-16/ARC is the
# only algorithm cFE implements; 0 asks for none. (The old CRC_16 = 2 is gone.)
CFE_ES_CRC_NONE, CFE_ES_CRC_16_ARC = 0, 1
# Permissions in FM's listings and file info are OSAL mode bits (osapi-file.h), not POSIX st_mode
OS_FILESTAT_MODE_EXEC, OS_FILESTAT_MODE_WRITE, OS_FILESTAT_MODE_READ, OS_FILESTAT_MODE_DIR = 0x1, 0x2, 0x4, 0x10000


def fm_mode_str(mode: int) -> str:
    """OSAL mode bits as 'drwx'-style flags."""
    return "".join(c if mode & bit else "-" for c, bit in (
        ("d", OS_FILESTAT_MODE_DIR), ("r", OS_FILESTAT_MODE_READ),
        ("w", OS_FILESTAT_MODE_WRITE), ("x", OS_FILESTAT_MODE_EXEC)))


def _cstr(b: bytes) -> str:
    return b.split(b"\x00")[0].decode(errors="replace")


def _path(path: str) -> bytes:
    enc = path.encode("ascii")[: PATH_LEN - 1]
    return enc + bytes(PATH_LEN - len(enc))


def fm_dir_list_payload(path: str, first: int = 0, size_time_mode: bool = True) -> bytes:
    """FM_GetDirListPktCmd_Payload_t: Path, Offset, GetSizeTimeMode, Padding[3]."""
    return _path(path) + struct.pack("<IB3x", first, 1 if size_time_mode else 0)


def fm_file_info_payload(path: str, crc_type: int = 0) -> bytes:
    """FM_GetFileInfoCmd_Payload_t: Path, CRC_Method (0 = none)."""
    return _path(path) + struct.pack("<I", crc_type)


def decode_fm_dir_list(data: bytes):
    """FM_DirListPkt_t -> {directory, total, first, entries: [{name, size, mtime, mode}]}."""
    name, total, count, first = FM_DIR_LIST_HDR.unpack_from(data, TLM_HDR_LEN)
    off = TLM_HDR_LEN + FM_DIR_LIST_HDR.size
    entries = []
    for i in range(min(count, FM_DIR_LIST_PKT_ENTRIES)):
        if off + (i + 1) * FM_DIR_ENTRY.size > len(data):
            break
        n, size, mtime, mode = FM_DIR_ENTRY.unpack_from(data, off + i * FM_DIR_ENTRY.size)
        entries.append({"name": _cstr(n), "size": size, "mtime": mtime, "mode": mode})
    return {"directory": _cstr(name), "total": total, "first": first, "entries": entries}


def decode_fm_file_info(data: bytes):
    status, crc_done, crc, size, mtime, mode, name = FM_FILE_INFO.unpack_from(data, TLM_HDR_LEN)
    return {"name": _cstr(name), "status": FM_FILE_STATUS.get(status, str(status)), "size": size,
            "mtime": mtime, "mode": mode, "crc": crc if crc_done else None}


# CF: CFDP file transfer (cf_topicids.h, cf_fcncode_values.h, cf_def_config.c)
CF_CMD_MID = 0x18B3
CF_HK_TLM_MID = 0x08B0
CF_EOT_TLM_MID = 0x08B3
CF_CH0_TX_MID = 0x08C2          # PDUs CF sends on channel 0, wrapped in a telemetry header
CF_TX_FILE_CC, CF_PLAYBACK_DIR_CC = 2, 3
CF_CLASS_1, CF_CLASS_2 = 0, 1
CF_LOCAL_EID = 25               # cf_def_config.c: the spacecraft
CF_GROUND_EID = 23              # the ground (the polling directory's destination)


def cf_tx_payload(src: str, dst: str, cfdp_class: int = CF_CLASS_1, keep: bool = True, chan: int = 0,
                  priority: int = 0, dest_eid: int = CF_GROUND_EID) -> bytes:
    """CF_TxFile_Payload_t (also the PLAYBACK_DIR payload): class, keep, chan,
    priority, dest_id, src_filename, dst_filename."""
    return struct.pack("<BBBBI", cfdp_class, 1 if keep else 0, chan, priority, dest_eid) + _path(src) + _path(dst)


# DS: flight recorder (ds_topicids.h, ds_fcncode_values.h)
DS_CMD_MID = 0x18BB
DS_CLOSE_ALL_CC = 18


# ---------------------------------------------------------------------------
# Browser view of the database (served as /defs.json)
# ---------------------------------------------------------------------------

def defs():
    """The parts of this database the console and the viewer need, as plain
    JSON types, so the pages hard-code none of it."""
    return {
        "commands": [{
            "mnemonic": c.mnemonic, "aliases": list(c.aliases), "description": c.description,
            "hazard": c.hazard, "target": c.target, "mid": c.mid, "cc": c.cc,
            "group": c.group, "label": c.label, "key": c.key, "tone": c.tone,
        } for c in COMMANDS],
        "phases": PHASES,
        "gnc_flags": GNC_FLAGS,
        "nav_status": NAV_STATUS,
        "lc_states": LC_STATES,
        "lc_ap_states": LC_AP_STATES,
        "lc_ap_results": LC_AP_RESULTS,
        "fdir_aps": FDIR_APS,
        "evs_types": EVS_TYPES_SHORT,
        "limits": LIMITS,
    }
