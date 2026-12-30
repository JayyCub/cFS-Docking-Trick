# SPDX-License-Identifier: Apache-2.0
"""Parity between the ground's mission database and the flight software's own
headers and tables. Each test reads the C source, so a change on the flight
side that the ground did not follow fails here instead of on the console.

The mission apps (fsw/apps/{gnc_app,nav,rcs,sim_io}) and tables
(fsw/rpod_defs) are in this repository. NASA's apps and cFE are submodules;
tests that need them skip when the submodule is not checked out.
"""

import functools
import re
import struct
import unittest

import support
from support import APPS, FSW, TABLES, compile_time_asserts, defines, read, same_layout, strip_comments, struct_format
import mission_db as db

GNC_INC = APPS / "gnc_app" / "fsw" / "inc"
NAV_INC = APPS / "nav" / "fsw" / "inc"
SIM_IO_INC = APPS / "sim_io" / "fsw" / "inc"
RCS_INC = APPS / "rcs" / "fsw" / "inc"
RPOD_INC = FSW / "rpod_defs" / "inc"


def needs(*paths):
    missing = [str(p.relative_to(support.REPO)) for p in paths if not p.exists()]
    return unittest.skipIf(missing, f"submodule not checked out: {', '.join(missing)}")


# Verifies: IF-004 (parity: message IDs)
class MessageIds(unittest.TestCase):

    def test_mission_app_mids(self):
        cases = [
            (GNC_INC / "gnc_app_msgids.h", {"GNC_APP_CMD_MID": db.GNC_APP_CMD_MID,
                                            "GNC_APP_HK_TLM_MID": db.GNC_APP_HK_TLM_MID,
                                            "GNC_APP_STATE_TLM_MID": db.GNC_APP_STATE_TLM_MID}),
            (NAV_INC / "nav_msgids.h", {"NAV_CMD_MID": db.NAV_CMD_MID, "NAV_HK_TLM_MID": db.NAV_HK_TLM_MID,
                                        "NAV_SOLUTION_MID": db.NAV_SOLUTION_MID}),
            (SIM_IO_INC / "sim_io_msgids.h", {"SIM_IO_HK_TLM_MID": db.SIM_IO_HK_TLM_MID,
                                              "SIM_IO_THRUSTER_CMD_MID": db.SIM_IO_THRUSTER_CMD_MID}),
            (RCS_INC / "rcs_msgids.h", {"RCS_HK_TLM_MID": db.RCS_HK_TLM_MID}),
        ]
        for path, expected in cases:
            d = defines(path)
            for name, value in expected.items():
                with self.subTest(name):
                    self.assertEqual(d[name], value)

    def test_cpu1_mid_bases(self):
        d = defines(FSW / "rpod_defs" / "inc" / "global_core_api_base_msgid_values.h")
        self.assertEqual(d["RPOD_CPU1_CMD_MID_BASE"], 0x1800)
        self.assertEqual(d["RPOD_CPU1_TLM_MID_BASE"], 0x0800)

    @needs(APPS / "sc" / "fsw", APPS / "lc" / "fsw", APPS / "to_lab" / "fsw", APPS / "hs" / "fsw",
           APPS / "ds" / "fsw", FSW / "cfe" / "modules")
    def test_nasa_app_topics(self):
        cases = [
            (APPS / "sc" / "fsw" / "inc" / "sc_topicids.h", "DEFAULT_CFE_MISSION_SC_CMD_TOPICID", db.SC_CMD_MID),
            (APPS / "lc" / "fsw" / "inc" / "lc_topicids.h", "DEFAULT_LC_MISSION_HK_TLM_TOPICID", db.LC_HK_TLM_MID),
            (APPS / "to_lab" / "fsw" / "inc" / "to_lab_topicids.h", "DEFAULT_TO_LAB_MISSION_CMD_TOPICID",
             db.TO_LAB_CMD_MID),
            (FSW / "cfe" / "modules" / "evs" / "fsw" / "inc" / "cfe_evs_topicids.h",
             "DEFAULT_CFE_MISSION_EVS_CMD_TOPICID", db.CFE_EVS_CMD_MID),
            (FSW / "cfe" / "modules" / "evs" / "fsw" / "inc" / "cfe_evs_topicids.h",
             "DEFAULT_CFE_MISSION_EVS_LONG_EVENT_MSG_TOPICID", db.CFE_EVS_LONG_EVENT_MID),
            (FSW / "cfe" / "modules" / "evs" / "fsw" / "inc" / "cfe_evs_topicids.h",
             "DEFAULT_CFE_MISSION_EVS_HK_TLM_TOPICID", db.CFE_EVS_HK_TLM_MID),
            (APPS / "to_lab" / "fsw" / "inc" / "to_lab_topicids.h", "DEFAULT_TO_LAB_MISSION_HK_TLM_TOPICID",
             db.TO_LAB_HK_TLM_MID),
            (APPS / "sc" / "fsw" / "inc" / "sc_topicids.h", "DEFAULT_CFE_MISSION_SC_HK_TLM_TOPICID", db.SC_HK_TLM_MID),
            (APPS / "hs" / "fsw" / "inc" / "hs_topicids.h", "DEFAULT_CFE_MISSION_HS_HK_TLM_TOPICID", db.HS_HK_TLM_MID),
            (APPS / "ds" / "fsw" / "inc" / "ds_topicids.h", "DEFAULT_CFE_MISSION_DS_HK_TLM_TOPICID", db.DS_HK_TLM_MID),
        ]
        for path, name, mid in cases:
            with self.subTest(name):
                self.assertEqual(defines(path)[name], mid & 0xFF)


# Verifies: IF-004 (parity: command and function codes)
class CommandCodes(unittest.TestCase):

    def test_gnc_codes(self):
        d = defines(GNC_INC / "gnc_app_msg.h")
        for name in ("NOOP", "RESET_COUNTERS", "HOLD", "GO", "ABORT", "UNDOCK_ARM", "UNDOCK"):
            with self.subTest(name):
                self.assertEqual(d[f"GNC_APP_{name}_CC"], getattr(db, f"GNC_APP_{name}_CC"))

    def test_nav_codes(self):
        d = defines(NAV_INC / "nav_msg.h")
        for name in ("NOOP", "RESET_COUNTERS", "RESET_FILTER"):
            with self.subTest(name):
                self.assertEqual(d[f"NAV_{name}_CC"], getattr(db, f"NAV_{name}_CC"))

    @needs(APPS / "sc" / "fsw", APPS / "to_lab" / "fsw")
    def test_nasa_codes(self):
        self.assertEqual(defines(APPS / "sc" / "fsw" / "inc" / "sc_fcncodes.h")["SC_START_RTS_CC"],
                         db.SC_START_RTS_CC)
        self.assertEqual(defines(APPS / "to_lab" / "fsw" / "inc" / "to_lab_fcncodes.h")["TO_LAB_OUTPUT_ENABLE_CC"],
                         db.TO_LAB_OUTPUT_ENABLE_CC)

    @needs(FSW / "cfe" / "modules")
    def test_evs_codes(self):
        text = read(FSW / "cfe" / "modules" / "evs" / "config" / "default_cfe_evs_fcncode_values.h")
        for name, value in (("ENABLE_APP_EVENT_TYPE", db.CFE_EVS_ENABLE_APP_EVENT_TYPE_CC),
                            ("DISABLE_APP_EVENT_TYPE", db.CFE_EVS_DISABLE_APP_EVENT_TYPE_CC)):
            m = re.search(r"CFE_EVS_FunctionCode_" + name + r"\s*=\s*(\d+)", text)
            self.assertIsNotNone(m, name)
            self.assertEqual(int(m.group(1)), value)

    def test_rts_numbers(self):
        """The RTS the console starts to re-arm FDIR, and the RTSs LC starts."""
        self.assertIn("FDIR re-arm", read(TABLES / f"sc_rts{db.RTS_FDIR_REARM:03d}.c"))
        d = defines(TABLES / "dock_fdir.h")
        self.assertEqual(d["DOCK_RTS_ABORT"], db.RTS_FDIR_ABORT)
        self.assertEqual(d["DOCK_RTS_HOLD"], db.RTS_FDIR_HOLD)
        self.assertEqual(d["DOCK_RTS_REARM"], db.RTS_FDIR_REARM)


# Verifies: IF-004 (parity: enumerations, phases, flags, FDIR numbering)
class Enumerations(unittest.TestCase):

    def test_phases(self):
        d = defines(GNC_INC / "gnc_app_msg.h")
        fsw = {v: k[len("GNC_APP_PHASE_"):] for k, v in d.items() if k.startswith("GNC_APP_PHASE_")}
        self.assertEqual(fsw, db.PHASES)

    def test_undock_steps(self):
        d = defines(GNC_INC / "gnc_app_msg.h")
        fsw = {v: k[len("GNC_APP_UNDOCK_"):] for k, v in d.items()
               if k.startswith("GNC_APP_UNDOCK_") and not k.endswith("_CC")}
        self.assertEqual(fsw, db.UNDOCK_STEPS)

    def test_gnc_flags(self):
        d = defines(GNC_INC / "gnc_app_msg.h")
        fsw = {v: k[len("GNC_APP_FLAG_"):] for k, v in d.items() if k.startswith("GNC_APP_FLAG_")}
        self.assertEqual(fsw, db.GNC_FLAGS)

    def test_nav_status_bits(self):
        """The ground names every bit in nav_status.h, and no others."""
        d = defines(NAV_INC / "nav_status.h")
        fsw_bits = {v for k, v in d.items() if k.startswith("NAV_STATUS_")}
        self.assertEqual(set(db.NAV_STATUS), fsw_bits)
        self.assertEqual(d["NAV_STATUS_RELNAV_VALID"], 0x04)
        self.assertEqual(d["NAV_STATUS_ST_USED"], 0x80)
        self.assertEqual(d["NAV_STATUS_POSE_USED"], 0x100)

    @needs(APPS / "lc" / "config")
    def test_lc_enums(self):
        d = defines(APPS / "lc" / "config" / "default_lc_msgdefs.h")
        for value, name in db.LC_STATES.items():
            self.assertEqual(d[f"LC_STATE_{name}"], value)
        for value, name in db.LC_AP_RESULTS.items():
            self.assertEqual(d[f"LC_HKAR_{name}"], value)
        for value, name in db.LC_AP_STATES.items():
            self.assertEqual(d[f"LC_HKAR_STATE_{'NOT_USED' if name == 'UNUSED' else name}"], value)

    @needs(APPS / "lc" / "fsw")
    def test_lc_hk_result_arrays(self):
        """WPResults / APResults sizes follow from LC_MAX_WATCHPOINTS / ACTIONPOINTS."""
        d = defines(APPS / "lc" / "fsw" / "inc" / "lc_interface_cfg.h")
        self.assertEqual(((d["DEFAULT_LC_MAX_WATCHPOINTS"] + 15) // 16) * 4, db.LC_WP_RESULT_BYTES)
        self.assertEqual(((d["DEFAULT_LC_MAX_ACTIONPOINTS"] + 7) // 8) * 4, db.LC_AP_RESULT_BYTES)

    def test_fdir_actionpoints(self):
        """The console's actionpoint labels match lc_def_adt.c: the same APs
        are defined, and each label's response matches the RTS it starts."""
        text = strip_comments(read(TABLES / "lc_def_adt.c"))
        entries = re.findall(r"\{\s*\.DefaultState\s*=\s*(\w+).*?\.RTSId\s*=\s*(\w+).*?\.EventText\s*=\s*\{\"([^\"]*)\"\}",
                             text, re.S)
        defined = [e for e in entries if e[0] != "LC_APSTATE_NOT_USED"]
        self.assertEqual(len(defined), len(db.FDIR_APS))
        responses = {"DOCK_RTS_ABORT": "ABORT", "DOCK_RTS_HOLD": "HOLD"}
        for ap, (state, rts, event_text) in enumerate(defined):
            with self.subTest(ap=ap):
                if ap in db.FDIR_MONITOR_APS:
                    self.assertEqual(state, "LC_APSTATE_PASSIVE")
                    self.assertTrue(db.FDIR_APS[ap].endswith("-> ALERT"))
                else:
                    self.assertEqual(state, "LC_APSTATE_ACTIVE")
                    self.assertTrue(db.FDIR_APS[ap].endswith("-> " + responses[rts]))
                    self.assertTrue(event_text.endswith(responses[rts]))

    def test_rts1_string_checksums(self):
        """RTS 1's string payloads: the hand-written XOR terms match the strings,
        and the file and table it loads are dwell table 1's."""
        d = {}
        text = read(TABLES / "sc_rts001.c")
        for name in ("RTS1_MD_DWELL_FILE", "RTS1_MD_DWELL_TABLE", "RTS1_XOR_MD_DWELL_FILE", "RTS1_XOR_MD_DWELL_TABLE"):
            m = re.search(r"#define\s+" + name + r"\s+(\"[^\"]*\"|0x[0-9A-Fa-f]+)", text)
            self.assertIsNotNone(m, name)
            d[name] = m.group(1).strip('"') if m.group(1).startswith('"') else int(m.group(1), 16)
        xor = lambda s: functools.reduce(lambda a, b: a ^ b, s.encode(), 0)  # noqa: E731
        self.assertEqual(xor(d["RTS1_MD_DWELL_FILE"]), d["RTS1_XOR_MD_DWELL_FILE"])
        self.assertEqual(xor(d["RTS1_MD_DWELL_TABLE"]), d["RTS1_XOR_MD_DWELL_TABLE"])
        dw = read(TABLES / "md_dw01.c")
        self.assertIn("MD.DWELL_TABLE1", dw)
        self.assertIn(d["RTS1_MD_DWELL_FILE"].rsplit("/", 1)[1], dw)

    # Verifies: FSW-SVC-007
    def test_md_gnc_dwell(self):
        """mission_db decodes dwell table 1 field for field, with each field's
        C type size, and MD sends the table as one 1 Hz snapshot."""
        text = strip_comments(read(TABLES / "md_dw01.c"))
        entries = re.findall(r"MD_GNC\(\s*([\w.]+)\s*,\s*(\d+)\s*\)", text)
        self.assertEqual([f for f, _ in entries], [n for n, _ in db.MD_GNC_DWELL])
        self.assertEqual([int(d) for _, d in entries], [0] * (len(entries) - 1) + [1])
        self.assertIn("MD_Dwell_States_ENABLED", text)
        gnc = strip_comments(read(APPS / "gnc_app" / "fsw" / "src" / "gnc_app.h"))
        body = gnc[gnc.rindex("typedef struct", 0, gnc.index("} GNC_APP_Data_t;")):gnc.index("} GNC_APP_Data_t;")]
        inp = gnc[gnc.rindex("typedef struct", 0, gnc.index("} GNC_APP_Input_t;")):gnc.index("} GNC_APP_Input_t;")]
        sizes = {"bool": "?", "float": "f", "uint32": "I", "GNC_Phase_t": "I"}
        for name, fmt in db.MD_GNC_DWELL:
            with self.subTest(name):
                field, src = (name.split(".")[1], inp) if name.startswith("LatestIn.") else (name, body)
                m = re.search(r"\b(\w+)\s+" + field + r"\s*;", src)
                self.assertIsNotNone(m, field)
                self.assertEqual(sizes[m.group(1)], fmt)

    # Verifies: FSW-FDP-007, FSW-FDP-008
    def test_monitor_aps_restored_by_rearm(self):
        """RTS 4 sets every AP ACTIVE, then each monitor-only AP back to PASSIVE."""
        d = defines(TABLES / "dock_fdir.h")
        self.assertEqual({d["DOCK_AP_TABLE_CHECKSUM"]}, db.FDIR_MONITOR_APS)
        text = strip_comments(read(TABLES / f"sc_rts{db.RTS_FDIR_REARM:03d}.c"))
        self.assertIn("Payload.APNumber   = DOCK_AP_TABLE_CHECKSUM", text)
        self.assertIn("Payload.NewAPState = LC_APSTATE_PASSIVE", text)


# Verifies: IF-004 (parity: packet layouts)
class PacketLayouts(unittest.TestCase):

    # Verifies: FSW-GEN-002
    def test_size_asserts(self):
        """Totals against the CompileTimeAsserts in the mission headers."""
        cases = [(GNC_INC / "gnc_app_msg.h", "GNC_APP_HkTlm_t", db.GNC_HK),
                 (GNC_INC / "gnc_app_msg.h", "GNC_APP_StateTlm_t", db.GNC_STATE),
                 (NAV_INC / "nav_msg.h", "NAV_HkTlm_t", db.NAV_HK),
                 (NAV_INC / "nav_msg.h", "NAV_SolutionMsg_t", db.NAV_SOLUTION),
                 (RPOD_INC / "rpod_summary_tlm.h", "RPOD_SummaryTlm_t", db.RPOD_SUMMARY)]
        for path, ctype, pkt in cases:
            with self.subTest(ctype):
                self.assertEqual(compile_time_asserts(path)[("sizeof", ctype)], pkt.size)

    def test_field_layouts(self):
        """Field by field: the struct format the ground decodes with against the
        members of the C struct."""
        n_thr = defines(SIM_IO_INC / "simlink_icd.h")["SIMLINK_NUM_THRUSTERS"]
        self.assertEqual(n_thr, db.N_THRUSTERS)
        cases = [(GNC_INC / "gnc_app_msg.h", "GNC_APP_HkTlm_t", db.GNC_HK, {}),
                 (GNC_INC / "gnc_app_msg.h", "GNC_APP_StateTlm_t", db.GNC_STATE, {}),
                 (NAV_INC / "nav_msg.h", "NAV_HkTlm_t", db.NAV_HK, {}),
                 (NAV_INC / "nav_msg.h", "NAV_SolutionMsg_t", db.NAV_SOLUTION, {})]
        for path, ctype, pkt, consts in cases:
            with self.subTest(ctype):
                fmt = struct_format(path, ctype, consts)
                self.assertTrue(same_layout(fmt, pkt.struct.format), f"{ctype}: C {fmt} vs ground {pkt.struct.format}")

    # Verifies: FSW-SVC-006
    def test_mission_hk_layouts(self):
        cases = [(SIM_IO_INC / "sim_io_msg.h", "SIM_IO_HkTlm_t", db.SIM_IO_HK),
                 (RCS_INC / "rcs_msg.h", "RCS_HkTlm_t", db.RCS_HK),
                 (RPOD_INC / "rpod_summary_tlm.h", "RPOD_SummaryTlm_t", db.RPOD_SUMMARY)]
        for path, ctype, pkt in cases:
            with self.subTest(ctype):
                fmt = struct_format(path, ctype)
                if pkt is db.RPOD_SUMMARY:  # the ground takes the AP results as bytes
                    fmt = fmt.replace("4B", "4s", 1)
                self.assertTrue(same_layout(fmt, pkt.struct.format), f"{ctype}: C {fmt} vs ground {pkt.struct.format}")

    @needs(APPS / "sc" / "fsw", APPS / "hs" / "fsw", APPS / "ds" / "fsw", APPS / "to_lab" / "fsw",
           APPS / "lc" / "fsw", FSW / "cfe" / "modules")
    def test_nasa_hk_layouts(self):
        """SC, HS, DS, TO_LAB and LC housekeeping payloads with this mission's sizing."""
        sc_cfg = defines(APPS / "sc" / "fsw" / "inc" / "sc_interface_cfg.h")
        hs_cfg = defines(APPS / "hs" / "fsw" / "inc" / "hs_interface_cfg.h")
        hs_msg = defines(APPS / "hs" / "config" / "default_hs_msg.h")
        api = defines(FSW / "cfe" / "modules" / "core_api" / "fsw" / "inc" / "cfe_core_api_interface_cfg.h")
        self.assertEqual(sc_cfg["DEFAULT_SC_INTERFACE_NUMBER_OF_RTS"], db.SC_NUMBER_OF_RTS)
        self.assertEqual(hs_cfg["DEFAULT_HS_MAX_EXEC_CNT_SLOTS"], db.HS_MAX_EXEC_CNT_SLOTS)
        sc_types = {t: "uint8" for t in ("SC_AtsId_Enum_t", "SC_Status_Enum_t", "SC_AtsCont_Enum_t")}
        sc_types.update({t: "uint16" for t in ("SC_RtsNum_t", "SC_AtsNum_t", "SC_CommandNum_t", "SC_EntryOffset_t")})
        cases = [
            (APPS / "sc" / "config" / "default_sc_msgdefs.h", "SC_HkTlm_Payload_t", db.SC_HK,
             {"SC_NUMBER_OF_RTS": sc_cfg["DEFAULT_SC_INTERFACE_NUMBER_OF_RTS"],
              "SC_NUMBER_OF_ATS": sc_cfg["DEFAULT_SC_INTERFACE_NUMBER_OF_ATS"]}, sc_types),
            (APPS / "hs" / "config" / "default_hs_msgstruct.h", "HS_HkTlm_Payload_t", db.HS_HK,
             {"HS_MAX_MONITORED_APPS": hs_cfg["DEFAULT_HS_MAX_MONITORED_APPS"],
              "HS_BITS_PER_APPMON_ENABLE": hs_msg["HS_BITS_PER_APPMON_ENABLE"],
              "HS_MAX_EXEC_CNT_SLOTS": hs_cfg["DEFAULT_HS_MAX_EXEC_CNT_SLOTS"]}, {}),
            (APPS / "ds" / "config" / "default_ds_msgdefs.h", "DS_HkTlm_Payload_t", db.DS_HK,
             {"CFE_MISSION_MAX_PATH_LEN": api["DEFAULT_CFE_MISSION_CORE_API_MAX_PATH_LEN"]}, {}),
            (APPS / "to_lab" / "config" / "default_to_lab_msgdefs.h", "TO_LAB_HkTlm_Payload_t", db.TO_LAB_HK, {}, {}),
            (APPS / "lc" / "config" / "default_lc_msgstruct.h", "LC_HkTlm_Payload_t", db.LC_HK,
             {"LC_HKWR_NUM_BYTES": db.LC_WP_RESULT_BYTES, "LC_HKAR_NUM_BYTES": db.LC_AP_RESULT_BYTES}, {}),
        ]
        for path, ctype, pkt, consts, types in cases:
            with self.subTest(ctype):
                fmt = struct_format(path, ctype, consts, types)
                if pkt is db.LC_HK:     # the ground takes the result arrays as bytes
                    fmt = fmt.replace(f"{db.LC_WP_RESULT_BYTES}B", f"{db.LC_WP_RESULT_BYTES}s", 1)
                    fmt = fmt.replace(f"{db.LC_AP_RESULT_BYTES}B", f"{db.LC_AP_RESULT_BYTES}s", 1)
                self.assertTrue(same_layout(fmt, pkt.struct.format), f"{ctype}: C {fmt} vs ground {pkt.struct.format}")

    @needs(FSW / "cfe" / "modules")
    def test_evs_hk_counters(self):
        """The ground reads only EVS HK's first two members."""
        text = strip_comments(read(FSW / "cfe" / "modules" / "evs" / "config" / "default_cfe_evs_msgdefs.h"))
        m = re.search(r"CFE_EVS_HousekeepingTlm_Payload\s*\{\s*uint8\s+(\w+);\s*uint8\s+(\w+);", text)
        self.assertEqual(m.groups(), ("CommandCounter", "CommandErrorCounter"))

    # Verifies: FSW-FDP-010
    def test_hs_monitored_apps(self):
        """AppMonEnables bits the console names: the hs_amt.c entries with an action."""
        text = strip_comments(read(TABLES / "hs_amt.c"))
        entries = re.findall(r'\{\s*"(\w+)"\s*,\s*\d+\s*,\s*\d+\s*,\s*(HS_AMTActType_\w+)\s*\}', text)
        acting = {i: name for i, (name, act) in enumerate(entries) if act != "HS_AMTActType_NOACT"}
        self.assertEqual(acting, db.HS_MONITORED_APPS)

    # Verifies: IF-001
    def test_thruster_cmd_layout(self):
        """SIM_IO_ThrusterCmdMsg_t = Seq, Spare, SIMLINK_ThrusterCmd_t, achieved impulse."""
        n = {"SIMLINK_NUM_THRUSTERS": db.N_THRUSTERS}
        inner = struct_format(SIM_IO_INC / "simlink_icd.h", "SIMLINK_ThrusterCmd_t", n)
        self.assertTrue(same_layout("<II" + inner.lstrip("<") + "3f3f", db.THRUSTER_CMD.struct.format))

    @needs(FSW / "cfe" / "modules")
    def test_evs_long_event(self):
        d = defines(FSW / "cfe" / "modules" / "core_api" / "fsw" / "inc" / "cfe_core_api_interface_cfg.h")
        evs = defines(FSW / "cfe" / "modules" / "evs" / "fsw" / "inc" / "cfe_evs_interface_cfg.h")
        api_len = d.get("DEFAULT_CFE_MISSION_CORE_API_MAX_API_LEN")
        msg_len = evs.get("DEFAULT_CFE_MISSION_EVS_MAX_MESSAGE_LENGTH")
        self.assertEqual(db.EVS_LONG.struct.format, f"<{api_len}sHHII{msg_len}s")



def table_values(path):
    """{'.Field': text} for every designated initializer in a C table."""
    out = {}
    for m in re.finditer(r"\.(\w+)\s*=\s*(\{[^}]*\}|[^,\n]+)", strip_comments(read(path))):
        out.setdefault(m.group(1), m.group(2).strip())
    return out


def c_number(text):
    return float(text.rstrip("fFuUlL"))


def c_numbers(text):
    return [c_number(x) for x in text.strip("{} ").split(",") if x.strip()]


# Verifies: IF-004 (parity: limits and table values)
class Limits(unittest.TestCase):
    """mission_db.LIMITS against the tables and headers the FSW flies with."""

    def test_gnc_parameter_table(self):
        t = table_values(APPS / "gnc_app" / "fsw" / "tables" / "gnc_param_tbl.c")
        n = int(c_number(t["ProfileCount"]))
        L = db.LIMITS
        self.assertEqual(c_numbers(t["ProfileRange_m"])[:n], L["envelope_range_m"])
        self.assertEqual(c_numbers(t["ProfileMaxClose_ms"])[:n], L["envelope_max_close_ms"])
        for field, key in (("ProfileGuideFrac", "envelope_guide_frac"), ("ConeHalfAngle_deg", "cone_half_angle_deg"),
                           ("MinAllowedLateral_m", "cone_min_lateral_m"), ("CorridorCheckRange_m", "corridor_check_range_m"),
                           ("AttRevertThreshold_deg", "att_revert_deg"), ("AttLossThreshold_deg", "att_loss_deg"),
                           ("AttLossRate_rads", "att_loss_rate_rads"), ("GoMaxRate_rads", "go_max_rate_rads"), ("PassiveSafeRange_m", "passive_safe_range_m"),
                           ("LatEntryThreshold_m", "lat_entry_m")):
            with self.subTest(field):
                self.assertEqual(c_number(t[field]), L[key])

    def test_rcs_table(self):
        t = table_values(APPS / "rcs" / "fsw" / "tables" / "rcs_thr_tbl.c")
        self.assertEqual(c_number(t["PropWindowLimit_kg"]), db.LIMITS["prop_window_limit_kg"])
        self.assertEqual(defines(RCS_INC / "rcs_tbl.h")["RCS_PROP_WINDOW_CYCLES"], db.LIMITS["prop_window_cycles"])

    def test_nav_table(self):
        t = table_values(APPS / "nav" / "fsw" / "tables" / "nav_cfg_tbl.c")
        for field, key in (("GateSigma", "nav_gate_sigma"), ("MaxPosSigma_m", "nav_max_pos_sigma_m"),
                           ("MaxVelSigma_ms", "nav_max_vel_sigma_ms"), ("MaxAttSigma_rad", "nav_max_att_sigma_rad"),
                           ("PreciseFixMaxAge_s", "nav_fix_max_age_s")):
            with self.subTest(field):
                self.assertEqual(c_number(t[field]), db.LIMITS[key])

    def test_lc_watchpoints(self):
        """Thresholds of the watchpoints, keyed by the packet field they read."""
        text = strip_comments(read(TABLES / "lc_def_wdt.c"))
        wps = {m.group(1): m.group(2) for m in re.finditer(
            r"offsetof\(\w+,\s*(\w+)\)[^}]*?\.ComparisonValue\.\w+\s*=\s*(\w+)", text)}
        self.assertEqual(int(wps["TlmStaleSec"]), db.LIMITS["stale_abort_s"])
        self.assertEqual(int(wps["UnderDeliveryStreak"]), db.LIMITS["under_delivery_cycles"])
        self.assertEqual(int(wps["OverspeedStreak"]), db.LIMITS["overspeed_cycles"])
        self.assertEqual(int(wps["CorridorStreak"]), db.LIMITS["corridor_cycles"])
        self.assertEqual([int(v) for v in re.findall(r"NavLostStreak\)[^}]*?Unsigned16\s*=\s*(\d+)", text)],
                         [db.LIMITS["nav_lost_cycles"], db.LIMITS["nav_lost_hold_cycles"]])
        self.assertEqual(int(wps["AttLossStreak"]), db.LIMITS["att_loss_cycles"])

    def test_envelope_function(self):
        """envelope_limit() interpolates as GNC_APP_ProfileLimit does."""
        self.assertEqual(db.envelope_limit(-1.0), 0.15)
        self.assertEqual(db.envelope_limit(5.0), 0.15)
        self.assertAlmostEqual(db.envelope_limit(15.0), 0.255)
        self.assertEqual(db.envelope_limit(20.0), 0.36)
        self.assertEqual(db.envelope_limit(5000.0), 0.36)
        self.assertEqual(db.cone_allowed_lateral(0.1), 0.15)
        self.assertAlmostEqual(db.cone_allowed_lateral(10.0), 10.0 * 0.2679491924, places=6)


class Link(unittest.TestCase):
    @needs(APPS / "to_lab" / "fsw")
    def test_to_lab_port(self):
        d = defines(APPS / "to_lab" / "fsw" / "inc" / "to_lab_interface_cfg.h")
        self.assertEqual(d["DEFAULT_TO_LAB_MISSION_TLM_PORT"], db.TO_LAB_TLM_PORT)

    @needs(APPS / "ci_lab" / "fsw")
    def test_ci_lab_port(self):
        d = defines(APPS / "ci_lab" / "fsw" / "inc" / "ci_lab_interface_cfg.h")
        self.assertEqual(d["DEFAULT_CI_LAB_MISSION_BASE_UDP_PORT"], db.CI_LAB_PORT)


def enum_values(path):
    """{NAME: int} for every 'NAME = <integer>' enumerator in a C header."""
    return {m.group(1): int(m.group(2), 0)
            for m in re.finditer(r"\b(\w+)\s*=\s*(0x[0-9A-Fa-f]+|\d+)\s*[,}]", strip_comments(read(path)))}


# Verifies: IF-004 (parity: onboard-service commands and telemetry)
@needs(APPS / "mm" / "fsw", APPS / "fm" / "fsw", APPS / "cf" / "fsw", APPS / "cs" / "fsw", APPS / "ds" / "fsw",
       FSW / "cfe" / "modules", FSW / "osal" / "src")
class OnboardServices(unittest.TestCase):
    """The MM, FM, CF, CS, DS and TBL entries the ground tools use
    (tools/mm.py, fm.py, cfdp_get.py, table_integrity_check.py)."""

    def test_topics(self):
        cases = [
            (APPS / "mm" / "fsw" / "inc" / "mm_topicids.h", {"DEFAULT_MM_MISSION_CMD_TOPICID": db.MM_CMD_MID,
                                                            "DEFAULT_MM_MISSION_HK_TLM_TOPICID": db.MM_HK_TLM_MID}),
            (APPS / "fm" / "fsw" / "inc" / "fm_topicids.h", {
                "DEFAULT_FM_MISSION_CMD_TOPICID": db.FM_CMD_MID, "DEFAULT_FM_MISSION_HK_TLM_TOPICID": db.FM_HK_TLM_MID,
                "DEFAULT_FM_MISSION_FILE_INFO_TLM_TOPICID": db.FM_FILE_INFO_TLM_MID,
                "DEFAULT_FM_MISSION_DIR_LIST_TLM_TOPICID": db.FM_DIR_LIST_TLM_MID}),
            (APPS / "cf" / "fsw" / "inc" / "cf_topicids.h", {
                "DEFAULT_CFE_MISSION_CF_CMD_TOPICID": db.CF_CMD_MID,
                "DEFAULT_CFE_MISSION_CF_HK_TLM_TOPICID": db.CF_HK_TLM_MID,
                "DEFAULT_CFE_MISSION_CF_EOT_TLM_TOPICID": db.CF_EOT_TLM_MID,
                "DEFAULT_CFE_MISSION_CF_CH0_TX_TOPICID": db.CF_CH0_TX_MID}),
            (APPS / "cs" / "fsw" / "inc" / "cs_topicids.h", {"DEFAULT_CFE_MISSION_CS_CMD_TOPICID": db.CS_CMD_MID,
                                                            "DEFAULT_CFE_MISSION_CS_HK_TLM_TOPICID": db.CS_HK_TLM_MID}),
            (APPS / "ds" / "fsw" / "inc" / "ds_topicids.h", {"DEFAULT_CFE_MISSION_DS_CMD_TOPICID": db.DS_CMD_MID}),
            (FSW / "cfe" / "modules" / "tbl" / "fsw" / "inc" / "cfe_tbl_topicids.h", {
                "DEFAULT_CFE_MISSION_TBL_CMD_TOPICID": db.CFE_TBL_CMD_MID,
                "DEFAULT_CFE_MISSION_TBL_REG_TLM_TOPICID": db.CFE_TBL_REG_TLM_MID}),
        ]
        for path, expected in cases:
            d = defines(path)
            for name, mid in expected.items():
                with self.subTest(name):
                    self.assertEqual(d[name], mid & 0xFF)
                    self.assertEqual(mid & 0xFF00, 0x1800 if "CMD" in name else 0x0800)

    def test_function_codes(self):
        mm = enum_values(APPS / "mm" / "config" / "default_mm_fcncode_values.h")
        fm = enum_values(APPS / "fm" / "config" / "default_fm_fcncode_values.h")
        cf = enum_values(APPS / "cf" / "config" / "default_cf_fcncode_values.h")
        cs = enum_values(APPS / "cs" / "config" / "default_cs_fcncode_values.h")
        ds = enum_values(APPS / "ds" / "config" / "default_ds_fcncode_values.h")
        tbl = enum_values(FSW / "cfe" / "modules" / "tbl" / "config" / "default_cfe_tbl_fcncode_values.h")
        cases = {
            "MM_FunctionCode_PEEK": (mm, db.MM_PEEK_CC), "MM_FunctionCode_POKE": (mm, db.MM_POKE_CC),
            "MM_FunctionCode_DUMP_IN_EVENT": (mm, db.MM_DUMP_IN_EVENT_CC),
            "MM_FunctionCode_LOOKUP_SYM": (mm, db.MM_LOOKUP_SYM_CC),
            "FM_FunctionCode_GET_FILE_INFO": (fm, db.FM_GET_FILE_INFO_CC),
            "FM_FunctionCode_GET_DIR_LIST_PKT": (fm, db.FM_GET_DIR_LIST_PKT_CC),
            "CF_FunctionCode_TX_FILE": (cf, db.CF_TX_FILE_CC), "CF_FunctionCode_PLAYBACK_DIR": (cf, db.CF_PLAYBACK_DIR_CC),
            "CS_FunctionCode_REPORT_BASELINE_TABLE": (cs, db.CS_REPORT_BASELINE_TABLE_CC),
            "DS_FunctionCode_CLOSE_ALL": (ds, db.DS_CLOSE_ALL_CC),
            "CFE_TBL_FunctionCode_SEND_REGISTRY": (tbl, db.CFE_TBL_SEND_REGISTRY_CC),
        }
        for name, (table, cc) in cases.items():
            with self.subTest(name):
                self.assertEqual(table[name], cc)

    def test_enums(self):
        mm = enum_values(APPS / "mm" / "config" / "default_mm_extern_typedefs.h")
        self.assertEqual(mm["MM_MemType_RAM"], db.MM_MEM_RAM)
        fm = enum_values(APPS / "fm" / "config" / "default_fm_extern_typedefs.h")
        self.assertEqual({fm[k]: k for k in fm if k.startswith("FM_FileNameStates_")},
                         {0: "FM_FileNameStates_INVALID", 1: "FM_FileNameStates_NOT_IN_USE",
                          2: "FM_FileNameStates_FILE_OPEN", 3: "FM_FileNameStates_FILE_CLOSED",
                          4: "FM_FileNameStates_DIRECTORY"})
        self.assertEqual(sorted(db.FM_FILE_STATUS), [0, 1, 2, 3, 4])
        es_h = FSW / "cfe" / "modules" / "core_api" / "fsw" / "inc" / "cfe_es_api_typedefs.h"
        es = enum_values(es_h)
        self.assertEqual((es["CFE_ES_CrcType_NONE"], es["CFE_ES_CrcType_16_ARC"]),
                         (db.CFE_ES_CRC_NONE, db.CFE_ES_CRC_16_ARC))
        self.assertRegex(strip_comments(read(es_h)), r"CFE_ES_CrcType_CRC_16\s*=\s*CFE_ES_CrcType_16_ARC\b")
        osal = enum_values(FSW / "osal" / "src" / "os" / "inc" / "osapi-file.h")
        self.assertEqual([osal[f"OS_FILESTAT_MODE_{k}"] for k in ("EXEC", "WRITE", "READ", "DIR")],
                         [db.OS_FILESTAT_MODE_EXEC, db.OS_FILESTAT_MODE_WRITE, db.OS_FILESTAT_MODE_READ,
                          db.OS_FILESTAT_MODE_DIR])
        cf = enum_values(APPS / "cf" / "config" / "default_cf_extern_typedefs.h")
        self.assertEqual((cf["CF_CFDP_CLASS_1"], cf["CF_CFDP_CLASS_2"]), (db.CF_CLASS_1, db.CF_CLASS_2))

    def test_sizes(self):
        api = defines(FSW / "cfe" / "modules" / "core_api" / "fsw" / "inc" / "cfe_core_api_interface_cfg.h")
        self.assertEqual(api["DEFAULT_CFE_MISSION_CORE_API_MAX_PATH_LEN"], db.PATH_LEN)
        self.assertEqual(db.MM_SYM_LEN, db.PATH_LEN)
        fm_cfg = defines(APPS / "fm" / "fsw" / "inc" / "fm_interface_cfg.h")
        self.assertEqual(fm_cfg["DEFAULT_FM_INTERFACE_DIR_LIST_PKT_ENTRIES"], db.FM_DIR_LIST_PKT_ENTRIES)
        evs = defines(FSW / "cfe" / "modules" / "evs" / "fsw" / "inc" / "cfe_evs_interface_cfg.h")
        self.assertEqual((evs["DEFAULT_CFE_MISSION_EVS_MAX_MESSAGE_LENGTH"] - (13 + 33)) // 5, db.MM_MAX_DUMP_IN_EVENT)
        tbl = defines(FSW / "cfe" / "modules" / "tbl" / "fsw" / "inc" / "cfe_tbl_interface_cfg.h")
        self.assertEqual(tbl["DEFAULT_CFE_MISSION_TBL_MAX_FULL_NAME_LEN"], db.TBL_NAME_LEN)

    def test_layouts(self):
        path_len = {"CFE_MISSION_MAX_PATH_LEN": db.PATH_LEN}
        fm_msg = APPS / "fm" / "config" / "default_fm_msgdefs.h"
        cases = [
            (fm_msg, "FM_DirListEntry_t", db.FM_DIR_ENTRY.format),
            (fm_msg, "FM_FileInfoPkt_Payload_t", db.FM_FILE_INFO.format.replace("2x", "2B")),
        ]
        for path, ctype, ours in cases:
            with self.subTest(ctype):
                fmt = struct_format(path, ctype, path_len)
                self.assertTrue(same_layout(fmt, ours), f"{ctype}: C {fmt} vs ground {ours}")
        # command payloads: the C size against what the builders produce
        sizes = [
            (fm_msg, "FM_GetDirListPktCmd_Payload_t", db.fm_dir_list_payload("/cf"), {}),
            (fm_msg, "FM_GetFileInfoCmd_Payload_t", db.fm_file_info_payload("/cf/x"), {}),
            (APPS / "cf" / "config" / "default_cf_msgdefs.h", "CF_TxFile_Payload_t", db.cf_tx_payload("/a", "b"),
             {"CF_EntityId_t": "uint32"}),
        ]
        for path, ctype, built, types in sizes:
            with self.subTest(ctype):
                fmt = struct_format(path, ctype, {**path_len, "CF_FILENAME_MAX_LEN": db.PATH_LEN}, types)
                self.assertEqual(struct.calcsize(fmt), len(built), f"{ctype}: C {fmt}")
        # MM_SymAddr_t {uint64 Offset; char SymName[64]}: peek = DataSize + MemType + SymAddr
        self.assertEqual(len(db.mm_peek_payload(8, "X")), 4 + 4 + 8 + db.MM_SYM_LEN)
        self.assertEqual(len(db.mm_poke_payload(8, 1, "X")), 4 + 4 + 4 + 4 + 8 + db.MM_SYM_LEN)
        self.assertEqual(len(db.mm_dump_in_event_payload(4, "X")), 4 + 1 + 3 + 8 + db.MM_SYM_LEN)
        self.assertEqual(len(db.mm_lookup_payload("X")), db.MM_SYM_LEN)

    def test_cs_hk_layout(self):
        fmt = struct_format(APPS / "cs" / "config" / "default_cs_msgdefs.h", "CS_HkPacket_Payload_t", {},
                            {"CFE_ES_MemAddress_t": "uint64"})
        self.assertTrue(same_layout(fmt, db.CS_HK.struct.format), f"C {fmt} vs ground {db.CS_HK.struct.format}")
        # 12 uint8 then Eeprom, Memory, App miscompare counters before TablesCSErrCounter
        self.assertEqual(db.TLM_HDR_LEN + struct.calcsize("<12B3H"), db.CS_HK_OFF_TABLES_ERR)
        cs = enum_values(APPS / "cs" / "config" / "default_cs_extern_typedefs.h")
        self.assertEqual({v: k.split("_")[-1] for k, v in cs.items() if k.startswith("CS_ChecksumState_")},
                         db.CS_STATES)

    def test_cf_entities(self):
        text = strip_comments(read(APPS / "cf" / "fsw" / "tables" / "cf_def_config.c"))
        nums = [int(n) for n in re.findall(r"^\s*(\d+),", text, re.M)]
        self.assertEqual(nums[2], db.CF_LOCAL_EID)                 # ticks/s, CRC bytes/wakeup, local entity id
        self.assertIn(f"{db.CF_GROUND_EID},", text.replace(" ", ""))


if __name__ == "__main__":
    unittest.main()
