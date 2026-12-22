# SPDX-License-Identifier: Apache-2.0
"""
Command verification from housekeeping counters.

CI_LAB gives no acknowledgement: a command sent over UDP either reaches its
app or vanishes. The proof it arrived is the app's own housekeeping: its
command counter rises when it executes a command, its error counter when it
refuses one. Each command the console sends is tracked through

    SENT -> ACCEPTED       command counter rose
         -> REJECTED       error counter rose
         -> NO RESPONSE    neither moved over NO_RESPONSE_HK packets of that app's HK
         -> NO TLM         no HK from that app at all within NO_TLM_S
         -> UNVERIFIED     no HK seen before sending, so nothing to compare against
    NOT SENT               the UDP send itself failed

Counter changes go to pending commands for that app oldest first. A
command the app counts that did not come from this console (an RTS from
SC, gnc_cmd.py from a terminal) will be credited to the oldest pending
one: verification says "the app executed a command", the best a counter
can say. RESET_COUNTERS zeroes the counters instead of bumping one, so a
drop to zero verifies a pending reset.

Standard library only; driven by console_server.py.
"""

import threading
import time

NO_RESPONSE_HK = 3      # HK packets from the target with no counter change
NO_TLM_S = 30.0         # wall seconds with no HK from the target at all
HISTORY = 30            # entries kept for the page

# Apps whose HK carries command counters the console decodes, with the
# counters' width in bits (the 8-bit ones wrap)
COUNTERS = {
    "GNC_APP": 32,
    "NAV": 32,
    "SC": 8,
    "CFE_EVS": 8,
    "TO_LAB": 8,
}

FINAL = ("ACCEPTED", "REJECTED", "NO RESPONSE", "NO TLM", "UNVERIFIED", "NOT SENT")


class CommandVerifier:
    def __init__(self, on_change=None, clock=time.monotonic):
        self._lock = threading.Lock()
        self._on_change = on_change or (lambda history: None)
        self._clock = clock
        self._next_id = 1
        self._history = []          # newest last
        self._pending = []          # entries awaiting a counter change, oldest first
        self._last = {}             # target -> (cmd, err) from its latest HK

    def history(self) -> list:
        with self._lock:
            return [self._public(e) for e in self._history]

    @staticmethod
    def _public(e):
        return {k: v for k, v in e.items() if not k.startswith("_")}

    def _changed(self):
        self._on_change([self._public(e) for e in self._history])

    def sent(self, mnemonic: str, target: str, status: str) -> int:
        """Record a command the console just sent; status is send_cmd()'s."""
        with self._lock:
            entry = {"id": self._next_id, "mnemonic": mnemonic, "target": target,
                     "sent": time.strftime("%H:%M:%S"), "status": "SENT", "detail": "",
                     "_t": self._clock(), "_hk": 0, "_base": self._last.get(target),
                     "_reset": mnemonic.endswith("RESET_COUNTERS")}
            self._next_id += 1
            if status != "OK":
                entry["status"], entry["detail"] = "NOT SENT", status
            elif target not in COUNTERS:
                entry["status"], entry["detail"] = "UNVERIFIED", f"{target} has no command counter here"
            else:
                self._pending.append(entry)
            self._history.append(entry)
            del self._history[:-HISTORY]
            self._changed()
            return entry["id"]

    def counters(self, target: str, cmd: int, err: int):
        """An HK packet from target carried these command counters."""
        with self._lock:
            prev = self._last.get(target)
            self._last[target] = (cmd, err)
            pending = [e for e in self._pending if e["target"] == target]
            if not pending:
                return
            if prev is None:
                # The first HK from this app: nothing to compare against
                for e in pending:
                    self._finish(e, "UNVERIFIED", "no counters before it was sent")
                self._changed()
                return

            mod = 1 << COUNTERS[target]
            d_cmd, d_err = (cmd - prev[0]) % mod, (err - prev[1]) % mod
            # Only the 32-bit counters are never expected to wrap: one that
            # went down was zeroed by RESET_COUNTERS (the console's or not)
            reset = COUNTERS[target] == 32 and (cmd < prev[0] or err < prev[1])
            if reset and not any(e["_reset"] for e in pending):
                d_cmd, d_err, reset = cmd, err, False
            for e in pending:
                if e["_reset"] and reset:
                    self._finish(e, "ACCEPTED", "counters zeroed")
                    d_cmd, d_err, reset = cmd, err, False    # whatever counted since
                elif not e["_reset"] and d_cmd > 0:
                    self._finish(e, "ACCEPTED", f"{target} command counter {cmd}")
                    d_cmd -= 1
                elif d_err > 0:
                    self._finish(e, "REJECTED", f"{target} error counter {err}")
                    d_err -= 1
                else:
                    e["_hk"] += 1
                    if e["_hk"] >= NO_RESPONSE_HK:
                        self._finish(e, "NO RESPONSE",
                                     f"{target} counters unchanged over {NO_RESPONSE_HK} HK packets")
            self._changed()

    def tick(self):
        """Time out commands whose target has sent no HK at all."""
        now = self._clock()
        with self._lock:
            changed = False
            for e in list(self._pending):
                if now - e["_t"] >= NO_TLM_S:
                    self._finish(e, "NO TLM", f"no {e['target']} housekeeping in {NO_TLM_S:.0f} s")
                    changed = True
            if changed:
                self._changed()

    def _finish(self, e, status, detail):
        e["status"], e["detail"] = status, detail
        if e in self._pending:
            self._pending.remove(e)
