# SPDX-License-Identifier: Apache-2.0
"""Command verification from HK counters, against a fake clock."""

import sys
import unittest

from support import GROUND

sys.path.insert(0, str(GROUND))
import cmd_verify as cv  # noqa: E402


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


# Verifies: GND-002 (command verification)
class Verify(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.updates = []
        self.v = cv.CommandVerifier(on_change=self.updates.append, clock=self.clock)

    def status(self, i):
        return next(e["status"] for e in self.v.history() if e["id"] == i)

    def test_accepted(self):
        self.v.counters("GNC_APP", 4, 0)
        i = self.v.sent("GNC_GO", "GNC_APP", "OK")
        self.assertEqual(self.status(i), "SENT")
        self.v.counters("GNC_APP", 4, 0)          # HK generated before it arrived
        self.assertEqual(self.status(i), "SENT")
        self.v.counters("GNC_APP", 5, 0)
        self.assertEqual(self.status(i), "ACCEPTED")

    def test_rejected(self):
        self.v.counters("GNC_APP", 4, 1)
        i = self.v.sent("GNC_HOLD", "GNC_APP", "OK")
        self.v.counters("GNC_APP", 4, 2)
        self.assertEqual(self.status(i), "REJECTED")

    def test_no_response_after_three_hk(self):
        self.v.counters("NAV", 0, 0)
        i = self.v.sent("NAV_RESET_FILTER", "NAV", "OK")
        for _ in range(cv.NO_RESPONSE_HK - 1):
            self.v.counters("NAV", 0, 0)
        self.assertEqual(self.status(i), "SENT")
        self.v.counters("NAV", 0, 0)
        self.assertEqual(self.status(i), "NO RESPONSE")

    def test_no_tlm(self):
        self.v.counters("SC", 1, 0)
        i = self.v.sent("SC_START_RTS_FDIR_REARM", "SC", "OK")
        self.clock.t = cv.NO_TLM_S + 1
        self.v.tick()
        self.assertEqual(self.status(i), "NO TLM")

    def test_unverified_without_a_baseline(self):
        i = self.v.sent("TO_ENABLE_OUTPUT", "TO_LAB", "OK")
        self.v.counters("TO_LAB", 1, 0)
        self.assertEqual(self.status(i), "UNVERIFIED")

    def test_not_sent(self):
        i = self.v.sent("GNC_GO", "GNC_APP", "ERROR: network unreachable")
        self.assertEqual(self.status(i), "NOT SENT")

    def test_8_bit_wrap(self):
        self.v.counters("CFE_EVS", 255, 0)
        i = self.v.sent("EVS_GNC_DEBUG_ON", "CFE_EVS", "OK")
        self.v.counters("CFE_EVS", 0, 0)
        self.assertEqual(self.status(i), "ACCEPTED")

    def test_reset_counters(self):
        self.v.counters("GNC_APP", 12, 3)
        i = self.v.sent("GNC_RESET_COUNTERS", "GNC_APP", "OK")
        j = self.v.sent("GNC_NOOP", "GNC_APP", "OK")
        self.v.counters("GNC_APP", 1, 0)          # reset, then the no-op counted
        self.assertEqual((self.status(i), self.status(j)), ("ACCEPTED", "ACCEPTED"))

    def test_fifo_across_one_hk(self):
        self.v.counters("GNC_APP", 0, 0)
        a = self.v.sent("GNC_NOOP", "GNC_APP", "OK")
        b = self.v.sent("GNC_HOLD", "GNC_APP", "OK")
        c = self.v.sent("GNC_GO", "GNC_APP", "OK")
        self.v.counters("GNC_APP", 2, 0)
        self.assertEqual([self.status(x) for x in (a, b, c)], ["ACCEPTED", "ACCEPTED", "SENT"])

    def test_targets_independent(self):
        self.v.counters("GNC_APP", 0, 0)
        self.v.counters("SC", 0, 0)
        i = self.v.sent("SC_START_RTS_FDIR_REARM", "SC", "OK")
        self.v.counters("GNC_APP", 5, 0)
        self.assertEqual(self.status(i), "SENT")

    def test_history_is_bounded_and_published(self):
        for _ in range(cv.HISTORY + 5):
            self.v.sent("GNC_NOOP", "GNC_APP", "OK")
        self.assertEqual(len(self.v.history()), cv.HISTORY)
        self.assertEqual(len(self.updates[-1]), cv.HISTORY)
        self.assertNotIn("_t", self.updates[-1][0])


if __name__ == "__main__":
    unittest.main()
