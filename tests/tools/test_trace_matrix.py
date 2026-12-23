# SPDX-License-Identifier: Apache-2.0
"""tools/trace_matrix.py: requirements, evidence tags and the matrix."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import trace_matrix as tm  # noqa: E402

V = "Verifi" + "es:"        # built, so the matrix scanner does not take these fixtures for evidence

REQS = """# Requirements

## Mission

| ID | Requirement | Source | Method |
|---|---|---|---|
| MSN-001 | Dock. | Goal | T |
| MSN-002 | Close slowly. | IDSS | A |

## Flight software: GNC

| ID | Requirement | Source | Method |
|---|---|---|---|
| FSW-GNC-001 | Steer. | Design | T |
| FSW-GNC-002 | Look. | Design | I |
"""


class Requirements(unittest.TestCase):

    def test_parses_ids_methods_and_areas(self):
        r = tm.requirements(REQS)
        self.assertEqual([x[0] for x in r], ["MSN-001", "MSN-002", "FSW-GNC-001", "FSW-GNC-002"])
        self.assertEqual([x[2] for x in r], ["T", "A", "T", "I"])
        self.assertEqual(r[0][3], "Mission")
        self.assertEqual(r[2][3], "Flight software: GNC")
        self.assertEqual(r[1][1], "Close slowly.")

    def test_real_requirements_unique_and_well_formed(self):
        r = tm.requirements()
        ids = [x[0] for x in r]
        self.assertGreater(len(ids), 50)
        self.assertEqual(len(ids), len(set(ids)))
        self.assertTrue(all(x[2] in tm.METHODS for x in r))


class Tags(unittest.TestCase):

    def test_tag_lists(self):
        m = tm.TAG.search("    # " + V + " FSW-GNC-001, MSN-002 (step 3)")
        self.assertEqual(m.group(1), "FSW-GNC-001, MSN-002")
        self.assertIsNone(tm.TAG.search("# " + V + " GNC-001"))

    def test_owner_python_def_below(self):
        lines = ["    # " + V + " MSN-001", "    def test_docks(self):", "        pass"]
        self.assertEqual(tm.owner("tests/ground/x.py", lines, 0), "test_docks")

    def test_owner_on_def_line(self):
        lines = ["def compare(a):  # " + V + " MSN-001", "    return a"]
        self.assertEqual(tm.owner("tools/x.py", lines, 0), "compare")

    def test_owner_parenthesised_label(self):
        lines = ["    # " + V + " SAF-001 (step 5: ABORT)", "    send()"]
        self.assertEqual(tm.owner("tools/x.py", lines, 0), "step 5: ABORT")

    def test_owner_c_test(self):
        lines = ["/* " + V + " FSW-RCS-001 */", "void Test_RCS_Mix(void)", "{"]
        self.assertEqual(tm.owner("fsw/apps/rcs/unit-test/rcs_tests.c", lines, 0), "Test_RCS_Mix")

    def test_owner_markdown_heading(self):
        lines = ["## Inspection: no sockets", "", "<!-- " + V + " FSW-SIO-001 -->"]
        self.assertEqual(tm.owner("docs/VV_REPORT.md", lines, 2), "Inspection: no sockets")

    def test_owner_ci_step(self):
        lines = ["      # " + V + " FSW-GEN-001", "      - name: Build", "        run: make"]
        self.assertEqual(tm.owner(".github/workflows/ci.yml", lines, 0), "CI: Build")

    def test_kind(self):
        self.assertEqual(tm.kind("fsw/apps/nav/unit-test/nav_tests.c"), "FSW unit test")
        self.assertEqual(tm.kind("tests/ground/test_x.py"), "ground test")
        self.assertEqual(tm.kind(".github/workflows/ci.yml"), "CI")
        self.assertEqual(tm.kind("docs/VV_REPORT.md"), "document")
        self.assertEqual(tm.kind("tools/mc_verify.py"), "tool")


class Render(unittest.TestCase):

    def test_counts_gaps_and_links(self):
        reqs = tm.requirements(REQS)
        ev = {"MSN-001": [("tool", "tools/mc_verify.py", "flag_checks")],
              "FSW-GNC-001": [("FSW unit test", "fsw/apps/gnc_app/unit-test/t.c", "Test_A")]}
        text = tm.render(reqs, ev)
        self.assertIn("**2 of 4 requirements have verification evidence.**", text)
        self.assertIn("- **MSN-002** (Analysis)", text)
        self.assertIn("- **FSW-GNC-002** (Inspection)", text)
        self.assertIn("[mc_verify.py](../tools/mc_verify.py) `flag_checks`", text)
        self.assertIn("| FSW-GNC-002 | Inspection | **none** |", text)

    def test_no_gap_section_when_complete(self):
        reqs = tm.requirements(REQS)
        ev = {r[0]: [("tool", "tools/x.py", "f")] for r in reqs}
        self.assertNotIn("Not yet verified", tm.render(reqs, ev))

    def test_repository_tags_name_known_requirements(self):
        _, unknown = tm.collect()
        self.assertEqual(unknown, [])


if __name__ == "__main__":
    unittest.main()
