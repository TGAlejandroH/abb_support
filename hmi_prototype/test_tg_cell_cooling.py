"""TG_Cell camera-cooling placeholders (2026-12-14).

TG_CamCoolOn / TG_CamCoolOff exist so the cell can carry them before the cooling output is
chosen. Until that output exists in the controller's I/O configuration, an ACTIVE reference to
it is an unknown symbol: the whole T_ROB1 program stops linking, MONARC's own production
programs included. These tests pin the placeholder state; change them together with the EIO
signal, never before it.
"""

import os
import re
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import rapid_check  # noqa: E402

TG_CELL = os.path.join(ROOT, "abb", "rapid", "TG_Cell.sys")
COOL_SIGNAL = "doTG_CamCool"


def read_cell():
    with open(TG_CELL, encoding="ascii") as fh:
        return fh.read()


def proc_body(text, name):
    m = re.search(r"^[ \t]*PROC[ \t]+%s[ \t]*\(\)[ \t]*\r?\n(.*?)^[ \t]*ENDPROC" % name, text, re.M | re.S)
    return None if m is None else m.group(1)


def statements(body):
    """The lines of a routine body that are not blank and not comments."""
    return [ln.strip() for ln in body.splitlines() if ln.strip() and not ln.strip().startswith("!")]


class TestCoolingPlaceholders(unittest.TestCase):
    def test_both_routines_exist_and_are_global(self):
        text = read_cell()
        for name in ("TG_CamCoolOn", "TG_CamCoolOff"):
            self.assertIsNotNone(proc_body(text, name), "%s missing from TG_Cell.sys" % name)
            self.assertNotRegex(text, r"(?m)^[ \t]*LOCAL[ \t]+PROC[ \t]+%s\b" % name,
                                "%s must be global: exported .tgs modules call it" % name)

    def test_bodies_are_empty_no_ops(self):
        text = read_cell()
        for name in ("TG_CamCoolOn", "TG_CamCoolOff"):
            self.assertEqual(statements(proc_body(text, name)), [],
                             "%s must stay an empty placeholder until the output exists" % name)

    def test_the_setdo_lines_are_present_but_commented(self):
        text = read_cell()
        self.assertRegex(proc_body(text, "TG_CamCoolOn"), r"!\s*SetDO %s,1;" % COOL_SIGNAL)
        self.assertRegex(proc_body(text, "TG_CamCoolOff"), r"!\s*SetDO %s,0;" % COOL_SIGNAL)

    def test_no_active_reference_to_the_cooling_signal(self):
        """Anywhere in the module, not only in the two routines."""
        live = [ln for ln in read_cell().splitlines()
                if COOL_SIGNAL in ln and not ln.strip().startswith("!")]
        self.assertEqual(live, [], "active reference to %s, which no controller has yet" % COOL_SIGNAL)

    def test_tg_cell_passes_the_rapid_checker(self):
        self.assertEqual(rapid_check.check_file(TG_CELL), [])


if __name__ == "__main__":
    unittest.main()
