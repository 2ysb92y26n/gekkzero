"""Run with python3 -m unittest discover -s bench/urbannav from the repository root."""

import unittest

try:
    from urban import alarms
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    raise unittest.SkipTest("urban requires NumPy") from exc


class Alarms(unittest.TestCase):
    def test_empty_trace(self):
        self.assertEqual(alarms([]), [])

    def test_first_time_and_faults_of_each_episode(self):
        # CSV rows from score_events contain strings, including the nanosecond clock.
        rows = [
            {"mono_ns": "1250000000", "integrity": "ConfirmedSpoof", "faults": "0x4"},
            {"mono_ns": "1500000000", "integrity": "ConfirmedSpoof", "faults": "0xc"},
            {"mono_ns": "2000000000", "integrity": "Nominal", "faults": "0x0"},
            {"mono_ns": "4500000000", "integrity": "SuspectSpoof", "faults": "0x2"},
            {"mono_ns": "4750000000", "integrity": "ConfirmedSpoof", "faults": "0x6"},
        ]
        self.assertEqual(alarms(rows), [(1.25, "0x4"), (4.5, "0x2")])
