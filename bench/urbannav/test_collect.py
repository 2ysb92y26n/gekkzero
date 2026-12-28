"""Run with python3 -m unittest discover -s bench/urbannav from the repository root."""

import json
import os
import tempfile
import unittest

import collect

# Every CITY field of one run, in the order the CSV has them, and every mark.
VALUES = {
    "exit_err_m": 1.23456, "held_err_m": 20.0, "coasted_err_m": 30.5, "honest_share": 0.9876,
    "recovered_share": 1.0, "median_err_m": 2.4681, "median_fix_err_m": 3.14159,
    "heading_known_windows": 2, "alarm_s": 93.9,
}
ROUNDED = {
    "exit_err_m": 1.235, "held_err_m": 20.0, "coasted_err_m": 30.5, "honest_share": 0.988,
    "recovered_share": 1.0, "median_err_m": 2.468, "median_fix_err_m": 3.142,
    "heading_known_windows": 2, "alarm_s": 93.9,
}
MARKS = {
    "1_honest": True, "2_budget": False, "3_beats_baselines": True,
    "4_recovers": True, "5_no_alarm": False, "5a_no_alarm_on_good_fix": False,
}


def summary():
    """Two runs of the same dotted receiver, one with each speed accuracy."""
    return {
        "phone.ublox.f9p.as-sent": {
            "windows": [{"heading_known": True}, {"heading_known": True}, {"heading_known": False}],
            "alarms": [[12.5, "0x2000", 3.251], [40.0, "0x2004", 7.126]],
            **VALUES,
            "marks": MARKS,
        },
        "phone.ublox.f9p.speed-0.5": {
            "windows": [{"heading_known": True}, {"heading_known": False}],
            "alarms": [],
            **{**VALUES, "alarm_s": 0.0, "heading_known_windows": 1},
            "marks": {name: True for name in MARKS},
        },
    }


def city_rows(results):
    with tempfile.TemporaryDirectory() as work:
        with open(os.path.join(work, "summary.json"), "w") as file:
            json.dump(results, file)
        return list(collect.city_rows("1a83c79", "medium", work))


class CityRows(unittest.TestCase):
    def test_a_dotted_receiver_name_stays_whole_and_the_speed_accuracy_is_told_apart(self):
        rows = city_rows(summary())
        self.assertEqual([(r["imu"], r["receiver"], r["speed_acc_mps"]) for r in rows],
                         [("phone", "ublox.f9p", "missing"), ("phone", "ublox.f9p", "0.5")])
        self.assertEqual([(r["engine"], r["drive"]) for r in rows], [("1a83c79", "medium")] * 2)

    def test_windows_and_alarms_are_counted_and_each_alarm_begins_with_time_reasons_and_error(self):
        as_sent, speed = city_rows(summary())
        self.assertEqual((as_sent["windows"], speed["windows"]), (3, 2))
        self.assertEqual((as_sent["alarms"], speed["alarms"]), (2, 0))
        self.assertEqual(as_sent["alarms_s_reasons_fix_error_m"],
                         "12.5:0x2000:3.251 40.0:0x2004:7.126")
        self.assertEqual(speed["alarms_s_reasons_fix_error_m"], "")

    def test_city_fields_are_rounded_to_three_decimals_and_marks_become_pass_or_fail(self):
        as_sent, speed = city_rows(summary())
        self.assertEqual({k: as_sent[k] for k in collect.CITY}, ROUNDED)
        self.assertEqual({k: as_sent[k] for k in MARKS},
                         {"1_honest": "pass", "2_budget": "fail", "3_beats_baselines": "pass",
                          "4_recovers": "pass", "5_no_alarm": "fail",
                          "5a_no_alarm_on_good_fix": "fail"})
        self.assertEqual({k: speed[k] for k in MARKS}, dict.fromkeys(MARKS, "pass"))
        self.assertEqual((speed["heading_known_windows"], speed["alarm_s"]), (1, 0.0))
