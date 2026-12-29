"""Run with python3 -m unittest discover -s bench/urbannav from the repository root.

Needs NumPy, see bench/requirements.txt.
"""

import contextlib
import csv
import io
import json
import os
import stat
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest import mock

import numpy as np

import score
import synthetic
import urban
from synthetic import LAT, START, lon_at

# Stands in for the `score_events` example: it takes each fix, drives on with the last velocity
# while there is none, and calls a fix that is far from that guess spoofed.
ENGINE = '''#!/usr/bin/env python3
import json, sys
fixes = [json.loads(line)["Gnss"] for line in open(sys.argv[2])]
times = {g["mono_ns"]: g for g in fixes}
print("mono_ns,lat_deg,lon_deg,hpl_m,integrity,faults,heading_known,mount_known")
lat, lon, speed, last = None, None, 0.0, fixes[0]["mono_ns"]
for t in range(0, max(times) + 1, 100_000_000):
    state, faults = "Nominal", "0x0"
    if lat is not None:
        lon += speed * (t - last) * 1e-9 / 103000.0
    last = t
    g = times.get(t)
    if g:
        if lat is not None and abs(g["lon_deg"] - lon) * 103000.0 > 50:
            state, faults = "ConfirmedSpoof", "0x1"
        else:
            lat, lon, speed = g["lat_deg"], g["lon_deg"], g["vel_enu_mps"][0]
    print(f"{t},{lat or 0},{lon or 0},25.0,{state if lat is not None else 'Uninit'},{faults},true,true")
'''


def solution(path, duration):
    """A solution that follows the truth exactly."""
    with open(path, "w", newline="") as file:
        out = csv.writer(file)
        out.writerow(["mono_ns", "lat_deg", "lon_deg", "hpl_m", "integrity", "faults", "heading_known", "mount_known"])
        for tick in range(10, duration * 10):
            out.writerow([tick * 10**8, LAT, lon_at(tick / 10 - 1), 30.0, "Nominal", "0x0", "true", "false"])


class Tunnel(unittest.TestCase):
    def test_a_solution_on_the_truth_passes_every_mark_and_beats_holding_still(self):
        with tempfile.TemporaryDirectory() as work:
            path = lambda name: os.path.join(work, name)
            synthetic.truth(path("gt.txt"), 200)
            synthetic.jsonl(path("events.jsonl"), [synthetic.fix(k) for k in range(200) if not 60 <= k < 120])
            solution(path("solution.csv"), 200)
            argv = ["score.py", path("gt.txt"), path("events.jsonl"), path("solution.csv"), "--series", path("series.csv")]
            said = io.StringIO()
            with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(said):
                score.main()
            with open(path("series.csv")) as file:
                series = list(csv.DictReader(file))
        result = json.loads(said.getvalue())
        self.assertAlmostEqual(result["outage_s"], 61.0)
        self.assertLess(result["exit_err_m"], 0.5)
        self.assertAlmostEqual(result["held_err_m"], 610.0, delta=2)
        self.assertLess(result["coasted_err_m"], 3.0)
        self.assertEqual(result["honest_share"], 1.0)
        self.assertEqual((result["alarm_s"], result["first_alarm"]), (0.0, None))
        self.assertEqual(result["states"], ["Nominal"])
        self.assertTrue(result["heading_known_at_entry"] == "true" and result["mount_known_at_entry"] == "false")
        self.assertTrue(all(result["marks"].values()), result["marks"])
        self.assertEqual(len(series), 200)
        self.assertEqual(sum(row["inside"] == "1" for row in series), 61)


class City(unittest.TestCase):
    def test_the_attacks_change_the_fixes_only_after_they_begin(self):
        plane = urban.Plane(LAT, synthetic.LON)
        fix = synthetic.fix(100)
        self.assertEqual(urban.under_attack(fix, plane, "jump", -1), fix)
        jumped = urban.under_attack(fix, plane, "jump", 0)
        self.assertAlmostEqual((jumped["lon_deg"] - fix["lon_deg"]) * plane.east_m, urban.JUMP_M)
        pulled = urban.under_attack(fix, plane, "pull", 10)
        self.assertAlmostEqual((pulled["lon_deg"] - fix["lon_deg"]) * plane.east_m, 20.0)
        self.assertEqual(pulled["vel_enu_mps"][0], 12.0)
        held = urban.under_attack(fix, plane, "pull", 500)
        self.assertEqual(held["vel_enu_mps"][0], 10.0)
        self.assertEqual(fix["vel_enu_mps"][0], 10.0)

    def test_the_truth_has_no_position_in_a_gap(self):
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "gt.txt")
            synthetic.truth(path, 20)
            with open(path) as file:
                lines = file.read().splitlines()
            with open(path, "w") as file:
                file.write("\n".join(lines[:7] + lines[12:]) + "\n")
            truth = urban.Truth(path)
        here = truth.at([2.0, 8.0, 100.0])
        self.assertFalse(np.isnan(here[0]).any())
        self.assertTrue(np.isnan(here[1:]).all())

    def run_urban(self, work, *options):
        out = os.path.join(work, "out")
        argv = ["urban.py", os.path.join(work, "drive"), os.path.join(work, "engine.py"), out, *options]
        said = io.StringIO()
        with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(said):
            with mock.patch.object(urban, "ProcessPoolExecutor", ThreadPoolExecutor):
                urban.main()
        return out, said.getvalue()

    @unittest.skipIf(os.name == "nt", "the stand-in engine is a script")
    def test_a_drive_is_scored_with_windows_and_with_attacks(self):
        with tempfile.TemporaryDirectory() as work:
            drive = os.path.join(work, "drive")
            for folder in ("gt", "gnss", "phone", "xsens"):
                os.makedirs(os.path.join(drive, folder))
            synthetic.truth(os.path.join(drive, "gt", "gt.txt"), 400)
            synthetic.nmea(os.path.join(drive, "gnss", "Drive.ublox.f9p.nmea"), range(400))
            for imu in ("phone", "xsens"):
                synthetic.imu_csv(os.path.join(drive, imu, f"{imu}_imu.csv"), [START + k for k in range(400)])
            engine = os.path.join(work, "engine.py")
            with open(engine, "w") as file:
                file.write(ENGINE)
            os.chmod(engine, os.stat(engine).st_mode | stat.S_IXUSR)

            out, said = self.run_urban(work)
            with open(os.path.join(out, "summary.json")) as file:
                summary = json.load(file)
            self.assertEqual(sorted(summary), sorted(
                f"{imu}.ublox.f9p.{mode}" for imu in ("phone", "xsens") for mode in urban.MODES
            ))
            run = summary["phone.ublox.f9p.as-sent"]
            self.assertEqual(len(run["windows"]), 1)
            self.assertLess(run["exit_err_m"], 5)
            self.assertGreater(run["held_err_m"], 500)
            self.assertEqual(run["alarms"], [])
            self.assertTrue(all(run["marks"].values()), run["marks"])
            self.assertIn("phone.ublox.f9p.as-sent", said)

            out, said = self.run_urban(work, "--attacks")
            with open(os.path.join(out, "attacks.json")) as file:
                attacks = json.load(file)
            self.assertEqual(sorted(attacks), ["jump-60", "pull-60"])
            self.assertLessEqual(attacks["jump-60"]["caught_after_s"], 10)
            self.assertTrue(attacks["jump-60"]["passes"])
            self.assertFalse(attacks["jump-60"]["alarm_before"])
            # A stand-in that only looks at jumps does not notice a slow pull.
            self.assertIsNone(attacks["pull-60"]["caught_after_s"])
            self.assertFalse(attacks["pull-60"]["passes"])
            self.assertIn("caught after", said)
