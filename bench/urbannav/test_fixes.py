"""Run with python3 -m unittest discover -s bench/urbannav from the repository root."""

import contextlib
import io
import json
import math
import os
import sys
import tempfile
import unittest
from unittest import mock

import collect
import convert
from synthetic import START, imu_csv, sentence, stamp


def fixes(lines, speed_acc=None, start=START, end=START + 100):
    with tempfile.TemporaryDirectory() as work:
        path = os.path.join(work, "receiver.nmea")
        with open(path, "w", newline="") as file:
            file.write("".join(sentence(line) for line in lines))
        return [event["Gnss"] for _, event in convert.read_fixes(path, speed_acc, start, end)]


def gga(t, quality="1", geoid="-1.6"):
    return f"GNGGA,{stamp(t)},2218.0000,N,11406.0000,E,{quality},08,1.2,10.0,M,{geoid},M,,"


def rmc(t, speed="19.4384", course="90.0", status="A"):
    return f"GNRMC,{stamp(t)},{status},2218.0000,N,11406.0000,E,{speed},{course},180521,,,A"


class Fixes(unittest.TestCase):
    def test_speed_and_course_become_an_east_north_velocity(self):
        [fix] = fixes([rmc(START), gga(START)], speed_acc=0.5)
        self.assertAlmostEqual(fix["vel_enu_mps"][0], 10.0, places=3)
        self.assertAlmostEqual(fix["vel_enu_mps"][1], 0.0, places=3)
        self.assertTrue(fix["has_velocity"])
        self.assertEqual((fix["speed_acc_mps"], fix["mono_ns"]), (0.5, 10**9))
        self.assertAlmostEqual(fix["lat_deg"], 22.3)
        self.assertAlmostEqual(fix["lon_deg"], 114.1)
        self.assertAlmostEqual(fix["alt_ellipsoid_m"], 8.4)
        # Without GST the accuracy comes from the dilution of precision.
        self.assertAlmostEqual(fix["h_acc_m"], 6.0)
        self.assertAlmostEqual(fix["v_acc_m"], 9.0)

    def test_gst_gives_the_accuracy_and_a_missing_geoid_uses_the_local_one(self):
        gst = f"GNGST,{stamp(START)},1.0,2.0,1.0,0.0,3.0,4.0,7.0"
        [fix] = fixes([rmc(START), gga(START, geoid=""), gst])
        self.assertEqual((fix["h_acc_m"], fix["v_acc_m"]), (5.0, 7.0))
        self.assertAlmostEqual(fix["alt_ellipsoid_m"], 10.0 + convert.GEOID_M)
        self.assertEqual(fix["speed_acc_mps"], "NaN")

    def test_a_receiver_without_rmc_takes_the_speed_from_the_vtg_before_the_position(self):
        [fix] = fixes(["GNVTG,180.0,T,,M,19.4384,N,36.0,K,A", gga(START)])
        self.assertTrue(fix["has_velocity"])
        self.assertAlmostEqual(fix["vel_enu_mps"][1], -10.0, places=3)

    def test_without_a_course_only_a_standing_receiver_has_a_velocity(self):
        standing, moving = fixes([
            rmc(START, speed="0.1", course=""), gga(START),
            rmc(START + 1, speed="20.0", course=""), gga(START + 1),
        ])
        self.assertTrue(standing["has_velocity"])
        self.assertFalse(moving["has_velocity"])

    def test_bad_and_out_of_range_epochs_are_dropped(self):
        found = fixes([
            rmc(START - 5), gga(START - 5),
            rmc(START), gga(START, quality="0"),
            rmc(START + 1, status="V"), gga(START + 1),
            rmc(START + 2),
            rmc(START + 3), gga(START + 3),
        ])
        self.assertEqual([round(f["utc_ns"] / 1e9) for f in found], [START + 3])

    def test_southern_and_western_positions_are_negative_and_midnight_is_crossed(self):
        self.assertAlmostEqual(convert.degrees("3330.000", "S"), -33.5)
        self.assertAlmostEqual(convert.degrees("07030.000", "W"), -70.5)
        midnight = 1_621_382_400
        self.assertEqual(convert.utc("000001.00", midnight - 2), midnight + 1)

    def test_the_command_merges_imu_and_fixes_in_time_order(self):
        with tempfile.TemporaryDirectory() as work:
            imu = os.path.join(work, "imu.csv")
            nmea = os.path.join(work, "receiver.nmea")
            out = os.path.join(work, "out.jsonl")
            imu_csv(imu, [START - 5 + k * 0.5 for k in range(20)])
            with open(nmea, "w", newline="") as file:
                file.write(sentence(rmc(START)) + sentence(gga(START)))
            said = io.StringIO()
            with mock.patch.object(sys, "argv", ["convert.py", imu, nmea, out]):
                with contextlib.redirect_stdout(said):
                    convert.main()
            with open(out) as file:
                events = [json.loads(line) for line in file]
        times = [next(iter(e.values()))["mono_ns"] for e in events]
        self.assertEqual(times, sorted(times))
        # Samples from before one second ahead of the first epoch are left out.
        self.assertGreaterEqual(times[0], 0)
        self.assertEqual(sum("Gnss" in e for e in events), 1)
        self.assertEqual(said.getvalue(), f"{len(events)} events, 1 fixes\n")


class Collect(unittest.TestCase):
    def test_tunnel_and_attack_results_are_written_to_their_files(self):
        tunnel = {k: 1.23456 for k in collect.TUNNEL} | {"marks": {"1_honest": True}}
        attacks = {"jump-60": {"attack": "jump", "max_err_m": math.pi, "passes": False}}
        with tempfile.TemporaryDirectory() as work:
            run = os.path.join(work, "run")
            city = os.path.join(work, "city")
            os.makedirs(run)
            os.makedirs(city)
            with open(os.path.join(run, "phone.ublox.f9p.as-sent.json"), "w") as file:
                json.dump(tunnel, file)
            with open(os.path.join(city, "attacks.json"), "w") as file:
                json.dump(attacks, file)
            with open(os.path.join(city, "summary.json"), "w") as file:
                json.dump({}, file)
            argv = ["collect.py", work, f"abc:tunnel={run}", f"abc:medium={city}"]
            with mock.patch.object(sys, "argv", argv):
                collect.main()
            with open(os.path.join(work, "retest-tunnel.csv")) as file:
                self.assertIn("abc,phone,ublox.f9p,missing,1.235", file.read())
            with open(os.path.join(work, "retest-attacks.csv")) as file:
                self.assertIn("abc,medium,jump,3.142,fail", file.read())
            # No windows were scored, so no empty city file appears.
            self.assertFalse(os.path.exists(os.path.join(work, "retest-city.csv")))

    def test_an_unknown_run_name_is_refused(self):
        with self.assertRaises(ValueError):
            collect.run_name("phone.ublox.f9p.something")
