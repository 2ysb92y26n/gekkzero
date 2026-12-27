"""Run with python3 -m unittest discover -s bench/urbannav from the repository root."""

import unittest

import convert

# A midnight, UTC. A reading placed on the wrong side of it is a day, 86,400 s, away.
MIDNIGHT = 86_400 * 19_000
# The time of day is a float, so a reading such as 5.1 s lands about 100 ns off once
# it is scaled to nanoseconds. A day is 86,400 s; the difference does not matter here.
ROUNDING_NS = 1_000


class Utc(unittest.TestCase):
    def test_reading_after_midnight_when_the_drive_started_before_it(self):
        start = MIDNIGHT - 10
        self.assertEqual(convert.utc("000005.25", start), MIDNIGHT + 5.25)
        # A reading before midnight is from the day the drive started.
        self.assertEqual(convert.utc("235955.75", start), MIDNIGHT - 4.25)

    def test_reading_before_midnight_when_the_drive_started_after_it(self):
        start = MIDNIGHT + 10
        self.assertEqual(convert.utc("235955.75", start), MIDNIGHT - 4.25)
        # A reading after midnight is from the day the drive started.
        self.assertEqual(convert.utc("000005.25", start), MIDNIGHT + 5.25)

    def test_fractional_seconds_keep_their_day(self):
        start = MIDNIGHT - 10
        self.assertEqual(convert.utc("235959.5", start), MIDNIGHT - 0.5)
        self.assertAlmostEqual(convert.utc("000005.1", start), MIDNIGHT + 5.1, delta=1e-6)


class Mono(unittest.TestCase):
    def test_the_clock_starts_one_second_before_the_first_epoch(self):
        start = MIDNIGHT - 10
        self.assertEqual(convert.mono_ns(start - 1, start), 0)
        self.assertEqual(convert.mono_ns(start, start), 1_000_000_000)
        # With no start given, the first epoch is the first one of the truth.
        self.assertEqual(convert.mono_ns(convert.START - 1), 0)
        self.assertEqual(convert.mono_ns(convert.START), 1_000_000_000)

    def test_readings_on_either_side_of_midnight_count_from_the_same_origin(self):
        start = MIDNIGHT - 10
        self.assertEqual(convert.mono_ns(convert.utc("235955.75", start), start), 6_750_000_000)
        self.assertEqual(convert.mono_ns(convert.utc("000005.25", start), start), 16_250_000_000)
        start = MIDNIGHT + 10
        self.assertEqual(convert.mono_ns(convert.utc("000005.25", start), start), -3_750_000_000)
        self.assertEqual(convert.mono_ns(convert.utc("235955.75", start), start), -13_250_000_000)

    def test_fractional_seconds_round_to_nanoseconds(self):
        start = MIDNIGHT - 10
        self.assertAlmostEqual(
            convert.mono_ns(convert.utc("000005.1", start), start),
            16_100_000_000,
            delta=ROUNDING_NS,
        )
