"""Run with python3 -m unittest discover -s bench/urbannav from the repository root."""

import os
import tempfile
import unittest

import convert

# Invented positions and times. The three valid checksums were computed away from the
# converter, as the XOR of the text between $ and *.
FIRST_GGA = "GNGGA,123519.00,2230.0000,N,11410.0000,E,1,08,0.9,545.4,M,46.9,M,,"
RMC = "GPRMC,123520.00,A,2230.0000,N,11410.0000,E,0.04,31.66,280521,,,A"
LAST_GGA = "GNGGA,123522.00,2232.0000,N,11412.0000,E,1,08,0.9,545.4,M,46.9,M,,"
# Each damaged line carries other coordinates than its valid neighbours.
WRONG_CHECKSUM_GGA = "GNGGA,123518.00,2231.0000,N,11411.0000,E,1,08,0.9,545.4,M,46.9,M,,"
NOT_HEX_RMC = "GPRMC,123521.00,A,2233.0000,N,11413.0000,E,0.04,31.66,280521,,,A"
NO_CHECKSUM_GGA = "GNGGA,123517.00,2234.0000,N,11414.0000,E,1,08,0.9,545.4,M,46.9,M,,"


def sentence(body, checksum):
    return f"${body}*{checksum}\r\n"


class Sentences(unittest.TestCase):
    def test_damaged_lines_are_skipped_and_the_valid_ones_keep_their_order(self):
        # The log has CRLF line endings, as receivers write them.
        without_checksum = f"${NO_CHECKSUM_GGA}\r\n"
        log = "".join([
            sentence(FIRST_GGA, "73"),
            sentence(WRONG_CHECKSUM_GGA, "00"),
            sentence(NOT_HEX_RMC, "zz"),
            sentence(RMC, "65"),
            without_checksum,
            sentence(LAST_GGA, "7B"),
        ])
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "receiver.nmea")
            with open(path, "w", newline="") as file:
                file.write(log)
            found = list(convert.sentences(path))
        self.assertEqual([kind for kind, _ in found], ["GGA", "RMC", "GGA"])
        first, middle, last = (fields for _, fields in found)
        # Time, then the position: GGA has it at once, RMC after its status.
        self.assertEqual(first[1:6], ["123519.00", "2230.0000", "N", "11410.0000", "E"])
        self.assertEqual(middle[1:6], ["123520.00", "A", "2230.0000", "N", "11410.0000"])
        self.assertEqual(last[1:6], ["123522.00", "2232.0000", "N", "11412.0000", "E"])
        # The line ends after the checksum: no \r reaches the last field.
        self.assertEqual((first[-1], middle[-1]), ("", "A"))
