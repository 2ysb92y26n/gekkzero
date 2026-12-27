"""Turns one IMU log and one NMEA log of UrbanNav-HK-Tunnel-1 into GekkZero's JSONL events.

python3 -I convert.py IMU.csv RECEIVER.nmea OUT.jsonl [--speed-acc MPS]
"""

import argparse
import csv
import json
import math
import statistics

DAY_S = 86_400
# First and last epoch of the truth, UTC.
START, END = 1621322428, 1621322828
UERE_M = 5.0
# What the other receivers of the drive give for the geoid here; one of them leaves it out.
GEOID_M = -1.6


def mono_ns(utc_s, start=START):
    """Nanoseconds since one second before the first epoch."""
    return round((utc_s - start + 1) * 1e9)


def read_imu(path, start=START):
    with open(path, newline="") as f:
        rows = csv.reader(f)
        name = {n: i for i, n in enumerate(next(rows))}
        axes = [
            name[f"field.{kind}.{axis}"]
            for kind in ("linear_acceleration", "angular_velocity")
            for axis in "xyz"
        ]
        stamp = name["field.header.stamp"]
        samples = [(int(r[0]), int(r[stamp]), [float(r[i]) for i in axes]) for r in rows]
    # The sensor's own stamps have less jitter; the recorder's clock follows GPS.
    offset = statistics.median(recorded - own for recorded, own, _ in samples)
    for _, own, v in samples:
        t = mono_ns(0, start) + own + round(offset)
        if t >= 0:
            yield t, {"Imu": {"mono_ns": t, "accel_mps2": v[:3], "gyro_rad_s": v[3:]}}


def sentences(path):
    with open(path, encoding="latin-1", newline="") as f:
        for line in f.read().splitlines():
            body, star, check = line.partition("*")
            if not (body.startswith("$G") and star):
                continue
            total = 0
            for c in body[1:]:
                total ^= ord(c)
            try:
                if total == int(check[:2], 16):
                    yield body[3:6], body.split(",")
            except ValueError:
                continue


def utc(field, start):
    """The time of day nearest to `start`."""
    t = int(field[:2]) * 3600 + int(field[2:4]) * 60 + float(field[4:])
    return t + round((start - t) / DAY_S) * DAY_S


def degrees(value, hemisphere):
    split = value.index(".") - 2
    deg = int(value[:split]) + float(value[split:]) / 60
    return -deg if hemisphere in "SW" else deg


def read_fixes(path, speed_acc, start=START, end=END):
    epochs = {}
    # Carries no time. The receivers without RMC, whose speed is needed from here, send it before GGA.
    vtg = None
    for kind, f in sentences(path):
        if kind == "VTG":
            vtg = f
        if kind not in ("RMC", "GGA", "GST") or not f[1]:
            continue
        t = utc(f[1], start)
        if t not in epochs:
            epochs[t] = {"VTG": vtg}
            vtg = None
        epochs[t][kind] = f
    for t, e in sorted(epochs.items()):
        gga, rmc, gst = e.get("GGA"), e.get("RMC"), e.get("GST")
        if not start <= t <= end or not gga or gga[6] not in ("1", "2", "4", "5"):
            continue
        if rmc and rmc[2] != "A":
            continue
        course = rmc[7:9] if rmc else None
        if course is None and e["VTG"]:
            course = [e["VTG"][5], e["VTG"][1]]
        velocity, has_velocity = [0.0, 0.0, 0.0], False
        if course and course[0]:
            speed = float(course[0]) * 1852 / 3600
            if course[1]:
                angle = math.radians(float(course[1]))
                velocity = [speed * math.sin(angle), speed * math.cos(angle), 0.0]
                has_velocity = True
            else:
                # Receivers leave the course out when they stand.
                has_velocity = speed < 0.5
        if gst and gst[6] and gst[7] and gst[8]:
            h_acc = math.hypot(float(gst[6]), float(gst[7]))
            v_acc = float(gst[8])
        else:
            h_acc = UERE_M * float(gga[8])
            v_acc = 1.5 * h_acc
        ns = mono_ns(t, start)
        yield ns, {
            "Gnss": {
                "mono_ns": ns,
                "utc_ns": round(t * 1e9),
                "lat_deg": degrees(gga[2], gga[3]),
                "lon_deg": degrees(gga[4], gga[5]),
                "alt_ellipsoid_m": float(gga[9]) + float(gga[11] or GEOID_M),
                "h_acc_m": h_acc,
                "v_acc_m": v_acc,
                "vel_enu_mps": velocity,
                "speed_acc_mps": "NaN" if speed_acc is None else speed_acc,
                "has_velocity": has_velocity,
                "is_mock_or_simulated": False,
                "is_accessory_gnss": False,
            }
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("imu")
    parser.add_argument("nmea")
    parser.add_argument("out")
    parser.add_argument("--speed-acc", type=float)
    args = parser.parse_args()
    fixes = list(read_fixes(args.nmea, args.speed_acc))
    events = sorted([*read_imu(args.imu), *fixes], key=lambda e: e[0])
    with open(args.out, "w") as f:
        for _, event in events:
            f.write(json.dumps(event) + "\n")
    print(f"{len(events)} events, {len(fixes)} fixes")


if __name__ == "__main__":
    main()
