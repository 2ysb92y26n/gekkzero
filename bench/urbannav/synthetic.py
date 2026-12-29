"""An invented drive for the tests: east at 10 m/s with a gap in the fixes. No real data."""

import csv
import json
import math

START = 1621322428
LAT, LON = 22.3, 114.1
SPEED = 10.0
# Metres per degree of longitude at LAT.
EAST_M = 103_000.0


def stamp(t):
    """The NMEA time of day of a UTC second."""
    s = t % 86_400
    return f"{int(s // 3600):02d}{int(s % 3600 // 60):02d}{s % 60:05.2f}"


def sentence(body):
    check = 0
    for c in body:
        check ^= ord(c)
    return f"${body}*{check:02X}\r\n"


def lon_at(seconds):
    return LON + SPEED * seconds / EAST_M


def dms(value):
    degrees = int(value)
    minutes = int((value - degrees) * 60)
    return f"{degrees} {minutes} {(value - degrees - minutes / 60) * 3600:.6f}"


def truth(path, duration):
    with open(path, "w") as file:
        file.write("header\nunits\n")
        for k in range(duration):
            file.write(f"{START + k} 0 0 {dms(LAT)} {dms(lon_at(k))} " + "0 " * 11 + "\n")


def fix(k):
    """The Gnss event of second `k`."""
    return {
        "mono_ns": (k + 1) * 10**9, "lat_deg": LAT, "lon_deg": lon_at(k),
        "vel_enu_mps": [SPEED, 0.0, 0.0],
    }


def imu_csv(path, times):
    axes = [f"field.{kind}.{axis}" for kind in ("linear_acceleration", "angular_velocity") for axis in "xyz"]
    with open(path, "w", newline="") as file:
        out = csv.writer(file)
        out.writerow(["%time", "field.header.stamp", *axes])
        for t in times:
            own = round((t - START) * 1e9)
            out.writerow([round((START - 1) * 1e9) + own + 10**9, own, 0, 0, 9.8, 0, 0, 0])


def nmea(path, seconds):
    course = "90.0"
    with open(path, "w", newline="") as file:
        for k in seconds:
            lon = lon_at(k)
            position = f"2218.0000,N,{int(lon)}{(lon - int(lon)) * 60:010.7f},E"
            file.write(sentence(f"GNRMC,{stamp(START + k)},A,{position},{SPEED * 3600 / 1852:.4f},{course},180521,,,A"))
            file.write(sentence(f"GNGGA,{stamp(START + k)},{position},1,08,0.9,10.0,M,-1.6,M,,"))


def jsonl(path, events):
    with open(path, "w") as file:
        for event in events:
            file.write(json.dumps({"Gnss": event}, separators=(",", ":")) + "\n")


def distance_m(lon_a, lon_b):
    return math.fabs(lon_a - lon_b) * EAST_M
