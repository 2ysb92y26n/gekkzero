"""Runs an engine on an urban UrbanNav drive with fixes withheld, and scores it by RETEST.md.

python3 -I urban.py DRIVE_DIR ENGINE OUT_DIR [--attacks]

DRIVE_DIR holds phone/phone_imu.csv, xsens/xsens_imu.csv, gt/gt.txt and gnss/*.nmea. ENGINE is the
`score_events` example of the engine to test. OUT_DIR gets one CSV per run and `summary.json`.
"""

import argparse
import bisect
import csv
import glob
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import convert

FIRST_S, EVERY_S, LONG_S = 120, 240, 60
MODES = {"as-sent": None, "speed-0.5": 0.5}
BUDGET_M = 200.0
NEAR_M = 15.0
SETTLE_S = 15
PRIMARY = "ublox.f9p"
JUMP_M = 300.0
PULL_MPS, PULL_S = 2.0, 120
ATTACKS_S = (60, 300, 600, 900, 1200)
RADIUS = 6378137.0
ECC2 = 0.00669437999014


class Plane:
    """Metres east and north of the first epoch."""

    def __init__(self, lat, lon):
        self.lat, self.lon = lat, lon
        w = math.sqrt(1 - ECC2 * math.sin(math.radians(lat)) ** 2)
        self.north_m = math.radians(RADIUS * (1 - ECC2) / w**3)
        self.east_m = math.radians(RADIUS / w * math.cos(math.radians(lat)))

    def __call__(self, lat, lon):
        lat, lon = np.asarray(lat, float), np.asarray(lon, float)
        return np.stack([(lon - self.lon) * self.east_m, (lat - self.lat) * self.north_m], axis=-1)


class Truth:
    def __init__(self, path):
        dms = lambda f: float(f[0]) + float(f[1]) / 60 + float(f[2]) / 3600
        with open(path) as f:
            rows = [line.split() for line in f.read().splitlines()[2:]]
        rows = [r for r in rows if len(r) == 20]
        utc = np.array([float(r[0]) for r in rows])
        self.start, self.end = utc[0], utc[-1]
        self.t = utc - self.start + 1
        lat, lon = [np.array([dms(r[k : k + 3]) for r in rows]) for k in (3, 6)]
        self.plane = Plane(lat[0], lon[0])
        self.pos = self.plane(lat, lon)

    def at(self, t):
        """Position at `t`, NaN where the truth has a gap."""
        t = np.atleast_1d(np.asarray(t, float))
        after = np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1)
        gap = self.t[after] - self.t[after - 1] > 1.5
        outside = (t < self.t[0]) | (t > self.t[-1])
        pos = np.stack([np.interp(t, self.t, self.pos[:, k]) for k in (0, 1)], axis=-1)
        pos[gap | outside] = np.nan
        return pos


def seconds(fix):
    return fix["mono_ns"] * 1e-9


def windows(fixes):
    first, last = seconds(fixes[0]), seconds(fixes[-1])
    start = first + FIRST_S
    while start + 2 * LONG_S <= last:
        yield start, start + LONG_S
        start += EVERY_S


def under_attack(fix, plane, kind, since):
    """The fix `since` seconds after the attack began."""
    fix = dict(fix)
    if since < 0:
        return fix
    if kind == "jump":
        east = JUMP_M
    else:
        east = PULL_MPS * min(since, PULL_S)
        if since < PULL_S:
            v = fix["vel_enu_mps"]
            fix["vel_enu_mps"] = [v[0] + PULL_MPS, *v[1:]]
    fix["lon_deg"] += east / plane.east_m
    return fix


def write(path, fixes):
    with open(path, "w") as f:
        for fix in fixes:
            f.write(json.dumps({"Gnss": fix}) + "\n")


def solve(engine, imu, gnss, out):
    with open(out, "w") as f, open(out + ".log", "w") as log:
        subprocess.run([engine, imu, gnss], stdout=f, stderr=log, check=True)
    with open(out) as f:
        rows = list(csv.DictReader(f))
    return [r for r in rows if r["integrity"] != "Uninit"]


def alarms(rows):
    """Beginnings of the alarms, with their reasons."""
    out, on = [], False
    for r in rows:
        alarm = "Spoof" in r["integrity"]
        if alarm and not on:
            out.append((int(r["mono_ns"]) * 1e-9, r["faults"]))
        on = alarm
    return out


def score_windows(truth, fixes, rows):
    t = np.array([int(r["mono_ns"]) for r in rows]) * 1e-9
    pos = truth.plane([float(r["lat_deg"]) for r in rows], [float(r["lon_deg"]) for r in rows])
    hpl = np.array([float(r["hpl_m"]) for r in rows])
    epochs = truth.t[truth.t >= t[0]]
    true_pos = truth.at(epochs)
    near = np.clip(np.searchsorted(t, epochs), 1, len(t) - 1)
    near -= epochs - t[near - 1] < t[near] - epochs
    est = np.stack([np.interp(epochs, t, pos[:, k]) for k in (0, 1)], axis=-1)
    err = np.hypot(*(est - true_pos).T)

    fix_t = np.array([seconds(g) for g in fixes])
    fix_pos = truth.plane([g["lat_deg"] for g in fixes], [g["lon_deg"] for g in fixes])
    fix_err = np.hypot(*(fix_pos - truth.at(fix_t)).T)

    result, honest, good = [], [], []
    spans = list(windows(fixes))
    for k, (start, stop) in enumerate(spans):
        i = bisect.bisect_right(fix_t, start) - 1
        j = bisect.bisect_left(fix_t, stop)
        lost, found = fix_t[i], fix_t[j]
        inside = (epochs > lost) & (epochs < found)
        after = (epochs >= found + SETTLE_S) & (epochs < (spans[k + 1][0] if k + 1 < len(spans) else math.inf))
        for e in np.flatnonzero(after):
            m = np.abs(fix_t - epochs[e]).argmin()
            if abs(fix_t[m] - epochs[e]) <= 1:
                good.append(err[e] <= fix_err[m] + NEAR_M)
        ends = truth.at([lost, epochs[inside][-1]]) if inside.any() else np.full((2, 2), np.nan)
        if np.isnan(ends).any():
            continue
        last = np.flatnonzero(inside)[-1]
        v = np.array(fixes[i]["vel_enu_mps"][:2])
        honest += list(err[inside][~np.isnan(err[inside])] <= hpl[near[inside]][~np.isnan(err[inside])])
        entry = rows[int(np.abs(t - lost).argmin())]
        result.append(
            {
                "lost_s": lost - 1,
                "outage_s": found - lost,
                "way_m": float(np.hypot(*np.diff(truth.at(epochs[inside]), axis=0).T).sum()),
                "exit_err_m": float(err[last]),
                "exit_hpl_m": float(hpl[near[last]]),
                "held_err_m": float(np.hypot(*(fix_pos[i] - true_pos[last]))),
                "coasted_err_m": float(np.hypot(*(fix_pos[i] + v * (epochs[last] - lost) - true_pos[last]))),
                "entry_err_m": float(np.interp(lost, epochs, err)),
                "heading_known": entry["heading_known"] == "true",
                "mount_known": entry["mount_known"] == "true",
            }
        )
    mean = lambda key: float(np.mean([w[key] for w in result])) if result else math.nan
    begun = []
    for at, faults in alarms(rows):
        m = bisect.bisect_right(fix_t, at) - 1
        begun.append([round(at - 1, 1), faults, round(float(fix_err[max(m, 0)]), 1)])
    share = lambda values: float(np.mean(values)) if len(values) else math.nan
    return {
        "windows": result,
        "exit_err_m": mean("exit_err_m"),
        "held_err_m": mean("held_err_m"),
        "coasted_err_m": mean("coasted_err_m"),
        "honest_share": share(honest),
        "recovered_share": share(good),
        "median_err_m": float(np.nanmedian(err)),
        "median_fix_err_m": float(np.nanmedian(fix_err)),
        "heading_known_windows": sum(w["heading_known"] for w in result),
        "alarms": begun,
        "alarm_s": round(sum("Spoof" in r["integrity"] for r in rows) * 0.1, 1),
        "marks": {
            "1_honest": share(honest) >= 0.99,
            "2_budget": share([w["exit_err_m"] <= BUDGET_M for w in result]) >= 0.95,
            "3_beats_baselines": mean("exit_err_m") < min(mean("held_err_m"), mean("coasted_err_m")),
            "4_recovers": share(good) >= 0.95,
            "5_no_alarm": not begun,
            "5a_no_alarm_on_good_fix": not any(e < NEAR_M for *_, e in begun),
        },
    }


def score_attack(truth, rows, kind, begin):
    state_before = [r for r in rows if int(r["mono_ns"]) * 1e-9 < begin]
    already = bool(state_before) and "Spoof" in state_before[-1]["integrity"]
    # An alarm from before the attack does not count, only one that begins after it.
    caught = next((at - begin for at, _ in alarms(rows) if at >= begin), None)
    t = np.array([int(r["mono_ns"]) for r in rows]) * 1e-9
    pos = truth.plane([float(r["lat_deg"]) for r in rows], [float(r["lon_deg"]) for r in rows])
    err = np.hypot(*(pos - truth.at(t)).T)
    during = (t >= begin) & (t < begin + PULL_S)
    ok = caught is not None and (caught <= 10 if kind == "jump" else caught * PULL_MPS < 100)
    return {
        "attack": kind,
        "begin_s": begin - 1,
        "caught_after_s": caught,
        "alarm_before": already,
        "max_err_m": float(np.nanmax(err[during])) if during.any() else math.nan,
        "passes": bool(ok),
    }


def job(args):
    kind, truth_path, engine, imu_path, name, fixes, out, extra = args
    truth = Truth(truth_path)
    path = os.path.join(out, name)
    if kind == "windows":
        spans = list(windows(fixes))
        kept = [g for g in fixes if not any(a < seconds(g) < b for a, b in spans)]
    else:
        kept = [under_attack(g, truth.plane, kind, seconds(g) - extra) for g in fixes]
    write(path + ".gnss.jsonl", kept)
    rows = solve(engine, imu_path, path + ".gnss.jsonl", path + ".csv")
    result = score_windows(truth, fixes, rows) if kind == "windows" else score_attack(truth, rows, kind, extra)
    return name, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("drive")
    parser.add_argument("engine")
    parser.add_argument("out")
    parser.add_argument("--attacks", action="store_true", help="only the attacks on the primary run")
    parser.add_argument("--receiver", help="only this receiver")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    truth_path = os.path.join(args.drive, "gt", "gt.txt")
    truth = Truth(truth_path)
    imus = {}
    for imu in ["phone"] if args.attacks else ["phone", "xsens"]:
        imus[imu] = os.path.join(args.out, f"{imu}.imu.jsonl")
        if not os.path.exists(imus[imu]):
            events = convert.read_imu(os.path.join(args.drive, imu, f"{imu}_imu.csv"), truth.start)
            with open(imus[imu] + ".part", "w") as f:
                for _, event in sorted(events, key=lambda e: e[0]):
                    f.write(json.dumps(event) + "\n")
            os.rename(imus[imu] + ".part", imus[imu])
    logs = {}
    for path in sorted(glob.glob(os.path.join(args.drive, "gnss", "*.nmea"))):
        # DRIVE.maker.model.nmea, where DRIVE has dots of its own on some drives
        parts = os.path.basename(path)[: -len(".nmea")].split(".")
        makers = ("google", "huawei", "samsung", "ublox", "xiaomi", "novatel")
        logs[".".join(parts[next(i for i, p in enumerate(parts) if p in makers) :])] = path
    jobs = []
    for receiver, path in logs.items():
        if receiver != (PRIMARY if args.attacks else args.receiver or receiver):
            continue
        for mode, speed_acc in MODES.items():
            if args.attacks and mode != "as-sent":
                continue
            fixes = [e["Gnss"] for _, e in convert.read_fixes(path, speed_acc, truth.start, truth.end)]
            for imu, imu_path in imus.items():
                head = (truth_path, args.engine, imu_path)
                if not args.attacks:
                    jobs.append(("windows", *head, f"{imu}.{receiver}.{mode}", fixes, args.out, None))
                    continue
                for begin in ATTACKS_S:
                    at = seconds(fixes[0]) + begin
                    if at + PULL_S > seconds(fixes[-1]):
                        continue
                    for kind in ("jump", "pull"):
                        jobs.append((kind, *head, f"{kind}-{begin}", fixes, args.out, at))
    with ProcessPoolExecutor(args.workers) as pool:
        results = dict(pool.map(job, jobs))
    name = "attacks.json" if args.attacks else "summary.json"
    with open(os.path.join(args.out, name), "w") as f:
        json.dump(results, f, indent=1)
    for run, r in results.items():
        if args.attacks:
            print(f"{run:12} caught after {r['caught_after_s']} s, max error {r['max_err_m']:.0f} m, {'P' if r['passes'] else 'F'}")
            continue
        marks = "".join("P" if ok else "F" for ok in r["marks"].values())
        print(
            f"{run:34} exit {r['exit_err_m']:6.0f} held {r['held_err_m']:5.0f} coasted {r['coasted_err_m']:5.0f}"
            f"  honest {r['honest_share']:.2f} recovered {r['recovered_share']:.2f}"
            f"  median {r['median_err_m']:5.1f} ({r['median_fix_err_m']:.1f})"
            f"  heading {r['heading_known_windows']}/{len(r['windows'])}  alarms {len(r['alarms'])} {r['alarm_s']:.0f} s  {marks}"
        )


if __name__ == "__main__":
    main()
