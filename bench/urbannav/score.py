"""Scores a solution of GekkZero against the truth, by the marks of PROTOCOL.md.

python3 -I score.py GT.txt EVENTS.jsonl SOLUTION.csv [--series OUT.csv]
"""

import argparse
import csv
import json
import math
import sys

import numpy as np

START = 1621322428
# RFC-0001 section 8, column (a), upper end: outage (s) and 95th-percentile error (m).
BUDGET = ([10, 30, 60, 300], [12, 60, 200, 4500])
RADIUS = 6378137.0
ECC2 = 0.00669437999014


def read_truth(path):
    dms = lambda f: float(f[0]) + float(f[1]) / 60 + float(f[2]) / 3600
    with open(path) as f:
        rows = [line.split() for line in f.read().splitlines()[2:]]
    return np.array([[float(r[0]), dms(r[3:6]), dms(r[6:9])] for r in rows if len(r) == 20])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("truth")
    parser.add_argument("events")
    parser.add_argument("solution")
    parser.add_argument("--series")
    args = parser.parse_args()

    truth = read_truth(args.truth)
    t = truth[:, 0] - START + 1
    lat0, lon0 = np.radians(truth[0, 1:])
    w = math.sqrt(1 - ECC2 * math.sin(lat0) ** 2)
    north_m = RADIUS * (1 - ECC2) / w**3
    east_m = RADIUS / w * math.cos(lat0)

    def plane(lat, lon):
        lat, lon = np.radians(lat), np.radians(lon)
        return np.stack([(lon - lon0) * east_m, (lat - lat0) * north_m], axis=-1)

    true_pos = plane(truth[:, 1], truth[:, 2])
    way = np.r_[0, np.cumsum(np.hypot(*np.diff(true_pos, axis=0).T))]

    with open(args.solution) as f:
        rows = list(csv.DictReader(f))
    sol_t = np.array([int(r["mono_ns"]) for r in rows]) * 1e-9
    sol_pos = plane(
        np.array([float(r["lat_deg"]) for r in rows]), np.array([float(r["lon_deg"]) for r in rows])
    )
    started = np.array([r["integrity"] != "Uninit" for r in rows])
    first = sol_t[started][0]
    # The solution comes at 10 Hz, the truth at 1 Hz.
    est = np.stack([np.interp(t, sol_t[started], sol_pos[started, k]) for k in (0, 1)], axis=-1)
    near = np.abs(sol_t[None, :] - t[:, None]).argmin(axis=1)
    hpl = np.array([float(rows[i]["hpl_m"]) for i in near])
    err = np.where(t >= first, np.hypot(*(est - true_pos).T), np.nan)

    fixes = []
    with open(args.events) as f:
        for line in f:
            if line.startswith('{"Gnss"'):
                fixes.append(json.loads(line)["Gnss"])
    fix_t = np.array([g["mono_ns"] * 1e-9 for g in fixes])
    fix_pos = plane(
        np.array([g["lat_deg"] for g in fixes]), np.array([g["lon_deg"] for g in fixes])
    )
    at_fix = np.stack([np.interp(fix_t, t, true_pos[:, k]) for k in (0, 1)], axis=-1)
    fix_err = np.hypot(*(fix_pos - at_fix).T)
    k = int(np.diff(fix_t).argmax())
    lost, found = fix_t[k], fix_t[k + 1]
    inside = (t > lost) & (t < found)
    last = np.flatnonzero(inside)[-1]
    held = np.hypot(*(fix_pos[k] - true_pos[last]))
    v = np.array(fixes[k]["vel_enu_mps"][:2])
    coasted = np.hypot(*(fix_pos[k] + v * (t[last] - lost) - true_pos[last]))
    budget = float(np.exp(np.interp(math.log(found - lost), *map(np.log, BUDGET))))
    after = t >= found + 15
    alarms = [(s, r["integrity"], r["faults"]) for s, r in zip(sol_t, rows) if "Spoof" in r["integrity"]]
    honest = float(np.mean(err[inside] <= hpl[inside]))
    recovered = float(np.mean(err[after] <= 15)) if after.any() else math.nan

    result = {
        "outage_s": found - lost,
        "distance_m": way[last] - np.interp(lost, t, way),
        "err_at_entry_m": float(np.interp(lost, t, err)),
        "last_fix_err_m": float(fix_err[k]),
        "exit_err_m": float(err[last]),
        "exit_hpl_m": float(hpl[last]),
        "max_err_in_tunnel_m": float(np.nanmax(err[inside])),
        "held_err_m": float(held),
        "coasted_err_m": float(coasted),
        "budget_m": budget,
        "honest_share": honest,
        "median_err_outside_m": float(np.nanmedian(err[~inside])),
        "median_fix_err_outside_m": float(np.median(fix_err)),
        "max_err_after_15s_m": float(np.nanmax(err[after])) if after.any() else math.nan,
        "recovered_share": recovered,
        "alarm_s": round(len(alarms) * 0.1, 1),
        "first_alarm": alarms[0] if alarms else None,
        "states": sorted({r["integrity"] for r in rows}),
        "heading_known_at_entry": rows[int(np.abs(sol_t - lost).argmin())]["heading_known"],
        "mount_known_at_entry": rows[int(np.abs(sol_t - lost).argmin())]["mount_known"],
        "marks": {
            "1_honest": honest >= 0.99,
            "2_budget": bool(err[last] <= budget),
            "3_beats_baselines": bool(err[last] < min(held, coasted)),
            "4_recovers": recovered >= 0.95,
            "5_no_false_alarm": not alarms,
        },
    }
    json.dump(result, sys.stdout, indent=1)
    print()
    if args.series:
        with open(args.series, "w", newline="") as f:
            out = csv.writer(f)
            out.writerow(["t_s", "true_e", "true_n", "est_e", "est_n", "err_m", "hpl_m", "way_m", "inside", "state"])
            for i in range(len(t)):
                out.writerow(
                    [t[i] - 1, *true_pos[i].round(2), *est[i].round(2), round(err[i], 2), round(hpl[i], 2),
                     round(way[i], 1), int(inside[i]), rows[near[i]]["integrity"]]
                )


if __name__ == "__main__":
    main()
