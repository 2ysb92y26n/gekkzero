"""Collects the JSON results of several runs into one CSV per kind of test.

python3 -I collect.py OUT_DIR ENGINE:DRIVE=RUN_DIR...

RUN_DIR holds the output of run.sh if DRIVE is `tunnel`, otherwise that of urban.py.
"""

import csv
import json
import os
import sys

TUNNEL = (
    "outage_s distance_m err_at_entry_m last_fix_err_m exit_err_m exit_hpl_m held_err_m coasted_err_m"
    " budget_m honest_share median_err_outside_m median_fix_err_outside_m recovered_share alarm_s"
    " heading_known_at_entry mount_known_at_entry"
).split()
CITY = (
    "exit_err_m held_err_m coasted_err_m honest_share recovered_share median_err_m median_fix_err_m"
    " heading_known_windows alarm_s"
).split()


def plain(value):
    return round(value, 3) if isinstance(value, float) else value


def run_name(name):
    """`phone.ublox.f9p.as-sent` as IMU, receiver and speed accuracy."""
    imu, rest = name.split(".", 1)
    for mode, label in (("as-sent", "missing"), ("speed-0.5", "0.5")):
        if rest.endswith("." + mode):
            return {"imu": imu, "receiver": rest[: -len(mode) - 1], "speed_acc_mps": label}
    raise ValueError(name)


def marks(result):
    return {k: "pass" if ok else "fail" for k, ok in result["marks"].items()}


def tunnel_rows(engine, folder):
    for file in sorted(os.listdir(folder)):
        if file.endswith(".json"):
            with open(os.path.join(folder, file)) as f:
                r = json.load(f)
            values = {k: plain(r[k]) for k in TUNNEL}
            yield {"engine": engine, **run_name(file[: -len(".json")]), **values, **marks(r)}


def city_rows(engine, drive, folder):
    with open(os.path.join(folder, "summary.json")) as f:
        results = json.load(f)
    for name, r in results.items():
        head = {"engine": engine, "drive": drive, **run_name(name), "windows": len(r["windows"])}
        values = {k: plain(r[k]) for k in CITY}
        begun = " ".join(f"{at}:{reasons}:{error}" for at, reasons, error in r["alarms"])
        yield {**head, **values, "alarms": len(r["alarms"]), "alarms_s_reasons_fix_error_m": begun, **marks(r)}


def attack_rows(engine, drive, folder):
    with open(os.path.join(folder, "attacks.json")) as f:
        results = json.load(f)
    for r in results.values():
        values = {k: plain(v) for k, v in r.items() if k != "passes"}
        yield {"engine": engine, "drive": drive, **values, "result": "pass" if r["passes"] else "fail"}


def write(path, rows):
    if rows:
        with open(path, "w", newline="") as f:
            out = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
            out.writeheader()
            out.writerows(rows)


def main():
    out, *runs = sys.argv[1:]
    tunnel, city, attacks = [], [], []
    for run in runs:
        test, folder = run.split("=", 1)
        engine, drive = test.split(":")
        if drive == "tunnel":
            tunnel += tunnel_rows(engine, folder)
        else:
            city += city_rows(engine, drive, folder)
            attacks += attack_rows(engine, drive, folder)
    write(os.path.join(out, "retest-tunnel.csv"), tunnel)
    write(os.path.join(out, "retest-city.csv"), city)
    write(os.path.join(out, "retest-attacks.csv"), attacks)


if __name__ == "__main__":
    main()
