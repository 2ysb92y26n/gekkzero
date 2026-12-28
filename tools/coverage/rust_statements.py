#!/usr/bin/env python3
"""Statement coverage of the Rust sources, from an LLVM coverage report.

  rust_statements.py REPORT.json STATEMENTS.tsv [--min PERCENT]

REPORT.json is `cargo llvm-cov report --json`, STATEMENTS.tsv the output of statement-counter for
the files under crates/*/src, both with paths relative to the repository root or below it.

Stable Rust reports code regions, not statements. A statement counts as covered when the first
region that starts inside it ran, or, if none starts inside it, the innermost region around it.
A statement with neither is not executable code (LLVM emits nothing for it) and is left out.
"""

import argparse
import bisect
import json
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CODE_REGION = 0


def relative(path):
    """The path below the repository, or None for files elsewhere."""
    path = Path(path)
    if not path.is_absolute():
        return path.as_posix()
    try:
        return path.resolve().relative_to(ROOT).as_posix()
    except ValueError:
        return None


def read_regions(report):
    """For each file, the sorted code regions as (start, end, times run)."""
    regions = defaultdict(dict)
    for function in report["data"][0]["functions"]:
        for region in function["regions"]:
            line, column, end_line, end_column, count, file_id, _, kind = region[:8]
            name = relative(function["filenames"][file_id])
            if kind != CODE_REGION or name is None:
                continue
            # Generic functions appear once per instance: it ran if any instance ran.
            key = ((line, column), (end_line, end_column))
            regions[name][key] = max(regions[name].get(key, 0), count)
    return {
        name: sorted((start, end, count) for (start, end), count in found.items())
        for name, found in regions.items()
    }


def ran(regions, start, end):
    """Whether the statement from `start` to `end` ran; None if it holds no code."""
    i = bisect.bisect_left(regions, (start,))
    if i < len(regions) and regions[i][0] < end:
        return regions[i][2] > 0
    around = [r for r in regions[:i] if r[1] >= end]
    return around[-1][2] > 0 if around else None


def measure(report, statements):
    """Covered and total statements, and the lines not run, for each file."""
    regions = read_regions(report)
    files = defaultdict(lambda: [0, 0, []])
    for row in statements:
        file, line, column, end_line, end_column = row.rstrip("\n").split("\t")
        name = relative(file)
        covered = ran(regions.get(name, []), (int(line), int(column)), (int(end_line), int(end_column)))
        if covered is None:
            continue
        entry = files[name]
        entry[0] += covered
        entry[1] += 1
        if not covered:
            entry[2].append(int(line))
    return dict(files)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("report")
    parser.add_argument("statements")
    parser.add_argument("--min", type=float, default=0.0)
    args = parser.parse_args(argv)
    with open(args.report) as f:
        report = json.load(f)
    with open(args.statements) as f:
        files = measure(report, f)

    crates = defaultdict(lambda: [0, 0])
    for name, (covered, total, _) in files.items():
        crate = crates[name.split("/")[1] if name.startswith("crates/") else name]
        crate[0] += covered
        crate[1] += total
    covered = sum(c for c, _ in crates.values())
    total = sum(t for _, t in crates.values())
    if not total:
        sys.exit("no statements found: were both inputs made from this checkout?")

    print("| crate | statements covered |\n|---|---|")
    for name, (c, t) in sorted(crates.items()):
        print(f"| {name} | {100 * c / t:.1f}% ({c}/{t}) |")
    print(f"| all | {100 * covered / total:.1f}% ({covered}/{total}) |")
    print("\nLines with statements that did not run:")
    for name, (_, _, lines) in sorted(files.items()):
        if lines:
            print(f"{name}: {', '.join(map(str, sorted(set(lines))))}")
    if 100 * covered / total < args.min:
        sys.exit(f"statement coverage is below {args.min}%")


if __name__ == "__main__":
    main()
