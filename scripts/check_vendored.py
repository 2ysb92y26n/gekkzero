#!/usr/bin/env python3
"""Check the third-party files that are copied into the repository. Needs only Python 3.11.

  check_vendored.py               the files match demo/vendored.json, and nothing unlisted was added
  check_vendored.py --advisories  also ask https://osv.dev for known vulnerabilities (uses the network)
"""

import hashlib
import json
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MANIFEST = "demo/vendored.json"
# Every file in these folders is third-party code or data.
FOLDERS = ("demo/vendor", "demo/fonts")
# Written by this project, to describe those files.
OWN = {"demo/vendor/package.json", "demo/fonts/OFL.txt"}


def check_files(root, components):
    listed = set()
    for component in components:
        for name, digest in component["files"].items():
            listed.add(name)
            path = root / name
            if not path.is_file():
                yield f"{name} is missing"
            elif hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                yield f"{name} does not match the digest of {component['name']} {component['version']}"
    for folder in FOLDERS:
        for path in sorted((root / folder).rglob("*")):
            name = path.relative_to(root).as_posix()
            if path.is_file() and name not in listed | OWN:
                yield f"{name} is not listed in {MANIFEST}"


def check_npm(root, components):
    declared = json.loads((root / "demo/vendor/package.json").read_text("utf-8"))["dependencies"]
    copied = {c["name"]: c["version"] for c in components if c.get("ecosystem") == "npm"}
    if declared != copied:
        yield f"demo/vendor/package.json declares {declared}, {MANIFEST} records {copied}"


def advisories(components):
    for component in components:
        if "ecosystem" not in component:
            continue
        query = {
            "package": {"name": component["name"], "ecosystem": component["ecosystem"]},
            "version": component["version"],
        }
        request = urllib.request.Request("https://api.osv.dev/v1/query", json.dumps(query).encode())
        with urllib.request.urlopen(request, timeout=30) as response:
            for vulnerability in json.load(response).get("vulns", []):
                yield f"{component['name']} {component['version']}: https://osv.dev/{vulnerability['id']}"


def main(args):
    if unknown := set(args) - {"--advisories"}:
        sys.exit(f"unknown option {', '.join(sorted(unknown))}\n\n{__doc__}")
    components = json.loads((ROOT / MANIFEST).read_text("utf-8"))["components"]
    problems = [*check_files(ROOT, components), *check_npm(ROOT, components)]
    if "--advisories" in args:
        problems += advisories(components)
    for problem in problems:
        print(f"error: {problem}", file=sys.stderr)
    if problems:
        sys.exit(1)
    print(f"{len(components)} vendored components match {MANIFEST}")


if __name__ == "__main__":
    main(sys.argv[1:])
