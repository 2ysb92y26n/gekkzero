#!/usr/bin/env python3
"""Check that the crates are ready to be published. Needs only Python 3.11 and Cargo.

  check_release.py                  versions, license copies and package metadata
  check_release.py --fix-licenses   copy the license files of the repository into every crate
  check_release.py --packages       also the contents of target/package/*.crate, after
                                    cargo package --locked --workspace --exclude gekkzero-wasm
"""

import json
import re
import subprocess
import sys
import tarfile
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parent.parent
LICENSES = ("LICENSE-APACHE", "LICENSE-MIT", "NOTICE")
# Packages hold source and text. Anything else is there by mistake.
SUFFIXES = {".rs", ".toml", ".md", ".c", ".h", ".jsonl"}
GENERATED = {"Cargo.lock", "Cargo.toml.orig", ".cargo_vcs_info.json"}
MAX_CRATE_BYTES = 256 * 1024


def packages():
    command = ["cargo", "metadata", "--locked", "--no-deps", "--format-version", "1"]
    found = json.loads(subprocess.check_output(command, cwd=ROOT))["packages"]
    # The browser demo is never packaged.
    return [p for p in found if p["name"] != "gekkzero-wasm"]


def check_versions(all_packages):
    version = all_packages[0]["version"]
    names = {p["name"] for p in all_packages}
    for p in all_packages:
        if p["version"] != version:
            yield f"{p['name']} has version {p['version']}, others {version}"
        for d in p["dependencies"]:
            if d["name"] in names and d["req"] != f"^{version}":
                yield f"{p['name']} needs {d['name']} {d['req']} instead of ^{version}"
    if f'\nversion: "{version}"\n' not in (ROOT / "CITATION.cff").read_text("utf-8"):
        yield f"CITATION.cff does not name version {version}"
    changelog = (ROOT / "CHANGELOG.md").read_text("utf-8")
    if not re.search(rf"^## \[{re.escape(version)}\] - ", changelog, re.M):
        yield f"CHANGELOG.md has no section for {version}"


def check_metadata(p):
    for field in ("description", "license", "repository", "homepage", "readme", "rust_version"):
        if not p[field]:
            yield f"{p['name']} has no {field}"
    if len(p["keywords"]) > 5 or any(len(k) > 20 for k in p["keywords"]):
        yield f"{p['name']}: crates.io takes 5 keywords of up to 20 characters"
    if len(p["categories"]) > 5:
        yield f"{p['name']}: crates.io takes 5 categories"


def check_licenses(p, fix):
    for name in LICENSES:
        original = (ROOT / name).read_bytes()
        copy = Path(p["manifest_path"]).parent / name
        if copy.is_file() and copy.read_bytes() == original:
            continue
        if fix:
            copy.write_bytes(original)
        else:
            yield f"{p['name']}: {name} is missing or differs, run {Path(__file__).name} --fix-licenses"


def check_archive(p):
    stem = f"{p['name']}-{p['version']}"
    path = ROOT / "target" / "package" / f"{stem}.crate"
    if not path.is_file():
        yield f"{path} is missing"
        return
    if path.stat().st_size > MAX_CRATE_BYTES:
        yield f"{path.name} has {path.stat().st_size} bytes, more than {MAX_CRATE_BYTES}"
    with tarfile.open(path) as archive:
        files = {m.name.removeprefix(f"{stem}/"): m for m in archive.getmembers()}
        for name, member in files.items():
            known = name in GENERATED or name in LICENSES or PurePosixPath(name).suffix in SUFFIXES
            if not member.isfile() or not known:
                yield f"{path.name} contains {name}"
        for name in LICENSES:
            if name not in files:
                yield f"{path.name} lacks {name}"
            elif archive.extractfile(files[name]).read() != (ROOT / name).read_bytes():
                yield f"{path.name}: {name} differs"
        required = ["README.md", "Cargo.toml"]
        if p["name"] == "gekkzero-ffi":
            required.append("include/gekkzero.h")
        yield from (f"{path.name} lacks {name}" for name in required if name not in files)
    print(f"{path.name}: {len(files)} files, {path.stat().st_size} bytes")


def main(args):
    if unknown := set(args) - {"--fix-licenses", "--packages"}:
        sys.exit(f"unknown option {', '.join(sorted(unknown))}\n\n{__doc__}")
    found = packages()
    problems = list(check_versions(found))
    for p in found:
        problems += check_metadata(p)
        problems += check_licenses(p, "--fix-licenses" in args)
        if "--packages" in args:
            problems += check_archive(p)
    for problem in problems:
        print(f"error: {problem}", file=sys.stderr)
    if problems:
        sys.exit(1)
    published = [p["name"] for p in found if p["publish"] != []]
    print(f"{found[0]['version']}: {len(published)} crates to publish: {', '.join(sorted(published))}")


if __name__ == "__main__":
    main(sys.argv[1:])
