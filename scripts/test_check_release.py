"""Run with python3 -m unittest discover -s scripts from the repository root. Needs Cargo."""

import contextlib
import io
import tarfile
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import check_release as release

NAME, VERSION = "demo-crate", "1.2.3"


def package(**changes):
    return {
        "name": NAME, "version": VERSION, "dependencies": [], "description": "d", "license": "MIT",
        "repository": "r", "homepage": "h", "readme": "README.md", "rust_version": "1.85",
        "keywords": ["a"], "categories": ["b"], **changes,
    }


class Release(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        for name in release.LICENSES:
            (self.root / name).write_text(name)
        (self.root / "CITATION.cff").write_text(f'title: x\nversion: "{VERSION}"\n')
        (self.root / "CHANGELOG.md").write_text(f"# Changes\n\n## [{VERSION}] - 2026-01-01\n")
        patch = mock.patch.object(release, "ROOT", self.root)
        patch.start()
        self.addCleanup(patch.stop)

    def archive(self, files):
        target = self.root / "target" / "package"
        target.mkdir(parents=True, exist_ok=True)
        with tarfile.open(target / f"{NAME}-{VERSION}.crate", "w:gz") as out:
            for name, data in files.items():
                entry = tarfile.TarInfo(f"{NAME}-{VERSION}/{name}")
                entry.size = len(data)
                out.addfile(entry, io.BytesIO(data.encode()))

    def check(self):
        with contextlib.redirect_stdout(io.StringIO()):
            return list(release.check_archive(package()))

    def test_matching_versions_pass_and_every_mismatch_is_named(self):
        self.assertEqual(list(release.check_versions([package()])), [])
        other = package(name="other", version="1.0.0", dependencies=[{"name": NAME, "req": "^1.0.0"}])
        (self.root / "CITATION.cff").write_text("title: x\n")
        (self.root / "CHANGELOG.md").write_text("# Changes\n")
        problems = "\n".join(release.check_versions([package(), other]))
        for part in ("other has version 1.0.0", f"other needs {NAME} ^1.0.0", "CITATION.cff", "CHANGELOG.md"):
            self.assertIn(part, problems)

    def test_missing_and_oversized_metadata_is_reported(self):
        self.assertEqual(list(release.check_metadata(package())), [])
        bad = package(description=None, keywords=["k" * 21], categories=list("abcdef"))
        self.assertEqual(len(list(release.check_metadata(bad))), 3)

    def test_license_copies_are_checked_and_can_be_repaired(self):
        crate = self.root / "crate"
        crate.mkdir()
        manifest = {"name": NAME, "manifest_path": str(crate / "Cargo.toml")}
        self.assertEqual(len(list(release.check_licenses(manifest, fix=False))), 3)
        self.assertEqual(list(release.check_licenses(manifest, fix=True)), [])
        self.assertEqual(list(release.check_licenses(manifest, fix=False)), [])

    def test_a_package_holds_only_source_licenses_and_metadata(self):
        self.assertEqual(len(self.check()), 1)  # not built yet
        good = {"README.md": "r", "Cargo.toml": "c", "src/lib.rs": "", **{n: n for n in release.LICENSES}}
        self.archive(good)
        self.assertEqual(self.check(), [])
        bad = {**good, "secret.pem": "x", "NOTICE": "changed", "big.rs": ""}
        del bad["README.md"], bad["LICENSE-MIT"]
        self.archive(bad)
        problems = "\n".join(self.check())
        for part in ("contains secret.pem", "NOTICE differs", "lacks LICENSE-MIT", "lacks README.md"):
            self.assertIn(part, problems)

    def test_the_command_refuses_unknown_options_and_fails_on_problems(self):
        with self.assertRaises(SystemExit):
            release.main(["--publish"])
        with mock.patch.object(release, "packages", lambda: [package(description=None, publish=None, manifest_path=str(self.root / "Cargo.toml"))]):
            errors = io.StringIO()
            with contextlib.redirect_stderr(errors), self.assertRaises(SystemExit):
                release.main([])
        self.assertIn("has no description", errors.getvalue())


class Repository(unittest.TestCase):
    def test_this_repository_is_consistent(self):
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            release.main([])
        self.assertIn("crates to publish", said.getvalue())
