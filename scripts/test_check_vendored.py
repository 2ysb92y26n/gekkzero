import hashlib
import json
import tempfile
import unittest
from pathlib import Path

import check_vendored


class CheckVendored(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        (self.root / "demo/vendor").mkdir(parents=True)
        (self.root / "demo/fonts").mkdir()
        (self.root / "demo/vendor/lib.js").write_bytes(b"original")
        self.components = [
            {
                "name": "lib",
                "version": "1.0.0",
                "ecosystem": "npm",
                "files": {"demo/vendor/lib.js": hashlib.sha256(b"original").hexdigest()},
            }
        ]
        self.declare("1.0.0")

    def declare(self, version):
        text = json.dumps({"dependencies": {"lib": version}})
        (self.root / "demo/vendor/package.json").write_text(text)

    def problems(self):
        return [
            *check_vendored.check_files(self.root, self.components),
            *check_vendored.check_npm(self.root, self.components),
        ]

    def test_accepts_the_recorded_files(self):
        self.assertEqual(self.problems(), [])

    def test_reports_a_changed_file(self):
        (self.root / "demo/vendor/lib.js").write_bytes(b"changed")
        self.assertIn("does not match", self.problems()[0])

    def test_reports_a_missing_file(self):
        (self.root / "demo/vendor/lib.js").unlink()
        self.assertIn("is missing", self.problems()[0])

    def test_reports_an_unlisted_file(self):
        (self.root / "demo/fonts/new.woff2").write_bytes(b"font")
        self.assertIn("is not listed", self.problems()[0])

    def test_reports_a_version_that_was_raised_without_the_file(self):
        self.declare("1.0.1")
        self.assertIn("declares", self.problems()[0])


if __name__ == "__main__":
    unittest.main()
