"""Run with python3 -m unittest discover -s tools/coverage from the repository root."""

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

import rust_statements as tool


def region(line, column, end_line, end_column, count, kind=0):
    return [line, column, end_line, end_column, count, 0, 0, kind]


def report(*regions, file="crates/demo/src/lib.rs"):
    return {"data": [{"functions": [{"filenames": [file], "regions": list(regions)}]}]}


def row(line, column, end_line, end_column, file="crates/demo/src/lib.rs"):
    return f"{file}\t{line}\t{column}\t{end_line}\t{end_column}\n"


class Statements(unittest.TestCase):
    def test_a_statement_takes_the_region_that_starts_in_it_or_else_the_one_around_it(self):
        files = tool.measure(
            report(region(1, 1, 20, 2, 5), region(4, 9, 6, 10, 0), region(9, 1, 9, 9, 7, kind=2)),
            [row(2, 5, 2, 20), row(4, 5, 6, 12), row(5, 9, 5, 30), row(30, 1, 30, 5)],
        )
        # Run by the function; holds the dead branch; inside the dead branch; no code at all.
        self.assertEqual(files["crates/demo/src/lib.rs"], [1, 3, [4, 5]])

    def test_a_generic_function_ran_if_any_instance_ran(self):
        both = report(region(1, 1, 3, 2, 0))
        both["data"][0]["functions"] += report(region(1, 1, 3, 2, 1))["data"][0]["functions"]
        self.assertEqual(tool.measure(both, [row(2, 5, 2, 9)])["crates/demo/src/lib.rs"], [1, 1, []])

    def test_paths_are_made_relative_and_foreign_files_dropped(self):
        inside = str(tool.ROOT / "crates/demo/src/lib.rs")
        self.assertEqual(tool.relative(inside), "crates/demo/src/lib.rs")
        self.assertIsNone(tool.relative("/somewhere/else/lib.rs"))

    def test_the_command_prints_a_table_and_fails_below_the_minimum(self):
        with tempfile.TemporaryDirectory() as work:
            files = [Path(work, "report.json"), Path(work, "statements.tsv")]
            files[0].write_text(json.dumps(report(region(1, 1, 9, 2, 1), region(3, 1, 4, 2, 0))))
            files[1].write_text(row(2, 5, 2, 9) + row(3, 1, 3, 9))
            said = io.StringIO()
            with contextlib.redirect_stdout(said):
                tool.main([str(f) for f in files] + ["--min", "50"])
                with self.assertRaises(SystemExit):
                    tool.main([str(f) for f in files] + ["--min", "80"])
            self.assertIn("| demo | 50.0% (1/2) |", said.getvalue())
            self.assertIn("crates/demo/src/lib.rs: 3", said.getvalue())
            files[1].write_text("")
            with self.assertRaises(SystemExit):
                tool.main([str(f) for f in files])
