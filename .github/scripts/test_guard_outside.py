"""The guard stops every pull request that changes how the tests run, and starts the tests of the others only.

  python3 -B .github/scripts/test_guard_outside.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parent))
import guard_outside as g  # noqa: E402

BEFORE = {"README.md": "a", ".github/workflows/ci.yml": "tests", ".github/scripts/shard_tests.py": "runs them",
          "crates/kernel/test_all.py": "tests", "crates/datum-core/src/lib.rs": "code"}


class Guard(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(folder.name)
        subprocess.run(["git", "init", "-q"], check=True)
        environment = mock.patch.dict(os.environ, GITHUB_REPOSITORY="o/r")
        environment.start()
        self.addCleanup(environment.stop)

    def tree(self, files, mode="100644"):
        """A git tree with these files: all that a diff needs, no commit."""
        subprocess.run(["git", "read-tree", "--empty"], check=True)
        for path, text in files.items():
            blob = subprocess.run(["git", "hash-object", "-w", "--stdin"], input=text, text=True, check=True,
                                  capture_output=True).stdout.strip()
            subprocess.run(["git", "update-index", "--add", "--cacheinfo", f"{mode},{blob},{path}"], check=True)
        return g.run("git", "write-tree").strip()

    def guard(self, after, runs=(), starts=None):
        """Exit code, output and approved runs for a pull request that turns BEFORE into `after`."""
        old, new = self.tree(BEFORE), self.tree(after)
        approved, real = [], g.run

        def answer(*command):
            if command[:2] == ("git", "merge-base"):
                return "\n".join([old] if starts is None else starts)
            if command[0] == "git":
                return real(*command)
            if "POST" in command:
                approved.append(command[-1])
                return ""
            return json.dumps({"workflow_runs": [
                {"id": i, "head_sha": new if sha == "head" else sha, "conclusion": c} for i, sha, c in runs]})

        out = io.StringIO()
        with mock.patch.object(g, "run", answer), mock.patch.object(g, "WAIT_S", 0), contextlib.redirect_stdout(out):
            code = g.main(["base", new])
        return code, out.getvalue(), approved

    WAITS = [(7, "head", "action_required")]

    def test_a_change_of_the_code_starts_the_tests(self):
        code, _, approved = self.guard(BEFORE | {"crates/datum-core/src/lib.rs": "better", "docs/github.md": "x"}, self.WAITS)
        self.assertEqual((code, approved), (0, ["repos/o/r/actions/runs/7/approve"]))

    def test_a_change_of_how_the_tests_run_starts_nothing(self):
        without = {path: text for path, text in BEFORE.items() if path != ".github/workflows/ci.yml"}
        for name, after in {
            "changed": BEFORE | {".github/workflows/ci.yml": "true"},
            "script changed": BEFORE | {".github/scripts/shard_tests.py": "pass"},
            "added": BEFORE | {".github/workflows/mine.yml": "x"},
            "deleted": without,
            "moved away": without | {"old.yml": "tests"},
            "kernel tests": BEFORE | {"crates/kernel/test_all.py": "pass"},
            "cargo's settings": BEFORE | {".cargo/config.toml": "runner = 'true'"},
            "cargo's settings deeper": BEFORE | {"crates/kernel/.cargo/config.toml": "runner = 'true'"},
            "toolchain": BEFORE | {"rust-toolchain.toml": "x"},
            "other case": BEFORE | {".GitHub/workflows/ci.yml": "x"},
            "a file in place of the folder": {"README.md": "a", ".github": "elsewhere"},
        }.items():
            with self.subTest(name):
                code, out, approved = self.guard(after, self.WAITS)
                self.assertEqual((code, approved), (1, []))
                self.assertIn("::error::", out)

    def test_only_waiting_runs_of_this_commit_are_started(self):
        runs = [(1, "head", "success"), (2, "other", "action_required"), (3, "head", None), (4, "head", "action_required")]
        self.assertEqual(self.guard(BEFORE | {"README.md": "b"}, runs)[2], ["repos/o/r/actions/runs/4/approve"])

    def test_nothing_waits(self):
        code, out, approved = self.guard(BEFORE | {"README.md": "b"})
        self.assertEqual((code, approved), (0, []))
        self.assertIn("No run waits", out)

    def test_without_a_common_commit_nothing_starts(self):
        code, _, approved = self.guard(BEFORE | {"README.md": "b"}, self.WAITS, starts=[])
        self.assertEqual((code, approved), (1, []))

    def test_every_common_commit_counts(self):
        same, other = self.tree(BEFORE), self.tree(BEFORE | {".github/workflows/ci.yml": "older"})
        self.assertEqual(self.guard(BEFORE, self.WAITS, starts=[same, other])[0], 1)

    def test_a_file_name_gives_the_runner_no_command(self):
        _, out, _ = self.guard(BEFORE | {".github/a\n::add-mask::x\u202e": "x"})
        self.assertEqual([line for line in out.splitlines() if line.startswith("::")], [out.splitlines()[-1]])
        self.assertNotIn("\u202e", out)


if __name__ == "__main__":
    unittest.main()
