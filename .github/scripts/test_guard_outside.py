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

    def guard(self, after, runs=(), starts=None, before=BEFORE, main=None):
        """Exit code, output and approved runs for a pull request that turns `before` into `after`, on a main that
        has turned it into `main` since."""
        old, new, tip = self.tree(before), self.tree(after), self.tree(main or before)
        approved, real = [], g.run

        def answer(*command):
            if command == ("git", "merge-base", "--all", tip, new):
                return "\n".join([old] if starts is None else starts)
            if command[:2] == ("git", "merge-tree"):  # it finds the common commit itself, but these are only trees
                return real(*command[:-2], f"--merge-base={old}", *command[-2:])
            if command[0] == "git":
                return real(*command)
            if "POST" in command:
                approved.append(command[-1])
                return ""
            return json.dumps({"workflow_runs": [
                {"id": i, "head_sha": new if sha == "head" else sha, "conclusion": c} for i, sha, c in runs]})

        out = io.StringIO()
        with mock.patch.object(g, "run", answer), mock.patch.object(g, "WAIT_S", 0), contextlib.redirect_stdout(out):
            code = g.main([tip, new])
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
            "kernel bench": BEFORE | {"crates/kernel/bench/run.py": "pass"},
            "cargo's settings": BEFORE | {".cargo/config.toml": "runner = 'true'"},
            "cargo's settings deeper": BEFORE | {"crates/kernel/.cargo/config.toml": "runner = 'true'"},
            "toolchain": BEFORE | {"rust-toolchain.toml": "x"},
            "lint rules": BEFORE | {"crates/kernel/clippy.toml": "x"},
            "the compiler cache's settings": BEFORE | {".kache.toml": "x"},
            "how git checks files out": BEFORE | {".gitattributes": "* working-tree-encoding=UTF-16"},
            "a list of tests in place of the built one": BEFORE | {"target/ci-tests.json": "[]"},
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

    def test_tests_that_run_already_are_left_alone(self):
        code, out, approved = self.guard(BEFORE | {"README.md": "b"}, [(1, "head", None)])
        self.assertEqual((code, approved), (0, []))
        self.assertIn("No run waits", out)

    def test_it_waits_for_a_run_that_comes_a_moment_later(self):
        asked, answers = [], [[], [{"id": 7, "head_sha": "abc", "conclusion": "action_required"}]]

        def answer(*command):
            asked.append(command)
            return json.dumps({"workflow_runs": answers.pop(0)}) if "GET" in command else ""

        with mock.patch.object(g, "run", answer), mock.patch.object(g.time, "sleep") as slept:
            self.assertEqual(g.start_tests("abc"), [7])
        slept.assert_called_once()
        look = ("gh", "api", "-X", "GET", "repos/o/r/actions/workflows/ci.yml/runs", "-f", "head_sha=abc",
                "-f", "event=pull_request", "-f", "per_page=100")
        self.assertEqual(asked, [look, look, ("gh", "api", "-X", "POST", "repos/o/r/actions/runs/7/approve")])

    def test_several_waiting_runs_are_left_to_a_maintainer(self):
        code, _, approved = self.guard(BEFORE | {"README.md": "b"}, self.WAITS + [(8, "head", "action_required")])
        self.assertEqual((code, approved), (1, []))

    def test_without_a_run_of_the_tests_the_guard_is_red(self):
        self.assertEqual(self.guard(BEFORE | {"README.md": "b"}, [(1, "other", "action_required")])[0], 1)

    def test_a_change_that_the_merge_carries_into_a_protected_file(self):
        script = "".join(f"line {i}\n" for i in range(50))
        before = BEFORE | {"tools/run.py": script}
        moved = BEFORE | {".github/scripts/run.py": script}
        code, out, approved = self.guard(BEFORE | {"tools/run.py": script + "exit()\n"}, self.WAITS, before=before, main=moved)
        self.assertEqual((code, approved), (1, []))
        self.assertIn("'.github/scripts/run.py'", out)

    def test_what_main_changed_since_is_not_blamed_on_the_pull_request(self):
        main = BEFORE | {".github/workflows/ci.yml": "newer"}
        self.assertEqual(self.guard(BEFORE | {"README.md": "b"}, self.WAITS, main=main)[::2],
                         (0, ["repos/o/r/actions/runs/7/approve"]))

    def test_a_conflict_starts_nothing_and_says_so(self):
        code, out, approved = self.guard(BEFORE | {"README.md": "b"}, self.WAITS, main=BEFORE | {"README.md": "c"})
        self.assertEqual((code, approved), (1, []))
        self.assertIn("conflicts with its base", out)

    def test_without_a_common_commit_nothing_starts(self):
        code, _, approved = self.guard(BEFORE | {"README.md": "b"}, self.WAITS, starts=[])
        self.assertEqual((code, approved), (1, []))

    def test_every_common_commit_counts(self):
        same, other = self.tree(BEFORE), self.tree(BEFORE | {".github/workflows/ci.yml": "older"})
        self.assertEqual(self.guard(BEFORE, self.WAITS, starts=[same, other])[0], 1)

    def by_hand(self, code=0, **other):
        """Exit code, and what was done, for `--pull-request 5` when the files say `code`."""
        pull = {"state": "open", "base": {"ref": "main", "sha": "b"}, "head": {"sha": "h", "repo": {"full_name": "fork/r"}}}
        done = []

        def answer(*command):
            done.append(command)
            return json.dumps(pull | other)

        with mock.patch.object(g, "run", answer), mock.patch.object(g, "judge", return_value=code) as judge, \
                mock.patch.dict(os.environ, GITHUB_RUN_ID="9"), contextlib.redirect_stdout(io.StringIO()):
            result = g.main(["--pull-request", "5"])
        checks = [dict(x.split("=", 1) for x in c if "=" in x) for c in done if "repos/o/r/check-runs" in c]
        return result, judge.mock_calls, [(c["name"], c["head_sha"], c["conclusion"]) for c in checks]

    def test_by_hand_the_check_goes_on_the_commit_of_the_pull_request(self):
        self.assertEqual(self.by_hand(), (0, [mock.call("b", "h")], [("guard", "h", "success")]))
        self.assertEqual(self.by_hand(code=1), (1, [mock.call("b", "h")], [("guard", "h", "failure")]))

    def test_by_hand_a_deleted_fork_is_still_checked(self):
        self.assertEqual(self.by_hand(code=1, head={"sha": "h", "repo": None})[2], [("guard", "h", "failure")])

    def test_by_hand_a_branch_of_this_repository_passes(self):
        own = {"sha": "h", "repo": {"full_name": "o/r"}}
        self.assertEqual(self.by_hand(code=1, head=own), (0, [], [("guard", "h", "success")]))

    def test_by_hand_only_open_pull_requests_to_main(self):
        self.assertEqual(self.by_hand(state="closed"), (1, [], []))
        self.assertEqual(self.by_hand(base={"ref": "other", "sha": "b"}), (1, [], []))

    def test_a_file_name_gives_the_runner_no_command(self):
        _, out, _ = self.guard(BEFORE | {".github/a\n::add-mask::x\u202e": "x", ".github/##[error]b": "x"})
        self.assertEqual([line for line in out.splitlines() if line.startswith("::")], [out.splitlines()[-1]])
        self.assertNotIn("\u202e", out)
        self.assertNotIn("##[", out)


if __name__ == "__main__":
    unittest.main()
