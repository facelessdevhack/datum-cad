"""The issue sorter puts on only what is on the list, and the list is one that GitHub takes.

  python3 -B .github/scripts/test_sort_issue.py
"""
import contextlib
import io
import json
import re
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parent))
import sort_issue as s  # noqa: E402


def answer(**other):
    return {"area": "kernel", "kind": "false pass", "priority": "P1", "needs_repro": False} | other


class Sorter(unittest.TestCase):
    def test_a_bug_gets_its_labels(self):
        self.assertEqual(s.labels_of(answer()), ["kernel", "false pass", "P1", "bug"])
        self.assertEqual(s.labels_of(answer(needs_repro=True))[-1], "needs repro")

    def test_a_wish_is_no_bug(self):
        wish = answer(kind="enhancement", needs_repro=True)
        self.assertEqual(s.labels_of(wish), ["kernel", "enhancement", "P1"])

    def test_what_is_not_on_the_list_is_refused(self):
        for group in ("area", "kind", "priority"):
            with self.assertRaises(ValueError):
                s.labels_of(answer(**{group: "wontfix"}))

    def test_a_long_issue_keeps_its_start_and_its_end(self):
        text = s.text({"title": "T", "body": "x" * 50_000 + "**Priority:** P1"})
        self.assertTrue(text.startswith("T\n\nx") and text.endswith("**Priority:** P1"))
        self.assertLess(len(text), 8100)

    def test_one_that_fails_does_not_stop_the_others(self):
        issues = [{"number": n, "title": str(n), "body": "", "labels": []} for n in (1, 2, 3)]
        issues.append({"number": 4, "title": "4", "body": "", "labels": [{"name": "kernel"}]})
        asked = []

        def ask(issue):
            asked.append(issue["number"])
            return (None if issue["number"] == 2 else answer()), {}

        out = io.StringIO()
        with mock.patch.object(s, "ask", ask), mock.patch.object(s, "gh", lambda *_: json.dumps(issues)):
            with contextlib.redirect_stdout(out):
                self.assertEqual(s.main(["--dry-run", "all"]), 1)
        self.assertEqual(sorted(asked), [1, 2, 3])
        lines = out.getvalue().splitlines()
        self.assertEqual(lines[0], "3 of 4 to sort")
        self.assertTrue(lines[2].startswith("#2: FAILED"))
        self.assertEqual((lines[1], lines[3]), tuple(f"#{n}: kernel, false pass, P1, bug" for n in (1, 3)))

    def test_github_takes_the_list(self):
        names = [name for group in s.LABELS.values() for name in group]
        self.assertEqual(len(names), len(set(names)))
        for group in s.LABELS.values():
            for name, (color, description) in group.items():
                self.assertRegex(color, re.compile("^[0-9a-f]{6}$"))
                self.assertLessEqual(len(name), 50)
                self.assertLessEqual(len(description), 100, name)


if __name__ == "__main__":
    unittest.main()
