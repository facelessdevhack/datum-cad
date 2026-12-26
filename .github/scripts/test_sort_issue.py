"""The issue sorter puts on only what is on the list, and the list is one that GitHub takes.

  python3 -B .github/scripts/test_sort_issue.py
"""
import re
import sys
import unittest
from pathlib import Path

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
