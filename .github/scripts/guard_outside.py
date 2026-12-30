#!/usr/bin/env python3
"""Starts the tests of a pull request from a fork, if it leaves alone the files that decide how they run.

    guard_outside.py BASE HEAD              two commits, with their history; needs `gh` with GH_TOKEN
    guard_outside.py --dry-run BASE HEAD    only says whether it would

.github/workflows/outside.yml runs it from main. It asks git for the names of the changed files, because GitHub's
list of them ends after 3000. A name is the pull request's word too: it is printed only in quotes, with everything
but plain ASCII escaped, so that it cannot give the runner a command.
"""
import json
import os
import subprocess
import sys
import time

WORKFLOW = "ci.yml"
# Files and folders, from the root of the repository: the workflows, their scripts, what says which run counts as a test.
PROTECTED = (".github", ".gstack", "crates/kernel/test_all.py")
# In any folder: cargo and rustup obey them, for example a program that runs in place of every test.
PROTECTED_NAMES = (".cargo", "rust-toolchain", "rust-toolchain.toml")
WAIT_S = 60  # GitHub creates the run of `ci` beside this one, so it may come a moment later


def run(*command):
    return subprocess.run(command, check=True, capture_output=True, text=True, errors="surrogateescape").stdout


def is_protected(path):
    path = path.lower()
    return any(path == p or path.startswith(p + "/") for p in PROTECTED) or any(
        part in PROTECTED_NAMES for part in path.split("/"))


def changed(old, new):
    """Every path that differs. A renamed file is two of them: the old name and the new one."""
    names = run("git", "diff", "--name-only", "--no-renames", "--no-ext-diff", "-z", old, new, "--")
    return [name for name in names.split("\0") if name]


def tampered(base, head):
    """The protected files that the pull request itself changes, whatever happened on main since it began."""
    starts = run("git", "merge-base", "--all", base, head).split()
    if not starts:
        raise ValueError("no common commit")
    return sorted({path for start in starts for path in changed(start, head) if is_protected(path)})


def waiting_runs(head):
    """The runs of the tests for exactly this commit that wait for an approval."""
    reply = json.loads(run(
        "gh", "api", "-X", "GET", f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/workflows/{WORKFLOW}/runs",
        "-f", f"head_sha={head}", "-f", "event=pull_request", "-f", "per_page=100"))
    return [r["id"] for r in reply["workflow_runs"] if r["head_sha"] == head and r["conclusion"] == "action_required"]


def start_tests(head):
    """The runs it approved; none when nothing waits."""
    end = time.monotonic() + WAIT_S
    while not (runs := waiting_runs(head)) and time.monotonic() < end:
        time.sleep(5)
    for number in runs:
        run("gh", "api", "-X", "POST", f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{number}/approve")
    return runs


def main(args):
    dry_run = args[:1] == ["--dry-run"]
    base, head = args[1:] if dry_run else args
    try:
        found = tampered(base, head)
    except (subprocess.CalledProcessError, ValueError) as error:
        print(f"::error::Cannot tell what this pull request changes ({ascii(getattr(error, 'stderr', '') or str(error))}). The tests do not start.")
        return 1
    if found:
        print("This pull request changes files that decide how the tests run:")
        for path in found:
            print(f"- {ascii(path)}")
        print("::error::The tests do not start by themselves: this pull request changes files that decide how they run "
              "(listed in the log). A maintainer has to check these changes first and can then start the tests by hand.")
        return 1
    print("The files that decide how the tests run are untouched.")
    if dry_run:
        return 0
    try:
        runs = start_tests(head)
    except subprocess.CalledProcessError as error:
        print(f"::error::The tests could not be started, a maintainer has to do it by hand: {ascii(error.stderr)}")
        return 1
    for number in runs:
        print(f"Started the tests: https://github.com/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{number}")
    if not runs:
        print("No run waits for an approval: they run already, or the pull request conflicts with its base.")
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    sys.exit(main(sys.argv[1:]))
