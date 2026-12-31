#!/usr/bin/env python3
"""Starts the tests of a pull request from a fork, if it leaves alone the files that decide how they run.

    guard_outside.py BASE HEAD              two commits, with their history; needs `gh` with GH_TOKEN
    guard_outside.py --dry-run BASE HEAD    only says whether it would
    guard_outside.py --pull-request NUMBER  looks the commits up, and puts the check `guard` on the pull request

.github/workflows/outside.yml runs it from main. It asks git for the names of the changed files, because GitHub's
list of them ends after 3000. A name is the pull request's word too: it is printed only through `quoted`, so that it
cannot give the runner a command.

It does not judge the code: a pull request that weakens a test passes here, and whoever merges it has to see that.
"""
import json
import os
import subprocess
import sys
import time

WORKFLOW = "ci.yml"
# Files and folders, from the root of the repository: the workflows, their scripts, what says which run counts as a test.
# `target` is no part of the repository: a file there could stand in for the list of tests that the build writes.
PROTECTED = (".github", ".gstack", "crates/kernel/test_all.py", "crates/kernel/bench", "target")
# In any folder: git, cargo, rustup and kache obey them, for example a program that runs in place of every test, or a
# foreign store of compiled ones.
PROTECTED_NAMES = (".cargo", ".clippy.toml", ".gitattributes", ".kache.toml", ".rustfmt.toml", "clippy.toml",
                   "rust-toolchain", "rust-toolchain.toml", "rustfmt.toml")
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


def merged(base, head):
    """The tree that `ci` tests: the pull request merged into its base."""
    try:
        return run("git", "merge-tree", "--write-tree", "--no-messages", base, head).split()[0]
    except subprocess.CalledProcessError as error:
        if error.returncode == 1:
            raise ValueError("it conflicts with its base, resolve that and push again") from error
        raise


def tampered(base, head):
    """The protected files that the pull request changes itself, or that its merge changes: where main has moved a
    file into a protected folder, git carries a change of the old file over to the new one."""
    starts = run("git", "merge-base", "--all", base, head).split()
    if not starts:
        raise ValueError("no common commit")
    pairs = [(start, head) for start in starts] + [(base, merged(base, head))]
    return sorted({path for old, new in pairs for path in changed(old, new) if is_protected(path)})


def runs_of(head):
    """The runs of the tests for exactly this commit."""
    reply = json.loads(run(
        "gh", "api", "-X", "GET", f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/workflows/{WORKFLOW}/runs",
        "-f", f"head_sha={head}", "-f", "event=pull_request", "-f", "per_page=100"))
    return [r for r in reply["workflow_runs"] if r["head_sha"] == head]


def start_tests(head):
    """The numbers of the runs it approved, none when all of them run already. ValueError without any run, and when
    several wait: GitHub does not say which pull request a run is for, and one may have another base."""
    end = time.monotonic() + WAIT_S
    while True:
        runs = runs_of(head)
        waiting = [r["id"] for r in runs if r["conclusion"] == "action_required"]
        if waiting or time.monotonic() >= end:
            break
        time.sleep(5)
    if not runs:
        raise ValueError("GitHub has not created their run yet, repeat this check")
    if len(waiting) > 1:
        raise ValueError("several runs wait for this commit")
    for number in waiting:
        run("gh", "api", "-X", "POST", f"repos/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{number}/approve")
    return waiting


def quoted(text):
    """Plain ASCII on one line. The runner takes `::` at the start of a line as a command, and `##[` anywhere."""
    return ascii(text).replace("##[", "##\\x5b")


def reason(error):
    return quoted(getattr(error, "stderr", "") or str(error))


def by_hand(number):
    """`judge` for an open pull request to main. One from a branch of this repository needs no guard and passes."""
    repository = os.environ["GITHUB_REPOSITORY"]
    pull = json.loads(run("gh", "api", f"repos/{repository}/pulls/{int(number)}"))
    if pull["state"] != "open" or pull["base"]["ref"] != "main":
        print("::error::This is no open pull request to main.")
        return 1
    base, head = pull["base"]["sha"], pull["head"]["sha"]
    if (pull["head"]["repo"] or {}).get("full_name") == repository:
        print("This pull request comes from this repository: nothing to check.")
        code = 0
    else:
        run("git", "fetch", "--quiet", "--no-tags", "--no-recurse-submodules", "origin", base, head)
        code = judge(base, head)
    log = f"https://github.com/{repository}/actions/runs/{os.environ['GITHUB_RUN_ID']}"
    run("gh", "api", "-X", "POST", f"repos/{repository}/check-runs", "-f", "name=guard", "-f", f"head_sha={head}",
        "-f", "status=completed", "-f", f"conclusion={'failure' if code else 'success'}", "-f", f"details_url={log}")
    return code


def main(args):
    if args[0] == "--pull-request":
        return by_hand(args[1])
    if args[0] == "--dry-run":
        return judge(*args[1:], dry_run=True)
    return judge(*args)


def judge(base, head, dry_run=False):
    """0 when the pull request may be tested, and its tests are started unless `dry_run`."""
    try:
        found = tampered(base, head)
    except (subprocess.CalledProcessError, ValueError) as error:
        print(f"::error::Cannot tell what this pull request changes ({reason(error)}). The tests do not start.")
        return 1
    if found:
        print("This pull request changes files that decide how the tests run:")
        for path in found:
            print(f"- {quoted(path)}")
        print("::error::The tests do not start by themselves: this pull request changes files that decide how they run "
              "(listed in the log). A maintainer has to check these changes first and can then start the tests by hand.")
        return 1
    print("The files that decide how the tests run are untouched.")
    if dry_run:
        return 0
    try:
        runs = start_tests(head)
    except (subprocess.CalledProcessError, ValueError) as error:
        print(f"::error::The tests could not be started, a maintainer has to do it by hand: {reason(error)}")
        return 1
    for number in runs:
        print(f"Started the tests: https://github.com/{os.environ['GITHUB_REPOSITORY']}/actions/runs/{number}")
    if not runs:
        print("No run waits for an approval: the tests run already.")
    return 0


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    sys.exit(main(sys.argv[1:]))
