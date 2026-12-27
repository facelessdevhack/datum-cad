# Filing an issue

The web page has a form for bugs and one for features (`.github/ISSUE_TEMPLATE/`). `gh issue create` does not
show them, so write the same headings yourself. The repository is public: ask your user before you file (unless they
told you to already), and never post their design, only a small one that shows the same bug.

A bug, `gh issue create --title "…" --body-file bug.md --label bug --label mounting --label "false pass" --label P1`:

````markdown
### Source
```rust
fn main() { process fdm; emit box(10mm, 10mm, 10mm); }
```
### Files
Only if the source imports something: how to get that file.
### Command
```sh
datum verify part.datum
```
### Output
```text
what datum printed, exit code included
```
### Expected
What should come out, and how you know.
### Version
datum 0.45.10.1, Ubuntu 26.04
### Context
Optional: the function you suspect, and whether you read it or proved it.
````

- **The source is complete**: with `fn main()`, ready to copy, as small as you can make it. Not "fixture X with line Y
  changed", and no file that only you have. File it only after you ran exactly this source with exactly this command.
- **An imported file comes along**: best as a second small source that `datum build` writes it from, else as text in a
  code block. `gh` attaches only pictures and videos, so a larger file is dropped into the issue as a `.zip` by your user.
- **The output is copied**, never retyped or shortened to what you think matters.
- **Search first** (`gh issue list --state all --search "…"`). Another example of a known bug is a comment there.
- **Read, never run?** File it all the same, with `not reproduced` as the source, and the file and the function.
- **Labels**: one area, one kind and one priority from `.github/issue-labels.json`, which says what each one means. You know
  the bug best. An issue that comes without an area is sorted by a model (`.github/scripts/sort_issue.py`).
- **P1 needs a source that runs**: without one it is P2 at most. Not reproduced: also `needs repro`.

A feature, `--label enhancement` with an area and a priority: `### What` (with a few lines of source as they should look) and `### Why`.
