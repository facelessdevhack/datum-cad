# Contributing

Bug reports and pull requests are welcome. datum is early: the language and the output formats still change.

- **A bug or a wish:** open an [issue](https://github.com/hlvs-apps/datum-cad/issues/new/choose). A small, complete
  source that shows the bug is worth the most. Agents read [docs/FILING_ISSUES.md](docs/FILING_ISSUES.md).
- **A security hole:** not in an issue. See [SECURITY.md](SECURITY.md).
- **More than a small repair:** open an issue first and say what you plan, so that nobody builds it twice.

## Your change

[docs/BUILDING.md](docs/BUILDING.md) says how to build datum, [docs/COMPILER.md](docs/COMPILER.md) where everything is
and which [invariants](docs/COMPILER.md#project-invariants) every change keeps. Before you send it:

```sh
cargo fmt --all
cargo clippy --all-targets -- -D warnings
cargo test -p datum-cli --test cli_ride    # the tests of what you changed, not all of them
```

- One pull request, one matter.
- A repair brings a test that fails without it. Its expected value does not come from the code it tests.
- A new error code is documented in [docs/ERRORS.md](docs/ERRORS.md) in the same change.
- Leave `VERSION` and `CHANGELOG.md` alone: they are written when the change is merged.

## Work with an AI agent

We encourage it. Most of datum is written with agents, and the repository is set up for them: point yours at
[AGENTS.md](AGENTS.md), and it finds the rest. What gives good changes:

- Take a current, strong model and guide it: say what should be true at the end, and have it prove that with a test.
- Let it reproduce the bug first, and repair the cause, not only the one example.
- Have a second model, or a fresh session, look for mistakes in the result.
- You do not have to read every line yourself. Tests and reviews carry the proof, so say what was tested and what not.

## Licence

By sending a pull request you confirm that you may give us this work, and that it is published under the licence of the
part it belongs to: the [MIT licence](LICENSE), or for the geometry kernel in `crates/kernel` the
[LGPL 2.1 with the Open CASCADE exception](crates/kernel/NOTICE). You keep the copyright on your work, and there is
nothing to sign.

Everybody here follows the [code of conduct](CODE_OF_CONDUCT.md).
