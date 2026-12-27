# CLAUDE.md

**[`AGENTS.md`](AGENTS.md) is the entry for agents. Read it first: it is short and says where everything is.**

- Writing `.datum`: [`docs/QUICKSTART.md`](docs/QUICKSTART.md), and [`docs/MECHANISMS.md`](docs/MECHANISMS.md) for machines. Then
  `datum help <name>` instead of reading the manuals from start to end.
- Changing the compiler: [`docs/COMPILER.md`](docs/COMPILER.md) (module map, build and test, regression contracts).

The most critical project gates, restated inline so they are never missed:

## Gates (must pass before landing)

```sh
cargo test --workspace                 # full test suite
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings   # browser-only viewer code
```

CI runs all of them on every pull request. Do not run the full suite locally: run the tests of
what you changed, push, and wait for the check `passed`.

## Invariants (preserve in every change)

- **Determinism** — same source ⇒ same result. Iteration uses `Vec` / `BTreeMap`,
  never `HashMap`.
- **Total, fuel-limited evaluator** — no I/O, no unbounded loop; a runaway is the
  compile error `E0300`, never a hang. This is the untrusted-AI sandbox property.
- **No silent failures** — every error is a localized E-code with a source span,
  never a panic / `unwrap` on a production path.

See [`docs/COMPILER.md`](docs/COMPILER.md#project-invariants) for the rest (including the same-IR invariant and how to
build the on-demand Rust API docs).
