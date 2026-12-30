# AGENTS.md — datum CAD agent guide

datum CAD is a **compiler-style CAD DSL**: a part or a machine is deterministic source code, and a
compiler rejects malformed designs with localized errors, the way `rustc` does. It then measures the built
geometry: collisions, motion over its whole range, mounting order, strength.

| You want to | Read |
| --- | --- |
| **write `.datum` source** (the common case) | **[`docs/QUICKSTART.md`](docs/QUICKSTART.md)**, 5 KB. Parts that move, or are screwed or sprung: [`docs/MECHANISMS.md`](docs/MECHANISMS.md) too. Then write. |
| **test, measure or export a design from Python**: many sizes, numbers, a test suite | [`docs/PYTHON.md`](docs/PYTHON.md), 7 KB |
| **show the design to your user** and hear what they say about it | [`docs/VIEWER_AGENT.md`](docs/VIEWER_AGENT.md) |
| **change the compiler** (Rust) | [`docs/COMPILER.md`](docs/COMPILER.md), and the gates and invariants below |
| **report a bug** or ask for a feature | [`docs/FILING_ISSUES.md`](docs/FILING_ISSUES.md) |

## Writing datum source

**The compiler is the judge.** Treat your own output as untrusted code: write, run `datum check`, read
the `[Exxxx]` code, repair, repeat. Do not invent syntax: a form that is not in the docs does not exist.

```
write .datum  →  datum check <path>  →  exit 0  →  datum verify / datum assembly / datum build
                        ↑                nonzero →  read the [Exxxx] and its place
                        └── repair the smallest thing ←  datum help Exxxx
```

**Do not read the manuals from start to end.** They are long (`LANGUAGE.md` alone has 390 KB) and are
built into the program. Ask for what you need:

```sh
datum help builtins              # every builtin with its signature, 7 KB
datum help compression_spring    # one of them: signature, rules
datum help E0422                 # an error code: what fires it, the fix
datum help assembly              # a command
```

Without a terminal, or run by an agent, datum prints plain text without colours and drawings. `--brief`
(on `check`, `build`, `verify`, `assembly`, `export`) leaves out what passed and keeps every failure,
warning and measured requirement; `--json` prints the same as JSON Lines. Use `--brief` on assemblies: a full report
can be hundreds of KB. See [`docs/CLI.md`](docs/CLI.md).

The Rust API docs (rustdoc) describe the compiler's insides. They do not help with writing datum.

### Exit codes

| Code | Meaning |
| --- | --- |
| `0` | Accepted, and everything that was to be measured was measured and passed. |
| `1` | Rejected, or a measured failure (obligation, collision, loose part). **Fix the design.** |
| `2` | Wrong invocation: missing file, ambiguous `-o`, wrong option. **Fix the command.** |
| `3` | INDETERMINATE: something could not be measured, or no way in was found for a part. **Not a pass**, and no proven error either. |

## Working on the compiler

The module map, how to build and test, and the regression contracts are in
[`docs/COMPILER.md`](docs/COMPILER.md). Gates, all of which CI runs on every pull request:

```sh
cargo test --workspace
cargo clippy --all-targets -- -D warnings
cargo clippy -p datum-view --target wasm32-unknown-unknown -- -D warnings
```

Run only the tests of what you changed on your machine. Invariants
([in full](docs/COMPILER.md#project-invariants)):

- **Determinism**: same source, same result.
- **Total evaluator**: no I/O, no unbounded loop, everything paid for in fuel (`E0300`).
- **No silent failures**: every error is an E-code with a source span, never a panic or `unwrap`.
- **Comments**: only units, frames and what a caller must know. A claim about behaviour, a limit or an
  input becomes a test whose expected value does not come from the code, or is left out.
- **Every code is documented** in `docs/ERRORS.md`, in the same change.
- **Same IR**: new surface syntax lowers to the existing IR.

## Doc index

| Doc | For |
| --- | --- |
| [`docs/QUICKSTART.md`](docs/QUICKSTART.md) | **Start here to write datum**: solids, limits, commands. `datum help quickstart` |
| [`docs/MECHANISMS.md`](docs/MECHANISMS.md) | Assemblies, joints, bolts, springs in short. `datum help mechanisms` |
| [`docs/AUTHORING.md`](docs/AUTHORING.md) | The author's manual: idioms and patterns that compile, one chapter per topic. |
| [`LANGUAGE.md`](LANGUAGE.md) | The full reference: grammar, types, every builtin signature. |
| [`docs/ERRORS.md`](docs/ERRORS.md) | Every `E` / `W` / `D` / `N` code, the condition that fires it, and the fix. |
| [`docs/CLI.md`](docs/CLI.md) | Every command and option, output forms, exit codes in detail. |
| [`docs/PYTHON.md`](docs/PYTHON.md) | The Python module: test, measure and export `.datum` designs. |
| [`docs/PYTHON_AUTHORING.md`](docs/PYTHON_AUTHORING.md) | Installing it, parts written in Python, meshes and exact geometry for other libraries. |
| [`docs/MATERIALS.md`](docs/MATERIALS.md) | Material properties and FDM process defaults, each with its source. |
| [`docs/VIEWER_AGENT.md`](docs/VIEWER_AGENT.md) | The viewer for the agent: `datum mcp`, its tools, how messages arrive. |
| [`docs/VIEWER.md`](docs/VIEWER.md) | The viewer for the person in front of it: mouse, touch, measuring, exploding. |
| [`docs/BUILDING.md`](docs/BUILDING.md) | Building datum from source, and connecting it to an agent. |
| [`docs/COMPILER.md`](docs/COMPILER.md) | Working on the compiler: module map, tests, contracts, invariants. |
| [`docs/FILING_ISSUES.md`](docs/FILING_ISSUES.md) | What an issue must contain, and its labels. |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) · [`SECURITY.md`](SECURITY.md) | What a pull request from outside needs. Reporting a security hole. |
| [`docs/targets/FUSION.md`](docs/targets/FUSION.md) · [`MODEL.md`](docs/targets/MODEL.md) · [`JOINTS.md`](docs/targets/JOINTS.md) | The Autodesk Fusion export and `datum fusion-push`, the neutral model behind `--target`, joints of an exported assembly. |
| [`docs/design/flexible-parts-springs.md`](docs/design/flexible-parts-springs.md) | How springs are modelled and proven (for authoring: [LANGUAGE.md §9.6](LANGUAGE.md#96-springs)). |
| [`docs/GRIPPER.md`](docs/GRIPPER.md) | How an LLM built `examples/gripper.datum`, and what was caught by whom. |
| [`README.md`](README.md) · [`VISION.md`](VISION.md) · [`CHANGELOG.md`](CHANGELOG.md) · [`TODOS.md`](TODOS.md) | What datum is, where it is going, what changed, what is open. |
