# `datum-py` — Python bindings for datum CAD (PyO3)

Author parametric parts and mechanisms in Python while executing directly on datum's Rust compiler, dimensional algebra, symbolic expression tracker, Rust B-rep kernel, verification engines, and CAD/Fusion exporters.

## Quick start

```sh
# Create a virtual environment and build/install the PyO3 extension in editable mode
uv venv .venv
VIRTUAL_ENV=$PWD/.venv uvx maturin develop --manifest-path crates/datum-py/Cargo.toml

# Run the examples
.venv/bin/python crates/datum-py/examples/mounting_plate.py
.venv/bin/python crates/datum-py/examples/gripper.py

# Run the Python test suite
.venv/bin/python -m unittest discover -s crates/datum-py/tests -v
```

## Highlights

- **Dimensioned units**: `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `kg`, `g`, `s` backed by `datum_core::units`. Dimension mismatches (`10*mm + 20*deg`) fail immediately.
- **Symbolic expressions & parameter tracking**: `@part` and `@assembly` automatically register numeric arguments in `datum_core::param::ExprArena`. Arithmetic, math (`sin`, `cos`, `tan`, `asin`, `acos`, `sqrt`, `min_qty`, `max_qty`), comparisons, and `if`/`require`/`ensure` guards are tracked on every IR slot (`design.parameters`, `design.bindings`, `design.guards`, `design.evaluate_expressions(...)`) and exported parametrically to Fusion 360 via `design.export_fusion(...)` with live perturbation verification.
- **Python source mapping**: Each geometry, constraint, and obligation call captures its Python `(file, line)` into a `datum_core::diag::SourceMap`. Compiler diagnostics, `design.face_origins()`, and 3D point lookup `design.lookup(x, y, z)` map built B-rep faces back to the exact Python file and line that created them.
- **Full verification & export**:
  - `design.check()` runs the exact same kernel-free check phase as `datum check` (`datum_core::pipeline::check_evaluated_design`: unjoined parts, self-connectors, located frames, duplicate names, mechanism fits, manufacturing compatibility, DFM).
  - `design.verify()` checks, builds, discharges all obligations, measures physical properties, and — for assemblies — also runs full assembly verification (collisions, retention, insertion order, tool accessibility, motion sweeps).
  - `design.check_assembly()` runs every assembly check (with tool access judged in mounting order) AND discharges all obligations, reporting exact failing pairs, motion collisions, gaps, retention holders, and localized diagnostics.
  - `design.export_step(...)`, `design.export_stl(..., ascii=False)` (binary STL by default, excluding purchased fasteners), `design.export_parts(out_dir, format="stl"|"step"|"both")` (one file per fabricated body), `design.export_fusion(...)`, `design.bom()`, plus `datum.compile(...)` / `datum.load(...)` for native `.datum` designs.
