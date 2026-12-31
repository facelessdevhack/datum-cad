# `datum-py` — Python bindings for datum CAD (PyO3), experimental

Call `.datum` modules directly from Python, author parametric parts and mechanisms in Python, verify geometry and full-range assembly motion, and bridge directly into NumPy, Trimesh, PyVista, B-rep tools, and STEP/STL/Fusion pipelines — all executing on datum's Rust compiler and B-rep kernel.

To test, measure and export `.datum` designs: **[`docs/PYTHON.md`](../../docs/PYTHON.md)**. Parts written in Python, meshes and exact geometry: **[`docs/PYTHON_AUTHORING.md`](../../docs/PYTHON_AUTHORING.md)**. `datum.help(name)` answers for every public name.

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

- **Call `.datum` functions directly from Python**: Load any `.datum` file or source string with `datum.import_datum(path)` / `datum.module_from_source(src)` and call individual math, helper, part, or assembly functions (`mod.my_part(width=50*mm)`) without needing a `main()`/`emit`. Ideal for `pytest` verification sweeps and Python workflows.
- **In-memory geometry interop (no temp files)**:
  - **NumPy / Trimesh / PyVista**: `design.mesh()` and `design.meshes()` expose zero-copy PEP 3118 `ArrayBuffer` arrays (`vertices`, `normals`, `triangles`, `triangle_face_ids`) plus per-face and per-edge geometric metadata.
  - **Exact analytic + NURBS B-rep**: `design.brep()` returns the kernel-neutral exact B-rep topology (`solids`, `shells`, `faces`, `edges`, `vertices`) preserving analytic surfaces and rational B-splines.
  - **In-memory CAD exchange**: `design.to_step_bytes()`, `design.to_step_str()`, and `design.to_stl_bytes()` feed directly into CadQuery, build123d, OCCT, or web services.
- **Ergonomic, fully typed Python CAD API**:
  - Positional and keyword arguments everywhere (`cylinder(radius=5*mm, height=20*mm)`, `move(s, dz=10*mm)`, `rotate(s, axis=(0, 0, 1), angle=90*deg)`, `mirror(s, (1, 0, 0))`).
  - Complete PEP 561 type stubs (`__init__.pyi` + `py.typed`) and interactive `datum.help(topic)` (covering every API symbol, category, and `[Exxxx]` diagnostic code).
- **Dimensioned units & symbolic parameter tracking**: `mm`, `cm`, `m`, `inch`, `deg`, `rad`, `N`, `kN`, `MPa`, `GPa`, `kg`, `g`, `s` backed by `datum_core::units`. `@part` and `@assembly` track symbolic expressions, `if` branches, and `require`/`ensure` guards on every IR slot (`design.parameters`, `design.bindings`, `design.guards`, `design.evaluate_expressions(...)`) for parametric Fusion 360 export (`design.export_fusion(...)`).
- **Python source mapping & full verification**: Diagnostics, `design.face_origins()`, and 3D point lookup `design.lookup(x, y, z)` point to the exact Python `file:line`. `design.check()`, `design.verify()`, and `design.check_assembly()` run the same static checks, obligation discharge, collision detection, retention, insertion-order, tool-accessibility, and full-range motion-sweep engines as the `datum` CLI.
