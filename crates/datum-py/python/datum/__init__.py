"""Ergonomic Python frontend for datum CAD (backed by Rust via PyO3)."""

from __future__ import annotations

import functools
import inspect
from typing import Any, Callable

from . import _native
from ._native import (
    AssemblyReport,
    BomItem,
    CheckReport,
    Condition,
    Design,
    DiagnosticInfo,
    FaceOriginInfo,
    FusionExportResult,
    GuardInfo,
    Interface,
    LookupHit,
    Measurements,
    MetricExpr,
    ObligationOutcome,
    ObligationSpec,
    OriginStepInfo,
    ParamInfo,
    Path,
    Profile,
    Quantity,
    SlotBinding,
    Solid,
    StandardPart,
    ThroughHole,
    VerifyReport,
)

# ---------------------------------------------------------------------------
# Physical unit constants
# ---------------------------------------------------------------------------

mm = _native.unit(1.0, "mm")
cm = _native.unit(1.0, "cm")
m = _native.unit(1.0, "m")
inch = _native.unit(1.0, "inch")
deg = _native.unit(1.0, "deg")
rad = _native.unit(1.0, "rad")
N = _native.unit(1.0, "N")
kN = _native.unit(1.0, "kN")
MPa = _native.unit(1.0, "MPa")
GPa = _native.unit(1.0, "GPa")
t = _native.unit(1.0, "t")
kg = _native.unit(1.0, "kg")
g = _native.unit(1.0, "g")
s = _native.unit(1.0, "s")
count = _native.unit(1.0, "count")

# ---------------------------------------------------------------------------
# Symbolic math & parameters
# ---------------------------------------------------------------------------

sin = _native.sin
cos = _native.cos
tan = _native.tan
asin = _native.asin
acos = _native.acos
sqrt = _native.sqrt
min_qty = _native.min_qty
max_qty = _native.max_qty
param = _native.param


# ---------------------------------------------------------------------------
# Interface signature helpers
# ---------------------------------------------------------------------------


class Signature:
    """Typed mating interface signature passed to :func:`provide`."""

    def __init__(self, kind: str, **fields: Any) -> None:
        self.kind = kind
        self.fields = fields

    def __repr__(self) -> str:
        items = ", ".join(f"{k}={v!r}" for k, v in self.fields.items())
        return f"{self.kind}({items})"


def Bore(d: Quantity, fit: str) -> Signature:
    """Press/clearance-fit bore signature (`Bore { d, fit }`)."""
    return Signature("Bore", d=d, fit=fit)


def Shaft(d: Quantity, fit: str) -> Signature:
    """Press/clearance-fit shaft signature (`Shaft { d, fit }`)."""
    return Signature("Shaft", d=d, fit=fit)


def GearMesh(module: Quantity, pa: Quantity, teeth: Quantity | int) -> Signature:
    """Involute gear mesh signature (`GearMesh { module, pa, teeth }`)."""
    return Signature("GearMesh", module=module, pa=pa, teeth=teeth)


# ---------------------------------------------------------------------------
# Geometry primitives, profiles, paths, booleans & transforms
# ---------------------------------------------------------------------------


def box(dx: Quantity, dy: Quantity, dz: Quantity) -> Solid:
    """Axis-aligned box with min corner at `(0, 0, 0)` and extents `(dx, dy, dz)`."""
    return _native.make_box(dx, dy, dz)


def centered_box(dx: Quantity, dy: Quantity, dz: Quantity) -> Solid:
    """Box centered in X and Y with base at `Z = 0`."""
    return _native.make_move(_native.make_box(dx, dy, dz), -dx / 2, -dy / 2, 0 * mm)


def cylinder(diameter: Quantity, height: Quantity) -> Solid:
    """Right circular cylinder on `+Z` with base centered at `(0, 0, 0)`."""
    return _native.make_cylinder(diameter, height)


def cone(base_diameter: Quantity, top_diameter: Quantity, height: Quantity) -> Solid:
    """Right circular cone or frustum on `+Z`."""
    return _native.make_cone(base_diameter, top_diameter, height)


def sphere(diameter: Quantity) -> Solid:
    """Solid sphere centered at `(0, 0, 0)`."""
    return _native.make_sphere(diameter)


def revolve(
    first: Any,
    second: Any,
    third: Any = None,
) -> Solid:
    """Revolve either `(profile, angle[, axis_offset])` or `(width, height, angle)`."""
    if isinstance(first, Profile):
        return _native.make_revolve_profile(first, second, third)
    if third is None:
        raise TypeError("revolve(width, height, angle) requires 3 arguments")
    return _native.make_revolve_rect(first, second, third)


def spur_gear(
    module: Quantity,
    teeth: Quantity | int,
    pressure_angle: Quantity = 20 * deg,
    width: Quantity = 10 * mm,
) -> Solid:
    """Involute spur gear."""
    return _native.make_gear(module, teeth, pressure_angle, width, None)


def helical_gear(
    module: Quantity,
    teeth: Quantity | int,
    pressure_angle: Quantity = 20 * deg,
    width: Quantity = 10 * mm,
    helix_angle: Quantity = 15 * deg,
) -> Solid:
    """Involute helical gear."""
    return _native.make_gear(module, teeth, pressure_angle, width, helix_angle)


def hole(
    diameter: Quantity,
    depth: Quantity | None = None,
    at: tuple[Quantity, Quantity] | tuple[Quantity, Quantity, Quantity] = (0 * mm, 0 * mm),
    z: Quantity | None = None,
) -> Solid | ThroughHole:
    """Cylindrical hole cutter positioned at `at=(x, y)` (or `(x, y, z)`).

    When `depth` and `z` are omitted, returns a :class:`ThroughHole` that automatically
    sizes its cutter to clear the full Z extent of the solid it is subtracted from
    (`plate - hole(...)` or `cut(plate, hole(...))`), regardless of thickness, while
    remaining symbolic in `diameter`, `at`, and the target's height.
    """
    if depth is None and z is None and len(at) == 2:
        x, y = at
        return _native.make_through_hole(diameter, x, y)
    if depth is None:
        h = 2000 * mm
        z0 = -1000 * mm if z is None else z
    else:
        h = depth
        z0 = (-1 * mm) if z is None else z
    if len(at) == 3:
        x, y, z0 = at
    else:
        x, y = at
    cyl = _native.make_cylinder(diameter, h)
    return _native.make_move(cyl, x, y, z0)


# Profiles
rect_profile = _native.make_rect_profile
circle_profile = _native.make_circle_profile
ellipse_profile = _native.make_ellipse_profile
regular_profile = _native.make_regular_profile
rounded_rect_profile = _native.make_rounded_rect_profile
polygon_profile = _native.make_polygon_profile
offset_profile = _native.make_offset_profile
fillet_profile = _native.make_fillet_profile

# Paths
arc_path = _native.make_arc_path
helix_path = _native.make_helix_path


def point_path(
    points: list[tuple[Quantity, Quantity, Quantity]],
    up: tuple[float, float, float] | None = None,
) -> Path:
    """Open smooth interpolating spline path through 3D points."""
    return _native.make_point_path(points, up, False)


def closed_point_path(
    points: list[tuple[Quantity, Quantity, Quantity]],
    up: tuple[float, float, float] | None = None,
) -> Path:
    """Closed smooth interpolating spline path through 3D points."""
    return _native.make_point_path(points, up, True)


# Extrude / Sweep / Loft
extrude = _native.make_extrude
sweep = _native.make_sweep
loft = _native.make_loft

# Booleans & Transforms
cut = _native.make_cut
cut_opt = _native.make_cut_opt
intersect = _native.make_intersect


def fuse(*solids: Solid) -> Solid:
    """Boolean weld of two or more solids into one connected body."""
    if len(solids) == 1 and isinstance(solids[0], (list, tuple)):
        solids = tuple(solids[0])
    return _native.make_fuse(list(solids))


def union(*solids: Solid) -> Solid:
    """Multi-body compound grouping one or more solids."""
    if len(solids) == 1 and isinstance(solids[0], (list, tuple)):
        solids = tuple(solids[0])
    return _native.make_union(list(solids))


move = _native.make_move
rotate = _native.make_rotate
mirror = _native.make_mirror
bore_hole = _native.make_bore_hole
fillet = _native.make_fillet
chamfer = _native.make_chamfer
fillet_in = _native.make_fillet_in
chamfer_in = _native.make_chamfer_in
shell = _native.make_shell
linear_pattern = _native.make_linear_pattern
circular_pattern = _native.make_circular_pattern

# Standard (purchased) parts
cap_screw = _native.make_cap_screw
hex_nut = _native.make_hex_nut
ball_bearing = _native.make_ball_bearing
plain_washer = _native.make_plain_washer


# ---------------------------------------------------------------------------
# Interfaces, connectors, mechanisms & assemblies
# ---------------------------------------------------------------------------


def provide(
    solid: Solid,
    face_name: str,
    signature: Signature,
    locator: Solid | None = None,
) -> Interface:
    """Attach a typed mating interface (and optional locator frame) to `solid`."""
    if not isinstance(signature, Signature):
        raise TypeError("signature must be created via Bore(...), Shaft(...), GearMesh(...), or Signature(...)")
    return _native.make_provide(solid, face_name, signature.kind, signature.fields, locator)


connect = _native.make_connect
bolt = _native.make_bolt
glue = _native.make_glue
nest = _native.make_nest
bayonet = _native.make_bayonet
pivot = _native.make_pivot
slide = _native.make_slide
rail = _native.make_rail
rest = _native.make_rest


def assembly(*parts: Solid, **named_parts: Solid) -> Solid:
    """Compose parts into a connector-positioned assembly.

    Parts may be passed positionally (`assembly(body, left, right)`) or with explicit
    member names (`assembly(body=body, left=left, right=right)`).
    """
    all_parts: list[Solid] = list(parts)
    names: list[str | None] = [None] * len(parts)
    for k, v in named_parts.items():
        all_parts.append(v)
        names.append(k)
    return _native.make_assembly(all_parts, names)


# ---------------------------------------------------------------------------
# Metadata, constraints & obligations
# ---------------------------------------------------------------------------

process = _native.set_default_process
require = _native.record_require
ensure = _native.record_ensure
clearance = _native.metric_clearance
interference = _native.metric_interference
volume = _native.metric_volume
mass = _native.metric_mass
weight = _native.metric_weight
obligation = _native.record_obligation


# ---------------------------------------------------------------------------
# Context manager & @part / @assembly decorators
# ---------------------------------------------------------------------------


class DesignContext:
    """Explicit context manager for building a :class:`Design` without a decorator."""

    def __init__(self, name: str = "design") -> None:
        self.name = name
        self._active = False
        self.design: Design | None = None

    def __enter__(self) -> DesignContext:
        _native.begin_design(self.name)
        self._active = True
        return self

    def finish(self, root: Solid) -> Design:
        if not self._active:
            raise RuntimeError("DesignContext is not active")
        self._active = False
        self.design = _native.finish_design(root, None)
        return self.design

    def __exit__(self, exc_type: Any, exc_val: Any, exc_tb: Any) -> None:
        if self._active:
            self._active = False
            _native.abort_design()


def _is_numeric_param(val: Any) -> bool:
    if isinstance(val, bool):
        return False
    return isinstance(val, (Quantity, int, float))


def _make_design_wrapper(fn: Callable[..., Any], *, is_assembly_fn: bool) -> Callable[..., Design]:
    sig = inspect.signature(fn)
    fn_name = fn.__name__

    def _run_once(
        bound_args: inspect.BoundArguments,
        explicit_names: set[str],
        attach_re_eval: bool,
    ) -> Design:
        _native.begin_design(fn_name)
        try:
            call_kwargs: dict[str, Any] = {}
            for pname, pval in bound_args.arguments.items():
                pinfo = sig.parameters[pname]
                if _is_numeric_param(pval):
                    default_val = (
                        pinfo.default
                        if pinfo.default is not inspect.Parameter.empty
                        and _is_numeric_param(pinfo.default)
                        else None
                    )
                    call_kwargs[pname] = _native.param(
                        pname,
                        pval,
                        default=default_val,
                        description=None,
                        pinned=(pname in explicit_names),
                    )
                else:
                    call_kwargs[pname] = pval

            result = fn(**call_kwargs)
            if is_assembly_fn and isinstance(result, (tuple, list)):
                root = assembly(*result)
            elif isinstance(result, Solid):
                root = result
            else:
                raise TypeError(
                    f"@{('assembly' if is_assembly_fn else 'part')} function `{fn_name}` "
                    f"must return a Solid (or tuple of Solids for @assembly), got {type(result).__name__}"
                )

            re_eval_cb = None
            if attach_re_eval:
                def _re_eval(overrides: dict[str, Quantity]) -> Design:
                    new_bound = sig.bind_partial(**bound_args.arguments)
                    for k, v in overrides.items():
                        if k in sig.parameters:
                            new_bound.arguments[k] = v
                    new_bound.apply_defaults()
                    return _run_once(
                        new_bound,
                        explicit_names | set(overrides.keys()),
                        attach_re_eval=False,
                    )

                re_eval_cb = _re_eval

            return _native.finish_design(root, re_eval_cb)
        except BaseException:
            _native.abort_design()
            raise

    @functools.wraps(fn)
    def wrapper(*args: Any, **kwargs: Any) -> Design:
        explicit = sig.bind_partial(*args, **kwargs)
        explicit_names = set(explicit.arguments.keys())
        bound = sig.bind(*args, **kwargs)
        bound.apply_defaults()
        return _run_once(bound, explicit_names, attach_re_eval=True)

    # Also expose `.solid(*args, **kwargs)` to call the underlying modeling function
    # directly inside a parent `@part` or `@assembly` context!
    wrapper.solid = fn  # type: ignore[attr-defined]
    return wrapper


def part(fn: Callable[..., Any]) -> Callable[..., Design]:
    """Decorator turning a Python modeling function into a parametric datum part.

    Numeric parameters become tracked symbolic expressions in datum's `ExprArena`.
    Calling the decorated function returns a :class:`Design` supporting `.check()`,
    `.verify()`, `.measure()`, `.export_step()`, `.export_stl()`, `.export_fusion()`,
    `.face_origins()`, and `.lookup(x, y, z)`.
    """
    return _make_design_wrapper(fn, is_assembly_fn=False)


def assembly_fn(fn: Callable[..., Any]) -> Callable[..., Design]:
    """Decorator turning a Python function into a parametric datum assembly."""
    return _make_design_wrapper(fn, is_assembly_fn=True)


# Alias `@assembly` — Wait: `assembly(...)` is ALSO a function that combines solids!
# Let's support BOTH:
#   @assembly
#   def gripper(opening=30*mm): ...
# AND:
#   return assembly(body, left, right)
# Dispatching cleanly on whether a single callable was passed!
_combine_assembly = assembly


def assembly(*args: Any, **kwargs: Any) -> Any:  # type: ignore[misc]
    """Use either as `@assembly` decorator on a function OR `assembly(a, b, ...)` to compose solids."""
    if len(args) == 1 and not kwargs and callable(args[0]) and not isinstance(args[0], Solid):
        return _make_design_wrapper(args[0], is_assembly_fn=True)
    return _combine_assembly(*args, **kwargs)


# ---------------------------------------------------------------------------
# Native `.datum` interop
# ---------------------------------------------------------------------------

compile = _native.compile_datum
load = _native.load_datum

__all__ = [
    # Types
    "Quantity",
    "Condition",
    "Solid",
    "ThroughHole",
    "Profile",
    "Path",
    "Interface",
    "StandardPart",
    "MetricExpr",
    "ObligationSpec",
    "Design",
    "DiagnosticInfo",
    "CheckReport",
    "ObligationOutcome",
    "Measurements",
    "VerifyReport",
    "AssemblyReport",
    "ParamInfo",
    "SlotBinding",
    "GuardInfo",
    "OriginStepInfo",
    "FaceOriginInfo",
    "LookupHit",
    "FusionExportResult",
    "BomItem",
    # Units
    "mm",
    "cm",
    "m",
    "inch",
    "deg",
    "rad",
    "N",
    "kN",
    "MPa",
    "GPa",
    "t",
    "kg",
    "g",
    "s",
    "count",
    # Math & params
    "sin",
    "cos",
    "tan",
    "asin",
    "acos",
    "sqrt",
    "min_qty",
    "max_qty",
    "param",
    # Signatures
    "Signature",
    "Bore",
    "Shaft",
    "GearMesh",
    # Primitives
    "box",
    "centered_box",
    "cylinder",
    "cone",
    "sphere",
    "revolve",
    "spur_gear",
    "helical_gear",
    "hole",
    # Profiles & paths
    "rect_profile",
    "circle_profile",
    "ellipse_profile",
    "regular_profile",
    "rounded_rect_profile",
    "polygon_profile",
    "offset_profile",
    "fillet_profile",
    "arc_path",
    "helix_path",
    "point_path",
    "closed_point_path",
    # Operations
    "extrude",
    "sweep",
    "loft",
    "cut",
    "cut_opt",
    "intersect",
    "fuse",
    "union",
    "move",
    "rotate",
    "mirror",
    "bore_hole",
    "fillet",
    "chamfer",
    "fillet_in",
    "chamfer_in",
    "shell",
    "linear_pattern",
    "circular_pattern",
    # Standard parts
    "cap_screw",
    "hex_nut",
    "ball_bearing",
    "plain_washer",
    # Connectors & assemblies
    "provide",
    "connect",
    "bolt",
    "glue",
    "nest",
    "bayonet",
    "pivot",
    "slide",
    "rail",
    "rest",
    "assembly",
    # Metadata, constraints & obligations
    "process",
    "require",
    "ensure",
    "clearance",
    "interference",
    "volume",
    "mass",
    "weight",
    "obligation",
    # Decorators & context
    "DesignContext",
    "part",
    "assembly_fn",
    # Native .datum interop
    "compile",
    "load",
]
