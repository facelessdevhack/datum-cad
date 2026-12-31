"""Ergonomic Python frontend for datum CAD (backed by Rust via PyO3)."""

from __future__ import annotations

import ast
import difflib
import functools
import inspect
import os
import re
from collections.abc import Mapping, Sequence
from pathlib import Path as FsPath
from typing import Any, Callable

from . import _native
from ._native import (
    AccessibilityCheckReport,
    ArrayBuffer,
    AssemblyReport,
    JointSide,
    AssemblyJoint,
    AssemblyBody,
    PoseJoint,
    PoseBody,
    AssemblyPose,
    MotionTravel,
    MotionPair,
    NearHardware,
    OutsideRange,
    UndecidedTravel,
    AssemblyMotion,
    RetentionObstacle,
    RetentionClaim,
    Body,
    BomItem,
    Brep,
    BrepCoedgeInfo,
    BrepCurve2dInfo,
    BrepCurveInfo,
    BrepEdgeInfo,
    BrepFaceInfo,
    BrepFrameInfo,
    BrepLoopInfo,
    BrepShellInfo,
    BrepSolidInfo,
    BrepSurfaceInfo,
    BrepVertexInfo,
    CheckReport,
    CollisionCheckReport,
    CollisionPairInfo,
    Condition,
    DatumFunction,
    DatumModule,
    DatumStruct,
    Design,
    DesignHistory,
    DiagnosticInfo,
    DiagnosticLabel,
    DisplayEdgeInfo,
    DisplayFaceInfo,
    DistanceResult,
    FaceOriginInfo,
    FaceRef,
    FastenerAccessInfo,
    FusionExportResult,
    GuardInfo,
    HardwareCollisionInfo,
    HistoryNode,
    InsertionCheckReport,
    InsertionStepInfo,
    Interface,
    LookupHit,
    LoosePartInfo,
    Measurements,
    Mesh,
    MetricExpr,
    MotionCheckReport,
    MotionGapInfo,
    MotionPairInfo,
    MotionSweepInfo,
    NoopAuditReport,
    NoopFinding,
    ObligationOutcome,
    ObligationSpec,
    OriginStepInfo,
    OverhangRegion,
    OverlapResult,
    ParamInfo,
    PartPrintability,
    Path,
    PlacedMesh,
    PrintabilityReport,
    Profile,
    Quantity,
    RayHit,
    RestContactInfo,
    RetentionCheckReport,
    RetentionClaimInfo,
    SectionCurveInfo,
    SectionLoopInfo,
    SectionResult,
    SlotBinding,
    Solid,
    StandardPart,
    SweepCheckReport,
    SweepCollisionInfo,
    ThinWallInfo,
    ThroughHole,
    VerifyReport,
    WallAuditReport,
    import_datum,
    module_from_source,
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

_ZERO_MM = 0 * mm


def _resolve_diameter(
    fn_name: str,
    diameter: Quantity | None,
    radius: Quantity | None,
) -> Quantity:
    """Resolve mutually exclusive `(diameter, radius)` arguments to a diameter."""
    if diameter is not None and radius is not None:
        raise TypeError(f"{fn_name}() accepts either 'diameter' or 'radius', not both")
    if diameter is not None:
        return diameter
    if radius is not None:
        return radius * 2
    raise TypeError(f"{fn_name}() requires 'diameter' or 'radius'")


def _unpack_vec3(fn_name: str, arg_name: str, value: Any) -> tuple[Any, Any, Any]:
    """Unpack a 3-element tuple/list into `(x, y, z)`."""
    if not isinstance(value, (tuple, list)):
        raise TypeError(
            f"{fn_name}() '{arg_name}' must be a 3-tuple/list, got {type(value).__name__}"
        )
    if len(value) != 3:
        raise ValueError(
            f"{fn_name}() '{arg_name}' must have 3 elements, got {len(value)}"
        )
    return value[0], value[1], value[2]


# ---------------------------------------------------------------------------
# Symbolic math & parameters
# ---------------------------------------------------------------------------


def sin(x: Quantity) -> Quantity:
    """Symbolic sine of an `Angle` quantity (`deg` or `rad`), returning a dimensionless scalar.

    Example: `h = span * sin(30 * deg)`
    """
    return _native.sin(x)


def cos(x: Quantity) -> Quantity:
    """Symbolic cosine of an `Angle` quantity (`deg` or `rad`), returning a dimensionless scalar.

    Example: `dx = r * cos(45 * deg)`
    """
    return _native.cos(x)


def tan(x: Quantity) -> Quantity:
    """Symbolic tangent of an `Angle` quantity (`deg` or `rad`), returning a dimensionless scalar.

    Example: `rise = run * tan(15 * deg)`
    """
    return _native.tan(x)


def asin(x: Quantity | float) -> Quantity:
    """Symbolic arcsine of a dimensionless scalar in `[-1, 1]`, returning an `Angle` (`rad`).

    Example: `tilt = asin(0.5)`
    """
    return _native.asin(x)


def acos(x: Quantity | float) -> Quantity:
    """Symbolic arccosine of a dimensionless scalar in `[-1, 1]`, returning an `Angle` (`rad`).

    Example: `angle = acos(0.5)`
    """
    return _native.acos(x)


def sqrt(x: Quantity | float) -> Quantity:
    """Symbolic square root of a non-negative `Quantity` (e.g. `Area -> Length`) or scalar.

    Example: `diag = sqrt(w * w + h * h)`
    """
    return _native.sqrt(x)


def min_qty(a: Quantity | float, b: Quantity | float) -> Quantity:
    """Symbolic minimum of two compatible quantities, preserving parameter expressions.

    Example: `w = min_qty(span, 80 * mm)`
    """
    return _native.min_qty(a, b)


def max_qty(a: Quantity | float, b: Quantity | float) -> Quantity:
    """Symbolic maximum of two compatible quantities, preserving parameter expressions.

    Example: `w = max_qty(span, 20 * mm)`
    """
    return _native.max_qty(a, b)


def param(
    name: str,
    value: Quantity | float,
    default: Quantity | float | None = None,
    description: str | None = None,
    pinned: bool = False,
) -> Quantity:
    """Declare a named symbolic parameter inside the active design context.

    Normally `@part` and `@assembly` register function parameters automatically; use
    `param(...)` explicitly inside `with DesignContext():` blocks.

    Example: `w = param("width", 80 * mm, default=60 * mm)`
    """
    return _native.param(name, value, default=default, description=description, pinned=pinned)


# ---------------------------------------------------------------------------
# Interface signature helpers
# ---------------------------------------------------------------------------


class Signature:
    """Typed mating interface signature passed to :func:`provide`.

    Built-in constructors :func:`Bore`, :func:`Shaft`, and :func:`GearMesh` create the
    standard ISO/gear signatures; custom signatures take arbitrary dimensioned fields.

    Example: `Signature("Guide", d=8 * mm)`
    """

    def __init__(self, kind: str, **fields: Any) -> None:
        self.kind = kind
        self.fields = fields

    def __repr__(self) -> str:
        items = ", ".join(f"{k}={v!r}" for k, v in self.fields.items())
        return f"{self.kind}({items})"


def Bore(d: Quantity, fit: str) -> Signature:
    """Press/clearance-fit bore signature (`Bore { d, fit }`).

    Args:
        d: Nominal bore diameter (`Length`).
        fit: ISO tolerance class such as `"H7"` or `"H8"`.

    Example: `Bore(10 * mm, "H7")`
    """
    return Signature("Bore", d=d, fit=fit)


def Shaft(d: Quantity, fit: str) -> Signature:
    """Press/clearance-fit shaft signature (`Shaft { d, fit }`).

    Args:
        d: Nominal shaft diameter (`Length`).
        fit: ISO tolerance class such as `"g6"` or `"h6"`.

    Example: `Shaft(10 * mm, "g6")`
    """
    return Signature("Shaft", d=d, fit=fit)


def GearMesh(module: Quantity, pa: Quantity, teeth: Quantity | int) -> Signature:
    """Involute gear mesh signature (`GearMesh { module, pa, teeth }`).

    Args:
        module: Gear module (`Length`, e.g. `2 * mm`).
        pa: Pressure angle (`Angle`, e.g. `20 * deg`).
        teeth: Tooth count (`int` or `Count`).

    Example: `GearMesh(2 * mm, 20 * deg, 24)`
    """
    return Signature("GearMesh", module=module, pa=pa, teeth=teeth)


# ---------------------------------------------------------------------------
# Geometry primitives
# ---------------------------------------------------------------------------


def box(dx: Quantity, dy: Quantity, dz: Quantity) -> Solid:
    """Axis-aligned box spanning `(0, 0, 0)` to `(dx, dy, dz)` (min corner at origin).

    Units: `dx`, `dy`, `dz` are `Length` quantities (`mm`, `cm`, `inch`, ...).
    For a box centered in X/Y on `Z = 0`, see :func:`centered_box`.

    Example: `plate = box(80 * mm, 40 * mm, 5 * mm)`
    """
    return _native.make_box(dx, dy, dz)


def centered_box(dx: Quantity, dy: Quantity, dz: Quantity) -> Solid:
    """Axis-aligned box centered in X and Y (`[-dx/2, dx/2] x [-dy/2, dy/2]`) with base at `Z = 0`.

    Units: `dx`, `dy`, `dz` are `Length` quantities.

    Example: `plate = centered_box(80 * mm, 40 * mm, 5 * mm)`
    """
    return _native.make_move(_native.make_box(dx, dy, dz), -dx / 2, -dy / 2, _ZERO_MM)


def cylinder(
    diameter: Quantity | None = None,
    height: Quantity | None = None,
    *,
    radius: Quantity | None = None,
) -> Solid:
    """Right circular cylinder along `+Z` with base centered at `(0, 0, 0)` and top at `Z = height`.

    Accepts either `diameter` (positional or keyword) OR keyword-only `radius` (not both).
    Units: `diameter`/`radius` and `height` are `Length` quantities.

    Example: `pin = cylinder(10 * mm, 20 * mm)` or `cylinder(radius=5 * mm, height=20 * mm)`
    """
    d = _resolve_diameter("cylinder", diameter, radius)
    if height is None:
        raise TypeError("cylinder() missing required argument: 'height'")
    return _native.make_cylinder(d, height)


def cone(base_diameter: Quantity, top_diameter: Quantity, height: Quantity) -> Solid:
    """Right circular cone or frustum along `+Z` with base at `Z = 0` and top at `Z = height`.

    Takes **diameters** (not radii). Pass `0 * mm` for `top_diameter` to form a pointed cone.
    Units: `base_diameter`, `top_diameter`, `height` are `Length` quantities.

    Example: `nozzle = cone(20 * mm, 6 * mm, 15 * mm)`
    """
    return _native.make_cone(base_diameter, top_diameter, height)


def sphere(
    diameter: Quantity | None = None,
    *,
    radius: Quantity | None = None,
) -> Solid:
    """Solid sphere centered at `(0, 0, 0)`.

    Accepts either `diameter` (positional or keyword) OR keyword-only `radius` (not both).
    Units: `diameter`/`radius` is a `Length` quantity.

    Example: `ball = sphere(10 * mm)` or `sphere(radius=5 * mm)`
    """
    d = _resolve_diameter("sphere", diameter, radius)
    return _native.make_sphere(d)


def revolve_profile(
    profile: Profile,
    angle: Quantity,
    axis_offset: Quantity | None = None,
) -> Solid:
    """Revolve a 2D `profile` around the `+Z` axis by `angle`.

    Frame: the profile lies in the XZ half-plane shifted radially by `axis_offset` (default `0 * mm`).
    Units: `angle` is `Angle` (`deg`/`rad`); `axis_offset` is `Length`.

    Example: `ring = revolve_profile(circle_profile(4 * mm), 360 * deg, axis_offset=20 * mm)`
    """
    return _native.make_revolve_profile(profile, angle, axis_offset)


def revolve_rect(
    width: Quantity,
    height: Quantity,
    angle: Quantity,
) -> Solid:
    """Revolve a rectangle of radial `width` and axial `height` around `+Z` by `angle`.

    Frame: base at `Z = 0`, top at `Z = height`, inner edge on the Z axis, outer radius `width`.
    Units: `width`, `height` are `Length`; `angle` is `Angle`.

    Example: `sector = revolve_rect(15 * mm, 10 * mm, 180 * deg)`
    """
    return _native.make_revolve_rect(width, height, angle)


def revolve(
    profile_or_width: Profile | Quantity | None = None,
    angle_or_height: Quantity | None = None,
    axis_offset_or_angle: Quantity | None = None,
    *,
    profile: Profile | None = None,
    width: Quantity | None = None,
    height: Quantity | None = None,
    angle: Quantity | None = None,
    axis_offset: Quantity | None = None,
) -> Solid:
    """Revolve either a 2D profile or a rectangle around the `+Z` axis.

    Supports both forms positionally or by keyword:
    - Profile form: `revolve(profile, angle[, axis_offset])` or `revolve(profile=..., angle=..., axis_offset=...)`
    - Rectangle form: `revolve(width, height, angle)` or `revolve(width=..., height=..., angle=...)`

    See also explicit :func:`revolve_profile` and :func:`revolve_rect`.

    Example: `ring = revolve(circle_profile(4 * mm), 360 * deg, 15 * mm)`
    """
    is_profile_mode = profile is not None or isinstance(profile_or_width, Profile)
    if is_profile_mode:
        if width is not None or height is not None:
            raise TypeError("revolve() cannot mix 'profile' with 'width' or 'height'")
        if profile is not None and profile_or_width is not None:
            raise TypeError("revolve() got multiple values for 'profile'")
        prof = profile if profile is not None else profile_or_width
        if not isinstance(prof, Profile):
            raise TypeError(f"revolve() 'profile' must be a Profile, got {type(prof).__name__}")
        if angle is not None and angle_or_height is not None:
            raise TypeError("revolve() got multiple values for 'angle'")
        ang = angle if angle is not None else angle_or_height
        if ang is None:
            raise TypeError("revolve(profile, angle[, axis_offset]) requires 'angle'")
        if axis_offset is not None and axis_offset_or_angle is not None:
            raise TypeError("revolve() got multiple values for 'axis_offset'")
        off = axis_offset if axis_offset is not None else axis_offset_or_angle
        return _native.make_revolve_profile(prof, ang, off)

    if axis_offset is not None:
        raise TypeError("revolve(width, height, angle) does not accept 'axis_offset'")
    if width is not None and profile_or_width is not None:
        raise TypeError("revolve() got multiple values for 'width'")
    w = width if width is not None else profile_or_width
    if height is not None and angle_or_height is not None:
        raise TypeError("revolve() got multiple values for 'height'")
    h = height if height is not None else angle_or_height
    if angle is not None and axis_offset_or_angle is not None:
        raise TypeError("revolve() got multiple values for 'angle'")
    ang = angle if angle is not None else axis_offset_or_angle
    if w is None or h is None or ang is None:
        raise TypeError(
            "revolve() requires either (profile, angle[, axis_offset]) or (width, height, angle)"
        )
    return _native.make_revolve_rect(w, h, ang)


def spur_gear(
    module: Quantity,
    teeth: Quantity | int,
    pressure_angle: Quantity = 20 * deg,
    width: Quantity = 10 * mm,
) -> Solid:
    """Involute spur gear centered on `+Z` with base at `Z = 0` and thickness `width`.

    Units: `module` and `width` are `Length`; `teeth` is `int`/`Count`; `pressure_angle` is `Angle`.

    Example: `g = spur_gear(2 * mm, 24, width=8 * mm)`
    """
    return _native.make_gear(module, teeth, pressure_angle, width, None)


def helical_gear(
    module: Quantity,
    teeth: Quantity | int,
    pressure_angle: Quantity = 20 * deg,
    width: Quantity = 10 * mm,
    helix_angle: Quantity = 15 * deg,
) -> Solid:
    """Involute helical gear centered on `+Z` with base at `Z = 0` and thickness `width`.

    Units: `module` and `width` are `Length`; `teeth` is `int`/`Count`; `pressure_angle` and
    `helix_angle` are `Angle`.

    Example: `g = helical_gear(2 * mm, 24, width=10 * mm, helix_angle=15 * deg)`
    """
    return _native.make_gear(module, teeth, pressure_angle, width, helix_angle)


def hole(
    diameter: Quantity | None = None,
    depth: Quantity | None = None,
    at: tuple[Quantity, Quantity] | tuple[Quantity, Quantity, Quantity] = (_ZERO_MM, _ZERO_MM),
    z: Quantity | None = None,
    *,
    radius: Quantity | None = None,
) -> Solid | ThroughHole:
    """Cylindrical hole cutter along `+Z` positioned at `at=(x, y)` (or `(x, y, z)`).

    Accepts `diameter` (positional or keyword) OR keyword-only `radius`.
    When `depth` and `z` are omitted (with a 2D `at`), returns a :class:`ThroughHole` that
    automatically sizes its cutter to clear the full Z extent of the solid it is subtracted
    from (`plate - hole(...)` or `cut(plate, hole(...))`), remaining symbolic in diameter,
    position, and target thickness.

    Example: `plate -= hole(6 * mm, at=(20 * mm, 0 * mm))`
    """
    d = _resolve_diameter("hole", diameter, radius)
    if depth is None and z is None and len(at) == 2:
        x, y = at
        return _native.make_through_hole(d, x, y)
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
    cyl = _native.make_cylinder(d, h)
    return _native.make_move(cyl, x, y, z0)


# ---------------------------------------------------------------------------
# 2D Profiles & 3D Paths
# ---------------------------------------------------------------------------


def rect_profile(width: Quantity, height: Quantity) -> Profile:
    """2D rectangle profile centered at `(0, 0)` in the XY plane with extents `width x height`.

    Units: `width`, `height` are `Length` quantities.

    Example: `p = rect_profile(80 * mm, 40 * mm)`
    """
    return _native.make_rect_profile(width, height)


def circle_profile(
    diameter: Quantity | None = None,
    *,
    radius: Quantity | None = None,
) -> Profile:
    """2D circle profile centered at `(0, 0)` in the XY plane.

    Accepts either `diameter` (positional or keyword) OR keyword-only `radius` (not both).
    Units: `diameter`/`radius` is a `Length` quantity.

    Example: `p = circle_profile(12 * mm)` or `circle_profile(radius=6 * mm)`
    """
    d = _resolve_diameter("circle_profile", diameter, radius)
    return _native.make_circle_profile(d)


def ellipse_profile(width: Quantity, height: Quantity) -> Profile:
    """2D ellipse profile centered at `(0, 0)` in the XY plane with full axes `width` (X) and `height` (Y).

    Units: `width`, `height` are `Length` quantities.

    Example: `p = ellipse_profile(30 * mm, 16 * mm)`
    """
    return _native.make_ellipse_profile(width, height)


def regular_profile(sides: Quantity | int, across_flats: Quantity) -> Profile:
    """2D regular polygon profile centered at `(0, 0)` with `sides` edges and `across_flats` width.

    Units: `sides` is `int`/`Count` (`>= 3`); `across_flats` is `Length`.

    Example: `hex_p = regular_profile(6, 16 * mm)`
    """
    return _native.make_regular_profile(sides, across_flats)


def rounded_rect_profile(width: Quantity, height: Quantity, radius: Quantity) -> Profile:
    """2D rectangle centered at `(0, 0)` in the XY plane with corner fillet `radius`.

    Units: `width`, `height`, `radius` are `Length` quantities.

    Example: `p = rounded_rect_profile(60 * mm, 30 * mm, 4 * mm)`
    """
    return _native.make_rounded_rect_profile(width, height, radius)


def polygon_profile(points: Sequence[tuple[Quantity, Quantity]]) -> Profile:
    """Closed 2D polygon profile in the XY plane defined by ordered `(x, y)` vertices.

    Units: each coordinate is a `Length` quantity; requires at least 3 points.

    Example: `tri = polygon_profile([(0 * mm, 0 * mm), (20 * mm, 0 * mm), (10 * mm, 15 * mm)])`
    """
    return _native.make_polygon_profile(list(points))


def offset_profile(profile: Profile, distance: Quantity) -> Profile:
    """2D offset of `profile` by `distance` (positive expands outward, negative shrinks inward).

    Units: `distance` is a `Length` quantity.

    Example: `outer = offset_profile(rect_profile(20 * mm, 10 * mm), 2 * mm)`
    """
    return _native.make_offset_profile(profile, distance)


def fillet_profile(profile: Profile, radius: Quantity) -> Profile:
    """Round every sharp corner of a 2D `profile` by `radius`.

    Units: `radius` is a `Length` quantity.

    Example: `smooth = fillet_profile(polygon_profile(pts), 2 * mm)`
    """
    return _native.make_fillet_profile(profile, radius)


def arc_path(radius: Quantity, angle: Quantity) -> Path:
    """3D circular arc path of `radius` sweeping `angle` in the XY plane (starts at `(radius, 0, 0)`).

    Units: `radius` is `Length`; `angle` is `Angle`.

    Example: `elbow = sweep(circle_profile(10 * mm), arc_path(25 * mm, 90 * deg))`
    """
    return _native.make_arc_path(radius, angle)


def helix_path(radius: Quantity, pitch: Quantity, turns: Quantity | float) -> Path:
    """3D helical path around `+Z` starting at `(radius, 0, 0)` rising `pitch` per turn for `turns`.

    Units: `radius` and `pitch` are `Length`; `turns` is `Count`/`float`.

    Example: `coil = sweep(circle_profile(2 * mm), helix_path(10 * mm, 5 * mm, 4))`
    """
    return _native.make_helix_path(radius, pitch, turns)


def point_path(
    points: Sequence[tuple[Quantity, Quantity, Quantity]],
    up: tuple[Quantity | float, Quantity | float, Quantity | float] | None = None,
) -> Path:
    """Open smooth interpolating 3D spline path through `(x, y, z)` points.

    Args:
        points: Ordered 3D control points (`Length` triples).
        up: Optional dimensionless reference-up vector `(ux, uy, uz)` (default `(0, 0, 1)`).

    Example: `tube = sweep(circle_profile(6 * mm), point_path([(0*mm, 0*mm, 0*mm), (20*mm, 10*mm, 30*mm)]))`
    """
    return _native.make_point_path(list(points), up, False)


def closed_point_path(
    points: Sequence[tuple[Quantity, Quantity, Quantity]],
    up: tuple[Quantity | float, Quantity | float, Quantity | float] | None = None,
) -> Path:
    """Closed smooth interpolating 3D spline path looping through `(x, y, z)` points.

    Args:
        points: Ordered 3D points (`Length` triples).
        up: Optional dimensionless reference-up vector `(ux, uy, uz)` (default `(0, 0, 1)`).

    Example: `loop = sweep(circle_profile(4 * mm), closed_point_path(pts))`
    """
    return _native.make_point_path(list(points), up, True)


# ---------------------------------------------------------------------------
# Extrude / Sweep / Loft
# ---------------------------------------------------------------------------


def extrude(profile: Profile, height: Quantity) -> Solid:
    """Extrude a 2D `profile` along `+Z` from `Z = 0` to `Z = height`.

    Units: `height` is a `Length` quantity.

    Example: `plate = extrude(rounded_rect_profile(60 * mm, 40 * mm, 5 * mm), 6 * mm)`
    """
    return _native.make_extrude(profile, height)


def sweep(profile: Profile, path: Path) -> Solid:
    """Sweep a 2D `profile` along a 3D `path` to create a solid pipe or rail.

    Example: `bend = sweep(circle_profile(8 * mm), arc_path(20 * mm, 90 * deg))`
    """
    return _native.make_sweep(profile, path)


def loft(profiles: Sequence[Profile], height: Quantity) -> Solid:
    """Loft smoothly through ordered 2D `profiles` stacked evenly from `Z = 0` to `Z = height`.

    Units: `height` is a `Length` quantity; requires at least 2 profiles.

    Example: `duct = loft([rect_profile(30 * mm, 30 * mm), circle_profile(20 * mm)], 40 * mm)`
    """
    return _native.make_loft(list(profiles), height)


# ---------------------------------------------------------------------------
# Booleans, Transforms & Feature Modifiers
# ---------------------------------------------------------------------------


def cut(base: Solid, tool: Solid | ThroughHole) -> Solid:
    """Boolean subtraction `base - tool` (also available as the `-` operator).

    Accepts a `Solid` or a :class:`ThroughHole` from :func:`hole`. Inherits `base`'s
    part metadata (`name`, `material`, `process`).

    Example: `drilled = cut(plate, hole(6 * mm, at=(10 * mm, 0 * mm)))`
    """
    return _native.make_cut(base, tool)


def cut_opt(base: Solid, tool: Solid | ThroughHole) -> Solid:
    """Optional boolean subtraction that succeeds cleanly even if `tool` does not intersect `base`.

    Example: `trimmed = cut_opt(plate, pocket)`
    """
    return _native.make_cut_opt(base, tool)


def intersect(a: Solid, b: Solid) -> Solid:
    """Boolean intersection keeping only the volume shared by `a` and `b` (also `a & b`).

    Example: `common = intersect(block, sphere(30 * mm))`
    """
    return _native.make_intersect(a, b)


def fuse(*solids: Solid | Sequence[Solid]) -> Solid:
    """Boolean weld of two or more overlapping solids into one connected body (also `a | b` or `a + b`).

    Accepts variadic solids (`fuse(a, b, c)`) or a single list/tuple (`fuse([a, b, c])`).

    Example: `body = fuse(base, boss, rib)`
    """
    if len(solids) == 1 and isinstance(solids[0], (list, tuple)):
        items = list(solids[0])
    else:
        items = list(solids)
    return _native.make_fuse(items)


def union(*solids: Solid | Sequence[Solid]) -> Solid:
    """Multi-body compound grouping one or more solids (for cutters or non-overlapping features).

    Note: for multi-part mechanisms/assemblies, use :func:`assembly` with connectors instead.

    Example: `cutters = union(hole1, hole2, hole3)`
    """
    if len(solids) == 1 and isinstance(solids[0], (list, tuple)):
        items = list(solids[0])
    else:
        items = list(solids)
    return _native.make_union(items)


def move(
    solid: Solid,
    dx: Quantity | tuple[Quantity, Quantity, Quantity] | list[Quantity] | None = None,
    dy: Quantity | None = None,
    dz: Quantity | None = None,
    *,
    offset: tuple[Quantity, Quantity, Quantity] | list[Quantity] | None = None,
) -> Solid:
    """Translate `solid` by `(dx, dy, dz)` in the current coordinate frame.

    Supports positional scalars, a 3-tuple offset, or keyword axes (omitted axes default to `0 * mm`):
    - `move(s, 10 * mm, 20 * mm, 0 * mm)`
    - `move(s, (10 * mm, 20 * mm, 0 * mm))`
    - `move(s, dz=10 * mm)`
    - `move(s, offset=(10 * mm, 0 * mm, 5 * mm))`

    Units: `dx`, `dy`, `dz` are `Length` quantities.

    Example: `raised = move(boss, dz=5 * mm)`
    """
    if offset is not None:
        if dx is not None or dy is not None or dz is not None:
            raise TypeError("move() accepts either 'offset' or 'dx'/'dy'/'dz', not both")
        ox, oy, oz = _unpack_vec3("move", "offset", offset)
        return _native.make_move(solid, ox, oy, oz)

    if isinstance(dx, (tuple, list)):
        if dy is not None or dz is not None:
            raise TypeError("move(solid, (dx, dy, dz)) does not accept separate 'dy'/'dz' arguments")
        ox, oy, oz = _unpack_vec3("move", "offset", dx)
        return _native.make_move(solid, ox, oy, oz)

    if dx is None and dy is None and dz is None:
        raise TypeError("move() requires an offset tuple or at least one of 'dx', 'dy', 'dz'")

    return _native.make_move(
        solid,
        _ZERO_MM if dx is None else dx,
        _ZERO_MM if dy is None else dy,
        _ZERO_MM if dz is None else dz,
    )


def rotate(
    solid: Solid,
    ax: Quantity | float | tuple[Quantity | float, Quantity | float, Quantity | float] | list[Quantity | float] | None = None,
    ay: Quantity | float | None = None,
    az: Quantity | float | None = None,
    angle: Quantity | None = None,
    *,
    axis: tuple[Quantity | float, Quantity | float, Quantity | float] | list[Quantity | float] | None = None,
) -> Solid:
    """Rotate `solid` about an axis through the origin `(0, 0, 0)` by `angle` (right-hand rule).

    Supports all of:
    - `rotate(s, 0, 0, 1, 90 * deg)` (positional axis scalars + angle)
    - `rotate(s, (0, 0, 1), 90 * deg)` (tuple axis + angle)
    - `rotate(s, axis=(0, 0, 1), angle=90 * deg)` (keyword)
    - `rotate(s, 90 * deg, axis=(0, 0, 1))` (angle + axis keyword)
    - `rotate(s, ax=0, ay=0, az=1, angle=90 * deg)` (explicit scalar keywords; omitted default to `0`)

    Units: axis components are dimensionless scalars; `angle` is `Angle` (`deg`/`rad`).

    Example: `turned = rotate(arm, (0, 0, 1), 90 * deg)`
    """
    if axis is not None:
        ux, uy, uz = _unpack_vec3("rotate", "axis", axis)
        if ay is not None or az is not None:
            raise TypeError("rotate() cannot combine 'axis' with 'ay'/'az'")
        if ax is not None and angle is not None:
            raise TypeError("rotate() got multiple values for 'angle'")
        ang = angle if angle is not None else ax
        if ang is None:
            raise TypeError("rotate() missing required argument: 'angle'")
        return _native.make_rotate(solid, ux, uy, uz, ang)

    if isinstance(ax, (tuple, list)):
        ux, uy, uz = _unpack_vec3("rotate", "axis", ax)
        if az is not None:
            raise TypeError("rotate(solid, (ax, ay, az), angle) takes at most 3 positional arguments")
        if ay is not None and angle is not None:
            raise TypeError("rotate() got multiple values for 'angle'")
        ang = angle if angle is not None else ay
        if ang is None:
            raise TypeError("rotate() missing required argument: 'angle'")
        return _native.make_rotate(solid, ux, uy, uz, ang)

    if angle is None:
        raise TypeError("rotate() missing required argument: 'angle'")
    if ax is None and ay is None and az is None:
        raise TypeError("rotate() requires an axis via 'axis=(x, y, z)' or 'ax'/'ay'/'az'")
    return _native.make_rotate(
        solid,
        0 if ax is None else ax,
        0 if ay is None else ay,
        0 if az is None else az,
        angle,
    )


def mirror(
    solid: Solid,
    nx: Quantity | float | tuple[Quantity | float, Quantity | float, Quantity | float] | list[Quantity | float] | None = None,
    ny: Quantity | float | None = None,
    nz: Quantity | float | None = None,
    *,
    normal: tuple[Quantity | float, Quantity | float, Quantity | float] | list[Quantity | float] | None = None,
) -> Solid:
    """Mirror `solid` across the plane through `(0, 0, 0)` with normal `(nx, ny, nz)`.

    Supports:
    - `mirror(s, 1, 0, 0)` (positional normal scalars)
    - `mirror(s, (1, 0, 0))` (tuple normal)
    - `mirror(s, normal=(1, 0, 0))` (keyword normal)
    - `mirror(s, nx=1, ny=0, nz=0)` (scalar keywords; omitted components default to `0`)

    Units: normal components are dimensionless scalars.

    Example: `right = mirror(left, (1, 0, 0))`
    """
    if normal is not None:
        if nx is not None or ny is not None or nz is not None:
            raise TypeError("mirror() accepts either 'normal' or 'nx'/'ny'/'nz', not both")
        vx, vy, vz = _unpack_vec3("mirror", "normal", normal)
        return _native.make_mirror(solid, vx, vy, vz)

    if isinstance(nx, (tuple, list)):
        if ny is not None or nz is not None:
            raise TypeError("mirror(solid, (nx, ny, nz)) does not accept separate 'ny'/'nz' arguments")
        vx, vy, vz = _unpack_vec3("mirror", "normal", nx)
        return _native.make_mirror(solid, vx, vy, vz)

    if nx is None and ny is None and nz is None:
        raise TypeError("mirror() requires a normal tuple or at least one of 'nx', 'ny', 'nz'")

    return _native.make_mirror(
        solid,
        0 if nx is None else nx,
        0 if ny is None else ny,
        0 if nz is None else nz,
    )


def bore_hole(
    solid: Solid,
    diameter: Quantity | None = None,
    *,
    radius: Quantity | None = None,
) -> Solid:
    """Drill a coaxial cylindrical through-bore along `+Z` through `solid`.

    Accepts either `diameter` (positional or keyword) OR keyword-only `radius`.
    Units: `diameter`/`radius` is a `Length` quantity.

    Example: `hub = bore_hole(cylinder(24 * mm, 12 * mm), 8 * mm)`
    """
    d = _resolve_diameter("bore_hole", diameter, radius)
    return _native.make_bore_hole(solid, d)


def fillet(solid: Solid, radius: Quantity) -> Solid:
    """Round all edges of `solid` with constant `radius`.

    Units: `radius` is a `Length` quantity. For selective edges, see :func:`fillet_in`.

    Example: `smooth = fillet(block, 2 * mm)`
    """
    return _native.make_fillet(solid, radius)


def chamfer(solid: Solid, distance: Quantity) -> Solid:
    """Bevel all edges of `solid` at 45 degrees by `distance`.

    Units: `distance` is a `Length` quantity. For selective edges, see :func:`chamfer_in`.

    Example: `deburred = chamfer(block, 1 * mm)`
    """
    return _native.make_chamfer(solid, distance)


def fillet_in(solid: Solid, radius: Quantity, region: Solid) -> Solid:
    """Round only the edges of `solid` that lie inside the bounding `region` solid.

    Units: `radius` is a `Length` quantity.

    Example: `top_rounded = fillet_in(block, 2 * mm, move(box(50*mm, 50*mm, 5*mm), dz=8*mm))`
    """
    return _native.make_fillet_in(solid, radius, region)


def chamfer_in(solid: Solid, distance: Quantity, region: Solid) -> Solid:
    """Bevel only the edges of `solid` that lie inside the bounding `region` solid.

    Units: `distance` is a `Length` quantity.

    Example: `entry = chamfer_in(block, 1 * mm, top_zone)`
    """
    return _native.make_chamfer_in(solid, distance, region)


def shell(solid: Solid, open_faces: Sequence[str], thickness: Quantity) -> Solid:
    """Hollow `solid` to uniform wall `thickness`, removing the listed `open_faces` tags.

    Units: `thickness` is a `Length` quantity. Common face tags include `"+z"`, `"-z"`, `"+x"`, etc.

    Example: `enclosure = shell(box(60 * mm, 40 * mm, 25 * mm), ["+z"], 2.5 * mm)`
    """
    return _native.make_shell(solid, list(open_faces), thickness)


def linear_pattern(solid: Solid, count: Quantity | int, spacing: Quantity) -> Solid:
    """Repeat `solid` `count` times along `+Z` with center-to-center `spacing`.

    Units: `count` is `int`/`Count`; `spacing` is `Length`.

    Example: `fins = linear_pattern(fin, 5, 6 * mm)`
    """
    return _native.make_linear_pattern(solid, count, spacing)


def circular_pattern(solid: Solid, count: Quantity | int, radius: Quantity) -> Solid:
    """Repeat `solid` `count` times evenly around `+Z` on a circle of `radius`.

    Units: `count` is `int`/`Count`; `radius` is `Length`.

    Example: `bolt_holes = circular_pattern(cylinder(4 * mm, 12 * mm), 6, 25 * mm)`
    """
    return _native.make_circular_pattern(solid, count, radius)


# ---------------------------------------------------------------------------
# Standard (purchased) parts
# ---------------------------------------------------------------------------


def cap_screw(designation: str) -> StandardPart:
    """ISO 4762 socket-head cap screw standard part (excluded from fabricated STL, added to BOM).

    Example: `screw = cap_screw("M4x12")`
    """
    return _native.make_cap_screw(designation)


def hex_nut(designation: str) -> StandardPart:
    """ISO 4032 hex nut standard part (added to BOM).

    Example: `nut = hex_nut("M4")`
    """
    return _native.make_hex_nut(designation)


def ball_bearing(designation: str) -> StandardPart:
    """ISO 15 deep-groove ball bearing standard part (e.g. `"608"`, `"6001"`).

    Example: `brg = ball_bearing("608")`
    """
    return _native.make_ball_bearing(designation)


def plain_washer(designation: str) -> StandardPart:
    """ISO 7089 plain washer standard part (e.g. `"M4"`).

    Example: `washer = plain_washer("M4")`
    """
    return _native.make_plain_washer(designation)


# ---------------------------------------------------------------------------
# Interfaces, connectors, mechanisms & assemblies
# ---------------------------------------------------------------------------


def provide(
    solid: Solid,
    face_name: str,
    signature: Signature,
    locator: Solid | None = None,
) -> Interface:
    """Attach a typed mating interface (and optional `locator` frame) to `solid`.

    Frame: when `locator` is supplied, its construction frame defines the exact position and
    `+Z` mating axis of the interface in `solid`'s local coordinates.

    Example: `iface = provide(plate, "top", Bore(6 * mm, "H7"), move(cylinder(1*mm, 1*mm), dz=5*mm))`
    """
    if not isinstance(signature, Signature):
        raise TypeError(
            "signature must be created via Bore(...), Shaft(...), GearMesh(...), or Signature(...)"
        )
    return _native.make_provide(solid, face_name, signature.kind, signature.fields, locator)


def connect(
    a: Interface,
    b: Interface,
    center_distance: Quantity | None = None,
) -> None:
    """Connect two compatible interfaces (e.g. `Bore`/`Shaft` fit or `GearMesh` pair).

    Units: optional `center_distance` is `Length` (overrides computed gear center distance).

    Example: `connect(hub_bore, shaft_end)`
    """
    _native.make_connect(a, b, center_distance)


def bolt(a: Interface, b: Interface, fastener: StandardPart) -> None:
    """Fasten interface `a` to interface `b` with a purchased `fastener` (e.g. from :func:`cap_screw`).

    Datum verifies fastener clearance, grip length, mounting order, and tool accessibility.

    Example: `bolt(base_hole, lid_hole, cap_screw("M4x12"))`
    """
    _native.make_bolt(a, b, fastener)


def glue(a: Interface, b: Interface) -> None:
    """Rigidly bond interface `a` to interface `b` (coincident locator frames, zero DOF).

    Example: `glue(provide(body, "top", F, mark(10*mm)), provide(cap, "bot", F, mark(0*mm)))`
    """
    _native.make_glue(a, b)


def nest(pocket: Interface, part: Interface) -> None:
    """Seat `part` inside `pocket` (e.g. a bearing or insert retained by geometry).

    Example: `nest(housing_pocket, insert_outer)`
    """
    _native.make_nest(pocket, part)


def bayonet(a: Interface, b: Interface, lock_angle: Quantity) -> None:
    """Quarter-turn / twist-lock bayonet connector rotating by `lock_angle` to lock.

    Units: `lock_angle` is an `Angle` quantity (e.g. `45 * deg`).

    Example: `bayonet(body_lug, cap_slot, 45 * deg)`
    """
    _native.make_bayonet(a, b, lock_angle)


def pivot(
    axle: Interface,
    hub: Interface,
    lo: Quantity | None = None,
    hi: Quantity | None = None,
    at: Quantity | None = None,
) -> None:
    """Revolute joint rotating `hub` about `axle`'s `+Z` axis.

    Omit `lo`/`hi` for continuous 360-degree rotation, or supply both (`lo < hi`) for a
    limited swing checked over its entire range by `check_assembly()`.
    Units: `lo`, `hi`, `at` are `Angle` quantities (`deg`/`rad`). Hub bore must exceed axle diameter.

    Example: `pivot(pin_iface, arm_bore, -45 * deg, 45 * deg, at=0 * deg)`
    """
    _native.make_pivot(axle, hub, lo, hi, at)


def slide(
    guide: Interface,
    carriage: Interface,
    lo: Quantity,
    hi: Quantity,
    at: Quantity | None = None,
) -> None:
    """Cylindrical translational joint (with running-fit check) translating `carriage` along `guide`'s `+Z`.

    Units: `lo`, `hi`, `at` are `Length` quantities (`lo < hi`). Defaults `at` to `0 * mm`.

    Example: `slide(rod_iface, bushing_iface, 0 * mm, 40 * mm, at=15 * mm)`
    """
    _native.make_slide(guide, carriage, lo, hi, at)


def rail(
    guide: Interface,
    carriage: Interface,
    lo: Quantity,
    hi: Quantity,
    at: Quantity | None = None,
) -> None:
    """Prismatic non-rotating linear rail joint translating `carriage` along `guide`'s `+Z` axis.

    Unlike :func:`slide`, does not require cylindrical running-fit diameters (suits square bars,
    dovetails, and linear rails). Motion is swept across `[lo, hi]` by `check_assembly()`.
    Units: `lo`, `hi`, `at` are `Length` quantities (`lo < hi`).

    Example: `rail(bar_iface, jaw_slot, 0 * mm, 40 * mm, at=20 * mm)`
    """
    _native.make_rail(guide, carriage, lo, hi, at)


def rest(support: Interface, part: Interface) -> None:
    """Gravity/contact resting joint seating `part` against `support`.

    Example: `rest(table_top, block_base)`
    """
    _native.make_rest(support, part)


def _combine_assembly(*parts: Solid, **named_parts: Solid) -> Solid:
    all_parts: list[Solid] = list(parts)
    names: list[str | None] = [None] * len(parts)
    for k, v in named_parts.items():
        all_parts.append(v)
        names.append(k)
    return _native.make_assembly(all_parts, names)


# ---------------------------------------------------------------------------
# Metadata, constraints & obligations
# ---------------------------------------------------------------------------


def process(name: str) -> None:
    """Set the default manufacturing process for the active design.

    Valid processes: `"fdm"`, `"sla"`, `"cnc_mill"`, `"turning"`, `"casting"`, `"laser_cut"`.

    Example: `process("fdm")`
    """
    _native.set_default_process(name)


def require(condition: Condition | bool, message: str | None = None) -> None:
    """Declare a precondition on input parameters (checked at `design.check()` and tracked as a guard).

    Example: `require(thickness >= 3 * mm, "wall too thin")`
    """
    _native.record_require(condition, message)


def ensure(condition: Condition | bool, message: str | None = None) -> None:
    """Declare a postcondition invariant checked at `design.check()`.

    Example: `ensure(outer_d > inner_d + 2 * mm)`
    """
    _native.record_ensure(condition, message)


def clearance(a: Solid, b: Solid) -> MetricExpr:
    """Minimum exact 3D distance (`Length`) between solids `a` and `b`, for use inside :func:`obligation`.

    Example: `obligation(clearance(plate, pipe) >= 1 * mm)`
    """
    return _native.metric_clearance(a, b)


def interference(a: Solid, b: Solid | None = None) -> MetricExpr:
    """Overlap volume (`Volume`) between `a` and `b` (or self-interference within compound `a`), for :func:`obligation`.

    Example: `obligation(interference(part_a, part_b) <= 0)`
    """
    return _native.metric_interference(a, b)


def volume(part: Solid) -> MetricExpr:
    """Exact B-rep volume (`Volume`, e.g. `mm**3`) of `part`, for use inside :func:`obligation`.

    Example: `obligation(volume(plate) >= 10_000 * mm**3)`
    """
    return _native.metric_volume(part)


def mass(part: Solid) -> MetricExpr:
    """Mass (`Mass`, e.g. `g`, `kg`) of `part` from its volume and assigned `material`, for :func:`obligation`.

    Example: `obligation(mass(plate) <= 50 * g)`
    """
    return _native.metric_mass(part)


def weight(part: Solid) -> MetricExpr:
    """Gravitational weight (`Force`, e.g. `N`) of `part` from its mass, for use inside :func:`obligation`.

    Example: `obligation(weight(bracket) <= 2 * N)`
    """
    return _native.metric_weight(part)


def obligation(predicate: ObligationSpec, target: str = "fdm") -> None:
    """Register a measured geometric obligation discharged by `design.verify()` / `design.check_assembly()`.

    Compare a metric (:func:`clearance`, :func:`interference`, :func:`volume`, :func:`mass`, :func:`weight`)
    against a dimensioned threshold and pass each comparison separately to `obligation(...)`.

    Example: `obligation(mass(plate) <= 30 * g)`
    """
    _native.record_obligation(predicate, target)


# ---------------------------------------------------------------------------
# Context manager & @part / @assembly decorators
# ---------------------------------------------------------------------------


class DesignContext:
    """Explicit context manager for building a :class:`Design` without a decorator.

    Example::

        with datum.DesignContext("spacer") as ctx:
            s = cylinder(16 * mm, 9 * mm) - hole(5 * mm)
            d = ctx.finish(s)
    """

    def __init__(self, name: str = "design") -> None:
        self.name = name
        self._active = False
        self.design: Design | None = None

    def __enter__(self) -> DesignContext:
        _native.begin_design(self.name)
        self._active = True
        return self

    def finish(self, root: Solid) -> Design:
        """Finalize the active context with `root` as the emitted solid or assembly."""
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
                root = _combine_assembly(*result)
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

    # Expose `.solid(*args, **kwargs)` to call the underlying modeling function
    # directly inside a parent `@part` or `@assembly` context.
    wrapper.solid = fn  # type: ignore[attr-defined]
    return wrapper


def part(fn: Callable[..., Any]) -> Callable[..., Design]:
    """Decorator turning a Python modeling function into a parametric datum part.

    Numeric parameters become tracked symbolic expressions in datum's `ExprArena`.
    Calling the decorated function returns a :class:`Design` supporting `.check()`,
    `.verify()`, `.measure()`, `.mesh()`, `.meshes()`, `.brep()`, `.to_step_bytes()`,
    `.to_stl_bytes()`, `.export_step()`, `.export_stl()`, `.export_fusion()`,
    `.face_origins()`, and `.lookup(x, y, z)`.
    Call `fn.solid(...)` inside another `@part`/`@assembly` to reuse the raw `Solid`.

    Example::

        @part
        def spacer(d=16 * mm, h=9 * mm):
            return cylinder(d, h) - hole(5 * mm)
    """
    return _make_design_wrapper(fn, is_assembly_fn=False)


def assembly_fn(fn: Callable[..., Any]) -> Callable[..., Design]:
    """Decorator turning a Python function into a parametric datum assembly (same as `@assembly`)."""
    return _make_design_wrapper(fn, is_assembly_fn=True)


def assembly(*args: Any, **kwargs: Any) -> Any:
    """Dual-use: decorator `@assembly` on a function OR `assembly(a, b, ...)` to compose solids.

    As a combiner inside `@assembly`, accepts positional solids (`assembly(body, lid)`) or
    named members (`assembly(body=body, lid=lid)`) positioned by connectors (`glue`, `bolt`,
    `pivot`, `slide`, `rail`, `connect`, `nest`, `bayonet`, `rest`).

    Example: `return assembly(body=body, left=left, right=right)`
    """
    if len(args) == 1 and not kwargs and callable(args[0]) and not isinstance(args[0], Solid):
        return _make_design_wrapper(args[0], is_assembly_fn=True)
    return _combine_assembly(*args, **kwargs)


# ---------------------------------------------------------------------------
# Native `.datum` interop
# ---------------------------------------------------------------------------


def compile(
    source: str,
    overrides: Mapping[str, Quantity | float] | None = None,
    parametric: bool = True,
    target_fn: str | None = None,
) -> Design:
    """Compile native `.datum` source text in-process into a :class:`Design`.

    Args:
        source: Complete `.datum` source string containing `fn main() { emit ...; }`.
        overrides: Optional dict of `{param_name: Quantity}` parameter overrides.
        parametric: Track symbolic expressions for Fusion export / inspection (default `True`).
        target_fn: Optional function name to target for parametric compilation.

    A rejected source still gives a `Design`: `check()` lists the errors, and whatever needs
    the geometry raises `ValueError` with them. The text belongs to no project, so no
    `datum-printer.toml` is read.

    Example: `d = datum.compile(src, overrides={"w": 50 * mm})`
    """
    ov = dict(overrides) if overrides is not None else None
    return _native.compile_datum(source, overrides=ov, parametric=parametric, target_fn=target_fn)


def load(
    path: str | os.PathLike[str],
    overrides: Mapping[str, Quantity | float] | None = None,
    parametric: bool = True,
    target_fn: str | None = None,
) -> Design:
    """Load and compile a native `.datum` file or module directory into a :class:`Design`.

    Args:
        path: Path to a `.datum` file or directory.
        overrides: Optional dict of `{param_name: Quantity}` parameter overrides.
        parametric: Track symbolic expressions (default `True`).
        target_fn: Optional function name to target for parametric compilation.

    The project's `datum-printer.toml` applies, as for the `datum` command. Raises `OSError`
    (such as `FileNotFoundError`) if the path cannot be read. A rejected source still gives a
    `Design`: `check()` lists the errors, and whatever needs the geometry raises `ValueError`
    with them.

    Example: `d = datum.load("examples/gripper.datum", overrides={"opening": 25 * mm})`
    """
    ov = dict(overrides) if overrides is not None else None
    return _native.load_datum(
        os.fspath(path), overrides=ov, parametric=parametric, target_fn=target_fn
    )


# ---------------------------------------------------------------------------
# Direct exact geometry queries
# ---------------------------------------------------------------------------


def distance(a: Any, b: Any) -> DistanceResult:
    """Compute exact minimum 3D distance between two live geometry targets with face provenance.

    Accepts any combination of :class:`Body`, :class:`Design`, :class:`HistoryNode`,
    :class:`FaceRef`, sequence of :class:`FaceRef`, or 3D point `(x, y, z)` (mm or `Length`
    `Quantity`), including across different designs (e.g. a probe solid).

    Returns a :class:`DistanceResult` with `distance_mm`, `point_a`, `point_b`, `body_a`,
    `body_b`, `face_a`, and `face_b` (each carrying source `file:line`).

    Example: `res = datum.distance(design.body("arm"), design.body("base"))`
    """
    return _native.distance(a, b)


def overlap_volume(a: Any, b: Any) -> OverlapResult:
    """Compute exact boolean overlap volume between two solid targets with face provenance.

    Accepts :class:`Body`, :class:`Design`, or :class:`HistoryNode` (including across
    different designs, e.g. probing a part against a clearance cylinder).

    Returns an :class:`OverlapResult` with `volume_mm3`, `overlaps`, `centroid_mm`,
    `bbox_min`, `bbox_max`, `body_a`, `body_b`, `face_a`, and `face_b`.

    Example: `ov = datum.overlap_volume(body_a, probe_cyl)`
    """
    return _native.overlap_volume(a, b)


def section(
    target: Any,
    plane: str | None = None,
    offset: Quantity | float | None = None,
    x: Quantity | float | None = None,
    y: Quantity | float | None = None,
    z: Quantity | float | None = None,
    origin: Any = None,
    normal: Any = None,
    include_hardware: bool = False,
) -> SectionResult:
    """Slice a :class:`Body`, :class:`Design`, or :class:`HistoryNode` with an exact plane.

    Specify the plane using exactly one of:
    - Axis shortcut: `x=...`, `y=...`, or `z=...` (in mm or `Length` `Quantity`).
    - Named plane: `plane="xy" | "xz" | "yz"` with optional `offset=...`.
    - Arbitrary plane: `normal=(nx, ny, nz)` with optional `origin=(ox, oy, oz)`.

    Returns a :class:`SectionResult` with exact classified `curves` (carrying `face_origin`),
    stitched 2D/3D `loops` (`ArrayBuffer`), and net `total_area_mm2` (holes subtracted).

    Example: `sec = datum.section(design, z=5 * mm)`
    """
    return _native.section(
        target,
        plane=plane,
        offset=offset,
        x=x,
        y=y,
        z=z,
        origin=origin,
        normal=normal,
        include_hardware=include_hardware,
    )


def raycast(
    target: Any,
    origins: Any,
    dirs: Any,
    include_hardware: bool = False,
    max_distance: Quantity | float | None = None,
    all_hits: bool = False,
    mode: str = "exact",
    with_origins: bool = False,
    deflection: float = 0.05,
) -> Any:
    """Cast one or many rays against a :class:`Body`, :class:`Design`, or :class:`HistoryNode`.

    Args:
        target: Solid target (`Body`, `Design`, or `HistoryNode`).
        origins: Single 3D point `(x, y, z)` or batch `(N, 3)` list/NumPy/`ArrayBuffer` (mm).
            Broadcasts `(3,)` or `(1, 3)` against `(N, 3)` `dirs`.
        dirs: Single direction `(dx, dy, dz)` or batch `(N, 3)` directions (normalized automatically).
            Broadcasts `(3,)` or `(1, 3)` against `(N, 3)` `origins`.
        include_hardware: Include placed fasteners, nuts, and springs when `target` is a `Design`.
        max_distance: Optional maximum hit distance in mm (or `Length` `Quantity`).
        all_hits: When `False` (default), return nearest hit (`RayHit | None` for single ray,
            `list[RayHit | None]` for batch). When `True`, return all sorted hits (`list[RayHit]`
            or `list[list[RayHit]]`).
        mode: `"exact"` (default, exact B-rep intersections) or `"mesh"` (cached parallel
            triangle-BVH traversal at `deflection` mm).
        with_origins: When `False` (default), `hit.face_origin` is resolved lazily on first
            attribute access. When `True`, resolve face-origin provenance eagerly.
        deflection: Tessellation deflection in mm (used for mesh-BVH traversal and normal/face
            lookup; default `0.05`).

    Example: `hit = datum.raycast(design, (10, 5, 50), (0, 0, -1), mode="mesh")`
    """
    return _native.raycast(
        target,
        origins,
        dirs,
        include_hardware=include_hardware,
        max_distance=max_distance,
        all_hits=all_hits,
        mode=mode,
        with_origins=with_origins,
        deflection=deflection,
    )


def render_png(
    target: Design | Body,
    path: str | os.PathLike[str] | None = None,
    views: str | Sequence[str | tuple[float, float, float]] | tuple[float, float, float] | None = None,
    section: str | tuple[str | tuple[float, float, float], float | Quantity] | None = None,
    color_by: str = "body",
    include_hardware: bool = True,
    width: int = 1200,
    height: int = 900,
    exclude: Sequence[str] | None = None,
    frame: str | Sequence[str] | None = None,
    zoom: float = 1.0,
) -> str | bytes:
    """Render a :class:`Design` or :class:`Body` to a deterministic PNG image.

    Reuses datum's offscreen renderer (`color_by="body" | "flat" | "plain"`) or pure-CPU
    4-view engineering drawing pipeline (`color_by="wireframe"`), with camera upright and
    post-section framing aligned with `datum draw` and the viewer.

    Args:
        target: A :class:`Design` (single part or assembly) or :class:`Body` (including
            `Body.moved(...)` / `Body.rotated(...)`).
        path: Output file path (`str` or `os.PathLike`). When `None`, returns raw PNG `bytes`.
            When provided, creates parent directories as needed, writes atomically, and returns
            the resolved path `str`.
        views: Camera view specification:
            - `None` (default): 2x2 grid `["front", "right", "top", "iso"]` with view titles.
            - Named view string: `"front"`, `"back"`, `"left"`, `"right"`, `"top"`, `"bottom"`,
              `"iso"`, or `"iso_back"` / `"iso-back"`.
            - Custom 3-vector `(dx, dy, dz)` looking FROM `(dx, dy, dz)` toward the origin.
            - Sequence of 1..9 named views and/or custom 3-vectors tiled into a clean grid.
        section: Optional clipping plane removing material on the positive side (with filled
            cut caps in shaded/flat modes):
            - String spec such as `"x=0"`, `"y=5"`, `"z=10mm"`, `"-z=10"` (leading `-` flips
              the cut normal to inspect the opposite side).
            - 2-tuple `(axis_or_normal, offset)` such as `("z", 10 * mm)`, `("-y", 0.0)`, or
              `((1.0, 1.0, 0.0), 5.0)`.
        color_by: `"body"` (shaded per-body palette with black edges, default), `"flat"`
            (unshaded per-body colors), `"plain"` (shaded monochrome grey with black edges), or
            `"wireframe"` (pure-CPU 4-view orthographic + iso engineering drawing sheet).
        include_hardware: Include placed fasteners, nuts, and springs on `Design` (default `True`).
        width: Output image width in pixels (`1..=8192`, default `1200`).
        height: Output image height in pixels (`1..=8192`, default `900`).
        exclude: Optional sequence of body names to omit when rendering a `Design` (`KeyError`
            on unknown names).
        frame: Optional body name or sequence of body names to zoom/frame tightly onto when
            rendering a `Design` (`KeyError` on unknown names).
        zoom: Positive zoom factor applied to camera framing (`> 1.0` zooms in, `< 1.0` zooms out;
            default `1.0`).

    Example: `design.render_png("out/iso.png", views="iso", frame="lid", section="z=5mm")`
    """
    excl = list(exclude) if exclude is not None else None
    return _native.render_png(
        target,
        path=path,
        views=views,
        section=section,
        color_by=color_by,
        include_hardware=include_hardware,
        width=width,
        height=height,
        exclude=excl,
        frame=frame,
        zoom=zoom,
    )


def thin_walls(
    target: Design | Body,
    min_mm: float = 2.0,
    include_hardware: bool = False,
    exclude: Sequence[str] | None = None,
    deflection: float = 0.05,
) -> list[ThinWallInfo]:
    """Find all solid walls thinner than `min_mm` mm on a :class:`Design` or :class:`Body`.

    Measures exact opposing face-to-face wall thickness (verifying outward normals and
    midpoint-in-solid so air gaps, slots, and corner fillets are not falsely flagged),
    returning exact `file:line` provenance for both opposing faces.

    Example: `walls = datum.thin_walls(design, min_mm=2.0)`
    """
    excl = list(exclude) if exclude is not None else None
    return _native.thin_walls(
        target,
        min_mm=min_mm,
        include_hardware=include_hardware,
        exclude=excl,
        deflection=deflection,
    )


def audit_walls(
    target: Design | Body,
    min_mm: float = 2.0,
    include_hardware: bool = False,
    exclude: Sequence[str] | None = None,
    deflection: float = 0.05,
) -> WallAuditReport:
    """Audit a :class:`Design` or :class:`Body` for solid walls thinner than `min_mm` mm.

    Returns a :class:`WallAuditReport` with `.passed`, `.worst_thickness_mm`, `.findings`,
    and a human-readable `.rendered` summary.

    Example: `rep = datum.audit_walls(design, min_mm=2.0); assert rep.passed, rep.rendered`
    """
    excl = list(exclude) if exclude is not None else None
    return _native.audit_walls(
        target,
        min_mm=min_mm,
        include_hardware=include_hardware,
        exclude=excl,
        deflection=deflection,
    )


def audit_noops(
    target: Design | Body | DesignHistory,
    tol_mm3: float = 1e-4,
) -> NoopAuditReport:
    """Audit all volume-modifying history operations for silent no-ops (`|volume_delta| <= tol_mm3`).

    Returns a :class:`NoopAuditReport` with `.passed`, `.checked_count`, `.findings`
    (each pointing to its exact `file:line` and `HistoryNode`), and `.rendered`.

    Example: `rep = datum.audit_noops(design); assert rep.passed, rep.rendered`
    """
    return _native.audit_noops(target, tol_mm3=tol_mm3)


# ---------------------------------------------------------------------------
# Interactive / LLM-friendly help()
# ---------------------------------------------------------------------------

_DIAG_CODE_RE = re.compile(r"^[EWDN]\d{4}$")

_HELP_CATEGORIES: list[tuple[str, str]] = [
    (
        "units",
        "Units: mm, cm, m, inch, deg, rad, N, kN, MPa, GPa, t, kg, g, s, count\n"
        "  Combine with numbers: 10 * mm, 90 * deg, 50 * g, 20 * mm**3.",
    ),
    (
        "math",
        "Symbolic math & params: sin, cos, tan, asin, acos, sqrt, min_qty, max_qty, param",
    ),
    (
        "primitives",
        "Primitives (all lengths use units; cylinder/sphere/hole accept diameter OR radius=):\n"
        "  box(dx, dy, dz)                      — min corner at (0, 0, 0)\n"
        "  centered_box(dx, dy, dz)             — centered in X/Y, base at Z=0\n"
        "  cylinder(diameter, height | radius=) — base centered at (0, 0, 0) along +Z\n"
        "  cone(base_diameter, top_diameter, height)\n"
        "  sphere(diameter | radius=)           — centered at (0, 0, 0)\n"
        "  revolve / revolve_profile / revolve_rect\n"
        "  spur_gear / helical_gear\n"
        "  hole(diameter | radius=, depth=None, at=(x, y), z=None)",
    ),
    (
        "profiles",
        "2D Profiles & 3D Paths:\n"
        "  rect_profile, circle_profile, ellipse_profile, regular_profile,\n"
        "  rounded_rect_profile, polygon_profile, offset_profile, fillet_profile,\n"
        "  arc_path, helix_path, point_path, closed_point_path,\n"
        "  extrude, sweep, loft",
    ),
    (
        "transforms",
        "Booleans, Transforms & Modifiers:\n"
        "  cut (a - b), cut_opt, intersect (a & b), fuse (a | b, a + b), union\n"
        "  move(s, dx, dy, dz) | move(s, (x, y, z)) | move(s, dz=...) | move(s, offset=...)\n"
        "  rotate(s, ax, ay, az, angle) | rotate(s, (ax, ay, az), angle) | rotate(s, axis=..., angle=...)\n"
        "  mirror(s, nx, ny, nz) | mirror(s, (nx, ny, nz)) | mirror(s, normal=...)\n"
        "  bore_hole, fillet, chamfer, fillet_in, chamfer_in, shell,\n"
        "  linear_pattern, circular_pattern",
    ),
    (
        "mechanisms",
        "Standard parts, Interfaces & Mechanisms:\n"
        "  cap_screw, hex_nut, ball_bearing, plain_washer\n"
        "  Signature, Bore, Shaft, GearMesh, provide\n"
        "  connect, bolt, glue, nest, bayonet, pivot, slide, rail, rest, assembly",
    ),
    (
        "verification",
        "Constraints, Obligations & Design Verification:\n"
        "  process, require, ensure, obligation\n"
        "  clearance, interference, volume, mass, weight\n"
        "  @part, @assembly, DesignContext\n"
        "  Design: .check(), .verify(), .check_assembly(), .measure(include_hardware=False),\n"
        "          .face_origins(), .lookup(x, y, z), .bom(),\n"
        "          .parameters, .bindings, .guards, .evaluate_expressions(overrides)",
    ),
    (
        "measurement",
        "Measurement Workbench (per-body & exact B-rep queries with face provenance):\n"
        "  Design.bodies(include_hardware=False, include_environment=False) -> list[Body]\n"
        "  Design.body(name) -> Body\n"
        "  Body: .measure(), .world_mesh(), .local_mesh(), .moved(...), .rotated(...),\n"
        "        .faces(), .faces_from(line=..., file=..., kind=..., node_id=...),\n"
        "        .distance(other), .overlap_volume(other), .section(...), .raycast(...)\n"
        "  distance(a, b) -> DistanceResult          (Body/Design/HistoryNode/FaceRef/point)\n"
        "  overlap_volume(a, b) -> OverlapResult     (exact boolean intersection volume)\n"
        "  section(target, x=|y=|z=|plane=|normal=) -> SectionResult\n"
        "  raycast(target, origins, dirs, all_hits=False) -> RayHit | list[...]\n"
        "  Types: Body, FaceRef, DistanceResult, OverlapResult, SectionCurveInfo,\n"
        "         SectionLoopInfo, SectionResult, RayHit",
    ),
    (
        "history",
        "Design Construction History DAG, No-op & Wall-Thickness Audits:\n"
        "  Design.history / Body.history -> DesignHistory\n"
        "  DesignHistory: .nodes, .roots, .leaves, .by_id(id), .filter(kind=, line=, file=, body=),\n"
        "                 .at_line(line, file=None), .by_kind(kind), .booleans(), .cuts(),\n"
        "                 .audit_noops(tol_mm3=1e-4), .summary()\n"
        "  HistoryNode: .id, .kind, .detail, .params, .inputs, .file, .line, .source_line, .body,\n"
        "               .measure(), .mesh(), .faces(), .volume_delta(), .is_noop(),\n"
        "               .distance(other), .overlap_volume(other)\n"
        "  One-call audits: Design.audit_walls(min_mm=2.0), Body.thin_walls(min_mm=2.0),\n"
        "                   Design.audit_noops(tol_mm3=1e-4), Body.audit_noops(tol_mm3=1e-4)\n"
        "  Types: ThinWallInfo, WallAuditReport, NoopFinding, NoopAuditReport",
    ),
    (
        "printability",
        "Printability, Per-Part print_up, Bed Adhesion & Overhang Analysis:\n"
        "  Design.printability(max_overhang_deg=45.0, build_dir=None, deflection=0.05,\n"
        "                      bed_tol_mm=0.05, include_hardware=False, max_stability_ratio=2.5)\n"
        "  Design.overhangs(max_angle=45.0, build_dir=None, ...) -> list[OverhangRegion]\n"
        "  Body.print_up / Body.printability(...) / Body.overhangs(...)\n"
        "  Types: PrintabilityReport (.parts, .stability_ratio, .cg_over_footprint, .low_bed_adhesion),\n"
        "         PartPrintability, OverhangRegion (grouped by body & file:line)",
    ),
    (
        "assembly_checks",
        "Composable Structured Assembly Checks (share cached kernel session, GIL-free):\n"
        "  Design.check_collisions(exhaustive=False, move=None, exclude=None, include_hardware=True) -> CollisionCheckReport\n"
        "  Design.check_sweep(bodies, delta, steps=10, exclude=None, move=None, ...) -> SweepCheckReport\n"
        "  Design.check_retention()                  -> RetentionCheckReport\n"
        "  Design.check_insertion()                  -> InsertionCheckReport\n"
        "  Design.check_accessibility(in_order=True) -> AccessibilityCheckReport\n"
        "  Design.check_motion(steps=0)              -> MotionCheckReport\n"
        "  AssemblyReport sub-reports: .collisions_report, .retention_report,\n"
        "    .insertion_report, .accessibility_report, .motion_report\n"
        "  Types: CollisionPairInfo, HardwareCollisionInfo, SweepCollisionInfo, SweepCheckReport,\n"
        "         LoosePartInfo, RetentionClaimInfo, RestContactInfo, InsertionStepInfo,\n"
        "         FastenerAccessInfo, MotionPairInfo, MotionGapInfo, MotionSweepInfo",
    ),
    (
        "interop",
        "Native .datum Modules, Meshes, B-rep & Export:\n"
        "  import_datum(path)         — load a .datum file and call any fn directly\n"
        "  module_from_source(src)    — compile .datum source into a callable DatumModule\n"
        "  compile(src, ...) / load(path, ...) — compile main()/emit into a Design\n"
        "  Design.mesh(deflection=0.05, include_hardware=False) -> Mesh (zero-copy ArrayBuffer)\n"
        "  Design.meshes(deflection=0.05, include_hardware=False) -> list[PlacedMesh] (.world_mesh())\n"
        "  Design.brep() -> Brep (exact analytic + NURBS B-rep topology)\n"
        "  Design.to_step_bytes() / .to_step_str() / .to_stl_bytes()\n"
        "  Design.export_step() / .export_stl() / .export_parts() / .export_fusion()\n"
        "  The STL of one 3-D printed part has its print_up at +Z and stands on the bed, its lowest\n"
        "  point at z = 0 (on_bed=False leaves its height). That of an assembly shows it in place.\n"
        "  Design.render_png() / Body.render_png() / render_png(target, ...)",
    ),
]

_FALLBACK_DOCS: dict[str, str] = {
    "import_datum": (
        "import_datum(path) -> DatumModule\n\n"
        "Load a `.datum` file or module directory and expose every top-level function as a\n"
        "callable Python attribute (`mod.my_fn(...)`). Functions returning `Solid` produce a\n"
        "`Design`; math/helper functions return `Quantity`, scalars, lists, tuples, or `DatumStruct`.\n\n"
        "Example: `mod = datum.import_datum('examples/gripper.datum'); d = mod.gripper(mod.adapter(), opening=25*mm)`"
    ),
    "module_from_source": (
        "module_from_source(source, name='<datum>') -> DatumModule\n\n"
        "Parse and type-check `.datum` source text into a callable `DatumModule` without\n"
        "requiring a `fn main()` or `emit` statement.\n\n"
        "Example: `mod = datum.module_from_source('fn add(a: Length, b: Length) -> Length { return a + b; }')`"
    ),
}


def _find_errors_md() -> FsPath | None:
    """Locate `docs/ERRORS.md` relative to the package or current working directory."""
    candidates: list[FsPath] = []
    here = FsPath(__file__).resolve()
    for parent in [here.parent, *here.parents]:
        candidates.append(parent / "docs" / "ERRORS.md")
    cwd = FsPath.cwd()
    for parent in [cwd, *cwd.parents]:
        candidates.append(parent / "docs" / "ERRORS.md")
    for path in candidates:
        if path.is_file():
            return path
    return None


def _lookup_error_code(code: str) -> str:
    code = code.upper()
    errors_md = _find_errors_md()
    if errors_md is None:
        return (
            f"Diagnostic code {code}: docs/ERRORS.md was not found in this environment.\n"
            f"Run `datum help {code}` in your shell for the full diagnostic reference."
        )
    text = errors_md.read_text(encoding="utf-8", errors="replace")
    pattern = re.compile(rf"^(#{{2,4}})\s+[^\n]*\b{re.escape(code)}\b[^\n]*$", re.MULTILINE)
    matches = list(pattern.finditer(text))
    if not matches:
        return (
            f"Diagnostic code {code} was not found in {errors_md}.\n"
            f"Try `datum help {code}` in your shell."
        )
    sections: list[str] = []
    for m in matches:
        level = len(m.group(1))
        next_heading = re.compile(rf"^#{{2,{level}}}\s+", re.MULTILINE)
        start = m.start()
        nxt = next_heading.search(text, m.end())
        end = nxt.start() if nxt else len(text)
        sections.append(text[start:end].strip())
    return "\n\n---\n\n".join(sections)


@functools.lru_cache(maxsize=None)
def _declared_types() -> dict[str, str]:
    """`Class.name` -> the type it returns or holds, from the type stubs beside this file."""
    stubs = ast.parse(FsPath(__file__).with_suffix(".pyi").read_text(encoding="utf-8"))
    return {
        f"{cls.name}.{item.name}": ast.unparse(item.returns)
        for cls in stubs.body
        if isinstance(cls, ast.ClassDef)
        for item in cls.body
        if isinstance(item, ast.FunctionDef) and item.returns is not None
    }


def _help_header(name: str, obj: Any) -> str:
    """`Design.measure(include_hardware=False) -> Measurements`, `AssemblyReport.passed: bool`."""
    if inspect.isclass(obj):
        return f"class {name}"
    declared = _declared_types().get(name)
    if not callable(obj):
        return f"{name}: {declared}" if declared else name
    try:
        sig = inspect.signature(obj)
    except (ValueError, TypeError):
        return f"{name}(...)"
    text = str(sig.replace(parameters=[p for p in sig.parameters.values() if p.name != "self"]))
    return f"{name}{text}" + (f" -> {declared}" if declared else "")


def _first_sentence(doc: str) -> str:
    paragraph = " ".join(doc.split("\n\n")[0].split())
    return re.split(r"(?<!e\.g)(?<!i\.e)\.(?: |$)", paragraph, maxsplit=1)[0]


def _format_object_help(name: str, obj: Any) -> str:
    # `[`Mesh`]` is a link of the Rust docs.
    doc = re.sub(r"\[(`[^`]*`)\](?:\([^)]*\))?", r"\1", inspect.getdoc(obj) or "")
    if not doc and name in _FALLBACK_DOCS:
        return _FALLBACK_DOCS[name]

    parts = [_help_header(name, obj)]
    if doc:
        parts.append(doc)
    if inspect.isclass(obj):
        members = _public_members(obj)
        if members:
            parts.append("Attributes / methods: " + ", ".join(members))
    return "\n\n".join(parts)


def _public_members(cls: type) -> list[str]:
    return [m for m in dir(cls) if not m.startswith("_")]


@functools.lru_cache(maxsize=None)
def _member_owners() -> dict[str, list[str]]:
    """Each method and field name -> the public classes that have it, in the order of `__all__`."""
    owners: dict[str, list[str]] = {}
    for cls_name in __all__:
        cls = globals()[cls_name]
        if inspect.isclass(cls):
            for member in _public_members(cls):
                owners.setdefault(member, []).append(cls_name)
    return owners


def _members_help(member: str) -> str:
    """One line for each class that has `member`: its signature and the first sentence on it."""
    lines = []
    longer = None
    for cls_name in _member_owners()[member]:
        name = f"{cls_name}.{member}"
        text = _format_object_help(name, getattr(globals()[cls_name], member))
        header, _, doc = text.partition("\n\n")
        line = f"{header} — {_first_sentence(doc)}" if doc else header
        lines.append(line)
        if longer is None and len(text) > len(line) + 1:
            longer = name
    more = f"\n\nMore on one: datum.help('{longer}')" if longer else ""
    return "\n".join(lines) + more


def help(topic: str | Any | None = None) -> str:
    """Return concise documentation for the `datum` Python API, a symbol, or a diagnostic code.

    Returns a `str` (never writes to stdout) so scripts, REPLs, and agents can inspect or
    print it directly.

    Args:
        topic:
            - `None`: categorized overview of the entire `datum` Python API.
            - A callable/class or symbol name (e.g. `"rail"`, `datum.move`, `"Design.mesh"`):
              formatted signature and docstring.
            - The bare name of a method or field (`"check_sweep"`, `"rendered"`): the same, or one
              line for each class that has it.
            - A category name (`"units"`, `"primitives"`, `"transforms"`, `"mechanisms"`,
              `"verification"`, `"measurement"`, `"history"`, `"printability"`,
              `"assembly_checks"`, `"interop"`).
            - A datum diagnostic code (e.g. `"E0368"`, `"W0369"`): section from `docs/ERRORS.md`.

    Example: `print(datum.help("rotate"))` or `print(datum.help("E0368"))`
    """
    if topic is None:
        body = "\n\n".join(section for _, section in _HELP_CATEGORIES)
        return (
            "datum CAD Python API\n"
            "====================\n\n"
            f"{body}\n\n"
            "Tip: datum.help('<name>') knows every function, class, method and field, also by its bare name,\n"
            "datum.help('<category>') a section of this list, datum.help('E0368') an error code."
        )

    if not isinstance(topic, str):
        obj_name = getattr(topic, "__qualname__", getattr(topic, "__name__", type(topic).__name__))
        return _format_object_help(obj_name, topic)

    key = topic.strip()
    if not key:
        return help(None)

    # Diagnostic code (E0368, W0369, D0001, N0001, ...)
    if _DIAG_CODE_RE.match(key.upper()):
        return _lookup_error_code(key)

    # Category shortcut
    lower = key.lower()
    for cat_name, cat_text in _HELP_CATEGORIES:
        if lower == cat_name:
            return cat_text

    # Dotted lookup (e.g. "Design.mesh", "Quantity.in_mm")
    ns = globals()
    if "." in key:
        parts = key.split(".")
        if parts[0] == "datum":
            parts = parts[1:]
        if parts and parts[0] in ns:
            cur: Any = ns[parts[0]]
            for attr in parts[1:]:
                if hasattr(cur, attr):
                    cur = getattr(cur, attr)
                else:
                    return f"No attribute '{attr}' on '{parts[0]}'. Call datum.help('{parts[0]}') for available members."
            return _format_object_help(".".join(parts), cur)

    # Symbol of the module, and the methods and fields of that name
    owners = _member_owners().get(key, [])
    if key in __all__:
        text = _format_object_help(key, ns[key])
        return f"{text}\n\n{_members_help(key)}" if owners else text
    if len(owners) == 1:
        return help(f"{owners[0]}.{key}")
    if owners:
        return _members_help(key)

    # Close matches
    choices = sorted(
        set(__all__)
        | {c for c, _ in _HELP_CATEGORIES}
        | set(_member_owners())
    )
    close = difflib.get_close_matches(key, choices, n=5, cutoff=0.5)
    hint = f" Did you mean: {', '.join(close)}?" if close else ""
    return f"Unknown datum help topic '{key}'.{hint} Call datum.help() for an API overview."


__all__ = [
    # Core types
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
    "DiagnosticLabel",
    "CheckReport",
    "ObligationOutcome",
    "Measurements",
    "VerifyReport",
    "AssemblyReport",
    "JointSide",
    "AssemblyJoint",
    "AssemblyBody",
    "PoseJoint",
    "PoseBody",
    "AssemblyPose",
    "MotionTravel",
    "MotionPair",
    "NearHardware",
    "OutsideRange",
    "UndecidedTravel",
    "AssemblyMotion",
    "RetentionObstacle",
    "RetentionClaim",
    "ParamInfo",
    "SlotBinding",
    "GuardInfo",
    "OriginStepInfo",
    "FaceOriginInfo",
    "LookupHit",
    "FusionExportResult",
    "BomItem",
    # Live geometry session & construction history types
    "Body",
    "FaceRef",
    "HistoryNode",
    "DesignHistory",
    # Direct exact geometry query types & functions
    "DistanceResult",
    "OverlapResult",
    "SectionCurveInfo",
    "SectionLoopInfo",
    "SectionResult",
    "RayHit",
    "distance",
    "overlap_volume",
    "section",
    "raycast",
    "render_png",
    "thin_walls",
    "audit_walls",
    "audit_noops",
    # Printability, overhang, wall-thickness & no-op audit types
    "OverhangRegion",
    "PartPrintability",
    "PrintabilityReport",
    "ThinWallInfo",
    "WallAuditReport",
    "NoopFinding",
    "NoopAuditReport",
    # Composable structured assembly check report types
    "CollisionPairInfo",
    "HardwareCollisionInfo",
    "CollisionCheckReport",
    "SweepCollisionInfo",
    "SweepCheckReport",
    "LoosePartInfo",
    "RetentionClaimInfo",
    "RestContactInfo",
    "RetentionCheckReport",
    "InsertionStepInfo",
    "InsertionCheckReport",
    "FastenerAccessInfo",
    "AccessibilityCheckReport",
    "MotionPairInfo",
    "MotionGapInfo",
    "MotionSweepInfo",
    "MotionCheckReport",
    # .datum module interop types & loaders
    "DatumModule",
    "DatumFunction",
    "DatumStruct",
    "import_datum",
    "module_from_source",
    # In-memory mesh & B-rep interop types
    "ArrayBuffer",
    "Mesh",
    "PlacedMesh",
    "DisplayFaceInfo",
    "DisplayEdgeInfo",
    "Brep",
    "BrepFrameInfo",
    "BrepSurfaceInfo",
    "BrepCurveInfo",
    "BrepCurve2dInfo",
    "BrepCoedgeInfo",
    "BrepLoopInfo",
    "BrepFaceInfo",
    "BrepEdgeInfo",
    "BrepVertexInfo",
    "BrepShellInfo",
    "BrepSolidInfo",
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
    "revolve_profile",
    "revolve_rect",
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
    # Help
    "help",
]
