//! The solid as the sweep needs it: faces and edges, and a mesh to begin searches at.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use occt_bnd::brep_bnd_lib;
use occt_bndbase::uv_bounds::uv_bounds;
use occt_bndbase::BndBox;
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, Surface};
use occt_gp::{Pnt, Pnt2d, Vec3};
use occt_mesh::{IncrementalMesh, Parameters};
use occt_parallel::tick;
use occt_topo::brep::{tool, Continuity};
use occt_topo::brep_tools::clean;
use occt_topo::poly::{HTriangulation, PolygonOnTriangulation};
use occt_topo::top_exp::{map_shapes, vertices};
use occt_topo::{
    Builder, Edge, Explorer, Face, IndexedMapOfShape, Location, Orientation, Shape, ShapeEnum,
};

use super::curves::{first_places, PARTS};
use super::{each, CoEdge, Options, SrcEdge, Step, Stop, Surf, Sweep, Trace, Vec2};

/// Numbers that are none where the kernel has no value.
pub(super) fn point(c: &HCurve, t: f64) -> Pnt {
    c.d0(t)
        .unwrap_or_else(|_| Pnt::new(f64::NAN, f64::NAN, f64::NAN))
}

/// Numbers that are none where the kernel has no value.
pub(super) fn place(c: &HCurve2d, t: f64) -> Pnt2d {
    c.d0(t).unwrap_or_else(|_| Pnt2d::new(f64::NAN, f64::NAN))
}

fn halfway(a: Pnt2d, b: Pnt2d) -> Pnt2d {
    Pnt2d::from_xy((a.xy() + b.xy()).divided(2.0))
}

fn unusable<T>(why: &str) -> Step<T> {
    Err(Stop::Unusable(why.into(), None))
}

impl Surf {
    /// z of the outward unit normal.
    pub fn normal_z(&self, u: f64, v: f64) -> f64 {
        let at = |u: f64, v: f64| {
            let d = self.d1(u, v);
            let n = d.d1u.crossed(&d.d1v);
            let m = n.magnitude();
            (m > 1e-9 * (d.d1u.magnitude() + d.d1v.magnitude())).then(|| self.sign * n.z() / m)
        };
        if let Some(z) = at(u, v) {
            return z;
        }
        // A pole or an apex has no normal of its own: the limit along a parameter line into the face.
        let (hu, hv) = ((self.u1 - self.u0) * 1e-5, (self.v1 - self.v0) * 1e-5);
        [(0.0, hv), (0.0, -hv), (hu, 0.0), (-hu, 0.0)]
            .into_iter()
            .map(|(du, dv)| (u + du, v + dv))
            .filter(|&(x, y)| {
                x >= self.u0 - 1e-12
                    && x <= self.u1 + 1e-12
                    && y >= self.v0 - 1e-12
                    && y <= self.v1 + 1e-12
            })
            .find_map(|(x, y)| at(x, y))
            .unwrap_or(0.0)
    }

    /// z of the surface's own normal, not made a unit, its derivatives along u and v, and the length of that normal: `(g,
    /// gu, gv, m)`.
    pub fn g(&self, u: f64, v: f64) -> (f64, f64, f64, f64) {
        let d = self.d2(u, v);
        let gu = (d.d2u.crossed(&d.d1v) + d.d1u.crossed(&d.d2uv)).z();
        let gv = (d.d2uv.crossed(&d.d1v) + d.d1u.crossed(&d.d2v)).z();
        let n = d.d1u.crossed(&d.d1v);
        (n.z(), gu, gv, n.magnitude())
    }
}

/// A side of the patch that a face is a part of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Rim {
    LowU,
    HighU,
    LowV,
    HighV,
}

impl Rim {
    /// Which side of the patch with the bounds `u0`, `u1`, `v0`, `v1` a border runs along from `a` to `b`.
    fn of(bounds: [f64; 4], pc: &HCurve2d, a: f64, b: f64) -> Option<Rim> {
        let [u0, u1, v0, v1] = bounds;
        let (tu, tv) = (1e-7 * (u1 - u0), 1e-7 * (v1 - v0));
        let q: Vec<Pnt2d> = (0..=8)
            .map(|i| place(pc, a + (b - a) * f64::from(i) / 8.0))
            .collect();
        [Rim::LowU, Rim::HighU, Rim::LowV, Rim::HighV]
            .into_iter()
            .find(|rim| {
                q.iter().all(|q| match rim {
                    Rim::LowU => (q.x() - u0).abs() < tu,
                    Rim::HighU => (q.x() - u1).abs() < tu,
                    Rim::LowV => (q.y() - v0).abs() < tv,
                    Rim::HighV => (q.y() - v1).abs() < tv,
                })
            })
    }

    fn along_v(self) -> bool {
        matches!(self, Rim::LowU | Rim::HighU)
    }
}

enum Nodes {
    /// At these u and v.
    Grid(Vec<f64>, Vec<f64>),
    /// From the kernel, and where it is.
    Mesh(HTriangulation, Location),
}

/// The nodes of its face that a border runs over, and the parameters there.
type Line = (Vec<usize>, Vec<f64>);

fn asked(options: &Options) -> Parameters {
    Parameters {
        deflection: options.mesh,
        angle: options.ang,
        in_parallel: true,
        relative: false,
        min_size: 1e-5,
        allow_quality_decrease: false,
        ..Parameters::default()
    }
}

/// Meshes the solid. Per face: whether it gets a grid of its own instead of the kernel's mesh.
fn mesh_solid(src: &Shape, faces: &[Face], options: &Options) -> Step<Vec<bool>> {
    if options.sketch {
        return Ok(vec![true; faces.len()]);
    }
    if !options.grown {
        IncrementalMesh::perform(src, asked(options))?;
        return Ok(vec![false; faces.len()]);
    }
    // The kernel's mesher does not come back from a face that folds.
    let laid = each(faces.len(), |i| -> Step<bool> {
        let (u0, u1, v0, v1) = uv_bounds(&faces[i])?;
        Ok(Explorer::find(&faces[i], ShapeEnum::Edge).all(|e| {
            let (pc, a, b, _) = tool::curve_on_surface(&Edge::from_shape_unchecked(e), &faces[i]);
            pc.is_some_and(|pc| Rim::of([u0, u1, v0, v1], &pc, a, b).is_some())
        }))
    });
    let laid = laid.into_iter().collect::<Step<Vec<bool>>>()?;
    let rest = Builder.make_compound();
    for (face, _) in faces.iter().zip(&laid).filter(|(_, &laid)| !laid) {
        Builder.add(&rest, face)?;
    }
    IncrementalMesh::perform(&rest, asked(options))?;
    Ok(laid)
}

/// Now and then the mesher leaves out a sound face, and takes it with other settings.
fn mesh_of(face: &Face, options: &Options) -> Step<Option<(HTriangulation, Location)>> {
    // By how much the deflection and the angle are changed.
    const OTHERS: [(f64, f64); 7] = [
        (2.5, 1.0),
        (0.5, 1.0),
        (5.0, 1.0),
        (1.0, 2.5),
        (1.0, 0.4),
        (0.1, 0.4),
        (0.02, 0.1),
    ];
    let mut found = tool::triangulation(face);
    for (finer, angle) in OTHERS {
        if found.0.is_some() {
            break;
        }
        let first = asked(options);
        let other = Parameters {
            deflection: first.deflection * finer,
            angle: first.angle * angle,
            min_size: 1e-7,
            in_parallel: false,
            ..first
        };
        IncrementalMesh::perform(face, other)?;
        found = tool::triangulation(face);
    }
    Ok(found
        .0
        .filter(|mesh| mesh.read().has_uv_nodes())
        .map(|mesh| (mesh, found.1)))
}

/// A face with its nodes: of a grid of its own if it is `laid`.
fn read_face(face: &Face, laid: bool, options: &Options) -> Step<(Surf, Nodes)> {
    let Some(s) = tool::surface_transformed(face)? else {
        return unusable("a face has no surface");
    };
    let s = match &*s {
        Surface::RectangularTrimmed(patch) => patch.basis_surface().clone(),
        _ => s,
    };
    let (u0, u1, v0, v1) = uv_bounds(face)?;
    let (su0, su1, sv0, sv1) = s.bounds();
    let mut surf = Surf {
        face: face.clone(),
        sign: if face.orientation() == Orientation::Reversed {
            -1.0
        } else {
            1.0
        },
        side: false,
        trace: None,
        u_periodic: s.is_u_periodic(),
        v_periodic: s.is_v_periodic(),
        plane: matches!(&*s, Surface::Plane(_)),
        rect: false,
        s,
        u0,
        u1,
        v0,
        v1,
        su0,
        su1,
        sv0,
        sv1,
        uv: Vec::new(),
        p: Vec::new(),
        g: Vec::new(),
        sn: Vec::new(),
        t: Vec::new(),
        t0: Vec::new(),
        class: OnceLock::new(),
    };
    let mesh = if laid { None } else { mesh_of(face, options)? };
    let nodes = match mesh {
        Some((mesh, at)) => {
            let known = mesh.read();
            surf.uv.clone_from(&known.uv_nodes);
            surf.p = known
                .nodes
                .iter()
                .map(|p| p.transformed(at.transformation()))
                .collect();
            surf.t = known.triangles.iter().map(|t| t.map(|n| n - 1)).collect();
            drop(known);
            Nodes::Mesh(mesh, at)
        }
        None => {
            let (gu, gv) = lay_grid(&mut surf, options)?;
            Nodes::Grid(gu, gv)
        }
    };
    Ok((surf, nodes))
}

/// How many steps a grid over the patch takes along u, or along v: as many as the turning of the surface asks for, over a
/// few lines.
fn steps(s: &Surf, along_u: bool, options: &Options) -> usize {
    const N: u32 = 24;
    let mut most = 0.0_f64;
    for w in [0.02, 0.27, 0.5, 0.73, 0.98] {
        let (mut turn, mut length) = (0.0, 0.0);
        let mut last: Option<(Vec3, Pnt)> = None;
        for i in 0..=N {
            let t = (f64::from(i) + 0.01) / (f64::from(N) + 0.02);
            let (x, y) = if along_u { (t, w) } else { (w, t) };
            let d = s.d1(s.u0 + (s.u1 - s.u0) * x, s.v0 + (s.v1 - s.v0) * y);
            let normal = d.d1u.crossed(&d.d1v);
            if let Some((was, from)) = last {
                if normal.magnitude() > 1e-12 && was.magnitude() > 1e-12 {
                    turn += normal.angle(&was).unwrap_or(0.0);
                }
                length += d.p.distance(&from);
            }
            last = Some((normal, d.p));
        }
        most = most
            .max(turn / options.ang)
            .max((length * turn / 8.0 / options.mesh).sqrt());
    }
    (most.ceil() as usize).clamp(2, if options.sketch { 48 } else { 24 })
}

/// A grid over the patch for a face that has no mesh from the kernel: the u and v of its lines. It only says where to look,
/// and does if all borders of the face run along the sides of the patch. For a sketch they need not.
fn lay_grid(s: &mut Surf, options: &Options) -> Step<(Vec<f64>, Vec<f64>)> {
    let lines = |n: usize, from: f64, to: f64| -> Vec<f64> {
        (0..=n)
            .map(|i| from + (to - from) * i as f64 / n as f64)
            .collect()
    };
    let mut gu = lines(steps(s, true, options), s.u0, s.u1);
    let mut gv = lines(steps(s, false, options), s.v0, s.v1);
    for e in Explorer::find(&s.face, ShapeEnum::Edge) {
        let (pc, a, b, _) = tool::curve_on_surface(&Edge::from_shape_unchecked(e), &s.face);
        let rim = pc.and_then(|pc| Some((Rim::of([s.u0, s.u1, s.v0, s.v1], &pc, a, b)?, pc)));
        let Some((rim, pc)) = rim else {
            if options.sketch {
                continue;
            }
            return unusable("a face could not be meshed");
        };
        for t in [a, b] {
            let q = place(&pc, t);
            if rim.along_v() {
                gv.push(q.y());
            } else {
                gu.push(q.x());
            }
        }
    }
    for g in [&mut gu, &mut gv] {
        g.sort_by(f64::total_cmp);
        let same = 1e-7 * (g[g.len() - 1] - g[0]);
        g.dedup_by(|y, x| *y - *x < same);
    }
    s.uv = gu
        .iter()
        .flat_map(|&u| gv.iter().map(move |&v| Pnt2d::new(u, v)))
        .collect();
    s.p = s.uv.iter().map(|&q| s.at(q)).collect();
    let m = gv.len();
    for i in 0..gu.len() - 1 {
        for a in i * m..i * m + m - 1 {
            let b = a + m;
            s.t.extend([[a, b, b + 1], [a, b + 1, a + 1]]);
        }
    }
    Ok((gu, gv))
}

/// A border between the parameters `ends`, on the nodes of a grid.
fn line_on_grid(s: &Surf, gu: &[f64], gv: &[f64], ends: [f64; 2], pc: &HCurve2d) -> Line {
    let [f, l] = ends;
    let Some(rim) = Rim::of([s.u0, s.u1, s.v0, s.v1], pc, f, l) else {
        return (vec![0, 0], vec![f, l]);
    };
    let g = if rim.along_v() { gv } else { gu };
    let along = |t: f64| {
        let q = place(pc, t);
        if rim.along_v() {
            q.y()
        } else {
            q.x()
        }
    };
    let (a, b) = (along(f), along(l));
    let same = 1e-6 * (g[g.len() - 1] - g[0]);
    let m = gv.len();
    let mut line: Vec<(usize, f64)> = Vec::new();
    for (i, &x) in g.iter().enumerate() {
        if x < a.min(b) - same || x > a.max(b) + same {
            continue;
        }
        let (mut t0, mut t1) = (f, l);
        for _ in 0..60 {
            let t = (t0 + t1) / 2.0;
            if (along(t) < x) == (a < b) {
                t0 = t;
            } else {
                t1 = t;
            }
        }
        let mut t = (t0 + t1) / 2.0;
        if (x - a).abs() <= same {
            t = f;
        }
        if (x - b).abs() <= same {
            t = l;
        }
        let node = match rim {
            Rim::LowU => i,
            Rim::HighU => (gu.len() - 1) * m + i,
            Rim::LowV => i * m,
            Rim::HighV => i * m + m - 1,
        };
        line.push((node, t));
    }
    if a > b {
        line.reverse();
    }
    line.into_iter().unzip()
}

/// A border on the nodes of the kernel's mesh.
fn line_on_mesh(
    s: &Surf,
    mesh: &HTriangulation,
    at: &Location,
    e: &Edge,
    pc: &HCurve2d,
) -> Step<Line> {
    let line_of = |e: &Edge| {
        tool::polygon_on_triangulation(e, Some(mesh), at).filter(|line| line.has_parameters())
    };
    let Some(mut line) = line_of(e) else {
        return unusable("an edge has no mesh polygon");
    };
    // A seam has two: the one whose nodes lie on this parameter curve.
    let off = |line: &PolygonOnTriangulation| {
        let m = line.nodes.len().div_ceil(2) - 1;
        place(pc, line.parameters[m]).distance(&s.uv[line.nodes[m] - 1])
    };
    if let Some(other) = line_of(&e.reversed()) {
        if off(&other) < off(&line) {
            line = other;
        }
    }
    Ok((
        line.nodes.iter().map(|n| n - 1).collect(),
        line.parameters.clone(),
    ))
}

#[derive(Default)]
struct Known {
    edges: IndexedMapOfShape,
    corners: IndexedMapOfShape,
}

/// A face's mesh while its triangles are divided, with the lines of its borders on it.
struct Dividing {
    uv: Vec<Pnt2d>,
    p: Vec<Pnt>,
    g: Vec<f64>,
    t: Vec<[usize; 3]>,
    lines: Vec<Line>,
}

struct Divided {
    mesh: Dividing,
    sn: Vec<i8>,
    side: bool,
    rect: bool,
}

/// A side of a triangle by its nodes, the smaller first.
pub(super) fn side_of(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

impl Dividing {
    /// Whether the normal's z bends so much along a triangle's side that it could hide a sign change.
    fn hides_a_turn(&self, s: &Surf, level: usize, gzero: f64) -> bool {
        self.t.iter().any(|t| {
            tick();
            (0..3).any(|j| {
                let (a, b) = (t[j], t[(j + 1) % 3]);
                if a > b && level > 0 {
                    return false;
                }
                let (ga, gb) = (self.g[a], self.g[b]);
                if ga.abs().min(gb.abs()) > 0.5 {
                    return false;
                }
                let m = halfway(self.uv[a], self.uv[b]);
                let gm = s.normal_z(m.x(), m.y());
                let e = (gm - (ga + gb) / 2.0).abs();
                let mx = ga.abs().max(gb.abs());
                if mx < gzero * 10.0 && gm.abs() < gzero * 10.0 {
                    return false;
                }
                let near = ga * gb <= 0.0
                    || gm * ga <= 0.0
                    || ga.abs().min(gb.abs()).min(gm.abs()) < 2.0 * e;
                near && e > 0.1 * mx
            })
        })
    }

    /// Divides every triangle into four. A new node on a border lies on its parameter curve, `borders[i]` for `lines[i]`.
    fn divide(&mut self, s: &Surf, borders: &[&HCurve2d]) {
        let mut on_border = BTreeMap::new();
        for (i, (nd, _)) in self.lines.iter().enumerate() {
            for (k, n) in nd.windows(2).enumerate() {
                on_border.insert(side_of(n[0], n[1]), (i, k));
            }
        }
        let mut middle: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut divided = Vec::with_capacity(self.t.len() * 4);
        for t in std::mem::take(&mut self.t) {
            tick();
            let [a, b, c] = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| {
                *middle.entry(side_of(a, b)).or_insert_with(|| {
                    let q = match on_border.get(&side_of(a, b)) {
                        Some(&(i, k)) => {
                            let at = &self.lines[i].1;
                            place(borders[i], (at[k] + at[k + 1]) / 2.0)
                        }
                        None => halfway(self.uv[a], self.uv[b]),
                    };
                    self.uv.push(q);
                    self.p.push(s.at(q));
                    self.g.push(s.normal_z(q.x(), q.y()));
                    self.uv.len() - 1
                })
            });
            divided.extend([[t[0], a, c], [a, t[1], b], [c, b, t[2]], [a, b, c]]);
        }
        self.t = divided;
        for (nd, at) in &mut self.lines {
            let mut line: Line = (Vec::new(), Vec::new());
            for k in 0..nd.len() {
                if k > 0 {
                    if let Some(&n) = middle.get(&side_of(nd[k - 1], nd[k])) {
                        line.0.push(n);
                        line.1.push((at[k - 1] + at[k]) / 2.0);
                    }
                }
                line.0.push(nd[k]);
                line.1.push(at[k]);
            }
            (*nd, *at) = line;
        }
    }

    /// The signs of the normal's z at the nodes. None (all 0) where the face stands upright all over: a flat or round one if
    /// it stands over a line, any other one if its normal says so.
    fn signs(&self, s: &Surf, gzero: f64) -> Option<Vec<i8>> {
        let mut around = vec![0.0; self.p.len()];
        let mut most = self.g.iter().fold(0.0_f64, |most, g| most.max(g.abs()));
        for t in &self.t {
            let [a, b, c] = t.map(|n| self.uv[n].xy());
            let m = (a + b + c).divided(3.0);
            let g = s.normal_z(m.x(), m.y());
            most = most.max(g.abs());
            for &n in t {
                around[n] += g;
            }
        }
        let sign = |(&g, &around): (&f64, &f64)| {
            let g = if g.abs() < gzero { around } else { g };
            if g < 0.0 {
                -1
            } else {
                1
            }
        };
        let is_upright = match &*s.s {
            Surface::Plane(_) | Surface::Cylinder(_) => s.trace.is_some(),
            _ => most < gzero,
        };
        (!is_upright).then(|| self.g.iter().zip(&around).map(sign).collect())
    }
}

impl Sweep {
    /// Reads the solid and meshes it (the mesh stays on `s`).
    pub fn load(&mut self, s: &Shape) -> Step {
        self.src = s.clone();
        build_curves3d(&self.src, 1e-5, Continuity::C1, 14, 0)?;
        clean(&self.src, false)?;
        let mut around = BndBox::new();
        brep_bnd_lib::add(&self.src, &mut around, false)?;
        let (x0, y0, z0, x1, y1, z1) = around.get()?;
        (self.lo, self.hi) = ([x0, y0, z0], [x1, y1, z1]);
        self.maxlen = f64::hypot(x1 - x0, y1 - y0) / 200.0;

        let mut faces = IndexedMapOfShape::new();
        map_shapes(&self.src, ShapeEnum::Face, &mut faces);
        let faces: Vec<Face> = faces
            .iter()
            .map(|f| Face::from_shape_unchecked(f.clone()))
            .collect();
        let laid = mesh_solid(&self.src, &faces, &self.options)?;
        let mut known = Known::default();
        for (face, laid) in faces.iter().zip(laid) {
            tick();
            let (surf, nodes) = read_face(face, laid, &self.options)?;
            self.faces.push(surf);
            self.take_borders(&nodes, &mut known)?;
        }
        if let Some(e) = self.edges.iter().find(|e| e.ce.len() != 2) {
            let middle = e.c.d0((e.f + e.l) / 2.0).ok();
            return unusable("the part is not a closed manifold solid")
                .map_err(|stop: Stop| stop.on_part(middle));
        }
        self.find_traces();
        self.divide_meshes();
        Ok(())
    }

    /// Which flat and round faces stand upright, and over which lines.
    fn find_traces(&mut self) {
        let mut uses = vec![Vec::new(); self.faces.len()];
        for c in &self.coedges {
            uses[c.face].push(c);
        }
        let traces = each(self.faces.len(), |f| self.trace_of(f, &uses[f]));
        for (s, trace) in self.faces.iter_mut().zip(traces) {
            s.trace = trace;
        }
        for c in &self.coedges {
            let e = &mut self.edges[c.edge];
            e.trace = e.trace.or(self.faces[c.face].trace);
        }
    }

    /// The line that face `f` with the borders `uses` stands over. None if it is neither flat nor round, or if it leans: if
    /// its own border goes farther aside from the line than new curves are exact to, and than the edge is loose there. How
    /// steep it is says little: a face that leans by 1e-7 goes aside by as good as nothing if it is low, and by a strip of
    /// its own if it is high.
    fn trace_of(&self, f: usize, uses: &[&CoEdge]) -> Option<Trace> {
        let s = &self.faces[f];
        let axis = match &*s.s {
            Surface::Plane(plane) => *plane.pln().axis(),
            Surface::Cylinder(cylinder) => *cylinder.axis(),
            _ => return None,
        };
        let (o, d) = (*axis.location(), *axis.direction());
        let level = f64::hypot(d.x(), d.y());
        if s.plane != (level > d.z().abs()) {
            return None;
        }
        let mut places: Vec<(Pnt, f64)> = Vec::new();
        for c in uses {
            let e = &self.edges[c.edge];
            let along = first_places(e, PARTS).into_iter();
            places.extend(along.map(|t| (s.at(place(&c.pc, t)), e.tol)));
        }
        if places.is_empty() {
            return None;
        }
        let middle = |of: &dyn Fn(&Pnt) -> f64| {
            let ends = places.iter().map(|(p, _)| of(p));
            let (lo, hi) = ends.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
            (lo + hi) / 2.0
        };
        let seen = |p: &Pnt| -> Vec2 { [p.x(), p.y()] };
        let trace = match &*s.s {
            Surface::Cylinder(cylinder) => {
                // The axis where it is half as high as the face.
                let up = (middle(&|p| p.z()) - o.z()) / d.z();
                Trace::Round {
                    middle: [o.x() + d.x() * up, o.y() + d.y() * up],
                    radius: cylinder.radius(),
                }
            }
            _ => {
                let across = [d.x() / level, d.y() / level];
                let line = Trace::Straight {
                    o: seen(&o),
                    across,
                };
                let aside = middle(&|p| line.off(seen(p)));
                Trace::Straight {
                    o: [o.x() + across[0] * aside, o.y() + across[1] * aside],
                    across,
                }
            }
        };
        let is_on = |(p, tol): &(Pnt, f64)| trace.off(seen(p)).abs() <= tol.max(self.options.fit);
        places.iter().all(is_on).then_some(trace)
    }

    /// Reads the borders of the last face.
    fn take_borders(&mut self, nodes: &Nodes, known: &mut Known) -> Step {
        let face = self.faces.len() - 1;
        for e in Explorer::find(&self.faces[face].face.clone(), ShapeEnum::Edge) {
            let e = Edge::from_shape_unchecked(e);
            if tool::degenerated(&e)
                || matches!(
                    e.orientation(),
                    Orientation::Internal | Orientation::External
                )
            {
                continue;
            }
            let edge = self.take_edge(&e, known)?;
            let s = &self.faces[face];
            let Some(pc) = tool::curve_on_surface(&e, &s.face).0 else {
                return unusable("an edge has no parameter curve");
            };
            let src = &mut self.edges[edge];
            let (nd, param_at) = match nodes {
                Nodes::Grid(gu, gv) => line_on_grid(s, gu, gv, [src.f, src.l], &pc),
                Nodes::Mesh(mesh, at) => line_on_mesh(s, mesh, at, &e, &pc)?,
            };
            src.ce.push(self.coedges.len());
            self.coedges.push(CoEdge {
                face,
                edge,
                rev: e.orientation() == Orientation::Reversed,
                pc,
                nd,
                param_at,
                trans: BTreeMap::new(),
            });
        }
        Ok(())
    }

    /// The place of an edge in the list, where it is put if it is new.
    fn take_edge(&mut self, e: &Edge, known: &mut Known) -> Step<usize> {
        let number = known.edges.add(e);
        if number <= self.edges.len() {
            return Ok(number - 1);
        }
        let e = e.oriented(Orientation::Forward);
        let (Some(mut c), f, l) = tool::curve_transformed(&e)? else {
            return unusable("an edge has no curve");
        };
        while let Curve::Trimmed(part) = &*c {
            c = part.basis_curve().clone();
        }
        let (a, b) = vertices(&e, false);
        if a.is_null() || b.is_null() {
            return unusable("an edge has no end points");
        }
        let v = [a, b].map(|corner| {
            let number = known.corners.add(&corner);
            if number > self.ends.len() {
                self.ends.push(tool::pnt(&corner));
            }
            number - 1
        });
        let tol = tool::tolerance_edge(&e);
        self.edges.push(SrcEdge {
            v: Some(v),
            e,
            c,
            f,
            l,
            ce: Vec::new(),
            tol,
            trace: None,
        });
        Ok(self.edges.len() - 1)
    }

    /// Splits the triangles of every face until the normal's z runs nearly straight along each side that could hide a sign
    /// change: a nearly vertical, nearly flat patch gets few triangles from the mesher, whatever its slope does.
    fn divide_meshes(&mut self) {
        let mut uses = vec![Vec::new(); self.faces.len()];
        for (i, c) in self.coedges.iter().enumerate() {
            uses[c.face].push(i);
        }
        let divided = each(self.faces.len(), |f| self.divided_mesh(f, &uses[f]));
        for ((s, uses), divided) in self.faces.iter_mut().zip(&uses).zip(divided) {
            let Divided {
                mesh,
                sn,
                side,
                rect,
            } = divided;
            s.t0 = std::mem::replace(&mut s.t, mesh.t);
            (s.uv, s.p, s.g) = (mesh.uv, mesh.p, mesh.g);
            (s.sn, s.side, s.rect) = (sn, side, rect);
            for (&c, line) in uses.iter().zip(mesh.lines) {
                (self.coedges[c].nd, self.coedges[c].param_at) = line;
            }
        }
    }

    fn divided_mesh(&self, f: usize, uses: &[usize]) -> Divided {
        let s = &self.faces[f];
        let uses: Vec<&CoEdge> = uses.iter().map(|&c| &self.coedges[c]).collect();
        let borders: Vec<&HCurve2d> = uses.iter().map(|c| &c.pc).collect();
        let mut mesh = Dividing {
            uv: s.uv.clone(),
            p: s.p.clone(),
            g: s.uv.iter().map(|q| s.normal_z(q.x(), q.y())).collect(),
            t: s.t.clone(),
            lines: uses
                .iter()
                .map(|c| (c.nd.clone(), c.param_at.clone()))
                .collect(),
        };
        let gzero = self.options.gzero;
        for level in 0..6 {
            if mesh.t.len() >= 60000 || !mesh.hides_a_turn(s, level, gzero) {
                break;
            }
            mesh.divide(s, &borders);
        }
        let sn = mesh.signs(s, gzero);
        Divided {
            side: sn.is_none(),
            sn: sn.unwrap_or_else(|| vec![0; mesh.p.len()]),
            rect: self.is_whole_patch(s, &uses),
            mesh,
        }
    }

    /// Whether a face is all of its surface: then every place of that is inside.
    fn is_whole_patch(&self, s: &Surf, uses: &[&CoEdge]) -> bool {
        if s.u_periodic || s.v_periodic || s.plane {
            return false;
        }
        let (su, sv) = (s.su1 - s.su0, s.sv1 - s.sv0);
        let bounded = su < 1e50 && sv < 1e50;
        if !bounded
            || (s.u0 - s.su0).abs() + (s.u1 - s.su1).abs() > 1e-7 * su
            || (s.v0 - s.sv0).abs() + (s.v1 - s.sv1).abs() > 1e-7 * sv
        {
            return false;
        }
        uses.iter().all(|c| {
            let e = &self.edges[c.edge];
            Rim::of([s.su0, s.su1, s.sv0, s.sv1], &c.pc, e.f, e.l).is_some()
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use occt_gp::{gp, Trsf};
    use occt_prim::api::MakeOneAxis;

    use super::super::mend::polyhedron;
    use super::*;
    use crate::transforms::transformed;

    /// A block, `high`, whose side at x = 10 leans out by `by` up there.
    fn leaning(high: f64, by: f64) -> Shape {
        let level = |x: f64, z: f64| {
            [[0.0, 0.0], [x, 0.0], [x, 8.0], [0.0, 8.0]].map(|[x, y]| Pnt::new(x, y, z))
        };
        let points = [level(10.0, 0.0), level(10.0 + by, high)].concat();
        let faces = [
            vec![3, 2, 1, 0],
            vec![4, 5, 6, 7],
            vec![0, 1, 5, 4],
            vec![1, 2, 6, 5],
            vec![2, 3, 7, 6],
            vec![3, 0, 4, 7],
        ];
        polyhedron(&points, &faces).unwrap()
    }

    #[test]
    fn a_face_is_upright_if_its_edges_lie_on_one_line_of_the_map() {
        // It counts how far they are from it, not how steep the face is.
        for (high, by, is_upright) in [
            (5.0, 0.0, true),
            (5.0, 1e-5, true),
            (5.0, 1e-3, false),
            (1e-3, 1e-5, true),
            (2000.0, 1.8e-4, false),
        ] {
            let mut s = Sweep::default();
            s.load(&leaning(high, by)).unwrap();
            s.make_curves().unwrap();
            let is_side = |s: &&Surf| {
                s.normal_z(0.0, 0.0).abs() < 0.5 && s.at(Pnt2d::new(0.0, 0.0)).x() > 9.0
            };
            let leaning: Vec<&Surf> = s
                .faces
                .iter()
                .filter(is_side)
                .filter(|s| s.d1(0.0, 0.0).d1u.crossed(&s.d1(0.0, 0.0).d1v).x().abs() > 0.5)
                .collect();
            assert_eq!(leaning.len(), 1);
            assert_eq!(
                (leaning[0].side, leaning[0].trace.is_some()),
                (is_upright, is_upright),
                "{high} {by}"
            );
            let Some(trace) = leaning[0].trace else {
                continue;
            };
            let above = s.curves.iter().filter(|k| k.trace == Some(trace));
            let mut count = 0;
            for k in above {
                count += 1;
                let along =
                    (0..=4).map(|i| s.curve_point(k, k.ta + (k.tb - k.ta) * f64::from(i) / 4.0));
                for p in along.chain(k.g.map(|g| s.ends[g])) {
                    assert!(trace.off([p.x(), p.y()]).abs() < 1e-13);
                }
            }
            assert_eq!(count, 2);
        }
    }

    #[test]
    fn a_round_end_that_leans_is_not_upright_however_the_part_is_meshed() {
        // For a sketch nobody looks where its border runs: there the mesh knows no more of that than one place.
        let drum = MakeOneAxis::cylinder(5.0, 8.0).solid().unwrap();
        for (turn, is_upright) in [(FRAC_PI_2, true), (1.2, false)] {
            let mut by = Trsf::default();
            by.set_rotation(&gp::OY, turn);
            let drum = transformed(&drum.clone().into(), &by).unwrap();
            for sketch in [false, true] {
                let mut s = Sweep::default();
                s.options.sketch = sketch;
                s.load(&drum).unwrap();
                let ends = s.faces.iter().filter(|s| s.plane);
                let upright: Vec<bool> = ends.map(|s| s.trace.is_some()).collect();
                assert_eq!(upright, [is_upright; 2], "{turn} {sketch}");
            }
        }
    }
}
