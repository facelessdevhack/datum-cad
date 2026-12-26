// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_Circle, BRepMesh_CircleInspector, BRepMesh_CircleTool (ModelingAlgorithms/TKMesh/BRepMesh): the circles
//! through the corners of the triangles, and which of them hold a point.

use crate::cells::Cells;
use occt_gp::{gp, precision, XY};

/// BRepMesh_Circle
#[derive(Clone, Copy, Debug, Default)]
pub struct Circle {
    location: XY,
    radius: f64,
}

impl Circle {
    pub fn new(location: XY, radius: f64) -> Self {
        Circle { location, radius }
    }
    #[inline]
    pub fn location(&self) -> &XY {
        &self.location
    }
    #[inline]
    pub fn radius(&self) -> f64 {
        self.radius
    }
    pub fn set_radius(&mut self, r: f64) {
        self.radius = r;
    }
}

/// BRepMesh_CircleTool, with the BRepMesh_CircleInspector that it asks. A circle has the number of its triangle.
#[derive(Clone)]
pub struct CircleTool {
    cells: Cells,
    circles: Vec<Circle>,
    /// What Select found last.
    shot: Vec<usize>,
    face_min: XY,
    face_max: XY,
    /// With so many entries in the cells those of deleted circles are taken out.
    purge_at: usize,
}

/// Fewer entries than this are not worth a look at all of them.
const FEW_ENTRIES: usize = 1 << 20;

impl CircleTool {
    pub fn new(reserved_size: usize) -> Self {
        CircleTool {
            cells: Cells::new(10.0, 10.0),
            circles: Vec::with_capacity(reserved_size.max(64)),
            shot: Vec::new(),
            face_min: XY::new(0.0, 0.0),
            face_max: XY::new(0.0, 0.0),
            purge_at: FEW_ENTRIES,
        }
    }
    /// SetMinMaxSize: only cells between these two points get circles.
    pub fn set_min_max_size(&mut self, min: XY, max: XY) {
        self.face_min = min;
        self.face_max = max;
    }
    /// SetCellSize: takes the circles out of all cells.
    pub fn set_cell_size(&mut self, size_x: f64, size_y: f64) {
        self.cells = Cells::new(size_x, size_y);
        self.purge_at = FEW_ENTRIES;
    }
    pub fn is_empty(&self) -> bool {
        self.circles.is_empty()
    }
    /// The entries of all cells together.
    pub fn held(&self) -> usize {
        self.cells.held()
    }
    /// MakeCircle: the centre and the radius, None where the points lie together or in a line.
    pub fn make_circle(p1: &XY, p2: &XY, p3: &XY) -> Option<(XY, f64)> {
        let sq_precision = precision::p_confusion() * precision::p_confusion();
        let first_edge = p2.subtracted(*p1);
        let second_edge = p3.subtracted(*p1);
        let sq_mod2 = first_edge.square_modulus();
        let sq_mod3 = second_edge.square_modulus();
        if p3.subtracted(*p2).square_modulus() < sq_precision || sq_mod3 < sq_precision || sq_mod2 < sq_precision {
            return None;
        }
        let d = 2.0 * first_edge.crossed(second_edge);
        if d.abs() < gp::resolution() {
            return None;
        }
        // Squared edge lengths avoid cancellation from absolute coordinates.
        let inv_d = 1.0 / d;
        let location = XY::new(
            p1.x() + (sq_mod2 * second_edge.y() - sq_mod3 * first_edge.y()) * inv_d,
            p1.y() + (first_edge.x() * sq_mod3 - second_edge.x() * sq_mod2) * inv_d,
        );
        let sq = |p: &XY| p.subtracted(location).square_modulus();
        let radius = sq(p1).max(sq(p2)).max(sq(p3)).sqrt() + 2.0 * f64::EPSILON;
        Some((location, radius))
    }
    /// Bind(Index, Circle)
    pub fn bind(&mut self, index: usize, location: XY, radius: f64) {
        if index >= self.circles.len() {
            self.circles.resize(index + 1, Circle::default());
        }
        self.circles[index] = Circle::new(location, radius);
        self.fill_cells(index);
        if self.cells.held() > self.purge_at {
            // (Else those of cells that nobody asks for any more would stay.)
            let circles = &self.circles;
            self.cells.purge(|i| circles[i].radius >= 0.0);
            self.purge_at = FEW_ENTRIES.max(2 * self.cells.held());
        }
        if self.cells.are_too_large() {
            self.halve_cells();
        }
    }
    /// Sorts the circles into smaller cells (not in OCCT, whose cells follow the nodes of the outline: a long cone has 49
    /// cells for a million triangles). The numbers of the triangles rise, so the order in each cell stays, and with it
    /// what Select finds.
    fn halve_cells(&mut self) {
        self.cells = self.cells.halved();
        for i in 0..self.circles.len() {
            if self.circles[i].radius > 0.0 {
                self.fill_cells(i);
            }
        }
        self.purge_at = FEW_ENTRIES.max(2 * self.cells.held());
    }
    /// Puts a circle into the cells that it reaches.
    fn fill_cells(&mut self, index: usize) {
        let Circle { location, radius } = self.circles[index];
        let max = XY::new((location.x() + radius).min(self.face_max.x()), (location.y() + radius).min(self.face_max.y()));
        let min = XY::new((location.x() - radius).max(self.face_min.x()), (location.y() - radius).max(self.face_min.y()));
        self.cells.add(index, &min, &max);
    }
    /// Bind(Index, P1, P2, P3): false where there is no circle through the points.
    pub fn bind_triangle(&mut self, index: usize, p1: &XY, p2: &XY, p3: &XY) -> bool {
        match Self::make_circle(p1, p2, p3) {
            Some((location, radius)) => {
                self.bind(index, location, radius);
                true
            }
            None => false,
        }
    }
    /// Delete: the circle leaves its cells when they are looked at.
    pub fn delete(&mut self, index: usize) {
        if let Some(c) = self.circles.get_mut(index) {
            if c.radius > 0.0 {
                c.radius = -1.0;
            }
        }
    }
    /// Select: the circles around a point.
    pub fn select(&mut self, p: &XY) -> &mut Vec<usize> {
        let sq_tolerance = precision::p_confusion() * precision::p_confusion();
        let (circles, shot) = (&self.circles, &mut self.shot);
        shot.clear();
        self.cells.inspect(p, |i| {
            let c = &circles[i];
            if c.radius < 0.0 {
                return false;
            }
            let (dx, dy) = (p.x() - c.location.x(), p.y() - c.location.y());
            // OCCT compares a difference of squares with the square of the tolerance, and says itself that this is no
            // distance.
            if (dx * dx + dy * dy) - (c.radius * c.radius) <= sq_tolerance {
                shot.push(i);
            }
            true
        });
        shot
    }
}
