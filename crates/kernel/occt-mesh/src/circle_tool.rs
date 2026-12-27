// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_Circle, BRepMesh_CircleInspector, BRepMesh_CircleTool (ModelingAlgorithms/TKMesh/BRepMesh): the circles
//! through the corners of the triangles, and which of them hold a point.

use crate::cells::Cells;
use crate::containers::Numbered;
use crate::error::{Error, Result};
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
    /// A deleted one is out.
    circles: Numbered<Circle>,
    /// What Select found last.
    shot: Vec<usize>,
    face_min: XY,
    face_max: XY,
    /// With so many entries in the cells those of deleted circles are taken out.
    purge_at: usize,
}

/// Fewer entries than this are not worth a look at all of them.
const FEW_ENTRIES: usize = 1 << 20;
/// The most memory (bytes) that the cells with the circles of one face may take. The mesh of a ball with two million triangles
/// takes a sixteenth of it. Where all circles go through most of the cells it is far more.
const MOST_MEMORY: usize = 1 << 29;

impl Default for CircleTool {
    fn default() -> Self {
        CircleTool {
            cells: Cells::new(10.0, 10.0),
            circles: Numbered::default(),
            shot: Vec::new(),
            face_min: XY::new(0.0, 0.0),
            face_max: XY::new(0.0, 0.0),
            purge_at: FEW_ENTRIES,
        }
    }
}

impl CircleTool {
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
    /// Bind(Index, Circle). Err where the cells would take too much memory: the circle is in none of them then.
    pub fn bind(&mut self, index: usize, location: XY, radius: f64) -> Result<()> {
        let circle = Circle::new(location, radius);
        let (min, max) = self.reach(&circle);
        // Asked before they are filled: one circle can reach millions of cells.
        if self.cells.memory_with(&min, &max) > MOST_MEMORY {
            return Err(Error::TooFine);
        }
        self.circles.set(index, circle);
        self.cells.add(index, &min, &max);
        if self.cells.held() > self.purge_at {
            // (Else those of cells that nobody asks for any more would stay.)
            let circles = &self.circles;
            self.cells.purge(|i| circles.get(i).is_some());
            self.purge_at = FEW_ENTRIES.max(2 * self.cells.held());
        }
        if self.cells.are_too_large(MOST_MEMORY) {
            self.halve_cells();
        }
        Ok(())
    }
    /// Sorts the circles into smaller cells (not in OCCT, whose cells follow the nodes of the outline: a long cone has 49
    /// cells for a million triangles). The numbers of the triangles rise, so the order in each cell stays. Select finds the
    /// same circles, but for one that a point misses by less than the tolerance: whether it is asked about depends on the
    /// borders of the cells, in OCCT too. The mesh is one of Delaunay either way.
    fn halve_cells(&mut self) {
        self.cells = self.cells.halved();
        for i in 0..self.circles.len() {
            if let Some(&circle) = self.circles.get(i) {
                let (min, max) = self.reach(&circle);
                self.cells.add(i, &min, &max);
            }
        }
        self.purge_at = FEW_ENTRIES.max(2 * self.cells.held());
    }
    /// The circle is in the cells between these two points.
    fn reach(&self, &Circle { location, radius }: &Circle) -> (XY, XY) {
        let max = XY::new((location.x() + radius).min(self.face_max.x()), (location.y() + radius).min(self.face_max.y()));
        let min = XY::new((location.x() - radius).max(self.face_min.x()), (location.y() - radius).max(self.face_min.y()));
        (min, max)
    }
    /// Bind(Index, P1, P2, P3): false where there is no circle through the points.
    pub fn bind_triangle(&mut self, index: usize, p1: &XY, p2: &XY, p3: &XY) -> Result<bool> {
        let Some((location, radius)) = Self::make_circle(p1, p2, p3) else { return Ok(false) };
        self.bind(index, location, radius)?;
        Ok(true)
    }
    /// Delete: the circle leaves its cells when they are looked at.
    pub fn delete(&mut self, index: usize) {
        self.circles.remove(index);
    }
    /// Select: the circles around a point.
    pub fn select(&mut self, p: &XY) -> &mut Vec<usize> {
        let sq_tolerance = precision::p_confusion() * precision::p_confusion();
        let (circles, shot) = (&self.circles, &mut self.shot);
        shot.clear();
        self.cells.inspect(p, |i| {
            let Some(c) = circles.get(i) else { return false };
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cells::OF_HALVES;

    /// Smaller cells never take more memory than `are_too_large` has left for them.
    #[test]
    fn halved_cells_take_no_more_than_their_share() {
        let mut state = 7u64;
        let mut random = || {
            state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (state >> 40) as f64 / (1u64 << 24) as f64
        };
        for round in 0..200 {
            let mut tool = CircleTool::default();
            tool.set_min_max_size(XY::new(-5.0, -5.0), XY::new(5.0, 5.0));
            tool.set_cell_size(0.1 + 5.0 * random(), 0.1 + 5.0 * random());
            for i in 0..1 + round / 4 {
                let at = XY::new(10.0 * random() - 5.0, 10.0 * random() - 5.0);
                tool.bind(i, at, 4.0 * random() * random()).unwrap();
            }
            for _ in 0..3 {
                let before = tool.cells.memory();
                tool.halve_cells();
                assert!(tool.cells.memory() <= OF_HALVES * before, "{} of {before}", tool.cells.memory());
            }
        }
    }

    /// Many circles with cells of their own: the cells are what takes the memory, not the entries.
    #[test]
    fn cells_count_and_not_only_what_is_in_them() {
        let mut tool = CircleTool::default();
        tool.set_min_max_size(XY::new(0.0, 0.0), XY::new(1e9, 1.0));
        tool.set_cell_size(1.0, 1.0);
        let entered = (0..).take_while(|&i| tool.bind(i, XY::new(2000.0 * i as f64 + 1000.0, 0.5), 999.0).is_ok()).count();
        assert_eq!(tool.circles.len(), entered);
        assert!(tool.cells.memory() <= MOST_MEMORY && tool.cells.held() < MOST_MEMORY / 64, "{}", tool.cells.held());
    }
}
