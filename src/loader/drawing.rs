//! Curve, coordinate system, and output helpers shared by the CGM, DWG
//! and DXF drawing loaders.

use super::acis::Triangle;
use super::fcstd::deboor;
use crate::mesh::MeshWelder;
use glam::{DAffine3, DMat3, DVec2, DVec3, DVec4, Vec3};
use std::f64::consts::TAU;

pub const MAX_BLOCK_DEPTH: usize = 24;
const ARC_STEP: f64 = TAU / 72.0;
const MAX_ARRAY_ITEMS: usize = 1_000_000;
const MAX_PRIMITIVES: usize = 20_000_000;

/// The object coordinate system of a planar entity.
pub fn object_axes(normal: DVec3) -> DAffine3 {
    let z = normal.normalize_or(DVec3::Z);
    let helper = if z.x.abs() < 1.0 / 64.0 && z.y.abs() < 1.0 / 64.0 {
        DVec3::Y
    } else {
        DVec3::Z
    };
    let x = helper.cross(z).normalize_or(DVec3::X);
    DAffine3::from_mat3(DMat3::from_cols(x, z.cross(x), z))
}

/// Placement of a block reference, which may be a rectangular array.
pub struct Insert {
    pub position: DVec3,
    pub scale: DVec3,
    /// In radians.
    pub rotation: f64,
    pub normal: DVec3,
    pub columns: usize,
    pub rows: usize,
    pub spacing: DVec2,
}

impl Insert {
    pub fn placements(&self) -> Result<Vec<DAffine3>, String> {
        if self.columns.saturating_mul(self.rows) > MAX_ARRAY_ITEMS {
            return Err("A block array of the drawing is too large to display.".to_owned());
        }
        let base = object_axes(self.normal)
            * DAffine3::from_translation(self.position)
            * DAffine3::from_rotation_z(self.rotation);
        let mut placements = Vec::new();
        for row in 0..self.rows {
            for column in 0..self.columns {
                let offset = self.spacing * DVec2::new(column as f64, row as f64);
                placements.push(
                    base * DAffine3::from_translation(offset.extend(0.0))
                        * DAffine3::from_scale(self.scale),
                );
            }
        }
        Ok(placements)
    }
}

pub fn quad([a, b, c, d]: [DVec3; 4]) -> Vec<Triangle> {
    [[a, b, c], [a, c, d]]
        .into_iter()
        .filter(|[a, b, c]| (*b - *a).cross(*c - *a).length_squared() > 0.0)
        .collect()
}

/// Evenly spaced angles of a counter-clockwise arc, including both ends.
pub fn arc_angles(start: f64, end: f64) -> impl Iterator<Item = f64> {
    let mut sweep = (end - start).rem_euclid(TAU);
    if sweep < 1.0e-9 {
        sweep = TAU;
    }
    let steps = if sweep.is_finite() {
        (sweep / ARC_STEP).ceil().max(1.0) as u32
    } else {
        1
    };
    (0..=steps).map(move |step| start + sweep * f64::from(step) / f64::from(steps))
}

/// Connects 2D polyline vertices with lines and bulge arcs.
pub fn bulged_points(vertices: &[(DVec2, f64)], closed: bool) -> Vec<DVec2> {
    let count = vertices.len();
    let segments = if closed {
        count
    } else {
        count.saturating_sub(1)
    };
    let mut points: Vec<DVec2> = vertices
        .first()
        .map(|vertex| vertex.0)
        .into_iter()
        .collect();
    for index in 0..segments {
        let (start, bulge) = vertices[index];
        let end = vertices[(index + 1) % count].0;
        if bulge.abs() > 1.0e-9 && start != end {
            // The bulge is the tangent of a quarter of the included angle.
            let sweep = 4.0 * bulge.atan();
            let chord = end - start;
            let center =
                (start + end) * 0.5 + chord.perp() * ((1.0 - bulge * bulge) / (4.0 * bulge));
            let steps = (sweep.abs() / ARC_STEP).ceil().max(1.0) as u32;
            points.extend((1..steps).map(|step| {
                let angle = sweep * f64::from(step) / f64::from(steps);
                center + DVec2::from_angle(angle).rotate(start - center)
            }));
        }
        points.push(end);
    }
    points
}

/// Triangulates an M × N polygon mesh whose N index varies fastest.
pub fn grid_triangles(
    vertices: &[DVec3],
    m: usize,
    n: usize,
    closed_m: bool,
    closed_n: bool,
) -> Vec<Triangle> {
    let mut triangles = Vec::new();
    if m < 2 || n < 2 || m.checked_mul(n) != Some(vertices.len()) {
        return triangles;
    }
    let at = |row: usize, column: usize| vertices[(row % m) * n + column % n];
    for row in 0..if closed_m { m } else { m - 1 } {
        for column in 0..if closed_n { n } else { n - 1 } {
            triangles.extend(quad([
                at(row, column),
                at(row + 1, column),
                at(row + 1, column + 1),
                at(row, column + 1),
            ]));
        }
    }
    triangles
}

/// Samples a B-spline with homogeneous poles, or the given part of it. Returns
/// `None` if it is invalid.
pub fn spline_points(
    poles: &[DVec4],
    knots: &[f64],
    degree: usize,
    range: Option<[f64; 2]>,
) -> Option<Vec<DVec3>> {
    if degree == 0
        || poles.len() <= degree
        || knots.len() < poles.len().checked_add(degree)?.checked_add(1)?
    {
        return None;
    }
    let [start, end] = [knots[degree], knots[poles.len()]];
    let [first, last] = range.map_or([start, end], |range| {
        range.map(|value| value.max(start).min(end))
    });
    let steps = ((poles.len() - degree) * 12).clamp(24, 4096);
    Some(
        (0..=steps)
            .filter_map(|step| {
                let t = first + (last - first) * step as f64 / steps as f64;
                deboor(poles, knots, degree, t)
            })
            .filter(|point: &DVec4| point.w.abs() > 1.0e-15)
            .map(|point| point.truncate() / point.w)
            .collect(),
    )
}

/// A smooth curve through the fit points of a spline.
pub fn interpolate(points: &[DVec3], tangents: [DVec3; 2]) -> Vec<DVec3> {
    const STEPS: u32 = 12;
    if points.len() < 2 {
        return Vec::new();
    }
    let last = points.len() - 1;
    let slope = |index: usize| {
        let (before, after) = (index.saturating_sub(1), (index + 1).min(last));
        let secant = (points[after] - points[before]) / (after - before) as f64;
        let given = match index {
            0 => tangents[0],
            _ if index == last => tangents[1],
            _ => DVec3::ZERO,
        };
        // Only the direction of the end tangents is meaningful here.
        given
            .try_normalize()
            .map_or(secant, |direction| direction * secant.length())
    };
    let mut output = vec![points[0]];
    for index in 0..last {
        let (p0, p1) = (points[index], points[index + 1]);
        let (m0, m1) = (slope(index), slope(index + 1));
        output.extend((1..=STEPS).map(|step| {
            let t = f64::from(step) / f64::from(STEPS);
            let (t2, t3) = (t * t, t * t * t);
            p0 * (2.0 * t3 - 3.0 * t2 + 1.0)
                + m0 * (t3 - 2.0 * t2 + t)
                + p1 * (3.0 * t2 - 2.0 * t3)
                + m1 * (t3 - t2)
        }));
    }
    output
}

/// Collects the visible geometry of a drawing with a limit on its size.
#[derive(Default)]
pub struct Output {
    pub welder: MeshWelder,
    count: usize,
}

impl Output {
    pub fn reserve(&mut self, count: usize) -> Result<(), String> {
        self.count += count;
        if self.count > MAX_PRIMITIVES {
            return Err("The drawing is too complex to display.".to_owned());
        }
        Ok(())
    }

    pub fn lines(&mut self, points: &[DVec3], transform: &DAffine3) -> Result<(), String> {
        self.reserve(points.len())?;
        for pair in points.windows(2) {
            let ends = [pair[0], pair[1]].map(|p| transform.transform_point3(p).as_vec3());
            // Isolated bad values must not make the whole drawing unusable.
            if ends[0] != ends[1] && ends.iter().all(|point| point.is_finite()) {
                self.welder.add_line(ends)?;
            }
        }
        Ok(())
    }

    pub fn triangles(
        &mut self,
        triangles: &[Triangle],
        transform: &DAffine3,
    ) -> Result<(), String> {
        self.reserve(triangles.len())?;
        let mirrored = transform.matrix3.determinant() < 0.0;
        for triangle in triangles {
            let mut corners: [Vec3; 3] =
                triangle.map(|point| transform.transform_point3(point).as_vec3());
            if mirrored {
                corners.swap(1, 2);
            }
            let [a, b, c] = corners;
            if a != b && b != c && c != a && corners.iter().all(|point| point.is_finite()) {
                self.welder.add_triangle(corners)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tolerates_invalid_spline_knots() {
        let poles = [DVec4::W; 2];
        assert!(spline_points(&poles, &[0.0, 0.0, 1.0], 1, None).is_none());
        for end in [-1.0, f64::NAN] {
            let points = spline_points(&poles, &[0.0, 0.0, end, end], 1, None).unwrap();
            assert!(points.is_empty());
        }
    }

    #[test]
    fn expands_polyline_bulges_to_arcs() {
        // A bulge of one is a counter-clockwise half circle.
        let points = bulged_points(&[(DVec2::ZERO, 1.0), (DVec2::new(2.0, 0.0), 0.0)], false);
        assert!(points.len() > 30);
        assert!(points
            .iter()
            .all(|point| (point.distance(DVec2::X) - 1.0).abs() < 1.0e-9 && point.y < 1.0e-9));
    }
}
