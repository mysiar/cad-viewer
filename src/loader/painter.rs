//! Collects the coloured triangles and lines of a drawing. Later ones cover the
//! ones before them.

use super::scad::shape::Shapes;
use crate::mesh::{Paint, Painting, RawMesh, Rgb};
use glam::DVec2;
use i_triangle::float::triangulatable::Triangulatable;

/// Red, green, blue, and opacity.
pub type Rgba = [u8; 4];

pub const TOO_COMPLEX: &str = "The drawing is too complex to display.";
const MAX_VERTICES: usize = 30_000_000;
/// Sharper corners of wide lines are cut off. This is for 29 degrees, where the
/// tip is four times as long as the line is wide.
const MIN_MITER: f64 = 0.125;

/// The corners of triangles that fill some shapes without overlapping.
pub fn triangles(shapes: &Shapes) -> Vec<DVec2> {
    if shapes.is_empty() {
        return Vec::new();
    }
    // Long and narrow triangles would make gradients uneven.
    let result = shapes.triangulate_as::<i64>().into_delaunay();
    let result = result.to_triangulation::<u32>();
    let corner = |index: &u32| DVec2::from(result.points[*index as usize]);
    result.indices.iter().map(corner).collect()
}

#[derive(Default)]
pub struct Painter {
    mesh: RawMesh,
    paints: Vec<Paint>,
    /// The number of layers, which is the highest one as well.
    layers: u32,
    color: Option<Rgba>,
}

impl Painter {
    /// Everything after this covers what was added before.
    fn next_layer(&mut self, color: Option<Rgba>) {
        // The order of opaque shapes with the same colour doesn't matter.
        if color.is_none() || self.color != color || color.is_some_and(|color| color[3] < 255) {
            self.layers += 1;
        }
        self.color = color;
    }

    /// Adds triangles, which must not overlap if they are transparent.
    pub fn fill(&mut self, points: &[DVec2], color: Rgba) -> Result<(), String> {
        self.next_layer(Some(color));
        let triangles = points.as_chunks::<3>().0;
        triangles.iter().try_for_each(|t| self.fan(t, |_| color))
    }

    /// Adds triangles that have a colour at each corner.
    pub fn blend(&mut self, points: &[DVec2], color: impl Fn(DVec2) -> Rgba) -> Result<(), String> {
        self.next_layer(None);
        let triangles = points.as_chunks::<3>().0;
        triangles.iter().try_for_each(|t| self.fan(t, &color))
    }

    /// Adds an opaque line. Without a width, it is always as thin as possible.
    pub fn line(&mut self, points: &[DVec2], width: f64, color: Rgba) -> Result<(), String> {
        self.next_layer(Some(color));
        // Isolated bad values must not make the whole drawing unusable.
        for part in points.split(|point| !point.as_vec2().is_finite()) {
            let mut line = part.to_vec();
            line.dedup_by_key(|point| point.as_vec2());
            if line.len() < 2 {
                continue;
            }
            if width > 0.0 {
                self.wide(&line, width * 0.5, color)?;
            }
            // Wide lines need this as well to be visible from far away.
            let first = self.vertices(&line, |_| color)?;
            let last = first + line.len() as u32 - 1;
            self.mesh.lines.extend((first..last).map(|i| [i, i + 1]));
        }
        Ok(())
    }

    /// Adds vertices, and returns the index of the first one.
    fn vertices(&mut self, points: &[DVec2], color: impl Fn(DVec2) -> Rgba) -> Result<u32, String> {
        let first = self.mesh.vertices.len();
        if first + points.len() > MAX_VERTICES {
            return Err(TOO_COMPLEX.to_owned());
        }
        for point in points {
            self.mesh.vertices.push(point.as_vec2().extend(0.0));
            self.paints.push(Paint {
                color: color(*point),
                layer: self.layers as f32,
            });
        }
        Ok(first as u32)
    }

    /// Adds a convex polygon.
    fn fan(&mut self, points: &[DVec2], color: impl Fn(DVec2) -> Rgba) -> Result<(), String> {
        if !points.iter().all(|point| point.as_vec2().is_finite()) {
            return Ok(());
        }
        let first = self.vertices(points, color)?;
        let triangles = (1..points.len() as u32 - 1).map(|i| [first, first + i, first + i + 1]);
        self.mesh.triangles.extend(triangles);
        Ok(())
    }

    /// Adds a line whose width is twice the given radius.
    fn wide(&mut self, line: &[DVec2], radius: f64, color: Rgba) -> Result<(), String> {
        let side = |ends: &[DVec2]| (ends[1] - ends[0]).normalize_or_zero().perp();
        let sides: Vec<DVec2> = line.windows(2).map(side).collect();
        for (ends, side) in line.windows(2).zip(&sides) {
            let side = *side * radius;
            self.fan(
                &[
                    ends[0] - side,
                    ends[1] - side,
                    ends[1] + side,
                    ends[0] + side,
                ],
                |_| color,
            )?;
        }
        let mut corners: Vec<[DVec2; 3]> = sides
            .windows(2)
            .zip(&line[1..])
            .map(|(sides, point)| [*point, sides[0], sides[1]])
            .collect();
        if line.len() > 2 && line.first() == line.last() {
            corners.push([line[0], sides[sides.len() - 1], sides[0]]);
        }
        // Fills the gap on the outer side of each corner.
        for [point, mut a, mut b] in corners {
            if a.perp_dot(b) > 0.0 {
                (a, b) = (-a, -b);
            }
            let length = 1.0 + a.dot(b);
            let (start, end) = (point + a * radius, point + b * radius);
            if length >= MIN_MITER {
                let tip = point + (a + b) * (radius / length);
                self.fan(&[point, start, tip, end], |_| color)?;
            } else {
                self.fan(&[point, start, end], |_| color)?;
            }
        }
        Ok(())
    }

    pub fn finish(mut self, background: Rgb) -> RawMesh {
        for paint in &mut self.paints {
            paint.layer /= (self.layers + 1) as f32;
        }
        self.mesh.painting = Some(Painting {
            background,
            paints: self.paints,
        });
        self.mesh
    }
}
