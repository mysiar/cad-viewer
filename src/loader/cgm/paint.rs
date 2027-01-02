//! Turns coloured shapes into the triangles and lines of a drawing.

use super::{clipped, filled, TOO_COMPLEX};
use crate::mesh::{Paint, Painting, RawMesh, Rgb};
use glam::{DAffine2, DVec2};

const MAX_VERTICES: usize = 30_000_000;
/// Sharper corners of wide lines are cut off. This is for 29 degrees, where the
/// tip is four times as long as the line is wide.
const MIN_MITER: f64 = 0.125;

#[derive(Clone)]
pub struct Shape {
    pub color: Rgb,
    /// The width of a line, or nothing for filled triangles.
    pub width: Option<f64>,
    pub points: Vec<DVec2>,
}

impl Shape {
    pub fn transform(&mut self, transform: &DAffine2) {
        for point in &mut self.points {
            *point = transform.transform_point2(*point);
        }
        let scale = transform.matrix2.determinant().abs().sqrt();
        self.width = self.width.map(|width| width * scale);
    }

    pub fn clipped(self, area: [DVec2; 2]) -> Vec<Self> {
        let parts = if self.width.is_some() {
            clipped(&self.points, area)
        } else {
            let triangles = self.points.as_chunks::<3>().0.iter();
            let parts = triangles.flat_map(|triangle| filled(&[triangle.to_vec()], Some(area)));
            vec![parts.collect()]
        };
        let part = |points| Self { points, ..self };
        parts.into_iter().map(part).collect()
    }
}

#[derive(Default)]
pub struct Painter {
    mesh: RawMesh,
    paints: Vec<Paint>,
    /// The number of layers, which is the highest one as well.
    layers: u32,
    color: Option<Rgb>,
}

impl Painter {
    pub fn draw(&mut self, shape: &Shape, offset: DVec2) -> Result<(), String> {
        // The order of shapes with the same colour doesn't matter.
        if self.color != Some(shape.color) {
            self.color = Some(shape.color);
            self.layers += 1;
        }
        let points = || shape.points.iter().map(|point| *point + offset);
        let Some(width) = shape.width else {
            let points: Vec<DVec2> = points().collect();
            return points
                .as_chunks::<3>()
                .0
                .iter()
                .try_for_each(|triangle| self.fan(triangle));
        };
        // Isolated bad values must not make the whole drawing unusable.
        let points: Vec<DVec2> = points().collect();
        for part in points.split(|point| !point.as_vec2().is_finite()) {
            let mut line = part.to_vec();
            line.dedup_by_key(|point| point.as_vec2());
            if line.len() < 2 {
                continue;
            }
            if width > 0.0 {
                self.wide(&line, width * 0.5)?;
            }
            // Wide lines need this as well to be visible from far away.
            let first = self.vertices(&line)?;
            let last = first + line.len() as u32 - 1;
            self.mesh.lines.extend((first..last).map(|i| [i, i + 1]));
        }
        Ok(())
    }

    /// Adds vertices, and returns the index of the first one.
    fn vertices(&mut self, points: &[DVec2]) -> Result<u32, String> {
        let first = self.mesh.vertices.len();
        if first + points.len() > MAX_VERTICES {
            return Err(TOO_COMPLEX.to_owned());
        }
        let [red, green, blue] = self.color.unwrap_or_default();
        let paint = Paint {
            color: [red, green, blue, 255],
            layer: self.layers as f32,
        };
        for point in points {
            self.mesh.vertices.push(point.as_vec2().extend(0.0));
            self.paints.push(paint);
        }
        Ok(first as u32)
    }

    /// Adds a convex polygon.
    fn fan(&mut self, points: &[DVec2]) -> Result<(), String> {
        if !points.iter().all(|point| point.as_vec2().is_finite()) {
            return Ok(());
        }
        let first = self.vertices(points)?;
        let triangles = (1..points.len() as u32 - 1).map(|i| [first, first + i, first + i + 1]);
        self.mesh.triangles.extend(triangles);
        Ok(())
    }

    /// Adds a line whose width is twice the given radius.
    fn wide(&mut self, line: &[DVec2], radius: f64) -> Result<(), String> {
        let side = |ends: &[DVec2]| (ends[1] - ends[0]).normalize_or_zero().perp();
        let sides: Vec<DVec2> = line.windows(2).map(side).collect();
        for (ends, side) in line.windows(2).zip(&sides) {
            let side = *side * radius;
            self.fan(&[
                ends[0] - side,
                ends[1] - side,
                ends[1] + side,
                ends[0] + side,
            ])?;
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
                self.fan(&[point, start, tip, end])?;
            } else {
                self.fan(&[point, start, end])?;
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
