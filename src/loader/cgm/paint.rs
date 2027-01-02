//! Coloured shapes of a picture.

use super::super::painter::Painter;
use super::{clipped, filled};
use crate::mesh::Rgb;
use glam::{DAffine2, DVec2};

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

    pub fn draw(&self, offset: DVec2, painter: &mut Painter) -> Result<(), String> {
        let points: Vec<DVec2> = self.points.iter().map(|point| *point + offset).collect();
        let [red, green, blue] = self.color;
        let color = [red, green, blue, 255];
        match self.width {
            Some(width) => painter.line(&points, width, color),
            None => painter.fill(&points, color),
        }
    }
}
