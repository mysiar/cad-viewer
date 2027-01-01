//! Triangles and lines of the geometry nodes.

use super::parser::Node;
use crate::loader::trim::{self, LoopPoint};
use glam::{DQuat, DVec2, DVec3};
use std::f64::consts::{PI, TAU};

/// Number of sides of round shapes.
const SEGMENTS: usize = 48;

pub type Triangle = [DVec3; 3];

/// A rotation given by an axis and an angle.
pub fn rotation([x, y, z, angle]: [f64; 4]) -> DQuat {
    DVec3::new(x, y, z)
        .try_normalize()
        .map_or(DQuat::IDENTITY, |axis| DQuat::from_axis_angle(axis, angle))
}

pub fn points(numbers: &[f64]) -> Vec<DVec3> {
    let (points, _) = numbers.as_chunks::<3>();
    points.iter().copied().map(DVec3::from_array).collect()
}

/// Splits a list at its negative numbers.
fn runs(indices: &[f64]) -> impl Iterator<Item = &[f64]> {
    indices
        .split(|index| *index < 0.0)
        .filter(|run| !run.is_empty())
}

/// The points of a face or line. `None` if one of them does not exist.
fn select(points: &[DVec3], run: &[f64]) -> Option<Vec<DVec3>> {
    run.iter()
        .map(|index| points.get(*index as usize).copied())
        .collect()
}

/// The second value tells if all faces are valid.
pub fn faces(points: &[DVec3], indices: &[f64]) -> (Vec<Triangle>, bool) {
    let mut triangles = Vec::new();
    let mut complete = true;
    for run in runs(indices) {
        match select(points, run) {
            Some(polygon) => triangles.extend(triangulate(polygon)),
            None => complete = false,
        }
    }
    (triangles, complete)
}

pub fn lines(points: &[DVec3], indices: &[f64]) -> (Vec<[DVec3; 2]>, bool) {
    let mut lines = Vec::new();
    let mut complete = true;
    for run in runs(indices) {
        match select(points, run) {
            Some(line) => lines.extend(line.windows(2).map(|pair| [pair[0], pair[1]])),
            None => complete = false,
        }
    }
    (lines, complete)
}

/// Numbers the points in order, and separates them after the given counts.
pub fn counted(counts: &[f64], total: usize) -> Vec<f64> {
    let mut indices = Vec::new();
    let mut start = 0;
    for count in counts {
        // Invalid counts must not lead to endless lists.
        let end = (start + count.max(0.0) as usize).min(total + 1);
        indices.extend((start..end).map(|index| index as f64));
        indices.push(-1.0);
        start = end;
    }
    indices
}

/// The faces of sets of triangles or quads in X3D, separated by -1.
pub fn set_indices(node: &Node, total: usize) -> Vec<f64> {
    let kind = node.kind.as_str();
    let indexed = kind.starts_with("Indexed");
    let all = || (0..total).map(|index| index as f64).collect();
    if kind.ends_with("TriangleSet") || kind.ends_with("QuadSet") {
        let corners = if kind.ends_with("QuadSet") { 4 } else { 3 };
        let indices = if indexed {
            node.numbers("index").to_vec()
        } else {
            all()
        };
        let faces = indices.chunks_exact(corners);
        return faces.flat_map(|face| [face, &[-1.0]].concat()).collect();
    }
    let fan = kind.ends_with("FanSet");
    let indices = if indexed {
        node.numbers("index").to_vec()
    } else {
        counted(
            node.numbers(if fan { "fanCount" } else { "stripCount" }),
            total,
        )
    };
    let mut faces = Vec::new();
    for run in runs(&indices) {
        for (position, corner) in run.windows(3).enumerate() {
            let [a, b, c] = [corner[0], corner[1], corner[2]];
            faces.extend(match (fan, position % 2) {
                (true, _) => [run[0], b, c, -1.0],
                (false, 0) => [a, b, c, -1.0],
                (false, _) => [b, a, c, -1.0],
            });
        }
    }
    faces
}

fn flat_points(numbers: &[f64]) -> Vec<DVec3> {
    let (points, _) = numbers.as_chunks::<2>();
    points
        .iter()
        .map(|[x, y]| DVec3::new(*x, *y, 0.0))
        .collect()
}

/// Points of an arc in the xy plane.
fn arc(radius: f64, start: f64, end: f64) -> Vec<DVec3> {
    (0..=SEGMENTS)
        .map(|step| {
            // The last point of a circle is exactly the first one.
            let full = end - start >= TAU && step == SEGMENTS;
            let position = if full { 0 } else { step };
            let angle = start + (end - start) * position as f64 / SEGMENTS as f64;
            DVec3::new(radius * angle.cos(), radius * angle.sin(), 0.0)
        })
        .collect()
}

pub fn flat_lines(node: &Node, radians: f64) -> Vec<[DVec3; 2]> {
    let points = match node.kind.as_str() {
        "Polyline2D" => flat_points(node.numbers("lineSegments")),
        "Circle2D" => arc(node.number("radius", 1.0), 0.0, TAU),
        _ => {
            let start = node.number("startAngle", 0.0) * radians;
            let quarter = PI * 0.5 / radians;
            let end = node.number("endAngle", quarter) * radians;
            let sweep = (end - start).rem_euclid(TAU);
            let sweep = if sweep == 0.0 { TAU } else { sweep };
            arc(node.number("radius", 1.0), start, start + sweep)
        }
    };
    points.windows(2).map(|pair| [pair[0], pair[1]]).collect()
}

pub fn flat_shape(node: &Node) -> Vec<Triangle> {
    match node.kind.as_str() {
        "Rectangle2D" => {
            let [x, y] = node.vector("size", [2.0; 2]).map(|size| size * 0.5);
            triangulate(flat_points(&[-x, -y, x, -y, x, y, -x, y]))
        }
        "Disk2D" => {
            let inner = arc(node.number("innerRadius", 0.0), 0.0, TAU);
            let outer = arc(node.number("outerRadius", 1.0), 0.0, TAU);
            (0..SEGMENTS)
                .flat_map(|step| {
                    let (a, b) = (inner[step], outer[step]);
                    let (c, d) = (outer[step + 1], inner[step + 1]);
                    [[a, b, c], [a, c, d]]
                })
                .collect()
        }
        _ => {
            let points = flat_points(node.numbers("vertices"));
            let (triangles, _) = points.as_chunks::<3>();
            triangles.to_vec()
        }
    }
}

/// Files do not always tell if a polygon is convex, so this is checked.
fn triangulate(mut polygon: Vec<DVec3>) -> Vec<Triangle> {
    polygon.dedup();
    while polygon.len() > 1 && polygon.first() == polygon.last() {
        polygon.pop();
    }
    if polygon.len() < 3 {
        return Vec::new();
    }
    let origin = polygon[0];
    let corners = |index: usize| {
        let at = |offset: usize| polygon[(index + offset) % polygon.len()] - origin;
        (at(0), at(1), at(2))
    };
    let normal: DVec3 = (0..polygon.len())
        .map(|index| {
            let (a, b, _) = corners(index);
            a.cross(b)
        })
        .sum();
    let convex = (0..polygon.len()).all(|index| {
        let (a, b, c) = corners(index);
        (b - a).cross(c - b).dot(normal) >= 0.0
    });
    let Some(normal) = normal.try_normalize().filter(|_| !convex) else {
        return (1..polygon.len() - 1)
            .map(|index| [origin, polygon[index], polygon[index + 1]])
            .collect();
    };
    let (u, v) = normal.any_orthonormal_pair();
    let outline: Vec<LoopPoint> = polygon
        .iter()
        .map(|&pos| LoopPoint {
            uv: DVec2::new((pos - origin).dot(u), (pos - origin).dot(v)),
            pos,
        })
        .collect();
    trim::triangulate(&outline, &[], DVec2::ONE, None)
}

pub fn cuboid(size: DVec3) -> Vec<Triangle> {
    let corner = |x: f64, y: f64, z: f64| DVec3::new(x, y, z) * size * 0.5;
    let mut triangles = Vec::new();
    for side in [-1.0, 1.0] {
        for turn in 0..3 {
            let [a, b, c, d] =
                [(-1.0, -1.0), (side, -side), (1.0, 1.0), (-side, side)].map(|(first, second)| {
                    match turn {
                        0 => corner(side, first, second),
                        1 => corner(second, side, first),
                        _ => corner(first, second, side),
                    }
                });
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    triangles
}

/// A shape around the y axis. The outline has the radius and height of its
/// corners from the bottom to the top.
fn revolve(outline: &[[f64; 2]]) -> Vec<Triangle> {
    let at = |[radius, height]: [f64; 2], step: usize| {
        let (sin, cos) = (TAU * (step % SEGMENTS) as f64 / SEGMENTS as f64).sin_cos();
        DVec3::new(radius * sin, height, radius * cos)
    };
    let mut triangles = Vec::new();
    for pair in outline.windows(2) {
        for step in 0..SEGMENTS {
            let (a, b) = (at(pair[0], step), at(pair[0], step + 1));
            let (c, d) = (at(pair[1], step + 1), at(pair[1], step));
            if pair[0][0] > 0.0 {
                triangles.push([a, b, c]);
            }
            if pair[1][0] > 0.0 {
                triangles.push([a, c, d]);
            }
        }
    }
    triangles
}

pub fn sphere(radius: f64) -> Vec<Triangle> {
    let rows = SEGMENTS / 2;
    let outline: Vec<[f64; 2]> = (0..=rows)
        .map(|row| {
            let angle = PI * row as f64 / rows as f64;
            // Exactly zero at both poles
            let width = if row % rows == 0 { 0.0 } else { angle.sin() };
            [radius * width, -radius * angle.cos()]
        })
        .collect();
    revolve(&outline)
}

/// A cylinder, or a cone if the radius at the top is zero.
pub fn cylinder([bottom, top]: [f64; 2], height: f64, parts: [bool; 3]) -> Vec<Triangle> {
    let (low, high) = (-height * 0.5, height * 0.5);
    let outline = [[0.0, low], [bottom, low], [top, high], [0.0, high]];
    (0..3)
        .filter(|&part| parts[part])
        .flat_map(|part| revolve(&outline[part..part + 2]))
        .collect()
}

pub fn elevation_grid(node: &Node) -> Vec<Triangle> {
    let count = |field: &str| node.number(field, 0.0).max(0.0) as usize;
    let (columns, rows) = (count("xDimension"), count("zDimension"));
    let spacing = [node.number("xSpacing", 1.0), node.number("zSpacing", 1.0)];
    let heights = node.numbers("height");
    if columns < 2 || rows < 2 || columns.saturating_mul(rows) > heights.len() {
        return Vec::new();
    }
    let at = |column: usize, row: usize| {
        DVec3::new(
            column as f64 * spacing[0],
            heights[row * columns + column],
            row as f64 * spacing[1],
        )
    };
    let mut triangles = Vec::new();
    for row in 0..rows - 1 {
        for column in 0..columns - 1 {
            let (a, b) = (at(column, row), at(column, row + 1));
            let (c, d) = (at(column + 1, row + 1), at(column + 1, row));
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    triangles
}

/// Moves a flat outline along a line.
pub fn extrusion(node: &Node, radians: f64) -> Vec<Triangle> {
    const SQUARE: [f64; 10] = [1.0, 1.0, 1.0, -1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0];
    let or = |field: &str, default: &[f64]| {
        let numbers = node.numbers(field);
        if numbers.is_empty() { default } else { numbers }.to_vec()
    };
    let section = or("crossSection", &SQUARE);
    let (section, _) = section.as_chunks::<2>();
    let spine = points(&or("spine", &[0.0, 0.0, 0.0, 0.0, 1.0, 0.0]));
    let scales = or("scale", &[1.0, 1.0]);
    let (scales, _) = scales.as_chunks::<2>();
    let turns = or("orientation", &[0.0, 0.0, 1.0, 0.0]);
    let (turns, _) = turns.as_chunks::<4>();
    let (Some(last_scale), Some(last_turn)) = (scales.last(), turns.last()) else {
        return Vec::new();
    };
    if spine.len() < 2 || section.len() < 2 {
        return Vec::new();
    }

    let rings: Vec<Vec<DVec3>> = frames(&spine)
        .into_iter()
        .enumerate()
        .map(|(index, [x, y, z])| {
            let scale = scales.get(index).unwrap_or(last_scale);
            let [x1, y1, z1, angle] = *turns.get(index).unwrap_or(last_turn);
            let turn = rotation([x1, y1, z1, angle * radians]);
            section
                .iter()
                .map(|point| {
                    let point = turn * DVec3::new(point[0] * scale[0], 0.0, point[1] * scale[1]);
                    spine[index] + x * point.x + y * point.y + z * point.z
                })
                .collect()
        })
        .collect();
    let mut triangles = Vec::new();
    for pair in rings.windows(2) {
        for index in 0..section.len() - 1 {
            let (a, b) = (pair[0][index], pair[0][index + 1]);
            let (c, d) = (pair[1][index + 1], pair[1][index]);
            triangles.extend([[a, b, c], [a, c, d]]);
        }
    }
    if node.flag("beginCap", true) {
        let cap = triangulate(rings[0].clone());
        triangles.extend(cap.into_iter().map(|[a, b, c]| [a, c, b]));
    }
    if node.flag("endCap", true) {
        triangles.extend(triangulate(rings[rings.len() - 1].clone()));
    }
    triangles
}

/// The directions of the outline at every point of the spine.
fn frames(spine: &[DVec3]) -> Vec<[DVec3; 3]> {
    let last = spine.len() - 1;
    let closed = last > 1 && spine[0] == spine[last];
    // The points before and after each one
    let around = |index: usize| match index {
        _ if closed && (index == 0 || index == last) => (spine[last - 1], spine[1]),
        0 => (spine[0], spine[1]),
        _ if index == last => (spine[last - 1], spine[last]),
        _ => (spine[index - 1], spine[index + 1]),
    };
    let along: Vec<Option<DVec3>> = (0..=last)
        .map(|index| {
            let (before, after) = around(index);
            (after - before).try_normalize()
        })
        .collect();
    let bends: Vec<Option<DVec3>> = (0..=last)
        .map(|index| {
            let (before, after) = around(index);
            let (first, second) = (after - spine[index], before - spine[index]);
            let bend = first.cross(second);
            // Rounding also leads to tiny bends in straight lines.
            (bend.length() > first.length() * second.length() * 1.0e-9)
                .then(|| bend.normalize_or_zero())
        })
        .collect();

    let mut y = along.iter().flatten().next().copied().unwrap_or(DVec3::Y);
    let straight = DQuat::from_rotation_arc(DVec3::Y, y);
    let mut z = bends.iter().flatten().next().copied();
    (0..=last)
        .map(|index| {
            y = along[index].unwrap_or(y);
            if let (Some(bend), Some(previous)) = (bends[index], z) {
                z = Some(if bend.dot(previous) < 0.0 {
                    -bend
                } else {
                    bend
                });
            }
            let Some(z) = z else {
                return [straight * DVec3::X, y, straight * DVec3::Z];
            };
            let x = y.cross(z).normalize_or_zero();
            [x, y, x.cross(y)]
        })
        .collect()
}
