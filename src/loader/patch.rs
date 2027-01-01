//! Meshing of faces whose edges are stored in the parameters of their surface.

use super::brep::{parameter_scale, Triangle};
use super::trim::{self, LoopPoint};
use glam::{DVec2, DVec3};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// Largest bend between neighbouring chords of a curve.
pub const ANGULAR_STEP: f64 = 2.0 * PI / 48.0;

/// Parameters and points of a polyline that follows a curve, which is smooth
/// between the given parameters. Apart from the angle between its chords, their
/// distance from the curve is limited by `tolerance`.
pub fn flatten(
    mut parameters: Vec<f64>,
    tolerance: f64,
    eval: impl Fn(f64) -> Option<DVec3>,
) -> Vec<(f64, DVec3)> {
    parameters.sort_by(f64::total_cmp);
    parameters.dedup();
    let mut points = Vec::new();
    for pair in parameters.windows(2) {
        let (Some(a), Some(b)) = (eval(pair[0]), eval(pair[1])) else {
            continue;
        };
        if points.is_empty() {
            points.push((pair[0], a));
        }
        subdivide((pair[0], a), (pair[1], b), tolerance, &eval, 0, &mut points);
        points.push((pair[1], b));
    }
    points
}

/// Splits a span until neighbouring chords bend by less than one step and are
/// close enough to the curve.
fn subdivide(
    a: (f64, DVec3),
    b: (f64, DVec3),
    tolerance: f64,
    eval: &impl Fn(f64) -> Option<DVec3>,
    depth: usize,
    output: &mut Vec<(f64, DVec3)>,
) {
    let at = |t: f64| Some((t, eval(t)?));
    let middle = (a.0 + b.0) * 0.5;
    let (Some(q1), Some(m), Some(q3)) = (
        at((a.0 + middle) * 0.5),
        at(middle),
        at((middle + b.0) * 0.5),
    ) else {
        return;
    };
    let bend: f64 = [a.1, q1.1, m.1, q3.1, b.1]
        .windows(3)
        .map(|p| {
            let (first, second) = (p[1] - p[0], p[2] - p[1]);
            first.cross(second).length().atan2(first.dot(second))
        })
        .sum();
    let chord = (b.1 - a.1).normalize_or_zero();
    let distance = [q1.1, m.1, q3.1]
        .map(|point| (point - a.1).reject_from_normalized(chord).length())
        .into_iter()
        .fold(0.0, f64::max);
    if depth < 6 && (bend > ANGULAR_STEP * 1.01 || distance > tolerance) {
        subdivide(a, m, tolerance, eval, depth + 1, output);
        output.push(m);
        subdivide(m, b, tolerance, eval, depth + 1, output);
    }
}

/// Joins the edges of a wire to closed loops. `None` if the parameters are
/// missing or wrong. Edges may be off the surface by `tolerance`, in addition
/// to a small part of their size.
pub fn connect(
    edges: Vec<Vec<LoopPoint>>,
    tolerance: f64,
    eval: trim::Evaluator<'_>,
) -> Option<Vec<Vec<LoopPoint>>> {
    if !lies_on_surface(&edges, tolerance, eval) {
        return None;
    }
    let mut loops = connect_parameters(edges)?;
    loops.retain(|points| points.len() > 2);
    Some(loops)
}

/// Meshes the area between loops. Triangles face along `dP/du × dP/dv`.
pub fn mesh(loops: Vec<Vec<LoopPoint>>, eval: trim::Evaluator<'_>, flat: bool) -> Vec<Triangle> {
    let mut triangles = Vec::new();
    for (outer, holes) in separate_loops(loops) {
        let scale = if flat {
            DVec2::ONE
        } else {
            parameter_scale(&outer, eval)
        };
        let evaluator = if flat { None } else { Some(eval) };
        triangles.extend(trim::triangulate(&outer, &holes, scale, evaluator));
    }
    triangles
}

/// Puts the edges of a wire in order by their parameters. Unlike positions,
/// these are different on both sides of a seam. `None` if there are gaps.
fn connect_parameters(mut edges: Vec<Vec<LoopPoint>>) -> Option<Vec<Vec<LoopPoint>>> {
    edges.retain(|points| points.len() > 1);
    let all = || edges.iter().flatten();
    let low = all().fold(DVec2::INFINITY, |low, p| low.min(p.uv));
    let high = all().fold(DVec2::NEG_INFINITY, |high, p| high.max(p.uv));
    let size = (high - low).max(DVec2::splat(1.0e-300));
    let extent = all().fold(0.0, |size: f64, p| size.max(p.pos.abs().max_element()));
    let distance = |a: &LoopPoint, b: &LoopPoint| ((a.uv - b.uv) / size).length();
    // Neighbouring curves only meet within a tolerance. Both ends of a seam or
    // pole also have one position, but are far apart in the parameters.
    let same = |a: &LoopPoint, b: &LoopPoint| {
        a.uv == b.uv || distance(a, b) <= 0.01 && a.pos.distance(b.pos) <= extent * 1.0e-6
    };
    let mut loops = Vec::new();
    while !edges.is_empty() {
        let mut points = edges.remove(0);
        loop {
            let end = points[points.len() - 1];
            let gap = distance(&end, &points[0]);
            let next = (0..edges.len())
                .map(|index| (distance(&end, &edges[index][0]), index))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match next {
                Some((next_gap, index)) if next_gap < gap => {
                    if next_gap > 0.05 {
                        return None;
                    }
                    points.extend(edges.remove(index));
                }
                _ if gap > 0.05 => return None,
                _ => break,
            }
        }
        // Two points in one corner would lead to triangles without a width.
        points.dedup_by(|b, a| same(a, b));
        while points.len() > 1 && same(&points[0], &points[points.len() - 1]) {
            points.pop();
        }
        loops.push(points);
    }
    Some(loops)
}

/// Whether the parameters lead to the positions of the edges. Files can have
/// curves that do not belong together.
fn lies_on_surface(edges: &[Vec<LoopPoint>], tolerance: f64, eval: trim::Evaluator<'_>) -> bool {
    let all = || edges.iter().flatten();
    let low = all().fold(DVec3::INFINITY, |low, p| low.min(p.pos));
    let high = all().fold(DVec3::NEG_INFINITY, |high, p| high.max(p.pos));
    let limit = low.distance(high) * 0.002 + tolerance;
    all().all(|point| eval(point.uv).is_some_and(|pos| pos.distance(point.pos) <= limit))
}

/// Sorts loops into outlines and holes. Where a hole runs along its outline,
/// both edges are removed, as nothing is left between them.
fn separate_loops(loops: Vec<Vec<LoopPoint>>) -> Vec<(Vec<LoopPoint>, Vec<Vec<LoopPoint>>)> {
    let regions = nest_loops(loops);
    let mut output = Vec::new();
    for (outer, holes) in regions {
        if holes.is_empty() {
            output.push((outer, holes));
            continue;
        }
        let low = outer.iter().fold(DVec2::INFINITY, |low, p| low.min(p.uv));
        let high = outer
            .iter()
            .fold(DVec2::NEG_INFINITY, |high, p| high.max(p.uv));
        let cell = ((high - low) * 1.0e-7).max(DVec2::splat(1.0e-300));
        let key = |point: &LoopPoint| {
            let cell = ((point.uv - low) / cell).round();
            (cell.x as i64, cell.y as i64)
        };
        let mut edges: Vec<(LoopPoint, LoopPoint)> = Vec::new();
        let mut index: HashMap<_, usize> = HashMap::new();
        let mut removed = HashSet::new();
        for points in std::iter::once(&outer).chain(&holes) {
            for (position, a) in points.iter().enumerate() {
                let b = &points[(position + 1) % points.len()];
                if let Some(opposite) = index.remove(&(key(b), key(a))) {
                    removed.insert(opposite);
                } else {
                    index.insert((key(a), key(b)), edges.len());
                    edges.push((*a, *b));
                }
            }
        }
        if removed.is_empty() {
            output.push((outer, holes));
            continue;
        }
        let mut next: HashMap<_, Vec<(LoopPoint, LoopPoint)>> = HashMap::new();
        let kept = |position: &usize| !removed.contains(position);
        for position in (0..edges.len()).filter(kept) {
            let edge = edges[position];
            next.entry(key(&edge.0)).or_default().push(edge);
        }
        let mut rest = Vec::new();
        for position in (0..edges.len()).filter(kept) {
            let mut points = Vec::new();
            let mut corner = key(&edges[position].0);
            while let Some((a, b)) = next.get_mut(&corner).and_then(Vec::pop) {
                points.push(a);
                corner = key(&b);
            }
            if points.len() > 2 {
                rest.push(points);
            }
        }
        output.extend(nest_loops(rest));
    }
    output
}

/// Finds which loops are holes of others from their position, as the direction
/// is not always right.
fn nest_loops(loops: Vec<Vec<LoopPoint>>) -> Vec<(Vec<LoopPoint>, Vec<Vec<LoopPoint>>)> {
    let area = |points: &Vec<LoopPoint>| trim::signed_area(points).abs();
    let mut loops = loops;
    loops.sort_by(|a, b| area(b).total_cmp(&area(a)));
    let inside = |inner: &[LoopPoint], outer: &[LoopPoint]| {
        // Holes can touch the outline, and points on it are on neither side.
        let limit = trim::signed_area(outer).abs() * 1.0e-12;
        let touches = |point: DVec2| {
            (0..outer.len()).any(|index| {
                let (a, b) = (outer[index].uv, outer[(index + 1) % outer.len()].uv);
                let side = b - a;
                let t =
                    ((point - a).dot(side) / side.length_squared().max(1.0e-300)).clamp(0.0, 1.0);
                (a + side * t).distance_squared(point) <= limit
            })
        };
        let free: Vec<DVec2> = inner
            .iter()
            .map(|point| point.uv)
            .filter(|uv| !touches(*uv))
            .collect();
        let count = free.iter().filter(|uv| trim::contains(outer, **uv)).count();
        // A loop that is completely on the outline is a hole that fills it.
        free.is_empty() || count * 2 > free.len()
    };
    let mut regions: Vec<(usize, Vec<Vec<LoopPoint>>)> = Vec::new();
    // The region that a loop belongs to as a hole, or its own.
    let mut depths: Vec<usize> = Vec::new();
    for index in 0..loops.len() {
        let around: Vec<usize> = (0..index)
            .filter(|&other| inside(&loops[index], &loops[other]))
            .collect();
        depths.push(around.len());
        let hole = around.len() % 2 == 1;
        let positive = trim::signed_area(&loops[index]) > 0.0;
        if positive == hole {
            loops[index].reverse();
        }
        if hole {
            let parent = around
                .iter()
                .rev()
                .find(|&&other| depths[other] + 1 == around.len());
            if let Some(region) =
                parent.and_then(|parent| regions.iter_mut().find(|region| region.0 == *parent))
            {
                region.1.push(loops[index].clone());
            }
        } else {
            regions.push((index, Vec::new()));
        }
    }
    regions
        .into_iter()
        .map(|(outer, holes)| (std::mem::take(&mut loops[outer]), holes))
        .collect()
}

/// The border of a complete surface.
pub fn outline([u0, u1, v0, v1]: [f64; 4], eval: trim::Evaluator<'_>) -> Option<Vec<LoopPoint>> {
    const STEPS: usize = 48;
    let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1), (u0, v0)].map(DVec2::from);
    corners
        .windows(2)
        .flat_map(|side| (0..STEPS).map(|step| side[0].lerp(side[1], step as f64 / STEPS as f64)))
        .map(|uv| {
            let pos = eval(uv).filter(|pos| pos.is_finite())?;
            Some(LoopPoint { uv, pos })
        })
        .collect()
}
