//! Boundary representation geometry shared by the solid model loaders.
//!
//! Evaluates the analytic and B-spline curves and surfaces used by ACIS, STEP,
//! and Parasolid models, and tessellates faces from their boundary loops.

use super::fcstd::deboor;
use super::trim::{self, LoopPoint};
use crate::mesh::{MeshWelder, RawMesh};
use glam::{DVec2, DVec3, DVec4};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

pub(super) const ANGULAR_STEP: f64 = TAU / 48.0;

pub type Triangle = [DVec3; 3];

/// A unit vector perpendicular to `normal`, as close to `hint` as possible.
pub(super) fn perpendicular(normal: DVec3, hint: DVec3) -> DVec3 {
    (hint - normal * hint.dot(normal))
        .try_normalize()
        .unwrap_or_else(|| normal.any_orthonormal_vector())
}

// ---------------------------------------------------------------------------
// Curves
// ---------------------------------------------------------------------------

pub(super) struct Curve {
    pub kind: CurveKind,
    pub reversed: bool,
}

pub(super) enum CurveKind {
    /// Straight edges are defined completely by their vertices.
    Line,
    Ellipse {
        center: DVec3,
        major: DVec3,
        minor: DVec3,
    },
    /// `center + a cosh t + b sinh t`
    Hyperbola {
        center: DVec3,
        a: DVec3,
        b: DVec3,
    },
    /// `center + a t² + b t`
    Parabola {
        center: DVec3,
        a: DVec3,
        b: DVec3,
    },
    Nurbs(SplineCurve),
    Helix(Helix),
}

#[derive(Clone)]
pub(super) struct SplineCurve {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub poles: Vec<DVec4>,
}

/// `center + (a cos t + b sin t)(1 + taper t / 2π) + pitch t / 2π`
#[derive(Clone)]
pub(super) struct Helix {
    pub range: (f64, f64),
    pub center: DVec3,
    pub a: DVec3,
    pub b: DVec3,
    pub pitch: DVec3,
    pub taper: f64,
    pub axis: DVec3,
}

impl Helix {
    fn eval(&self, t: f64) -> DVec3 {
        let turns = t / TAU;
        self.center
            + (self.a * t.cos() + self.b * t.sin()) * (1.0 + self.taper * turns)
            + self.pitch * turns
    }

    /// The outward radial direction at `t`.
    fn radial(&self, t: f64) -> DVec3 {
        (self.a * t.cos() + self.b * t.sin()).normalize_or(DVec3::X)
    }

    /// The direction of `HelixBand` lines at `t`.
    fn line(&self, t: f64, line: DVec3) -> DVec3 {
        (self.a * t.cos() + self.b * t.sin()) * line.x
            + (self.b * t.cos() - self.a * t.sin()) * line.y
            + self.axis * line.z
    }

    /// Parameters of the closest point on a `HelixBand`.
    fn project_band(&self, point: DVec3, line: DVec3, range: (f64, f64)) -> DVec2 {
        let offset = point - self.center;
        let along = |direction: DVec3| offset.dot(direction) / direction.length_squared();
        let around = along(self.b).atan2(along(self.a));
        let mut best = DVec2::new(range.0, around);
        // Lines that do not point to the axis reach the point at another angle.
        for _ in 0..4 {
            let angle = around - (line.y * best.x).atan2(1.0 + line.x * best.x);
            let first = ((self.range.0 - angle) / TAU).floor() as i64;
            let last = ((self.range.1 - angle) / TAU).ceil() as i64;
            let mut distance = f64::INFINITY;
            for turn in first..=last.min(first + 100_000) {
                let t = angle + turn as f64 * TAU;
                if t < self.range.0 - 1.0 || t > self.range.1 + 1.0 {
                    continue;
                }
                let (start, direction) = (self.eval(t), self.line(t, line));
                let u = (point - start).dot(direction) / direction.length_squared();
                let limited = u.clamp(range.0.min(range.1), range.1.max(range.0));
                let error = point.distance_squared(start + direction * limited);
                if error < distance {
                    distance = error;
                    best = DVec2::new(u, t);
                }
            }
            if line.y == 0.0 {
                break;
            }
        }
        best
    }

    /// The parameter whose half-plane contains `point`, on the closest turn.
    fn project(&self, point: DVec3) -> f64 {
        let offset = point - self.center;
        let along = |direction: DVec3| offset.dot(direction) / direction.length_squared();
        let angle = along(self.b).atan2(along(self.a));
        let first = ((self.range.0 - angle) / TAU).floor() as i64;
        let last = ((self.range.1 - angle) / TAU).ceil() as i64;
        (first..=last.min(first + 100_000))
            .map(|turn| angle + turn as f64 * TAU)
            .filter(|t| *t > self.range.0 - 1.0 && *t < self.range.1 + 1.0)
            .min_by(|a, b| {
                self.eval(*a)
                    .distance_squared(point)
                    .total_cmp(&self.eval(*b).distance_squared(point))
            })
            .unwrap_or(angle)
    }
}

impl SplineCurve {
    /// Checks the definition, so that evaluation cannot go out of bounds.
    pub fn new(degree: usize, knots: Vec<f64>, poles: Vec<DVec4>) -> Option<Self> {
        valid_knots(degree, &knots, poles.len()).then_some(Self {
            degree,
            knots,
            poles,
        })
    }

    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.poles.len()])
    }

    fn size(&self) -> f64 {
        let (min, max) = self.poles.iter().fold(
            (DVec3::INFINITY, DVec3::NEG_INFINITY),
            |(min, max), pole| {
                let point = project_weight(*pole);
                (min.min(point), max.max(point))
            },
        );
        (max - min).length()
    }
}

impl Curve {
    pub fn eval(&self, t: f64) -> Option<DVec3> {
        let t = if self.reversed { -t } else { t };
        match &self.kind {
            CurveKind::Line => None,
            CurveKind::Ellipse {
                center,
                major,
                minor,
            } => Some(*center + *major * t.cos() + *minor * t.sin()),
            CurveKind::Nurbs(spline) => {
                deboor(&spline.poles, &spline.knots, spline.degree, t).map(project_weight)
            }
            CurveKind::Hyperbola { center, a, b } => Some(*center + *a * t.cosh() + *b * t.sinh()),
            CurveKind::Parabola { center, a, b } => Some(*center + *a * (t * t) + *b * t),
            CurveKind::Helix(helix) => Some(helix.eval(t)),
        }
    }

    /// The polyline between two points on the curve. `range` holds the stored
    /// parameters, which are only used if they match the points.
    pub fn points(
        &self,
        start: DVec3,
        end: DVec3,
        range: Option<(f64, f64)>,
    ) -> Option<Vec<DVec3>> {
        if matches!(self.kind, CurveKind::Line) {
            return Some(vec![start, end]);
        }
        let tolerance = 1.0e-3 * (1.0 + (end - start).length());
        let matches = |t: f64, point: DVec3| {
            self.eval(t)
                .is_some_and(|value| value.distance(point) <= tolerance)
        };
        let spans = match range {
            Some((t0, t1)) if matches(t0, start) && matches(t1, end) => vec![(t0, t1)],
            _ => self.spans(start, end)?,
        };
        let mut points: Vec<DVec3> = spans
            .into_iter()
            .flat_map(|(t0, t1)| self.sample(t0, t1))
            .filter_map(|t| self.eval(t))
            .collect();
        if points.len() < 2 {
            return Some(vec![start, end]);
        }
        let last = points.len() - 1;
        points[0] = start;
        points[last] = end;
        points.dedup();
        Some(points)
    }

    /// The parameter ranges between two points. Closed splines may have to
    /// pass their seam in between.
    fn spans(&self, start: DVec3, end: DVec3) -> Option<Vec<(f64, f64)>> {
        if let CurveKind::Nurbs(spline) = &self.kind {
            let (low, high) = self.oriented(spline.domain());
            let (first, last) = (self.eval(low)?, self.eval(high)?);
            let size = spline.size();
            if first.distance(last) <= size * 1.0e-6 {
                let near = |point: DVec3| {
                    if point.distance(first) <= size * 1.0e-6 {
                        None
                    } else {
                        Some(self.closest(point, low, high))
                    }
                };
                let t0 = near(start).unwrap_or(low);
                let t1 = near(end).unwrap_or(high);
                if start == end && t0 > low {
                    return Some(vec![(t0, high), (low, t0)]);
                }
                return Some(if t0 < t1 {
                    vec![(t0, t1)]
                } else {
                    vec![(t0, high), (low, t1)]
                });
            }
        }
        self.parameter_range(start, end).map(|range| vec![range])
    }

    /// The complete closed curve, for edges without vertices.
    pub fn closed_points(&self) -> Option<Vec<DVec3>> {
        let (low, high) = match &self.kind {
            CurveKind::Ellipse { .. } => (0.0, TAU),
            CurveKind::Nurbs(spline) => self.oriented(spline.domain()),
            _ => return None,
        };
        let mut points: Vec<DVec3> = self
            .sample(low, high)
            .into_iter()
            .filter_map(|t| self.eval(t))
            .collect();
        *points.last_mut()? = points[0];
        Some(points)
    }

    fn oriented(&self, (low, high): (f64, f64)) -> (f64, f64) {
        if self.reversed {
            (-high, -low)
        } else {
            (low, high)
        }
    }

    /// Finds the parameters of the edge vertices. Older versions do not store
    /// them.
    pub fn parameter_range(&self, start: DVec3, end: DVec3) -> Option<(f64, f64)> {
        let sign = if self.reversed { -1.0 } else { 1.0 };
        let closed = start == end;
        match &self.kind {
            CurveKind::Line => None,
            CurveKind::Ellipse {
                center,
                major,
                minor,
            } => {
                let angle = |point: DVec3| {
                    let offset = point - *center;
                    let x = offset.dot(*major) / major.length_squared();
                    let y = offset.dot(*minor) / minor.length_squared();
                    sign * y.atan2(x)
                };
                let t0 = angle(start);
                let mut t1 = angle(end);
                if closed || t1 <= t0 {
                    t1 += TAU;
                }
                Some((t0, t1))
            }
            CurveKind::Hyperbola { center, b, .. } | CurveKind::Parabola { center, b, .. } => {
                let parameter = |point: DVec3| {
                    let t = (point - *center).dot(*b) / b.length_squared();
                    sign * if matches!(self.kind, CurveKind::Hyperbola { .. }) {
                        t.asinh()
                    } else {
                        t
                    }
                };
                Some((parameter(start), parameter(end)))
            }
            CurveKind::Nurbs(_) | CurveKind::Helix(_) => {
                let (low, high) = match &self.kind {
                    CurveKind::Nurbs(spline) => spline.domain(),
                    CurveKind::Helix(helix) => helix.range,
                    _ => return None,
                };
                let (low, high) = self.oriented((low, high));
                if closed {
                    return Some((low, high));
                }
                let (t0, t1) = (self.closest(start, low, high), self.closest(end, low, high));
                (t0 < t1).then_some((t0, t1))
            }
        }
    }

    fn closest(&self, point: DVec3, low: f64, high: f64) -> f64 {
        let distance = |t: f64| {
            self.eval(t)
                .map_or(f64::INFINITY, |value| value.distance_squared(point))
        };
        let steps = 256;
        let width = (high - low) / f64::from(steps);
        let mut best = (0..=steps)
            .map(|step| low + width * f64::from(step))
            .min_by(|a, b| distance(*a).total_cmp(&distance(*b)))
            .unwrap_or(low);
        let mut step = width;
        while step > (high - low) * 1.0e-12 {
            step *= 0.5;
            for candidate in [best - step, best + step] {
                let candidate = candidate.clamp(low, high);
                if distance(candidate) < distance(best) {
                    best = candidate;
                }
            }
        }
        best
    }

    pub fn sample(&self, t0: f64, t1: f64) -> Vec<f64> {
        let mut parameters = vec![t0];
        match &self.kind {
            CurveKind::Line => {}
            CurveKind::Ellipse { .. } | CurveKind::Helix(_) => {
                let steps = ((t1 - t0).abs() / ANGULAR_STEP - 1.0e-6)
                    .ceil()
                    .clamp(1.0, 100_000.0) as usize;
                parameters
                    .extend((1..steps).map(|step| t0 + (t1 - t0) * step as f64 / steps as f64));
            }
            CurveKind::Hyperbola { .. } | CurveKind::Parabola { .. } => {
                self.subdivide(t0, t1, 0, &mut parameters);
            }
            CurveKind::Nurbs(spline) => {
                let sign = if self.reversed { -1.0 } else { 1.0 };
                let mut breaks: Vec<f64> = spline
                    .knots
                    .iter()
                    .map(|knot| knot * sign)
                    .filter(|knot| *knot > t0 && *knot < t1)
                    .collect();
                breaks.push(t1);
                breaks.sort_by(f64::total_cmp);
                breaks.dedup();
                let mut previous = t0;
                for end in breaks {
                    self.subdivide(previous, end, 0, &mut parameters);
                    parameters.push(end);
                    previous = end;
                }
                parameters.pop();
            }
        }
        parameters.push(t1);
        parameters
    }

    /// Splits a span until neighbouring chords bend by less than one step.
    fn subdivide(&self, t0: f64, t1: f64, depth: usize, output: &mut Vec<f64>) {
        let middle = (t0 + t1) * 0.5;
        let at = |t: f64| self.eval(t).unwrap_or(DVec3::ZERO);
        let points = [t0, (t0 + middle) * 0.5, middle, (middle + t1) * 0.5, t1].map(at);
        let bend: f64 = points
            .windows(3)
            .map(|p| angle_between(p[1] - p[0], p[2] - p[1]))
            .sum();
        if depth < 6 && bend > ANGULAR_STEP {
            self.subdivide(t0, middle, depth + 1, output);
            output.push(middle);
            self.subdivide(middle, t1, depth + 1, output);
        }
    }
}

/// Whether knots are finite, sorted, and fit the number of poles.
pub(super) fn valid_knots(degree: usize, knots: &[f64], poles: usize) -> bool {
    (1..=32).contains(&degree)
        && poles > degree
        && knots.len() == poles + degree + 1
        && knots.iter().all(|knot| knot.is_finite())
        && knots.windows(2).all(|pair| pair[0] <= pair[1])
        && knots[degree] < knots[poles]
}

fn angle_between(a: DVec3, b: DVec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

pub(super) fn project_weight(point: DVec4) -> DVec3 {
    let weight = if point.w.abs() < 1.0e-15 {
        1.0
    } else {
        point.w
    };
    point.truncate() / weight
}

// ---------------------------------------------------------------------------
// Surfaces
// ---------------------------------------------------------------------------

pub(super) struct Surface {
    pub kind: SurfaceKind,
    /// Whether the face normal side opposes `dP/du × dP/dv` of the kinds below.
    pub inward: bool,
}

pub(super) enum SurfaceKind {
    Plane {
        origin: DVec3,
        u: DVec3,
        v: DVec3,
    },
    /// Cones and (elliptical) cylinders; `v` is the height along the axis.
    Cone {
        center: DVec3,
        axis: DVec3,
        x: DVec3,
        y: DVec3,
        radius: f64,
        slope: f64,
    },
    Sphere {
        center: DVec3,
        radius: f64,
        axes: [DVec3; 3],
    },
    Torus {
        center: DVec3,
        axes: [DVec3; 3],
        major: f64,
        minor: f64,
    },
    Nurbs(SplineSurface),
    HelixTube {
        helix: Helix,
        radius: f64,
    },
    /// A straight line that moves along a helix, such as the side of a thread.
    HelixBand {
        helix: Helix,
        /// Direction in multiples of the radius away from the axis and around
        /// it, and as a length along the axis.
        line: DVec3,
        range: (f64, f64),
    },
}

pub(super) struct SplineSurface {
    degree: [usize; 2],
    knots: [Vec<f64>; 2],
    /// Homogeneous poles: one row along `u` per `v` pole.
    rows: Vec<Vec<DVec4>>,
    low: DVec2,
    high: DVec2,
    closed: [bool; 2],
    size: f64,
    seeds: Vec<(DVec2, DVec3)>,
}

impl SplineSurface {
    /// Builds a surface from lists of poles along `v` for every `u`.
    pub fn from_columns(
        degree: [usize; 2],
        knots: [Vec<f64>; 2],
        columns: &[Vec<DVec4>],
    ) -> Option<Self> {
        let count = columns.first()?.len();
        if columns.iter().any(|column| column.len() != count)
            || !valid_knots(degree[0], &knots[0], columns.len())
            || !valid_knots(degree[1], &knots[1], count)
        {
            return None;
        }
        let rows = (0..count)
            .map(|row| columns.iter().map(|column| column[row]).collect())
            .collect();
        Some(Self::new(degree, knots, rows))
    }

    pub fn new(degree: [usize; 2], knots: [Vec<f64>; 2], rows: Vec<Vec<DVec4>>) -> Self {
        let low = DVec2::new(knots[0][degree[0]], knots[1][degree[1]]);
        let high = DVec2::new(knots[0][rows[0].len()], knots[1][rows.len()]);
        let (min, max) = rows.iter().flatten().fold(
            (DVec3::INFINITY, DVec3::NEG_INFINITY),
            |(min, max), pole| {
                let point = project_weight(*pole);
                (min.min(point), max.max(point))
            },
        );
        let mut surface = Self {
            degree,
            knots,
            rows,
            low,
            high,
            closed: [false; 2],
            size: (max - min).length(),
            seeds: Vec::new(),
        };
        let at = |x: f64, y: f64| {
            surface
                .eval_clamped(low + (high - low) * DVec2::new(x, y))
                .unwrap_or(DVec3::INFINITY)
        };
        let same = |a: DVec3, b: DVec3| a.distance(b) <= surface.size * 1.0e-6;
        let probes = [0.13, 0.37, 0.61, 0.89];
        let closed = [
            probes.iter().all(|&t| same(at(0.0, t), at(1.0, t))),
            probes.iter().all(|&t| same(at(t, 0.0), at(t, 1.0))),
        ];
        let steps_u = (surface.rows[0].len() * 2).clamp(8, 64);
        let steps_v = (surface.rows.len() * 2).clamp(8, 64);
        let mut seeds = Vec::with_capacity((steps_u + 1) * (steps_v + 1));
        for i in 0..=steps_u {
            for j in 0..=steps_v {
                let t = DVec2::new(i as f64 / steps_u as f64, j as f64 / steps_v as f64);
                let uv = low + (high - low) * t;
                if let Some(point) = surface.eval_clamped(uv) {
                    seeds.push((uv, point));
                }
            }
        }
        surface.closed = closed;
        surface.seeds = seeds;
        surface
    }

    /// Whether an end of the surface, which is closed along `axis`, collapses
    /// to a point.
    fn has_pole(&self, axis: usize) -> bool {
        [0.0, 1.0].into_iter().any(|end| {
            let at = |around: f64| {
                let mut t = DVec2::splat(end);
                t[axis] = around;
                self.eval_clamped(self.low + (self.high - self.low) * t)
            };
            match (at(0.0), at(0.3), at(0.6)) {
                (Some(a), Some(b), Some(c)) => {
                    a.distance(b).max(a.distance(c)) <= self.size * 1.0e-5
                }
                _ => true,
            }
        })
    }

    /// Maps unwrapped parameters of closed directions back into the domain.
    fn wrap(&self, uv: DVec2) -> DVec2 {
        let mut wrapped = uv;
        for axis in 0..2 {
            let (low, high) = (self.low[axis], self.high[axis]);
            if self.closed[axis] && (uv[axis] < low || uv[axis] > high) {
                wrapped[axis] = low + (uv[axis] - low).rem_euclid(high - low);
            }
        }
        wrapped.clamp(self.low, self.high)
    }

    fn eval(&self, uv: DVec2) -> Option<DVec3> {
        self.eval_clamped(self.wrap(uv))
    }

    fn eval_clamped(&self, uv: DVec2) -> Option<DVec3> {
        let [degree_u, degree_v] = self.degree;
        let knots_v = &self.knots[1];
        let mut span = degree_v;
        while span + 1 < self.rows.len() && uv.y >= knots_v[span + 1] {
            span += 1;
        }
        // Only the rows that influence this span are evaluated.
        let first = span - degree_v;
        let along = self.rows[first..=span]
            .iter()
            .map(|row| deboor(row, &self.knots[0], degree_u, uv.x))
            .collect::<Option<Vec<_>>>()?;
        let knots = &knots_v[first..=span + degree_v + 1];
        deboor(&along, knots, degree_v, uv.y).map(project_weight)
    }

    fn derivatives(&self, uv: DVec2) -> Option<[DVec3; 2]> {
        let mut result = [DVec3::ZERO; 2];
        for (axis, derivative) in result.iter_mut().enumerate() {
            let step = (self.high[axis] - self.low[axis]) * 1.0e-6;
            let mut before = uv;
            let mut after = uv;
            before[axis] = (uv[axis] - step).max(self.low[axis]);
            after[axis] = (uv[axis] + step).min(self.high[axis]);
            *derivative = (self.eval_clamped(after)? - self.eval_clamped(before)?)
                / (after[axis] - before[axis]);
        }
        Some(result)
    }

    /// Gauss-Newton iteration towards the closest surface point.
    fn descend(&self, point: DVec3, start: DVec2) -> Option<(f64, DVec2)> {
        let mut uv = self.wrap(start);
        let mut best = (self.eval_clamped(uv)?.distance(point), uv);
        for _ in 0..24 {
            let offset = point - self.eval_clamped(uv)?;
            let [du, dv] = self.derivatives(uv)?;
            let (a, b, c) = (du.length_squared(), du.dot(dv), dv.length_squared());
            let (p, q) = (offset.dot(du), offset.dot(dv));
            let determinant = a * c - b * b;
            let step = if determinant > a * c * 1.0e-12 {
                DVec2::new(p * c - q * b, q * a - p * b) / determinant
            } else {
                DVec2::new(
                    if a > 0.0 { p / a } else { 0.0 },
                    if c > 0.0 { q / c } else { 0.0 },
                )
            };
            let next = self.wrap(uv + step);
            let distance = self.eval_clamped(next)?.distance(point);
            let moved = ((next - uv) / (self.high - self.low)).length();
            uv = next;
            if distance < best.0 {
                best = (distance, uv);
            }
            if moved < 1.0e-12 {
                break;
            }
        }
        Some(best)
    }

    fn project(&self, point: DVec3, hint: Option<DVec2>) -> Option<DVec2> {
        let tolerance = self.size * 1.0e-5;
        let mut best = hint.and_then(|hint| self.descend(point, hint));
        if best.is_none_or(|(distance, _)| distance > tolerance) {
            let mut seeds: Vec<(f64, DVec2)> = self
                .seeds
                .iter()
                .map(|(uv, position)| (position.distance_squared(point), *uv))
                .collect();
            let count = seeds.len().min(6);
            if count > 0 {
                seeds.select_nth_unstable_by(count - 1, |a, b| a.0.total_cmp(&b.0));
            }
            for (_, seed) in &seeds[..count] {
                let candidate = self.descend(point, *seed);
                if let Some(candidate) = candidate {
                    if best.is_none_or(|(distance, _)| candidate.0 < distance) {
                        best = Some(candidate);
                    }
                }
            }
        }
        // Points far from the surface mean that it was misread.
        best.filter(|(distance, _)| *distance <= self.size * 0.02)
            .map(|(_, uv)| uv)
    }
}

/// A boundary loop in continuous parameter space.
struct ParameterLoop {
    points: Vec<LoopPoint>,
    /// How often the loop runs around each periodic direction.
    winding: [i32; 2],
}

impl ParameterLoop {
    fn mean_v(&self) -> f64 {
        self.points.iter().map(|point| point.uv.y).sum::<f64>() / self.points.len() as f64
    }

    fn shifted(&self, offset: DVec2) -> Vec<LoopPoint> {
        self.points
            .iter()
            .map(|point| LoopPoint {
                uv: point.uv + offset,
                pos: point.pos,
            })
            .collect()
    }
}

struct Region {
    outer: Vec<LoopPoint>,
    holes: Vec<Vec<LoopPoint>>,
}

impl Surface {
    fn eval(&self, uv: DVec2) -> Option<DVec3> {
        let (u, v) = (uv.x, uv.y);
        match &self.kind {
            SurfaceKind::Plane {
                origin,
                u: du,
                v: dv,
            } => Some(*origin + *du * u + *dv * v),
            SurfaceKind::Cone {
                center,
                axis,
                x,
                y,
                radius,
                slope,
            } => Some(*center + (*x * u.cos() + *y * u.sin()) * (radius + slope * v) + *axis * v),
            SurfaceKind::Sphere {
                center,
                radius,
                axes: [x, y, z],
            } => Some(*center + ((*x * u.cos() + *y * u.sin()) * v.cos() + *z * v.sin()) * *radius),
            SurfaceKind::Torus {
                center,
                axes: [x, y, z],
                major,
                minor,
            } => Some(
                *center
                    + (*x * u.cos() + *y * u.sin()) * (major + minor * v.cos())
                    + *z * (minor * v.sin()),
            ),
            SurfaceKind::Nurbs(spline) => spline.eval(uv),
            SurfaceKind::HelixTube { helix, radius } => {
                Some(helix.eval(v) + (helix.axis * u.sin() - helix.radial(v) * u.cos()) * *radius)
            }
            SurfaceKind::HelixBand { helix, line, .. } => {
                Some(helix.eval(v) + helix.line(v, *line) * u)
            }
        }
    }

    /// Returns the parameters of a point and whether `u` is undefined there.
    fn project(&self, point: DVec3, hint: Option<DVec2>) -> Option<(DVec2, bool)> {
        match &self.kind {
            SurfaceKind::Plane { origin, u, v } => {
                let offset = point - *origin;
                Some((DVec2::new(offset.dot(*u), offset.dot(*v)), false))
            }
            SurfaceKind::Cone {
                center,
                axis,
                x,
                y,
                radius,
                slope,
            } => {
                let offset = point - *center;
                let height = offset.dot(*axis);
                let local = DVec2::new(offset.dot(*x), offset.dot(*y) / y.length_squared());
                let mut angle = local.y.atan2(local.x);
                if radius + slope * height < 0.0 {
                    angle += PI;
                }
                let apex = local.length() <= radius.abs() * 1.0e-6;
                Some((DVec2::new(angle, height), apex))
            }
            SurfaceKind::Sphere {
                center,
                axes: [x, y, z],
                ..
            } => {
                let offset = point - *center;
                let local = DVec3::new(offset.dot(*x), offset.dot(*y), offset.dot(*z));
                let planar = local.truncate().length();
                let uv = DVec2::new(local.y.atan2(local.x), local.z.atan2(planar));
                Some((uv, planar <= local.length() * 1.0e-6))
            }
            SurfaceKind::Torus {
                center,
                axes: [x, y, z],
                major,
                ..
            } => {
                let offset = point - *center;
                let planar = DVec2::new(offset.dot(*x), offset.dot(*y));
                let v = offset.dot(*z).atan2(planar.length() - major);
                Some((DVec2::new(planar.y.atan2(planar.x), v), false))
            }
            SurfaceKind::Nurbs(spline) => {
                let uv = spline.project(point, hint)?;
                let [du, _] = spline.derivatives(uv)?;
                let extent = du.length() * (spline.high.x - spline.low.x);
                Some((uv, extent <= spline.size * 1.0e-5))
            }
            SurfaceKind::HelixTube { helix, radius } => {
                let v = helix.project(point);
                let offset = point - helix.eval(v);
                if (offset.length() - radius).abs() > radius * 0.05 {
                    return None;
                }
                let u = offset.dot(helix.axis).atan2(-offset.dot(helix.radial(v)));
                Some((DVec2::new(u, v), false))
            }
            SurfaceKind::HelixBand { helix, line, range } => {
                Some((helix.project_band(point, *line, *range), false))
            }
        }
    }

    fn periods(&self) -> [Option<f64>; 2] {
        match &self.kind {
            SurfaceKind::Plane { .. } | SurfaceKind::HelixBand { .. } => [None, None],
            SurfaceKind::Cone { .. }
            | SurfaceKind::Sphere { .. }
            | SurfaceKind::HelixTube { .. } => [Some(TAU), None],
            SurfaceKind::Torus { .. } => [Some(TAU), Some(TAU)],
            SurfaceKind::Nurbs(spline) => {
                let size = spline.high - spline.low;
                [
                    spline.closed[0].then_some(size.x),
                    spline.closed[1].then_some(size.y),
                ]
            }
        }
    }

    /// The `v` value where the surface closes up above or below a boundary.
    fn limit(&self, above: bool) -> Option<f64> {
        match &self.kind {
            SurfaceKind::Sphere { .. } => Some(if above { FRAC_PI_2 } else { -FRAC_PI_2 }),
            SurfaceKind::Cone { radius, slope, .. } => {
                let apex = -radius / slope;
                (slope.abs() > 1.0e-9 && (apex > 0.0) == above).then_some(apex)
            }
            SurfaceKind::Nurbs(spline) => Some(if above { spline.high.y } else { spline.low.y }),
            _ => None,
        }
    }

    /// Triangulates the part of the surface enclosed by `loops`. `flip` is set
    /// when the face normal opposes `dP/du × dP/dv`.
    pub fn tessellate(&self, loops: &[Vec<DVec3>], flip: bool) -> Option<Vec<Triangle>> {
        if let SurfaceKind::Sphere { center, radius, .. } = &self.kind {
            // Poles are placed away from the boundary to avoid singularities.
            let oriented = Self {
                kind: SurfaceKind::Sphere {
                    center: *center,
                    radius: *radius,
                    axes: sphere_axes(*center, loops),
                },
                inward: self.inward,
            };
            return oriented.tessellate_loops(loops, flip);
        }
        self.tessellate_loops(loops, flip)
    }

    fn tessellate_loops(&self, loops: &[Vec<DVec3>], flip: bool) -> Option<Vec<Triangle>> {
        let mut parameter_loops = Vec::with_capacity(loops.len());
        for points in loops {
            let mut unwrapped = self.unwrap_loop(points)?;
            if flip {
                // Keeps the material on the left side in parameter space.
                unwrapped.points.reverse();
                unwrapped.winding = unwrapped.winding.map(|turns| -turns);
            }
            if unwrapped.points.len() >= 3 {
                parameter_loops.push(unwrapped);
            }
        }
        if parameter_loops.is_empty() && !loops.is_empty() {
            return Some(Vec::new());
        }

        // Loops that only wind around `v` are handled with swapped axes.
        let swapped = parameter_loops.iter().any(|l| l.winding[1] != 0);
        if swapped {
            if parameter_loops.iter().any(|l| l.winding[0] != 0) {
                return None;
            }
            for parameter_loop in &mut parameter_loops {
                for point in &mut parameter_loop.points {
                    point.uv = DVec2::new(point.uv.y, -point.uv.x);
                }
                parameter_loop.winding.swap(0, 1);
            }
        }
        let eval = |uv: DVec2| {
            if swapped {
                self.eval(DVec2::new(-uv.y, uv.x))
            } else {
                self.eval(uv)
            }
        };
        let mut periods = self.periods();
        let mut limits = [self.limit(false), self.limit(true)];
        if swapped {
            periods.swap(0, 1);
            limits = match &self.kind {
                SurfaceKind::Nurbs(spline) => [Some(-spline.high.x), Some(-spline.low.x)],
                _ => [None, None],
            };
        }

        let regions = build_regions(parameter_loops, periods, limits, &eval)?;
        let flat = matches!(self.kind, SurfaceKind::Plane { .. });
        let mut triangles = Vec::new();
        for region in regions {
            let scale = if flat {
                DVec2::ONE
            } else {
                parameter_scale(&region.outer, &eval)
            };
            let evaluator: Option<trim::Evaluator<'_>> = if flat { None } else { Some(&eval) };
            triangles.extend(trim::triangulate(
                &region.outer,
                &region.holes,
                scale,
                evaluator,
            ));
        }
        if flip {
            triangles
                .iter_mut()
                .for_each(|triangle| triangle.swap(1, 2));
        }
        Some(triangles)
    }

    /// Projects a closed polyline and makes its parameters continuous.
    fn unwrap_loop(&self, points: &[DVec3]) -> Option<ParameterLoop> {
        let mut projected = Vec::with_capacity(points.len());
        let mut hint = None;
        for &pos in points {
            let (uv, singular) = self.project(pos, hint)?;
            if !uv.is_finite() {
                return None;
            }
            hint = Some(uv);
            projected.push((LoopPoint { uv, pos }, singular));
        }
        let first = projected.iter().position(|(_, singular)| !singular)?;
        projected.rotate_left(first);

        let periods = self.periods();
        let nearest = |value: f64, reference: f64, period: Option<f64>| match period {
            Some(period) => value + ((reference - value) / period).round() * period,
            None => value,
        };
        let mut previous = projected[0].0.uv;
        let mut result = vec![projected[0].0];
        let mut pending: Option<LoopPoint> = None;
        let mut break_at = None;
        for index in 1..=projected.len() {
            let (mut point, singular) = projected[index % projected.len()];
            point.uv.y = nearest(point.uv.y, previous.y, periods[1]);
            if singular {
                // `u` jumps freely at a pole: enter with the old value and
                // leave with the next one.
                point.uv.x = previous.x;
                result.push(point);
                pending = Some(point);
                previous = point.uv;
                continue;
            }
            point.uv.x = nearest(point.uv.x, previous.x, periods[0]);
            if let Some(mut pole) = pending.take() {
                pole.uv.x = point.uv.x;
                break_at.get_or_insert(result.len());
                result.push(pole);
            }
            previous = point.uv;
            if index < projected.len() {
                result.push(point);
            }
        }

        let delta = previous - projected[0].0.uv;
        let turns = |delta: f64, period: Option<f64>| {
            period.map_or(0, |period| (delta / period).round() as i32)
        };
        let mut winding = [turns(delta.x, periods[0]), turns(delta.y, periods[1])];
        if let (Some(start), Some(period)) = (break_at, periods[0]) {
            if winding[0] != 0 {
                for point in &mut result[start..] {
                    point.uv.x -= f64::from(winding[0]) * period;
                }
                winding[0] = 0;
            }
        }
        result.dedup_by(|a, b| a.uv == b.uv);
        Some(ParameterLoop {
            points: result,
            winding,
        })
    }
}

/// Chooses sphere axes whose poles are as far as possible from all loops.
fn sphere_axes(center: DVec3, loops: &[Vec<DVec3>]) -> [DVec3; 3] {
    let mut candidates: Vec<DVec3> = loops
        .iter()
        .filter_map(|points| newell_normal(points).try_normalize())
        .collect();
    for x in -1..=1 {
        for y in -1..=1 {
            for z in 0..=1 {
                let direction = DVec3::new(f64::from(x), f64::from(y), f64::from(z));
                candidates.extend(direction.try_normalize());
            }
        }
    }
    let clearance = |axis: DVec3| {
        loops
            .iter()
            .flatten()
            .map(|point| {
                axis.cross((*point - center).normalize_or(DVec3::X))
                    .length()
            })
            .fold(1.0, f64::min)
    };
    // Poles in the middle of a small patch would only make it dense.
    let middle: DVec3 = loops
        .iter()
        .flatten()
        .map(|point| (*point - center).normalize_or_zero())
        .sum::<DVec3>()
        .normalize_or_zero();
    let small = loops
        .iter()
        .flatten()
        .all(|point| (*point - center).normalize_or_zero().dot(middle) > 0.5);
    if small && middle != DVec3::ZERO {
        let z = perpendicular(middle, DVec3::ZERO);
        return [middle, z.cross(middle), z];
    }
    // The first candidates are preferred: loops then become circles of latitude.
    let mut best = DVec3::Z;
    let mut best_clearance = -1.0;
    for axis in candidates {
        let value = clearance(axis);
        if value > best_clearance + 1.0e-6 && best_clearance < 0.3 {
            best = axis;
            best_clearance = value;
        }
    }
    let x = perpendicular(best, DVec3::ZERO);
    [x, best.cross(x), best]
}

pub(super) fn newell_normal(points: &[DVec3]) -> DVec3 {
    let origin = points.first().copied().unwrap_or(DVec3::ZERO);
    points
        .windows(2)
        .map(|pair| (pair[0] - origin).cross(pair[1] - origin))
        .sum()
}

/// Average surface speed along both parameters, used to make triangles well
/// shaped in 3D rather than in parameter space.
pub(super) fn parameter_scale(points: &[LoopPoint], eval: trim::Evaluator<'_>) -> DVec2 {
    let (min, max) = points.iter().fold(
        (DVec2::INFINITY, DVec2::NEG_INFINITY),
        |(min, max), point| (min.min(point.uv), max.max(point.uv)),
    );
    let size = (max - min).max(DVec2::splat(1.0e-12));
    let mut speed = DVec2::ZERO;
    for i in 0..5 {
        for j in 0..5 {
            let uv = min + size * (DVec2::new(f64::from(i), f64::from(j)) + 0.5) / 5.0;
            let step = size * 0.01;
            if let (Some(p), Some(pu), Some(pv)) = (
                eval(uv),
                eval(uv + DVec2::new(step.x, 0.0)),
                eval(uv + DVec2::new(0.0, step.y)),
            ) {
                speed += DVec2::new(p.distance(pu) / step.x, p.distance(pv) / step.y);
            }
        }
    }
    let speed = speed / 25.0;
    let largest = speed.max_element();
    if largest > 0.0 {
        speed.max(DVec2::splat(largest * 1.0e-6))
    } else {
        DVec2::ONE
    }
}

/// Points strictly between `a` and `b` along a straight parameter line.
fn subdivide_line(
    a: LoopPoint,
    b: LoopPoint,
    size: f64,
    eval: trim::Evaluator<'_>,
    depth: usize,
    output: &mut Vec<LoopPoint>,
) {
    if depth >= 10 || !trim::needs_split(a, b, size, 0.0, eval) {
        return;
    }
    let uv = (a.uv + b.uv) * 0.5;
    let Some(pos) = eval(uv) else {
        return;
    };
    let middle = LoopPoint { uv, pos };
    subdivide_line(a, middle, size, eval, depth + 1, output);
    output.push(middle);
    subdivide_line(middle, b, size, eval, depth + 1, output);
}

/// Combines boundary loops into simply connected regions with holes. Loops
/// that run around a periodic direction are joined along a seam.
fn build_regions(
    loops: Vec<ParameterLoop>,
    periods: [Option<f64>; 2],
    limits: [Option<f64>; 2],
    eval: trim::Evaluator<'_>,
) -> Option<Vec<Region>> {
    let (mut around, local): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| l.winding[0] != 0);
    if around.iter().any(|l| l.winding[0].abs() != 1) {
        return None;
    }
    let has_outer = local.iter().any(|l| trim::signed_area(&l.points) > 0.0);

    if around.is_empty() {
        let closed = periods[0].is_some()
            && (periods[1].is_some() || (limits[0].is_some() && limits[1].is_some()));
        if closed && !has_outer {
            // The whole surface, possibly with holes.
            let (low, high) = match (periods[1], limits) {
                (Some(period), _) => {
                    let start = local.first().map_or(0.0, |l| {
                        l.points
                            .iter()
                            .map(|point| point.uv.y)
                            .fold(f64::NEG_INFINITY, f64::max)
                    });
                    (start, start + period)
                }
                (None, [Some(low), Some(high)]) => (low, high),
                _ => return None,
            };
            let period = periods[0]?;
            around.push(circle(period, low, 1, eval)?);
            around.push(circle(period, high, -1, eval)?);
        } else {
            return Some(plain_regions(local, periods));
        }
    }

    let period = periods[0]?;
    let mean = |l: &ParameterLoop| l.mean_v();
    around.sort_by(|a, b| mean(a).total_cmp(&mean(b)));
    if around.len() == 2 && around[0].winding == around[1].winding {
        // Inconsistent orientation: the band between the loops is meant.
        for (parameter_loop, turns) in around.iter_mut().zip([1, -1]) {
            if parameter_loop.winding[0] != turns {
                parameter_loop.points.reverse();
                parameter_loop.winding[0] = turns;
            }
        }
    }
    let (lower, mut upper): (Vec<_>, Vec<_>) = around.into_iter().partition(|l| l.winding[0] > 0);

    let mut bands = Vec::new();
    for bottom in lower {
        let base = mean(&bottom);
        let height = |l: &ParameterLoop| match periods[1] {
            Some(period) => {
                let distance = (mean(l) - base).rem_euclid(period);
                if distance < period * 1.0e-9 {
                    period
                } else {
                    distance
                }
            }
            None => mean(l) - base,
        };
        let partner = (0..upper.len())
            .filter(|&index| height(&upper[index]) > 0.0)
            .min_by(|&a, &b| height(&upper[a]).total_cmp(&height(&upper[b])));
        let top = match partner {
            Some(index) => {
                let distance = height(&upper[index]);
                let mut top = upper.remove(index);
                let offset = base + distance - mean(&top);
                top.points = top.shifted(DVec2::new(0.0, offset));
                top
            }
            None => mirrored(&bottom, limits[1]?, eval)?,
        };
        bands.push((bottom, top));
    }
    for top in upper {
        bands.push((mirrored(&top, limits[0]?, eval)?, top));
    }

    let mut regions: Vec<Region> = bands
        .into_iter()
        .map(|(bottom, top)| join_band(&bottom, &top, &local, period, eval))
        .collect();
    for hole in &local {
        place_hole(hole, &mut regions, periods);
    }
    Some(regions)
}

/// A loop once around the surface at constant `v`.
fn circle(period: f64, v: f64, direction: i32, eval: trim::Evaluator<'_>) -> Option<ParameterLoop> {
    let steps = 48;
    let points = (0..steps)
        .map(|step| {
            let step = if direction > 0 { step } else { steps - step };
            // Evaluated inside one period so that both ends coincide exactly.
            let u = period * f64::from(step) / f64::from(steps);
            let pos = eval(DVec2::new(if step == steps { 0.0 } else { u }, v))?;
            Some(LoopPoint {
                uv: DVec2::new(u, v),
                pos,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    Some(ParameterLoop {
        points,
        winding: [direction, 0],
    })
}

/// The counterpart of a loop at the pole or end of the surface.
fn mirrored(source: &ParameterLoop, v: f64, eval: trim::Evaluator<'_>) -> Option<ParameterLoop> {
    let points = source
        .points
        .iter()
        .rev()
        .map(|point| {
            let uv = DVec2::new(point.uv.x, v);
            Some(LoopPoint { uv, pos: eval(uv)? })
        })
        .collect::<Option<Vec<_>>>()?;
    Some(ParameterLoop {
        points,
        winding: [-source.winding[0], 0],
    })
}

/// Cuts the band between two loops open along a seam that avoids all holes.
fn join_band(
    bottom: &ParameterLoop,
    top: &ParameterLoop,
    holes: &[ParameterLoop],
    period: f64,
    eval: trim::Evaluator<'_>,
) -> Region {
    let hits_hole = |u: f64| {
        holes.iter().any(|hole| {
            let (min, max) = hole
                .points
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(min, max), point| {
                    (min.min(point.uv.x), max.max(point.uv.x))
                });
            (u - min).rem_euclid(period) <= max - min
        })
    };
    let start = (0..bottom.points.len())
        .find(|&index| !hits_hole(bottom.points[index].uv.x))
        .unwrap_or(0);
    let origin = bottom.points[start].uv.x;
    let shifted = |point: LoopPoint, offset: f64| LoopPoint {
        uv: point.uv + DVec2::new(offset, 0.0),
        pos: point.pos,
    };
    let distance = |point: &LoopPoint| {
        let delta = point.uv.x - origin;
        (delta - (delta / period).round() * period).abs()
    };
    let top_start = (0..top.points.len())
        .min_by(|&a, &b| distance(&top.points[a]).total_cmp(&distance(&top.points[b])))
        .unwrap_or(0);

    let mut outer = Vec::with_capacity(bottom.points.len() + top.points.len() + 2);
    let count = bottom.points.len();
    for step in 0..=count {
        let turn = if start + step >= count { period } else { 0.0 };
        outer.push(shifted(bottom.points[(start + step) % count], turn));
    }
    let corner = top.points[top_start];
    let left_top = shifted(corner, ((origin - corner.uv.x) / period).round() * period);
    let left_bottom = outer[0];
    let size = left_top.pos.distance(left_bottom.pos);
    let mut seam = Vec::new();
    subdivide_line(left_bottom, left_top, size, eval, 0, &mut seam);

    outer.extend(seam.iter().map(|point| shifted(*point, period)));
    let count = top.points.len();
    let base = left_top.uv.x + period - corner.uv.x;
    for step in 0..=count {
        let turn = if top_start + step >= count {
            -period
        } else {
            0.0
        };
        outer.push(shifted(top.points[(top_start + step) % count], base + turn));
    }
    outer.extend(seam.into_iter().rev());
    Region {
        outer,
        holes: Vec::new(),
    }
}

fn plain_regions(loops: Vec<ParameterLoop>, periods: [Option<f64>; 2]) -> Vec<Region> {
    let area = |l: &ParameterLoop| trim::signed_area(&l.points);
    let (mut outers, mut holes): (Vec<_>, Vec<_>) = loops.into_iter().partition(|l| area(l) > 0.0);
    if outers.is_empty() && !holes.is_empty() {
        // Inconsistent orientation: the largest loop is the outline.
        holes.sort_by(|a, b| area(b).total_cmp(&area(a)));
        if let Some(mut outer) = holes.pop() {
            outer.points.reverse();
            outers.push(outer);
        }
    }
    let mut regions: Vec<Region> = outers
        .into_iter()
        .map(|outer| Region {
            outer: outer.points,
            holes: Vec::new(),
        })
        .collect();
    for hole in &holes {
        place_hole(hole, &mut regions, periods);
    }
    regions
}

/// Adds a hole to the region that contains it, trying periodic images.
fn place_hole(hole: &ParameterLoop, regions: &mut [Region], periods: [Option<f64>; 2]) {
    let images = |period: Option<f64>| match period {
        Some(period) => vec![0.0, -period, period, -2.0 * period, 2.0 * period],
        None => vec![0.0],
    };
    for region in regions {
        for u in images(periods[0]) {
            for v in images(periods[1]) {
                let offset = DVec2::new(u, v);
                let inside = hole
                    .points
                    .iter()
                    .filter(|point| trim::contains(&region.outer, point.uv + offset))
                    .count();
                if inside * 2 > hole.points.len() {
                    region.holes.push(hole.shifted(offset));
                    return;
                }
            }
        }
    }
}

/// Spans the loops with a flat triangulation in their best-fit plane.
pub(super) fn fill_boundary(loops: &[Vec<DVec3>]) -> Vec<Triangle> {
    let Some(outer) = loops.iter().max_by(|a, b| {
        newell_normal(a)
            .length_squared()
            .total_cmp(&newell_normal(b).length_squared())
    }) else {
        return Vec::new();
    };
    let Some(normal) = newell_normal(outer).try_normalize() else {
        return Vec::new();
    };
    let u = perpendicular(normal, DVec3::ZERO);
    let plane = Surface {
        kind: SurfaceKind::Plane {
            origin: outer[0],
            u,
            v: normal.cross(u),
        },
        inward: false,
    };
    plane.tessellate(loops, false).unwrap_or_default()
}

/// Everything that is needed to tessellate one face.
pub(super) struct FaceJob {
    pub surface: Option<Surface>,
    pub loops: Vec<Vec<(usize, Vec<DVec3>)>>,
    pub reversed: bool,
    /// Whether the shell uses the finished face with its other side.
    pub turned: bool,
}

impl FaceJob {
    fn run(&self) -> Vec<Triangle> {
        let mut triangles = tessellate_face(self.surface.as_ref(), &self.loops, self.reversed);
        if self.turned {
            triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        triangles
    }
}

/// Tessellates many faces on all processor cores, keeping their order.
pub(super) fn tessellate_faces(jobs: &[FaceJob]) -> Vec<Triangle> {
    run_parallel(jobs, FaceJob::run)
}

pub(super) fn run_parallel<T: Sync>(
    jobs: &[T],
    run: impl Fn(&T) -> Vec<Triangle> + Sync,
) -> Vec<Triangle> {
    const MIN_PARALLEL_FACES: usize = 64;
    if jobs.len() < MIN_PARALLEL_FACES {
        return jobs.iter().flat_map(run).collect();
    }
    map_parallel(jobs, run).into_iter().flatten().collect()
}

/// Runs jobs on all processor cores, and returns the results in their order.
pub(super) fn map_parallel<T: Sync, R: Send>(jobs: &[T], run: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(1, |count| count.get().min(16));
    if threads == 1 || jobs.len() < 2 {
        return jobs.iter().map(run).collect();
    }
    // Costs differ a lot between jobs, so threads take one at a time.
    let next = std::sync::atomic::AtomicUsize::new(0);
    let work = || {
        let mut done = Vec::new();
        loop {
            let index = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            let Some(job) = jobs.get(index) else {
                return done;
            };
            done.push((index, run(job)));
        }
    };
    let mut results: Vec<(usize, R)> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads.min(jobs.len()))
            .map(|_| scope.spawn(work))
            .collect();
        workers
            .into_iter()
            .flat_map(|worker| match worker.join() {
                Ok(done) => done,
                Err(panic) => std::panic::resume_unwind(panic),
            })
            .collect()
    });
    results.sort_unstable_by_key(|(index, _)| *index);
    results.into_iter().map(|(_, result)| result).collect()
}

/// Tessellates a face from the oriented edge polylines of its loops, given
/// with a number that identifies the edge.
pub(super) fn tessellate_face(
    surface: Option<&Surface>,
    loops: &[Vec<(usize, Vec<DVec3>)>],
    reversed: bool,
) -> Vec<Triangle> {
    let joined: Vec<Vec<DVec3>> = loops.iter().map(|edges| join_edges(edges)).collect();
    let usable = |loops: Vec<Vec<DVec3>>| -> Vec<Vec<DVec3>> {
        loops.into_iter().filter(|l| l.len() > 1).collect()
    };
    if let Some(surface) = surface {
        let flip = surface.inward != reversed;
        // Splines whose ends do not meet need their seams as a boundary.
        let seams_removable = match &surface.kind {
            SurfaceKind::Nurbs(spline) => spline.closed[0] || spline.closed[1],
            _ => true,
        };
        if seams_removable {
            let split: Vec<Vec<DVec3>> = loops
                .iter()
                .flat_map(|edges| split_seams(edges))
                .map(|edges| join_edges(&edges))
                .collect();
            // Loops around an apex or pole collapse to a single point.
            let split = usable(split);
            if let Some(triangles) = surface.tessellate_oriented(&split, flip) {
                return triangles;
            }
        }
        if let Some(triangles) = surface.tessellate_oriented(&usable(joined.clone()), flip) {
            return triangles;
        }
    }
    fill_boundary(&usable(joined))
}

fn join_edges(edges: &[(usize, Vec<DVec3>)]) -> Vec<DVec3> {
    let all = || edges.iter().flat_map(|(_, points)| points);
    let size = all().fold(0.0, |size: f64, p| size.max(p.abs().max_element()));
    // Edges may end in the same vertex with different rounding. Two corners
    // there would lead to triangles without a width.
    let same = |a: &DVec3, b: &DVec3| a.distance(*b) <= size * 1.0e-10;
    let mut points: Vec<DVec3> = Vec::new();
    for point in all() {
        if !points.last().is_some_and(|last| same(last, point)) {
            points.push(*point);
        }
    }
    while points.len() > 1 && same(&points[0], &points[points.len() - 1]) {
        points.pop();
    }
    points
}

/// Removes edges that a loop follows in both directions. Without the seam the
/// loop falls apart into the loops on both of its sides.
fn split_seams(edges: &[(usize, Vec<DVec3>)]) -> Vec<Vec<(usize, Vec<DVec3>)>> {
    let mut pending = vec![edges.to_vec()];
    let mut result = Vec::new();
    while let Some(edges) = pending.pop() {
        let mut first = std::collections::HashMap::new();
        let seam = edges.iter().enumerate().find_map(|(index, (id, points))| {
            let previous = *first.entry(*id).or_insert(index);
            let opposite = previous != index
                && points.len() > 1
                && edges[previous].1.first() == points.last()
                && edges[previous].1.iter().eq(points.iter().rev());
            opposite.then_some((previous, index))
        });
        match seam {
            Some((a, b)) => {
                pending.push(edges[a + 1..b].to_vec());
                pending.push([&edges[b + 1..], &edges[..a]].concat());
            }
            None if edges.is_empty() => {}
            None => result.push(edges),
        }
    }
    result
}

// ---------------------------------------------------------------------------
// Derived surfaces
// ---------------------------------------------------------------------------

/// The curve that a swept surface moves through space.
pub(super) enum Profile {
    Line { origin: DVec3, direction: DVec3 },
    Curve(Curve),
}

impl Profile {
    /// A point on the profile and its direction there.
    fn frame(&self) -> Option<(DVec3, DVec3)> {
        match self {
            Self::Line { origin, direction } => Some((*origin, *direction)),
            Self::Curve(curve) => {
                let (low, high) = match &curve.kind {
                    CurveKind::Nurbs(spline) => curve.oriented(spline.domain()),
                    _ => (0.0, TAU),
                };
                let t = low + (high - low) * 0.3;
                let step = (high - low) * 1.0e-5;
                let point = curve.eval(t)?;
                Some((point, (curve.eval(t + step)? - point) / step))
            }
        }
    }

    /// Converts the profile to a B-spline. Lines are limited to `reach` on
    /// both sides of their origin.
    fn spline(&self, reach: f64) -> Option<SplineCurve> {
        match self {
            Self::Line { origin, direction } => {
                let direction = direction.try_normalize()? * reach;
                SplineCurve::new(
                    1,
                    vec![-reach, -reach, reach, reach],
                    vec![
                        (*origin - direction).extend(1.0),
                        (*origin + direction).extend(1.0),
                    ],
                )
            }
            Self::Curve(curve) => {
                let mut spline = match &curve.kind {
                    CurveKind::Nurbs(spline) => spline.clone(),
                    CurveKind::Ellipse {
                        center,
                        major,
                        minor,
                    } => SplineCurve::new(
                        2,
                        CIRCLE_KNOTS.map(|knot| knot * TAU).to_vec(),
                        (0..9)
                            .map(|index| {
                                let (x, y, weight) = circle_pole(index);
                                (*center * weight + *major * x + *minor * y).extend(weight)
                            })
                            .collect(),
                    )?,
                    _ => return None,
                };
                if curve.reversed {
                    spline.poles.reverse();
                    spline.knots.reverse();
                    spline.knots.iter_mut().for_each(|knot| *knot = -*knot);
                }
                Some(spline)
            }
        }
    }
}

const CIRCLE_KNOTS: [f64; 12] = [
    0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
];

/// Homogeneous poles of the unit circle as a quadratic B-spline.
fn circle_pole(index: usize) -> (f64, f64, f64) {
    let (sin, cos) = (index as f64 * TAU / 8.0).sin_cos();
    if index.is_multiple_of(2) {
        (cos.round(), sin.round(), 1.0)
    } else {
        // Corner poles lie at a distance of √2 and have the weight √½.
        (
            cos.signum() * std::f64::consts::FRAC_1_SQRT_2,
            sin.signum() * std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        )
    }
}

impl Surface {
    /// Triangulates like [`Self::tessellate`], but corrects the orientation
    /// where the boundary shows that it is wrong.
    fn tessellate_oriented(&self, loops: &[Vec<DVec3>], flip: bool) -> Option<Vec<Triangle>> {
        let natural = match (&self.kind, self.periods()) {
            (_, [None, None]) => self.natural_flip(loops),
            (SurfaceKind::Cone { .. }, [Some(_), None]) => self.band_flip(loops),
            (SurfaceKind::Nurbs(spline), [Some(_), None]) => self
                .band_flip(loops)
                .or_else(|| self.outline_flip(loops, !spline.has_pole(0))),
            (SurfaceKind::Nurbs(spline), [None, Some(_)]) => {
                self.outline_flip(loops, !spline.has_pole(1))
            }
            _ => None,
        };
        if let Some(natural) = natural {
            return self.tessellate(loops, natural);
        }
        self.tessellate(loops, flip)
            .or_else(|| self.tessellate(loops, !flip))
    }

    /// On open surfaces the largest loop has to run counter-clockwise.
    fn natural_flip(&self, loops: &[Vec<DVec3>]) -> Option<bool> {
        let area = loops
            .iter()
            .filter_map(|points| Some(trim::signed_area(&self.unwrap_loop(points)?.points)))
            .max_by(|a, b| a.abs().total_cmp(&b.abs()))?;
        (area != 0.0).then_some(area < 0.0)
    }

    /// A closed band with open ends needs an outline: the opposite orientation
    /// would describe a face that reaches beyond the ends.
    fn outline_flip(&self, loops: &[Vec<DVec3>], open_ends: bool) -> Option<bool> {
        let local = |points: &Vec<DVec3>| {
            self.unwrap_loop(points)
                .is_some_and(|parameter_loop| parameter_loop.winding == [0, 0])
        };
        if !open_ends || !loops.iter().all(local) {
            return None;
        }
        self.natural_flip(loops)
    }

    /// Between two loops around the surface lies one band. The opposite
    /// orientation would describe two separate caps, which is not a face.
    fn band_flip(&self, loops: &[Vec<DVec3>]) -> Option<bool> {
        let around: Vec<ParameterLoop> = loops
            .iter()
            .filter_map(|points| self.unwrap_loop(points))
            .filter(|parameter_loop| parameter_loop.winding[0] != 0)
            .collect();
        let [a, b] = around.as_slice() else {
            return None;
        };
        let lower = if a.mean_v() < b.mean_v() { a } else { b };
        (a.winding[0] == -b.winding[0]).then_some(lower.winding[0] < 0)
    }

    pub fn natural_normal(&self, uv: DVec2) -> Option<DVec3> {
        let step = match &self.kind {
            SurfaceKind::Nurbs(spline) => (spline.high - spline.low) * 1.0e-4,
            _ => DVec2::splat(1.0e-4),
        };
        let du = DVec2::new(step.x, 0.0);
        let dv = DVec2::new(0.0, step.y);
        let along_u = self.eval(uv + du)? - self.eval(uv - du)?;
        let along_v = self.eval(uv + dv)? - self.eval(uv - dv)?;
        along_u.cross(along_v).try_normalize()
    }

    /// Sets the orientation from a known normal at a point.
    fn facing(mut self, point: DVec3, normal: DVec3) -> Option<Self> {
        let (uv, _) = self.project(point, None)?;
        self.inward = self.natural_normal(uv)?.dot(normal) < 0.0;
        Some(self)
    }

    /// Moves a profile along a direction. The size follows from the points
    /// that the surface has to contain.
    pub fn extruded(profile: &Profile, direction: DVec3, loops: &[Vec<DVec3>]) -> Option<Self> {
        let direction = direction.try_normalize()?;
        let (point, tangent) = profile.frame()?;
        let normal = tangent.cross(direction);
        let kind = match profile {
            Profile::Line {
                origin,
                direction: u,
            } => {
                let normal = u.cross(direction).try_normalize()?;
                let u = u.try_normalize()?;
                SurfaceKind::Plane {
                    origin: *origin,
                    u,
                    v: normal.cross(u),
                }
            }
            Profile::Curve(Curve {
                kind:
                    CurveKind::Ellipse {
                        center,
                        major,
                        minor,
                    },
                ..
            }) if major.dot(direction).abs() + minor.dot(direction).abs()
                <= major.length() * 1.0e-9 =>
            {
                SurfaceKind::Cone {
                    center: *center,
                    axis: direction,
                    x: major.try_normalize()?,
                    y: *minor / major.length(),
                    radius: major.length(),
                    slope: 0.0,
                }
            }
            Profile::Curve(_) => {
                let spline = profile.spline(1.0)?;
                let range = |values: &mut dyn Iterator<Item = f64>| {
                    values.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), value| {
                        (low.min(value), high.max(value))
                    })
                };
                let along = |point: DVec3| point.dot(direction);
                let target = range(&mut loops.iter().flatten().map(|point| along(*point)));
                let own = range(&mut spline.poles.iter().map(|p| along(project_weight(*p))));
                let (low, high) = (target.0 - own.1, target.1 - own.0);
                let margin = (high - low).abs() * 0.01;
                let (low, high) = (low - margin, high + margin);
                let row = |offset: f64| -> Vec<DVec4> {
                    spline
                        .poles
                        .iter()
                        .map(|pole| *pole + (direction * offset * pole.w).extend(0.0))
                        .collect()
                };
                let knots = vec![low, low, high, high];
                if !valid_knots(1, &knots, 2) {
                    return None;
                }
                SurfaceKind::Nurbs(SplineSurface::new(
                    [spline.degree, 1],
                    [spline.knots.clone(), knots],
                    vec![row(low), row(high)],
                ))
            }
        };
        let surface = Self {
            kind,
            inward: false,
        };
        match surface.kind {
            SurfaceKind::Nurbs(_) => Some(surface),
            _ => surface.facing(point, normal),
        }
    }

    /// Rotates a profile around an axis.
    pub fn revolved(
        profile: &Profile,
        base: DVec3,
        axis: DVec3,
        loops: &[Vec<DVec3>],
    ) -> Option<Self> {
        let axis = axis.try_normalize()?;
        let on_axis = |point: DVec3| base + axis * (point - base).dot(axis);
        let (mut point, tangent) = profile.frame()?;
        let reach = loops
            .iter()
            .flatten()
            .map(|p| p.distance(point))
            .fold(0.0, f64::max)
            * 2.0;
        if point.distance(on_axis(point)) <= 1.0e-9 * (1.0 + reach) {
            if let Profile::Line { direction, .. } = profile {
                point += direction.try_normalize()? * reach.max(1.0);
            }
        }
        let radial = point - on_axis(point);
        let normal = axis.cross(radial).cross(tangent);
        let coplanar = |direction: DVec3| {
            axis.cross(radial).dot(direction).abs() <= radial.length() * direction.length() * 1.0e-7
        };
        let x = perpendicular(axis, radial);
        let y = axis.cross(x);
        let kind = match profile {
            Profile::Line { direction, .. } if coplanar(*direction) => {
                let direction = direction.try_normalize()?;
                let height = direction.dot(axis);
                if height.abs() < 1.0e-9 {
                    SurfaceKind::Plane {
                        origin: on_axis(point),
                        u: x,
                        v: y,
                    }
                } else {
                    SurfaceKind::Cone {
                        center: on_axis(point),
                        axis,
                        x,
                        y,
                        radius: radial.length(),
                        slope: direction.dot(x) / height,
                    }
                }
            }
            Profile::Curve(Curve {
                kind:
                    CurveKind::Ellipse {
                        center,
                        major,
                        minor,
                    },
                ..
            }) if (major.length() - minor.length()).abs() <= major.length() * 1.0e-9
                && axis.dot(major.cross(*minor)).abs() <= major.length_squared() * 1.0e-9
                && (*center - on_axis(*center)).dot(major.cross(*minor)).abs()
                    <= major.length().powi(3) * 1.0e-7
                && {
                    let distance = center.distance(on_axis(*center));
                    distance > major.length() || distance <= major.length() * 1.0e-9
                } =>
            {
                let distance = center.distance(on_axis(*center));
                if distance > major.length() {
                    SurfaceKind::Torus {
                        center: on_axis(*center),
                        axes: [x, y, axis],
                        major: distance,
                        minor: major.length(),
                    }
                } else {
                    SurfaceKind::Sphere {
                        center: *center,
                        radius: major.length(),
                        axes: [x, y, axis],
                    }
                }
            }
            _ => {
                let spline = profile.spline(reach.max(1.0e-6))?;
                let rows = spline
                    .poles
                    .iter()
                    .map(|pole| {
                        let point = project_weight(*pole);
                        let center = on_axis(point);
                        let x = point - center;
                        let y = axis.cross(x);
                        (0..9)
                            .map(|index| {
                                let (cos, sin, weight) = circle_pole(index);
                                (center * weight + x * cos + y * sin).extend(weight) * pole.w
                            })
                            .collect()
                    })
                    .collect();
                SurfaceKind::Nurbs(SplineSurface::new(
                    [2, spline.degree],
                    [
                        CIRCLE_KNOTS.map(|knot| knot * TAU).to_vec(),
                        spline.knots.clone(),
                    ],
                    rows,
                ))
            }
        };
        let surface = Self {
            kind,
            inward: false,
        };
        match surface.kind {
            SurfaceKind::Nurbs(_) => Some(surface),
            _ => surface.facing(point, normal),
        }
    }

    /// The parallel surface at a distance along the oriented normal.
    pub fn offset(self, distance: f64) -> Option<Self> {
        let inward = self.inward;
        let distance = if inward { -distance } else { distance };
        let kind = match self.kind {
            SurfaceKind::Plane { origin, u, v } => SurfaceKind::Plane {
                origin: origin + u.cross(v) * distance,
                u,
                v,
            },
            SurfaceKind::Cone {
                center,
                axis,
                x,
                y,
                radius,
                slope,
            } if (y.length() - 1.0).abs() < 1.0e-9 => SurfaceKind::Cone {
                center,
                axis,
                x,
                y,
                radius: radius + distance * (1.0 + slope * slope).sqrt(),
                slope,
            },
            SurfaceKind::Sphere {
                center,
                radius,
                axes,
            } => SurfaceKind::Sphere {
                center,
                radius: radius + distance,
                axes,
            },
            SurfaceKind::Torus {
                center,
                axes,
                major,
                minor,
            } => SurfaceKind::Torus {
                center,
                axes,
                major,
                minor: minor + distance,
            },
            SurfaceKind::Nurbs(ref spline) => {
                let size = spline.high - spline.low;
                // Both sides of a seam have to be the same points.
                let wrapped = |index: usize, closed: bool| {
                    if closed {
                        index % GRID_STEPS
                    } else {
                        index
                    }
                };
                // Normals vanish in the corners of some patches.
                let margin = |closed: bool| if closed { 0.0 } else { 1.0e-3 };
                let margin = DVec2::new(margin(spline.closed[0]), margin(spline.closed[1]));
                let points = (0..=GRID_STEPS)
                    .map(|j| {
                        (0..=GRID_STEPS)
                            .map(|i| {
                                let (i, j) =
                                    (wrapped(i, spline.closed[0]), wrapped(j, spline.closed[1]));
                                let t = DVec2::new(i as f64, j as f64) / GRID_STEPS as f64;
                                let inside = t.clamp(margin, DVec2::ONE - margin);
                                let normal = self.natural_normal(spline.low + size * inside)?;
                                let point = spline.eval_clamped(spline.low + size * t)?;
                                Some(point + normal * distance)
                            })
                            .collect::<Option<Vec<_>>>()
                    })
                    .collect::<Option<Vec<_>>>()?;
                SurfaceKind::Nurbs(grid_surface(&points, spline.low, spline.high)?)
            }
            _ => return None,
        };
        Some(Self { kind, inward })
    }

    /// The surface of a ball rolling along `spine` while it touches both
    /// supports. Approximated by a fine grid.
    pub fn blend(spine: &[DVec3], radius: f64, supports: [&Surface; 2]) -> Option<Self> {
        const ARC_STEPS: usize = 12;
        // The patch is larger than the face, so that boundary points next to
        // its border keep distinct parameters.
        const EXTRA_STEPS: usize = 2;
        const ROWS: usize = ARC_STEPS + 2 * EXTRA_STEPS;
        let columns: Vec<Vec<DVec3>> = ball_centers(spine, radius, supports)
            .into_iter()
            .filter_map(|center| {
                let [a, b] = supports.map(|surface| surface.closest(center));
                let (a, b) = (a? - center, b? - center);
                let angle = angle_between(a, b);
                // Undefined where the supports touch each other.
                let axis = a.cross(b).try_normalize()?;
                Some(
                    (0..=ROWS)
                        .map(|step| {
                            let step = step as f64 - EXTRA_STEPS as f64;
                            let (sin, cos) = (angle * step / ARC_STEPS as f64).sin_cos();
                            let direction = a * cos + axis.cross(a) * sin;
                            center + direction.normalize_or_zero() * radius
                        })
                        .collect(),
                )
            })
            .collect();
        let high = DVec2::new(columns.len().checked_sub(1)? as f64, ROWS as f64);
        let points: Vec<Vec<DVec3>> = (0..=ROWS)
            .map(|row| columns.iter().map(|column| column[row]).collect())
            .collect();
        Some(Self {
            kind: SurfaceKind::Nurbs(grid_surface(&points, DVec2::ZERO, high)?),
            inward: false,
        })
    }

    fn closest(&self, point: DVec3) -> Option<DVec3> {
        match &self.kind {
            SurfaceKind::Nurbs(spline) => {
                let (seed, _) = spline.seeds.iter().min_by(|a, b| {
                    a.1.distance_squared(point)
                        .total_cmp(&b.1.distance_squared(point))
                })?;
                let (_, uv) = spline.descend(point, *seed)?;
                spline.eval_clamped(uv)
            }
            SurfaceKind::Cone { .. } => {
                // The projection keeps the height; the closest point does not.
                let (uv, _) = self.project(point, None)?;
                let foot = self.eval(uv)?;
                let along = (self.eval(uv + DVec2::Y)? - foot).try_normalize()?;
                Some(foot + along * (point - foot).dot(along))
            }
            _ => {
                let (uv, _) = self.project(point, None)?;
                self.eval(uv)
            }
        }
    }

    /// Converts surface parameters to a point.
    pub fn at(&self, uv: DVec2) -> Option<DVec3> {
        self.eval(uv)
    }

    /// Whether all points lie on the surface.
    pub fn contains(&self, points: &[DVec3]) -> bool {
        points.iter().step_by(points.len() / 16 + 1).all(|&point| {
            self.project(point, None)
                .and_then(|(uv, _)| self.eval(uv))
                .is_some_and(|foot| foot.distance(point) <= 1.0e-3 * self.extent())
        })
    }

    fn extent(&self) -> f64 {
        match &self.kind {
            SurfaceKind::Nurbs(spline) => spline.size,
            _ => 1.0,
        }
    }
}

const GRID_STEPS: usize = 48;

/// The centers of a ball that rolls along both supports. The stored spine has
/// few points, so exact ones are computed in between and beyond its ends.
fn ball_centers(spine: &[DVec3], radius: f64, supports: [&Surface; 2]) -> Vec<DVec3> {
    let mut spine = spine.to_vec();
    spine.dedup();
    if spine.len() < 2 {
        return spine;
    }
    if spine.first() != spine.last() {
        let last = spine.len() - 1;
        let beyond = |end: DVec3, next: DVec3| end + (end - next).normalize() * radius * 0.2;
        let ends = [
            beyond(spine[0], spine[1]),
            beyond(spine[last], spine[last - 1]),
        ];
        spine.insert(0, ends[0]);
        spine.push(ends[1]);
    }
    let bend = |index: usize| {
        let around = index
            .checked_sub(1)
            .and_then(|start| spine.get(start..start + 3));
        around.map_or(0.0, |p| angle_between(p[1] - p[0], p[2] - p[1]))
    };
    let mut centers = Vec::new();
    for index in 1..spine.len() {
        let (start, end) = (spine[index - 1], spine[index]);
        let steps = (bend(index - 1).max(bend(index)) / ANGULAR_STEP).ceil();
        let steps = steps.clamp(1.0, 32.0) as usize;
        centers.extend((0..steps).map(|step| start.lerp(end, step as f64 / steps as f64)));
    }
    centers.extend(spine.last());
    for center in &mut centers {
        if let Some(exact) = roll_ball(*center, radius, supports) {
            *center = exact;
        }
    }
    centers
}

/// Moves a center until it has the distance `radius` from both supports.
fn roll_ball(start: DVec3, radius: f64, supports: [&Surface; 2]) -> Option<DVec3> {
    let mut center = start;
    for _ in 0..12 {
        let [a, b] = supports.map(|surface| surface.closest(center));
        let (a, b) = (center - a?, center - b?);
        let errors = [radius - a.length(), radius - b.length()];
        let (a, b) = (a.try_normalize()?, b.try_normalize()?);
        // The shortest step that corrects both distances.
        let cos = a.dot(b);
        let determinant = 1.0 - cos * cos;
        if determinant < 1.0e-9 {
            return None;
        }
        center +=
            (a * (errors[0] - errors[1] * cos) + b * (errors[1] - errors[0] * cos)) / determinant;
        if errors[0].abs().max(errors[1].abs()) < radius * 1.0e-9 {
            break;
        }
    }
    (center.distance(start) < radius).then_some(center)
}

/// A surface through a grid of points, given as rows along `u`.
fn grid_surface(points: &[Vec<DVec3>], low: DVec2, high: DVec2) -> Option<SplineSurface> {
    let knots = |count: usize, low: f64, high: f64| -> Vec<f64> {
        let last = count - 1;
        let at = |index: usize| low + (high - low) * index as f64 / last as f64;
        std::iter::once(low)
            .chain((0..count).map(at))
            .chain([high])
            .collect()
    };
    let (columns, rows) = (points.first()?.len(), points.len());
    if columns < 2 || rows < 2 {
        return None;
    }
    let knots = [knots(columns, low.x, high.x), knots(rows, low.y, high.y)];
    if !valid_knots(1, &knots[0], columns) || !valid_knots(1, &knots[1], rows) {
        return None;
    }
    let rows = points
        .iter()
        .map(|row| row.iter().map(|point| point.extend(1.0)).collect())
        .collect();
    Some(SplineSurface::new([1, 1], knots, rows))
}

/// Converts triangles to a welded mesh in millimetres.
pub(super) fn weld(triangles: &[Triangle], scale: f64) -> Result<RawMesh, String> {
    let mut welder = MeshWelder::new();
    for triangle in triangles {
        welder.add_triangle(triangle.map(|point| (point * scale).as_vec3()))?;
    }
    Ok(welder.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_points_on_the_side_of_a_thread() {
        // Three turns with a radius of 5 and a pitch of 1.5.
        let helix = Helix {
            range: (0.0, 3.0 * TAU),
            center: DVec3::new(1.0, 2.0, 3.0),
            a: DVec3::X * 5.0,
            b: DVec3::Y * 5.0,
            pitch: DVec3::Z * 1.5,
            taper: 0.0,
            axis: DVec3::Z,
        };
        for line in [DVec3::new(0.2, 0.0, 0.5), DVec3::new(0.2, 0.05, 0.5)] {
            for (u, t) in [(0.0, 0.5), (0.6, 7.0), (1.0, 18.0)] {
                let point = helix.eval(t) + helix.line(t, line) * u;
                let found = helix.project_band(point, line, (0.0, 1.0));
                let error = (found - DVec2::new(u, t)).abs().max_element();
                assert!(error < 1.0e-3, "{found} instead of {u}, {t}");
            }
        }
    }

    /// A wavy tube around the z axis.
    fn wavy_tube() -> Surface {
        let poles = [3.0, 4.0, 2.0, 3.0]
            .iter()
            .enumerate()
            .map(|(z, x)| DVec4::new(*x, 0.0, z as f64, 1.0))
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let profile = Profile::Curve(Curve {
            kind: CurveKind::Nurbs(SplineCurve::new(3, knots, poles).unwrap()),
            reversed: false,
        });
        Surface::revolved(&profile, DVec3::ZERO, DVec3::Z, &[vec![DVec3::X]]).unwrap()
    }

    #[test]
    fn keeps_offsets_of_tubes_closed() {
        let tube = wavy_tube();
        assert!(tube.periods()[0].is_some());
        let offset = tube.offset(0.5).unwrap();
        assert!(offset.periods()[0].is_some());
    }
}
