//! Curves and surfaces.

use super::archive::{id, Id, Object, Reader};
use crate::loader::brep::{project_weight, valid_knots};
use crate::loader::fcstd::{active, deboor};
use crate::loader::patch::{self, ANGULAR_STEP};
use crate::loader::trim::LoopPoint;
use glam::{DVec2, DVec3, DVec4};

const fn common(first: u32) -> Id {
    id(first, 0xE947, 0x11D3, 0xBFE5_0010_8301_22F0)
}

const NURBS_CURVE: Id = common(0x4ED7_D4DD);
const OLD_NURBS_CURVE: Id = id(0x5EAF_1119, 0x0B51, 0x11D4, 0xBFFE_0010_8301_22F0);
const OLDER_NURBS_CURVE: Id = id(0x76A7_09D5, 0x1550, 0x11D4, 0x8000_0010_8301_22F0);
const POLY_CURVE: Id = common(0x4ED7_D4E0);
const OLD_POLY_CURVE: Id = id(0xEF63_8317, 0x154B, 0x11D4, 0x8000_0010_8301_22F0);
const POLYLINE: Id = common(0x4ED7_D4E6);
const LINE: Id = common(0x4ED7_D4DB);
const ARC: Id = id(0xCF33_BE2A, 0x09B4, 0x11D4, 0xBFFB_0010_8301_22F0);

const NURBS_SURFACE: Id = common(0x4ED7_D4DE);
const OLD_NURBS_SURFACE: Id = id(0x4760_C817, 0x0BE3, 0x11D4, 0xBFFE_0010_8301_22F0);
const OLDER_NURBS_SURFACE: Id = id(0xFA4F_D4B5, 0x1613, 0x11D4, 0x8000_0010_8301_22F0);
const PLANE: Id = common(0x4ED7_D4DF);
const REVOLVED: Id = id(0xA162_20D3, 0x163B, 0x11D4, 0x8000_0010_8301_22F0);
const OLD_REVOLVED: Id = id(0x0A84_01B6, 0x4D34, 0x4B99, 0x8615_1B4E_723D_C4E5);
const SUM: Id = id(0xC4CD_5359, 0x446D, 0x4690, 0x9FF5_2905_9732_472B);
const OLD_SUM: Id = id(0x665F_6331, 0x2A66, 0x4CCE, 0x81D0_B5EE_BD9B_5417);

/// Curves for the parameters of a surface have points with `z` = 0.
#[derive(Debug)]
pub enum Curve {
    Nurbs {
        degree: usize,
        knots: Vec<f64>,
        /// Homogeneous points
        poles: Vec<DVec4>,
    },
    Line {
        ends: [DVec3; 2],
        range: [f64; 2],
    },
    Arc {
        center: DVec3,
        x: DVec3,
        y: DVec3,
        angles: [f64; 2],
        range: [f64; 2],
    },
    Polyline {
        points: Vec<DVec3>,
        parameters: Vec<f64>,
    },
    Poly {
        segments: Vec<Curve>,
        parameters: Vec<f64>,
    },
}

/// Moves a value from one interval to the same position in another.
pub fn remap(value: f64, [from, to]: [f64; 2], [low, high]: [f64; 2]) -> f64 {
    if from == low && to == high || from == to {
        return value;
    }
    let t = (value - from) / (to - from);
    low * (1.0 - t) + high * t
}

fn invalid(what: &str) -> String {
    format!("The 3DM file contains an invalid {what}.")
}

/// Files leave out the first and the last knot, which have no influence.
fn knots(reader: &mut Reader<'_>, degree: usize, poles: usize) -> Result<Vec<f64>, String> {
    let mut knots = reader.list(8, Reader::f64)?;
    if let (Some(&first), Some(&last)) = (knots.first(), knots.last()) {
        knots.insert(0, first);
        knots.push(last);
    }
    if !valid_knots(degree, &knots, poles) {
        return Err(invalid("list of knots"));
    }
    Ok(knots)
}

fn pole(reader: &mut Reader<'_>, dimension: usize, rational: bool) -> Result<DVec4, String> {
    let mut pole = DVec4::W;
    for axis in 0..dimension {
        let value = reader.f64()?;
        if axis < 3 {
            pole[axis] = value;
        }
    }
    if rational {
        pole.w = reader.f64()?;
    }
    Ok(pole)
}

/// Dimension, whether there are weights, and orders with numbers of poles.
fn nurbs_header<const N: usize>(
    reader: &mut Reader<'_>,
) -> Result<(usize, bool, [usize; N], [usize; N]), String> {
    if reader.short_version()?.0 != 1 {
        return Err(invalid("NURBS object"));
    }
    let dimension = reader.u32()? as usize;
    let rational = reader.u32()? != 0;
    let mut orders = [0; N];
    let mut counts = [0; N];
    for order in &mut orders {
        *order = reader.u32()? as usize;
    }
    for count in &mut counts {
        *count = reader.u32()? as usize;
    }
    // Reserved values and bounds
    reader.skip(2 * 4 + 6 * 8)?;
    let valid = (1..=16).contains(&dimension)
        && orders.iter().all(|order| (2..=64).contains(order))
        && orders
            .iter()
            .zip(&counts)
            .all(|(order, count)| count >= order);
    if !valid {
        return Err(invalid("NURBS object"));
    }
    Ok((dimension, rational, orders, counts))
}

impl Curve {
    /// `None` if the object is not a curve.
    pub fn parse(object: Object<'_>) -> Result<Option<Self>, String> {
        let mut reader = object.data;
        Ok(Some(match object.class {
            NURBS_CURVE | OLD_NURBS_CURVE | OLDER_NURBS_CURVE => {
                let (dimension, rational, [order], [count]) = nurbs_header(&mut reader)?;
                let degree = order - 1;
                let knots = knots(&mut reader, degree, count)?;
                let size = (dimension + usize::from(rational)) * 8;
                let poles = reader.list(size, |reader| pole(reader, dimension, rational))?;
                if poles.len() != count {
                    return Err(invalid("curve"));
                }
                Self::Nurbs {
                    degree,
                    knots,
                    poles,
                }
            }
            POLY_CURVE | OLD_POLY_CURVE => Self::parse_poly(&mut reader)?,
            POLYLINE => {
                reader.short_version()?;
                let points = reader.list(24, Reader::vector)?;
                let parameters = reader.list(8, Reader::f64)?;
                if points.len() < 2 || points.len() != parameters.len() {
                    return Err(invalid("polyline"));
                }
                Self::Polyline { points, parameters }
            }
            LINE => {
                reader.short_version()?;
                Self::Line {
                    ends: [reader.vector()?, reader.vector()?],
                    range: reader.interval()?,
                }
            }
            ARC => {
                reader.short_version()?;
                let center = reader.vector()?;
                let (x, y) = (reader.vector()?, reader.vector()?);
                // Axis, plane equation
                reader.skip(3 * 8 + 4 * 8)?;
                let radius = reader.f64()?;
                // Three points on the circle
                reader.skip(9 * 8)?;
                Self::Arc {
                    center,
                    x: x * radius,
                    y: y * radius,
                    angles: reader.interval()?,
                    range: reader.interval()?,
                }
            }
            _ => return Ok(None),
        }))
    }

    /// Reads a curve that has to be there.
    pub fn read(reader: &mut Reader<'_>) -> Result<Self, String> {
        reader
            .object()?
            .map(Self::parse)
            .transpose()?
            .flatten()
            .ok_or_else(|| "The 3DM file contains an unsupported curve.".to_owned())
    }

    pub fn parse_poly(reader: &mut Reader<'_>) -> Result<Self, String> {
        reader.short_version()?;
        let count = reader.count(1)?;
        // Reserved values and bounds
        reader.skip(2 * 4 + 6 * 8)?;
        let parameters = reader.list(8, Reader::f64)?;
        let segments = (0..count)
            .map(|_| Self::read(reader))
            .collect::<Result<Vec<_>, _>>()?;
        if segments.is_empty() || parameters.len() != count + 1 {
            return Err(invalid("joined curve"));
        }
        Ok(Self::Poly {
            segments,
            parameters,
        })
    }

    pub fn range(&self) -> [f64; 2] {
        match self {
            Self::Nurbs {
                degree,
                knots,
                poles,
            } => [knots[*degree], knots[poles.len()]],
            Self::Line { range, .. } | Self::Arc { range, .. } => *range,
            Self::Polyline { parameters, .. } | Self::Poly { parameters, .. } => {
                [parameters[0], parameters[parameters.len() - 1]]
            }
        }
    }

    pub fn eval(&self, t: f64) -> Option<DVec3> {
        let segment = |parameters: &[f64]| {
            let inner = &parameters[1..parameters.len() - 1];
            inner.partition_point(|parameter| *parameter <= t)
        };
        match self {
            Self::Nurbs {
                degree,
                knots,
                poles,
            } => {
                let (first, knots) = active(t, *degree, poles.len(), knots)?;
                deboor(&poles[first..=first + degree], knots, *degree, t).map(project_weight)
            }
            Self::Line { ends, range } => Some(ends[0].lerp(ends[1], remap(t, *range, [0.0, 1.0]))),
            Self::Arc {
                center,
                x,
                y,
                angles,
                range,
            } => {
                let (sin, cos) = remap(t, *range, *angles).sin_cos();
                Some(*center + *x * cos + *y * sin)
            }
            Self::Polyline { points, parameters } => {
                let index = segment(parameters);
                let range = [parameters[index], parameters[index + 1]];
                Some(points[index].lerp(points[index + 1], remap(t, range, [0.0, 1.0])))
            }
            Self::Poly {
                segments,
                parameters,
            } => {
                let index = segment(parameters);
                let range = [parameters[index], parameters[index + 1]];
                segments[index].eval(remap(t, range, segments[index].range()))
            }
        }
    }

    /// Parameters between which the curve is smooth, with the ends.
    pub fn breaks(&self) -> Vec<f64> {
        let [low, high] = self.range();
        let mut breaks = match self {
            Self::Nurbs { knots, .. } => knots.clone(),
            Self::Line { .. } => Vec::new(),
            Self::Arc { angles, .. } => {
                let steps = ((angles[1] - angles[0]).abs() / ANGULAR_STEP - 1.0e-6)
                    .ceil()
                    .clamp(1.0, 4096.0) as usize;
                (1..steps)
                    .map(|step| low + (high - low) * step as f64 / steps as f64)
                    .collect()
            }
            Self::Polyline { parameters, .. } => parameters.clone(),
            Self::Poly {
                segments,
                parameters,
            } => segments
                .iter()
                .zip(parameters.windows(2))
                .flat_map(|(segment, range)| {
                    let from = segment.range();
                    let range = [range[0], range[1]];
                    segment
                        .breaks()
                        .into_iter()
                        .map(move |t| remap(t, from, range))
                        .chain(range)
                })
                .collect(),
        };
        breaks.retain(|t| *t > low && *t < high);
        breaks.extend([low, high]);
        breaks
    }

    /// The parameters and points of a polyline along a part of the curve, at
    /// most `tolerance` away from it.
    pub fn flatten(&self, [from, to]: [f64; 2], tolerance: f64) -> Vec<(f64, DVec3)> {
        let mut breaks = self.breaks();
        breaks.retain(|t| *t > from && *t < to);
        breaks.extend([from, to]);
        patch::flatten(breaks, tolerance, |t| {
            self.eval(t).filter(|point| point.is_finite())
        })
    }

    pub fn points(&self) -> Vec<DVec3> {
        self.flatten(self.range(), f64::INFINITY)
            .into_iter()
            .map(|(_, point)| point)
            .collect()
    }
}

pub enum Surface {
    Nurbs {
        degree: [usize; 2],
        knots: [Vec<f64>; 2],
        /// Homogeneous points along `v` for every `u`
        poles: Vec<Vec<DVec4>>,
    },
    Plane {
        origin: DVec3,
        x: DVec3,
        y: DVec3,
        /// Parameters, and the lengths on the plane that belong to them
        range: [[f64; 2]; 2],
        extent: [[f64; 2]; 2],
    },
    Revolved {
        origin: DVec3,
        axis: DVec3,
        curve: Curve,
        angles: [f64; 2],
        range: [f64; 2],
        transposed: bool,
    },
    Sum {
        origin: DVec3,
        curves: [Curve; 2],
    },
}

impl Surface {
    /// `None` if the object is not a surface.
    pub fn parse(object: Object<'_>) -> Result<Option<Self>, String> {
        let mut reader = object.data;
        Ok(Some(match object.class {
            NURBS_SURFACE | OLD_NURBS_SURFACE | OLDER_NURBS_SURFACE => {
                Self::parse_nurbs(&mut reader)?
            }
            PLANE => {
                let (_, minor) = reader.short_version()?;
                let (origin, x, y) = (reader.vector()?, reader.vector()?, reader.vector()?);
                // Normal and plane equation
                reader.skip(3 * 8 + 4 * 8)?;
                let range = [reader.interval()?, reader.interval()?];
                let extent = if minor >= 1 {
                    [reader.interval()?, reader.interval()?]
                } else {
                    range
                };
                Self::Plane {
                    origin,
                    x,
                    y,
                    range,
                    extent,
                }
            }
            REVOLVED | OLD_REVOLVED => {
                let (major, _) = reader.short_version()?;
                let (origin, end) = (reader.vector()?, reader.vector()?);
                let angles = reader.interval()?;
                let range = if major >= 2 {
                    reader.interval()?
                } else {
                    angles
                };
                reader.skip(6 * 8)?;
                let transposed = reader.u32()? != 0;
                let axis = (end - origin).try_normalize();
                let (Some(axis), true) = (axis, reader.bool()?) else {
                    return Err(invalid("surface of revolution"));
                };
                Self::Revolved {
                    origin,
                    axis,
                    curve: Curve::read(&mut reader)?,
                    angles,
                    range,
                    transposed,
                }
            }
            SUM | OLD_SUM => {
                reader.short_version()?;
                let origin = reader.vector()?;
                reader.skip(6 * 8)?;
                Self::Sum {
                    origin,
                    curves: [Curve::read(&mut reader)?, Curve::read(&mut reader)?],
                }
            }
            _ => return Ok(None),
        }))
    }

    pub fn parse_nurbs(reader: &mut Reader<'_>) -> Result<Self, String> {
        let (dimension, rational, orders, counts) = nurbs_header::<2>(reader)?;
        let degree = orders.map(|order| order - 1);
        let knots = [
            knots(reader, degree[0], counts[0])?,
            knots(reader, degree[1], counts[1])?,
        ];
        let size = (dimension + usize::from(rational)) * 8;
        if Some(reader.count(size)?) != counts[0].checked_mul(counts[1]) {
            return Err(invalid("surface"));
        }
        let poles = (0..counts[0])
            .map(|_| {
                (0..counts[1])
                    .map(|_| pole(reader, dimension, rational))
                    .collect()
            })
            .collect::<Result<_, String>>()?;
        Ok(Self::Nurbs {
            degree,
            knots,
            poles,
        })
    }

    pub fn eval(&self, uv: DVec2) -> Option<DVec3> {
        match self {
            Self::Nurbs {
                degree,
                knots,
                poles,
            } => {
                let (first, knots_u) = active(uv.x, degree[0], poles.len(), &knots[0])?;
                let (row, knots_v) = active(uv.y, degree[1], poles[0].len(), &knots[1])?;
                let along = poles[first..=first + degree[0]]
                    .iter()
                    .map(|poles| deboor(&poles[row..=row + degree[1]], knots_v, degree[1], uv.y))
                    .collect::<Option<Vec<_>>>()?;
                deboor(&along, knots_u, degree[0], uv.x).map(project_weight)
            }
            Self::Plane {
                origin,
                x,
                y,
                range,
                extent,
            } => {
                let u = remap(uv.x, range[0], extent[0]);
                let v = remap(uv.y, range[1], extent[1]);
                Some(*origin + *x * u + *y * v)
            }
            Self::Revolved {
                origin,
                axis,
                curve,
                angles,
                range,
                transposed,
            } => {
                let (around, along) = if *transposed {
                    (uv.y, uv.x)
                } else {
                    (uv.x, uv.y)
                };
                let (sin, cos) = remap(around, *range, *angles).sin_cos();
                let offset = curve.eval(along)? - *origin;
                let height = *axis * offset.dot(*axis);
                let radial = offset - height;
                Some(*origin + height + radial * cos + axis.cross(radial) * sin)
            }
            Self::Sum { origin, curves } => {
                Some(*origin + curves[0].eval(uv.x)? + curves[1].eval(uv.y)?)
            }
        }
    }

    /// Whether a mesh of the surface only needs the points of its outline.
    pub fn is_flat(&self) -> bool {
        match self {
            Self::Plane { .. } => true,
            Self::Nurbs { degree, poles, .. } if *degree == [1, 1] && poles.len() == 2 => {
                let [a, b] = [&poles[0], &poles[1]];
                let size = (a[0] - b[1]).length();
                a.len() == 2
                    && a.iter().chain(b).all(|pole| pole.w == a[0].w)
                    && (a[0] + b[1] - a[1] - b[0]).length() <= size * 1.0e-9
            }
            _ => false,
        }
    }

    /// Parameters in both directions between which the surface is smooth.
    fn breaks(&self) -> [Vec<f64>; 2] {
        match self {
            Self::Nurbs {
                degree,
                knots,
                poles,
            } => {
                let counts = [poles.len(), poles[0].len()];
                [0, 1].map(|axis| knots[axis][degree[axis]..=counts[axis]].to_vec())
            }
            Self::Plane { range, .. } => range.map(Vec::from),
            Self::Revolved {
                curve,
                range,
                transposed,
                ..
            } => {
                let breaks = [range.to_vec(), curve.breaks()];
                if *transposed {
                    let [around, along] = breaks;
                    [along, around]
                } else {
                    breaks
                }
            }
            Self::Sum { curves, .. } => [curves[0].breaks(), curves[1].breaks()],
        }
    }

    /// The border of the complete surface.
    pub fn outline(&self) -> Vec<LoopPoint> {
        let mut breaks = self.breaks();
        breaks
            .iter_mut()
            .for_each(|breaks| breaks.sort_by(f64::total_cmp));
        let end = |axis: usize, last: bool| {
            let index = if last { breaks[axis].len() - 1 } else { 0 };
            breaks[axis][index]
        };
        let side = |axis: usize, other: f64, backwards: bool| {
            let uv = |t: f64| match axis {
                0 => DVec2::new(t, other),
                _ => DVec2::new(other, t),
            };
            let (low, high) = (end(axis, false), end(axis, true));
            let eval = |t: f64| self.eval(uv(t)).filter(|point| point.is_finite());
            let mut parameters = breaks[axis].clone();
            if !self.is_flat() {
                // Ends that are a single point, as at a pole, have no bends.
                parameters.extend((1..12).map(|step| low + (high - low) * f64::from(step) / 12.0));
            }
            let mut points: Vec<LoopPoint> = patch::flatten(parameters, f64::INFINITY, eval)
                .into_iter()
                .map(|(t, pos)| LoopPoint { uv: uv(t), pos })
                .collect();
            if backwards {
                points.reverse();
            }
            points.pop();
            points
        };
        [
            side(0, end(1, false), false),
            side(1, end(0, true), false),
            side(0, end(1, true), true),
            side(1, end(0, false), true),
        ]
        .concat()
    }
}
