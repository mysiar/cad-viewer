//! Loader for Computer Graphics Metafiles (CGM, ISO/IEC 8632) in the binary and
//! the clear text encoding.
//!
//! The viewer has one colour and no stacking order, so that filled shapes would
//! hide each other. Their outlines are shown instead.

mod command;

use super::drawing::{spline_points, Output};
use crate::mesh::RawMesh;
use command::{Code, Params, Precision, Real, Token};
use glam::{DAffine2, DAffine3, DMat2, DVec2, DVec3, DVec4};
use std::collections::HashMap;
use std::f64::consts::TAU;

const ARC_STEP: f64 = TAU / 72.0;
const CURVE_STEPS: u32 = 16;
const MAX_POINTS: usize = 10_000_000;
/// The space between several pictures, relative to their size.
const GAP: f64 = 0.1;
const TOO_COMPLEX: &str = "The CGM file is too complex to display.";

type Line = Vec<DVec2>;

/// Settings that go back to their defaults for each picture.
#[derive(Clone, Default)]
struct State {
    precision: Precision,
    /// Millimetres for each unit, if the file tells it.
    scale: Option<f64>,
    /// Which axes of the picture point to the left or down.
    mirrored: [bool; 2],
    clip: Option<[DVec2; 2]>,
    clip_off: bool,
    /// Filled shapes that are empty are only visible if their edges are.
    empty: bool,
    edges: bool,
}

#[derive(Default)]
struct Picture {
    lines: Vec<Line>,
    transform: DAffine2,
}

#[derive(Default)]
struct Reader {
    state: State,
    /// The settings before the first picture.
    defaults: Option<State>,
    pictures: Vec<Picture>,
    points: usize,
    segments: HashMap<i64, Vec<Line>>,
    segment: Option<(i64, Vec<Line>)>,
    /// The current outline of a figure, which consists of several lines.
    figure: Option<Line>,
    /// Inside something that only affects how other things are shown.
    ignored: bool,
    /// Something with a name and points that can't be shown.
    others: bool,
}

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, usize), String> {
    let mut reader = Reader::default();
    // The first command begins the file, and its length is in the last bits.
    if bytes.len() >= 2 && bytes[0] == 0 && bytes[1] & 0xe0 == 0x20 {
        reader.read_binary(bytes, 0)?;
    } else {
        reader.read_text(&String::from_utf8_lossy(bytes))?;
    }
    reader.finish()
}

impl Reader {
    fn read_binary(&mut self, mut data: &[u8], depth: u32) -> Result<(), String> {
        while let Some((code, content)) = command::next_binary(&mut data) {
            match code {
                (0, 2) => break,
                // Defaults are a list of commands.
                (1, 12) if depth < 4 => self.read_binary(&content, depth + 1)?,
                _ => {
                    let params = Params::binary(&content, self.state.precision);
                    self.run(code, params)?;
                }
            }
        }
        Ok(())
    }

    fn read_text(&mut self, text: &str) -> Result<(), String> {
        let mut text = text.trim_start_matches('\u{feff}');
        let mut first = true;
        while let Some((name, mut tokens)) = command::next_text(&mut text) {
            let code = command::code(&name);
            if std::mem::take(&mut first) && code != Some(((0, 1), false)) {
                return Err(
                    "This is not a CGM file in the binary or the clear text encoding.".to_owned(),
                );
            }
            match code {
                Some(((0, 2), _)) => break,
                Some((code, relative)) => {
                    if relative {
                        make_absolute(&mut tokens);
                    }
                    self.run(code, Params::text(&tokens))?;
                }
                None => {}
            }
        }
        Ok(())
    }

    /// Runs a command. Invalid parameters only affect the command itself.
    fn run(&mut self, code: Code, mut params: Params<'_>) -> Result<(), String> {
        match code {
            (0, 3) => {
                let defaults = self.defaults.get_or_insert_with(|| self.state.clone());
                self.state = defaults.clone();
                self.pictures.push(Picture::default());
                (self.figure, self.ignored) = (None, false);
            }
            (0, 5) => {
                self.end_segment();
                self.place();
            }
            (0, 6) => {
                self.end_segment();
                self.segment = params.name().map(|name| (name, Vec::new()));
            }
            (0, 7) => self.end_segment(),
            (0, 8) => self.figure = Some(Vec::new()),
            (0, 9) => {
                self.end_region()?;
                self.figure = None;
            }
            (3, 10) => self.end_region()?,
            (0, 13 | 17) => self.ignored = true,
            (0, 14 | 18) => self.ignored = false,
            (8, 1) => return self.copy_segment(&mut params),
            (4, _) => {
                self.others |= matches!(code.1, 3..=6 | 9 | 10 | 27..=29);
                self.draw(code.1, &mut params)?;
            }
            _ => {
                self.set(code, &mut params);
            }
        }
        Ok(())
    }

    fn set(&mut self, code: Code, params: &mut Params<'_>) -> Option<()> {
        let state = &mut self.state;
        if params.is_text() && matches!(code, (1, _) | (3, 1 | 2)) {
            return None;
        }
        let size = |params: &mut Params<'_>| {
            let bits = params.integer()?;
            [8, 16, 24, 32].contains(&bits).then_some(bits as usize / 8)
        };
        let real = |params: &mut Params<'_>| {
            let form = params.choice(&[])?;
            Some(match (form, params.integer()?, params.integer()?) {
                (0, 9, 23) => Real::Float32,
                (0, 12, 52) => Real::Float64,
                (1, 16, 16) => Real::Fixed32,
                (1, 32, 32) => Real::Fixed64,
                _ => return None,
            })
        };
        match code {
            (1, 3) => state.precision.real_coordinates = params.choice(&[])? == 1,
            (1, 4) => state.precision.integer = size(params)?,
            (1, 5) => state.precision.real = real(params)?,
            (1, 6) => state.precision.index = size(params)?,
            (1, 16) => state.precision.name = size(params)?,
            (2, 1) => {
                let metric = params.choice(&["ABSTRACT", "METRIC"])? == 1;
                let scale = params.last_float()?;
                state.scale = (metric && scale > 0.0 && scale.is_finite()).then_some(scale);
            }
            (2, 6) => {
                let (first, second) = (params.point()?, params.point()?);
                state.mirrored = [second.x < first.x, second.y < first.y];
            }
            (3, 1) => state.precision.coordinate_integer = size(params)?,
            (3, 2) => state.precision.coordinate_real = real(params)?,
            (3, 5) => {
                let (a, b) = (params.point()?, params.point()?);
                state.clip = Some([a.min(b), a.max(b)]);
            }
            (3, 6) => state.clip_off = params.choice(&["OFF", "ON"])? == 0,
            (5, 22) => {
                let styles = ["HOLLOW", "SOLID", "PAT", "HATCH", "EMPTY"];
                state.empty = params.choice(&styles) == Some(4);
            }
            (5, 30) => state.edges = params.choice(&["OFF", "ON"])? == 1,
            _ => {}
        }
        Some(())
    }

    fn draw(&mut self, number: u8, params: &mut Params<'_>) -> Result<(), String> {
        match number {
            1 => self.open(params.points()),
            2 => {
                let points = params.points();
                points
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .try_for_each(|ends| self.open(ends.to_vec()))
            }
            7 => self.closed(params.points()),
            8 => self.polygon_set(params),
            26 => {
                // Each curve begins at the end of the last one, or has four points.
                let joined = params.index() == Some(2);
                let points = params.points();
                let mut lines: Vec<Line> = Vec::new();
                let step = if joined { 3 } else { 4 };
                for poles in points.windows(4).step_by(step) {
                    let curve = bezier([poles[0], poles[1], poles[2], poles[3]]);
                    match lines.last_mut() {
                        Some(last) if last.last() == curve.first() => last.extend(&curve[1..]),
                        _ => lines.push(curve),
                    }
                }
                lines.into_iter().try_for_each(|line| self.open(line))
            }
            _ => match shape(number, params) {
                Some((line, true)) => self.closed(line),
                Some((line, false)) => self.open(line),
                None => Ok(()),
            },
        }
    }

    /// Polygons where each point tells if its edge is visible, and if it is the
    /// last one of a polygon.
    fn polygon_set(&mut self, params: &mut Params<'_>) -> Result<(), String> {
        let flags = ["INVIS", "VIS", "CLOSEINVIS", "CLOSEVIS"];
        let mut polygon = Vec::new();
        while let (Some(point), Some(flag)) = (params.point(), params.choice(&flags)) {
            polygon.push(point);
            if flag >= 2 {
                self.closed(std::mem::take(&mut polygon))?;
            }
        }
        self.closed(polygon)
    }

    fn open(&mut self, line: Line) -> Result<(), String> {
        let Some(figure) = &mut self.figure else {
            return self.add(line);
        };
        // The lines of a figure are connected with each other.
        self.points += line.len();
        figure.extend(line);
        if self.points > MAX_POINTS {
            return Err(TOO_COMPLEX.to_owned());
        }
        Ok(())
    }

    fn closed(&mut self, mut line: Line) -> Result<(), String> {
        self.end_region()?;
        line.extend(line.first().copied());
        if self.state.empty && !self.state.edges {
            return Ok(());
        }
        self.add(line)
    }

    /// Closes the current outline of a figure.
    fn end_region(&mut self) -> Result<(), String> {
        match &mut self.figure {
            Some(figure) if !figure.is_empty() => {
                let line = std::mem::take(figure);
                self.closed(line)
            }
            _ => Ok(()),
        }
    }

    fn add(&mut self, line: Line) -> Result<(), String> {
        if self.ignored || line.len() < 2 {
            return Ok(());
        }
        let parts = match self.state.clip {
            Some(area) if !self.state.clip_off => clipped(&line, area),
            _ => vec![line],
        };
        self.points += parts.iter().map(Vec::len).sum::<usize>();
        if self.points > MAX_POINTS {
            return Err(TOO_COMPLEX.to_owned());
        }
        if let Some((_, lines)) = &mut self.segment {
            lines.extend(parts);
        } else if let Some(picture) = self.pictures.last_mut() {
            picture.lines.extend(parts);
        }
        Ok(())
    }

    /// Segments of a picture are visible. The others only are if they're copied.
    fn end_segment(&mut self) {
        if let Some((name, lines)) = self.segment.take() {
            if let Some(picture) = self.pictures.last_mut() {
                picture.lines.extend(lines.iter().cloned());
                self.points += lines.iter().map(Vec::len).sum::<usize>();
            }
            self.segments.insert(name, lines);
        }
    }

    fn copy_segment(&mut self, params: &mut Params<'_>) -> Result<(), String> {
        let lines = params.name().and_then(|name| self.segments.get(&name));
        let mut row = || Some(DVec2::new(params.real()?, params.real()?));
        let (Some(lines), Some(x), Some(y)) = (lines, row(), row()) else {
            return Ok(());
        };
        let Some(offset) = params.point() else {
            return Ok(());
        };
        if self.points + lines.iter().map(Vec::len).sum::<usize>() > MAX_POINTS {
            return Err(TOO_COMPLEX.to_owned());
        }
        let transform = DAffine2::from_mat2_translation(DMat2::from_cols(x, y).transpose(), offset);
        let copy = |line: &Line| {
            line.iter()
                .map(|p| transform.transform_point2(*p))
                .collect()
        };
        let lines: Vec<Line> = lines.iter().map(copy).collect();
        lines.into_iter().try_for_each(|line| self.add(line))
    }

    /// Stores the size and the directions of a picture at its end.
    fn place(&mut self) {
        let scale = self.state.scale.unwrap_or(1.0);
        let axis = |mirrored| if mirrored { -scale } else { scale };
        if let Some(picture) = self.pictures.last_mut() {
            picture.transform = DAffine2::from_scale(self.state.mirrored.map(axis).into());
        }
    }

    fn finish(mut self) -> Result<(RawMesh, usize), String> {
        // The end of the file can be missing.
        self.end_segment();
        self.place();
        let mut pictures: Vec<(Vec<Line>, [DVec2; 2])> = Vec::new();
        for picture in self.pictures {
            let mut lines = picture.lines;
            for point in lines.iter_mut().flatten() {
                *point = picture.transform.transform_point2(*point);
            }
            let valid = |point: &DVec2| point.is_finite();
            let points = || lines.iter().flatten().copied().filter(valid);
            if let (Some(min), Some(max)) =
                (points().reduce(DVec2::min), points().reduce(DVec2::max))
            {
                pictures.push((lines, [min, max]));
            }
        }

        // Several pictures are placed in rows, with the first one at the top left.
        let count = pictures.len();
        let columns = (count as f64).sqrt().ceil() as usize;
        let cell = pictures
            .iter()
            .fold(DVec2::ZERO, |size, (_, [min, max])| size.max(*max - *min));
        let cell = cell + cell.max_element() * GAP;
        let mut output = Output::default();
        for (index, (lines, [min, _])) in pictures.into_iter().enumerate() {
            let offset = if count > 1 {
                let (row, column) = (index / columns, index % columns);
                DVec2::new(column as f64, -(row as f64)) * cell - min
            } else {
                DVec2::ZERO
            };
            let transform = DAffine3::from_translation(offset.extend(0.0));
            for line in lines {
                let line: Vec<DVec3> = line.iter().map(|point| point.extend(0.0)).collect();
                output.lines(&line, &transform)?;
            }
        }
        let mesh = output.welder.finish();
        if !mesh.is_empty() {
            return Ok((mesh, count));
        }
        Err(if self.others {
            "The CGM file only contains texts, images, or markers, which can't be shown."
        } else {
            "The CGM file does not contain any lines or shapes."
        }
        .to_owned())
    }
}

/// Adds up points that are relative to the previous one.
fn make_absolute(tokens: &mut [Token]) {
    let mut last = [0.0; 2];
    let numbers = tokens.iter_mut().filter_map(|token| match token {
        Token::Number(value) => Some(value),
        Token::Word(_) => None,
    });
    for (index, value) in numbers.enumerate() {
        last[index % 2] += *value;
        *value = last[index % 2];
    }
}

/// The points of a simple shape, and if it is closed.
fn shape(number: u8, params: &mut Params<'_>) -> Option<(Line, bool)> {
    let mut point = || params.point();
    Some(match number {
        11 => {
            let (a, c) = (point()?, point()?);
            let corners = [a, DVec2::new(c.x, a.y), c, DVec2::new(a.x, c.y)];
            (corners.to_vec(), true)
        }
        12 => {
            let center = point()?;
            let radius = params.coordinate()?;
            let axes = [DVec2::X * radius, DVec2::Y * radius];
            (arc(center, axes, 0.0, TAU), true)
        }
        13 | 14 => {
            let points = [point()?, point()?, point()?];
            let center = circle_center(points);
            let line = center.map_or(points.to_vec(), |center| arc_through(points, center));
            if number == 13 {
                (line, false)
            } else {
                // The centre belongs to the outline of a sector.
                let sector = params.choice(&["PIE", "CHORD"]) != Some(1);
                (with_center(line, center.filter(|_| sector)), true)
            }
        }
        15 | 16 | 20 => {
            let (center, start, end) = (point()?, point()?, point()?);
            let radius = params.coordinate()?;
            let axes = [DVec2::X * radius, DVec2::Y * radius];
            let (start, end) = (start.to_angle(), end.to_angle());
            let sweep = if number == 20 {
                -sweep(end, start)
            } else {
                sweep(start, end)
            };
            let line = arc(center, axes, start, sweep);
            if number == 16 {
                let sector = params.choice(&["PIE", "CHORD"]) != Some(1);
                (with_center(line, sector.then_some(center)), true)
            } else {
                (line, false)
            }
        }
        17 => {
            let center = point()?;
            let axes = [point()? - center, point()? - center];
            (arc(center, axes, 0.0, TAU), true)
        }
        18 | 19 => {
            let center = point()?;
            let axes = [point()? - center, point()? - center];
            let start = along(axes, point()?)?.to_angle();
            let end = along(axes, point()?)?.to_angle();
            let line = arc(center, axes, start, sweep(start, end));
            if number == 18 {
                (line, false)
            } else {
                let sector = params.choice(&["PIE", "CHORD"]) != Some(1);
                (with_center(line, sector.then_some(center)), true)
            }
        }
        22 => {
            let center = point()?;
            let axes = [point()? - center, point()? - center];
            let mut end = || {
                let direction = along(axes, point()?)?;
                let ratio = direction.y / direction.x;
                (direction.x > 0.0 && ratio.abs() < 1.0).then(|| ratio.atanh())
            };
            let (start, end) = (end()?, end()?);
            let line = steps().map(|t| {
                let t = start + (end - start) * t;
                center + axes[0] * t.cosh() + axes[1] * t.sinh()
            });
            (line.collect(), false)
        }
        23 => {
            let (corner, start, end) = (point()?, point()?, point()?);
            let line = steps().map(|t| start.lerp(corner, t).lerp(corner.lerp(end, t), t));
            (line.collect(), false)
        }
        24 | 25 => (spline(number == 25, params)?, false),
        _ => return None,
    })
}

fn steps() -> impl Iterator<Item = f64> {
    (0..=CURVE_STEPS).map(|step| f64::from(step) / f64::from(CURVE_STEPS))
}

fn bezier([a, b, c, d]: [DVec2; 4]) -> Line {
    steps()
        .map(|t| {
            let (ab, bc, cd) = (a.lerp(b, t), b.lerp(c, t), c.lerp(d, t));
            ab.lerp(bc, t).lerp(bc.lerp(cd, t), t)
        })
        .collect()
}

/// The angle from one direction to another one against the clock.
fn sweep(start: f64, end: f64) -> f64 {
    let sweep = (end - start).rem_euclid(TAU);
    if sweep < 1.0e-9 {
        TAU
    } else {
        sweep
    }
}

fn arc(center: DVec2, [x, y]: [DVec2; 2], start: f64, sweep: f64) -> Line {
    let steps = (sweep.abs() / ARC_STEP).ceil().clamp(1.0, 72.0) as u32;
    let mut line: Line = (0..=steps)
        .map(|step| {
            let (sin, cos) = (start + sweep * f64::from(step) / f64::from(steps)).sin_cos();
            center + x * cos + y * sin
        })
        .collect();
    if sweep.abs() == TAU {
        // The ends of a full turn are exactly the same.
        line[steps as usize] = line[0];
    }
    line
}

fn with_center(mut line: Line, center: Option<DVec2>) -> Line {
    line.extend(center);
    line
}

/// A direction in the coordinate system of two axes.
fn along([x, y]: [DVec2; 2], direction: DVec2) -> Option<DVec2> {
    let area = x.perp_dot(y);
    let result = DVec2::new(direction.perp_dot(y), x.perp_dot(direction)) / area;
    result.is_finite().then_some(result)
}

fn circle_center([a, b, c]: [DVec2; 3]) -> Option<DVec2> {
    let (ab, ac) = (b - a, c - a);
    let area = ab.perp_dot(ac);
    // Points that are almost on a line have no useful circle.
    if area.abs() <= ab.length() * ac.length() * 1.0e-9 {
        return None;
    }
    let normal = ac * ab.length_squared() - ab * ac.length_squared();
    Some(a - normal.perp() / (2.0 * area))
}

fn arc_through([a, b, c]: [DVec2; 3], center: DVec2) -> Line {
    let radius = a.distance(center);
    let (start, end) = ((a - center).to_angle(), (c - center).to_angle());
    let sweep = if (b - a).perp_dot(c - a) > 0.0 {
        sweep(start, end)
    } else {
        -sweep(end, start)
    };
    arc(center, [DVec2::X * radius, DVec2::Y * radius], start, sweep)
}

fn spline(rational: bool, params: &mut Params<'_>) -> Option<Line> {
    let order = usize::try_from(params.integer()?).ok()?;
    let count = usize::try_from(params.integer()?).ok()?;
    let mut list = |count: usize, read: fn(&mut Params<'_>) -> Option<DVec2>| {
        let values: Vec<DVec2> = (0..count).map_while(|_| read(params)).collect();
        (values.len() == count).then_some(values)
    };
    let real = |params: &mut Params<'_>| params.real().map(DVec2::splat);
    let poles = list(count, |params| params.point())?;
    let knots = list(count.checked_add(order)?, real)?;
    let range = list(2, real)?;
    let weights = if rational {
        list(count, real)?
    } else {
        vec![DVec2::ONE; count]
    };
    let poles: Vec<DVec4> = poles
        .iter()
        .zip(&weights)
        .map(|(pole, weight)| (pole.extend(0.0) * weight.x).extend(weight.x))
        .collect();
    let knots: Vec<f64> = knots.iter().map(|knot| knot.x).collect();
    let degree = order.checked_sub(1)?;
    let points = spline_points(&poles, &knots, degree, Some([range[0].x, range[1].x]))?;
    Some(points.iter().map(|point| point.truncate()).collect())
}

/// The parts of a line inside a rectangle.
fn clipped(line: &[DVec2], [min, max]: [DVec2; 2]) -> Vec<Line> {
    let mut parts: Vec<Line> = Vec::new();
    for ends in line.windows(2) {
        let [start, end] = [ends[0], ends[1]];
        let direction = end - start;
        let (mut from, mut to) = (0.0f64, 1.0f64);
        for axis in 0..2 {
            if direction[axis] == 0.0 {
                if start[axis] < min[axis] || start[axis] > max[axis] {
                    to = -1.0;
                }
                continue;
            }
            let a = (min[axis] - start[axis]) / direction[axis];
            let b = (max[axis] - start[axis]) / direction[axis];
            (from, to) = (from.max(a.min(b)), to.min(a.max(b)));
        }
        if from > to {
            continue;
        }
        let [a, b] =
            [(from, start), (1.0 - to, end)].map(
                |(cut, point)| {
                    if cut > 0.0 {
                        None
                    } else {
                        Some(point)
                    }
                },
            );
        let a = a.unwrap_or_else(|| start + direction * from);
        let b = b.unwrap_or_else(|| start + direction * to);
        match parts.last_mut() {
            Some(part) if part.last() == Some(&a) => part.push(b),
            _ => parts.push(vec![a, b]),
        }
    }
    parts
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn size(mesh: &RawMesh) -> [f32; 4] {
        let points = || mesh.vertices.iter().copied();
        let (min, max) = (
            points().reduce(Vec3::min).unwrap(),
            points().reduce(Vec3::max).unwrap(),
        );
        [min.x, min.y, max.x, max.y]
    }

    /// The pictures of a text file with the given commands in the first one.
    fn text(commands: &str) -> Result<(RawMesh, usize), String> {
        parse(format!("BEGMF 'a'; BEGPIC 'b'; BEGPICBODY; {commands}; ENDPIC; ENDMF;").as_bytes())
    }

    fn check(commands: &str, lines: usize, expected: [f32; 4]) {
        let (mesh, _) = text(commands).unwrap();
        assert_eq!(mesh.lines.len(), lines, "{commands}");
        let size = size(&mesh);
        for (value, expected) in size.iter().zip(expected) {
            assert!((value - expected).abs() < 1.0e-3, "{commands}: {size:?}");
        }
    }

    #[test]
    fn loads_example() {
        let bytes = std::fs::read("tests/fixtures/example.cgm").unwrap();
        let (mesh, pictures) = parse(&bytes).unwrap();
        assert_eq!(pictures, 1);
        assert!(mesh.triangles.is_empty());
        let size = size(&mesh);
        for (value, expected) in size.iter().zip([0.0, 0.0, 90.0, 40.0]) {
            assert!((value - expected).abs() < 1.0e-3, "{size:?}");
        }
        // The rest of a file that is cut off is still visible.
        let (part, _) = parse(&bytes[..bytes.len() * 3 / 4]).unwrap();
        assert!(part.lines.len() < mesh.lines.len());
    }

    #[test]
    fn draws_shapes() {
        check("LINE 0,0 2,0 2,1", 2, [0.0, 0.0, 2.0, 1.0]);
        check("INCRLINE (1,1) (2,0) (0,1)", 2, [1.0, 1.0, 3.0, 2.0]);
        check("DISJTLINE 0,0 1,0 5,5 6,5", 2, [0.0, 0.0, 6.0, 5.0]);
        check("POLYGON 0,0 2,0 2,1", 3, [0.0, 0.0, 2.0, 1.0]);
        let set = "POLYGONSET 0,0 VIS 2,0 VIS 2,1 CLOSEVIS 5,5 VIS 6,5 INVIS 6,6 CLOSEINVIS";
        check(set, 6, [0.0, 0.0, 6.0, 6.0]);
        check("RECT 3,4 1,2", 4, [1.0, 2.0, 3.0, 4.0]);
        check("CIRCLE 1,2 3", 72, [-2.0, -1.0, 4.0, 5.0]);
        check("ELLIPSE 0,0 3,0 0,1", 72, [-3.0, -1.0, 3.0, 1.0]);
        check("POLYBEZIER 1 0,0 0,4 4,4 4,0", 16, [0.0, 0.0, 4.0, 3.0]);
        let joined = "POLYBEZIER 2 0,0 0,4 4,4 4,0 4,-4 8,-4 8,0";
        check(joined, 32, [0.0, -3.0, 8.0, 3.0]);
        check("PARABARC 2,4 0,0 4,0", 16, [0.0, 0.0, 4.0, 2.0]);
        let ends = (1.0f32.cosh(), 1.0f32.sinh());
        let hyperbola = format!("HYPERBARC 0,0 1,0 0,1 {0},-{1} {0},{1}", ends.0, ends.1);
        check(&hyperbola, 16, [1.0, -ends.1, ends.0, ends.1]);
    }

    #[test]
    fn draws_arcs() {
        check("ARC3PT 2,0 0,2 -2,0", 36, [-2.0, 0.0, 2.0, 2.0]);
        check("ARC3PT 2,0 0,-2 -2,0", 36, [-2.0, -2.0, 2.0, 0.0]);
        check("ARC3PT 0,0 1,1 2,2", 2, [0.0, 0.0, 2.0, 2.0]);
        check("ARC3PTCLOSE 2,0 0,2 -2,0 CHORD", 37, [-2.0, 0.0, 2.0, 2.0]);
        check("ARCCTR 0,0 9,0 0,9 2", 18, [0.0, 0.0, 2.0, 2.0]);
        check("ARCCTRREV 0,0 9,0 0,9 2", 54, [-2.0, -2.0, 2.0, 2.0]);
        check("ARCCTRCLOSE 0,0 9,0 0,9 2 PIE", 20, [0.0, 0.0, 2.0, 2.0]);
        check("ELLIPARC 1,0 5,0 1,1 1,0 0,1", 18, [1.0, 0.0, 5.0, 1.0]);
        // The order of the axes sets the direction.
        check("ELLIPARC 1,0 1,1 5,0 1,0 0,1", 54, [-3.0, -1.0, 5.0, 1.0]);
        check(
            "ELLIPARCCLOSE 1,0 5,0 1,1 1,0 0,1 CHORD",
            19,
            [1.0, 0.0, 5.0, 1.0],
        );
    }

    #[test]
    fn draws_splines() {
        // A quarter of a circle, and the first half of a line.
        let weight = 0.5f64.sqrt();
        let arc = format!("NURB 3 3 1,0 1,1 0,1 0 0 0 1 1 1 0 1 1 {weight} 1");
        let (mesh, _) = text(&arc).unwrap();
        for point in &mesh.vertices {
            assert!((point.length() - 1.0).abs() < 1.0e-5);
        }
        check("NUB 2 2 0,0 4,0 0 0 1 1 0 0.5", 24, [0.0, 0.0, 2.0, 0.0]);
        assert!(text("NURB 3 99999999 1,0 1,1").is_err());
    }

    #[test]
    fn joins_figures() {
        // Two lines with a gap, and a region in the same figure.
        let figure = "BEGFIGURE; LINE 0,0 4,0; LINE 4,4 0,4; NEWREGION; CIRCLE 2,2 1; ENDFIGURE";
        check(figure, 4 + 72, [0.0, 0.0, 4.0, 4.0]);
        // Invisible shapes, and areas that only have an effect on others.
        let hidden = "LINE 0,0 1,1; INTSTYLE EMPTY; RECT 0,0 9,9; EDGEVIS ON; RECT 0,0 3,3; \
            BEGPROTREGION 1; RECT 0,0 9,9; ENDPROTREGION";
        check(hidden, 5, [0.0, 0.0, 3.0, 3.0]);
    }

    #[test]
    fn clips_lines() {
        let clip = "CLIPRECT 0,0 4,4; LINE -2,2 2,2 2,9 3,9 3,2; LINE 9,9 8,8";
        check(clip, 3, [0.0, 2.0, 3.0, 4.0]);
        check(&format!("CLIP OFF; {clip}"), 5, [-2.0, 2.0, 9.0, 9.0]);
    }

    #[test]
    fn copies_segments() {
        let file = b"BEGMF 'a'; BEGSEG 7; LINE 0,0 2,0; ENDSEG; BEGPIC 'b'; BEGPICBODY;
            COPYSEG 7 0,-1 1,0 5,5 NO; BEGSEG 8; LINE 5,0 5,1; ENDSEG; ENDPIC; ENDMF;";
        let (mesh, _) = parse(file).unwrap();
        assert_eq!(mesh.lines.len(), 2);
        assert_eq!(size(&mesh), [5.0, 0.0, 5.0, 7.0]);
        // Each segment has ten copies of the one before.
        let mut bomb = "BEGSEG 0; LINE 0,0 1,1; ENDSEG;".to_owned();
        for level in 1..20 {
            let copy = format!("COPYSEG {} 1,0 0,1 0,0 NO;", level - 1);
            bomb += &format!("BEGSEG {level}; {} ENDSEG;", copy.repeat(10));
        }
        assert_eq!(text(&bomb).unwrap_err(), TOO_COMPLEX);
    }

    #[test]
    fn places_pictures() {
        check(
            "SCALEMODE METRIC 0.5; VDCEXT 0,10 10,0; LINE 0,0 4,2",
            1,
            [0.0, -1.0, 2.0, 0.0],
        );
        // The settings of a picture don't change the next ones.
        let picture = "ENDPIC; BEGPIC 'c'; BEGPICBODY; RECT 7,7 17,17;";
        let all = format!(
            "SCALEMODE METRIC 0.5; RECT 0,0 20,20; {}",
            picture.repeat(2)
        );
        let (mesh, pictures) = text(&all).unwrap();
        assert_eq!((mesh.lines.len(), pictures), (12, 3));
        assert_eq!(size(&mesh), [0.0, -11.0, 21.0, 10.0]);
    }

    #[test]
    fn rejects_other_files() {
        for data in [&b""[..], b"solid a", b"0 ~\x1b", &[0; 50], &[0, 0x21]] {
            assert!(parse(data).is_err());
        }
        assert!(text("TEXT 0,0 FINAL 'abc'").unwrap_err().contains("texts"));
        assert!(text("").unwrap_err().contains("any lines"));
    }
}
