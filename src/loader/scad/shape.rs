//! Two-dimensional shapes: Boolean operations, offsets, and text.

use super::super::trim::{self, LoopPoint};
use glam::{DAffine3, DVec2, DVec3};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::float::single::SingleFloatOverlay;
use i_overlay::mesh::float::outline::offset::OutlineOffset;
use i_overlay::mesh::float::style::{LineJoin, OutlineStyle};
use skrifa::instance::{LocationRef, Size};
use skrifa::outline::{DrawSettings, OutlinePen};
use skrifa::{FontRef, MetadataProvider};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

pub type Contour = Vec<[f64; 2]>;
/// Counterclockwise outlines, each followed by its clockwise holes. Shapes may
/// overlap until `merged` is called.
pub type Shapes = Vec<Vec<Contour>>;

const NO_SHAPES: Shapes = Vec::new();

pub fn combine(a: &Shapes, b: &Shapes, rule: OverlayRule) -> Shapes {
    a.overlay_as::<i64>(b, rule, FillRule::NonZero)
}

/// Joins overlapping shapes.
pub fn merged(shapes: &Shapes) -> Shapes {
    combine(shapes, &NO_SHAPES, OverlayRule::Subject)
}

/// Builds shapes from contours of any direction, which cut holes in each other.
pub fn from_contours(contours: Vec<Contour>) -> Shapes {
    resolved(contours, FillRule::EvenOdd, None)
}

/// Builds the part of a shape inside another one from contours that can cross
/// each other.
pub fn resolved(contours: Vec<Contour>, rule: FillRule, clip: Option<&Shapes>) -> Shapes {
    match clip {
        Some(clip) => vec![contours].overlay_as::<i64>(clip, OverlayRule::Intersect, rule),
        None => vec![contours].overlay_as::<i64>(&NO_SHAPES, OverlayRule::Subject, rule),
    }
}

pub fn transform(shapes: &Shapes, matrix: &DAffine3) -> Shapes {
    let axes = matrix.matrix3;
    let mirrored = axes.x_axis.x * axes.y_axis.y - axes.x_axis.y * axes.y_axis.x < 0.0;
    shapes
        .iter()
        .map(|shape| {
            shape
                .iter()
                .map(|contour| {
                    let mut contour: Contour = contour
                        .iter()
                        .map(|&[x, y]| {
                            let point = matrix.transform_point3(DVec3::new(x, y, 0.0));
                            [point.x, point.y]
                        })
                        .collect();
                    if mirrored {
                        contour.reverse();
                    }
                    contour
                })
                .collect()
        })
        .collect()
}

pub fn offset(shapes: &Shapes, distance: f64, join: Join) -> Shapes {
    if distance == 0.0 {
        return shapes.clone();
    }
    let join = match join {
        Join::Round(fragments) => LineJoin::Round(TAU / fragments as f64),
        Join::Sharp => LineJoin::Miter(0.01 * PI),
        Join::Chamfer => LineJoin::Bevel,
    };
    let mut style = OutlineStyle::new(distance).line_join(join);
    style.miter_min_turn = 1.0e-3;
    merged(shapes).outline(&style)
}

pub enum Join {
    Round(usize),
    Sharp,
    Chamfer,
}

/// The convex hull, counterclockwise.
pub fn hull(points: impl Iterator<Item = [f64; 2]>) -> Contour {
    let mut points: Contour = points.collect();
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    points.dedup();
    if points.len() < 3 {
        return Vec::new();
    }
    let mut hull: Contour = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        for &point in &points {
            while hull.len() >= start + 2 {
                let [a, b] = [hull[hull.len() - 2], hull[hull.len() - 1]].map(DVec2::from);
                if (b - a).perp_dot(DVec2::from(point) - b) > 0.0 {
                    break;
                }
                hull.pop();
            }
            hull.push(point);
        }
        hull.pop();
        if pass == 0 {
            points.reverse();
        }
    }
    if hull.len() < 3 {
        hull.clear();
    }
    hull
}

/// The sum of a shape and the convex hull of another one.
pub fn minkowski(a: &Shapes, b: &Shapes) -> Shapes {
    let tool = hull(b.iter().flatten().flatten().copied());
    let Some(&[x, y]) = tool.first() else {
        return a.clone();
    };
    let mut result = transform(a, &DAffine3::from_translation(DVec3::new(x, y, 0.0)));
    for contour in a.iter().flatten() {
        for (index, start) in contour.iter().enumerate() {
            let end = contour[(index + 1) % contour.len()];
            let swept = hull(
                tool.iter()
                    .flat_map(|t| [start, &end].map(|p| [p[0] + t[0], p[1] + t[1]])),
            );
            result.push(vec![swept]);
        }
    }
    merged(&result)
}

pub fn triangulate(shape: &[Contour]) -> Vec<[DVec2; 3]> {
    let convert = |contour: &Contour| -> Vec<LoopPoint> {
        contour
            .iter()
            .map(|&[x, y]| LoopPoint {
                uv: DVec2::new(x, y),
                pos: DVec3::new(x, y, 0.0),
            })
            .collect()
    };
    let Some((outer, holes)) = shape.split_first() else {
        return Vec::new();
    };
    let holes: Vec<_> = holes.iter().map(convert).collect();
    trim::triangulate(&convert(outer), &holes, DVec2::ONE, None)
        .into_iter()
        .map(|triangle| triangle.map(|point| point.truncate()))
        .collect()
}

/// Joins line segments to contours and closes them.
pub fn chain(segments: &[[DVec2; 2]]) -> Vec<Contour> {
    let key = |point: DVec2| {
        let rounded = (point * 1.0e5).round();
        (rounded.x as i64, rounded.y as i64)
    };
    let mut ends: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (index, segment) in segments.iter().enumerate() {
        for point in segment {
            ends.entry(key(*point)).or_default().push(index);
        }
    }
    // Open outlines have to be followed from one of their ends.
    let is_end = |point: DVec2| ends[&key(point)].len() == 1;
    let mut starts = Vec::new();
    for (index, &[a, b]) in segments.iter().enumerate() {
        if is_end(a) {
            starts.push((index, a, b));
        } else if is_end(b) {
            starts.push((index, b, a));
        }
    }
    starts.extend(segments.iter().enumerate().map(|(i, &[a, b])| (i, a, b)));

    let mut used = vec![false; segments.len()];
    let mut contours = Vec::new();
    for (start, first, mut last) in starts {
        if used[start] || key(first) == key(last) {
            continue;
        }
        used[start] = true;
        let mut contour = vec![first.to_array()];
        while key(last) != key(first) {
            contour.push(last.to_array());
            let next = ends[&key(last)].iter().copied().find(|&index| !used[index]);
            let Some(next) = next else {
                break;
            };
            used[next] = true;
            let [a, b] = segments[next];
            last = if key(a) == key(last) { b } else { a };
        }
        if contour.len() >= 3 {
            contours.push(contour);
        }
    }
    contours
}

struct Pen {
    contours: Vec<Contour>,
    offset: f64,
    steps: usize,
}

impl Pen {
    fn curve(&mut self, controls: &[[f32; 2]]) {
        let Some(&start) = self.contours.last().and_then(|contour| contour.last()) else {
            return;
        };
        let start = DVec2::from(start);
        let shift = DVec2::new(self.offset, 0.0);
        for step in 1..=self.steps {
            let t = step as f64 / self.steps as f64;
            let mut points = vec![start];
            points.extend(
                controls
                    .iter()
                    .map(|&[x, y]| DVec2::new(f64::from(x), f64::from(y)) + shift),
            );
            while points.len() > 1 {
                points = points.windows(2).map(|p| p[0].lerp(p[1], t)).collect();
            }
            self.push(points[0]);
        }
    }

    fn push(&mut self, point: DVec2) {
        if let Some(contour) = self.contours.last_mut() {
            contour.push(point.to_array());
        }
    }
}

impl OutlinePen for Pen {
    fn move_to(&mut self, x: f32, y: f32) {
        self.contours.push(Vec::new());
        self.line_to(x, y);
    }

    fn line_to(&mut self, x: f32, y: f32) {
        self.push(DVec2::new(f64::from(x) + self.offset, f64::from(y)));
    }

    fn quad_to(&mut self, cx: f32, cy: f32, x: f32, y: f32) {
        self.curve(&[[cx, cy], [x, y]]);
    }

    fn curve_to(&mut self, cx0: f32, cy0: f32, cx1: f32, cy1: f32, x: f32, y: f32) {
        self.curve(&[[cx0, cy0], [cx1, cy1], [x, y]]);
    }

    fn close(&mut self) {}
}

pub struct TextStyle<'a> {
    pub size: f64,
    pub spacing: f64,
    pub horizontal: &'a str,
    pub vertical: &'a str,
    pub steps: usize,
    pub bold: bool,
}

/// The default font of OpenSCAD or one with the same widths, if it is installed.
fn installed_font(bold: bool) -> Option<Vec<u8>> {
    const FILES: [[&str; 2]; 6] = [
        [
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
        ],
        [
            "/usr/share/fonts/liberation/LiberationSans-Regular.ttf",
            "/usr/share/fonts/liberation/LiberationSans-Bold.ttf",
        ],
        [
            "/usr/share/fonts/liberation-sans/LiberationSans-Regular.ttf",
            "/usr/share/fonts/liberation-sans/LiberationSans-Bold.ttf",
        ],
        [
            "/usr/share/fonts/liberation-sans-fonts/LiberationSans-Regular.ttf",
            "/usr/share/fonts/liberation-sans-fonts/LiberationSans-Bold.ttf",
        ],
        [
            "/System/Library/Fonts/Supplemental/Arial.ttf",
            "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
        ],
        [
            "C:\\Windows\\Fonts\\arial.ttf",
            "C:\\Windows\\Fonts\\arialbd.ttf",
        ],
    ];
    FILES
        .iter()
        .find_map(|files| std::fs::read(files[usize::from(bold)]).ok())
}

/// Outlines of a text. The font of the user interface is the fallback.
pub fn text(text: &str, style: &TextStyle<'_>) -> Shapes {
    let installed = installed_font(style.bold);
    let font = installed
        .as_deref()
        .and_then(|bytes| FontRef::new(bytes).ok())
        .or_else(|| FontRef::new(epaint_default_fonts::UBUNTU_LIGHT).ok());
    let Some(font) = font else {
        return Vec::new();
    };
    // OpenSCAD sizes are 1/72 of an inch at 100 dots per inch.
    let size = Size::new((style.size * 100.0 / 72.0) as f32);
    let glyphs = font.outline_glyphs();
    let metrics = font.glyph_metrics(size, LocationRef::default());
    let mut pen = Pen {
        contours: Vec::new(),
        offset: 0.0,
        steps: style.steps,
    };
    for char in text.chars() {
        let id = font.charmap().map(char).unwrap_or_default();
        if let Some(glyph) = glyphs.get(id) {
            let settings = DrawSettings::unhinted(size, LocationRef::default());
            let _ = glyph.draw(settings, &mut pen);
        }
        pen.offset += f64::from(metrics.advance_width(id).unwrap_or_default()) * style.spacing;
    }
    let x = match style.horizontal {
        "center" => -pen.offset / 2.0,
        "right" => -pen.offset,
        _ => 0.0,
    };
    let (low, high) = pen
        .contours
        .iter()
        .flatten()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), point| {
            (low.min(point[1]), high.max(point[1]))
        });
    let y = match style.vertical {
        "top" => -high,
        "center" => -(low + high) / 2.0,
        "bottom" => -low,
        _ => 0.0,
    };
    if pen.contours.is_empty() {
        return Vec::new();
    }
    let shapes =
        vec![pen.contours].overlay_as::<i64>(&NO_SHAPES, OverlayRule::Subject, FillRule::NonZero);
    transform(&shapes, &DAffine3::from_translation(DVec3::new(x, y, 0.0)))
}
