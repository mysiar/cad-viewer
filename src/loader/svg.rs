//! Loader for Scalable Vector Graphics (SVG), also compressed (SVGZ).
//!
//! The `usvg` library resolves styles, references, and texts, so that only
//! groups and paths are left. They become triangles here.

use super::painter::{triangles, Painter, Rgba, TOO_COMPLEX};
use super::scad::shape::{self as region, Contour, Shapes};
use crate::mesh::{RawMesh, Rgb};
use flate2::read::MultiGzDecoder;
use glam::{DAffine2, DMat2, DVec2};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay_rule::OverlayRule;
use std::collections::BTreeSet;
use std::f64::consts::TAU;
use std::io::Read as _;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use usvg::tiny_skia_path::{self, PathSegment, PathStroker};
use usvg::{fontdb, Group, ImageKind, Node, Paint, SpreadMethod};

/// One pixel is 1/96 of an inch.
const MILLIMETRES: f64 = 25.4 / 96.0;
const MAX_SIZE: u64 = 512 * 1024 * 1024;
const MAX_POINTS: usize = 10_000_000;
/// How far curves may be away from their lines, relative to the page and to the
/// curve itself.
const PAGE_TOLERANCE: f64 = 1.0 / 4000.0;
const PATH_TOLERANCE: f64 = 1.0 / 300.0;
/// Lines that are thinner than this part of the page are also shown as thin as
/// possible, so that they don't vanish.
const THIN: f64 = 0.0002;
const MAX_TILES: f64 = 4000.0;
const MAX_PERIODS: f64 = 200.0;
/// The number of rings in a radial gradient, and of the sides of each, if it is
/// as large as a quarter of the page.
const RINGS: f64 = 48.0;
const RING_SIDES: f64 = 96.0;
const WHITE: Rgb = [255; 3];
/// For drawings that would not be visible on white.
const DARK: Rgb = [45, 48, 56];

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, Option<String>), String> {
    let mut unpacked = Vec::new();
    let bytes = if bytes.starts_with(&[0x1f, 0x8b]) {
        MultiGzDecoder::new(bytes)
            .take(MAX_SIZE)
            .read_to_end(&mut unpacked)
            .map_err(|error| format!("Failed to unpack the SVG file: {error}"))?;
        &unpacked
    } else {
        bytes
    };
    let fonts = usvg::FontdbResolver::new(fonts);
    let linked_images = AtomicBool::new(false);
    let resolvers = usvg::Resolvers {
        image_href: usvg::ImageHrefResolver {
            // Images in other files are not shown, so they are not read.
            resolve_string: Box::new(|_, _, _| {
                linked_images.store(true, Ordering::Relaxed);
                None
            }),
            ..Default::default()
        },
        font: &fonts,
    };
    let options = usvg::Options {
        // Deep files would need too much of the stack.
        max_depth: 256,
        ..Default::default()
    };
    let tree = usvg::Tree::from_data(bytes, &options, &resolvers)
        .map_err(|error| format!("Failed to read the SVG file: {error}"))?;

    let page = DVec2::new(tree.size().width().into(), tree.size().height().into());
    let mut reader = Reader {
        painter: Painter::default(),
        page,
        missing: BTreeSet::new(),
        points: 0,
        light: true,
    };
    let context = Context {
        transform: DAffine2::IDENTITY,
        opacity: 1.0,
        clip: None,
    };
    reader.group(tree.root(), &context)?;
    if linked_images.load(Ordering::Relaxed) {
        reader.missing.insert("images");
    }
    let background = if reader.light { DARK } else { WHITE };
    let mesh = reader.painter.finish(background);
    let missing: Vec<&str> = reader.missing.into_iter().collect();
    let missing = missing.join(", ");
    if mesh.is_empty() {
        return Err(if missing.is_empty() {
            "The SVG file does not contain any visible shapes.".to_owned()
        } else {
            format!("The SVG file does not contain any shapes that can be shown, only {missing}.")
        });
    }
    let warning = (!missing.is_empty()).then(|| format!("not shown exactly: {missing}"));
    Ok((mesh, warning))
}

/// The installed fonts, with the one of the user interface as the last resort.
fn fonts() -> fontdb::Database {
    let mut fonts = fontdb::Database::new();
    fonts.load_system_fonts();
    let ours = fontdb::Source::Binary(std::sync::Arc::new(epaint_default_fonts::UBUNTU_LIGHT));
    let ours = fonts.load_font_source(ours).first().copied();
    let ours = ours.and_then(|id| Some(fonts.face(id)?.families.first()?.0.clone()));
    let has = |fonts: &fontdb::Database, family: fontdb::Family<'_>| {
        let query = fontdb::Query {
            families: &[family],
            ..Default::default()
        };
        fonts.query(&query).is_some()
    };
    let find = |fonts: &fontdb::Database, names: &[&str]| {
        let found = names
            .iter()
            .find(|name| has(fonts, fontdb::Family::Name(name)));
        found.map(|name| (*name).to_owned()).or(ours.clone())
    };
    if !has(&fonts, fontdb::Family::Serif) {
        let names = ["Liberation Serif", "DejaVu Serif", "Noto Serif"];
        if let Some(name) = find(&fonts, &names) {
            fonts.set_serif_family(name);
        }
    }
    if !has(&fonts, fontdb::Family::SansSerif) {
        let names = ["Liberation Sans", "DejaVu Sans", "Noto Sans"];
        if let Some(name) = find(&fonts, &names) {
            fonts.set_sans_serif_family(name);
        }
    }
    if !has(&fonts, fontdb::Family::Monospace) {
        let names = ["Liberation Mono", "DejaVu Sans Mono", "Noto Sans Mono"];
        if let Some(name) = find(&fonts, &names) {
            fonts.set_monospace_family(name);
        }
    }
    fonts
}

#[derive(Clone)]
struct Context {
    /// To the pixels of the page.
    transform: DAffine2,
    opacity: f64,
    clip: Option<Rc<Shapes>>,
}

struct Reader {
    painter: Painter,
    page: DVec2,
    /// What is not shown, or not exactly.
    missing: BTreeSet<&'static str>,
    points: usize,
    /// Whether everything so far is almost white.
    light: bool,
}

impl Reader {
    fn group(&mut self, group: &Group, parent: &Context) -> Result<(), String> {
        let mut context = parent.clone();
        context.transform *= affine(group.transform());
        // Shapes of a transparent group that cover each other are still visible.
        context.opacity *= f64::from(group.opacity().get());
        if context.opacity <= 0.0 {
            return Ok(());
        }
        if group.blend_mode() != usvg::BlendMode::Normal {
            self.missing.insert("blend modes");
        }
        if !group.filters().is_empty() {
            self.missing.insert("filters");
        }
        if let Some(clip) = group.clip_path() {
            let shapes = self.clip_path(clip, context.transform)?;
            self.restrict(&mut context, shapes);
        }
        if let Some(mask) = group.mask() {
            let shapes = self.mask(mask, context.transform)?;
            self.restrict(&mut context, shapes);
        }
        if context.clip.as_ref().is_some_and(|clip| clip.is_empty()) {
            return Ok(());
        }
        for node in group.children() {
            match node {
                Node::Group(group) => self.group(group, &context)?,
                Node::Text(text) => self.group(text.flattened(), &context)?,
                Node::Path(path) => self.path(path, &context)?,
                Node::Image(image) if !image.is_visible() => {}
                Node::Image(image) => match image.kind() {
                    ImageKind::SVG(tree) => self.group(tree.root(), &context)?,
                    _ => {
                        self.missing.insert("images");
                    }
                },
            }
        }
        Ok(())
    }

    fn restrict(&self, context: &mut Context, shapes: Shapes) {
        let outer = match &context.clip {
            Some(clip) => clip,
            None => &rectangle(DVec2::ZERO, self.page, DAffine2::IDENTITY),
        };
        let shapes = region::combine(&shapes, outer, OverlayRule::Intersect);
        context.clip = Some(Rc::new(shapes));
    }

    fn clip_path(&mut self, clip: &usvg::ClipPath, transform: DAffine2) -> Result<Shapes, String> {
        let mut shapes = Shapes::new();
        let inner = transform * affine(clip.transform());
        self.outlines(clip.root(), inner, None, &mut shapes)?;
        let shapes = region::merged(&shapes);
        let Some(outer) = clip.clip_path() else {
            return Ok(shapes);
        };
        let outer = self.clip_path(outer, transform)?;
        Ok(region::combine(&shapes, &outer, OverlayRule::Intersect))
    }

    /// The area where a mask is more visible than not.
    fn mask(&mut self, mask: &usvg::Mask, transform: DAffine2) -> Result<Shapes, String> {
        let mut shapes = Shapes::new();
        self.outlines(mask.root(), transform, Some(mask.kind()), &mut shapes)?;
        let rect = mask.rect();
        let min = DVec2::new(rect.left().into(), rect.top().into());
        let max = DVec2::new(rect.right().into(), rect.bottom().into());
        let shapes = region::combine(
            &region::merged(&shapes),
            &rectangle(min, max, transform),
            OverlayRule::Intersect,
        );
        let Some(outer) = mask.mask() else {
            return Ok(shapes);
        };
        let outer = self.mask(outer, transform)?;
        Ok(region::combine(&shapes, &outer, OverlayRule::Intersect))
    }

    /// Adds the shapes of a clip path or mask to others.
    fn outlines(
        &mut self,
        group: &Group,
        transform: DAffine2,
        mask: Option<usvg::MaskType>,
        shapes: &mut Shapes,
    ) -> Result<(), String> {
        let limit = match group.clip_path() {
            Some(clip) => Some(self.clip_path(clip, transform * affine(group.transform()))?),
            None => None,
        };
        let transform = transform * affine(group.transform());
        if mask.is_some() && (group.opacity().get() < 1.0 || group.mask().is_some()) {
            self.missing.insert("soft masks");
        }
        for node in group.children() {
            let path = match node {
                Node::Group(group) => {
                    self.outlines(group, transform, mask, shapes)?;
                    continue;
                }
                Node::Text(text) => {
                    self.outlines(text.flattened(), transform, mask, shapes)?;
                    continue;
                }
                Node::Image(_) => {
                    self.missing.insert("soft masks");
                    continue;
                }
                Node::Path(path) if path.is_visible() => path,
                Node::Path(_) => continue,
            };
            let mut add = |reader: &mut Self, part: Shapes, paint: Option<(&Paint, f32)>| {
                let visible = match (mask, paint) {
                    (Some(kind), Some((paint, opacity))) => reader.masked(kind, paint, opacity),
                    _ => true,
                };
                let part = match &limit {
                    Some(limit) => region::combine(&part, limit, OverlayRule::Intersect),
                    None => part,
                };
                if visible {
                    shapes.extend(part);
                } else if !shapes.is_empty() {
                    *shapes = region::combine(shapes, &part, OverlayRule::Difference);
                }
            };
            if let Some(fill) = path.fill() {
                let contours = self.contours(path.data(), transform)?;
                let part = region::resolved(contours, rule(fill.rule()), None);
                add(self, part, Some((fill.paint(), fill.opacity().get())));
            }
            if let (Some(stroke), Some(_)) = (path.stroke(), mask) {
                if let Some((outline, _)) = stroked(path.data(), stroke, transform) {
                    let contours = self.contours(&outline, transform)?;
                    let part = region::resolved(contours, FillRule::NonZero, None);
                    add(self, part, Some((stroke.paint(), stroke.opacity().get())));
                }
            }
        }
        Ok(())
    }

    /// Whether a part of a mask shows what is behind it.
    fn masked(&mut self, kind: usvg::MaskType, paint: &Paint, opacity: f32) -> bool {
        let value = match (kind, paint) {
            (usvg::MaskType::Alpha, Paint::Color(_)) => f64::from(opacity),
            (_, Paint::Color(color)) => {
                f64::from(opacity) * luminance([color.red, color.green, color.blue])
            }
            _ => {
                self.missing.insert("soft masks");
                return true;
            }
        };
        if value > 0.02 && value < 0.98 {
            self.missing.insert("soft masks");
        }
        value >= 0.5
    }

    fn path(&mut self, path: &usvg::Path, context: &Context) -> Result<(), String> {
        if !path.is_visible() {
            return Ok(());
        }
        let stroke_first = path.paint_order() == usvg::PaintOrder::StrokeAndFill;
        for stroke in [stroke_first, !stroke_first] {
            if !stroke {
                if let Some(fill) = path.fill() {
                    let contours = self.contours(path.data(), context.transform)?;
                    let shapes = self.visible(contours, rule(fill.rule()), context);
                    self.paint(&shapes, fill.paint(), fill.opacity().get(), context)?;
                }
            } else if let Some(stroke) = path.stroke() {
                self.stroke(path.data(), stroke, context)?;
            }
        }
        Ok(())
    }

    fn stroke(
        &mut self,
        path: &tiny_skia_path::Path,
        stroke: &usvg::Stroke,
        context: &Context,
    ) -> Result<(), String> {
        let Some((outline, center)) = stroked(path, stroke, context.transform) else {
            return Ok(());
        };
        let contours = self.contours(&outline, context.transform)?;
        let shapes = self.visible(contours, FillRule::NonZero, context);
        let opacity = stroke.opacity().get();
        self.paint(&shapes, stroke.paint(), opacity, context)?;

        let scale = context.transform.matrix2.determinant().abs().sqrt();
        let width = f64::from(stroke.width().get()) * scale;
        let alpha = context.opacity * f64::from(opacity);
        if let (Paint::Color(color), None, true, true) = (
            stroke.paint(),
            &context.clip,
            alpha >= 1.0,
            width < self.page.max_element() * THIN,
        ) {
            let color = [color.red, color.green, color.blue, 255];
            let page = self.page;
            let inside = |point: &DVec2| point.cmpge(DVec2::ZERO).all() && point.cmple(page).all();
            for line in self.lines(&center, context.transform)? {
                if line.iter().all(inside) {
                    let line: Vec<DVec2> = line.into_iter().map(placed).collect();
                    self.painter.line(&line, 0.0, color)?;
                }
            }
        }
        Ok(())
    }

    /// The part of a shape that is on the page and not clipped.
    fn visible(&self, contours: Vec<Contour>, rule: FillRule, context: &Context) -> Shapes {
        if let Some(clip) = &context.clip {
            return region::resolved(contours, rule, Some(clip));
        }
        let (min, max) = bounds(contours.iter().flatten().copied());
        if min.cmpge(DVec2::ZERO).all() && max.cmple(self.page).all() {
            return region::resolved(contours, rule, None);
        }
        let page = rectangle(DVec2::ZERO, self.page, DAffine2::IDENTITY);
        region::resolved(contours, rule, Some(&page))
    }

    fn paint(
        &mut self,
        shapes: &Shapes,
        paint: &Paint,
        opacity: f32,
        context: &Context,
    ) -> Result<(), String> {
        let opacity = f64::from(opacity) * context.opacity;
        if shapes.is_empty() || opacity <= 0.0 {
            return Ok(());
        }
        let color = |color: usvg::Color, alpha: f32| {
            glam::DVec4::from([color.red, color.green, color.blue, 255].map(f64::from))
                * glam::DVec4::new(1.0, 1.0, 1.0, opacity * f64::from(alpha))
        };
        let (gradient, axis) = match paint {
            Paint::Color(value) => return self.fill(shapes, bytes(color(*value, 1.0))),
            Paint::Pattern(pattern) => return self.pattern(shapes, pattern, opacity, context),
            Paint::LinearGradient(linear) => {
                let start = DVec2::new(linear.x1().into(), linear.y1().into());
                let end = DVec2::new(linear.x2().into(), linear.y2().into());
                (&***linear, Axis::Line { start, end })
            }
            Paint::RadialGradient(radial) => {
                let start = DVec2::new(radial.fx().into(), radial.fy().into());
                let end = DVec2::new(radial.cx().into(), radial.cy().into());
                let radii = [radial.fr().get().into(), radial.r().get().into()];
                (&***radial, Axis::Circles { start, end, radii })
            }
        };
        let stops: Vec<_> = gradient
            .stops()
            .iter()
            .map(|stop| {
                let value = color(stop.color(), stop.opacity().get());
                (f64::from(stop.offset().get()), value)
            })
            .collect();
        let (Some(&first), Some(&last)) = (stops.first(), stops.last()) else {
            return Ok(());
        };
        let transform = context.transform * affine(gradient.transform());
        let inverse = transform.inverse();
        let (min, max) = bounds(shapes.iter().flatten().flatten().copied());
        let corners = [min, max, DVec2::new(min.x, max.y), DVec2::new(max.x, min.y)];
        let corners = corners.map(|corner| inverse.transform_point2(corner));
        let position = |point: DVec2| axis.position(inverse.transform_point2(point));
        let range = corners.iter().map(|corner| axis.position(*corner));
        let (mut low, high) = range.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), t| {
            (low.min(t), high.max(t))
        });
        if matches!(axis, Axis::Circles { .. }) {
            low = 0.0;
        }
        if !inverse.is_finite() || !low.is_finite() || !high.is_finite() {
            return self.fill(shapes, bytes(last.1));
        }

        // Small gradients don't need as many triangles.
        let detail = (max - min).max_element() / self.page.max_element() * 4.0;
        let detail = detail.clamp(0.1, 1.0);
        let sides = (RING_SIDES * detail.sqrt()).ceil() as u32;

        // The positions where colours begin and end.
        let mut bands = Vec::new();
        let spread = gradient.spread_method();
        let periods = if spread == SpreadMethod::Pad {
            bands.push(((f64::NEG_INFINITY, first.1), first));
            0..1
        } else if high - low > MAX_PERIODS {
            self.missing.insert("gradients");
            0..1
        } else {
            low.floor() as i64..high.ceil() as i64
        };
        for period in periods {
            let offset = period as f64;
            let mirrored = spread == SpreadMethod::Reflect && period.rem_euclid(2) == 1;
            let mut stops = stops.clone();
            if spread != SpreadMethod::Pad {
                stops.insert(0, (0.0, first.1));
                stops.push((1.0, last.1));
            }
            if mirrored {
                stops.reverse();
                stops.iter_mut().for_each(|stop| stop.0 = 1.0 - stop.0);
            }
            for ends in stops.windows(2) {
                let (start, end) = (ends[0], ends[1]);
                let steps = match axis {
                    Axis::Line { .. } => 1.0,
                    Axis::Circles { .. } => ((end.0 - start.0) * RINGS * detail).ceil().max(1.0),
                };
                let at = |step: f64| {
                    let t = step / steps;
                    (
                        offset + start.0 + (end.0 - start.0) * t,
                        start.1.lerp(end.1, t),
                    )
                };
                bands.extend((0..steps as u32).map(|i| (at(i.into()), at(f64::from(i) + 1.0))));
            }
        }
        if spread == SpreadMethod::Pad {
            bands.push((last, (f64::INFINITY, last.1)));
        }

        for (start, end) in bands {
            if end.0 <= start.0 || end.0 < low || start.0 > high {
                continue;
            }
            let part = if start.0 <= low && end.0 >= high && matches!(axis, Axis::Line { .. }) {
                shapes.clone()
            } else {
                let band = axis.band(
                    start.0.max(low - 1.0),
                    end.0.min(high + 1.0),
                    &corners,
                    sides,
                );
                let band: Vec<Contour> = band
                    .iter()
                    .map(|contour| {
                        let points = contour.iter().map(|p| transform.transform_point2(*p));
                        points.map(|point| point.to_array()).collect()
                    })
                    .collect();
                region::resolved(band, FillRule::EvenOdd, Some(shapes))
            };
            let triangles = self.triangles(&part)?;
            let blend = |point: DVec2| {
                if !start.0.is_finite() {
                    return bytes(end.1);
                }
                if !end.0.is_finite() {
                    return bytes(start.1);
                }
                let t = (position(placed_back(point)) - start.0) / (end.0 - start.0);
                bytes(start.1.lerp(end.1, t.clamp(0.0, 1.0)))
            };
            self.light &= is_almost_white(bytes(start.1)) && is_almost_white(bytes(end.1));
            self.painter.blend(&triangles, blend)?;
        }
        Ok(())
    }

    fn pattern(
        &mut self,
        shapes: &Shapes,
        pattern: &usvg::Pattern,
        opacity: f64,
        context: &Context,
    ) -> Result<(), String> {
        let transform = context.transform * affine(pattern.transform());
        let inverse = transform.inverse();
        let rect = pattern.rect();
        let origin = DVec2::new(rect.x().into(), rect.y().into());
        let size = DVec2::new(rect.width().into(), rect.height().into());
        let points = shapes.iter().flatten().flatten();
        let (min, max) = bounds(points.map(|point| {
            let point = inverse.transform_point2(DVec2::from(*point));
            ((point - origin) / size).to_array()
        }));
        let (min, max) = (min.floor(), max.ceil());
        let tiles = (max - min).element_product();
        // This is also wrong if it is no number.
        if !(tiles > 0.0 && tiles <= MAX_TILES) {
            self.missing.insert("patterns");
            return Ok(());
        }
        for y in min.y as i64..max.y as i64 {
            for x in min.x as i64..max.x as i64 {
                let corner = origin + DVec2::new(x as f64, y as f64) * size;
                let tile = rectangle(corner, corner + size, transform);
                let clip = region::combine(shapes, &tile, OverlayRule::Intersect);
                let context = Context {
                    transform: transform * DAffine2::from_translation(corner),
                    opacity,
                    clip: Some(Rc::new(clip)),
                };
                self.group(pattern.root(), &context)?;
            }
        }
        Ok(())
    }

    fn fill(&mut self, shapes: &Shapes, color: Rgba) -> Result<(), String> {
        self.light &= is_almost_white(color);
        let triangles = self.triangles(shapes)?;
        self.painter.fill(&triangles, color)
    }

    fn triangles(&mut self, shapes: &Shapes) -> Result<Vec<DVec2>, String> {
        let points: Vec<DVec2> = triangles(shapes).into_iter().map(placed).collect();
        self.count(points.len())?;
        Ok(points)
    }

    fn count(&mut self, points: usize) -> Result<(), String> {
        self.points += points;
        if self.points > MAX_POINTS {
            return Err(TOO_COMPLEX.to_owned());
        }
        Ok(())
    }

    fn contours(
        &mut self,
        path: &tiny_skia_path::Path,
        transform: DAffine2,
    ) -> Result<Vec<Contour>, String> {
        let lines = self.lines(path, transform)?;
        let contour = |line: Vec<DVec2>| line.iter().map(|point| point.to_array()).collect();
        Ok(lines.into_iter().map(contour).collect())
    }

    /// The lines of a path on the page.
    fn lines(
        &mut self,
        path: &tiny_skia_path::Path,
        transform: DAffine2,
    ) -> Result<Vec<Vec<DVec2>>, String> {
        let point = |point: tiny_skia_path::Point| {
            transform.transform_point2(DVec2::new(point.x.into(), point.y.into()))
        };
        let (min, max) = bounds(path.points().iter().map(|p| point(*p).to_array()));
        let size = (max - min).max_element();
        if !size.is_finite() {
            return Ok(Vec::new());
        }
        let tolerance = (self.page.max_element() * PAGE_TOLERANCE).min(size * PATH_TOLERANCE);
        // The distance between a curve and its lines depends on how it bends.
        let steps = |bend: f64| (bend / tolerance).sqrt().ceil().clamp(1.0, 200.0) as u32;
        let bend = |a: DVec2, b: DVec2, c: DVec2| (a - 2.0 * b + c).length();
        let mut lines: Vec<Vec<DVec2>> = Vec::new();
        let mut line: Vec<DVec2> = Vec::new();
        for segment in path.segments() {
            let last = line.last().copied().unwrap_or_default();
            match segment {
                PathSegment::MoveTo(a) => {
                    lines.push(std::mem::replace(&mut line, vec![point(a)]));
                }
                PathSegment::LineTo(a) => line.push(point(a)),
                PathSegment::QuadTo(a, b) => {
                    let (a, b) = (point(a), point(b));
                    let steps = steps(bend(last, a, b) * 0.25);
                    line.extend((1..=steps).map(|step| {
                        let t = f64::from(step) / f64::from(steps);
                        last.lerp(a, t).lerp(a.lerp(b, t), t)
                    }));
                }
                PathSegment::CubicTo(a, b, c) => {
                    let (a, b, c) = (point(a), point(b), point(c));
                    let steps = steps(bend(last, a, b).max(bend(a, b, c)) * 0.75);
                    line.extend((1..=steps).map(|step| {
                        let t = f64::from(step) / f64::from(steps);
                        let (ab, bc) = (last.lerp(a, t), a.lerp(b, t));
                        let cd = b.lerp(c, t);
                        ab.lerp(bc, t).lerp(bc.lerp(cd, t), t)
                    }));
                }
                // The next command continues at the beginning.
                PathSegment::Close => {
                    let first = line.first().copied();
                    line.extend(first);
                    lines.push(std::mem::take(&mut line));
                    line.extend(first);
                }
            }
        }
        lines.push(line);
        lines.retain(|line| line.len() > 1);
        self.count(lines.iter().map(Vec::len).sum())?;
        Ok(lines)
    }
}

/// Where the colours of a gradient are.
enum Axis {
    Line {
        start: DVec2,
        end: DVec2,
    },
    /// Circles that move and grow from the start to the end.
    Circles {
        start: DVec2,
        end: DVec2,
        radii: [f64; 2],
    },
}

impl Axis {
    /// The position in the gradient, with 0 at the start and 1 at the end.
    fn position(&self, point: DVec2) -> f64 {
        match *self {
            Self::Line { start, end } => {
                let direction = end - start;
                (point - start).dot(direction) / direction.length_squared()
            }
            Self::Circles { start, end, radii } => {
                // The largest circle through the point.
                let (to_end, to_point) = (end - start, point - start);
                let growth = radii[1] - radii[0];
                let a = to_end.length_squared() - growth * growth;
                let b = to_point.dot(to_end) + radii[0] * growth;
                let c = to_point.length_squared() - radii[0] * radii[0];
                if a.abs() < 1.0e-12 * growth * growth {
                    return c / (2.0 * b);
                }
                let root = (b * b - a * c).max(0.0).sqrt();
                ((b + root) / a).max((b - root) / a)
            }
        }
    }

    /// The outlines of an area between two positions around some points.
    fn band(&self, from: f64, to: f64, points: &[DVec2], sides: u32) -> Vec<Vec<DVec2>> {
        match *self {
            Self::Line { start, end } => {
                let direction = end - start;
                let side = direction.perp();
                let reach = points
                    .iter()
                    .map(|point| ((*point - start).dot(side) / side.length_squared()).abs() + 1.0);
                let side = side * reach.fold(1.0, f64::max);
                let (a, b) = (start + direction * from, start + direction * to);
                vec![vec![a - side, b - side, b + side, a + side]]
            }
            Self::Circles { start, end, radii } => {
                let circle = |t: f64| {
                    let (center, radius) =
                        (start.lerp(end, t), radii[0] + (radii[1] - radii[0]) * t);
                    let angles = (0..sides).map(|i| TAU * f64::from(i) / f64::from(sides));
                    let points = angles.map(|a| center + DVec2::from_angle(a) * radius.max(0.0));
                    points.collect()
                };
                let mut band = vec![circle(to)];
                if from >= 0.0 {
                    band.push(circle(from));
                }
                band
            }
        }
    }
}

fn affine(transform: usvg::Transform) -> DAffine2 {
    let x = DVec2::new(transform.sx.into(), transform.ky.into());
    let y = DVec2::new(transform.kx.into(), transform.sy.into());
    let origin = DVec2::new(transform.tx.into(), transform.ty.into());
    DAffine2::from_mat2_translation(DMat2::from_cols(x, y), origin)
}

/// From the pixels of the page, where y points down, to millimetres.
fn placed(point: DVec2) -> DVec2 {
    DVec2::new(point.x, -point.y) * MILLIMETRES
}

fn placed_back(point: DVec2) -> DVec2 {
    DVec2::new(point.x, -point.y) / MILLIMETRES
}

fn rule(rule: usvg::FillRule) -> FillRule {
    match rule {
        usvg::FillRule::NonZero => FillRule::NonZero,
        usvg::FillRule::EvenOdd => FillRule::EvenOdd,
    }
}

/// The outline of a wide line, and the line itself with its dashes.
fn stroked(
    path: &tiny_skia_path::Path,
    stroke: &usvg::Stroke,
    transform: DAffine2,
) -> Option<(tiny_skia_path::Path, tiny_skia_path::Path)> {
    let matrix = transform.matrix2.as_mat2();
    let scale = PathStroker::compute_resolution_scale(&usvg::Transform::from_row(
        matrix.x_axis.x,
        matrix.x_axis.y,
        matrix.y_axis.x,
        matrix.y_axis.y,
        0.0,
        0.0,
    ));
    let style = stroke.to_tiny_skia();
    let center = match &style.dash {
        Some(dash) => path.dash(dash, scale)?,
        None => path.clone(),
    };
    // Round parts should look good after zooming in.
    let outline = center.stroke(&style, scale * 4.0)?;
    Some((outline, center))
}

fn rectangle(min: DVec2, max: DVec2, transform: DAffine2) -> Shapes {
    let corners = [min, DVec2::new(max.x, min.y), max, DVec2::new(min.x, max.y)];
    let corners = corners.map(|corner| transform.transform_point2(corner).to_array());
    region::from_contours(vec![corners.to_vec()])
}

fn bounds(points: impl Iterator<Item = [f64; 2]>) -> (DVec2, DVec2) {
    points.map(DVec2::from).fold(
        (DVec2::INFINITY, DVec2::NEG_INFINITY),
        |(min, max), point| (min.min(point), max.max(point)),
    )
}

fn bytes(color: glam::DVec4) -> Rgba {
    color.to_array().map(|value| value.round() as u8)
}

fn luminance([red, green, blue]: Rgb) -> f64 {
    (0.2126 * f64::from(red) + 0.7152 * f64::from(green) + 0.0722 * f64::from(blue)) / 255.0
}

fn is_almost_white([red, green, blue, alpha]: Rgba) -> bool {
    alpha < 13 || luminance([red, green, blue]) > 0.9
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    /// A drawing with a page of 100 x 100 mm and units of one millimetre.
    fn load(content: &str) -> Result<(RawMesh, Option<String>), String> {
        let head = r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="100mm""#;
        parse(format!(r#"{head} viewBox="0 0 100 100">{content}</svg>"#).as_bytes())
    }

    fn mesh(content: &str) -> RawMesh {
        let (mesh, warning) = load(content).unwrap();
        assert_eq!(warning, None, "{content}");
        mesh
    }

    /// The colour at a point of the page, with all layers on top of each other.
    fn look(mesh: &RawMesh, x: f32, y: f32) -> Rgb {
        let painting = mesh.painting.as_ref().unwrap();
        let point = Vec3::new(x, -y, 0.0);
        let mut color = painting.background.map(f32::from);
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|index| mesh.vertices[index as usize]);
            let area = |a: Vec3, b: Vec3, c: Vec3| (b - a).cross(c - a).z;
            let parts = [area(b, c, point), area(c, a, point), area(a, b, point)];
            let parts = parts.map(|part| part / area(a, b, c));
            if parts.iter().any(|part| *part < 0.0) {
                continue;
            }
            let value = |channel: usize| {
                let corner = |i: usize| {
                    f32::from(painting.paints[triangle[i] as usize].color[channel]) * parts[i]
                };
                corner(0) + corner(1) + corner(2)
            };
            let alpha = value(3) / 255.0;
            for (channel, old) in color.iter_mut().enumerate() {
                *old += (value(channel) - *old) * alpha;
            }
        }
        color.map(|value| value.round() as u8)
    }

    #[track_caller]
    fn check(content: &str, points: &[(f32, f32, Rgb)]) {
        let mesh = mesh(content);
        for &(x, y, expected) in points {
            let color = look(&mesh, x, y);
            let same = color.iter().zip(expected).all(|(a, b)| a.abs_diff(b) <= 3);
            assert!(same, "{color:?} at {x}, {y} instead of {expected:?}");
        }
    }

    const RED: Rgb = [255, 0, 0];
    const BLUE: Rgb = [0, 0, 255];

    #[test]
    fn loads_example() {
        let bytes = std::fs::read("tests/fixtures/example.svg").unwrap();
        let (mesh, warning) = parse(&bytes).unwrap();
        assert_eq!(warning, None);
        let points = || mesh.vertices.iter().copied();
        let min = points().reduce(Vec3::min).unwrap();
        let max = points().reduce(Vec3::max).unwrap();
        // The frame of the page.
        assert!(min.distance(Vec3::new(1.0, -59.0, 0.0)) < 0.01, "{min}");
        assert!(max.distance(Vec3::new(89.0, -1.0, 0.0)) < 0.01, "{max}");
        assert_eq!(mesh.painting.unwrap().background, WHITE);
    }

    #[test]
    fn fills_shapes_in_order() {
        check(
            r##"<style>.a { fill: #f00 }</style>
            <rect class="a" x="10" y="10" width="40" height="40"/>
            <path d="M30 30h40v40h-40zM40 40h20v20h-20z" fill="blue" fill-rule="evenodd"/>"##,
            &[
                (20.0, 20.0, RED),
                (35.0, 35.0, BLUE),
                (45.0, 45.0, RED),
                (55.0, 55.0, WHITE),
                (80.0, 80.0, WHITE),
            ],
        );
        // Both circles have the same direction, so there is no hole.
        let circles =
            "M10 50a40 40 0 1 1 80 0a40 40 0 1 1-80 0zM30 50a20 20 0 1 1 40 0a20 20 0 1 1-40 0z";
        check(
            &format!(r#"<path d="{circles}" fill="red"/>"#),
            &[(50.0, 51.0, RED), (12.0, 12.0, WHITE), (50.0, 88.0, RED)],
        );
    }

    #[test]
    fn draws_strokes() {
        check(
            r#"<path d="M10 20H90" stroke="red" stroke-width="10" stroke-dasharray="20 10"/>
            <circle cx="50" cy="70" r="20" fill="none" stroke="blue" stroke-width="4"/>"#,
            &[
                (15.0, 23.0, RED),
                (35.0, 20.0, WHITE),
                (45.0, 17.0, RED),
                (50.0, 51.0, BLUE),
                (50.0, 70.0, WHITE),
            ],
        );
        // An outline that touches itself has holes on both sides.
        check(
            r#"<path d="M20 20H50V50H80V80H50V50H20z" fill="none" stroke="red" stroke-width="4"/>"#,
            &[
                (35.0, 35.0, WHITE),
                (65.0, 65.0, WHITE),
                (35.0, 65.0, WHITE),
                (20.5, 35.0, RED),
            ],
        );
        // Very thin lines are also shown as lines.
        let thin = mesh(r#"<path d="M0 0L50 50" stroke="red" stroke-width="0.01"/>"#);
        assert_eq!(thin.lines.len(), 1);
    }

    #[test]
    fn mixes_transparent_colors() {
        check(
            r#"<rect width="60" height="60" fill="red"/>
            <g opacity="0.5"><rect x="30" width="60" height="60" fill="blue" fill-opacity="0.5"/></g>
            <path d="M10 80H50V90H20V70" fill="none" stroke="blue" stroke-opacity="0.5" stroke-width="6"/>"#,
            &[
                (20.0, 20.0, RED),
                (50.0, 20.0, [191, 0, 64]),
                (80.0, 20.0, [191, 191, 255]),
                // Where the line crosses itself.
                (21.1, 80.4, [127, 127, 255]),
            ],
        );
    }

    #[test]
    fn shows_gradients() {
        let stops =
            r#"<stop offset="0.2" stop-color="red"/><stop offset="0.8" stop-color="blue"/>"#;
        check(
            &format!(
                r#"<linearGradient id="a">{stops}</linearGradient>
                <rect width="100" height="40" fill="url(#a)"/>
                <radialGradient id="b" cx="50" cy="70" r="25" gradientUnits="userSpaceOnUse">{stops}</radialGradient>
                <rect y="40" width="100" height="60" fill="url(#b)"/>"#
            ),
            &[
                (10.0, 20.0, RED),
                (50.0, 20.0, [128, 0, 128]),
                (65.0, 20.0, [64, 0, 191]),
                (90.0, 20.0, BLUE),
                (51.0, 71.0, RED),
                (62.5, 70.0, [128, 0, 128]),
                (90.0, 90.0, BLUE),
            ],
        );
        for (spread, color) in [("reflect", [64, 0, 191]), ("repeat", [191, 0, 64])] {
            check(
                &format!(
                    r#"<linearGradient id="a" x2="0.4" spreadMethod="{spread}">
                    <stop stop-color="red"/><stop offset="1" stop-color="blue"/></linearGradient>
                    <rect width="100" height="40" fill="url(#a)"/>"#
                ),
                &[(20.0, 20.0, [128, 0, 128]), (50.0, 20.0, color)],
            );
        }
    }

    #[test]
    fn repeats_patterns() {
        check(
            r#"<pattern id="a" x="5" width="20" height="20" patternUnits="userSpaceOnUse">
            <rect width="10" height="10" fill="red"/></pattern>
            <rect x="5" width="60" height="60" fill="url(#a)"/>"#,
            &[
                (10.0, 5.0, RED),
                (20.0, 5.0, WHITE),
                (50.0, 45.0, RED),
                (70.0, 5.0, WHITE),
            ],
        );
    }

    #[test]
    fn clips_shapes() {
        check(
            r#"<clipPath id="a"><circle cx="30" cy="30" r="20"/></clipPath>
            <mask id="b"><rect x="50" y="50" width="40" height="40" fill="white"/>
            <rect x="60" y="60" width="20" height="20"/></mask>
            <rect width="100" height="100" fill="red" clip-path="url(#a)"/>
            <rect width="100" height="100" fill="blue" mask="url(#b)"/>"#,
            &[
                (30.0, 30.0, RED),
                (12.0, 12.0, WHITE),
                (55.0, 55.0, BLUE),
                (70.0, 70.0, WHITE),
            ],
        );
        // Everything outside of the page is invisible.
        let large = mesh(r#"<circle cx="100" cy="100" r="500"/>"#);
        assert!(large.vertices.iter().all(|v| v.x > -0.01 && v.x < 100.01));
    }

    #[test]
    fn shows_texts() {
        let text = mesh(r#"<text x="10" y="50" font-size="20">Text</text>"#);
        assert!(text.triangles.len() > 20);
        assert!(text
            .vertices
            .iter()
            .all(|v| v.x > 9.0 && v.y > -56.0 && v.y < -30.0));
    }

    #[test]
    fn uses_dark_background_for_white_shapes() {
        let white = mesh(r#"<rect width="9" height="9" fill="white"/>"#);
        assert_eq!(white.painting.unwrap().background, DARK);
    }

    #[test]
    fn mentions_missing_parts() {
        let (_, warning) = load(
            r#"<filter id="a"><feGaussianBlur stdDeviation="2"/></filter>
            <rect width="9" height="9" filter="url(#a)"/><image href="other.png" width="9" height="9"/>"#,
        )
        .unwrap();
        assert_eq!(warning.unwrap(), "not shown exactly: filters, images");
    }

    #[test]
    fn rejects_other_files() {
        for data in [&b""[..], b"solid a", b"<html/>", b"<svg", &[0x1f, 0x8b, 0]] {
            assert!(parse(data).is_err());
        }
        assert!(load("").unwrap_err().contains("any visible shapes"));
        let deep = format!(
            "{}{}",
            r#"<g opacity="0.9">"#.repeat(9999),
            "</g>".repeat(9999)
        );
        assert!(load(&deep).is_err());
        let allowed = [r#"<g opacity="0.99">"#.repeat(200), "</g>".repeat(200)];
        mesh(&allowed.join(r#"<rect width="9" height="9"/>"#));
    }

    #[test]
    fn unpacks_files() {
        use std::io::Write as _;
        let mut packed = flate2::write::GzEncoder::new(Vec::new(), Default::default());
        let bytes = std::fs::read("tests/fixtures/example.svg").unwrap();
        packed.write_all(&bytes).unwrap();
        let (mesh, _) = parse(&packed.finish().unwrap()).unwrap();
        assert!(!mesh.is_empty());
    }
}
