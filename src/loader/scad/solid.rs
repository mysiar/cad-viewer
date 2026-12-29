//! Three-dimensional solids: primitives, extrusions, and Boolean operations.
//!
//! A solid is a closed set of convex polygons. Unions stay lists of solids that
//! may overlap, because the difference and the intersection of such lists can be
//! calculated solid by solid. Only those two operations have to cut polygons.

use super::shape::{self, Contour, Shapes};
use glam::{DAffine3, DVec2, DVec3};
use std::collections::HashMap;
use std::rc::Rc;
use std::time::Instant;

/// Distance below which a point is on a plane.
const EPSILON: f64 = 1.0e-7;
const MAX_POLYGONS: usize = 4_000_000;

pub type Solids = Vec<Rc<Solid>>;

#[derive(Clone, Debug)]
pub struct Polygon {
    pub points: Vec<DVec3>,
    normal: DVec3,
    distance: f64,
}

impl Polygon {
    /// Returns `None` for a polygon without an area.
    pub fn new(mut points: Vec<DVec3>) -> Option<Self> {
        points.dedup();
        while points.len() > 1 && points.first() == points.last() {
            points.pop();
        }
        if points.len() < 3 {
            return None;
        }
        let origin = points[0];
        let normal = points
            .windows(2)
            .map(|pair| (pair[0] - origin).cross(pair[1] - origin))
            .sum::<DVec3>()
            .try_normalize()?;
        Some(Self {
            distance: normal.dot(origin),
            normal,
            points,
        })
    }

    fn flipped(mut self) -> Self {
        self.points.reverse();
        self.normal = -self.normal;
        self.distance = -self.distance;
        self
    }
}

pub struct Solid {
    pub polygons: Vec<Polygon>,
    min: DVec3,
    max: DVec3,
    /// Whether the solid is known to be convex.
    convex: bool,
}

impl Solid {
    fn new(polygons: Vec<Polygon>, convex: bool) -> Option<Rc<Self>> {
        if polygons.is_empty() {
            return None;
        }
        let (min, max) = bounds(polygons.iter().flat_map(|polygon| &polygon.points));
        Some(Rc::new(Self {
            polygons,
            min,
            max,
            convex,
        }))
    }

    /// Builds a solid from faces that point outwards and may be concave.
    pub fn from_faces(faces: impl IntoIterator<Item = Vec<DVec3>>) -> Option<Rc<Self>> {
        let mut polygons = Vec::new();
        for face in faces {
            polygons.extend(convex_parts(face));
        }
        // Convex if no corner is in front of any face.
        let convex = polygons.len() <= 1_000 && {
            polygons.iter().all(|face: &Polygon| {
                polygons
                    .iter()
                    .flat_map(|other| &other.points)
                    .all(|point| face.normal.dot(*point) - face.distance < EPSILON)
            })
        };
        Self::new(polygons, convex)
    }

    fn apart(&self, min: DVec3, max: DVec3) -> bool {
        (self.min - EPSILON).cmpgt(max).any() || (self.max + EPSILON).cmplt(min).any()
    }

    pub fn points(&self) -> impl Iterator<Item = DVec3> + '_ {
        self.polygons.iter().flat_map(|p| p.points.iter().copied())
    }

    pub fn bounds(&self) -> (DVec3, DVec3) {
        (self.min, self.max)
    }
}

fn bounds<'a>(points: impl Iterator<Item = &'a DVec3>) -> (DVec3, DVec3) {
    points.fold(
        (DVec3::INFINITY, DVec3::NEG_INFINITY),
        |(min, max), point| (min.min(*point), max.max(*point)),
    )
}

/// Splits a face into triangles unless it is flat and convex.
fn convex_parts(face: Vec<DVec3>) -> Vec<Polygon> {
    let Some(polygon) = Polygon::new(face) else {
        return Vec::new();
    };
    let points = &polygon.points;
    let count = points.len();
    if count == 3 {
        return vec![polygon];
    }
    let flat = points
        .iter()
        .all(|point| (polygon.normal.dot(*point) - polygon.distance).abs() < EPSILON);
    let convex = (0..count).all(|index| {
        let [a, b, c] = [0, 1, 2].map(|step| points[(index + step) % count]);
        (b - a).cross(c - b).dot(polygon.normal) >= 0.0
    });
    if flat && convex {
        return vec![polygon];
    }
    let u = polygon.normal.any_orthonormal_vector();
    let v = polygon.normal.cross(u);
    let outline: Contour = points.iter().map(|p| [p.dot(u), p.dot(v)]).collect();
    let mut positions: HashMap<[u64; 2], DVec3> = HashMap::new();
    for (key, point) in outline.iter().zip(points) {
        positions.insert(key.map(f64::to_bits), *point);
    }
    shape::triangulate(&[outline])
        .into_iter()
        .filter_map(|triangle| {
            let corner = |p: DVec2| positions.get(&p.to_array().map(f64::to_bits)).copied();
            let [a, b, c] = triangle.map(corner);
            Polygon::new(vec![a?, b?, c?])
        })
        .collect()
}

pub fn transform(solids: &Solids, matrix: &DAffine3) -> Solids {
    let mirrored = matrix.matrix3.determinant() < 0.0;
    solids
        .iter()
        .filter_map(|solid| {
            let polygons = solid
                .polygons
                .iter()
                .filter_map(|polygon| {
                    let mut points: Vec<DVec3> = polygon
                        .points
                        .iter()
                        .map(|point| matrix.transform_point3(*point))
                        .collect();
                    if mirrored {
                        points.reverse();
                    }
                    Polygon::new(points)
                })
                .collect();
            Solid::new(polygons, solid.convex)
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Primitives
// ---------------------------------------------------------------------------

pub fn cuboid(size: DVec3, center: bool) -> Option<Rc<Solid>> {
    if !(size.cmpgt(DVec3::ZERO).all() && size.is_finite()) {
        return None;
    }
    let origin = if center { -size / 2.0 } else { DVec3::ZERO };
    let faces = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let corner = |index: usize| {
        origin
            + size
                * DVec3::new(
                    (index & 1) as f64,
                    (index >> 1 & 1) as f64,
                    (index >> 2) as f64,
                )
    };
    let polygons = faces
        .iter()
        .filter_map(|face| Polygon::new(face.map(corner).to_vec()))
        .collect();
    Solid::new(polygons, true)
}

/// Rings of equal corner counts around the z axis with flat ends; a ring with a
/// radius of zero is a tip.
fn stacked(rings: &[(f64, f64)], fragments: usize) -> Option<Rc<Solid>> {
    let ring = |&(radius, z): &(f64, f64)| -> Vec<DVec3> {
        if radius <= 0.0 {
            return vec![DVec3::new(0.0, 0.0, z); fragments];
        }
        circle(radius, fragments)
            .into_iter()
            .map(|[x, y]| DVec3::new(x, y, z))
            .collect()
    };
    let rings: Vec<_> = rings.iter().map(ring).collect();
    let (first, last) = (rings.first()?, rings.last()?);
    let mut polygons = Vec::new();
    polygons.extend(Polygon::new(first.iter().rev().copied().collect()));
    polygons.extend(Polygon::new(last.clone()));
    for pair in rings.windows(2) {
        for index in 0..fragments {
            let next = (index + 1) % fragments;
            polygons.extend(Polygon::new(vec![
                pair[0][index],
                pair[0][next],
                pair[1][next],
                pair[1][index],
            ]));
        }
    }
    Solid::new(polygons, true)
}

/// The point at an angle in degrees, exact for multiples of 90°.
pub fn cos_sin(degrees: f64) -> (f64, f64) {
    let quarter = (degrees / 90.0).round();
    if degrees == quarter * 90.0 {
        return match (quarter as i64).rem_euclid(4) {
            0 => (1.0, 0.0),
            1 => (0.0, 1.0),
            2 => (-1.0, 0.0),
            _ => (0.0, -1.0),
        };
    }
    let (sin, cos) = degrees.to_radians().sin_cos();
    (cos, sin)
}

pub fn circle(radius: f64, fragments: usize) -> Contour {
    (0..fragments)
        .map(|index| {
            let (cos, sin) = cos_sin(360.0 * index as f64 / fragments as f64);
            [radius * cos, radius * sin]
        })
        .collect()
}

pub fn cylinder(
    height: f64,
    bottom: f64,
    top: f64,
    center: bool,
    fragments: usize,
) -> Option<Rc<Solid>> {
    let valid = height > 0.0 && bottom >= 0.0 && top >= 0.0 && bottom + top > 0.0;
    if !valid || !(height + bottom + top).is_finite() {
        return None;
    }
    let low = if center { -height / 2.0 } else { 0.0 };
    stacked(&[(bottom, low), (top, low + height)], fragments)
}

pub fn sphere(radius: f64, fragments: usize) -> Option<Rc<Solid>> {
    if !(radius > 0.0 && radius.is_finite()) {
        return None;
    }
    let count = fragments.div_ceil(2);
    let rings: Vec<_> = (0..count)
        .rev()
        .map(|index| {
            let (cos, sin) = cos_sin(180.0 * (index as f64 + 0.5) / count as f64);
            (radius * sin, radius * cos)
        })
        .collect();
    stacked(&rings, fragments)
}

/// A body with the given heights on its top and a flat bottom.
pub fn surface(rows: &[Vec<f64>], center: bool) -> Option<Rc<Solid>> {
    let columns = rows.iter().map(Vec::len).max()?;
    if rows.len() < 2 || columns < 2 {
        return None;
    }
    let origin = if center {
        DVec2::new(columns as f64 - 1.0, rows.len() as f64 - 1.0) / 2.0
    } else {
        DVec2::ZERO
    };
    let height = |x: usize, y: usize| rows[y].get(x).copied().unwrap_or(0.0);
    let bottom = rows.iter().flatten().copied().fold(0.0, f64::min) - 1.0;
    let place = |x: f64, y: f64, z: f64| DVec3::new(x - origin.x, y - origin.y, z);
    let top = |x: usize, y: usize| place(x as f64, y as f64, height(x, y));
    let base = |x: usize, y: usize| place(x as f64, y as f64, bottom);
    let mut faces = Vec::new();
    for y in 1..rows.len() {
        for x in 1..columns {
            let corners = [(x - 1, y - 1), (x, y - 1), (x, y), (x - 1, y)];
            let middle = corners.iter().map(|&(x, y)| height(x, y)).sum::<f64>() / 4.0;
            let middle = place(x as f64 - 0.5, y as f64 - 0.5, middle);
            for index in 0..4 {
                let [a, b] = [corners[index], corners[(index + 1) % 4]];
                faces.push(vec![top(a.0, a.1), top(b.0, b.1), middle]);
            }
        }
    }
    let (last_x, last_y) = (columns - 1, rows.len() - 1);
    let mut outline: Vec<(usize, usize)> = (0..last_x).map(|x| (x, 0)).collect();
    outline.extend((0..last_y).map(|y| (last_x, y)));
    outline.extend((1..=last_x).rev().map(|x| (x, last_y)));
    outline.extend((1..=last_y).rev().map(|y| (0, y)));
    for (index, &a) in outline.iter().enumerate() {
        let b = outline[(index + 1) % outline.len()];
        faces.push(vec![
            base(a.0, a.1),
            base(b.0, b.1),
            top(b.0, b.1),
            top(a.0, a.1),
        ]);
    }
    faces.push(outline.iter().rev().map(|&(x, y)| base(x, y)).collect());
    let faces = faces.into_iter().flat_map(convex_parts).collect();
    Solid::new(faces, false)
}

// ---------------------------------------------------------------------------
// Extrusions
// ---------------------------------------------------------------------------

/// Whether the first of two diagonals is the shorter one, or `tie`.
fn shorter(first: DVec3, second: DVec3, tie: bool) -> bool {
    let (first, second) = (first.length_squared(), second.length_squared());
    if (first - second).abs() <= first * 1.0e-9 {
        tie
    } else {
        first < second
    }
}

/// Connects layers of the same shape, whose ends are closed unless `ring`.
fn layered(
    shapes: &Shapes,
    layers: usize,
    ring: bool,
    flipped: bool,
    first_diagonal: bool,
    place: impl Fn(usize, [f64; 2]) -> DVec3,
) -> Solids {
    let mut solids = Vec::new();
    for shape in shapes {
        let mut polygons = Vec::new();
        let mut add = |mut points: Vec<DVec3>| {
            if flipped {
                points.reverse();
            }
            polygons.extend(Polygon::new(points));
        };
        if !ring {
            for triangle in shape::triangulate(shape) {
                let [a, b, c] = triangle.map(|point| point.to_array());
                add([c, b, a].map(|point| place(0, point)).to_vec());
                add([a, b, c].map(|point| place(layers, point)).to_vec());
            }
        }
        for contour in shape {
            for layer in 0..layers {
                for (index, &start) in contour.iter().enumerate() {
                    let end = contour[(index + 1) % contour.len()];
                    let [a, b] = [start, end].map(|point| place(layer, point));
                    let [d, c] = [start, end].map(|point| place(layer + 1, point));
                    let normal = (b - a).cross(c - a);
                    let flat = normal.dot(d - a).abs() <= normal.length() * 1.0e-9;
                    if flat {
                        add(vec![a, b, c, d]);
                    } else if shorter(c - a, d - b, first_diagonal) {
                        add(vec![a, b, c]);
                        add(vec![a, c, d]);
                    } else {
                        add(vec![a, b, d]);
                        add(vec![b, c, d]);
                    }
                }
            }
        }
        let convex = !ring && layers == 1 && shape.len() == 1 && is_convex(&shape[0]);
        solids.extend(Solid::new(polygons, convex));
    }
    solids
}

fn is_convex(contour: &Contour) -> bool {
    (0..contour.len()).all(|index| {
        let [a, b, c] = [0, 1, 2].map(|step| DVec2::from(contour[(index + step) % contour.len()]));
        (b - a).perp_dot(c - b) >= 0.0
    })
}

pub struct LinearExtrusion {
    pub height: f64,
    pub center: bool,
    pub twist: f64,
    pub scale: DVec2,
    pub slices: usize,
}

pub fn linear_extrude(shapes: &Shapes, options: &LinearExtrusion) -> Solids {
    if !(options.height > 0.0 && options.height.is_finite()) {
        return Vec::new();
    }
    let base = if options.center {
        -options.height / 2.0
    } else {
        0.0
    };
    let layers = options.slices.max(1);
    let scale = options.scale.max(DVec2::ZERO);
    let first_diagonal = options.twist > 0.0;
    layered(
        &shape::merged(shapes),
        layers,
        false,
        false,
        first_diagonal,
        |layer, p| {
            let t = layer as f64 / layers as f64;
            let (cos, sin) = cos_sin(-options.twist * t);
            let turned = DVec2::new(p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos);
            (turned * DVec2::ONE.lerp(scale, t)).extend(base + options.height * t)
        },
    )
}

pub fn rotate_extrude(
    shapes: &Shapes,
    start: f64,
    angle: f64,
    fragments: usize,
) -> Result<Solids, String> {
    let shapes = shape::merged(shapes);
    let points = || shapes.iter().flatten().flatten();
    let right = points().any(|point| point[0] > EPSILON);
    if right && points().any(|point| point[0] < -EPSILON) {
        return Err("rotate_extrude() needs a shape on one side of the Y axis.".to_owned());
    }
    let ring = angle.abs() >= 360.0;
    let flipped = (angle > 0.0) == right;
    Ok(layered(
        &shapes,
        fragments,
        ring,
        flipped,
        true,
        |layer, p| {
            let layer = if ring { layer % fragments } else { layer };
            let (cos, sin) = cos_sin(start + angle * layer as f64 / fragments as f64);
            DVec3::new(p[0] * cos, p[0] * sin, p[1])
        },
    ))
}

// ---------------------------------------------------------------------------
// Boolean operations
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
enum Region {
    Inside,
    Outside,
    Node(usize),
}

struct Node {
    normal: DVec3,
    distance: f64,
    front: Region,
    back: Region,
}

/// Binary space partition of a solid.
struct Tree {
    nodes: Vec<Node>,
    root: Region,
}

enum Split {
    Front,
    Back,
    Coplanar,
    Both(Polygon, Polygon),
}

fn side(value: f64) -> i8 {
    i8::from(value > EPSILON) - i8::from(value < -EPSILON)
}

fn split(polygon: &Polygon, normal: DVec3, distance: f64) -> Split {
    let (mut front, mut back) = (false, false);
    for point in &polygon.points {
        let side = side(normal.dot(*point) - distance);
        front |= side > 0;
        back |= side < 0;
    }
    match (front, back) {
        (false, false) => return Split::Coplanar,
        (true, false) => return Split::Front,
        (false, true) => return Split::Back,
        _ => {}
    }
    let count = polygon.points.len();
    let mut parts = [Vec::with_capacity(count + 1), Vec::with_capacity(count + 1)];
    for (index, &start) in polygon.points.iter().enumerate() {
        let end = polygon.points[(index + 1) % count];
        let [a, b] = [start, end].map(|point| normal.dot(point) - distance);
        let [side_a, side_b] = [side(a), side(b)];
        if side_a >= 0 {
            parts[0].push(start);
        }
        if side_a <= 0 {
            parts[1].push(start);
        }
        if side_a * side_b < 0 {
            // The same point for both directions of the edge.
            let point = if a < b {
                start.lerp(end, a / (a - b))
            } else {
                end.lerp(start, b / (b - a))
            };
            parts.iter_mut().for_each(|part| part.push(point));
        }
    }
    let [front, back] = parts.map(|points| Polygon {
        points,
        normal: polygon.normal,
        distance: polygon.distance,
    });
    Split::Both(front, back)
}

/// The index of a node, and whether its front side is meant.
type Parent = (usize, bool);

impl Tree {
    fn new(polygons: &[Polygon], deadline: Instant) -> Result<Self, String> {
        let mut tree = Self {
            nodes: Vec::new(),
            root: Region::Outside,
        };
        let mut pending: Vec<(Vec<Polygon>, Option<Parent>)> = vec![(polygons.to_vec(), None)];
        while let Some((polygons, parent)) = pending.pop() {
            if tree.nodes.len().is_multiple_of(256) {
                check_time(deadline)?;
            }
            let (normal, distance) = Self::choose(&polygons);
            let index = tree.nodes.len();
            tree.nodes.push(Node {
                normal,
                distance,
                front: Region::Outside,
                back: Region::Inside,
            });
            match parent {
                None => tree.root = Region::Node(index),
                Some((parent, true)) => tree.nodes[parent].front = Region::Node(index),
                Some((parent, false)) => tree.nodes[parent].back = Region::Node(index),
            }
            let (mut front, mut back) = (Vec::new(), Vec::new());
            for polygon in polygons {
                // The planes of split polygons can be slightly off their points.
                if polygon.normal == normal && polygon.distance == distance {
                    continue;
                }
                match split(&polygon, normal, distance) {
                    Split::Coplanar => {}
                    Split::Front => front.push(polygon),
                    Split::Back => back.push(polygon),
                    Split::Both(a, b) => {
                        front.push(a);
                        back.push(b);
                    }
                }
            }
            for (list, is_front) in [(front, true), (back, false)] {
                if !list.is_empty() {
                    pending.push((list, Some((index, is_front))));
                }
            }
        }
        Ok(tree)
    }

    /// Picks the plane of a polygon that splits few others.
    fn choose(polygons: &[Polygon]) -> (DVec3, f64) {
        let plane = |index: usize| (polygons[index].normal, polygons[index].distance);
        if polygons.len() < 8 {
            return plane(0);
        }
        let sample = polygons.len().div_ceil(48);
        let mut best = (usize::MAX, 0);
        for candidate in (0..polygons.len()).step_by(polygons.len().div_ceil(6)) {
            let (normal, distance) = plane(candidate);
            let (mut splits, mut front, mut back) = (0, 0usize, 0usize);
            for polygon in polygons.iter().step_by(sample) {
                let (mut over, mut under) = (false, false);
                for point in &polygon.points {
                    let side = side(normal.dot(*point) - distance);
                    over |= side > 0;
                    under |= side < 0;
                }
                splits += usize::from(over && under);
                front += usize::from(over);
                back += usize::from(under);
            }
            let cost = splits * 8 + front.abs_diff(back);
            if cost < best.0 {
                best = (cost, candidate);
            }
        }
        plane(best.1)
    }

    /// Adds the parts of a polygon that are in the wanted region to `kept`.
    /// Returns whether that is the whole polygon.
    fn clip(
        &self,
        region: Region,
        polygon: Polygon,
        filter: Filter,
        kept: &mut Vec<Polygon>,
    ) -> bool {
        let node = match region {
            Region::Node(index) => &self.nodes[index],
            Region::Inside | Region::Outside => {
                let keep = matches!(region, Region::Inside) == filter.inside;
                if keep {
                    kept.push(polygon);
                }
                return keep;
            }
        };
        match split(&polygon, node.normal, node.distance) {
            Split::Front => self.clip(node.front, polygon, filter, kept),
            Split::Back => self.clip(node.back, polygon, filter, kept),
            Split::Coplanar if filter.both_sides => {
                let start = kept.len();
                let mut whole = self.clip(node.back, polygon, filter, kept);
                for part in kept.split_off(start) {
                    whole &= self.clip(node.front, part, filter, kept);
                }
                whole
            }
            // What counts is the material below the polygon.
            Split::Coplanar if polygon.normal.dot(node.normal) > 0.0 => {
                self.clip(node.back, polygon, filter, kept)
            }
            Split::Coplanar => self.clip(node.front, polygon, filter, kept),
            Split::Both(front, back) => {
                let start = kept.len();
                let whole = self.clip(node.front, front, filter, kept)
                    & self.clip(node.back, back, filter, kept);
                if whole {
                    // Undo needless cuts.
                    kept.truncate(start);
                    kept.push(polygon);
                }
                whole
            }
        }
    }
}

#[derive(Clone, Copy)]
struct Filter {
    inside: bool,
    /// Whether polygons on a face of the solid need to be inside on both sides.
    both_sides: bool,
}

pub fn check_time(deadline: Instant) -> Result<(), String> {
    if Instant::now() > deadline {
        return Err("The model takes too long to calculate.".to_owned());
    }
    Ok(())
}

/// Adds the parts of the polygons of `solid` inside or outside of `other`.
fn clip_all(
    solid: &Solid,
    other: &Solid,
    tree: &Tree,
    filter: Filter,
    deadline: Instant,
) -> Result<Vec<Polygon>, String> {
    let mut kept = Vec::new();
    for (index, polygon) in solid.polygons.iter().enumerate() {
        if index.is_multiple_of(64) {
            check_time(deadline)?;
        }
        let (min, max) = bounds(polygon.points.iter());
        if other.apart(min, max) {
            if !filter.inside {
                kept.push(polygon.clone());
            }
            continue;
        }
        tree.clip(tree.root, polygon.clone(), filter, &mut kept);
        if kept.len() > MAX_POLYGONS {
            return Err("The model has too many polygons.".to_owned());
        }
    }
    Ok(kept)
}

const OUTSIDE: Filter = Filter {
    inside: false,
    both_sides: false,
};
const INSIDE: Filter = Filter {
    inside: true,
    both_sides: false,
};
const STRICTLY_INSIDE: Filter = Filter {
    inside: true,
    both_sides: true,
};

pub fn difference(solids: Solids, tools: &Solids, deadline: Instant) -> Result<Solids, String> {
    let mut solids = solids;
    for tool in tools {
        if solids.iter().all(|solid| solid.apart(tool.min, tool.max)) {
            continue;
        }
        let tool_tree = Tree::new(&tool.polygons, deadline)?;
        let mut rest = Vec::new();
        for solid in solids {
            if solid.apart(tool.min, tool.max) {
                rest.push(solid);
                continue;
            }
            let mut polygons = clip_all(&solid, tool, &tool_tree, OUTSIDE, deadline)?;
            let tree = Tree::new(&solid.polygons, deadline)?;
            let cut = clip_all(tool, &solid, &tree, STRICTLY_INSIDE, deadline)?;
            polygons.extend(cut.into_iter().map(Polygon::flipped));
            rest.extend(Solid::new(polygons, false));
        }
        solids = rest;
    }
    Ok(solids)
}

pub fn intersection(a: &Solids, b: &Solids, deadline: Instant) -> Result<Solids, String> {
    let mut result = Vec::new();
    let mut trees: Vec<Option<Tree>> = b.iter().map(|_| None).collect();
    for first in a {
        let mut tree = None;
        for (second, second_tree) in b.iter().zip(&mut trees) {
            if first.apart(second.min, second.max) {
                continue;
            }
            if tree.is_none() {
                tree = Some(Tree::new(&first.polygons, deadline)?);
            }
            if second_tree.is_none() {
                *second_tree = Some(Tree::new(&second.polygons, deadline)?);
            }
            let (Some(tree), Some(second_tree)) = (&tree, second_tree) else {
                continue;
            };
            let mut polygons = clip_all(first, second, second_tree, INSIDE, deadline)?;
            polygons.extend(clip_all(second, first, tree, STRICTLY_INSIDE, deadline)?);
            result.extend(Solid::new(polygons, first.convex && second.convex));
        }
    }
    Ok(result)
}

/// The shapes that a solid leaves on the z = 0 plane.
pub fn slice(solids: &Solids) -> Shapes {
    let mut result = Vec::new();
    for solid in solids {
        // Slices just above and just below the plane include touching faces.
        for level in [EPSILON, -EPSILON] {
            let mut segments = Vec::new();
            for polygon in &solid.polygons {
                let mut ends = Vec::new();
                for (index, a) in polygon.points.iter().enumerate() {
                    let b = polygon.points[(index + 1) % polygon.points.len()];
                    if (a.z > level) != (b.z > level) {
                        let point = a.lerp(b, (level - a.z) / (b.z - a.z));
                        ends.push(point.truncate());
                    }
                }
                if let [a, b] = ends[..] {
                    segments.push([a, b]);
                }
            }
            result.extend(shape::from_contours(shape::chain(&segments)));
        }
    }
    shape::merged(&result)
}

/// The shadow of solids on the z = 0 plane.
pub fn shadow(solids: &Solids) -> Shapes {
    let faces = solids
        .iter()
        .flat_map(|solid| &solid.polygons)
        .filter(|polygon| polygon.normal.z > EPSILON)
        .map(|polygon| vec![polygon.points.iter().map(|p| [p.x, p.y]).collect()])
        .collect();
    shape::merged(&faces)
}

// ---------------------------------------------------------------------------
// Convex hull and Minkowski sum
// ---------------------------------------------------------------------------

struct Face {
    corners: [usize; 3],
    normal: DVec3,
    distance: f64,
    outside: Vec<usize>,
    alive: bool,
}

/// The convex hull with the Quickhull algorithm.
pub fn hull(
    points: impl Iterator<Item = DVec3>,
    deadline: Instant,
) -> Result<Option<Rc<Solid>>, String> {
    let mut points: Vec<DVec3> = points.collect();
    points.sort_by(|a, b| {
        a.x.total_cmp(&b.x)
            .then(a.y.total_cmp(&b.y))
            .then(a.z.total_cmp(&b.z))
    });
    points.dedup();
    let (min, max) = bounds(points.iter());
    let epsilon = (max - min).length().max(1.0e-9) * 1.0e-10;
    let farthest = |measure: &dyn Fn(DVec3) -> f64| {
        (0..points.len()).max_by(|&a, &b| measure(points[a]).total_cmp(&measure(points[b])))
    };
    // A first tetrahedron with a large volume.
    let Some(b) = points.first().and_then(|a| farthest(&|p| p.distance(*a))) else {
        return Ok(None);
    };
    let axis = (points[b] - points[0]).normalize_or_zero();
    let Some(c) = farthest(&|p| (p - points[0]).cross(axis).length()) else {
        return Ok(None);
    };
    let normal = (points[b] - points[0])
        .cross(points[c] - points[0])
        .normalize_or_zero();
    let Some(d) = farthest(&|p| (p - points[0]).dot(normal).abs()) else {
        return Ok(None);
    };
    let height = (points[d] - points[0]).dot(normal);
    if height.abs() <= epsilon {
        return Ok(None);
    }
    let [a, b, c] = if height > 0.0 { [0, c, b] } else { [0, b, c] };

    let mut faces: Vec<Face> = Vec::new();
    let mut edges: HashMap<(usize, usize), usize> = HashMap::new();
    let add =
        |faces: &mut Vec<Face>, edges: &mut HashMap<(usize, usize), usize>, corners: [usize; 3]| {
            let [a, b, c] = corners.map(|index| points[index]);
            let normal = (b - a).cross(c - a).normalize_or_zero();
            for (index, &corner) in corners.iter().enumerate() {
                edges.insert((corner, corners[(index + 1) % 3]), faces.len());
            }
            faces.push(Face {
                corners,
                normal,
                distance: normal.dot(a),
                outside: Vec::new(),
                alive: true,
            });
        };
    for corners in [[a, b, c], [a, d, b], [b, d, c], [c, d, a]] {
        add(&mut faces, &mut edges, corners);
    }
    let height = |face: &Face, point: usize| face.normal.dot(points[point]) - face.distance;
    let assign = |faces: &mut [Face], first: usize, candidates: Vec<usize>| {
        for point in candidates {
            let face = faces[first..]
                .iter_mut()
                .find(|face| height(face, point) > epsilon);
            if let Some(face) = face {
                face.outside.push(point);
            }
        }
    };
    assign(&mut faces, 0, (0..points.len()).collect());

    let mut next = 0;
    while next < faces.len() {
        if next.is_multiple_of(64) {
            check_time(deadline)?;
        }
        let start = next;
        next += 1;
        if !faces[start].alive || faces[start].outside.is_empty() {
            continue;
        }
        let Some(&top) = faces[start]
            .outside
            .iter()
            .max_by(|&&a, &&b| height(&faces[start], a).total_cmp(&height(&faces[start], b)))
        else {
            continue;
        };
        // Remove all faces that see the point, and those in a plane with it.
        let mut horizon = Vec::new();
        let mut stack = vec![start];
        let mut orphans = Vec::new();
        faces[start].alive = false;
        while let Some(index) = stack.pop() {
            orphans.append(&mut faces[index].outside);
            let corners = faces[index].corners;
            for step in 0..3 {
                let edge = (corners[step], corners[(step + 1) % 3]);
                let Some(&other) = edges.get(&(edge.1, edge.0)) else {
                    continue;
                };
                if !faces[other].alive {
                    continue;
                }
                if height(&faces[other], top) > -epsilon {
                    faces[other].alive = false;
                    stack.push(other);
                } else {
                    horizon.push(edge);
                }
            }
        }
        let first = faces.len();
        for (a, b) in horizon {
            // The neighbor may have been removed after the edge was found.
            if edges.get(&(b, a)).is_some_and(|&other| faces[other].alive) {
                add(&mut faces, &mut edges, [a, b, top]);
            }
        }
        assign(&mut faces, first, orphans);
    }
    let polygons = faces
        .iter()
        .filter(|face| face.alive)
        .filter_map(|face| Polygon::new(face.corners.map(|index| points[index]).to_vec()))
        .collect();
    Ok(Solid::new(polygons, true))
}

/// The Minkowski sum. At least one solid of every pair has to be convex.
pub fn minkowski(a: &Solids, b: &Solids, deadline: Instant) -> Result<Solids, String> {
    let mut result = Vec::new();
    for first in a {
        for second in b {
            let (body, tool) = if second.convex {
                (first, second)
            } else if first.convex {
                (second, first)
            } else {
                return Err("minkowski() of two concave solids is not supported.".to_owned());
            };
            let mut corners: Vec<DVec3> = tool.points().collect();
            corners.sort_by(|a, b| {
                a.x.total_cmp(&b.x)
                    .then(a.y.total_cmp(&b.y))
                    .then(a.z.total_cmp(&b.z))
            });
            corners.dedup();
            let sum = |points: Vec<DVec3>| {
                if points.len().saturating_mul(corners.len()) > MAX_POLYGONS {
                    return Err("The model has too many polygons.".to_owned());
                }
                let sums: Vec<DVec3> = points
                    .iter()
                    .flat_map(|point| corners.iter().map(move |corner| *point + *corner))
                    .collect();
                hull(sums.into_iter(), deadline)
            };
            if body.convex {
                let mut points: Vec<DVec3> = body.points().collect();
                points.sort_by(|a, b| {
                    a.x.total_cmp(&b.x)
                        .then(a.y.total_cmp(&b.y))
                        .then(a.z.total_cmp(&b.z))
                });
                points.dedup();
                result.extend(sum(points)?);
                continue;
            }
            // The tool is swept over every face of the body.
            let shift = DAffine3::from_translation(corners.first().copied().unwrap_or_default());
            result.extend(transform(&vec![body.clone()], &shift));
            for polygon in &body.polygons {
                result.extend(sum(polygon.points.clone())?);
            }
        }
    }
    Ok(result)
}
