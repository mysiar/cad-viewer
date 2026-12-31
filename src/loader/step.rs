//! STEP (ISO 10303-21) loader for AP203, AP214, and AP242 files.
//!
//! Parses the exchange structure into entities, reads boundary representation
//! and tessellated shapes, and places them according to the assembly
//! structure. The geometry is evaluated by the shared `brep` module.

use super::brep::{
    perpendicular, tessellate_faces, Curve, CurveKind, FaceJob, Profile, SplineCurve,
    SplineSurface, Surface, SurfaceKind, Triangle,
};
use crate::mesh::{MeshWelder, RawMesh};
use glam::{DMat4, DVec3, DVec4};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

const MAX_DEPTH: usize = 64;
const MAX_LIST_DEPTH: usize = 32;
const MAX_PLACED_TRIANGLES: usize = 50_000_000;

// ---------------------------------------------------------------------------
// Exchange structure
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum Value {
    Ref(u64),
    Number(f64),
    Text(String),
    Enum(String),
    List(Vec<Value>),
    Typed(Vec<Value>),
    /// `$` or `*`.
    Missing,
}

/// One entity. Complex instances consist of several named parts.
type Entity = Vec<(String, Vec<Value>)>;

struct Lexer<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Lexer<'a> {
    /// Skips white space and comments and returns the next byte.
    fn peek(&mut self) -> Option<u8> {
        loop {
            let byte = *self.data.get(self.pos)?;
            if byte.is_ascii_whitespace() {
                self.pos += 1;
            } else if self.data[self.pos..].starts_with(b"/*") {
                let end = find(&self.data[self.pos + 2..], b"*/")?;
                self.pos += end + 4;
            } else {
                return Some(byte);
            }
        }
    }

    fn accept(&mut self, byte: u8) -> bool {
        let found = self.peek() == Some(byte);
        self.pos += usize::from(found);
        found
    }

    fn word(&mut self) -> &'a str {
        self.peek();
        let rest = &self.data[self.pos..];
        let len = rest
            .iter()
            .position(|b| !b.is_ascii_alphanumeric() && !b"_+-.!".contains(b))
            .unwrap_or(rest.len());
        self.pos += len;
        std::str::from_utf8(&rest[..len]).unwrap_or("")
    }

    fn quoted(&mut self) -> Option<String> {
        self.pos += 1;
        let mut text = Vec::new();
        loop {
            let byte = *self.data.get(self.pos)?;
            self.pos += 1;
            if byte == b'\'' {
                if self.data.get(self.pos) != Some(&b'\'') {
                    return Some(String::from_utf8_lossy(&text).into_owned());
                }
                self.pos += 1;
            }
            text.push(byte);
        }
    }

    fn list(&mut self, depth: usize) -> Option<Vec<Value>> {
        if depth > MAX_LIST_DEPTH || !self.accept(b'(') {
            return None;
        }
        let mut values = Vec::new();
        while !self.accept(b')') {
            values.push(self.value(depth)?);
            self.accept(b',');
        }
        Some(values)
    }

    fn value(&mut self, depth: usize) -> Option<Value> {
        Some(match self.peek()? {
            b'(' => Value::List(self.list(depth + 1)?),
            b'\'' => Value::Text(self.quoted()?),
            b'"' => {
                let end = find(&self.data[self.pos + 1..], b"\"")?;
                self.pos += end + 2;
                Value::Missing
            }
            b'$' | b'*' => {
                self.pos += 1;
                Value::Missing
            }
            b'#' => {
                self.pos += 1;
                Value::Ref(self.word().parse().ok()?)
            }
            b'.' if !self.data.get(self.pos + 1)?.is_ascii_digit() => {
                Value::Enum(self.word().trim_matches('.').to_ascii_uppercase())
            }
            byte if byte.is_ascii_digit() || b"+-.".contains(&byte) => {
                Value::Number(self.word().parse().ok()?)
            }
            byte if byte.is_ascii_alphabetic() => {
                self.word();
                Value::Typed(self.list(depth + 1)?)
            }
            _ => return None,
        })
    }

    /// The parts of an entity after its `#n=`.
    fn entity(&mut self) -> Option<Entity> {
        let mut parts = Vec::new();
        let complex = self.accept(b'(');
        loop {
            let name = self.word().to_ascii_uppercase();
            if name.is_empty() {
                return None;
            }
            parts.push((name, self.list(0)?));
            if !complex || self.accept(b')') {
                return Some(parts);
            }
        }
    }

    /// Continues after the next `;` outside of a string.
    fn next_statement(&mut self) {
        let mut quoted = false;
        while let Some(&byte) = self.data.get(self.pos) {
            self.pos += 1;
            match byte {
                b'\'' => quoted = !quoted,
                b';' if !quoted => return,
                _ => {}
            }
        }
    }
}

fn find(data: &[u8], pattern: &[u8]) -> Option<usize> {
    data.windows(pattern.len())
        .position(|window| window == pattern)
}

fn parse_entities(bytes: &[u8]) -> HashMap<u64, Entity> {
    let mut lexer = Lexer {
        data: bytes,
        pos: 0,
    };
    let mut entities = HashMap::new();
    while let Some(byte) = lexer.peek() {
        if byte == b'#' {
            lexer.pos += 1;
            if let Ok(id) = lexer.word().parse::<u64>() {
                if lexer.accept(b'=') {
                    if let Some(entity) = lexer.entity() {
                        entities.insert(id, entity);
                    }
                }
            }
        }
        lexer.next_statement();
    }
    entities
}

fn reference(value: &Value) -> Option<u64> {
    match value {
        Value::Ref(id) => Some(*id),
        _ => None,
    }
}

fn number(value: &Value) -> Option<f64> {
    match value {
        Value::Number(value) => Some(*value),
        Value::Typed(values) => number(values.first()?),
        _ => None,
    }
}

fn list(value: &Value) -> &[Value] {
    match value {
        Value::List(values) => values,
        // Selects of a list type repeat their type name.
        Value::Typed(values) => match values.as_slice() {
            [Value::List(inner)] => inner,
            _ => values,
        },
        _ => &[],
    }
}

fn numbers(value: &Value) -> Vec<f64> {
    list(value).iter().filter_map(number).collect()
}

fn references(value: &Value) -> Vec<u64> {
    list(value).iter().filter_map(reference).collect()
}

fn is_true(value: Option<&Value>) -> bool {
    !matches!(value, Some(Value::Enum(name)) if name == "F")
}

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

/// Lengths in millimetres and angles in radians.
#[derive(Clone, Copy)]
struct Units {
    length: f64,
    angle: f64,
}

/// Points of an edge from its start to its end.
type EdgePoints = Option<Rc<Vec<DVec3>>>;

struct Model {
    entities: HashMap<u64, Entity>,
    edges: RefCell<HashMap<u64, EdgePoints>>,
}

/// Shapes and placed children that belong to the same coordinate system.
#[derive(Default)]
struct Node {
    items: Vec<(u64, Units)>,
    children: Vec<(usize, DMat4)>,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The STEP file is empty.".to_owned());
    }
    let header = &bytes[..bytes.len().min(4096)];
    if find(header, b"ISO-10303-21").is_none() {
        return Err("The file does not start with a STEP header.".to_owned());
    }
    let model = Model {
        entities: parse_entities(bytes),
        edges: RefCell::default(),
    };
    let mut output = Output::default();
    model.place_all(&mut output)?;
    let mesh = output.welder.finish();
    if mesh.is_empty() {
        return Err("The STEP file does not contain any solid or surface geometry.".to_owned());
    }
    Ok(mesh)
}

#[derive(Default)]
struct Shape {
    /// Faces that still have to be tessellated.
    faces: Vec<FaceJob>,
    triangles: Vec<Triangle>,
    lines: Vec<[DVec3; 2]>,
}

struct Output {
    welder: MeshWelder,
    shapes: HashMap<u64, Rc<Shape>>,
    count: usize,
}

impl Default for Output {
    fn default() -> Self {
        Self {
            welder: MeshWelder::new(),
            shapes: HashMap::new(),
            count: 0,
        }
    }
}

impl Model {
    /// The parameters of the first matching part of an entity.
    fn part(&self, id: u64, names: &[&str]) -> Option<&[Value]> {
        self.entities
            .get(&id)?
            .iter()
            .find(|(name, _)| names.contains(&name.as_str()))
            .map(|(_, values)| values.as_slice())
    }

    /// All entities that have a part with this name, in file order.
    fn all(&self, matches: impl Fn(&str) -> bool) -> Vec<u64> {
        let mut ids: Vec<u64> = self
            .entities
            .iter()
            .filter(|(_, parts)| parts.iter().any(|(name, _)| matches(name)))
            .map(|(id, _)| *id)
            .collect();
        ids.sort_unstable();
        ids
    }

    // -----------------------------------------------------------------------
    // Assembly structure
    // -----------------------------------------------------------------------

    fn place_all(&self, output: &mut Output) -> Result<(), String> {
        // Representations related without a transformation share a node.
        let representations: Vec<u64> = self.all(|name| {
            name.ends_with("REPRESENTATION")
                && !name.contains("DEFINITION")
                && !name.contains("CONTEXT")
        });
        let mut group: HashMap<u64, usize> = representations
            .iter()
            .enumerate()
            .map(|(index, id)| (*id, index))
            .collect();
        let mut placed = Vec::new();
        for id in self.all(|name| name.ends_with("REPRESENTATION_RELATIONSHIP")) {
            let Some(values) = self.part(
                id,
                &[
                    "REPRESENTATION_RELATIONSHIP",
                    "SHAPE_REPRESENTATION_RELATIONSHIP",
                ],
            ) else {
                continue;
            };
            let related = |index: usize| values.get(index).and_then(reference);
            // Complex instances keep the parameters in the general part.
            let (Some(a), Some(b)) = (related(2), related(3)) else {
                continue;
            };
            let (Some(&group_a), Some(&group_b)) = (group.get(&a), group.get(&b)) else {
                continue;
            };
            match self.part(id, &["REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"]) {
                Some(operator) => placed.push((a, b, operator.first().and_then(reference))),
                None if group_a != group_b => {
                    for index in group.values_mut().filter(|index| **index == group_b) {
                        *index = group_a;
                    }
                }
                None => {}
            }
        }

        let mut nodes: Vec<Node> = representations.iter().map(|_| Node::default()).collect();
        let mut nested = vec![false; nodes.len()];
        for id in &representations {
            let Some(items) = self.items(*id) else {
                continue;
            };
            let units = self.units(*id);
            nodes[group[id]]
                .items
                .extend(items.into_iter().map(|item| (item, units)));
        }
        for (child, parent, operator) in placed {
            let transform = operator
                .and_then(|id| self.relative_transform(id, child, parent))
                .unwrap_or(DMat4::IDENTITY);
            if group[&child] != group[&parent] {
                nodes[group[&parent]]
                    .children
                    .push((group[&child], transform));
                nested[group[&child]] = true;
            }
        }
        // Mapped items refer to a representation directly.
        for (index, node) in nodes.iter_mut().enumerate() {
            for (item, units) in std::mem::take(&mut node.items) {
                match self.mapped_item(item, units) {
                    Some((source, transform)) if group.contains_key(&source) => {
                        if group[&source] != index {
                            node.children.push((group[&source], transform));
                            nested[group[&source]] = true;
                        }
                    }
                    _ => node.items.push((item, units)),
                }
            }
        }

        let roots: Vec<usize> = (0..nodes.len()).filter(|index| !nested[*index]).collect();
        for root in roots {
            self.place(&nodes, root, DMat4::IDENTITY, 0, output)?;
        }
        if output.count == 0 {
            // Files without representations, or with a circular structure.
            let units = self.default_units();
            for id in self.all(|name| SHAPES.contains(&name)) {
                self.emit(id, units, DMat4::IDENTITY, output)?;
            }
        }
        Ok(())
    }

    fn place(
        &self,
        nodes: &[Node],
        index: usize,
        transform: DMat4,
        depth: usize,
        output: &mut Output,
    ) -> Result<(), String> {
        if depth > MAX_DEPTH {
            return Err("The STEP assembly is nested too deeply.".to_owned());
        }
        for (item, units) in &nodes[index].items {
            self.emit(*item, *units, transform, output)?;
        }
        for (child, placement) in &nodes[index].children {
            self.place(nodes, *child, transform * *placement, depth + 1, output)?;
            // Counting visits as well limits exponentially repeated parts.
            output.count += 1;
            if output.count > MAX_PLACED_TRIANGLES {
                return Err("The STEP assembly is too large.".to_owned());
            }
        }
        Ok(())
    }

    fn emit(
        &self,
        item: u64,
        units: Units,
        transform: DMat4,
        output: &mut Output,
    ) -> Result<(), String> {
        let shape = match output.shapes.get(&item) {
            Some(shape) => shape.clone(),
            None => {
                let shape = Rc::new(self.shape(item, units));
                output.shapes.insert(item, shape.clone());
                shape
            }
        };
        output.count += shape.triangles.len() + shape.lines.len();
        if output.count > MAX_PLACED_TRIANGLES {
            return Err("The STEP assembly is too large.".to_owned());
        }
        let mirrored = transform.determinant() < 0.0;
        let place = |point: DVec3| transform.transform_point3(point * units.length).as_vec3();
        for triangle in &shape.triangles {
            let mut triangle = triangle.map(place);
            if mirrored {
                triangle.swap(1, 2);
            }
            output.welder.add_triangle(triangle)?;
        }
        for line in &shape.lines {
            output.welder.add_line(line.map(place))?;
        }
        Ok(())
    }

    /// The items of a representation: `(name, items, context)`.
    fn items(&self, id: u64) -> Option<Vec<u64>> {
        self.entities
            .get(&id)?
            .iter()
            .find(|(name, values)| name.ends_with("REPRESENTATION") && values.len() >= 3)
            .map(|(_, values)| references(&values[1]))
    }

    fn mapped_item(&self, id: u64, units: Units) -> Option<(u64, DMat4)> {
        let values = self.part(id, &["MAPPED_ITEM"])?;
        let map = self.part(reference(values.get(1)?)?, &["REPRESENTATION_MAP"])?;
        let source = reference(map.get(1)?)?;
        let origin = self.placement(reference(map.first()?)?, self.units(source))?;
        let target = self.placement(reference(values.get(2)?)?, units)?;
        Some((source, target * origin.inverse()))
    }

    fn relative_transform(&self, id: u64, child: u64, parent: u64) -> Option<DMat4> {
        let Some(values) = self.part(id, &["ITEM_DEFINED_TRANSFORMATION"]) else {
            return self.placement(id, self.units(parent));
        };
        let mut from = reference(values.get(2)?)?;
        let mut to = reference(values.get(3)?)?;
        // Some exporters swap the items; they belong to the representations.
        let contains = |representation: u64, item: u64| {
            self.items(representation)
                .is_some_and(|items| items.contains(&item))
        };
        if !contains(child, from) && contains(child, to) && contains(parent, from) {
            std::mem::swap(&mut from, &mut to);
        }
        let from = self.placement(from, self.units(child))?;
        let to = self.placement(to, self.units(parent))?;
        Some(to * from.inverse())
    }

    /// A placement or transformation operator as a matrix in millimetres.
    fn placement(&self, id: u64, units: Units) -> Option<DMat4> {
        let matrix = if let Some((origin, [x, y, z])) = self.axes(Some(id)) {
            DMat4::from_cols(
                x.extend(0.0),
                y.extend(0.0),
                z.extend(0.0),
                (origin * units.length).extend(1.0),
            )
        } else {
            let values = self
                .part(id, &["CARTESIAN_TRANSFORMATION_OPERATOR_3D"])
                .or_else(|| self.part(id, &["CARTESIAN_TRANSFORMATION_OPERATOR"]))?;
            // (name, [name,] axis1, axis2, origin, scale, axis3)
            let start = values
                .iter()
                .position(|value| !matches!(value, Value::Text(_)))?;
            let get = |index: usize| values.get(start + index).and_then(reference);
            let direction = |index: usize| get(index).and_then(|id| self.direction(id));
            let origin = self.point(get(2)?)?;
            let z = direction(4)
                .or_else(|| direction(0)?.cross(direction(1)?).try_normalize())
                .unwrap_or(DVec3::Z);
            let x = perpendicular(z, direction(0).unwrap_or(DVec3::X));
            let mut y = z.cross(x);
            if direction(1).is_some_and(|axis| axis.dot(y) < 0.0) {
                y = -y;
            }
            let scale = values.get(start + 3).and_then(number).unwrap_or(1.0);
            DMat4::from_cols(
                (x * scale).extend(0.0),
                (y * scale).extend(0.0),
                (z * scale).extend(0.0),
                (origin * units.length).extend(1.0),
            )
        };
        (matrix.is_finite() && matrix.determinant().abs() > 1.0e-12).then_some(matrix)
    }

    // -----------------------------------------------------------------------
    // Units
    // -----------------------------------------------------------------------

    fn units(&self, representation: u64) -> Units {
        self.entities
            .get(&representation)
            .and_then(|parts| {
                parts
                    .iter()
                    .find(|(_, values)| values.len() >= 3)
                    .and_then(|(_, values)| reference(&values[2]))
            })
            .and_then(|context| self.context_units(context))
            .unwrap_or_else(|| self.default_units())
    }

    fn default_units(&self) -> Units {
        self.all(|name| name == "GLOBAL_UNIT_ASSIGNED_CONTEXT")
            .into_iter()
            .find_map(|context| self.context_units(context))
            .unwrap_or(Units {
                length: 1.0,
                angle: 1.0,
            })
    }

    fn context_units(&self, context: u64) -> Option<Units> {
        let values = self.part(context, &["GLOBAL_UNIT_ASSIGNED_CONTEXT"])?;
        let mut units = Units {
            length: 1.0,
            angle: 1.0,
        };
        for unit in references(values.last()?) {
            if self.part(unit, &["LENGTH_UNIT"]).is_some() {
                // SI lengths are metres.
                units.length = self.unit_factor(unit, 0).unwrap_or(1.0e-3) * 1000.0;
            } else if self.part(unit, &["PLANE_ANGLE_UNIT"]).is_some() {
                units.angle = self.unit_factor(unit, 0).unwrap_or(1.0);
            }
        }
        Some(units)
    }

    fn unit_factor(&self, id: u64, depth: usize) -> Option<f64> {
        if depth > 8 {
            return None;
        }
        if let Some(values) = self.part(id, &["SI_UNIT"]) {
            // (prefix, name), after the dimensions in simple instances.
            let prefix = &values[values.len().checked_sub(2)?];
            let exponent = match prefix {
                Value::Enum(prefix) => match prefix.as_str() {
                    "GIGA" => 9,
                    "MEGA" => 6,
                    "KILO" => 3,
                    "HECTO" => 2,
                    "DECA" => 1,
                    "DECI" => -1,
                    "CENTI" => -2,
                    "MILLI" => -3,
                    "MICRO" => -6,
                    "NANO" => -9,
                    _ => 0,
                },
                _ => 0,
            };
            return Some(10f64.powi(exponent));
        }
        let values = self.part(id, &["CONVERSION_BASED_UNIT"])?;
        let measure = self.entities.get(&reference(values.last()?)?)?;
        let (value, unit) = measure
            .iter()
            .find_map(|(_, values)| Some((number(values.first()?)?, reference(values.get(1)?)?)))?;
        let factor = value * self.unit_factor(unit, depth + 1)?;
        (factor.is_finite() && factor > 0.0).then_some(factor)
    }

    // -----------------------------------------------------------------------
    // Shapes
    // -----------------------------------------------------------------------

    fn shape(&self, id: u64, units: Units) -> Shape {
        let mut shape = Shape::default();
        let mut seen = HashSet::new();
        self.collect(id, false, units, 0, &mut seen, &mut shape);
        let faces = std::mem::take(&mut shape.faces);
        shape.triangles.extend(tessellate_faces(&faces));
        shape
    }

    /// Adds the geometry below an item. `reversed` turns the faces over.
    fn collect(
        &self,
        id: u64,
        reversed: bool,
        units: Units,
        depth: usize,
        seen: &mut HashSet<u64>,
        shape: &mut Shape,
    ) {
        if depth > MAX_DEPTH || !seen.insert(id) {
            return;
        }
        let Some(parts) = self.entities.get(&id) else {
            return;
        };
        for (name, values) in parts {
            let mut follow = |value: Option<&Value>, reversed: bool| {
                let Some(value) = value else {
                    return;
                };
                for id in reference(value).into_iter().chain(references(value)) {
                    self.collect(id, reversed, units, depth + 1, seen, shape);
                }
            };
            match name.as_str() {
                "MANIFOLD_SOLID_BREP" | "FACETED_BREP" if values.len() >= 2 => {
                    follow(values.get(1), false);
                }
                "BREP_WITH_VOIDS" => {
                    if values.len() >= 3 {
                        follow(values.get(1), false);
                    }
                    follow(values.last(), false);
                }
                "SHELL_BASED_SURFACE_MODEL"
                | "FACE_BASED_SURFACE_MODEL"
                | "CLOSED_SHELL"
                | "OPEN_SHELL"
                | "CONNECTED_FACE_SET"
                | "GEOMETRIC_SET"
                | "GEOMETRIC_CURVE_SET"
                | "TESSELLATED_SHELL"
                | "TESSELLATED_SOLID"
                | "SHELL_BASED_WIREFRAME_MODEL"
                | "EDGE_BASED_WIREFRAME_MODEL"
                | "CONNECTED_EDGE_SET" => {
                    follow(values.get(1), reversed);
                }
                // (name, *, element, orientation)
                "ORIENTED_CLOSED_SHELL" | "ORIENTED_OPEN_SHELL" | "ORIENTED_FACE" => {
                    follow(values.get(2), reversed == is_true(values.get(3)));
                }
                "ADVANCED_FACE" | "FACE_SURFACE" => {
                    shape.faces.push(self.face(values, units, reversed));
                }
                "TRIANGULATED_FACE"
                | "COMPLEX_TRIANGULATED_FACE"
                | "TRIANGULATED_SURFACE_SET"
                | "COMPLEX_TRIANGULATED_SURFACE_SET" => {
                    self.tessellated(name, values, &mut shape.triangles);
                }
                "EDGE_CURVE" => {
                    if let Some(points) = self.edge_points(id) {
                        shape.lines.extend(points.windows(2).map(|p| [p[0], p[1]]));
                    }
                }
                "TRIMMED_CURVE" | "POLYLINE" | "CIRCLE" | "ELLIPSE" | "COMPOSITE_CURVE" => {
                    if let Some(points) = self.free_curve(id, units, 0) {
                        shape.lines.extend(points.windows(2).map(|p| [p[0], p[1]]));
                    }
                }
                _ if name.starts_with("B_SPLINE_CURVE") && shape.lines.is_empty() => {
                    if let Some(points) = self.free_curve(id, units, 0) {
                        shape.lines.extend(points.windows(2).map(|p| [p[0], p[1]]));
                    }
                }
                _ => {}
            }
        }
    }

    /// `(name, bounds, surface, same_sense)`
    fn face(&self, values: &[Value], units: Units, turned: bool) -> FaceJob {
        let mut loops = Vec::new();
        for bound in values.get(1).map(references).unwrap_or_default() {
            let edges = self.bound(bound);
            if !edges.is_empty() {
                loops.push(edges);
            }
        }
        let points: Vec<Vec<DVec3>> = loops
            .iter()
            .map(|edges| {
                edges
                    .iter()
                    .flat_map(|(_, points)| points.clone())
                    .collect()
            })
            .collect();
        let surface = values
            .get(2)
            .and_then(reference)
            .and_then(|id| self.surface(id, units, &points, 0));
        FaceJob {
            surface,
            loops,
            reversed: !is_true(values.get(3)),
            turned,
        }
    }

    /// The oriented edges of a face bound.
    fn bound(&self, id: u64) -> Vec<(usize, Vec<DVec3>)> {
        let Some(values) = self.part(id, &["FACE_OUTER_BOUND", "FACE_BOUND"]) else {
            return Vec::new();
        };
        let Some(loop_id) = values.get(1).and_then(reference) else {
            return Vec::new();
        };
        let mut edges = Vec::new();
        if let Some(poly) = self.part(loop_id, &["POLY_LOOP"]) {
            let points = poly.get(1).map(references).unwrap_or_default();
            edges.push((0, points.iter().filter_map(|id| self.point(*id)).collect()));
        } else if let Some(values) = self.part(loop_id, &["EDGE_LOOP"]) {
            for oriented in values.get(1).map(references).unwrap_or_default() {
                let Some(values) = self.part(oriented, &["ORIENTED_EDGE"]) else {
                    continue;
                };
                let Some(edge) = values.get(3).and_then(reference) else {
                    continue;
                };
                if let Some(points) = self.edge_points(edge) {
                    let mut points = points.to_vec();
                    if !is_true(values.get(4)) {
                        points.reverse();
                    }
                    edges.push((edge as usize, points));
                }
            }
        }
        if !is_true(values.get(2)) {
            edges.reverse();
            edges.iter_mut().for_each(|(_, points)| points.reverse());
        }
        edges
    }

    /// Cached so that both adjacent faces use identical points.
    fn edge_points(&self, id: u64) -> EdgePoints {
        if let Some(points) = self.edges.borrow().get(&id) {
            return points.clone();
        }
        let points = self.sample_edge(id).map(Rc::new);
        self.edges.borrow_mut().insert(id, points.clone());
        points
    }

    /// `EDGE_CURVE(name, start, end, curve, same_sense)`
    fn sample_edge(&self, id: u64) -> Option<Vec<DVec3>> {
        let values = self.part(id, &["EDGE_CURVE"])?;
        let vertex = |index: usize| {
            let vertex = self.part(reference(values.get(index)?)?, &["VERTEX_POINT"])?;
            self.point(reference(vertex.last()?)?)
        };
        let (start, end) = (vertex(1)?, vertex(2)?);
        let curve = values
            .get(3)
            .and_then(reference)
            .and_then(|id| self.curve(id, 0));
        let points = curve.and_then(|mut curve| {
            curve.reversed ^= !is_true(values.get(4));
            curve.points(start, end, None)
        });
        Some(points.unwrap_or_else(|| vec![start, end]))
    }

    /// Curves that are not part of a solid.
    fn free_curve(&self, id: u64, units: Units, depth: usize) -> Option<Vec<DVec3>> {
        if depth > 8 {
            return None;
        }
        if let Some(values) = self.part(id, &["POLYLINE"]) {
            let points = references(values.get(1)?);
            return points.into_iter().map(|id| self.point(id)).collect();
        }
        if let Some(values) = self.part(id, &["COMPOSITE_CURVE"]) {
            let mut points: Vec<DVec3> = Vec::new();
            for segment in references(values.get(1)?) {
                let values = self.part(segment, &["COMPOSITE_CURVE_SEGMENT"])?;
                let mut part = self.free_curve(reference(values.get(2)?)?, units, depth + 1)?;
                if !is_true(values.get(1)) {
                    part.reverse();
                }
                points.extend(part);
            }
            return Some(points);
        }
        if let Some(values) = self.part(id, &["TRIMMED_CURVE"]) {
            // (name, basis, trim1, trim2, sense, master)
            let basis = reference(values.get(1)?)?;
            let mut curve = self.curve(basis, 0)?;
            let end = |index: usize| -> Option<DVec3> {
                let trims = list(values.get(index)?);
                if let Some(point) = trims
                    .iter()
                    .filter_map(reference)
                    .find_map(|id| self.point(id))
                {
                    return Some(point);
                }
                let t = trims.iter().find_map(number)?;
                match (&curve.kind, self.part(basis, &["LINE"])) {
                    (CurveKind::Line, Some(line)) => {
                        let (origin, direction) = self.line(line)?;
                        Some(origin + direction * t)
                    }
                    (CurveKind::Ellipse { .. }, _) => curve.eval(t * units.angle),
                    _ => curve.eval(t),
                }
            };
            let (start, stop) = (end(2)?, end(3)?);
            curve.reversed ^= !is_true(values.get(4));
            return curve.points(start, stop, None);
        }
        self.curve(id, 0)?.closed_points()
    }

    /// `(name, coordinates, pnmax, normals, …, indices)`
    fn tessellated(&self, name: &str, values: &[Value], output: &mut Vec<Triangle>) {
        let coordinates = values
            .get(1)
            .and_then(reference)
            .and_then(|id| self.part(id, &["COORDINATES_LIST"]));
        let Some(coordinates) = coordinates.and_then(|values| values.last()) else {
            return;
        };
        let points: Vec<Option<DVec3>> = list(coordinates).iter().map(vector).collect();
        let complex = name.starts_with("COMPLEX");
        let Some(first) = values.len().checked_sub(if complex { 3 } else { 2 }) else {
            return;
        };
        // An optional list renumbers the points; all indices start at 1.
        let renumbered = numbers(&values[first]);
        let point = |index: f64| -> Option<DVec3> {
            let index = (index as usize).checked_sub(1)?;
            let index = if renumbered.is_empty() {
                index
            } else {
                (*renumbered.get(index)? as usize).checked_sub(1)?
            };
            *points.get(index)?
        };
        let mut add = |corners: [f64; 3]| {
            if let [Some(a), Some(b), Some(c)] = corners.map(point) {
                output.push([a, b, c]);
            }
        };
        if complex {
            for strip in list(&values[first + 1]) {
                for (position, corners) in numbers(strip).windows(3).enumerate() {
                    let (b, c) = if position % 2 == 0 { (1, 2) } else { (2, 1) };
                    add([corners[0], corners[b], corners[c]]);
                }
            }
            for fan in list(&values[first + 2]) {
                let fan = numbers(fan);
                for pair in fan.get(1..).unwrap_or_default().windows(2) {
                    add([fan[0], pair[0], pair[1]]);
                }
            }
        } else {
            for triangle in list(&values[first + 1]) {
                if let [a, b, c] = numbers(triangle)[..] {
                    add([a, b, c]);
                }
            }
        }
    }

    // -----------------------------------------------------------------------
    // Geometry
    // -----------------------------------------------------------------------

    fn point(&self, id: u64) -> Option<DVec3> {
        vector(self.part(id, &["CARTESIAN_POINT"])?.last()?)
    }

    fn direction(&self, id: u64) -> Option<DVec3> {
        vector(self.part(id, &["DIRECTION"])?.last()?)?.try_normalize()
    }

    /// `LINE(name, point, vector)`
    fn line(&self, values: &[Value]) -> Option<(DVec3, DVec3)> {
        let origin = self.point(reference(values.get(1)?)?)?;
        let vector = self.part(reference(values.get(2)?)?, &["VECTOR"])?;
        let direction = self.direction(reference(vector.get(1)?)?)?;
        let magnitude = vector.get(2).and_then(number).unwrap_or(1.0);
        Some((origin, direction * magnitude))
    }

    /// The origin and the axes of an `AXIS2_PLACEMENT_3D`.
    fn axes(&self, id: Option<u64>) -> Option<(DVec3, [DVec3; 3])> {
        let values = self.part(id?, &["AXIS2_PLACEMENT_3D"])?;
        let origin = self.point(reference(values.get(1)?)?)?;
        let direction = |index: usize| {
            values
                .get(index)
                .and_then(reference)
                .and_then(|id| self.direction(id))
        };
        let z = direction(2).unwrap_or(DVec3::Z);
        let hint = direction(3).unwrap_or(if z.x.abs() < 0.9 { DVec3::X } else { DVec3::Y });
        let x = perpendicular(z, hint);
        Some((origin, [x, z.cross(x), z]))
    }

    fn curve(&self, id: u64, depth: usize) -> Option<Curve> {
        if depth > 8 {
            return None;
        }
        let parts = self.entities.get(&id)?;
        let axes = |values: &[Value]| self.axes(values.get(1).and_then(reference));
        let value = |values: &[Value], index: usize| {
            values
                .get(index)
                .and_then(number)
                .filter(|value| *value > 0.0)
        };
        for (name, values) in parts {
            let kind = match name.as_str() {
                "LINE" => CurveKind::Line,
                "CIRCLE" => {
                    let (center, [x, y, _]) = axes(values)?;
                    let radius = value(values, 2)?;
                    CurveKind::Ellipse {
                        center,
                        major: x * radius,
                        minor: y * radius,
                    }
                }
                "ELLIPSE" => {
                    let (center, [x, y, _]) = axes(values)?;
                    CurveKind::Ellipse {
                        center,
                        major: x * value(values, 2)?,
                        minor: y * value(values, 3)?,
                    }
                }
                "HYPERBOLA" => {
                    let (center, [x, y, _]) = axes(values)?;
                    CurveKind::Hyperbola {
                        center,
                        a: x * value(values, 2)?,
                        b: y * value(values, 3)?,
                    }
                }
                "PARABOLA" => {
                    let (center, [x, y, _]) = axes(values)?;
                    let focus = value(values, 2)?;
                    CurveKind::Parabola {
                        center,
                        a: x * focus,
                        b: y * (2.0 * focus),
                    }
                }
                "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "TRIMMED_CURVE" => {
                    return self.curve(reference(values.get(1)?)?, depth + 1);
                }
                "POLYLINE" => {
                    let points = references(values.get(1)?);
                    let poles = points
                        .into_iter()
                        .map(|id| Some(self.point(id)?.extend(1.0)))
                        .collect::<Option<Vec<_>>>()?;
                    let knots = uniform_knots(1, poles.len(), true);
                    CurveKind::Nurbs(SplineCurve::new(1, knots, poles)?)
                }
                _ if name.ends_with("_CURVE")
                    || name.starts_with("B_SPLINE_CURVE")
                    || name == "BOUNDED_CURVE" =>
                {
                    CurveKind::Nurbs(self.spline_curve(parts)?)
                }
                _ => continue,
            };
            return Some(Curve {
                kind,
                reversed: false,
            });
        }
        None
    }

    /// The parameters of a part without the name that simple instances have,
    /// followed by those that belong to its subtypes.
    fn spline_curve(&self, parts: &Entity) -> Option<SplineCurve> {
        let (values, extra) = spline_parts(parts, "B_SPLINE_CURVE", 5)?;
        let degree = number(values.first()?)? as usize;
        let mut poles: Vec<DVec4> = references(values.get(1)?)
            .into_iter()
            .map(|id| Some(self.point(id)?.extend(1.0)))
            .collect::<Option<_>>()?;
        if let Some(weights) = weights(parts) {
            apply_weights(&mut poles, &numbers(weights))?;
        }
        let knots = match extra {
            Some([multiplicities, knots, ..]) => expand_knots(multiplicities, knots)?,
            _ => default_knots(parts, degree, poles.len()),
        };
        SplineCurve::new(degree, knots, poles)
    }

    fn spline_surface(&self, parts: &Entity) -> Option<SplineSurface> {
        let (values, extra) = spline_parts(parts, "B_SPLINE_SURFACE", 7)?;
        let degree = [
            number(values.first()?)? as usize,
            number(values.get(1)?)? as usize,
        ];
        // The control points are lists along v for every u.
        let mut columns: Vec<Vec<DVec4>> = list(values.get(2)?)
            .iter()
            .map(|column| {
                references(column)
                    .into_iter()
                    .map(|id| Some(self.point(id)?.extend(1.0)))
                    .collect::<Option<Vec<_>>>()
            })
            .collect::<Option<_>>()?;
        if let Some(weights) = weights(parts) {
            let weights = list(weights);
            if weights.len() != columns.len() {
                return None;
            }
            for (column, weights) in columns.iter_mut().zip(weights) {
                apply_weights(column, &numbers(weights))?;
            }
        }
        let count = [columns.len(), columns.first()?.len()];
        let knots = match extra {
            Some([mult_u, mult_v, knots_u, knots_v, ..]) => [
                expand_knots(mult_u, knots_u)?,
                expand_knots(mult_v, knots_v)?,
            ],
            _ => [0, 1].map(|axis| default_knots(parts, degree[axis], count[axis])),
        };
        SplineSurface::from_columns(degree, knots, &columns)
    }

    fn surface(
        &self,
        id: u64,
        units: Units,
        loops: &[Vec<DVec3>],
        depth: usize,
    ) -> Option<Surface> {
        if depth > 8 {
            return None;
        }
        let parts = self.entities.get(&id)?;
        let axes = |values: &[Value]| self.axes(values.get(1).and_then(reference));
        let value = |values: &[Value], index: usize| values.get(index).and_then(number);
        for (name, values) in parts {
            let kind = match name.as_str() {
                "PLANE" => {
                    let (origin, [u, v, _]) = axes(values)?;
                    SurfaceKind::Plane { origin, u, v }
                }
                "CYLINDRICAL_SURFACE" | "CONICAL_SURFACE" => {
                    let (center, [x, y, axis]) = axes(values)?;
                    let angle = if name == "CONICAL_SURFACE" {
                        value(values, 3)? * units.angle
                    } else {
                        0.0
                    };
                    SurfaceKind::Cone {
                        center,
                        axis,
                        x,
                        y,
                        radius: value(values, 2)?,
                        slope: angle.tan(),
                    }
                }
                "SPHERICAL_SURFACE" => {
                    let (center, axes) = axes(values)?;
                    SurfaceKind::Sphere {
                        center,
                        radius: value(values, 2)?,
                        axes,
                    }
                }
                "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                    let (center, axes) = axes(values)?;
                    SurfaceKind::Torus {
                        center,
                        axes,
                        major: value(values, 2)?,
                        minor: value(values, 3)?,
                    }
                }
                "SURFACE_OF_LINEAR_EXTRUSION" => {
                    let profile = self.profile(reference(values.get(1)?)?)?;
                    let vector = self.part(reference(values.get(2)?)?, &["VECTOR"])?;
                    let direction = self.direction(reference(vector.get(1)?)?)?;
                    return Surface::extruded(&profile, direction, loops);
                }
                "SURFACE_OF_REVOLUTION" => {
                    let profile = self.profile(reference(values.get(1)?)?)?;
                    let axis = self.part(reference(values.get(2)?)?, &["AXIS1_PLACEMENT"])?;
                    let base = self.point(reference(axis.get(1)?)?)?;
                    let direction = axis
                        .get(2)
                        .and_then(reference)
                        .and_then(|id| self.direction(id))
                        .unwrap_or(DVec3::Z);
                    return Surface::revolved(&profile, base, direction, loops);
                }
                "OFFSET_SURFACE" => {
                    let basis =
                        self.surface(reference(values.get(1)?)?, units, loops, depth + 1)?;
                    return basis.offset(value(values, 2)?);
                }
                "RECTANGULAR_TRIMMED_SURFACE" | "CURVE_BOUNDED_SURFACE" => {
                    let basis = reference(values.get(1)?)?;
                    return self.surface(basis, units, loops, depth + 1);
                }
                _ if name.ends_with("_SURFACE") || name.starts_with("B_SPLINE_SURFACE") => {
                    SurfaceKind::Nurbs(self.spline_surface(parts)?)
                }
                _ => continue,
            };
            return Some(Surface {
                kind,
                inward: false,
            });
        }
        None
    }

    fn profile(&self, id: u64) -> Option<Profile> {
        if let Some(values) = self.part(id, &["LINE"]) {
            let (origin, direction) = self.line(values)?;
            return Some(Profile::Line { origin, direction });
        }
        Some(Profile::Curve(self.curve(id, 0)?))
    }
}

/// Items with geometry of their own.
const SHAPES: [&str; 5] = [
    "MANIFOLD_SOLID_BREP",
    "FACETED_BREP",
    "SHELL_BASED_SURFACE_MODEL",
    "FACE_BASED_SURFACE_MODEL",
    "TESSELLATED_SOLID",
];

fn vector(value: &Value) -> Option<DVec3> {
    let values = numbers(value);
    let get = |index: usize| values.get(index).copied().unwrap_or(0.0);
    (values.len() >= 2 && values.iter().all(|value| value.is_finite()))
        .then(|| DVec3::new(get(0), get(1), get(2)))
}

type Parameters<'a> = (&'a [Value], Option<&'a [Value]>);

/// Splits B-spline parameters into the general ones and those with the knots.
/// Simple instances store the name and all of them in one list.
fn spline_parts<'a>(parts: &'a Entity, general: &str, count: usize) -> Option<Parameters<'a>> {
    let find = |suffix: &str| {
        parts
            .iter()
            .find(|(name, _)| name.strip_prefix(general) == Some(suffix))
            .map(|(_, values)| values.as_slice())
    };
    if parts.len() > 1 {
        return Some((find("")?, find("_WITH_KNOTS")));
    }
    let values = parts.first()?.1.get(1..)?;
    let general = values.get(..count.min(values.len()))?;
    let extra = find("_WITH_KNOTS").and_then(|_| values.get(count..));
    Some((general, extra))
}

fn weights(parts: &Entity) -> Option<&Value> {
    parts
        .iter()
        .find(|(name, _)| name.starts_with("RATIONAL_B_SPLINE"))
        .and_then(|(_, values)| values.last())
}

fn apply_weights(poles: &mut [DVec4], weights: &[f64]) -> Option<()> {
    if weights.len() != poles.len() || weights.iter().any(|w| *w <= 0.0 || !w.is_finite()) {
        return None;
    }
    for (pole, weight) in poles.iter_mut().zip(weights) {
        *pole *= *weight;
    }
    Some(())
}

fn expand_knots(multiplicities: &Value, knots: &Value) -> Option<Vec<f64>> {
    let (multiplicities, knots) = (numbers(multiplicities), numbers(knots));
    if multiplicities.len() != knots.len() || multiplicities.iter().any(|m| *m > 64.0) {
        return None;
    }
    Some(
        knots
            .iter()
            .zip(&multiplicities)
            .flat_map(|(knot, count)| std::iter::repeat_n(*knot, *count as usize))
            .collect(),
    )
}

/// The implied knots of uniform, quasi-uniform, and Bézier splines.
fn default_knots(parts: &Entity, degree: usize, poles: usize) -> Vec<f64> {
    let has = |prefix: &str| parts.iter().any(|(name, _)| name.starts_with(prefix));
    if has("BEZIER") && degree > 0 {
        let last = poles.saturating_sub(1) / degree;
        return (0..=last)
            .flat_map(|index| {
                let end = usize::from(index == 0 || index == last);
                std::iter::repeat_n(index as f64, degree.min(64) + end)
            })
            .collect();
    }
    uniform_knots(degree, poles, !has("UNIFORM"))
}

fn uniform_knots(degree: usize, poles: usize, clamped: bool) -> Vec<f64> {
    (0..(poles + 1).saturating_add(degree.min(64)))
        .map(|index| {
            if clamped {
                index.clamp(degree, poles.max(degree)) as f64
            } else {
                index as f64
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::RawMesh;

    fn volume(mesh: &RawMesh) -> f64 {
        mesh.triangles
            .iter()
            .map(|triangle| {
                let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].as_dvec3());
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    fn open_edges(mesh: &RawMesh) -> usize {
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &mesh.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *edges.entry((a, b)).or_default() += 1;
                *edges.entry((b, a)).or_default() -= 1;
            }
        }
        edges.values().filter(|count| **count != 0).count()
    }

    /// A closed revolved body between two circles, with the given side surface.
    fn turned(side: &str, radii: [f64; 2], unit: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
             #1=CARTESIAN_POINT('',(0.,0.,0.));#2=CARTESIAN_POINT('',(0.,0.,10.));\n\
             #3=DIRECTION('',(0.,0.,1.));#4=DIRECTION('',(1.,0.,0.));\n\
             #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);#6=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
             #7=CIRCLE('',#5,{r0:?});#8=CIRCLE('',#6,{r1:?});\n\
             #9=CARTESIAN_POINT('',({r0:?},0.,0.));#10=CARTESIAN_POINT('',({r1:?},0.,10.));\n\
             #11=VERTEX_POINT('',#9);#12=VERTEX_POINT('',#10);\n\
             #13=EDGE_CURVE('',#11,#11,#7,.T.);#14=EDGE_CURVE('',#12,#12,#8,.T.);\n\
             #15=DIRECTION('',({dx:?},0.,10.));#16=VECTOR('',#15,1.);#17=LINE('',#9,#16);\n\
             #18=EDGE_CURVE('',#11,#12,#17,.T.);\n\
             #20=ORIENTED_EDGE('',*,*,#13,.T.);#21=ORIENTED_EDGE('',*,*,#18,.T.);\n\
             #22=ORIENTED_EDGE('',*,*,#14,.F.);#23=ORIENTED_EDGE('',*,*,#18,.F.);\n\
             #24=EDGE_LOOP('',(#20,#21,#22,#23));#25=FACE_OUTER_BOUND('',#24,.T.);\n\
             {side}\n#31=ADVANCED_FACE('',(#25),#30,.T.);\n\
             #40=ORIENTED_EDGE('',*,*,#13,.F.);#41=EDGE_LOOP('',(#40));\n\
             #42=FACE_BOUND('',#41,.T.);#43=PLANE('',#5);#44=ADVANCED_FACE('',(#42),#43,.F.);\n\
             #50=ORIENTED_EDGE('',*,*,#14,.T.);#51=EDGE_LOOP('',(#50));\n\
             #52=FACE_BOUND('',#51,.T.);#53=PLANE('',#6);#54=ADVANCED_FACE('',(#52),#53,.T.);\n\
             #60=CLOSED_SHELL('',(#31,#44,#54));#61=MANIFOLD_SOLID_BREP('it''s; one',#60);\n\
             {unit}\n#71=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n\
             #72=(GEOMETRIC_REPRESENTATION_CONTEXT(3)\n\
             GLOBAL_UNIT_ASSIGNED_CONTEXT((#70,#71))REPRESENTATION_CONTEXT('',''));\n\
             #73=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#61),#72);\n",
            r0 = radii[0],
            r1 = radii[1],
            dx = radii[1] - radii[0],
        )
    }

    const MILLIMETRE: &str = "#70=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));";

    fn check(text: &str, expected: f64) {
        let mesh = parse(format!("{text}ENDSEC;\nEND-ISO-10303-21;\n").as_bytes()).unwrap();
        assert_eq!(open_edges(&mesh), 0);
        let volume = volume(&mesh);
        assert!(
            (volume / expected - 1.0).abs() < 0.012,
            "volume {volume}, expected {expected}"
        );
    }

    #[test]
    fn parses_example_step_file() {
        let bytes = std::fs::read("tests/fixtures/example.step").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(!mesh.triangles.is_empty());
        assert!(volume(&mesh) > 0.0);
    }

    #[test]
    fn parses_example_stp_file() {
        // An assembly of 52 solids with nested placements
        let bytes = std::fs::read("tests/fixtures/example.stp").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(open_edges(&mesh), 0);
        // Volume according to FreeCAD
        let expected = 8_265_361.7;
        assert!((volume(&mesh) - expected).abs() < expected * 0.002);
    }

    #[test]
    fn keeps_the_hole_of_the_bushing_open() {
        let bytes = std::fs::read("tests/fixtures/example_bushing.stp").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(open_edges(&mesh), 0);
        // Hexagon of 30 x 8 mm, boss of 20 x 12 mm, and a through hole of 10 x 20 mm
        let expected = 3.0_f64.sqrt() / 2.0 * 900.0 * 8.0 + std::f64::consts::PI * 700.0;
        assert!((volume(&mesh) - expected).abs() < expected * 0.002);
        // Folded triangles could cover the hole without changing the volume
        let covers_hole = mesh.triangles.iter().any(|triangle| {
            let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].as_dvec3().truncate());
            let point = glam::DVec2::new(0.13, 0.17);
            let sides = [(a, b), (b, c), (c, a)].map(|(p, q)| (q - p).perp_dot(point - p));
            sides.iter().all(|&side| side > 0.0) || sides.iter().all(|&side| side < 0.0)
        });
        assert!(!covers_hole);
    }

    #[test]
    fn tessellates_analytic_and_swept_sides() {
        let cylinder = std::f64::consts::PI * 160.0;
        let cone = std::f64::consts::PI * 10.0 / 3.0 * (16.0 + 8.0 + 4.0);
        check(
            &turned("#30=CYLINDRICAL_SURFACE('',#5,4.);", [4.0, 4.0], MILLIMETRE),
            cylinder,
        );
        check(
            &turned(
                "#30=CONICAL_SURFACE('',#5,4.,-0.19739555984988);",
                [4.0, 2.0],
                MILLIMETRE,
            ),
            cone,
        );
        check(
            &turned(
                "#30=SURFACE_OF_LINEAR_EXTRUSION('',#7,#29);#29=VECTOR('',#3,1.);",
                [4.0, 4.0],
                MILLIMETRE,
            ),
            cylinder,
        );
        check(
            &turned(
                "#30=SURFACE_OF_REVOLUTION('',#17,#29);#29=AXIS1_PLACEMENT('',#1,#3);",
                [4.0, 2.0],
                MILLIMETRE,
            ),
            cone,
        );
    }

    #[test]
    fn tessellates_rational_splines() {
        // The side of a cylinder as a complex rational B-spline instance.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let mut side = String::new();
        let mut columns = Vec::new();
        for index in 0..9 {
            let (sin, cos) = (f64::from(index) * std::f64::consts::FRAC_PI_4).sin_cos();
            let radius = if index % 2 == 0 { 4.0 } else { 4.0 / half };
            for (row, z) in [0.0, 10.0].into_iter().enumerate() {
                let id = 100 + index as usize * 2 + row;
                let (x, y) = (radius * cos, radius * sin);
                side += &format!("#{id}=CARTESIAN_POINT('',({x:?},{y:?},{z:?}));");
            }
            columns.push(format!("(#{},#{})", 100 + index * 2, 101 + index * 2));
        }
        let weights: Vec<String> = (0..9)
            .map(|index| {
                let weight = if index % 2 == 0 { 1.0 } else { half };
                format!("({weight:?},{weight:?})")
            })
            .collect();
        side += &format!(
            "#30=(BOUNDED_SURFACE()B_SPLINE_SURFACE(2,1,({}),.UNSPECIFIED.,.T.,.F.,.F.)\
             B_SPLINE_SURFACE_WITH_KNOTS((3,2,2,2,3),(2,2),(0.,1.,2.,3.,4.),(0.,1.),.UNSPECIFIED.)\
             GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(({}))\
             REPRESENTATION_ITEM('')SURFACE());",
            columns.join(","),
            weights.join(",")
        );
        check(
            &turned(&side, [4.0, 4.0], MILLIMETRE),
            std::f64::consts::PI * 160.0,
        );
    }

    #[test]
    fn converts_inches_and_places_assemblies() {
        let inch = "#70=(CONVERSION_BASED_UNIT('INCH',#75)LENGTH_UNIT()NAMED_UNIT(#76));\n\
            #75=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#77);\n\
            #76=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
            #77=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));";
        let part = turned("#30=CYLINDRICAL_SURFACE('',#5,4.);", [4.0, 4.0], inch);
        // The same part twice: unchanged, and moved by 2 inches along x.
        let text = format!(
            "{part}#80=CARTESIAN_POINT('',(2.,0.,0.));#81=AXIS2_PLACEMENT_3D('',#80,#3,#4);\n\
             #82=SHAPE_REPRESENTATION('',(#5,#81),#72);\n\
             #83=ITEM_DEFINED_TRANSFORMATION('','',#5,#5);\n\
             #84=ITEM_DEFINED_TRANSFORMATION('','',#5,#81);\n\
             #85=(REPRESENTATION_RELATIONSHIP('','',#73,#82)\
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#83)\
             SHAPE_REPRESENTATION_RELATIONSHIP());\n\
             #86=(REPRESENTATION_RELATIONSHIP('','',#73,#82)\
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#84)\
             SHAPE_REPRESENTATION_RELATIONSHIP());\nENDSEC;\n"
        );
        let mesh = parse(text.as_bytes()).unwrap();
        let (min, max) = mesh
            .vertices
            .iter()
            .fold((f32::MAX, f32::MIN), |(min, max), v| {
                (min.min(v.x), max.max(v.x))
            });
        assert!((min + 101.6).abs() < 0.01, "min = {min}");
        assert!((max - 152.4).abs() < 0.01, "max = {max}");
    }

    #[test]
    fn reads_tessellated_shapes() {
        let text = "ISO-10303-21;\nDATA;\n\
            #1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.),(0.,1.,0.)));\n\
            #2=TRIANGULATED_FACE('',#1,4,(),$,(),((1,2,3),(1,3,4)));\n\
            #3=TESSELLATED_SOLID('',(#2),$);\nENDSEC;\n";
        assert_eq!(parse(text.as_bytes()).unwrap().triangles.len(), 2);
    }

    #[test]
    fn rejects_invalid_step_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"solid test").is_err());
        assert!(parse(b"ISO-10303-21;\nDATA;\nENDSEC;\n").is_err());
        // Circular references must not recurse endlessly.
        let text = "ISO-10303-21;\nDATA;\n#1=SHELL_BASED_SURFACE_MODEL('',(#1,#2));\n\
            #2=OPEN_SHELL('',(#1,#3));\n#3=ADVANCED_FACE('',(#4),#5,.T.);\n\
            #5=OFFSET_SURFACE('',#5,1.,.F.);\nENDSEC;\n";
        assert!(parse(text.as_bytes()).is_err());
    }
}
