//! ACIS / Autodesk ShapeManager boundary representation reader.
//!
//! Inventor parts and DWG solids embed their exact geometry as ACIS save data,
//! either as text (SAT) or in a tagged binary encoding (SAB). This module reads
//! both encodings into the same records, evaluates the curves and surfaces, and
//! tessellates every face of every body. It is shared by the IPT and DWG
//! loaders.

pub use super::brep::Triangle;
use super::brep::{
    fill_boundary, perpendicular, Curve, CurveKind, Helix, SplineCurve, SplineSurface, Surface,
    SurfaceKind,
};
use glam::{DVec3, DVec4};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};

const MAX_TOPOLOGY_ITEMS: usize = 1_000_000;
const SAB_MARKERS: [&[u8]; 2] = [b"ASM BinaryFile", b"ACIS BinaryFile"];

// ---------------------------------------------------------------------------
// Records
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum Token {
    Number(f64),
    Enum,
    /// Record reference; `None` is the null pointer (`$-1`).
    Ref(Option<usize>),
    Word(String),
    Text,
    Flag(bool),
    Vector(DVec3),
    Open,
    Close,
}

#[derive(Debug)]
struct Record {
    name: String,
    tokens: Vec<Token>,
}

impl Record {
    /// Imprecise edges and vertices have their own types, such as
    /// `tvertex-vertex`, which add fields to the end of the usual ones.
    fn is(&self, kind: &str) -> bool {
        match self.name.strip_suffix(kind) {
            Some(prefix) => matches!(prefix, "" | "tvertex-" | "tedge-" | "tcoedge-"),
            None => false,
        }
    }

    /// A cursor placed after the fields shared by all entities: the attribute
    /// pointer and, in newer versions, some integers and the history pointer.
    fn fields(&self) -> Cursor<'_> {
        let mut pos = usize::from(matches!(self.tokens.first(), Some(Token::Ref(_))));
        let numbers = self.tokens[pos..]
            .iter()
            .take_while(|token| matches!(token, Token::Number(_)))
            .count();
        if (1..=3).contains(&numbers)
            && matches!(self.tokens.get(pos + numbers), Some(Token::Ref(_)))
        {
            pos += numbers + 1;
        }
        Cursor {
            tokens: &self.tokens,
            pos,
        }
    }
}

#[derive(Clone)]
struct Cursor<'a> {
    tokens: &'a [Token],
    pos: usize,
}

impl Cursor<'_> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn reference(&mut self) -> Option<usize> {
        let value = match self.peek() {
            Some(Token::Ref(value)) => *value,
            _ => None,
        };
        self.pos += 1;
        value
    }

    fn number(&mut self) -> Option<f64> {
        let Some(Token::Number(value)) = self.peek() else {
            return None;
        };
        let value = *value;
        self.pos += 1;
        value.is_finite().then_some(value)
    }

    fn count(&mut self) -> Option<usize> {
        let value = self.number()?;
        (value >= 0.0 && value <= self.tokens.len() as f64).then_some(value as usize)
    }

    fn vector(&mut self) -> Option<DVec3> {
        if let Some(Token::Vector(value)) = self.peek() {
            let value = *value;
            self.pos += 1;
            return value.is_finite().then_some(value);
        }
        Some(DVec3::new(self.number()?, self.number()?, self.number()?))
    }

    fn flag(&mut self) -> bool {
        let value = match self.peek() {
            Some(Token::Flag(value)) => *value,
            Some(Token::Number(value)) => *value != 0.0,
            Some(Token::Word(word)) => {
                matches!(word.as_str(), "reversed" | "reverse_v" | "F" | "TRUE")
            }
            _ => false,
        };
        self.pos += 1;
        value
    }

    /// An optional interval bound: a flag followed by a value when finite.
    fn bound(&mut self) -> Option<f64> {
        if self.flag() {
            self.number()
        } else {
            None
        }
    }
}

/// Byte offsets of all SAB streams embedded in `data`.
pub fn find_sab(data: &[u8]) -> Vec<usize> {
    let mut offsets: Vec<usize> = SAB_MARKERS
        .iter()
        .flat_map(|marker| {
            data.windows(marker.len())
                .enumerate()
                .filter(move |(_, window)| window == marker)
                .map(|(offset, _)| offset)
        })
        .collect();
    offsets.sort_unstable();
    offsets
}

struct SabReader<'a> {
    data: &'a [u8],
    pos: usize,
    wide: bool,
}

impl<'a> SabReader<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8], String> {
        let slice = self
            .pos
            .checked_add(len)
            .and_then(|end| self.data.get(self.pos..end))
            .ok_or_else(|| "Unexpected end of ACIS binary data.".to_owned())?;
        self.pos += len;
        Ok(slice)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        self.take(N)?
            .try_into()
            .map_err(|_| "Unexpected end of ACIS binary data.".to_owned())
    }

    fn int(&mut self) -> Result<i64, String> {
        if self.wide {
            Ok(i64::from_le_bytes(self.array()?))
        } else {
            Ok(i64::from(i32::from_le_bytes(self.array()?)))
        }
    }

    fn double(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.array()?))
    }

    fn text(&mut self, len: usize) -> Result<String, String> {
        Ok(String::from_utf8_lossy(self.take(len)?).into_owned())
    }

    /// Reads one tagged value. `None` marks the end of a record.
    fn value(&mut self) -> Result<Option<(u8, Token)>, String> {
        let tag = self.array::<1>()?[0];
        let token = match tag {
            2 => Token::Number(f64::from(self.array::<1>()?[0])),
            3 => Token::Number(f64::from(i16::from_le_bytes(self.array()?))),
            4 => Token::Number(self.int()? as f64),
            5 => Token::Number(f64::from(f32::from_le_bytes(self.array()?))),
            6 => Token::Number(self.double()?),
            7 => {
                let len = usize::from(self.array::<1>()?[0]);
                self.take(len)?;
                Token::Text
            }
            8 => {
                let len = usize::from(u16::from_le_bytes(self.array()?));
                self.take(len)?;
                Token::Text
            }
            9 | 18 => {
                let len = u32::from_le_bytes(self.array()?) as usize;
                self.take(len)?;
                Token::Text
            }
            10 => Token::Flag(true),
            11 => Token::Flag(false),
            12 => Token::Ref(usize::try_from(self.int()?).ok()),
            13 | 14 => {
                let len = usize::from(self.array::<1>()?[0]);
                Token::Word(self.text(len)?)
            }
            15 => Token::Open,
            16 => Token::Close,
            17 => return Ok(None),
            19 | 20 => Token::Vector(DVec3::new(self.double()?, self.double()?, self.double()?)),
            21 => {
                self.int()?;
                Token::Enum
            }
            22 => {
                self.take(16)?;
                Token::Text
            }
            23 => Token::Number(i64::from_le_bytes(self.array()?) as f64),
            _ => return Err(format!("Unknown ACIS binary data tag {tag}.")),
        };
        Ok(Some((tag, token)))
    }
}

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

pub struct Model {
    records: Vec<Record>,
    /// Definitions that `{ ref n }` points to, as (record, token) positions.
    subtypes: Vec<(usize, usize)>,
    unit_mm: f64,
    surfaces: RefCell<HashMap<usize, Option<std::rc::Rc<Surface>>>>,
    edges: RefCell<HashMap<usize, Option<std::rc::Rc<Vec<DVec3>>>>>,
}

impl Model {
    /// Parses a SAB stream that starts with its `BinaryFile` marker.
    pub fn from_sab(data: &[u8]) -> Result<Self, String> {
        let marker = SAB_MARKERS
            .iter()
            .find(|marker| data.starts_with(marker))
            .ok_or_else(|| "The ACIS binary header is missing.".to_owned())?;
        let header = 15;
        // The four header integers are followed by a tagged product string.
        let wide = data.get(marker.len()) == Some(&b'8')
            || (data.get(header + 16) != Some(&7) && data.get(header + 32) == Some(&7));
        let mut reader = SabReader {
            data,
            pos: header + if wide { 32 } else { 16 },
            wide,
        };
        let mut unit_mm = None;
        let mut doubles = 0;
        while doubles < 3 {
            match reader.value()? {
                Some((6, Token::Number(value))) => {
                    unit_mm.get_or_insert(value);
                    doubles += 1;
                }
                Some((7..=9, _)) => {}
                _ => return Err("The ACIS binary header is invalid.".to_owned()),
            }
        }

        let mut records = Vec::new();
        while reader.pos < data.len() {
            let mut name = String::new();
            let mut tokens = Vec::new();
            loop {
                let start = reader.pos;
                match reader.value()? {
                    None => break,
                    // Newer versions store the values of a transform as text.
                    Some((18, _)) if name == "transform" => {
                        let text = String::from_utf8_lossy(&data[start + 5..reader.pos]);
                        tokens.extend(
                            text.split_whitespace()
                                .map_while(|value| value.parse().ok())
                                .map(Token::Number),
                        );
                    }
                    Some((13 | 14, Token::Word(word))) if tokens.is_empty() => {
                        if !name.is_empty() {
                            name.push('-');
                        }
                        name.push_str(&word);
                        if is_end_marker(&name) {
                            break;
                        }
                    }
                    Some((_, token)) => tokens.push(token),
                }
            }
            if is_end_marker(&name) {
                break;
            }
            records.push(Record { name, tokens });
        }
        Self::new(records, unit_mm.unwrap_or(1.0))
    }

    /// Parses SAT text.
    pub fn from_sat(text: &str) -> Result<Self, String> {
        // Up to three header lines (plus a signature line in recent versions)
        // precede the entity records.
        let mut start = None;
        let mut unit_mm = 1.0;
        let mut offset = 0;
        for (index, line) in text.split_inclusive('\n').take(8).enumerate() {
            let mut words = line.split_whitespace();
            let first = words.next().unwrap_or("");
            let second = words.next().unwrap_or("");
            let name = if first.starts_with('-') {
                second
            } else {
                first
            };
            if index > 0 && name.starts_with(|c: char| c.is_ascii_lowercase()) {
                start = Some(offset);
                break;
            }
            if index == 2 {
                unit_mm = first.parse().unwrap_or(1.0);
            }
            offset += line.len();
        }
        let start = start.ok_or_else(|| "The ACIS text data has no entity records.".to_owned())?;
        Self::new(parse_sat_records(&text[start..]), unit_mm)
    }

    fn new(records: Vec<Record>, unit_mm: f64) -> Result<Self, String> {
        if records.is_empty() {
            return Err("The ACIS data does not contain any records.".to_owned());
        }
        let mut subtypes = Vec::new();
        for (record_index, record) in records.iter().enumerate() {
            for (index, pair) in record.tokens.windows(2).enumerate() {
                if pair[0] == Token::Open && !matches!(&pair[1], Token::Word(word) if word == "ref")
                {
                    subtypes.push((record_index, index));
                }
            }
        }
        Ok(Self {
            records,
            subtypes,
            unit_mm: if unit_mm.is_finite() && unit_mm > 0.0 {
                unit_mm
            } else {
                1.0
            },
            surfaces: RefCell::new(HashMap::new()),
            edges: RefCell::new(HashMap::new()),
        })
    }

    /// Millimetres per model unit.
    pub fn unit_mm(&self) -> f64 {
        self.unit_mm
    }

    fn record(&self, id: Option<usize>, kind: &str) -> Option<&Record> {
        self.records.get(id?).filter(|record| record.is(kind))
    }

    /// Follows a singly linked list of records of one kind.
    fn chain(&self, first: Option<usize>, kind: &str) -> Vec<usize> {
        let mut seen = HashSet::new();
        let mut items = Vec::new();
        let mut current = first;
        while let Some(record) = self.record(current, kind) {
            let id = current.unwrap_or_default();
            if !seen.insert(id) || items.len() > MAX_TOPOLOGY_ITEMS {
                break;
            }
            items.push(id);
            current = record.fields().reference();
        }
        items
    }

    /// Tessellates all bodies in model units, with body transforms applied.
    pub fn tessellate(&self) -> Result<Vec<Triangle>, String> {
        let mut triangles = Vec::new();
        let mut last_error = None;
        for index in 0..self.body_count() {
            last_error = self
                .tessellate_body(index, &mut triangles)
                .err()
                .or(last_error);
        }
        match last_error {
            Some(error) if triangles.is_empty() => Err(error),
            _ => Ok(triangles),
        }
    }

    pub fn body_count(&self) -> usize {
        self.bodies().count()
    }

    /// Whether each body has an attribute or an id.
    pub fn body_identities(&self) -> Vec<bool> {
        self.bodies()
            .map(|body| {
                let attribute = matches!(body.tokens.first(), Some(Token::Ref(Some(_))));
                let id = matches!(body.tokens.get(1), Some(Token::Number(id)) if *id >= 0.0);
                attribute || id
            })
            .collect()
    }

    fn bodies(&self) -> impl Iterator<Item = &Record> {
        self.records.iter().filter(|record| record.is("body"))
    }

    /// Adds the triangles of one body. An error means that faces are missing,
    /// but the others are added anyway.
    pub fn tessellate_body(&self, index: usize, output: &mut Vec<Triangle>) -> Result<(), String> {
        let body = self
            .bodies()
            .nth(index)
            .ok_or("The ACIS body is missing.")?;
        let mut fields = body.fields();
        // ACIS 28 stores a flag before the lump pointer.
        skip_version(&mut fields);
        let lump = fields.reference();
        let _wire = fields.reference();
        let transform = self.transform(fields.reference());
        let mut result = Ok(());
        for face in self.body_faces(lump) {
            let first = output.len();
            if let Err(error) = self.tessellate_face(face, output) {
                result = Err(error);
            }
            for point in output[first..].iter_mut().flatten() {
                *point = transform.apply(*point);
            }
            if transform.mirrors() {
                output[first..].iter_mut().for_each(|t| t.swap(1, 2));
            }
        }
        result
    }

    fn body_faces(&self, lump: Option<usize>) -> Vec<usize> {
        let mut faces = Vec::new();
        for lump in self.chain(lump, "lump") {
            let mut fields = self.records[lump].fields();
            fields.reference();
            for shell in self.chain(fields.reference(), "shell") {
                let mut fields = self.records[shell].fields();
                fields.reference();
                let subshell = fields.reference();
                faces.extend(self.chain(fields.reference(), "face"));
                self.subshell_faces(subshell, &mut HashSet::new(), &mut faces);
            }
        }
        faces
    }

    fn subshell_faces(&self, id: Option<usize>, seen: &mut HashSet<usize>, faces: &mut Vec<usize>) {
        let mut pending = vec![id];
        while let Some(id) = pending.pop() {
            let Some(record) = self.record(id, "subshell") else {
                continue;
            };
            if !seen.insert(id.unwrap_or_default()) {
                continue;
            }
            let mut fields = record.fields();
            fields.reference();
            pending.push(fields.reference());
            pending.push(fields.reference());
            faces.extend(self.chain(fields.reference(), "face"));
        }
    }

    fn transform(&self, id: Option<usize>) -> Transform {
        let read = || {
            // Nine matrix values, the translation, and the scale directly
            // precede the flags; the fields before them vary.
            let mut values = Vec::new();
            for token in &self.record(id, "transform")?.tokens {
                match token {
                    Token::Ref(_) => {}
                    Token::Number(value) => values.push(*value),
                    Token::Vector(value) => values.extend(value.to_array()),
                    _ => break,
                }
            }
            let values = &values[values.len().checked_sub(13)?..];
            if !values.iter().all(|value| value.is_finite()) {
                return None;
            }
            let vector = |index: usize| DVec3::from_slice(&values[index * 3..]);
            let axes = [vector(0), vector(1), vector(2)];
            let translation = vector(3);
            let scale = values[12];
            Some(Transform {
                axes: axes.map(|axis| axis * scale),
                translation,
            })
        };
        read().unwrap_or(Transform {
            axes: [DVec3::X, DVec3::Y, DVec3::Z],
            translation: DVec3::ZERO,
        })
    }

    // -----------------------------------------------------------------------
    // Topology
    // -----------------------------------------------------------------------

    fn vertex(&self, id: Option<usize>) -> Option<DVec3> {
        let fields = self.record(id, "vertex")?.fields();
        // The point is the last reference; the fields before it vary.
        let point = fields.tokens[fields.pos..]
            .iter()
            .rev()
            .find_map(|token| match token {
                Token::Ref(value) => Some(*value),
                _ => None,
            })?;
        self.record(point, "point")?.fields().vector()
    }

    /// The polyline of an edge from its start to its end vertex. Cached so
    /// that both adjacent faces use identical points.
    fn edge_points(&self, id: usize) -> Option<std::rc::Rc<Vec<DVec3>>> {
        if let Some(points) = self.edges.borrow().get(&id) {
            return points.clone();
        }
        let points = self.sample_edge(id).map(std::rc::Rc::new);
        self.edges.borrow_mut().insert(id, points.clone());
        points
    }

    fn sample_edge(&self, id: usize) -> Option<Vec<DVec3>> {
        let mut fields = self.record(Some(id), "edge")?.fields();
        let start = self.vertex(fields.reference())?;
        let t0 = fields.number();
        let end_id = fields.reference();
        let end = self.vertex(end_id)?;
        let t1 = fields.number();
        fields.reference();
        let curve_id = fields.reference();
        let reversed = fields.flag();
        if curve_id.is_none() {
            return Some(vec![start]);
        }
        let mut curve = self.curve(curve_id)?;
        curve.reversed ^= reversed;
        curve.points(start, end, t0.zip(t1))
    }

    /// The closed 3D polyline of a loop, following its coedges.
    fn loop_points(&self, id: usize) -> Result<Vec<DVec3>, String> {
        let mut fields = self.records[id].fields();
        fields.reference();
        let mut points: Vec<DVec3> = Vec::new();
        for coedge in self.chain(fields.reference(), "coedge") {
            let mut fields = self.records[coedge].fields();
            for _ in 0..3 {
                fields.reference();
            }
            let edge = fields.reference();
            let reversed = fields.flag();
            let Some(edge) = edge else {
                continue;
            };
            let edge = self
                .edge_points(edge)
                .ok_or_else(|| format!("ACIS edge {edge} has no usable geometry."))?;
            let mut add = |point: DVec3| {
                if points.last() != Some(&point) {
                    points.push(point);
                }
            };
            if reversed {
                edge.iter().rev().for_each(|point| add(*point));
            } else {
                edge.iter().for_each(|point| add(*point));
            }
        }
        while points.len() > 1 && points.first() == points.last() {
            points.pop();
        }
        Ok(points)
    }

    fn tessellate_face(&self, id: usize, output: &mut Vec<Triangle>) -> Result<(), String> {
        let mut fields = self.records[id].fields();
        fields.reference();
        let first_loop = fields.reference();
        fields.reference();
        fields.reference();
        let surface_id = fields.reference();
        let reversed = fields.flag();

        let mut loops = Vec::new();
        for loop_id in self.chain(first_loop, "loop") {
            // Loops around an apex or pole collapse to a single point.
            let points = self.loop_points(loop_id)?;
            if points.len() > 1 {
                loops.push(points);
            }
        }

        if let Some(surface) = self.surface(surface_id) {
            let flip = surface.inward != reversed;
            if let Some(triangles) = surface.tessellate(&loops, flip) {
                output.extend(triangles);
                return Ok(());
            }
        }
        // Unsupported procedural surface: approximate it from its boundary.
        let triangles = fill_boundary(&loops);
        if triangles.is_empty() {
            return Err(format!("ACIS face {id} uses unsupported geometry."));
        }
        output.extend(triangles);
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Geometry records
    // -----------------------------------------------------------------------

    /// Resolves the subtype opening at `pos`, following `{ ref n }`.
    fn subtype<'a>(&'a self, tokens: &'a [Token], pos: usize) -> Option<(&'a str, Cursor<'a>)> {
        let mut cursor = Cursor { tokens, pos };
        if cursor.peek() != Some(&Token::Open) {
            return None;
        }
        if matches!(tokens.get(pos + 1), Some(Token::Word(word)) if word == "ref") {
            cursor.pos += 2;
            // Not `count`: the number is not related to the size of this record.
            let index = cursor.number().filter(|index| *index >= 0.0)?;
            let &(record, position) = self.subtypes.get(index as usize)?;
            cursor = Cursor {
                tokens: &self.records[record].tokens,
                pos: position,
            };
        }
        let Some(Token::Word(name)) = cursor.tokens.get(cursor.pos + 1) else {
            return None;
        };
        cursor.pos += 2;
        Some((name, cursor))
    }

    fn curve(&self, id: Option<usize>) -> Option<Curve> {
        let record = self.records.get(id?)?;
        let mut fields = record.fields();
        match record.name.as_str() {
            "straight-curve" => Some(Curve {
                kind: CurveKind::Line,
                reversed: false,
            }),
            "ellipse-curve" => {
                let center = fields.vector()?;
                let normal = fields.vector()?.try_normalize()?;
                let major = fields.vector()?;
                let ratio = fields.number()?;
                Some(Curve {
                    kind: CurveKind::Ellipse {
                        center,
                        major,
                        minor: normal.cross(major) * ratio,
                    },
                    reversed: false,
                })
            }
            "intcurve-curve" => {
                let reversed = fields.flag();
                let (name, mut cursor) = self.subtype(fields.tokens, fields.pos)?;
                let kind = if name == "helix_int_cur" {
                    skip_version(&mut cursor);
                    let range = (cursor.bound(), cursor.bound());
                    CurveKind::Helix(read_helix(&mut cursor, range)?)
                } else {
                    CurveKind::Nurbs(find_spline(&cursor, read_spline_curve)?)
                };
                Some(Curve { kind, reversed })
            }
            _ => None,
        }
    }

    fn surface(&self, id: Option<usize>) -> Option<std::rc::Rc<Surface>> {
        let id = id?;
        if let Some(surface) = self.surfaces.borrow().get(&id) {
            return surface.clone();
        }
        let surface = self.read_surface(id).map(std::rc::Rc::new);
        self.surfaces.borrow_mut().insert(id, surface.clone());
        surface
    }

    fn read_surface(&self, id: usize) -> Option<Surface> {
        let record = self.records.get(id)?;
        let mut fields = record.fields();
        let (kind, inward) = match record.name.as_str() {
            "plane-surface" => {
                let origin = fields.vector()?;
                let normal = fields.vector()?.try_normalize()?;
                let u = perpendicular(normal, fields.vector().unwrap_or(DVec3::ZERO));
                let v = normal.cross(u);
                (SurfaceKind::Plane { origin, u, v }, false)
            }
            "cone-surface" => {
                let center = fields.vector()?;
                let axis = fields.vector()?.try_normalize()?;
                let major = fields.vector()?;
                let ratio = fields.number()?;
                fields.bound();
                fields.bound();
                let sin = fields.number()?;
                let cos = fields.number()?;
                if cos.abs() < 1.0e-9 {
                    return None;
                }
                let x = perpendicular(axis, major);
                let kind = SurfaceKind::Cone {
                    center,
                    axis,
                    x,
                    y: axis.cross(x) * ratio,
                    radius: major.length(),
                    slope: sin / cos,
                };
                (kind, cos < 0.0)
            }
            "sphere-surface" => {
                let center = fields.vector()?;
                let radius = fields.number()?;
                let kind = SurfaceKind::Sphere {
                    center,
                    radius: radius.abs(),
                    axes: [DVec3::X, DVec3::Y, DVec3::Z],
                };
                (kind, radius < 0.0)
            }
            "torus-surface" => {
                let center = fields.vector()?;
                let axis = fields.vector()?.try_normalize()?;
                let major = fields.number()?;
                let minor = fields.number()?;
                let x = perpendicular(axis, fields.vector().unwrap_or(DVec3::ZERO));
                let kind = SurfaceKind::Torus {
                    center,
                    axes: [x, axis.cross(x), axis],
                    major,
                    minor: minor.abs(),
                };
                (kind, minor < 0.0)
            }
            "spline-surface" => {
                let reversed = fields.flag();
                let (name, mut cursor) = self.subtype(fields.tokens, fields.pos)?;
                let kind = if name == "helix_spl_circ" {
                    skip_version(&mut cursor);
                    // The range around the tube, then the range along it.
                    cursor.bound();
                    cursor.bound();
                    cursor.bound();
                    cursor.bound();
                    cursor.number()?;
                    let range = (cursor.bound(), cursor.bound());
                    let helix = read_helix(&mut cursor, range)?;
                    // The tube radius is the last number of the definition.
                    let mut radius = None;
                    while !matches!(cursor.peek(), None | Some(Token::Close)) {
                        if let Some(Token::Number(value)) = cursor.peek() {
                            radius = Some(*value);
                        }
                        cursor.pos += 1;
                    }
                    SurfaceKind::HelixTube {
                        helix,
                        radius: radius.filter(|radius| *radius > 0.0)?,
                    }
                } else if name == "helix_spl_line" {
                    skip_version(&mut cursor);
                    let along = (cursor.bound()?, cursor.bound()?);
                    cursor.bound();
                    cursor.bound();
                    let range = (cursor.bound(), cursor.bound());
                    let helix = read_helix(&mut cursor, range)?;
                    // The definition ends with the direction of the line.
                    let mut depth = 0;
                    let end = (cursor.pos..cursor.tokens.len()).find(|&pos| {
                        match cursor.tokens[pos] {
                            Token::Open => depth += 1,
                            Token::Close if depth == 0 => return true,
                            Token::Close => depth -= 1,
                            _ => {}
                        }
                        false
                    })?;
                    let binary = matches!(cursor.tokens[end - 1], Token::Vector(_));
                    cursor.pos = end.checked_sub(if binary { 1 } else { 3 })?;
                    let line = cursor.vector().filter(|line| line.length_squared() > 0.0)?;
                    SurfaceKind::HelixBand {
                        helix,
                        line,
                        range: along,
                    }
                } else {
                    SurfaceKind::Nurbs(find_spline(&cursor, read_spline_surface)?)
                };
                (kind, reversed)
            }
            _ => return None,
        };
        Some(Surface { kind, inward })
    }
}

fn is_end_marker(name: &str) -> bool {
    ["End-of-ACIS", "End-of-ASM", "Begin-of-ACIS", "Begin-of-ASM"]
        .iter()
        .any(|marker| name.starts_with(marker))
}

fn parse_sat_records(text: &str) -> Vec<Record> {
    let bytes = text.as_bytes();
    let mut records = Vec::new();
    let mut name: Option<String> = None;
    let mut tokens = Vec::new();
    let mut pos = 0;
    while pos < bytes.len() {
        if bytes[pos].is_ascii_whitespace() {
            pos += 1;
            continue;
        }
        let start = pos;
        while pos < bytes.len() && !bytes[pos].is_ascii_whitespace() {
            pos += 1;
        }
        let word = String::from_utf8_lossy(&bytes[start..pos]);
        if word == "#" {
            records.push(Record {
                name: name.take().unwrap_or_default(),
                tokens: std::mem::take(&mut tokens),
            });
            continue;
        }
        if name.is_none() {
            if is_end_marker(&word) {
                break;
            }
            // Records may be prefixed with their index, written as `-n`.
            if !word.starts_with('-') {
                name = Some(word.into_owned());
            }
            continue;
        }
        if let Some(length) = word.strip_prefix('@').and_then(|n| n.parse::<usize>().ok()) {
            // Length-prefixed string after a single separator.
            pos = pos
                .saturating_add(1)
                .saturating_add(length)
                .min(bytes.len());
            tokens.push(Token::Text);
            continue;
        }
        tokens.push(match word.as_ref() {
            "{" => Token::Open,
            "}" => Token::Close,
            _ => {
                if let Some(target) = word.strip_prefix('$') {
                    Token::Ref(target.parse::<usize>().ok())
                } else if let Ok(value) = word.parse::<f64>() {
                    Token::Number(value)
                } else {
                    Token::Word(word.into_owned())
                }
            }
        });
    }
    records
}

struct Transform {
    axes: [DVec3; 3],
    translation: DVec3,
}

impl Transform {
    fn apply(&self, point: DVec3) -> DVec3 {
        self.axes[0] * point.x + self.axes[1] * point.y + self.axes[2] * point.z + self.translation
    }

    fn mirrors(&self) -> bool {
        self.axes[0].cross(self.axes[1]).dot(self.axes[2]) < 0.0
    }
}

fn read_helix(cursor: &mut Cursor<'_>, range: (Option<f64>, Option<f64>)) -> Option<Helix> {
    Some(Helix {
        range: (range.0?, range.1?),
        center: cursor.vector()?,
        a: cursor.vector()?,
        b: cursor.vector()?,
        pitch: cursor.vector()?,
        taper: cursor.number()?,
        axis: cursor.vector()?.try_normalize()?,
    })
}

fn skip_version(cursor: &mut Cursor<'_>) {
    if matches!(cursor.peek(), Some(Token::Number(_))) {
        cursor.pos += 1;
    }
}

/// Finds the first spline definition stored directly in a subtype. Procedural
/// geometry caches its B-spline approximation there.
fn find_spline<T>(cursor: &Cursor<'_>, read: fn(&mut Cursor<'_>, bool) -> Option<T>) -> Option<T> {
    let mut depth = 0usize;
    for pos in cursor.pos..cursor.tokens.len() {
        match &cursor.tokens[pos] {
            Token::Open => depth += 1,
            Token::Close => depth = depth.checked_sub(1)?,
            Token::Word(word) if depth == 0 && (word == "nubs" || word == "nurbs") => {
                let mut start = Cursor {
                    tokens: cursor.tokens,
                    pos: pos + 1,
                };
                if let Some(value) = read(&mut start, word == "nurbs") {
                    return Some(value);
                }
            }
            _ => {}
        }
    }
    None
}

fn skip_words(cursor: &mut Cursor<'_>, count: usize) -> Option<()> {
    for _ in 0..count {
        if !matches!(cursor.peek(), Some(Token::Enum | Token::Word(_))) {
            return None;
        }
        cursor.pos += 1;
    }
    Some(())
}

/// Reads (knot, multiplicity) pairs. ACIS leaves out one repetition of the end
/// knots compared to the usual clamped knot vector.
fn read_knots(cursor: &mut Cursor<'_>, count: usize) -> Option<Vec<f64>> {
    let mut knots = Vec::new();
    for index in 0..count {
        let value = cursor.number()?;
        let ends = usize::from(index == 0) + usize::from(index + 1 == count);
        let repeat = cursor.count()?.min(64) + ends;
        knots.extend(std::iter::repeat_n(value, repeat));
    }
    Some(knots)
}

fn read_pole(cursor: &mut Cursor<'_>, rational: bool) -> Option<DVec4> {
    let point = cursor.vector()?;
    let weight = if rational { cursor.number()? } else { 1.0 };
    Some((point * weight).extend(weight))
}

fn read_spline_curve(cursor: &mut Cursor<'_>, rational: bool) -> Option<SplineCurve> {
    let degree = cursor.count().filter(|degree| (1..=32).contains(degree))?;
    skip_words(cursor, 1)?;
    let count = cursor.count()?;
    let knots = read_knots(cursor, count)?;
    let poles = (0..knots.len().checked_sub(degree + 1)?)
        .map(|_| read_pole(cursor, rational))
        .collect::<Option<Vec<_>>>()?;
    (poles.len() > degree).then_some(SplineCurve {
        degree,
        knots,
        poles,
    })
}

fn read_spline_surface(cursor: &mut Cursor<'_>, rational: bool) -> Option<SplineSurface> {
    let degree_u = cursor.count().filter(|degree| (1..=32).contains(degree))?;
    let degree_v = cursor.count().filter(|degree| (1..=32).contains(degree))?;
    skip_words(cursor, if rational { 5 } else { 4 })?;
    let count_u = cursor.count()?;
    let count_v = cursor.count()?;
    let knots_u = read_knots(cursor, count_u)?;
    let knots_v = read_knots(cursor, count_v)?;
    let poles_u = knots_u.len().checked_sub(degree_u + 1)?;
    let poles_v = knots_v.len().checked_sub(degree_v + 1)?;
    let rows = (0..poles_v)
        .map(|_| {
            (0..poles_u)
                .map(|_| read_pole(cursor, rational))
                .collect::<Option<Vec<_>>>()
        })
        .collect::<Option<Vec<_>>>()?;
    if poles_u <= degree_u || poles_v <= degree_v {
        return None;
    }
    Some(SplineSurface::new(
        [degree_u, degree_v],
        [knots_u, knots_v],
        rows,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn volume(triangles: &[Triangle]) -> f64 {
        triangles
            .iter()
            .map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0)
            .sum()
    }

    /// Every directed edge of a closed mesh is matched by its opposite.
    fn open_edges(triangles: &[Triangle]) -> usize {
        let key = |p: DVec3| [p.x, p.y, p.z].map(|value| (value * 1.0e6).round() as i64);
        let mut edges: HashMap<_, i32> = HashMap::new();
        for triangle in triangles {
            for index in 0..3 {
                let (a, b) = (key(triangle[index]), key(triangle[(index + 1) % 3]));
                if a != b {
                    *edges.entry((a, b)).or_default() += 1;
                    *edges.entry((b, a)).or_default() -= 1;
                }
            }
        }
        edges.values().filter(|count| **count != 0).count()
    }

    #[test]
    fn tessellates_sat_cylinder_without_seam_edges() {
        // Radius 1.5875 and length 100; the side face is bounded by two circles.
        let text = std::fs::read_to_string("tests/fixtures/example.sat").unwrap();
        let triangles = Model::from_sat(&text).unwrap().tessellate().unwrap();
        let expected = PI * 1.5875f64.powi(2) * 100.0;
        assert!((volume(&triangles) / expected - 1.0).abs() < 0.01);
        assert_eq!(open_edges(&triangles), 0);
    }

    #[test]
    fn reads_imprecise_edges_and_vertices() {
        // The same cylinder, but with the names for imprecise geometry.
        let text = std::fs::read_to_string("tests/fixtures/example.sat").unwrap();
        let expected = Model::from_sat(&text).unwrap().tessellate().unwrap();
        let text: String = text
            .lines()
            .map(|line| {
                let kind = ["coedge ", "edge ", "vertex "]
                    .into_iter()
                    .find(|kind| line.trim_start_matches(['-', ' ']).starts_with(kind));
                match kind.map(str::trim_end) {
                    Some(kind) => line.replacen(kind, &format!("t{kind}-{kind}"), 1) + "\n",
                    None => format!("{line}\n"),
                }
            })
            .collect();
        assert!(text.contains("tedge-edge") && text.contains("tcoedge-coedge"));
        let triangles = Model::from_sat(&text).unwrap().tessellate().unwrap();
        assert_eq!(triangles.len(), expected.len());
        assert_eq!(open_edges(&triangles), 0);
    }

    #[test]
    fn tessellates_complete_sphere_and_torus() {
        let solid = |surface: &str| {
            format!(
                "400 6 1 0\n4 test 4 ACIS 4 date\n1 1e-06 1e-10\n\
                 body $-1 $1 $-1 $-1 #\nlump $-1 $-1 $2 $0 #\n\
                 shell $-1 $-1 $-1 $3 $-1 $1 #\n\
                 face $-1 $-1 $-1 $2 $-1 $4 forward single #\n{surface} #\n\
                 End-of-ACIS-data\n"
            )
        };
        let sphere = solid("sphere-surface $-1 1 2 3 2 1 0 0 0 0 1 forward_v I I I I");
        let triangles = Model::from_sat(&sphere).unwrap().tessellate().unwrap();
        assert!((volume(&triangles) / (4.0 / 3.0 * PI * 8.0) - 1.0).abs() < 0.02);
        assert_eq!(open_edges(&triangles), 0);

        let torus = solid("torus-surface $-1 0 0 0 0 0 1 5 1 1 0 0 forward_v I I I I");
        let triangles = Model::from_sat(&torus).unwrap().tessellate().unwrap();
        assert!((volume(&triangles) / (2.0 * PI * PI * 5.0) - 1.0).abs() < 0.02);
        assert_eq!(open_edges(&triangles), 0);
    }

    #[test]
    fn applies_body_transforms() {
        // The body is scaled by two and moved; newer versions add an integer.
        for prefix in ["$-1", "$-1 -1"] {
            let text = format!(
                "400 6 1 0\n4 test 4 ACIS 4 date\n1 1e-06 1e-10\n\
                 body $-1 $1 $-1 $5 #\nlump $-1 $-1 $2 $0 #\n\
                 shell $-1 $-1 $-1 $3 $-1 $1 #\n\
                 face $-1 $-1 $-1 $2 $-1 $4 forward single #\n\
                 sphere-surface $-1 0 0 0 1 1 0 0 0 0 1 forward_v I I I I #\n\
                 transform {prefix} 1 0 0 0 1 0 0 0 1 10 0 0 2 no_rotate no_reflect no_shear #\n"
            );
            let triangles = Model::from_sat(&text).unwrap().tessellate().unwrap();
            let max = triangles
                .iter()
                .flatten()
                .fold(f64::NEG_INFINITY, |max, point| max.max(point.x));
            assert!((max - 12.0).abs() < 0.02, "max = {max}");
        }
    }

    #[test]
    fn rejects_invalid_acis_data() {
        assert!(Model::from_sab(b"").is_err());
        assert!(Model::from_sab(b"ASM BinaryFile4\0\0\0\0").is_err());
        assert!(Model::from_sat("").is_err());
        assert!(Model::from_sat("400 0 1 0\nnothing here").is_err());
    }
}
