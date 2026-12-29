//! SketchUp model (`.skp`) loader for files of releases 7 to 2020.
//!
//! These files are a single MFC archive: a graph of objects in which every
//! class and object receives the next number of a shared map when it is first
//! written, and is referred to by that number afterwards. All records in front
//! of the geometry therefore have to be read as well. Newer releases use a
//! different container, which is not supported.

use super::brep::{tessellate_face, Surface, SurfaceKind, Triangle};
use crate::mesh::{MeshWelder, RawMesh};
use glam::{DMat4, DVec3, DVec4};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

/// SketchUp stores all lengths in inches.
const MILLIMETRES: f64 = 25.4;
const MAX_NESTING: usize = 128;
const MAX_DEPTH: usize = 64;
const MAX_ELEMENTS: usize = 50_000_000;
const BIG_TAG: u16 = 0x7FFF;
const NEW_CLASS: u16 = 0xFFFF;

// ---------------------------------------------------------------------------
// Objects
// ---------------------------------------------------------------------------

type Slot = usize;

/// The common part of everything that can be drawn.
#[derive(Clone, Copy, Default)]
struct Element {
    hidden: bool,
    layer: Slot,
}

struct Loop {
    edges: Vec<(Slot, bool)>,
}

enum Object {
    Vertex(DVec3),
    Edge {
        element: Element,
        ends: [Slot; 2],
    },
    Face {
        element: Element,
        normal: DVec3,
        loops: Vec<Slot>,
    },
    Loop(Loop),
    EdgeUse {
        edge: Slot,
        reversed: bool,
    },
    Layer {
        hidden: bool,
    },
    Definition {
        entities: Vec<Slot>,
    },
    Instance {
        element: Element,
        definition: Slot,
        transform: DMat4,
    },
    Polyline {
        element: Element,
        points: Vec<DVec3>,
    },
    /// Objects without geometry.
    Other,
}

enum Entry {
    Class(Rc<str>),
    Object(Object),
}

struct Archive<'a> {
    data: &'a [u8],
    pos: usize,
    release: u32,
    has_layer_groups: bool,
    /// The shared map. Number 0 is the null reference.
    map: Vec<Entry>,
    depth: usize,
}

fn truncated() -> String {
    "The SketchUp file ends unexpectedly.".to_owned()
}

impl<'a> Archive<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8], String> {
        let end = self.pos.checked_add(len).ok_or_else(truncated)?;
        let bytes = self.data.get(self.pos..end).ok_or_else(truncated)?;
        self.pos = end;
        Ok(bytes)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut bytes = [0; N];
        bytes.copy_from_slice(self.take(N)?);
        Ok(bytes)
    }

    fn byte(&mut self) -> Result<u8, String> {
        Ok(self.array::<1>()?[0])
    }

    fn u16(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.array()?))
    }

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn count(&mut self) -> Result<usize, String> {
        Ok(self.u32()? as usize)
    }

    fn f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.array()?))
    }

    fn vector(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(self.f64()?, self.f64()?, self.f64()?))
    }

    /// A UTF-16 string, whose length escalates from one to four bytes.
    fn string(&mut self) -> Result<String, String> {
        if self.array()? != [0xFF, 0xFE, 0xFF] {
            return Err(format!(
                "Unexpected data in the SketchUp file at offset {}.",
                self.pos
            ));
        }
        let mut len = usize::from(self.byte()?);
        if len == 0xFF {
            len = usize::from(self.u16()?);
            if len == 0xFFFF {
                len = self.count()?;
            }
        }
        let bytes = self.take(len.checked_mul(2).ok_or_else(truncated)?)?;
        let units: Vec<u16> = bytes
            .as_chunks::<2>()
            .0
            .iter()
            .map(|unit| u16::from_le_bytes(*unit))
            .collect();
        Ok(String::from_utf16_lossy(&units))
    }

    /// Reads an object pointer. Objects are stored where they are first used.
    fn object(&mut self) -> Result<Slot, String> {
        let tag = self.u16()?;
        let (is_class, slot) = match tag {
            NEW_CLASS => {
                self.u16()?;
                let len = usize::from(self.u16()?);
                let name = String::from_utf8_lossy(self.take(len)?).into_owned();
                self.map.push(Entry::Class(name.into()));
                (true, self.map.len() - 1)
            }
            BIG_TAG => {
                let tag = self.u32()?;
                (tag >> 31 != 0, (tag & 0x7FFF_FFFF) as usize)
            }
            _ => (tag >> 15 != 0, usize::from(tag & 0x7FFF)),
        };
        if !is_class {
            return if slot < self.map.len() {
                Ok(slot)
            } else {
                Err(format!("Invalid SketchUp object reference {slot}."))
            };
        }
        let Some(Entry::Class(name)) = self.map.get(slot) else {
            return Err(format!("Invalid SketchUp class reference {slot}."));
        };
        let name = name.clone();
        // The object is numbered before its contents.
        let slot = self.map.len();
        self.map.push(Entry::Object(Object::Other));
        self.depth += 1;
        if self.depth > MAX_NESTING {
            return Err("The SketchUp objects are nested too deeply.".to_owned());
        }
        let object = self.body(&name)?;
        self.depth -= 1;
        self.map[slot] = Entry::Object(object);
        Ok(slot)
    }

    fn objects(&mut self) -> Result<Vec<Slot>, String> {
        let count = self.count()?;
        // Every pointer takes at least two bytes.
        if count > (self.data.len() - self.pos) / 2 {
            return Err(truncated());
        }
        (0..count).map(|_| self.object()).collect()
    }

    /// A persistent number, stored without its zero bytes.
    fn persistent_id(&mut self) -> Result<(), String> {
        if self.release >= 17 {
            let mask = self.byte()?;
            self.take(mask.count_ones() as usize)?;
        }
        Ok(())
    }

    /// The start of every entity: attributes and the persistent number.
    fn preamble(&mut self) -> Result<(), String> {
        self.object()?;
        self.persistent_id()
    }

    fn element(&mut self) -> Result<Element, String> {
        self.preamble()?;
        self.drawing_base()
    }

    fn drawing_base(&mut self) -> Result<Element, String> {
        self.object()?;
        // Hidden, casts and receives shadows, soft, smooth, locked.
        let flags = self.array::<6>()?;
        Ok(Element {
            hidden: flags[0] != 0,
            layer: self.object()?,
        })
    }

    fn body(&mut self, class: &str) -> Result<Object, String> {
        match class {
            "CVertex" => {
                self.preamble()?;
                return Ok(Object::Vertex(self.vector()?));
            }
            "CEdge" => {
                let element = self.element()?;
                let ends = [self.object()?, self.object()?];
                self.object()?;
                return Ok(Object::Edge { element, ends });
            }
            "CEdgeUse" => {
                self.preamble()?;
                let edge = self.object()?;
                let reversed = self.byte()? != 0;
                self.object()?;
                return Ok(Object::EdgeUse { edge, reversed });
            }
            "CLoop" => {
                self.preamble()?;
                self.take(2)?;
                let mut edges = Vec::new();
                loop {
                    let slot = self.object()?;
                    if slot == 0 {
                        return Ok(Object::Loop(Loop { edges }));
                    }
                    if let Some(Object::EdgeUse { edge, reversed }) = self.get(slot) {
                        edges.push((*edge, *reversed));
                    }
                }
            }
            "CFace" => {
                let element = self.element()?;
                let normal = self.vector()?;
                self.f64()?;
                let loops = self.objects()?;
                self.object()?;
                return Ok(Object::Face {
                    element,
                    normal,
                    loops,
                });
            }
            "CLayer" => return self.layer(),
            "CComponentDefinition" => return self.definition(),
            "CComponentInstance" | "CGroup" | "CImage" => return self.instance(),
            "CPolyline3d" => {
                let element = self.element()?;
                let count = self.count()?;
                if count > (self.data.len() - self.pos) / 24 {
                    return Err(truncated());
                }
                let points = (0..count)
                    .map(|_| self.vector())
                    .collect::<Result<_, _>>()?;
                return Ok(Object::Polyline { element, points });
            }
            _ => {}
        }
        // Everything below only has to be skipped.
        match class {
            "CCurve" | "CArcCurve" => {
                self.preamble()?;
                self.take(5)?;
                if class == "CArcCurve" {
                    self.take(14 * 8)?;
                }
            }
            "CAttributeContainer" => {
                self.preamble()?;
                while self.object()? != 0 {}
            }
            "CAttributeNamed" => {
                self.preamble()?;
                self.take(4)?;
                self.string()?;
                self.attributes()?;
                self.take(4)?;
            }
            "CFaceTextureCoords" => {
                self.preamble()?;
                self.take(4 + 24 * 8)?;
                for _ in 0..2 {
                    let pins = self.count()?;
                    self.take(pins.checked_mul(32).ok_or_else(truncated)?)?;
                }
                self.take(8)?;
            }
            "CDib" => {
                let kind = self.u32()?;
                let len = self.count()?;
                self.take(len)?;
                if kind == 1 {
                    // The JPEG quality.
                    self.take(4)?;
                }
            }
            "CCamera" => {
                self.take(137)?;
                self.take(2)?;
                self.string()?;
                self.take(33)?;
            }
            "CThumbnail" => {
                self.preamble()?;
                self.object()?;
                self.object()?;
            }
            "CMaterial" => self.material()?,
            "CRelationship" => {
                self.preamble()?;
                self.object()?;
                self.object()?;
            }
            "CSkFont" => {
                self.preamble()?;
                self.string()?;
                self.take(2 + 4 + 1 + 8)?;
            }
            "CConstructionPoint" => {
                self.element()?;
                self.take(6 * 8 + 1)?;
            }
            "CConstructionLine" => {
                self.element()?;
                self.take(8 * 8 + 4)?;
            }
            "CSectionPlane" => {
                self.element()?;
                self.take(4 * 8)?;
                if self.release >= 18 {
                    self.string()?;
                    self.string()?;
                }
            }
            "CDimensionLinear" => {
                self.dimension()?;
                self.anchor()?;
                self.anchor()?;
                self.take(6 * 8 + 4 + 2 * 8 + 4)?;
            }
            "CDimensionRadial" => {
                self.dimension()?;
                let edge = self.object()?;
                self.take(2 * 8 + 1)?;
                if edge == 0 {
                    self.take(14 * 8)?;
                }
            }
            "CText" => {
                self.element()?;
                self.object()?;
                self.take(2 * 8)?;
                self.anchor()?;
                self.take(6 * 8 + 4 + 4 + 2 + 4 + 1)?;
                self.string()?;
                self.take(5)?;
            }
            "CLayerGroup" => {
                self.preamble()?;
                self.string()?;
                self.objects()?;
                self.objects()?;
                self.byte()?;
            }
            "CCustomLineStyle" => {
                self.preamble()?;
                if self.release == 19 {
                    self.take(2)?;
                    self.persistent_id()?;
                }
                self.string()?;
                self.string()?;
                self.take(3 * 8)?;
            }
            _ => {
                return Err(format!(
                    "The SketchUp file contains the unsupported object {class}."
                ))
            }
        }
        Ok(Object::Other)
    }

    fn dimension(&mut self) -> Result<(), String> {
        self.element()?;
        self.string()?;
        self.object()?;
        self.take(5).map(|_| ())
    }

    fn anchor(&mut self) -> Result<(), String> {
        self.take(4 + 4 + 3 * 8)?;
        self.object()?;
        self.object()?;
        self.objects()?;
        self.objects()?;
        Ok(())
    }

    /// Keys and values up to an empty key.
    fn attributes(&mut self) -> Result<(), String> {
        while !self.string()?.is_empty() {
            self.attribute_value(0)?;
        }
        Ok(())
    }

    fn attribute_value(&mut self, depth: usize) -> Result<(), String> {
        let kind = self.byte()?;
        let len = match kind {
            0x00 => 0,
            0x07 => 1,
            0x04 | 0x05 | 0x09 => 4,
            0x06 | 0x0C => 8,
            0x11 | 0x12 => 24,
            0x14 => 104,
            0x0A => {
                self.string()?;
                0
            }
            0x0B if depth < MAX_NESTING => {
                for _ in 0..self.u32()? {
                    self.attribute_value(depth + 1)?;
                }
                0
            }
            _ => return Err(format!("Unknown SketchUp attribute type {kind}.")),
        };
        self.take(len).map(|_| ())
    }

    fn material(&mut self) -> Result<(), String> {
        self.preamble()?;
        self.string()?;
        if self.byte()? == 0 {
            self.take(1 + 4)?;
        } else {
            self.object()?;
            if self.release >= 17 {
                self.byte()?;
            }
            self.object()?;
            self.take(2 * 8)?;
            self.string()?;
            self.take(4 + 1 + 4)?;
        }
        self.string()?;
        // Type, colorize type, transparency, and whether it is used.
        self.take(4 + 4 + 8 + 1).map(|_| ())
    }

    fn layer(&mut self) -> Result<Object, String> {
        self.preamble()?;
        self.string()?;
        let hidden = self.byte()? != 0;
        self.take(2)?;
        self.persistent_id()?;
        self.string()?;
        self.take(2 + 4)?;
        self.string()?;
        self.take(4 + 4 + 8 + 1 + 4)?;
        if self.release >= 19 {
            self.object()?;
        }
        Ok(Object::Layer { hidden })
    }

    fn definition(&mut self) -> Result<Object, String> {
        let entities = self.container()?;
        self.take(16)?;
        for _ in 0..3 {
            self.string()?;
        }
        // Time stamp, reference point, and behavior.
        self.take(if self.release >= 17 { 47 } else { 46 })?;
        self.object()?;
        Ok(Object::Definition { entities })
    }

    fn instance(&mut self) -> Result<Object, String> {
        let element = self.element()?;
        let definition = self.object()?;
        let [x, y, z] = [self.vector()?, self.vector()?, self.vector()?];
        let translation = self.vector()?;
        let weight = self.f64()?;
        // The rotation is stored in rows; the last value is a common divisor.
        let mut transform = DMat4::from_cols(
            x.extend(translation.x),
            y.extend(translation.y),
            z.extend(translation.z),
            DVec4::W,
        )
        .transpose();
        if weight != 0.0 && weight != 1.0 && weight.is_finite() {
            transform = DMat4::from_scale(DVec3::splat(1.0 / weight)) * transform;
        }
        self.string()?;
        if self.release >= 14 {
            self.take(16)?;
        }
        Ok(Object::Instance {
            element,
            definition,
            transform,
        })
    }

    /// The part that the model shares with every component definition: its
    /// materials, layers, definitions, and entities.
    fn container(&mut self) -> Result<Vec<Slot>, String> {
        self.element()?;
        self.preamble()?;
        self.objects()?;
        self.object()?;
        self.preamble()?;
        self.objects()?;
        self.object()?;
        if self.release >= 20 && self.has_layer_groups {
            self.take(3)?;
            self.string()?;
            self.objects()?;
            self.take(5)?;
        }
        self.objects()?;
        let entities = self.objects()?;
        self.objects()?;
        self.object()?;
        Ok(entities)
    }

    /// Reads everything in front of the model.
    fn prologue(&mut self) -> Result<(), String> {
        if self.array()? != [0xFF, 0xFF, 0x00, 0x00] {
            return Err("The SketchUp version map is missing.".to_owned());
        }
        let len = usize::from(self.u16()?);
        if self.take(len)? != b"CVersionMap" {
            return Err("The SketchUp version map is missing.".to_owned());
        }
        self.map.push(Entry::Class("CVersionMap".into()));
        self.map.push(Entry::Object(Object::Other));
        loop {
            let name = self.string()?;
            self.u32()?;
            self.has_layer_groups |= name == "CLayerGroup";
            if name == "End-Of-Version-Map" {
                break;
            }
        }
        let modern = self.release >= 17;
        self.take(if modern { 20 } else { 12 })?;
        self.object()?;
        self.take(if modern { 15 } else { 14 })?;
        self.string()?;
        self.u32()?;
        for _ in 0..self.u32()? {
            self.string()?;
            self.attributes()?;
        }
        self.object()?;
        self.object()?;
        self.object()?;
        self.preamble()?;
        let display_settings = match self.release {
            7 => 187,
            8..=17 => 206,
            18 => 211,
            19 => 212,
            _ => 213,
        };
        self.take(display_settings + 8)?;
        Ok(())
    }

    fn get(&self, slot: Slot) -> Option<&Object> {
        match self.map.get(slot)? {
            Entry::Object(object) => Some(object),
            Entry::Class(_) => None,
        }
    }
}

// ---------------------------------------------------------------------------
// Model
// ---------------------------------------------------------------------------

#[derive(Default)]
struct Shape {
    triangles: Vec<Triangle>,
    lines: Vec<[DVec3; 2]>,
    children: Vec<(Slot, DMat4)>,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The SKP file is empty.".to_owned());
    }
    let mut archive = Archive {
        data: bytes,
        pos: 0,
        release: 0,
        has_layer_groups: false,
        map: vec![Entry::Object(Object::Other)],
        depth: 0,
    };
    if archive.string().ok().as_deref() != Some("SketchUp Model") {
        return Err("The file does not start with a SketchUp header.".to_owned());
    }
    let version = archive.string()?;
    archive.release = version
        .trim_start_matches('{')
        .split('.')
        .next()
        .and_then(|number| number.parse().ok())
        .ok_or_else(|| format!("Invalid SketchUp version '{version}'."))?;
    if archive.release > 20 {
        return Err(
            "SketchUp files of version 2021 or newer are not supported. Save a copy as version 2020 or older."
                .to_owned(),
        );
    }
    if archive.release < 7 {
        return Err("SketchUp files older than version 7 are not supported.".to_owned());
    }
    // Identifier, original path, and time stamp.
    archive.take(16)?;
    archive.string()?;
    archive.take(4)?;
    archive.prologue()?;
    let entities = archive.container()?;

    let mut model = Model {
        archive,
        shapes: HashMap::new(),
        welder: MeshWelder::new(),
        count: 0,
    };
    let root = Rc::new(model.shape(&entities));
    model.place(&root, DMat4::IDENTITY, 0)?;
    let mesh = model.welder.finish();
    if mesh.is_empty() {
        return Err("The SketchUp file does not contain any visible geometry.".to_owned());
    }
    Ok(mesh)
}

struct Model<'a> {
    archive: Archive<'a>,
    shapes: HashMap<Slot, Rc<Shape>>,
    welder: MeshWelder,
    count: usize,
}

impl Model<'_> {
    fn visible(&self, element: &Element) -> bool {
        !element.hidden
            && !matches!(
                self.archive.get(element.layer),
                Some(Object::Layer { hidden: true })
            )
    }

    fn vertex(&self, slot: Slot) -> Option<DVec3> {
        match self.archive.get(slot)? {
            Object::Vertex(point) => Some(*point),
            _ => None,
        }
    }

    fn edge(&self, slot: Slot) -> Option<[DVec3; 2]> {
        match self.archive.get(slot)? {
            Object::Edge { ends, .. } => Some([self.vertex(ends[0])?, self.vertex(ends[1])?]),
            _ => None,
        }
    }

    fn shape(&self, entities: &[Slot]) -> Shape {
        let mut shape = Shape::default();
        let mut used = HashSet::new();
        for slot in entities {
            match self.archive.get(*slot) {
                Some(Object::Face {
                    element,
                    normal,
                    loops,
                }) => {
                    let loops: Vec<Vec<(usize, Vec<DVec3>)>> = loops
                        .iter()
                        .filter_map(|slot| match self.archive.get(*slot) {
                            Some(Object::Loop(Loop { edges })) => Some(edges),
                            _ => None,
                        })
                        .map(|edges| {
                            edges
                                .iter()
                                .filter_map(|(edge, reversed)| {
                                    let mut points = self.edge(*edge)?;
                                    if *reversed {
                                        points.swap(0, 1);
                                    }
                                    Some((*edge, points.to_vec()))
                                })
                                .collect()
                        })
                        .collect();
                    used.extend(loops.iter().flatten().map(|(edge, _)| *edge));
                    if self.visible(element) {
                        let plane = loops
                            .iter()
                            .flatten()
                            .next()
                            .and_then(|(_, points)| plane(points[0], *normal));
                        shape
                            .triangles
                            .extend(tessellate_face(plane.as_ref(), &loops, false));
                    }
                }
                Some(Object::Instance {
                    element,
                    definition,
                    transform,
                }) if self.visible(element) => shape.children.push((*definition, *transform)),
                Some(Object::Polyline { element, points }) if self.visible(element) => {
                    shape
                        .lines
                        .extend(points.windows(2).map(|pair| [pair[0], pair[1]]));
                }
                _ => {}
            }
        }
        // Edges of faces are visible anyway; the others are drawn as lines.
        for slot in entities.iter().filter(|slot| !used.contains(slot)) {
            if let Some(Object::Edge { element, .. }) = self.archive.get(*slot) {
                if self.visible(element) {
                    shape.lines.extend(self.edge(*slot));
                }
            }
        }
        shape
    }

    fn place(&mut self, shape: &Shape, transform: DMat4, depth: usize) -> Result<(), String> {
        self.count += 1 + shape.triangles.len() + shape.lines.len();
        if depth > MAX_DEPTH || self.count > MAX_ELEMENTS {
            return Err("The SketchUp components are nested too deeply.".to_owned());
        }
        let mirrored = transform.determinant() < 0.0;
        let place = |point: DVec3| (transform.transform_point3(point) * MILLIMETRES).as_vec3();
        for triangle in &shape.triangles {
            let mut triangle = triangle.map(place);
            if mirrored {
                triangle.swap(1, 2);
            }
            self.welder.add_triangle(triangle)?;
        }
        for line in &shape.lines {
            self.welder.add_line(line.map(place))?;
        }
        for (definition, local) in &shape.children {
            let child = match self.shapes.get(definition) {
                Some(child) => child.clone(),
                None => {
                    let Some(Object::Definition { entities }) = self.archive.get(*definition)
                    else {
                        continue;
                    };
                    let child = Rc::new(self.shape(entities));
                    self.shapes.insert(*definition, child.clone());
                    child
                }
            };
            self.place(&child, transform * *local, depth + 1)?;
        }
        Ok(())
    }
}

fn plane(origin: DVec3, normal: DVec3) -> Option<Surface> {
    let normal = normal.try_normalize()?;
    let u = normal.any_orthonormal_vector();
    Some(Surface {
        kind: SurfaceKind::Plane {
            origin,
            u,
            v: normal.cross(u),
        },
        inward: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_skp_file() {
        let bytes = std::fs::read("tests/fixtures/example.skp").unwrap();
        assert!(!parse(&bytes).unwrap().is_empty());
    }

    #[test]
    fn explains_unsupported_versions() {
        for (version, hint) in [("{21.0.1}", "2020"), ("{6.0.1}", "older")] {
            let mut data = Vec::new();
            for text in ["SketchUp Model", version] {
                data.extend([0xFF, 0xFE, 0xFF, text.len() as u8]);
                data.extend(text.encode_utf16().flat_map(u16::to_le_bytes));
            }
            assert!(parse(&data).unwrap_err().contains(hint));
        }
    }

    #[test]
    fn rejects_invalid_skp_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not a model").is_err());
        let bytes = std::fs::read("tests/fixtures/example.skp").unwrap();
        assert!(parse(&bytes[..bytes.len() / 2]).is_err());
    }
}
