//! Rhino 3D model (`.3dm`) loader.
//!
//! A file is a sequence of chunks: a type code, a length, and contents that can
//! have more chunks. Tables list the settings, layers, block definitions, and
//! objects. The format is described by the source code of the openNURBS library.
//! Files of Rhino 1 have a completely different structure.

mod archive;
mod geometry;
mod shape;
mod subd;

use crate::mesh::{MeshWelder, RawMesh};
use archive::{id, Id, Object, Reader, ANONYMOUS, CLASS};
use glam::{DMat4, DVec3, DVec4};
use shape::Shape;
use std::collections::{HashMap, HashSet};

const MAGIC: &[u8] = b"3D Geometry File Format ";
/// Other programs can put their own header in front of a file.
const MAX_MAGIC_OFFSET: usize = 32 * 1024 * 1024;

const PROPERTIES: u32 = 0x1000_0014;
const LIBRARY_VERSION: u32 = 0xA000_0026;
const SETTINGS: u32 = 0x1000_0015;
const UNITS: u32 = 0x2000_8031;
const LAYERS: u32 = 0x1000_0011;
const LAYER: u32 = 0x2000_8050;
const BLOCKS: u32 = 0x1000_0021;
const BLOCK: u32 = 0x2000_8076;
const OBJECTS: u32 = 0x1000_0013;
const OBJECT: u32 = 0x2000_8070;
const ATTRIBUTES: u32 = 0x0200_8072;
/// Name and id of a block
const COMPONENT: u32 = 0x4000_8002;

const BLOCK_REFERENCE: Id = id(0xF9CF_B638, 0xB9D4, 0x4340, 0x87E3_C56E_7865_D96A);

const MAX_DEPTH: usize = 32;
const MAX_PLACED: usize = 1_000_000;
const MAX_TRIANGLES: usize = 50_000_000;

struct Layer {
    hidden: bool,
    id: Id,
    parent: Id,
}

enum Content {
    Shape(Shape),
    /// A block with its position.
    Block(Id, DMat4),
    Failed,
}

struct Item {
    id: Id,
    /// Whether the object only exists as a part of a block.
    in_block: bool,
    content: Content,
}

#[derive(Default)]
struct Model {
    unit_mm: f64,
    layers: HashMap<i32, Layer>,
    blocks: HashMap<Id, Vec<Id>>,
    items: Vec<Item>,
    /// Whether some blocks could not be read.
    failed: bool,
}

/// Returns the model, the number of visible objects, and why parts may be
/// missing.
pub fn parse(bytes: &[u8]) -> Result<(RawMesh, usize, Option<String>), String> {
    let mut reader = open(bytes)?;
    let mut model = Model {
        unit_mm: 1.0,
        ..Model::default()
    };
    let mut known = false;
    let mut cut_off = false;
    // A new reader has the version of the library after the properties.
    while !reader.is_empty() {
        let Ok(mut table) = reader.chunk() else {
            cut_off = true;
            break;
        };
        known |= table.code & 0xFFFF_FF00 == 0x1000_0000;
        match table.code {
            PROPERTIES => {
                while let Ok(record) = table.contents.chunk() {
                    if record.code == LIBRARY_VERSION {
                        reader.library = record.value as u32;
                    }
                }
            }
            SETTINGS => {
                while let Ok(mut record) = table.contents.chunk() {
                    if record.code == UNITS {
                        model.unit_mm = parse_unit(&mut record.contents)?;
                    }
                }
            }
            LAYERS => {
                for object in records(table.contents, LAYER) {
                    // Without its layer, an object is visible.
                    if let Ok((index, layer)) = parse_layer(object) {
                        model.layers.insert(index, layer);
                    }
                }
            }
            BLOCKS => {
                for object in records(table.contents, BLOCK) {
                    match parse_block(object) {
                        Ok((id, items)) => {
                            model.blocks.insert(id, items);
                        }
                        Err(_) => model.failed = true,
                    }
                }
            }
            OBJECTS => {
                while let Ok(record) = table.contents.chunk() {
                    if record.code == OBJECT {
                        model.items.extend(model.parse_item(record.contents));
                    }
                }
            }
            _ => {}
        }
    }
    if !known {
        return Err(if reader.version == 1 {
            "Files of Rhino 1 are not supported. Save the file with a newer version of Rhino."
                .to_owned()
        } else {
            "The 3DM file does not contain a model.".to_owned()
        });
    }
    model.finish(cut_off)
}

fn open(bytes: &[u8]) -> Result<Reader<'_>, String> {
    if bytes.is_empty() {
        return Err("The 3DM file is empty.".to_owned());
    }
    let searched = &bytes[..bytes.len().min(MAX_MAGIC_OFFSET)];
    let start = searched
        .windows(MAGIC.len())
        .position(|window| window == MAGIC)
        .ok_or_else(|| "The file is not a Rhino 3DM model.".to_owned())?;
    let header = bytes[start + MAGIC.len()..]
        .get(..8)
        .and_then(|version| std::str::from_utf8(version).ok())
        .and_then(|version| version.trim().parse().ok());
    let version = header.ok_or_else(|| "The 3DM file has an invalid version.".to_owned())?;
    Ok(Reader::new(&bytes[start + MAGIC.len() + 8..], version))
}

/// The objects of a table that has one in every record.
fn records(mut table: Reader<'_>, code: u32) -> Vec<Object<'_>> {
    let mut objects = Vec::new();
    while let Ok(mut record) = table.chunk() {
        if record.code == code {
            objects.extend(record.contents.object().ok().flatten());
        }
    }
    objects
}

/// Millimetres per unit.
fn parse_unit(reader: &mut Reader<'_>) -> Result<f64, String> {
    let version = reader.u32()?;
    let unit = reader.u32()?;
    Ok(match unit {
        1 => 1.0e-3,
        3 => 10.0,
        4 => 1.0e3,
        5 => 1.0e6,
        6 => 2.54e-5,
        7 => 0.0254,
        8 => 25.4,
        9 => 304.8,
        10 => 1_609_344.0,
        11 if version >= 102 => {
            reader.skip(3 * 8 + 2 * 4)?;
            let metres = reader.f64()?;
            if metres.is_finite() && metres > 0.0 {
                metres * 1.0e3
            } else {
                1.0
            }
        }
        12 => 1.0e-7,
        13 => 1.0e-6,
        14 => 100.0,
        15 => 1.0e4,
        16 => 1.0e5,
        17 => 1.0e9,
        18 => 1.0e12,
        19 => 914.4,
        20 => 25.4 / 72.0,
        21 => 25.4 / 6.0,
        22 => 1_852_000.0,
        // Millimetres, or no unit
        _ => 1.0,
    })
}

fn parse_layer(object: Object<'_>) -> Result<(i32, Layer), String> {
    let mut reader = object.data;
    let (_, minor) = reader.short_version()?;
    let mode = reader.u32()?;
    let index = reader.i32()?;
    // IGES level, material, unused value, color, and line style
    reader.skip(3 * 4 + 4 + 2 * 2 + 2 * 8)?;
    reader.skip_string()?;
    let mut layer = Layer {
        hidden: mode == 1,
        id: [0; 16],
        parent: [0; 16],
    };
    if minor >= 1 {
        layer.hidden |= !reader.bool()?;
    }
    if minor >= 5 {
        // Line pattern, print color and width, and whether it is locked
        reader.skip(4 + 4 + 8 + 1)?;
        layer.id = reader.id()?;
    }
    if minor >= 6 && reader.library > 200_505_110 {
        layer.parent = reader.id()?;
    }
    Ok((index, layer))
}

/// The id of a block and of the objects in it.
fn parse_block(object: Object<'_>) -> Result<(Id, Vec<Id>), String> {
    let mut reader = object.data;
    if reader.next_code() != Some(ANONYMOUS) {
        reader.short_version()?;
        return Ok((reader.id()?, reader.list(16, Reader::id)?));
    }
    let (mut reader, _) = reader.versioned()?;
    let mut attributes = reader.expect(COMPONENT)?;
    // Version of the attributes, then a byte before every value tells if it is
    // there: serial numbers, and the id.
    attributes.skip(2 * 4)?;
    if attributes.u8()? == 1 {
        attributes.skip(3 * 4)?;
    }
    let id = if attributes.u8()? == 1 {
        attributes.id()?
    } else {
        [0; 16]
    };
    // How the block is updated
    reader.skip(4)?;
    let _unit = reader.anonymous()?;
    for _ in 0..3 {
        reader.skip_string()?;
    }
    reader.skip(6 * 8)?;
    let items = if reader.bool()? {
        reader.list(16, Reader::id)?
    } else {
        Vec::new()
    };
    Ok((id, items))
}

#[derive(Default)]
struct Attributes {
    id: Id,
    layer: i32,
    hidden: bool,
    in_block: bool,
    /// Whether the object is on the page of a drawing.
    on_page: bool,
}

impl Attributes {
    fn parse(mut reader: Reader<'_>) -> Result<Self, String> {
        let (major, minor) = reader.short_version()?;
        let mut attributes = Self {
            id: reader.id()?,
            layer: reader.i32()?,
            ..Self::default()
        };
        let mut mode = 0;
        if major == 1 {
            // Material, color, line style, and wire density
            reader.skip(4 + 4 + 2 * 2 + 2 * 8 + 4)?;
            mode = reader.u8()?;
            reader.skip(3)?;
            reader.skip_string()?;
            reader.skip_string()?;
            attributes.hidden = mode & 15 == 1;
            if minor >= 1 {
                reader.list(4, Reader::i32)?;
            }
            if minor >= 2 {
                attributes.hidden = !reader.bool()?;
            }
            if minor >= 6 {
                reader.list(32, |reader| reader.skip(32))?;
                // Decoration, print color and width, and line pattern
                reader.skip(4 + 1 + 4 + 1 + 8 + 4)?;
                attributes.on_page = reader.u8()? == 1;
            }
        } else {
            // Only values that differ from the default are stored.
            loop {
                match reader.u8()? {
                    1 | 2 => reader.skip_string()?,
                    3 | 4 | 10 => reader.skip(4)?,
                    5 => {
                        reader.anonymous()?;
                    }
                    6 | 7 => reader.skip(4)?,
                    8 => reader.skip(8)?,
                    11 => attributes.hidden = !reader.bool()?,
                    12 => mode = reader.u8()?,
                    9 | 13..=17 => reader.skip(1)?,
                    18 => {
                        reader.list(4, Reader::i32)?;
                    }
                    19 => attributes.on_page = reader.u8()? == 1,
                    _ => break,
                }
            }
        }
        attributes.in_block = mode & 15 == 3;
        Ok(attributes)
    }
}

/// `None` if the object is something else than a block.
fn parse_reference(object: &Object<'_>) -> Result<Option<Content>, String> {
    if object.class != BLOCK_REFERENCE {
        return Ok(None);
    }
    let mut reader = object.data.clone();
    reader.short_version()?;
    let id = reader.id()?;
    let mut row = || {
        Ok::<_, String>(DVec4::new(
            reader.f64()?,
            reader.f64()?,
            reader.f64()?,
            reader.f64()?,
        ))
    };
    let rows = [row()?, row()?, row()?, row()?];
    let transform = DMat4::from_cols(rows[0], rows[1], rows[2], rows[3]).transpose();
    Ok(Some(Content::Block(id, transform)))
}

impl Model {
    /// `None` if there is nothing to show.
    fn parse_item(&self, mut reader: Reader<'_>) -> Option<Item> {
        let mut content = None;
        let mut attributes = Attributes::default();
        while let Ok(chunk) = reader.chunk() {
            match chunk.code {
                CLASS => content = Object::parse(chunk.contents).ok().flatten(),
                // Without attributes, an object is visible.
                ATTRIBUTES => {
                    attributes = Attributes::parse(chunk.contents).unwrap_or_default();
                }
                _ => {}
            }
        }
        let visible =
            !attributes.hidden && !attributes.on_page && self.is_layer_visible(attributes.layer);
        if !visible {
            return None;
        }
        let object = content?;
        let content = match parse_reference(&object) {
            Ok(Some(block)) => block,
            Ok(None) => match Shape::parse(object) {
                Ok(shape) => Content::Shape(shape?),
                Err(_) => Content::Failed,
            },
            Err(_) => Content::Failed,
        };
        Some(Item {
            id: attributes.id,
            in_block: attributes.in_block,
            content,
        })
    }

    fn is_layer_visible(&self, index: i32) -> bool {
        let mut layer = self.layers.get(&index);
        for _ in 0..MAX_DEPTH {
            let Some(current) = layer else {
                return true;
            };
            if current.hidden {
                return false;
            }
            layer = self
                .layers
                .values()
                .find(|layer| current.parent != [0; 16] && layer.id == current.parent);
        }
        true
    }

    fn finish(&self, cut_off: bool) -> Result<(RawMesh, usize, Option<String>), String> {
        let by_id: HashMap<Id, &Item> = self.items.iter().map(|item| (item.id, item)).collect();
        let mut output = Output {
            model: self,
            by_id,
            welder: MeshWelder::new(),
            placed: 0,
            failed: self.failed,
            missing: HashSet::new(),
        };
        let scale = DMat4::from_scale(DVec3::splat(self.unit_mm));
        let mut count = 0;
        for item in self.items.iter().filter(|item| !item.in_block) {
            output.place(item, scale, 0)?;
            count += 1;
        }
        let mut warnings = Vec::new();
        if cut_off {
            warnings.push("The file is incomplete.");
        }
        if output.failed {
            warnings.push("Some objects could not be displayed completely.");
        }
        if !output.missing.is_empty() {
            warnings.push("Blocks in other files are not shown.");
        }
        let mesh = output.welder.finish();
        if mesh.is_empty() {
            return Err(if warnings.is_empty() {
                "The 3DM file does not contain any visible surfaces, meshes, or curves.".to_owned()
            } else {
                format!("The 3DM model cannot be shown. {}", warnings.join(" "))
            });
        }
        let warning = (!warnings.is_empty()).then(|| warnings.join(" "));
        Ok((mesh, count, warning))
    }
}

struct Output<'a> {
    model: &'a Model,
    by_id: HashMap<Id, &'a Item>,
    welder: MeshWelder,
    placed: usize,
    failed: bool,
    /// Blocks without contents.
    missing: HashSet<Id>,
}

impl Output<'_> {
    fn place(&mut self, item: &Item, transform: DMat4, depth: usize) -> Result<(), String> {
        self.placed += 1;
        if depth > MAX_DEPTH || self.placed > MAX_PLACED {
            return Err("The blocks in the 3DM file are nested too deeply.".to_owned());
        }
        match &item.content {
            Content::Failed => self.failed = true,
            Content::Shape(shape) => {
                self.failed |= shape.incomplete;
                if self.welder.triangle_count() + shape.triangles.len() > MAX_TRIANGLES {
                    return Err("The 3DM model is too large.".to_owned());
                }
                let mirrored = transform.determinant() < 0.0;
                let place = |point: DVec3| transform.transform_point3(point).as_vec3();
                for triangle in &shape.triangles {
                    let [a, b, c] = triangle.map(place);
                    if a == b || b == c || c == a {
                        continue;
                    }
                    self.welder
                        .add_triangle(if mirrored { [a, c, b] } else { [a, b, c] })?;
                }
                for line in &shape.lines {
                    let line = line.map(place);
                    if line[0] != line[1] {
                        self.welder.add_line(line)?;
                    }
                }
            }
            Content::Block(id, position) => match self.model.blocks.get(id) {
                Some(items) if !items.is_empty() => {
                    for id in items {
                        // Hidden objects are not in the list.
                        if let Some(&item) = self.by_id.get(id) {
                            self.place(item, transform * *position, depth + 1)?;
                        }
                    }
                }
                _ => {
                    self.missing.insert(*id);
                }
            },
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn read(name: &str) -> Vec<u8> {
        std::fs::read(format!("tests/fixtures/{name}")).unwrap()
    }

    fn check(name: &str, count: usize, min: [f32; 3], max: [f32; 3], volume: f64) {
        let (mesh, objects, warning) = parse(&read(name)).unwrap();
        assert_eq!(warning, None, "{name}");
        assert_eq!(objects, count, "{name}");
        let low = mesh.vertices.iter().copied().reduce(Vec3::min).unwrap();
        let high = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        for (value, expected) in [(low, min), (high, max)] {
            let error = (value - Vec3::from(expected)).abs().max_element();
            assert!(error < 0.05, "{name}: {value} instead of {expected:?}");
        }
        let total: f64 = mesh
            .triangles
            .iter()
            .map(|triangle| {
                let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].as_dvec3());
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        assert!(
            (total - volume).abs() < volume * 0.01,
            "{name}: volume {total} instead of {volume}"
        );
        // Every edge has a triangle on both sides.
        let mut edges = HashSet::new();
        for [a, b, c] in &mesh.triangles {
            for edge in [(*a, *b), (*b, *c), (*c, *a)] {
                assert!(edges.insert(edge), "{name}: repeated edge");
            }
        }
        assert!(edges.iter().all(|(a, b)| edges.contains(&(*b, *a))));
    }

    #[test]
    fn opens_solids_of_old_and_new_versions() {
        for name in ["example.3dm", "example_v3.3dm"] {
            let (low, high) = ([-38.59, -38.59, 0.0], [38.59, 38.59, 130.0]);
            check(name, 1, low, high, 82_911.0);
        }
    }

    #[test]
    fn places_blocks_and_skips_hidden_objects() {
        // In inches: a box of 1 x 2 x 3, a pipe with radii of 1 and 0.5 and a
        // height of 2, and a mirrored box of 2 x 1 x 1, alone and in a group.
        // Three more boxes are hidden, also by their layer or its parent.
        let volume = 6.0 + 1.5 * std::f64::consts::PI + 2.0 * 2.0;
        check(
            "example_blocks.3dm",
            4,
            [-101.6, -25.4, 0.0],
            [152.4, 279.4, 152.4],
            volume * 25.4f64.powi(3),
        );
    }

    #[test]
    fn rejects_other_and_old_files() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not a model").is_err());
        let old = b"3D Geometry File Format        1\x01\0\0\0\0\0\0\0";
        assert!(parse(old).unwrap_err().contains("Rhino 1"));
    }

    #[test]
    fn survives_damaged_files() {
        let bytes = read("example_blocks.3dm");
        for length in (0..bytes.len()).step_by(997) {
            let _ = parse(&bytes[..length]);
        }
        for position in (32..bytes.len()).step_by(499) {
            for value in [0, 127, 255] {
                let mut damaged = bytes.clone();
                damaged[position] = value;
                let _ = parse(&damaged);
            }
        }
    }
}
