//! Reads the tree of parts, and where their shapes are.

use super::reader::{Id, Reader, Version};
use super::FAMILY;
use glam::DMat4;
use std::collections::HashMap;

const PARTITION: u32 = 0x10dd_103e;
const INSTANCE: u32 = 0x10dd_102a;
const DETAILS: u32 = 0x10dd_102c;
const DETAILS_BY_RANGE: u32 = 0x10dd_104c;
const SWITCH: u32 = 0x10dd_10f3;
const TRANSFORM: u32 = 0x10dd_1083;
const TEXT: u32 = 0x10dd_106e;
const SEGMENT: Id = (
    0xe0b0_5be5,
    0xfbbd,
    0x11d1,
    [0xa3, 0xa7, 0x00, 0xaa, 0x00, 0xd1, 0x09, 0x54],
);
pub const END: Id = (0xffff_ffff, 0xffff, 0xffff, [0xff; 8]);
const GROUP_TYPE: u8 = 1;
const SHAPE_TYPE: u8 = 2;
const IGNORED_NODE: u32 = 1;
const IGNORED_ATTRIBUTE: u8 = 4;
const SHAPE_KEY: &str = "JT_LLPROP_SHAPEIMPL";
const UNITS_KEY: &str = "JT_PROP_MEASUREMENT_UNITS";

#[derive(Debug, PartialEq, Eq)]
pub enum Kind {
    Group,
    /// Has the same model with fewer and fewer details.
    Details,
    Shape,
}

#[derive(Debug)]
pub struct Node {
    pub kind: Kind,
    pub children: Vec<u32>,
    attributes: Vec<u32>,
    /// Another JT file with the content of the node.
    pub file: Option<String>,
    ignored: bool,
}

enum Value {
    Text(String),
    Segment(Id),
}

#[derive(Default)]
pub struct Scene {
    pub root: Option<u32>,
    nodes: HashMap<u32, Node>,
    transforms: HashMap<u32, DMat4>,
    /// The segments with the shapes of the nodes.
    shapes: HashMap<u32, Id>,
    units: HashMap<u32, f64>,
    /// The units that are used if a node does not have any.
    pub unit: Option<f64>,
}

impl Scene {
    pub fn read(mut reader: Reader<'_>) -> Result<Self, String> {
        let mut scene = Self::default();
        while let Some((id, kind, object, mut data)) = reader.element()? {
            if id.0 == TRANSFORM && id.1 == FAMILY {
                let (object, transform) = read_transform(&mut data, object)?;
                scene.transforms.insert(object, transform);
            } else if kind <= SHAPE_TYPE {
                let (object, node) = read_node(&mut data, id, kind, object)?;
                scene.root.get_or_insert(object);
                scene.nodes.insert(object, node);
            }
        }
        let mut values = HashMap::new();
        while let Some((id, _, object, mut data)) = reader.element()? {
            if id == SEGMENT || (id.0 == TEXT && id.1 == FAMILY) {
                let (object, value) = read_value(&mut data, id, object)?;
                values.insert(object, value);
            }
        }
        scene.read_properties(&mut reader, &values)?;
        Ok(scene)
    }

    fn read_properties(
        &mut self,
        reader: &mut Reader<'_>,
        values: &HashMap<u32, Value>,
    ) -> Result<(), String> {
        reader.u16()?;
        for _ in 0..reader.count(8)? {
            let object = reader.u32()?;
            loop {
                let key = reader.u32()?;
                if key == 0 {
                    break;
                }
                let value = values.get(&reader.u32()?);
                let Some(Value::Text(key)) = values.get(&key) else {
                    continue;
                };
                match value {
                    Some(Value::Segment(segment)) if key.starts_with(SHAPE_KEY) => {
                        self.shapes.insert(object, *segment);
                    }
                    Some(Value::Text(unit)) if key.starts_with(UNITS_KEY) => {
                        if let Some(unit) = millimetres(unit) {
                            self.units.insert(object, unit);
                            self.unit.get_or_insert(unit);
                        }
                    }
                    _ => {}
                }
            }
        }
        Ok(())
    }

    /// Returns a node unless it is hidden.
    pub fn node(&self, object: u32) -> Option<&Node> {
        self.nodes.get(&object).filter(|node| !node.ignored)
    }

    pub fn transform(&self, node: &Node) -> DMat4 {
        let transforms = node
            .attributes
            .iter()
            .filter_map(|id| self.transforms.get(id));
        transforms.fold(DMat4::IDENTITY, |all, transform| all * *transform)
    }

    pub fn shape(&self, object: u32) -> Option<Id> {
        self.shapes.get(&object).copied()
    }

    pub fn unit(&self, object: u32) -> Option<f64> {
        self.units.get(&object).copied()
    }
}

fn millimetres(unit: &str) -> Option<f64> {
    Some(match unit.trim().to_ascii_lowercase().as_str() {
        "micrometers" => 1.0e-3,
        "millimeters" => 1.0,
        "centimeters" => 10.0,
        "decimeters" => 100.0,
        "meters" => 1.0e3,
        "kilometers" => 1.0e6,
        "mils" => 0.0254,
        "inches" => 25.4,
        "feet" => 304.8,
        "yards" => 914.4,
        "miles" => 1_609_344.0,
        _ => return None,
    })
}

fn read_ids(reader: &mut Reader<'_>) -> Result<Vec<u32>, String> {
    let count = reader.count(4)?;
    reader.words(count)
}

fn read_node(
    reader: &mut Reader<'_>,
    id: Id,
    kind: u8,
    mut object: u32,
) -> Result<(u32, Node), String> {
    reader.skip_layout()?;
    if reader.version == Version::V8 {
        object = reader.u32()?;
    }
    let ignored = reader.u32()? & IGNORED_NODE != 0;
    let mut node = Node {
        kind: Kind::Group,
        attributes: read_ids(reader)?,
        children: Vec::new(),
        file: None,
        ignored,
    };
    let known = if id.1 == FAMILY { id.0 } else { 0 };
    if kind == SHAPE_TYPE {
        node.kind = Kind::Shape;
    } else if known == INSTANCE {
        reader.skip_layout()?;
        node.children.push(reader.u32()?);
    } else if kind == GROUP_TYPE {
        reader.skip_layout()?;
        node.children = read_ids(reader)?;
        match known {
            DETAILS | DETAILS_BY_RANGE => node.kind = Kind::Details,
            PARTITION => {
                if reader.version == Version::V10 {
                    reader.skip_layout()?;
                }
                reader.u32()?;
                node.file = reader.text().ok().filter(|file| !file.is_empty());
            }
            SWITCH => {
                match reader.version {
                    Version::V8 => reader.take(2).map(drop)?,
                    _ => reader.skip_layout()?,
                }
                let selected = reader.u32()? as usize;
                node.children = node.children.get(selected).copied().into_iter().collect();
            }
            _ => {}
        }
    }
    Ok((object, node))
}

fn read_transform(reader: &mut Reader<'_>, mut object: u32) -> Result<(u32, DMat4), String> {
    reader.skip_layout()?;
    if reader.version == Version::V8 {
        object = reader.u32()?;
    }
    let ignored = reader.u8()? & IGNORED_ATTRIBUTE != 0;
    reader.u32()?;
    if reader.version == Version::V10 {
        reader.u32()?;
    }
    reader.skip_layout()?;
    let stored = reader.u16()?;
    // The rows are for points on the left side, so they are the columns here.
    // Some files of version 9 already have the larger numbers.
    let long = reader.rest().len() >= 8 * stored.count_ones() as usize;
    let mut values = DMat4::IDENTITY.to_cols_array();
    for (index, value) in values.iter_mut().enumerate() {
        if stored & (0x8000 >> index) != 0 {
            *value = if long {
                reader.f64()?
            } else {
                reader.f32()?.into()
            };
        }
    }
    let transform = DMat4::from_cols_array(&values);
    if ignored || !transform.is_finite() {
        return Ok((object, DMat4::IDENTITY));
    }
    Ok((object, transform))
}

fn read_value(reader: &mut Reader<'_>, id: Id, mut object: u32) -> Result<(u32, Value), String> {
    reader.skip_layout()?;
    if reader.version == Version::V8 {
        object = reader.u32()?;
    }
    reader.u32()?;
    reader.skip_layout()?;
    let value = if id == SEGMENT {
        Value::Segment(reader.id()?)
    } else {
        Value::Text(reader.text()?)
    };
    Ok((object, value))
}
