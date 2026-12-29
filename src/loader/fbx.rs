//! Binary FBX parser.
//!
//! Supports binary FBX 7.x files (including 64-bit node offsets in 7500+):
//! mesh geometry (`Vertices` / `PolygonVertexIndex`), polygon triangulation,
//! node hierarchy transforms (local and geometric transforms), object
//! connections, and `UnitScaleFactor` conversion to millimetres.

use crate::mesh::{MeshWelder, RawMesh};
use flate2::read::ZlibDecoder;
use glam::{Affine3A, EulerRot, Quat, Vec3};
use std::collections::{HashMap, HashSet};
use std::io::Read;

const FBX_MAGIC: &[u8] = b"Kaydara FBX Binary  \x00\x1a\x00";
const MAX_NESTING_DEPTH: usize = 256;
const MAX_ARRAY_BYTES: usize = 1 << 30;

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    version: u32,
}

impl<'a> Reader<'a> {
    fn read_exact(&mut self, len: usize) -> Result<&'a [u8], String> {
        let end = self
            .pos
            .checked_add(len)
            .ok_or_else(|| "The FBX file is truncated.".to_owned())?;
        if end > self.data.len() {
            return Err("Unexpected end of FBX file.".to_owned());
        }
        let slice = &self.data[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn skip(&mut self, len: usize) -> Result<(), String> {
        self.read_exact(len).map(|_| ())
    }

    fn read_array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        self.read_exact(N)?
            .try_into()
            .map_err(|_| "Unexpected end of FBX file.".to_owned())
    }

    fn read_u8(&mut self) -> Result<u8, String> {
        Ok(self.read_exact(1)?[0])
    }

    fn read_u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.read_array::<4>()?))
    }

    fn read_u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.read_array::<8>()?))
    }

    fn read_i16(&mut self) -> Result<i16, String> {
        Ok(i16::from_le_bytes(self.read_array::<2>()?))
    }

    fn read_i32(&mut self) -> Result<i32, String> {
        Ok(i32::from_le_bytes(self.read_array::<4>()?))
    }

    fn read_i64(&mut self) -> Result<i64, String> {
        Ok(i64::from_le_bytes(self.read_array::<8>()?))
    }

    fn read_f32(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.read_array::<4>()?))
    }

    fn read_f64(&mut self) -> Result<f64, String> {
        Ok(f64::from_le_bytes(self.read_array::<8>()?))
    }
}

#[derive(Debug)]
enum Property {
    Int(i64),
    Float(f64),
    String(String),
    IntArray(Vec<i64>),
    FloatArray(Vec<f64>),
    Ignored,
}

impl Property {
    fn as_u64(&self) -> Option<u64> {
        match self {
            Self::Int(value) if *value >= 0 => u64::try_from(*value).ok(),
            Self::String(value) => value.parse::<u64>().ok(),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Float(value) => Some(*value),
            Self::Int(value) => Some(*value as f64),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(value) => Some(value),
            _ => None,
        }
    }

    fn as_i64_array(&self) -> Option<&[i64]> {
        match self {
            Self::IntArray(values) => Some(values),
            _ => None,
        }
    }

    fn as_f64_array(&self) -> Option<&[f64]> {
        match self {
            Self::FloatArray(values) => Some(values),
            _ => None,
        }
    }
}

#[derive(Debug)]
struct Node {
    name: String,
    properties: Vec<Property>,
    children: Vec<Node>,
}

impl Node {
    fn child(&self, name: &str) -> Option<&Node> {
        self.children.iter().find(|node| node.name == name)
    }

    fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Node> + 'a {
        self.children.iter().filter(move |node| node.name == name)
    }

    fn id(&self) -> Option<u64> {
        self.properties.first()?.as_u64()
    }
}

struct GeometryData {
    id: u64,
    vertices: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
}

struct ModelData {
    local: Affine3A,
    geometric: Affine3A,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The FBX file is empty.".to_owned());
    }
    if !bytes.starts_with(FBX_MAGIC) {
        let prefix_len = bytes.len().min(512);
        let prefix = String::from_utf8_lossy(&bytes[..prefix_len]);
        if prefix.contains("FBXHeaderExtension") || prefix.trim_start().starts_with(';') {
            return Err(
                "ASCII FBX files are not supported; save or export the file as binary FBX."
                    .to_owned(),
            );
        }
        return Err("Not a valid binary FBX file.".to_owned());
    }
    if bytes.len() < 27 {
        return Err("The FBX file is truncated.".to_owned());
    }

    let version = u32::from_le_bytes(
        bytes[23..27]
            .try_into()
            .map_err(|_| "The FBX file is truncated.".to_owned())?,
    );
    let mut reader = Reader {
        data: bytes,
        pos: 27,
        version,
    };
    let mut root_nodes = Vec::new();
    while let Some(node) = parse_node(&mut reader, 0)? {
        root_nodes.push(node);
    }

    let unit_scale = global_unit_scale(&root_nodes);

    let mut geometries = Vec::new();
    let mut models = HashMap::new();
    for root in &root_nodes {
        if root.name != "Objects" {
            continue;
        }
        for node in root.children_named("Geometry") {
            if let Some(geometry) = parse_geometry(node)? {
                geometries.push(geometry);
            }
        }
        for node in root.children_named("Model") {
            if let Some(id) = node.id() {
                models.insert(id, parse_model(node));
            }
        }
    }
    if geometries.is_empty() {
        return Err("The FBX file does not contain any mesh geometry.".to_owned());
    }

    let geometry_ids: HashMap<u64, usize> = geometries
        .iter()
        .enumerate()
        .map(|(index, geometry)| (geometry.id, index))
        .collect();
    let mut model_parents = HashMap::new();
    let mut geometry_links = Vec::new();
    let mut seen_links = HashSet::new();

    for root in &root_nodes {
        if root.name != "Connections" {
            continue;
        }
        for connection in root.children_named("C") {
            if connection.properties.len() < 3 || connection.properties[0].as_str() != Some("OO") {
                continue;
            }
            let Some(child) = connection.properties[1].as_u64() else {
                continue;
            };
            let Some(parent) = connection.properties[2].as_u64() else {
                continue;
            };
            if models.contains_key(&child) && models.contains_key(&parent) {
                model_parents.insert(child, parent);
            }
            if geometry_ids.contains_key(&child) && seen_links.insert((child, parent)) {
                geometry_links.push((child, parent));
            }
        }
    }

    let mut welder = MeshWelder::new();
    let mut world_cache = HashMap::new();
    let mut visiting = HashSet::new();
    let mut emitted = vec![0usize; geometries.len()];

    for (geometry_id, model_id) in geometry_links {
        let Some(&geometry_index) = geometry_ids.get(&geometry_id) else {
            continue;
        };
        let transform = if let Some(model) = models.get(&model_id) {
            let world = world_transform(
                model_id,
                &models,
                &model_parents,
                &mut world_cache,
                &mut visiting,
            );
            world * model.geometric
        } else {
            Affine3A::IDENTITY
        };
        emit_geometry(
            &geometries[geometry_index],
            transform,
            unit_scale,
            &mut welder,
        )?;
        emitted[geometry_index] += 1;
    }
    for (index, geometry) in geometries.iter().enumerate() {
        if emitted[index] == 0 {
            emit_geometry(geometry, Affine3A::IDENTITY, unit_scale, &mut welder)?;
        }
    }

    let mesh = welder.finish();
    if mesh.triangles.is_empty() {
        return Err("The FBX file does not contain any renderable mesh geometry.".to_owned());
    }
    Ok(mesh)
}

fn parse_node(reader: &mut Reader, depth: usize) -> Result<Option<Node>, String> {
    if depth > MAX_NESTING_DEPTH {
        return Err("FBX node nesting is too deep.".to_owned());
    }

    let (end_offset, num_properties, property_list_len) = if reader.version >= 7500 {
        (reader.read_u64()?, reader.read_u64()?, reader.read_u64()?)
    } else {
        (
            u64::from(reader.read_u32()?),
            u64::from(reader.read_u32()?),
            u64::from(reader.read_u32()?),
        )
    };
    let name_len = reader.read_u8()? as usize;

    if end_offset == 0 {
        return Ok(None);
    }

    let end = usize::try_from(end_offset).map_err(|_| "Invalid FBX node end offset.".to_owned())?;
    if end > reader.data.len() || end <= reader.pos {
        return Err("Invalid FBX node end offset.".to_owned());
    }

    let name_bytes = reader.read_exact(name_len)?;
    let name = String::from_utf8_lossy(name_bytes).into_owned();
    let prop_count =
        usize::try_from(num_properties).map_err(|_| "Invalid FBX property count.".to_owned())?;
    let props_len = usize::try_from(property_list_len)
        .map_err(|_| "Invalid FBX property list length.".to_owned())?;
    if prop_count > props_len {
        return Err("Invalid FBX property count.".to_owned());
    }
    let props_end = reader
        .pos
        .checked_add(props_len)
        .filter(|&value| value <= end)
        .ok_or_else(|| "Invalid FBX property list length.".to_owned())?;
    let mut properties = Vec::with_capacity(prop_count);
    for _ in 0..prop_count {
        properties.push(read_property(reader)?);
    }
    if reader.pos != props_end {
        return Err("Invalid FBX property list length.".to_owned());
    }

    let mut children = Vec::new();
    while reader.pos < end {
        match parse_node(reader, depth + 1)? {
            Some(child) => children.push(child),
            None => break,
        }
    }
    if reader.pos != end {
        return Err("Invalid FBX node layout.".to_owned());
    }
    Ok(Some(Node {
        name,
        properties,
        children,
    }))
}

fn read_property(reader: &mut Reader) -> Result<Property, String> {
    let tag = reader.read_u8()?;
    match tag {
        b'Y' => Ok(Property::Int(reader.read_i16()? as i64)),
        b'C' => {
            reader.skip(1)?;
            Ok(Property::Ignored)
        }
        b'I' => Ok(Property::Int(reader.read_i32()? as i64)),
        b'F' => Ok(Property::Float(reader.read_f32()? as f64)),
        b'D' => Ok(Property::Float(reader.read_f64()?)),
        b'L' => Ok(Property::Int(reader.read_i64()?)),
        b'S' => {
            let len = reader.read_u32()? as usize;
            let bytes = reader.read_exact(len)?;
            Ok(Property::String(
                String::from_utf8_lossy(bytes).into_owned(),
            ))
        }
        b'R' => {
            let len = reader.read_u32()? as usize;
            reader.skip(len)?;
            Ok(Property::Ignored)
        }
        b'f' => read_float_array(reader, 4),
        b'd' => read_float_array(reader, 8),
        b'i' => read_int_array(reader, 4),
        b'l' => read_int_array(reader, 8),
        b'b' => {
            read_array_bytes(reader, 1)?;
            Ok(Property::Ignored)
        }
        other => Err(format!(
            "Unsupported FBX property type '{}'.",
            other as char
        )),
    }
}

fn read_array_bytes(reader: &mut Reader, element_size: usize) -> Result<Vec<u8>, String> {
    let count = u64::from(reader.read_u32()?);
    let encoding = reader.read_u32()?;
    let stored_len = reader.read_u32()? as usize;
    let expected = count
        .checked_mul(element_size as u64)
        .filter(|&value| value <= MAX_ARRAY_BYTES as u64)
        .ok_or_else(|| "FBX array is too large.".to_owned())?;
    let expected = expected as usize;
    let stored = reader.read_exact(stored_len)?;
    match encoding {
        0 => {
            if stored_len != expected {
                return Err("Invalid FBX array length.".to_owned());
            }
            Ok(stored.to_vec())
        }
        1 => {
            let decoder = ZlibDecoder::new(stored);
            let mut data = Vec::new();
            decoder
                .take(expected as u64 + 1)
                .read_to_end(&mut data)
                .map_err(|error| format!("Invalid compressed FBX array: {error}"))?;
            if data.len() != expected {
                return Err("Invalid compressed FBX array length.".to_owned());
            }
            Ok(data)
        }
        other => Err(format!("Unsupported FBX array compression type {other}.")),
    }
}

fn read_float_array(reader: &mut Reader, element_size: usize) -> Result<Property, String> {
    let bytes = read_array_bytes(reader, element_size)?;
    let mut values = Vec::with_capacity(bytes.len() / element_size);
    if element_size == 4 {
        for chunk in bytes.as_chunks::<4>().0 {
            values.push(f32::from_le_bytes(*chunk) as f64);
        }
    } else {
        for chunk in bytes.as_chunks::<8>().0 {
            values.push(f64::from_le_bytes(*chunk));
        }
    }
    Ok(Property::FloatArray(values))
}

fn read_int_array(reader: &mut Reader, element_size: usize) -> Result<Property, String> {
    let bytes = read_array_bytes(reader, element_size)?;
    let mut values = Vec::with_capacity(bytes.len() / element_size);
    if element_size == 4 {
        for chunk in bytes.as_chunks::<4>().0 {
            values.push(i32::from_le_bytes(*chunk) as i64);
        }
    } else {
        for chunk in bytes.as_chunks::<8>().0 {
            values.push(i64::from_le_bytes(*chunk));
        }
    }
    Ok(Property::IntArray(values))
}

fn global_unit_scale(root_nodes: &[Node]) -> f32 {
    let mut factor = 1.0f64;
    for node in root_nodes
        .iter()
        .filter(|node| node.name == "GlobalSettings")
    {
        let Some(properties) = node.child("Properties70") else {
            continue;
        };
        for property in properties.children_named("P") {
            if property.properties.first().and_then(Property::as_str) != Some("UnitScaleFactor") {
                continue;
            }
            if let Some(value) = property
                .properties
                .iter()
                .skip(4)
                .find_map(Property::as_f64)
            {
                if value.is_finite() && value > 0.0 {
                    factor = value;
                }
            }
        }
    }
    (factor * 10.0) as f32
}

fn parse_geometry(node: &Node) -> Result<Option<GeometryData>, String> {
    let Some(id) = node.id() else {
        return Ok(None);
    };
    let Some(vertices_node) = node.child("Vertices") else {
        return Ok(None);
    };
    let Some(vertices_property) = vertices_node.properties.first() else {
        return Ok(None);
    };
    let Some(raw_vertices) = vertices_property.as_f64_array() else {
        return Ok(None);
    };
    let Some(indices_node) = node.child("PolygonVertexIndex") else {
        return Ok(None);
    };
    let Some(indices_property) = indices_node.properties.first() else {
        return Ok(None);
    };
    let Some(raw_indices) = indices_property.as_i64_array() else {
        return Ok(None);
    };

    if raw_vertices.len() % 3 != 0 {
        return Err(format!(
            "Invalid FBX geometry {id}: vertex coordinate count is not a multiple of 3."
        ));
    }
    if raw_vertices.len() / 3 > u32::MAX as usize {
        return Err(format!("Invalid FBX geometry {id}: too many vertices."));
    }
    let vertices: Vec<Vec3> = raw_vertices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|chunk| Vec3::new(chunk[0] as f32, chunk[1] as f32, chunk[2] as f32))
        .collect();

    let mut triangles = Vec::new();
    let mut polygon = Vec::new();
    for &raw_index in raw_indices {
        let (index, is_last) = if raw_index < 0 {
            ((!raw_index) as u64, true)
        } else {
            (raw_index as u64, false)
        };
        if index >= vertices.len() as u64 {
            return Err(format!(
                "Invalid FBX geometry {id}: polygon references vertex {index} (geometry has {} vertices).",
                vertices.len()
            ));
        }
        polygon.push(index as u32);
        if is_last {
            if polygon.len() < 3 {
                return Err(format!(
                    "Invalid FBX geometry {id}: polygon has fewer than 3 vertices."
                ));
            }
            for pair in 1..polygon.len() - 1 {
                triangles.push([polygon[0], polygon[pair], polygon[pair + 1]]);
            }
            polygon.clear();
        }
    }
    if !polygon.is_empty() {
        return Err(format!(
            "Invalid FBX geometry {id}: polygon index list is not terminated."
        ));
    }
    if triangles.is_empty() {
        return Ok(None);
    }
    Ok(Some(GeometryData {
        id,
        vertices,
        triangles,
    }))
}

fn parse_model(node: &Node) -> ModelData {
    let mut properties: HashMap<String, Vec<f64>> = HashMap::new();
    if let Some(properties70) = node.child("Properties70") {
        for property in properties70.children_named("P") {
            let Some(name) = property.properties.first().and_then(Property::as_str) else {
                continue;
            };
            let values = property
                .properties
                .iter()
                .skip(4)
                .filter_map(Property::as_f64)
                .collect();
            properties.insert(name.to_owned(), values);
        }
    }

    let rotation_order = properties
        .get("RotationOrder")
        .and_then(|values| values.first())
        .map(|&value| value.round() as i32)
        .unwrap_or(0);
    let translation = vec3_property(&properties, "Lcl Translation", Vec3::ZERO);
    let rotation = euler_rotation(
        vec3_property(&properties, "Lcl Rotation", Vec3::ZERO),
        rotation_order,
    );
    let scaling = vec3_property(&properties, "Lcl Scaling", Vec3::ONE);
    let rotation_offset = vec3_property(&properties, "RotationOffset", Vec3::ZERO);
    let rotation_pivot = vec3_property(&properties, "RotationPivot", Vec3::ZERO);
    let pre_rotation = euler_rotation(
        vec3_property(&properties, "PreRotation", Vec3::ZERO),
        rotation_order,
    );
    let post_rotation = euler_rotation(
        vec3_property(&properties, "PostRotation", Vec3::ZERO),
        rotation_order,
    );
    let scaling_offset = vec3_property(&properties, "ScalingOffset", Vec3::ZERO);
    let scaling_pivot = vec3_property(&properties, "ScalingPivot", Vec3::ZERO);

    let mut local = Affine3A::from_translation(translation);
    local *= Affine3A::from_translation(rotation_offset);
    local *= Affine3A::from_translation(rotation_pivot);
    local *= Affine3A::from_quat(pre_rotation);
    local *= Affine3A::from_quat(rotation);
    local *= Affine3A::from_quat(post_rotation);
    local *= Affine3A::from_translation(-rotation_pivot);
    local *= Affine3A::from_translation(scaling_offset);
    local *= Affine3A::from_translation(scaling_pivot);
    local *= Affine3A::from_scale(scaling);
    local *= Affine3A::from_translation(-scaling_pivot);

    let geometric_translation = vec3_property(&properties, "GeometricTranslation", Vec3::ZERO);
    let geometric_rotation = euler_rotation(
        vec3_property(&properties, "GeometricRotation", Vec3::ZERO),
        rotation_order,
    );
    let geometric_scaling = vec3_property(&properties, "GeometricScaling", Vec3::ONE);
    let geometric = Affine3A::from_translation(geometric_translation)
        * Affine3A::from_quat(geometric_rotation)
        * Affine3A::from_scale(geometric_scaling);

    ModelData { local, geometric }
}

fn vec3_property(properties: &HashMap<String, Vec<f64>>, name: &str, default: Vec3) -> Vec3 {
    properties
        .get(name)
        .filter(|values| values.len() >= 3)
        .map(|values| Vec3::new(values[0] as f32, values[1] as f32, values[2] as f32))
        .unwrap_or(default)
}

fn euler_rotation(degrees: Vec3, rotation_order: i32) -> Quat {
    let order = match rotation_order {
        1 => EulerRot::XZY,
        2 => EulerRot::YZX,
        3 => EulerRot::YXZ,
        4 => EulerRot::ZXY,
        5 => EulerRot::ZYX,
        _ => EulerRot::XYZ,
    };
    Quat::from_euler(
        order,
        degrees.x.to_radians(),
        degrees.y.to_radians(),
        degrees.z.to_radians(),
    )
}

fn world_transform(
    model_id: u64,
    models: &HashMap<u64, ModelData>,
    parents: &HashMap<u64, u64>,
    cache: &mut HashMap<u64, Affine3A>,
    visiting: &mut HashSet<u64>,
) -> Affine3A {
    if let Some(&transform) = cache.get(&model_id) {
        return transform;
    }
    let Some(model) = models.get(&model_id) else {
        return Affine3A::IDENTITY;
    };
    if !visiting.insert(model_id) {
        return Affine3A::IDENTITY;
    }
    let parent_transform = parents
        .get(&model_id)
        .copied()
        .filter(|parent_id| models.contains_key(parent_id))
        .map(|parent_id| world_transform(parent_id, models, parents, cache, visiting))
        .unwrap_or(Affine3A::IDENTITY);
    visiting.remove(&model_id);
    let transform = parent_transform * model.local;
    cache.insert(model_id, transform);
    transform
}

fn emit_geometry(
    geometry: &GeometryData,
    transform: Affine3A,
    unit_scale: f32,
    welder: &mut MeshWelder,
) -> Result<(), String> {
    for triangle in &geometry.triangles {
        let mut points = [Vec3::ZERO; 3];
        for (slot, &index) in triangle.iter().enumerate() {
            let local = geometry.vertices[index as usize];
            let point = transform.transform_point3(local) * unit_scale;
            if !point.is_finite() {
                return Err(format!(
                    "FBX geometry {} contains non-finite vertex coordinates.",
                    geometry.id
                ));
            }
            points[slot] = point;
        }
        welder.add_triangle(points)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use flate2::write::ZlibEncoder;
    use flate2::Compression;
    use std::io::Write;

    fn prop_string(value: &str) -> Vec<u8> {
        let mut bytes = vec![b'S'];
        bytes.extend_from_slice(&(value.len() as u32).to_le_bytes());
        bytes.extend_from_slice(value.as_bytes());
        bytes
    }

    fn prop_i64(value: i64) -> Vec<u8> {
        let mut bytes = vec![b'L'];
        bytes.extend_from_slice(&value.to_le_bytes());
        bytes
    }

    fn prop_f64(value: f64) -> Vec<u8> {
        let mut bytes = vec![b'D'];
        bytes.extend_from_slice(&value.to_le_bytes());
        bytes
    }

    fn prop_f64_array(values: &[f64], compress: bool) -> Vec<u8> {
        let mut raw = Vec::new();
        for value in values {
            raw.extend_from_slice(&value.to_le_bytes());
        }
        let mut bytes = vec![b'd'];
        bytes.extend_from_slice(&(values.len() as u32).to_le_bytes());
        if compress {
            let mut encoder = ZlibEncoder::new(Vec::new(), Compression::default());
            encoder.write_all(&raw).unwrap();
            let compressed = encoder.finish().unwrap();
            bytes.extend_from_slice(&1u32.to_le_bytes());
            bytes.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
            bytes.extend_from_slice(&compressed);
        } else {
            bytes.extend_from_slice(&0u32.to_le_bytes());
            bytes.extend_from_slice(&(raw.len() as u32).to_le_bytes());
            bytes.extend_from_slice(&raw);
        }
        bytes
    }

    fn prop_i32_array(values: &[i32]) -> Vec<u8> {
        let mut raw = Vec::new();
        for value in values {
            raw.extend_from_slice(&value.to_le_bytes());
        }
        let mut bytes = vec![b'i'];
        bytes.extend_from_slice(&(values.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&0u32.to_le_bytes());
        bytes.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&raw);
        bytes
    }

    struct Spec {
        name: &'static str,
        properties: Vec<u8>,
        property_count: u32,
        children: Vec<Spec>,
    }

    impl Spec {
        fn new(name: &'static str, properties: Vec<Vec<u8>>) -> Self {
            let mut joined = Vec::new();
            for property in &properties {
                joined.extend_from_slice(property);
            }
            Self {
                name,
                properties: joined,
                property_count: properties.len() as u32,
                children: Vec::new(),
            }
        }

        fn with_children(mut self, children: Vec<Spec>) -> Self {
            self.children = children;
            self
        }
    }

    fn encode_spec(spec: &Spec, start: usize, version: u32) -> Vec<u8> {
        let header_len = if version >= 7500 {
            24 + 1 + spec.name.len() + spec.properties.len()
        } else {
            12 + 1 + spec.name.len() + spec.properties.len()
        };
        let mut child_bytes = Vec::new();
        let mut offset = start + header_len;
        for child in &spec.children {
            let encoded = encode_spec(child, offset, version);
            offset += encoded.len();
            child_bytes.extend_from_slice(&encoded);
        }
        if !spec.children.is_empty() {
            let null_len = if version >= 7500 { 25 } else { 13 };
            child_bytes.extend(std::iter::repeat_n(0u8, null_len));
        }
        let end = start + header_len + child_bytes.len();
        let mut out = Vec::new();
        if version >= 7500 {
            out.extend_from_slice(&(end as u64).to_le_bytes());
            out.extend_from_slice(&(spec.property_count as u64).to_le_bytes());
            out.extend_from_slice(&(spec.properties.len() as u64).to_le_bytes());
        } else {
            out.extend_from_slice(&(end as u32).to_le_bytes());
            out.extend_from_slice(&spec.property_count.to_le_bytes());
            out.extend_from_slice(&(spec.properties.len() as u32).to_le_bytes());
        }
        out.push(spec.name.len() as u8);
        out.extend_from_slice(spec.name.as_bytes());
        out.extend_from_slice(&spec.properties);
        out.extend_from_slice(&child_bytes);
        out
    }

    fn build_fbx(version: u32, roots: &[Spec]) -> Vec<u8> {
        let mut out = FBX_MAGIC.to_vec();
        out.extend_from_slice(&version.to_le_bytes());
        for root in roots {
            let encoded = encode_spec(root, out.len(), version);
            out.extend_from_slice(&encoded);
        }
        let null_len = if version >= 7500 { 25 } else { 13 };
        out.extend(std::iter::repeat_n(0u8, null_len));
        out
    }

    fn property70(name: &str, values: Vec<Vec<u8>>) -> Spec {
        let mut properties = vec![
            prop_string(name),
            prop_string(""),
            prop_string(""),
            prop_string(""),
        ];
        properties.extend(values);
        Spec::new("P", properties)
    }

    fn cube_nodes(version: u32, compress: bool) -> Vec<Spec> {
        let unit = Spec::new("GlobalSettings", Vec::new()).with_children(vec![Spec::new(
            "Properties70",
            Vec::new(),
        )
        .with_children(vec![property70("UnitScaleFactor", vec![prop_f64(1.0)])])]);
        let geometry = Spec::new("Geometry", vec![prop_i64(1)]).with_children(vec![
            Spec::new(
                "Vertices",
                vec![prop_f64_array(
                    &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0],
                    compress,
                )],
            ),
            Spec::new("PolygonVertexIndex", vec![prop_i32_array(&[0, 1, 2, -4])]),
        ]);
        let model = Spec::new("Model", vec![prop_i64(2)]).with_children(vec![Spec::new(
            "Properties70",
            Vec::new(),
        )
        .with_children(vec![property70(
            "Lcl Translation",
            vec![prop_f64(1.0), prop_f64(2.0), prop_f64(3.0)],
        )])]);
        let objects = Spec::new("Objects", Vec::new()).with_children(vec![geometry, model]);
        let connections = Spec::new("Connections", Vec::new()).with_children(vec![Spec::new(
            "C",
            vec![prop_string("OO"), prop_i64(1), prop_i64(2)],
        )]);
        let _ = version;
        vec![unit, objects, connections]
    }

    #[test]
    fn parses_example_fbx_file() {
        let bytes = std::fs::read("tests/fixtures/example.fbx").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 16);
        assert!(!mesh.vertices.is_empty());
    }

    #[test]
    fn triangulates_polygons_applies_transform_and_units() {
        let bytes = build_fbx(7400, &cube_nodes(7400, false));
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 2);
        assert_eq!(mesh.vertices.len(), 4);
        for vertex in &mesh.vertices {
            assert!(vertex.x >= 9.999 && vertex.x <= 20.001);
            assert!(vertex.y >= 19.999 && vertex.y <= 30.001);
            assert!((vertex.z - 30.0).abs() < 0.001);
        }
    }

    #[test]
    fn parses_compressed_arrays_and_64bit_nodes() {
        let bytes = build_fbx(7500, &cube_nodes(7500, true));
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 2);
        assert_eq!(mesh.vertices.len(), 4);
    }

    #[test]
    fn rejects_invalid_fbx_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"; FBX 7.4.0 project file\n").is_err());
        assert!(parse(b"not an fbx file").is_err());
        assert!(parse(FBX_MAGIC).is_err());
        let mut truncated = FBX_MAGIC.to_vec();
        truncated.extend_from_slice(&7400u32.to_le_bytes());
        assert!(parse(&truncated).is_err());
    }
}
