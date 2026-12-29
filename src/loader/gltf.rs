//! glTF (`.gltf`) and binary glTF (`.glb`) loader.
//!
//! GLB files contain a JSON glTF document followed by an optional binary
//! buffer chunk. JSON glTF files reference embedded data URIs or external
//! buffer files. This module parses the glTF scene graph, accessors, and mesh
//! primitives, applies node transforms, and tessellates triangle primitives
//! into a mesh.

use crate::mesh::{MeshWelder, RawMesh};
use glam::{Mat4, Quat, Vec3};
use std::collections::{HashMap, HashSet};
use std::path::Path;

const GLB_MAGIC: &[u8; 4] = b"glTF";
const CHUNK_JSON: u32 = 0x4E4F_534A;
const CHUNK_BIN: u32 = 0x004E_4942;

// ---------------------------------------------------------------------------
// Minimal JSON parser
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
enum Json {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<Json>),
    Object(HashMap<String, Json>),
}

impl Json {
    fn as_object(&self) -> Option<&HashMap<String, Json>> {
        match self {
            Self::Object(value) => Some(value),
            _ => None,
        }
    }

    fn as_array(&self) -> Option<&[Json]> {
        match self {
            Self::Array(value) => Some(value),
            _ => None,
        }
    }

    fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(value) => Some(value),
            _ => None,
        }
    }

    fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(value) if value.is_finite() => Some(*value),
            _ => None,
        }
    }

    fn as_usize(&self) -> Option<usize> {
        let value = self.as_f64()?;
        if value < 0.0 || value.fract() != 0.0 || value > usize::MAX as f64 {
            return None;
        }
        Some(value as usize)
    }

    fn get(&self, key: &str) -> Option<&Json> {
        self.as_object()?.get(key)
    }
}

struct JsonParser<'a> {
    bytes: &'a [u8],
    position: usize,
    depth: usize,
}

impl<'a> JsonParser<'a> {
    fn parse(bytes: &'a [u8]) -> Result<Json, String> {
        let mut parser = Self {
            bytes,
            position: 0,
            depth: 0,
        };
        parser.skip_whitespace();
        let value = parser.parse_value()?;
        parser.skip_whitespace();
        if parser.position != parser.bytes.len() {
            return Err(format!(
                "Invalid glTF JSON: unexpected trailing data at byte {}.",
                parser.position
            ));
        }
        Ok(value)
    }

    fn skip_whitespace(&mut self) {
        while let Some(&byte) = self.bytes.get(self.position) {
            if matches!(byte, b' ' | b'\t' | b'\r' | b'\n') {
                self.position += 1;
            } else {
                break;
            }
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.position).copied()
    }

    fn bump(&mut self) -> Result<u8, String> {
        let byte = self
            .bytes
            .get(self.position)
            .copied()
            .ok_or_else(|| "Invalid glTF JSON: unexpected end of input.".to_owned())?;
        self.position += 1;
        Ok(byte)
    }

    fn expect(&mut self, expected: u8) -> Result<(), String> {
        if self.bump()? != expected {
            return Err(format!(
                "Invalid glTF JSON: expected '{}' at byte {}.",
                expected as char, self.position
            ));
        }
        Ok(())
    }

    fn parse_value(&mut self) -> Result<Json, String> {
        self.skip_whitespace();
        let byte = self
            .peek()
            .ok_or_else(|| "Invalid glTF JSON: unexpected end of input.".to_owned())?;
        match byte {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => self.parse_string().map(Json::String),
            b't' => {
                self.parse_literal(b"true")?;
                Ok(Json::Bool(true))
            }
            b'f' => {
                self.parse_literal(b"false")?;
                Ok(Json::Bool(false))
            }
            b'n' => {
                self.parse_literal(b"null")?;
                Ok(Json::Null)
            }
            b'-' | b'0'..=b'9' => self.parse_number(),
            _ => Err(format!(
                "Invalid glTF JSON: unexpected character '{}' at byte {}.",
                byte as char, self.position
            )),
        }
    }

    fn parse_literal(&mut self, literal: &[u8]) -> Result<(), String> {
        if self.bytes.get(self.position..self.position + literal.len()) == Some(literal) {
            self.position += literal.len();
            Ok(())
        } else {
            Err(format!(
                "Invalid glTF JSON: invalid literal at byte {}.",
                self.position
            ))
        }
    }

    fn parse_number(&mut self) -> Result<Json, String> {
        let start = self.position;
        if self.peek() == Some(b'-') {
            self.position += 1;
        }
        let mut digits = 0usize;
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.position += 1;
            digits += 1;
        }
        if digits == 0 {
            return Err(format!(
                "Invalid glTF JSON: invalid number at byte {start}."
            ));
        }
        if self.peek() == Some(b'.') {
            self.position += 1;
            let mut fraction_digits = 0usize;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
                fraction_digits += 1;
            }
            if fraction_digits == 0 {
                return Err(format!(
                    "Invalid glTF JSON: invalid number fraction at byte {start}."
                ));
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.position += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.position += 1;
            }
            let mut exponent_digits = 0usize;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
                exponent_digits += 1;
            }
            if exponent_digits == 0 {
                return Err(format!(
                    "Invalid glTF JSON: invalid number exponent at byte {start}."
                ));
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.position])
            .map_err(|_| "Invalid glTF JSON number.".to_owned())?;
        let value = text
            .parse::<f64>()
            .map_err(|_| format!("Invalid glTF JSON number '{text}'."))?;
        if !value.is_finite() {
            return Err(format!("Invalid glTF JSON number '{text}'."));
        }
        Ok(Json::Number(value))
    }

    fn parse_hex4(&mut self) -> Result<u32, String> {
        let mut value = 0u32;
        for _ in 0..4 {
            let byte = self.bump()?;
            let digit = (byte as char)
                .to_digit(16)
                .ok_or_else(|| "Invalid glTF JSON unicode escape.".to_owned())?;
            value = (value << 4) | digit;
        }
        Ok(value)
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.expect(b'"')?;
        let mut output = String::new();
        let mut segment_start = self.position;
        loop {
            let byte = self.bump()?;
            match byte {
                b'"' => {
                    let segment =
                        std::str::from_utf8(&self.bytes[segment_start..self.position - 1])
                            .map_err(|_| "Invalid UTF-8 in glTF JSON string.".to_owned())?;
                    output.push_str(segment);
                    return Ok(output);
                }
                b'\\' => {
                    let segment =
                        std::str::from_utf8(&self.bytes[segment_start..self.position - 1])
                            .map_err(|_| "Invalid UTF-8 in glTF JSON string.".to_owned())?;
                    output.push_str(segment);
                    let escape = self.bump()?;
                    match escape {
                        b'"' => output.push('"'),
                        b'\\' => output.push('\\'),
                        b'/' => output.push('/'),
                        b'b' => output.push('\u{0008}'),
                        b'f' => output.push('\u{000C}'),
                        b'n' => output.push('\n'),
                        b'r' => output.push('\r'),
                        b't' => output.push('\t'),
                        b'u' => {
                            let first = self.parse_hex4()?;
                            let code = if (0xD800..=0xDBFF).contains(&first) {
                                if self.bump()? != b'\\' || self.bump()? != b'u' {
                                    return Err(
                                        "Invalid glTF JSON unicode surrogate pair.".to_owned()
                                    );
                                }
                                let second = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&second) {
                                    return Err(
                                        "Invalid glTF JSON unicode surrogate pair.".to_owned()
                                    );
                                }
                                0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)
                            } else {
                                first
                            };
                            let character = char::from_u32(code).ok_or_else(|| {
                                "Invalid glTF JSON unicode code point.".to_owned()
                            })?;
                            output.push(character);
                        }
                        _ => {
                            return Err(format!(
                                "Invalid glTF JSON escape sequence at byte {}.",
                                self.position
                            ));
                        }
                    }
                    segment_start = self.position;
                }
                _ if byte < 0x20 => {
                    return Err("Invalid control character in glTF JSON string.".to_owned());
                }
                _ => {}
            }
        }
    }

    fn parse_array(&mut self) -> Result<Json, String> {
        if self.depth >= 128 {
            return Err("Invalid glTF JSON: nesting is too deep.".to_owned());
        }
        self.depth += 1;
        self.expect(b'[')?;
        self.skip_whitespace();
        let mut values = Vec::new();
        if self.peek() == Some(b']') {
            self.position += 1;
            self.depth -= 1;
            return Ok(Json::Array(values));
        }
        loop {
            values.push(self.parse_value()?);
            self.skip_whitespace();
            match self.bump()? {
                b',' => {}
                b']' => break,
                _ => {
                    return Err(format!(
                        "Invalid glTF JSON: expected ',' or ']' at byte {}.",
                        self.position
                    ));
                }
            }
        }
        self.depth -= 1;
        Ok(Json::Array(values))
    }

    fn parse_object(&mut self) -> Result<Json, String> {
        if self.depth >= 128 {
            return Err("Invalid glTF JSON: nesting is too deep.".to_owned());
        }
        self.depth += 1;
        self.expect(b'{')?;
        self.skip_whitespace();
        let mut values = HashMap::new();
        if self.peek() == Some(b'}') {
            self.position += 1;
            self.depth -= 1;
            return Ok(Json::Object(values));
        }
        loop {
            self.skip_whitespace();
            let key = self.parse_string()?;
            self.skip_whitespace();
            self.expect(b':')?;
            let value = self.parse_value()?;
            values.insert(key, value);
            self.skip_whitespace();
            match self.bump()? {
                b',' => {}
                b'}' => break,
                _ => {
                    return Err(format!(
                        "Invalid glTF JSON: expected ',' or '}}' at byte {}.",
                        self.position
                    ));
                }
            }
        }
        self.depth -= 1;
        Ok(Json::Object(values))
    }
}

// ---------------------------------------------------------------------------
// glTF document structures
// ---------------------------------------------------------------------------

struct BufferView {
    buffer: usize,
    byte_offset: usize,
    byte_length: usize,
    byte_stride: Option<usize>,
}

#[derive(Clone)]
struct SparseAccessor {
    count: usize,
    indices_view: usize,
    indices_offset: usize,
    indices_component_type: u32,
    values_view: usize,
    values_offset: usize,
}

struct Accessor {
    buffer_view: Option<usize>,
    byte_offset: usize,
    component_type: u32,
    normalized: bool,
    count: usize,
    component_count: usize,
    sparse: Option<SparseAccessor>,
}

struct Primitive {
    position: usize,
    indices: Option<usize>,
    mode: u32,
}

struct Mesh {
    primitives: Vec<Primitive>,
}

struct Node {
    mesh: Option<usize>,
    children: Vec<usize>,
    transform: Mat4,
}

struct Scene {
    nodes: Vec<usize>,
}

struct Gltf {
    buffers: Vec<Vec<u8>>,
    buffer_views: Vec<BufferView>,
    accessors: Vec<Accessor>,
    meshes: Vec<Mesh>,
    nodes: Vec<Node>,
    scenes: Vec<Scene>,
    scene: Option<usize>,
}

fn required_object<'a>(value: &'a Json, label: &str) -> Result<&'a HashMap<String, Json>, String> {
    value
        .as_object()
        .ok_or_else(|| format!("Invalid glTF: {label} is not an object."))
}

fn required_array<'a>(value: &'a Json, label: &str) -> Result<&'a [Json], String> {
    value
        .as_array()
        .ok_or_else(|| format!("Invalid glTF: {label} is not an array."))
}

fn required_usize(value: &Json, label: &str) -> Result<usize, String> {
    value
        .as_usize()
        .ok_or_else(|| format!("Invalid glTF: {label} must be a non-negative integer."))
}

fn optional_usize(
    object: &HashMap<String, Json>,
    key: &str,
    label: &str,
) -> Result<Option<usize>, String> {
    match object.get(key) {
        Some(Json::Null) | None => Ok(None),
        Some(value) => required_usize(value, &format!("{label}.{key}")).map(Some),
    }
}

fn required_f64(value: &Json, label: &str) -> Result<f64, String> {
    value
        .as_f64()
        .ok_or_else(|| format!("Invalid glTF: {label} must be a finite number."))
}

fn number_array(value: &Json, label: &str, length: usize) -> Result<Vec<f64>, String> {
    let array = required_array(value, label)?;
    if array.len() != length {
        return Err(format!(
            "Invalid glTF: {label} has {} values, expected {length}.",
            array.len()
        ));
    }
    array
        .iter()
        .enumerate()
        .map(|(index, item)| required_f64(item, &format!("{label}[{index}]")))
        .collect()
}

fn usize_array(value: &Json, label: &str) -> Result<Vec<usize>, String> {
    let array = required_array(value, label)?;
    array
        .iter()
        .enumerate()
        .map(|(index, item)| required_usize(item, &format!("{label}[{index}]")))
        .collect()
}

fn decode_base64(input: &str) -> Result<Vec<u8>, String> {
    let table = |byte: u8| -> Option<u8> {
        match byte {
            b'A'..=b'Z' => Some(byte - b'A'),
            b'a'..=b'z' => Some(byte - b'a' + 26),
            b'0'..=b'9' => Some(byte - b'0' + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    };
    let mut output = Vec::with_capacity(input.len() * 3 / 4);
    let mut accumulator = 0u32;
    let mut bits = 0u32;
    for (index, byte) in input.bytes().enumerate() {
        if byte == b'=' {
            break;
        }
        if byte.is_ascii_whitespace() {
            continue;
        }
        let value = table(byte)
            .ok_or_else(|| format!("Invalid base64 data in glTF buffer URI at byte {index}."))?;
        accumulator = (accumulator << 6) | value as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            output.push((accumulator >> bits) as u8);
            accumulator &= (1 << bits) - 1;
        }
    }
    Ok(output)
}

fn decode_data_uri(uri: &str, label: &str) -> Result<Vec<u8>, String> {
    let Some(comma) = uri.find(',') else {
        return Err(format!("Invalid data URI in glTF {label}."));
    };
    let metadata = &uri[..comma];
    let payload = &uri[comma + 1..];
    if metadata.ends_with(";base64") {
        decode_base64(payload)
    } else {
        Ok(payload.as_bytes().to_vec())
    }
}

fn decode_uri_path(uri: &str) -> Result<String, String> {
    let bytes = uri.as_bytes();
    let mut decoded = Vec::with_capacity(bytes.len());
    let mut index = 0usize;
    while index < bytes.len() {
        if bytes[index] == b'%' {
            if index + 2 >= bytes.len() {
                return Err(format!(
                    "Invalid percent-encoding in glTF buffer URI '{uri}'."
                ));
            }
            let high = (bytes[index + 1] as char)
                .to_digit(16)
                .ok_or_else(|| format!("Invalid percent-encoding in glTF buffer URI '{uri}'."))?;
            let low = (bytes[index + 2] as char)
                .to_digit(16)
                .ok_or_else(|| format!("Invalid percent-encoding in glTF buffer URI '{uri}'."))?;
            decoded.push(((high << 4) | low) as u8);
            index += 3;
        } else {
            decoded.push(bytes[index]);
            index += 1;
        }
    }
    String::from_utf8(decoded).map_err(|_| format!("Invalid UTF-8 in glTF buffer URI '{uri}'."))
}

fn parse_buffers(
    json: &Json,
    bin_chunk: Option<&[u8]>,
    base_dir: Option<&Path>,
) -> Result<Vec<Vec<u8>>, String> {
    let Some(buffers_value) = json.get("buffers") else {
        return Ok(Vec::new());
    };
    let buffers = required_array(buffers_value, "buffers")?;
    let mut result = Vec::with_capacity(buffers.len());
    for (index, buffer) in buffers.iter().enumerate() {
        let object = required_object(buffer, &format!("buffers[{index}]"))?;
        let byte_length_value = object
            .get("byteLength")
            .ok_or_else(|| format!("Invalid glTF: buffers[{index}].byteLength is missing."))?;
        let byte_length =
            required_usize(byte_length_value, &format!("buffers[{index}].byteLength"))?;
        let bytes = if let Some(uri) = object.get("uri") {
            let uri = uri
                .as_str()
                .ok_or_else(|| format!("Invalid glTF: buffers[{index}].uri is not a string."))?;
            let decoded = if uri.starts_with("data:") {
                decode_data_uri(uri, &format!("buffers[{index}]"))?
            } else if uri.contains("://") {
                return Err(format!("Unsupported external glTF buffer URI '{uri}'."));
            } else {
                let relative = decode_uri_path(uri)?;
                let base = base_dir.ok_or_else(|| {
                    format!(
                        "External glTF buffer URI '{uri}' cannot be resolved without a file path."
                    )
                })?;
                std::fs::read(base.join(relative)).map_err(|error| {
                    format!("Failed to read external glTF buffer '{uri}': {error}")
                })?
            };
            if decoded.len() < byte_length {
                return Err(format!(
                    "Invalid glTF: buffer {index} data is {} bytes, expected at least {byte_length}.",
                    decoded.len()
                ));
            }
            decoded
        } else {
            let chunk = bin_chunk.ok_or_else(|| {
                format!("Invalid glTF: buffer {index} has no URI and no binary chunk is available.")
            })?;
            if chunk.len() < byte_length {
                return Err(format!(
                    "Invalid glTF: BIN chunk is {} bytes, expected at least {byte_length}.",
                    chunk.len()
                ));
            }
            chunk[..byte_length].to_vec()
        };
        result.push(bytes);
    }
    Ok(result)
}

fn parse_buffer_views(json: &Json) -> Result<Vec<BufferView>, String> {
    let Some(value) = json.get("bufferViews") else {
        return Ok(Vec::new());
    };
    let views = required_array(value, "bufferViews")?;
    let mut result = Vec::with_capacity(views.len());
    for (index, view) in views.iter().enumerate() {
        let object = required_object(view, &format!("bufferViews[{index}]"))?;
        let buffer = required_usize(
            object
                .get("buffer")
                .ok_or_else(|| format!("Invalid glTF: bufferViews[{index}].buffer is missing."))?,
            &format!("bufferViews[{index}].buffer"),
        )?;
        let byte_offset =
            optional_usize(object, "byteOffset", &format!("bufferViews[{index}]"))?.unwrap_or(0);
        let byte_length = required_usize(
            object.get("byteLength").ok_or_else(|| {
                format!("Invalid glTF: bufferViews[{index}].byteLength is missing.")
            })?,
            &format!("bufferViews[{index}].byteLength"),
        )?;
        let byte_stride = optional_usize(object, "byteStride", &format!("bufferViews[{index}]"))?;
        result.push(BufferView {
            buffer,
            byte_offset,
            byte_length,
            byte_stride,
        });
    }
    Ok(result)
}

fn component_count_for_type(kind: &str) -> Option<usize> {
    match kind {
        "SCALAR" => Some(1),
        "VEC2" => Some(2),
        "VEC3" => Some(3),
        "VEC4" => Some(4),
        "MAT2" => Some(4),
        "MAT3" => Some(9),
        "MAT4" => Some(16),
        _ => None,
    }
}

fn parse_sparse(value: &Json, label: &str) -> Result<Option<SparseAccessor>, String> {
    if matches!(value, Json::Null) {
        return Ok(None);
    }
    let object = required_object(value, label)?;
    let count = required_usize(
        object
            .get("count")
            .ok_or_else(|| format!("Invalid glTF: {label}.count is missing."))?,
        &format!("{label}.count"),
    )?;
    let indices = required_object(
        object
            .get("indices")
            .ok_or_else(|| format!("Invalid glTF: {label}.indices is missing."))?,
        &format!("{label}.indices"),
    )?;
    let indices_view = required_usize(
        indices
            .get("bufferView")
            .ok_or_else(|| format!("Invalid glTF: {label}.indices.bufferView is missing."))?,
        &format!("{label}.indices.bufferView"),
    )?;
    let indices_offset =
        optional_usize(indices, "byteOffset", &format!("{label}.indices"))?.unwrap_or(0);
    let indices_component_type = required_usize(
        indices
            .get("componentType")
            .ok_or_else(|| format!("Invalid glTF: {label}.indices.componentType is missing."))?,
        &format!("{label}.indices.componentType"),
    )? as u32;
    let values = required_object(
        object
            .get("values")
            .ok_or_else(|| format!("Invalid glTF: {label}.values is missing."))?,
        &format!("{label}.values"),
    )?;
    let values_view = required_usize(
        values
            .get("bufferView")
            .ok_or_else(|| format!("Invalid glTF: {label}.values.bufferView is missing."))?,
        &format!("{label}.values.bufferView"),
    )?;
    let values_offset =
        optional_usize(values, "byteOffset", &format!("{label}.values"))?.unwrap_or(0);
    Ok(Some(SparseAccessor {
        count,
        indices_view,
        indices_offset,
        indices_component_type,
        values_view,
        values_offset,
    }))
}

fn parse_accessors(json: &Json) -> Result<Vec<Accessor>, String> {
    let Some(value) = json.get("accessors") else {
        return Ok(Vec::new());
    };
    let accessors = required_array(value, "accessors")?;
    let mut result = Vec::with_capacity(accessors.len());
    for (index, accessor) in accessors.iter().enumerate() {
        let object = required_object(accessor, &format!("accessors[{index}]"))?;
        let component_type = required_usize(
            object.get("componentType").ok_or_else(|| {
                format!("Invalid glTF: accessors[{index}].componentType is missing.")
            })?,
            &format!("accessors[{index}].componentType"),
        )?;
        let component_type = u32::try_from(component_type)
            .map_err(|_| format!("Invalid glTF: accessors[{index}].componentType is too large."))?;
        let count = required_usize(
            object
                .get("count")
                .ok_or_else(|| format!("Invalid glTF: accessors[{index}].count is missing."))?,
            &format!("accessors[{index}].count"),
        )?;
        let kind = object
            .get("type")
            .and_then(Json::as_str)
            .ok_or_else(|| format!("Invalid glTF: accessors[{index}].type is missing."))?;
        let component_count = component_count_for_type(kind).ok_or_else(|| {
            format!("Invalid glTF: accessors[{index}] has unknown type '{kind}'.")
        })?;
        let buffer_view = optional_usize(object, "bufferView", &format!("accessors[{index}]"))?;
        let byte_offset =
            optional_usize(object, "byteOffset", &format!("accessors[{index}]"))?.unwrap_or(0);
        let normalized = match object.get("normalized") {
            None | Some(Json::Null) => false,
            Some(Json::Bool(value)) => *value,
            Some(_) => {
                return Err(format!(
                    "Invalid glTF: accessors[{index}].normalized must be a boolean."
                ));
            }
        };
        let sparse = match object.get("sparse") {
            Some(value) => parse_sparse(value, &format!("accessors[{index}].sparse"))?,
            None => None,
        };
        result.push(Accessor {
            buffer_view,
            byte_offset,
            component_type,
            normalized,
            count,
            component_count,
            sparse,
        });
    }
    Ok(result)
}

fn parse_meshes(json: &Json) -> Result<Vec<Mesh>, String> {
    let Some(value) = json.get("meshes") else {
        return Ok(Vec::new());
    };
    let meshes = required_array(value, "meshes")?;
    let mut result = Vec::with_capacity(meshes.len());
    for (mesh_index, mesh) in meshes.iter().enumerate() {
        let object = required_object(mesh, &format!("meshes[{mesh_index}]"))?;
        let primitives_value = object
            .get("primitives")
            .ok_or_else(|| format!("Invalid glTF: meshes[{mesh_index}].primitives is missing."))?;
        let primitive_array = required_array(
            primitives_value,
            &format!("meshes[{mesh_index}].primitives"),
        )?;
        let mut primitives = Vec::with_capacity(primitive_array.len());
        for (primitive_index, primitive) in primitive_array.iter().enumerate() {
            let label = format!("meshes[{mesh_index}].primitives[{primitive_index}]");
            let primitive_object = required_object(primitive, &label)?;
            let attributes_value = primitive_object
                .get("attributes")
                .ok_or_else(|| format!("Invalid glTF: {label}.attributes is missing."))?;
            let attributes = required_object(attributes_value, &format!("{label}.attributes"))?;
            let Some(position_value) = attributes.get("POSITION") else {
                continue;
            };
            let position = required_usize(position_value, &format!("{label}.attributes.POSITION"))?;
            let indices = optional_usize(primitive_object, "indices", &label)?;
            let mode = optional_usize(primitive_object, "mode", &label)?.unwrap_or(4) as u32;
            primitives.push(Primitive {
                position,
                indices,
                mode,
            });
        }
        result.push(Mesh { primitives });
    }
    Ok(result)
}

fn parse_transform(object: &HashMap<String, Json>, label: &str) -> Result<Mat4, String> {
    if let Some(matrix_value) = object.get("matrix") {
        let values = number_array(matrix_value, &format!("{label}.matrix"), 16)?;
        let mut array = [0.0f32; 16];
        for (index, value) in values.into_iter().enumerate() {
            array[index] = value as f32;
        }
        return Ok(Mat4::from_cols_array(&array));
    }
    let translation = if let Some(value) = object.get("translation") {
        let values = number_array(value, &format!("{label}.translation"), 3)?;
        Vec3::new(values[0] as f32, values[1] as f32, values[2] as f32)
    } else {
        Vec3::ZERO
    };
    let rotation = if let Some(value) = object.get("rotation") {
        let values = number_array(value, &format!("{label}.rotation"), 4)?;
        let rotation = Quat::from_xyzw(
            values[0] as f32,
            values[1] as f32,
            values[2] as f32,
            values[3] as f32,
        );
        if rotation.length_squared() > 1.0e-20 {
            rotation.normalize()
        } else {
            Quat::IDENTITY
        }
    } else {
        Quat::IDENTITY
    };
    let scale = if let Some(value) = object.get("scale") {
        let values = number_array(value, &format!("{label}.scale"), 3)?;
        Vec3::new(values[0] as f32, values[1] as f32, values[2] as f32)
    } else {
        Vec3::ONE
    };
    Ok(Mat4::from_scale_rotation_translation(
        scale,
        rotation,
        translation,
    ))
}

fn parse_nodes(json: &Json) -> Result<Vec<Node>, String> {
    let Some(value) = json.get("nodes") else {
        return Ok(Vec::new());
    };
    let nodes = required_array(value, "nodes")?;
    let mut result = Vec::with_capacity(nodes.len());
    for (index, node) in nodes.iter().enumerate() {
        let label = format!("nodes[{index}]");
        let object = required_object(node, &label)?;
        let mesh = optional_usize(object, "mesh", &label)?;
        let children = match object.get("children") {
            Some(value) => usize_array(value, &format!("{label}.children"))?,
            None => Vec::new(),
        };
        let transform = parse_transform(object, &label)?;
        result.push(Node {
            mesh,
            children,
            transform,
        });
    }
    Ok(result)
}

fn parse_scenes(json: &Json) -> Result<(Vec<Scene>, Option<usize>), String> {
    let scenes = if let Some(value) = json.get("scenes") {
        let array = required_array(value, "scenes")?;
        let mut scenes = Vec::with_capacity(array.len());
        for (index, scene) in array.iter().enumerate() {
            let label = format!("scenes[{index}]");
            let object = required_object(scene, &label)?;
            let nodes = match object.get("nodes") {
                Some(value) => usize_array(value, &format!("{label}.nodes"))?,
                None => Vec::new(),
            };
            scenes.push(Scene { nodes });
        }
        scenes
    } else {
        Vec::new()
    };
    let scene = match json.get("scene") {
        None | Some(Json::Null) => None,
        Some(value) => Some(required_usize(value, "scene")?),
    };
    Ok((scenes, scene))
}

fn parse_document(
    json: &Json,
    bin_chunk: Option<&[u8]>,
    base_dir: Option<&Path>,
) -> Result<Gltf, String> {
    let root = required_object(json, "root")?;
    if let Some(asset) = root.get("asset") {
        let asset = required_object(asset, "asset")?;
        if let Some(version) = asset.get("version").and_then(Json::as_str) {
            if !version.starts_with("2.") {
                return Err(format!(
                    "Unsupported glTF version '{version}'; only glTF 2.x is supported."
                ));
            }
        }
    }
    if let Some(required) = root.get("extensionsRequired") {
        if let Some(extensions) = required.as_array() {
            if let Some(extension) = extensions
                .iter()
                .filter_map(Json::as_str)
                .find(|name| *name == "KHR_draco_mesh_compression")
            {
                return Err(format!(
                    "Unsupported required glTF extension '{extension}'."
                ));
            }
        }
    }

    let buffers = parse_buffers(json, bin_chunk, base_dir)?;
    let buffer_views = parse_buffer_views(json)?;
    let accessors = parse_accessors(json)?;
    let meshes = parse_meshes(json)?;
    let nodes = parse_nodes(json)?;
    let (scenes, scene) = parse_scenes(json)?;

    for (index, view) in buffer_views.iter().enumerate() {
        let buffer = buffers.get(view.buffer).ok_or_else(|| {
            format!(
                "Invalid glTF: bufferViews[{index}] references buffer {} out of range.",
                view.buffer
            )
        })?;
        let end = view
            .byte_offset
            .checked_add(view.byte_length)
            .ok_or_else(|| format!("Invalid glTF: bufferViews[{index}] range overflow."))?;
        if end > buffer.len() {
            return Err(format!(
                "Invalid glTF: bufferViews[{index}] extends beyond buffer {}.",
                view.buffer
            ));
        }
        if let Some(stride) = view.byte_stride {
            if stride == 0 {
                return Err(format!(
                    "Invalid glTF: bufferViews[{index}].byteStride is zero."
                ));
            }
        }
    }
    for (index, accessor) in accessors.iter().enumerate() {
        if let Some(view) = accessor.buffer_view {
            if view >= buffer_views.len() {
                return Err(format!(
                    "Invalid glTF: accessors[{index}] references bufferView {view} out of range."
                ));
            }
        }
    }
    for (index, mesh) in meshes.iter().enumerate() {
        for (primitive_index, primitive) in mesh.primitives.iter().enumerate() {
            if primitive.position >= accessors.len() {
                return Err(format!(
                    "Invalid glTF: meshes[{index}].primitives[{primitive_index}].attributes.POSITION references accessor {} out of range.",
                    primitive.position
                ));
            }
            if let Some(indices) = primitive.indices {
                if indices >= accessors.len() {
                    return Err(format!(
                        "Invalid glTF: meshes[{index}].primitives[{primitive_index}].indices references accessor {indices} out of range."
                    ));
                }
            }
        }
    }
    for (index, node) in nodes.iter().enumerate() {
        if let Some(mesh) = node.mesh {
            if mesh >= meshes.len() {
                return Err(format!(
                    "Invalid glTF: nodes[{index}].mesh references mesh {mesh} out of range."
                ));
            }
        }
        for &child in &node.children {
            if child >= nodes.len() {
                return Err(format!(
                    "Invalid glTF: nodes[{index}] references child {child} out of range."
                ));
            }
        }
    }
    if let Some(scene_index) = scene {
        if scene_index >= scenes.len() {
            return Err(format!(
                "Invalid glTF: scene index {scene_index} is out of range."
            ));
        }
    }
    for (index, scene) in scenes.iter().enumerate() {
        for &node in &scene.nodes {
            if node >= nodes.len() {
                return Err(format!(
                    "Invalid glTF: scenes[{index}] references node {node} out of range."
                ));
            }
        }
    }

    Ok(Gltf {
        buffers,
        buffer_views,
        accessors,
        meshes,
        nodes,
        scenes,
        scene,
    })
}

// ---------------------------------------------------------------------------
// Accessor decoding and mesh construction
// ---------------------------------------------------------------------------

fn component_size(component_type: u32) -> Result<usize, String> {
    match component_type {
        5120 | 5121 => Ok(1),
        5122 | 5123 => Ok(2),
        5125 | 5126 => Ok(4),
        _ => Err(format!(
            "Unsupported glTF accessor componentType {component_type}."
        )),
    }
}

fn read_f64_component(
    bytes: &[u8],
    offset: usize,
    component_type: u32,
    normalized: bool,
) -> Result<f64, String> {
    let value = match component_type {
        5120 => {
            let raw = i8::from_le_bytes([bytes[offset]]) as f64;
            if normalized {
                (raw / 127.0).clamp(-1.0, 1.0)
            } else {
                raw
            }
        }
        5121 => {
            let raw = bytes[offset] as f64;
            if normalized {
                raw / 255.0
            } else {
                raw
            }
        }
        5122 => {
            let raw = i16::from_le_bytes([bytes[offset], bytes[offset + 1]]) as f64;
            if normalized {
                (raw / 32767.0).clamp(-1.0, 1.0)
            } else {
                raw
            }
        }
        5123 => {
            let raw = u16::from_le_bytes([bytes[offset], bytes[offset + 1]]) as f64;
            if normalized {
                raw / 65535.0
            } else {
                raw
            }
        }
        5125 => u32::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]) as f64,
        5126 => f32::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]) as f64,
        _ => {
            return Err(format!(
                "Unsupported glTF accessor componentType {component_type}."
            ));
        }
    };
    if !value.is_finite() {
        return Err("Invalid glTF: accessor contains a non-finite value.".to_owned());
    }
    Ok(value)
}

fn read_u32_component(bytes: &[u8], offset: usize, component_type: u32) -> Result<u32, String> {
    match component_type {
        5121 => Ok(bytes[offset] as u32),
        5123 => Ok(u16::from_le_bytes([bytes[offset], bytes[offset + 1]]) as u32),
        5125 => Ok(u32::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ])),
        _ => Err(format!(
            "Unsupported glTF index componentType {component_type}."
        )),
    }
}

impl Gltf {
    fn view_bytes(&self, view_index: usize, label: &str) -> Result<&[u8], String> {
        let view = self.buffer_views.get(view_index).ok_or_else(|| {
            format!("Invalid glTF: {label} references bufferView {view_index} out of range.")
        })?;
        let buffer = self.buffers.get(view.buffer).ok_or_else(|| {
            format!(
                "Invalid glTF: bufferView {view_index} references buffer {} out of range.",
                view.buffer
            )
        })?;
        let end = view
            .byte_offset
            .checked_add(view.byte_length)
            .ok_or_else(|| format!("Invalid glTF: bufferView {view_index} range overflow."))?;
        buffer.get(view.byte_offset..end).ok_or_else(|| {
            format!("Invalid glTF: bufferView {view_index} extends beyond its buffer.")
        })
    }

    fn read_view_components(
        &self,
        view_index: usize,
        offset: usize,
        component_type: u32,
        normalized: bool,
        components: usize,
        label: &str,
    ) -> Result<Vec<f64>, String> {
        let bytes = self.view_bytes(view_index, label)?;
        let size = component_size(component_type)?;
        let total = size
            .checked_mul(components)
            .ok_or_else(|| format!("Invalid glTF: {label} element size overflow."))?;
        let end = offset
            .checked_add(total)
            .ok_or_else(|| format!("Invalid glTF: {label} offset overflow."))?;
        if end > bytes.len() {
            return Err(format!(
                "Invalid glTF: {label} reads beyond bufferView {view_index}."
            ));
        }
        let mut values = Vec::with_capacity(components);
        for component in 0..components {
            let start = offset + component * size;
            values.push(read_f64_component(
                bytes,
                start,
                component_type,
                normalized,
            )?);
        }
        Ok(values)
    }

    fn read_positions(&self, accessor_index: usize, label: &str) -> Result<Vec<Vec3>, String> {
        let accessor = self.accessors.get(accessor_index).ok_or_else(|| {
            format!("Invalid glTF: {label} references accessor {accessor_index} out of range.")
        })?;
        if accessor.component_count != 3 {
            return Err(format!(
                "Invalid glTF: {label} POSITION accessor must be VEC3."
            ));
        }
        let component_width = component_size(accessor.component_type)?;
        let element_size = component_width
            .checked_mul(3)
            .ok_or_else(|| format!("Invalid glTF: {label} element size overflow."))?;
        let mut positions = Vec::with_capacity(accessor.count);
        if let Some(view_index) = accessor.buffer_view {
            let view = self.buffer_views.get(view_index).ok_or_else(|| {
                format!("Invalid glTF: {label} references bufferView {view_index} out of range.")
            })?;
            let stride = view.byte_stride.unwrap_or(element_size);
            if stride < element_size {
                return Err(format!(
                    "Invalid glTF: {label} bufferView byteStride is smaller than an element."
                ));
            }
            for element in 0..accessor.count {
                let offset = element
                    .checked_mul(stride)
                    .and_then(|value| accessor.byte_offset.checked_add(value))
                    .ok_or_else(|| format!("Invalid glTF: {label} accessor offset overflow."))?;
                let values = self.read_view_components(
                    view_index,
                    offset,
                    accessor.component_type,
                    accessor.normalized,
                    3,
                    label,
                )?;
                positions.push(Vec3::new(
                    values[0] as f32,
                    values[1] as f32,
                    values[2] as f32,
                ));
            }
        } else {
            positions.resize(accessor.count, Vec3::ZERO);
        }

        if let Some(sparse) = &accessor.sparse {
            let index_size = component_size(sparse.indices_component_type)?;
            let index_bytes = self.view_bytes(sparse.indices_view, label)?;
            let value_stride = element_size;
            for element in 0..sparse.count {
                let index_offset = element
                    .checked_mul(index_size)
                    .and_then(|value| sparse.indices_offset.checked_add(value))
                    .ok_or_else(|| {
                        format!("Invalid glTF: {label} sparse index offset overflow.")
                    })?;
                let index_end = index_offset.checked_add(index_size).ok_or_else(|| {
                    format!("Invalid glTF: {label} sparse index offset overflow.")
                })?;
                if index_end > index_bytes.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse indices read beyond bufferView {}.",
                        sparse.indices_view
                    ));
                }
                let index_end = index_offset.checked_add(index_size).ok_or_else(|| {
                    format!("Invalid glTF: {label} sparse index offset overflow.")
                })?;
                if index_end > index_bytes.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse indices read beyond bufferView {}.",
                        sparse.indices_view
                    ));
                }
                let target =
                    read_u32_component(index_bytes, index_offset, sparse.indices_component_type)?
                        as usize;
                if target >= positions.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse index {target} is out of range."
                    ));
                }
                let value_offset = element
                    .checked_mul(value_stride)
                    .and_then(|value| sparse.values_offset.checked_add(value))
                    .ok_or_else(|| {
                        format!("Invalid glTF: {label} sparse value offset overflow.")
                    })?;
                let values = self.read_view_components(
                    sparse.values_view,
                    value_offset,
                    accessor.component_type,
                    accessor.normalized,
                    3,
                    label,
                )?;
                positions[target] = Vec3::new(values[0] as f32, values[1] as f32, values[2] as f32);
            }
        }
        Ok(positions)
    }

    fn read_indices(&self, accessor_index: usize, label: &str) -> Result<Vec<u32>, String> {
        let accessor = self.accessors.get(accessor_index).ok_or_else(|| {
            format!("Invalid glTF: {label} references accessor {accessor_index} out of range.")
        })?;
        if accessor.component_count != 1 {
            return Err(format!(
                "Invalid glTF: {label} indices accessor must be SCALAR."
            ));
        }
        if !matches!(accessor.component_type, 5121 | 5123 | 5125) {
            return Err(format!(
                "Invalid glTF: {label} indices accessor has unsupported componentType {}.",
                accessor.component_type
            ));
        }
        let size = component_size(accessor.component_type)?;
        let mut indices = vec![0u32; accessor.count];
        if let Some(view_index) = accessor.buffer_view {
            let view = self.buffer_views.get(view_index).ok_or_else(|| {
                format!("Invalid glTF: {label} references bufferView {view_index} out of range.")
            })?;
            let stride = view.byte_stride.unwrap_or(size);
            if stride < size {
                return Err(format!(
                    "Invalid glTF: {label} bufferView byteStride is smaller than an element."
                ));
            }
            let bytes = self.view_bytes(view_index, label)?;
            for (element, slot) in indices.iter_mut().enumerate() {
                let offset = element
                    .checked_mul(stride)
                    .and_then(|value| accessor.byte_offset.checked_add(value))
                    .ok_or_else(|| format!("Invalid glTF: {label} index offset overflow."))?;
                let end = offset
                    .checked_add(size)
                    .ok_or_else(|| format!("Invalid glTF: {label} index offset overflow."))?;
                if end > bytes.len() {
                    return Err(format!(
                        "Invalid glTF: {label} indices read beyond bufferView {view_index}."
                    ));
                }
                *slot = read_u32_component(bytes, offset, accessor.component_type)?;
            }
        }
        if let Some(sparse) = &accessor.sparse {
            let index_size = component_size(sparse.indices_component_type)?;
            let index_bytes = self.view_bytes(sparse.indices_view, label)?;
            let value_bytes = self.view_bytes(sparse.values_view, label)?;
            for element in 0..sparse.count {
                let index_offset = element
                    .checked_mul(index_size)
                    .and_then(|value| sparse.indices_offset.checked_add(value))
                    .ok_or_else(|| {
                        format!("Invalid glTF: {label} sparse index offset overflow.")
                    })?;
                let index_end = index_offset.checked_add(index_size).ok_or_else(|| {
                    format!("Invalid glTF: {label} sparse index offset overflow.")
                })?;
                if index_end > index_bytes.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse indices read beyond bufferView {}.",
                        sparse.indices_view
                    ));
                }
                let target =
                    read_u32_component(index_bytes, index_offset, sparse.indices_component_type)?
                        as usize;
                if target >= indices.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse index {target} is out of range."
                    ));
                }
                let value_offset = element
                    .checked_mul(size)
                    .and_then(|value| sparse.values_offset.checked_add(value))
                    .ok_or_else(|| {
                        format!("Invalid glTF: {label} sparse value offset overflow.")
                    })?;
                let end = value_offset.checked_add(size).ok_or_else(|| {
                    format!("Invalid glTF: {label} sparse value offset overflow.")
                })?;
                if end > value_bytes.len() {
                    return Err(format!(
                        "Invalid glTF: {label} sparse values read beyond bufferView {}.",
                        sparse.values_view
                    ));
                }
                indices[target] =
                    read_u32_component(value_bytes, value_offset, accessor.component_type)?;
            }
        }
        Ok(indices)
    }

    fn root_nodes(&self) -> Vec<usize> {
        if !self.scenes.is_empty() {
            let index = self.scene.unwrap_or(0);
            return self.scenes[index].nodes.clone();
        }
        let mut children = HashSet::new();
        for node in &self.nodes {
            children.extend(node.children.iter().copied());
        }
        self.nodes
            .iter()
            .enumerate()
            .filter_map(|(index, _)| (!children.contains(&index)).then_some(index))
            .collect()
    }

    fn tessellate_into(&self, welder: &mut MeshWelder) -> Result<(), String> {
        let roots = self.root_nodes();
        let mut visiting = vec![false; self.nodes.len()];
        for root in roots {
            self.walk_node(root, Mat4::IDENTITY, welder, &mut visiting, 0)?;
        }
        Ok(())
    }

    fn walk_node(
        &self,
        node_index: usize,
        parent_transform: Mat4,
        welder: &mut MeshWelder,
        visiting: &mut [bool],
        depth: usize,
    ) -> Result<(), String> {
        if depth > 256 {
            return Err("Invalid glTF: node hierarchy is too deep.".to_owned());
        }
        let node = self
            .nodes
            .get(node_index)
            .ok_or_else(|| format!("Invalid glTF: node index {node_index} is out of range."))?;
        if visiting[node_index] {
            return Err("Invalid glTF: node hierarchy contains a cycle.".to_owned());
        }
        visiting[node_index] = true;
        let world = parent_transform * node.transform;
        if let Some(mesh_index) = node.mesh {
            self.add_mesh(mesh_index, world, welder)?;
        }
        for &child in &node.children {
            self.walk_node(child, world, welder, visiting, depth + 1)?;
        }
        visiting[node_index] = false;
        Ok(())
    }

    fn add_mesh(
        &self,
        mesh_index: usize,
        world: Mat4,
        welder: &mut MeshWelder,
    ) -> Result<(), String> {
        let mesh = self
            .meshes
            .get(mesh_index)
            .ok_or_else(|| format!("Invalid glTF: mesh index {mesh_index} is out of range."))?;
        for (primitive_index, primitive) in mesh.primitives.iter().enumerate() {
            let label = format!("meshes[{mesh_index}].primitives[{primitive_index}]");
            if !matches!(primitive.mode, 4..=6) {
                continue;
            }
            let positions = self.read_positions(primitive.position, &label)?;
            if positions.is_empty() {
                continue;
            }
            let sequential;
            let indexed;
            let indices: &[u32] = if let Some(index_accessor) = primitive.indices {
                indexed = self.read_indices(index_accessor, &label)?;
                &indexed
            } else {
                let count = u32::try_from(positions.len())
                    .map_err(|_| "Invalid glTF: mesh has too many vertices.".to_owned())?;
                sequential = (0..count).collect::<Vec<u32>>();
                &sequential
            };
            match primitive.mode {
                4 => {
                    for triangle in indices.as_chunks::<3>().0 {
                        self.add_triangle(welder, world, &positions, *triangle, &label)?;
                    }
                }
                5 => {
                    if indices.len() < 3 {
                        continue;
                    }
                    for start in 0..indices.len() - 2 {
                        let triangle = if start % 2 == 0 {
                            [indices[start], indices[start + 1], indices[start + 2]]
                        } else {
                            [indices[start], indices[start + 2], indices[start + 1]]
                        };
                        self.add_triangle(welder, world, &positions, triangle, &label)?;
                    }
                }
                6 => {
                    if indices.len() < 3 {
                        continue;
                    }
                    for index in 1..indices.len() - 1 {
                        self.add_triangle(
                            welder,
                            world,
                            &positions,
                            [indices[0], indices[index], indices[index + 1]],
                            &label,
                        )?;
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn add_triangle(
        &self,
        welder: &mut MeshWelder,
        world: Mat4,
        positions: &[Vec3],
        indices: [u32; 3],
        label: &str,
    ) -> Result<(), String> {
        let mut points = [Vec3::ZERO; 3];
        for (slot, index) in indices.into_iter().enumerate() {
            let vertex_index = index as usize;
            let position = positions.get(vertex_index).ok_or_else(|| {
                format!(
                    "Invalid glTF: {label} references vertex {vertex_index} out of range ({} vertices).",
                    positions.len()
                )
            })?;
            let transformed = world.transform_point3(*position);
            if !transformed.is_finite() {
                return Err("Invalid glTF: mesh contains a non-finite vertex.".to_owned());
            }
            points[slot] = transformed;
        }
        welder.add_triangle(points)
    }
}

fn trim_json_chunk(chunk: &[u8]) -> &[u8] {
    let start = chunk
        .iter()
        .position(|byte| !matches!(byte, b' ' | b'\t' | b'\r' | b'\n' | 0))
        .unwrap_or(chunk.len());
    let end = chunk
        .iter()
        .rposition(|byte| !matches!(byte, b' ' | b'\t' | b'\r' | b'\n' | 0))
        .map(|index| index + 1)
        .unwrap_or(start);
    if start >= end {
        &chunk[0..0]
    } else {
        &chunk[start..end]
    }
}

fn finish_gltf(gltf: &Gltf, kind: &str) -> Result<RawMesh, String> {
    let mut welder = MeshWelder::new();
    gltf.tessellate_into(&mut welder)?;
    let raw = welder.finish();
    if raw.triangles.is_empty() {
        return Err(format!(
            "The {kind} file does not contain any renderable mesh geometry."
        ));
    }
    Ok(raw)
}

pub fn parse_glb(bytes: &[u8], base_dir: Option<&Path>) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The GLB file is empty.".to_owned());
    }
    if bytes.len() < 12 {
        return Err("The GLB file is truncated.".to_owned());
    }
    if &bytes[0..4] != GLB_MAGIC {
        return Err("Not a valid binary glTF (GLB) file.".to_owned());
    }
    let version = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
    if version != 2 {
        return Err(format!(
            "Unsupported GLB version {version}; only glTF 2.x is supported."
        ));
    }
    let declared_length = u32::from_le_bytes(bytes[8..12].try_into().unwrap()) as usize;
    if declared_length < 12 {
        return Err("Invalid GLB header length.".to_owned());
    }
    if declared_length > bytes.len() {
        return Err("The GLB file is truncated.".to_owned());
    }

    let mut offset = 12usize;
    let mut json_chunk: Option<&[u8]> = None;
    let mut bin_chunk: Option<&[u8]> = None;
    while offset < declared_length {
        if offset + 8 > declared_length {
            return Err("The GLB file contains a truncated chunk header.".to_owned());
        }
        let chunk_length =
            u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap()) as usize;
        let chunk_type = u32::from_le_bytes(bytes[offset + 4..offset + 8].try_into().unwrap());
        offset += 8;
        let chunk_end = offset
            .checked_add(chunk_length)
            .ok_or_else(|| "Invalid GLB chunk length.".to_owned())?;
        if chunk_end > declared_length {
            return Err("The GLB file contains a truncated chunk.".to_owned());
        }
        let chunk_data = &bytes[offset..chunk_end];
        match chunk_type {
            CHUNK_JSON if json_chunk.is_none() => json_chunk = Some(chunk_data),
            CHUNK_BIN if bin_chunk.is_none() => bin_chunk = Some(chunk_data),
            _ => {}
        }
        offset = chunk_end;
    }

    let json_bytes =
        json_chunk.ok_or_else(|| "The GLB file does not contain a JSON chunk.".to_owned())?;
    let json_bytes = trim_json_chunk(json_bytes);
    let json_text = std::str::from_utf8(json_bytes)
        .map_err(|_| "The GLB JSON chunk is not valid UTF-8.".to_owned())?;
    let json = JsonParser::parse(json_text.as_bytes())?;
    let gltf = parse_document(&json, bin_chunk, base_dir)?;
    finish_gltf(&gltf, "GLB")
}

pub fn parse_gltf(bytes: &[u8], base_dir: Option<&Path>) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The glTF file is empty.".to_owned());
    }
    let bytes = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    let bytes = trim_json_chunk(bytes);
    let json_text = std::str::from_utf8(bytes)
        .map_err(|_| "The glTF JSON file is not valid UTF-8.".to_owned())?;
    let json = JsonParser::parse(json_text.as_bytes())?;
    let gltf = parse_document(&json, None, base_dir)?;
    finish_gltf(&gltf, "glTF")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_glb_file() {
        let bytes = std::fs::read("tests/fixtures/example.glb").unwrap();
        let raw = parse_glb(&bytes, None).unwrap();
        assert_eq!(raw.triangles.len(), 256);
        assert!(raw.vertices.len() >= 8);
        let min = raw
            .vertices
            .iter()
            .fold(Vec3::splat(f32::INFINITY), |acc, value| acc.min(*value));
        let max = raw
            .vertices
            .iter()
            .fold(Vec3::splat(f32::NEG_INFINITY), |acc, value| acc.max(*value));
        assert!((min.x + 8.0).abs() < 1.0e-5);
        assert!((max.x - 8.0).abs() < 1.0e-5);
        assert!((min.y + 8.0).abs() < 1.0e-5);
        assert!((max.y - 8.0).abs() < 1.0e-5);
        assert!(min.z.abs() < 1.0e-5);
        assert!((max.z - 18.0).abs() < 1.0e-5);
    }

    #[test]
    fn parses_example_gltf_file() {
        let bytes = std::fs::read("tests/fixtures/example.gltf").unwrap();
        let raw = parse_gltf(&bytes, None).unwrap();
        assert_eq!(raw.triangles.len(), 32);
        assert!(raw.vertices.len() >= 8);
    }

    #[test]
    fn rejects_invalid_gltf_data() {
        assert!(parse_gltf(b"", None).is_err());
        assert!(parse_gltf(b"{", None).is_err());
        assert!(parse_gltf(b"{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":4,\"uri\":\"missing.bin\"}]}", None).is_err());
    }

    #[test]
    fn rejects_invalid_glb_data() {
        assert!(parse_glb(b"", None).is_err());
        assert!(parse_glb(b"glTF", None).is_err());
        assert!(parse_glb(b"not a glb file", None).is_err());
        let mut bad_version = Vec::from(&b"glTF"[..]);
        bad_version.extend_from_slice(&1u32.to_le_bytes());
        bad_version.extend_from_slice(&12u32.to_le_bytes());
        assert!(parse_glb(&bad_version, None).is_err());
    }
}
