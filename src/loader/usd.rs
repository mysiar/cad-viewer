//! Universal Scene Description loader for binary layers (`.usdc`, `.usd`) and
//! packages (`.usdz`).
//!
//! A binary layer ("crate") stores all scene properties in compressed tables:
//! tokens, fields, sets of fields, paths, and specs that connect a path with
//! its fields. The meshes and basic shapes of the scene are read with their
//! transformations at the first animation frame, following references inside
//! of the file or the package.

use crate::mesh::{MeshWelder, RawMesh};
use glam::{DMat4, DQuat, DVec3};
use std::collections::{BTreeMap, HashMap};
use std::io::{Cursor, Read};
use zip::ZipArchive;

const MAGIC: &[u8] = b"PXR-USDC";
const TEXT_MAGIC: &[u8] = b"#usda";
const MAX_LAYER_BYTES: u64 = 1 << 30;
const MAX_DEPTH: usize = 64;
const MAX_PRIMS: usize = 1_000_000;
const MAX_TRIANGLES: usize = 50_000_000;
/// Shorter arrays are never compressed.
const MIN_COMPRESSED_COUNT: usize = 16;
const ROUND_SEGMENTS: usize = 48;

const SPEC_PRIM: u32 = 6;
const SPEC_ATTRIBUTE: u32 = 1;
const SPEC_ROOT: u32 = 7;

// ---------------------------------------------------------------------------
// Compression
// ---------------------------------------------------------------------------

fn damaged() -> String {
    "The USD layer is damaged.".to_owned()
}

/// Decompresses one LZ4 block and appends it to `output`.
fn lz4_block(data: &[u8], output: &mut Vec<u8>, limit: usize) -> Result<(), String> {
    let start = output.len();
    let mut pos = 0;
    let mut next = || {
        let byte = data.get(pos).copied();
        pos += 1;
        byte.map(usize::from).ok_or_else(damaged)
    };
    // Lengths continue while their bytes are 255.
    let extended = |next: &mut dyn FnMut() -> Result<usize, String>, mut length: usize| {
        if length == 15 {
            loop {
                let byte = next()?;
                length += byte;
                if byte != 255 {
                    break;
                }
            }
        }
        Ok::<usize, String>(length)
    };
    loop {
        let token = next()?;
        for _ in 0..extended(&mut next, token >> 4)? {
            output.push(next()? as u8);
        }
        if output.len() > limit {
            return Err(damaged());
        }
        let Ok(low) = next() else {
            // The last sequence consists of literals only.
            break;
        };
        let offset = low | next()? << 8;
        let length = extended(&mut next, token & 15)? + 4;
        if offset == 0 || offset > output.len() - start || output.len() + length > limit {
            return Err(damaged());
        }
        for _ in 0..length {
            output.push(output[output.len() - offset]);
        }
    }
    Ok(())
}

/// Data is split into chunks only if it exceeds the limit of LZ4.
fn decompress(data: &[u8], limit: usize) -> Result<Vec<u8>, String> {
    let (&chunks, mut rest) = data.split_first().ok_or_else(damaged)?;
    let mut output = Vec::new();
    if chunks == 0 {
        lz4_block(rest, &mut output, limit)?;
        return Ok(output);
    }
    for _ in 0..chunks {
        let (size, tail) = rest.split_first_chunk::<4>().ok_or_else(damaged)?;
        let size = u32::from_le_bytes(*size) as usize;
        lz4_block(tail.get(..size).ok_or_else(damaged)?, &mut output, limit)?;
        rest = &tail[size..];
    }
    Ok(output)
}

/// Decodes integers stored as differences of varying size. `wide` selects
/// 64-bit integers.
fn decode_integers(data: &[u8], count: usize, wide: bool) -> Result<Vec<i64>, String> {
    let (width, sizes) = if wide {
        (8, [0, 2, 4, 8])
    } else {
        (4, [0, 1, 2, 4])
    };
    // At least two bits per integer, compressed by a factor of 255 at best.
    if count > data.len().saturating_mul(255 * 4) {
        return Err(damaged());
    }
    let codes = count.div_ceil(4);
    let data = decompress(data, width + codes + count * width)?;
    let signed = |bytes: &[u8]| -> i64 {
        let negative = bytes.last().is_some_and(|byte| byte >> 7 != 0);
        let mut value = [if negative { 0xFF } else { 0 }; 8];
        value[..bytes.len()].copy_from_slice(bytes);
        i64::from_le_bytes(value)
    };
    let common = signed(data.get(..width).ok_or_else(damaged)?);
    let codes = data.get(width..width + codes).ok_or_else(damaged)?;
    let mut pos = width + codes.len();
    let mut value = 0i64;
    let mut output = Vec::with_capacity(count);
    for index in 0..count {
        let code = codes[index / 4] >> (index % 4 * 2) & 3;
        let size = sizes[usize::from(code)];
        let difference = if size == 0 {
            common
        } else {
            signed(data.get(pos..pos + size).ok_or_else(damaged)?)
        };
        pos += size;
        value = value.wrapping_add(difference);
        if !wide {
            value = i64::from(value as i32);
        }
        output.push(value);
    }
    Ok(output)
}

// ---------------------------------------------------------------------------
// Layer
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8], String> {
        let end = self.pos.checked_add(len).ok_or_else(damaged)?;
        let bytes = self.data.get(self.pos..end).ok_or_else(damaged)?;
        self.pos = end;
        Ok(bytes)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut bytes = [0; N];
        bytes.copy_from_slice(self.take(N)?);
        Ok(bytes)
    }

    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.array()?))
    }

    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.array()?))
    }

    fn size(&mut self) -> Result<usize, String> {
        usize::try_from(self.u64()?).map_err(|_| damaged())
    }

    /// A block with its compressed size in front.
    fn block(&mut self) -> Result<&'a [u8], String> {
        let size = self.size()?;
        self.take(size)
    }

    fn integers(&mut self, count: usize) -> Result<Vec<i64>, String> {
        decode_integers(self.block()?, count, false)
    }

    /// Follows a forward offset that is relative to its own position.
    fn jump(&mut self) -> Result<(), String> {
        let start = self.pos;
        self.pos = start.checked_add(self.size()?).ok_or_else(damaged)?;
        Ok(())
    }
}

/// A typed value: either small enough to be stored directly or an offset.
#[derive(Clone, Copy)]
struct ValueRep(u64);

impl ValueRep {
    fn kind(self) -> u8 {
        (self.0 >> 48) as u8
    }

    fn is_array(self) -> bool {
        self.0 >> 63 != 0
    }

    fn is_inlined(self) -> bool {
        self.0 >> 62 & 1 != 0
    }

    fn is_compressed(self) -> bool {
        self.0 >> 61 & 1 != 0
    }

    fn payload(self) -> usize {
        (self.0 & 0xFFFF_FFFF_FFFF) as usize
    }
}

mod kind {
    pub const BOOL: u8 = 1;
    pub const UCHAR: u8 = 2;
    pub const INT: u8 = 3;
    pub const UINT: u8 = 4;
    pub const INT64: u8 = 5;
    pub const UINT64: u8 = 6;
    pub const HALF: u8 = 7;
    pub const FLOAT: u8 = 8;
    pub const DOUBLE: u8 = 9;
    pub const TOKEN: u8 = 11;
    pub const MATRIX4D: u8 = 15;
    pub const QUATD: u8 = 16;
    pub const QUATF: u8 = 17;
    pub const QUATH: u8 = 18;
    pub const VEC3D: u8 = 23;
    pub const VEC3F: u8 = 24;
    pub const VEC3H: u8 = 25;
    pub const VEC3I: u8 = 26;
    pub const REFERENCE_LIST: u8 = 35;
    pub const SPECIFIER: u8 = 42;
    pub const TIME_SAMPLES: u8 = 46;
    pub const PAYLOAD: u8 = 47;
    pub const DOUBLE_VECTOR: u8 = 48;
    pub const PAYLOAD_LIST: u8 = 55;
}

type Fields = HashMap<String, ValueRep>;

#[derive(Default)]
struct Prim {
    fields: Fields,
    attributes: HashMap<String, Fields>,
    children: Vec<String>,
}

struct Reference {
    /// Empty for references inside of the layer.
    asset: String,
    /// Empty for the default prim.
    path: String,
}

struct Layer {
    data: Vec<u8>,
    version: [u8; 2],
    tokens: Vec<String>,
    strings: Vec<u32>,
    paths: Vec<String>,
    prims: BTreeMap<String, Prim>,
}

impl Layer {
    fn parse(data: Vec<u8>) -> Result<Self, String> {
        if data.starts_with(TEXT_MAGIC) {
            return Err("Text USD layers (USDA) are not supported.".to_owned());
        }
        if !data.starts_with(MAGIC) {
            return Err("The file does not start with a USD header.".to_owned());
        }
        let mut reader = Reader {
            data: &data,
            pos: MAGIC.len(),
        };
        let version: [u8; 8] = reader.array()?;
        let version = [version[0], version[1]];
        if version[0] != 0 || version[1] < 4 {
            return Err(format!(
                "USD layers of version {}.{} are not supported.",
                version[0], version[1]
            ));
        }
        reader.pos = reader.size()?;
        let mut sections: HashMap<&[u8], Reader<'_>> = HashMap::new();
        for _ in 0..reader.u64()? {
            let name = reader.take(16)?;
            let end = name.iter().position(|byte| *byte == 0).unwrap_or(16);
            let (start, size) = (reader.size()?, reader.size()?);
            let end_of_section = start.checked_add(size).ok_or_else(damaged)?;
            let contents = data.get(start..end_of_section).ok_or_else(damaged)?;
            sections.insert(
                &name[..end],
                Reader {
                    data: contents,
                    pos: 0,
                },
            );
        }
        let section = |name: &str| {
            sections
                .get(name.as_bytes())
                .copied()
                .ok_or_else(|| format!("The USD layer has no section {name}."))
        };

        let tokens = read_tokens(section("TOKENS")?)?;
        let mut strings_section = section("STRINGS")?;
        let count = strings_section.size()?;
        let strings = strings_section
            .take(count.checked_mul(4).ok_or_else(damaged)?)?
            .as_chunks::<4>()
            .0
            .iter()
            .map(|bytes| u32::from_le_bytes(*bytes))
            .collect();

        let mut reader = section("FIELDS")?;
        let count = reader.size()?;
        let names = reader.integers(count)?;
        let values = decompress(reader.block()?, count.saturating_mul(8))?;
        let fields: Vec<(i64, ValueRep)> = names
            .into_iter()
            .zip(values.as_chunks::<8>().0)
            .map(|(name, value)| (name, ValueRep(u64::from_le_bytes(*value))))
            .collect();

        let mut reader = section("FIELDSETS")?;
        let count = reader.size()?;
        let field_sets = reader.integers(count)?;
        let paths = read_paths(section("PATHS")?, &tokens)?;

        let mut reader = section("SPECS")?;
        let count = reader.size()?;
        let spec_paths = reader.integers(count)?;
        let spec_fields = reader.integers(count)?;
        let spec_kinds = reader.integers(count)?;
        let mut prims: BTreeMap<String, Prim> = BTreeMap::new();
        for index in 0..count {
            let path = usize::try_from(spec_paths[index])
                .ok()
                .and_then(|path| paths.get(path))
                .ok_or_else(damaged)?;
            // A set is a list of fields that ends with -1.
            let set = usize::try_from(spec_fields[index])
                .ok()
                .and_then(|start| field_sets.get(start..))
                .ok_or_else(damaged)?;
            let read_fields = || -> Fields {
                set.iter()
                    .map_while(|field| fields.get(usize::try_from(*field).ok()?))
                    .filter_map(|(name, value)| {
                        let name = tokens.get(usize::try_from(*name).ok()?)?;
                        Some((name.clone(), *value))
                    })
                    .collect()
            };
            match spec_kinds[index] as u32 {
                SPEC_PRIM | SPEC_ROOT => {
                    prims.entry(path.clone()).or_default().fields = read_fields();
                }
                SPEC_ATTRIBUTE => {
                    if let Some((prim, name)) = path.rsplit_once('.') {
                        prims
                            .entry(prim.to_owned())
                            .or_default()
                            .attributes
                            .insert(name.to_owned(), read_fields());
                    }
                }
                _ => {}
            }
        }
        let children: Vec<(String, String)> = prims
            .keys()
            .filter(|path| path.len() > 1)
            .filter_map(|path| {
                let (parent, _) = path.rsplit_once('/')?;
                let parent = if parent.is_empty() { "/" } else { parent };
                Some((parent.to_owned(), path.clone()))
            })
            .collect();
        for (parent, child) in children {
            if let Some(prim) = prims.get_mut(&parent) {
                prim.children.push(child);
            }
        }
        Ok(Self {
            version,
            tokens,
            strings,
            paths,
            prims,
            data,
        })
    }

    fn token(&self, index: usize) -> Option<&str> {
        self.tokens.get(index).map(String::as_str)
    }

    fn at(&self, pos: usize) -> Reader<'_> {
        Reader {
            data: &self.data,
            pos,
        }
    }

    // -----------------------------------------------------------------------
    // Values
    // -----------------------------------------------------------------------

    fn as_token(&self, value: ValueRep) -> Option<&str> {
        if value.kind() != kind::TOKEN || value.is_array() {
            return None;
        }
        self.token(value.payload())
    }

    /// The components of a single number, vector, quaternion, or matrix.
    fn numbers(&self, value: ValueRep) -> Option<Vec<f64>> {
        if value.is_array() {
            return None;
        }
        let payload = value.payload();
        let bytes = (payload as u32).to_le_bytes();
        let integer = bytes.map(|byte| f64::from(byte as i8));
        if value.is_inlined() {
            return Some(match value.kind() {
                kind::BOOL | kind::UCHAR | kind::UINT | kind::SPECIFIER => {
                    vec![f64::from(payload as u32)]
                }
                kind::INT | kind::INT64 | kind::UINT64 => {
                    vec![f64::from(payload as u32 as i32)]
                }
                kind::HALF => vec![half(payload as u16)],
                // Doubles that are exact as floats.
                kind::FLOAT | kind::DOUBLE => vec![f64::from(f32::from_le_bytes(bytes))],
                // Vectors and diagonal matrices of small integers.
                kind::VEC3D | kind::VEC3F | kind::VEC3H | kind::VEC3I => integer[..3].to_vec(),
                kind::MATRIX4D => {
                    let mut matrix = vec![0.0; 16];
                    for (index, value) in integer.into_iter().enumerate() {
                        matrix[index * 5] = value;
                    }
                    matrix
                }
                _ => return None,
            });
        }
        let (scalar, count) = match value.kind() {
            kind::DOUBLE => (kind::DOUBLE, 1),
            kind::INT64 => (kind::INT64, 1),
            kind::MATRIX4D => (kind::DOUBLE, 16),
            kind::QUATD => (kind::DOUBLE, 4),
            kind::QUATF => (kind::FLOAT, 4),
            kind::QUATH => (kind::HALF, 4),
            kind::VEC3D => (kind::DOUBLE, 3),
            kind::VEC3F => (kind::FLOAT, 3),
            kind::VEC3H => (kind::HALF, 3),
            kind::VEC3I => (kind::INT, 3),
            _ => return None,
        };
        read_scalars(&mut self.at(payload), scalar, count).ok()
    }

    /// The flattened components of an array.
    fn array(&self, value: ValueRep) -> Result<Vec<f64>, String> {
        if !value.is_array() {
            return Err(damaged());
        }
        if value.payload() == 0 {
            return Ok(Vec::new());
        }
        let mut reader = self.at(value.payload());
        if self.version[1] < 5 {
            // The number of dimensions, always 1.
            reader.u32()?;
        }
        let count = if self.version[1] < 7 {
            reader.u32()? as usize
        } else {
            reader.size()?
        };
        let (scalar, width) = match value.kind() {
            kind::VEC3D => (kind::DOUBLE, 3),
            kind::VEC3F => (kind::FLOAT, 3),
            kind::VEC3H => (kind::HALF, 3),
            kind::VEC3I => (kind::INT, 3),
            kind::TOKEN => (kind::UINT, 1),
            other => (other, 1),
        };
        if !value.is_compressed() || count < MIN_COMPRESSED_COUNT {
            return read_scalars(&mut reader, scalar, count.saturating_mul(width));
        }
        let integers = |values: Vec<i64>| values.into_iter().map(|value| value as f64).collect();
        match scalar {
            kind::INT => reader.integers(count).map(integers),
            kind::UINT => Ok(reader
                .integers(count)?
                .into_iter()
                .map(|value| f64::from(value as u32))
                .collect()),
            kind::INT64 | kind::UINT64 => {
                decode_integers(reader.block()?, count, true).map(integers)
            }
            kind::HALF | kind::FLOAT | kind::DOUBLE => match reader.array()? {
                // All values are integers.
                [b'i'] => reader.integers(count).map(integers),
                // Indices into a table of the few different values.
                [b't'] => {
                    let size = reader.u32()? as usize;
                    let table = read_scalars(&mut reader, scalar, size)?;
                    reader
                        .integers(count)?
                        .into_iter()
                        .map(|index| {
                            usize::try_from(index)
                                .ok()
                                .and_then(|index| table.get(index).copied())
                                .ok_or_else(damaged)
                        })
                        .collect()
                }
                _ => Err(damaged()),
            },
            _ => Err(damaged()),
        }
    }

    fn token_array(&self, value: ValueRep) -> Vec<&str> {
        if value.kind() != kind::TOKEN {
            return Vec::new();
        }
        self.array(value)
            .unwrap_or_default()
            .into_iter()
            .filter_map(|index| self.token(index as usize))
            .collect()
    }

    /// The value of an attribute, or its first animation sample.
    fn attribute(&self, prim: &Prim, name: &str) -> Option<ValueRep> {
        let fields = prim.attributes.get(name)?;
        if let Some(value) = fields.get("default") {
            return Some(*value);
        }
        let samples = fields.get("timeSamples")?;
        if samples.kind() != kind::TIME_SAMPLES {
            return None;
        }
        let read = || -> Result<Option<ValueRep>, String> {
            let mut reader = self.at(samples.payload());
            reader.jump()?;
            let times = ValueRep(reader.u64()?);
            reader.jump()?;
            let count = reader.size()?;
            let values = reader.pos;
            // Samples are sorted, but nothing guarantees that.
            let first = if times.kind() == kind::DOUBLE_VECTOR {
                let mut reader = self.at(times.payload());
                let count = reader.size()?.min(count);
                read_scalars(&mut reader, kind::DOUBLE, count)?
                    .into_iter()
                    .enumerate()
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .map_or(0, |(index, _)| index)
            } else {
                0
            };
            if count == 0 {
                return Ok(None);
            }
            let mut reader = self.at(values.saturating_add(first * 8));
            Ok(Some(ValueRep(reader.u64()?)))
        };
        read().ok().flatten()
    }

    /// The references and payloads that add contents to a prim.
    fn references(&self, prim: &Prim) -> Vec<Reference> {
        let mut result = Vec::new();
        for name in ["references", "payload"] {
            if let Some(value) = prim.fields.get(name) {
                // Damaged lists end early.
                let _ = self.read_references(*value, &mut result);
            }
        }
        result
    }

    fn read_references(&self, value: ValueRep, output: &mut Vec<Reference>) -> Result<(), String> {
        let mut reader = self.at(value.payload());
        let is_reference = match value.kind() {
            kind::REFERENCE_LIST => true,
            kind::PAYLOAD_LIST => false,
            kind::PAYLOAD => {
                output.push(self.read_reference(&mut reader, false)?);
                return Ok(());
            }
            _ => return Ok(()),
        };
        let [flags] = reader.array()?;
        // Explicit, added, prepended, appended, deleted, and ordered items.
        for (flag, used) in [(2, true), (4, true), (32, true), (64, true), (8, false)] {
            if flags & flag == 0 {
                continue;
            }
            for _ in 0..reader.u64()? {
                let reference = self.read_reference(&mut reader, is_reference)?;
                if used {
                    output.push(reference);
                }
            }
        }
        Ok(())
    }

    fn read_reference(
        &self,
        reader: &mut Reader<'_>,
        is_reference: bool,
    ) -> Result<Reference, String> {
        let asset = reader.u32()? as usize;
        let path = reader.u32()? as usize;
        if is_reference || self.version[1] >= 8 {
            // The offset and scale of the time line.
            reader.take(16)?;
        }
        if is_reference && reader.u64()? != 0 {
            return Err("References with custom data are not supported.".to_owned());
        }
        let asset = self
            .strings
            .get(asset)
            .and_then(|token| self.token(*token as usize))
            .unwrap_or_default();
        Ok(Reference {
            asset: asset.to_owned(),
            path: self.paths.get(path).cloned().unwrap_or_default(),
        })
    }
}

fn read_tokens(mut reader: Reader<'_>) -> Result<Vec<String>, String> {
    reader.u64()?;
    let size = reader.size()?;
    let data = decompress(reader.block()?, size)?;
    // Every token is terminated by a zero byte.
    let mut tokens: Vec<String> = data
        .split(|byte| *byte == 0)
        .map(|token| String::from_utf8_lossy(token).into_owned())
        .collect();
    tokens.pop();
    Ok(tokens)
}

/// Paths are stored as a tree in depth-first order. Every element tells by
/// its jump whether it has children and where its next sibling is.
fn read_paths(mut reader: Reader<'_>, tokens: &[String]) -> Result<Vec<String>, String> {
    let count = reader.size()?;
    let encoded = reader.size()?;
    let indices = reader.integers(encoded)?;
    let elements = reader.integers(encoded)?;
    let jumps = reader.integers(encoded)?;
    if count > encoded.saturating_mul(4).saturating_add(16) {
        return Err(damaged());
    }
    let mut paths = vec![String::new(); count];
    let mut visited = vec![false; encoded];
    let mut pending = vec![(0usize, None::<String>)];
    let mut total = 0usize;
    while let Some((mut index, mut parent)) = pending.pop() {
        while index < encoded && !std::mem::replace(&mut visited[index], true) {
            let path = match &parent {
                None => "/".to_owned(),
                Some(parent) => {
                    let element = elements[index];
                    let token = tokens
                        .get(element.unsigned_abs() as usize)
                        .ok_or_else(damaged)?;
                    if element < 0 {
                        format!("{parent}.{token}")
                    } else if parent == "/" {
                        format!("/{token}")
                    } else {
                        format!("{parent}/{token}")
                    }
                }
            };
            total = total.saturating_add(path.len());
            if total > MAX_LAYER_BYTES as usize {
                return Err(damaged());
            }
            let slot = usize::try_from(indices[index]).map_err(|_| damaged())?;
            *paths.get_mut(slot).ok_or_else(damaged)? = path.clone();
            let jump = jumps[index];
            if jump > 0 {
                pending.push((index.saturating_add(jump as usize), parent.clone()));
            }
            match jump {
                -2 => break,
                // The next element is a sibling.
                0 => {}
                _ => parent = Some(path),
            }
            index += 1;
        }
    }
    Ok(paths)
}

fn read_scalars(reader: &mut Reader<'_>, scalar: u8, count: usize) -> Result<Vec<f64>, String> {
    let size = match scalar {
        kind::BOOL | kind::UCHAR => 1,
        kind::HALF => 2,
        kind::INT | kind::UINT | kind::FLOAT => 4,
        kind::INT64 | kind::UINT64 | kind::DOUBLE => 8,
        _ => return Err("Unsupported USD value type.".to_owned()),
    };
    let data = reader.take(count.checked_mul(size).ok_or_else(damaged)?)?;
    Ok(data
        .chunks_exact(size)
        .map(|bytes| {
            let mut value = [0; 8];
            value[..size].copy_from_slice(bytes);
            let bits = u64::from_le_bytes(value);
            match scalar {
                kind::HALF => half(bits as u16),
                kind::INT => f64::from(bits as u32 as i32),
                kind::FLOAT => f64::from(f32::from_bits(bits as u32)),
                kind::DOUBLE => f64::from_bits(bits),
                kind::INT64 => bits as i64 as f64,
                _ => bits as f64,
            }
        })
        .collect())
}

fn half(bits: u16) -> f64 {
    let sign = if bits >> 15 == 0 { 1.0 } else { -1.0 };
    let exponent = i32::from(bits >> 10 & 0x1F);
    let fraction = f64::from(bits & 0x3FF) / 1024.0;
    sign * match exponent {
        0 => fraction * 2f64.powi(-14),
        31 if fraction == 0.0 => f64::INFINITY,
        31 => f64::NAN,
        _ => (1.0 + fraction) * 2f64.powi(exponent - 15),
    }
}

// ---------------------------------------------------------------------------
// Scene
// ---------------------------------------------------------------------------

/// How a prim comes into the scene.
#[derive(Clone, Copy)]
enum Origin {
    Child,
    /// Through a reference of a prim without a transformation.
    Referenced,
    /// Through a reference of a prim whose transformation replaces its own.
    Placed(DMat4),
}

struct Scene {
    welder: MeshWelder,
    prims: usize,
    triangles: usize,
    problem: Option<String>,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The USD file is empty.".to_owned());
    }
    load(
        BTreeMap::from([(String::new(), Layer::parse(bytes.to_vec())?)]),
        "",
    )
}

pub fn parse_package(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The USDZ file is empty.".to_owned());
    }
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|error| format!("Failed to open the USDZ package: {error}"))?;
    let mut layers = BTreeMap::new();
    let mut root = None;
    let mut problem = None;
    let mut budget = MAX_LAYER_BYTES;
    for index in 0..archive.len() {
        let mut file = archive
            .by_index(index)
            .map_err(|error| format!("Failed to read the USDZ package: {error}"))?;
        let name = file
            .name()
            .map_err(|error| format!("Failed to read the USDZ package: {error}"))?
            .into_owned();
        let lower = name.to_ascii_lowercase();
        if ![".usdc", ".usd", ".usda"]
            .iter()
            .any(|extension| lower.ends_with(extension))
        {
            continue;
        }
        let mut data = Vec::new();
        file.by_ref()
            .take(budget)
            .read_to_end(&mut data)
            .map_err(|error| format!("Failed to read '{name}': {error}"))?;
        budget -= data.len() as u64;
        // The first layer is the root of the scene.
        let is_root = root.is_none();
        root.get_or_insert_with(|| name.clone());
        match Layer::parse(data) {
            Ok(layer) => {
                layers.insert(name, layer);
            }
            Err(error) if is_root => problem = Some(error),
            Err(_) => {}
        }
    }
    if let Some(problem) = problem {
        return Err(problem);
    }
    let root = root.ok_or_else(|| "The USDZ package does not contain a scene.".to_owned())?;
    load(layers, &root)
}

fn load(layers: BTreeMap<String, Layer>, root: &str) -> Result<RawMesh, String> {
    let layer = layers.get(root).ok_or_else(damaged)?;
    let (mut unit, mut y_up) = (0.01, true);
    if let Some(settings) = layer.prims.get("/") {
        let field = |name: &str| settings.fields.get(name).copied();
        if let Some(value) = field("metersPerUnit").and_then(|value| layer.numbers(value)) {
            unit = value[0];
        }
        if let Some(axis) = field("upAxis").and_then(|value| layer.as_token(value)) {
            y_up = axis != "Z";
        }
    }
    if !unit.is_finite() || unit <= 0.0 {
        return Err("The USD layer has an invalid unit.".to_owned());
    }
    let mut transform = DMat4::from_scale(DVec3::splat(unit * 1000.0));
    if y_up {
        transform *= DMat4::from_rotation_x(std::f64::consts::FRAC_PI_2);
    }
    let mut scene = Scene {
        welder: MeshWelder::new(),
        prims: 0,
        triangles: 0,
        problem: None,
    };
    scene.visit(&layers, root, "/", transform, Origin::Child, 0)?;
    let mesh = scene.welder.finish();
    if mesh.is_empty() {
        return Err(scene
            .problem
            .unwrap_or_else(|| "The USD file does not contain any mesh geometry.".to_owned()));
    }
    Ok(mesh)
}

impl Scene {
    /// Adds a prim, everything below it, and everything it refers to.
    fn visit(
        &mut self,
        layers: &BTreeMap<String, Layer>,
        layer_name: &str,
        path: &str,
        parent: DMat4,
        origin: Origin,
        depth: usize,
    ) -> Result<(), String> {
        let Some(layer) = layers.get(layer_name) else {
            return Ok(());
        };
        let Some(prim) = layer.prims.get(path) else {
            return Ok(());
        };
        self.prims += 1;
        if depth > MAX_DEPTH || self.prims > MAX_PRIMS {
            return Err("The USD scene is nested too deeply.".to_owned());
        }
        let field = |name: &str| prim.fields.get(name).copied();
        let token = |name: &str| {
            layer
                .attribute(prim, name)
                .and_then(|value| layer.as_token(value))
        };
        let number = |value: ValueRep| layer.numbers(value).and_then(|v| v.first().copied());
        // Classes are templates that are only used through references.
        if field("active").and_then(number) == Some(0.0)
            || (matches!(origin, Origin::Child) && field("specifier").and_then(number) == Some(2.0))
            || token("visibility") == Some("invisible")
            || matches!(token("purpose"), Some("guide" | "proxy"))
        {
            return Ok(());
        }
        let (local, reset) = local_transform(layer, prim);
        let has_transform = prim.attributes.contains_key("xformOpOrder");
        let transform = match origin {
            Origin::Placed(transform) => transform,
            _ if reset => local,
            _ => parent * local,
        };
        let type_name = field("typeName").and_then(|value| layer.as_token(value));
        if type_name == Some("PointInstancer") {
            // Its children are prototypes, not visible objects.
            self.problem = Some("USD point instancers are not supported.".to_owned());
            return Ok(());
        }
        self.shape(layer, prim, type_name.unwrap_or_default(), transform)?;

        for reference in layer.references(prim) {
            let target = if reference.asset.is_empty() {
                Some(layer_name.to_owned())
            } else {
                resolve(layers, layer_name, &reference.asset)
            };
            let Some(target) = target else {
                self.problem = Some(format!(
                    "The USD scene refers to the missing file '{}'.",
                    reference.asset
                ));
                continue;
            };
            let source = if reference.path.len() > 1 {
                reference.path
            } else {
                let Some(default) = default_prim(&layers[&target]) else {
                    continue;
                };
                default
            };
            if target == layer_name && path.starts_with(&source) {
                continue;
            }
            let origin = if has_transform {
                Origin::Placed(transform)
            } else {
                Origin::Referenced
            };
            self.visit(layers, &target, &source, transform, origin, depth + 1)?;
        }
        for child in &prim.children {
            self.visit(
                layers,
                layer_name,
                child,
                transform,
                Origin::Child,
                depth + 1,
            )?;
        }
        Ok(())
    }

    fn shape(
        &mut self,
        layer: &Layer,
        prim: &Prim,
        type_name: &str,
        transform: DMat4,
    ) -> Result<(), String> {
        let number = |name: &str, default: f64| {
            layer
                .attribute(prim, name)
                .and_then(|value| layer.numbers(value))
                .and_then(|values| values.first().copied())
                .unwrap_or(default)
        };
        let (radius, height) = (number("radius", 1.0), number("height", 2.0));
        // Outlines of round shapes as (radius, height) pairs.
        let outline: Vec<(f64, f64)> = match type_name {
            "Mesh" => return self.mesh(layer, prim, transform),
            "Cube" => {
                let half = number("size", 2.0) / 2.0;
                return self.cube(half, transform);
            }
            "Sphere" => {
                let radius = number("radius", 1.0);
                arc(radius, 0.0, -1.0, 1.0)
            }
            "Cylinder" => vec![
                (0.0, -height / 2.0),
                (radius, -height / 2.0),
                (radius, height / 2.0),
                (0.0, height / 2.0),
            ],
            "Cone" => vec![
                (0.0, -height / 2.0),
                (radius, -height / 2.0),
                (0.0, height / 2.0),
            ],
            "Capsule" => {
                let radius = number("radius", 0.5);
                let half = number("height", 1.0) / 2.0;
                let mut outline = arc(radius, -half, -1.0, 0.0);
                outline.extend(arc(radius, half, 0.0, 1.0));
                outline
            }
            _ => return Ok(()),
        };
        let axis = layer
            .attribute(prim, "axis")
            .and_then(|value| layer.as_token(value));
        let turn = match axis {
            Some("X") => DMat4::from_rotation_y(std::f64::consts::FRAC_PI_2),
            Some("Y") => DMat4::from_rotation_x(-std::f64::consts::FRAC_PI_2),
            _ => DMat4::IDENTITY,
        };
        let transform = transform * turn;
        let point = |(radius, height): (f64, f64), segment: usize| {
            let turn = (segment % ROUND_SEGMENTS) as f64 / ROUND_SEGMENTS as f64;
            let (sin, cos) = (turn * std::f64::consts::TAU).sin_cos();
            DVec3::new(radius * cos, radius * sin, height)
        };
        for pair in outline.windows(2) {
            for segment in 0..ROUND_SEGMENTS {
                let [a, b] = [point(pair[0], segment), point(pair[0], segment + 1)];
                let [d, c] = [point(pair[1], segment), point(pair[1], segment + 1)];
                if pair[0].0 > 0.0 {
                    self.add([a, b, c], transform)?;
                }
                if pair[1].0 > 0.0 {
                    self.add([a, c, d], transform)?;
                }
            }
        }
        Ok(())
    }

    fn cube(&mut self, half: f64, transform: DMat4) -> Result<(), String> {
        for axis in 0..3 {
            for side in [-1.0, 1.0] {
                let corner = |u: f64, v: f64| {
                    let mut point = DVec3::ZERO;
                    point[axis] = side;
                    point[(axis + 1) % 3] = u * side;
                    point[(axis + 2) % 3] = v;
                    point * half
                };
                let [a, b] = [corner(-1.0, -1.0), corner(1.0, -1.0)];
                let [c, d] = [corner(1.0, 1.0), corner(-1.0, 1.0)];
                self.add([a, b, c], transform)?;
                self.add([a, c, d], transform)?;
            }
        }
        Ok(())
    }

    fn mesh(&mut self, layer: &Layer, prim: &Prim, transform: DMat4) -> Result<(), String> {
        let array = |name: &str| -> Result<Vec<f64>, String> {
            layer
                .attribute(prim, name)
                .map_or_else(|| Ok(Vec::new()), |value| layer.array(value))
        };
        let points: Vec<DVec3> = array("points")?
            .as_chunks::<3>()
            .0
            .iter()
            .map(|point| DVec3::from(*point))
            .collect();
        let counts = array("faceVertexCounts")?;
        let indices = array("faceVertexIndices")?;
        let holes = array("holeIndices")?;
        let left_handed = layer
            .attribute(prim, "orientation")
            .and_then(|value| layer.as_token(value))
            == Some("leftHanded");
        let mut start = 0usize;
        for (face, count) in counts.iter().enumerate() {
            let end = start.saturating_add(count.max(0.0) as usize);
            let corners = indices
                .get(start..end)
                .ok_or_else(|| "A USD mesh has too few face indices.".to_owned())?
                .iter()
                .map(|index| {
                    (*index >= 0.0)
                        .then(|| points.get(*index as usize).copied())
                        .flatten()
                        .ok_or_else(|| "A USD mesh index is out of range.".to_owned())
                })
                .collect::<Result<Vec<_>, _>>()?;
            start = end;
            if holes.contains(&(face as f64)) {
                continue;
            }
            for index in 2..corners.len() {
                let mut triangle = [corners[0], corners[index - 1], corners[index]];
                if left_handed {
                    triangle.swap(1, 2);
                }
                self.add(triangle, transform)?;
            }
        }
        Ok(())
    }

    fn add(&mut self, triangle: [DVec3; 3], transform: DMat4) -> Result<(), String> {
        self.triangles += 1;
        if self.triangles > MAX_TRIANGLES {
            return Err("The USD scene is too large.".to_owned());
        }
        let mut triangle = triangle.map(|point| transform.transform_point3(point).as_vec3());
        if transform.determinant() < 0.0 {
            triangle.swap(1, 2);
        }
        self.welder.add_triangle(triangle)
    }
}

/// Part of a circle outline, from the relative height `low` to `high`.
fn arc(radius: f64, center: f64, low: f64, high: f64) -> Vec<(f64, f64)> {
    let steps = ((high - low) * ROUND_SEGMENTS as f64 / 4.0) as usize;
    (0..=steps)
        .map(|step| {
            let turn = low + (high - low) * step as f64 / steps as f64;
            let (sin, cos) = (turn * std::f64::consts::FRAC_PI_2).sin_cos();
            // The poles are exact, so that no tiny triangles remain.
            let cos = if turn.abs() == 1.0 { 0.0 } else { cos };
            (radius * cos, center + radius * sin)
        })
        .collect()
}

fn default_prim(layer: &Layer) -> Option<String> {
    let root = layer.prims.get("/")?;
    root.fields
        .get("defaultPrim")
        .and_then(|value| layer.as_token(*value))
        .map(|name| format!("/{}", name.trim_start_matches('/')))
        .or_else(|| root.children.first().cloned())
}

/// Finds an asset relative to the layer that refers to it.
fn resolve(layers: &BTreeMap<String, Layer>, from: &str, asset: &str) -> Option<String> {
    let mut parts: Vec<&str> = from.split('/').collect();
    parts.pop();
    for part in asset.split('/') {
        match part {
            "." | "" => {}
            ".." => {
                parts.pop();
            }
            _ => parts.push(part),
        }
    }
    let path = parts.join("/");
    layers.contains_key(&path).then_some(path)
}

/// The combined transformation operations of a prim, and whether they replace
/// those of its parents.
fn local_transform(layer: &Layer, prim: &Prim) -> (DMat4, bool) {
    let mut result = DMat4::IDENTITY;
    let mut reset = false;
    let order = layer
        .attribute(prim, "xformOpOrder")
        .map(|value| layer.token_array(value))
        .unwrap_or_default();
    for name in order {
        if name == "!resetXformStack!" {
            result = DMat4::IDENTITY;
            reset = true;
            continue;
        }
        let (name, inverted) = match name.strip_prefix("!invert!") {
            Some(name) => (name, true),
            None => (name, false),
        };
        let operation = layer
            .attribute(prim, name)
            .and_then(|value| layer.numbers(value))
            .and_then(|values| operation(name, &values));
        if let Some(matrix) = operation.filter(|matrix| matrix.is_finite()) {
            result *= if inverted { matrix.inverse() } else { matrix };
        }
    }
    (result, reset)
}

fn operation(name: &str, values: &[f64]) -> Option<DMat4> {
    let kind = name.strip_prefix("xformOp:")?.split(':').next()?;
    let vector = || values.first_chunk::<3>().map(|v| DVec3::from(*v));
    let rotation = |axis: u8, degrees: f64| {
        let angle = degrees.to_radians();
        match axis {
            b'X' => DMat4::from_rotation_x(angle),
            b'Y' => DMat4::from_rotation_y(angle),
            _ => DMat4::from_rotation_z(angle),
        }
    };
    Some(match kind {
        "translate" => DMat4::from_translation(vector()?),
        "scale" => DMat4::from_scale(vector()?),
        "orient" => {
            // The real part is stored last.
            DMat4::from_quat(DQuat::from_array(*values.first_chunk::<4>()?).normalize())
        }
        // Matrices are made for row vectors, so rows become columns.
        "transform" => DMat4::from_cols_array(values.first_chunk::<16>()?),
        _ => {
            let axes = kind.strip_prefix("rotate")?.as_bytes();
            if axes.len() == 1 {
                rotation(axes[0], *values.first()?)
            } else {
                // The first named axis is applied first.
                let angles = vector()?;
                axes.iter().fold(DMat4::IDENTITY, |matrix, axis| {
                    let angle = angles[usize::from(axis.wrapping_sub(b'X')).min(2)];
                    rotation(*axis, angle) * matrix
                })
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_usdc_file() {
        let bytes = std::fs::read("tests/fixtures/example.usdc").unwrap();
        assert!(!parse(&bytes).unwrap().triangles.is_empty());
    }

    #[test]
    fn parses_example_usdz_file() {
        let bytes = std::fs::read("tests/fixtures/example.usdz").unwrap();
        assert!(!parse_package(&bytes).unwrap().triangles.is_empty());
    }

    #[test]
    fn decompresses_lz4_blocks() {
        // "abcd", 8 bytes repeated from 4 bytes back, then "xyz".
        let block = b"\x00\x44abcd\x04\x00\x30xyz";
        assert_eq!(decompress(block, 100).unwrap(), b"abcdabcdabcdxyz");
        assert!(decompress(block, 8).is_err());
        assert!(decompress(b"\x00\x44abcd\x09\x00\x30xyz", 100).is_err());
        assert!(decompress(b"", 100).is_err());
    }

    #[test]
    fn decodes_integer_differences() {
        // Common difference 1; the codes are common, i8, i16, and i32.
        let mut raw = 1i32.to_le_bytes().to_vec();
        raw.push(0b1110_0100);
        raw.push(-3i8 as u8);
        raw.extend(300i16.to_le_bytes());
        raw.extend(70_000i32.to_le_bytes());
        let mut block = vec![0, (raw.len() as u8) << 4];
        block.extend(&raw);
        assert_eq!(
            decode_integers(&block, 4, false).unwrap(),
            [1, -2, 298, 70_298]
        );
        assert!(decode_integers(&block, 1 << 40, false).is_err());
    }

    #[test]
    fn combines_transform_operations() {
        let point = |name: &str, values: &[f64]| {
            operation(name, values)
                .unwrap()
                .transform_point3(DVec3::new(1.0, 0.0, 0.0))
        };
        let near = |a: DVec3, b: [f64; 3]| a.distance(DVec3::from(b)) < 1.0e-9;
        assert!(near(point("xformOp:rotateZ", &[90.0]), [0.0, 1.0, 0.0]));
        assert!(near(
            point("xformOp:rotateXYZ:extra", &[90.0, 0.0, 90.0]),
            [0.0, 1.0, 0.0]
        ));
        assert!(near(
            point("xformOp:rotateZYX", &[90.0, 0.0, 90.0]),
            [0.0, 0.0, 1.0]
        ));
        let mut matrix = [0.0; 16];
        for (index, value) in [(0, 2.0), (5, 1.0), (10, 1.0), (15, 1.0), (13, 7.0)] {
            matrix[index] = value;
        }
        assert!(near(point("xformOp:transform", &matrix), [2.0, 7.0, 0.0]));
        assert!(operation("primvars:other", &[1.0]).is_none());
    }

    #[test]
    fn converts_half_floats() {
        assert_eq!(half(0x3C00), 1.0);
        assert_eq!(half(0xC100), -2.5);
        assert_eq!(half(0), 0.0);
    }

    #[test]
    fn rejects_invalid_usd_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"#usda 1.0\n").unwrap_err().contains("USDA"));
        assert!(parse(b"PXR-USDC\0\x08\0\0\0\0\0\0").is_err());
        assert!(parse_package(b"").is_err());
        assert!(parse_package(b"not a zip archive").is_err());
        let bytes = std::fs::read("tests/fixtures/example.usdc").unwrap();
        assert!(parse(&bytes[..bytes.len() / 2]).is_err());
    }
}
