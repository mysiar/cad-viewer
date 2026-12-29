//! AutoCAD DWG loader.
//!
//! Reads the R13–R2018+ binary drawing containers, walks the object map, and
//! extracts model space geometry: 3D solids and regions (embedded ACIS data),
//! 3D faces, meshes, filled solids, and wireframe curves. Block references and
//! dimensions are expanded. Text, hatches, and other annotations are ignored.

use super::acis::{self, Triangle};
use super::drawing::{
    arc_angles, bulged_points, grid_triangles, interpolate, object_axes, quad, spline_points,
    Insert, Output, MAX_BLOCK_DEPTH,
};
use crate::mesh::{MeshWelder, RawMesh};
use glam::{DAffine3, DVec2, DVec3};
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;

const SPLINE: u16 = 36;
const LIGHT_POLYLINE: u16 = 77;
const MAX_SECTION_BYTES: usize = 1 << 30;
const TRUNCATED: &str = "The DWG file is truncated or corrupted.";

fn truncated() -> String {
    TRUNCATED.to_owned()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Version {
    R13,
    R14,
    R2000,
    R2004,
    R2007,
    R2010,
    R2013,
    R2018,
}

// ---------------------------------------------------------------------------
// Byte helpers
// ---------------------------------------------------------------------------

fn array<const N: usize>(data: &[u8], offset: usize) -> Result<[u8; N], String> {
    offset
        .checked_add(N)
        .and_then(|end| data.get(offset..end))
        .and_then(|bytes| bytes.try_into().ok())
        .ok_or_else(truncated)
}

fn read_i32(data: &[u8], offset: usize) -> Result<i32, String> {
    array(data, offset).map(i32::from_le_bytes)
}

fn read_i64(data: &[u8], offset: usize) -> Result<i64, String> {
    array(data, offset).map(i64::from_le_bytes)
}

fn read_size(data: &[u8], offset: usize) -> Result<usize, String> {
    to_size(i64::from(read_i32(data, offset)?))
}

fn read_size64(data: &[u8], offset: usize) -> Result<usize, String> {
    to_size(read_i64(data, offset)?)
}

fn to_size(value: i64) -> Result<usize, String> {
    usize::try_from(value)
        .ok()
        .filter(|size| *size <= MAX_SECTION_BYTES)
        .ok_or_else(truncated)
}

fn slice(data: &[u8], offset: usize, len: usize) -> Result<&[u8], String> {
    offset
        .checked_add(len)
        .and_then(|end| data.get(offset..end))
        .ok_or_else(truncated)
}

struct ByteReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl ByteReader<'_> {
    fn next(&mut self) -> Result<usize, String> {
        let value = *self.data.get(self.pos).ok_or_else(truncated)?;
        self.pos += 1;
        Ok(usize::from(value))
    }
}

/// Appends `length` bytes starting `distance` bytes before the end.
fn copy_back(output: &mut Vec<u8>, distance: usize, length: usize) -> Result<(), String> {
    let start = output.len().checked_sub(distance).ok_or_else(truncated)?;
    if distance == 0 || output.len() + length > MAX_SECTION_BYTES {
        return Err(truncated());
    }
    for index in start..start + length {
        output.push(output[index]);
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Containers
// ---------------------------------------------------------------------------

/// The logical sections needed to read objects.
struct Sections {
    /// Object records; object map offsets are relative to its start.
    objects: Vec<u8>,
    object_map: Vec<u8>,
    /// Names the types of entities that are not built in.
    classes: Vec<u8>,
    /// ACIS data stored outside of the objects since R2013.
    data_store: Vec<u8>,
}

impl Sections {
    fn from_named(mut sections: HashMap<String, Vec<u8>>) -> Result<Self, String> {
        let mut take = |name: &str| sections.remove(name);
        Ok(Self {
            objects: take("AcDb:AcDbObjects")
                .ok_or_else(|| "The DWG file does not contain an object section.".to_owned())?,
            object_map: take("AcDb:Handles")
                .ok_or_else(|| "The DWG file does not contain an object map.".to_owned())?,
            classes: take("AcDb:Classes").unwrap_or_default(),
            data_store: take("AcDb:AcDsPrototype_1b").unwrap_or_default(),
        })
    }
}

/// R13 to R2000 files store plain sections listed in the header.
fn read_plain_sections(data: &[u8]) -> Result<Sections, String> {
    let count = read_size(data, 0x15)?.min(16);
    let mut located = [&data[..0]; 3];
    for index in 0..count {
        let record = 0x19 + index * 9;
        let number = usize::from(array::<1>(data, record)?[0]);
        if let Some(section) = located.get_mut(number) {
            *section = slice(
                data,
                read_size(data, record + 1)?,
                read_size(data, record + 5)?,
            )?;
        }
    }
    Ok(Sections {
        objects: data.to_vec(),
        object_map: located[2].to_vec(),
        classes: located[1].to_vec(),
        data_store: Vec::new(),
    })
}

/// Decompresses the LZ77 variant used since R2004.
fn decompress_r2004(data: &[u8], expected: usize) -> Result<Vec<u8>, String> {
    fn literal_length(reader: &mut ByteReader<'_>, opcode: &mut usize) -> Result<usize, String> {
        let byte = reader.next()?;
        *opcode = 0;
        match byte {
            0 => Ok(long_length(reader, 0x0F)? + 3),
            1..=0x0F => Ok(byte + 3),
            _ => {
                *opcode = byte;
                Ok(0)
            }
        }
    }
    fn long_length(reader: &mut ByteReader<'_>, base: usize) -> Result<usize, String> {
        let mut total = base;
        loop {
            match reader.next()? {
                0 => total += 0xFF,
                byte => return Ok(total + byte),
            }
        }
    }

    let mut reader = ByteReader { data, pos: 0 };
    let mut output = Vec::with_capacity(expected);
    let mut opcode = 0;
    let mut literals = literal_length(&mut reader, &mut opcode)?;
    loop {
        output.extend_from_slice(slice(data, reader.pos, literals)?);
        reader.pos += literals;
        if output.len() >= expected {
            break;
        }
        if opcode == 0 {
            opcode = reader.next()?;
        }
        let (length, distance, trailing) = if opcode >= 0x40 {
            let next = reader.next()?;
            let distance = (next << 2) | ((opcode & 0x0C) >> 2);
            ((opcode >> 4) - 1, distance, opcode & 3)
        } else {
            let (length, base) = match opcode {
                0x21..=0x3F => (opcode - 0x1E, 0),
                0x20 => (compressed_length(&mut reader)? + 0x21, 0),
                0x12..=0x1F => ((opcode & 0x07) + 2, 0x3FFF + ((opcode & 8) << 11)),
                0x10 => (compressed_length(&mut reader)? + 9, 0x3FFF),
                0x11 => break,
                _ => return Err(truncated()),
            };
            let first = reader.next()?;
            let second = reader.next()?;
            (length, base + ((first >> 2) | (second << 6)), first & 3)
        };
        copy_back(&mut output, distance + 1, length)?;
        literals = if trailing != 0 {
            opcode = 0;
            trailing
        } else {
            literal_length(&mut reader, &mut opcode)?
        };
    }
    fn compressed_length(reader: &mut ByteReader<'_>) -> Result<usize, String> {
        long_length(reader, 0)
    }
    Ok(output)
}

fn read_r2004_sections(data: &[u8]) -> Result<Sections, String> {
    const DATA_START: usize = 0x100;
    let mut header = slice(data, 0x80, 0x6C)?.to_vec();
    let mut seed = 1u32;
    for byte in &mut header {
        seed = seed.wrapping_mul(0x0003_43FD).wrapping_add(0x0026_9EC3);
        *byte ^= (seed >> 16) as u8;
    }
    if !header.starts_with(b"AcFssFcAJMB") {
        return Err("The DWG file header is corrupted.".to_owned());
    }
    let map_address = read_size64(&header, 0x54)?;
    let section_map_id = read_i32(&header, 0x5C)?;

    let system_page = |address: usize| -> Result<Vec<u8>, String> {
        let size = read_size(data, address + 4)?;
        let compressed = read_size(data, address + 8)?;
        let body = slice(data, address + 20, compressed)?;
        if read_i32(data, address + 12)? == 2 {
            decompress_r2004(body, size)
        } else {
            Ok(body.to_vec())
        }
    };

    let page_map = system_page(map_address + DATA_START)?;
    let mut pages = HashMap::new();
    let mut address = DATA_START;
    let mut pos = 0;
    while pos + 8 <= page_map.len() {
        let id = read_i32(&page_map, pos)?;
        let size = read_size(&page_map, pos + 4)?;
        pages.insert(id, address);
        address = address.checked_add(size).ok_or_else(truncated)?;
        // Gaps carry four additional tree links.
        pos += if id < 0 { 24 } else { 8 };
    }
    let page_address = |id: i32| pages.get(&id).copied().ok_or_else(truncated);

    let section_map = system_page(page_address(section_map_id)?)?;
    let mut sections = HashMap::new();
    let mut pos = 20;
    for _ in 0..read_size(&section_map, 0)? {
        let size = read_size64(&section_map, pos)?;
        let page_count = read_size(&section_map, pos + 8)?;
        let page_size = read_size(&section_map, pos + 12)?;
        let compressed = read_i32(&section_map, pos + 20)? == 2;
        let encrypted = read_i32(&section_map, pos + 28)? == 1;
        let name = slice(&section_map, pos + 32, 64)?;
        let name_len = name.iter().position(|byte| *byte == 0).unwrap_or(64);
        let name = String::from_utf8_lossy(&name[..name_len]).into_owned();
        pos += 96;
        let mut content = vec![0; size];
        let wanted = !encrypted && is_needed_section(&name);
        for _ in 0..page_count {
            let id = read_i32(&section_map, pos)?;
            let start = read_size64(&section_map, pos + 8)?;
            pos += 16;
            if !wanted {
                continue;
            }
            let address = page_address(id)?;
            let mask = 0x4164_536B ^ address as u32;
            let length = read_i32(data, address + 8)? as u32 ^ mask;
            let body = slice(data, address + 32, length as usize)?;
            let page = if compressed {
                decompress_r2004(body, page_size)?
            } else {
                body.to_vec()
            };
            store_page(&mut content, start, &page);
        }
        if wanted {
            sections.insert(name, content);
        }
    }
    Sections::from_named(sections)
}

fn is_needed_section(name: &str) -> bool {
    matches!(
        name,
        "AcDb:AcDbObjects" | "AcDb:Handles" | "AcDb:Classes" | "AcDb:AcDsPrototype_1b"
    )
}

fn store_page(content: &mut [u8], start: usize, page: &[u8]) {
    if let Some(target) = content.get_mut(start..) {
        let length = target.len().min(page.len());
        target[..length].copy_from_slice(&page[..length]);
    }
}

/// Extracts the payload of interleaved Reed-Solomon blocks. The code is
/// systematic, so intact files need no error correction.
fn deinterleave(data: &[u8], offset: usize, size: usize, block: usize) -> Result<Vec<u8>, String> {
    let blocks = size.div_ceil(block).max(1);
    let source = slice(data, offset, blocks * block)?;
    let mut output: Vec<u8> = (0..blocks)
        .flat_map(|first| source.iter().skip(first).step_by(blocks).copied())
        .collect();
    output.truncate(size);
    Ok(output)
}

/// Appends literals in the shuffled order written by R2007: 32-byte groups are
/// reversed in 8-byte words and the remainder is stored in reversed chunks.
fn copy_shuffled(output: &mut Vec<u8>, source: &[u8]) {
    // Chunk sizes (from the end of the source) for the remaining 0..=31 bytes.
    // Sizes 2 and 3 are byte-reversed and 16 swaps its halves.
    const CHUNKS: [&[usize]; 32] = [
        &[],
        &[1],
        &[2],
        &[3],
        &[4],
        &[1, 4],
        &[1, 4, 1],
        &[2, 4, 1],
        &[8],
        &[1, 8],
        &[1, 8, 1],
        &[2, 8, 1],
        &[4, 8],
        &[1, 4, 8],
        &[1, 4, 8, 1],
        &[2, 4, 8, 1],
        &[16],
        &[8, 1, 8],
        &[1, 16, 1],
        &[3, 16],
        &[4, 16],
        &[1, 4, 16],
        &[2, 4, 16],
        &[3, 4, 16],
        &[8, 16],
        &[8, 1, 16],
        &[1, 8, 1, 16],
        &[2, 8, 1, 16],
        &[4, 8, 16],
        &[1, 4, 8, 16],
        &[2, 4, 8, 16],
        &[1, 4, 8, 16, 2],
    ];
    let mut push = |chunk: &[u8]| match chunk.len() {
        2 | 3 => output.extend(chunk.iter().rev()),
        16 => {
            output.extend_from_slice(&chunk[8..]);
            output.extend_from_slice(&chunk[..8]);
        }
        _ => output.extend_from_slice(chunk),
    };
    let (groups, rest) = source.as_chunks::<32>();
    for group in groups {
        push(&group[16..]);
        push(&group[..16]);
    }
    let mut end = rest.len();
    for &size in CHUNKS[rest.len()] {
        push(&rest[end - size..end]);
        end -= size;
    }
}

/// Decompresses the LZ77 variant used only by R2007.
fn decompress_r2007(data: &[u8], expected: usize) -> Result<Vec<u8>, String> {
    /// Returns (length, distance) and updates the opcode.
    fn instruction(
        reader: &mut ByteReader<'_>,
        opcode: &mut usize,
    ) -> Result<(usize, usize), String> {
        let current = *opcode;
        match current >> 4 {
            0 => {
                let low = reader.next()?;
                *opcode = reader.next()?;
                let length = (current & 0x0F) + 0x13 + ((*opcode >> 3) & 0x10);
                Ok((length, ((*opcode & 0x78) << 5) + 1 + low))
            }
            1 => {
                let low = reader.next()?;
                *opcode = reader.next()?;
                Ok(((current & 0x0F) + 3, ((*opcode & 0xF8) << 5) + 1 + low))
            }
            2 => {
                let distance = reader.next()? | (reader.next()? << 8);
                let length = current & 7;
                if current & 8 == 0 {
                    *opcode = reader.next()?;
                    Ok(((*opcode & 0xF8) + length, distance))
                } else {
                    let middle = reader.next()? << 3;
                    *opcode = reader.next()?;
                    let length = ((*opcode & 0xF8) << 8) + length + middle + 0x100;
                    Ok((length, distance + 1))
                }
            }
            high => {
                *opcode = reader.next()?;
                Ok((high, (current & 0x0F) + ((*opcode & 0xF8) << 1) + 1))
            }
        }
    }

    let mut reader = ByteReader { data, pos: 0 };
    let mut output = Vec::with_capacity(expected);
    let mut opcode = reader.next()?;
    let mut length = 0;
    if opcode & 0xF0 == 0x20 {
        reader.pos += 2;
        length = reader.next()? & 7;
    }
    while reader.pos < data.len() && output.len() < expected {
        if length == 0 {
            length = opcode + 8;
            if length == 0x17 {
                let mut extra = reader.next()?;
                length += extra;
                if extra == 0xFF {
                    loop {
                        extra = reader.next()? | (reader.next()? << 8);
                        length += extra;
                        if extra != 0xFFFF {
                            break;
                        }
                    }
                }
            }
        }
        copy_shuffled(&mut output, slice(data, reader.pos, length)?);
        reader.pos += length;
        if reader.pos >= data.len() {
            break;
        }
        opcode = reader.next()?;
        loop {
            let (count, distance) = instruction(&mut reader, &mut opcode)?;
            copy_back(&mut output, distance, count)?;
            length = opcode & 7;
            if length != 0 || reader.pos >= data.len() {
                break;
            }
            opcode = reader.next()?;
            if opcode >> 4 == 0 {
                break;
            }
            if opcode >> 4 == 15 {
                opcode &= 15;
            }
        }
    }
    Ok(output)
}

fn read_r2007_sections(data: &[u8]) -> Result<Sections, String> {
    const DATA_START: usize = 0x480;
    const SYSTEM_BLOCK: usize = 239;
    const DATA_BLOCK: usize = 251;

    let unpack = |bytes: Vec<u8>, compressed: usize, size: usize| {
        if compressed < size {
            decompress_r2007(slice(&bytes, 0, compressed)?, size)
        } else {
            Ok(bytes)
        }
    };
    let encoded_header = deinterleave(data, 0x80, 3 * SYSTEM_BLOCK, SYSTEM_BLOCK)?;
    let header_len = read_size(&encoded_header, 24)?;
    let header = decompress_r2007(slice(&encoded_header, 32, header_len)?, 0x110)?;
    let field = |index: usize| read_size64(&header, index * 8);

    let system_page = |offset: usize, compressed: usize, size: usize, repeat: usize| {
        let total = compressed
            .next_multiple_of(8)
            .checked_mul(repeat)
            .filter(|total| *total <= data.len())
            .ok_or_else(truncated)?;
        unpack(
            deinterleave(data, DATA_START + offset, total, SYSTEM_BLOCK)?,
            compressed,
            size,
        )
    };
    let page_map = system_page(field(7)?, field(10)?, field(11)?, field(3)?)?;
    let mut pages = HashMap::new();
    let mut offset = 0usize;
    for entry in page_map.as_chunks::<16>().0 {
        let size = read_size64(entry, 0)?;
        pages.insert(read_i64(entry, 8)?.unsigned_abs(), offset);
        offset = offset.checked_add(size).ok_or_else(truncated)?;
    }
    let page_offset = |id: usize| pages.get(&(id as u64)).copied().ok_or_else(truncated);

    let section_map = system_page(page_offset(field(24)?)?, field(22)?, field(25)?, field(27)?)?;
    let mut sections = HashMap::new();
    let mut pos = 0;
    while pos + 64 <= section_map.len() {
        let entry = |index: usize| read_i64(&section_map, pos + index * 8);
        let size = entry(0)?;
        let encrypted = entry(2)? == 1;
        let name_len = to_size(entry(4)?)?;
        let interleaved = entry(6)? == 4;
        let page_count = entry(7)?;
        pos += 64;
        let units: Vec<u16> = slice(&section_map, pos, name_len)?
            .as_chunks::<2>()
            .0
            .iter()
            .map(|unit| u16::from_le_bytes(*unit))
            .take_while(|unit| *unit != 0)
            .collect();
        let name = String::from_utf16_lossy(&units);
        pos += name_len;
        let wanted = !encrypted && is_needed_section(&name);
        let mut content = if wanted {
            vec![0; to_size(size)?]
        } else {
            Vec::new()
        };
        for _ in 0..page_count {
            // Also stops invalid page counts of skipped sections.
            slice(&section_map, pos, 56)?;
            let page = |index: usize| read_size64(&section_map, pos + index * 8);
            if wanted {
                let start = page(0)?;
                let (size, compressed) = (page(3)?, page(4)?);
                let address = DATA_START + page_offset(page(2)?)?;
                let bytes = if interleaved {
                    deinterleave(data, address, compressed.next_multiple_of(8), DATA_BLOCK)?
                } else {
                    slice(data, address, compressed)?.to_vec()
                };
                store_page(&mut content, start, &unpack(bytes, compressed, size)?);
            }
            pos += 56;
        }
        if wanted {
            sections.insert(name, content);
        }
    }
    Sections::from_named(sections)
}

// ---------------------------------------------------------------------------
// Bit stream
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct BitReader<'a> {
    data: &'a [u8],
    /// Position in bits.
    pos: usize,
    version: Version,
}

impl BitReader<'_> {
    fn bit(&mut self) -> Result<bool, String> {
        let byte = self.data.get(self.pos >> 3).ok_or_else(truncated)?;
        let value = byte >> (7 - (self.pos & 7)) & 1;
        self.pos += 1;
        Ok(value == 1)
    }

    fn bits2(&mut self) -> Result<u8, String> {
        Ok(u8::from(self.bit()?) << 1 | u8::from(self.bit()?))
    }

    fn byte(&mut self) -> Result<u8, String> {
        let index = self.pos >> 3;
        let shift = self.pos & 7;
        let first = *self.data.get(index).ok_or_else(truncated)?;
        self.pos += 8;
        if shift == 0 {
            return Ok(first);
        }
        let second = *self.data.get(index + 1).ok_or_else(truncated)?;
        Ok(first << shift | second >> (8 - shift))
    }

    fn bytes<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut output = [0; N];
        for byte in &mut output {
            *byte = self.byte()?;
        }
        Ok(output)
    }

    fn skip_bytes(&mut self, count: usize) -> Result<(), String> {
        self.pos = count
            .checked_mul(8)
            .and_then(|bits| self.pos.checked_add(bits))
            .filter(|pos| *pos <= self.data.len() * 8)
            .ok_or_else(truncated)?;
        Ok(())
    }

    fn raw_short(&mut self) -> Result<u16, String> {
        self.bytes().map(u16::from_le_bytes)
    }

    fn raw_long(&mut self) -> Result<u32, String> {
        self.bytes().map(u32::from_le_bytes)
    }

    fn raw_double(&mut self) -> Result<f64, String> {
        self.bytes().map(f64::from_le_bytes)
    }

    fn raw_point2(&mut self) -> Result<DVec2, String> {
        Ok(DVec2::new(self.raw_double()?, self.raw_double()?))
    }

    fn short(&mut self) -> Result<u16, String> {
        match self.bits2()? {
            0 => self.raw_short(),
            1 => self.byte().map(u16::from),
            2 => Ok(0),
            _ => Ok(256),
        }
    }

    fn long(&mut self) -> Result<u32, String> {
        match self.bits2()? {
            0 => self.raw_long(),
            1 => self.byte().map(u32::from),
            _ => Ok(0),
        }
    }

    /// A count of items that each need at least one bit.
    fn count(&mut self) -> Result<usize, String> {
        let count = self.long()? as usize;
        if count > self.data.len() * 8 - self.pos.min(self.data.len() * 8) {
            return Err(truncated());
        }
        Ok(count)
    }

    fn double(&mut self) -> Result<f64, String> {
        match self.bits2()? {
            0 => self.raw_double(),
            1 => Ok(1.0),
            _ => Ok(0.0),
        }
    }

    fn point3(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(self.double()?, self.double()?, self.double()?))
    }

    /// A double stored as a patch of a similar default value.
    fn default_double(&mut self, default: f64) -> Result<f64, String> {
        let mut bytes = default.to_le_bytes();
        match self.bits2()? {
            0 => return Ok(default),
            1 => bytes[..4].copy_from_slice(&self.bytes::<4>()?),
            2 => {
                bytes[4..6].copy_from_slice(&self.bytes::<2>()?);
                bytes[..4].copy_from_slice(&self.bytes::<4>()?);
            }
            _ => return self.raw_double(),
        }
        Ok(f64::from_le_bytes(bytes))
    }

    fn default_point3(&mut self, default: DVec3) -> Result<DVec3, String> {
        Ok(DVec3::new(
            self.default_double(default.x)?,
            self.default_double(default.y)?,
            self.default_double(default.z)?,
        ))
    }

    fn thickness(&mut self) -> Result<f64, String> {
        if self.version >= Version::R2000 && self.bit()? {
            Ok(0.0)
        } else {
            self.double()
        }
    }

    fn extrusion(&mut self) -> Result<DVec3, String> {
        if self.version >= Version::R2000 && self.bit()? {
            Ok(DVec3::Z)
        } else {
            self.point3()
        }
    }

    /// Reads a handle and resolves references relative to `base`.
    fn handle(&mut self, base: u64) -> Result<u64, String> {
        let head = self.byte()?;
        let mut value = 0u64;
        for _ in 0..head & 0x0F {
            value = value << 8 | u64::from(self.byte()?);
        }
        Ok(match head >> 4 {
            0x6 => base.wrapping_add(1),
            0x8 => base.wrapping_sub(1),
            0xA => base.wrapping_add(value),
            0xC => base.wrapping_sub(value),
            _ => value,
        })
    }

    fn modular(&mut self, signed: bool) -> Result<i64, String> {
        let mut value = 0i64;
        let mut shift = 0;
        while shift < 63 {
            let byte = i64::from(self.byte()?);
            if byte & 0x80 != 0 {
                value |= (byte & 0x7F) << shift;
                shift += 7;
            } else if signed {
                value |= (byte & 0x3F) << shift;
                return Ok(if byte & 0x40 != 0 { -value } else { value });
            } else {
                return Ok(value | byte << shift);
            }
        }
        Err(truncated())
    }

    fn modular_short(&mut self) -> Result<usize, String> {
        let low = usize::from(self.raw_short()?);
        if low & 0x8000 == 0 {
            return Ok(low);
        }
        Ok(low & 0x7FFF | usize::from(self.raw_short()?) << 15)
    }

    /// Color fields of entities; references live in the handle stream.
    /// Returns whether there is one.
    fn entity_color(&mut self) -> Result<bool, String> {
        let flags = self.short()?;
        if self.version >= Version::R2004 {
            if flags & 0x8000 != 0 {
                self.long()?;
            }
            if flags & 0x2000 != 0 {
                self.long()?;
            }
            return Ok(flags & 0x4000 != 0);
        }
        Ok(false)
    }
}

// ---------------------------------------------------------------------------
// Objects
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Space {
    Model,
    Paper,
    /// A block definition or the complex entity that owns this one.
    Owned(u64),
}

struct Entity {
    handle: u64,
    space: Space,
    layer: u64,
    geometry: Geometry,
}

enum Geometry {
    Lines(Vec<DVec3>),
    Triangles(Vec<Triangle>),
    Insert {
        block: u64,
        placements: Vec<DAffine3>,
    },
    Polyline {
        kind: PolylineKind,
        closed: bool,
    },
    Vertex {
        point: DVec3,
        bulge: f64,
        flags: u8,
    },
    Face([i16; 4]),
}

#[derive(Clone, Copy)]
enum PolylineKind {
    Planar(DAffine3),
    Spatial,
    Polyface,
    Mesh { m: usize, n: usize, closed_n: bool },
}

/// All geometry of a drawing, grouped by the space or block owning it.
#[derive(Default)]
struct Drawing {
    entities: Vec<Entity>,
    children: HashMap<Space, Vec<usize>>,
    block_bases: HashMap<u64, DVec3>,
    hidden_layers: HashSet<u64>,
}

fn read_object_map(data: &[u8]) -> Result<Vec<(u64, usize)>, String> {
    let mut objects = Vec::new();
    let mut start = 0;
    while start + 2 <= data.len() {
        // Page sizes are the only big-endian values in the format.
        let size = usize::from(u16::from_be_bytes(array(data, start)?));
        if size <= 2 {
            break;
        }
        let page = slice(data, start, size)?;
        let mut reader = BitReader {
            data: page,
            pos: 16,
            version: Version::R13,
        };
        let (mut handle, mut offset) = (0u64, 0i64);
        while reader.pos < size * 8 {
            handle = handle.wrapping_add(reader.modular(false)? as u64);
            offset = offset.wrapping_add(reader.modular(true)?);
            if let Ok(offset) = usize::try_from(offset) {
                objects.push((handle, offset));
            }
        }
        start += size + 2;
    }
    objects.sort_unstable();
    objects.dedup_by_key(|object| object.0);
    Ok(objects)
}

/// Maps custom class numbers to the built-in type with the same leading fields.
/// Lightweight polylines only became a built-in type in R2000, and a helix is a
/// spline followed by its parameters.
fn known_classes(classes: &[u8], version: Version) -> Result<HashMap<u16, u16>, String> {
    const SENTINEL_LEN: usize = 16;
    let mut known = HashMap::new();
    if classes.is_empty() {
        return Ok(known);
    }
    let mut reader = BitReader {
        data: classes,
        pos: SENTINEL_LEN * 8,
        version,
    };
    let size = reader.raw_long()? as usize;
    let mut end = reader.pos + size * 8;
    let mut names = None;
    if version >= Version::R2004 {
        if version >= Version::R2007 {
            // Later releases store the upper half of the size first.
            let mut start = reader.pos;
            let mut bits = reader.raw_long()? as usize;
            if bits == 0 {
                start = reader.pos;
                bits = reader.raw_long()? as usize;
            }
            let (strings, first) = string_stream(&reader, start + bits)?;
            names = Some(strings);
            end = first;
        }
        reader.short()?;
        reader.raw_short()?;
        reader.bit()?;
    }
    // Every class takes more than one byte.
    while reader.pos + 8 < end {
        let number = reader.short()?;
        reader.short()?;
        let mut name = String::new();
        for _ in 0..3 {
            let source = names.as_mut().unwrap_or(&mut reader);
            let length = source.short()?;
            name.clear();
            for _ in 0..length {
                let unit = if version >= Version::R2007 {
                    source.raw_short()?
                } else {
                    u16::from(source.byte()?)
                };
                // The names of interest are plain ASCII.
                name.extend(char::from_u32(u32::from(unit)).filter(|unit| *unit != '\0'));
            }
        }
        reader.bit()?;
        reader.short()?;
        if version >= Version::R2004 {
            for _ in 0..5 {
                reader.long()?;
            }
        }
        match name.as_str() {
            "LWPOLYLINE" => known.insert(number, LIGHT_POLYLINE),
            "HELIX" => known.insert(number, SPLINE),
            _ => None,
        };
    }
    Ok(known)
}

/// Opens the strings stored in front of `end` and returns their start.
fn string_stream<'a>(reader: &BitReader<'a>, end: usize) -> Result<(BitReader<'a>, usize), String> {
    let mut strings = reader.clone();
    let mut start = end.checked_sub(1).ok_or_else(truncated)?;
    strings.pos = start;
    if !strings.bit()? {
        return Err(truncated());
    }
    let mut read_size = || {
        start = start.checked_sub(16).ok_or_else(truncated)?;
        strings.pos = start;
        strings.raw_short().map(usize::from)
    };
    let mut size = read_size()?;
    if size & 0x8000 != 0 {
        size = size & 0x7FFF | read_size()? << 15;
    }
    strings.pos = start.checked_sub(size).ok_or_else(truncated)?;
    let first = strings.pos;
    Ok((strings, first))
}

/// Locates the ACIS data of solids in the R2013+ data store, by entity handle.
fn stored_solids(data: &[u8]) -> HashMap<u64, usize> {
    const SEGMENT: &[u8] = b"\xac\xd5_data_";
    const RECORD_LEN: usize = 20;
    let mut solids = HashMap::new();
    let segments = data
        .windows(SEGMENT.len())
        .enumerate()
        .filter(|(_, window)| *window == SEGMENT);
    for (segment, _) in segments {
        let Ok(base) = read_size(data, segment + 36).map(|units| segment + units * 16) else {
            continue;
        };
        let mut record = segment + 48;
        while record + RECORD_LEN <= base && read_size(data, record) == Ok(RECORD_LEN) {
            if let (Ok(handle), Ok(offset)) =
                (read_i64(data, record + 8), read_size(data, record + 16))
            {
                // The data is preceded by its size.
                solids.insert(handle as u64, base + offset + 4);
            }
            record += RECORD_LEN;
        }
    }
    solids
}

struct ObjectReader<'a> {
    fields: BitReader<'a>,
    handles: BitReader<'a>,
    handle: u64,
    kind: u16,
    /// Start of the object data, which R13/R14 bit sizes are relative to.
    start: usize,
}

impl<'a> ObjectReader<'a> {
    fn open(objects: &'a [u8], offset: usize, version: Version) -> Result<Self, String> {
        let mut fields = BitReader {
            data: objects,
            pos: offset.checked_mul(8).ok_or_else(truncated)?,
            version,
        };
        let size = fields.modular_short()?;
        let handle_bits = if version >= Version::R2010 {
            Some(usize::try_from(fields.modular(false)?).map_err(|_| truncated())?)
        } else {
            None
        };
        let start = fields.pos;
        let end = start + size * 8;
        // Limiting the data keeps corrupted objects from reading others.
        fields.data = objects.get(..end.div_ceil(8)).ok_or_else(truncated)?;
        let kind = if version >= Version::R2010 {
            match fields.bits2()? {
                0 => u16::from(fields.byte()?),
                1 => u16::from(fields.byte()?) + 0x1F0,
                _ => fields.raw_short()?,
            }
        } else {
            fields.short()?
        };
        let mut handles = fields.clone();
        if let Some(bits) = handle_bits {
            handles.pos = end.checked_sub(bits).ok_or_else(truncated)?;
        } else if version >= Version::R2000 {
            handles.pos = start + fields.raw_long()? as usize;
        }
        let handle = fields.handle(0)?;
        loop {
            let size = usize::from(fields.short()?);
            if size == 0 {
                break;
            }
            fields.handle(0)?;
            fields.skip_bytes(size)?;
        }
        Ok(Self {
            fields,
            handles,
            handle,
            kind,
            start,
        })
    }

    fn reference(&mut self) -> Result<u64, String> {
        self.handles.handle(self.handle)
    }

    /// Non-entity fields up to the object data. The handle stream is left at
    /// its start.
    fn skip_object_common(&mut self) -> Result<(), String> {
        let version = self.fields.version;
        if version < Version::R2000 {
            self.fields.raw_long()?;
        }
        self.fields.long()?;
        if version >= Version::R2004 {
            self.fields.bit()?;
        }
        if version >= Version::R2013 {
            self.fields.bit()?;
        }
        Ok(())
    }

    /// Name and external reference fields shared by symbol table records.
    fn skip_table_common(&mut self) -> Result<(), String> {
        self.skip_object_common()?;
        if self.fields.version < Version::R2007 {
            let length = usize::from(self.fields.short()?);
            self.fields.skip_bytes(length)?;
        }
        if self.fields.version < Version::R2007 {
            self.fields.bit()?;
            self.fields.short()?;
            self.fields.bit()?;
        } else {
            self.fields.short()?;
        }
        Ok(())
    }

    fn layer_is_hidden(&mut self) -> Result<bool, String> {
        self.skip_table_common()?;
        if self.fields.version < Version::R2000 {
            let frozen = self.fields.bit()?;
            let off = self.fields.bit()?;
            return Ok(frozen || off);
        }
        Ok(self.fields.short()? & 0x03 != 0)
    }

    fn block_base(&mut self) -> Result<DVec3, String> {
        let version = self.fields.version;
        self.skip_table_common()?;
        for _ in 0..4 {
            self.fields.bit()?;
        }
        if version >= Version::R2000 {
            self.fields.bit()?;
        }
        if version >= Version::R2004 {
            self.fields.long()?;
        }
        self.fields.point3()
    }

    /// Reads the fields and references common to all entities. The remaining
    /// references are specific to the entity type.
    fn entity_common(&mut self) -> Result<EntityCommon, String> {
        let version = self.fields.version;
        if self.fields.bit()? {
            // Cached preview graphics.
            let size = if version >= Version::R2010 {
                let count = self.fields.bits2()? << 1 | u8::from(self.fields.bit()?);
                let mut size = 0;
                for index in 0..count {
                    size |= usize::from(self.fields.byte()?) << (8 * index);
                }
                size
            } else {
                self.fields.raw_long()? as usize
            };
            self.fields.skip_bytes(size)?;
        }
        if version < Version::R2000 {
            self.handles.pos = self.start + self.fields.raw_long()? as usize;
        }
        let mode = self.fields.bits2()?;
        let reactors = self.fields.count()?;
        // Counts the optional references: line type, material, and styles.
        let mut optional = 0;
        if version < Version::R2000 {
            optional += usize::from(!self.fields.bit()?);
        }
        let has_dictionary = version < Version::R2004 || !self.fields.bit()?;
        let has_stored_data = version >= Version::R2013 && self.fields.bit()?;
        let linked = version < Version::R2004 && !self.fields.bit()?;
        let has_color_reference = self.fields.entity_color()?;
        self.fields.double()?;
        if version >= Version::R2000 {
            optional += usize::from(self.fields.bits2()? == 3);
            optional += usize::from(self.fields.bits2()? == 3);
        }
        if version >= Version::R2007 {
            optional += usize::from(self.fields.bits2()? == 3);
            self.fields.byte()?;
        }
        if version >= Version::R2010 {
            for _ in 0..3 {
                optional += usize::from(self.fields.bit()?);
            }
        }
        let invisible = self.fields.short()? & 1 != 0;
        if version >= Version::R2000 {
            self.fields.byte()?;
        }

        let space = match mode {
            0 => Space::Owned(self.reference()?),
            1 => Space::Paper,
            _ => Space::Model,
        };
        let skipped = reactors + usize::from(has_dictionary);
        for _ in 0..skipped {
            self.reference()?;
        }
        let layer;
        if version < Version::R2000 {
            layer = self.reference()?;
            for _ in 0..optional + if linked { 2 } else { 0 } {
                self.reference()?;
            }
        } else {
            for _ in 0..usize::from(has_color_reference) + if linked { 2 } else { 0 } {
                self.reference()?;
            }
            layer = self.reference()?;
            for _ in 0..optional {
                self.reference()?;
            }
        }
        Ok(EntityCommon {
            space,
            layer,
            invisible,
            has_stored_data,
        })
    }

    /// Decodes the geometry of supported entity types.
    fn geometry(
        &mut self,
        common: &EntityCommon,
        data_store: &[u8],
        solids: &HashMap<u64, usize>,
    ) -> Result<Option<Geometry>, String> {
        let version = self.fields.version;
        let fields = &mut self.fields;
        let geometry = match self.kind {
            7 | 8 => return self.insert().map(Some),
            // 2D, 3D, mesh, and polyface vertices share their first fields.
            10 => {
                let flags = fields.byte()?;
                let point = fields.point3()?;
                if fields.double()? >= 0.0 {
                    fields.double()?;
                }
                if version >= Version::R2010 {
                    fields.long()?;
                }
                Geometry::Vertex {
                    point,
                    bulge: fields.double()?,
                    flags,
                }
            }
            11..=13 => Geometry::Vertex {
                flags: fields.byte()?,
                point: fields.point3()?,
                bulge: 0.0,
            },
            14 => {
                let mut indices = [0; 4];
                for index in &mut indices {
                    *index = fields.short()? as i16;
                }
                Geometry::Face(indices)
            }
            15 => {
                let flags = fields.short()?;
                fields.short()?;
                fields.double()?;
                fields.double()?;
                fields.thickness()?;
                let elevation = fields.double()?;
                let axes = object_axes(fields.extrusion()?);
                Geometry::Polyline {
                    kind: PolylineKind::Planar(
                        axes * DAffine3::from_translation(DVec3::Z * elevation),
                    ),
                    closed: flags & 1 != 0,
                }
            }
            16 => {
                fields.byte()?;
                Geometry::Polyline {
                    kind: PolylineKind::Spatial,
                    closed: fields.byte()? & 1 != 0,
                }
            }
            17 | 18 => {
                let center = fields.point3()?;
                let radius = fields.double()?;
                fields.thickness()?;
                let axes = object_axes(fields.extrusion()?);
                let (start, end) = if self.kind == 17 {
                    (fields.double()?, fields.double()?)
                } else {
                    (0.0, TAU)
                };
                Geometry::Lines(
                    arc_angles(start, end)
                        .map(|angle| {
                            let offset = DVec3::new(angle.cos(), angle.sin(), 0.0) * radius;
                            axes.transform_point3(center + offset)
                        })
                        .collect(),
                )
            }
            19 => {
                if version >= Version::R2000 {
                    let planar = fields.bit()?;
                    let x0 = fields.raw_double()?;
                    let x1 = fields.default_double(x0)?;
                    let y0 = fields.raw_double()?;
                    let y1 = fields.default_double(y0)?;
                    let (mut z0, mut z1) = (0.0, 0.0);
                    if !planar {
                        z0 = fields.raw_double()?;
                        z1 = fields.default_double(z0)?;
                    }
                    Geometry::Lines(vec![DVec3::new(x0, y0, z0), DVec3::new(x1, y1, z1)])
                } else {
                    Geometry::Lines(vec![fields.point3()?, fields.point3()?])
                }
            }
            20..=26 => {
                // Dimensions are drawn by an anonymous block.
                self.reference()?;
                Geometry::Insert {
                    block: self.reference()?,
                    placements: vec![DAffine3::IDENTITY],
                }
            }
            28 => {
                let mut corners = [DVec3::ZERO; 4];
                if version >= Version::R2000 {
                    fields.bit()?;
                    let planar = fields.bit()?;
                    let point = fields.raw_point2()?;
                    let z = if planar { 0.0 } else { fields.raw_double()? };
                    corners[0] = point.extend(z);
                    for index in 1..4 {
                        corners[index] = fields.default_point3(corners[index - 1])?;
                    }
                } else {
                    for corner in &mut corners {
                        *corner = fields.point3()?;
                    }
                }
                Geometry::Triangles(quad(corners))
            }
            29 => Geometry::Polyline {
                kind: PolylineKind::Polyface,
                closed: false,
            },
            30 => {
                let flags = fields.short()?;
                fields.short()?;
                let counts = [
                    fields.short()?,
                    fields.short()?,
                    fields.short()?,
                    fields.short()?,
                ]
                .map(usize::from);
                // Smoothed meshes store the denser surface points instead.
                let smooth = usize::from(flags & 4 != 0) * 2;
                Geometry::Polyline {
                    kind: PolylineKind::Mesh {
                        m: counts[smooth],
                        n: counts[smooth + 1],
                        closed_n: flags & 32 != 0,
                    },
                    closed: flags & 1 != 0,
                }
            }
            31 | 32 => {
                fields.thickness()?;
                let elevation = fields.double()?;
                let mut corners = [DVec3::ZERO; 4];
                for corner in &mut corners {
                    *corner = fields.raw_point2()?.extend(elevation);
                }
                let axes = object_axes(fields.extrusion()?);
                // The last two corners are stored in Z order.
                corners.swap(2, 3);
                Geometry::Triangles(quad(corners.map(|corner| axes.transform_point3(corner))))
            }
            35 => {
                let center = fields.point3()?;
                let major = fields.point3()?;
                let normal = fields.point3()?.normalize_or(DVec3::Z);
                let minor = normal.cross(major) * fields.double()?;
                let (start, end) = (fields.double()?, fields.double()?);
                Geometry::Lines(
                    arc_angles(start, end)
                        .map(|angle| center + major * angle.cos() + minor * angle.sin())
                        .collect(),
                )
            }
            SPLINE => Geometry::Lines(fields.spline()?),
            37..=39 => {
                let model = if common.has_stored_data {
                    let data = solids
                        .get(&self.handle)
                        .and_then(|&offset| data_store.get(offset..))
                        .ok_or_else(|| "A DWG solid has no readable ACIS data.".to_owned())?;
                    Some(acis::Model::from_sab(data)?)
                } else {
                    fields.acis_model()?
                };
                match model {
                    Some(model) => Geometry::Triangles(model.tessellate()?),
                    None => return Ok(None),
                }
            }
            LIGHT_POLYLINE => Geometry::Lines(fields.light_polyline()?),
            _ => return Ok(None),
        };
        Ok(Some(geometry))
    }

    fn insert(&mut self) -> Result<Geometry, String> {
        let version = self.fields.version;
        let fields = &mut self.fields;
        let position = fields.point3()?;
        let scale = if version < Version::R2000 {
            fields.point3()?
        } else {
            match fields.bits2()? {
                0 => {
                    let x = fields.raw_double()?;
                    DVec3::new(x, fields.default_double(x)?, fields.default_double(x)?)
                }
                1 => DVec3::new(
                    1.0,
                    fields.default_double(1.0)?,
                    fields.default_double(1.0)?,
                ),
                2 => DVec3::splat(fields.raw_double()?),
                _ => DVec3::ONE,
            }
        };
        let rotation = fields.double()?;
        let normal = fields.point3()?;
        let has_attributes = fields.bit()?;
        if version >= Version::R2004 && has_attributes {
            fields.long()?;
        }
        let (mut columns, mut rows, mut spacing) = (1, 1, DVec2::ZERO);
        if self.kind == 8 {
            columns = usize::from(fields.short()?.max(1));
            rows = usize::from(fields.short()?.max(1));
            spacing = DVec2::new(fields.double()?, fields.double()?);
        }
        let insert = Insert {
            position,
            scale,
            rotation,
            normal,
            columns,
            rows,
            spacing,
        };
        let placements = insert.placements()?;
        Ok(Geometry::Insert {
            block: self.reference()?,
            placements,
        })
    }
}

struct EntityCommon {
    space: Space,
    layer: u64,
    invisible: bool,
    has_stored_data: bool,
}

impl BitReader<'_> {
    fn light_polyline(&mut self) -> Result<Vec<DVec3>, String> {
        let flags = self.short()?;
        if flags & 4 != 0 {
            self.double()?;
        }
        let elevation = if flags & 8 != 0 { self.double()? } else { 0.0 };
        if flags & 2 != 0 {
            self.double()?;
        }
        let normal = if flags & 1 != 0 {
            self.point3()?
        } else {
            DVec3::Z
        };
        let count = self.count()?;
        let bulge_count = if flags & 16 != 0 { self.count()? } else { 0 };
        if self.version >= Version::R2010 && flags & 1024 != 0 {
            self.long()?;
        }
        if flags & 32 != 0 {
            self.long()?;
        }
        let mut vertices: Vec<(DVec2, f64)> = Vec::with_capacity(count);
        for _ in 0..count {
            let point = match vertices.last() {
                Some((previous, _)) if self.version >= Version::R2000 => DVec2::new(
                    self.default_double(previous.x)?,
                    self.default_double(previous.y)?,
                ),
                _ => self.raw_point2()?,
            };
            vertices.push((point, 0.0));
        }
        for index in 0..bulge_count {
            let bulge = self.double()?;
            if let Some(vertex) = vertices.get_mut(index) {
                vertex.1 = bulge;
            }
        }
        let axes = object_axes(normal);
        Ok(bulged_points(&vertices, flags & 512 != 0)
            .into_iter()
            .map(|point| axes.transform_point3(point.extend(elevation)))
            .collect())
    }

    fn spline(&mut self) -> Result<Vec<DVec3>, String> {
        let mut scenario = self.long()?;
        if self.version >= Version::R2013 {
            const CUSTOM_KNOTS: u32 = 15;
            let flags = self.long()?;
            let knot_parameter = self.long()?;
            if knot_parameter == CUSTOM_KNOTS {
                scenario = 1;
            } else if flags & 1 != 0 {
                scenario = 2;
            }
        }
        let degree = self.long()? as usize;
        if scenario == 2 {
            self.double()?;
            let tangents = [self.point3()?, self.point3()?];
            let count = self.count()?;
            let points = (0..count)
                .map(|_| self.point3())
                .collect::<Result<Vec<_>, _>>()?;
            return Ok(interpolate(&points, tangents));
        }
        // Rational, closed, and periodic flags, then two tolerances.
        for _ in 0..3 {
            self.bit()?;
        }
        self.double()?;
        self.double()?;
        let knot_count = self.count()?;
        let pole_count = self.count()?;
        let weighted = self.bit()?;
        let knots = (0..knot_count)
            .map(|_| self.double())
            .collect::<Result<Vec<_>, _>>()?;
        let mut poles = Vec::with_capacity(pole_count);
        for _ in 0..pole_count {
            let point = self.point3()?;
            let weight = if weighted { self.double()? } else { 1.0 };
            poles.push((point * weight).extend(weight));
        }
        spline_points(&poles, &knots, degree)
            .ok_or_else(|| "A DWG spline has an invalid definition.".to_owned())
    }

    /// Reads embedded ACIS data. `None` is returned for empty solids.
    fn acis_model(&mut self) -> Result<Option<acis::Model>, String> {
        if self.bit()? {
            return Ok(None);
        }
        self.bit()?;
        if self.short()? != 1 {
            let mut data = Vec::new();
            while let Ok(byte) = self.byte() {
                data.push(byte);
            }
            let start = *acis::find_sab(&data)
                .first()
                .ok_or_else(|| "A DWG solid has no readable ACIS data.".to_owned())?;
            return acis::Model::from_sab(&data[start..]).map(Some);
        }
        let mut text = Vec::new();
        loop {
            let size = self.long()? as usize;
            if size == 0 {
                break;
            }
            for _ in 0..size {
                // Printable characters are mirrored as a light obfuscation.
                let byte = self.byte()?;
                text.push(if byte > 32 {
                    159u8.wrapping_sub(byte)
                } else {
                    byte
                });
            }
        }
        acis::Model::from_sat(&String::from_utf8_lossy(&text)).map(Some)
    }
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

impl Drawing {
    fn read(sections: &Sections, version: Version) -> Result<(Self, Option<String>), String> {
        const LAYER: u16 = 51;
        const BLOCK_HEADER: u16 = 49;
        let mut drawing = Self::default();
        let mut last_error = None;
        let solids = stored_solids(&sections.data_store);
        // Without the class table, only its entities are missing.
        let classes = known_classes(&sections.classes, version).unwrap_or_default();
        for (handle, offset) in read_object_map(&sections.object_map)? {
            let result = ObjectReader::open(&sections.objects, offset, version).and_then(
                |mut object| -> Result<(), String> {
                    if let Some(&kind) = classes.get(&object.kind) {
                        object.kind = kind;
                    }
                    match object.kind {
                        LAYER => {
                            if object.layer_is_hidden()? {
                                drawing.hidden_layers.insert(handle);
                            }
                        }
                        BLOCK_HEADER => {
                            let base = object.block_base()?;
                            drawing.block_bases.insert(handle, base);
                        }
                        7 | 8 | 10..=26 | 28..=32 | 35..=39 | LIGHT_POLYLINE => {
                            let common = object.entity_common()?;
                            if common.invisible {
                                return Ok(());
                            }
                            if let Some(geometry) =
                                object.geometry(&common, &sections.data_store, &solids)?
                            {
                                drawing.entities.push(Entity {
                                    handle,
                                    space: common.space,
                                    layer: common.layer,
                                    geometry,
                                });
                            }
                        }
                        _ => {}
                    }
                    Ok(())
                },
            );
            // Unreadable objects are skipped so that the rest stays visible.
            if let Err(error) = result {
                last_error = Some(error);
            }
        }
        for (index, entity) in drawing.entities.iter().enumerate() {
            drawing
                .children
                .entry(entity.space)
                .or_default()
                .push(index);
        }
        Ok((drawing, last_error))
    }

    fn children(&self, space: Space) -> impl Iterator<Item = &Entity> {
        self.children
            .get(&space)
            .into_iter()
            .flatten()
            .map(|&index| &self.entities[index])
    }

    fn emit(
        &self,
        space: Space,
        transform: &DAffine3,
        depth: usize,
        output: &mut Output,
    ) -> Result<(), String> {
        for entity in self.children(space) {
            // Nested blocks multiply the work even if nothing is visible.
            output.reserve(1)?;
            if self.hidden_layers.contains(&entity.layer) {
                continue;
            }
            match &entity.geometry {
                Geometry::Lines(points) => output.lines(points, transform)?,
                Geometry::Triangles(triangles) => output.triangles(triangles, transform)?,
                Geometry::Insert { block, placements } => {
                    if depth >= MAX_BLOCK_DEPTH {
                        continue;
                    }
                    let base = self.block_bases.get(block).copied().unwrap_or(DVec3::ZERO);
                    output.reserve(placements.len())?;
                    for placement in placements {
                        let placed = *transform * *placement * DAffine3::from_translation(-base);
                        self.emit(Space::Owned(*block), &placed, depth + 1, output)?;
                    }
                }
                Geometry::Polyline { kind, closed } => {
                    self.emit_polyline(entity.handle, *kind, *closed, transform, output)?;
                }
                Geometry::Vertex { .. } | Geometry::Face(_) => {}
            }
        }
        Ok(())
    }

    fn emit_polyline(
        &self,
        handle: u64,
        kind: PolylineKind,
        closed: bool,
        transform: &DAffine3,
        output: &mut Output,
    ) -> Result<(), String> {
        const SPLINE_FRAME: u8 = 16;
        let vertices: Vec<(DVec3, f64)> = self
            .children(Space::Owned(handle))
            .filter_map(|entity| match entity.geometry {
                Geometry::Vertex {
                    point,
                    bulge,
                    flags,
                } if flags & SPLINE_FRAME == 0 => Some((point, bulge)),
                _ => None,
            })
            .collect();
        match kind {
            PolylineKind::Planar(axes) => {
                let planar: Vec<(DVec2, f64)> = vertices
                    .iter()
                    .map(|(point, bulge)| (point.truncate(), *bulge))
                    .collect();
                let points: Vec<DVec3> = bulged_points(&planar, closed)
                    .into_iter()
                    .map(|point| point.extend(0.0))
                    .collect();
                output.lines(&points, &(*transform * axes))
            }
            PolylineKind::Spatial => {
                let mut points: Vec<DVec3> = vertices.iter().map(|vertex| vertex.0).collect();
                if closed {
                    points.extend(points.first().copied());
                }
                output.lines(&points, transform)
            }
            PolylineKind::Polyface => {
                let mut triangles = Vec::new();
                for entity in self.children(Space::Owned(handle)) {
                    let Geometry::Face(indices) = entity.geometry else {
                        continue;
                    };
                    // Negative indices mark invisible edges.
                    let corners: Vec<DVec3> = indices
                        .iter()
                        .filter_map(|index| usize::from(index.unsigned_abs()).checked_sub(1))
                        .filter_map(|index| vertices.get(index))
                        .map(|vertex| vertex.0)
                        .collect();
                    for index in 2..corners.len() {
                        triangles.push([corners[0], corners[index - 1], corners[index]]);
                    }
                }
                output.triangles(&triangles, transform)
            }
            PolylineKind::Mesh { m, n, closed_n } => {
                let points: Vec<DVec3> = vertices.iter().map(|vertex| vertex.0).collect();
                let triangles = grid_triangles(&points, m, n, closed, closed_n);
                output.triangles(&triangles, transform)
            }
        }
    }
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The DWG file is empty.".to_owned());
    }
    let version = match bytes.get(..6) {
        Some(b"AC1012") => Version::R13,
        Some(b"AC1014") => Version::R14,
        Some(b"AC1015") => Version::R2000,
        Some(b"AC1018") => Version::R2004,
        Some(b"AC1021") => Version::R2007,
        Some(b"AC1024") => Version::R2010,
        Some(b"AC1027") => Version::R2013,
        Some(b"AC1032") => Version::R2018,
        Some([b'A', b'C', rest @ ..]) if rest.iter().all(u8::is_ascii_digit) => {
            return Err(format!(
                "DWG version {} is not supported; save the drawing as AutoCAD R13 or newer.",
                String::from_utf8_lossy(&bytes[..6])
            ));
        }
        _ => return Err("Not a valid DWG file.".to_owned()),
    };
    let sections = match version {
        Version::R13 | Version::R14 | Version::R2000 => read_plain_sections(bytes)?,
        Version::R2007 => read_r2007_sections(bytes)?,
        _ => read_r2004_sections(bytes)?,
    };
    let (drawing, last_error) = Drawing::read(&sections, version)?;

    let mut output = Output::default();
    drawing.emit(Space::Model, &DAffine3::IDENTITY, 0, &mut output)?;
    let mut mesh = output.welder.finish();
    if mesh.is_empty() {
        // Some drawings only use their layouts.
        output.welder = MeshWelder::new();
        drawing.emit(Space::Paper, &DAffine3::IDENTITY, 0, &mut output)?;
        mesh = output.welder.finish();
    }
    if mesh.is_empty() {
        return Err(last_error.unwrap_or_else(|| {
            "The DWG file does not contain any supported geometry.".to_owned()
        }));
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn bounds(mesh: &RawMesh) -> (Vec3, Vec3) {
        mesh.vertices.iter().fold(
            (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
            |(min, max), value| (min.min(*value), max.max(*value)),
        )
    }

    #[test]
    fn parses_example_solid_model() {
        // A hammer made of 3D faces.
        let bytes = std::fs::read(".ai/example.dwg").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 9620);
        assert!(mesh.lines.is_empty());
        let (min, max) = bounds(&mesh);
        let size = max - min;
        assert!((size - Vec3::new(42.766, 29.333, 6.0)).abs().max_element() < 0.01);
    }

    #[test]
    fn parses_example_r2000_file() {
        let bytes = std::fs::read(".ai/example3.dwg").unwrap();
        let mesh = parse(&bytes).unwrap();
        // A solid with 28 triangles plus regions, faces, and a polyface mesh.
        assert_eq!(mesh.triangles.len(), 47);
        assert!(mesh.lines.len() > 900);
        let (min, max) = bounds(&mesh);
        assert_eq!((min.z, max.z), (0.0, 5.0));
    }

    #[test]
    fn parses_example_r2007_drawing() {
        let bytes = std::fs::read(".ai/example2.dwg").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(mesh.triangles.is_empty());
        assert!(mesh.lines.len() > 4000);
        let (min, max) = bounds(&mesh);
        assert!(min.x >= 0.0 && max.x < 1400.0 && min.y >= 0.0 && max.y < 600.0);
    }

    #[test]
    fn parses_example_r2018_helix() {
        // A helix is a custom class whose number is in the class table.
        let bytes = std::fs::read(".ai/example4.dwg").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(mesh.triangles.is_empty());
        assert_eq!(mesh.lines.len(), 288);
        let (min, max) = bounds(&mesh);
        assert!(
            (max - min - Vec3::new(12.704, 11.939, 1.0))
                .abs()
                .max_element()
                < 0.01
        );
    }

    #[test]
    fn tolerates_damaged_pages() {
        // Must neither panic nor hang, whether or not anything is readable.
        let bytes = std::fs::read(".ai/example2.dwg").unwrap();
        for offset in (0x480..bytes.len()).step_by(bytes.len() / 40) {
            let mut damaged = bytes.clone();
            damaged[offset..]
                .iter_mut()
                .take(64)
                .for_each(|byte| *byte = 0xFF);
            let _ = parse(&damaged);
        }
    }

    #[test]
    fn decompresses_r2004_data() {
        // Four literals, a five byte match three bytes back, and the end code.
        let data = [0x01, b'a', b'b', b'c', b'd', 0x68, 0x00, 0x11, 0, 0];
        assert_eq!(decompress_r2004(&data, 9).unwrap(), b"abcdbcdbc");
        assert!(decompress_r2004(&data[..3], 9).is_err());
        assert!(decompress_r2004(&[0x01, 1, 2, 3, 4, 0x60, 0x7F], 9).is_err());
    }

    #[test]
    fn reads_bit_coded_values() {
        let reader = |data: &'static [u8]| BitReader {
            data,
            pos: 0,
            version: Version::R2000,
        };
        // 01 + byte, 10, and 11 are the short encodings of a bit short.
        let mut bits = reader(&[0b0100_0001, 0b0110_1100]);
        assert_eq!(bits.short().unwrap(), 5);
        assert_eq!(bits.short().unwrap(), 0);
        assert_eq!(bits.short().unwrap(), 256);
        assert!(bits.short().is_err());
        assert_eq!(reader(&[0x82, 0x01]).modular(false).unwrap(), 130);
        assert_eq!(reader(&[0x41]).modular(true).unwrap(), -1);
        assert_eq!(reader(&[0xA1, 0x05]).handle(0x20).unwrap(), 0x25);
        assert_eq!(reader(&[0x51, 0x05]).handle(0x20).unwrap(), 5);
    }

    #[test]
    fn rejects_invalid_dwg_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not a drawing").is_err());
        assert!(parse(b"AC1009 old release").unwrap_err().contains("AC1009"));
        for version in [b"AC1015", b"AC1018", b"AC1021", b"AC1032"] {
            assert!(parse(version).is_err());
        }
        let bytes = std::fs::read(".ai/example2.dwg").unwrap();
        assert!(parse(&bytes[..bytes.len() / 2]).is_err());
    }
}
