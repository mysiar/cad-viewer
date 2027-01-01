//! Reads the triangles of one shape.

use super::codec::{read_list, Predictor};
use super::reader::{Reader, Version};
use super::{topology, FAMILY};
use crate::mesh::{MeshWelder, RawMesh};
use flate2::read::ZlibDecoder;
use glam::Vec3;
use std::io::Read;

const TRIANGLE_STRIPS: u32 = 0x10dd_10ab;
const POLYGONS: u32 = 0x10dd_109f;
/// Values that are stored for each corner, and not for a whole strip.
const PER_CORNER: u8 = 1;
const COORDINATES: u64 = 0x7;
const MAX_STRIP_BYTES: u64 = 1 << 30;
const INVALID: &str = "The JT file has an invalid shape.";

/// Returns nothing if the shape is not made of polygons.
pub fn read(mut reader: Reader<'_>) -> Result<Option<RawMesh>, String> {
    let id = reader.skip_header()?;
    if !matches!(id.0, TRIANGLE_STRIPS | POLYGONS) || id.1 != FAMILY {
        return Ok(None);
    }
    let mut output = MeshWelder::new();
    if reader.version == Version::V8 {
        for strip in read_strips(&mut reader)? {
            for (index, corners) in strip.windows(3).enumerate() {
                let [a, b, c] = [corners[0], corners[1], corners[2]];
                let corners = if index % 2 == 0 { [a, b, c] } else { [b, a, c] };
                add_triangle(&mut output, corners)?;
            }
        }
        return Ok(Some(output.finish()));
    }

    // The layouts of the two parts that all shapes have.
    reader.skip_layout()?;
    reader.skip_layout()?;
    let _bindings = reader.u64()?;
    if reader.version == Version::V10 {
        reader.skip_header()?;
    }
    reader.skip_layout()?;
    let _records = reader.u32()?;
    reader.skip_layout()?;
    let (polygons, count) = topology::read(&mut reader)?;

    let bindings = reader.u64()?;
    let _quantization = reader.take(4)?;
    if count == 0 || polygons.is_empty() {
        return Ok(Some(RawMesh::default()));
    }
    let points = if reader.u32()? > 0 && bindings & COORDINATES != 0 {
        let _attributes = reader.u32()?;
        read_points(&mut reader)?
    } else {
        Vec::new()
    };
    if points.len() != count {
        return Err(INVALID.to_owned());
    }
    for polygon in &polygons {
        let corners: Vec<Vec3> = polygon
            .iter()
            .map(|index| points[*index as usize])
            .collect();
        if corners.len() <= 4 {
            for pair in corners.windows(2).skip(1) {
                add_triangle(&mut output, [corners[0], pair[0], pair[1]])?;
            }
            continue;
        }
        let outline: Vec<_> = corners.iter().map(|point| point.as_dvec3()).collect();
        for triangle in crate::loader::brep::fill_boundary(&[outline]) {
            add_triangle(&mut output, triangle.map(|point| point.as_vec3()))?;
        }
    }
    Ok(Some(output.finish()))
}

fn add_triangle(output: &mut MeshWelder, corners: [Vec3; 3]) -> Result<(), String> {
    let [a, b, c] = corners;
    // Strips turn around corners with triangles that do not have an area.
    if a == b || b == c || c == a {
        return Ok(());
    }
    output.add_triangle(corners)
}

struct Quantizer {
    low: f32,
    high: f32,
    bits: u8,
}

fn read_quantizers<const N: usize>(reader: &mut Reader<'_>) -> Result<[Quantizer; N], String> {
    let mut output = Vec::with_capacity(N);
    for _ in 0..N {
        output.push(Quantizer {
            low: reader.f32()?,
            high: reader.f32()?,
            bits: reader.u8()?,
        });
    }
    output.try_into().map_err(|_| INVALID.to_owned())
}

impl Quantizer {
    /// Returns the middle of the range that has the number.
    fn value(&self, code: i32) -> f32 {
        let steps = match self.bits {
            0..32 => f64::from(1u32 << self.bits),
            _ => f64::from(u32::MAX),
        };
        let [low, high] = [self.low, self.high].map(f64::from);
        (low + (f64::from(code as u32) - 0.5) * (high - low) / steps) as f32
    }
}

fn join_points(axes: &[Vec<f32>]) -> Result<Vec<Vec3>, String> {
    let [x, y, z] = axes else {
        return Err(INVALID.to_owned());
    };
    if x.len() != y.len() || x.len() != z.len() {
        return Err(INVALID.to_owned());
    }
    let points = x.iter().zip(y).zip(z);
    Ok(points.map(|((x, y), z)| Vec3::new(*x, *y, *z)).collect())
}

fn read_points(reader: &mut Reader<'_>) -> Result<Vec<Vec3>, String> {
    const MANTISSA_BITS: u32 = 23;
    let _count = reader.u32()?;
    let components = reader.u8()?;
    if components != 3 {
        return Err(INVALID.to_owned());
    }
    let quantizers: [Quantizer; 3] = read_quantizers(reader)?;
    let mut axes = Vec::with_capacity(3);
    for quantizer in &quantizers {
        let codes = read_list(reader, Predictor::Last)?;
        axes.push(if quantizer.bits > 0 {
            codes.iter().map(|code| quantizer.value(*code)).collect()
        } else if reader.version == Version::V9 {
            let mantissae = read_list(reader, Predictor::Last)?;
            if codes.len() != mantissae.len() {
                return Err(INVALID.to_owned());
            }
            let join = |(exponent, mantissa): (&i32, &i32)| {
                (*exponent as u32) << MANTISSA_BITS | *mantissa as u32
            };
            let bits = codes.iter().zip(&mantissae).map(join);
            bits.map(f32::from_bits).collect()
        } else {
            codes
                .iter()
                .map(|code| f32::from_bits(*code as u32))
                .collect()
        });
    }
    join_points(&axes)
}

/// Reads the triangle strips of version 8.
fn read_strips(reader: &mut Reader<'_>) -> Result<Vec<Vec<Vec3>>, String> {
    // The layouts, what is stored for each corner, and its precision.
    reader.take(2 + 4 + 4 + 2 + 2)?;
    let [normals, textures, colors] = [reader.u8()?, reader.u8()?, reader.u8()?];
    let bits = reader.u8()?;
    reader.take(3)?;
    let starts = read_list(reader, Predictor::Stride)?;
    let points = if bits == 0 {
        let size = reader.u32()?;
        let stored = reader.i32()?;
        let data = reader.take(stored.unsigned_abs() as usize)?;
        let mut unpacked = Vec::new();
        let data = if stored < 0 {
            data
        } else {
            ZlibDecoder::new(data)
                .take(MAX_STRIP_BYTES.min(size.into()))
                .read_to_end(&mut unpacked)
                .map_err(|_| INVALID)?;
            &unpacked
        };
        let mut before = 0;
        for (binding, values) in [(textures, 2), (colors, 3), (normals, 3)] {
            if binding == PER_CORNER {
                before += values * 4;
            }
        }
        data.chunks_exact(before + 12)
            .map(|corner| {
                let mut values = reader.with(&corner[before..]);
                Ok(Vec3::new(values.f32()?, values.f32()?, values.f32()?))
            })
            .collect::<Result<Vec<_>, String>>()?
    } else {
        let quantizers: [Quantizer; 3] = read_quantizers(reader)?;
        let _count = reader.u32()?;
        let mut axes = Vec::with_capacity(3);
        for quantizer in &quantizers {
            let codes = read_list(reader, Predictor::Last)?;
            axes.push(codes.iter().map(|code| quantizer.value(*code)).collect());
        }
        let points = join_points(&axes)?;
        if normals != 0 {
            reader.take(1 + 4)?;
            skip_lists(reader, 4)?;
        }
        if textures != 0 {
            read_quantizers::<2>(reader)?;
            reader.take(1)?;
            skip_lists(reader, 2)?;
        }
        if colors != 0 {
            if reader.u8()? == 1 {
                reader.take(4)?;
            } else {
                read_quantizers::<4>(reader)?;
            }
            reader.take(2)?;
            let separate = reader.u8()? != 0;
            skip_lists(reader, if separate { 4 } else { 1 })?;
        }
        read_list(reader, Predictor::Strip)?
            .iter()
            .map(|index| points.get(*index as usize).copied())
            .collect::<Option<Vec<_>>>()
            .ok_or(INVALID)?
    };
    let strip = |range: &[i32]| {
        let [start, end] = [range[0], range[1]].map(|index| index as usize);
        points.get(start..end).map(<[Vec3]>::to_vec)
    };
    starts
        .windows(2)
        .map(strip)
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| INVALID.to_owned())
}

fn skip_lists(reader: &mut Reader<'_>, count: usize) -> Result<(), String> {
    for _ in 0..count {
        read_list(reader, Predictor::None)?;
    }
    Ok(())
}
