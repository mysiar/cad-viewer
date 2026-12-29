//! Autodesk Inventor part (`.ipt`) loader.
//!
//! An IPT file is an OLE2 compound document. Its `RSeStorage` holds pairs of
//! streams per segment: `M…` with the segment metadata and `B…` with the
//! zlib-compressed contents. The `PmBRepSegment` contains the finished part as
//! an ACIS binary boundary representation, which is tessellated here.

use super::acis;
use super::ole::{CompoundFile, OLE_MAGIC};
use crate::mesh::{MeshWelder, RawMesh};
use flate2::read::ZlibDecoder;
use std::io::Read;

const BREP_SEGMENT: &str = "PmBRepSegment";
const SEGMENT_HEADER_LEN: usize = 18;
const MAX_SEGMENT_BYTES: u64 = 1 << 30;

// ---------------------------------------------------------------------------
// Segments
// ---------------------------------------------------------------------------

fn decompress_segment(data: &[u8]) -> Result<Vec<u8>, String> {
    let compressed = data
        .get(SEGMENT_HEADER_LEN..)
        .ok_or_else(|| "The Inventor boundary representation segment is truncated.".to_owned())?;
    let mut output = Vec::new();
    ZlibDecoder::new(compressed)
        .take(MAX_SEGMENT_BYTES)
        .read_to_end(&mut output)
        .map_err(|error| format!("Failed to decompress an Inventor segment: {error}"))?;
    Ok(output)
}

fn find_brep_segment(file: &CompoundFile<'_>) -> Result<Vec<u8>, String> {
    let segment_name: Vec<u8> = BREP_SEGMENT
        .encode_utf16()
        .flat_map(u16::to_le_bytes)
        .collect();
    for metadata in file.streams.iter().filter(|s| s.name.starts_with('M')) {
        let Some(contents) = file.streams.iter().find(|stream| {
            stream.name.starts_with('B') && stream.name.get(1..) == metadata.name.get(1..)
        }) else {
            continue;
        };
        let bytes = file.read_stream(metadata)?;
        if bytes
            .windows(segment_name.len())
            .any(|window| window == segment_name)
        {
            return decompress_segment(&file.read_stream(contents)?);
        }
    }
    Err("The file does not contain an Inventor part boundary representation.".to_owned())
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The IPT file is empty.".to_owned());
    }
    if !bytes.starts_with(OLE_MAGIC) {
        return Err("Not a valid Autodesk Inventor part file.".to_owned());
    }
    let file = CompoundFile::parse(bytes)?;
    let segment = find_brep_segment(&file)?;

    let mut welder = MeshWelder::new();
    let mut last_error = None;
    for offset in acis::find_sab(&segment) {
        let result = acis::Model::from_sab(&segment[offset..])
            .and_then(|model| Ok((model.tessellate()?, model.unit_mm())));
        match result {
            Ok((triangles, unit_mm)) => {
                for triangle in triangles {
                    welder.add_triangle(triangle.map(|point| (point * unit_mm).as_vec3()))?;
                }
            }
            Err(error) => last_error = Some(error),
        }
    }

    let mesh = welder.finish();
    if mesh.triangles.is_empty() {
        return Err(last_error
            .unwrap_or_else(|| "The IPT file does not contain any solid bodies.".to_owned()));
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn parses_example_ipt_file() {
        // An open 36 x 24 x 12 inch box with half inch walls.
        let bytes = std::fs::read("tests/fixtures/example.ipt").unwrap();
        let mesh = parse(&bytes).unwrap();
        let min = mesh
            .vertices
            .iter()
            .fold(Vec3::splat(f32::INFINITY), |acc, value| acc.min(*value));
        let max = mesh
            .vertices
            .iter()
            .fold(Vec3::splat(f32::NEG_INFINITY), |acc, value| acc.max(*value));
        assert!(
            (min - Vec3::new(-31.5, -31.5, 0.0)).length() < 1.0e-2,
            "min = {min}"
        );
        assert!(
            (max - Vec3::new(31.5, 31.5, 3.02)).length() < 1.0e-2,
            "max = {max}"
        );
        let volume: f64 = mesh
            .triangles
            .iter()
            .map(|triangle| {
                let [a, b, c] = triangle.map(|index| mesh.vertices[index as usize].as_dvec3());
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        // Less than the enclosing cylinder
        let limit = std::f64::consts::PI * 31.5f64.powi(2) * 3.02;
        assert!(volume > 0.0 && volume < limit, "volume = {volume}");
    }

    #[test]
    fn rejects_invalid_ipt_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not an inventor part").is_err());
        assert!(parse(OLE_MAGIC).is_err());
        let bytes = std::fs::read("tests/fixtures/example.ipt").unwrap();
        assert!(parse(&bytes[..bytes.len() / 4]).is_err());
    }
}
