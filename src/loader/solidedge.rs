//! Solid Edge part (`.par`) and sheet metal (`.psm`) loader.
//!
//! The files are OLE2 compound documents. Their `PARASOLID` folder has the
//! finished bodies as Parasolid data, next to sketches and the changes for the
//! feature history, which are not needed.

use super::brep::weld;
use super::ole::{CompoundFile, OLE_MAGIC};
use super::parasolid;
use crate::mesh::RawMesh;

/// Parasolid models are stored in metres.
const MILLIMETRES: f64 = 1000.0;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The Solid Edge file is empty.".to_owned());
    }
    if !bytes.starts_with(OLE_MAGIC) {
        return Err("The file is not a Solid Edge part.".to_owned());
    }
    let file = CompoundFile::parse(bytes)?;
    let mut triangles = Vec::new();
    let mut found = false;
    for stream in file.streams.iter().filter(|stream| is_body(&stream.name)) {
        let data = file.read_stream(stream)?;
        let Some(start) = data.windows(4).position(|window| window == b"PS\0\0") else {
            continue;
        };
        found = true;
        triangles.extend(
            parasolid::tessellate_stream(&data[start..])
                .map_err(|error| format!("The Solid Edge part could not be displayed: {error}"))?,
        );
    }
    if !found {
        return Err("The file does not contain a Solid Edge part body.".to_owned());
    }
    weld(&triangles, MILLIMETRES)
}

/// Bodies are in `STREAM0.P_B`, or `STREAM0.X_B` in other versions.
fn is_body(name: &str) -> bool {
    name.strip_prefix("STREAM")
        .and_then(|rest| rest.strip_suffix(".P_B").or(rest.strip_suffix(".X_B")))
        .is_some_and(|number| !number.is_empty() && number.bytes().all(|b| b.is_ascii_digit()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_par_file() {
        let bytes = std::fs::read("tests/fixtures/example.par").unwrap();
        let mesh = parse(&bytes).unwrap();
        let corner = |pick: fn(glam::Vec3, glam::Vec3) -> glam::Vec3| {
            mesh.vertices.iter().copied().reduce(pick).unwrap()
        };
        let (low, high) = (corner(glam::Vec3::min), corner(glam::Vec3::max));
        let size = high - low;
        let expected = glam::Vec3::new(15.0, 142.007, 27.262);
        assert!((size - expected).abs().max_element() < 0.01, "{size}");

        let mut edges = std::collections::HashMap::new();
        for triangle in &mesh.triangles {
            for side in 0..3 {
                let (a, b) = (triangle[side], triangle[(side + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        assert!(edges.values().all(|count| count % 2 == 0));
    }

    #[test]
    fn recognises_body_streams() {
        assert!(is_body("STREAM0.P_B"));
        assert!(is_body("STREAM0.X_B"));
        for name in [
            "STREAM0.D_B",
            "STREAM.P_B",
            "SKETCH.P_B",
            "DESIGNREGIONS.P_B",
        ] {
            assert!(!is_body(name), "{name}");
        }
    }

    #[test]
    fn rejects_invalid_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"#!/bin/sh").is_err());
        assert!(parse(OLE_MAGIC).is_err());
        let bytes = std::fs::read("tests/fixtures/example.par").unwrap();
        assert!(parse(&bytes[..4096]).is_err());
        let other = std::fs::read("tests/fixtures/example.ipt").unwrap();
        assert!(parse(&other).unwrap_err().contains("does not contain"));
    }
}
