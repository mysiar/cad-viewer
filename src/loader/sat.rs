//! ACIS save file loader for text (`.sat`) and binary (`.sab`) files.

use super::acis::Model;
use super::brep::weld;
use crate::mesh::RawMesh;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The SAT file is empty.".to_owned());
    }
    let model = if super::acis::find_sab(bytes).first() == Some(&0) {
        Model::from_sab(bytes)?
    } else {
        Model::from_sat(&String::from_utf8_lossy(bytes))?
    };
    let triangles = model.tessellate()?;
    let mesh = weld(&triangles, model.unit_mm())?;
    if mesh.triangles.is_empty() {
        return Err("The SAT file does not contain any solid geometry.".to_owned());
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_sat_file() {
        let bytes = std::fs::read("tests/fixtures/example.sat").unwrap();
        assert!(!parse(&bytes).unwrap().triangles.is_empty());
    }

    #[test]
    fn applies_the_file_unit() {
        // A sphere with a radius of 2 in a file that uses inches.
        let text = "400 6 1 0\n4 test 4 ACIS 4 date\n25.4 1e-06 1e-10\n\
            body $-1 $1 $-1 $-1 #\nlump $-1 $-1 $2 $0 #\n\
            shell $-1 $-1 $-1 $3 $-1 $1 #\n\
            face $-1 $-1 $-1 $2 $-1 $4 forward single #\n\
            sphere-surface $-1 0 0 0 2 1 0 0 0 0 1 forward_v I I I I #\n\
            End-of-ACIS-data\n";
        let mesh = parse(text.as_bytes()).unwrap();
        let top = mesh.vertices.iter().map(|v| v.z).fold(0.0, f32::max);
        assert!((top - 50.8).abs() < 0.2, "top = {top}");
    }

    #[test]
    fn rejects_invalid_sat_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not an ACIS file").is_err());
        assert!(parse(b"ACIS BinaryFile").is_err());
    }
}
