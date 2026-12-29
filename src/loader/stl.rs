use super::ModelFormat;
use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, ModelFormat), String> {
    if bytes.is_empty() {
        return Err("The STL file is empty.".to_owned());
    }
    if is_binary(bytes) {
        Ok((parse_binary(bytes)?, ModelFormat::StlBinary))
    } else {
        Ok((parse_ascii(bytes)?, ModelFormat::StlAscii))
    }
}

fn is_binary(bytes: &[u8]) -> bool {
    if bytes.len() < 84 {
        return false;
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]);
    let expected = 84u64 + count as u64 * 50;
    if expected == bytes.len() as u64 {
        return true;
    }
    if bytes.starts_with(b"solid") {
        return false;
    }
    expected <= bytes.len() as u64 && count > 0
}

fn parse_binary(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.len() < 84 {
        return Err("The binary STL file is too short.".to_owned());
    }
    let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
    let expected = 84u64 + count as u64 * 50;
    if expected > bytes.len() as u64 {
        return Err(format!(
            "The binary STL file is truncated (expected {expected} bytes, got {}).",
            bytes.len()
        ));
    }
    if count == 0 {
        return Err("The STL file contains no triangles.".to_owned());
    }

    let mut welder = MeshWelder::new();
    for index in 0..count {
        let base = 84 + index * 50;
        let read = |offset: usize| -> f32 {
            let start = base + offset;
            f32::from_le_bytes([
                bytes[start],
                bytes[start + 1],
                bytes[start + 2],
                bytes[start + 3],
            ])
        };
        let a = Vec3::new(read(12), read(16), read(20));
        let b = Vec3::new(read(24), read(28), read(32));
        let c = Vec3::new(read(36), read(40), read(44));
        welder.add_triangle([a, b, c])?;
    }
    Ok(welder.finish())
}

fn parse_ascii(bytes: &[u8]) -> Result<RawMesh, String> {
    let text = String::from_utf8_lossy(bytes);
    let mut welder = MeshWelder::new();
    let mut triangle = [Vec3::ZERO; 3];
    let mut vertex_count = 0usize;

    for (line_index, line) in text.lines().enumerate() {
        let mut tokens = line.split_whitespace();
        let Some(first) = tokens.next() else {
            continue;
        };
        if !first.eq_ignore_ascii_case("vertex") {
            continue;
        }
        let mut next = || -> Result<f32, String> {
            let token = tokens.next().ok_or_else(|| {
                format!(
                    "Invalid ASCII STL at line {}: missing vertex coordinate.",
                    line_index + 1
                )
            })?;
            let value = token.parse::<f32>().map_err(|_| {
                format!(
                    "Invalid ASCII STL at line {}: invalid vertex coordinate '{token}'.",
                    line_index + 1
                )
            })?;
            if !value.is_finite() {
                return Err(format!(
                    "Invalid ASCII STL at line {}: non-finite vertex coordinate.",
                    line_index + 1
                ));
            }
            Ok(value)
        };
        let vertex = Vec3::new(next()?, next()?, next()?);
        triangle[vertex_count] = vertex;
        vertex_count += 1;
        if vertex_count == 3 {
            welder.add_triangle(triangle)?;
            vertex_count = 0;
        }
    }

    if vertex_count != 0 {
        return Err("Invalid ASCII STL: incomplete triangle.".to_owned());
    }
    if welder.triangle_count() == 0 {
        return Err("The STL file contains no triangles.".to_owned());
    }
    Ok(welder.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn binary_stl(triangles: &[[Vec3; 3]]) -> Vec<u8> {
        let mut bytes = vec![0u8; 80];
        bytes[..12].copy_from_slice(b"test binary\0");
        bytes.extend_from_slice(&(triangles.len() as u32).to_le_bytes());
        for triangle in triangles {
            bytes.extend_from_slice(&[0u8; 12]);
            for vertex in triangle {
                bytes.extend_from_slice(&vertex.x.to_le_bytes());
                bytes.extend_from_slice(&vertex.y.to_le_bytes());
                bytes.extend_from_slice(&vertex.z.to_le_bytes());
            }
            bytes.extend_from_slice(&0u16.to_le_bytes());
        }
        bytes
    }

    #[test]
    fn parses_binary_stl() {
        let triangle = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
        ];
        let bytes = binary_stl(&[triangle]);
        let (mesh, format) = parse(&bytes).unwrap();
        assert_eq!(format, ModelFormat::StlBinary);
        assert_eq!(mesh.triangles, vec![[0, 1, 2]]);
        assert_eq!(mesh.vertices, triangle.to_vec());
    }

    #[test]
    fn parses_ascii_stl_and_welds_vertices() {
        let ascii = b"solid test\n\
facet normal 0 0 1\n\
outer loop\n\
vertex 0 0 0\n\
vertex 1 0 0\n\
vertex 0 1 0\n\
endloop\n\
endfacet\n\
facet normal 0 0 1\n\
outer loop\n\
vertex 1 0 0\n\
vertex 1 1 0\n\
vertex 0 1 0\n\
endloop\n\
endfacet\n\
endsolid test\n";
        let (mesh, format) = parse(ascii).unwrap();
        assert_eq!(format, ModelFormat::StlAscii);
        assert_eq!(mesh.vertices.len(), 4);
        assert_eq!(mesh.triangles, vec![[0, 1, 2], [1, 3, 2]]);
    }

    #[test]
    fn rejects_empty_and_truncated_files() {
        assert!(parse(&[]).is_err());
        let mut bytes = binary_stl(&[[Vec3::ZERO, Vec3::X, Vec3::Y]]);
        bytes.truncate(bytes.len() - 1);
        assert!(parse(&bytes).is_err());
        assert!(parse(b"solid empty\nendsolid empty\n").is_err());
    }
}
