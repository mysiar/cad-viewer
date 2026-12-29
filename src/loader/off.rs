//! OFF (Object File Format) loader.
//!
//! Reads the ASCII and binary Geomview variants, including files with vertex
//! normals, colours, texture coordinates (`[ST][C][N]OFF`), and homogeneous
//! coordinates (`4OFF`). Only positions and faces are used.

use crate::mesh::{MeshWelder, RawMesh};
use glam::{Vec3, Vec4};

/// Vertex layout described by the header keyword.
#[derive(Clone, Copy, Default)]
struct Layout {
    texture: bool,
    color: bool,
    normal: bool,
    homogeneous: bool,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The OFF file is empty.".to_owned());
    }
    let line_end = bytes.iter().position(|byte| *byte == b'\n');
    if let Some(end) = line_end {
        let header = String::from_utf8_lossy(&bytes[..end]);
        let mut words = header.split_whitespace();
        if let (Some(keyword), Some("BINARY")) = (words.next(), words.next()) {
            if let Some((layout, "")) = split_keyword(keyword)? {
                return parse_binary(&bytes[end + 1..], layout);
            }
        }
    }
    parse_ascii(&String::from_utf8_lossy(bytes))
}

/// Splits a header keyword such as `CNOFF` from the text after it. Returns
/// `None` if there is no keyword, which is optional.
fn split_keyword(text: &str) -> Result<Option<(Layout, &str)>, String> {
    let mut rest = text;
    let mut take = |prefix: &str| match rest.strip_prefix(prefix) {
        Some(stripped) => {
            rest = stripped;
            true
        }
        None => false,
    };
    let layout = Layout {
        texture: take("ST"),
        color: take("C"),
        normal: take("N"),
        homogeneous: take("4"),
    };
    let any_dimension = take("n");
    if !take("OFF") {
        return Ok(None);
    }
    if any_dimension {
        return Err("OFF files with a custom dimension (nOFF) are not supported.".to_owned());
    }
    Ok(Some((layout, rest)))
}

// ---------------------------------------------------------------------------
// ASCII
// ---------------------------------------------------------------------------

fn parse_ascii(text: &str) -> Result<RawMesh, String> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut lines = text
        .lines()
        .enumerate()
        .map(|(index, line)| (index + 1, line.split('#').next().unwrap_or("").trim()))
        .filter(|(_, line)| !line.is_empty());
    let mut next_line = |expected: &str| {
        lines
            .next()
            .ok_or_else(|| format!("Invalid OFF: the file ends before its {expected}."))
    };

    let (mut line_number, mut counts) = next_line("element counts")?;
    let mut layout = Layout::default();
    if let Some((header, rest)) = split_keyword(counts)? {
        layout = header;
        // Some writers put the counts right after the keyword.
        counts = rest.trim();
        if counts.is_empty() {
            (line_number, counts) = next_line("element counts")?;
        }
    }
    let mut tokens = counts.split_whitespace();
    let vertex_count: usize = number(tokens.next(), "vertex count", line_number)?;
    let face_count: usize = number(tokens.next(), "face count", line_number)?;

    let mut vertices = Vec::new();
    for _ in 0..vertex_count {
        let (line_number, line) = next_line("last vertex")?;
        // Normals, colours, and texture coordinates may follow.
        let mut tokens = line.split_whitespace();
        let mut coordinate = || number(tokens.next(), "vertex coordinate", line_number);
        let mut vertex = Vec4::new(coordinate()?, coordinate()?, coordinate()?, 1.0);
        if layout.homogeneous {
            vertex.w = coordinate()?;
        }
        let position = position(vertex).ok_or_else(|| {
            format!("Invalid OFF at line {line_number}: invalid vertex position.")
        })?;
        vertices.push(position);
    }

    let mut welder = MeshWelder::new();
    let mut corners = Vec::new();
    for _ in 0..face_count {
        let (line_number, line) = next_line("last face")?;
        // A colour may follow the vertex indices.
        let mut tokens = line.split_whitespace();
        let count: usize = number(tokens.next(), "face vertex count", line_number)?;
        corners.clear();
        for _ in 0..count {
            let index: usize = number(tokens.next(), "face vertex index", line_number)?;
            let corner = vertices.get(index).ok_or_else(|| {
                format!(
                    "Invalid OFF at line {line_number}: face vertex index {index} is out of range."
                )
            })?;
            corners.push(*corner);
        }
        add_face(&mut welder, &corners)?;
    }
    finish(welder)
}

fn number<T: std::str::FromStr>(
    token: Option<&str>,
    name: &str,
    line_number: usize,
) -> Result<T, String> {
    let token =
        token.ok_or_else(|| format!("Invalid OFF at line {line_number}: missing {name}."))?;
    token
        .parse()
        .map_err(|_| format!("Invalid OFF at line {line_number}: invalid {name} '{token}'."))
}

// ---------------------------------------------------------------------------
// Binary
// ---------------------------------------------------------------------------

/// Reads big-endian 32-bit values.
struct Reader<'a> {
    values: std::slice::Iter<'a, [u8; 4]>,
}

impl Reader<'_> {
    fn next(&mut self) -> Result<[u8; 4], String> {
        self.values
            .next()
            .copied()
            .ok_or_else(|| "The binary OFF file is truncated.".to_owned())
    }

    fn float(&mut self) -> Result<f32, String> {
        self.next().map(f32::from_be_bytes)
    }

    fn index(&mut self) -> Result<usize, String> {
        usize::try_from(i32::from_be_bytes(self.next()?))
            .map_err(|_| "The binary OFF file contains a negative count or index.".to_owned())
    }

    fn skip(&mut self, count: usize) -> Result<(), String> {
        for _ in 0..count {
            self.next()?;
        }
        Ok(())
    }
}

fn parse_binary(data: &[u8], layout: Layout) -> Result<RawMesh, String> {
    let mut reader = Reader {
        values: data.as_chunks::<4>().0.iter(),
    };
    let vertex_count = reader.index()?;
    let face_count = reader.index()?;
    reader.skip(1)?;

    let extra = usize::from(layout.normal) * 3
        + usize::from(layout.color) * 4
        + usize::from(layout.texture) * 2;
    let mut vertices = Vec::new();
    for _ in 0..vertex_count {
        let mut vertex = Vec4::new(reader.float()?, reader.float()?, reader.float()?, 1.0);
        if layout.homogeneous {
            vertex.w = reader.float()?;
        }
        reader.skip(extra)?;
        vertices.push(
            position(vertex)
                .ok_or_else(|| "The binary OFF file has an invalid vertex position.".to_owned())?,
        );
    }

    let mut welder = MeshWelder::new();
    let mut corners = Vec::new();
    for _ in 0..face_count {
        corners.clear();
        for _ in 0..reader.index()? {
            let index = reader.index()?;
            corners.push(*vertices.get(index).ok_or_else(|| {
                format!("Invalid binary OFF: face vertex index {index} is out of range.")
            })?);
        }
        let color_components = reader.index()?;
        reader.skip(color_components)?;
        add_face(&mut welder, &corners)?;
    }
    finish(welder)
}

// ---------------------------------------------------------------------------
// Mesh
// ---------------------------------------------------------------------------

fn position(vertex: Vec4) -> Option<Vec3> {
    let position = vertex.truncate() / vertex.w;
    position.is_finite().then_some(position)
}

/// Adds a polygon, or a line for a face with only two vertices.
fn add_face(welder: &mut MeshWelder, corners: &[Vec3]) -> Result<(), String> {
    if let [start, end] = *corners {
        return welder.add_line([start, end]);
    }
    for pair in corners.windows(2).skip(1) {
        welder.add_triangle([corners[0], pair[0], pair[1]])?;
    }
    Ok(())
}

fn finish(welder: MeshWelder) -> Result<RawMesh, String> {
    let mesh = welder.finish();
    if mesh.is_empty() {
        return Err("The OFF file does not contain any polygon faces.".to_owned());
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_off_file() {
        let bytes = std::fs::read("tests/fixtures/example.off").unwrap();
        assert!(!parse(&bytes).unwrap().triangles.is_empty());
    }

    #[test]
    fn keeps_the_orientation_of_polygons() {
        let text = "OFF\n8 6 0\n-.5 -.5 -.5\n.5 -.5 -.5\n.5 .5 -.5\n-.5 .5 -.5\n\
            -.5 -.5 .5\n.5 -.5 .5\n.5 .5 .5\n-.5 .5 .5\n\
            4 0 3 2 1\n4 4 5 6 7\n4 0 1 5 4\n4 1 2 6 5\n4 2 3 7 6\n4 3 0 4 7\n";
        let mesh = parse(text.as_bytes()).unwrap();
        assert_eq!(mesh.vertices.len(), 8);
        assert_eq!(mesh.triangles.len(), 12);
        assert!(mesh
            .vertices
            .iter()
            .all(|vertex| vertex.abs() == Vec3::splat(0.5)));
        // All faces of the cube point outwards.
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|index| mesh.vertices[index as usize]);
            assert!((b - a).cross(c - a).dot(a + b + c) > 0.0);
        }
    }

    #[test]
    fn parses_header_variants() {
        let body = "0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";
        for header in [
            "OFF\n3 1 0\n",
            "OFF 3 1 0\n",
            "OFF3 1 0\n",
            "3 1 0\n",
            "\u{feff}# comment\r\n\r\nOFF # comment\r\n3 1\r\n",
        ] {
            let mesh = parse(format!("{header}{body}").as_bytes()).unwrap();
            assert_eq!(mesh.triangles, [[0, 1, 2]], "{header}");
            assert_eq!(mesh.vertices, [Vec3::ZERO, Vec3::X, Vec3::Y]);
        }
    }

    #[test]
    fn ignores_vertex_attributes_and_face_colors() {
        let mesh = parse(
            b"STCNOFF\n3 2 0\n\
              0 0 0 0 0 1 255 0 0 255 0 0\n\
              1 0 0 0 0 1 255 0 0 255 0 0\n\
              0 1 0 0 0 1 255 0 0 255 0 0\n\
              3 0 1 2 0.5 0.5 0.5\n\
              2 0 1\n",
        )
        .unwrap();
        assert_eq!(mesh.triangles, [[0, 1, 2]]);
        assert_eq!(mesh.lines, [[0, 1]]);

        let mesh = parse(b"4OFF\n3 1 0\n0 0 0 1\n2 0 0 2\n0 4 0 4\n3 0 1 2\n").unwrap();
        assert_eq!(mesh.vertices, [Vec3::ZERO, Vec3::X, Vec3::Y]);
    }

    #[test]
    fn parses_binary_files() {
        let mut bytes = b"COFF BINARY\n".to_vec();
        let ints = |bytes: &mut Vec<u8>, values: &[i32]| {
            bytes.extend(values.iter().flat_map(|value| value.to_be_bytes()));
        };
        ints(&mut bytes, &[4, 1, 0]);
        for [x, y] in [[0.0f32, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]] {
            for value in [x, y, 0.0, 1.0, 0.0, 0.0, 1.0] {
                bytes.extend(value.to_be_bytes());
            }
        }
        ints(&mut bytes, &[4, 0, 1, 2, 3, 1, 7]);
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles, [[0, 1, 2], [0, 2, 3]]);
        assert_eq!(mesh.vertices[2], Vec3::new(1.0, 1.0, 0.0));
        assert!(parse(&bytes[..bytes.len() - 4]).is_err());
    }

    #[test]
    fn rejects_invalid_off_data() {
        for data in [
            "",
            "not an off file",
            "OFF",
            "OFF\n3 1 0\n0 0 0\n",
            "OFF\n-1 1 0\n",
            "OFF\n1 1 0\n0 0 x\n3 0 0 0\n",
            "OFF\n1 1 0\n0 0 nan\n3 0 0 0\n",
            "OFF\n1 1 0\n0 0 0\n3 0 0 1\n",
            "OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1\n",
            "OFF\n3 0 0\n0 0 0\n1 0 0\n0 1 0\n",
            "OFF\n99999999999 1 0\n0 0 0\n",
            "nOFF\n2\n3 1 0\n",
            "OFF BINARY\n\0\0\0\x01",
        ] {
            assert!(parse(data.as_bytes()).is_err(), "{data}");
        }
    }
}
