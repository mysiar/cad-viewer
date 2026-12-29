//! PLY (Polygon File Format, Stanford) loader.
//!
//! Reads ASCII and binary files of either byte order. Vertex positions, faces,
//! triangle strips, and edges are used; all other elements and properties are
//! skipped as described by the header.

use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;

const MAX_LIST_ITEMS: usize = 1 << 20;

#[derive(Clone, Copy, PartialEq)]
enum Encoding {
    Ascii,
    LittleEndian,
    BigEndian,
}

#[derive(Clone, Copy)]
enum Scalar {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl Scalar {
    fn parse(name: &str) -> Result<Self, String> {
        Ok(match name {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => return Err(format!("Unknown PLY property type '{name}'.")),
        })
    }

    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }

    /// Decodes a value from its little-endian bytes.
    fn decode(self, b: [u8; 8]) -> f64 {
        match self {
            Self::I8 => f64::from(b[0] as i8),
            Self::U8 => f64::from(b[0]),
            Self::I16 => f64::from(i16::from_le_bytes([b[0], b[1]])),
            Self::U16 => f64::from(u16::from_le_bytes([b[0], b[1]])),
            Self::I32 => f64::from(i32::from_le_bytes([b[0], b[1], b[2], b[3]])),
            Self::U32 => f64::from(u32::from_le_bytes([b[0], b[1], b[2], b[3]])),
            Self::F32 => f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]])),
            Self::F64 => f64::from_le_bytes(b),
        }
    }
}

struct Property {
    name: String,
    /// The type of the item count, for list properties.
    count: Option<Scalar>,
    value: Scalar,
}

struct Element {
    name: String,
    count: usize,
    properties: Vec<Property>,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The PLY file is empty.".to_owned());
    }
    let mut reader = Reader {
        data: bytes,
        pos: 0,
        encoding: Encoding::Ascii,
    };
    let elements = parse_header(&mut reader)?;
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut faces: Vec<Vec<f64>> = Vec::new();
    let mut strips: Vec<Vec<f64>> = Vec::new();
    let mut edges: Vec<[f64; 2]> = Vec::new();
    for element in &elements {
        let position = |names: &[&str]| {
            element
                .properties
                .iter()
                .position(|property| names.contains(&property.name.as_str()))
        };
        let axes = [position(&["x"]), position(&["y"]), position(&["z"])];
        let indices = position(&["vertex_indices", "vertex_index"]);
        let ends = [position(&["vertex1"]), position(&["vertex2"])];
        if element.name == "vertex" && axes[..2].contains(&None) {
            return Err("The PLY vertices have no x and y coordinates.".to_owned());
        }
        if element.properties.is_empty() {
            continue;
        }
        let mut values: Vec<Vec<f64>> = vec![Vec::new(); element.properties.len()];
        for _ in 0..element.count {
            for (property, values) in element.properties.iter().zip(&mut values) {
                reader.property(property, values)?;
            }
            let first = |index: Option<usize>| {
                index
                    .and_then(|index| values[index].first().copied())
                    .unwrap_or(0.0)
            };
            match element.name.as_str() {
                "vertex" => vertices.push(Vec3::from(axes.map(|axis| first(axis) as f32))),
                "face" => faces.extend(indices.map(|index| values[index].clone())),
                "tristrips" => strips.extend(indices.map(|index| values[index].clone())),
                "edge" if !ends.contains(&None) => edges.push(ends.map(first)),
                _ => {}
            }
        }
    }

    let vertex = |index: f64| -> Result<Vec3, String> {
        if index >= 0.0 && (index as usize) < vertices.len() {
            Ok(vertices[index as usize])
        } else {
            Err(format!("PLY vertex index {index} is out of range."))
        }
    };
    let mut welder = MeshWelder::new();
    for face in &faces {
        let corners = face
            .iter()
            .map(|index| vertex(*index))
            .collect::<Result<Vec<_>, _>>()?;
        for index in 2..corners.len() {
            welder.add_triangle([corners[0], corners[index - 1], corners[index]])?;
        }
    }
    for strip in &strips {
        // A strip ends at -1; every second triangle is reversed.
        for run in strip.split(|index| *index < 0.0) {
            for (position, corners) in run.windows(3).enumerate() {
                let (b, c) = if position % 2 == 0 { (1, 2) } else { (2, 1) };
                welder.add_triangle([
                    vertex(corners[0])?,
                    vertex(corners[b])?,
                    vertex(corners[c])?,
                ])?;
            }
        }
    }
    if welder.triangle_count() == 0 {
        for [a, b] in edges {
            welder.add_line([vertex(a)?, vertex(b)?])?;
        }
    }
    let mesh = welder.finish();
    if mesh.is_empty() {
        return Err(if vertices.is_empty() {
            "The PLY file does not contain any geometry.".to_owned()
        } else {
            "The PLY file contains only points, which cannot be displayed.".to_owned()
        });
    }
    Ok(mesh)
}

fn parse_header(reader: &mut Reader<'_>) -> Result<Vec<Element>, String> {
    if reader.line().as_deref() != Some("ply") {
        return Err("The file does not start with a PLY header.".to_owned());
    }
    let mut encoding = None;
    let mut elements: Vec<Element> = Vec::new();
    loop {
        let line = reader
            .line()
            .ok_or_else(|| "The PLY header is not terminated.".to_owned())?;
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["end_header"] => break,
            ["format", name, ..] => {
                encoding = Some(match *name {
                    "ascii" => Encoding::Ascii,
                    "binary_little_endian" => Encoding::LittleEndian,
                    "binary_big_endian" => Encoding::BigEndian,
                    _ => return Err(format!("Unknown PLY format '{name}'.")),
                });
            }
            ["element", name, count] => elements.push(Element {
                name: (*name).to_owned(),
                count: count
                    .parse()
                    .map_err(|_| format!("Invalid PLY element count '{count}'."))?,
                properties: Vec::new(),
            }),
            ["property", rest @ ..] => {
                let element = elements
                    .last_mut()
                    .ok_or_else(|| "A PLY property precedes all elements.".to_owned())?;
                let property = match rest {
                    ["list", count, value, name] => Property {
                        name: (*name).to_owned(),
                        count: Some(Scalar::parse(count)?),
                        value: Scalar::parse(value)?,
                    },
                    [value, name] => Property {
                        name: (*name).to_owned(),
                        count: None,
                        value: Scalar::parse(value)?,
                    },
                    _ => return Err(format!("Invalid PLY header line '{line}'.")),
                };
                element.properties.push(property);
            }
            // Comments, object information, and unknown keywords.
            _ => {}
        }
    }
    reader.encoding = encoding.ok_or_else(|| "The PLY header has no format line.".to_owned())?;
    Ok(elements)
}

struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    encoding: Encoding,
}

impl Reader<'_> {
    /// The next header line. Lines end with LF, CR LF, or a single CR.
    fn line(&mut self) -> Option<String> {
        let rest = self.data.get(self.pos..).filter(|rest| !rest.is_empty())?;
        let end = rest.iter().position(|byte| matches!(byte, b'\n' | b'\r'))?;
        let crlf = rest[end..].starts_with(b"\r\n");
        self.pos += end + 1 + usize::from(crlf);
        Some(String::from_utf8_lossy(&rest[..end]).trim().to_owned())
    }

    fn scalar(&mut self, kind: Scalar) -> Result<f64, String> {
        let truncated = || "The PLY file ends unexpectedly.".to_owned();
        let rest = &self.data[self.pos..];
        if self.encoding == Encoding::Ascii {
            let start = rest
                .iter()
                .position(|byte| !byte.is_ascii_whitespace())
                .ok_or_else(truncated)?;
            let len = rest[start..]
                .iter()
                .position(u8::is_ascii_whitespace)
                .unwrap_or(rest.len() - start);
            self.pos += start + len;
            let word = String::from_utf8_lossy(&rest[start..start + len]);
            return word
                .parse()
                .map_err(|_| format!("Invalid number '{word}' in the PLY file."));
        }
        let size = kind.size();
        let source = rest.get(..size).ok_or_else(truncated)?;
        let mut value = [0; 8];
        value[..size].copy_from_slice(source);
        if self.encoding == Encoding::BigEndian {
            value[..size].reverse();
        }
        self.pos += size;
        Ok(kind.decode(value))
    }

    fn property(&mut self, property: &Property, values: &mut Vec<f64>) -> Result<(), String> {
        values.clear();
        let count = match property.count {
            Some(kind) => self.scalar(kind)?,
            None => 1.0,
        };
        if !(0.0..=MAX_LIST_ITEMS as f64).contains(&count) {
            return Err(format!("Invalid PLY list length {count}."));
        }
        for _ in 0..count as usize {
            values.push(self.scalar(property.value)?);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HEADER: &str = "element vertex 4\nproperty float x\nproperty float y\n\
        property double z\nproperty uchar red\nelement face 1\n\
        property list uchar int vertex_indices\nend_header\n";

    fn binary(big: bool) -> Vec<u8> {
        let name = if big { "big" } else { "little" };
        let mut data = format!("ply\nformat binary_{name}_endian 1.0\n{HEADER}").into_bytes();
        let mut push = |bytes: &[u8]| {
            if big {
                data.extend(bytes.iter().rev());
            } else {
                data.extend(bytes);
            }
        };
        for [x, y] in [[0.0f32, 0.0], [2.0, 0.0], [2.0, 3.0], [0.0, 3.0]] {
            push(&x.to_le_bytes());
            push(&y.to_le_bytes());
            push(&5.0f64.to_le_bytes());
            push(&[255]);
        }
        push(&[4]);
        for index in 0..4i32 {
            push(&index.to_le_bytes());
        }
        data
    }

    #[test]
    fn parses_example_ply_file() {
        let bytes = std::fs::read("tests/fixtures/example.ply").unwrap();
        assert!(!parse(&bytes).unwrap().triangles.is_empty());
    }

    #[test]
    fn parses_ascii_quads_with_extra_properties() {
        let text = format!(
            "ply \r\nformat ascii 1.0\ncomment test\n{HEADER}\
             0 0 5 1\n2 0 5 1\n2 3 5 1\n0 3 5 1\n4 0 1 2 3\n"
        );
        let mesh = parse(text.as_bytes()).unwrap();
        assert_eq!((mesh.vertices.len(), mesh.triangles.len()), (4, 2));
        assert_eq!(mesh.vertices[2], Vec3::new(2.0, 3.0, 5.0));
    }

    #[test]
    fn parses_both_byte_orders() {
        for big in [false, true] {
            let mesh = parse(&binary(big)).unwrap();
            assert_eq!((mesh.vertices.len(), mesh.triangles.len()), (4, 2));
            assert_eq!(mesh.vertices[2], Vec3::new(2.0, 3.0, 5.0));
        }
    }

    #[test]
    fn parses_triangle_strips_and_edges() {
        let head = "ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\n\
            property float y\nproperty float z\n";
        let points = "0 0 0\n1 0 0\n0 1 0\n1 1 0\n";
        let strips = format!(
            "{head}element tristrips 1\nproperty list int int vertex_indices\nend_header\n\
             {points}6 0 1 2 3 -1 0\n"
        );
        assert_eq!(parse(strips.as_bytes()).unwrap().triangles.len(), 2);
        let edges = format!(
            "{head}element edge 2\nproperty int vertex1\nproperty int vertex2\nend_header\n\
             {points}0 1\n1 2\n"
        );
        assert_eq!(parse(edges.as_bytes()).unwrap().lines.len(), 2);
    }

    #[test]
    fn rejects_invalid_ply_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"solid test\n").is_err());
        assert!(parse(b"ply\nformat ascii 1.0\nelement vertex 1\n").is_err());
        let data = binary(false);
        assert!(parse(&data[..data.len() - 1]).is_err());
        let text = format!("ply\nformat ascii 1.0\n{HEADER}0 0 0 1\n0 0 0 1\n0 0 0 1\n0 0 0 1\n");
        assert!(parse(format!("{text}3 0 1 9\n").as_bytes()).is_err());
        assert!(parse(format!("{text}0\n").as_bytes()).is_err());
    }
}
