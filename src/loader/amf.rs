use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;
use quick_xml::events::Event;
use quick_xml::reader::Reader;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The AMF file is empty.".to_owned());
    }

    // Invalid characters in names or comments should not prevent loading.
    let text = String::from_utf8_lossy(bytes);
    let mut reader = Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    let mut unit = "millimeter".to_owned();
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    let mut current_x: Option<f32> = None;
    let mut current_y: Option<f32> = None;
    let mut current_z: Option<f32> = None;

    let mut current_v1: Option<u32> = None;
    let mut current_v2: Option<u32> = None;
    let mut current_v3: Option<u32> = None;

    let mut current_tag = String::new();
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) => {
                let name = e.local_name();
                current_tag = name.as_ref().to_owned();
                if name.as_ref() == "amf" {
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == "unit" {
                            unit = attr.value.into_owned();
                        }
                    }
                } else if name.as_ref() == "vertex" {
                    current_x = None;
                    current_y = None;
                    current_z = None;
                    for attr in e.attributes().flatten() {
                        let val = &attr.value;
                        if let Ok(f) = val.parse::<f32>() {
                            match attr.key.as_ref() {
                                "x" => current_x = Some(f),
                                "y" => current_y = Some(f),
                                "z" => current_z = Some(f),
                                _ => {}
                            }
                        }
                    }
                } else if name.as_ref() == "triangle" {
                    current_v1 = None;
                    current_v2 = None;
                    current_v3 = None;
                    for attr in e.attributes().flatten() {
                        let val = &attr.value;
                        if let Ok(u) = val.parse::<u32>() {
                            match attr.key.as_ref() {
                                "v1" => current_v1 = Some(u),
                                "v2" => current_v2 = Some(u),
                                "v3" => current_v3 = Some(u),
                                _ => {}
                            }
                        }
                    }
                }
            }
            Ok(Event::Empty(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == "vertex" {
                    let mut x = None;
                    let mut y = None;
                    let mut z = None;
                    for attr in e.attributes().flatten() {
                        let val = &attr.value;
                        if let Ok(f) = val.parse::<f32>() {
                            match attr.key.as_ref() {
                                "x" => x = Some(f),
                                "y" => y = Some(f),
                                "z" => z = Some(f),
                                _ => {}
                            }
                        }
                    }
                    if let (Some(x), Some(y), Some(z)) = (x, y, z) {
                        vertices.push(Vec3::new(x, y, z));
                    }
                } else if name.as_ref() == "triangle" {
                    let mut v1 = None;
                    let mut v2 = None;
                    let mut v3 = None;
                    for attr in e.attributes().flatten() {
                        let val = &attr.value;
                        if let Ok(u) = val.parse::<u32>() {
                            match attr.key.as_ref() {
                                "v1" => v1 = Some(u),
                                "v2" => v2 = Some(u),
                                "v3" => v3 = Some(u),
                                _ => {}
                            }
                        }
                    }
                    if let (Some(v1), Some(v2), Some(v3)) = (v1, v2, v3) {
                        triangles.push([v1, v2, v3]);
                    }
                }
            }
            Ok(Event::Text(ref e)) => {
                let text: &str = e.as_ref();
                let text = text.trim();
                if let Ok(f) = text.parse::<f32>() {
                    match current_tag.as_str() {
                        "x" => current_x = Some(f),
                        "y" => current_y = Some(f),
                        "z" => current_z = Some(f),
                        _ => {}
                    }
                }
                if let Ok(u) = text.parse::<u32>() {
                    match current_tag.as_str() {
                        "v1" => current_v1 = Some(u),
                        "v2" => current_v2 = Some(u),
                        "v3" => current_v3 = Some(u),
                        _ => {}
                    }
                }
            }
            Ok(Event::End(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == "vertex" {
                    if let (Some(x), Some(y), Some(z)) = (current_x, current_y, current_z) {
                        vertices.push(Vec3::new(x, y, z));
                    }
                } else if name.as_ref() == "triangle" {
                    if let (Some(v1), Some(v2), Some(v3)) = (current_v1, current_v2, current_v3) {
                        triangles.push([v1, v2, v3]);
                    }
                }
            }
            Ok(Event::Eof) => break,
            Err(err) => return Err(format!("Invalid AMF XML: {err}")),
            _ => {}
        }
        buf.clear();
    }

    if vertices.is_empty() {
        return Err("The AMF file contains no vertices.".to_owned());
    }
    if triangles.is_empty() {
        return Err("The AMF file contains no triangles.".to_owned());
    }

    let scale = unit_scale(&unit);
    let mut welder = MeshWelder::new();
    for tri in triangles {
        if tri[0] as usize >= vertices.len()
            || tri[1] as usize >= vertices.len()
            || tri[2] as usize >= vertices.len()
        {
            return Err("AMF triangle references out-of-range vertex index.".to_owned());
        }
        let a = vertices[tri[0] as usize] * scale;
        let b = vertices[tri[1] as usize] * scale;
        let c = vertices[tri[2] as usize] * scale;
        welder.add_triangle([a, b, c])?;
    }

    Ok(welder.finish())
}

fn unit_scale(unit: &str) -> f32 {
    match unit.to_ascii_lowercase().as_str() {
        "micron" => 0.001,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_amf_file() {
        let bytes = std::fs::read("tests/fixtures/example.amf").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.triangles.is_empty());
    }

    #[test]
    fn loads_files_with_invalid_characters() {
        let mut bytes = std::fs::read("tests/fixtures/example.amf").unwrap();
        let expected = parse(&bytes).unwrap();
        // A comment in Latin-1 instead of UTF-8, and a byte order mark.
        let end = bytes.iter().rposition(|byte| *byte == b'<').unwrap();
        bytes.splice(end..end, *b"<!-- Andr\xe9 -->");
        bytes.splice(0..0, *b"\xef\xbb\xbf");
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.vertices, expected.vertices);
        assert_eq!(mesh.triangles, expected.triangles);
    }
}
