use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;
use quick_xml::events::Event;
use quick_xml::reader::Reader;
use std::collections::HashMap;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The DAE file is empty.".to_owned());
    }

    // Invalid characters in names or comments should not prevent loading.
    let text = String::from_utf8_lossy(bytes);
    let mut reader = Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    let mut unit_scale = 1000.0f32; // default meters (1.0 m = 1000 mm)
    let mut float_arrays: HashMap<String, Vec<f32>> = HashMap::new();
    let mut triangles_list: Vec<Vec<u32>> = Vec::new();

    let mut current_id = String::new();
    let mut current_tag = String::new();
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) => {
                let name = e.local_name();
                current_tag = name.as_ref().to_owned();
                if name.as_ref() == "unit" {
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == "meter" {
                            let val = &attr.value;
                            if let Ok(m) = val.parse::<f32>() {
                                unit_scale = m * 1000.0;
                            }
                        }
                    }
                } else if name.as_ref() == "float_array" {
                    current_id.clear();
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == "id" {
                            current_id = attr.value.into_owned();
                        }
                    }
                } else if name.as_ref() == "p" {
                    current_tag = "p".to_owned();
                }
            }
            Ok(Event::Empty(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == "unit" {
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == "meter" {
                            let val = &attr.value;
                            if let Ok(m) = val.parse::<f32>() {
                                unit_scale = m * 1000.0;
                            }
                        }
                    }
                }
            }
            Ok(Event::Text(ref e)) => {
                let text: &str = e.as_ref();
                if current_tag.as_str() == "float_array" && !current_id.is_empty() {
                    let nums: Vec<f32> = text
                        .split_whitespace()
                        .filter_map(|s| s.parse::<f32>().ok())
                        .collect();
                    if !nums.is_empty() {
                        float_arrays.insert(current_id.clone(), nums);
                    }
                } else if current_tag.as_str() == "p" {
                    let indices: Vec<u32> = text
                        .split_whitespace()
                        .filter_map(|s| s.parse::<u32>().ok())
                        .collect();
                    if !indices.is_empty() {
                        triangles_list.push(indices);
                    }
                }
            }
            Ok(Event::End(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == "float_array" {
                    current_id.clear();
                }
            }
            Ok(Event::Eof) => break,
            Err(err) => return Err(format!("Invalid DAE XML: {err}")),
            _ => {}
        }
        buf.clear();
    }

    if float_arrays.is_empty() {
        return Err("The DAE file contains no position arrays.".to_owned());
    }
    if triangles_list.is_empty() {
        return Err("The DAE file contains no triangle index primitives.".to_owned());
    }

    let positions = float_arrays
        .values()
        .next()
        .ok_or_else(|| "No vertex positions found in DAE file.".to_owned())?;
    if positions.len() % 3 != 0 {
        return Err("Invalid DAE vertex positions count.".to_owned());
    }

    let mut vertices = Vec::with_capacity(positions.len() / 3);
    for chunk in positions.chunks(3) {
        if chunk.len() == 3 {
            vertices.push(Vec3::new(chunk[0], chunk[1], chunk[2]) * unit_scale);
        }
    }

    let mut welder = MeshWelder::new();
    for indices in triangles_list {
        let stride = 1;
        if indices.len() >= 3 {
            for tri in indices.chunks_exact(3 * stride) {
                let i0 = tri[0] as usize;
                let i1 = tri[stride] as usize;
                let i2 = tri[stride * 2] as usize;
                if i0 >= vertices.len() || i1 >= vertices.len() || i2 >= vertices.len() {
                    return Err("DAE triangle references out-of-range vertex index.".to_owned());
                }
                welder.add_triangle([vertices[i0], vertices[i1], vertices[i2]])?;
            }
        }
    }

    let mesh = welder.finish();
    if mesh.triangles.is_empty() {
        return Err("The DAE file contains no triangles.".to_owned());
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_dae_file() {
        let bytes = std::fs::read("tests/fixtures/example.dae").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(!mesh.vertices.is_empty());
        assert!(!mesh.triangles.is_empty());
    }

    #[test]
    fn loads_files_with_invalid_characters() {
        let mut bytes = std::fs::read("tests/fixtures/example.dae").unwrap();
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
