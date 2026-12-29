use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;
use quick_xml::events::Event;
use quick_xml::reader::Reader;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The AMF file is empty.".to_owned());
    }

    let mut reader = Reader::from_reader(bytes);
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

    let mut current_tag = Vec::new();
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) => {
                let name = e.local_name();
                current_tag = name.as_ref().to_vec();
                if name.as_ref() == b"amf" {
                    for attr in e.attributes().flatten() {
                        if attr.key.as_ref() == b"unit" {
                            if let Ok(val) = std::str::from_utf8(&attr.value) {
                                unit = val.to_owned();
                            }
                        }
                    }
                } else if name.as_ref() == b"vertex" {
                    current_x = None;
                    current_y = None;
                    current_z = None;
                    for attr in e.attributes().flatten() {
                        if let Ok(val) = std::str::from_utf8(&attr.value) {
                            if let Ok(f) = val.parse::<f32>() {
                                match attr.key.as_ref() {
                                    b"x" => current_x = Some(f),
                                    b"y" => current_y = Some(f),
                                    b"z" => current_z = Some(f),
                                    _ => {}
                                }
                            }
                        }
                    }
                } else if name.as_ref() == b"triangle" {
                    current_v1 = None;
                    current_v2 = None;
                    current_v3 = None;
                    for attr in e.attributes().flatten() {
                        if let Ok(val) = std::str::from_utf8(&attr.value) {
                            if let Ok(u) = val.parse::<u32>() {
                                match attr.key.as_ref() {
                                    b"v1" => current_v1 = Some(u),
                                    b"v2" => current_v2 = Some(u),
                                    b"v3" => current_v3 = Some(u),
                                    _ => {}
                                }
                            }
                        }
                    }
                }
            }
            Ok(Event::Empty(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == b"vertex" {
                    let mut x = None;
                    let mut y = None;
                    let mut z = None;
                    for attr in e.attributes().flatten() {
                        if let Ok(val) = std::str::from_utf8(&attr.value) {
                            if let Ok(f) = val.parse::<f32>() {
                                match attr.key.as_ref() {
                                    b"x" => x = Some(f),
                                    b"y" => y = Some(f),
                                    b"z" => z = Some(f),
                                    _ => {}
                                }
                            }
                        }
                    }
                    if let (Some(x), Some(y), Some(z)) = (x, y, z) {
                        vertices.push(Vec3::new(x, y, z));
                    }
                } else if name.as_ref() == b"triangle" {
                    let mut v1 = None;
                    let mut v2 = None;
                    let mut v3 = None;
                    for attr in e.attributes().flatten() {
                        if let Ok(val) = std::str::from_utf8(&attr.value) {
                            if let Ok(u) = val.parse::<u32>() {
                                match attr.key.as_ref() {
                                    b"v1" => v1 = Some(u),
                                    b"v2" => v2 = Some(u),
                                    b"v3" => v3 = Some(u),
                                    _ => {}
                                }
                            }
                        }
                    }
                    if let (Some(v1), Some(v2), Some(v3)) = (v1, v2, v3) {
                        triangles.push([v1, v2, v3]);
                    }
                }
            }
            Ok(Event::Text(ref e)) => {
                if let Ok(text) = std::str::from_utf8(e.as_ref()) {
                    let text = text.trim();
                    if let Ok(f) = text.parse::<f32>() {
                        match current_tag.as_slice() {
                            b"x" => current_x = Some(f),
                            b"y" => current_y = Some(f),
                            b"z" => current_z = Some(f),
                            _ => {}
                        }
                    }
                    if let Ok(u) = text.parse::<u32>() {
                        match current_tag.as_slice() {
                            b"v1" => current_v1 = Some(u),
                            b"v2" => current_v2 = Some(u),
                            b"v3" => current_v3 = Some(u),
                            _ => {}
                        }
                    }
                }
            }
            Ok(Event::End(ref e)) => {
                let name = e.local_name();
                if name.as_ref() == b"vertex" {
                    if let (Some(x), Some(y), Some(z)) = (current_x, current_y, current_z) {
                        vertices.push(Vec3::new(x, y, z));
                    }
                } else if name.as_ref() == b"triangle" {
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
        if let Ok(bytes) = std::fs::read(".ai/example.amf") {
            let mesh = parse(&bytes).unwrap();
            assert!(!mesh.vertices.is_empty());
            assert!(!mesh.triangles.is_empty());
        }
    }
}
