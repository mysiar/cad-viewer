use crate::mesh::RawMesh;
use glam::{Affine3A, Mat3, Vec3};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use std::collections::HashMap;
use std::io::{Cursor, Read, Seek};
use std::rc::Rc;
use zip::ZipArchive;

#[derive(Clone)]
struct ComponentRef {
    object_id: String,
    path: Option<String>,
    transform: Affine3A,
}

struct ModelObject {
    mesh: Option<RawMesh>,
    components: Vec<ComponentRef>,
}

struct BuildItem {
    object_id: String,
    transform: Affine3A,
}

struct ModelPart {
    unit: String,
    objects: HashMap<String, ModelObject>,
    build_items: Vec<BuildItem>,
}

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, usize), String> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|error| format!("Invalid 3MF archive: {error}"))?;
    let names = archive
        .file_names()
        .map(|name| name.map(|name| name.into_owned()))
        .collect::<Result<Vec<String>, _>>()
        .map_err(|error| format!("Invalid 3MF archive: {error}"))?;

    let root_path = if let Some(rels) = read_entry(&mut archive, &names, "_rels/.rels")? {
        find_model_target(&rels)?.unwrap_or_else(|| "3D/3dmodel.model".to_owned())
    } else if find_entry(&names, "3D/3dmodel.model").is_some() {
        "3D/3dmodel.model".to_owned()
    } else {
        fallback_model_part(&names)?
    };

    let mut parts: HashMap<String, Rc<ModelPart>> = HashMap::new();
    let root = get_part(&mut archive, &names, &mut parts, &root_path)?;

    let scale = Affine3A::from_scale(Vec3::splat(unit_scale(&root.unit)));
    let items: Vec<BuildItem> = if root.build_items.is_empty() {
        root.objects
            .keys()
            .map(|object_id| BuildItem {
                object_id: object_id.clone(),
                transform: Affine3A::IDENTITY,
            })
            .collect()
    } else {
        root.build_items
            .iter()
            .map(|item| BuildItem {
                object_id: item.object_id.clone(),
                transform: item.transform,
            })
            .collect()
    };

    let mut flattened = RawMesh::default();
    let mut stack = Vec::new();
    for item in items {
        let initial = scale * item.transform;
        flatten_object(
            &mut archive,
            &names,
            &mut parts,
            &root_path,
            &item.object_id,
            initial,
            &mut flattened,
            &mut stack,
        )?;
    }

    if flattened.triangles.is_empty() {
        return Err("The 3MF file does not contain any renderable mesh geometry.".to_owned());
    }
    let object_count = parts.values().map(|part| part.objects.len()).sum();
    Ok((flattened, object_count))
}

fn get_part<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    names: &[String],
    parts: &mut HashMap<String, Rc<ModelPart>>,
    path: &str,
) -> Result<Rc<ModelPart>, String> {
    let key = normalize_path(path).to_ascii_lowercase();
    if let Some(part) = parts.get(&key) {
        return Ok(part.clone());
    }
    let data = read_entry(archive, names, path)?
        .ok_or_else(|| format!("3MF model part '{path}' is missing from the archive."))?;
    let part = Rc::new(parse_model_part(&data, path)?);
    parts.insert(key, part.clone());
    Ok(part)
}

#[allow(clippy::too_many_arguments)]
fn flatten_object<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    names: &[String],
    parts: &mut HashMap<String, Rc<ModelPart>>,
    part_path: &str,
    object_id: &str,
    transform: Affine3A,
    output: &mut RawMesh,
    stack: &mut Vec<(String, String)>,
) -> Result<(), String> {
    if stack.len() > 64 {
        return Err("3MF object hierarchy is too deeply nested.".to_owned());
    }
    let key = (
        normalize_path(part_path).to_ascii_lowercase(),
        object_id.to_owned(),
    );
    if stack.contains(&key) {
        return Err(format!(
            "3MF object hierarchy contains a cycle at object {object_id}."
        ));
    }
    stack.push(key);

    let part = get_part(archive, names, parts, part_path)?;
    let object = part
        .objects
        .get(object_id)
        .ok_or_else(|| format!("3MF object {object_id} was not found in '{part_path}'."))?;

    if let Some(mesh) = &object.mesh {
        if !mesh.triangles.is_empty() {
            output.append_transformed(&mesh.vertices, &mesh.triangles, transform)?;
        }
    }

    let components = object.components.clone();
    for component in components {
        let target_path = match &component.path {
            Some(path) => resolve_relative(part_path, path),
            None => part_path.to_owned(),
        };
        flatten_object(
            archive,
            names,
            parts,
            &target_path,
            &component.object_id,
            transform * component.transform,
            output,
            stack,
        )?;
    }

    stack.pop();
    Ok(())
}

fn parse_model_part(data: &[u8], path: &str) -> Result<ModelPart, String> {
    let mut reader = Reader::from_reader(data);
    reader.config_mut().trim_text(true);
    let mut unit = "millimeter".to_owned();
    let mut objects = HashMap::new();
    let mut build_items = Vec::new();
    let mut current_object: Option<(String, ModelObject)> = None;
    let mut in_vertices = false;
    let mut in_triangles = false;

    loop {
        let event = reader
            .read_event()
            .map_err(|error| format!("Invalid 3MF XML in '{path}': {error}"))?;
        match event {
            Event::Start(start) => match start.local_name().as_ref() {
                b"model" => {
                    if let Some(value) = attribute(&start, b"unit") {
                        unit = value;
                    }
                }
                b"object" => {
                    let id = attribute(&start, b"id").ok_or_else(|| {
                        format!("3MF object in '{path}' is missing an id attribute.")
                    })?;
                    current_object = Some((
                        id,
                        ModelObject {
                            mesh: None,
                            components: Vec::new(),
                        },
                    ));
                }
                b"vertices" => {
                    if let Some((_, object)) = current_object.as_mut() {
                        object.mesh.get_or_insert_with(RawMesh::default);
                        in_vertices = true;
                    }
                }
                b"triangles" => {
                    if let Some((_, object)) = current_object.as_mut() {
                        object.mesh.get_or_insert_with(RawMesh::default);
                        in_triangles = true;
                    }
                }
                b"vertex" if in_vertices => parse_vertex(&start, current_object.as_mut())?,
                b"triangle" if in_triangles => parse_triangle(&start, current_object.as_mut())?,
                b"component" => parse_component(&start, current_object.as_mut())?,
                b"item" => build_items.push(parse_item(&start)?),
                _ => {}
            },
            Event::Empty(start) => match start.local_name().as_ref() {
                b"vertex" if in_vertices => parse_vertex(&start, current_object.as_mut())?,
                b"triangle" if in_triangles => parse_triangle(&start, current_object.as_mut())?,
                b"component" => parse_component(&start, current_object.as_mut())?,
                b"item" => build_items.push(parse_item(&start)?),
                _ => {}
            },
            Event::End(end) => match end.local_name().as_ref() {
                b"vertices" => in_vertices = false,
                b"triangles" => in_triangles = false,
                b"object" => {
                    if let Some((id, object)) = current_object.take() {
                        objects.insert(id, object);
                    }
                }
                _ => {}
            },
            Event::Eof => break,
            _ => {}
        }
    }

    Ok(ModelPart {
        unit,
        objects,
        build_items,
    })
}

fn parse_vertex(
    start: &BytesStart<'_>,
    current: Option<&mut (String, ModelObject)>,
) -> Result<(), String> {
    let Some((_, object)) = current else {
        return Ok(());
    };
    let x = parse_f32_attribute(start, b"x")?;
    let y = parse_f32_attribute(start, b"y")?;
    let z = parse_f32_attribute(start, b"z")?;
    let vertex = Vec3::new(x, y, z);
    if !vertex.is_finite() {
        return Err("3MF mesh contains a non-finite vertex.".to_owned());
    }
    object
        .mesh
        .get_or_insert_with(RawMesh::default)
        .vertices
        .push(vertex);
    Ok(())
}

fn parse_triangle(
    start: &BytesStart<'_>,
    current: Option<&mut (String, ModelObject)>,
) -> Result<(), String> {
    let Some((_, object)) = current else {
        return Ok(());
    };
    let v1 = parse_u32_attribute(start, b"v1")?;
    let v2 = parse_u32_attribute(start, b"v2")?;
    let v3 = parse_u32_attribute(start, b"v3")?;
    object
        .mesh
        .get_or_insert_with(RawMesh::default)
        .triangles
        .push([v1, v2, v3]);
    Ok(())
}

fn parse_component(
    start: &BytesStart<'_>,
    current: Option<&mut (String, ModelObject)>,
) -> Result<(), String> {
    let Some((_, object)) = current else {
        return Ok(());
    };
    let object_id = attribute(start, b"objectid")
        .ok_or_else(|| "3MF component is missing an objectid attribute.".to_owned())?;
    let path = attribute(start, b"path");
    let transform = match attribute(start, b"transform") {
        Some(value) => parse_transform(&value)?,
        None => Affine3A::IDENTITY,
    };
    object.components.push(ComponentRef {
        object_id,
        path,
        transform,
    });
    Ok(())
}

fn parse_item(start: &BytesStart<'_>) -> Result<BuildItem, String> {
    let object_id = attribute(start, b"objectid")
        .ok_or_else(|| "3MF build item is missing an objectid attribute.".to_owned())?;
    let transform = match attribute(start, b"transform") {
        Some(value) => parse_transform(&value)?,
        None => Affine3A::IDENTITY,
    };
    Ok(BuildItem {
        object_id,
        transform,
    })
}

fn parse_transform(value: &str) -> Result<Affine3A, String> {
    let mut values = [0.0f32; 12];
    let mut count = 0usize;
    for token in value.split_whitespace() {
        if count >= values.len() {
            return Err("3MF transform has too many values.".to_owned());
        }
        let parsed = token
            .parse::<f32>()
            .map_err(|_| format!("Invalid 3MF transform value '{token}'."))?;
        if !parsed.is_finite() {
            return Err("3MF transform contains a non-finite value.".to_owned());
        }
        values[count] = parsed;
        count += 1;
    }
    if count != values.len() {
        return Err(format!("3MF transform has {} values, expected 12.", count));
    }
    let matrix = Mat3::from_cols(
        Vec3::new(values[0], values[1], values[2]),
        Vec3::new(values[3], values[4], values[5]),
        Vec3::new(values[6], values[7], values[8]),
    );
    let translation = Vec3::new(values[9], values[10], values[11]);
    Ok(Affine3A::from_mat3_translation(matrix, translation))
}

fn parse_f32_attribute(start: &BytesStart<'_>, name: &[u8]) -> Result<f32, String> {
    let value = attribute(start, name).ok_or_else(|| {
        format!(
            "3MF element is missing '{}' attribute.",
            String::from_utf8_lossy(name)
        )
    })?;
    value.parse::<f32>().map_err(|_| {
        format!(
            "Invalid 3MF '{}' value '{value}'.",
            String::from_utf8_lossy(name)
        )
    })
}

fn parse_u32_attribute(start: &BytesStart<'_>, name: &[u8]) -> Result<u32, String> {
    let value = attribute(start, name).ok_or_else(|| {
        format!(
            "3MF element is missing '{}' attribute.",
            String::from_utf8_lossy(name)
        )
    })?;
    value.parse::<u32>().map_err(|_| {
        format!(
            "Invalid 3MF '{}' value '{value}'.",
            String::from_utf8_lossy(name)
        )
    })
}

fn attribute(start: &BytesStart<'_>, name: &[u8]) -> Option<String> {
    for attribute in start.attributes().flatten() {
        if attribute.key.local_name().as_ref() == name {
            return Some(String::from_utf8_lossy(&attribute.value).into_owned());
        }
    }
    None
}

fn read_entry<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    names: &[String],
    path: &str,
) -> Result<Option<Vec<u8>>, String> {
    let Some(actual) = find_entry(names, path) else {
        return Ok(None);
    };
    let mut file = archive
        .by_name(&actual)
        .map_err(|error| format!("Failed to open '{actual}' in 3MF archive: {error}"))?;
    let capacity = (file.size() as usize).min(256 * 1024 * 1024);
    let mut data = Vec::with_capacity(capacity);
    file.read_to_end(&mut data)
        .map_err(|error| format!("Failed to read '{actual}' from 3MF archive: {error}"))?;
    Ok(Some(data))
}

fn find_entry(names: &[String], path: &str) -> Option<String> {
    let wanted = normalize_path(path);
    names
        .iter()
        .find(|name| normalize_path(name).eq_ignore_ascii_case(&wanted))
        .cloned()
}

fn fallback_model_part(names: &[String]) -> Result<String, String> {
    if let Some(entry) = find_entry(names, "3D/3dmodel.model") {
        return Ok(entry);
    }
    names
        .iter()
        .filter(|name| name.to_ascii_lowercase().ends_with(".model"))
        .min_by_key(|name| name.len())
        .cloned()
        .ok_or_else(|| "The 3MF archive does not contain a 3D model part.".to_owned())
}

fn find_model_target(data: &[u8]) -> Result<Option<String>, String> {
    let mut reader = Reader::from_reader(data);
    reader.config_mut().trim_text(true);
    loop {
        match reader
            .read_event()
            .map_err(|error| format!("Invalid 3MF relationships XML: {error}"))?
        {
            Event::Start(start) | Event::Empty(start) => {
                if start.local_name().as_ref() == b"Relationship" {
                    let rel_type = attribute(&start, b"Type").unwrap_or_default();
                    if rel_type.to_ascii_lowercase().contains("3dmodel") {
                        if let Some(target) = attribute(&start, b"Target") {
                            return Ok(Some(normalize_path(&target)));
                        }
                    }
                }
            }
            Event::Eof => return Ok(None),
            _ => {}
        }
    }
}

fn normalize_path(path: &str) -> String {
    let replaced = path.replace('\\', "/");
    let mut segments = Vec::new();
    for segment in replaced.split('/') {
        match segment {
            "" | "." => {}
            ".." => {
                segments.pop();
            }
            other => segments.push(other),
        }
    }
    segments.join("/")
}

fn resolve_relative(part_path: &str, target: &str) -> String {
    if target.starts_with('/') || target.starts_with('\\') {
        return normalize_path(target);
    }
    let base = normalize_path(part_path);
    match base.rsplit_once('/') {
        Some((directory, _)) => normalize_path(&format!("{directory}/{target}")),
        None => normalize_path(target),
    }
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
    use std::io::Write;

    fn build_zip(entries: &[(&str, &str)]) -> Vec<u8> {
        let mut cursor = Cursor::new(Vec::new());
        {
            let mut writer = zip::ZipWriter::new(&mut cursor);
            let options = zip::write::SimpleFileOptions::default()
                .compression_method(zip::CompressionMethod::Stored);
            for (name, contents) in entries {
                writer.start_file(*name, options).unwrap();
                writer.write_all(contents.as_bytes()).unwrap();
            }
            writer.finish().unwrap();
        }
        cursor.into_inner()
    }

    #[test]
    fn loads_component_parts_with_transforms() {
        let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/model.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"#;
        let root = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="2" type="model">
      <components>
        <component objectid="1" p:path="/3D/Objects/part.model" transform="1 0 0 0 1 0 0 0 1 10 0 0" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06"/>
      </components>
    </object>
  </resources>
  <build>
    <item objectid="2" transform="1 0 0 0 1 0 0 0 1 0 5 0"/>
  </build>
</model>"#;
        let part = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model">
      <mesh>
        <vertices>
          <vertex x="1" y="0" z="0"/>
          <vertex x="0" y="1" z="0"/>
          <vertex x="0" y="0" z="1"/>
        </vertices>
        <triangles>
          <triangle v1="0" v2="1" v3="2"/>
        </triangles>
      </mesh>
    </object>
  </resources>
  <build/>
</model>"#;
        let bytes = build_zip(&[
            ("_rels/.rels", rels),
            ("3D/model.model", root),
            ("3D/Objects/part.model", part),
        ]);
        let (mesh, objects) = parse(&bytes).unwrap();
        assert_eq!(objects, 2);
        assert_eq!(mesh.triangles, vec![[0, 1, 2]]);
        assert_eq!(
            mesh.vertices,
            vec![
                Vec3::new(11.0, 5.0, 0.0),
                Vec3::new(10.0, 6.0, 0.0),
                Vec3::new(10.0, 5.0, 1.0),
            ]
        );
    }

    #[test]
    fn parses_transforms_and_units() {
        let transform = parse_transform("0 1 0 -1 0 0 0 0 1 10 20 30").unwrap();
        let point = transform.transform_point3(Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(point, Vec3::new(8.0, 21.0, 33.0));
        assert!(parse_transform("1 2 3").is_err());
        assert_eq!(unit_scale("centimeter"), 10.0);
        assert_eq!(unit_scale("inch"), 25.4);
        assert_eq!(unit_scale("millimeter"), 1.0);
    }

    #[test]
    fn normalizes_and_resolves_paths() {
        assert_eq!(
            normalize_path("/3D/Objects/../Objects/part.model"),
            "3D/Objects/part.model"
        );
        assert_eq!(
            resolve_relative("3D/model.model", "/3D/Objects/part.model"),
            "3D/Objects/part.model"
        );
        assert_eq!(
            resolve_relative("3D/model.model", "Objects/part.model"),
            "3D/Objects/part.model"
        );
    }
}
