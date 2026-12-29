use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;

struct Face {
    indices: Vec<i64>,
    vertex_count: usize,
    line_number: usize,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The OBJ file is empty.".to_owned());
    }

    let text = String::from_utf8_lossy(bytes);
    let text = text.strip_prefix('\u{feff}').unwrap_or(&text);
    let mut vertices = Vec::new();
    let mut faces = Vec::new();

    for (index, line) in text.lines().enumerate() {
        let line_number = index + 1;
        let content = line.split('#').next().unwrap_or("").trim();
        if content.is_empty() {
            continue;
        }
        let mut tokens = content.split_whitespace();
        match tokens.next().unwrap_or("") {
            "v" => {
                let x = next_coordinate(tokens.next(), line_number)?;
                let y = next_coordinate(tokens.next(), line_number)?;
                let z = next_coordinate(tokens.next(), line_number)?;
                vertices.push(Vec3::new(x, y, z));
            }
            "f" => {
                let mut indices = Vec::new();
                for token in tokens {
                    let vertex_token = token.split('/').next().unwrap_or("");
                    let value = vertex_token.parse::<i64>().map_err(|_| {
                        format!(
                            "Invalid OBJ at line {line_number}: invalid face vertex index '{vertex_token}'."
                        )
                    })?;
                    if value == 0 {
                        return Err(format!(
                            "Invalid OBJ at line {line_number}: face vertex index 0 is not allowed."
                        ));
                    }
                    indices.push(value);
                }
                if indices.len() < 3 {
                    return Err(format!(
                        "Invalid OBJ at line {line_number}: a face needs at least 3 vertices."
                    ));
                }
                faces.push(Face {
                    indices,
                    vertex_count: vertices.len(),
                    line_number,
                });
            }
            _ => {}
        }
    }

    if faces.is_empty() {
        return Err("The OBJ file does not contain any polygon faces.".to_owned());
    }

    let mut welder = MeshWelder::new();
    for face in &faces {
        let mut points = Vec::with_capacity(face.indices.len());
        for &value in &face.indices {
            let index = resolve_index(value, face.vertex_count, vertices.len(), face.line_number)?;
            points.push(vertices[index]);
        }
        for index in 1..points.len() - 1 {
            welder.add_triangle([points[0], points[index], points[index + 1]])?;
        }
    }
    Ok(welder.finish())
}

fn next_coordinate(token: Option<&str>, line_number: usize) -> Result<f32, String> {
    let token = token
        .ok_or_else(|| format!("Invalid OBJ at line {line_number}: missing vertex coordinate."))?;
    let value = token.parse::<f32>().map_err(|_| {
        format!("Invalid OBJ at line {line_number}: invalid vertex coordinate '{token}'.")
    })?;
    if !value.is_finite() {
        return Err(format!(
            "Invalid OBJ at line {line_number}: non-finite vertex coordinate."
        ));
    }
    Ok(value)
}

fn resolve_index(
    value: i64,
    vertex_count: usize,
    total_vertices: usize,
    line_number: usize,
) -> Result<usize, String> {
    let index = if value > 0 {
        usize::try_from(value - 1).ok()
    } else {
        value
            .checked_neg()
            .and_then(|distance| usize::try_from(distance).ok())
            .and_then(|distance| vertex_count.checked_sub(distance))
    };
    match index {
        Some(index) if index < total_vertices => Ok(index),
        _ => Err(format!(
            "Invalid OBJ at line {line_number}: face vertex index {value} is out of range."
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangulates_polygons_and_ignores_extra_records() {
        let bytes = b"\xef\xbb\xbf# quad\n\
            v 0 0 0\n\
            v 1 0 0\n\
            v 1 1 0\n\
            v 0 1 0\n\
            vt 0 0\n\
            vn 0 0 1\n\
            o quad\n\
            usemtl material\n\
            f 1/1/1 2/2/1 3/3/1 4/4/1 # face comment\n";
        let mesh = parse(bytes).unwrap();
        assert_eq!(
            mesh.vertices,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ]
        );
        assert_eq!(mesh.triangles, vec![[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn resolves_negative_indices_relative_to_current_vertices() {
        let bytes = b"v 0 0 0\n\
            v 1 0 0\n\
            v 0 1 0\n\
            f -3 -2 -1\n\
            v 1 1 0\n\
            f -3//1 -2//1 -1//1\n";
        let mesh = parse(bytes).unwrap();
        assert_eq!(mesh.vertices.len(), 4);
        assert_eq!(mesh.triangles, vec![[0, 1, 2], [1, 2, 3]]);
    }

    #[test]
    fn rejects_invalid_obj_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"v 0 0 0\n").is_err());
        assert!(parse(b"v 0 0 0\nv 1 0 0\nf 1 2\n").is_err());
        assert!(parse(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n").is_err());
        assert!(parse(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\nv 0 0 NaN\n").is_err());
        assert!(parse(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf -4 -2 -1\n").is_err());
        assert!(parse(b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n").is_err());
    }
}
