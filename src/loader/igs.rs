//! IGES (`.igs` / `.iges`) loader.
//!
//! The loader reads the IGES directory and parameter records, decodes common
//! transformation and curve entities, and tessellates trimmed parametric
//! surfaces (entity 144) over their trim boundaries. Supported underlying
//! surfaces are planes (entity 108) and surfaces of revolution (entity 120).

use crate::mesh::{MeshWelder, RawMesh};
use glam::{DVec2, DVec3, Vec3};
use std::collections::HashMap;
use std::f64::consts::PI;

const ANGULAR_STEP: f64 = 2.0 * PI / 64.0;

// ---------------------------------------------------------------------------
// Affine transforms (3 x 4, row-major, column-vector convention)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
struct Transform {
    m: [[f64; 3]; 3],
    t: DVec3,
}

impl Transform {
    fn identity() -> Self {
        Self {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: DVec3::ZERO,
        }
    }

    fn from_rows(rows: [[f64; 4]; 3]) -> Self {
        Self {
            m: [
                [rows[0][0], rows[0][1], rows[0][2]],
                [rows[1][0], rows[1][1], rows[1][2]],
                [rows[2][0], rows[2][1], rows[2][2]],
            ],
            t: DVec3::new(rows[0][3], rows[1][3], rows[2][3]),
        }
    }

    fn mul(self, other: Self) -> Self {
        let mut m = [[0.0; 3]; 3];
        for (row, out_row) in m.iter_mut().enumerate() {
            for (col, out_cell) in out_row.iter_mut().enumerate() {
                *out_cell = (0..3).map(|k| self.m[row][k] * other.m[k][col]).sum();
            }
        }
        let t = self.mul_vec(other.t) + self.t;
        Self { m, t }
    }

    fn mul_vec(self, v: DVec3) -> DVec3 {
        DVec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }

    fn apply(self, p: DVec3) -> DVec3 {
        self.mul_vec(p) + self.t
    }

    fn inverse(self) -> Option<Self> {
        let m = self.m;
        let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        if det.abs() < 1.0e-18 {
            return None;
        }
        let inv_det = 1.0 / det;
        let inv = [
            [
                (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det,
                (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det,
                (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det,
            ],
            [
                (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det,
                (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det,
                (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det,
            ],
            [
                (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det,
                (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det,
                (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det,
            ],
        ];
        let translation = self.mul_vec(self.t) * -1.0;
        Some(Self {
            m: inv,
            t: Self {
                m: inv,
                t: DVec3::ZERO,
            }
            .mul_vec(translation),
        })
    }

    fn normal(self, normal: DVec3) -> DVec3 {
        let transformed = self.inverse().map_or_else(
            || self.mul_vec(normal),
            |inverse| {
                let m = inverse.m;
                DVec3::new(
                    m[0][0] * normal.x + m[1][0] * normal.y + m[2][0] * normal.z,
                    m[0][1] * normal.x + m[1][1] * normal.y + m[2][1] * normal.z,
                    m[0][2] * normal.x + m[1][2] * normal.y + m[2][2] * normal.z,
                )
            },
        );
        if transformed.length_squared() > 1.0e-30 {
            transformed.normalize()
        } else if normal.length_squared() > 1.0e-30 {
            normal.normalize()
        } else {
            DVec3::Z
        }
    }
}

// ---------------------------------------------------------------------------
// IGES record and entity parsing
// ---------------------------------------------------------------------------

struct Entity {
    entity_type: u32,
    transform: usize,
    params: Vec<String>,
}

struct IgesFile {
    entities: HashMap<usize, Entity>,
}

fn parse_integer_bytes(bytes: &[u8], label: &str) -> Result<i64, String> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| format!("Invalid UTF-8 in IGES {label}."))?
        .trim();
    text.parse::<i64>()
        .map_err(|_| format!("Invalid IGES integer for {label}: '{text}'."))
}

fn parse_usize_bytes(bytes: &[u8], label: &str) -> Result<usize, String> {
    let value = parse_integer_bytes(bytes, label)?;
    if value < 0 {
        return Err(format!("IGES {label} must not be negative."));
    }
    usize::try_from(value).map_err(|_| format!("IGES {label} is too large."))
}

fn parse_optional_usize_bytes(bytes: &[u8], label: &str) -> Result<usize, String> {
    let text = std::str::from_utf8(bytes)
        .map_err(|_| format!("Invalid UTF-8 in IGES {label}."))?
        .trim();
    if text.is_empty() {
        Ok(0)
    } else {
        parse_usize_bytes(bytes, label)
    }
}

fn parse_integer_text(token: &str, label: &str) -> Result<i64, String> {
    let text = token.trim();
    text.parse::<i64>()
        .map_err(|_| format!("Invalid IGES integer for {label}: '{token}'."))
}

fn parse_usize_text(token: &str, label: &str) -> Result<usize, String> {
    let value = parse_integer_text(token, label)?;
    if value < 0 {
        return Err(format!("IGES {label} must not be negative."));
    }
    usize::try_from(value).map_err(|_| format!("IGES {label} is too large."))
}

fn parse_u32_text(token: &str, label: &str) -> Result<u32, String> {
    let value = parse_integer_text(token, label)?;
    if value < 0 {
        return Err(format!("IGES {label} must not be negative."));
    }
    u32::try_from(value).map_err(|_| format!("IGES {label} is too large."))
}

fn parse_f64_text(token: &str, label: &str) -> Result<f64, String> {
    let normalized = token.trim().replace('D', "E").replace('d', "e");
    let value = normalized
        .parse::<f64>()
        .map_err(|_| format!("Invalid IGES real number for {label}: '{token}'."))?;
    if !value.is_finite() {
        return Err(format!("IGES {label} must be finite."));
    }
    Ok(value)
}

fn tokenize_parameters(data: &[u8]) -> Result<Vec<String>, String> {
    let mut tokens = Vec::new();
    let mut index = 0usize;
    let len = data.len();
    loop {
        while index < len && (data[index] == b' ' || data[index] == b'\t') {
            index += 1;
        }
        if index >= len || data[index] == b';' {
            break;
        }
        if data[index] == b',' {
            tokens.push(String::new());
            index += 1;
            continue;
        }
        let start = index;
        let mut digits_end = index;
        while digits_end < len && data[digits_end].is_ascii_digit() {
            digits_end += 1;
        }
        if digits_end > start
            && digits_end < len
            && (data[digits_end] == b'H' || data[digits_end] == b'h')
        {
            let count_text = std::str::from_utf8(&data[start..digits_end])
                .map_err(|_| "Invalid IGES Hollerith length.".to_owned())?;
            let count = count_text
                .parse::<usize>()
                .map_err(|_| "Invalid IGES Hollerith length.".to_owned())?;
            let content_start = digits_end + 1;
            let content_end = content_start
                .checked_add(count)
                .ok_or_else(|| "IGES Hollerith string length overflow.".to_owned())?;
            if content_end > len {
                return Err("IGES Hollerith string is truncated.".to_owned());
            }
            tokens.push(String::from_utf8_lossy(&data[content_start..content_end]).into_owned());
            index = content_end;
            while index < len && (data[index] == b' ' || data[index] == b'\t') {
                index += 1;
            }
            if index < len {
                if data[index] == b',' {
                    index += 1;
                } else if data[index] == b';' {
                    break;
                }
            }
            continue;
        }
        let mut end = index;
        while end < len && data[end] != b',' && data[end] != b';' {
            end += 1;
        }
        let token = String::from_utf8_lossy(&data[index..end]).trim().to_owned();
        tokens.push(token);
        if end >= len || data[end] == b';' {
            break;
        }
        index = end + 1;
    }
    Ok(tokens)
}

impl IgesFile {
    fn parse(bytes: &[u8]) -> Result<Self, String> {
        let mut directory_lines: Vec<Vec<u8>> = Vec::new();
        let mut parameter_lines: HashMap<usize, Vec<u8>> = HashMap::new();
        let mut saw_data = false;

        for raw in bytes.split(|&byte| byte == b'\n') {
            let raw = raw.strip_suffix(b"\r").unwrap_or(raw);
            if raw.is_empty() {
                continue;
            }
            let mut line = raw.to_vec();
            if line.len() > 80 {
                line.truncate(80);
            } else if line.len() < 80 {
                line.resize(80, b' ');
            }
            match line[72] {
                b'D' => {
                    directory_lines.push(line);
                    saw_data = true;
                }
                b'P' => {
                    let sequence = parse_usize_bytes(&line[73..80], "parameter line number")?;
                    if parameter_lines
                        .insert(sequence, line[..64].to_vec())
                        .is_some()
                    {
                        return Err(format!(
                            "IGES parameter line number {sequence} appears more than once."
                        ));
                    }
                    saw_data = true;
                }
                b'S' | b'G' | b'T' => saw_data = true,
                _ => {}
            }
        }

        if !saw_data || directory_lines.is_empty() || parameter_lines.is_empty() {
            return Err("Not a valid IGES file: missing directory or parameter data.".to_owned());
        }
        if !directory_lines.len().is_multiple_of(2) {
            return Err("The IGES directory section is truncated.".to_owned());
        }

        let mut entities = HashMap::with_capacity(directory_lines.len() / 2);
        for pair in directory_lines.as_chunks::<2>().0 {
            let first = &pair[0];
            let second = &pair[1];
            let entity_type = u32::try_from(parse_integer_bytes(&first[0..8], "entity type")?)
                .map_err(|_| "IGES entity type is out of range.".to_owned())?;
            let second_type = u32::try_from(parse_integer_bytes(&second[0..8], "entity type")?)
                .map_err(|_| "IGES entity type is out of range.".to_owned())?;
            if entity_type != second_type {
                return Err(format!(
                    "IGES directory entry has mismatched entity types {entity_type} and {second_type}."
                ));
            }
            let id = parse_usize_bytes(&first[73..80], "directory sequence number")?;
            let parameter_pointer = parse_usize_bytes(&first[8..16], "parameter data pointer")?;
            let transform = parse_optional_usize_bytes(&first[48..56], "transform pointer")?;
            let parameter_count = parse_usize_bytes(&second[24..32], "parameter line count")?;
            if parameter_count == 0 {
                return Err(format!("IGES entity {id} has a zero parameter line count."));
            }
            let mut data = Vec::with_capacity(parameter_count * 64);
            for offset in 0..parameter_count {
                let line_number = parameter_pointer
                    .checked_add(offset)
                    .ok_or_else(|| "IGES parameter line number overflow.".to_owned())?;
                let line = parameter_lines.get(&line_number).ok_or_else(|| {
                    format!("IGES entity {id} references missing parameter line {line_number}.")
                })?;
                data.extend_from_slice(line);
            }

            let mut params = tokenize_parameters(&data)?;
            if params.is_empty() {
                return Err(format!("IGES entity {id} has empty parameter data."));
            }
            let leading_type =
                parse_u32_text(&params[0], "parameter entity type").map_err(|_| {
                    format!("IGES entity {id} parameter data does not start with an entity type.")
                })?;
            if leading_type != entity_type {
                return Err(format!(
                    "IGES entity {id} parameter type {leading_type} does not match directory type {entity_type}."
                ));
            }
            params.remove(0);

            if entities
                .insert(
                    id,
                    Entity {
                        entity_type,
                        transform,
                        params,
                    },
                )
                .is_some()
            {
                return Err(format!(
                    "IGES directory sequence {id} appears more than once."
                ));
            }
        }
        if entities.is_empty() {
            return Err("The IGES file does not contain any entities.".to_owned());
        }
        Ok(Self { entities })
    }

    fn entity(&self, id: usize) -> Result<&Entity, String> {
        self.entities
            .get(&id)
            .ok_or_else(|| format!("IGES entity {id} is missing."))
    }

    fn param_token(&self, id: usize, index: usize, label: &str) -> Result<&str, String> {
        let entity = self.entity(id)?;
        entity
            .params
            .get(index)
            .map(String::as_str)
            .ok_or_else(|| format!("IGES entity {id} is missing {label}."))
    }

    fn param_usize(&self, id: usize, index: usize, label: &str) -> Result<usize, String> {
        parse_usize_text(self.param_token(id, index, label)?, label)
    }

    fn param_f64(&self, id: usize, index: usize, label: &str) -> Result<f64, String> {
        parse_f64_text(self.param_token(id, index, label)?, label)
    }

    fn entity_transform(&self, id: usize) -> Result<Transform, String> {
        let entity = self.entity(id)?;
        if entity.transform == 0 {
            return Ok(Transform::identity());
        }
        let matrix_entity = self.entity(entity.transform)?;
        if matrix_entity.entity_type != 124 {
            return Err(format!(
                "IGES entity {id} references transform {} of type {}, expected 124.",
                entity.transform, matrix_entity.entity_type
            ));
        }
        let mut values = [0.0f64; 12];
        for (index, slot) in values.iter_mut().enumerate() {
            let token = self.param_token(entity.transform, index, "transformation matrix value")?;
            *slot = parse_f64_text(token, "IGES transformation matrix value")?;
        }
        Ok(Transform::from_rows([
            [values[0], values[1], values[2], values[3]],
            [values[4], values[5], values[6], values[7]],
            [values[8], values[9], values[10], values[11]],
        ]))
    }
}

// ---------------------------------------------------------------------------
// Curve sampling
// ---------------------------------------------------------------------------

fn append_polyline(output: &mut Vec<DVec3>, points: &[DVec3]) {
    if points.is_empty() {
        return;
    }
    if let Some(last) = output.last() {
        if (*last - points[0]).length_squared() <= 1.0e-20 {
            output.extend_from_slice(&points[1..]);
            return;
        }
    }
    output.extend_from_slice(points);
}

fn sample_curve(
    file: &IgesFile,
    id: usize,
    parent: Transform,
    depth: usize,
) -> Result<Vec<DVec3>, String> {
    if depth > 128 {
        return Err("IGES curve nesting is too deep.".to_owned());
    }
    let entity = file.entity(id)?;
    let world = parent.mul(file.entity_transform(id)?);
    match entity.entity_type {
        110 => {
            let mut coords = [0.0f64; 6];
            for (index, slot) in coords.iter_mut().enumerate() {
                let token = file.param_token(id, index, "line endpoint coordinate")?;
                *slot = parse_f64_text(token, "IGES line endpoint coordinate")?;
            }
            let first = world.apply(DVec3::new(coords[0], coords[1], coords[2]));
            let second = world.apply(DVec3::new(coords[3], coords[4], coords[5]));
            Ok(vec![first, second])
        }
        100 => {
            let zt = file.param_f64(id, 0, "arc plane Z coordinate")?;
            let center_x = file.param_f64(id, 1, "arc center X")?;
            let center_y = file.param_f64(id, 2, "arc center Y")?;
            let start_x = file.param_f64(id, 3, "arc start X")?;
            let start_y = file.param_f64(id, 4, "arc start Y")?;
            let end_x = file.param_f64(id, 5, "arc end X")?;
            let end_y = file.param_f64(id, 6, "arc end Y")?;
            let start_vector = DVec2::new(start_x - center_x, start_y - center_y);
            let end_vector = DVec2::new(end_x - center_x, end_y - center_y);
            let radius = start_vector.length();
            if radius <= 1.0e-12 || end_vector.length() <= 1.0e-12 {
                return Err(format!("IGES circular arc entity {id} has zero radius."));
            }
            let start_angle = start_vector.y.atan2(start_vector.x);
            let end_angle = end_vector.y.atan2(end_vector.x);
            let mut sweep = end_angle - start_angle;
            if sweep <= 1.0e-12 {
                sweep += 2.0 * PI;
            }
            if sweep <= 1.0e-12 {
                sweep += 2.0 * PI;
            }
            let steps = ((sweep.abs() / ANGULAR_STEP).ceil() as usize).max(16);
            let mut points = Vec::with_capacity(steps + 1);
            for step in 0..=steps {
                let angle = start_angle + sweep * (step as f64 / steps as f64);
                let local = DVec3::new(
                    center_x + radius * angle.cos(),
                    center_y + radius * angle.sin(),
                    zt,
                );
                points.push(world.apply(local));
            }
            Ok(points)
        }
        102 => {
            let count = file.param_usize(id, 0, "composite curve component count")?;
            let mut points = Vec::new();
            for component in 0..count {
                let child =
                    file.param_usize(id, 1 + component, "composite curve component pointer")?;
                let child_points = sample_curve(file, child, world, depth + 1)?;
                append_polyline(&mut points, &child_points);
            }
            Ok(points)
        }
        other => Err(format!(
            "Unsupported IGES curve entity type {other} (entity {id})."
        )),
    }
}

fn line_endpoints(file: &IgesFile, id: usize) -> Result<(DVec3, DVec3), String> {
    let entity = file.entity(id)?;
    if entity.entity_type != 110 {
        return Err(format!(
            "IGES entity {id} is type {}, expected a line (110).",
            entity.entity_type
        ));
    }
    let mut coords = [0.0f64; 6];
    for (index, slot) in coords.iter_mut().enumerate() {
        let token = file.param_token(id, index, "line endpoint coordinate")?;
        *slot = parse_f64_text(token, "IGES line endpoint coordinate")?;
    }
    let transform = file.entity_transform(id)?;
    let first = transform.apply(DVec3::new(coords[0], coords[1], coords[2]));
    let second = transform.apply(DVec3::new(coords[3], coords[4], coords[5]));
    Ok((first, second))
}

// ---------------------------------------------------------------------------
// Surfaces and trim boundaries
// ---------------------------------------------------------------------------

fn frame_from_normal(normal: DVec3) -> (DVec3, DVec3) {
    let normal = normal.normalize();
    let helper = if normal.z.abs() < 0.9 {
        DVec3::Z
    } else {
        DVec3::Y
    };
    let u = helper.cross(normal).normalize();
    let v = normal.cross(u);
    (u, v)
}

fn rotate_about_axis(vector: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    let cosine = angle.cos();
    let sine = angle.sin();
    vector * cosine + axis.cross(vector) * sine + axis * (axis.dot(vector) * (1.0 - cosine))
}

struct PlaneSurface {
    origin: DVec3,
    u: DVec3,
    v: DVec3,
}

struct RevolutionSurface {
    axis_origin: DVec3,
    axis_dir: DVec3,
    generatrix_start: DVec3,
    generatrix_end: DVec3,
    start_angle: f64,
    end_angle: f64,
    transform: Transform,
    inverse: Option<Transform>,
}

enum Surface {
    Plane(PlaneSurface),
    Revolution(Box<RevolutionSurface>),
}

impl Surface {
    fn from_entity(file: &IgesFile, surface_id: usize, trim_id: usize) -> Result<Self, String> {
        let surface_entity = file.entity(surface_id)?;
        let trim_transform = file.entity_transform(trim_id)?;
        match surface_entity.entity_type {
            108 => {
                let a = file.param_f64(surface_id, 0, "plane normal A")?;
                let b = file.param_f64(surface_id, 1, "plane normal B")?;
                let c = file.param_f64(surface_id, 2, "plane normal C")?;
                let d = file.param_f64(surface_id, 3, "plane offset D")?;
                let local_normal = DVec3::new(a, b, c);
                let length_squared = local_normal.length_squared();
                if length_squared <= 1.0e-24 {
                    return Err(format!("IGES plane entity {surface_id} has a zero normal."));
                }
                let local_origin = local_normal * (d / length_squared);
                let world = trim_transform.mul(file.entity_transform(surface_id)?);
                let origin = world.apply(local_origin);
                let normal = world.normal(local_normal);
                let (u, v) = frame_from_normal(normal);
                Ok(Self::Plane(PlaneSurface { origin, u, v }))
            }
            120 => {
                let axis_pointer =
                    file.param_usize(surface_id, 0, "surface of revolution axis pointer")?;
                let generatrix_pointer =
                    file.param_usize(surface_id, 1, "surface of revolution generatrix pointer")?;
                let start_angle =
                    file.param_f64(surface_id, 2, "surface of revolution start angle")?;
                let end_angle = file.param_f64(surface_id, 3, "surface of revolution end angle")?;
                let (axis_first, axis_second) =
                    line_endpoints(file, axis_pointer).map_err(|error| {
                        format!(
                            "IGES surface of revolution entity {surface_id} has an invalid axis: {error}"
                        )
                    })?;
                let axis_direction = axis_second - axis_first;
                if axis_direction.length_squared() <= 1.0e-24 {
                    return Err(format!(
                        "IGES surface of revolution entity {surface_id} has a zero-length axis."
                    ));
                }
                let (generatrix_start, generatrix_end) =
                    line_endpoints(file, generatrix_pointer).map_err(|error| {
                        format!(
                            "IGES surface of revolution entity {surface_id} has an invalid generatrix: {error}"
                        )
                    })?;
                if (generatrix_end - generatrix_start).length_squared() <= 1.0e-24 {
                    return Err(format!(
                        "IGES surface of revolution entity {surface_id} has a zero-length generatrix."
                    ));
                }
                let transform = trim_transform.mul(file.entity_transform(surface_id)?);
                let inverse = transform.inverse();
                Ok(Self::Revolution(Box::new(RevolutionSurface {
                    axis_origin: axis_first,
                    axis_dir: axis_direction.normalize(),
                    generatrix_start,
                    generatrix_end,
                    start_angle,
                    end_angle,
                    transform,
                    inverse,
                })))
            }
            other => Err(format!(
                "Unsupported IGES surface entity type {other} (entity {surface_id})."
            )),
        }
    }

    fn eval(&self, uv: DVec2) -> Option<DVec3> {
        match self {
            Self::Plane(plane) => Some(plane.origin + plane.u * uv.x + plane.v * uv.y),
            Self::Revolution(revolution) => {
                let generatrix = revolution.generatrix_start
                    + (revolution.generatrix_end - revolution.generatrix_start) * uv.x;
                let relative = generatrix - revolution.axis_origin;
                let rotated = rotate_about_axis(relative, revolution.axis_dir, uv.y);
                let point = revolution.transform.apply(revolution.axis_origin + rotated);
                point.is_finite().then_some(point)
            }
        }
    }

    fn project(&self, point: DVec3) -> Option<DVec2> {
        match self {
            Self::Plane(plane) => {
                let relative = point - plane.origin;
                Some(DVec2::new(relative.dot(plane.u), relative.dot(plane.v)))
            }
            Self::Revolution(revolution) => {
                let local = revolution.inverse?.apply(point);
                let relative = local - revolution.axis_origin;
                let axial = relative.dot(revolution.axis_dir);
                let radial = relative - revolution.axis_dir * axial;
                let start = revolution.generatrix_start - revolution.axis_origin;
                let end = revolution.generatrix_end - revolution.axis_origin;
                let start_axial = start.dot(revolution.axis_dir);
                let end_axial = end.dot(revolution.axis_dir);
                let delta_axial = end_axial - start_axial;
                if delta_axial.abs() <= 1.0e-12 {
                    return None;
                }
                let u = (axial - start_axial) / delta_axial;
                let generatrix = revolution.generatrix_start
                    + (revolution.generatrix_end - revolution.generatrix_start) * u;
                let generatrix_relative = generatrix - revolution.axis_origin;
                let mut radial_reference = generatrix_relative
                    - revolution.axis_dir * generatrix_relative.dot(revolution.axis_dir);
                if radial_reference.length_squared() <= 1.0e-20 {
                    radial_reference = start - revolution.axis_dir * start.dot(revolution.axis_dir);
                }
                if radial_reference.length_squared() <= 1.0e-20 {
                    return None;
                }
                let e0 = radial_reference.normalize();
                let e1 = revolution.axis_dir.cross(e0);
                let angle = radial.dot(e1).atan2(radial.dot(e0));
                let mut v = angle;
                while v < revolution.start_angle - 1.0e-9 {
                    v += 2.0 * PI;
                }
                while v > revolution.start_angle + 2.0 * PI + 1.0e-9 {
                    v -= 2.0 * PI;
                }
                Some(DVec2::new(u, v))
            }
        }
    }

    fn refinement_steps(&self, start: DVec2, end: DVec2) -> usize {
        match self {
            Self::Plane(_) => 1,
            Self::Revolution(_) => {
                let span = (end.y - start.y).abs();
                ((span / ANGULAR_STEP).ceil() as usize).max(1)
            }
        }
    }

    fn normalize_loop(&self, points: &mut [DVec2]) {
        let Self::Revolution(revolution) = self else {
            return;
        };
        if points.is_empty() {
            return;
        }
        let average_v = points.iter().map(|point| point.y).sum::<f64>() / points.len() as f64;
        let span = (revolution.end_angle - revolution.start_angle)
            .abs()
            .max(2.0 * PI);
        let center = (revolution.start_angle + revolution.end_angle) * 0.5;
        let shift = ((center - average_v) / span).round() * span;
        if shift.abs() > 1.0e-9 {
            for point in points.iter_mut() {
                point.y += shift;
            }
        }
    }
}

fn sample_boundary(
    file: &IgesFile,
    boundary_id: usize,
    surface: &Surface,
) -> Result<Vec<DVec2>, String> {
    let entity = file.entity(boundary_id)?;
    if entity.entity_type != 142 {
        return Err(format!(
            "IGES trimmed surface boundary {boundary_id} is type {}, expected 142.",
            entity.entity_type
        ));
    }
    let parameter_pointer = file.param_usize(
        boundary_id,
        2,
        "curve on surface parameter-space curve pointer",
    )?;
    let model_pointer =
        file.param_usize(boundary_id, 3, "curve on surface model-space curve pointer")?;

    let parameter_points = || -> Result<Vec<DVec2>, String> {
        let points = sample_curve(file, parameter_pointer, Transform::identity(), 0)?;
        Ok(points
            .into_iter()
            .map(|point| DVec2::new(point.x, point.y))
            .collect())
    };
    let model_points = || -> Result<Vec<DVec2>, String> {
        let points = sample_curve(file, model_pointer, Transform::identity(), 0)?;
        let mut projected = Vec::with_capacity(points.len());
        for point in points {
            let uv = surface.project(point).ok_or_else(|| {
                format!(
                    "Failed to project IGES model-space boundary {model_pointer} onto its surface."
                )
            })?;
            if !uv.is_finite() {
                return Err(format!(
                    "Projected IGES boundary {model_pointer} contains a non-finite coordinate."
                ));
            }
            projected.push(uv);
        }
        if matches!(surface, Surface::Revolution(_)) {
            for index in 1..projected.len() {
                let wraps = ((projected[index].y - projected[index - 1].y) / (2.0 * PI)).round();
                if wraps != 0.0 {
                    projected[index].y -= wraps * 2.0 * PI;
                }
            }
        }
        Ok(projected)
    };

    match surface {
        Surface::Plane(_) => {
            if model_pointer != 0 {
                model_points()
            } else if parameter_pointer != 0 {
                parameter_points()
            } else {
                Err(format!(
                    "IGES boundary entity {boundary_id} has no usable curve pointer."
                ))
            }
        }
        Surface::Revolution(_) => {
            if parameter_pointer != 0 {
                parameter_points()
            } else if model_pointer != 0 {
                model_points()
            } else {
                Err(format!(
                    "IGES boundary entity {boundary_id} has no usable curve pointer."
                ))
            }
        }
    }
}

fn refine_loop(points: &[DVec2], surface: &Surface) -> Vec<DVec2> {
    let mut refined = Vec::new();
    if points.is_empty() {
        return refined;
    }
    for index in 0..points.len() {
        let start = points[index];
        let end = points[(index + 1) % points.len()];
        let steps = surface.refinement_steps(start, end);
        for step in 0..steps {
            let t = step as f64 / steps as f64;
            refined.push(start + (end - start) * t);
        }
    }
    refined
}

// ---------------------------------------------------------------------------
// Trimmed surface tessellation
// ---------------------------------------------------------------------------

fn to_vec3(point: DVec3) -> Vec3 {
    Vec3::new(point.x as f32, point.y as f32, point.z as f32)
}

fn tessellate_trim_surface(
    file: &IgesFile,
    id: usize,
    welder: &mut MeshWelder,
) -> Result<bool, String> {
    let surface_pointer = file.param_usize(id, 0, "trimmed surface underlying surface pointer")?;
    let outer_count = file.param_usize(id, 1, "trimmed surface outer boundary count")?;
    let inner_count = file.param_usize(id, 2, "trimmed surface inner boundary count")?;
    let boundary_count = outer_count
        .checked_add(inner_count)
        .ok_or_else(|| "IGES trimmed surface boundary count overflow.".to_owned())?;
    if boundary_count == 0 {
        return Ok(false);
    }
    let surface = Surface::from_entity(file, surface_pointer, id)?;
    let mut loops = Vec::with_capacity(boundary_count);
    for boundary_index in 0..boundary_count {
        let boundary_pointer =
            file.param_usize(id, 3 + boundary_index, "trimmed surface boundary pointer")?;
        let points = sample_boundary(file, boundary_pointer, &surface)?;
        let mut cleaned = clean_loop(points);
        if cleaned.len() < 3 {
            continue;
        }
        surface.normalize_loop(&mut cleaned);
        let refined = clean_loop(refine_loop(&cleaned, &surface));
        if refined.len() >= 3 {
            loops.push(refined);
        }
    }
    if loops.is_empty() {
        return Ok(false);
    }

    let mut added = false;
    for (outer, holes) in group_loops(loops) {
        let polygon = if holes.is_empty() {
            outer
        } else {
            bridge_holes(outer, holes)
        };
        let triangles = ear_clip(&polygon);
        if triangles.is_empty() {
            continue;
        }
        let mut world_points = Vec::with_capacity(polygon.len());
        for uv in &polygon {
            let point = surface
                .eval(*uv)
                .ok_or_else(|| format!("Failed to evaluate IGES trimmed surface {id}."))?;
            if !point.is_finite() {
                return Err(format!(
                    "IGES trimmed surface {id} evaluated to a non-finite point."
                ));
            }
            world_points.push(point);
        }
        for triangle in triangles {
            let a = world_points[triangle[0]];
            let b = world_points[triangle[1]];
            let c = world_points[triangle[2]];
            if (b - a).cross(c - a).length_squared() <= 1.0e-20 {
                continue;
            }
            welder.add_triangle([to_vec3(a), to_vec3(b), to_vec3(c)])?;
            added = true;
        }
    }
    Ok(added)
}

fn orient_outward(raw: &mut RawMesh) {
    let mut volume = 0.0f64;
    for triangle in &raw.triangles {
        let a = raw.vertices[triangle[0] as usize].as_dvec3();
        let b = raw.vertices[triangle[1] as usize].as_dvec3();
        let c = raw.vertices[triangle[2] as usize].as_dvec3();
        volume += a.dot(b.cross(c));
    }
    if volume < 0.0 {
        for triangle in &mut raw.triangles {
            triangle.swap(1, 2);
        }
    }
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The IGES file is empty.".to_owned());
    }
    let file = IgesFile::parse(bytes)?;
    let mut trim_ids: Vec<usize> = file
        .entities
        .iter()
        .filter_map(|(&id, entity)| (entity.entity_type == 144).then_some(id))
        .collect();
    trim_ids.sort_unstable();
    if trim_ids.is_empty() {
        return Err(
            "The IGES file does not contain any supported trimmed surfaces (entity 144)."
                .to_owned(),
        );
    }

    let mut welder = MeshWelder::new();
    let mut rendered_faces = 0usize;
    let mut last_error = None;
    for id in trim_ids {
        match tessellate_trim_surface(&file, id, &mut welder) {
            Ok(true) => rendered_faces += 1,
            Ok(false) => {}
            Err(error) => last_error = Some(error),
        }
    }
    if rendered_faces == 0 {
        return Err(last_error.unwrap_or_else(|| {
            "The IGES file does not contain any renderable trimmed surfaces.".to_owned()
        }));
    }

    let mut raw = welder.finish();
    if raw.triangles.is_empty() {
        return Err("The IGES file does not contain any renderable mesh geometry.".to_owned());
    }
    orient_outward(&mut raw);
    Ok(raw)
}

// ---------------------------------------------------------------------------
// Polygon helpers
// ---------------------------------------------------------------------------

fn clean_loop(points: Vec<DVec2>) -> Vec<DVec2> {
    let mut cleaned: Vec<DVec2> = Vec::with_capacity(points.len());
    for point in points {
        if !point.is_finite() {
            continue;
        }
        if let Some(last) = cleaned.last() {
            if (*last - point).length() <= 1.0e-10 {
                continue;
            }
        }
        cleaned.push(point);
    }
    while cleaned.len() >= 2 {
        let first = cleaned[0];
        let last = *cleaned.last().unwrap();
        if (first - last).length() <= 1.0e-7 {
            cleaned.pop();
        } else {
            break;
        }
    }
    cleaned
}

fn signed_area(points: &[DVec2]) -> f64 {
    let mut area = 0.0;
    for index in 0..points.len() {
        let a = points[index];
        let b = points[(index + 1) % points.len()];
        area += a.x * b.y - b.x * a.y;
    }
    area * 0.5
}

fn point_in_polygon(point: DVec2, polygon: &[DVec2]) -> bool {
    let mut inside = false;
    let mut previous = polygon[polygon.len() - 1];
    for &current in polygon {
        let crosses = (current.y > point.y) != (previous.y > point.y);
        if crosses {
            let x = (previous.x - current.x) * (point.y - current.y) / (previous.y - current.y)
                + current.x;
            if point.x < x {
                inside = !inside;
            }
        }
        previous = current;
    }
    inside
}

fn group_loops(loops: Vec<Vec<DVec2>>) -> Vec<(Vec<DVec2>, Vec<Vec<DVec2>>)> {
    let mut entries: Vec<(Vec<DVec2>, f64)> = loops
        .into_iter()
        .filter_map(|points| {
            let area = signed_area(&points);
            if area.abs() <= 1.0e-12 {
                None
            } else {
                Some((points, area.abs()))
            }
        })
        .collect();
    entries.sort_by(|a, b| b.1.total_cmp(&a.1));
    let count = entries.len();
    let mut parents: Vec<Option<usize>> = vec![None; count];
    for i in 0..count {
        let probe = entries[i].0[0];
        let mut best_parent = None;
        let mut best_area = f64::INFINITY;
        for j in 0..count {
            if i == j || entries[j].1 <= entries[i].1 {
                continue;
            }
            if entries[j].1 < best_area && point_in_polygon(probe, &entries[j].0) {
                best_area = entries[j].1;
                best_parent = Some(j);
            }
        }
        parents[i] = best_parent;
    }
    let mut depths = vec![0usize; count];
    for i in 0..count {
        let mut depth = 0;
        let mut current = parents[i];
        while let Some(parent) = current {
            depth += 1;
            current = parents[parent];
        }
        depths[i] = depth;
    }
    let mut components = Vec::new();
    for i in 0..count {
        if !depths[i].is_multiple_of(2) {
            continue;
        }
        let mut outer = entries[i].0.clone();
        if signed_area(&outer) < 0.0 {
            outer.reverse();
        }
        let mut holes = Vec::new();
        for j in 0..count {
            if parents[j] == Some(i) {
                let mut hole = entries[j].0.clone();
                if signed_area(&hole) > 0.0 {
                    hole.reverse();
                }
                holes.push(hole);
            }
        }
        components.push((outer, holes));
    }
    components
}

fn segments_intersect(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let orient = |p: DVec2, q: DVec2, r: DVec2| (q - p).perp_dot(r - p);
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    let eps = 1.0e-12;
    if o1 * o2 < -eps && o3 * o4 < -eps {
        return true;
    }
    let on_segment = |p: DVec2, q: DVec2, r: DVec2| {
        (q - p).perp_dot(r - p).abs() <= eps
            && r.x >= p.x.min(q.x) - eps
            && r.x <= p.x.max(q.x) + eps
            && r.y >= p.y.min(q.y) - eps
            && r.y <= p.y.max(q.y) + eps
    };
    on_segment(a, b, c) || on_segment(a, b, d) || on_segment(c, d, a) || on_segment(c, d, b)
}

fn bridge_is_visible(
    a: DVec2,
    a_index: usize,
    b: DVec2,
    b_index: usize,
    outer: &[DVec2],
    holes: &[Vec<DVec2>],
) -> bool {
    let midpoint = (a + b) * 0.5;
    if !point_in_polygon(midpoint, outer) {
        return false;
    }
    for hole in holes {
        if point_in_polygon(midpoint, hole) {
            return false;
        }
    }
    let mut outer_edges = Vec::new();
    for index in 0..outer.len() {
        let next = (index + 1) % outer.len();
        if index == a_index || next == a_index {
            continue;
        }
        outer_edges.push((outer[index], outer[next]));
    }
    for (c, d) in outer_edges {
        if segments_intersect(a, b, c, d) {
            return false;
        }
    }
    for hole in holes {
        for index in 0..hole.len() {
            let next = (index + 1) % hole.len();
            if (hole[index] - a).length() <= 1.0e-12 || (hole[next] - a).length() <= 1.0e-12 {
                continue;
            }
            if b.distance(hole[index]) <= 1.0e-12 || b.distance(hole[next]) <= 1.0e-12 {
                continue;
            }
            if segments_intersect(a, b, hole[index], hole[next]) {
                return false;
            }
        }
    }
    let _ = b_index;
    true
}

fn bridge_holes(mut outer: Vec<DVec2>, mut holes: Vec<Vec<DVec2>>) -> Vec<DVec2> {
    holes.sort_by(|a, b| {
        let max_x = |poly: &[DVec2]| {
            poly.iter()
                .map(|point| point.x)
                .fold(f64::NEG_INFINITY, f64::max)
        };
        max_x(b).total_cmp(&max_x(a))
    });
    for hole in holes {
        if hole.len() < 3 {
            continue;
        }
        let hole_index = hole
            .iter()
            .enumerate()
            .max_by(|a, b| {
                a.1.x
                    .total_cmp(&b.1.x)
                    .then_with(|| b.1.y.total_cmp(&a.1.y))
            })
            .map(|(index, _)| index)
            .unwrap_or(0);
        let hole_point = hole[hole_index];
        let mut order: Vec<usize> = (0..outer.len()).collect();
        order.sort_by(|&a, &b| {
            let da = (outer[a] - hole_point).length_squared();
            let db = (outer[b] - hole_point).length_squared();
            da.total_cmp(&db)
        });
        let mut bridge_outer = None;
        for &candidate in &order {
            if bridge_is_visible(
                hole_point,
                hole_index,
                outer[candidate],
                candidate,
                &outer,
                std::slice::from_ref(&hole),
            ) {
                bridge_outer = Some(candidate);
                break;
            }
        }
        let Some(outer_index) = bridge_outer else {
            continue;
        };
        let mut combined = Vec::with_capacity(outer.len() + hole.len() + 2);
        combined.extend_from_slice(&outer[..=outer_index]);
        for offset in 0..hole.len() {
            combined.push(hole[(hole_index + offset) % hole.len()]);
        }
        combined.push(hole[hole_index]);
        combined.extend_from_slice(&outer[outer_index..]);
        outer = combined;
    }
    outer
}

fn point_in_triangle(point: DVec2, a: DVec2, b: DVec2, c: DVec2) -> bool {
    let eps = 1.0e-12;
    let ab = (b - a).perp_dot(point - a);
    let bc = (c - b).perp_dot(point - b);
    let ca = (a - c).perp_dot(point - c);
    ab > eps && bc > eps && ca > eps
}

fn ear_clip(points: &[DVec2]) -> Vec<[usize; 3]> {
    let mut triangles = Vec::new();
    if points.len() < 3 {
        return triangles;
    }
    let mut indices: Vec<usize> = (0..points.len()).collect();
    let mut remaining = indices.len();
    let mut guard = remaining * remaining + 16;
    while remaining > 3 && guard > 0 {
        guard -= 1;
        let count = remaining;
        let mut clipped = false;
        for position in 0..count {
            let prev = indices[(position + count - 1) % count];
            let current = indices[position];
            let next = indices[(position + 1) % count];
            let a = points[prev];
            let b = points[current];
            let c = points[next];
            let area = (b - a).perp_dot(c - a);
            if area <= 1.0e-14 {
                continue;
            }
            let mut contains = false;
            for &other in &indices {
                if other == prev || other == current || other == next {
                    continue;
                }
                let p = points[other];
                if (p - a).length_squared() <= 1.0e-20
                    || (p - b).length_squared() <= 1.0e-20
                    || (p - c).length_squared() <= 1.0e-20
                {
                    continue;
                }
                if point_in_triangle(p, a, b, c) {
                    contains = true;
                    break;
                }
            }
            if contains {
                continue;
            }
            triangles.push([prev, current, next]);
            indices.remove(position);
            remaining -= 1;
            clipped = true;
            break;
        }
        if clipped {
            continue;
        }
        // Remove collinear or duplicate vertices before retrying.
        let count = remaining;
        let mut removed = false;
        for position in 0..count {
            let prev = indices[(position + count - 1) % count];
            let current = indices[position];
            let next = indices[(position + 1) % count];
            let a = points[prev];
            let b = points[current];
            let c = points[next];
            if (b - a).length_squared() <= 1.0e-20 || (c - b).perp_dot(b - a).abs() <= 1.0e-14 {
                indices.remove(position);
                remaining -= 1;
                removed = true;
                break;
            }
        }
        if !removed {
            // Fall back to clipping the most convex vertex to avoid an infinite loop.
            let count = remaining;
            let mut best = None;
            let mut best_area = f64::NEG_INFINITY;
            for position in 0..count {
                let prev = indices[(position + count - 1) % count];
                let current = indices[position];
                let next = indices[(position + 1) % count];
                let area = (points[current] - points[prev]).perp_dot(points[next] - points[prev]);
                if area > best_area {
                    best_area = area;
                    best = Some(position);
                }
            }
            if let Some(position) = best {
                let prev = indices[(position + count - 1) % count];
                let current = indices[position];
                let next = indices[(position + 1) % count];
                if (points[current] - points[prev]).perp_dot(points[next] - points[prev]) > 0.0 {
                    triangles.push([prev, current, next]);
                }
                indices.remove(position);
                remaining -= 1;
            } else {
                break;
            }
        }
    }
    if remaining == 3 {
        let a = points[indices[0]];
        let b = points[indices[1]];
        let c = points[indices[2]];
        if (b - a).perp_dot(c - a) > 1.0e-14 {
            triangles.push([indices[0], indices[1], indices[2]]);
        }
    }
    triangles
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_igs_file() {
        let bytes = std::fs::read("tests/fixtures/example.igs").unwrap();
        let raw = parse(&bytes).unwrap();
        assert!(raw.triangles.len() > 500);
        let min = raw
            .vertices
            .iter()
            .fold(Vec3::splat(f32::INFINITY), |acc, value| acc.min(*value));
        let max = raw
            .vertices
            .iter()
            .fold(Vec3::splat(f32::NEG_INFINITY), |acc, value| acc.max(*value));
        assert!((min.x + 50.0).abs() < 1.0e-3, "min.x = {}", min.x);
        assert!((min.y + 50.0).abs() < 1.0e-3, "min.y = {}", min.y);
        assert!((min.z - 0.0).abs() < 1.0e-3, "min.z = {}", min.z);
        assert!((max.x - 50.0).abs() < 1.0e-3, "max.x = {}", max.x);
        assert!((max.y - 50.0).abs() < 1.0e-3, "max.y = {}", max.y);
        assert!((max.z - 40.0).abs() < 1.0e-3, "max.z = {}", max.z);
        let mut volume = 0.0f64;
        for triangle in &raw.triangles {
            let a = raw.vertices[triangle[0] as usize].as_dvec3();
            let b = raw.vertices[triangle[1] as usize].as_dvec3();
            let c = raw.vertices[triangle[2] as usize].as_dvec3();
            volume += a.dot(b.cross(c));
        }
        assert!(volume > 0.0);
    }

    #[test]
    fn rejects_invalid_igs_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not an iges file").is_err());
        assert!(parse(
            b"                                                                        S0000001\n"
        )
        .is_err());
    }
}
