//! DXF (Drawing Exchange Format) ASCII parser.
//!
//! DXF files consist of group-code/value pairs. This parser reads the `HEADER`
//! section for drawing units and extracts geometry from the `ENTITIES` section:
//! surfaces (`3DFACE`, `SOLID`, `TRACE`, polyface / polygon meshes, and solids
//! with ACIS text) and wireframe curves (lines, arcs, circles, ellipses,
//! splines, and polylines). References to `BLOCKS` are expanded.

use super::acis::{self, Triangle};
use super::drawing::{
    arc_angles, bulged_points, grid_triangles, interpolate, object_axes, quad, spline_points,
    Insert, Output, MAX_BLOCK_DEPTH,
};
use crate::mesh::RawMesh;
use glam::{DAffine3, DVec2, DVec3, DVec4};
use std::collections::{HashMap, HashSet};

const POLYLINE_CLOSED: i64 = 1;
const POLYLINE_SMOOTH: i64 = 4;
const POLYLINE_3D: i64 = 8;
const POLYLINE_CLOSED_N: i64 = 32;
const VERTEX_SPLINE_FRAME: i64 = 16;
const POLYLINE_3D_POLYGON_MESH: i64 = 16;
const POLYLINE_POLYFACE_MESH: i64 = 64;
const VERTEX_COORDS: [i32; 4] = [10, 11, 12, 13];

struct Pair {
    code: i32,
    value: String,
    line: usize,
}

struct Entity {
    kind: String,
    line: usize,
    pairs: Vec<Pair>,
}

impl Entity {
    fn new(kind: String, line: usize) -> Self {
        Self {
            kind,
            line,
            pairs: Vec::new(),
        }
    }

    fn find(&self, code: i32) -> Option<&Pair> {
        self.pairs.iter().find(|pair| pair.code == code)
    }

    /// Block and layer names are not case sensitive.
    fn name(&self, code: i32) -> String {
        self.find(code)
            .map(|pair| pair.value.to_uppercase())
            .unwrap_or_default()
    }

    fn has(&self, code: i32) -> bool {
        self.find(code).is_some()
    }
}

struct Polyline {
    line: usize,
    flags: i64,
    counts: [Option<usize>; 2],
    elevation: f64,
    normal: DVec3,
    /// Positions and bulges.
    vertices: Vec<(DVec3, f64)>,
    faces: Vec<Vec<i64>>,
}

#[derive(Default)]
struct Block {
    base: DVec3,
    entities: Vec<Entity>,
}

#[derive(Default)]
struct Drawing {
    entities: Vec<Entity>,
    blocks: HashMap<String, Block>,
    hidden_layers: HashSet<String>,
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    read(bytes, None, true)
}

/// Reads all layers or a single one without converting the unit of the drawing.
pub fn parse_layer(bytes: &[u8], layer: Option<&str>) -> Result<RawMesh, String> {
    read(bytes, layer, false)
}

fn read(bytes: &[u8], layer: Option<&str>, convert_unit: bool) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The DXF file is empty.".to_owned());
    }
    if bytes.starts_with(b"AutoCAD Binary DXF") {
        return Err(
            "Binary DXF files are not supported; save the drawing as ASCII DXF.".to_owned(),
        );
    }

    let text = String::from_utf8_lossy(bytes);
    let text = text.strip_prefix('\u{feff}').unwrap_or(&text);
    let (drawing, unit_scale) = read_drawing(read_pairs(text)?)?;

    let layer = layer.map(str::to_uppercase);
    let scale = if convert_unit { unit_scale } else { 1.0 };
    let transform = DAffine3::from_scale(DVec3::splat(scale));
    let mut last_error = None;
    // Some drawings only use their paper space.
    for paper_space in [false, true] {
        let mut output = Output::default();
        let entities = drawing.entities.iter().filter(|entity| {
            let in_paper_space = entity.find(67).is_some_and(|pair| pair.value == "1");
            let wanted = layer.as_ref().is_none_or(|l| entity.name(8) == *l);
            in_paper_space == paper_space && wanted
        });
        drawing.emit(entities, &transform, 0, &mut output, &mut last_error)?;
        let mesh = output.welder.finish();
        if !mesh.is_empty() {
            return Ok(mesh);
        }
    }
    Err(last_error
        .unwrap_or_else(|| "The DXF file does not contain any supported geometry.".to_owned()))
}

/// Sorts the entities into model, blocks, and layers, and returns the unit scale.
fn read_drawing(pairs: Vec<Pair>) -> Result<(Drawing, f64), String> {
    let mut unit_scale = 1.0;
    let mut section = String::new();
    let mut waiting_section_name = false;
    let mut header_variable = String::new();
    let mut items: Vec<(bool, Entity)> = Vec::new();
    let mut in_entity = false;

    for pair in pairs {
        if pair.code == 0 {
            in_entity = false;
            let value = pair.value.to_ascii_uppercase();
            match value.as_str() {
                "SECTION" => {
                    section.clear();
                    waiting_section_name = true;
                }
                "ENDSEC" => {
                    section.clear();
                    waiting_section_name = false;
                    header_variable.clear();
                }
                "EOF" => break,
                _ => {
                    in_entity = matches!(section.as_str(), "ENTITIES" | "BLOCKS")
                        || section == "TABLES" && value == "LAYER";
                    if in_entity {
                        items.push((section == "ENTITIES", Entity::new(value, pair.line)));
                    }
                }
            }
        } else if waiting_section_name && pair.code == 2 {
            section = pair.value.to_ascii_uppercase();
            waiting_section_name = false;
        } else if section == "HEADER" {
            if pair.code == 9 {
                header_variable = pair.value.to_ascii_uppercase();
            } else if header_variable == "$INSUNITS" && pair.code == 70 {
                if let Ok(units) = pair.value.parse::<i32>() {
                    unit_scale = unit_scale_for_insunits(units);
                }
                header_variable.clear();
            }
        } else if in_entity && pair.code == 100 && pair.value == "AcDbHelix" {
            // The helix parameters reuse the group codes of its spline.
            in_entity = false;
        } else if in_entity {
            if let Some((_, entity)) = items.last_mut() {
                entity.pairs.push(pair);
            }
        }
    }

    let mut drawing = Drawing::default();
    let mut block: Option<(String, Block)> = None;
    for (in_model, entity) in items {
        match entity.kind.as_str() {
            _ if in_model => drawing.entities.push(entity),
            "LAYER" => {
                let frozen = optional_i64(&entity, 70)?.unwrap_or(0) & 1 != 0;
                // The colour of a layer that is turned off is negative.
                let off = optional_i64(&entity, 62)?.unwrap_or(0) < 0;
                if frozen || off {
                    drawing.hidden_layers.insert(entity.name(2));
                }
            }
            "BLOCK" => {
                let base = point(&entity, 10)?.unwrap_or(DVec3::ZERO);
                block = Some((
                    entity.name(2),
                    Block {
                        base,
                        entities: Vec::new(),
                    },
                ));
            }
            "ENDBLK" => drawing.blocks.extend(block.take()),
            _ => {
                if let Some((_, block)) = &mut block {
                    block.entities.push(entity);
                }
            }
        }
    }
    Ok((drawing, unit_scale))
}

impl Drawing {
    fn emit<'a>(
        &'a self,
        entities: impl Iterator<Item = &'a Entity>,
        transform: &DAffine3,
        depth: usize,
        output: &mut Output,
        last_error: &mut Option<String>,
    ) -> Result<(), String> {
        let mut polyline: Option<Polyline> = None;
        for entity in entities {
            // Nested blocks multiply the work even if nothing is visible.
            output.reserve(1)?;
            if entity.kind == "VERTEX" {
                if let Some(poly) = polyline.as_mut() {
                    add_poly_vertex(poly, entity)?;
                }
                continue;
            }
            if let Some(poly) = polyline.take() {
                finish_polyline(poly, transform, output)?;
            }
            let invisible = optional_i64(entity, 60)?.unwrap_or(0) == 1;
            if invisible || self.hidden_layers.contains(&entity.name(8)) {
                continue;
            }
            match entity.kind.as_str() {
                "3DFACE" => output.triangles(&face_triangles(entity)?, transform)?,
                "SOLID" | "TRACE" => output.triangles(&solid_triangles(entity)?, transform)?,
                "POLYLINE" => polyline = Some(read_polyline(entity)?),
                "LINE" | "3DLINE" => {
                    if let (Some(start), Some(end)) = (point(entity, 10)?, point(entity, 11)?) {
                        output.lines(&[start, end], transform)?;
                    }
                }
                "ARC" | "CIRCLE" => output.lines(&arc_points(entity)?, transform)?,
                "ELLIPSE" => output.lines(&ellipse_points(entity)?, transform)?,
                "LWPOLYLINE" => output.lines(&light_polyline_points(entity)?, transform)?,
                "SPLINE" | "HELIX" => output.lines(&curve_points(entity)?, transform)?,
                "3DSOLID" | "REGION" | "BODY" => match acis_triangles(entity) {
                    Ok(triangles) => output.triangles(&triangles, transform)?,
                    // Unreadable solids must not hide the rest of the drawing.
                    Err(error) => *last_error = Some(error),
                },
                "INSERT" | "DIMENSION" | "ARC_DIMENSION" => {
                    let Some(block) = self.blocks.get(&entity.name(2)) else {
                        continue;
                    };
                    if depth >= MAX_BLOCK_DEPTH {
                        continue;
                    }
                    // Dimensions are drawn in place by an anonymous block.
                    let placements = if entity.kind == "INSERT" {
                        read_insert(entity)?.placements()?
                    } else {
                        vec![DAffine3::IDENTITY]
                    };
                    output.reserve(placements.len())?;
                    for placement in placements {
                        let placed =
                            *transform * placement * DAffine3::from_translation(-block.base);
                        self.emit(
                            Box::new(block.entities.iter()) as Box<dyn Iterator<Item = &Entity>>,
                            &placed,
                            depth + 1,
                            output,
                            last_error,
                        )?;
                    }
                }
                _ => {}
            }
        }
        if let Some(poly) = polyline {
            finish_polyline(poly, transform, output)?;
        }
        Ok(())
    }
}

fn read_pairs(text: &str) -> Result<Vec<Pair>, String> {
    let mut lines = text.lines();
    let mut pairs = Vec::new();
    let mut line_number = 1usize;

    while let Some(code_line) = lines.next() {
        let trimmed = code_line.trim();
        // Old DOS programs end text files with this control character.
        if trimmed == "\u{1a}" {
            break;
        }
        if trimmed.is_empty() {
            line_number += 1;
            continue;
        }
        let code = trimmed.parse::<i32>().map_err(|_| {
            format!("Invalid DXF at line {line_number}: expected a group code, found '{trimmed}'.")
        })?;
        let Some(value_line) = lines.next() else {
            return Err(format!(
                "Invalid DXF at line {line_number}: group code {code} is missing its value."
            ));
        };
        pairs.push(Pair {
            code,
            // Spaces separate words of solids that are split across values.
            value: if matches!(code, 1 | 3) {
                value_line.to_owned()
            } else {
                value_line.trim().to_owned()
            },
            line: line_number,
        });
        line_number += 2;
    }

    Ok(pairs)
}

fn unit_scale_for_insunits(code: i32) -> f64 {
    match code {
        1 => 25.4,            // inches
        2 => 304.8,           // feet
        3 => 1_609_344.0,     // miles
        4 => 1.0,             // millimetres
        5 => 10.0,            // centimetres
        6 => 1000.0,          // metres
        7 => 1_000_000.0,     // kilometres
        8 => 0.000_025_4,     // microinches
        9 => 0.025_4,         // mils
        10 => 914.4,          // yards
        11 => 1.0e-7,         // angstroms
        12 => 1.0e-6,         // nanometres
        13 => 0.001,          // microns
        14 => 100.0,          // decimetres
        15 => 10_000.0,       // decametres
        16 => 100_000.0,      // hectometres
        17 => 1.0e12,         // gigametres
        18 => 1.495_978_7e14, // astronomical units
        19 => 9.460_73e18,    // light years
        20 => 3.085_677_6e19, // parsecs
        21 => 304.800_6,      // US survey feet
        22 => 25.400_051,     // US survey inches
        23 => 914.401_86,     // US survey yards
        24 => 1_609_347.3,    // US survey miles
        _ => 1.0,             // unitless / unknown
    }
}

fn number(pair: &Pair) -> Result<f64, String> {
    let value = pair.value.as_str();
    let parsed = value.parse::<f64>().map_err(|_| {
        format!(
            "Invalid DXF at line {}: invalid number '{value}' for group code {}.",
            pair.line, pair.code
        )
    })?;
    if !parsed.is_finite() {
        return Err(format!(
            "Invalid DXF at line {}: non-finite number for group code {}.",
            pair.line, pair.code
        ));
    }
    Ok(parsed)
}

fn optional_number(entity: &Entity, code: i32) -> Result<Option<f64>, String> {
    entity.find(code).map(number).transpose()
}

fn optional_i64(entity: &Entity, code: i32) -> Result<Option<i64>, String> {
    let Some(pair) = entity.find(code) else {
        return Ok(None);
    };
    let value = pair.value.trim();
    let parsed = value.parse::<i64>().map_err(|_| {
        format!(
            "Invalid DXF at line {}: invalid integer '{value}' for group code {code}.",
            pair.line
        )
    })?;
    Ok(Some(parsed))
}

fn optional_usize(entity: &Entity, code: i32) -> Result<Option<usize>, String> {
    match optional_i64(entity, code)? {
        Some(value) if value >= 0 => Ok(usize::try_from(value).ok()),
        Some(_) => Err(format!(
            "Invalid DXF at line {}: negative count for group code {code}.",
            entity.line
        )),
        None => Ok(None),
    }
}

fn point(entity: &Entity, x_code: i32) -> Result<Option<DVec3>, String> {
    let Some(x) = optional_number(entity, x_code)? else {
        return Ok(None);
    };
    let y = optional_number(entity, x_code + 10)?.unwrap_or(0.0);
    let z = optional_number(entity, x_code + 20)?.unwrap_or(0.0);
    Ok(Some(DVec3::new(x, y, z)))
}

/// Collects a point that is repeated within one entity.
fn points(entity: &Entity, x_code: i32) -> Result<Vec<DVec3>, String> {
    let mut points: Vec<DVec3> = Vec::new();
    for pair in &entity.pairs {
        if pair.code == x_code {
            points.push(DVec3::new(number(pair)?, 0.0, 0.0));
        } else if let Some(point) = points.last_mut() {
            if pair.code == x_code + 10 {
                point.y = number(pair)?;
            } else if pair.code == x_code + 20 {
                point.z = number(pair)?;
            }
        }
    }
    Ok(points)
}

fn numbers(entity: &Entity, code: i32) -> Result<Vec<f64>, String> {
    entity
        .pairs
        .iter()
        .filter(|pair| pair.code == code)
        .map(number)
        .collect()
}

fn normal(entity: &Entity) -> Result<DVec3, String> {
    Ok(point(entity, 210)?.unwrap_or(DVec3::Z))
}

fn arc_points(entity: &Entity) -> Result<Vec<DVec3>, String> {
    let (Some(center), Some(radius)) = (point(entity, 10)?, optional_number(entity, 40)?) else {
        return Ok(Vec::new());
    };
    let (mut start, mut end) = (0.0, 360.0);
    if entity.kind == "ARC" {
        start = optional_number(entity, 50)?.unwrap_or(start);
        end = optional_number(entity, 51)?.unwrap_or(end);
    }
    let axes = object_axes(normal(entity)?);
    Ok(arc_angles(start.to_radians(), end.to_radians())
        .map(|angle| {
            let offset = DVec3::new(angle.cos(), angle.sin(), 0.0) * radius;
            axes.transform_point3(center + offset)
        })
        .collect())
}

fn ellipse_points(entity: &Entity) -> Result<Vec<DVec3>, String> {
    let (Some(center), Some(major)) = (point(entity, 10)?, point(entity, 11)?) else {
        return Ok(Vec::new());
    };
    let ratio = optional_number(entity, 40)?.unwrap_or(1.0);
    let minor = normal(entity)?.normalize_or(DVec3::Z).cross(major) * ratio;
    let start = optional_number(entity, 41)?.unwrap_or(0.0);
    let end = optional_number(entity, 42)?.unwrap_or(std::f64::consts::TAU);
    Ok(arc_angles(start, end)
        .map(|angle| center + major * angle.cos() + minor * angle.sin())
        .collect())
}

fn light_polyline_points(entity: &Entity) -> Result<Vec<DVec3>, String> {
    let mut vertices: Vec<(DVec2, f64)> = Vec::new();
    for pair in &entity.pairs {
        match (pair.code, vertices.last_mut()) {
            (10, _) => vertices.push((DVec2::new(number(pair)?, 0.0), 0.0)),
            (20, Some(vertex)) => vertex.0.y = number(pair)?,
            (42, Some(vertex)) => vertex.1 = number(pair)?,
            _ => {}
        }
    }
    let closed = optional_i64(entity, 70)?.unwrap_or(0) & POLYLINE_CLOSED != 0;
    let elevation = optional_number(entity, 38)?.unwrap_or(0.0);
    let axes = object_axes(normal(entity)?);
    Ok(bulged_points(&vertices, closed)
        .into_iter()
        .map(|point| axes.transform_point3(point.extend(elevation)))
        .collect())
}

fn curve_points(entity: &Entity) -> Result<Vec<DVec3>, String> {
    let poles = points(entity, 10)?;
    if poles.is_empty() {
        let tangents = [12, 13].map(|code| point(entity, code));
        let [start, end] = tangents;
        return Ok(interpolate(
            &points(entity, 11)?,
            [start?.unwrap_or_default(), end?.unwrap_or_default()],
        ));
    }
    let weights = numbers(entity, 41)?;
    let poles: Vec<DVec4> = poles
        .iter()
        .enumerate()
        .map(|(index, point)| {
            let weight = weights.get(index).copied().unwrap_or(1.0);
            (*point * weight).extend(weight)
        })
        .collect();
    let degree = optional_usize(entity, 71)?.unwrap_or(3);
    spline_points(&poles, &numbers(entity, 40)?, degree, None).ok_or_else(|| {
        format!(
            "Invalid DXF at line {}: {} entity has an invalid definition.",
            entity.line, entity.kind
        )
    })
}

fn acis_triangles(entity: &Entity) -> Result<Vec<Triangle>, String> {
    let mut text = String::new();
    for pair in &entity.pairs {
        // Group 1 starts a line and group 3 continues it.
        if pair.code == 1 && !text.is_empty() {
            text.push('\n');
        }
        if pair.code == 1 || pair.code == 3 {
            // A caret is escaped by a space, and characters are mirrored.
            text.extend(pair.value.replace("^ ", "^").chars().map(|c| match c {
                '!'..='~' => char::from(159 - c as u8),
                _ => c,
            }));
        }
    }
    if text.is_empty() {
        return Err("The solids of this DXF version are not supported.".to_owned());
    }
    acis::Model::from_sat(&text)?.tessellate()
}

fn read_insert(entity: &Entity) -> Result<Insert, String> {
    let value = |code: i32, default: f64| -> Result<f64, String> {
        Ok(optional_number(entity, code)?.unwrap_or(default))
    };
    Ok(Insert {
        position: point(entity, 10)?.unwrap_or(DVec3::ZERO),
        scale: DVec3::new(value(41, 1.0)?, value(42, 1.0)?, value(43, 1.0)?),
        rotation: value(50, 0.0)?.to_radians(),
        normal: normal(entity)?,
        columns: optional_usize(entity, 70)?.unwrap_or(1).max(1),
        rows: optional_usize(entity, 71)?.unwrap_or(1).max(1),
        spacing: DVec2::new(value(44, 0.0)?, value(45, 0.0)?),
    })
}

fn face_triangles(entity: &Entity) -> Result<Vec<Triangle>, String> {
    let corners = corners(entity)?;
    if corners.len() < 3 {
        return Err(format!(
            "Invalid DXF at line {}: 3DFACE entity needs at least 3 corners.",
            entity.line
        ));
    }
    Ok(fan(&corners))
}

fn solid_triangles(entity: &Entity) -> Result<Vec<Triangle>, String> {
    let axes = object_axes(normal(entity)?);
    let corners: Vec<DVec3> = corners(entity)?
        .into_iter()
        .map(|corner| axes.transform_point3(corner))
        .collect();
    match corners[..] {
        // SOLID/TRACE store the 4th corner after the 3rd in Z order.
        [a, b, c, d] => Ok(quad([a, b, d, c])),
        [_, _, _] => Ok(fan(&corners)),
        _ => Err(format!(
            "Invalid DXF at line {}: {} entity needs at least 3 corners.",
            entity.line, entity.kind
        )),
    }
}

fn corners(entity: &Entity) -> Result<Vec<DVec3>, String> {
    let mut corners = Vec::with_capacity(4);
    for code in VERTEX_COORDS {
        corners.extend(point(entity, code)?);
    }
    Ok(corners)
}

fn fan(points: &[DVec3]) -> Vec<Triangle> {
    points
        .windows(2)
        .skip(1)
        .map(|pair| [points[0], pair[0], pair[1]])
        .filter(|[a, b, c]| (*b - *a).cross(*c - *a).length_squared() > 0.0)
        .collect()
}

fn read_polyline(entity: &Entity) -> Result<Polyline, String> {
    let flags = optional_i64(entity, 70)?.unwrap_or(0);
    // Smoothed meshes store the denser surface points instead.
    let count_codes = if flags & POLYLINE_SMOOTH != 0 {
        [73, 74]
    } else {
        [71, 72]
    };
    Ok(Polyline {
        line: entity.line,
        flags,
        counts: [
            optional_usize(entity, count_codes[0])?,
            optional_usize(entity, count_codes[1])?,
        ],
        elevation: optional_number(entity, 30)?.unwrap_or(0.0),
        normal: normal(entity)?,
        vertices: Vec::new(),
        faces: Vec::new(),
    })
}

fn add_poly_vertex(poly: &mut Polyline, entity: &Entity) -> Result<(), String> {
    let is_face = entity.has(71) || entity.has(72) || entity.has(73) || entity.has(74);
    if poly.flags & POLYLINE_POLYFACE_MESH != 0 && is_face {
        let mut face = Vec::new();
        for code in [71, 72, 73, 74] {
            if let Some(index) = optional_i64(entity, code)? {
                if index != 0 {
                    face.push(index);
                }
            }
        }
        if face.len() >= 3 {
            poly.faces.push(face);
        }
        return Ok(());
    }

    if optional_i64(entity, 70)?.unwrap_or(0) & VERTEX_SPLINE_FRAME != 0 {
        return Ok(());
    }
    if let Some(position) = point(entity, 10)? {
        let bulge = optional_number(entity, 42)?.unwrap_or(0.0);
        poly.vertices.push((position, bulge));
    }
    Ok(())
}

fn finish_polyline(
    poly: Polyline,
    transform: &DAffine3,
    output: &mut Output,
) -> Result<(), String> {
    let closed = poly.flags & POLYLINE_CLOSED != 0;
    let mut points: Vec<DVec3> = poly.vertices.iter().map(|vertex| vertex.0).collect();
    if poly.flags & POLYLINE_POLYFACE_MESH != 0 {
        let mut triangles = Vec::new();
        for face in &poly.faces {
            let mut corners = Vec::with_capacity(face.len());
            for &raw_index in face {
                let index = raw_index.unsigned_abs() as usize;
                if index == 0 || index > points.len() {
                    return Err(format!(
                        "Invalid DXF at line {}: polyface mesh face references vertex {} (mesh has {} vertices).",
                        poly.line,
                        raw_index,
                        points.len()
                    ));
                }
                corners.push(points[index - 1]);
            }
            triangles.extend(fan(&corners));
        }
        output.triangles(&triangles, transform)
    } else if poly.flags & POLYLINE_3D_POLYGON_MESH != 0 {
        let count = |index: usize, name: &str| {
            poly.counts[index].ok_or_else(|| {
                format!(
                    "Invalid DXF at line {}: 3D polygon mesh is missing its {name} vertex count.",
                    poly.line
                )
            })
        };
        let (m, n) = (count(0, "M")?, count(1, "N")?);
        if m == 0 || n == 0 || m.checked_mul(n) != Some(points.len()) {
            return Err(format!(
                "Invalid DXF at line {}: 3D polygon mesh declares {} × {} vertices but contains {}.",
                poly.line,
                m,
                n,
                points.len()
            ));
        }
        let closed_n = poly.flags & POLYLINE_CLOSED_N != 0;
        output.triangles(&grid_triangles(&points, m, n, closed, closed_n), transform)
    } else if poly.flags & POLYLINE_3D != 0 {
        if closed {
            points.extend(points.first().copied());
        }
        output.lines(&points, transform)
    } else {
        let vertices: Vec<(DVec2, f64)> = poly
            .vertices
            .iter()
            .map(|(point, bulge)| (point.truncate(), *bulge))
            .collect();
        let points: Vec<DVec3> = bulged_points(&vertices, closed)
            .into_iter()
            .map(|point| point.extend(poly.elevation))
            .collect();
        output.lines(&points, &(*transform * object_axes(poly.normal)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn dxf(body: &str) -> Vec<u8> {
        body.as_bytes().to_vec()
    }

    #[test]
    fn parses_example_dxf_file() {
        let bytes = std::fs::read("tests/fixtures/example.dxf").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 528);
        assert!(!mesh.vertices.is_empty());
    }

    #[test]
    fn parses_3dface_triangles_and_quads() {
        let bytes = dxf("0\nSECTION\n2\nTABLES\n0\nENDSEC\n\
             0\nSECTION\n2\nENTITIES\n\
             0\n3DFACE\n8\n0\n\
             10\n0\n20\n0\n30\n0\n\
             11\n1\n21\n0\n31\n0\n\
             12\n1\n22\n1\n32\n0\n\
             13\n1\n23\n1\n33\n0\n\
             0\n3DFACE\n\
             10\n0\n20\n0\n30\n0\n\
             11\n2\n21\n0\n31\n0\n\
             12\n2\n22\n2\n32\n0\n\
             13\n0\n23\n2\n33\n0\n\
             0\nENDSEC\n0\nEOF\n");
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 3);
        assert_eq!(mesh.vertices.len(), 6);
    }

    #[test]
    fn applies_insunits_scale_and_handles_crlf_bom() {
        let bytes = dxf("\u{feff}0\r\nSECTION\r\n2\r\nHEADER\r\n\
             9\r\n$INSUNITS\r\n70\r\n6\r\n0\r\nENDSEC\r\n\
             0\r\nSECTION\r\n2\r\nENTITIES\r\n\
             0\r\n3DFACE\r\n\
             10\r\n0\r\n20\r\n0\r\n30\r\n0\r\n\
             11\r\n0.001\r\n21\r\n0\r\n31\r\n0\r\n\
             12\r\n0\r\n22\r\n0.001\r\n32\r\n0\r\n\
             0\r\nENDSEC\r\n0\r\nEOF\r\n");
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.vertices[0], Vec3::ZERO);
        assert_eq!(mesh.vertices[1], Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(mesh.vertices[2], Vec3::new(0.0, 1.0, 0.0));
    }

    #[test]
    fn parses_polyface_mesh() {
        let bytes = dxf("0\nSECTION\n2\nENTITIES\n\
             0\nPOLYLINE\n70\n64\n\
             0\nVERTEX\n70\n192\n10\n0\n20\n0\n30\n0\n\
             0\nVERTEX\n70\n192\n10\n1\n20\n0\n30\n0\n\
             0\nVERTEX\n70\n192\n10\n1\n20\n1\n30\n0\n\
             0\nVERTEX\n70\n192\n10\n0\n20\n1\n30\n0\n\
             0\nVERTEX\n70\n128\n71\n1\n72\n2\n73\n3\n74\n-4\n\
             0\nSEQEND\n\
             0\nENDSEC\n0\nEOF\n");
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.triangles.len(), 2);
        assert_eq!(mesh.vertices.len(), 4);
    }

    #[test]
    fn expands_block_references() {
        // A line in a block with a base point, placed twice with scale 2.
        let bytes = dxf("0\nSECTION\n2\nBLOCKS\n\
             0\nBLOCK\n2\nPart\n10\n1\n20\n0\n30\n0\n\
             0\nLINE\n8\n0\n10\n1\n20\n0\n30\n0\n11\n2\n21\n0\n31\n0\n\
             0\nENDBLK\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n\
             0\nINSERT\n2\nPART\n10\n5\n20\n5\n41\n2\n42\n2\n43\n2\n50\n90\n\
             70\n2\n44\n10\n\
             0\nENDSEC\n0\nEOF\n");
        let mesh = parse(&bytes).unwrap();
        assert_eq!(mesh.lines, [[0, 1], [2, 3]]);
        let expected = [[5.0, 5.0], [5.0, 7.0], [5.0, 15.0], [5.0, 17.0]];
        for (vertex, [x, y]) in mesh.vertices.iter().zip(expected) {
            assert!(vertex.distance(Vec3::new(x, y, 0.0)) < 1.0e-5);
        }
    }

    #[test]
    fn parses_curves_and_skips_hidden_layers() {
        let bytes = dxf("0\nSECTION\n2\nTABLES\n\
             0\nLAYER\n2\nOff\n70\n0\n62\n-7\n0\nENDSEC\n\
             0\nSECTION\n2\nENTITIES\n\
             0\nLINE\n8\nOFF\n10\n0\n20\n0\n11\n99\n21\n0\n\
             0\nCIRCLE\n8\n0\n10\n0\n20\n0\n40\n2\n\
             0\nARC\n10\n0\n20\n0\n40\n3\n50\n0\n51\n90\n\
             0\nLWPOLYLINE\n70\n1\n10\n0\n20\n0\n10\n1\n20\n0\n10\n1\n20\n1\n\
             0\nENDSEC\n0\nEOF\n");
        let mesh = parse(&bytes).unwrap();
        assert!(mesh.triangles.is_empty());
        assert_eq!(mesh.lines.len(), 72 + 18 + 3);
        let max = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        assert!(max.distance(Vec3::new(3.0, 3.0, 0.0)) < 1.0e-5);
    }

    #[test]
    fn stops_at_recursive_blocks() {
        let bytes = dxf("0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nA\n\
             0\nLINE\n10\n0\n20\n0\n11\n1\n21\n0\n0\nINSERT\n2\nA\n10\n1\n\
             0\nENDBLK\n0\nENDSEC\n\
             0\nSECTION\n2\nENTITIES\n0\nINSERT\n2\nA\n10\n0\n0\nENDSEC\n0\nEOF\n");
        assert_eq!(parse(&bytes).unwrap().lines.len(), MAX_BLOCK_DEPTH);
    }

    #[test]
    fn rejects_invalid_dxf_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"AutoCAD Binary DXF\r\n\x1a\0").is_err());
        assert!(parse(b"not a dxf file\n").is_err());
        assert!(parse(b"0\nSECTION\n2\nENTITIES\n0\nENDSEC\n").is_err());
        assert!(parse(b"0\nSECTION\n2\nENTITIES\n0\n3DFACE\n10\nx\n0\nENDSEC\n").is_err());
    }
}
