//! FreeCAD document (`.FCStd`) loader.
//!
//! A `.FCStd` file is a ZIP archive containing `Document.xml` and OpenCASCADE
//! ASCII BREP shape files referenced from `Part::PropertyPartShape` properties.
//! This module extracts the visible shape objects and tessellates their BREP
//! faces into a triangle mesh.

use super::brep::{self, parameter_scale, run_parallel, CurveKind, Profile, Triangle};
use super::trim::{self, LoopPoint};
use crate::mesh::{MeshWelder, RawMesh};
use glam::{DVec2, DVec3, DVec4};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::io::{Cursor, Read, Seek};
use zip::ZipArchive;

const ANGULAR_STEP: f64 = 2.0 * PI / 48.0;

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

    fn from_placement(translation: DVec3, quat_xyzw: [f64; 4]) -> Self {
        let [x, y, z, w] = quat_xyzw;
        let norm = (x * x + y * y + z * z + w * w).sqrt();
        if norm < 1.0e-15 {
            return Self {
                m: Self::identity().m,
                t: translation,
            };
        }
        let (x, y, z, w) = (x / norm, y / norm, z / norm, w / norm);
        Self {
            m: [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - z * w),
                    2.0 * (x * z + y * w),
                ],
                [
                    2.0 * (x * y + z * w),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - x * w),
                ],
                [
                    2.0 * (x * z - y * w),
                    2.0 * (y * z + x * w),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
            t: translation,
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

    fn is_close(self, other: Self) -> bool {
        let size = self.t.abs().max_element().max(1.0);
        self.t.distance(other.t) <= size * 1.0e-6
            && self
                .m
                .iter()
                .flatten()
                .zip(other.m.iter().flatten())
                .all(|(a, b)| (a - b).abs() <= 1.0e-6)
    }

    fn determinant(self) -> f64 {
        let m = self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    fn mirrors(self) -> bool {
        self.determinant() < 0.0
    }

    /// Uniform scale; locations are not distorted otherwise.
    fn scale(self) -> f64 {
        self.determinant().abs().cbrt()
    }

    fn inverse(self) -> Option<Self> {
        let m = self.m;
        let det = self.determinant();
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
        let mut result = Self {
            m: inv,
            t: DVec3::ZERO,
        };
        result.t = -result.mul_vec(self.t);
        Some(result)
    }

    fn pow(self, exponent: i32) -> Option<Self> {
        let mut power = exponent;
        let mut base = if power < 0 {
            power = power.checked_neg()?;
            self.inverse()?
        } else {
            self
        };
        let mut result = Self::identity();
        while power > 0 {
            if power & 1 != 0 {
                result = result.mul(base);
            }
            base = base.mul(base);
            power >>= 1;
        }
        Some(result)
    }
}

// ---------------------------------------------------------------------------
// Document.xml
// ---------------------------------------------------------------------------

#[derive(Default)]
struct DocumentObject {
    type_name: String,
    shape: Option<String>,
    visible: bool,
    placement: Option<Transform>,
    tip: Option<String>,
    group: Vec<String>,
}

struct FreeCadDocument {
    objects: HashMap<String, DocumentObject>,
    order: Vec<String>,
}

fn xml_attr(start: &BytesStart<'_>, name: &str) -> Option<String> {
    for attribute in start.attributes().flatten() {
        if attribute.key.local_name().as_ref() == name {
            return Some(attribute.value.into_owned());
        }
    }
    None
}

fn parse_document_xml(xml: &[u8]) -> Result<FreeCadDocument, String> {
    // Invalid characters in names or comments should not prevent loading.
    let text = String::from_utf8_lossy(xml);
    let mut reader = Reader::from_str(&text);
    reader.config_mut().trim_text(true);

    let mut types: HashMap<String, String> = HashMap::new();
    let mut objects: HashMap<String, DocumentObject> = HashMap::new();
    let mut order: Vec<String> = Vec::new();
    let mut in_objects = false;
    let mut in_object_data = false;
    let mut current: Option<DocumentObject> = None;
    let mut current_prop: Option<String> = None;
    let mut buf = Vec::new();

    loop {
        let event = reader
            .read_event_into(&mut buf)
            .map_err(|error| format!("Invalid FCStd Document.xml: {error}"))?;
        match event {
            Event::Start(ref e) => match e.local_name().as_ref() {
                "Objects" => in_objects = true,
                "ObjectData" => in_object_data = true,
                "Object" if in_objects && !in_object_data => {
                    if let (Some(name), Some(kind)) = (xml_attr(e, "name"), xml_attr(e, "type")) {
                        types.insert(name, kind);
                    }
                }
                "Object" if in_object_data => {
                    if let Some(name) = xml_attr(e, "name") {
                        order.push(name.clone());
                        current = Some(DocumentObject {
                            type_name: types.get(&name).cloned().unwrap_or_default(),
                            shape: None,
                            visible: true,
                            placement: None,
                            tip: None,
                            group: Vec::new(),
                        });
                    }
                }
                "Property" if current.is_some() => {
                    current_prop = xml_attr(e, "name");
                }
                "PropertyPlacement" if current_prop.as_deref() == Some("Placement") => {
                    if let Some(obj) = current.as_mut() {
                        obj.placement = parse_property_placement(e);
                    }
                }
                "Bool" if current_prop.as_deref() == Some("Visibility") => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(value) = xml_attr(e, "value") {
                            obj.visible = value.eq_ignore_ascii_case("true") || value == "1";
                        }
                    }
                }
                "Part" if current_prop.as_deref() == Some("Shape") => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(file) = xml_attr(e, "file") {
                            if !file.is_empty() {
                                obj.shape = Some(file);
                            }
                        }
                    }
                }
                "Link" if current.is_some() => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(value) = xml_attr(e, "value") {
                            if !value.is_empty() {
                                match current_prop.as_deref() {
                                    Some("Tip") => obj.tip = Some(value),
                                    Some("Group") => obj.group.push(value),
                                    _ => {}
                                }
                            }
                        }
                    }
                }
                _ => {}
            },
            Event::Empty(ref e) => match e.local_name().as_ref() {
                "Object" if in_objects && !in_object_data => {
                    if let (Some(name), Some(kind)) = (xml_attr(e, "name"), xml_attr(e, "type")) {
                        types.insert(name, kind);
                    }
                }
                "PropertyPlacement" if current_prop.as_deref() == Some("Placement") => {
                    if let Some(obj) = current.as_mut() {
                        obj.placement = parse_property_placement(e);
                    }
                }
                "Bool" if current_prop.as_deref() == Some("Visibility") => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(value) = xml_attr(e, "value") {
                            obj.visible = value.eq_ignore_ascii_case("true") || value == "1";
                        }
                    }
                }
                "Part" if current_prop.as_deref() == Some("Shape") => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(file) = xml_attr(e, "file") {
                            if !file.is_empty() {
                                obj.shape = Some(file);
                            }
                        }
                    }
                }
                "Link" if current.is_some() => {
                    if let Some(obj) = current.as_mut() {
                        if let Some(value) = xml_attr(e, "value") {
                            if !value.is_empty() {
                                match current_prop.as_deref() {
                                    Some("Tip") => obj.tip = Some(value),
                                    Some("Group") => obj.group.push(value),
                                    _ => {}
                                }
                            }
                        }
                    }
                }
                _ => {}
            },
            Event::End(ref e) => match e.local_name().as_ref() {
                "Objects" => in_objects = false,
                "ObjectData" => in_object_data = false,
                "Object" if in_object_data => {
                    if let Some(obj) = current.take() {
                        if let Some(name) = order.last() {
                            objects.insert(name.clone(), obj);
                        }
                    }
                }
                "Property" => current_prop = None,
                _ => {}
            },
            Event::Eof => break,
            _ => {}
        }
        buf.clear();
    }

    for (name, obj) in objects.iter_mut() {
        if obj.type_name.is_empty() {
            if let Some(kind) = types.get(name) {
                obj.type_name = kind.clone();
            }
        }
    }

    Ok(FreeCadDocument { objects, order })
}

fn parse_property_placement(start: &BytesStart<'_>) -> Option<Transform> {
    let px = xml_attr(start, "Px")?.parse::<f64>().ok()?;
    let py = xml_attr(start, "Py")?.parse::<f64>().ok()?;
    let pz = xml_attr(start, "Pz")?.parse::<f64>().ok()?;
    let q0 = xml_attr(start, "Q0")
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(0.0);
    let q1 = xml_attr(start, "Q1")
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(0.0);
    let q2 = xml_attr(start, "Q2")
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(0.0);
    let q3 = xml_attr(start, "Q3")
        .and_then(|value| value.parse::<f64>().ok())
        .unwrap_or(1.0);
    Some(Transform::from_placement(
        DVec3::new(px, py, pz),
        [q0, q1, q2, q3],
    ))
}

// ---------------------------------------------------------------------------
// ZIP archive helpers and top-level FCStd loader
// ---------------------------------------------------------------------------

fn find_zip_entry(names: &[String], target: &str) -> Option<String> {
    if let Some(exact) = names.iter().find(|name| *name == target) {
        return Some(exact.clone());
    }
    let normalize = |value: &str| {
        value
            .replace('\\', "/")
            .trim_start_matches('/')
            .to_ascii_lowercase()
    };
    let wanted = normalize(target);
    if let Some(found) = names.iter().find(|name| normalize(name) == wanted) {
        return Some(found.clone());
    }
    let suffix = format!("/{wanted}");
    names
        .iter()
        .find(|name| normalize(name).ends_with(&suffix))
        .cloned()
}

fn read_zip_entry<R: Read + Seek>(
    archive: &mut ZipArchive<R>,
    names: &[String],
    target: &str,
    label: &str,
) -> Result<Vec<u8>, String> {
    let Some(actual) = find_zip_entry(names, target) else {
        return Err(format!("The FCStd archive is missing '{target}'."));
    };
    let mut file = archive
        .by_name(&actual)
        .map_err(|error| format!("Failed to open '{actual}' in FCStd archive: {error}"))?;
    let capacity = (file.size() as usize).min(256 * 1024 * 1024);
    let mut data = Vec::with_capacity(capacity);
    file.read_to_end(&mut data).map_err(|error| {
        format!("Failed to read {label} '{actual}' from FCStd archive: {error}")
    })?;
    Ok(data)
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The FCStd file is empty.".to_owned());
    }
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|error| format!("The FCStd file is not a valid ZIP archive: {error}"))?;
    let names = archive
        .file_names()
        .map(|name| name.map(|name| name.into_owned()))
        .collect::<Result<Vec<String>, _>>()
        .map_err(|error| format!("Invalid FCStd archive: {error}"))?;

    let document_name = names
        .iter()
        .find(|name| {
            name.rsplit(['/', '\\'])
                .next()
                .is_some_and(|base| base.eq_ignore_ascii_case("Document.xml"))
        })
        .cloned()
        .ok_or_else(|| "The FCStd archive does not contain Document.xml.".to_owned())?;
    let xml = read_zip_entry(&mut archive, &names, &document_name, "FreeCAD document")?;
    let document = parse_document_xml(&xml)?;

    let mut suppressed: HashSet<String> = HashSet::new();
    for (name, object) in &document.objects {
        if object.visible
            && object.type_name == "PartDesign::Body"
            && object
                .shape
                .as_deref()
                .is_some_and(|file| find_zip_entry(&names, file).is_some())
        {
            if let Some(tip) = &object.tip {
                if tip != name {
                    suppressed.insert(tip.clone());
                }
            }
            for member in &object.group {
                if member != name {
                    suppressed.insert(member.clone());
                }
            }
        }
    }

    let mut selected: Vec<(&String, &DocumentObject)> = Vec::new();
    for name in &document.order {
        let Some(object) = document.objects.get(name) else {
            continue;
        };
        if !object.visible || suppressed.contains(name) {
            continue;
        }
        let Some(shape) = object.shape.as_deref() else {
            continue;
        };
        if find_zip_entry(&names, shape).is_none() {
            continue;
        }
        selected.push((name, object));
    }

    if selected.is_empty() {
        return Err("The FreeCAD document does not contain any visible shape objects.".to_owned());
    }

    let mut welder = MeshWelder::new();
    for (name, object) in selected {
        let shape = object.shape.as_deref().unwrap_or_default();
        let data = read_zip_entry(&mut archive, &names, shape, "BREP shape")
            .map_err(|error| format!("Failed to read shape for object '{name}': {error}"))?;
        let brep = Brep::parse(&data, object.placement.unwrap_or_else(Transform::identity))
            .map_err(|error| format!("Failed to parse BREP shape for object '{name}': {error}"))?;
        brep.tessellate_into(&mut welder)?;
    }

    let mut raw = welder.finish();
    if raw.triangles.is_empty() {
        return Err("The FCStd document does not contain any renderable faces.".to_owned());
    }
    orient_outward(&mut raw);
    Ok(raw)
}

/// Parses a single shape in the text format of OpenCASCADE (`.brep`, `.brp`).
pub fn parse_brep(bytes: &[u8]) -> Result<RawMesh, String> {
    if !bytes
        .windows(b"Topology V".len())
        .take(1024)
        .any(|window| window == b"Topology V")
    {
        return Err("The BREP file is not an OpenCASCADE shape in text form.".to_owned());
    }
    let mut welder = MeshWelder::new();
    Brep::parse(bytes, Transform::identity())?.tessellate_into(&mut welder)?;
    let mut raw = welder.finish();
    if raw.triangles.is_empty() {
        return Err("The BREP file does not contain any renderable faces.".to_owned());
    }
    orient_outward(&mut raw);
    Ok(raw)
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

// ---------------------------------------------------------------------------
// BREP curves and surfaces
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
enum Curve3d {
    Line {
        p: DVec3,
        d: DVec3,
    },
    Circle {
        center: DVec3,
        dx: DVec3,
        dy: DVec3,
        r: f64,
    },
    Ellipse {
        center: DVec3,
        dmaj: DVec3,
        dmin: DVec3,
        rmaj: f64,
        rmin: f64,
    },
    Parabola {
        p: DVec3,
        dx: DVec3,
        dy: DVec3,
        f: f64,
    },
    Hyperbola {
        p: DVec3,
        dx: DVec3,
        dy: DVec3,
        kx: f64,
        ky: f64,
    },
    BSpline {
        degree: usize,
        poles: Vec<(DVec3, f64)>,
        knots: Vec<f64>,
        periodic: bool,
    },
    Trimmed {
        base: Box<Curve3d>,
    },
    Offset {
        base: Box<Curve3d>,
        distance: f64,
        direction: DVec3,
    },
}

#[derive(Clone, Debug)]
enum Curve2d {
    Line {
        p: DVec2,
        d: DVec2,
    },
    Circle {
        center: DVec2,
        dx: DVec2,
        dy: DVec2,
        r: f64,
    },
    Ellipse {
        center: DVec2,
        dmaj: DVec2,
        dmin: DVec2,
        rmaj: f64,
        rmin: f64,
    },
    Parabola {
        p: DVec2,
        dx: DVec2,
        dy: DVec2,
        f: f64,
    },
    Hyperbola {
        p: DVec2,
        dx: DVec2,
        dy: DVec2,
        kx: f64,
        ky: f64,
    },
    BSpline {
        degree: usize,
        poles: Vec<(DVec2, f64)>,
        knots: Vec<f64>,
    },
    Trimmed {
        base: Box<Curve2d>,
    },
    Offset {
        base: Box<Curve2d>,
        distance: f64,
    },
}

pub(super) fn deboor(points: &[DVec4], knots: &[f64], degree: usize, u: f64) -> Option<DVec4> {
    let count = points.len();
    if count == 0 || degree + 1 > count || knots.len() < count + degree + 1 {
        return None;
    }
    let domain_start = knots[degree];
    let domain_end = knots[count];
    // Also rejects NaN, which has no order.
    if !matches!(
        domain_start.partial_cmp(&domain_end),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    ) {
        return None;
    }
    let u = u.clamp(domain_start, domain_end);
    let mut span = if u >= domain_end { count - 1 } else { degree };
    while span < count - 1 && u >= knots[span + 1] {
        span += 1;
    }
    let mut work: Vec<DVec4> = Vec::with_capacity(degree + 1);
    for j in 0..=degree {
        work.push(points[span - degree + j]);
    }
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let i = span - degree + j;
            let denom = knots[i + degree - r + 1] - knots[i];
            let alpha = if denom.abs() < 1.0e-15 {
                0.0
            } else {
                (u - knots[i]) / denom
            };
            work[j] = work[j] * alpha + work[j - 1] * (1.0 - alpha);
        }
    }
    Some(work[degree])
}

fn eval_bspline3(degree: usize, poles: &[(DVec3, f64)], knots: &[f64], u: f64) -> Option<DVec3> {
    let homogeneous: Vec<DVec4> = poles
        .iter()
        .map(|(point, weight)| {
            let w = if weight.abs() < 1.0e-15 { 1.0 } else { *weight };
            DVec4::new(point.x * w, point.y * w, point.z * w, w)
        })
        .collect();
    let value = deboor(&homogeneous, knots, degree, u)?;
    let w = if value.w.abs() < 1.0e-15 {
        1.0
    } else {
        value.w
    };
    Some(DVec3::new(value.x / w, value.y / w, value.z / w))
}

fn eval_bspline2(degree: usize, poles: &[(DVec2, f64)], knots: &[f64], u: f64) -> Option<DVec2> {
    let homogeneous: Vec<DVec4> = poles
        .iter()
        .map(|(point, weight)| {
            let w = if weight.abs() < 1.0e-15 { 1.0 } else { *weight };
            DVec4::new(point.x * w, point.y * w, 0.0, w)
        })
        .collect();
    let value = deboor(&homogeneous, knots, degree, u)?;
    let w = if value.w.abs() < 1.0e-15 {
        1.0
    } else {
        value.w
    };
    Some(DVec2::new(value.x / w, value.y / w))
}

impl Curve3d {
    fn eval(&self, u: f64) -> Option<DVec3> {
        match self {
            Self::Line { p, d } => Some(*p + *d * u),
            Self::Circle { center, dx, dy, r } => {
                Some(*center + *dx * (r * u.cos()) + *dy * (r * u.sin()))
            }
            Self::Ellipse {
                center,
                dmaj,
                dmin,
                rmaj,
                rmin,
            } => Some(*center + *dmaj * (rmaj * u.cos()) + *dmin * (rmin * u.sin())),
            Self::Parabola { p, dx, dy, f } => {
                let safe_f = if f.abs() < 1.0e-15 { 1.0 } else { *f };
                Some(*p + *dx * (u * u / (4.0 * safe_f)) + *dy * u)
            }
            Self::Hyperbola { p, dx, dy, kx, ky } => {
                Some(*p + *dx * (kx * u.cosh()) + *dy * (ky * u.sinh()))
            }
            Self::BSpline {
                degree,
                poles,
                knots,
                periodic,
            } => {
                let u = if *periodic {
                    wrap(u, *degree, knots)
                } else {
                    u
                };
                eval_bspline3(*degree, poles, knots, u)
            }
            // Edges on circles can continue after the end of the range.
            Self::Trimmed { base, .. } => base.eval(u),
            Self::Offset {
                base,
                distance,
                direction,
            } => Some(base.eval(u)? + *direction * *distance),
        }
    }

    /// Parameters and points of a polyline that follows the curve.
    fn flatten(
        &self,
        first: f64,
        last: f64,
        eval: impl Fn(f64) -> Option<DVec3>,
    ) -> Vec<(f64, DVec3)> {
        let mut parameters = vec![first];
        self.breaks(first, last, &mut parameters);
        parameters.push(last);
        parameters.sort_by(f64::total_cmp);
        parameters.dedup();
        let mut points = Vec::new();
        for pair in parameters.windows(2) {
            let (Some(a), Some(b)) = (eval(pair[0]), eval(pair[1])) else {
                continue;
            };
            if points.is_empty() {
                points.push((pair[0], a));
            }
            subdivide((pair[0], a), (pair[1], b), &eval, 0, &mut points);
            points.push((pair[1], b));
        }
        points
    }

    /// Parameters between which the curve is smooth.
    fn breaks(&self, first: f64, last: f64, output: &mut Vec<f64>) {
        match self {
            Self::Line { .. } => {}
            Self::Circle { .. } | Self::Ellipse { .. } => {
                let steps = ((last - first).abs() / ANGULAR_STEP - 1.0e-6)
                    .ceil()
                    .clamp(1.0, 4096.0) as usize;
                output.extend(
                    (1..steps).map(|step| first + (last - first) * step as f64 / steps as f64),
                );
            }
            Self::Parabola { .. } | Self::Hyperbola { .. } => output.push((first + last) * 0.5),
            Self::BSpline {
                degree,
                knots,
                periodic,
                ..
            } => {
                let inner = &knots[(*degree).min(knots.len())..];
                let inner = &inner[..inner.len().saturating_sub(*degree)];
                let period = match (periodic, inner.first(), inner.last()) {
                    (true, Some(low), Some(high)) => high - low,
                    _ => 0.0,
                };
                for shift in [-period, 0.0, period] {
                    output.extend(
                        inner
                            .iter()
                            .map(|knot| knot + shift)
                            .filter(|knot| *knot > first && *knot < last),
                    );
                }
            }
            Self::Trimmed { base, .. } | Self::Offset { base, .. } => {
                base.breaks(first, last, output);
            }
        }
    }

    /// The same curve for the mesher that all BREP formats use.
    fn shared(&self, world: Transform) -> Option<brep::Curve> {
        let kind = match self {
            Self::Line { .. } => CurveKind::Line,
            Self::Circle { center, dx, dy, r } => CurveKind::Ellipse {
                center: world.apply(*center),
                major: world.mul_vec(*dx * *r),
                minor: world.mul_vec(*dy * *r),
            },
            Self::Ellipse {
                center,
                dmaj,
                dmin,
                rmaj,
                rmin,
            } => CurveKind::Ellipse {
                center: world.apply(*center),
                major: world.mul_vec(*dmaj * *rmaj),
                minor: world.mul_vec(*dmin * *rmin),
            },
            Self::Parabola { p, dx, dy, f } => CurveKind::Parabola {
                center: world.apply(*p),
                a: world.mul_vec(*dx / (4.0 * f)),
                b: world.mul_vec(*dy),
            },
            Self::Hyperbola { p, dx, dy, kx, ky } => CurveKind::Hyperbola {
                center: world.apply(*p),
                a: world.mul_vec(*dx * *kx),
                b: world.mul_vec(*dy * *ky),
            },
            Self::BSpline {
                degree,
                poles,
                knots,
                ..
            } => CurveKind::Nurbs(brep::SplineCurve::new(
                *degree,
                knots.clone(),
                weighted(poles, world),
            )?),
            Self::Trimmed { base, .. } => return base.shared(world),
            Self::Offset { .. } => return None,
        };
        Some(brep::Curve {
            kind,
            reversed: false,
        })
    }

    fn profile(&self, world: Transform) -> Option<Profile> {
        match self {
            Self::Line { p, d } => Some(Profile::Line {
                origin: world.apply(*p),
                direction: world.mul_vec(*d),
            }),
            Self::Trimmed { base, .. } => base.profile(world),
            _ => self.shared(world).map(Profile::Curve),
        }
    }
}

/// Splits a span until neighbouring chords bend by less than one step.
fn subdivide(
    a: (f64, DVec3),
    b: (f64, DVec3),
    eval: &impl Fn(f64) -> Option<DVec3>,
    depth: usize,
    output: &mut Vec<(f64, DVec3)>,
) {
    let at = |t: f64| Some((t, eval(t)?));
    let middle = (a.0 + b.0) * 0.5;
    let (Some(q1), Some(m), Some(q3)) = (
        at((a.0 + middle) * 0.5),
        at(middle),
        at((middle + b.0) * 0.5),
    ) else {
        return;
    };
    let bend: f64 = [a.1, q1.1, m.1, q3.1, b.1]
        .windows(3)
        .map(|p| {
            let (first, second) = (p[1] - p[0], p[2] - p[1]);
            first.cross(second).length().atan2(first.dot(second))
        })
        .sum();
    if depth < 6 && bend > ANGULAR_STEP * 1.01 {
        subdivide(a, m, eval, depth + 1, output);
        output.push(m);
        subdivide(m, b, eval, depth + 1, output);
    }
}

impl Curve2d {
    fn eval(&self, u: f64) -> Option<DVec2> {
        match self {
            Self::Line { p, d } => Some(*p + *d * u),
            Self::Circle { center, dx, dy, r } => {
                Some(*center + *dx * (r * u.cos()) + *dy * (r * u.sin()))
            }
            Self::Ellipse {
                center,
                dmaj,
                dmin,
                rmaj,
                rmin,
            } => Some(*center + *dmaj * (rmaj * u.cos()) + *dmin * (rmin * u.sin())),
            Self::Parabola { p, dx, dy, f } => {
                let safe_f = if f.abs() < 1.0e-15 { 1.0 } else { *f };
                Some(*p + *dx * (u * u / (4.0 * safe_f)) + *dy * u)
            }
            Self::Hyperbola { p, dx, dy, kx, ky } => {
                Some(*p + *dx * (kx * u.cosh()) + *dy * (ky * u.sinh()))
            }
            Self::BSpline {
                degree,
                poles,
                knots,
                ..
            } => eval_bspline2(*degree, poles, knots, u),
            // Edges on circles can continue after the end of the range.
            Self::Trimmed { base, .. } => base.eval(u),
            Self::Offset { base, distance } => {
                let point = base.eval(u)?;
                let delta = 1.0e-6;
                let tangent = (base.eval(u + delta)? - base.eval(u - delta)?).try_normalize()?;
                let normal = DVec2::new(-tangent.y, tangent.x);
                Some(point + normal * *distance)
            }
        }
    }

    fn sample_steps(&self, first: f64, last: f64) -> usize {
        let span = (last - first).abs();
        match self {
            Self::Line { .. } => 1,
            Self::Circle { .. } | Self::Ellipse { .. } => {
                ((span / (2.0 * PI)) * 48.0).ceil().clamp(4.0, 64.0) as usize
            }
            Self::Parabola { .. } | Self::Hyperbola { .. } => {
                (span * 16.0).ceil().clamp(8.0, 64.0) as usize
            }
            Self::BSpline {
                degree,
                poles,
                knots,
                ..
            } => {
                let domain = if poles.len() > *degree {
                    knots[poles.len()] - knots[*degree]
                } else {
                    1.0
                };
                let fraction = if domain.abs() > 1.0e-12 {
                    span / domain
                } else {
                    span
                };
                ((fraction * 24.0).ceil().clamp(6.0, 32.0)) as usize
            }
            Self::Trimmed { base, .. } => base.sample_steps(first, last).max(4),
            Self::Offset { base, .. } => base.sample_steps(first, last),
        }
    }
}

enum SurfaceKind {
    Plane {
        p: DVec3,
        du: DVec3,
        dv: DVec3,
    },
    Cylinder {
        p: DVec3,
        dv: DVec3,
        dx: DVec3,
        dy: DVec3,
        r: f64,
    },
    Cone {
        p: DVec3,
        dz: DVec3,
        dx: DVec3,
        dy: DVec3,
        r: f64,
        angle: f64,
    },
    Sphere {
        p: DVec3,
        dz: DVec3,
        dx: DVec3,
        dy: DVec3,
        r: f64,
    },
    Torus {
        p: DVec3,
        dz: DVec3,
        dx: DVec3,
        dy: DVec3,
        r1: f64,
        r2: f64,
    },
    Extrusion {
        direction: DVec3,
        curve: Box<Curve3d>,
    },
    Revolution {
        p: DVec3,
        direction: DVec3,
        curve: Box<Curve3d>,
    },
    BSpline {
        degree_u: usize,
        degree_v: usize,
        poles: Vec<Vec<(DVec3, f64)>>,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        periodic: [bool; 2],
    },
    Trim {
        inner: Box<Surface>,
        range: [f64; 4],
    },
    Offset {
        inner: Box<Surface>,
        distance: f64,
    },
}

struct Surface {
    kind: SurfaceKind,
}

/// Moves a parameter of a periodic spline into its domain.
fn wrap(t: f64, degree: usize, knots: &[f64]) -> f64 {
    let (Some(&low), Some(&high)) = (
        knots.get(degree),
        knots.get((knots.len()).wrapping_sub(degree + 1)),
    ) else {
        return t;
    };
    if t >= low && t <= high || high <= low {
        return t;
    }
    low + (t - low).rem_euclid(high - low)
}

/// The poles and knots that have an influence at `t`.
fn active(t: f64, degree: usize, count: usize, knots: &[f64]) -> Option<(usize, &[f64])> {
    if degree == 0 || count <= degree || knots.len() < count + degree + 1 {
        return None;
    }
    let span = degree + knots[degree + 1..count].partition_point(|knot| *knot <= t);
    // A clamped end belongs to the last span with a length.
    let span = (degree..=span)
        .rev()
        .find(|&span| knots[span] < knots[span + 1])
        .unwrap_or(span);
    Some((span - degree, &knots[span - degree..span + degree + 2]))
}

fn eval_bspline_surface(
    [degree_u, degree_v]: [usize; 2],
    poles: &[Vec<(DVec3, f64)>],
    [knots_u, knots_v]: [&[f64]; 2],
    [u, v]: [f64; 2],
) -> Option<DVec3> {
    let (first_u, knots_u) = active(u, degree_u, poles.len(), knots_u)?;
    let (first_v, knots_v) = active(v, degree_v, poles[0].len(), knots_v)?;
    let mut rows = Vec::with_capacity(degree_u + 1);
    for row in &poles[first_u..=first_u + degree_u] {
        let row: Vec<DVec4> = row[first_v..=first_v + degree_v]
            .iter()
            .map(|(point, weight)| (*point * *weight).extend(*weight))
            .collect();
        rows.push(deboor(&row, knots_v, degree_v, v)?);
    }
    let value = deboor(&rows, knots_u, degree_u, u)?;
    Some(brep::project_weight(value))
}

impl Surface {
    fn eval(&self, u: f64, v: f64) -> Option<DVec3> {
        match &self.kind {
            SurfaceKind::Plane { p, du, dv } => Some(*p + *du * u + *dv * v),
            SurfaceKind::Cylinder { p, dv, dx, dy, r } => {
                Some(*p + *dx * (r * u.cos()) + *dy * (r * u.sin()) + *dv * v)
            }
            SurfaceKind::Cone {
                p,
                dz,
                dx,
                dy,
                r,
                angle,
            } => {
                let rho = r + v * angle.sin();
                Some(*p + *dx * (rho * u.cos()) + *dy * (rho * u.sin()) + *dz * (v * angle.cos()))
            }
            SurfaceKind::Sphere { p, dz, dx, dy, r } => Some(
                *p + *dx * (r * v.cos() * u.cos())
                    + *dy * (r * v.cos() * u.sin())
                    + *dz * (r * v.sin()),
            ),
            SurfaceKind::Torus {
                p,
                dz,
                dx,
                dy,
                r1,
                r2,
            } => {
                let radial = r1 + r2 * v.cos();
                Some(
                    *p + *dx * (radial * u.cos()) + *dy * (radial * u.sin()) + *dz * (r2 * v.sin()),
                )
            }
            SurfaceKind::Extrusion { direction, curve } => Some(curve.eval(u)? + *direction * v),
            SurfaceKind::Revolution {
                p,
                direction,
                curve,
            } => {
                let point = curve.eval(v)? - *p;
                let axis = direction.try_normalize()?;
                let (sin_a, cos_a) = u.sin_cos();
                let rotated = point * cos_a
                    + axis.cross(point) * sin_a
                    + axis * (axis.dot(point) * (1.0 - cos_a));
                Some(*p + rotated)
            }
            SurfaceKind::BSpline {
                degree_u,
                degree_v,
                poles,
                knots_u,
                knots_v,
                periodic,
            } => {
                let u = if periodic[0] {
                    wrap(u, *degree_u, knots_u)
                } else {
                    u
                };
                let v = if periodic[1] {
                    wrap(v, *degree_v, knots_v)
                } else {
                    v
                };
                eval_bspline_surface([*degree_u, *degree_v], poles, [knots_u, knots_v], [u, v])
            }
            SurfaceKind::Trim { inner, .. } => inner.eval(u, v),
            SurfaceKind::Offset { inner, distance } => {
                let point = inner.eval(u, v)?;
                let normal = inner
                    .normal(u, v)
                    // Poles only have a normal next to them.
                    .or_else(|| {
                        let step = 1.0e-3;
                        [(step, step), (step, -step), (-step, step), (-step, -step)]
                            .into_iter()
                            .find_map(|(du, dv)| inner.normal(u + du, v + dv))
                    })?;
                Some(point + normal * *distance)
            }
        }
    }

    fn is_plane(&self) -> bool {
        match &self.kind {
            SurfaceKind::Plane { .. } => true,
            SurfaceKind::Trim { inner, .. } | SurfaceKind::Offset { inner, .. } => inner.is_plane(),
            _ => false,
        }
    }

    /// Finds the parameters of points on a plane.
    fn plane_projection(&self, world: Transform) -> Option<impl Fn(DVec3) -> DVec2> {
        let mut surface = self;
        while let SurfaceKind::Trim { inner, .. } | SurfaceKind::Offset { inner, .. } =
            &surface.kind
        {
            surface = inner;
        }
        let SurfaceKind::Plane { p, du, dv } = surface.kind else {
            return None;
        };
        let inverse = world.inverse()?;
        Some(move |point: DVec3| {
            let offset = inverse.apply(point) - p;
            DVec2::new(offset.dot(du), offset.dot(dv))
        })
    }

    /// The direction of `dP/du × dP/dv`.
    fn normal(&self, u: f64, v: f64) -> Option<DVec3> {
        let step = 1.0e-5;
        let du = self.eval(u + step, v)? - self.eval(u - step, v)?;
        let dv = self.eval(u, v + step)? - self.eval(u, v - step)?;
        let normal = du.cross(dv);
        (normal.length() > du.length().max(dv.length()).powi(2) * 1.0e-6)
            .then(|| normal.normalize())
    }

    /// The parameters of the complete surface if it is limited.
    fn range(&self) -> Option<[f64; 4]> {
        match &self.kind {
            SurfaceKind::Sphere { .. } => Some([0.0, 2.0 * PI, -PI / 2.0, PI / 2.0]),
            SurfaceKind::Torus { .. } => Some([0.0, 2.0 * PI, 0.0, 2.0 * PI]),
            SurfaceKind::BSpline {
                degree_u,
                degree_v,
                poles,
                knots_u,
                knots_v,
                ..
            } => Some([
                *knots_u.get(*degree_u)?,
                *knots_u.get(poles.len())?,
                *knots_v.get(*degree_v)?,
                *knots_v.get(poles.first()?.len())?,
            ]),
            SurfaceKind::Trim { range, .. } => Some(*range),
            SurfaceKind::Offset { inner, .. } => inner.range(),
            _ => None,
        }
    }

    /// The same surface for the mesher that all BREP formats use.
    fn shared(&self, world: Transform, loops: &[Vec<DVec3>]) -> Option<brep::Surface> {
        let scale = world.scale();
        let unit = |v: DVec3| world.mul_vec(v).normalize_or_zero();
        let mut inward = false;
        let kind = match &self.kind {
            SurfaceKind::Plane { p, du, dv } => brep::SurfaceKind::Plane {
                origin: world.apply(*p),
                u: unit(*du),
                v: unit(*dv),
            },
            SurfaceKind::Cylinder { p, dv, dx, dy, r } => brep::SurfaceKind::Cone {
                center: world.apply(*p),
                axis: unit(*dv),
                x: unit(*dx),
                y: unit(*dy),
                radius: r * scale,
                slope: 0.0,
            },
            SurfaceKind::Cone {
                p,
                dz,
                dx,
                dy,
                r,
                angle,
            } => brep::SurfaceKind::Cone {
                center: world.apply(*p),
                axis: unit(*dz),
                x: unit(*dx),
                y: unit(*dy),
                radius: r * scale,
                slope: angle.tan(),
            },
            SurfaceKind::Sphere { p, dz, dx, dy, r } => {
                // The mesher chooses its own right-handed axes.
                let (x, y, z) = (unit(*dx), unit(*dy), unit(*dz));
                inward = x.cross(y).dot(z) < 0.0;
                brep::SurfaceKind::Sphere {
                    center: world.apply(*p),
                    radius: r * scale,
                    axes: [x, y, z],
                }
            }
            SurfaceKind::Torus {
                p,
                dz,
                dx,
                dy,
                r1,
                r2,
            } => brep::SurfaceKind::Torus {
                center: world.apply(*p),
                axes: [unit(*dx), unit(*dy), unit(*dz)],
                major: r1 * scale,
                minor: r2 * scale,
            },
            SurfaceKind::Extrusion { direction, curve } => {
                return brep::Surface::extruded(&curve.profile(world)?, unit(*direction), loops);
            }
            SurfaceKind::Revolution {
                p,
                direction,
                curve,
            } => {
                let axis = if world.mirrors() {
                    -unit(*direction)
                } else {
                    unit(*direction)
                };
                return brep::Surface::revolved(
                    &curve.profile(world)?,
                    world.apply(*p),
                    axis,
                    loops,
                );
            }
            SurfaceKind::BSpline {
                degree_u,
                degree_v,
                poles,
                knots_u,
                knots_v,
                ..
            } => {
                let columns: Vec<Vec<DVec4>> =
                    poles.iter().map(|row| weighted(row, world)).collect();
                brep::SurfaceKind::Nurbs(brep::SplineSurface::from_columns(
                    [*degree_u, *degree_v],
                    [knots_u.clone(), knots_v.clone()],
                    &columns,
                )?)
            }
            SurfaceKind::Trim { inner, .. } => return inner.shared(world, loops),
            SurfaceKind::Offset { inner, distance } => {
                let side = if world.mirrors() { -scale } else { scale };
                return inner.shared(world, loops)?.offset(distance * side);
            }
        };
        Some(brep::Surface { kind, inward })
    }
}

fn weighted(poles: &[(DVec3, f64)], world: Transform) -> Vec<DVec4> {
    poles
        .iter()
        .map(|(point, weight)| (world.apply(*point) * *weight).extend(*weight))
        .collect()
}

// ---------------------------------------------------------------------------
// Token / line stream helpers for ASCII BREP sections
// ---------------------------------------------------------------------------

struct Tokens<'a> {
    lines: &'a [&'a str],
    line_index: usize,
    current: Vec<&'a str>,
    token_index: usize,
}

impl<'a> Tokens<'a> {
    fn new(lines: &'a [&'a str]) -> Self {
        Self {
            lines,
            line_index: 0,
            current: Vec::new(),
            token_index: 0,
        }
    }

    fn next(&mut self) -> Result<&'a str, String> {
        loop {
            if self.token_index < self.current.len() {
                let token = self.current[self.token_index];
                self.token_index += 1;
                return Ok(token);
            }
            if self.line_index >= self.lines.len() {
                return Err("Unexpected end of BREP data.".to_owned());
            }
            let line = self.lines[self.line_index].trim();
            self.line_index += 1;
            self.current = line.split_whitespace().collect();
            self.token_index = 0;
        }
    }

    fn next_f64(&mut self) -> Result<f64, String> {
        let token = self.next()?;
        token
            .parse::<f64>()
            .or_else(|_| token.replace('D', "E").replace('d', "e").parse::<f64>())
            .map_err(|_| format!("Invalid real number '{token}' in BREP data."))
    }

    fn next_i32(&mut self) -> Result<i32, String> {
        let token = self.next()?;
        token
            .parse::<i32>()
            .map_err(|_| format!("Invalid integer '{token}' in BREP data."))
    }

    fn next_usize(&mut self) -> Result<usize, String> {
        let value = self.next_i32()?;
        usize::try_from(value).map_err(|_| format!("Invalid index '{value}' in BREP data."))
    }

    fn next_vec3(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(
            self.next_f64()?,
            self.next_f64()?,
            self.next_f64()?,
        ))
    }

    fn next_vec2(&mut self) -> Result<DVec2, String> {
        Ok(DVec2::new(self.next_f64()?, self.next_f64()?))
    }
}

fn parse_curve3d(tokens: &mut Tokens<'_>) -> Result<Curve3d, String> {
    parse_curve3d_depth(tokens, 0)
}

fn parse_curve3d_depth(tokens: &mut Tokens<'_>, depth: usize) -> Result<Curve3d, String> {
    if depth > 16 {
        return Err("BREP curve nesting is too deep.".to_owned());
    }
    let kind = tokens.next_i32()?;
    match kind {
        1 => Ok(Curve3d::Line {
            p: tokens.next_vec3()?,
            d: tokens.next_vec3()?,
        }),
        2 => {
            let center = tokens.next_vec3()?;
            let _normal = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let r = tokens.next_f64()?;
            Ok(Curve3d::Circle { center, dx, dy, r })
        }
        3 => {
            let center = tokens.next_vec3()?;
            let _normal = tokens.next_vec3()?;
            let dmaj = tokens.next_vec3()?;
            let dmin = tokens.next_vec3()?;
            let rmaj = tokens.next_f64()?;
            let rmin = tokens.next_f64()?;
            Ok(Curve3d::Ellipse {
                center,
                dmaj,
                dmin,
                rmaj,
                rmin,
            })
        }
        4 => {
            let p = tokens.next_vec3()?;
            let _normal = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let f = tokens.next_f64()?;
            Ok(Curve3d::Parabola { p, dx, dy, f })
        }
        5 => {
            let p = tokens.next_vec3()?;
            let _normal = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let kx = tokens.next_f64()?;
            let ky = tokens.next_f64()?;
            Ok(Curve3d::Hyperbola { p, dx, dy, kx, ky })
        }
        6 => {
            let rational = tokens.next_i32()? != 0;
            let degree = tokens.next_usize()?;
            let mut poles = Vec::with_capacity(degree + 1);
            for _ in 0..=degree {
                let point = tokens.next_vec3()?;
                let weight = if rational { tokens.next_f64()? } else { 1.0 };
                poles.push((point, weight));
            }
            let mut knots = Vec::with_capacity(2 * (degree + 1));
            knots.extend(std::iter::repeat_n(0.0, degree + 1));
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            Ok(Curve3d::BSpline {
                degree,
                poles,
                knots,
                periodic: false,
            })
        }
        7 => {
            let rational = tokens.next_i32()? != 0;
            let periodic = tokens.next_i32()? != 0;
            let degree = tokens.next_usize()?;
            let pole_count = tokens.next_usize()?;
            let knot_count = tokens.next_usize()?;
            let mut poles = Vec::with_capacity(pole_count);
            for _ in 0..pole_count {
                let point = tokens.next_vec3()?;
                let weight = if rational { tokens.next_f64()? } else { 1.0 };
                poles.push((point, weight));
            }
            let mut knots = Vec::new();
            for _ in 0..knot_count {
                let knot = tokens.next_f64()?;
                let multiplicity = tokens.next_usize()?;
                knots.extend(std::iter::repeat_n(knot, multiplicity));
            }
            if periodic {
                unroll(degree, &mut poles, &mut knots);
            }
            Ok(Curve3d::BSpline {
                degree,
                poles,
                knots,
                periodic,
            })
        }
        8 => {
            // The range; edges have their own.
            tokens.next_f64()?;
            tokens.next_f64()?;
            let base = parse_curve3d_depth(tokens, depth + 1)?;
            Ok(Curve3d::Trimmed {
                base: Box::new(base),
            })
        }
        9 => {
            let distance = tokens.next_f64()?;
            let direction = tokens.next_vec3()?;
            let base = parse_curve3d_depth(tokens, depth + 1)?;
            Ok(Curve3d::Offset {
                base: Box::new(base),
                distance,
                direction,
            })
        }
        _ => Err(format!("Unsupported 3D BREP curve record type {kind}.")),
    }
}

fn parse_curve2d(tokens: &mut Tokens<'_>) -> Result<Curve2d, String> {
    parse_curve2d_depth(tokens, 0)
}

fn parse_curve2d_depth(tokens: &mut Tokens<'_>, depth: usize) -> Result<Curve2d, String> {
    if depth > 16 {
        return Err("BREP 2D curve nesting is too deep.".to_owned());
    }
    let kind = tokens.next_i32()?;
    match kind {
        1 => Ok(Curve2d::Line {
            p: tokens.next_vec2()?,
            d: tokens.next_vec2()?,
        }),
        2 => {
            let center = tokens.next_vec2()?;
            let dx = tokens.next_vec2()?;
            let dy = tokens.next_vec2()?;
            let r = tokens.next_f64()?;
            Ok(Curve2d::Circle { center, dx, dy, r })
        }
        3 => {
            let center = tokens.next_vec2()?;
            let dmaj = tokens.next_vec2()?;
            let dmin = tokens.next_vec2()?;
            let rmaj = tokens.next_f64()?;
            let rmin = tokens.next_f64()?;
            Ok(Curve2d::Ellipse {
                center,
                dmaj,
                dmin,
                rmaj,
                rmin,
            })
        }
        4 => {
            let p = tokens.next_vec2()?;
            let dx = tokens.next_vec2()?;
            let dy = tokens.next_vec2()?;
            let f = tokens.next_f64()?;
            Ok(Curve2d::Parabola { p, dx, dy, f })
        }
        5 => {
            let p = tokens.next_vec2()?;
            let dx = tokens.next_vec2()?;
            let dy = tokens.next_vec2()?;
            let kx = tokens.next_f64()?;
            let ky = tokens.next_f64()?;
            Ok(Curve2d::Hyperbola { p, dx, dy, kx, ky })
        }
        6 => {
            let rational = tokens.next_i32()? != 0;
            let degree = tokens.next_usize()?;
            let mut poles = Vec::with_capacity(degree + 1);
            for _ in 0..=degree {
                let point = tokens.next_vec2()?;
                let weight = if rational { tokens.next_f64()? } else { 1.0 };
                poles.push((point, weight));
            }
            let mut knots = Vec::with_capacity(2 * (degree + 1));
            knots.extend(std::iter::repeat_n(0.0, degree + 1));
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            Ok(Curve2d::BSpline {
                degree,
                poles,
                knots,
            })
        }
        7 => {
            let rational = tokens.next_i32()? != 0;
            let _periodic = tokens.next_i32()? != 0;
            let degree = tokens.next_usize()?;
            let pole_count = tokens.next_usize()?;
            let knot_count = tokens.next_usize()?;
            let mut poles = Vec::with_capacity(pole_count);
            for _ in 0..pole_count {
                let point = tokens.next_vec2()?;
                let weight = if rational { tokens.next_f64()? } else { 1.0 };
                poles.push((point, weight));
            }
            let mut knots = Vec::new();
            for _ in 0..knot_count {
                let knot = tokens.next_f64()?;
                let multiplicity = tokens.next_usize()?;
                knots.extend(std::iter::repeat_n(knot, multiplicity));
            }
            Ok(Curve2d::BSpline {
                degree,
                poles,
                knots,
            })
        }
        8 => {
            // The range; edges have their own.
            tokens.next_f64()?;
            tokens.next_f64()?;
            let base = parse_curve2d_depth(tokens, depth + 1)?;
            Ok(Curve2d::Trimmed {
                base: Box::new(base),
            })
        }
        9 => {
            let distance = tokens.next_f64()?;
            let base = parse_curve2d_depth(tokens, depth + 1)?;
            Ok(Curve2d::Offset {
                base: Box::new(base),
                distance,
            })
        }
        _ => Err(format!("Unsupported 2D BREP curve record type {kind}.")),
    }
}

fn parse_surface(tokens: &mut Tokens<'_>, depth: usize) -> Result<Surface, String> {
    if depth > 16 {
        return Err("BREP surface nesting is too deep.".to_owned());
    }
    let kind = tokens.next_i32()?;
    match kind {
        1 => {
            let p = tokens.next_vec3()?;
            let _normal = tokens.next_vec3()?;
            let du = tokens.next_vec3()?;
            let dv = tokens.next_vec3()?;
            Ok(Surface {
                kind: SurfaceKind::Plane { p, du, dv },
            })
        }
        2 => {
            let p = tokens.next_vec3()?;
            let dv = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let r = tokens.next_f64()?;
            Ok(Surface {
                kind: SurfaceKind::Cylinder { p, dv, dx, dy, r },
            })
        }
        3 => {
            let p = tokens.next_vec3()?;
            let dz = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let r = tokens.next_f64()?;
            let angle = tokens.next_f64()?;
            Ok(Surface {
                kind: SurfaceKind::Cone {
                    p,
                    dz,
                    dx,
                    dy,
                    r,
                    angle,
                },
            })
        }
        4 => {
            let p = tokens.next_vec3()?;
            let dz = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let r = tokens.next_f64()?;
            Ok(Surface {
                kind: SurfaceKind::Sphere { p, dz, dx, dy, r },
            })
        }
        5 => {
            let p = tokens.next_vec3()?;
            let dz = tokens.next_vec3()?;
            let dx = tokens.next_vec3()?;
            let dy = tokens.next_vec3()?;
            let r1 = tokens.next_f64()?;
            let r2 = tokens.next_f64()?;
            Ok(Surface {
                kind: SurfaceKind::Torus {
                    p,
                    dz,
                    dx,
                    dy,
                    r1,
                    r2,
                },
            })
        }
        6 => {
            let direction = tokens.next_vec3()?;
            let curve = parse_curve3d_depth(tokens, depth + 1)?;
            Ok(Surface {
                kind: SurfaceKind::Extrusion {
                    direction,
                    curve: Box::new(curve),
                },
            })
        }
        7 => {
            let p = tokens.next_vec3()?;
            let direction = tokens.next_vec3()?;
            let curve = parse_curve3d_depth(tokens, depth + 1)?;
            Ok(Surface {
                kind: SurfaceKind::Revolution {
                    p,
                    direction,
                    curve: Box::new(curve),
                },
            })
        }
        8 => {
            let rational_u = tokens.next_i32()? != 0;
            let rational_v = tokens.next_i32()? != 0;
            let degree_u = tokens.next_usize()?;
            let degree_v = tokens.next_usize()?;
            let rational = rational_u || rational_v;
            let mut poles = Vec::with_capacity(degree_u + 1);
            for _ in 0..=degree_u {
                let mut row = Vec::with_capacity(degree_v + 1);
                for _ in 0..=degree_v {
                    let point = tokens.next_vec3()?;
                    let weight = if rational { tokens.next_f64()? } else { 1.0 };
                    row.push((point, weight));
                }
                poles.push(row);
            }
            let knots_u = clamped_knots(degree_u);
            let knots_v = clamped_knots(degree_v);
            Ok(Surface {
                kind: SurfaceKind::BSpline {
                    degree_u,
                    degree_v,
                    poles,
                    knots_u,
                    knots_v,
                    periodic: [false; 2],
                },
            })
        }
        9 => {
            let rational_u = tokens.next_i32()? != 0;
            let rational_v = tokens.next_i32()? != 0;
            let periodic_u = tokens.next_i32()? != 0;
            let periodic_v = tokens.next_i32()? != 0;
            let degree_u = tokens.next_usize()?;
            let degree_v = tokens.next_usize()?;
            let pole_count_u = tokens.next_usize()?;
            let pole_count_v = tokens.next_usize()?;
            let knot_count_u = tokens.next_usize()?;
            let knot_count_v = tokens.next_usize()?;
            let rational = rational_u || rational_v;
            let mut poles = Vec::with_capacity(pole_count_u);
            for _ in 0..pole_count_u {
                let mut row = Vec::with_capacity(pole_count_v);
                for _ in 0..pole_count_v {
                    let point = tokens.next_vec3()?;
                    let weight = if rational { tokens.next_f64()? } else { 1.0 };
                    row.push((point, weight));
                }
                poles.push(row);
            }
            let mut knots_u = read_knots(tokens, knot_count_u)?;
            let mut knots_v = read_knots(tokens, knot_count_v)?;
            if periodic_u {
                unroll(degree_u, &mut poles, &mut knots_u);
            }
            if periodic_v {
                let knots = knots_v.clone();
                for row in &mut poles {
                    knots_v = knots.clone();
                    unroll(degree_v, row, &mut knots_v);
                }
            }
            Ok(Surface {
                kind: SurfaceKind::BSpline {
                    degree_u,
                    degree_v,
                    poles,
                    knots_u,
                    knots_v,
                    periodic: [periodic_u, periodic_v],
                },
            })
        }
        10 => {
            let mut range = [0.0; 4];
            for value in &mut range {
                *value = tokens.next_f64()?;
            }
            let inner = parse_surface(tokens, depth + 1)?;
            Ok(Surface {
                kind: SurfaceKind::Trim {
                    inner: Box::new(inner),
                    range,
                },
            })
        }
        11 => {
            let distance = tokens.next_f64()?;
            let inner = parse_surface(tokens, depth + 1)?;
            Ok(Surface {
                kind: SurfaceKind::Offset {
                    inner: Box::new(inner),
                    distance,
                },
            })
        }
        _ => Err(format!("Unsupported BREP surface record type {kind}.")),
    }
}

fn clamped_knots(degree: usize) -> Vec<f64> {
    let mut knots = Vec::with_capacity(2 * (degree + 1));
    knots.extend(std::iter::repeat_n(0.0, degree + 1));
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    knots
}

/// Repeats the knots and poles at the seam of a periodic spline, so that it can
/// be evaluated like any other.
fn unroll<T: Clone>(degree: usize, poles: &mut Vec<T>, knots: &mut Vec<f64>) {
    let (Some(&first), Some(&last)) = (knots.first(), knots.last()) else {
        return;
    };
    let multiplicity = knots.iter().take_while(|knot| **knot == first).count();
    let Some(missing) = (degree + 1).checked_sub(multiplicity) else {
        return;
    };
    let count = knots.len();
    if count != poles.len() + multiplicity || missing > poles.len() {
        return;
    }
    let period = last - first;
    let before = knots[count - multiplicity - missing..count - multiplicity]
        .iter()
        .map(|knot| knot - period);
    let after = knots[multiplicity..multiplicity + missing]
        .iter()
        .map(|knot| knot + period);
    *knots = before.chain(knots.iter().copied()).chain(after).collect();
    poles.extend_from_within(..missing);
}

fn read_knots(tokens: &mut Tokens<'_>, count: usize) -> Result<Vec<f64>, String> {
    let mut knots = Vec::new();
    for _ in 0..count {
        let knot = tokens.next_f64()?;
        let multiplicity = tokens.next_usize()?;
        knots.extend(std::iter::repeat_n(knot, multiplicity));
    }
    Ok(knots)
}

// ---------------------------------------------------------------------------
// BREP topology records
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct ShapeRef {
    orientation: bool,
    shape: usize,
    location: usize,
}

#[derive(Clone)]
enum EdgeRep {
    Curve3d {
        curve: usize,
        location: usize,
        first: f64,
        last: f64,
    },
    PCurve {
        /// Seams have a second curve for the reversed edge.
        curves: [usize; 2],
        surface: usize,
        location: usize,
        first: f64,
        last: f64,
    },
}

#[derive(Clone)]
struct Edge {
    reps: Vec<EdgeRep>,
    degenerated: bool,
}

impl Edge {
    fn curve3d(&self) -> Option<(usize, usize, f64, f64)> {
        for rep in &self.reps {
            if let EdgeRep::Curve3d {
                curve,
                location,
                first,
                last,
            } = rep
            {
                return Some((*curve, *location, *first, *last));
            }
        }
        None
    }
}

#[derive(Clone)]
struct Face {
    surface: usize,
    location: usize,
}

#[derive(Clone)]
enum ShapeKind {
    Vertex(DVec3),
    Edge(Edge),
    Wire,
    Face(Face),
    Shell,
    Solid,
    CompSolid,
    Compound,
}

#[derive(Clone)]
struct Shape {
    kind: ShapeKind,
    refs: Vec<ShapeRef>,
}

enum LocationRaw {
    Matrix(Transform),
    Composite(Vec<(usize, i32)>),
}

struct Brep {
    locations: Vec<Transform>,
    curve2ds: Vec<Curve2d>,
    curves: Vec<Curve3d>,
    surfaces: Vec<Surface>,
    shapes: Vec<Shape>,
    root_orientation: bool,
    root_shape: usize,
    root_location: usize,
    object_placement: Transform,
}

struct LineReader<'a> {
    lines: &'a [&'a str],
    index: usize,
}

impl<'a> LineReader<'a> {
    fn new(lines: &'a [&'a str], start: usize) -> Self {
        Self {
            lines,
            index: start,
        }
    }

    fn next_line(&mut self) -> Result<&'a str, String> {
        if self.index >= self.lines.len() {
            return Err("Unexpected end of BREP topology section.".to_owned());
        }
        let line = self.lines[self.index];
        self.index += 1;
        Ok(line)
    }

    fn next_nonempty(&mut self) -> Result<&'a str, String> {
        loop {
            let line = self.next_line()?;
            let trimmed = line.trim();
            if !trimmed.is_empty() {
                return Ok(trimmed);
            }
        }
    }
}

fn leading_usize(token: &str) -> Result<usize, String> {
    let digits: String = token.chars().take_while(char::is_ascii_digit).collect();
    digits
        .parse::<usize>()
        .map_err(|_| format!("Invalid BREP index token '{token}'."))
}

fn parse_shape_refs(reader: &mut LineReader<'_>) -> Result<Vec<ShapeRef>, String> {
    let mut refs = Vec::new();
    loop {
        let line = reader.next_line()?;
        let has_end = line.contains('*');
        let cleaned = line.replace('*', " ");
        let tokens: Vec<&str> = cleaned.split_whitespace().collect();
        let mut index = 0;
        while index + 1 < tokens.len() {
            let oriented = tokens[index];
            let mut chars = oriented.chars();
            let orientation = match chars.next() {
                Some('+') => true,
                Some('-') => false,
                _ => {
                    index += 1;
                    continue;
                }
            };
            let id_text: String = chars.collect();
            let shape = id_text
                .parse::<usize>()
                .map_err(|_| format!("Invalid BREP shape reference '{oriented}'."))?;
            let location = tokens[index + 1]
                .parse::<usize>()
                .map_err(|_| format!("Invalid BREP location reference '{}'.", tokens[index + 1]))?;
            refs.push(ShapeRef {
                orientation,
                shape,
                location,
            });
            index += 2;
        }
        if has_end {
            break;
        }
    }
    Ok(refs)
}

fn parse_locations(tokens: &mut Tokens<'_>, count: usize) -> Result<Vec<LocationRaw>, String> {
    let mut raw = Vec::with_capacity(count);
    for _ in 0..count {
        let kind = tokens.next_i32()?;
        match kind {
            1 => {
                let mut rows = [[0.0; 4]; 3];
                for row in &mut rows {
                    for value in row {
                        *value = tokens.next_f64()?;
                    }
                }
                raw.push(LocationRaw::Matrix(Transform::from_rows(rows)));
            }
            2 => {
                let mut pairs = Vec::new();
                loop {
                    let index = tokens.next_i32()?;
                    if index == 0 {
                        break;
                    }
                    let power = tokens.next_i32()?;
                    pairs.push((index as usize, power));
                }
                raw.push(LocationRaw::Composite(pairs));
            }
            _ => {
                return Err(format!("Unsupported BREP location record type {kind}."));
            }
        }
    }
    Ok(raw)
}

fn resolve_locations(raw: &[LocationRaw]) -> Result<Vec<Transform>, String> {
    fn resolve(
        index: usize,
        raw: &[LocationRaw],
        cache: &mut [Option<Transform>],
        visiting: &mut [bool],
    ) -> Result<Transform, String> {
        if index == 0 {
            return Ok(Transform::identity());
        }
        if index > raw.len() {
            return Err(format!("BREP location index {index} is out of range."));
        }
        if let Some(value) = cache[index - 1] {
            return Ok(value);
        }
        if visiting[index - 1] {
            return Err("BREP locations contain a cycle.".to_owned());
        }
        visiting[index - 1] = true;
        let value = match &raw[index - 1] {
            LocationRaw::Matrix(transform) => *transform,
            LocationRaw::Composite(pairs) => {
                let mut result = Transform::identity();
                for &(child, power) in pairs.iter().rev() {
                    let child_transform = resolve(child, raw, cache, visiting)?;
                    let powered = child_transform.pow(power).ok_or_else(|| {
                        format!("Invalid BREP location power {power} for location {child}.")
                    })?;
                    result = result.mul(powered);
                }
                result
            }
        };
        visiting[index - 1] = false;
        cache[index - 1] = Some(value);
        Ok(value)
    }

    let mut cache = vec![None; raw.len()];
    let mut visiting = vec![false; raw.len()];
    let mut resolved = Vec::with_capacity(raw.len());
    for index in 1..=raw.len() {
        resolved.push(resolve(index, raw, &mut cache, &mut visiting)?);
    }
    Ok(resolved)
}

const BREP_SECTIONS: [&str; 9] = [
    "Locations",
    "Curve2ds",
    "Curves",
    "Polygon3D",
    "PolygonOnTriangulations",
    "Surfaces",
    "Triangulations",
    "TShapes",
    "PolygonOnTriangulation",
];

impl Brep {
    fn parse(data: &[u8], object_placement: Transform) -> Result<Self, String> {
        let text = String::from_utf8_lossy(data);
        let lines: Vec<&str> = text.lines().collect();
        if lines.is_empty() {
            return Err("The BREP shape is empty.".to_owned());
        }
        let format_version = lines
            .iter()
            .find_map(|line| {
                let index = line.find("Topology V")?;
                line[index + "Topology V".len()..]
                    .chars()
                    .next()
                    .and_then(|ch| ch.to_digit(10))
            })
            .unwrap_or(1);

        let mut headers: Vec<(usize, &str, usize)> = Vec::new();
        for (line_index, line) in lines.iter().enumerate() {
            let mut parts = line.split_whitespace();
            let Some(name) = parts.next() else {
                continue;
            };
            let Some(count_text) = parts.next() else {
                continue;
            };
            if BREP_SECTIONS.contains(&name) {
                if let Ok(count) = count_text.parse::<usize>() {
                    headers.push((line_index, name, count));
                }
            }
        }
        let section_range = |name: &str| -> Option<(usize, usize, usize)> {
            let position = headers.iter().position(|(_, entry, _)| *entry == name)?;
            let (start_line, _, count) = headers[position];
            let end_line = headers
                .get(position + 1)
                .map(|(line_index, _, _)| *line_index)
                .unwrap_or(lines.len());
            Some((start_line + 1, end_line, count))
        };

        let locations = if let Some((start, end, count)) = section_range("Locations") {
            let mut tokens = Tokens::new(&lines[start..end]);
            let raw = parse_locations(&mut tokens, count)?;
            resolve_locations(&raw)?
        } else {
            Vec::new()
        };

        let curve2ds = if let Some((start, end, count)) = section_range("Curve2ds") {
            let mut tokens = Tokens::new(&lines[start..end]);
            let mut curves = Vec::with_capacity(count);
            for _ in 0..count {
                curves.push(parse_curve2d(&mut tokens)?);
            }
            curves
        } else {
            Vec::new()
        };

        let curves = if let Some((start, end, count)) = section_range("Curves") {
            let mut tokens = Tokens::new(&lines[start..end]);
            let mut curves = Vec::with_capacity(count);
            for _ in 0..count {
                curves.push(parse_curve3d(&mut tokens)?);
            }
            curves
        } else {
            Vec::new()
        };

        let surfaces = if let Some((start, end, count)) = section_range("Surfaces") {
            let mut tokens = Tokens::new(&lines[start..end]);
            let mut surfaces = Vec::with_capacity(count);
            for _ in 0..count {
                surfaces.push(parse_surface(&mut tokens, 0)?);
            }
            surfaces
        } else {
            Vec::new()
        };

        let Some((tstart, tend, shape_count)) = section_range("TShapes") else {
            return Err("The BREP shape does not contain a TShapes section.".to_owned());
        };
        let mut reader = LineReader::new(&lines[..tend], tstart);
        let mut shape_slots: Vec<Option<Shape>> = (0..=shape_count).map(|_| None).collect();

        for position in 0..shape_count {
            let shape_id = shape_count - position;
            let type_line = reader.next_nonempty()?;
            let (kind, refs) = match type_line {
                "Ve" => {
                    let _tolerance = reader.next_nonempty()?;
                    let point: Vec<f64> = reader
                        .next_nonempty()?
                        .split_whitespace()
                        .map(parse_real)
                        .collect::<Result<_, _>>()?;
                    let [x, y, z] = point[..] else {
                        return Err("Invalid BREP vertex position.".to_owned());
                    };
                    loop {
                        let line = reader.next_line()?;
                        if line.trim() == "0 0" {
                            break;
                        }
                    }
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Vertex(DVec3::new(x, y, z)), refs)
                }
                "Ed" => {
                    // Tolerance, two flags for parameters, and degenerated.
                    let degenerated =
                        reader.next_nonempty()?.split_whitespace().nth(3) == Some("1");
                    let mut reps = Vec::new();
                    loop {
                        let line = reader.next_line()?;
                        let trimmed = line.trim();
                        if trimmed.is_empty() {
                            continue;
                        }
                        if trimmed == "0" {
                            break;
                        }
                        let tokens: Vec<&str> = trimmed.split_whitespace().collect();
                        let rep_type = tokens.first().and_then(|value| value.parse::<i32>().ok());
                        match rep_type {
                            Some(1) if tokens.len() >= 5 => {
                                reps.push(EdgeRep::Curve3d {
                                    curve: leading_usize(tokens[1])?,
                                    location: leading_usize(tokens[2])?,
                                    first: parse_real(tokens[3])?,
                                    last: parse_real(tokens[4])?,
                                });
                            }
                            Some(2) if tokens.len() >= 6 => {
                                reps.push(EdgeRep::PCurve {
                                    curves: [leading_usize(tokens[1])?; 2],
                                    surface: leading_usize(tokens[2])?,
                                    location: leading_usize(tokens[3])?,
                                    first: parse_real(tokens[4])?,
                                    last: parse_real(tokens[5])?,
                                });
                                if format_version == 2 {
                                    let _uv_points = reader.next_nonempty()?;
                                }
                            }
                            Some(3) if tokens.len() >= 7 => {
                                reps.push(EdgeRep::PCurve {
                                    curves: [leading_usize(tokens[1])?, leading_usize(tokens[2])?],
                                    surface: leading_usize(tokens[3])?,
                                    location: leading_usize(tokens[4])?,
                                    first: parse_real(tokens[5])?,
                                    last: parse_real(tokens[6])?,
                                });
                                if format_version == 2 {
                                    let _uv_points = reader.next_nonempty()?;
                                }
                            }
                            Some(4) | Some(5) | Some(6) | Some(7) => {}
                            _ => {}
                        }
                    }
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Edge(Edge { reps, degenerated }), refs)
                }
                "Wi" => {
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Wire, refs)
                }
                "Fa" => {
                    let header = reader.next_nonempty()?;
                    let header_tokens: Vec<&str> = header.split_whitespace().collect();
                    let (surface, location) = if header_tokens.len() >= 4 {
                        if header_tokens[0] == "2" {
                            (0, 0)
                        } else {
                            (
                                leading_usize(header_tokens[2]).unwrap_or(0),
                                leading_usize(header_tokens[3]).unwrap_or(0),
                            )
                        }
                    } else {
                        (0, 0)
                    };
                    let mut flags_line = reader.next_nonempty()?;
                    let parts: Vec<&str> = flags_line.split_whitespace().collect();
                    if parts.first() == Some(&"2") && parts.len() >= 2 {
                        flags_line = reader.next_nonempty()?;
                    }
                    let _flags = flags_line;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Face(Face { surface, location }), refs)
                }
                "Sh" => {
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Shell, refs)
                }
                "So" => {
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Solid, refs)
                }
                "CS" => {
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::CompSolid, refs)
                }
                "Co" => {
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Compound, refs)
                }
                other => {
                    return Err(format!("Unsupported BREP topology shape type '{other}'."));
                }
            };
            shape_slots[shape_id] = Some(Shape { kind, refs });
        }

        let root_line = reader.next_nonempty()?;
        let root_tokens: Vec<&str> = root_line.split_whitespace().collect();
        if root_tokens.len() < 2 {
            return Err("Invalid BREP root shape record.".to_owned());
        }
        let root_oriented = root_tokens[0];
        // Internal and external shapes (`i`, `e`) do not have a side.
        let root_orientation = !root_oriented.starts_with('-');
        let root_shape = root_oriented
            .trim_start_matches(['+', '-', 'i', 'e'])
            .parse::<usize>()
            .map_err(|_| format!("Invalid BREP root shape reference '{root_oriented}'."))?;
        let root_location = leading_usize(root_tokens[1])?;

        let mut shapes = Vec::with_capacity(shape_count + 1);
        shapes.push(Shape {
            kind: ShapeKind::Compound,
            refs: Vec::new(),
        });
        for slot in shape_slots.into_iter().skip(1) {
            shapes.push(slot.ok_or_else(|| "Missing BREP shape record.".to_owned())?);
        }

        Ok(Self {
            locations,
            curve2ds,
            curves,
            surfaces,
            shapes,
            root_orientation,
            root_shape,
            root_location,
            object_placement,
        })
    }

    fn location(&self, index: usize) -> Result<Transform, String> {
        if index == 0 {
            Ok(Transform::identity())
        } else {
            self.locations
                .get(index - 1)
                .copied()
                .ok_or_else(|| format!("BREP location index {index} is out of range."))
        }
    }
}

fn parse_real(token: &str) -> Result<f64, String> {
    token
        .parse::<f64>()
        .or_else(|_| token.replace('D', "E").replace('d', "e").parse::<f64>())
        .map_err(|_| format!("Invalid real number '{token}' in BREP topology."))
}

/// A face with its position, and the edges of its wires.
struct FaceInstance {
    surface: usize,
    transform: Transform,
    forward: bool,
    wires: Vec<Vec<EdgeInstance>>,
}

struct EdgeInstance {
    shape: usize,
    forward: bool,
    world: Transform,
}

impl Brep {
    fn tessellate_into(&self, welder: &mut MeshWelder) -> Result<(), String> {
        let mut faces = Vec::new();
        let root = self
            .object_placement
            .mul(self.location(self.root_location)?);
        self.collect_faces(self.root_shape, root, self.root_orientation, &mut faces, 0)?;
        if faces.is_empty() {
            return Err("The BREP shape does not contain any faces.".to_owned());
        }
        for triangle in run_parallel(&faces, |face| self.tessellate_face(face)) {
            welder.add_triangle(triangle.map(|point| point.as_vec3()))?;
        }
        Ok(())
    }

    fn shape(&self, id: usize) -> Result<&Shape, String> {
        self.shapes
            .get(id)
            .ok_or_else(|| format!("BREP shape index {id} is out of range."))
    }

    fn collect_faces(
        &self,
        id: usize,
        world: Transform,
        forward: bool,
        faces: &mut Vec<FaceInstance>,
        depth: usize,
    ) -> Result<(), String> {
        if depth > 256 {
            return Err("BREP topology nesting is too deep.".to_owned());
        }
        let shape = self.shape(id)?;
        match &shape.kind {
            ShapeKind::Face(face) => {
                let mut wires = Vec::new();
                for wire in &shape.refs {
                    let wire_world = world.mul(self.location(wire.location)?);
                    let mut edges = Vec::new();
                    for edge in &self.shape(wire.shape)?.refs {
                        edges.push(EdgeInstance {
                            shape: edge.shape,
                            forward: edge.orientation == wire.orientation,
                            world: wire_world.mul(self.location(edge.location)?),
                        });
                    }
                    if !wire.orientation {
                        edges.reverse();
                    }
                    wires.push(edges);
                }
                faces.push(FaceInstance {
                    surface: face.surface,
                    transform: world.mul(self.location(face.location)?),
                    forward,
                    wires,
                });
            }
            ShapeKind::Vertex(_) | ShapeKind::Edge(_) | ShapeKind::Wire => {}
            _ => {
                for child in &shape.refs {
                    self.collect_faces(
                        child.shape,
                        world.mul(self.location(child.location)?),
                        forward == child.orientation,
                        faces,
                        depth + 1,
                    )?;
                }
            }
        }
        Ok(())
    }

    fn tessellate_face(&self, face: &FaceInstance) -> Vec<Triangle> {
        let Some(surface) = face
            .surface
            .checked_sub(1)
            .and_then(|index| self.surfaces.get(index))
        else {
            return Vec::new();
        };
        let mut triangles = self
            .tessellate_stored(face, surface)
            .unwrap_or_else(|| self.tessellate_projected(face, surface));
        // Without a side of its own, a mirrored surface faces the other way.
        if face.forward == face.transform.mirrors() {
            triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        triangles.retain(|[a, b, c]| a != b && b != c && c != a);
        triangles
    }

    /// Uses the curves that the file has in the parameters of the surface.
    fn tessellate_stored(&self, face: &FaceInstance, surface: &Surface) -> Option<Vec<Triangle>> {
        let eval = |uv: DVec2| Some(face.transform.apply(surface.eval(uv.x, uv.y)?));
        let mut loops = Vec::new();
        for wire in &face.wires {
            let mut edges = Vec::new();
            for edge in wire {
                edges.extend(self.edge_on_surface(edge, face, &eval)?);
            }
            if !lies_on_surface(&edges, &eval) {
                return None;
            }
            for points in connect_parameters(edges)? {
                if points.len() > 2 {
                    loops.push(points);
                }
            }
        }
        if face.wires.is_empty() {
            loops.push(outline(surface.range()?, &eval)?);
        }
        let flat = surface.is_plane();
        let mut triangles = Vec::new();
        for (outer, holes) in separate_loops(loops) {
            let scale = if flat {
                DVec2::ONE
            } else {
                parameter_scale(&outer, &eval)
            };
            let evaluator: Option<trim::Evaluator<'_>> = if flat { None } else { Some(&eval) };
            triangles.extend(trim::triangulate(&outer, &holes, scale, evaluator));
        }
        Some(triangles)
    }

    /// Finds the parameters of the edges from their position in space.
    fn tessellate_projected(&self, face: &FaceInstance, surface: &Surface) -> Vec<Triangle> {
        let mut loops = Vec::new();
        for wire in &face.wires {
            let mut edges = Vec::new();
            for edge in wire {
                let Some(points) = self.edge_points(edge, face, surface) else {
                    continue;
                };
                let mut points: Vec<DVec3> = points.into_iter().map(|(_, point)| point).collect();
                if !edge.forward {
                    points.reverse();
                }
                edges.push((edge.shape, points));
            }
            loops.extend(connect_edges(edges));
        }
        let points: Vec<Vec<DVec3>> = loops
            .iter()
            .map(|edges| edges.iter().flat_map(|(_, p)| p.iter().copied()).collect())
            .collect();
        let surface = surface.shared(face.transform, &points);
        brep::tessellate_face(surface.as_ref(), &loops, false)
    }

    /// Finds the curve of an edge in the parameters of a face. An edge can be
    /// used several times on one surface, with one curve for every position.
    fn pcurve(
        &self,
        edge: &Edge,
        instance: &EdgeInstance,
        face: &FaceInstance,
    ) -> Option<(&Curve2d, f64, f64)> {
        let (index, first, last) = edge.reps.iter().find_map(|rep| match rep {
            EdgeRep::PCurve {
                curves,
                surface,
                location,
                first,
                last,
            } if *surface == face.surface => {
                let world = instance.world.mul(self.location(*location).ok()?);
                world.is_close(face.transform).then_some((
                    curves[usize::from(!instance.forward)],
                    *first,
                    *last,
                ))
            }
            _ => None,
        })?;
        Some((self.curve2ds.get(index.checked_sub(1)?)?, first, last))
    }

    fn edge(&self, instance: &EdgeInstance) -> Option<(&Edge, [Option<DVec3>; 2])> {
        let shape = self.shapes.get(instance.shape)?;
        let ShapeKind::Edge(edge) = &shape.kind else {
            return None;
        };
        let vertex = |forward: bool| {
            let vertex = shape.refs.iter().find(|v| v.orientation == forward)?;
            let ShapeKind::Vertex(point) = self.shapes.get(vertex.shape)?.kind else {
                return None;
            };
            let world = instance.world.mul(self.location(vertex.location).ok()?);
            Some(world.apply(point))
        };
        Some((edge, [vertex(true), vertex(false)]))
    }

    /// Samples an edge in its own direction, with the parameters of the points.
    /// Edges without a length, as at the apex of a cone, have no points.
    fn edge_points(
        &self,
        instance: &EdgeInstance,
        face: &FaceInstance,
        surface: &Surface,
    ) -> Option<Vec<(f64, DVec3)>> {
        let (edge, ends) = self.edge(instance)?;
        if edge.degenerated {
            return None;
        }
        let mut points = if let Some((index, location, first, last)) = edge.curve3d() {
            // The result only depends on the edge, so that both of its faces
            // get the same points.
            let curve = self.curves.get(index.checked_sub(1)?)?;
            let world = instance.world.mul(self.location(location).ok()?);
            curve.flatten(first, last, |t| Some(world.apply(curve.eval(t)?)))
        } else {
            // Only a curve in the parameters of the surface is stored.
            let (curve, first, last) = self.pcurve(edge, instance, face)?;
            let steps = curve.sample_steps(first, last).max(24);
            (0..=steps)
                .filter_map(|step| {
                    let t = first + (last - first) * step as f64 / steps as f64;
                    let uv = curve.eval(t)?;
                    Some((t, face.transform.apply(surface.eval(uv.x, uv.y)?)))
                })
                .collect()
        };
        if points.len() < 2 || points.iter().any(|(_, point)| !point.is_finite()) {
            return None;
        }
        let last = points.len() - 1;
        points[0].1 = ends[0].unwrap_or(points[0].1);
        points[last].1 = ends[1].unwrap_or(points[last].1);
        Some(points)
    }

    /// The points of an edge in the direction of its wire. `None` if the file
    /// does not have their parameters, and empty if the edge can be left out.
    fn edge_on_surface(
        &self,
        instance: &EdgeInstance,
        face: &FaceInstance,
        eval: trim::Evaluator<'_>,
    ) -> Option<Option<Vec<LoopPoint>>> {
        let (edge, ends) = self.edge(instance)?;
        let surface = self.surfaces.get(face.surface - 1)?;
        let stored = self.pcurve(edge, instance, face);
        let mut points: Vec<LoopPoint> = match stored {
            Some((curve, first, last)) if edge.degenerated || edge.curve3d().is_none() => {
                let steps = curve.sample_steps(first, last).max(24);
                (0..=steps)
                    .map(|step| {
                        let t = first + (last - first) * step as f64 / steps as f64;
                        let uv = curve.eval(t)?;
                        let vertex = match step {
                            0 => ends[0],
                            _ if step == steps => ends[1],
                            _ if edge.degenerated => ends[0],
                            _ => None,
                        };
                        let pos = vertex.or_else(|| eval(uv))?;
                        Some(LoopPoint { uv, pos })
                    })
                    .collect::<Option<_>>()?
            }
            Some((curve, first, last)) => {
                let (_, _, low, high) = edge.curve3d()?;
                let points = self.edge_points(instance, face, surface)?;
                points
                    .into_iter()
                    .map(|(t, pos)| {
                        // Both curves normally have the same range.
                        let t = if first == low && last == high {
                            t
                        } else {
                            first + (last - first) * (t - low) / (high - low)
                        };
                        let uv = curve.eval(t).filter(|uv| uv.is_finite())?;
                        Some(LoopPoint { uv, pos })
                    })
                    .collect::<Option<_>>()?
            }
            None if edge.degenerated => return Some(None),
            // Files leave out the curves on planes.
            None => {
                let project = surface.plane_projection(face.transform)?;
                self.edge_points(instance, face, surface)?
                    .into_iter()
                    .map(|(_, pos)| LoopPoint {
                        uv: project(pos),
                        pos,
                    })
                    .collect()
            }
        };
        if !instance.forward {
            points.reverse();
        }
        Some(Some(points))
    }
}

/// Puts the edges of a wire in order by their parameters. Unlike positions,
/// these are different on both sides of a seam. `None` if there are gaps.
fn connect_parameters(mut edges: Vec<Vec<LoopPoint>>) -> Option<Vec<Vec<LoopPoint>>> {
    edges.retain(|points| points.len() > 1);
    let all = || edges.iter().flatten();
    let low = all().fold(DVec2::INFINITY, |low, p| low.min(p.uv));
    let high = all().fold(DVec2::NEG_INFINITY, |high, p| high.max(p.uv));
    let size = (high - low).max(DVec2::splat(1.0e-300));
    let extent = all().fold(0.0, |size: f64, p| size.max(p.pos.abs().max_element()));
    let distance = |a: &LoopPoint, b: &LoopPoint| ((a.uv - b.uv) / size).length();
    // Neighbouring curves only meet within a tolerance. Both ends of a seam or
    // pole also have one position, but are far apart in the parameters.
    let same = |a: &LoopPoint, b: &LoopPoint| {
        a.uv == b.uv || distance(a, b) <= 0.01 && a.pos.distance(b.pos) <= extent * 1.0e-6
    };
    let mut loops = Vec::new();
    while !edges.is_empty() {
        let mut points = edges.remove(0);
        loop {
            let end = points[points.len() - 1];
            let gap = distance(&end, &points[0]);
            let next = (0..edges.len())
                .map(|index| (distance(&end, &edges[index][0]), index))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            match next {
                Some((next_gap, index)) if next_gap < gap => {
                    if next_gap > 0.05 {
                        return None;
                    }
                    points.extend(edges.remove(index));
                }
                _ if gap > 0.05 => return None,
                _ => break,
            }
        }
        // Two points in one corner would lead to triangles without a width.
        points.dedup_by(|b, a| same(a, b));
        while points.len() > 1 && same(&points[0], &points[points.len() - 1]) {
            points.pop();
        }
        loops.push(points);
    }
    Some(loops)
}

/// Whether the parameters lead to the positions of the edges. Files can have
/// curves that do not belong together.
fn lies_on_surface(edges: &[Vec<LoopPoint>], eval: trim::Evaluator<'_>) -> bool {
    let all = || edges.iter().flatten();
    let low = all().fold(DVec3::INFINITY, |low, p| low.min(p.pos));
    let high = all().fold(DVec3::NEG_INFINITY, |high, p| high.max(p.pos));
    let limit = low.distance(high) * 0.002;
    all().all(|point| eval(point.uv).is_some_and(|pos| pos.distance(point.pos) <= limit))
}

/// Sorts loops into outlines and holes. Where a hole runs along its outline,
/// both edges are removed, as nothing is left between them.
fn separate_loops(loops: Vec<Vec<LoopPoint>>) -> Vec<(Vec<LoopPoint>, Vec<Vec<LoopPoint>>)> {
    let regions = nest_loops(loops);
    let mut output = Vec::new();
    for (outer, holes) in regions {
        if holes.is_empty() {
            output.push((outer, holes));
            continue;
        }
        let low = outer.iter().fold(DVec2::INFINITY, |low, p| low.min(p.uv));
        let high = outer
            .iter()
            .fold(DVec2::NEG_INFINITY, |high, p| high.max(p.uv));
        let cell = ((high - low) * 1.0e-7).max(DVec2::splat(1.0e-300));
        let key = |point: &LoopPoint| {
            let cell = ((point.uv - low) / cell).round();
            (cell.x as i64, cell.y as i64)
        };
        let mut edges: Vec<(LoopPoint, LoopPoint)> = Vec::new();
        let mut index: HashMap<_, usize> = HashMap::new();
        let mut removed = HashSet::new();
        for points in std::iter::once(&outer).chain(&holes) {
            for (position, a) in points.iter().enumerate() {
                let b = &points[(position + 1) % points.len()];
                if let Some(opposite) = index.remove(&(key(b), key(a))) {
                    removed.insert(opposite);
                } else {
                    index.insert((key(a), key(b)), edges.len());
                    edges.push((*a, *b));
                }
            }
        }
        if removed.is_empty() {
            output.push((outer, holes));
            continue;
        }
        let mut next: HashMap<_, Vec<(LoopPoint, LoopPoint)>> = HashMap::new();
        let kept = |position: &usize| !removed.contains(position);
        for position in (0..edges.len()).filter(kept) {
            let edge = edges[position];
            next.entry(key(&edge.0)).or_default().push(edge);
        }
        let mut rest = Vec::new();
        for position in (0..edges.len()).filter(kept) {
            let mut points = Vec::new();
            let mut corner = key(&edges[position].0);
            while let Some((a, b)) = next.get_mut(&corner).and_then(Vec::pop) {
                points.push(a);
                corner = key(&b);
            }
            if points.len() > 2 {
                rest.push(points);
            }
        }
        output.extend(nest_loops(rest));
    }
    output
}

/// Finds which loops are holes of others from their position, as the direction
/// is not always right.
fn nest_loops(loops: Vec<Vec<LoopPoint>>) -> Vec<(Vec<LoopPoint>, Vec<Vec<LoopPoint>>)> {
    let area = |points: &Vec<LoopPoint>| trim::signed_area(points).abs();
    let mut loops = loops;
    loops.sort_by(|a, b| area(b).total_cmp(&area(a)));
    let inside = |inner: &[LoopPoint], outer: &[LoopPoint]| {
        // Holes can touch the outline, and points on it are on neither side.
        let limit = trim::signed_area(outer).abs() * 1.0e-12;
        let touches = |point: DVec2| {
            (0..outer.len()).any(|index| {
                let (a, b) = (outer[index].uv, outer[(index + 1) % outer.len()].uv);
                let side = b - a;
                let t =
                    ((point - a).dot(side) / side.length_squared().max(1.0e-300)).clamp(0.0, 1.0);
                (a + side * t).distance_squared(point) <= limit
            })
        };
        let free: Vec<DVec2> = inner
            .iter()
            .map(|point| point.uv)
            .filter(|uv| !touches(*uv))
            .collect();
        let count = free.iter().filter(|uv| trim::contains(outer, **uv)).count();
        // A loop that is completely on the outline is a hole that fills it.
        free.is_empty() || count * 2 > free.len()
    };
    let mut regions: Vec<(usize, Vec<Vec<LoopPoint>>)> = Vec::new();
    // The region that a loop belongs to as a hole, or its own.
    let mut depths: Vec<usize> = Vec::new();
    for index in 0..loops.len() {
        let around: Vec<usize> = (0..index)
            .filter(|&other| inside(&loops[index], &loops[other]))
            .collect();
        depths.push(around.len());
        let hole = around.len() % 2 == 1;
        let positive = trim::signed_area(&loops[index]) > 0.0;
        if positive == hole {
            loops[index].reverse();
        }
        if hole {
            let parent = around
                .iter()
                .rev()
                .find(|&&other| depths[other] + 1 == around.len());
            if let Some(region) =
                parent.and_then(|parent| regions.iter_mut().find(|region| region.0 == *parent))
            {
                region.1.push(loops[index].clone());
            }
        } else {
            regions.push((index, Vec::new()));
        }
    }
    regions
        .into_iter()
        .map(|(outer, holes)| (std::mem::take(&mut loops[outer]), holes))
        .collect()
}

/// The border of a complete surface.
fn outline([u0, u1, v0, v1]: [f64; 4], eval: trim::Evaluator<'_>) -> Option<Vec<LoopPoint>> {
    const STEPS: usize = 48;
    let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1), (u0, v0)].map(DVec2::from);
    corners
        .windows(2)
        .flat_map(|side| (0..STEPS).map(|step| side[0].lerp(side[1], step as f64 / STEPS as f64)))
        .map(|uv| {
            let pos = eval(uv).filter(|pos| pos.is_finite())?;
            Some(LoopPoint { uv, pos })
        })
        .collect()
}

type LoopEdges = Vec<(usize, Vec<DVec3>)>;

/// Puts the edges of a wire in order. Files may store them in any order.
fn connect_edges(mut edges: LoopEdges) -> Vec<LoopEdges> {
    let size = edges
        .iter()
        .flat_map(|(_, points)| points)
        .fold(0.0, |size: f64, point| size.max(point.abs().max_element()));
    let tolerance = 1.0e-6 * (1.0 + size);
    let mut loops = Vec::new();
    while !edges.is_empty() {
        let mut current = vec![edges.remove(0)];
        loop {
            let (id, points) = &current[current.len() - 1];
            let Some(end) = points.last() else {
                break;
            };
            let distance = |edge: &(usize, Vec<DVec3>)| {
                edge.1.first().map_or(f64::INFINITY, |p| p.distance(*end))
            };
            let connected = |edge: &(usize, Vec<DVec3>)| distance(edge) <= tolerance;
            // A seam must not lead straight back.
            let next = edges
                .iter()
                .position(|edge| edge.0 != *id && connected(edge))
                .or_else(|| edges.iter().position(connected));
            let closed = current[0]
                .1
                .first()
                .is_some_and(|p| p.distance(*end) <= tolerance);
            let next = match next {
                Some(next) => next,
                None if closed || edges.is_empty() => break,
                // Bridges gaps in inaccurate files.
                None => match (0..edges.len())
                    .min_by(|a, b| distance(&edges[*a]).total_cmp(&distance(&edges[*b])))
                {
                    Some(next) => next,
                    None => break,
                },
            };
            current.push(edges.remove(next));
        }
        loops.push(current);
    }
    loops
}

#[cfg(test)]
mod tests {
    use super::*;

    fn triangles(data: &[u8]) -> Vec<[DVec3; 3]> {
        let mesh = parse_brep(data).unwrap();
        mesh.triangles
            .iter()
            .map(|triangle| triangle.map(|index| mesh.vertices[index as usize].as_dvec3()))
            .collect()
    }

    fn area(triangles: &[[DVec3; 3]]) -> f64 {
        triangles
            .iter()
            .map(|[a, b, c]| (*b - *a).cross(*c - *a).length() / 2.0)
            .sum()
    }

    fn volume(triangles: &[[DVec3; 3]]) -> f64 {
        triangles
            .iter()
            .map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0)
            .sum()
    }

    fn assert_close(value: f64, expected: f64, tolerance: f64) {
        assert!(
            (value - expected).abs() <= expected * tolerance,
            "{value} instead of {expected}"
        );
    }

    /// Expected values are from FreeCAD.
    #[test]
    fn meshes_faces_with_stored_parameters() {
        let all = triangles(include_bytes!("../../tests/fixtures/example_faces.brep"));
        let select = |keep: &dyn Fn(DVec3) -> bool| -> Vec<[DVec3; 3]> {
            all.iter()
                .copied()
                .filter(|t| t.iter().all(|p| keep(*p)))
                .collect()
        };

        // The seam of the sphere is outside the range of its circle.
        let sphere = select(&|p| p.z > 14.0);
        assert_close(area(&sphere), 314.159, 0.01);
        assert_close(volume(&sphere), 523.599, 0.01);

        // Bottom and top of the prism are one edge at two positions.
        let prism = select(&|p| p.x > 30.0);
        assert_close(area(&prism), 639.002, 0.01);
        assert_close(volume(&prism), 1207.543, 0.01);

        // The hole touches the round end of the slot.
        let slot = select(&|p| p.x < 30.0 && p.z < 1.0);
        assert_close(area(&slot), 160.730, 0.01);
        assert!(slot.iter().all(|[a, b, c]| {
            let center = (*a + *b + *c) / 3.0;
            center.distance(DVec3::new(20.0, 0.0, 0.0)) > 4.9
        }));
    }

    /// The rook of `example.scad` as a solid with rounded edges.
    #[test]
    fn meshes_a_closed_solid_with_notches_and_fillets() {
        let all = triangles(include_bytes!("../../tests/fixtures/example.brep"));
        assert_close(area(&all), 2695.054, 0.005);
        assert_close(volume(&all), 6285.569, 0.005);

        let mut edges: HashMap<[[i64; 3]; 2], i32> = HashMap::new();
        for corners in &all {
            // Corners are compared in steps of 0.00001 mm because of rounding.
            let [a, b, c] =
                corners.map(|p| p.to_array().map(|value| (value * 1.0e5).round() as i64));
            for (from, to) in [(a, b), (b, c), (c, a)] {
                *edges.entry([from, to]).or_default() += 1;
                *edges.entry([to, from]).or_default() -= 1;
            }
        }
        assert!(edges.values().all(|count| *count == 0), "open edges");
    }
}
