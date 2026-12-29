//! FreeCAD document (`.FCStd`) loader.
//!
//! A `.FCStd` file is a ZIP archive containing `Document.xml` and OpenCASCADE
//! ASCII BREP shape files referenced from `Part::PropertyPartShape` properties.
//! This module extracts the visible shape objects and tessellates their BREP
//! faces into a triangle mesh.

use crate::mesh::{MeshWelder, RawMesh};
use glam::{DVec2, DVec3, DVec4, Vec3};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::io::{Cursor, Read, Seek};
use zip::ZipArchive;

const ANGULAR_STEP: f64 = 2.0 * PI / 48.0;
const UV_EPS: f64 = 1.0e-8;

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
        u_min: f64,
        u_max: f64,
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
        u_min: f64,
        u_max: f64,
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
                ..
            } => eval_bspline3(*degree, poles, knots, u),
            Self::Trimmed { base, u_min, u_max } => {
                let clamped = u.clamp(*u_min, *u_max);
                base.eval(clamped)
            }
            Self::Offset {
                base,
                distance,
                direction,
            } => Some(base.eval(u)? + *direction * *distance),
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

    fn period(&self) -> Option<f64> {
        match self {
            Self::Circle { .. } | Self::Ellipse { .. } => Some(2.0 * PI),
            Self::BSpline { periodic: true, .. } => Some(2.0 * PI),
            Self::Trimmed { base, .. } | Self::Offset { base, .. } => base.period(),
            _ => None,
        }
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
            Self::Trimmed { base, u_min, u_max } => {
                let clamped = u.clamp(*u_min, *u_max);
                base.eval(clamped)
            }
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
    },
    Trim {
        inner: Box<Surface>,
    },
    Offset {
        inner: Box<Surface>,
        distance: f64,
    },
}

struct Surface {
    kind: SurfaceKind,
    period_u: Option<f64>,
    period_v: Option<f64>,
}

fn eval_bspline_surface(
    degree_u: usize,
    degree_v: usize,
    poles: &[Vec<(DVec3, f64)>],
    knots_u: &[f64],
    knots_v: &[f64],
    u: f64,
    v: f64,
) -> Option<DVec3> {
    if poles.is_empty() || poles[0].is_empty() {
        return None;
    }
    let count_v = poles[0].len();
    let mut along_v: Vec<DVec4> = Vec::with_capacity(count_v);
    for j in 0..count_v {
        let column: Vec<DVec4> = poles
            .iter()
            .map(|row| {
                let (point, weight) = row[j];
                let w = if weight.abs() < 1.0e-15 { 1.0 } else { weight };
                DVec4::new(point.x * w, point.y * w, point.z * w, w)
            })
            .collect();
        along_v.push(deboor(&column, knots_u, degree_u, u)?);
    }
    let value = deboor(&along_v, knots_v, degree_v, v)?;
    let w = if value.w.abs() < 1.0e-15 {
        1.0
    } else {
        value.w
    };
    Some(DVec3::new(value.x / w, value.y / w, value.z / w))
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
                let point = curve.eval(u)? - *p;
                let axis = direction.try_normalize()?;
                let (sin_a, cos_a) = v.sin_cos();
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
            } => eval_bspline_surface(*degree_u, *degree_v, poles, knots_u, knots_v, u, v),
            SurfaceKind::Trim { inner } => inner.eval(u, v),
            SurfaceKind::Offset { inner, distance } => {
                let point = inner.eval(u, v)?;
                let delta_u = 1.0e-5;
                let delta_v = 1.0e-5;
                let du = (inner.eval(u + delta_u, v)? - inner.eval(u - delta_u, v)?)
                    .try_normalize()
                    .unwrap_or(DVec3::X);
                let dv = (inner.eval(u, v + delta_v)? - inner.eval(u, v - delta_v)?)
                    .try_normalize()
                    .unwrap_or(DVec3::Y);
                let normal = du.cross(dv).try_normalize().unwrap_or(DVec3::Z);
                Some(point + normal * *distance)
            }
        }
    }

    fn project(&self, p: DVec3) -> Option<DVec2> {
        match &self.kind {
            SurfaceKind::Plane { p: origin, du, dv } => {
                let q = p - *origin;
                Some(DVec2::new(q.dot(*du), q.dot(*dv)))
            }
            SurfaceKind::Cylinder {
                p: origin,
                dv,
                dx,
                dy,
                ..
            } => {
                let q = p - *origin;
                let v = q.dot(*dv);
                let radial = q - *dv * v;
                let x = radial.dot(*dx);
                let y = radial.dot(*dy);
                let mut u = y.atan2(x);
                if u < 0.0 {
                    u += 2.0 * PI;
                }
                Some(DVec2::new(u, v))
            }
            SurfaceKind::Cone {
                p: origin,
                dz,
                dx,
                dy,
                r,
                angle,
            } => {
                let q = p - *origin;
                let axial = q.dot(*dz);
                let radial = q - *dz * axial;
                let x = radial.dot(*dx);
                let y = radial.dot(*dy);
                let mut u = y.atan2(x);
                if u < 0.0 {
                    u += 2.0 * PI;
                }
                let v = if angle.cos().abs() > 1.0e-9 {
                    axial / angle.cos()
                } else if angle.sin().abs() > 1.0e-9 {
                    (radial.length() - r) / angle.sin()
                } else {
                    0.0
                };
                Some(DVec2::new(u, v))
            }
            SurfaceKind::Sphere {
                p: origin,
                dz,
                dx,
                dy,
                r,
            } => {
                let q = p - *origin;
                let axial = q.dot(*dz).clamp(-*r, *r);
                let v = (axial / *r).asin();
                let radial = q - *dz * axial;
                let x = radial.dot(*dx);
                let y = radial.dot(*dy);
                let mut u = y.atan2(x);
                if u < 0.0 {
                    u += 2.0 * PI;
                }
                Some(DVec2::new(u, v))
            }
            SurfaceKind::Torus {
                p: origin,
                dz,
                dx,
                dy,
                r1,
                ..
            } => {
                let q = p - *origin;
                let axial = q.dot(*dz);
                let planar = q - *dz * axial;
                let x = planar.dot(*dx);
                let y = planar.dot(*dy);
                let mut u = y.atan2(x);
                if u < 0.0 {
                    u += 2.0 * PI;
                }
                let v = axial.atan2(planar.length() - *r1);
                Some(DVec2::new(u, v))
            }
            SurfaceKind::Trim { inner } => inner.project(p),
            _ => None,
        }
    }

    fn refinement_steps(&self, start: DVec2, end: DVec2) -> usize {
        let du = (end.x - start.x).abs();
        let dv = (end.y - start.y).abs();
        let angular = |span: f64| ((span / ANGULAR_STEP).ceil() as usize).max(1);
        match &self.kind {
            SurfaceKind::Plane { .. } => 1,
            SurfaceKind::Cylinder { .. } | SurfaceKind::Cone { .. } => angular(du),
            SurfaceKind::Sphere { .. } => angular(du).max(angular(dv * 2.0)),
            SurfaceKind::Torus { .. } => angular(du).max(angular(dv)),
            SurfaceKind::Extrusion { curve, .. } => {
                if curve.period().is_some() {
                    angular(du)
                } else {
                    1
                }
            }
            SurfaceKind::Revolution { curve, .. } => {
                let u_steps = if curve.period().is_some() {
                    angular(du)
                } else {
                    1
                };
                u_steps.max(angular(dv))
            }
            SurfaceKind::BSpline { .. } => {
                let span = du.max(dv);
                (span * 16.0).ceil().clamp(4.0, 48.0) as usize
            }
            SurfaceKind::Trim { inner } => inner.refinement_steps(start, end),
            SurfaceKind::Offset { inner, .. } => inner.refinement_steps(start, end),
        }
    }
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
            Ok(Curve3d::BSpline {
                degree,
                poles,
                knots,
                periodic,
            })
        }
        8 => {
            let u_min = tokens.next_f64()?;
            let u_max = tokens.next_f64()?;
            let base = parse_curve3d_depth(tokens, depth + 1)?;
            Ok(Curve3d::Trimmed {
                base: Box::new(base),
                u_min,
                u_max,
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
            let u_min = tokens.next_f64()?;
            let u_max = tokens.next_f64()?;
            let base = parse_curve2d_depth(tokens, depth + 1)?;
            Ok(Curve2d::Trimmed {
                base: Box::new(base),
                u_min,
                u_max,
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
                period_u: None,
                period_v: None,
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
                period_u: Some(2.0 * PI),
                period_v: None,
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
                period_u: Some(2.0 * PI),
                period_v: None,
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
                period_u: Some(2.0 * PI),
                period_v: None,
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
                period_u: Some(2.0 * PI),
                period_v: Some(2.0 * PI),
            })
        }
        6 => {
            let direction = tokens.next_vec3()?;
            let curve = parse_curve3d_depth(tokens, depth + 1)?;
            let period_u = curve.period();
            Ok(Surface {
                kind: SurfaceKind::Extrusion {
                    direction,
                    curve: Box::new(curve),
                },
                period_u,
                period_v: None,
            })
        }
        7 => {
            let p = tokens.next_vec3()?;
            let direction = tokens.next_vec3()?;
            let curve = parse_curve3d_depth(tokens, depth + 1)?;
            let period_u = curve.period();
            Ok(Surface {
                kind: SurfaceKind::Revolution {
                    p,
                    direction,
                    curve: Box::new(curve),
                },
                period_u,
                period_v: Some(2.0 * PI),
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
                },
                period_u: None,
                period_v: None,
            })
        }
        9 => {
            let rational_u = tokens.next_i32()? != 0;
            let rational_v = tokens.next_i32()? != 0;
            let _zero_u = tokens.next_i32()?;
            let _zero_v = tokens.next_i32()?;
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
            let knots_u = read_knots(tokens, knot_count_u)?;
            let knots_v = read_knots(tokens, knot_count_v)?;
            Ok(Surface {
                kind: SurfaceKind::BSpline {
                    degree_u,
                    degree_v,
                    poles,
                    knots_u,
                    knots_v,
                },
                period_u: None,
                period_v: None,
            })
        }
        10 => {
            for _ in 0..4 {
                tokens.next_f64()?;
            }
            let inner = parse_surface(tokens, depth + 1)?;
            let period_u = inner.period_u;
            let period_v = inner.period_v;
            Ok(Surface {
                kind: SurfaceKind::Trim {
                    inner: Box::new(inner),
                },
                period_u,
                period_v,
            })
        }
        11 => {
            let distance = tokens.next_f64()?;
            let inner = parse_surface(tokens, depth + 1)?;
            let period_u = inner.period_u;
            let period_v = inner.period_v;
            Ok(Surface {
                kind: SurfaceKind::Offset {
                    inner: Box::new(inner),
                    distance,
                },
                period_u,
                period_v,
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
        pc1: usize,
        pc2: Option<usize>,
        surface: usize,
        first: f64,
        last: f64,
    },
}

#[derive(Clone)]
struct Edge {
    reps: Vec<EdgeRep>,
}

impl Edge {
    fn pcurves_for_surface(&self, surface: usize) -> Vec<(usize, f64, f64)> {
        let mut result = Vec::new();
        for rep in &self.reps {
            if let EdgeRep::PCurve {
                pc1,
                pc2,
                surface: rep_surface,
                first,
                last,
                ..
            } = rep
            {
                if *rep_surface == surface {
                    result.push((*pc1, *first, *last));
                    if let Some(pc2) = pc2 {
                        result.push((*pc2, *first, *last));
                    }
                }
            }
        }
        result
    }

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
    Vertex,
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
        let text = std::str::from_utf8(data)
            .map_err(|_| "The BREP shape is not valid UTF-8 text.".to_owned())?;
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
                    let _point = reader.next_nonempty()?;
                    loop {
                        let line = reader.next_line()?;
                        if line.trim() == "0 0" {
                            break;
                        }
                    }
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Vertex, refs)
                }
                "Ed" => {
                    let _header = reader.next_nonempty()?;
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
                                let _location = leading_usize(tokens[3])?;
                                reps.push(EdgeRep::PCurve {
                                    pc1: leading_usize(tokens[1])?,
                                    pc2: None,
                                    surface: leading_usize(tokens[2])?,
                                    first: parse_real(tokens[4])?,
                                    last: parse_real(tokens[5])?,
                                });
                                if format_version >= 2 {
                                    let _uv_points = reader.next_nonempty()?;
                                }
                            }
                            Some(3) if tokens.len() >= 7 => {
                                let _location = leading_usize(tokens[4])?;
                                reps.push(EdgeRep::PCurve {
                                    pc1: leading_usize(tokens[1])?,
                                    pc2: Some(leading_usize(tokens[2])?),
                                    surface: leading_usize(tokens[3])?,
                                    first: parse_real(tokens[5])?,
                                    last: parse_real(tokens[6])?,
                                });
                                if format_version >= 2 {
                                    let _uv_points = reader.next_nonempty()?;
                                }
                            }
                            Some(4) | Some(5) | Some(6) | Some(7) => {}
                            _ => {}
                        }
                    }
                    let _flags = reader.next_nonempty()?;
                    let refs = parse_shape_refs(&mut reader)?;
                    (ShapeKind::Edge(Edge { reps }), refs)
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
        let root_orientation = root_oriented.starts_with('+');
        let root_shape = root_oriented
            .trim_start_matches(['+', '-'])
            .parse::<usize>()
            .map_err(|_| format!("Invalid BREP root shape reference '{root_oriented}'."))?;
        let root_location = root_tokens[1]
            .parse::<usize>()
            .map_err(|_| format!("Invalid BREP root location '{}'.", root_tokens[1]))?;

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

struct FaceInstance {
    surface: usize,
    surface_location: Transform,
    world: Transform,
    orientation: bool,
    wires: Vec<WireInstance>,
}

struct WireInstance {
    orientation: bool,
    edges: Vec<EdgeInstance>,
}

struct EdgeInstance {
    shape: usize,
    orientation: bool,
    world: Transform,
}

impl Brep {
    fn collect_faces(&self) -> Result<Vec<FaceInstance>, String> {
        let mut faces = Vec::new();
        let root_location = self.location(self.root_location)?;
        self.collect_shapes(
            self.root_shape,
            root_location,
            self.root_orientation,
            &mut faces,
            0,
        )?;
        Ok(faces)
    }

    fn collect_shapes(
        &self,
        shape_id: usize,
        world: Transform,
        orientation: bool,
        faces: &mut Vec<FaceInstance>,
        depth: usize,
    ) -> Result<(), String> {
        if depth > 256 {
            return Err("BREP topology nesting is too deep.".to_owned());
        }
        let shape = self
            .shapes
            .get(shape_id)
            .ok_or_else(|| format!("BREP shape index {shape_id} is out of range."))?;
        match &shape.kind {
            ShapeKind::Face(face) => {
                let mut wires = Vec::new();
                for wire_ref in &shape.refs {
                    let wire_shape = self.shapes.get(wire_ref.shape).ok_or_else(|| {
                        format!("BREP wire index {} is out of range.", wire_ref.shape)
                    })?;
                    let wire_world = self.location(wire_ref.location)?;
                    let mut edges = Vec::new();
                    for edge_ref in &wire_shape.refs {
                        let edge_world = wire_world.mul(self.location(edge_ref.location)?);
                        edges.push(EdgeInstance {
                            shape: edge_ref.shape,
                            orientation: edge_ref.orientation,
                            world: edge_world,
                        });
                    }
                    wires.push(WireInstance {
                        orientation: wire_ref.orientation,
                        edges,
                    });
                }
                faces.push(FaceInstance {
                    surface: face.surface,
                    surface_location: self.location(face.location)?,
                    world,
                    orientation,
                    wires,
                });
                Ok(())
            }
            ShapeKind::Vertex | ShapeKind::Edge(_) | ShapeKind::Wire => Ok(()),
            _ => {
                for child in &shape.refs {
                    let child_world = world.mul(self.location(child.location)?);
                    let child_orientation = orientation == child.orientation;
                    self.collect_shapes(
                        child.shape,
                        child_world,
                        child_orientation,
                        faces,
                        depth + 1,
                    )?;
                }
                Ok(())
            }
        }
    }

    fn tessellate_into(&self, welder: &mut MeshWelder) -> Result<(), String> {
        let faces = self.collect_faces()?;
        if faces.is_empty() {
            return Err("The BREP shape does not contain any faces.".to_owned());
        }
        let base_placement = self.object_placement;
        for face in faces {
            let world = base_placement.mul(face.world);
            self.tessellate_face(&face, world, welder)?;
        }
        Ok(())
    }

    fn tessellate_face(
        &self,
        face: &FaceInstance,
        world: Transform,
        welder: &mut MeshWelder,
    ) -> Result<(), String> {
        if face.surface == 0 || face.surface > self.surfaces.len() {
            return Err(format!(
                "BREP face references surface {} out of range.",
                face.surface
            ));
        }
        let surface = &self.surfaces[face.surface - 1];
        let surface_transform = world.mul(face.surface_location);

        let mut loops = Vec::new();
        for wire in &face.wires {
            if wire.edges.is_empty() {
                continue;
            }
            let edge_candidates: Vec<Vec<Vec<DVec2>>> = wire
                .edges
                .iter()
                .map(|edge| self.sample_edge(edge, face, wire, surface, world, surface_transform))
                .collect::<Result<Vec<_>, String>>()?;
            if edge_candidates
                .iter()
                .any(|candidates| candidates.is_empty())
            {
                return Err("A BREP face edge has no usable geometric representation.".to_owned());
            }
            let loop_points = build_wire_loop(&edge_candidates, surface);
            let cleaned = clean_loop(loop_points);
            if cleaned.len() >= 3 {
                loops.push(cleaned);
            }
        }
        if loops.is_empty() {
            return Ok(());
        }

        let components = group_loops(loops);
        for (outer, holes) in components {
            let polygon = if holes.is_empty() {
                outer
            } else {
                bridge_holes(outer, holes)
            };
            let triangle_indices = ear_clip(&polygon);
            if triangle_indices.is_empty() {
                continue;
            }
            let mut world_points = Vec::with_capacity(polygon.len());
            let mut valid = true;
            for uv in &polygon {
                let Some(local) = surface.eval(uv.x, uv.y) else {
                    valid = false;
                    break;
                };
                let point = surface_transform.apply(local);
                if !point.is_finite() {
                    valid = false;
                    break;
                }
                world_points.push(point);
            }
            if !valid {
                return Err(format!(
                    "Failed to evaluate a surface point for BREP face surface {}.",
                    face.surface
                ));
            }
            for mut triangle in triangle_indices {
                if !face.orientation {
                    triangle.swap(1, 2);
                }
                let a = world_points[triangle[0]];
                let b = world_points[triangle[1]];
                let c = world_points[triangle[2]];
                let normal = (b - a).cross(c - a);
                if normal.length_squared() <= 1.0e-20 {
                    continue;
                }
                welder.add_triangle([
                    Vec3::new(a.x as f32, a.y as f32, a.z as f32),
                    Vec3::new(b.x as f32, b.y as f32, b.z as f32),
                    Vec3::new(c.x as f32, c.y as f32, c.z as f32),
                ])?;
            }
        }
        Ok(())
    }

    fn sample_edge(
        &self,
        edge_instance: &EdgeInstance,
        face: &FaceInstance,
        wire: &WireInstance,
        surface: &Surface,
        face_world: Transform,
        surface_transform: Transform,
    ) -> Result<Vec<Vec<DVec2>>, String> {
        let edge = match self.shapes.get(edge_instance.shape) {
            Some(shape) => match &shape.kind {
                ShapeKind::Edge(edge) => edge,
                _ => return Err("BREP wire references a non-edge shape.".to_owned()),
            },
            None => {
                return Err(format!(
                    "BREP edge index {} is out of range.",
                    edge_instance.shape
                ))
            }
        };
        let reverse = edge_instance.orientation == wire.orientation;
        let pcurves = edge.pcurves_for_surface(face.surface);
        let mut candidates = Vec::new();
        for (pc_index, first, last) in pcurves {
            let Some(curve) = self.curve2ds.get(pc_index.wrapping_sub(1)) else {
                continue;
            };
            let (start, end) = if reverse {
                (last, first)
            } else {
                (first, last)
            };
            let Some(uv_start) = curve.eval(start) else {
                continue;
            };
            let Some(uv_end) = curve.eval(end) else {
                continue;
            };
            let curve_steps = curve.sample_steps(first, last);
            let surface_steps = surface.refinement_steps(uv_start, uv_end);
            let steps = curve_steps.max(surface_steps).max(1);
            let mut points = Vec::with_capacity(steps + 1);
            let mut ok = true;
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let parameter = start + (end - start) * t;
                match curve.eval(parameter) {
                    Some(uv) if uv.is_finite() => points.push(uv),
                    _ => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok && points.len() >= 2 {
                candidates.push(points);
            }
        }
        if !candidates.is_empty() {
            return Ok(candidates);
        }

        if let Some((curve_index, curve_location, first, last)) = edge.curve3d() {
            let Some(curve) = self.curves.get(curve_index.wrapping_sub(1)) else {
                return Err(format!(
                    "BREP edge references 3D curve {curve_index} out of range."
                ));
            };
            let curve_world = face_world
                .mul(edge_instance.world)
                .mul(self.location(curve_location)?);
            let inverse_surface = surface_transform
                .inverse()
                .ok_or_else(|| "A BREP surface transform is singular.".to_owned())?;
            let (start, end) = if reverse {
                (last, first)
            } else {
                (first, last)
            };
            let steps = curve.sample_steps(first, last).max(1);
            let mut points = Vec::with_capacity(steps + 1);
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let parameter = start + (end - start) * t;
                let Some(local_point) = curve.eval(parameter) else {
                    continue;
                };
                let world_point = curve_world.apply(local_point);
                let surface_local = inverse_surface.apply(world_point);
                if let Some(uv) = surface.project(surface_local) {
                    if uv.is_finite() {
                        points.push(uv);
                    }
                }
            }
            if points.len() >= 2 {
                candidates.push(points);
            }
        }
        Ok(candidates)
    }
}

fn shift_to_match(points: &mut [DVec2], reference: DVec2, surface: &Surface) {
    if let Some(period) = surface.period_u {
        let shift = ((reference.x - points[0].x) / period).round() * period;
        if shift != 0.0 {
            for point in points.iter_mut() {
                point.x += shift;
            }
        }
    }
    if let Some(period) = surface.period_v {
        let shift = ((reference.y - points[0].y) / period).round() * period;
        if shift != 0.0 {
            for point in points.iter_mut() {
                point.y += shift;
            }
        }
    }
}

fn periodic_distance(a: DVec2, b: DVec2, surface: &Surface) -> f64 {
    let mut delta = a - b;
    if let Some(period) = surface.period_u {
        delta.x -= (delta.x / period).round() * period;
    }
    if let Some(period) = surface.period_v {
        delta.y -= (delta.y / period).round() * period;
    }
    delta.length()
}

fn build_wire_loop(edge_candidates: &[Vec<Vec<DVec2>>], surface: &Surface) -> Vec<DVec2> {
    if edge_candidates.is_empty() || edge_candidates[0].is_empty() {
        return Vec::new();
    }
    let mut best_loop: Vec<DVec2> = Vec::new();
    let mut best_gap = f64::INFINITY;
    for first_candidate in 0..edge_candidates[0].len() {
        let mut points = edge_candidates[0][first_candidate].clone();
        let start = points[0];
        let mut previous = *points.last().unwrap_or(&start);
        let mut total_gap = 0.0;
        for candidates in &edge_candidates[1..] {
            let mut best: Option<Vec<DVec2>> = None;
            let mut best_distance = f64::INFINITY;
            for candidate in candidates {
                let mut shifted = candidate.clone();
                shift_to_match(&mut shifted, previous, surface);
                let distance = (shifted[0] - previous).length();
                if distance < best_distance {
                    best_distance = distance;
                    best = Some(shifted);
                }
            }
            let Some(mut chosen) = best else {
                continue;
            };
            total_gap += best_distance;
            if (chosen[0] - previous).length() > UV_EPS {
                points.push(chosen[0]);
            }
            points.extend(chosen.drain(1..));
            previous = *points.last().unwrap_or(&previous);
        }
        let closing_gap = periodic_distance(start, previous, surface);
        total_gap += closing_gap;
        if closing_gap <= UV_EPS {
            points.pop();
        }
        if total_gap < best_gap {
            best_gap = total_gap;
            best_loop = points;
        }
    }
    best_loop
}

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
