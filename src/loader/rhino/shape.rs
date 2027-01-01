//! Objects that consist of surfaces or meshes: solids, extrusions, and meshes.

use super::archive::{id, Id, Object, Reader};
use super::geometry::{remap, Curve, Surface};
use super::subd;
use crate::loader::brep::{map_parallel, Triangle};
use crate::loader::patch;
use crate::loader::trim::LoopPoint;
use glam::{DMat3, DVec2, DVec3};

const BREP: Id = id(0x60B5_DBC5, 0xE660, 0x11D3, 0xBFE4_0010_8301_22F0);
/// Ids of the same class in files of Rhino 2
const OLD_BREPS: [Id; 3] = [
    id(0x0705_FDEF, 0x3E2A, 0x11D4, 0x800E_0010_8301_22F0),
    id(0x2D4C_FEDB, 0x3E2A, 0x11D4, 0x800E_0010_8301_22F0),
    id(0xF06F_C243, 0xA32A, 0x4608, 0x9DD8_A7D2_C4CE_2A36),
];
const MESH: Id = id(0x4ED7_D4E4, 0xE947, 0x11D3, 0xBFE5_0010_8301_22F0);
const EXTRUSION: Id = id(0x36F5_3175, 0x72B8, 0x4D47, 0xBF1F_B4E6_FC24_F4B9);
const SUBD: Id = id(0xF09B_A4D9, 0x455B, 0x42C3, 0xBA3B_E6CC_ACEF_853B);

/// Largest distance between an edge and its chords, relative to the solid.
const EDGE_DEVIATION: f64 = 2.5e-4;
/// How far edges can be from their faces, relative to the solid.
const EDGE_TOLERANCE: f64 = 1.0e-3;

/// What is shown of an object.
#[derive(Default)]
pub struct Shape {
    pub triangles: Vec<Triangle>,
    pub lines: Vec<[DVec3; 2]>,
    /// Whether some faces could not be meshed.
    pub incomplete: bool,
}

impl Shape {
    /// `None` for objects without a shape, such as lights, points, and texts.
    pub fn parse(object: Object<'_>) -> Result<Option<Self>, String> {
        let mut reader = object.data.clone();
        let triangles = match object.class {
            class if class == BREP || OLD_BREPS.contains(&class) => {
                return Brep::parse(&mut reader).map(|brep| Some(brep.shape()));
            }
            MESH => parse_mesh(&mut reader)?,
            EXTRUSION => parse_extrusion(&mut reader)?,
            SUBD => subd::parse(&mut reader)?,
            class => {
                let data = object.data;
                let curve = Curve::parse(Object {
                    class,
                    data: data.clone(),
                })?;
                if let Some(curve) = curve {
                    return Ok(Some(Self {
                        lines: curve
                            .points()
                            .windows(2)
                            .map(|pair| [pair[0], pair[1]])
                            .collect(),
                        ..Self::default()
                    }));
                }
                let Some(surface) = Surface::parse(Object { class, data })? else {
                    return Ok(None);
                };
                let eval = |uv| surface.eval(uv);
                patch::mesh(vec![surface.outline()], &eval, surface.is_flat())
            }
        };
        Ok(Some(Self {
            triangles,
            ..Self::default()
        }))
    }
}

/// A part of a curve that an edge uses, possibly in the other direction.
struct Section {
    curve: usize,
    range: [f64; 2],
    reversed: bool,
}

impl Section {
    /// Converts a position between 0 and 1 to a parameter of the curve.
    fn parameter(&self, position: f64) -> f64 {
        let position = if self.reversed {
            1.0 - position
        } else {
            position
        };
        remap(position, [0.0, 1.0], self.range)
    }
}

struct Edge {
    section: Section,
    vertices: [Option<usize>; 2],
}

/// An edge in the parameters of a face.
struct Trim {
    section: Section,
    /// `None` where the surface is a single point, as at a pole.
    edge: Option<usize>,
    vertices: [Option<usize>; 2],
    reversed: bool,
}

struct Face {
    loops: Vec<Vec<usize>>,
    surface: usize,
    reversed: bool,
}

#[derive(Default)]
struct Brep {
    trim_curves: Vec<Option<Curve>>,
    edge_curves: Vec<Option<Curve>>,
    surfaces: Vec<Option<Surface>>,
    vertices: Vec<DVec3>,
    edges: Vec<Edge>,
    trims: Vec<Trim>,
    faces: Vec<Face>,
    /// Stored meshes for the display of the faces, or empty.
    meshes: Vec<Vec<Triangle>>,
}

/// Reads a list in a chunk of its own.
fn parse_list<T>(
    reader: &mut Reader<'_>,
    size: usize,
    read: impl Fn(&mut Reader<'_>) -> Result<T, String>,
) -> Result<Vec<T>, String> {
    let mut list = reader.anonymous()?;
    if list.short_version()?.0 != 1 {
        return Err("The 3DM file contains a solid of an unknown version.".to_owned());
    }
    list.list(size, read)
}

/// Reads an object in front of which a number tells if it exists.
fn parse_optional<T>(
    reader: &mut Reader<'_>,
    parse: impl Fn(Object<'_>) -> Result<Option<T>, String>,
) -> Result<Option<T>, String> {
    if reader.u32()? != 1 {
        return Ok(None);
    }
    Ok(reader.object()?.map(parse).transpose()?.flatten())
}

impl Brep {
    fn parse(reader: &mut Reader<'_>) -> Result<Self, String> {
        let (major, minor) = reader.short_version()?;
        match major {
            2 => return Self::parse_old(reader),
            3 => {}
            _ => return Err("The 3DM file contains a solid of an unknown version.".to_owned()),
        }
        let trim_curves = parse_list(reader, 4, |r| parse_optional(r, Curve::parse))?;
        let edge_curves = parse_list(reader, 4, |r| parse_optional(r, Curve::parse))?;
        let surfaces = parse_list(reader, 4, |r| parse_optional(r, Surface::parse))?;
        let vertices = parse_list(reader, 40, |r| {
            r.skip(4)?;
            let point = r.vector()?;
            r.list(4, Reader::i32)?;
            r.skip(8)?;
            Ok(point)
        })?;
        let has_domains = reader.version >= 3 && reader.library >= 200_206_180;
        let edges = parse_list(reader, 48, |r| {
            r.skip(4)?;
            let curve = r.index()?.unwrap_or(usize::MAX);
            let reversed = r.u32()? != 0;
            let range = r.interval()?;
            let vertices = [r.index()?, r.index()?];
            r.list(4, Reader::i32)?;
            r.skip(if has_domains { 3 * 8 } else { 8 })?;
            Ok(Edge {
                section: Section {
                    curve,
                    range,
                    reversed,
                },
                vertices,
            })
        })?;
        let trims = parse_list(reader, 132, |r| {
            r.skip(4)?;
            let curve = r.index()?.unwrap_or(usize::MAX);
            let range = r.interval()?;
            let edge = r.index()?;
            let vertices = [r.index()?, r.index()?];
            let reversed = r.u32()? != 0;
            // Type, direction on the surface, loop, and tolerances
            r.skip(3 * 4 + 2 * 8)?;
            let mut rest = r.clone();
            // Domain and flags, or the end points in old files
            r.skip(6 * 8 + 2 * 8)?;
            rest.skip(2 * 8)?;
            let curve_reversed = has_domains && rest.u8()? == 1;
            Ok(Trim {
                section: Section {
                    curve,
                    range,
                    reversed: curve_reversed,
                },
                edge,
                vertices,
                reversed,
            })
        })?;
        let loops = parse_list(reader, 16, |r| {
            r.skip(4)?;
            let trims = r.list(4, |r| Ok(r.u32()? as usize))?;
            let kind = r.u32()?;
            r.skip(4)?;
            // Other kinds do not enclose an area.
            Ok(if kind <= 2 { trims } else { Vec::new() })
        })?;
        let faces = parse_list(reader, 20, |r| {
            r.skip(4)?;
            let indices = r.list(4, |r| Ok(r.u32()? as usize))?;
            let surface = r.index()?.unwrap_or(usize::MAX);
            let reversed = r.u32()? != 0;
            r.skip(4)?;
            Ok(Face {
                loops: indices
                    .into_iter()
                    .filter_map(|index| loops.get(index).cloned())
                    .filter(|trims| !trims.is_empty())
                    .collect(),
                surface,
                reversed,
            })
        })?;
        let mut brep = Self {
            trim_curves,
            edge_curves,
            surfaces,
            vertices,
            edges,
            trims,
            faces,
            ..Self::default()
        };
        // Meshes only replace faces that fail, so errors do not matter here.
        if minor >= 1 {
            let _ = brep.parse_meshes(reader);
        }
        Ok(brep)
    }

    fn parse_meshes(&mut self, reader: &mut Reader<'_>) -> Result<(), String> {
        // Bounds
        reader.skip(6 * 8)?;
        let mut meshes = reader.anonymous()?;
        for _ in &self.faces {
            let mut mesh = Vec::new();
            if meshes.bool()? {
                if let Some(mut object) = meshes.object()? {
                    if object.class == MESH {
                        mesh = parse_mesh(&mut object.data)?;
                    }
                }
            }
            self.meshes.push(mesh);
        }
        Ok(())
    }

    /// The form that Rhino 2 used.
    fn parse_old(reader: &mut Reader<'_>) -> Result<Self, String> {
        let mut count = || Ok::<_, String>(reader.u32()? as usize);
        let (face_count, edge_count) = (count()?, count()?);
        let (_loop_count, trim_count) = (count()?, count()?);
        reader.skip(4 + 6 * 8)?;
        let curves = |reader: &mut Reader<'_>, count: usize| {
            (0..count)
                .map(|_| Curve::parse_poly(reader).map(Some))
                .collect::<Result<Vec<_>, _>>()
        };
        let mut brep = Self {
            trim_curves: curves(reader, trim_count)?,
            edge_curves: curves(reader, edge_count)?,
            ..Self::default()
        };
        for curve in brep.edge_curves.iter().flatten() {
            brep.edges.push(Edge {
                section: Section {
                    curve: brep.edges.len(),
                    range: curve.range(),
                    reversed: false,
                },
                vertices: [None; 2],
            });
        }
        for _ in 0..face_count {
            brep.surfaces.push(Some(Surface::parse_nurbs(reader)?));
        }
        for surface in 0..face_count {
            reader.skip(2 * 4)?;
            let reversed = reader.u32()? != 0;
            reader.skip(4 + 6 * 8)?;
            let mut loops = Vec::new();
            for _ in 0..reader.count(1)? {
                reader.skip(4)?;
                let kind = reader.i32()?;
                reader.skip(4 * 8)?;
                let mut trims = Vec::new();
                for _ in 0..reader.count(1)? {
                    reader.skip(2 * 4 + 1)?;
                    let edge = reader.index()?.filter(|edge| *edge < edge_count);
                    let reversed = reader.u32()? != 0;
                    reader.skip(2 * 4 + 2 * 8)?;
                    let curve = brep.trims.len();
                    let range = match brep.trim_curves.get(curve) {
                        Some(Some(curve)) => curve.range(),
                        _ => return Err("The 3DM file contains an invalid solid.".to_owned()),
                    };
                    trims.push(curve);
                    brep.trims.push(Trim {
                        section: Section {
                            curve,
                            range,
                            reversed: false,
                        },
                        edge,
                        vertices: [None; 2],
                        reversed,
                    });
                }
                if kind >= 0 {
                    loops.push(trims);
                }
            }
            brep.faces.push(Face {
                loops,
                surface,
                reversed,
            });
        }
        Ok(brep)
    }

    fn shape(&self) -> Shape {
        // Both faces at an edge need the same points.
        let size = self.size();
        // Wide chords would cut through narrow faces along a slight curve.
        let limit = size * EDGE_DEVIATION;
        let edges = map_parallel(&self.edges, |edge| self.edge_points(edge, limit));
        let tolerance = size * EDGE_TOLERANCE;
        let faces: Vec<usize> = (0..self.faces.len()).collect();
        let meshes = map_parallel(&faces, |&index| {
            let face = &self.faces[index];
            if let Some(mut triangles) = self.mesh_face(face, &edges, tolerance) {
                if face.reversed {
                    triangles.iter_mut().for_each(|t| t.swap(1, 2));
                }
                return Some(triangles);
            }
            // Stored meshes already have the direction of their face.
            let stored = self.meshes.get(index)?;
            (!stored.is_empty()).then(|| stored.clone())
        });
        let incomplete = meshes.iter().any(Option::is_none);
        let mut triangles: Vec<Triangle> = meshes.into_iter().flatten().flatten().collect();
        // Solids can be stored inside out.
        if !incomplete && self.is_closed() && volume(&triangles) < 0.0 {
            triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        Shape {
            triangles,
            incomplete,
            lines: Vec::new(),
        }
    }

    /// Whether every edge has a face on both sides.
    fn is_closed(&self) -> bool {
        let mut sides = vec![0; self.edges.len()];
        for trim in self
            .faces
            .iter()
            .flat_map(|face| face.loops.iter().flatten())
        {
            if let Some(edge) = self.trims.get(*trim).and_then(|trim| trim.edge) {
                if let Some(sides) = sides.get_mut(edge) {
                    *sides += 1;
                }
            }
        }
        sides.iter().all(|sides| matches!(sides, 0 | 2))
    }

    /// The size of the box around all edges.
    fn size(&self) -> f64 {
        let ends = self.edges.iter().flat_map(|edge| {
            let curve = self.edge_curves.get(edge.section.curve);
            let curve = curve.and_then(Option::as_ref);
            (0..5)
                .filter_map(move |step| curve?.eval(edge.section.parameter(f64::from(step) / 4.0)))
        });
        let (low, high) = ends
            .filter(|point| point.is_finite())
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(low, high), p| {
                (low.min(p), high.max(p))
            });
        if low.is_finite() {
            low.distance(high)
        } else {
            0.0
        }
    }

    /// The points along an edge with their position from 0 to 1.
    fn edge_points(&self, edge: &Edge, tolerance: f64) -> Vec<(f64, DVec3)> {
        let Some(Some(curve)) = self.edge_curves.get(edge.section.curve) else {
            return Vec::new();
        };
        let [low, high] = edge.section.range;
        if low >= high {
            return Vec::new();
        }
        let mut points = curve.flatten([low, high], tolerance);
        for (position, _) in &mut points {
            *position = remap(*position, [low, high], [0.0, 1.0]);
            if edge.section.reversed {
                *position = 1.0 - *position;
            }
        }
        if edge.section.reversed {
            points.reverse();
        }
        // Edges that meet in a vertex only do so within a tolerance.
        let length: f64 = points.windows(2).map(|p| p[0].1.distance(p[1].1)).sum();
        let ends = [0, points.len().saturating_sub(1)];
        for (vertex, end) in edge.vertices.iter().zip(ends) {
            let vertex = vertex.and_then(|vertex| self.vertices.get(vertex));
            if let (Some(vertex), Some((_, point))) = (vertex, points.get_mut(end)) {
                if vertex.distance(*point) <= length * 0.01 {
                    *point = *vertex;
                }
            }
        }
        points
    }

    /// Triangles along the direction of the surface.
    fn mesh_face(
        &self,
        face: &Face,
        edges: &[Vec<(f64, DVec3)>],
        tolerance: f64,
    ) -> Option<Vec<Triangle>> {
        let surface = self.surfaces.get(face.surface)?.as_ref()?;
        let eval = |uv: DVec2| surface.eval(uv).filter(|point| point.is_finite());
        // Without the points of the edges, there can be thin gaps to the
        // neighbours, but it also works for edges away from their surface.
        [Some(edges), None].into_iter().find_map(|edges| {
            let mut loops = Vec::new();
            for trims in &face.loops {
                let trims = trims
                    .iter()
                    .map(|&trim| self.trim_points(self.trims.get(trim)?, surface, edges))
                    .collect::<Option<Vec<_>>>()?;
                loops.extend(patch::connect(trims, tolerance, &eval)?);
            }
            if loops.is_empty() {
                return None;
            }
            let triangles = patch::mesh(loops, &eval, surface.is_flat());
            (!triangles.is_empty()).then_some(triangles)
        })
    }

    fn trim_points(
        &self,
        trim: &Trim,
        surface: &Surface,
        edges: Option<&[Vec<(f64, DVec3)>]>,
    ) -> Option<Vec<LoopPoint>> {
        let curve = self.trim_curves.get(trim.section.curve)?.as_ref()?;
        let at = |position: f64| {
            let uv = curve.eval(trim.section.parameter(position))?.truncate();
            let pos = surface.eval(uv).filter(|point| point.is_finite())?;
            Some(LoopPoint { uv, pos })
        };
        let sampled = |steps: usize| {
            let [low, high] = trim.section.range;
            let mut positions: Vec<f64> = curve
                .breaks()
                .into_iter()
                .filter(|t| *t > low && *t < high)
                .map(|t| {
                    let position = remap(t, [low, high], [0.0, 1.0]);
                    if trim.section.reversed {
                        1.0 - position
                    } else {
                        position
                    }
                })
                .chain((0..=steps).map(|step| step as f64 / steps as f64))
                .collect();
            positions.sort_by(f64::total_cmp);
            positions.dedup();
            positions
        };
        let Some(edge) = trim.edge else {
            // All points of a pole have the same position.
            let pole = trim.vertices[0]
                .filter(|vertex| Some(*vertex) == trim.vertices[1])
                .and_then(|vertex| self.vertices.get(vertex).copied());
            return sampled(24)
                .into_iter()
                .map(|position| {
                    let point = at(position)?;
                    Some(LoopPoint {
                        pos: pole.unwrap_or(point.pos),
                        ..point
                    })
                })
                .collect();
        };
        let Some(edges) = edges else {
            let positions = patch::flatten(sampled(4), f64::INFINITY, |position| {
                Some(at(position)?.pos)
            });
            return positions.into_iter().map(|(t, _)| at(t)).collect();
        };
        let mut points = edges.get(edge).filter(|points| points.len() > 1)?.clone();
        if trim.reversed {
            points.reverse();
            points.iter_mut().for_each(|point| point.0 = 1.0 - point.0);
        }
        let size = points
            .iter()
            .map(|(_, point)| point.distance(points[0].1))
            .fold(0.0, f64::max);
        let output: Vec<LoopPoint> = points
            .iter()
            .map(|&(position, pos)| {
                let uv = at(position)?.uv;
                Some(LoopPoint { uv, pos })
            })
            .collect::<Option<_>>()?;
        let offset = |point: &LoopPoint| {
            surface
                .eval(point.uv)
                .map_or(f64::INFINITY, |pos| pos.distance(point.pos))
        };
        if output.iter().all(|point| offset(point) <= size * 1.0e-4) {
            return Some(output);
        }
        // The positions along both curves can differ.
        let samples: Vec<(f64, LoopPoint)> = sampled(points.len() * 4)
            .into_iter()
            .map(|position| Some((position, at(position)?)))
            .collect::<Option<_>>()?;
        let last = points.len() - 1;
        let mut start = 0;
        let mut output = Vec::with_capacity(points.len());
        for (index, &(_, pos)) in points.iter().enumerate() {
            let uv = match index {
                0 => samples[0].1.uv,
                _ if index == last => samples[samples.len() - 1].1.uv,
                _ => {
                    // The first place where the curve comes close, so that it
                    // does not jump ahead where the curve returns.
                    let distance = |i: usize| samples[i].1.pos.distance(pos);
                    let nearest = (start..samples.len())
                        .min_by(|a, b| distance(*a).total_cmp(&distance(*b)))?;
                    start = nearest;
                    let low = samples[nearest.saturating_sub(1)].0;
                    let high = samples[(nearest + 1).min(samples.len() - 1)].0;
                    at(closest(low, high, |t| {
                        at(t).map_or(f64::INFINITY, |point| point.pos.distance(pos))
                    }))?
                    .uv
                }
            };
            output.push(LoopPoint { uv, pos });
        }
        Some(output)
    }
}

fn volume(triangles: &[Triangle]) -> f64 {
    let origin = triangles
        .first()
        .map_or(DVec3::ZERO, |triangle| triangle[0]);
    triangles
        .iter()
        .map(|[a, b, c]| (*a - origin).dot((*b - origin).cross(*c - origin)))
        .sum()
}

/// Finds the minimum of a function that has only one.
fn closest(mut low: f64, mut high: f64, distance: impl Fn(f64) -> f64) -> f64 {
    for _ in 0..40 {
        let third = (high - low) / 3.0;
        if distance(low + third) <= distance(high - third) {
            high -= third;
        } else {
            low += third;
        }
    }
    (low + high) * 0.5
}

fn parse_mesh(reader: &mut Reader<'_>) -> Result<Vec<Triangle>, String> {
    let (major, _) = reader.short_version()?;
    let invalid = || "The 3DM file contains an invalid mesh.".to_owned();
    if major != 1 && major != 3 {
        return Err(invalid());
    }
    let (vertex_count, face_count) = (reader.u32()? as usize, reader.u32()? as usize);
    // Texture ranges, scale, bounds, and whether the mesh is closed
    reader.skip(8 * 8 + 2 * 8 + 16 * 4 + 4)?;
    // Mesh parameters and statistics
    for _ in 0..5 {
        if reader.bool()? {
            reader.anonymous()?;
        }
    }
    let index_size = reader.u32()?;
    let mut faces = Vec::new();
    for _ in 0..face_count {
        let mut face = [0usize; 4];
        for index in &mut face {
            *index = match index_size {
                1 => usize::from(reader.u8()?),
                2 => usize::from(reader.u16()?),
                4 => reader.u32()? as usize,
                _ => return Err(invalid()),
            };
        }
        faces.push(face);
    }
    let bytes = if major == 1 {
        let count = reader.count(12)?;
        reader.bytes(count * 12)?.to_vec()
    } else if vertex_count == 0 {
        Vec::new()
    } else {
        reader.buffer(vertex_count.checked_mul(12).ok_or_else(invalid)?)?
    };
    let vertices: Vec<DVec3> = bytes
        .as_chunks::<12>()
        .0
        .iter()
        .map(|point| {
            let axis =
                |i: usize| f32::from_le_bytes([point[i], point[i + 1], point[i + 2], point[i + 3]]);
            DVec3::new(axis(0).into(), axis(4).into(), axis(8).into())
        })
        .collect();
    let mut triangles = Vec::new();
    for [a, b, c, d] in faces {
        let point = |index: usize| vertices.get(index).copied().ok_or_else(invalid);
        let (pa, pb, pc, pd) = (point(a)?, point(b)?, point(c)?, point(d)?);
        if c == d {
            triangles.push([pa, pb, pc]);
        } else if pa.distance_squared(pc) <= pb.distance_squared(pd) {
            triangles.extend([[pa, pb, pc], [pa, pc, pd]]);
        } else {
            triangles.extend([[pa, pb, pd], [pb, pc, pd]]);
        }
    }
    Ok(triangles)
}

/// Converts points of a profile to one end of an extrusion. The cut at the end
/// can have any angle, given by its normal.
fn end_transform(up: DVec3, along: DVec3, normal: Option<DVec3>) -> DMat3 {
    let frame = DMat3::from_cols(up.cross(along).normalize_or_zero(), up, along);
    let normal = normal
        .and_then(DVec3::try_normalize)
        .filter(|normal| normal.z > 1.0e-6 && normal.truncate().length() > 1.0e-12);
    let Some(normal) = normal else {
        return frame;
    };
    // Moves the points along the extrusion up to the plane of the cut.
    let slope = -normal.truncate() / normal.z;
    frame
        * DMat3::from_cols(
            DVec3::new(1.0, 0.0, slope.x),
            DVec3::new(0.0, 1.0, slope.y),
            DVec3::Z,
        )
}

fn parse_extrusion(reader: &mut Reader<'_>) -> Result<Vec<Triangle>, String> {
    let (mut reader, minor) = reader.versioned()?;
    let profile = Curve::read(&mut reader)?;
    let (from, to) = (reader.vector()?, reader.vector()?);
    let range = reader.interval()?;
    let up = reader.vector()?;
    let has_normal = [reader.bool()?, reader.bool()?];
    let normals = [reader.vector()?, reader.vector()?];
    reader.interval()?;
    let _transposed = reader.bool()?;
    let profile_count = if minor >= 1 { reader.u32()? } else { 1 };
    let capped = if minor >= 2 {
        [reader.bool()?, reader.bool()?]
    } else {
        [true; 2]
    };

    let invalid = || "The 3DM file contains an invalid extrusion.".to_owned();
    let along = (to - from).try_normalize().ok_or_else(invalid)?;
    let up = up.try_normalize().ok_or_else(invalid)?;
    let ends = [0, 1].map(|end| {
        let transform = end_transform(up, along, has_normal[end].then_some(normals[end]));
        let origin = from.lerp(to, range[end]);
        move |point: DVec3| origin + transform * point
    });
    let mut profiles: Vec<Vec<DVec3>> = match &profile {
        Curve::Poly { segments, .. } if profile_count > 1 => {
            segments.iter().map(Curve::points).collect()
        }
        profile => vec![profile.points()],
    };
    let mut closed = true;
    for points in &mut profiles {
        let size = points
            .iter()
            .fold(0.0, |size: f64, point| size.max(point.distance(points[0])));
        let meets = points.len() > 3 && points[0].distance(points[points.len() - 1]) <= size * 1e-6;
        if meets {
            let first = points[0];
            if let Some(last) = points.last_mut() {
                *last = first;
            }
        }
        closed &= meets;
    }

    let area = |points: &[DVec3]| -> f64 {
        points
            .windows(2)
            .map(|pair| pair[0].truncate().perp_dot(pair[1].truncate()))
            .sum()
    };
    let mut triangles = Vec::new();
    for (index, points) in profiles.iter_mut().enumerate() {
        // The first profile is the outline, and the others are holes.
        if closed && (area(points) > 0.0) != (index == 0) {
            points.reverse();
        }
        for pair in points.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            let (a0, b0, a1, b1) = (ends[0](a), ends[0](b), ends[1](a), ends[1](b));
            triangles.extend([[a0, b0, b1], [a0, b1, a1]]);
        }
    }
    if closed {
        for end in 0..2 {
            if !capped[end] {
                continue;
            }
            let loops = profiles
                .iter()
                .map(|points| {
                    points[1..]
                        .iter()
                        .map(|&point| LoopPoint {
                            uv: point.truncate(),
                            pos: ends[end](point),
                        })
                        .collect()
                })
                .collect();
            let eval = |uv: DVec2| Some(ends[end](uv.extend(0.0)));
            let mut cap = patch::mesh(loops, &eval, true);
            if end == 0 {
                cap.iter_mut().for_each(|t| t.swap(1, 2));
            }
            triangles.extend(cap);
        }
    }
    Ok(triangles)
}
