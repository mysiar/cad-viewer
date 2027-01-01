//! SubD objects: a control mesh that is rounded with the Catmull-Clark rules.

use super::archive::Reader;
use crate::loader::brep::Triangle;
use glam::DVec3;
use std::collections::{HashMap, HashSet};

const CREASE: u8 = 2;
const CORNER: u8 = 3;
/// Ends the optional values of a vertex, edge, or face.
const END: u8 = 255;
/// An optional value that is stored as a chunk.
const CHUNK: u8 = 254;
/// Faces are divided until there are about this many.
const MAX_FACES: usize = 200_000;
const MAX_STEPS: usize = 4;

#[derive(Default)]
struct Mesh {
    points: Vec<DVec3>,
    /// Vertices that do not move.
    corners: Vec<bool>,
    faces: Vec<Vec<usize>>,
    /// Edges that stay sharp, with the lower vertex first.
    creases: HashSet<(usize, usize)>,
}

/// Two vertices, the lower one first, and the faces at the edge.
type Edge = ((usize, usize), Vec<usize>);

#[derive(Clone, Default)]
struct Ring {
    count: usize,
    neighbours: DVec3,
    /// Sum of the centers of the faces.
    centers: DVec3,
    sharp_count: usize,
    sharp_neighbours: DVec3,
    fixed: bool,
}

/// Returns the triangles of the finished surface.
pub fn parse(reader: &mut Reader<'_>) -> Result<Vec<Triangle>, String> {
    if reader.u8()? != 1 {
        return Ok(Vec::new());
    }
    let (mut contents, _) = reader.versioned()?;
    let levels = contents.u32()?;
    contents.skip(3 * 4 + 6 * 8)?;
    let mut mesh = Mesh::default();
    for _ in 0..levels.min(16) {
        mesh = Mesh::parse(contents.versioned()?.0)?;
    }
    for _ in 0..MAX_STEPS {
        let next: usize = mesh.faces.iter().map(Vec::len).sum();
        if next == 0 || next > MAX_FACES {
            break;
        }
        mesh = mesh.divided();
    }
    if mesh.faces.iter().all(|face| face.len() == 4) {
        mesh.points = mesh.limit();
    }
    Ok(mesh.triangles())
}

impl Mesh {
    fn parse(mut reader: Reader<'_>) -> Result<Self, String> {
        // Number, unused flags, and bounds
        reader.skip(2 + 3 + 6 * 8)?;
        let ids = [reader.u32()?, reader.u32()?, reader.u32()?, reader.u32()?];
        let invalid = || "The 3DM file contains an invalid SubD object.".to_owned();
        if ids.windows(2).any(|pair| pair[0] > pair[1]) {
            return Err(invalid());
        }
        let position = |id: u32, kind: usize| {
            (ids[kind]..ids[kind + 1])
                .contains(&id)
                .then(|| (id - ids[kind]) as usize)
                .ok_or_else(invalid)
        };
        let mut mesh = Self::default();
        for _ in ids[0]..ids[1] {
            skip_base(&mut reader)?;
            let tag = reader.u8()?;
            mesh.points.push(reader.vector()?);
            mesh.corners.push(tag == CORNER);
            reader.skip(2 * 2)?;
            if reader.u8()? != 0 {
                // Points on the finished surface
                let count = reader.count(12 * 8 + 5)?;
                reader.skip(count * (12 * 8 + 5))?;
            }
            references(&mut reader)?;
            references(&mut reader)?;
            skip_additions(&mut reader)?;
        }
        let mut edges = Vec::new();
        for _ in ids[1]..ids[2] {
            skip_base(&mut reader)?;
            let tag = reader.u8()?;
            reader.skip(2 + 3 * 8)?;
            let ends = references(&mut reader)?;
            let [(a, _), (b, _)] = ends[..] else {
                return Err(invalid());
            };
            let (a, b) = (position(a, 0)?, position(b, 0)?);
            if tag == CREASE {
                mesh.creases.insert((a.min(b), a.max(b)));
            }
            edges.push((a, b));
            references(&mut reader)?;
            skip_additions(&mut reader)?;
        }
        for _ in ids[2]..ids[3] {
            skip_base(&mut reader)?;
            reader.skip(2 * 4 + 2)?;
            let face = references(&mut reader)?
                .into_iter()
                .map(|(id, reversed)| {
                    let (a, b) = edges[position(id, 1)?];
                    Ok(if reversed { b } else { a })
                })
                .collect::<Result<Vec<_>, String>>()?;
            if face.len() > 2 {
                mesh.faces.push(face);
            }
            skip_additions(&mut reader)?;
        }
        Ok(mesh)
    }

    /// The edges with the faces around them.
    fn edges(&self) -> Vec<Edge> {
        let mut index: HashMap<(usize, usize), usize> = HashMap::new();
        let mut edges: Vec<Edge> = Vec::new();
        for (face, corners) in self.faces.iter().enumerate() {
            for (a, b) in sides(corners) {
                let key = (a.min(b), a.max(b));
                let position = *index.entry(key).or_insert_with(|| {
                    edges.push((key, Vec::new()));
                    edges.len() - 1
                });
                edges[position].1.push(face);
            }
        }
        edges
    }

    fn is_sharp(&self, (edge, faces): &Edge) -> bool {
        faces.len() != 2 || self.creases.contains(edge)
    }

    fn centers(&self) -> Vec<DVec3> {
        self.faces
            .iter()
            .map(|face| {
                face.iter().map(|&p| self.points[p]).sum::<DVec3>() / face.len().max(1) as f64
            })
            .collect()
    }

    /// Sums over the surroundings of every vertex.
    fn rings(&self, edges: &[Edge], centers: &[DVec3]) -> Vec<Ring> {
        let mut rings = vec![Ring::default(); self.points.len()];
        for edge in edges {
            let sharp = self.is_sharp(edge);
            let (a, b) = edge.0;
            for (vertex, other) in [(a, b), (b, a)] {
                let ring = &mut rings[vertex];
                ring.count += 1;
                ring.neighbours += self.points[other];
                if sharp {
                    ring.sharp_count += 1;
                    ring.sharp_neighbours += self.points[other];
                }
            }
        }
        for (face, center) in self.faces.iter().zip(centers) {
            for &vertex in face {
                rings[vertex].centers += *center;
            }
        }
        for (ring, corner) in rings.iter_mut().zip(&self.corners) {
            ring.fixed = *corner || ring.sharp_count > 2 || ring.count == 0;
        }
        rings
    }

    /// Replaces every face by one quadrilateral per corner.
    fn divided(&self) -> Self {
        let centers = self.centers();
        let edges = self.edges();
        let mut points: Vec<DVec3> = self
            .rings(&edges, &centers)
            .iter()
            .zip(&self.points)
            .map(|(ring, &point)| {
                let count = ring.count as f64;
                if ring.fixed {
                    point
                } else if ring.sharp_count == 2 {
                    (point * 6.0 + ring.sharp_neighbours) / 8.0
                } else {
                    (point * (count - 2.0) + (ring.neighbours + ring.centers) / count) / count
                }
            })
            .collect();
        let first_center = points.len();
        points.extend(&centers);
        let first_edge = points.len();
        let mut middles = HashMap::new();
        let mut creases = HashSet::new();
        for (index, edge) in edges.iter().enumerate() {
            let ((a, b), faces) = edge;
            let ends = self.points[*a] + self.points[*b];
            let middle = first_edge + index;
            points.push(if self.is_sharp(edge) {
                creases.extend([(*a, middle), (*b, middle)]);
                ends * 0.5
            } else {
                (ends + centers[faces[0]] + centers[faces[1]]) * 0.25
            });
            middles.insert((*a, *b), middle);
        }
        let middle = |a: usize, b: usize| middles[&(a.min(b), a.max(b))];
        let mut faces = Vec::new();
        for (index, corners) in self.faces.iter().enumerate() {
            for (position, &corner) in corners.iter().enumerate() {
                let next = corners[(position + 1) % corners.len()];
                let last = corners[(position + corners.len() - 1) % corners.len()];
                let center = first_center + index;
                faces.push(vec![
                    corner,
                    middle(corner, next),
                    center,
                    middle(last, corner),
                ]);
            }
        }
        let mut corners = self.corners.clone();
        corners.resize(points.len(), false);
        Self {
            points,
            corners,
            faces,
            creases,
        }
    }

    /// Where the vertices of quadrilaterals end up after endless division.
    fn limit(&self) -> Vec<DVec3> {
        self.rings(&self.edges(), &self.centers())
            .iter()
            .zip(&self.points)
            .map(|(ring, &point)| {
                let count = ring.count as f64;
                if ring.fixed {
                    point
                } else if ring.sharp_count == 2 {
                    (point * 4.0 + ring.sharp_neighbours) / 6.0
                } else {
                    // The far corners of the faces around the vertex
                    let far = ring.centers * 4.0 - point * count - ring.neighbours * 2.0;
                    (point * count * count + ring.neighbours * 4.0 + far) / (count * (count + 5.0))
                }
            })
            .collect()
    }

    fn triangles(&self) -> Vec<Triangle> {
        self.faces
            .iter()
            .flat_map(|face| {
                (2..face.len())
                    .map(|index| [face[0], face[index - 1], face[index]].map(|p| self.points[p]))
            })
            .collect()
    }
}

/// The corners of a face with the one that follows.
fn sides(face: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
    (0..face.len()).map(|index| (face[index], face[(index + 1) % face.len()]))
}

/// A list of components, with whether each is used in the other direction.
fn references(reader: &mut Reader<'_>) -> Result<Vec<(u32, bool)>, String> {
    let count = reader.u16()?;
    (0..count)
        .map(|_| Ok((reader.u32()?, reader.u8()? & 1 != 0)))
        .collect()
}

fn skip_base(reader: &mut Reader<'_>) -> Result<(), String> {
    reader.skip(4 + 4 + 2)?;
    if reader.version >= 70 {
        return skip_additions(reader);
    }
    for _ in 0..2 {
        if reader.u8()? != 0 {
            reader.skip(3 * 8)?;
        }
    }
    Ok(())
}

fn skip_additions(reader: &mut Reader<'_>) -> Result<(), String> {
    loop {
        match reader.u8()? {
            END => return Ok(()),
            CHUNK => {
                reader.anonymous()?;
            }
            0 if reader.version < 70 => return Ok(()),
            size => reader.skip(usize::from(size))?,
        }
    }
}
