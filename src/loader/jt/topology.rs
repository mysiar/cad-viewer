//! Rebuilds the triangles from their neighbours.
//!
//! The file has the steps to build the dual mesh, where each face is a corner
//! of the model, and each vertex is a polygon of the model. The steps are in
//! the appendix about the polygon mesh topology coder in the JT specification.

use super::codec::{read_list, Predictor};
use super::reader::{Reader, Version};

const CONTEXTS: usize = 8;
/// How many of the last open faces are checked for the next one.
const SEARCHED_FACES: usize = 16;
const NONE: u32 = u32::MAX;
const INVALID: &str = "The JT file has an invalid mesh.";

/// The steps in the order that they are used.
struct Steps {
    degrees: [std::vec::IntoIter<i32>; CONTEXTS],
    valences: std::vec::IntoIter<i32>,
    groups: std::vec::IntoIter<i32>,
    split_faces: std::vec::IntoIter<i32>,
    split_slots: std::vec::IntoIter<i32>,
}

/// A vertex with the faces around it, or a face with its vertices.
struct Ring {
    start: usize,
    len: usize,
}

struct Face {
    ring: Ring,
    /// How many vertices are missing.
    empty: usize,
    done: bool,
}

struct Decoder {
    steps: Steps,
    vertices: Vec<Ring>,
    shown: Vec<bool>,
    vertex_faces: Vec<u32>,
    faces: Vec<Face>,
    face_vertices: Vec<u32>,
    active: Vec<usize>,
    /// The limits for both kinds of connections.
    connections: usize,
}

/// Returns the corners of all polygons, and the number of corners.
pub fn read(reader: &mut Reader<'_>) -> Result<(Vec<Vec<u32>>, usize), String> {
    let mut degrees = Vec::new();
    for _ in 0..CONTEXTS {
        degrees.push(read_list(reader, Predictor::None)?);
    }
    let valences = read_list(reader, Predictor::None)?;
    let groups = read_list(reader, Predictor::None)?;
    // The flags say again which polygons only close the mesh. The masks after
    // them are for normals and other values per corner.
    let skipped = match reader.version {
        Version::V10 => 1 + CONTEXTS + 1,
        _ => 1 + CONTEXTS + 2,
    };
    for _ in 0..skipped {
        read_list(reader, Predictor::None)?;
    }
    let large_masks = reader.count(4)?;
    reader.take(large_masks * 4)?;
    let split_faces = read_list(reader, Predictor::Last)?;
    let split_slots = read_list(reader, Predictor::None)?;
    let _hash = reader.u32()?;

    let connections = valences
        .iter()
        .try_fold(0usize, |sum, valence| {
            sum.checked_add(usize::try_from(*valence).ok()?)
        })
        .filter(|sum| *sum < NONE as usize)
        .ok_or(INVALID)?;
    let mut degrees = degrees.into_iter().map(Vec::into_iter);
    let mut decoder = Decoder {
        steps: Steps {
            degrees: std::array::from_fn(|_| degrees.next().unwrap_or_default()),
            valences: valences.into_iter(),
            groups: groups.into_iter(),
            split_faces: split_faces.into_iter(),
            split_slots: split_slots.into_iter(),
        },
        vertices: Vec::new(),
        shown: Vec::new(),
        vertex_faces: Vec::new(),
        faces: Vec::new(),
        face_vertices: Vec::new(),
        active: Vec::new(),
        connections,
    };
    while decoder.run_component()? {}
    decoder.polygons()
}

fn before(slot: usize, len: usize) -> usize {
    (if slot == 0 { len } else { slot }) - 1
}

fn after(slot: usize, len: usize) -> usize {
    if slot + 1 >= len {
        0
    } else {
        slot + 1
    }
}

impl Decoder {
    fn polygons(&self) -> Result<(Vec<Vec<u32>>, usize), String> {
        let mut output = Vec::new();
        for (ring, shown) in self.vertices.iter().zip(&self.shown) {
            if *shown {
                let corners = &self.vertex_faces[ring.start..ring.start + ring.len];
                if corners.contains(&NONE) {
                    return Err(INVALID.to_owned());
                }
                output.push(corners.to_vec());
            }
        }
        Ok((output, self.faces.len()))
    }

    fn vertex_face(&mut self, vertex: usize, slot: usize) -> &mut u32 {
        &mut self.vertex_faces[self.vertices[vertex].start + slot]
    }

    fn face_vertex(&self, face: usize, slot: usize) -> u32 {
        self.face_vertices[self.faces[face].ring.start + slot]
    }

    fn set_face_vertex(&mut self, face: usize, slot: usize, vertex: usize) {
        let face = &mut self.faces[face];
        let place = &mut self.face_vertices[face.ring.start + slot];
        if *place != vertex as u32 {
            *place = vertex as u32;
            face.empty = face.empty.saturating_sub(1);
        }
    }

    fn slot_of_face(&self, vertex: usize, face: usize) -> Result<usize, String> {
        let ring = &self.vertices[vertex];
        self.vertex_faces[ring.start..ring.start + ring.len]
            .iter()
            .position(|other| *other == face as u32)
            .ok_or_else(|| INVALID.to_owned())
    }

    fn slot_of_vertex(&self, face: usize, vertex: u32) -> Option<usize> {
        let ring = &self.faces[face].ring;
        self.face_vertices[ring.start..ring.start + ring.len]
            .iter()
            .position(|other| *other == vertex)
    }

    /// Follows all connections from one vertex, unless there are no more.
    fn run_component(&mut self) -> Result<bool, String> {
        let Some(vertex) = self.create_vertex()? else {
            return Ok(false);
        };
        for slot in 0..self.vertices[vertex].len {
            self.activate_face(vertex, slot)?;
        }
        while let Some(face) = self.next_face() {
            while let Some(slot) = self.slot_of_vertex(face, NONE) {
                let vertex = self.create_vertex()?.ok_or(INVALID)?;
                if self.vertices[vertex].len == 0 {
                    return Err(INVALID.to_owned());
                }
                *self.vertex_face(vertex, 0) = face as u32;
                self.connect(vertex, 0, face, slot)?;
                self.complete_vertex(vertex, slot)?;
            }
            self.faces[face].done = true;
        }
        Ok(true)
    }

    fn create_vertex(&mut self) -> Result<Option<usize>, String> {
        let Some(valence) = self.steps.valences.next() else {
            return Ok(None);
        };
        let valence = valence as usize;
        self.vertices.push(Ring {
            start: self.vertex_faces.len(),
            len: valence,
        });
        self.vertex_faces
            .resize(self.vertex_faces.len() + valence, NONE);
        let group = self.steps.groups.next().ok_or(INVALID)?;
        self.shown.push(group >= 0);
        Ok(Some(self.vertices.len() - 1))
    }

    /// The list with the next number of vertices depends on how regular the
    /// mesh is around the vertex.
    fn context(&self, vertex: usize) -> usize {
        let ring = &self.vertices[vertex];
        let mut known = 0;
        let mut degrees = 0;
        for face in &self.vertex_faces[ring.start..ring.start + ring.len] {
            if let Some(face) = self.faces.get(*face as usize) {
                known += 1;
                degrees += face.ring.len;
            }
        }
        let compare = |regular: usize| match degrees.cmp(&(known * regular)) {
            std::cmp::Ordering::Less => 0,
            std::cmp::Ordering::Equal => 1,
            std::cmp::Ordering::Greater => 2,
        };
        match ring.len {
            3 => compare(6),
            4 => 3 + compare(4),
            5 => 6,
            _ => 7,
        }
    }

    /// Adds a new face to a vertex, or connects it with an open one.
    fn activate_face(&mut self, vertex: usize, slot: usize) -> Result<(), String> {
        let context = self.context(vertex);
        let degree = self.steps.degrees[context].next().ok_or(INVALID)?;
        let degree = usize::try_from(degree).map_err(|_| INVALID)?;
        if degree > 0 {
            if self.face_vertices.len() + degree > self.connections {
                return Err(INVALID.to_owned());
            }
            let face = self.faces.len();
            self.faces.push(Face {
                ring: Ring {
                    start: self.face_vertices.len(),
                    len: degree,
                },
                empty: degree,
                done: false,
            });
            self.face_vertices
                .resize(self.face_vertices.len() + degree, NONE);
            *self.vertex_face(vertex, slot) = face as u32;
            self.set_face_vertex(face, 0, vertex);
            self.active.push(face);
            return Ok(());
        }
        let back = self.steps.split_faces.next().ok_or(INVALID)?;
        let face_slot = self.steps.split_slots.next().ok_or(INVALID)?;
        let face = usize::try_from(back)
            .ok()
            .filter(|back| *back > 0)
            .and_then(|back| self.active.len().checked_sub(back))
            .map(|index| self.active[index])
            .ok_or(INVALID)?;
        let face_slot = usize::try_from(face_slot)
            .ok()
            .filter(|slot| *slot < self.faces[face].ring.len)
            .ok_or(INVALID)?;
        *self.vertex_face(vertex, slot) = face as u32;
        self.connect(vertex, slot, face, face_slot)
    }

    /// Connects a vertex with a face, and with the faces next to it.
    fn connect(
        &mut self,
        vertex: usize,
        slot: usize,
        face: usize,
        face_slot: usize,
    ) -> Result<(), String> {
        let valence = self.vertices[vertex].len;
        let degree = self.faces[face].ring.len;
        self.set_face_vertex(face, face_slot, vertex);
        for forward in [false, true] {
            let (near, own) = if forward {
                (after(face_slot, degree), before(slot, valence))
            } else {
                (before(face_slot, degree), after(slot, valence))
            };
            let other = self.face_vertex(face, near);
            if other == NONE || *self.vertex_face(vertex, own) != NONE {
                continue;
            }
            let other = other as usize;
            let at = self.slot_of_face(other, face)?;
            let len = self.vertices[other].len;
            let at = if forward {
                after(at, len)
            } else {
                before(at, len)
            };
            let shared = *self.vertex_face(other, at);
            *self.vertex_face(vertex, own) = shared;
        }
        Ok(())
    }

    /// Connects a new vertex with the known faces in both directions, and adds
    /// the other ones.
    fn complete_vertex(&mut self, vertex: usize, face_slot: usize) -> Result<(), String> {
        let valence = self.vertices[vertex].len;
        let first = *self.vertex_face(vertex, 0) as usize;
        let mut ends = [1, valence - 1];
        for forward in [true, false] {
            let end = usize::from(!forward);
            let mut previous = first;
            let mut slot = face_slot;
            loop {
                let index = ends[end];
                if ends[0] > ends[1] {
                    return Ok(());
                }
                let face = *self.vertex_face(vertex, index);
                if face == NONE {
                    break;
                }
                let face = face as usize;
                let step = if forward { before } else { after };
                slot = step(slot, self.faces[previous].ring.len);
                let other = self.face_vertex(previous, slot);
                if other == NONE {
                    break;
                }
                slot = self.slot_of_vertex(face, other).ok_or(INVALID)?;
                slot = step(slot, self.faces[face].ring.len);
                self.connect(vertex, index, face, slot)?;
                previous = face;
                if forward {
                    ends[0] += 1;
                } else {
                    ends[1] -= 1;
                }
            }
        }
        for slot in ends[0]..=ends[1] {
            self.activate_face(vertex, slot)?;
        }
        Ok(())
    }

    /// The open face with the fewest missing vertices.
    fn next_face(&mut self) -> Option<usize> {
        while self
            .active
            .last()
            .is_some_and(|face| self.faces[*face].done)
        {
            self.active.pop();
        }
        let mut best: Option<usize> = None;
        let mut index = self.active.len();
        while index > self.active.len().saturating_sub(SEARCHED_FACES) {
            index -= 1;
            let face = self.active[index];
            if self.faces[face].done {
                self.active.remove(index);
            } else if best.is_none_or(|best| self.faces[face].empty < self.faces[best].empty) {
                best = Some(face);
            }
        }
        best
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A list that is stored as it is, in the layout of version 9.
    fn list(values: &[i32]) -> Vec<u8> {
        let mut data = (values.len() as u32).to_le_bytes().to_vec();
        if !values.is_empty() {
            data.push(0);
            data.extend((values.len() as u32 * 4).to_le_bytes());
            data.extend(values.iter().flat_map(|value| value.to_le_bytes()));
        }
        data
    }

    fn mesh(degrees: [&[i32]; 2], valences: &[i32], groups: &[i32]) -> Vec<u8> {
        let mut data = [list(degrees[0]), list(degrees[1])].concat();
        data.extend(list(&[]).repeat(CONTEXTS - 2));
        data.extend(list(valences));
        data.extend(list(groups));
        // The flags, all masks, the splits, and the hash.
        data.extend([0; 4 * (1 + CONTEXTS + 2 + 1 + 2 + 1)]);
        data
    }

    #[test]
    fn rebuilds_a_tetrahedron() {
        let data = mesh([&[3, 3, 3], &[3]], &[3; 4], &[0, 0, 0, -1]);
        let (polygons, corners) = read(&mut Reader::new(&data, false, Version::V9)).unwrap();
        assert_eq!(corners, 4);
        // The last one only closes the mesh.
        assert_eq!(polygons.len(), 3);
        let mut all: Vec<u32> = polygons.concat();
        all.sort_unstable();
        all.dedup();
        assert_eq!(all, [0, 1, 2, 3]);
    }

    #[test]
    fn rejects_invalid_meshes() {
        for (degrees, valences) in [
            // Too few vertices, a face that is too large, and a split without
            // an open face.
            ([&[3, 3, 3][..], &[3][..]], &[3, 3][..]),
            ([&[3, 3, 3], &[1000]], &[3; 4]),
            ([&[3, 3, 3], &[0]], &[3; 4]),
            ([&[], &[]], &[3]),
            ([&[], &[]], &[-3]),
        ] {
            let data = mesh(degrees, valences, &vec![0; valences.len()]);
            assert!(read(&mut Reader::new(&data, false, Version::V9)).is_err());
        }
    }
}
