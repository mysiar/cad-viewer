//! Reads the display meshes that an assembly keeps of its components.
//!
//! The stream `Contents/DisplayLists` has the name of every component, followed
//! by the path of its file. The faces follow there too in older files. Current
//! files have them in the streams of `FaceTessellations`, whose directory tells
//! the stream and the id of a component. Parts that are used several times only
//! have faces at one of their components.

use super::{file_name, MILLIMETRES};
use crate::mesh::{MeshWelder, RawMesh};
use glam::Vec3;
use std::cell::OnceCell;
use std::collections::HashMap;
use std::ops::Range;

pub const LISTS: &str = "DisplayLists";
const DIRECTORY: &str = "Directory";
const TEXT_MAGIC: &[u8] = b"\xFF\xFE\xFF";
/// The size and type of the values in an array, and its number of dimensions.
const STRIPS: &[u8] = b"\x04\0\0\0\x08\0\0\0\x02\0\0\0";
const POINTS: &[u8] = b"\x0C\0\0\0\x64\0\0\0\x02\0\0\0";
const POINT_LEN: usize = 12;
const ID_LEN: usize = 8;
/// How much the sizes of two meshes of the same part can differ.
const SIZE_TOLERANCE: f32 = 0.02;
const AREA_TOLERANCE: f64 = 0.1;

/// The faces by component, and the components by file name.
type Index = (HashMap<String, Place>, HashMap<String, Vec<String>>);

/// The bytes of a stream with the faces of a component.
struct Place {
    stream: String,
    range: Range<usize>,
}

pub struct Display {
    streams: HashMap<String, Vec<u8>>,
    index: OnceCell<Index>,
}

impl Display {
    /// Whether a stream can have a part of the display meshes.
    pub fn needs(name: &str) -> bool {
        name == LISTS || name == DIRECTORY || is_stream_name(name)
    }

    pub fn new(streams: Vec<(String, Vec<u8>)>) -> Self {
        Self {
            streams: streams.into_iter().collect(),
            index: OnceCell::new(),
        }
    }

    /// Returns the mesh of a part in millimetres, which any of its components
    /// can have.
    pub fn mesh<'a>(
        &self,
        mut components: impl Iterator<Item = &'a str>,
        file: &str,
    ) -> Option<RawMesh> {
        let (places, files) = self.index.get_or_init(|| self.index());
        let own = components.find_map(|component| places.get(component));
        let place = own.or_else(|| {
            // Different configurations of a part can't be told apart here.
            match files.get(&file_name(file).to_lowercase())?.as_slice() {
                [component] => places.get(component),
                _ => None,
            }
        })?;
        let data = self.streams.get(&place.stream)?.get(place.range.clone())?;
        mesh(data).ok().filter(|mesh| !mesh.is_empty())
    }

    fn index(&self) -> Index {
        let mut places = HashMap::new();
        let mut files: HashMap<String, Vec<String>> = HashMap::new();
        let mut names = HashMap::new();
        if let Some(lists) = self.streams.get(LISTS) {
            let mut found: Vec<(String, usize)> = Vec::new();
            let mut component = None;
            for (range, text) in texts(lists) {
                if let Some(path) = component_path(&text) {
                    component = Some(path);
                } else if is_model_file(&text) {
                    if let Some(path) = component.take() {
                        names.insert(path.clone(), file_name(&text).to_lowercase());
                        found.push((path, range.end));
                    }
                }
            }
            let ends: Vec<usize> = found.iter().skip(1).map(|(_, start)| *start).collect();
            for (index, (component, start)) in found.into_iter().enumerate() {
                let range = start..ends.get(index).copied().unwrap_or(lists.len());
                if find(&lists[range.clone()], POINTS).is_some() {
                    let stream = LISTS.to_owned();
                    places.insert(component, Place { stream, range });
                }
            }
        }
        for (component, place) in self.directory() {
            places.insert(component, place);
        }
        for component in places.keys() {
            if let Some(file) = names.get(component) {
                files
                    .entry(file.clone())
                    .or_default()
                    .push(component.clone());
            }
        }
        (places, files)
    }

    fn directory(&self) -> Vec<(String, Place)> {
        let Some(directory) = self.streams.get(DIRECTORY) else {
            return Vec::new();
        };
        let mut starts: HashMap<String, Vec<(usize, String)>> = HashMap::new();
        let mut component = None;
        for (range, text) in texts(directory) {
            if let Some(path) = component_path(&text) {
                component = Some(path);
            } else if is_stream_name(&text) {
                // The id of the faces is in front of the name of the stream.
                let id = range
                    .start
                    .checked_sub(ID_LEN)
                    .map(|start| &directory[start..range.start]);
                let stream = self.streams.get(&text);
                let start = id.zip(stream).and_then(|(id, stream)| find(stream, id));
                if let (Some(start), Some(path)) = (start, component.take()) {
                    starts.entry(text).or_default().push((start, path));
                }
            }
        }
        let mut result = Vec::new();
        for (stream, mut starts) in starts {
            starts.sort_unstable();
            let len = self.streams[&stream].len();
            let ends: Vec<usize> = starts.iter().skip(1).map(|(start, _)| *start).collect();
            for (index, (start, component)) in starts.into_iter().enumerate() {
                let range = start..ends.get(index).copied().unwrap_or(len);
                let stream = stream.clone();
                result.push((component, Place { stream, range }));
            }
        }
        result
    }
}

/// Turns `b-1@Top/c-2@b` into `b-1/c-2`.
fn component_path(text: &str) -> Option<String> {
    let parts: Option<Vec<&str>> = text
        .split('/')
        .map(|part| {
            let (name, _) = part.rsplit_once('@')?;
            let (_, number) = name.rsplit_once('-')?;
            (number.parse::<u32>().is_ok() && !name.contains('@')).then_some(name)
        })
        .collect();
    Some(parts?.join("/"))
}

fn is_model_file(text: &str) -> bool {
    let lower = text.to_lowercase();
    lower.ends_with(".sldprt") || lower.ends_with(".sldasm")
}

/// Whether a name looks like `000-000-001`.
fn is_stream_name(text: &str) -> bool {
    let number = |part: &str| !part.is_empty() && part.bytes().all(|byte| byte.is_ascii_digit());
    text.split('-').count() == 3 && text.split('-').all(number)
}

/// Finds the texts in a stream with their places.
fn texts(data: &[u8]) -> Vec<(Range<usize>, String)> {
    let mut result = Vec::new();
    let mut pos = 0;
    while let Some(offset) = find(&data[pos..], TEXT_MAGIC) {
        let start = pos + offset;
        pos = start + TEXT_MAGIC.len();
        let Some(&short) = data.get(pos) else {
            break;
        };
        // Long texts have their length in the next two bytes.
        let (len, first) = match (short, data.get(pos + 1..pos + 3)) {
            (0xFF, Some(long)) => (usize::from(long[0]) | usize::from(long[1]) << 8, pos + 3),
            _ => (usize::from(short), pos + 1),
        };
        let Some(bytes) = data.get(first..first + 2 * len).filter(|_| len > 0) else {
            continue;
        };
        let units = bytes.as_chunks::<2>().0.iter();
        if let Ok(text) =
            String::from_utf16(&units.map(|u| u16::from_le_bytes(*u)).collect::<Vec<_>>())
        {
            pos = first + 2 * len;
            result.push((start..pos, text));
        }
    }
    result
}

/// Returns the exact bodies of a part, or its display mesh if they are missing
/// or come out wrong: with the same size, but another area.
pub fn choose(bodies: Option<RawMesh>, stored: Option<RawMesh>) -> Option<RawMesh> {
    let (bodies, stored) = match (bodies, stored) {
        (Some(bodies), Some(stored)) => (bodies, stored),
        (bodies, stored) => return bodies.or(stored),
    };
    let areas = (area(&bodies), area(&stored));
    let same_area = (areas.0 - areas.1).abs() <= areas.1 * AREA_TOLERANCE;
    if same_size(&bodies, &stored) && !same_area {
        Some(stored)
    } else {
        Some(bodies)
    }
}

pub fn same_size(mesh: &RawMesh, other: &RawMesh) -> bool {
    let ((low, high), (other_low, other_high)) = (bounds(mesh), bounds(other));
    let gap = (low - other_low).abs().max((high - other_high).abs());
    gap.max_element() <= (high - low).max_element() * SIZE_TOLERANCE
}

fn bounds(mesh: &RawMesh) -> (Vec3, Vec3) {
    let vertices = || mesh.vertices.iter().copied();
    (
        vertices().reduce(Vec3::min).unwrap_or_default(),
        vertices().reduce(Vec3::max).unwrap_or_default(),
    )
}

fn area(mesh: &RawMesh) -> f64 {
    let corners = |triangle: &[u32; 3]| triangle.map(|index| mesh.vertices[index as usize]);
    mesh.triangles
        .iter()
        .map(corners)
        .map(|[a, b, c]| f64::from((b - a).cross(c - a).length()) / 2.0)
        .sum()
}

/// Reads the faces, which consist of triangle strips.
pub fn mesh(data: &[u8]) -> Result<RawMesh, String> {
    let mut welder = MeshWelder::new();
    let mut pos = 0;
    while let Some(offset) = find(&data[pos..], STRIPS) {
        pos += offset + STRIPS.len();
        let Some((strips, points_start)) = array(data, pos, 4) else {
            continue;
        };
        let lengths: Vec<usize> = strips
            .as_chunks::<4>()
            .0
            .iter()
            .map(|bytes| u32::from_le_bytes(*bytes) as usize)
            .collect();
        let Some((points, normals_start)) = points(data, points_start) else {
            continue;
        };
        let total = lengths
            .iter()
            .try_fold(0usize, |sum, len| sum.checked_add(*len));
        if total != Some(points.len()) {
            continue;
        }
        let (normals, end) = points_or_none(data, normals_start, points.len());
        let mut first = 0;
        for len in lengths {
            for index in (first..first + len).skip(2) {
                let corners = [index - 2, index - 1, index];
                let [a, b, c] = corners.map(|corner| points[corner]);
                let odd = (index - first) % 2 == 1;
                let outside = normals
                    .as_ref()
                    .map(|normals| corners.map(|corner| normals[corner]).iter().sum::<Vec3>())
                    .map(|normal| (b - a).cross(c - a).dot(normal))
                    .filter(|side| *side != 0.0);
                if a == b || b == c || a == c {
                    continue;
                }
                let flip = outside.map_or(odd, |side| side < 0.0);
                welder.add_triangle(if flip { [b, a, c] } else { [a, b, c] })?;
            }
            first += len;
        }
        pos = end;
    }
    let mut mesh = welder.finish();
    for vertex in &mut mesh.vertices {
        *vertex *= MILLIMETRES as f32;
    }
    Ok(mesh)
}

/// The normals at the points of a face, if they follow, and the end of them.
fn points_or_none(data: &[u8], start: usize, count: usize) -> (Option<Vec<Vec3>>, usize) {
    match points(data, start) {
        Some((normals, end)) if normals.len() == count => (Some(normals), end),
        _ => (None, start),
    }
}

fn points(data: &[u8], start: usize) -> Option<(Vec<Vec3>, usize)> {
    if !data.get(start..)?.starts_with(POINTS) {
        return None;
    }
    let (bytes, end) = array(data, start + POINTS.len(), POINT_LEN)?;
    let value = |bytes: &[u8; 4]| f32::from_le_bytes(*bytes);
    let points = bytes
        .as_chunks::<POINT_LEN>()
        .0
        .iter()
        .map(|point| {
            let [x, y, z] = point.as_chunks::<4>().0 else {
                return Vec3::NAN;
            };
            Vec3::new(value(x), value(y), value(z))
        })
        .collect();
    Some((points, end))
}

/// The contents and the end of an array that starts with its length.
fn array(data: &[u8], start: usize, size: usize) -> Option<(&[u8], usize)> {
    let count = data.get(start..start + 4)?;
    let count = u32::from_le_bytes(count.try_into().ok()?) as usize;
    let end = count.checked_mul(size)?.checked_add(start + 4)?;
    Some((data.get(start + 4..end)?, end))
}

fn find(data: &[u8], pattern: &[u8]) -> Option<usize> {
    data.windows(pattern.len())
        .position(|window| window == pattern)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(size: f32, corners: usize) -> RawMesh {
        let points = [[0.0, 0.0], [size, 0.0], [size, size], [0.0, size]];
        RawMesh {
            vertices: points.map(|[x, y]| Vec3::new(x, y, 0.0)).to_vec(),
            triangles: [[0, 1, 2], [0, 2, 3]][..corners / 3].to_vec(),
            ..Default::default()
        }
    }

    #[test]
    fn replaces_bodies_with_missing_faces() {
        let triangles = |mesh: Option<RawMesh>| mesh.map(|mesh| mesh.triangles.len());
        let (half, full, other) = (square(1.0, 3), square(1.0, 6), square(2.0, 6));
        assert_eq!(triangles(choose(Some(half), Some(full))), Some(2));
        // A mesh with another size is from an older state of the part.
        assert_eq!(
            triangles(choose(Some(square(1.0, 3)), Some(other))),
            Some(1)
        );
        assert_eq!(triangles(choose(None, Some(square(1.0, 3)))), Some(1));
        assert_eq!(triangles(choose(None, None)), None);
    }

    #[test]
    fn reads_the_names_of_components() {
        assert_eq!(component_path("b-1@Top/c-2@b").as_deref(), Some("b-1/c-2"));
        assert_eq!(component_path("Plane@part-1@Top"), None);
        assert_eq!(component_path("name"), None);
        assert!(is_stream_name("000-000-001"));
        assert!(!is_stream_name("000--1") && !is_stream_name("1-2"));
    }

    #[test]
    fn turns_triangle_strips_to_their_normals() {
        let mut data = STRIPS.to_vec();
        data.extend([1, 0, 0, 0, 4, 0, 0, 0]);
        for values in [
            [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]].map(|[x, y]| [x, y, 0.0]),
            [[0.0, 0.0, -1.0]; 4],
        ] {
            data.extend(POINTS);
            data.extend(4u32.to_le_bytes());
            data.extend(
                values
                    .iter()
                    .flatten()
                    .flat_map(|value: &f32| value.to_le_bytes()),
            );
        }
        let mesh = mesh(&data).unwrap();
        assert_eq!(mesh.triangles.len(), 2);
        for [a, b, c] in &mesh.triangles {
            let [a, b, c] = [a, b, c].map(|index| mesh.vertices[*index as usize]);
            assert!((b - a).cross(c - a).z < 0.0);
        }
        assert_eq!(area(&mesh), 1.0e6);
    }
}
