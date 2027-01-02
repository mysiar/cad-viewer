use bytemuck::{Pod, Zeroable};
use glam::{Affine3A, Vec3};
use std::collections::HashMap;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub min: Vec3,
    pub max: Vec3,
}

impl Bounds {
    pub fn center(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }

    pub fn size(&self) -> Vec3 {
        self.max - self.min
    }

    pub fn radius(&self) -> f32 {
        self.size().length() * 0.5
    }
}

pub type Rgb = [u8; 3];

/// How a vertex of a coloured drawing looks.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct Paint {
    /// Red, green, blue, and opacity.
    pub color: [u8; 4],
    /// Higher layers cover lower ones. Between 0 (the grid) and 1.
    pub layer: f32,
}

/// The colours of a flat drawing.
#[derive(Debug)]
pub struct Painting {
    pub background: Rgb,
    /// One for each vertex.
    pub paints: Vec<Paint>,
}

#[derive(Debug, Default)]
pub struct RawMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    /// Wireframe geometry such as 2D drawing entities.
    pub lines: Vec<[u32; 2]>,
    pub painting: Option<Painting>,
}

impl RawMesh {
    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty() && self.lines.is_empty()
    }

    pub fn append_transformed(
        &mut self,
        vertices: &[Vec3],
        triangles: &[[u32; 3]],
        transform: Affine3A,
    ) -> Result<(), String> {
        let base = u32::try_from(self.vertices.len())
            .map_err(|_| "Model has too many vertices.".to_owned())?;
        for &vertex in vertices {
            let transformed = transform.transform_point3(vertex);
            if !transformed.is_finite() {
                return Err("Model contains a non-finite vertex.".to_owned());
            }
            self.vertices.push(transformed);
        }
        for (index, triangle) in triangles.iter().enumerate() {
            for &vertex_index in triangle {
                if vertex_index as usize >= vertices.len() {
                    return Err(format!(
                        "Triangle {} references missing vertex {}.",
                        index + 1,
                        vertex_index
                    ));
                }
            }
            let a = base
                .checked_add(triangle[0])
                .ok_or_else(|| "Model has too many vertices.".to_owned())?;
            let b = base
                .checked_add(triangle[1])
                .ok_or_else(|| "Model has too many vertices.".to_owned())?;
            let c = base
                .checked_add(triangle[2])
                .ok_or_else(|| "Model has too many vertices.".to_owned())?;
            self.triangles.push([a, b, c]);
        }
        Ok(())
    }
}

#[derive(Default)]
pub struct MeshWelder {
    mesh: RawMesh,
    lookup: HashMap<[u32; 3], u32>,
}

impl MeshWelder {
    pub fn new() -> Self {
        Self {
            mesh: RawMesh::default(),
            lookup: HashMap::new(),
        }
    }

    pub fn add_triangle(&mut self, vertices: [Vec3; 3]) -> Result<(), String> {
        let indices = self.weld(vertices)?;
        self.mesh.triangles.push(indices);
        Ok(())
    }

    pub fn add_line(&mut self, vertices: [Vec3; 2]) -> Result<(), String> {
        let indices = self.weld(vertices)?;
        self.mesh.lines.push(indices);
        Ok(())
    }

    fn weld<const N: usize>(&mut self, vertices: [Vec3; N]) -> Result<[u32; N], String> {
        let mut indices = [0u32; N];
        for (slot, vertex) in vertices.into_iter().enumerate() {
            if !vertex.is_finite() {
                return Err("Model contains a non-finite vertex.".to_owned());
            }
            let key = [
                canonical_bits(vertex.x),
                canonical_bits(vertex.y),
                canonical_bits(vertex.z),
            ];
            let index = if let Some(&existing) = self.lookup.get(&key) {
                existing
            } else {
                let index = u32::try_from(self.mesh.vertices.len())
                    .map_err(|_| "Model has too many vertices.".to_owned())?;
                self.mesh.vertices.push(vertex);
                self.lookup.insert(key, index);
                index
            };
            indices[slot] = index;
        }
        Ok(indices)
    }

    pub fn triangle_count(&self) -> usize {
        self.mesh.triangles.len()
    }

    pub fn finish(self) -> RawMesh {
        self.mesh
    }
}

fn canonical_bits(value: f32) -> u32 {
    if value == 0.0 {
        0
    } else {
        value.to_bits()
    }
}

pub struct RenderMesh {
    pub id: u64,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub model_vertex_count: usize,
    pub model_triangle_count: usize,
    pub mesh_edge_index_count: usize,
    pub line_index_count: usize,
    pub grid_index_count: usize,
    pub bounds: Bounds,
    /// One for each vertex of a coloured drawing, otherwise empty.
    pub paints: Vec<Paint>,
    /// Only set for coloured drawings.
    pub background: Option<Rgb>,
}

impl RenderMesh {
    pub fn from_raw(id: u64, raw: RawMesh) -> Result<Self, String> {
        if raw.vertices.is_empty() || raw.is_empty() {
            return Err("The file does not contain any mesh geometry.".to_owned());
        }

        let mut used = vec![false; raw.vertices.len()];
        let mut bounds_min = Vec3::splat(f32::INFINITY);
        let mut bounds_max = Vec3::splat(f32::NEG_INFINITY);

        for triangle in &raw.triangles {
            if triangle_points(&raw.vertices, *triangle).is_none() {
                return Err("Mesh contains an out-of-range triangle index.".to_owned());
            }
            for &index in triangle {
                used[index as usize] = true;
                bounds_min = bounds_min.min(raw.vertices[index as usize]);
                bounds_max = bounds_max.max(raw.vertices[index as usize]);
            }
        }

        for &index in raw.lines.iter().flatten() {
            let Some(&point) = raw.vertices.get(index as usize) else {
                return Err("Mesh contains an out-of-range line index.".to_owned());
            };
            used[index as usize] = true;
            bounds_min = bounds_min.min(point);
            bounds_max = bounds_max.max(point);
        }

        if !bounds_min.is_finite() || !bounds_max.is_finite() {
            return Err("The file does not contain any valid mesh geometry.".to_owned());
        }

        let painted = raw.painting.is_some();
        let (mut vertices, corners) = if painted {
            // Without light, the vertices can stay the same.
            let vertices = raw.vertices.iter().map(|point| Vertex {
                position: point.to_array(),
                normal: [0.0, 0.0, 1.0],
            });
            (vertices.collect(), raw.triangles.clone())
        } else {
            shade_corners(&raw)
        };
        let triangle_count = raw.triangles.len();
        let mut indices = Vec::with_capacity(triangle_count * 9 + 128);
        for triangle in &corners {
            indices.extend_from_slice(triangle);
        }
        for triangle in &corners {
            indices.extend_from_slice(&[
                triangle[0],
                triangle[1],
                triangle[1],
                triangle[2],
                triangle[2],
                triangle[0],
            ]);
        }
        let mesh_edge_index_count = triangle_count * 6;
        let mut line_vertices = HashMap::new();
        for &index in raw.lines.iter().flatten() {
            if painted {
                indices.push(index);
                continue;
            }
            indices.push(*line_vertices.entry(index).or_insert_with(|| {
                vertices.push(Vertex {
                    position: raw.vertices[index as usize].to_array(),
                    normal: [0.0, 0.0, 1.0],
                });
                vertices.len() as u32 - 1
            }));
        }
        let line_index_count = raw.lines.len() * 2;
        let grid_start = indices.len();
        indices.extend(build_grid(bounds_min, bounds_max, &mut vertices));
        let grid_index_count = indices.len() - grid_start;
        let (paints, background) = match raw.painting {
            Some(mut painting) => {
                painting.paints.resize(vertices.len(), Paint::default());
                (painting.paints, Some(painting.background))
            }
            None => (Vec::new(), None),
        };

        let bounds = Bounds {
            min: bounds_min,
            max: bounds_max,
        };

        Ok(Self {
            id,
            vertices,
            indices,
            model_vertex_count: used.into_iter().filter(|value| *value).count(),
            model_triangle_count: triangle_count,
            mesh_edge_index_count,
            line_index_count,
            grid_index_count,
            bounds,
            paints,
            background,
        })
    }

    pub fn triangle_index_count(&self) -> usize {
        self.model_triangle_count * 3
    }

    pub fn edge_index_start(&self) -> usize {
        self.triangle_index_count()
    }

    pub fn line_index_start(&self) -> usize {
        self.edge_index_start() + self.mesh_edge_index_count
    }

    pub fn grid_index_start(&self) -> usize {
        self.line_index_start() + self.line_index_count
    }

    /// Whether this is a 2D drawing, which is best viewed from above.
    pub fn is_flat_drawing(&self) -> bool {
        let size = self.bounds.size();
        self.background.is_some()
            || self.model_triangle_count == 0 && size.z <= size.x.max(size.y) * 1.0e-3
    }
}

/// Gives every triangle corner a normal that is only smoothed over neighbours
/// at a small angle, so that curved surfaces look smooth and edges stay sharp.
fn shade_corners(raw: &RawMesh) -> (Vec<Vertex>, Vec<[u32; 3]>) {
    /// Cosine of 35 degrees.
    const SMOOTH_COS: f32 = 0.819;
    /// Comparing all pairs around a vertex takes too long above this.
    const MAX_NEIGHBOURS: usize = 1024;

    // The triangles around every vertex, as ranges of one list.
    let mut starts = vec![0usize; raw.vertices.len() + 1];
    for &index in raw.triangles.iter().flatten() {
        starts[index as usize + 1] += 1;
    }
    for index in 1..starts.len() {
        starts[index] += starts[index - 1];
    }
    let mut next = starts.clone();
    // The face normal, and its weight: the angle of the triangle at the vertex.
    let mut around = vec![(Vec3::ZERO, 0.0f32); raw.triangles.len() * 3];
    let mut faces = Vec::with_capacity(raw.triangles.len());
    for triangle in &raw.triangles {
        let points = triangle.map(|index| raw.vertices[index as usize]);
        let [a, b, c] = points.map(|point| point.as_dvec3());
        let normal = (b - a).cross(c - a).normalize_or_zero().as_vec3();
        faces.push(normal);
        for corner in 0..3 {
            let point = points[corner];
            let to_next = (points[(corner + 1) % 3] - point).normalize_or_zero();
            let to_last = (points[(corner + 2) % 3] - point).normalize_or_zero();
            let angle = to_next.dot(to_last).clamp(-1.0, 1.0).acos();
            let slot = &mut next[triangle[corner] as usize];
            around[*slot] = (normal, angle);
            *slot += 1;
        }
    }

    let mut vertices: Vec<Vertex> = Vec::with_capacity(raw.vertices.len());
    let mut lookup: HashMap<(u32, [i16; 3]), u32> = HashMap::with_capacity(raw.vertices.len());
    let corners = raw
        .triangles
        .iter()
        .zip(&faces)
        .map(|(triangle, &face)| {
            triangle.map(|index| {
                let neighbours = &around[starts[index as usize]..starts[index as usize + 1]];
                let mut normal = face;
                if neighbours.len() <= MAX_NEIGHBOURS {
                    normal = neighbours
                        .iter()
                        .filter(|(other, _)| other.dot(face) >= SMOOTH_COS)
                        .map(|(other, weight)| *other * *weight)
                        .sum::<Vec3>()
                        .normalize_or(face);
                }
                let normal = normal.normalize_or(Vec3::Z);
                let key = (normal * 10_000.0)
                    .round()
                    .to_array()
                    .map(|value| value as i16);
                *lookup.entry((index, key)).or_insert_with(|| {
                    vertices.push(Vertex {
                        position: raw.vertices[index as usize].to_array(),
                        normal: normal.to_array(),
                    });
                    vertices.len() as u32 - 1
                })
            })
        })
        .collect();
    (vertices, corners)
}

fn triangle_points(vertices: &[Vec3], triangle: [u32; 3]) -> Option<[Vec3; 3]> {
    Some([
        *vertices.get(triangle[0] as usize)?,
        *vertices.get(triangle[1] as usize)?,
        *vertices.get(triangle[2] as usize)?,
    ])
}

fn build_grid(min: Vec3, max: Vec3, vertices: &mut Vec<Vertex>) -> Vec<u32> {
    let size = max - min;
    let span = size.x.max(size.y).max(size.z).max(1.0e-3);
    let spacing = nice_step(span / 10.0);
    let margin = spacing;
    let i0 = ((min.x - margin) / spacing).floor() as i64;
    let i1 = ((max.x + margin) / spacing).ceil() as i64;
    let j0 = ((min.y - margin) / spacing).floor() as i64;
    let j1 = ((max.y + margin) / spacing).ceil() as i64;
    if i1.saturating_sub(i0) > 512 || j1.saturating_sub(j0) > 512 {
        return Vec::new();
    }

    let z = min.z - span * 0.002;
    let min_x = i0 as f32 * spacing;
    let max_x = i1 as f32 * spacing;
    let min_y = j0 as f32 * spacing;
    let max_y = j1 as f32 * spacing;

    let base = vertices.len() as u32;
    let mut count = 0u32;
    let mut indices = Vec::new();

    for i in i0..=i1 {
        let x = i as f32 * spacing;
        let start = base + count;
        vertices.push(Vertex {
            position: [x, min_y, z],
            normal: [0.0, 0.0, 1.0],
        });
        vertices.push(Vertex {
            position: [x, max_y, z],
            normal: [0.0, 0.0, 1.0],
        });
        indices.push(start);
        indices.push(start + 1);
        count += 2;
    }
    for j in j0..=j1 {
        let y = j as f32 * spacing;
        let start = base + count;
        vertices.push(Vertex {
            position: [min_x, y, z],
            normal: [0.0, 0.0, 1.0],
        });
        vertices.push(Vertex {
            position: [max_x, y, z],
            normal: [0.0, 0.0, 1.0],
        });
        indices.push(start);
        indices.push(start + 1);
        count += 2;
    }
    indices
}

fn nice_step(raw: f32) -> f32 {
    if !raw.is_finite() || raw <= 0.0 {
        return 1.0;
    }
    let exponent = raw.log10().floor();
    let base = 10.0f32.powf(exponent);
    let fraction = raw / base;
    let nice = if fraction <= 1.0 {
        1.0
    } else if fraction <= 2.0 {
        2.0
    } else if fraction <= 5.0 {
        5.0
    } else {
        10.0
    };
    nice * base
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_normals_bounds_and_indices() {
        let raw = RawMesh {
            vertices: vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            triangles: vec![[0, 1, 2]],
            ..Default::default()
        };
        let mesh = RenderMesh::from_raw(1, raw).unwrap();
        assert_eq!(mesh.model_triangle_count, 1);
        assert_eq!(mesh.model_vertex_count, 3);
        assert_eq!(mesh.mesh_edge_index_count, 6);
        assert!(mesh.grid_index_count > 0);
        assert_eq!(mesh.vertices[0].normal, [0.0, 0.0, 1.0]);
        assert_eq!(mesh.bounds.min, Vec3::ZERO);
        assert_eq!(mesh.bounds.max, Vec3::new(1.0, 1.0, 0.0));
        assert_eq!(&mesh.indices[..3], &[0, 1, 2]);
        assert_eq!(&mesh.indices[3..9], &[0, 1, 1, 2, 2, 0]);
        assert_eq!(mesh.edge_index_start(), 3);
        assert_eq!(mesh.grid_index_start(), 9);
    }

    /// The sides of a prism around the z axis, with triangles for both ends.
    fn prism(sides: u32) -> RenderMesh {
        let point = |side: u32, z: f32| {
            let angle = (side % sides) as f32 / sides as f32 * std::f32::consts::TAU;
            Vec3::new(angle.cos(), angle.sin(), z)
        };
        let mut welder = MeshWelder::new();
        for side in 0..sides {
            let (a, b) = (point(side, 0.0), point(side + 1, 0.0));
            let (c, d) = (point(side, 9.0), point(side + 1, 9.0));
            for triangle in [
                [a, b, d],
                [a, d, c],
                [Vec3::ZERO, b, a],
                [c, d, Vec3::Z * 9.0],
            ] {
                welder.add_triangle(triangle).unwrap();
            }
        }
        RenderMesh::from_raw(1, welder.finish()).unwrap()
    }

    fn model_normals(mesh: &RenderMesh) -> Vec<(Vec3, Vec3)> {
        mesh.indices[..mesh.triangle_index_count()]
            .iter()
            .map(|index| mesh.vertices[*index as usize])
            .map(|v| (Vec3::from(v.position), Vec3::from(v.normal)))
            .collect()
    }

    #[test]
    fn keeps_edges_sharp() {
        let mesh = prism(4);
        assert_eq!(mesh.model_vertex_count, 10);
        for corners in model_normals(&mesh).chunks(3) {
            let [(a, _), (b, _), (c, _)] = corners[..] else {
                unreachable!()
            };
            let face = (b - a).cross(c - a).normalize();
            assert!(corners.iter().all(|(_, n)| n.dot(face) > 0.9999));
        }
    }

    #[test]
    fn smooths_curved_surfaces_up_to_their_edges() {
        for (position, normal) in model_normals(&prism(48)) {
            let radial = position.truncate().extend(0.0);
            let flat = normal.z.abs() > 0.9999;
            assert!(flat || normal.dot(radial) > 0.9999, "{position} {normal}");
        }
    }

    #[test]
    fn rejects_empty_meshes() {
        assert!(RenderMesh::from_raw(1, RawMesh::default()).is_err());
    }

    #[test]
    fn accepts_line_only_drawings() {
        let mut welder = MeshWelder::new();
        welder.add_line([Vec3::ZERO, Vec3::X]).unwrap();
        welder
            .add_line([Vec3::X, Vec3::new(1.0, 2.0, 0.0)])
            .unwrap();
        let mesh = RenderMesh::from_raw(1, welder.finish()).unwrap();
        assert_eq!(mesh.model_triangle_count, 0);
        assert_eq!(mesh.model_vertex_count, 3);
        assert_eq!(mesh.bounds.max, Vec3::new(1.0, 2.0, 0.0));
        assert_eq!(&mesh.indices[..4], &[0, 1, 1, 2]);
        assert_eq!(mesh.grid_index_start(), 4);
        assert!(mesh.is_flat_drawing());
    }

    #[test]
    fn keeps_the_paint_of_drawings() {
        let paint = |red, layer| Paint {
            color: [red, 0, 0, 255],
            layer,
        };
        let paints = vec![paint(1, 0.5), paint(2, 0.5), paint(3, 0.5)];
        let raw = RawMesh {
            vertices: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            triangles: vec![[0, 1, 2]],
            lines: vec![[2, 0]],
            painting: Some(Painting {
                background: [9, 8, 7],
                paints: paints.clone(),
            }),
        };
        let mesh = RenderMesh::from_raw(1, raw).unwrap();
        assert!(mesh.is_flat_drawing());
        assert_eq!(mesh.background, Some([9, 8, 7]));
        assert_eq!(mesh.indices[mesh.line_index_start()..][..2], [2, 0]);
        // The grid is behind everything.
        assert_eq!(mesh.paints.len(), mesh.vertices.len());
        assert_eq!(mesh.paints[..3], paints);
        assert!(mesh.paints[3..].iter().all(|paint| paint.layer == 0.0));
    }

    #[test]
    fn welder_deduplicates_shared_vertices() {
        let mut welder = MeshWelder::new();
        welder.add_triangle([Vec3::ZERO, Vec3::X, Vec3::Y]).unwrap();
        welder
            .add_triangle([Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y])
            .unwrap();
        let raw = welder.finish();
        assert_eq!(raw.vertices.len(), 4);
        assert_eq!(raw.triangles.len(), 2);
    }
}
