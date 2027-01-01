//! Triangulation of trimmed parametric surface patches.
//!
//! A patch is described by an outer loop and optional holes. Every loop vertex
//! carries both its surface parameters and its exact 3D position, so faces that
//! share an edge also share its vertices. The polygon is ear-clipped and, for
//! curved surfaces, improved with Delaunay flips and refined with interior
//! points until the triangles follow the surface.

use glam::{DVec2, DVec3};
use std::cmp::Reverse;
use std::collections::{BTreeSet, BinaryHeap, HashMap, HashSet, VecDeque};

/// Largest allowed ratio between chord deviation and chord length (about a
/// 7.5° arc).
const CHORD_RATIO: f64 = 0.017;
/// Deviations below this fraction of the patch size are ignored.
const MIN_DEVIATION: f64 = 5.0e-4;
/// Cosine of the largest angle between the normals at the ends of an edge.
const MAX_TURN_COS: f64 = 0.985;
const MAX_REFINEMENT_POINTS: usize = 50_000;

#[derive(Clone, Copy, Debug)]
pub struct LoopPoint {
    pub uv: DVec2,
    pub pos: DVec3,
}

pub type Evaluator<'a> = &'a dyn Fn(DVec2) -> Option<DVec3>;

/// Returns whether the chord between two surface points strays too far from the
/// surface along the straight parameter-space line connecting them. `slack` is
/// the distance of the end points themselves from the surface: edge curves may
/// be approximations, and refinement cannot remove that error.
pub fn needs_split(a: LoopPoint, b: LoopPoint, size: f64, slack: f64, eval: Evaluator<'_>) -> bool {
    let chord = b.pos - a.pos;
    let length = chord.length();
    let ignored = size * MIN_DEVIATION + slack;
    let deviation = [0.25, 0.5, 0.75]
        .into_iter()
        .filter_map(|t| {
            let offset = eval(a.uv.lerp(b.uv, t))? - a.pos;
            let along = if length > 0.0 {
                (offset.dot(chord) / (length * length)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            Some((offset - chord * along).length())
        })
        .fold(0.0, f64::max);
    if deviation > (length * CHORD_RATIO).max(size * MIN_DEVIATION) + slack {
        return true;
    }
    // A chord along a narrow curved strip is long compared to its deviation,
    // but may still cut off most of the curve.
    deviation > ignored && turns(a.uv, b.uv, eval)
}

/// Whether the surface normals of two points differ clearly.
fn turns(a: DVec2, b: DVec2, eval: Evaluator<'_>) -> bool {
    let step = (b - a) * 1.0e-3;
    let normal = |uv: DVec2, step: DVec2| {
        let point = eval(uv)?;
        let along = eval(uv + step)? - point;
        let across = eval(uv + step.perp())? - point;
        along.cross(across).try_normalize()
    };
    match (normal(a, step), normal(b, step)) {
        (Some(first), Some(second)) => first.dot(second) < MAX_TURN_COS,
        _ => false,
    }
}

pub fn signed_area(points: &[LoopPoint]) -> f64 {
    let mut area = 0.0;
    for (index, point) in points.iter().enumerate() {
        area += point.uv.perp_dot(points[(index + 1) % points.len()].uv);
    }
    area * 0.5
}

pub fn contains(polygon: &[LoopPoint], point: DVec2) -> bool {
    let mut inside = false;
    for (index, current) in polygon.iter().enumerate() {
        let a = current.uv;
        let b = polygon[(index + 1) % polygon.len()].uv;
        if (a.y > point.y) != (b.y > point.y)
            && point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x
        {
            inside = !inside;
        }
    }
    inside
}

/// Triangulates a counter-clockwise outer loop with clockwise holes. `scale`
/// converts parameters to approximate lengths. `eval` is only supplied for
/// curved surfaces.
pub fn triangulate(
    outer: &[LoopPoint],
    holes: &[Vec<LoopPoint>],
    scale: DVec2,
    eval: Option<Evaluator<'_>>,
) -> Vec<[DVec3; 3]> {
    let mut points: Vec<LoopPoint> = Vec::new();
    let mut fixed = HashSet::new();
    let mut add_loop = |source: &[LoopPoint]| -> Vec<usize> {
        let start = points.len();
        points.extend(source.iter().map(|point| LoopPoint {
            uv: point.uv * scale,
            pos: point.pos,
        }));
        let ids: Vec<usize> = (start..points.len()).collect();
        for (index, &id) in ids.iter().enumerate() {
            fixed.insert(edge_key(id, ids[(index + 1) % ids.len()]));
        }
        ids
    };
    let ring = add_loop(outer);
    let holes: Vec<Vec<usize>> = holes
        .iter()
        .filter(|hole| hole.len() >= 3)
        .map(|hole| add_loop(hole))
        .collect();
    if ring.len() < 3 {
        return Vec::new();
    }

    let ring = bridge_holes(&points, ring, holes);
    let triangles = ear_clip(&points, &ring);
    let Some(eval) = eval else {
        return triangles
            .into_iter()
            .map(|triangle| triangle.map(|id| points[id].pos))
            .collect();
    };

    let (min, max) = points.iter().fold(
        (DVec3::INFINITY, DVec3::NEG_INFINITY),
        |(min, max), point| (min.min(point.pos), max.max(point.pos)),
    );
    let scaled_eval = |uv: DVec2| eval(uv / scale);
    let mut mesh = PatchMesh::new(points, triangles, fixed);
    mesh.refine((max - min).length(), &scaled_eval);
    mesh.triangles
        .iter()
        .map(|triangle| triangle.map(|id| mesh.points[id].pos))
        .collect()
}

fn edge_key(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

fn cross(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    (b - a).perp_dot(c - a)
}

fn segments_cross(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let on_segment = |p: DVec2, q: DVec2, r: DVec2| {
        r.x >= p.x.min(q.x) && r.x <= p.x.max(q.x) && r.y >= p.y.min(q.y) && r.y <= p.y.max(q.y)
    };
    let (o1, o2) = (cross(a, b, c), cross(a, b, d));
    let (o3, o4) = (cross(c, d, a), cross(c, d, b));
    if ((o1 > 0.0) != (o2 > 0.0)) && ((o3 > 0.0) != (o4 > 0.0)) {
        return true;
    }
    (o1 == 0.0 && on_segment(a, b, c))
        || (o2 == 0.0 && on_segment(a, b, d))
        || (o3 == 0.0 && on_segment(c, d, a))
        || (o4 == 0.0 && on_segment(c, d, b))
}

/// Connects every hole to the outer ring with a pair of coincident edges.
fn bridge_holes(
    points: &[LoopPoint],
    mut ring: Vec<usize>,
    mut holes: Vec<Vec<usize>>,
) -> Vec<usize> {
    let uv = |id: usize| points[id].uv;
    let rightmost = |hole: &[usize]| {
        (0..hole.len())
            .max_by(|&a, &b| uv(hole[a]).x.total_cmp(&uv(hole[b]).x))
            .unwrap_or(0)
    };
    // Processing the leftmost hole last keeps already merged holes reachable.
    holes.sort_by(|a, b| uv(a[rightmost(a)]).x.total_cmp(&uv(b[rightmost(b)]).x));
    while let Some(hole) = holes.pop() {
        // Bridges along an edge fold the polygon. Rounding can hide that from
        // the test for crossing edges.
        let touches = |from: usize, to: usize| {
            let (p, side) = (uv(from), uv(to) - uv(from));
            let length = side.length_squared();
            let ids = ring.iter().chain(holes.iter().flatten()).chain(&hole);
            ids.copied().any(|id| {
                let offset = uv(id) - p;
                let along = offset.dot(side);
                side.perp_dot(offset).abs() <= length * 1.0e-9
                    && along > length * 1.0e-9
                    && along < length * (1.0 - 1.0e-9)
            })
        };
        let blocked = |from: usize, to: usize| {
            let (p, q) = (uv(from), uv(to));
            let ring_edges = (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()]));
            let hole_edges = holes
                .iter()
                .chain(std::iter::once(&hole))
                .flat_map(|loop_ids| {
                    (0..loop_ids.len()).map(|i| (loop_ids[i], loop_ids[(i + 1) % loop_ids.len()]))
                });
            ring_edges.chain(hole_edges).any(|(a, b)| {
                a != from && b != from && a != to && b != to && segments_cross(p, q, uv(a), uv(b))
            })
        };
        let in_cone = |position: usize, target: DVec2| {
            let current = uv(ring[position]);
            let previous = uv(ring[(position + ring.len() - 1) % ring.len()]);
            let next = uv(ring[(position + 1) % ring.len()]);
            let after_next = cross(current, next, target) > 0.0;
            let before_previous = cross(current, target, previous) > 0.0;
            if cross(previous, current, next) >= 0.0 {
                after_next && before_previous
            } else {
                after_next || before_previous
            }
        };

        let first = rightmost(&hole);
        let find_bridge = |start: usize, strict: bool| {
            let target = uv(hole[start]);
            // The nearest corners first. Usually only a few of them are needed,
            // so sorting them all would be slow. Distances are never negative,
            // and then their bits have the same order.
            let distance = |id: usize| uv(id).distance_squared(target).to_bits();
            let mut order: BinaryHeap<_> = (0..ring.len())
                .map(|position| Reverse((distance(ring[position]), position)))
                .collect();
            std::iter::from_fn(|| order.pop())
                .map(|Reverse((_, position))| position)
                .find(|&position| {
                    in_cone(position, target)
                        && !(strict && touches(hole[start], ring[position]))
                        && !blocked(hole[start], ring[position])
                })
                .map(|position| (position, start))
        };
        let bridge = [true, false].into_iter().find_map(|strict| {
            (0..hole.len()).find_map(|offset| find_bridge((first + offset) % hole.len(), strict))
        });
        let Some((position, start)) = bridge else {
            continue;
        };
        let mut merged = Vec::with_capacity(ring.len() + hole.len() + 2);
        merged.extend_from_slice(&ring[..=position]);
        merged.extend((0..=hole.len()).map(|offset| hole[(start + offset) % hole.len()]));
        merged.extend_from_slice(&ring[position..]);
        ring = merged;
    }
    ring
}

fn ear_clip(points: &[LoopPoint], ring: &[usize]) -> Vec<[usize; 3]> {
    let count = ring.len();
    let uv = |position: usize| points[ring[position]].uv;
    let (min, max) = ring
        .iter()
        .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(min, max), &id| {
            (min.min(points[id].uv), max.max(points[id].uv))
        });
    let epsilon = (max - min).length_squared() * 1.0e-14;
    let mut next: Vec<usize> = (0..count).map(|i| (i + 1) % count).collect();
    let mut previous: Vec<usize> = (0..count).map(|i| (i + count - 1) % count).collect();
    let mut triangles = Vec::with_capacity(count);
    let mut remaining = count;
    let mut current = 0;

    let area = |position: usize, next: &[usize], previous: &[usize]| {
        cross(uv(previous[position]), uv(position), uv(next[position]))
    };
    // Reflex corners are the only ones that can lie inside an ear.
    let mut reflex: BTreeSet<usize> = (0..count)
        .filter(|&position| area(position, &next, &previous) <= epsilon)
        .collect();
    while remaining > 3 {
        let is_ear = |position: usize, next: &[usize], previous: &[usize]| {
            let (p, n) = (previous[position], next[position]);
            let (a, b, c) = (uv(p), uv(position), uv(n));
            let corners = [ring[p], ring[position], ring[n]];
            // Corners on the outline of the ear block it as well, also if they are
            // slightly outside due to rounding: cutting it would pinch the polygon.
            reflex.iter().all(|&other| {
                let q = uv(other);
                corners.contains(&ring[other])
                    || q == a
                    || q == b
                    || q == c
                    || cross(a, b, q) < -epsilon
                    || cross(b, c, q) < -epsilon
                    || cross(c, a, q) < -epsilon
            })
        };

        let mut chosen = None;
        let mut widest = (f64::NEG_INFINITY, current);
        let mut position = current;
        for _ in 0..remaining {
            let corner = area(position, &next, &previous);
            if corner > widest.0 {
                widest = (corner, position);
            }
            if corner > epsilon && is_ear(position, &next, &previous) {
                chosen = Some(position);
                break;
            }
            position = next[position];
        }
        // Degenerate or slightly self-intersecting input: keep making progress.
        let ear = chosen.unwrap_or(widest.1);
        let (p, n) = (previous[ear], next[ear]);
        triangles.push([ring[p], ring[ear], ring[n]]);
        next[p] = n;
        previous[n] = p;
        reflex.remove(&ear);
        for changed in [p, n] {
            if area(changed, &next, &previous) <= epsilon {
                reflex.insert(changed);
            } else {
                reflex.remove(&changed);
            }
        }
        remaining -= 1;
        // Skipping a corner avoids building large fans around one vertex.
        current = next[n];
    }
    triangles.push([ring[previous[current]], ring[current], ring[next[current]]]);
    triangles.retain(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
    triangles
}

struct PatchMesh {
    points: Vec<LoopPoint>,
    /// Distance of every point from the surface.
    offsets: Vec<f64>,
    triangles: Vec<[usize; 3]>,
    /// Maps a directed edge to the triangle on its left.
    edges: HashMap<(usize, usize), usize>,
    fixed: HashSet<(usize, usize)>,
}

impl PatchMesh {
    fn new(
        points: Vec<LoopPoint>,
        triangles: Vec<[usize; 3]>,
        fixed: HashSet<(usize, usize)>,
    ) -> Self {
        let mut mesh = Self {
            points,
            offsets: Vec::new(),
            triangles: Vec::new(),
            edges: HashMap::new(),
            fixed,
        };
        for triangle in triangles {
            mesh.triangles.push(triangle);
            mesh.link(mesh.triangles.len() - 1);
        }
        mesh
    }

    fn link(&mut self, index: usize) {
        let [a, b, c] = self.triangles[index];
        for edge in [(a, b), (b, c), (c, a)] {
            self.edges.insert(edge, index);
        }
    }

    fn opposite(&self, a: usize, b: usize) -> Option<(usize, usize)> {
        let &index = self.edges.get(&(a, b))?;
        let apex = self.triangles[index]
            .into_iter()
            .find(|&id| id != a && id != b)?;
        Some((index, apex))
    }

    /// The two triangles around an interior edge and their apexes.
    fn quad(&self, a: usize, b: usize) -> Option<[(usize, usize); 2]> {
        if self.fixed.contains(&edge_key(a, b)) {
            return None;
        }
        let left = self.opposite(a, b)?;
        let right = self.opposite(b, a)?;
        (left.0 != right.0 && left.1 != right.1).then_some([left, right])
    }

    fn flip_to_delaunay(
        &mut self,
        mut stack: Vec<(usize, usize)>,
        changed: &mut Vec<(usize, usize)>,
    ) {
        let mut budget = 64 + stack.len() * 64;
        while let Some((a, b)) = stack.pop() {
            if budget == 0 {
                return;
            }
            budget -= 1;
            let Some([(left, c), (right, d)]) = self.quad(a, b) else {
                continue;
            };
            let [pa, pb, pc, pd] = [a, b, c, d].map(|id| self.points[id].uv);
            // Quads that are convex only through rounding must not be flipped.
            let flat = pc.distance_squared(pd) * 1.0e-9;
            if cross(pc, pa, pd) <= flat || cross(pd, pb, pc) <= flat {
                continue;
            }
            if self.edges.contains_key(&(c, d)) || self.edges.contains_key(&(d, c)) {
                continue;
            }
            // An apex on the edge itself has no circumcircle but must go, or the
            // edge would be split at that vertex over and over.
            let thin = pa.distance_squared(pb) * 1.0e-9;
            let degenerate = cross(pa, pb, pc) <= thin || cross(pb, pa, pd) <= thin;
            if !degenerate && !in_circle(pa, pb, pc, pd) {
                continue;
            }
            self.edges.remove(&(a, b));
            self.edges.remove(&(b, a));
            self.triangles[left] = [c, a, d];
            self.triangles[right] = [d, b, c];
            self.link(left);
            self.link(right);
            changed.push((c, d));
            stack.extend([(a, d), (d, b), (b, c), (c, a)]);
        }
    }

    fn refine(&mut self, size: f64, eval: Evaluator<'_>) {
        self.offsets = self
            .points
            .iter()
            .map(|point| eval(point.uv).map_or(0.0, |value| value.distance(point.pos)))
            .collect();
        // Hash order is random; sorting keeps the output reproducible.
        let mut all: Vec<(usize, usize)> =
            self.edges.keys().copied().filter(|e| e.0 < e.1).collect();
        all.sort_unstable();
        self.flip_to_delaunay(all, &mut Vec::new());

        let mut initial: Vec<(usize, usize)> =
            self.edges.keys().copied().filter(|e| e.0 < e.1).collect();
        initial.sort_unstable();
        let mut queue = VecDeque::from(initial);
        let mut added = 0;
        // Bounds the total work even if flips keep requeuing edges.
        let mut budget = MAX_REFINEMENT_POINTS * 8;
        while let Some((a, b)) = queue.pop_front() {
            if added >= MAX_REFINEMENT_POINTS || budget == 0 {
                break;
            }
            budget -= 1;
            let Some([(left, c), (right, d)]) = self.quad(a, b) else {
                continue;
            };
            let (pa, pb) = (self.points[a], self.points[b]);
            let slack = self.offsets[a].max(self.offsets[b]);
            if !needs_split(pa, pb, size, slack, eval) {
                continue;
            }
            // Splitting next to a zero-area triangle would only duplicate its
            // apex. Repair the neighbourhood instead.
            let thin = pa.uv.distance_squared(pb.uv) * 1.0e-6;
            if cross(pa.uv, pb.uv, self.points[c].uv) <= thin
                || cross(pb.uv, pa.uv, self.points[d].uv) <= thin
            {
                let mut changed = Vec::new();
                self.flip_to_delaunay(vec![(b, c), (c, a), (a, d), (d, b), (a, b)], &mut changed);
                queue.extend(changed);
                continue;
            }
            let uv = (pa.uv + pb.uv) * 0.5;
            let Some(pos) = eval(uv).filter(|pos| pos.is_finite()) else {
                continue;
            };
            let m = self.points.len();
            self.points.push(LoopPoint { uv, pos });
            self.offsets.push(0.0);
            added += 1;
            self.edges.remove(&(a, b));
            self.edges.remove(&(b, a));
            self.triangles[left] = [a, m, c];
            self.triangles[right] = [b, m, d];
            self.triangles.push([m, b, c]);
            self.triangles.push([m, a, d]);
            let count = self.triangles.len();
            for index in [left, right, count - 2, count - 1] {
                self.link(index);
            }
            let mut changed = vec![(a, m), (m, b), (m, c), (m, d)];
            self.flip_to_delaunay(vec![(b, c), (c, a), (a, d), (d, b)], &mut changed);
            queue.extend(changed);
        }
    }
}

/// Whether `d` lies strictly inside the circumcircle of the CCW triangle `abc`.
fn in_circle(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let (a, b, c) = (a - d, b - d, c - d);
    let (la, lb, lc) = (a.length_squared(), b.length_squared(), c.length_squared());
    let det = la * b.perp_dot(c) + lb * c.perp_dot(a) + lc * a.perp_dot(b);
    let magnitude = la.max(lb).max(lc);
    det > magnitude * magnitude * 1.0e-10
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(points: &[(f64, f64)]) -> Vec<LoopPoint> {
        points
            .iter()
            .map(|&(x, y)| LoopPoint {
                uv: DVec2::new(x, y),
                pos: DVec3::new(x, y, 0.0),
            })
            .collect()
    }

    fn area(triangles: &[[DVec3; 3]]) -> f64 {
        triangles
            .iter()
            .map(|[a, b, c]| (*b - *a).cross(*c - *a).z * 0.5)
            .sum()
    }

    #[test]
    fn triangulates_square_with_two_holes() {
        let outer = flat(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
        let hole = |x: f64| flat(&[(x, 4.0), (x, 6.0), (x + 2.0, 6.0), (x + 2.0, 4.0)]);
        let triangles = triangulate(&outer, &[hole(2.0), hole(6.0)], DVec2::ONE, None);
        assert!((area(&triangles) - 92.0).abs() < 1.0e-9);
        assert!(triangles
            .iter()
            .all(|[a, b, c]| (*b - *a).cross(*c - *a).z >= 0.0));
    }

    #[test]
    fn keeps_concentric_holes_open() {
        // Chords of the outer circle touch the hole if it has half the radius.
        for count in [6, 12, 24, 48, 96] {
            for (radius, phase) in [(5.0, 0.0), (5.0, 0.03), (8.0, 0.0), (2.0, 0.0)] {
                for center in [0.0, 123.4] {
                    let circle = |radius: f64, step: f64, phase: f64| {
                        let points: Vec<_> = (0..count)
                            .map(|i| {
                                let angle = step * f64::from(i) * std::f64::consts::TAU
                                    / f64::from(count)
                                    + phase;
                                (center + radius * angle.cos(), radius * angle.sin())
                            })
                            .collect();
                        flat(&points)
                    };
                    let outer = circle(10.0, 1.0, 0.0);
                    let hole = circle(radius, -1.0, phase);
                    let triangles = triangulate(&outer, &[hole], DVec2::ONE, None);
                    assert!(
                        triangles
                            .iter()
                            .all(|[a, b, c]| (*b - *a).cross(*c - *a).z >= -1.0e-9),
                        "folded triangles: {count} points, radius {radius}, phase {phase}, center {center}"
                    );
                }
            }
        }
    }

    #[test]
    fn follows_the_curve_of_a_long_narrow_strip() {
        // The rounded edge of a plate: a quarter circle along a long line.
        let eval = |uv: DVec2| Some(DVec3::new(uv.x.cos(), uv.x.sin(), uv.y));
        let corners = [(0.0, 0.0), (1.5, 0.0), (1.5, 100.0), (0.0, 100.0)];
        let outer = corners.map(|(u, v)| LoopPoint {
            uv: DVec2::new(u, v),
            pos: DVec3::new(f64::cos(u), f64::sin(u), v),
        });
        let triangles = triangulate(&outer, &[], DVec2::ONE, Some(&eval));
        // The triangles in the middle must not cut through the curve.
        for [a, b, c] in triangles {
            let normal = (b - a).cross(c - a).normalize();
            let center = (a + b + c) / 3.0;
            let radial = DVec3::new(center.x, center.y, 0.0);
            if center.z > 10.0 && center.z < 90.0 {
                assert!(radial.length() > 0.95, "{center} is inside the curve");
                assert!(normal.dot(radial.normalize()) > 0.9);
            }
        }
    }

    #[test]
    fn refines_curved_patch() {
        // A quarter cylinder described only by its four corners.
        let eval = |uv: DVec2| Some(DVec3::new(uv.x.cos(), uv.x.sin(), uv.y));
        let outer: Vec<LoopPoint> = [(0.0, 0.0), (0.5, 0.0), (1.5, 0.0), (1.5, 1.0), (0.0, 1.0)]
            .into_iter()
            .map(|(u, v)| LoopPoint {
                uv: DVec2::new(u, v),
                pos: eval(DVec2::new(u, v)).unwrap(),
            })
            .collect();
        let triangles = triangulate(&outer, &[], DVec2::ONE, Some(&eval));
        assert!(triangles.len() > 3);
    }

    #[test]
    fn does_not_connect_a_hole_along_its_own_edge() {
        // A corner of the outline is in line with an edge of the slot.
        let point = |(u, v): (f64, f64)| LoopPoint {
            uv: DVec2::new(u, v),
            pos: DVec3::new(u, v, 0.0),
        };
        for noise in [0.0, 1.0e-15, -1.0e-15] {
            let outer = [
                (0.0, 0.0),
                (1.25, 0.0),
                (1.25, 6.5),
                (0.0, 6.5),
                (0.0, 4.5),
                (0.25, 4.5),
                (0.25, 3.5),
                (0.0, 3.5),
                (0.0, 2.0),
                (0.0, 1.0 + noise),
            ]
            .map(point);
            let hole = [(0.875, 1.0), (0.375, 1.0), (0.375, 5.5), (0.875, 5.5)];
            let triangles = triangulate(&outer, &[hole.map(point).to_vec()], DVec2::ONE, None);
            let area: f64 = triangles
                .iter()
                .map(|[a, b, c]| (*b - *a).cross(*c - *a).length() * 0.5)
                .sum();
            assert!((area - 5.625).abs() < 1.0e-9, "{area} with {noise}");
        }
    }
}
