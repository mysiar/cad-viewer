//! VRML (`.wrl`) loader for versions 1.0 and 2.0 (VRML97).
//!
//! In version 2.0, every shape is complete in itself and placed by the groups
//! around it. In version 1.0, the nodes of a file are instructions in order:
//! points and movements stay in effect for the nodes after them, up to the end
//! of the separator.

mod parser;
mod shape;

use crate::mesh::{MeshWelder, RawMesh};
use flate2::read::MultiGzDecoder;
use glam::{DMat4, DVec3, Vec3};
use parser::Node;
use shape::Triangle;
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::rc::Rc;

const MAX_BYTES: u64 = 1 << 30;
const MAX_DEPTH: usize = 128;
const MAX_FILES: usize = 1000;
const MAX_VISITS: usize = 10_000_000;
const MAX_TRIANGLES: usize = 50_000_000;
/// KiCad uses tenths of an inch.
const KICAD_UNIT: f64 = 2.54;
/// The unit of the format is metres, but most programs write millimetres. Only
/// models below this size are too small for that.
const SMALLEST_SIZE: f32 = 0.1;

/// Returns the model, and why parts may be missing.
pub fn parse(bytes: &[u8], base_dir: Option<&Path>) -> Result<(RawMesh, Option<String>), String> {
    if bytes.is_empty() {
        return Err("The VRML file is empty.".to_owned());
    }
    let text = decode(bytes)?;
    let old = is_old(&text)?;
    let root = parser::parse(&text)?;
    let mut scene = Scene {
        welder: MeshWelder::new(),
        files: Vec::new(),
        loaded: 1,
        visits: 0,
        damaged: false,
        missing: false,
    };
    let transform = DMat4::from_scale(DVec3::splat(unit(&text)));
    scene.file(&root, old, transform, base_dir, 0)?;

    let mut mesh = scene.welder.finish();
    let points = || mesh.vertices.iter().copied();
    if let (Some(low), Some(high)) = (points().reduce(Vec3::min), points().reduce(Vec3::max)) {
        if (high - low).max_element() < SMALLEST_SIZE {
            mesh.vertices.iter_mut().for_each(|point| *point *= 1000.0);
        }
    }
    let mut warnings = Vec::new();
    if scene.damaged {
        warnings.push("Some faces are invalid and were left out.");
    }
    if scene.missing {
        warnings.push("Some linked files could not be opened.");
    }
    if mesh.is_empty() {
        return Err(format!(
            "The VRML file does not contain any visible shapes. {}",
            warnings.join(" ")
        )
        .trim_end()
        .to_owned());
    }
    Ok((mesh, (!warnings.is_empty()).then(|| warnings.join(" "))))
}

/// The text of a file, which can be compressed.
fn decode(bytes: &[u8]) -> Result<String, String> {
    let mut unpacked = Vec::new();
    let bytes = if bytes.starts_with(&[0x1F, 0x8B]) {
        MultiGzDecoder::new(bytes)
            .take(MAX_BYTES)
            .read_to_end(&mut unpacked)
            .map_err(|_| "The compressed VRML file is damaged.".to_owned())?;
        &unpacked
    } else {
        bytes
    };
    // Invalid characters in names or comments should not prevent loading.
    Ok(String::from_utf8_lossy(bytes).into_owned())
}

/// Whether the file has version 1.0.
fn is_old(text: &str) -> Result<bool, String> {
    let header = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
    if header.starts_with("#VRML V1") {
        Ok(true)
    } else if header.starts_with("#VRML") || header.starts_with("#X3D") {
        Ok(false)
    } else {
        Err("The file is not a VRML model.".to_owned())
    }
}

/// Millimetres per unit. Files do not contain their unit, but models for KiCad
/// can be recognized by the comment of the program that writes most of them.
fn unit(text: &str) -> f64 {
    let comments = text.lines().take(10);
    let mut comments = comments.filter(|line| line.trim_start().starts_with('#'));
    if comments.any(|line| line.to_ascii_lowercase().contains("kicad stepup")) {
        KICAD_UNIT
    } else {
        1.0
    }
}

/// What applies to the following nodes in version 1.0.
#[derive(Clone)]
struct State {
    transform: DMat4,
    points: Rc<Vec<DVec3>>,
    clockwise: bool,
}

struct Scene {
    welder: MeshWelder,
    /// The linked files that are being read.
    files: Vec<PathBuf>,
    loaded: usize,
    visits: usize,
    damaged: bool,
    missing: bool,
}

impl Scene {
    fn file(
        &mut self,
        root: &Node,
        old: bool,
        transform: DMat4,
        base: Option<&Path>,
        depth: usize,
    ) -> Result<(), String> {
        if old {
            let mut state = State {
                transform,
                points: Rc::default(),
                clockwise: false,
            };
            return self.instructions(&root.children, &mut state, base, depth);
        }
        self.nodes(&root.children, transform, base, depth)
    }

    fn enter(&mut self, depth: usize) -> Result<(), String> {
        self.visits += 1;
        if depth > MAX_DEPTH || self.visits > MAX_VISITS {
            return Err("The VRML model is too complex.".to_owned());
        }
        Ok(())
    }

    fn nodes(
        &mut self,
        nodes: &[Rc<Node>],
        transform: DMat4,
        base: Option<&Path>,
        depth: usize,
    ) -> Result<(), String> {
        for node in nodes {
            self.enter(depth)?;
            let children = match node.kind.as_str() {
                "Shape" => {
                    for geometry in node.nodes("geometry") {
                        self.geometry(geometry, transform)?;
                    }
                    continue;
                }
                "Transform" => {
                    let transform = transform * placement(node, "scale");
                    self.nodes(node.nodes("children"), transform, base, depth + 1)?;
                    continue;
                }
                "Inline" => {
                    self.link(node.words("url"), transform, base, depth)?;
                    continue;
                }
                "Group" | "Anchor" | "Billboard" | "Collision" => node.nodes("children"),
                "Switch" => {
                    let choices = node.nodes("choice");
                    chosen(choices, node.number("whichChoice", -1.0))
                }
                // The first level has the most details.
                "LOD" => chosen(node.nodes("level"), 0.0),
                _ => continue,
            };
            self.nodes(children, transform, base, depth + 1)?;
        }
        Ok(())
    }

    fn instructions(
        &mut self,
        nodes: &[Rc<Node>],
        state: &mut State,
        base: Option<&Path>,
        depth: usize,
    ) -> Result<(), String> {
        for node in nodes {
            self.enter(depth)?;
            let children = &node.children[..];
            let movement = match node.kind.as_str() {
                "Separator" | "WWWAnchor" => {
                    self.instructions(children, &mut state.clone(), base, depth + 1)?;
                    continue;
                }
                "LOD" => {
                    let level = chosen(children, 0.0);
                    self.instructions(level, &mut state.clone(), base, depth + 1)?;
                    continue;
                }
                "TransformSeparator" => {
                    let transform = state.transform;
                    self.instructions(children, state, base, depth + 1)?;
                    state.transform = transform;
                    continue;
                }
                "Group" => {
                    self.instructions(children, state, base, depth + 1)?;
                    continue;
                }
                "Switch" => {
                    let which = node.number("whichChild", -1.0);
                    let children = if which == -3.0 {
                        children
                    } else {
                        chosen(children, which)
                    };
                    self.instructions(children, state, base, depth + 1)?;
                    continue;
                }
                "WWWInline" => {
                    self.link(node.words("name"), state.transform, base, depth)?;
                    continue;
                }
                "Coordinate3" => {
                    state.points = Rc::new(shape::points(node.numbers("point")));
                    continue;
                }
                "ShapeHints" => {
                    let order = node.words("vertexOrdering").first();
                    state.clockwise = order.is_some_and(|word| word == "CLOCKWISE");
                    continue;
                }
                "Transform" => placement(node, "scaleFactor"),
                "Translation" => {
                    DMat4::from_translation(node.vector("translation", [0.0; 3]).into())
                }
                "Rotation" => DMat4::from_quat(shape::rotation(
                    node.vector("rotation", [0.0, 0.0, 1.0, 0.0]),
                )),
                "Scale" => DMat4::from_scale(node.vector("scaleFactor", [1.0; 3]).into()),
                "MatrixTransform" => {
                    DMat4::from_cols_array(&node.vector("matrix", DMat4::IDENTITY.to_cols_array()))
                }
                _ => {
                    self.old_geometry(node, state)?;
                    continue;
                }
            };
            state.transform *= movement;
        }
        Ok(())
    }

    fn geometry(&mut self, node: &Node, transform: DMat4) -> Result<(), String> {
        let points = || {
            let coordinates = node.nodes("coord").first();
            coordinates.map_or(Vec::new(), |coord| shape::points(coord.numbers("point")))
        };
        let size = |field: &str, default: f64| node.number(field, default);
        let triangles = match node.kind.as_str() {
            "Box" => shape::cuboid(node.vector("size", [2.0; 3]).into()),
            "Sphere" => shape::sphere(size("radius", 1.0)),
            "Cylinder" => shape::cylinder(
                [size("radius", 1.0); 2],
                size("height", 2.0),
                ["bottom", "side", "top"].map(|part| node.flag(part, true)),
            ),
            "Cone" => shape::cylinder(
                [size("bottomRadius", 1.0), 0.0],
                size("height", 2.0),
                [node.flag("bottom", true), node.flag("side", true), false],
            ),
            "IndexedFaceSet" => {
                let (triangles, complete) = shape::faces(&points(), node.numbers("coordIndex"));
                self.damaged |= !complete;
                triangles
            }
            "IndexedLineSet" => {
                let (lines, complete) = shape::lines(&points(), node.numbers("coordIndex"));
                self.damaged |= !complete;
                return self.add_lines(&lines, transform);
            }
            "ElevationGrid" => shape::elevation_grid(node),
            "Extrusion" => shape::extrusion(node),
            _ => return Ok(()),
        };
        self.add(&triangles, transform, !node.flag("ccw", true))
    }

    fn old_geometry(&mut self, node: &Node, state: &State) -> Result<(), String> {
        let size = |field: &str, default: f64| node.number(field, default);
        let parts = |names: [&str; 3]| {
            let words = node.words("parts");
            let all = words.is_empty() || words.iter().any(|word| word == "ALL");
            names.map(|name| all || words.iter().any(|word| word == name))
        };
        let mut clockwise = false;
        let triangles = match node.kind.as_str() {
            "Cube" => shape::cuboid(DVec3::new(
                size("width", 2.0),
                size("height", 2.0),
                size("depth", 2.0),
            )),
            "Sphere" => shape::sphere(size("radius", 1.0)),
            "Cylinder" => shape::cylinder(
                [size("radius", 1.0); 2],
                size("height", 2.0),
                parts(["BOTTOM", "SIDES", "TOP"]),
            ),
            "Cone" => shape::cylinder(
                [size("bottomRadius", 1.0), 0.0],
                size("height", 2.0),
                parts(["BOTTOM", "SIDES", ""]),
            ),
            "IndexedFaceSet" => {
                let (triangles, complete) = shape::faces(&state.points, node.numbers("coordIndex"));
                self.damaged |= !complete;
                clockwise = state.clockwise;
                triangles
            }
            "IndexedLineSet" => {
                let (lines, complete) = shape::lines(&state.points, node.numbers("coordIndex"));
                self.damaged |= !complete;
                return self.add_lines(&lines, state.transform);
            }
            _ => return Ok(()),
        };
        self.add(&triangles, state.transform, clockwise)
    }

    /// Shows a linked file if it is next to this one.
    fn link(
        &mut self,
        urls: &[String],
        transform: DMat4,
        base: Option<&Path>,
        depth: usize,
    ) -> Result<(), String> {
        let Some(path) = urls.iter().find_map(|url| local_file(url, base?)) else {
            self.missing |= !urls.is_empty();
            return Ok(());
        };
        if self.files.contains(&path) || self.loaded >= MAX_FILES {
            self.missing = true;
            return Ok(());
        }
        self.loaded += 1;
        let text = std::fs::read(&path).map_err(|error| error.to_string());
        let text = text.and_then(|bytes| decode(&bytes));
        let contents = text.and_then(|text| Ok((is_old(&text)?, parser::parse(&text)?)));
        let Ok((old, root)) = contents else {
            self.missing = true;
            return Ok(());
        };
        let base = path.parent().map(Path::to_owned);
        self.files.push(path);
        self.file(&root, old, transform, base.as_deref(), depth + 1)?;
        self.files.pop();
        Ok(())
    }

    fn add(
        &mut self,
        triangles: &[Triangle],
        transform: DMat4,
        clockwise: bool,
    ) -> Result<(), String> {
        if self.welder.triangle_count() + triangles.len() > MAX_TRIANGLES {
            return Err("The VRML model is too large.".to_owned());
        }
        let flipped = clockwise != (transform.determinant() < 0.0);
        for triangle in triangles {
            let [a, b, c] = triangle.map(|point| transform.transform_point3(point).as_vec3());
            if a != b && b != c && c != a {
                let triangle = if flipped { [a, c, b] } else { [a, b, c] };
                self.welder.add_triangle(triangle)?;
            }
        }
        Ok(())
    }

    fn add_lines(&mut self, lines: &[[DVec3; 2]], transform: DMat4) -> Result<(), String> {
        for line in lines {
            let [a, b] = line.map(|point| transform.transform_point3(point).as_vec3());
            if a != b {
                self.welder.add_line([a, b])?;
            }
        }
        Ok(())
    }
}

/// The node with an index, if there is one.
fn chosen(nodes: &[Rc<Node>], index: f64) -> &[Rc<Node>] {
    if index < 0.0 {
        return &[];
    }
    let index = index as usize;
    nodes.get(index..=index).unwrap_or_default()
}

fn placement(node: &Node, scale: &str) -> DMat4 {
    let axis = [0.0, 0.0, 1.0, 0.0];
    let move_by = DMat4::from_translation;
    let center = DVec3::from(node.vector("center", [0.0; 3]));
    let turn = shape::rotation(node.vector("rotation", axis));
    let stretch = shape::rotation(node.vector("scaleOrientation", axis));
    move_by(DVec3::from(node.vector("translation", [0.0; 3])) + center)
        * DMat4::from_quat(turn * stretch)
        * DMat4::from_scale(node.vector(scale, [1.0; 3]).into())
        * DMat4::from_quat(stretch.inverse())
        * move_by(-center)
}

/// The path of a link that stays in the folder of the model.
fn local_file(url: &str, base: &Path) -> Option<PathBuf> {
    let relative = Path::new(url);
    let inside = relative
        .components()
        .all(|part| matches!(part, Component::Normal(_) | Component::CurDir));
    let path = base.join(relative);
    (inside && path.is_file()).then_some(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn load(text: &str) -> RawMesh {
        let (mesh, warning) = parse(text.as_bytes(), None).unwrap();
        assert_eq!(warning, None);
        mesh
    }

    fn new(text: &str) -> RawMesh {
        load(&format!("#VRML V2.0 utf8\n{text}"))
    }

    fn old(text: &str) -> RawMesh {
        load(&format!("#VRML V1.0 ascii\n{text}"))
    }

    /// Checks the bounds and volume of closed shapes that face outwards.
    fn check(mesh: &RawMesh, min: [f32; 3], max: [f32; 3], volume: f64) {
        let low = mesh.vertices.iter().copied().reduce(Vec3::min).unwrap();
        let high = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        for (value, expected) in [(low, min), (high, max)] {
            let error = (value - Vec3::from(expected)).abs().max_element();
            assert!(error < 1.0e-3, "{value} instead of {expected:?}");
        }
        let mut edges = std::collections::HashMap::new();
        let mut total = 0.0;
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].as_dvec3());
            total += a.dot(b.cross(c)) / 6.0;
            for (a, b) in [(0, 1), (1, 2), (2, 0)].map(|(a, b)| (triangle[a], triangle[b])) {
                *edges.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|sides| *sides == 0), "open edges");
        assert!(
            (total - volume).abs() < volume * 0.01,
            "volume {total} instead of {volume}"
        );
    }

    #[test]
    fn opens_the_example() {
        let bytes = std::fs::read("tests/fixtures/example.wrl").unwrap();
        let (mesh, warning) = parse(&bytes, None).unwrap();
        assert_eq!(warning, None);
        // The notch has 12 sides.
        let notch = 0.5 * 0.8 * 0.8 * 12.0 * (PI / 12.0).sin();
        let pin = (1.0 * 0.3 + 0.3 * 4.8) * 0.5;
        let volume = (9.2 * 6.4 - notch) * 3.3 + 8.0 * pin;
        check(&mesh, [-4.6, -4.0, -3.0], [4.6, 4.0, 3.8], volume);
    }

    #[test]
    fn shows_basic_shapes() {
        for (text, size, volume) in [
            ("Box { size 2 4 6 }", [1.0, 2.0, 3.0], 48.0),
            ("Sphere { radius 3 }", [3.0; 3], 36.0 * PI),
            ("Cylinder { radius 2 height 6 }", [2.0, 3.0, 2.0], 24.0 * PI),
            ("Cone { bottomRadius 3 }", [3.0, 1.0, 3.0], 6.0 * PI),
            ("Extrusion { }", [1.0, 1.0, 1.0], 4.0),
        ] {
            let mesh = new(&format!("Shape {{ geometry {text} }}"));
            let low = if text.starts_with("Ex") {
                0.0
            } else {
                -size[1]
            };
            check(&mesh, [-size[0], low, -size[2]], size, volume);
        }
        let mesh = old("Cube { width 2 height 4 depth 6 }");
        check(&mesh, [-1.0, -2.0, -3.0], [1.0, 2.0, 3.0], 48.0);
        // Only the side
        let mesh = old("Cylinder { parts (SIDES) }");
        assert_eq!(mesh.triangles.len(), 96);
        let mesh = old("Cylinder { parts ( SIDES | TOP ) }");
        assert_eq!(mesh.triangles.len(), 96 + 48);
    }

    #[test]
    fn extrudes_along_bent_and_closed_lines() {
        // A square frame
        let mesh = new("Shape { geometry Extrusion {
            crossSection [ 1 1, 1 -1, -1 -1, -1 1, 1 1 ]
            scale [ 1 1 ] spine [ 0 0 0, 20 0 0, 20 0 20, 0 0 20, 0 0 0 ] } }");
        let edge = 0.5f32.sqrt();
        let (low, high) = ([-edge, -1.0, -edge], [20.0 + edge, 1.0, 20.0 + edge]);
        // The outline has its full width along the mitres.
        check(&mesh, low, high, 80.0 * 2.0 * 2.0f64.sqrt());
        let mesh = new(
            "Shape { geometry Extrusion { crossSection [ 1 1, 1 -1, -1 -1, -1 1, 1 1 ]
            spine [ 0 0 0, 0 10 0, 0 20 0 ] scale [ 1 1, 2 2, 1 1 ] } }",
        );
        // Two frustums
        let volume = 2.0 * 10.0 / 3.0 * (4.0 + 16.0 + 8.0);
        check(&mesh, [-2.0, 0.0, -2.0], [2.0, 20.0, 2.0], volume);
    }

    #[test]
    fn places_and_reuses_nodes() {
        let mesh = new("DEF Part Transform { translation 10 0 0 scale -2 1 1
              children [ Shape { geometry DEF B Box { } } ] }
            Transform { rotation 0 0 1 1.5707963 center 0 10 0 children USE Part }
            Switch { whichChoice 1 choice [ Shape { geometry Sphere { radius 99 } }
              Shape { geometry USE B } ] }
            Switch { choice Shape { geometry Sphere { radius 99 } } }
            LOD { level [ Group { } Shape { geometry Sphere { radius 99 } } ] }");
        check(&mesh, [-1.0, -1.0, -1.0], [12.0, 22.0, 1.0], 40.0);
    }

    #[test]
    fn follows_the_instructions_of_old_files() {
        let mesh = old("Separator {
              ShapeHints { vertexOrdering CLOCKWISE }
              Coordinate3 { point [ 0 0 0, 6 0 0, 0 6 0, 0 0 6 ] }
              Separator { Translation { translation 10 0 0 } Scale { scaleFactor 1 1 2 }
                IndexedFaceSet { coordIndex [ 0, 1, 2, -1, 0, 3, 1, -1, 0, 2, 3, -1, 1, 3, 2 ] } }
              TransformSeparator { Translation { translation 50 0 0 } }
              IndexedFaceSet { coordIndex [ 0, 1, 2, -1, 0, 3, 1, -1, 0, 2, 3, -1, 1, 3, 2 ] }
            }
            MatrixTransform { matrix 1 0 0 0 0 1 0 0 0 0 1 0 -5 0 0 1 }
            Cube { }");
        check(
            &mesh,
            [-6.0, -1.0, -1.0],
            [16.0, 6.0, 12.0],
            36.0 + 72.0 + 8.0,
        );
    }

    #[test]
    fn expands_prototypes() {
        let mesh = new(
            "PROTO Block [ field SFVec3f size 1 1 1 exposedField SFVec3f at 0 0 0
              eventIn SFBool on ] {
              Transform { translation IS at children Shape { geometry Box { size IS size } } } }
            EXTERNPROTO Far [ field SFInt32 a eventOut SFBool b ] \"far.wrl\"
            Far { a 3 }
            Block { }
            Block { at 5 0 0 size 2 2 2 }
            Script { field SFString s \"a } \\\" # b\" eventOut SFBool x url \"none\" }
            ROUTE A.x TO B.y",
        );
        check(&mesh, [-0.5, -1.0, -1.0], [6.0, 1.0, 1.0], 9.0);
    }

    #[test]
    fn fills_concave_faces_and_shows_lines() {
        let mesh = new("Shape { geometry IndexedFaceSet { coordIndex [ 0 1 2 3 ]
            coord Coordinate { point [ 0 0 0, 4 4 0, 0 1 0, -4 4 0 ] } } }
            Shape { geometry IndexedLineSet { coordIndex [ 0 1 2 -1 2 0 ]
            coord Coordinate { point [ 0 0 0, 1 0 0, 1 1 0 ] } } }");
        let area: f32 = mesh
            .triangles
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| mesh.vertices[i as usize]);
                (b - a).cross(c - a).z * 0.5
            })
            .sum();
        assert!((area - 4.0).abs() < 1.0e-5, "{area}");
        assert_eq!(mesh.lines.len(), 3);
    }

    #[test]
    fn converts_kicad_models_and_reads_compressed_files() {
        let text = b"#VRML V2.0 utf8\n#kicad StepUp wrl exported\nShape { geometry Box { } }";
        let mut writer = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::default());
        std::io::Write::write_all(&mut writer, text).unwrap();
        for bytes in [text.to_vec(), writer.finish().unwrap()] {
            let (mesh, _) = parse(&bytes, None).unwrap();
            check(&mesh, [-2.54; 3], [2.54; 3], 5.08f64.powi(3));
        }
    }

    #[test]
    fn recognizes_small_models_in_metres() {
        let mesh = new("Shape { geometry Box { size 0.007 0.007 0.001 } }");
        check(&mesh, [-3.5, -3.5, -0.5], [3.5, 3.5, 0.5], 49.0);
    }

    #[test]
    fn opens_linked_files_next_to_the_model() {
        let text = b"#VRML V2.0 utf8\nInline { url [ \"none.wrl\" \"example.wrl\" ] }
            Inline { url \"../fixtures/example.wrl\" } Inline { url \"http://a/b.wrl\" }";
        let (mesh, warning) = parse(text, Some(Path::new("tests/fixtures"))).unwrap();
        assert!(!mesh.triangles.is_empty());
        assert!(warning.unwrap().contains("linked files"));
    }

    #[test]
    fn rejects_invalid_files() {
        for text in [
            "",
            "solid",
            "#VRML V2.0 utf8",
            "#VRML V2.0 utf8\nShape { geometry Box ] }",
            "#VRML V2.0 utf8\nPROTO P [ ] { P { } } P { }",
            "#VRML V2.0 utf8\nPROTO P [",
        ] {
            assert!(parse(text.as_bytes(), None).is_err(), "{text}");
        }
        let deep = "Group { children ".repeat(100_000);
        assert!(parse(format!("#VRML V2.0 utf8\n{deep}").as_bytes(), None).is_err());
    }

    #[test]
    fn survives_damaged_files() {
        let bytes = std::fs::read("tests/fixtures/example.wrl").unwrap();
        for position in (16..bytes.len()).step_by(7) {
            let _ = parse(&bytes[..position], None);
            for value in *b"{}[]\"9-\xFF" {
                let mut damaged = bytes.clone();
                damaged[position] = value;
                let _ = parse(&damaged, None);
            }
        }
    }
}
