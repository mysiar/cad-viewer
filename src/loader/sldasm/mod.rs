//! SOLIDWORKS assembly (`.sldasm`) loader.
//!
//! An assembly lists its components with their positions as XML in the stream
//! `swXmlContents/COMPINSTANCETREE`. The bodies are in separate part files. The
//! assembly also keeps a display mesh of the components, which is used for
//! parts that are missing.

pub(super) mod display;
mod files;
mod tree;

use super::sldprt;
use crate::mesh::RawMesh;
use display::Display;
use files::Finder;
use glam::{Affine3A, DMat4};
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use tree::{Model, Tree};

const TREE: &str = "COMPINSTANCETREE";
/// Streams with this ending have a header and compressed contents.
const PACKED: &str = "__ZLB";
const PACKED_HEADER_LEN: usize = 24;
const MAX_DEPTH: usize = 64;
const MAX_PLACED: usize = 1_000_000;
const MAX_TRIANGLES: usize = 50_000_000;
const MAX_NAMED: usize = 3;
/// Assemblies are stored in metres.
const MILLIMETRES: f64 = 1000.0;

/// Where a part is shown, with the names of the components that lead to it.
struct Placement {
    path: String,
    transform: DMat4,
}

/// Returns the model, the number of visible parts, and why some are missing.
pub fn parse(
    bytes: &[u8],
    base_dir: Option<&Path>,
) -> Result<(RawMesh, usize, Option<String>), String> {
    if bytes.is_empty() {
        return Err("The SLDASM file is empty.".to_owned());
    }
    let mut streams: Vec<(String, Vec<u8>)> = sldprt::streams(bytes, |name| {
        let name = stream_name(name);
        name == TREE || Display::needs(name)
    })?
    .into_iter()
    .filter_map(|(name, contents)| unpack(&name, contents))
    .collect();
    let tree = streams
        .iter()
        .position(|(name, _)| name == TREE)
        .map(|index| streams.swap_remove(index).1)
        .ok_or("The file does not contain a list of SOLIDWORKS components.")?;
    let tree = Tree::read(&String::from_utf8_lossy(&tree))?;

    let mut placements = BTreeMap::new();
    let mut count = 0;
    let root = tree.root().ok_or("The SOLIDWORKS assembly is empty.")?;
    place(
        &tree,
        root,
        &Placement {
            path: String::new(),
            transform: DMat4::IDENTITY,
        },
        &mut placements,
        &mut count,
        0,
    )?;

    let display = Display::new(streams);
    let mut finder = base_dir.map(|base| Finder::new(base, tree.file(root)));
    let mut output = RawMesh::default();
    let mut shown = 0;
    let mut missing = BTreeSet::new();
    for (id, places) in &placements {
        let Some(model) = tree.models.get(*id) else {
            continue;
        };
        let file = tree.file(model);
        let Some(mesh) = part_mesh(model, file, places, finder.as_mut(), &display) else {
            missing.insert(file_name(file).to_owned());
            continue;
        };
        for place in places {
            if output.triangles.len() + mesh.triangles.len() > MAX_TRIANGLES {
                return Err("The SOLIDWORKS assembly has too many triangles.".to_owned());
            }
            let transform = Affine3A::from_mat4(place.transform.as_mat4());
            output.append_transformed(&mesh.vertices, &mesh.triangles, transform)?;
            shown += 1;
        }
    }
    if output.is_empty() {
        return Err(if missing.is_empty() {
            "The SOLIDWORKS assembly does not have any visible parts.".to_owned()
        } else {
            format!(
                "The parts of the assembly were not found: {}.",
                names(&missing)
            )
        });
    }
    let warning =
        (!missing.is_empty()).then(|| format!("Some parts are missing: {}.", names(&missing)));
    Ok((output, shown, warning))
}

/// Collects the visible parts of an assembly and its sub-assemblies.
fn place<'a>(
    tree: &'a Tree,
    model: &'a Model,
    parent: &Placement,
    placements: &mut BTreeMap<&'a str, Vec<Placement>>,
    count: &mut usize,
    depth: usize,
) -> Result<(), String> {
    for component in model.components.iter().filter(|component| component.shown) {
        *count += 1;
        if depth > MAX_DEPTH || *count > MAX_PLACED {
            return Err("The SOLIDWORKS assembly has too many components.".to_owned());
        }
        let Some(child) = tree.models.get(&component.model) else {
            continue;
        };
        let separator = if parent.path.is_empty() { "" } else { "/" };
        let placement = Placement {
            path: format!("{}{separator}{}", parent.path, component.name),
            transform: parent.transform * component.transform,
        };
        if child.components.is_empty() {
            let places = placements.entry(component.model.as_str()).or_default();
            places.push(placement);
        } else {
            place(tree, child, &placement, placements, count, depth + 1)?;
        }
    }
    Ok(())
}

/// The mesh of a part in millimetres, from its file if possible.
fn part_mesh(
    model: &Model,
    file: &str,
    places: &[Placement],
    finder: Option<&mut Finder>,
    display: &Display,
) -> Option<RawMesh> {
    let stored = display.mesh(places.iter().map(|place| place.path.as_str()), file);
    let bytes = finder
        .and_then(|finder| finder.find(file))
        .and_then(|path| std::fs::read(path).ok());
    let Some(bytes) = bytes else {
        return stored;
    };
    match sldprt::bodies(&bytes, model.configuration) {
        // Parts only have the bodies of the configurations that were used last.
        Ok((_, number)) if Some(number) != model.configuration && stored.is_some() => stored,
        bodies => {
            let bodies = bodies.ok().map(|(mesh, _)| mesh);
            display::choose(bodies, stored.or_else(|| sldprt::display_mesh(&bytes)))
        }
    }
}

/// Reads the contents of a stream that can be packed and returns them with the
/// name of the stream without its folder.
pub(super) fn unpack(name: &str, contents: Vec<u8>) -> Option<(String, Vec<u8>)> {
    let name = leaf(name);
    match name.strip_suffix(PACKED) {
        Some(name) => {
            let (contents, _) = sldprt::inflate(&contents, PACKED_HEADER_LEN)?;
            Some((name.to_owned(), contents))
        }
        None => Some((name.to_owned(), contents)),
    }
}

/// The name of a stream without its folder and the mark for packed contents.
pub(super) fn stream_name(name: &str) -> &str {
    let name = leaf(name);
    name.strip_suffix(PACKED).unwrap_or(name)
}

fn leaf(name: &str) -> &str {
    name.rsplit('/').next().unwrap_or(name)
}

/// The name of a file with a Windows path.
fn file_name(path: &str) -> &str {
    path.rsplit(['\\', '/']).next().unwrap_or(path)
}

fn names(files: &BTreeSet<String>) -> String {
    let mut text: Vec<&str> = files.iter().take(MAX_NAMED).map(String::as_str).collect();
    let more = format!("{} more", files.len().saturating_sub(MAX_NAMED));
    if files.len() > MAX_NAMED {
        text.push(&more);
    }
    text.join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    const EXAMPLE: &str = "tests/fixtures/example.sldasm";

    fn check(mesh: &RawMesh, min: [f32; 3], max: [f32; 3]) {
        let low = mesh.vertices.iter().copied().reduce(Vec3::min).unwrap();
        let high = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        for (value, expected) in [(low, min), (high, max)] {
            let error = (value - Vec3::from(expected)).abs().max_element();
            // The display mesh cuts off the round ends of the legs a little.
            assert!(error < 0.2, "{value} instead of {expected:?}");
        }
    }

    #[test]
    fn shows_an_assembly_with_and_without_its_parts() {
        let bytes = std::fs::read(EXAMPLE).unwrap();
        let mut triangles = Vec::new();
        for base in [Some(Path::new("tests/fixtures")), None] {
            let (mesh, parts, warning) = parse(&bytes, base).unwrap();
            check(&mesh, [-110.0, -76.0, -210.0], [110.0, 76.0, 20.0]);
            assert_eq!((parts, warning), (9, None));
            triangles.push(mesh.triangles.len());
        }
        // The display mesh is coarser.
        assert!(triangles[0] != triangles[1], "{triangles:?}");
    }

    #[test]
    fn finds_parts_at_another_place() {
        let base = Path::new("tests/fixtures");
        let mut finder = Finder::new(base, r"C:\Work\Robot\quadruped.sldasm");
        for saved in [
            r"C:\Work\Robot\example_sldasm\body.sldprt",
            r"D:\Other\EXAMPLE_sldasm\Body.SLDPRT",
            r"D:\Other\body.SLDPRT",
        ] {
            let found = finder.find(saved).unwrap();
            assert!(found.ends_with("example_sldasm/body.SLDPRT"), "{found:?}");
        }
        for saved in ["", r"C:\Work\none.sldprt", r"C:\Work\example.stl"] {
            assert_eq!(finder.find(saved), None);
        }
    }

    #[test]
    fn places_the_visible_parts_of_sub_assemblies() {
        let reference = |name: &str, model: u32, more: &str, offset: &str| {
            format!(
                "<swReference swName='{name}' swReferenceNumber='1' swModelRef='{model}' {more} \
                 swTransform='0 1 0 0 -1 0 0 0 0 0 1 0 {offset} 1'/>"
            )
        };
        let text = format!(
            "<swSolidWorks xmlns='http://www.solidworks.com/sw2003/schema'>\
             <swFile id='1' swPath='C:\\a &amp; b.SLDPRT'/>\
             <swModel id='2' swFileRef='1' swConfigurationId='3'/>\
             <swModel id='4'>{}{}{}</swModel><swModel id='5'>{}</swModel>\
             <swConfiguration swModelRef='2'/>\
             <swConfiguration swModelRef='5' swMostRecentConfiguration='YES'/></swSolidWorks>",
            reference("part", 2, "", "1 0 0"),
            reference("hidden", 2, "swHidden='YES'", "0 0 0"),
            reference("unused", 2, "swSuppressed='YES'", "0 0 0"),
            reference("sub", 4, "", "0 0 2"),
        );
        let tree = Tree::read(&text).unwrap();
        let top = Placement {
            path: String::new(),
            transform: DMat4::IDENTITY,
        };
        let mut placements = BTreeMap::new();
        place(
            &tree,
            tree.root().unwrap(),
            &top,
            &mut placements,
            &mut 0,
            0,
        )
        .unwrap();
        let [place] = &placements["2"][..] else {
            panic!("only one part is visible");
        };
        assert_eq!(place.path, "sub-1/part-1");
        // Turned twice by 90 degrees, and moved by 1 m along the turned axis.
        let point = place.transform.transform_point3(glam::DVec3::X);
        assert!(point.abs_diff_eq(glam::DVec3::new(-1.0, 1000.0, 2000.0), 1.0e-9));
        let model = &tree.models["2"];
        assert_eq!(tree.file(model), r"C:\a & b.SLDPRT");
        assert_eq!(model.configuration, Some(3));
    }

    #[test]
    fn rejects_endless_and_invalid_assemblies() {
        let text = "<a><swModel id='1'><swReference swModelRef='1' \
            swTransform='1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1'/></swModel>\
            <swConfiguration swModelRef='1'/></a>";
        let tree = Tree::read(text).unwrap();
        let top = Placement {
            path: String::new(),
            transform: DMat4::IDENTITY,
        };
        let root = tree.root().unwrap();
        assert!(place(&tree, root, &top, &mut BTreeMap::new(), &mut 0, 0).is_err());

        assert!(parse(b"", None).is_err());
        assert!(parse(b"not an assembly", None).is_err());
        let bytes = std::fs::read(EXAMPLE).unwrap();
        assert!(parse(&bytes[..64], None).is_err());
    }
}
