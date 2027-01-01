//! Autodesk Inventor assembly (`.iam`) loader.
//!
//! The segment `AmDcSegment` of an assembly has a record per component with
//! its position, and `DesignViewSegment` has the hidden ones. The bodies are
//! only in the part files, which can also be in sub-assemblies with their own
//! files. Components of flexible sub-assemblies are also in the assembly above
//! if they were moved there.

mod references;

use super::files::{file_name, names, Finder};
use super::ipt;
use super::ole::{CompoundFile, OLE_MAGIC};
use super::rse::{id, read_text, read_u32, Id, Record, Segment};
use crate::mesh::RawMesh;
use glam::{Affine3A, DMat4};
use references::References;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::rc::Rc;

const REFERENCES: &str = "UFRxDoc";
const COMPONENTS: &str = "AmDcSegment";
const GRAPHICS: &str = "AmGraphicsSegment";
const BROWSER: &str = "AmBrowserSegment";
const VIEWS: &str = "DesignViewSegment";
const COMPONENT: Id = id("553a6b21d31123656000f587346bfbb0");
const DISPLAYED: Id = id("a26371cad011b2d30008bfbb21eddc09");
const VISIBILITY: Id = id("2123c271d21187a9a0002ea976d456c9");
const VIEW_LIST: Id = id("eac28f32d144c53ef05abeb87d4aabca");
const VIEW: Id = id("41a2c29dd211cc99a0002aa976d456c9");
/// Where the number of ids in the path to a component is, and the first one.
const PATH_LENGTH_OFFSET: usize = 10;
const PATH_OFFSET: usize = 22;
const REFERENCE_OFFSET: usize = 6;
const VISIBLE_OFFSET: usize = 10;
/// Where the position of a displayed component is, and how far its number is
/// behind the mark after it.
const DISPLAYED_MATRIX_OFFSET: usize = 15;
const DISPLAYED_MARK: &[u8] = b"G\0R\0x\0";
const DISPLAYED_NUMBER_OFFSET: usize = 16;
/// An entry of the browser, where its name can start, and the mark behind the number of
/// the component.
const ENTRY: Id = id("31207a76d2110d3d6000edac129487b0");
const ENTRY_NAME_OFFSET: usize = 0x20;
const ENTRY_MARK: &[u8] = b"\x03\0\0\0B\0R\0x\0";
/// Where the views are in their list, and the name of a view in its record.
const VIEWS_OFFSET: usize = 6;
const VIEW_NAME_OFFSET: usize = 6;
const MAX_PATH: usize = 64;
const MAX_STYLE_LEN: usize = 1000;
const MAX_DEPTH: usize = 64;
/// How much a position in a sub-assembly has to differ to be another one.
const MOVED_TOLERANCE: f64 = 1.0e-3;
const MAX_PLACED: usize = 1_000_000;
const MAX_TRIANGLES: usize = 50_000_000;
const EXTENSIONS: &[&str] = &[".ipt", ".iam"];
/// Positions are stored in centimetres.
const MILLIMETRES: f64 = 10.0;

/// The numbers of the components that lead to a component.
type Route = Vec<u32>;

struct Component {
    number: u32,
    transform: DMat4,
    /// The position that the components inside of it are measured with. It can
    /// be older than the displayed one.
    recorded: DMat4,
    displayed: bool,
    /// The path of its file when the assembly was saved.
    file: Option<String>,
}

struct Assembly {
    saved: String,
    components: Vec<Component>,
    /// Components in flexible sub-assemblies, with positions in this assembly.
    moved: BTreeMap<Route, DMat4>,
    visible: BTreeMap<Route, bool>,
}

/// An assembly file with the folder that it is in.
struct Place {
    assembly: Assembly,
    finder: std::cell::RefCell<Option<Finder>>,
}

/// What the assemblies above changed in a sub-assembly.
#[derive(Default)]
struct Changes {
    /// Positions in the sub-assembly.
    moved: BTreeMap<Route, DMat4>,
    visible: BTreeMap<Route, bool>,
}

#[derive(Default)]
struct Placer {
    /// The places of each part.
    parts: BTreeMap<PathBuf, Vec<DMat4>>,
    assemblies: HashMap<PathBuf, Option<Rc<Place>>>,
    /// The assembly files that lead to the current one.
    open: Vec<PathBuf>,
    missing: BTreeSet<String>,
    count: usize,
}

/// Returns the model, the number of visible parts, and why some are missing.
pub fn parse(
    bytes: &[u8],
    base_dir: Option<&Path>,
) -> Result<(RawMesh, usize, Option<String>), String> {
    let root = Place::new(Assembly::read(bytes)?, base_dir);
    if root.assembly.components.is_empty() {
        return Err("The Inventor assembly is empty.".to_owned());
    }
    let mut placer = Placer::default();
    placer.place(&root, &root, DMat4::IDENTITY, &Changes::default())?;

    let Placer {
        parts, mut missing, ..
    } = placer;
    let mut output = RawMesh::default();
    let mut shown = 0;
    for (path, places) in &parts {
        let mesh = std::fs::read(path)
            .map_err(|error| error.to_string())
            .and_then(|bytes| ipt::parse(&bytes));
        let Ok(mesh) = mesh else {
            let name = path.file_name().unwrap_or_default();
            missing.insert(name.to_string_lossy().into_owned());
            continue;
        };
        for place in places {
            if output.triangles.len() + mesh.triangles.len() > MAX_TRIANGLES {
                return Err("The Inventor assembly has too many triangles.".to_owned());
            }
            let transform = Affine3A::from_mat4(place.as_mat4());
            output.append_transformed(&mesh.vertices, &mesh.triangles, transform)?;
            shown += 1;
        }
    }
    if output.is_empty() {
        return Err(if missing.is_empty() {
            "The Inventor assembly does not have any visible parts.".to_owned()
        } else {
            format!(
                "The parts of the assembly can't be shown: {}. They have to be in the same folder or near it.",
                names(&missing)
            )
        });
    }
    let warning =
        (!missing.is_empty()).then(|| format!("Some parts are missing: {}.", names(&missing)));
    Ok((output, shown, warning))
}

impl Place {
    fn new(assembly: Assembly, folder: Option<&Path>) -> Self {
        let finder = folder.map(|folder| Finder::new(folder, &assembly.saved, EXTENSIONS));
        Self {
            assembly,
            finder: std::cell::RefCell::new(finder),
        }
    }

    fn find(&self, file: &str) -> Option<PathBuf> {
        self.finder.borrow_mut().as_mut()?.find(file)
    }
}

impl Placer {
    /// Collects the visible parts of an assembly and its sub-assemblies.
    fn place(
        &mut self,
        root: &Place,
        place: &Place,
        transform: DMat4,
        changes: &Changes,
    ) -> Result<(), String> {
        let assembly = &place.assembly;
        for component in &assembly.components {
            self.count += 1;
            if self.count > MAX_PLACED {
                return Err("The Inventor assembly has too many components.".to_owned());
            }
            let route = [component.number];
            let visible = changes.visible.get(&route[..]);
            if visible.or_else(|| assembly.visible.get(&route[..])) == Some(&false) {
                continue;
            }
            let Some(file) = &component.file else {
                self.missing
                    .insert(format!("component {}", component.number));
                continue;
            };
            let Some(path) = place.find(file).or_else(|| root.find(file)) else {
                self.missing.insert(file_name(file).to_owned());
                continue;
            };
            let moved = changes
                .moved
                .get(&route[..])
                .filter(|moved| !moved.abs_diff_eq(component.recorded, MOVED_TOLERANCE));
            let position = transform * *moved.unwrap_or(&component.transform);
            if is_part(&path) {
                self.parts.entry(path).or_default().push(position);
                continue;
            }
            let child = self.assembly(&path);
            let Some(child) = child.filter(|_| !self.open.contains(&path)) else {
                self.missing.insert(file_name(file).to_owned());
                continue;
            };
            if self.open.len() > MAX_DEPTH {
                return Err("The Inventor assembly has too many levels.".to_owned());
            }
            let inside = |outer: &DMat4, moved: &DMat4| outer.inverse() * *moved;
            let outer = moved.unwrap_or(&component.recorded);
            // The positions inside are as old as the recorded one.
            let current = component
                .transform
                .abs_diff_eq(component.recorded, MOVED_TOLERANCE);
            let inner = Changes {
                moved: below(
                    component.number,
                    assembly
                        .moved
                        .iter()
                        .filter(|_| current)
                        .map(|(route, moved)| (route, inside(&component.recorded, moved)))
                        .chain(
                            changes
                                .moved
                                .iter()
                                .map(|(route, moved)| (route, inside(outer, moved))),
                        ),
                ),
                visible: below(
                    component.number,
                    assembly
                        .visible
                        .iter()
                        .chain(&changes.visible)
                        .map(|(route, visible)| (route, *visible)),
                ),
            };
            self.open.push(path);
            self.place(root, &child, position, &inner)?;
            self.open.pop();
        }
        Ok(())
    }

    fn assembly(&mut self, path: &Path) -> Option<Rc<Place>> {
        if let Some(known) = self.assemblies.get(path) {
            return known.clone();
        }
        let place = std::fs::read(path)
            .ok()
            .and_then(|bytes| Assembly::read(&bytes).ok())
            .map(|assembly| Rc::new(Place::new(assembly, path.parent())));
        self.assemblies.insert(path.to_owned(), place.clone());
        place
    }
}

fn is_part(path: &Path) -> bool {
    path.extension()
        .is_some_and(|extension| extension.eq_ignore_ascii_case("ipt"))
}

/// The entries inside of a component. Later ones replace earlier ones.
fn below<'a, T>(number: u32, entries: impl Iterator<Item = (&'a Route, T)>) -> BTreeMap<Route, T> {
    entries
        .filter_map(|(route, value)| match route.split_first() {
            Some((first, rest)) if *first == number && !rest.is_empty() => {
                Some((rest.to_vec(), value))
            }
            _ => None,
        })
        .collect()
}

impl Assembly {
    fn read(bytes: &[u8]) -> Result<Self, String> {
        if bytes.is_empty() {
            return Err("The IAM file is empty.".to_owned());
        }
        if !bytes.starts_with(OLE_MAGIC) {
            return Err("Not a valid Autodesk Inventor assembly.".to_owned());
        }
        let file = CompoundFile::parse(bytes)?;
        let segment = Segment::open(&file, COMPONENTS)?
            .ok_or("The file does not contain a list of Inventor components.")?;
        let references = file
            .streams
            .iter()
            .find(|stream| stream.name == REFERENCES)
            .ok_or("The file does not contain a list of Inventor files.")?;
        let references = References::read(&file.read_stream(references)?);

        let mut components = Vec::new();
        let mut moved = BTreeMap::new();
        for record in segment.records()? {
            if record.kind != COMPONENT {
                continue;
            }
            let Some((route, end)) = route(record.data) else {
                continue;
            };
            let (transform, end) =
                matrix(record.data, end).ok_or("A component has an invalid position.")?;
            if let [number] = route[..] {
                let (state, shape) = ids(record.data, end).unwrap_or_default();
                components.push(Component {
                    number,
                    transform,
                    recorded: transform,
                    displayed: false,
                    file: references.file(number, &state, &shape).map(str::to_owned),
                });
            } else {
                moved.insert(route, transform);
            }
        }
        // The displayed positions are the latest ones, and some components only
        // have those.
        if let Ok(Some(graphics)) = Segment::open(&file, GRAPHICS) {
            let records = graphics.records().unwrap_or_default();
            let displayed = records
                .iter()
                .filter(|record| record.kind == DISPLAYED)
                .filter_map(|record| displayed(record.data));
            let indices: HashMap<u32, usize> = components
                .iter()
                .enumerate()
                .map(|(index, component)| (component.number, index))
                .collect();
            for (number, transform) in displayed {
                if let Some(&index) = indices.get(&number) {
                    components[index].transform = transform;
                    components[index].displayed = true;
                    continue;
                }
                let file = references.file(number, &Id::default(), &Id::default());
                components.push(Component {
                    number,
                    transform,
                    recorded: transform,
                    displayed: true,
                    file: file.map(str::to_owned),
                });
            }
        }
        if let Ok(Some(browser)) = Segment::open(&file, BROWSER) {
            let records = browser.records().unwrap_or_default();
            let entries: HashMap<u32, Option<String>> =
                records.iter().filter_map(|record| entry(record)).collect();
            // Deleted components can still have a record.
            if !entries.is_empty() {
                components.retain(|component| {
                    component.displayed || entries.contains_key(&component.number)
                });
            }
            for component in &mut components {
                if component.file.is_none() {
                    let name = entries.get(&component.number).and_then(Option::as_ref);
                    let file = name.and_then(|name| references.named(name));
                    component.file = file.map(str::to_owned);
                }
            }
        }
        // The visibility is not needed to show the model.
        let visible = Segment::open(&file, VIEWS)
            .ok()
            .flatten()
            .and_then(|views| views.records().map(|records| visibility(&records)).ok())
            .unwrap_or_default();
        Ok(Self {
            saved: references.own,
            components,
            moved,
            visible,
        })
    }
}

/// Reads a list of references to other records, and returns them with its end.
fn references(data: &[u8], offset: usize) -> Option<(Vec<usize>, usize)> {
    let count = read_u32(data, offset + 4)? as usize;
    if count == 0 {
        return Some((Vec::new(), offset + 8));
    }
    let start = offset + 16;
    let end = start.checked_add(count.checked_mul(4)?)?;
    let entries = data.get(start..end)?.as_chunks::<4>().0;
    let indices = entries
        .iter()
        .filter_map(|entry| ((u32::from_le_bytes(*entry) & 0x7fff_ffff) as usize).checked_sub(1))
        .collect();
    Some((indices, end))
}

/// The records of the view that was active.
fn active_view(records: &[Record<'_>]) -> Option<Vec<usize>> {
    let list = records.iter().find(|record| record.kind == VIEW_LIST)?;
    let (views, end) = references(list.data, VIEWS_OFFSET)?;
    let (active, _) = read_text(list.data, end, MAX_STYLE_LEN)?;
    views.into_iter().find_map(|view| {
        let view = records.get(view).filter(|view| view.kind == VIEW)?;
        let (name, end) = read_text(view.data, VIEW_NAME_OFFSET, MAX_STYLE_LEN)?;
        (name == active).then(|| references(view.data, end).map(|(entries, _)| entries))?
    })
}

/// Reads which components were shown or hidden.
fn visibility(records: &[Record<'_>]) -> BTreeMap<Route, bool> {
    active_view(records)
        .unwrap_or_default()
        .into_iter()
        .filter_map(|index| records.get(index))
        .filter(|record| record.kind == VISIBILITY)
        .filter_map(|record| {
            let index = read_u32(record.data, REFERENCE_OFFSET)? & 0x7fff_ffff;
            let target = records.get((index as usize).checked_sub(1)?)?;
            if target.kind != COMPONENT {
                return None;
            }
            let visible = *record.data.get(VISIBLE_OFFSET)? != 0;
            Some((route(target.data)?.0, visible))
        })
        .collect()
}

/// Reads the numbers that lead to a component, and returns them with their end.
fn route(data: &[u8]) -> Option<(Route, usize)> {
    let length = read_u32(data, PATH_LENGTH_OFFSET)? as usize;
    if !(1..=MAX_PATH).contains(&length) {
        return None;
    }
    let route = (0..length)
        .map(|index| read_u32(data, PATH_OFFSET + index * 4))
        .collect::<Option<_>>()?;
    Some((route, PATH_OFFSET + length * 4))
}

/// Reads a position, where elements that are one or zero are only flags.
fn matrix(data: &[u8], offset: usize) -> Option<(DMat4, usize)> {
    let flags = read_u32(data, offset)?;
    let mut end = offset + 4;
    let mut rows = [0.0; 16];
    for (index, value) in rows.iter_mut().enumerate() {
        let one = flags >> index & 1 != 0;
        let zero = flags >> (index + 16) & 1 != 0;
        *value = match (one, zero) {
            (true, true) => -1.0,
            (true, false) => 1.0,
            (false, true) => 0.0,
            (false, false) => {
                let bytes = data.get(end..)?.first_chunk()?;
                end += 8;
                f64::from_le_bytes(*bytes)
            }
        };
    }
    let mut matrix = DMat4::from_cols_array(&rows).transpose();
    matrix.w_axis.x *= MILLIMETRES;
    matrix.w_axis.y *= MILLIMETRES;
    matrix.w_axis.z *= MILLIMETRES;
    matrix.is_finite().then_some((matrix, end))
}

/// Reads the number and the position of a displayed component.
fn displayed(data: &[u8]) -> Option<(u32, DMat4)> {
    let (transform, end) = matrix(data, DISPLAYED_MATRIX_OFFSET)?;
    let mark = data[end..]
        .windows(DISPLAYED_MARK.len())
        .position(|part| part == DISPLAYED_MARK)?;
    let number = read_u32(data, end + mark + DISPLAYED_NUMBER_OFFSET)?;
    Some((number, transform))
}

/// Reads the number of a component in the browser, and its name if it has one.
fn entry(record: &Record<'_>) -> Option<(u32, Option<String>)> {
    if record.kind != ENTRY {
        return None;
    }
    let data = record.data;
    let mark = data
        .windows(ENTRY_MARK.len())
        .position(|part| part == ENTRY_MARK)?;
    let number = read_u32(data, mark.checked_sub(4)?)?;
    let name = (ENTRY_NAME_OFFSET..mark).find_map(|offset| {
        let (name, end) = read_text(data, offset, MAX_STYLE_LEN)?;
        let (_, copy) = name.rsplit_once(':')?;
        (end < mark && copy.parse::<u32>().is_ok()).then_some(name)
    });
    Some((number, name))
}

/// Reads the two ids that are behind the position and the name of a style.
fn ids(data: &[u8], offset: usize) -> Option<(Id, Id)> {
    let (_, end) = read_text(data, offset + 4, MAX_STYLE_LEN)?;
    let (first, rest) = data.get(end..)?.split_first_chunk()?;
    Some((*first, rest.first_chunk().copied().unwrap_or_default()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DVec3, Vec3};

    const EXAMPLE: &str = "tests/fixtures/example.iam";

    fn example() -> Vec<u8> {
        std::fs::read(EXAMPLE).unwrap()
    }

    #[test]
    fn shows_an_assembly_with_its_parts() {
        let (mesh, parts, warning) = parse(&example(), Some(Path::new("tests/fixtures"))).unwrap();
        assert_eq!((parts, warning), (4, None));
        let low = mesh.vertices.iter().copied().reduce(Vec3::min).unwrap();
        let high = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        assert!(
            low.abs_diff_eq(Vec3::new(-14.7, -89.7, -112.0), 0.1),
            "{low}"
        );
        assert!(
            high.abs_diff_eq(Vec3::new(164.7, 89.7, 30.5), 0.1),
            "{high}"
        );
    }

    #[test]
    fn names_missing_parts() {
        let error = parse(&example(), None).unwrap_err();
        assert!(error.contains("box.ipt, part.ipt, rail.ipt"), "{error}");
    }

    fn sub_assembly(number: u32, x: f64) -> Component {
        let transform = DMat4::from_translation(DVec3::new(x, 0.0, 0.0));
        Component {
            number,
            transform,
            recorded: transform,
            displayed: true,
            file: Some(r"C:\Work\example.iam".to_owned()),
        }
    }

    fn places(assembly: Assembly) -> Vec<DMat4> {
        let root = Place::new(assembly, Some(Path::new("tests/fixtures")));
        let mut placer = Placer::default();
        placer
            .place(&root, &root, DMat4::IDENTITY, &Changes::default())
            .unwrap();
        placer.parts.into_values().flatten().collect()
    }

    #[test]
    fn applies_changes_to_parts_of_sub_assemblies() {
        let moved = DMat4::from_translation(DVec3::new(0.0, 5000.0, 0.0));
        let assembly = |component| Assembly {
            saved: r"C:\Work\top.iam".to_owned(),
            components: vec![component, sub_assembly(2, 2000.0)],
            moved: BTreeMap::from([(vec![1, 1], moved)]),
            visible: BTreeMap::from([(vec![2], false), (vec![1, 2], false)]),
        };
        let found = places(assembly(sub_assembly(1, 1000.0)));
        // One part is hidden, and one is at another place.
        assert_eq!(found.len(), 3);
        let count = |places: &[DMat4]| {
            let near = |place: &&DMat4| place.abs_diff_eq(moved, 1.0e-6);
            places.iter().filter(near).count()
        };
        assert_eq!(count(&found), 1);

        // Positions inside are outdated if the sub-assembly was moved later.
        let mut later = sub_assembly(1, 1000.0);
        later.transform = DMat4::from_translation(DVec3::new(0.0, 0.0, 70.0));
        let found = places(assembly(later));
        assert_eq!((found.len(), count(&found)), (3, 0));
    }

    #[test]
    fn stops_at_endless_assemblies() {
        let path = Path::new("tests/fixtures/example.iam");
        let root = Rc::new(Place::new(
            Assembly {
                saved: String::new(),
                components: vec![sub_assembly(1, 0.0)],
                moved: BTreeMap::new(),
                visible: BTreeMap::new(),
            },
            path.parent(),
        ));
        let found = root.find("example.iam").unwrap();
        let mut placer = Placer::default();
        placer.assemblies.insert(found, Some(root.clone()));
        placer
            .place(&root, &root, DMat4::IDENTITY, &Changes::default())
            .unwrap();
        assert!(placer.parts.is_empty());
        assert!(placer.missing.contains("example.iam"));
    }

    #[test]
    fn reads_flags_in_positions() {
        // The first row is 0 -1 0 2, and the others are like in the identity.
        let ones: u32 = 1 << 1 | 1 << 5 | 1 << 10 | 1 << 15;
        let zeros: u32 = !(1 << 3 | 1 << 5 | 1 << 10 | 1 << 15) & 0xffff;
        let mut data = (ones | zeros << 16).to_le_bytes().to_vec();
        data.extend(2.0_f64.to_le_bytes());
        let (position, end) = matrix(&data, 0).unwrap();
        assert_eq!(end, data.len());
        let point = position.transform_point3(DVec3::new(0.0, 1.0, 3.0));
        assert_eq!(point, DVec3::new(19.0, 1.0, 3.0));
        assert!(matrix(&data[..8], 0).is_none());
    }

    #[test]
    fn rejects_invalid_assemblies() {
        let part = std::fs::read("tests/fixtures/example.ipt").unwrap();
        for bytes in [&b""[..], b"not an assembly", &example()[..600], &part] {
            assert!(parse(bytes, None).is_err());
        }
    }
}
