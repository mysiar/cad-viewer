//! Autodesk Fusion 360 archive (`.f3d` and `.f3z`) loader.
//!
//! An archive stores the finished bodies of every component as ACIS data, in a
//! `.smbh` file if the component has a history and in a `.smb` file otherwise.
//! (Other `.smb` files only have sketch profiles and construction bodies, and
//! no component owns them.) How the components are placed is described by the
//! undocumented `BulkStream.dat`: records with a type number, an id, and
//! references to other records. The type numbers differ between files, but
//! `MetaStream.dat` lists the record ids of every class by the GUID of the class.
//!
//! A `.f3z` file is an archive of designs that are linked with each other.
//! `DesignDescription.json` lists the links with their GUIDs, which are also in
//! the records of the occurrences.

use super::acis::Model;
use super::brep::{map_parallel, weld, Triangle};
use super::json::{Json, JsonParser};
use crate::mesh::RawMesh;
use glam::{DMat4, DVec3};
use std::collections::{HashMap, HashSet};
use std::io::{Cursor, Read};
use zip::ZipArchive;

/// Lists the occurrences inside of a component.
const COMPONENT: &str = "904F885E-D859-4755-A7EF-6EBED8732FAD";
/// The definition that occurrences and bodies refer to.
const DEFINITION: &str = "E03784ED";
/// Places a definition in a component.
const OCCURRENCE: &str = "CE2913AA-CFE0-4F04-9102-24424ED3BCFA";
/// Position of an occurrence after joints and moves.
const POSITION: &str = "3B6814F4-D87B-46BD-AD9D-0BE07880F7BB";
/// Names the file with the bodies of a definition, with and without a history.
const BODY_FILE: &str = "74CA4562-59F8-4C97-8AD1-F8297C21F9AA";
const PLAIN_BODY_FILE: &str = "40DCC3F4";
/// A single body with its visibility.
const BODY: &str = "D3937028";

/// Files of an archive with linked designs.
const MANIFEST: &str = "Manifest.json";
const DESCRIPTION: &str = "DesignDescription.json";

const GUID_LEN: usize = 36;
/// Bytes in front of the class in a reference to a linked design: a flag, an id,
/// another flag, and a number, or four bytes and a GUID as UTF-16 text. There is
/// one more byte after both.
const LINK_NUMBER_LEN: usize = 19;
const LINK_TEXT_LEN: usize = 91;

/// Fusion always stores centimetres; the unit in `.smbh` headers is not reliable.
const UNIT_MM: f64 = 10.0;
const MAX_ENTRY_BYTES: u64 = 512 * 1024 * 1024;
const MAX_DEPTH: usize = 64;
const MAX_OCCURRENCES: usize = 100_000;
const MAX_TRIANGLES: usize = 50_000_000;

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, Option<String>), String> {
    if bytes.is_empty() {
        return Err("The Fusion 360 file is empty.".to_owned());
    }
    let sources = read_sources(bytes)?;
    if sources.iter().all(|source| source.files.is_empty()) {
        return Err("The Fusion 360 file does not contain any solid bodies.".to_owned());
    }
    let layouts = map_parallel(&sources, |source| {
        let [bulk, meta] = &source.streams;
        Design::parse(bulk, meta).and_then(|design| design.layout(&source.links))
    });
    let unplaced =
        |(source, layout): (&Source, &Option<Layout>)| layout.is_none() && source.files.len() > 1;
    let mut warnings = Vec::new();
    let mut unknown = sources.iter().zip(&layouts).any(unplaced);
    let (mut parts, missing) = placed_parts(&sources, &layouts)?;
    if parts.is_empty() && sources.len() == 1 && !missing {
        unknown = sources[0].files.len() > 1;
        parts = sources[0].unplaced_parts(0, DMat4::IDENTITY);
    }
    if unknown {
        warnings.push("The positions of the components could not be read.");
    }
    if missing {
        warnings.push("Some linked designs are not in the file.");
    }

    // The same component is often used many times.
    let mut used = HashSet::new();
    let jobs: Vec<(&Part, &[u8])> = parts
        .iter()
        .filter(|part| used.insert((part.source, part.file.as_str())))
        .filter_map(|part| Some((part, sources[part.source].files.get(&part.file)?.as_slice())))
        .collect();
    let results = map_parallel(&jobs, |(part, data)| part.tessellate(data));

    let mut last_error = None;
    let mut meshes = HashMap::new();
    for ((part, _), result) in jobs.iter().zip(results) {
        match result {
            Ok((mesh, error)) => {
                last_error = error.or(last_error);
                meshes.insert((part.source, part.file.as_str()), mesh);
            }
            Err(error) => last_error = Some(error),
        }
    }
    if last_error.is_some() {
        warnings.push(if meshes.len() < jobs.len() {
            "Some components could not be read."
        } else {
            "Some surfaces could not be displayed."
        });
    }
    let mut triangles = Vec::new();
    for part in &parts {
        if let Some(mesh) = meshes.get(&(part.source, part.file.as_str())) {
            append(&mut triangles, mesh, part.placement)?;
        }
    }
    if triangles.is_empty() {
        return Err(last_error
            .unwrap_or_else(|| "The Fusion 360 file does not have any visible bodies.".into()));
    }
    let warning = (!warnings.is_empty()).then(|| warnings.join(" "));
    Ok((weld(&triangles, UNIT_MM)?, warning))
}

// ---------------------------------------------------------------------------
// Archives
// ---------------------------------------------------------------------------

/// The needed files of a design.
#[derive(Default)]
struct Source {
    files: HashMap<String, Vec<u8>>,
    /// `BulkStream.dat` and `MetaStream.dat`.
    streams: [Vec<u8>; 2],
    /// The sources of linked designs by the GUID of the link.
    links: HashMap<String, usize>,
}

type Archive<'a> = ZipArchive<Cursor<&'a [u8]>>;

fn open(bytes: &[u8]) -> Result<(Archive<'_>, Vec<String>), String> {
    let archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|error| format!("The Fusion 360 file is not a valid ZIP archive: {error}"))?;
    let names = archive
        .file_names()
        .map(|name| name.map(|name| name.into_owned()))
        .collect::<Result<Vec<String>, _>>()
        .map_err(|error| format!("Invalid Fusion 360 archive: {error}"))?;
    Ok((archive, names))
}

/// Reads a design, or all designs of an archive with linked ones. The first is
/// the one that the others are linked in.
fn read_sources(bytes: &[u8]) -> Result<Vec<Source>, String> {
    let (mut archive, names) = open(bytes)?;
    if !names.iter().any(|name| name == MANIFEST) {
        return Ok(vec![Source::read(archive, &names)?]);
    }
    let manifest = read_entry(&mut archive, MANIFEST)?;
    let manifest = JsonParser::parse(&manifest)?;
    let root = manifest
        .get("root")
        .and_then(Json::as_str)
        .ok_or("The Fusion 360 archive does not name its main design.")?;
    // Without the description the main design can still be shown.
    let links = read_entry(&mut archive, DESCRIPTION)
        .and_then(|data| JsonParser::parse(&data))
        .map(|description| links(&description))
        .unwrap_or_default();

    let mut order = vec![root.to_owned()];
    let mut sources = Vec::new();
    while let Some(name) = order.get(sources.len()).cloned() {
        let read = |archive: &mut Archive| {
            let data = read_entry(archive, &name)?;
            let (design, names) = open(&data)?;
            Source::read(design, &names)
        };
        let mut source = match read(&mut archive) {
            Ok(source) => source,
            Err(error) if sources.is_empty() => return Err(error),
            Err(_) => Source::default(),
        };
        for (role, file) in links.get(&name).into_iter().flatten() {
            if !names.contains(file) {
                continue;
            }
            let index = order.iter().position(|known| known == file);
            let index = index.unwrap_or_else(|| {
                order.push(file.clone());
                order.len() - 1
            });
            source.links.insert(role.clone(), index);
        }
        sources.push(source);
    }
    Ok(sources)
}

/// Lists the GUID and the file of every link for each file with links.
fn links(description: &Json) -> HashMap<String, Vec<(String, String)>> {
    fn list<'a>(value: &'a Json, key: &str) -> &'a [Json] {
        value.get(key).and_then(Json::as_array).unwrap_or_default()
    }
    let objects: Vec<&Json> = description
        .get("designDescription")
        .into_iter()
        .flat_map(|description| list(description, "designGraphs"))
        .flat_map(|graph| list(graph, "designObjects"))
        .collect();
    let id = |object: &Json| object.get("id").and_then(Json::as_usize);
    let file = |object: &Json| Some(object.get("relativePath")?.as_str()?.to_owned());
    let files: HashMap<usize, String> = objects
        .iter()
        .filter_map(|object| Some((id(object)?, file(object)?)))
        .collect();
    let mut output: HashMap<String, Vec<(String, String)>> = HashMap::new();
    for object in objects {
        let links = list(object, "references")
            .iter()
            .flat_map(|reference| list(reference, "relationships"))
            .filter_map(|link| {
                let role = link.get("metadata")?.get("neutronRole")?.as_str()?;
                Some((role.to_ascii_lowercase(), files.get(&id(link)?)?.clone()))
            });
        if let Some(file) = file(object) {
            output.entry(file).or_default().extend(links);
        }
    }
    output
}

impl Source {
    fn read(mut archive: Archive, names: &[String]) -> Result<Self, String> {
        let mut source = Self::default();
        // Other folders are for animations, drawings, or toolpaths of the same design.
        let Some(folder) = names
            .iter()
            .filter_map(|name| Some((name, name.split_once('/')?.0)))
            .max_by_key(|(name, folder)| (folder.contains("[Active]"), is_body_file(name)))
            .map(|(_, folder)| folder)
        else {
            return Ok(source);
        };
        for name in names {
            let Some(path) = name
                .strip_prefix(folder)
                .and_then(|path| path.strip_prefix('/'))
            else {
                continue;
            };
            if is_body_file(path) {
                let data = read_entry(&mut archive, name)?;
                let file = path.rsplit('/').next().unwrap_or(path);
                source.files.insert(file.to_owned(), data);
            } else if let Some((segment, stream)) = path.split_once('/') {
                // `Design1`, or `FusionDesignSegmentType1` in newer versions
                let index = match stream {
                    "BulkStream.dat" => 0,
                    "MetaStream.dat" => 1,
                    _ => continue,
                };
                if segment.starts_with("Design") || segment.starts_with("FusionDesign") {
                    source.streams[index] = read_entry(&mut archive, name)?;
                }
            }
        }
        Ok(source)
    }

    /// The bodies of all components, if their positions are not known.
    fn unplaced_parts(&self, source: usize, placement: DMat4) -> Vec<Part> {
        let mut names: Vec<_> = self.files.keys().cloned().collect();
        if names.iter().any(|name| name.ends_with(".smbh")) {
            names.retain(|name| name.ends_with(".smbh"));
        }
        names.sort();
        let part = |file| Part {
            source,
            file,
            placement,
            visible: Vec::new(),
        };
        names.into_iter().map(part).collect()
    }
}

fn is_body_file(name: &str) -> bool {
    name.ends_with(".smbh") || name.ends_with(".smb")
}

fn read_entry(archive: &mut Archive, name: &str) -> Result<Vec<u8>, String> {
    let error = |error: &dyn std::fmt::Display| format!("Failed to read '{name}': {error}");
    let file = archive.by_name(name).map_err(|e| error(&e))?;
    let mut data = Vec::new();
    file.take(MAX_ENTRY_BYTES + 1)
        .read_to_end(&mut data)
        .map_err(|e| error(&e))?;
    if data.len() as u64 > MAX_ENTRY_BYTES {
        return Err(error(&"the entry is too large"));
    }
    Ok(data)
}

fn append(output: &mut Vec<Triangle>, body: &[Triangle], placement: DMat4) -> Result<(), String> {
    if output.len() + body.len() > MAX_TRIANGLES {
        return Err("The Fusion 360 file has too many triangles.".to_owned());
    }
    let mirrored = placement.determinant() < 0.0;
    output.extend(body.iter().map(|triangle| {
        let [a, b, c] = triangle.map(|point| placement.transform_point3(point));
        if mirrored {
            [a, c, b]
        } else {
            [a, b, c]
        }
    }));
    Ok(())
}

// ---------------------------------------------------------------------------
// Design records
// ---------------------------------------------------------------------------

struct Part {
    source: usize,
    file: String,
    placement: DMat4,
    /// For the finished bodies, which are the last ones in the file.
    visible: Vec<bool>,
}

impl Part {
    /// Triangles of the visible bodies, and an error if faces are missing.
    fn tessellate(&self, data: &[u8]) -> Result<(Vec<Triangle>, Option<String>), String> {
        let model = Model::from_sab(data)?;
        let mut triangles = Vec::new();
        let mut last_error = None;
        for index in self.shown(&model.body_identities()) {
            let result = model.tessellate_body(index, &mut triangles);
            last_error = result.err().or(last_error);
        }
        Ok((triangles, last_error))
    }

    /// Indices of the bodies to show, from whether each body in the file has an
    /// identity. Bodies without one are only helpers. The first others may be
    /// the originals of base features, which Fusion never shows.
    fn shown(&self, bodies: &[bool]) -> Vec<usize> {
        let known = self.visible.len();
        let mut bodies: Vec<usize> = match bodies.iter().filter(|identity| **identity).count() {
            count if count >= known && known > 0 => {
                (0..bodies.len()).filter(|index| bodies[*index]).collect()
            }
            _ => (0..bodies.len()).collect(),
        };
        match bodies.len().checked_sub(known) {
            Some(originals) if originals < bodies.len() => {
                let finished = bodies.split_off(originals);
                let visible = finished.into_iter().zip(&self.visible);
                visible
                    .filter(|(_, shown)| **shown)
                    .map(|(i, _)| i)
                    .collect()
            }
            // Without a clear match it is better to show too much.
            _ => bodies,
        }
    }
}

struct Occurrence {
    id: u64,
    target: Target,
    placement: DMat4,
}

enum Target {
    Definition(u64),
    /// Another source.
    Linked(usize),
    Missing,
}

/// The components of a design, by the ids of their records.
struct Layout {
    /// Body files of the definitions, with the visibility of their bodies.
    files: HashMap<u64, Vec<(String, Vec<bool>)>>,
    /// Occurrences inside of the definitions.
    children: HashMap<u64, Vec<Occurrence>>,
    /// Definitions that are not inside of others.
    roots: Vec<u64>,
    /// Positions by the sorted ids of all occurrences on the way.
    positions: HashMap<Vec<u64>, DMat4>,
}

/// A component to place.
struct Step {
    source: usize,
    definition: u64,
    /// The source and the id of the occurrences on the way.
    path: Vec<(usize, u64)>,
    /// The placements of the components on the way including its own.
    placements: Vec<DMat4>,
}

/// Follows the occurrences from the first source. Also returns whether linked
/// designs are missing.
fn placed_parts(
    sources: &[Source],
    layouts: &[Option<Layout>],
) -> Result<(Vec<Part>, bool), String> {
    let mut parts = Vec::new();
    let mut pending = Vec::new();
    let mut missing = false;
    let enter = |source: usize,
                 path: Vec<(usize, u64)>,
                 placements: Vec<DMat4>,
                 pending: &mut Vec<Step>,
                 parts: &mut Vec<Part>| {
        match &layouts[source] {
            Some(layout) => pending.extend(layout.roots.iter().map(|&definition| Step {
                source,
                definition,
                path: path.clone(),
                placements: placements.clone(),
            })),
            None => parts.extend(sources[source].unplaced_parts(source, placements[path.len()])),
        }
    };
    enter(
        0,
        Vec::new(),
        vec![DMat4::IDENTITY],
        &mut pending,
        &mut parts,
    );
    let mut visited = 0;
    while let Some(step) = pending.pop() {
        visited += 1;
        if visited > MAX_OCCURRENCES || step.path.len() > MAX_DEPTH {
            return Err("The Fusion 360 file has too many components.".to_owned());
        }
        let Some(layout) = &layouts[step.source] else {
            continue;
        };
        let placement = step.placements[step.path.len()];
        for (file, visible) in layout.files.get(&step.definition).into_iter().flatten() {
            parts.push(Part {
                source: step.source,
                file: file.clone(),
                placement,
                visible: visible.clone(),
            });
        }
        for child in layout.children.get(&step.definition).into_iter().flatten() {
            let mut path = step.path.clone();
            path.push((step.source, child.id));
            // A position is relative to the component that its path starts in.
            let position = |start: usize| {
                let mut key: Vec<u64> = path[start..].iter().map(|(_, id)| *id).collect();
                key.sort_unstable();
                let positions = &layouts[path[start].0].as_ref()?.positions;
                Some(step.placements[start] * *positions.get(&key)?)
            };
            let placement = (0..path.len())
                .find_map(position)
                .unwrap_or(placement * child.placement);
            let mut placements = step.placements.clone();
            placements.push(placement);
            match child.target {
                Target::Definition(definition) => pending.push(Step {
                    source: step.source,
                    definition,
                    path,
                    placements,
                }),
                Target::Linked(source) => {
                    enter(source, path, placements, &mut pending, &mut parts);
                }
                Target::Missing => missing = true,
            }
        }
    }
    Ok((parts, missing))
}

struct Design<'a> {
    /// Class GUID and content of every record.
    records: HashMap<u64, (&'a str, &'a [u8])>,
}

fn contains(data: &[u8], part: &[u8]) -> bool {
    data.windows(part.len()).any(|window| window == part)
}

fn u32_at(data: &[u8], offset: usize) -> Option<u32> {
    let bytes = data.get(offset..offset.checked_add(4)?)?;
    Some(u32::from_le_bytes(bytes.try_into().ok()?))
}

fn u64_at(data: &[u8], offset: usize) -> Option<u64> {
    let bytes = data.get(offset..offset.checked_add(8)?)?;
    Some(u64::from_le_bytes(bytes.try_into().ok()?))
}

fn f64_at(data: &[u8], offset: usize) -> Option<f64> {
    u64_at(data, offset).map(f64::from_bits)
}

/// Reads a GUID with its length at `offset`, and returns the offset after it.
/// Some are longer than they should be.
fn guid_at(data: &[u8], offset: usize) -> Option<(&str, usize)> {
    let len = u32_at(data, offset).filter(|len| (36..=40).contains(len))? as usize;
    let text = data.get(offset + 4..offset + 40)?;
    let valid = text.iter().all(|c| c.is_ascii_hexdigit() || *c == b'-');
    let guid = std::str::from_utf8(text).ok().filter(|_| valid)?;
    Some((guid, offset + 4 + len))
}

/// Lists the class of every record id.
fn record_classes(meta: &[u8]) -> HashMap<u64, &str> {
    let mut classes = HashMap::new();
    let mut offset = 0;
    while offset + 40 <= meta.len() {
        let Some((class, end)) = guid_at(meta, offset) else {
            offset += 1;
            continue;
        };
        // The GUID of the base class or an empty text, a version, and a module
        // name precede the ids.
        offset = guid_at(meta, end).map_or(end + 4, |(_, end)| end);
        let Some(name_len) = u32_at(meta, offset + 4).filter(|len| *len <= 256) else {
            continue;
        };
        let start = offset + 8 + name_len as usize;
        let Some(count) = u32_at(meta, start).map(|count| count as usize) else {
            continue;
        };
        if count > meta.len().saturating_sub(start + 4) / 8 {
            continue;
        }
        for index in 0..count {
            if let Some(id) = u64_at(meta, start + 4 + index * 8) {
                classes.insert(id, class);
            }
        }
        offset = start + 4 + count * 8;
    }
    classes
}

/// Reads the start of a record: its type number as text and its id.
fn record_start(bulk: &[u8], offset: usize) -> Option<(&[u8], u64, usize)> {
    let len = u32_at(bulk, offset)? as usize;
    if !(1..=5).contains(&len) {
        return None;
    }
    let start = offset + 4 + len;
    let digits = bulk.get(offset + 4..start)?;
    let id = u64_at(bulk, start)?;
    digits
        .iter()
        .all(u8::is_ascii_digit)
        .then_some((digits, id, start + 8))
}

impl<'a> Design<'a> {
    fn parse(bulk: &'a [u8], meta: &'a [u8]) -> Option<Self> {
        let classes = record_classes(meta);
        let mut candidates = Vec::new();
        let mut types: HashMap<&str, HashMap<&[u8], HashSet<u64>>> = HashMap::new();
        for offset in 0..bulk.len() {
            if let Some((number, id, content)) = record_start(bulk, offset) {
                if let Some(class) = classes.get(&id) {
                    let ids = types.entry(class).or_default().entry(number).or_default();
                    ids.insert(id);
                    candidates.push((id, offset, content, number, *class));
                }
            }
        }
        // All records of a class have the same type number. Others are only
        // similar by chance, mostly with a number of another class.
        let mut uses: HashMap<&[u8], usize> = HashMap::new();
        for (number, ids) in types.values().flatten() {
            *uses.entry(number).or_default() += ids.len();
        }
        let types: HashMap<&str, &[u8]> = types
            .into_iter()
            .filter_map(|(class, numbers)| {
                let best = numbers.into_iter().max_by_key(|(number, ids)| {
                    let own = ids.len() * 2 > uses[number];
                    (ids.len(), own, *number)
                })?;
                Some((class, best.0))
            })
            .collect();
        let mut seen = HashSet::new();
        let starts: Vec<_> = candidates
            .into_iter()
            .filter(|(id, _, _, number, class)| types[class] == *number && seen.insert(*id))
            .map(|(id, offset, content, ..)| (id, offset, content))
            .collect();
        let mut records = HashMap::new();
        for (index, &(id, _, content)) in starts.iter().enumerate() {
            let end = starts.get(index + 1).map_or(bulk.len(), |next| next.1);
            if let Some(data) = bulk.get(content..end) {
                records.insert(id, (classes[&id], data));
            }
        }
        Some(Self { records }).filter(|design| !design.records.is_empty())
    }

    fn of_class(&self, class: &'a str) -> impl Iterator<Item = (u64, &'a [u8])> + '_ {
        let mut found: Vec<_> = self
            .records
            .iter()
            .filter(|(_, (guid, _))| guid.starts_with(class))
            .map(|(id, (_, data))| (*id, *data))
            .collect();
        found.sort_unstable_by_key(|(id, _)| *id);
        found.into_iter()
    }

    /// First reference to a record of a class.
    fn reference(&self, data: &[u8], class: &str) -> Option<u64> {
        self.references(data, class).next()
    }

    fn references<'b>(&'b self, data: &'b [u8], class: &'b str) -> impl Iterator<Item = u64> + 'b {
        (0..data.len())
            .filter(move |&offset| {
                data[offset] == 1 && data.get(offset + 9..offset + 11) == Some(&[0; 2])
            })
            .filter_map(move |offset| u64_at(data, offset + 1))
            .filter(move |id| {
                self.records
                    .get(id)
                    .is_some_and(|(guid, _)| guid.starts_with(class))
            })
    }

    /// References to records of a class in linked designs. These have a mark of
    /// the design, in newer files a number and in older ones a text, and the
    /// GUID of the class.
    fn linked_references<'b>(
        data: &'b [u8],
        class: &'b str,
    ) -> impl Iterator<Item = (u64, &'b [u8])> + 'b {
        (LINK_NUMBER_LEN..data.len()).filter_map(move |offset| {
            if data[offset - 1] != 0 || !guid_at(data, offset)?.0.starts_with(class) {
                return None;
            }
            [LINK_NUMBER_LEN, LINK_TEXT_LEN]
                .into_iter()
                .find_map(|len| {
                    let link = data.get(offset.checked_sub(len)?..offset)?;
                    (link[0] == 1 && link[9] == 1).then(|| Some((u64_at(link, 1)?, &link[10..])))?
                })
        })
    }

    /// Reads how the components are placed. `None` if they cannot be read.
    fn layout(&self, links: &HashMap<String, usize>) -> Option<Layout> {
        let mut files: HashMap<u64, Vec<(String, Vec<bool>)>> = HashMap::new();
        let owner = |link| {
            let mut definitions = self.of_class(DEFINITION);
            definitions.find(|(_, data)| contains(data, link))
        };
        for (_, data) in self.of_class(BODY_FILE) {
            let Some((file, link)) = body_file(data) else {
                continue;
            };
            // The only definition of a simple design may not name its file.
            let mut definitions = self.of_class(DEFINITION);
            let only = definitions.next().filter(|_| definitions.next().is_none());
            let (definition, _) = owner(link).or(only)?;
            let visible = self.visibility(link);
            files.entry(definition).or_default().push((file, visible));
        }
        for (_, data) in self.of_class(PLAIN_BODY_FILE) {
            let Some((file, link)) = body_file(data) else {
                continue;
            };
            let visible = self.visibility(link);
            if let Some((definition, _)) = owner(link).filter(|_| !visible.is_empty()) {
                files.entry(definition).or_default().push((file, visible));
            }
        }

        let mut components: HashMap<u64, Vec<Occurrence>> = HashMap::new();
        let mut placed = HashSet::new();
        for (id, data) in self.of_class(OCCURRENCE) {
            // The occurrence of the root is not inside of a component.
            let Some(parent) = self.reference(data, COMPONENT) else {
                continue;
            };
            let target = if let Some(definition) = self.reference(data, DEFINITION) {
                placed.insert(definition);
                Target::Definition(definition)
            } else {
                let link = texts(data).find_map(|text| links.get(&text).copied());
                link.map_or(Target::Missing, Target::Linked)
            };
            // Only current occurrences are listed in their component. The
            // records of others remain in the file.
            let listed = |(_, component): &(&str, &[u8])| {
                self.references(component, OCCURRENCE)
                    .any(|listed| listed == id)
            };
            if !self.records.get(&parent).is_some_and(listed) {
                continue;
            }
            components.entry(parent).or_default().push(Occurrence {
                id,
                target,
                placement: placement(data).map_or(DMat4::IDENTITY, |(matrix, _)| matrix),
            });
        }
        let children = self
            .of_class(DEFINITION)
            .filter_map(|(id, data)| {
                let component = self.reference(data, COMPONENT)?;
                Some((id, components.remove(&component)?))
            })
            .collect();
        Some(Layout {
            files,
            children,
            roots: self
                .of_class(DEFINITION)
                .map(|(id, _)| id)
                .filter(|id| !placed.contains(id))
                .collect(),
            // Later records replace earlier ones.
            positions: self
                .of_class(POSITION)
                .filter_map(|(_, data)| self.position(data))
                .collect(),
        })
    }

    /// Position of an occurrence, and the ids of all occurrences on the way to
    /// it. These are sorted, because their order in the record varies.
    fn position(&self, data: &[u8]) -> Option<(Vec<u64>, DMat4)> {
        let (matrix, end) = placement(data)?;
        let data = &data[..end - 128];
        let mut path: Vec<u64> = self.references(data, OCCURRENCE).collect();
        path.sort_unstable();
        path.dedup();
        // Different designs can have the same ids.
        let mut linked: Vec<_> = Self::linked_references(data, OCCURRENCE).collect();
        linked.sort_unstable();
        linked.dedup();
        path.extend(linked.into_iter().map(|(id, _)| id));
        path.sort_unstable();
        (1..=MAX_DEPTH)
            .contains(&path.len())
            .then_some((path, matrix))
    }

    /// Visibility of the finished bodies of a file, in their order.
    fn visibility(&self, link: &[u8]) -> Vec<bool> {
        let mut bodies: Vec<(u32, bool)> = self
            .of_class(BODY)
            .filter(|(_, data)| contains(data, link))
            .filter_map(|(_, data)| body_state(data))
            .collect();
        bodies.sort_unstable();
        bodies.into_iter().map(|(_, visible)| visible).collect()
    }
}

/// The GUIDs that are stored as UTF-16 text.
fn texts(data: &[u8]) -> impl Iterator<Item = String> + '_ {
    (0..data.len()).filter_map(|offset| text_at(data, offset))
}

/// Reads a GUID that is stored as UTF-16 text with its length.
fn text_at(data: &[u8], offset: usize) -> Option<String> {
    if u32_at(data, offset)? as usize != GUID_LEN {
        return None;
    }
    let start = offset + 4;
    data.get(start..start + GUID_LEN * 2)?
        .as_chunks::<2>()
        .0
        .iter()
        .map(|[low, high]| (*high == 0).then(|| char::from(low.to_ascii_lowercase())))
        .collect()
}

/// Name of the body file in a record, and the reference before it, which
/// the bodies of the file have too.
fn body_file(data: &[u8]) -> Option<(String, &[u8])> {
    let prefix: Vec<u8> = "BREP.".encode_utf16().flat_map(u16::to_le_bytes).collect();
    let start = data
        .windows(prefix.len())
        .position(|window| window == prefix)?;
    let len = u32_at(data, start.checked_sub(4)?)? as usize;
    let units: Vec<u16> = data
        .get(start..start.checked_add(len.checked_mul(2)?)?)?
        .as_chunks::<2>()
        .0
        .iter()
        .map(|unit| u16::from_le_bytes(*unit))
        .collect();
    let name = String::from_utf16(&units).ok()?;
    // A flag, an id, and two bytes, with one more byte before the length.
    let link = data.get(start.checked_sub(16)?..start - 5)?;
    (is_body_file(&name) && link[0] == 1).then_some((name, link))
}

/// Index of a body in its file, and whether it is visible.
fn body_state(data: &[u8]) -> Option<(u32, bool)> {
    let text_len = 4 + GUID_LEN * 2;
    let guid = (0..data.len()).find(|offset| text_at(data, *offset).is_some())?;
    let start = guid + text_len + 16;
    let index = u32_at(data, start)?;
    // Newer versions have one more flag after the index.
    [1, 0].into_iter().find_map(|extra| {
        let appearance = start + 4 + extra + 4;
        // A body with its own appearance has the id and four numbers of the
        // colour, others have a packed colour. Two flags follow.
        let flags = match text_at(data, appearance) {
            Some(_) => appearance + text_len + 16,
            None => {
                let unset = (-1.0f64).to_le_bytes().repeat(4);
                let flags = appearance + 4;
                data.get(flags + 2..)?
                    .starts_with(&unset)
                    .then_some(flags)?
            }
        };
        match data.get(flags..flags + 2)? {
            [1, visible @ (0 | 1)] => Some((index, *visible == 1)),
            _ => None,
        }
    })
}

/// Finds a row-major matrix without scaling, and returns the offset after it.
fn placement(data: &[u8]) -> Option<(DMat4, usize)> {
    (0..data.len().saturating_sub(127)).find_map(|offset| {
        let mut values = [0.0; 16];
        for (index, value) in values.iter_mut().enumerate().rev() {
            *value = f64_at(data, offset + index * 8)?;
            // Checking the last row first skips almost all offsets.
            if index >= 12 && *value != f64::from(u8::from(index == 15)) {
                return None;
            }
        }
        let rows = [0, 4, 8].map(|i| DVec3::new(values[i], values[i + 1], values[i + 2]));
        let orthonormal = rows.iter().all(|row| (row.length() - 1.0).abs() < 1.0e-6)
            && rows[0].dot(rows[1]).abs() < 1.0e-6
            && rows[1].dot(rows[2]).abs() < 1.0e-6
            && rows[2].dot(rows[0]).abs() < 1.0e-6;
        let finite = values.iter().all(|value| value.abs() < 1.0e9);
        (orthonormal && finite).then(|| (DMat4::from_cols_array(&values).transpose(), offset + 128))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn load(name: &str) -> RawMesh {
        let bytes = std::fs::read(format!("tests/fixtures/{name}")).unwrap();
        let (mesh, warning) = parse(&bytes).unwrap();
        assert_eq!(warning, None);
        mesh
    }

    fn check(mesh: &RawMesh, min: [f32; 3], max: [f32; 3], volume: f64) {
        let low = mesh.vertices.iter().copied().reduce(Vec3::min).unwrap();
        let high = mesh.vertices.iter().copied().reduce(Vec3::max).unwrap();
        for (value, expected) in [(low, min), (high, max)] {
            let error = (value - Vec3::from(expected)).abs().max_element();
            assert!(error < 0.05, "{value} instead of {expected:?}");
        }
        let total: f64 = mesh
            .triangles
            .iter()
            .map(|triangle| {
                let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].as_dvec3());
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        assert!(
            (total - volume).abs() < volume * 0.01,
            "volume {total} instead of {volume}"
        );
    }

    #[test]
    fn places_the_components_of_an_assembly() {
        // Sizes and volume of the 15 solids in the STEP export of the author.
        check(
            &load("example.f3d"),
            [-106.29, -63.1, -497.3],
            [106.29, 121.0, 540.7],
            718_269.8,
        );
    }

    #[test]
    fn skips_hidden_bodies() {
        // The STEP export does not have the hidden body either.
        check(
            &load("example_hidden_body.f3d"),
            [-12.75, -5.0, -12.75],
            [12.75, 115.0, 12.75],
            22_067.4,
        );
    }

    #[test]
    fn skips_the_originals_of_base_features() {
        let part = |visible: &[bool]| Part {
            source: 0,
            file: String::new(),
            placement: DMat4::IDENTITY,
            visible: visible.to_vec(),
        };
        assert_eq!(part(&[true, false, true]).shown(&[true; 3]), [0, 2]);
        assert_eq!(part(&[true, false, true]).shown(&[true; 5]), [2, 4]);
        // A helper body without an identity is not in the design.
        assert_eq!(part(&[true]).shown(&[true, false]), [0]);
        // Unknown bodies are shown.
        assert_eq!(part(&[]).shown(&[true, false]), [0, 1]);
        assert_eq!(part(&[false, false, false]).shown(&[true; 2]), [0, 1]);
    }

    /// A flag and an id, as records refer to each other.
    fn link(id: u64) -> Vec<u8> {
        [&[1][..], &id.to_le_bytes(), &[0, 0]].concat()
    }

    fn guid() -> Vec<u8> {
        let text = "0123abcd-0123-0123-0123-0123456789ab";
        let units = text.encode_utf16().flat_map(u16::to_le_bytes);
        (GUID_LEN as u32)
            .to_le_bytes()
            .into_iter()
            .chain(units)
            .collect()
    }

    /// The first body in its file, with the data that follows the index.
    fn body_record(state: &[u8]) -> Vec<u8> {
        [&guid()[..], &[0; 16], &1u32.to_le_bytes(), state].concat()
    }

    #[test]
    fn reads_the_visibility_of_bodies_with_an_appearance() {
        for visible in [0, 1] {
            let colour = [0.5f32, 0.5, 0.5, 1.0].map(f32::to_le_bytes).concat();
            let state = [&[1, 25, 0, 0, 0][..], &guid(), &colour, &[1, visible]].concat();
            let expected = Some((1, visible == 1));
            assert_eq!(body_state(&body_record(&state)), expected);
            // Older versions do not have the first flag.
            assert_eq!(body_state(&body_record(&state[1..])), expected);
        }
        assert_eq!(body_state(&body_record(&[])), None);
        assert_eq!(body_state(&[]), None);
    }

    #[test]
    fn places_linked_designs() {
        // The tail is linked by another linked design.
        check(
            &load("example.f3z"),
            [-79.45, -109.38, -19.57],
            [79.45, 58.35, 81.10],
            26_143.4,
        );
    }

    #[test]
    fn reports_linked_designs_that_are_missing() {
        let bytes = std::fs::read("tests/fixtures/example.f3z").unwrap();
        let mut archive = ZipArchive::new(Cursor::new(&bytes[..])).unwrap();
        let mut output = zip::ZipWriter::new(Cursor::new(Vec::new()));
        for index in 0..archive.len() {
            let file = archive.by_index_raw(index).unwrap();
            if !file.name().unwrap().starts_with("341f80bb") {
                output.raw_copy_file(file).unwrap();
            }
        }
        let bytes = output.finish().unwrap().into_inner();
        let (mesh, warning) = parse(&bytes).unwrap();
        assert!(!mesh.triangles.is_empty());
        assert_eq!(
            warning.as_deref(),
            Some("Some linked designs are not in the file.")
        );
    }

    #[test]
    fn follows_the_components_that_are_listed() {
        let file = |name: &str, link: Vec<u8>| {
            let text: Vec<u8> = name.encode_utf16().flat_map(u16::to_le_bytes).collect();
            [
                link,
                vec![0],
                (name.len() as u32).to_le_bytes().to_vec(),
                text,
            ]
            .concat()
        };
        let body = |file: Vec<u8>, visible: u8| {
            let colour = [&[1][..], &[0; 8], &[1, visible]].concat();
            [
                file,
                body_record(&colour),
                (-1.0f64).to_le_bytes().repeat(4),
            ]
            .concat()
        };
        // The root component 2 lists occurrence 10, but not 11. The files have
        // the ids 100 and 101, and 102 is a sketch that no definition owns.
        let content = [
            (1, DEFINITION, link(2)),
            (2, COMPONENT, link(10)),
            (3, DEFINITION, [link(4), link(100)].concat()),
            (4, COMPONENT, Vec::new()),
            (5, DEFINITION, [link(6), link(101)].concat()),
            (6, COMPONENT, Vec::new()),
            (10, OCCURRENCE, [link(3), link(2)].concat()),
            (11, OCCURRENCE, [link(5), link(2)].concat()),
            (20, PLAIN_BODY_FILE, file("BREP.shown.smb", link(100))),
            (21, PLAIN_BODY_FILE, file("BREP.removed.smb", link(101))),
            (22, PLAIN_BODY_FILE, file("BREP.sketch.smb", link(102))),
            (30, BODY, body(link(100), 1)),
            (31, BODY, body(link(101), 1)),
        ];
        let records = content
            .iter()
            .map(|(id, class, data)| (*id, (*class, data.as_slice())))
            .collect();
        let layout = Design { records }.layout(&HashMap::new());
        let (parts, missing) = placed_parts(&[Source::default()], &[layout]).unwrap();
        assert!(!missing);
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].file, "BREP.shown.smb");
        assert_eq!(parts[0].visible, [true]);
    }

    #[test]
    fn shows_all_bodies_without_the_design_records() {
        assert!(Design::parse(b"", b"").is_none());
        assert!(Design::parse(&[1; 64], &[36; 200]).is_none());
    }

    #[test]
    fn rejects_invalid_files() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not a zip archive").is_err());
    }
}
