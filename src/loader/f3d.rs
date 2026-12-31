//! Autodesk Fusion 360 archive (`.f3d`) loader.
//!
//! An archive stores the finished bodies of every component as ACIS data in a
//! `.smbh` file. (The `.smb` files next to them only have sketch profiles and
//! construction bodies.) How the components are placed is described by the
//! undocumented `BulkStream.dat`: records with a type number, an id, and
//! references to other records. The type numbers differ between files, but
//! `MetaStream.dat` lists the record ids of every class by the GUID of the class.

use super::acis::Model;
use super::brep::{weld, Triangle};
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
/// Names the file with the bodies of a definition.
const BODY_FILE: &str = "74CA4562-59F8-4C97-8AD1-F8297C21F9AA";
/// A single body with its visibility.
const BODY: &str = "D3937028";

/// Marks the original bodies of a base feature.
const BASE_BODY: &[u8] = b"BASEFEAT_PM_BODY";

/// Fusion always stores centimetres; the unit in `.smbh` headers is not reliable.
const UNIT_MM: f64 = 10.0;
const MAX_ENTRY_BYTES: u64 = 512 * 1024 * 1024;
const MAX_DEPTH: usize = 64;
const MAX_OCCURRENCES: usize = 100_000;
const MAX_TRIANGLES: usize = 50_000_000;

pub fn parse(bytes: &[u8]) -> Result<(RawMesh, Option<String>), String> {
    if bytes.is_empty() {
        return Err("The F3D file is empty.".to_owned());
    }
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|error| format!("The F3D file is not a valid ZIP archive: {error}"))?;
    let names = archive
        .file_names()
        .map(|name| name.map(|name| name.into_owned()))
        .collect::<Result<Vec<String>, _>>()
        .map_err(|error| format!("Invalid F3D archive: {error}"))?;
    // Other folders are for animations, drawings, or toolpaths of the same design.
    let folder = names
        .iter()
        .filter(|name| name.ends_with(".smbh"))
        .filter_map(|name| name.split_once('/').map(|(folder, _)| folder))
        .max_by_key(|folder| folder.contains("[Active]"))
        .ok_or_else(|| "The F3D file does not contain any solid bodies.".to_owned())?;

    let mut files = HashMap::new();
    let mut streams = [Vec::new(), Vec::new()];
    for name in &names {
        let Some(path) = name
            .strip_prefix(folder)
            .and_then(|path| path.strip_prefix('/'))
        else {
            continue;
        };
        if path.ends_with(".smbh") {
            let data = read_entry(&mut archive, name)?;
            let file = path.rsplit('/').next().unwrap_or(path);
            files.insert(file.to_owned(), data);
        } else if let Some((segment, stream)) = path.split_once('/') {
            // `Design1`, or `FusionDesignSegmentType1` in newer versions
            let index = match stream {
                "BulkStream.dat" => 0,
                "MetaStream.dat" => 1,
                _ => continue,
            };
            if segment.starts_with("Design") || segment.starts_with("FusionDesign") {
                streams[index] = read_entry(&mut archive, name)?;
            }
        }
    }

    let mut last_error = None;
    let mut models = HashMap::new();
    for (name, data) in &files {
        match Model::from_sab(data).and_then(|model| model.tessellate_bodies()) {
            Ok(bodies) => {
                models.insert(name.as_str(), bodies);
            }
            Err(error) => last_error = Some(error),
        }
    }

    let mut warnings = Vec::new();
    let mut triangles = Vec::new();
    let [bulk, meta] = &streams;
    match Design::parse(bulk, meta).and_then(|design| design.placed_files()) {
        Some(parts) => {
            for part in parts {
                let Some(bodies) = models.get(part.file.as_str()) else {
                    continue;
                };
                // Without a clear match it is better to show too much.
                let all = part.visible.len() != bodies.len();
                for (index, body) in bodies.iter().enumerate() {
                    if all || part.visible[index] {
                        append(&mut triangles, body, part.placement)?;
                    }
                }
            }
        }
        None => {
            if files.len() > 1 {
                warnings.push("The positions of the components could not be read.");
            }
            let mut order: Vec<_> = models.iter().collect();
            order.sort_by_key(|(name, _)| **name);
            for (_, bodies) in order {
                for body in bodies {
                    append(&mut triangles, body, DMat4::IDENTITY)?;
                }
            }
        }
    }
    if models.len() < files.len() {
        warnings.push("Some components could not be read.");
    }
    if triangles.is_empty() {
        return Err(
            last_error.unwrap_or_else(|| "The F3D file does not have any visible bodies.".into())
        );
    }
    let warning = (!warnings.is_empty()).then(|| warnings.join(" "));
    Ok((weld(&triangles, UNIT_MM)?, warning))
}

fn read_entry(archive: &mut ZipArchive<Cursor<&[u8]>>, name: &str) -> Result<Vec<u8>, String> {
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
        return Err("The F3D file has too many triangles.".to_owned());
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
    file: String,
    placement: DMat4,
    /// For every body of the file in order.
    visible: Vec<bool>,
}

struct Occurrence {
    id: u64,
    definition: u64,
    placement: DMat4,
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
        // All records of a class have the same type number; others are only
        // similar by chance.
        let types: HashMap<&str, &[u8]> = types
            .into_iter()
            .filter_map(|(class, numbers)| {
                let best = numbers
                    .into_iter()
                    .max_by_key(|(number, ids)| (ids.len(), *number))?;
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
        (0..data.len())
            .filter(|&offset| {
                data[offset] == 1 && data.get(offset + 9..offset + 11) == Some(&[0; 2])
            })
            .filter_map(|offset| u64_at(data, offset + 1))
            .find(|id| {
                self.records
                    .get(id)
                    .is_some_and(|(guid, _)| guid.starts_with(class))
            })
    }

    /// Follows the occurrences from the root. `None` if they cannot be read.
    fn placed_files(&self) -> Option<Vec<Part>> {
        let mut files: HashMap<u64, Vec<(String, Vec<bool>)>> = HashMap::new();
        for (_, data) in self.of_class(BODY_FILE) {
            let Some((file, link)) = body_file(data) else {
                continue;
            };
            let (definition, content) = self
                .of_class(DEFINITION)
                .find(|(_, definition)| contains(definition, link))?;
            let visible = self.visibility(content, link);
            files.entry(definition).or_default().push((file, visible));
        }

        let mut children: HashMap<u64, Vec<Occurrence>> = HashMap::new();
        let mut placed = HashSet::new();
        for (id, data) in self.of_class(OCCURRENCE) {
            // The occurrence of the root is not inside of a component.
            let Some(parent) = self.reference(data, COMPONENT) else {
                continue;
            };
            let definition = self.reference(data, DEFINITION)?;
            placed.insert(definition);
            children.entry(parent).or_default().push(Occurrence {
                id,
                definition,
                placement: placement(data).map_or(DMat4::IDENTITY, |(matrix, _)| matrix),
            });
        }
        // Later records replace earlier ones.
        let positions: HashMap<Vec<u64>, DMat4> = self
            .of_class(POSITION)
            .filter_map(|(_, data)| position(data))
            .collect();

        // Every step has the path of occurrences, and the placements of the
        // components on the way including its own.
        let mut pending: Vec<(u64, Vec<u64>, Vec<DMat4>)> = self
            .of_class(DEFINITION)
            .filter(|(id, _)| !placed.contains(id))
            .map(|(id, _)| (id, Vec::new(), vec![DMat4::IDENTITY]))
            .collect();
        let mut parts = Vec::new();
        let mut visited = 0;
        while let Some((definition, path, placements)) = pending.pop() {
            visited += 1;
            if visited > MAX_OCCURRENCES || path.len() > MAX_DEPTH {
                return None;
            }
            let placement = placements[path.len()];
            for (file, visible) in files.get(&definition).into_iter().flatten() {
                parts.push(Part {
                    file: file.clone(),
                    placement,
                    visible: visible.clone(),
                });
            }
            let component = self.reference(self.records.get(&definition)?.1, COMPONENT);
            for child in component
                .and_then(|id| children.get(&id))
                .into_iter()
                .flatten()
            {
                let mut path = path.clone();
                path.push(child.id);
                // A position is relative to the component that its path starts in.
                let placement = (0..path.len())
                    .find_map(|start| Some(placements[start] * *positions.get(&path[start..])?))
                    .unwrap_or(placement * child.placement);
                let mut placements = placements.clone();
                placements.push(placement);
                pending.push((child.definition, path, placements));
            }
        }
        Some(parts).filter(|parts| !parts.is_empty())
    }

    /// Visibility of the bodies of a definition, in the order of its file:
    /// original bodies of base features, then those that refer to the file.
    fn visibility(&self, definition: &[u8], link: &[u8]) -> Vec<bool> {
        let mut bodies: Vec<(bool, u32, bool)> = self
            .of_class(BODY)
            .filter_map(|(_, data)| {
                let finished = contains(data, link);
                let original = || {
                    let owner = data.get(data.len().checked_sub(link.len())?..)?;
                    (contains(data, BASE_BODY) && owner[0] == 1 && contains(definition, owner))
                        .then_some(())
                };
                if !finished {
                    original()?;
                }
                let (index, visible) = body_state(data)?;
                Some((finished, index, visible))
            })
            .collect();
        bodies.sort_unstable();
        bodies.into_iter().map(|(_, _, visible)| visible).collect()
    }
}

/// Name of the `.smbh` file in a record, and the reference before it, which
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
    (name.ends_with(".smbh") && link[0] == 1).then_some((name, link))
}

/// Index of a body in its file, and whether it is visible.
fn body_state(data: &[u8]) -> Option<(u32, bool)> {
    // Four unset numbers and an opacity follow the visibility.
    let mut marker = Vec::new();
    for _ in 0..4 {
        marker.extend_from_slice(&(-1.0f64).to_le_bytes());
    }
    marker.extend_from_slice(&1.0f32.to_le_bytes());
    let start = data
        .windows(marker.len())
        .position(|window| window == marker)?;
    let index = u32_at(data, start.checked_sub(15)?)?;
    match data[start - 1] {
        0 => Some((index, false)),
        1 => Some((index, true)),
        _ => None,
    }
}

/// Path of occurrences and their position.
fn position(data: &[u8]) -> Option<(Vec<u64>, DMat4)> {
    let (matrix, end) = placement(data)?;
    let count = u32_at(data, end)? as usize;
    if !(1..=MAX_DEPTH).contains(&count) {
        return None;
    }
    let path = (0..count)
        .map(|index| u64_at(data, end + 5 + index * 11))
        .collect::<Option<_>>()?;
    Some((path, matrix))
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
