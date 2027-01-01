//! The files that an assembly refers to, from the stream `UFRxDoc`.
//!
//! The stream starts with the paths of all files. Each path is followed by the
//! id of the file. Then there is a block per file with numbered properties,
//! and the components with some of the same properties. The layout between them
//! depends on the version, so only the known parts are looked up.

use super::super::files::file_name;
use super::super::rse::{read_text, read_u32, Id};
use std::collections::HashMap;

const MAX_PATH_LEN: usize = 520;
const MAX_NUMBER_LEN: usize = 60;
/// How far behind a path the id of the file can be.
const ID_RANGE: usize = 400;
/// How far behind its number the properties of a component can start.
const PROPERTY_RANGE: usize = 30;
const MAX_VALUES: u8 = 8;
const MAX_NAME_LEN: usize = 260;

/// The id of the file.
const FILE: u8 = 0x03;
/// The ids that are also in the records of the components.
const STATE: u8 = 0x11;
const SHAPE: u8 = 0x17;
/// The id that is also in the list of components.
const CONTENT: u8 = 0x12;

/// The names that are shown for the components of a file.
const NAMES: [u8; 2] = [0x05, 0x1e];

pub struct References {
    /// The path of the assembly itself when it was saved.
    pub own: String,
    paths: Vec<String>,
    states: HashMap<Id, Vec<usize>>,
    shapes: HashMap<Id, Vec<usize>>,
    /// The files of components by their number.
    components: HashMap<u32, usize>,
    /// The files of sub-assemblies with a listed component.
    parents: HashMap<u32, usize>,
    /// The files with a name, in lower case.
    names: HashMap<String, Vec<usize>>,
}

struct Property {
    offset: usize,
    tag: u8,
    value: Id,
}

impl References {
    pub fn read(data: &[u8]) -> Self {
        let found = paths(data);
        let end = found.last().map_or(0, |(end, _)| *end);
        let mut ids = HashMap::new();
        for (index, (start, _)) in found.iter().enumerate() {
            let limit = found
                .get(index + 1)
                .map_or(start + ID_RANGE, |(end, path)| {
                    end - path.encode_utf16().count() * 2
                })
                .min(data.len());
            for id in data[*start..limit.max(*start)].windows(16) {
                if let Ok(id) = Id::try_from(id) {
                    if id != Id::default() {
                        ids.entry(id).or_insert(index);
                    }
                }
            }
        }

        let properties = properties(data, end);
        let mut states: HashMap<Id, Vec<usize>> = HashMap::new();
        let mut shapes: HashMap<Id, Vec<usize>> = HashMap::new();
        let mut contents: HashMap<Id, usize> = HashMap::new();
        let mut file = None;
        let mut content = None;
        for property in &properties {
            match property.tag {
                CONTENT => content = Some(property.value),
                FILE => {
                    file = ids.get(&property.value).copied();
                    if let (Some(file), Some(content)) = (file, content) {
                        contents.insert(content, file);
                    }
                }
                tag => {
                    let map = if tag == STATE {
                        &mut states
                    } else {
                        &mut shapes
                    };
                    if let Some(file) = file {
                        add(map.entry(property.value).or_default(), file);
                    }
                }
            }
        }

        let mut names: HashMap<String, Vec<usize>> = HashMap::new();
        for (index, (_, path)) in found.iter().enumerate().skip(1) {
            let name = file_name(path).to_lowercase();
            let stem = name.rsplit_once('.').map_or(&*name, |(stem, _)| stem);
            add(names.entry(stem.to_owned()).or_default(), index);
        }
        for (offset, name) in shown_names(data, end) {
            let block = properties
                .iter()
                .take_while(|property| property.offset < offset)
                .filter(|property| property.tag == FILE)
                .last();
            if let Some(&file) = block.and_then(|block| ids.get(&block.value)) {
                add(names.entry(name.to_lowercase()).or_default(), file);
            }
        }

        let mut components = HashMap::new();
        let mut parents = HashMap::new();
        for property in properties.iter().filter(|property| property.tag == CONTENT) {
            let Some(&file) = contents.get(&property.value) else {
                continue;
            };
            if let Some((number, nested)) = number_before(data, property.offset) {
                let map = if nested {
                    &mut parents
                } else {
                    &mut components
                };
                map.entry(number).or_insert(file);
            }
        }
        let paths: Vec<String> = found.into_iter().map(|(_, path)| path).collect();
        Self {
            own: paths.first().cloned().unwrap_or_default(),
            paths,
            states,
            shapes,
            components,
            parents,
            names,
        }
    }

    /// Returns the path of the file of a component, by its number and the two
    /// ids in its record.
    pub fn file(&self, number: u32, state: &Id, shape: &Id) -> Option<&str> {
        let lookup = |map: &HashMap<Id, Vec<usize>>, id: &Id| {
            let known = (*id != Id::default()).then(|| map.get(id)).flatten();
            known.cloned().unwrap_or_default()
        };
        let states = lookup(&self.states, state);
        let index = match states[..] {
            [file] => Some(file),
            _ => self
                .components
                .get(&number)
                .copied()
                .or_else(|| states.first().copied())
                .or_else(|| self.parents.get(&number).copied())
                .or_else(|| match lookup(&self.shapes, shape)[..] {
                    [file] => Some(file),
                    _ => None,
                }),
        };
        // Without any other files there is no doubt.
        let index = index.or((self.paths.len() == 2).then_some(1));
        index.map(|index| self.paths[index].as_str())
    }
}

impl References {
    /// Returns the path of the only file with the name of a component, which
    /// has the number of the copy at the end.
    pub fn named(&self, component: &str) -> Option<&str> {
        let (name, _) = component.rsplit_once(':')?;
        let files = self.names.get(&name.to_lowercase())?;
        let path = self.paths.get(*files.first()?)?;
        let same =
            |file: &usize| file_name(&self.paths[*file]).eq_ignore_ascii_case(file_name(path));
        files.iter().all(same).then_some(path)
    }
}

fn add(files: &mut Vec<usize>, file: usize) {
    if !files.contains(&file) {
        files.push(file);
    }
}

/// Finds the names in the blocks of the files.
fn shown_names(data: &[u8], start: usize) -> impl Iterator<Item = (usize, String)> + '_ {
    let windows = data.get(start..).unwrap_or(&[]).windows(7).enumerate();
    windows.filter_map(move |(index, window)| {
        let [0 | 1, tag, 1, 0, 0, 0, again] = window else {
            return None;
        };
        if tag != again || !NAMES.contains(tag) {
            return None;
        }
        let (name, _) = read_text(data, start + index + window.len(), MAX_NAME_LEN)?;
        (!name.is_empty()).then_some((start + index, name))
    })
}

/// Finds the paths of parts and assemblies with the offsets of their ends.
fn paths(data: &[u8]) -> Vec<(usize, String)> {
    let mut output: Vec<(usize, String)> = Vec::new();
    for start in 0..data.len().saturating_sub(8) {
        if output.last().is_some_and(|(end, _)| start < *end) {
            continue;
        }
        let Some(5..=MAX_PATH_LEN) = read_u32(data, start).map(|length| length as usize) else {
            continue;
        };
        let Some((path, end)) = read_text(data, start, MAX_PATH_LEN) else {
            continue;
        };
        let lower = path.to_lowercase();
        if (lower.ends_with(".ipt") || lower.ends_with(".iam")) && !path.contains('\0') {
            output.push((end, path));
        }
    }
    output
}

/// Finds the first values of the needed properties. A property has its number,
/// the count of its values, and each value with the number in front again.
fn properties(data: &[u8], start: usize) -> Vec<Property> {
    let mut output = Vec::new();
    for (index, window) in data.get(start..).unwrap_or(&[]).windows(23).enumerate() {
        let [0 | 1, tag @ (FILE | STATE | CONTENT | SHAPE), 1..=MAX_VALUES, 0, 0, 0, again, value @ ..] =
            window
        else {
            continue;
        };
        if tag != again {
            continue;
        }
        if let Ok(value) = Id::try_from(value) {
            output.push(Property {
                offset: start + index,
                tag: *tag,
                value,
            });
        }
    }
    output
}

/// Reads the number of a component that is shortly before its properties, and
/// whether it is inside of a sub-assembly, as in `11:1`.
fn number_before(data: &[u8], offset: usize) -> Option<(u32, bool)> {
    let first = offset.saturating_sub(PROPERTY_RANGE + MAX_NUMBER_LEN * 2);
    (first..offset).rev().find_map(|start| {
        let (text, end) = read_text(data, start, MAX_NUMBER_LEN)?;
        if text.is_empty() || end > offset || offset - end > PROPERTY_RANGE {
            return None;
        }
        let mut numbers = text.split(':');
        let number = numbers.next()?.parse().ok()?;
        let mut nested = false;
        for other in numbers {
            other.parse::<u32>().ok()?;
            nested = true;
        }
        Some((number, nested))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(value: &str) -> Vec<u8> {
        let units: Vec<u16> = value.encode_utf16().collect();
        let mut output = (units.len() as u32).to_le_bytes().to_vec();
        output.extend(units.iter().flat_map(|unit| unit.to_le_bytes()));
        output
    }

    fn property(tag: u8, value: &[u8]) -> Vec<u8> {
        [&[0, tag, 1, 0, 0, 0, tag][..], value].concat()
    }

    #[test]
    fn finds_files_by_ids_numbers_and_names() {
        let mut data = vec![0; 20];
        for (path, id) in [(r"C:\top.iam", 1), (r"C:\a.ipt", 2), (r"C:\b.ipt", 3)] {
            data.extend(text(path));
            data.extend([id; 16]);
        }
        for (file, other) in [(2, 20), (3, 30)] {
            data.extend(property(CONTENT, &[other; 16]));
            data.extend(property(FILE, &[file; 16]));
            data.extend(property(STATE, &[other + 1; 16]));
        }
        data.extend(property(NAMES[0], &text("Renamed")));
        data.extend(text("7"));
        data.extend([0; 4]);
        data.extend(property(CONTENT, &[20; 16]));

        let references = References::read(&data);
        let none = Id::default();
        assert_eq!(references.own, r"C:\top.iam");
        assert_eq!(references.file(9, &[31; 16], &none), Some(r"C:\b.ipt"));
        assert_eq!(references.file(7, &none, &none), Some(r"C:\a.ipt"));
        assert_eq!(references.file(9, &none, &none), None);
        assert_eq!(references.named("A:2"), Some(r"C:\a.ipt"));
        assert_eq!(references.named("renamed:1"), Some(r"C:\b.ipt"));
        assert_eq!(references.named("other:1"), None);
    }
}
