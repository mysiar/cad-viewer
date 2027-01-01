//! Finds the part files of an assembly.

use super::file_name;
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};

const EXTENSION: &str = ".sldprt";
/// How many folders above the assembly can have parts.
const MAX_LEVELS: usize = 4;
const MAX_SEARCH_DEPTH: usize = 6;
const MAX_SEARCHED: usize = 20_000;

pub struct Finder {
    base: PathBuf,
    /// The folders that had the assembly when it was saved.
    saved: Vec<String>,
    /// The names in the folders that were used already.
    folders: HashMap<PathBuf, Vec<String>>,
    /// All parts below the folder of the assembly by their name in lower case.
    below: Option<HashMap<String, PathBuf>>,
}

impl Finder {
    /// Starts at the folder of an assembly, which could be somewhere else when
    /// it was saved.
    pub fn new(base: &Path, saved: &str) -> Self {
        let mut saved = segments(saved);
        saved.pop();
        Self {
            base: std::path::absolute(base).unwrap_or_else(|_| base.to_owned()),
            saved,
            folders: HashMap::new(),
            below: None,
        }
    }

    /// Returns the current place of a part file with its path when the assembly
    /// was saved.
    pub fn find(&mut self, saved: &str) -> Option<PathBuf> {
        let name = file_name(saved).to_lowercase();
        let path = segments(saved);
        if !name.ends_with(EXTENSION) || path.is_empty() {
            return None;
        }
        if let Some(found) = self.look_up(0, &path[path.len() - 1..]) {
            return Some(found);
        }
        // The same way from the assembly to the part as before.
        let common = path
            .iter()
            .zip(&self.saved)
            .take_while(|(a, b)| a.to_lowercase() == b.to_lowercase())
            .count();
        let up = self.saved.len() - common;
        if common > 0 && up <= MAX_LEVELS {
            if let Some(found) = self.look_up(up, &path[common..]) {
                return Some(found);
            }
        }
        // The last folders of the path, which can be next to other ones now.
        for start in 0..path.len() - 1 {
            for up in 0..=MAX_LEVELS {
                if let Some(found) = self.look_up(up, &path[start..]) {
                    return Some(found);
                }
            }
        }
        if self.below.is_none() {
            self.below = Some(search(&self.base));
        }
        self.below.as_ref()?.get(&name).cloned()
    }

    /// Looks for a file some levels above the assembly, in any letter case.
    fn look_up(&mut self, up: usize, path: &[String]) -> Option<PathBuf> {
        let mut place = self.base.ancestors().nth(up)?.to_owned();
        for segment in path {
            let names = self.folders.entry(place.clone()).or_insert_with(|| {
                let entries = std::fs::read_dir(&place).into_iter().flatten().flatten();
                entries
                    .filter_map(|entry| entry.file_name().into_string().ok())
                    .collect()
            });
            let lower = segment.to_lowercase();
            let name = names
                .iter()
                .find(|name| *name == segment)
                .or_else(|| names.iter().find(|name| name.to_lowercase() == lower))?;
            place.push(name);
        }
        place.is_file().then_some(place)
    }
}

/// The folders and the name of a Windows path without the drive.
fn segments(path: &str) -> Vec<String> {
    path.split(['\\', '/'])
        .filter(|segment| !matches!(*segment, "" | "." | "..") && !segment.contains(':'))
        .map(str::to_owned)
        .collect()
}

fn search(base: &Path) -> HashMap<String, PathBuf> {
    let mut found = HashMap::new();
    let mut folders = VecDeque::from([(base.to_owned(), 0)]);
    let mut searched = 0;
    while let Some((folder, depth)) = folders.pop_front() {
        let Ok(entries) = std::fs::read_dir(&folder) else {
            continue;
        };
        let mut entries: Vec<_> = entries.flatten().collect();
        entries.sort_by_key(std::fs::DirEntry::file_name);
        for entry in entries {
            searched += 1;
            if searched > MAX_SEARCHED {
                return found;
            }
            // Links are skipped, as they can lead back to the same folder.
            let Ok(kind) = entry.file_type() else {
                continue;
            };
            let name = entry.file_name().to_string_lossy().to_lowercase();
            if kind.is_dir() && depth < MAX_SEARCH_DEPTH {
                folders.push_back((entry.path(), depth + 1));
            } else if kind.is_file() && name.ends_with(EXTENSION) {
                found.entry(name).or_insert_with(|| entry.path());
            }
        }
    }
    found
}
