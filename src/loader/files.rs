//! Finds the files that an assembly refers to.

use std::collections::{BTreeSet, HashMap, VecDeque};
use std::path::{Path, PathBuf};

/// How many folders above the assembly can have its files.
const MAX_LEVELS: usize = 4;
const MAX_SEARCH_DEPTH: usize = 6;
const MAX_SEARCHED: usize = 20_000;
const MAX_NAMED: usize = 3;

pub struct Finder {
    base: PathBuf,
    /// The folders that had the assembly when it was saved.
    saved: Vec<String>,
    /// The names in the folders that were used already.
    folders: HashMap<PathBuf, Vec<String>>,
    /// All files below the folder of the assembly by their name in lower case.
    below: Option<HashMap<String, PathBuf>>,
    /// The endings that the files can have, in lower case.
    extensions: &'static [&'static str],
}

impl Finder {
    /// Starts at the folder of an assembly, which could be somewhere else when
    /// it was saved.
    pub fn new(base: &Path, saved: &str, extensions: &'static [&'static str]) -> Self {
        let mut saved = segments(saved);
        saved.pop();
        Self {
            base: std::path::absolute(base).unwrap_or_else(|_| base.to_owned()),
            saved,
            folders: HashMap::new(),
            below: None,
            extensions,
        }
    }

    /// Returns the current place of a file with its path when the assembly
    /// was saved.
    pub fn find(&mut self, saved: &str) -> Option<PathBuf> {
        let name = file_name(saved).to_lowercase();
        let path = segments(saved);
        if !has_extension(&name, self.extensions) || path.is_empty() {
            return None;
        }
        if let Some(found) = self.look_up(0, &path[path.len() - 1..]) {
            return Some(found);
        }
        // The same way from the assembly to the file as before.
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
            self.below = Some(search(&self.base, self.extensions));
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

/// The name of a file with a Windows path.
pub fn file_name(path: &str) -> &str {
    path.rsplit(['\\', '/']).next().unwrap_or(path)
}

/// Lists some of the names for a message.
pub fn names(files: &BTreeSet<String>) -> String {
    let mut text: Vec<&str> = files.iter().take(MAX_NAMED).map(String::as_str).collect();
    let more = format!("{} more", files.len().saturating_sub(MAX_NAMED));
    if files.len() > MAX_NAMED {
        text.push(&more);
    }
    text.join(", ")
}

fn has_extension(name: &str, extensions: &[&str]) -> bool {
    extensions.iter().any(|extension| name.ends_with(extension))
}

/// The folders and the name of a Windows path without the drive.
fn segments(path: &str) -> Vec<String> {
    path.split(['\\', '/'])
        .filter(|segment| !matches!(*segment, "" | "." | "..") && !segment.contains(':'))
        .map(str::to_owned)
        .collect()
}

fn search(base: &Path, extensions: &[&str]) -> HashMap<String, PathBuf> {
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
            } else if kind.is_file() && has_extension(&name, extensions) {
                found.entry(name).or_insert_with(|| entry.path());
            }
        }
    }
    found
}
