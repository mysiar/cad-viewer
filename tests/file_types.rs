//! Checks that the Linux file type metadata covers every extension the loader accepts.

use std::collections::BTreeSet;

const LOADER: &str = include_str!("../src/loader/mod.rs");
const MIME: &str = include_str!("../cad-viewer-mime.xml");
const DESKTOP: &str = include_str!("../cad-viewer.desktop");

/// Returns the texts between each `start` and the next `end`.
fn between<'a>(text: &'a str, start: &str, end: &str) -> BTreeSet<&'a str> {
    text.split(start)
        .skip(1)
        .filter_map(|rest| rest.split(end).next())
        .collect()
}

#[test]
fn mime_definitions_match_loader_extensions() {
    let loader = between(LOADER, "lower.ends_with(\".", "\")");
    let mime = between(MIME, "<glob pattern=\"*.", "\"/>");
    assert!(loader.contains("stp"));
    assert_eq!(loader, mime);
}

#[test]
fn desktop_entry_lists_all_mime_types() {
    let line = DESKTOP
        .lines()
        .find_map(|line| line.strip_prefix("MimeType="))
        .unwrap();
    let listed: BTreeSet<_> = line.split_terminator(';').collect();
    for mime_type in between(MIME, "<mime-type type=\"", "\">") {
        assert!(listed.contains(mime_type), "{mime_type} is not listed");
    }
}
