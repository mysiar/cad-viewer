//! Reads the list of components of an assembly.

use super::MILLIMETRES;
use glam::{DMat4, DVec4};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use std::collections::HashMap;

/// A component inside of an assembly.
pub struct Component {
    pub name: String,
    pub model: String,
    pub shown: bool,
    /// The position in millimetres.
    pub transform: DMat4,
}

/// A configuration of a part or an assembly.
#[derive(Default)]
pub struct Model {
    file: String,
    pub configuration: Option<u32>,
    pub components: Vec<Component>,
}

#[derive(Default)]
pub struct Tree {
    /// The paths where the files were when the assembly was saved.
    files: HashMap<String, String>,
    pub models: HashMap<String, Model>,
    root: Option<String>,
}

impl Tree {
    pub fn read(text: &str) -> Result<Self, String> {
        let mut reader = Reader::from_str(text);
        let mut tree = Self::default();
        let mut current = String::new();
        loop {
            let event = reader
                .read_event()
                .map_err(|error| format!("The list of components is invalid: {error}."))?;
            let (Event::Start(start) | Event::Empty(start)) = event else {
                if matches!(event, Event::Eof) {
                    return Ok(tree);
                }
                continue;
            };
            let mut values = attributes(&start);
            let mut take = |name: &str| values.remove(name).unwrap_or_default();
            match start.local_name().as_ref() {
                "swFile" => {
                    tree.files.insert(take("id"), take("swPath"));
                }
                "swModel" => {
                    current = take("id");
                    let model = Model {
                        file: take("swFileRef"),
                        configuration: take("swConfigurationId").parse().ok(),
                        components: Vec::new(),
                    };
                    tree.models.insert(current.clone(), model);
                }
                "swReference" => {
                    let hidden = take("swSuppressed") == "YES" || take("swHidden") == "YES";
                    let transform = transform(&take("swTransform"));
                    let component = Component {
                        name: format!("{}-{}", take("swName"), take("swReferenceNumber")),
                        model: take("swModelRef"),
                        shown: !hidden && transform.is_some(),
                        transform: transform.unwrap_or_default(),
                    };
                    if let Some(model) = tree.models.get_mut(&current) {
                        model.components.push(component);
                    }
                }
                "swConfiguration" => {
                    let latest = take("swMostRecentConfiguration") == "YES";
                    if latest || tree.root.is_none() {
                        tree.root = Some(take("swModelRef"));
                    }
                }
                _ => {}
            }
        }
    }

    /// The assembly as it was shown when the file was saved.
    pub fn root(&self) -> Option<&Model> {
        self.models.get(self.root.as_ref()?)
    }

    pub fn file(&self, model: &Model) -> &str {
        self.files.get(&model.file).map_or("", String::as_str)
    }
}

fn attributes(start: &BytesStart<'_>) -> HashMap<String, String> {
    start
        .attributes()
        .filter_map(Result::ok)
        .map(|attribute| {
            let raw: &str = attribute.value.as_ref();
            let value = quick_xml::escape::unescape(raw)
                .map_or_else(|_| raw.to_owned(), |value| value.into_owned());
            (attribute.key.as_ref().to_owned(), value)
        })
        .collect()
}

/// Reads a matrix whose rows are the axes and the origin of a component.
fn transform(text: &str) -> Option<DMat4> {
    let values: Vec<f64> = text
        .split_whitespace()
        .map(|value| value.parse().ok())
        .collect::<Option<_>>()?;
    let mut matrix = DMat4::from_cols_slice(values.get(..16).filter(|_| values.len() == 16)?);
    matrix.w_axis *= DVec4::new(MILLIMETRES, MILLIMETRES, MILLIMETRES, 1.0);
    matrix.is_finite().then_some(matrix)
}
