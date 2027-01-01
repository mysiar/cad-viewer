//! Reads the text of a VRML file to a tree of nodes.
//!
//! Versions 1.0 and 2.0 (VRML97) and the classic form of X3D share their basic
//! syntax. Types of fields are
//! not needed: numbers, texts, and nodes of a value are collected separately.

use std::collections::{HashMap, HashSet};
use std::rc::Rc;

/// The kind of nodes whose type is defined in another file
pub const EXTERNAL: &str = "EXTERNPROTO";

pub const MAX_DEPTH: usize = 128;
pub const MAX_NODES: usize = 5_000_000;

/// The field of the root that has the metres per unit, if the file tells it
pub const LENGTH_UNIT: &str = "UNIT length";
/// The same for the radians per unit
pub const ANGLE_UNIT: &str = "UNIT angle";

#[derive(Clone, Debug, Default)]
pub struct Value {
    pub numbers: Vec<f64>,
    /// Strings and words, such as `TRUE`
    pub words: Vec<String>,
    pub nodes: Vec<Rc<Node>>,
}

#[derive(Debug, Default)]
pub struct Node {
    pub kind: String,
    pub fields: HashMap<String, Rc<Value>>,
    /// Nodes without a field name, which only version 1.0 has below the root.
    pub children: Vec<Rc<Node>>,
}

impl Node {
    pub fn numbers(&self, field: &str) -> &[f64] {
        self.fields.get(field).map_or(&[], |value| &value.numbers)
    }

    pub fn number(&self, field: &str, default: f64) -> f64 {
        self.numbers(field).first().copied().unwrap_or(default)
    }

    pub fn vector<const N: usize>(&self, field: &str, default: [f64; N]) -> [f64; N] {
        let numbers = self.numbers(field).first_chunk();
        numbers.copied().unwrap_or(default)
    }

    pub fn words(&self, field: &str) -> &[String] {
        self.fields.get(field).map_or(&[], |value| &value.words)
    }

    pub fn flag(&self, field: &str, default: bool) -> bool {
        self.words(field)
            .first()
            .map_or(default, |word| word.eq_ignore_ascii_case("TRUE"))
    }

    pub fn nodes(&self, field: &str) -> &[Rc<Node>] {
        self.fields.get(field).map_or(&[], |value| &value.nodes)
    }
}

/// A node type that is defined in the file.
struct Prototype {
    defaults: HashMap<String, Rc<Value>>,
    /// Where the nodes that it consists of start in the text.
    body: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Token<'a> {
    Open,
    Close,
    ListOpen,
    ListClose,
    Text(&'a str),
    Word(&'a str),
    Number(f64),
}

pub struct Parser<'a> {
    text: &'a str,
    position: usize,
    depth: usize,
    nodes: usize,
    names: HashMap<String, Rc<Node>>,
    prototypes: HashMap<String, Rc<Prototype>>,
    /// Node types that are defined in other files
    externals: HashSet<String>,
    /// Values for the fields of the current prototype.
    bindings: HashMap<String, Rc<Value>>,
}

/// Returns a node with all nodes of the file as children.
pub fn parse(text: &str) -> Result<Node, String> {
    let mut parser = Parser {
        text,
        position: 0,
        depth: 0,
        nodes: 0,
        names: HashMap::new(),
        prototypes: HashMap::new(),
        externals: HashSet::new(),
        bindings: HashMap::new(),
    };
    parser.body(String::new())
}

fn is_separator(byte: u8) -> bool {
    matches!(byte, b' ' | b'\t' | b'\r' | b'\n' | b',' | 0)
}

impl<'a> Parser<'a> {
    fn next(&mut self) -> Option<Token<'a>> {
        let bytes = self.text.as_bytes();
        loop {
            match bytes.get(self.position)? {
                byte if is_separator(*byte) => self.position += 1,
                b'#' => {
                    let rest = &bytes[self.position..];
                    self.position += rest
                        .iter()
                        .position(|byte| matches!(byte, b'\n' | b'\r'))
                        .unwrap_or(rest.len());
                }
                _ => break,
            }
        }
        let start = self.position;
        self.position += 1;
        Some(match bytes[start] {
            b'{' => Token::Open,
            b'}' => Token::Close,
            b'[' => Token::ListOpen,
            b']' => Token::ListClose,
            b'"' => {
                while let Some(byte) = bytes.get(self.position) {
                    match byte {
                        b'"' => break,
                        b'\\' => self.position += 2,
                        _ => self.position += 1,
                    }
                }
                let end = self.position.min(bytes.len());
                self.position = (end + 1).min(bytes.len());
                Token::Text(self.text.get(start + 1..end).unwrap_or_default())
            }
            first => {
                while bytes.get(self.position).is_some_and(|byte| {
                    !is_separator(*byte) && !matches!(byte, b'{' | b'}' | b'[' | b']' | b'"' | b'#')
                }) {
                    self.position += 1;
                }
                let word = &self.text[start..self.position];
                let number = if matches!(first, b'0'..=b'9' | b'+' | b'-' | b'.') {
                    parse_number(word)
                } else {
                    None
                };
                number.map_or(Token::Word(word), Token::Number)
            }
        })
    }

    fn peek(&mut self) -> Option<Token<'a>> {
        let position = self.position;
        let token = self.next();
        self.position = position;
        token
    }

    fn word(&mut self) -> Result<&'a str, String> {
        match self.next() {
            Some(Token::Word(word)) => Ok(word),
            _ => Err(self.error("a name is missing")),
        }
    }

    fn error(&self, problem: &str) -> String {
        let end = self.position.min(self.text.len());
        let lines = self.text.as_bytes()[..end].iter();
        let line = lines.filter(|byte| **byte == b'\n').count() + 1;
        format!("The file is invalid in line {line}: {problem}.")
    }

    /// Reads fields and nodes up to the closing brace or the end of the file.
    fn body(&mut self, kind: String) -> Result<Node, String> {
        self.depth += 1;
        self.nodes += 1;
        if self.depth > MAX_DEPTH || self.nodes > MAX_NODES {
            return Err("The nodes in the file are nested too deeply.".to_owned());
        }
        let mut node = Node {
            kind,
            ..Node::default()
        };
        loop {
            let start = self.position;
            let word = match self.next() {
                Some(Token::Word(word)) => word,
                Some(Token::Close) => break,
                // The end of a file can be cut off, which still leaves
                // something to show.
                None => break,
                // Values that do not belong to a field
                Some(Token::Number(_) | Token::Text(_)) => continue,
                Some(_) => return Err(self.error("a bracket is in a wrong place")),
            };
            match word {
                "PROTO" => self.prototype()?,
                EXTERNAL => {
                    let name = self.word()?.to_owned();
                    self.externals.insert(name);
                    self.interface()?;
                    self.value()?;
                }
                "UNIT" => {
                    let category = self.word()?;
                    self.word()?;
                    let value = Rc::new(self.value()?);
                    node.fields.insert(format!("UNIT {category}"), value);
                }
                "ROUTE" => {
                    for _ in 0..3 {
                        self.word()?;
                    }
                }
                "eventIn" | "eventOut" | "inputOnly" | "outputOnly" => {
                    self.word()?;
                    self.word()?;
                    if self.peek() == Some(Token::Word("IS")) {
                        self.next();
                        self.word()?;
                    }
                }
                "field" | "exposedField" | "initializeOnly" | "inputOutput" => {
                    self.word()?;
                    self.field(&mut node)?;
                }
                "DEF" | "USE" | "NULL" => {
                    self.position = start;
                    node.children.extend(self.node()?);
                }
                _ => {
                    let child = self.peek() == Some(Token::Open);
                    self.position = start;
                    if child {
                        node.children.extend(self.node()?);
                    } else {
                        self.field(&mut node)?;
                    }
                }
            }
        }
        self.depth -= 1;
        Ok(node)
    }

    fn field(&mut self, node: &mut Node) -> Result<(), String> {
        let name = self.word()?;
        if self.peek() == Some(Token::Word("IS")) {
            self.next();
            let source = self.word()?;
            if let Some(value) = self.bindings.get(source) {
                node.fields.insert(name.to_owned(), value.clone());
            }
            return Ok(());
        }
        let value = self.value()?;
        node.fields.insert(name.to_owned(), Rc::new(value));
        Ok(())
    }

    fn value(&mut self) -> Result<Value, String> {
        let mut value = Value::default();
        if self.peek() == Some(Token::ListOpen) {
            self.next();
            loop {
                match self.peek() {
                    Some(Token::ListClose) => {
                        self.next();
                        break;
                    }
                    None => break,
                    _ => self.item(&mut value)?,
                }
            }
        } else if let Some(Token::Number(_)) = self.peek() {
            while let Some(Token::Number(number)) = self.peek() {
                self.next();
                value.numbers.push(number);
            }
        } else {
            self.item(&mut value)?;
        }
        Ok(value)
    }

    fn item(&mut self, value: &mut Value) -> Result<(), String> {
        let start = self.position;
        match self.next() {
            Some(Token::Number(number)) => value.numbers.push(number),
            Some(Token::Text(text)) => value.words.push(text.to_owned()),
            Some(Token::Word(word)) => {
                if matches!(word, "DEF" | "USE" | "NULL") || self.peek() == Some(Token::Open) {
                    self.position = start;
                    value.nodes.extend(self.node()?);
                } else if word.starts_with('(') {
                    // Several words of version 1.0: `(SIDES | TOP)`
                    let mut word = word;
                    loop {
                        let parts = word.split(['(', '|', ')']);
                        let parts = parts.filter(|part| !part.is_empty());
                        value.words.extend(parts.map(str::to_owned));
                        if word.ends_with(')') {
                            break;
                        }
                        word = self.word()?;
                    }
                } else {
                    value.words.push(word.to_owned());
                }
            }
            _ => return Err(self.error("a value is missing")),
        }
        Ok(())
    }

    /// `None` for `NULL`, or if a name is not known.
    fn node(&mut self) -> Result<Option<Rc<Node>>, String> {
        let word = self.word()?;
        match word {
            "NULL" => return Ok(None),
            "USE" => {
                let name = self.word()?;
                return Ok(self.names.get(name).cloned());
            }
            "DEF" => {
                let name = match self.next() {
                    Some(Token::Word(name)) => name.to_owned(),
                    Some(Token::Number(number)) => number.to_string(),
                    _ => return Err(self.error("a name is missing")),
                };
                let node = self.node()?;
                if let Some(node) = &node {
                    self.names.insert(name, node.clone());
                }
                return Ok(node);
            }
            _ => {}
        }
        if self.next() != Some(Token::Open) {
            return Err(self.error("a brace is missing"));
        }
        let external = self.externals.contains(word);
        let kind = if external { EXTERNAL } else { word };
        let node = self.body(kind.to_owned())?;
        let Some(prototype) = self.prototypes.get(word).cloned() else {
            return Ok(Some(Rc::new(node)));
        };
        // Reads the contents of the prototype again with the new values.
        let mut bindings = prototype.defaults.clone();
        bindings.extend(node.fields);
        let position = std::mem::replace(&mut self.position, prototype.body);
        let bindings = std::mem::replace(&mut self.bindings, bindings);
        let names = std::mem::take(&mut self.names);
        let prototypes = self.prototypes.clone();
        let contents = self.body(word.to_owned())?;
        self.position = position;
        self.bindings = bindings;
        self.names = names;
        self.prototypes = prototypes;
        // Only the first node is shown, others are helpers.
        Ok(contents.children.into_iter().next())
    }

    fn prototype(&mut self) -> Result<(), String> {
        let name = self.word()?.to_owned();
        let defaults = self.interface()?;
        if self.next() != Some(Token::Open) {
            return Err(self.error("a brace is missing"));
        }
        let body = self.position;
        let mut open = 1;
        while open > 0 {
            match self.next() {
                Some(Token::Open) => open += 1,
                Some(Token::Close) => open -= 1,
                None => return Err(self.error("a brace is missing")),
                _ => {}
            }
        }
        let prototype = Rc::new(Prototype { defaults, body });
        self.prototypes.insert(name, prototype);
        Ok(())
    }

    /// The fields of a prototype with their default values.
    fn interface(&mut self) -> Result<HashMap<String, Rc<Value>>, String> {
        if self.next() != Some(Token::ListOpen) {
            return Err(self.error("a bracket is missing"));
        }
        let mut node = Node::default();
        loop {
            match self.next() {
                Some(Token::ListClose) => return Ok(node.fields),
                Some(Token::Word(access)) => {
                    self.word()?;
                    let position = self.position;
                    self.word()?;
                    // Fields of external prototypes have no default.
                    let has_value = matches!(
                        access,
                        "field" | "exposedField" | "initializeOnly" | "inputOutput"
                    ) && !matches!(
                        self.peek(),
                        Some(
                            Token::ListClose
                                | Token::Word(
                                    "field"
                                        | "exposedField"
                                        | "eventIn"
                                        | "eventOut"
                                        | "initializeOnly"
                                        | "inputOutput"
                                        | "inputOnly"
                                        | "outputOnly"
                                )
                        )
                    );
                    if has_value {
                        self.position = position;
                        self.field(&mut node)?;
                    }
                }
                _ => return Err(self.error("a bracket is missing")),
            }
        }
    }
}

pub fn parse_number(word: &str) -> Option<f64> {
    if let Some(digits) = word.strip_prefix("0x").or_else(|| word.strip_prefix("0X")) {
        return u32::from_str_radix(digits, 16).ok().map(f64::from);
    }
    word.parse().ok()
}
