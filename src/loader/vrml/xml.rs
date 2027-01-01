//! Reads an X3D file in XML form to the same tree of nodes as a VRML file.

use super::parser::{parse_number, Node, Value, EXTERNAL, MAX_DEPTH, MAX_NODES};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use std::collections::HashMap;
use std::rc::Rc;

#[derive(Default)]
struct Element {
    name: String,
    attributes: HashMap<String, String>,
    children: Vec<Rc<Element>>,
}

impl Element {
    fn attribute(&self, name: &str) -> Option<&str> {
        self.attributes.get(name).map(String::as_str)
    }

    fn child(&self, name: &str) -> Option<&Rc<Element>> {
        self.children.iter().find(|child| child.name == name)
    }
}

/// A node type that is defined in the file.
struct Prototype {
    defaults: HashMap<String, Value>,
    body: Rc<Element>,
}

/// What is known at a place in the file.
#[derive(Default)]
struct Scope {
    names: HashMap<String, Rc<Node>>,
    prototypes: HashMap<String, Rc<Prototype>>,
    /// Values for the fields of the current prototype.
    bindings: HashMap<String, Value>,
}

/// Returns a node with all nodes of the scene as children.
pub fn parse(text: &str) -> Result<Node, String> {
    let document = read(text)?;
    let root = document.child("X3D").unwrap_or(&document);
    let scene = root.child("Scene").unwrap_or(root);
    let mut converter = Converter { nodes: 0 };
    let mut node = converter.fields(scene, &mut Scope::default(), 0)?;
    if let Some(Value { nodes, .. }) = node.fields.remove("children").as_deref() {
        node.children.clone_from(nodes);
    }
    let units = root.child("head").into_iter().flat_map(|h| &h.children);
    for unit in units.filter(|element| element.name == "unit") {
        let attributes = (
            unit.attribute("category"),
            unit.attribute("conversionFactor"),
        );
        if let (Some(category), Some(factor)) = attributes {
            let value = Rc::new(attribute_value(factor));
            node.fields.insert(format!("UNIT {category}"), value);
        }
    }
    Ok(node)
}

fn read(text: &str) -> Result<Rc<Element>, String> {
    let mut reader = Reader::from_str(text);
    let mut open = vec![Element::default()];
    let mut count = 0;
    loop {
        let event = reader
            .read_event()
            .map_err(|error| format!("The X3D file is invalid: {error}."))?;
        let closed = match event {
            Event::Start(start) => {
                open.push(element(&start)?);
                None
            }
            Event::Empty(start) => Some(element(&start)?),
            Event::End(_) => open.pop(),
            Event::Eof => break,
            _ => None,
        };
        count += 1;
        if open.len() > MAX_DEPTH || count > MAX_NODES * 4 {
            return Err("The nodes in the X3D file are nested too deeply.".to_owned());
        }
        if let (Some(closed), Some(parent)) = (closed, open.last_mut()) {
            parent.children.push(Rc::new(closed));
        }
    }
    // The end of a file can be cut off, which still leaves something to show.
    while open.len() > 1 {
        if let (Some(last), Some(parent)) = (open.pop(), open.last_mut()) {
            parent.children.push(Rc::new(last));
        }
    }
    Ok(Rc::new(open.pop().unwrap_or_default()))
}

fn element(start: &BytesStart<'_>) -> Result<Element, String> {
    let mut attributes = HashMap::new();
    for attribute in start.attributes() {
        let attribute = attribute.map_err(|error| format!("The X3D file is invalid: {error}."))?;
        let raw: &str = attribute.value.as_ref();
        // Unknown entities only matter in texts, which are not shown.
        let value = quick_xml::escape::unescape(raw)
            .map_or_else(|_| raw.to_owned(), |value| value.into_owned());
        attributes.insert(attribute.key.as_ref().to_owned(), value);
    }
    Ok(Element {
        name: start.local_name().as_ref().to_owned(),
        attributes,
        children: Vec::new(),
    })
}

/// Lists of numbers have no quotes, and lists of strings do.
fn attribute_value(text: &str) -> Value {
    let separator = |c: char| c.is_whitespace() || c == ',';
    let mut tokens = text.split(separator).filter(|token| !token.is_empty());
    let mut value = Value::default();
    if tokens
        .clone()
        .next()
        .is_some_and(|t| parse_number(t).is_some())
    {
        value.numbers = tokens.by_ref().filter_map(parse_number).collect();
    } else if text.trim_start().starts_with('"') {
        let parts = text.split('"').skip(1).step_by(2);
        value.words = parts.map(str::to_owned).collect();
    } else if !text.trim().is_empty() {
        value.words.push(text.trim().to_owned());
    }
    value
}

/// The field that a node belongs to if the file does not tell.
fn default_field(kind: &str) -> &'static str {
    match kind {
        "Coordinate" | "CoordinateDouble" => "coord",
        "Box"
        | "Sphere"
        | "Cylinder"
        | "Cone"
        | "Extrusion"
        | "ElevationGrid"
        | "Text"
        | "PointSet"
        | "LineSet"
        | "TriangleSet"
        | "TriangleFanSet"
        | "TriangleStripSet"
        | "QuadSet"
        | "IndexedFaceSet"
        | "IndexedLineSet"
        | "IndexedTriangleSet"
        | "IndexedTriangleFanSet"
        | "IndexedTriangleStripSet"
        | "IndexedQuadSet"
        | "Rectangle2D"
        | "Disk2D"
        | "TriangleSet2D"
        | "Polyline2D"
        | "Circle2D"
        | "Arc2D" => "geometry",
        _ => "children",
    }
}

/// Adds the values that a node gets from the prototype around it.
fn connect(element: &Element, scope: &Scope, fields: &mut HashMap<String, Value>) {
    for connection in element.children.iter().filter(|child| child.name == "IS") {
        for connect in &connection.children {
            let names = (
                connect.attribute("nodeField"),
                connect.attribute("protoField"),
            );
            if let (Some(field), Some(source)) = names {
                if let Some(value) = scope.bindings.get(source) {
                    fields.insert(field.to_owned(), value.clone());
                }
            }
        }
    }
}

struct Converter {
    nodes: usize,
}

impl Converter {
    fn fields(
        &mut self,
        element: &Element,
        scope: &mut Scope,
        depth: usize,
    ) -> Result<Node, String> {
        self.nodes += 1;
        if depth > MAX_DEPTH || self.nodes > MAX_NODES {
            return Err("The nodes in the X3D file are nested too deeply.".to_owned());
        }
        let mut fields: HashMap<String, Value> = element
            .attributes
            .iter()
            .map(|(name, text)| (name.clone(), attribute_value(text)))
            .collect();
        connect(element, scope, &mut fields);
        for child in &element.children {
            if let Some(node) = self.node(child, scope, depth + 1)? {
                let field = child
                    .attribute("containerField")
                    .unwrap_or_else(|| default_field(&node.kind));
                fields.entry(field.to_owned()).or_default().nodes.push(node);
            }
        }
        Ok(Node {
            kind: element.name.clone(),
            fields: fields
                .into_iter()
                .map(|(name, value)| (name, Rc::new(value)))
                .collect(),
            children: Vec::new(),
        })
    }

    /// `None` for elements that are not nodes, and for unknown names.
    fn node(
        &mut self,
        element: &Element,
        scope: &mut Scope,
        depth: usize,
    ) -> Result<Option<Rc<Node>>, String> {
        match element.name.as_str() {
            "ProtoDeclare" => {
                self.prototype(element, scope, depth)?;
                return Ok(None);
            }
            "ExternProtoDeclare" | "IS" | "ROUTE" | "field" | "fieldValue" | "Script"
            | "ShaderScript" => return Ok(None),
            _ => {}
        }
        if let Some(name) = element.attribute("USE") {
            return Ok(scope.names.get(name).cloned());
        }
        let node = if element.name == "ProtoInstance" {
            self.instance(element, scope, depth)?
        } else {
            Some(Rc::new(self.fields(element, scope, depth)?))
        };
        if let (Some(name), Some(node)) = (element.attribute("DEF"), &node) {
            scope.names.insert(name.to_owned(), node.clone());
        }
        Ok(node)
    }

    /// The value of a field of a prototype, from its text or nodes.
    fn field_value(
        &mut self,
        element: &Element,
        scope: &mut Scope,
        depth: usize,
    ) -> Result<Value, String> {
        let mut value = element
            .attribute("value")
            .map_or_else(Value::default, attribute_value);
        for child in &element.children {
            value.nodes.extend(self.node(child, scope, depth + 1)?);
        }
        Ok(value)
    }

    fn prototype(
        &mut self,
        element: &Element,
        scope: &mut Scope,
        depth: usize,
    ) -> Result<(), String> {
        let (Some(name), Some(body)) = (element.attribute("name"), element.child("ProtoBody"))
        else {
            return Ok(());
        };
        let mut defaults = HashMap::new();
        let interface = element.child("ProtoInterface");
        for field in interface.into_iter().flat_map(|list| &list.children) {
            if let Some(name) = field.attribute("name") {
                let value = self.field_value(field, scope, depth)?;
                defaults.insert(name.to_owned(), value);
            }
        }
        let body = body.clone();
        let prototype = Rc::new(Prototype { defaults, body });
        scope.prototypes.insert(name.to_owned(), prototype);
        Ok(())
    }

    fn instance(
        &mut self,
        element: &Element,
        scope: &mut Scope,
        depth: usize,
    ) -> Result<Option<Rc<Node>>, String> {
        if depth > MAX_DEPTH {
            return Err("The nodes in the X3D file are nested too deeply.".to_owned());
        }
        let name = element.attribute("name").unwrap_or_default();
        let Some(prototype) = scope.prototypes.get(name).cloned() else {
            return Ok(Some(Rc::new(Node {
                kind: EXTERNAL.to_owned(),
                ..Node::default()
            })));
        };
        let mut bindings = prototype.defaults.clone();
        connect(element, scope, &mut bindings);
        for field in &element.children {
            if let Some(name) = field.attribute("name") {
                let value = self.field_value(field, scope, depth)?;
                bindings.insert(name.to_owned(), value);
            }
        }
        let mut inner = Scope {
            names: HashMap::new(),
            prototypes: scope.prototypes.clone(),
            bindings,
        };
        // Only the first node is shown, others are helpers.
        for child in &prototype.body.children {
            if let Some(node) = self.node(child, &mut inner, depth + 1)? {
                return Ok(Some(node));
            }
        }
        Ok(None)
    }
}
