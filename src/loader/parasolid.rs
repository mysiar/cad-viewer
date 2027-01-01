//! Parasolid XT transmit file loader (`.x_t` and `.x_b`).
//!
//! An XT file is a list of numbered nodes whose fields are described by a
//! schema. Files either embed the differences to a base schema or rely on the
//! reader to know the layout. Text and neutral binary files are read into the
//! same nodes; every face is then tessellated by the shared `brep` module. The
//! reader is also used for the streams inside SOLIDWORKS parts.

use super::brep::{
    perpendicular, tessellate_faces, weld, Curve, CurveKind, FaceJob, Profile, SplineCurve,
    SplineSurface, Surface, SurfaceKind, Triangle, ANGULAR_STEP,
};
use crate::mesh::RawMesh;
use glam::{DMat3, DQuat, DVec2, DVec3, DVec4};
use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::rc::Rc;

/// XT models are stored in metres.
const MILLIMETRES: f64 = 1000.0;
const MAX_VALUES: usize = 1 << 26;
const MAX_DEPTH: usize = 32;
const MAX_TRIANGLES: usize = 50_000_000;
const NULL_REAL: f64 = -3.14158e13;
const NULL_INTEGER: i64 = -32764;

const BODY: u32 = 12;
const FACE: u32 = 14;
const INSTANCE: u32 = 11;
const ASSEMBLY: u32 = 10;

/// Common fields of curves and surfaces.
macro_rules! geometry {
    ($fields:literal) => {
        concat!(
            "node_id:d attributes:p owner:p next:p previous:p geometric_owner:p sense:c ",
            $fields
        )
    };
}

/// The nodes of the base schema 13006, as `name:type`. A number after the type
/// is an array length; `*` marks a variable length.
const SCHEMA: &[(u32, &str)] = &[
    (
        ASSEMBLY,
        "highest_node_id:d attributes:p attribute_chains:p list:p surface:p curve:p point:p \
         key:p res_size:f res_linear:f ref_instance:p next:p previous:p state:u owner:p type:u \
         sub_instance:p",
    ),
    (
        INSTANCE,
        "node_id:d attributes:p type:u part:p transform:p assembly:p next_in_part:p \
         prev_in_part:p next_of_part:p prev_of_part:p",
    ),
    (
        BODY,
        "highest_node_id:d attributes:p attribute_chains:p surface:p curve:p point:p key:p \
         res_size:f res_linear:f ref_instance:p next:p previous:p state:u owner:p body_type:u \
         nom_geom_state:u shell:p boundary_surface:p boundary_curve:p boundary_point:p region:p \
         edge:p vertex:p",
    ),
    (
        13,
        "node_id:d attributes:p body:p next:p face:p edge:p vertex:p region:p front_face:p",
    ),
    (
        FACE,
        "node_id:d attributes:p tolerance:f next:p previous:p loop:p shell:p surface:p sense:c \
         next_on_surface:p previous_on_surface:p next_front:p previous_front:p front_shell:p",
    ),
    (15, "node_id:d attributes:p fin:p face:p next:p"),
    (
        16,
        "node_id:d attributes:p tolerance:f fin:p previous:p next:p curve:p next_on_curve:p \
         previous_on_curve:p owner:p",
    ),
    (
        17,
        "attributes:p loop:p forward:p backward:p vertex:p other:p edge:p curve:p next_at_vx:p \
         sense:c",
    ),
    (
        18,
        "node_id:d attributes:p fin:p previous:p next:p point:p tolerance:f owner:p",
    ),
    (
        19,
        "node_id:d attributes:p body:p next:p previous:p shell:p type:c",
    ),
    (
        29,
        "node_id:d attributes:p owner:p next:p previous:p pvec:v",
    ),
    (30, geometry!("pvec:v direction:v")),
    (31, geometry!("centre:v normal:v x_axis:v radius:f")),
    (
        32,
        geometry!("centre:v normal:v x_axis:v major_radius:f minor_radius:f"),
    ),
    (38, geometry!("surface:p2 chart:p start:p end:p")),
    (
        40,
        "base_parameter:f base_scale:f chart_count:d chordal_error:f angular_error:f \
         parameter_error:f2 hvec:h*",
    ),
    (41, "type:c hvec:h*"),
    (45, "vertices:f*"),
    (50, geometry!("pvec:v normal:v x_axis:v")),
    (51, geometry!("pvec:v axis:v radius:f x_axis:v")),
    (
        52,
        geometry!("pvec:v axis:v radius:f sin_half_angle:f cos_half_angle:f x_axis:v"),
    ),
    (53, geometry!("centre:v radius:f axis:v x_axis:v")),
    (
        54,
        geometry!("centre:v axis:v major_radius:f minor_radius:f x_axis:v"),
    ),
    (
        56,
        geometry!(
            "blend_type:c surface:p2 spine:p range:f2 thumb_weight:f2 boundary:p2 start:p end:p"
        ),
    ),
    (59, geometry!("boundary:n blend:p")),
    (
        60,
        geometry!("check:c true_offset:l surface:p offset:f scale:f"),
    ),
    (67, geometry!("section:p sweep:v scale:f")),
    (
        68,
        geometry!(
            "profile:p base:v axis:v start:v end:v start_param:f end_param:f x_axis:v scale:f"
        ),
    ),
    (
        70,
        "node_id:d owner:p next:p previous:p size_of_entry:d list_length:d block_length:d \
         finger_block:p list_block:p",
    ),
    (74, "n_entries:d next_block:p entries:p*"),
    (79, "string:c*"),
    (
        80,
        "next:p identifier:p type_id:d actions:u8 field_names:p legal_owners:l14 fields:u*",
    ),
    (
        81,
        "node_id:d definition:p owner:p next:p previous:p next_of_type:p previous_of_type:p \
         fields:p*",
    ),
    (82, "values:d*"),
    (83, "values:f*"),
    (84, "values:c*"),
    (85, "values:v*"),
    (86, "values:v*"),
    (87, "values:v*"),
    (88, "values:d*"),
    (89, "values:v*"),
    (
        90,
        "node_id:d attributes:p owner:p next:p previous:p type:u first_member:p",
    ),
    (
        91,
        "node_id:d owning_group:p owner:p next:p previous:p next_member:p previous_member:p",
    ),
    (98, "values:w*"),
    (99, "names:p*"),
    (
        100,
        "node_id:d owner:p next:p previous:p rotation_matrix:f9 translation_vector:v scale:f \
         flag:d perspective_vector:v",
    ),
    (
        101,
        "assembly:p attribute:p body:p transform:p surface:p curve:p point:p alive:l \
         attrib_def:p highest_id:d current_id:d",
    ),
    (102, "string:c*"),
    (120, geometry!("type:c data:p tf:p internal_geom:p*")),
    (121, "geom_type:d real_array:p int_array:p"),
    (122, "key:p real_array:p int_array:p"),
    (124, geometry!("nurbs:p data:p")),
    (
        125,
        "original_uint:i original_vint:i extended_uint:i extended_vint:i self_int:u \
         original_u_start:c original_u_end:c original_v_start:c original_v_end:c \
         extended_u_start:c extended_u_end:c extended_v_start:c extended_v_end:c \
         analytic_form_type:c swept_form_type:c spun_form_type:c blend_form_type:c \
         analytic_form:p swept_form:p spun_form:p blend_form:p",
    ),
    (
        126,
        "u_periodic:l v_periodic:l u_degree:n v_degree:n n_u_vertices:d n_v_vertices:d \
         u_knot_type:u v_knot_type:u n_u_knots:d n_v_knots:d rational:l u_closed:l v_closed:l \
         surface_form:u vertex_dim:n bspline_vertices:p u_knot_mult:p v_knot_mult:p u_knots:p \
         v_knots:p",
    ),
    (127, "mult:n*"),
    (128, "knots:f*"),
    (130, geometry!("type:c data:p tf:p internal_geom:p*")),
    (
        133,
        geometry!("basis_curve:p point_1:v point_2:v parm_1:f parm_2:f"),
    ),
    (134, geometry!("nurbs:p data:p")),
    (135, "self_int:u analytic_form:p"),
    (
        136,
        "degree:n n_vertices:d vertex_dim:n n_knots:d knot_type:u periodic:l closed:l \
         rational:l curve_form:u bspline_vertices:p knot_mult:p knots:p",
    ),
    (
        137,
        geometry!("surface:p b_curve:p original:p tolerance_to_original:f"),
    ),
    (141, "owner:p next:p previous:p shared_geometry:p"),
    (
        163,
        "axis_pt:v axis_dir:v hand:c turns:i pitch:f gap:f tol:f",
    ),
    (
        184,
        "axis_pt:v axis_dir:v point:v hand:c turns:i pitch:f tol:f",
    ),
];

/// Nodes that newer versions extended, for files without an embedded schema.
const NEW_NODES: &[(u32, &str)] = &[
    (
        19,
        "node_id:d attributes:p body:p next:p previous:p shell:p type:c owner:p",
    ),
    (
        70,
        "node_id:d list_type:u notransmit:l owner:p next:p previous:p list_length:d \
         block_length:d finger_index:d finger_block:p list_block:p",
    ),
    (74, "n_entries:d index_map_offset:d next_block:p entries:p*"),
    (
        101,
        "assembly:p attribute:p body:p transform:p surface:p curve:p point:p alive:l \
         attrib_def:p attdef_list:p highest_id:d current_id:d mesh:p index_map_offset:d \
         index_map:p schema_embedding_map:p",
    ),
];

/// Fields that versions after 13006 added to the end of a body.
const BODY_TAIL: [&str; 8] = [
    "index_map_offset:d",
    "index_map:p",
    "node_id_index_map:p",
    "schema_embedding_map:p",
    "child:p",
    "lowest_node_id:d",
    "tail_1:p",
    "tail_2:p",
];

// ---------------------------------------------------------------------------
// Schema
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq)]
enum Length {
    Fixed(usize),
    Variable,
}

#[derive(Clone, Debug)]
struct Field {
    name: String,
    kind: u8,
    length: Length,
}

type Layout = Rc<Vec<Field>>;

fn parse_layout(text: &str) -> Layout {
    let fields = text.split_whitespace().filter_map(|item| {
        let (name, kind) = item.split_once(':')?;
        let length = match &kind[1..] {
            "" => Length::Fixed(1),
            "*" => Length::Variable,
            count => Length::Fixed(count.parse().ok()?),
        };
        Some(Field {
            name: name.to_owned(),
            kind: kind.as_bytes()[0],
            length,
        })
    });
    Rc::new(fields.collect())
}

/// How a file without an embedded schema may deviate from the base schema.
#[derive(Clone, Copy, Default)]
struct Variant {
    new_nodes: bool,
    /// Additional pointers after the points and the boundary points of a body.
    body_extra: usize,
    body_tail: usize,
    /// Text files write an unset vector as a single `?`.
    short_null_vectors: bool,
}

impl Variant {
    fn schema(self) -> HashMap<u32, Layout> {
        let mut schema: HashMap<u32, Layout> = SCHEMA
            .iter()
            .map(|(kind, text)| (*kind, parse_layout(text)))
            .collect();
        if self.new_nodes {
            schema.extend(
                NEW_NODES
                    .iter()
                    .map(|(kind, text)| (*kind, parse_layout(text))),
            );
        }
        if self.body_extra + self.body_tail > 0 {
            let mut fields = schema[&BODY].to_vec();
            for anchor in ["boundary_point", "point"] {
                if let Some(index) = fields.iter().position(|field| field.name == anchor) {
                    for _ in 0..self.body_extra {
                        fields.insert(
                            index + 1,
                            Field {
                                name: "extra".to_owned(),
                                kind: b'p',
                                length: Length::Fixed(1),
                            },
                        );
                    }
                }
            }
            for text in &BODY_TAIL[..self.body_tail] {
                fields.extend(parse_layout(text).iter().cloned());
            }
            schema.insert(BODY, Rc::new(fields));
        }
        schema
    }
}

// ---------------------------------------------------------------------------
// Encoding
// ---------------------------------------------------------------------------

/// Reads values from the text or the neutral binary encoding.
struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    text: bool,
}

fn truncated() -> String {
    "The Parasolid data ends unexpectedly.".to_owned()
}

impl<'a> Reader<'a> {
    fn take(&mut self, len: usize) -> Result<&'a [u8], String> {
        let end = self.pos.checked_add(len).ok_or_else(truncated)?;
        let bytes = self.data.get(self.pos..end).ok_or_else(truncated)?;
        self.pos = end;
        Ok(bytes)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut bytes = [0; N];
        bytes.copy_from_slice(self.take(N)?);
        Ok(bytes)
    }

    /// A number in text form; `None` is an unset value.
    fn word(&mut self) -> Result<Option<f64>, String> {
        while self.data.get(self.pos) == Some(&b' ') {
            self.pos += 1;
        }
        let rest = self.data.get(self.pos..).unwrap_or_default();
        if rest.first() == Some(&b'?') {
            self.pos += 1;
            return Ok(None);
        }
        let len = rest
            .iter()
            .position(|byte| *byte == b' ')
            .unwrap_or(rest.len());
        let word = String::from_utf8_lossy(&rest[..len]);
        self.pos = (self.pos + len + 1).min(self.data.len());
        if word.is_empty() {
            return Err(truncated());
        }
        word.parse()
            .map(Some)
            .map_err(|_| format!("Invalid number '{word}' in the Parasolid data."))
    }

    fn short(&mut self) -> Result<i64, String> {
        if self.text {
            return Ok(self.word()?.unwrap_or(0.0) as i64);
        }
        Ok(i64::from(i16::from_be_bytes(self.array()?)))
    }

    fn int(&mut self) -> Result<i64, String> {
        if self.text {
            return Ok(self.word()?.unwrap_or(0.0) as i64);
        }
        Ok(i64::from(i32::from_be_bytes(self.array()?)))
    }

    /// Node numbers and small counts are stored in one or two shorts.
    fn index(&mut self) -> Result<i64, String> {
        if self.text {
            return self.int();
        }
        let first = self.short()?;
        if first < 0 {
            return Ok(self.short()? * 32767 - first - 1);
        }
        Ok(first - 1)
    }

    fn byte(&mut self) -> Result<u8, String> {
        if self.text {
            return Ok(self.short()? as u8);
        }
        Ok(self.array::<1>()?[0])
    }

    fn string(&mut self) -> Result<String, String> {
        let len = usize::from(self.byte()?);
        Ok(String::from_utf8_lossy(self.take(len)?).into_owned())
    }

    fn real(&mut self) -> Result<f64, String> {
        let value = if self.text {
            self.word()?.unwrap_or(f64::NAN)
        } else {
            f64::from_be_bytes(self.array()?)
        };
        Ok(if value == NULL_REAL { f64::NAN } else { value })
    }

    /// Reads one element of a field and appends its values.
    fn element(&mut self, kind: u8, short_null: bool, output: &mut Vec<f64>) -> Result<(), String> {
        let integer = |value: i64| {
            if value == NULL_INTEGER {
                f64::NAN
            } else {
                value as f64
            }
        };
        let count = match kind {
            b'f' => 1,
            b'i' => 2,
            b'v' | b'h' => 3,
            b'b' => 6,
            _ => 0,
        };
        if count > 0 {
            if count == 3 && short_null && self.data.get(self.pos) == Some(&b'?') {
                self.pos += 1;
                output.extend([f64::NAN; 3]);
                return Ok(());
            }
            for _ in 0..count {
                output.push(self.real()?);
            }
            return Ok(());
        }
        output.push(match kind {
            b'c' => f64::from(self.array::<1>()?[0]),
            b'l' if self.text => match self.array()? {
                [b'T'] => 1.0,
                [b'F'] => 0.0,
                _ => return Err("Invalid logical value in the Parasolid data.".to_owned()),
            },
            b'u' | b'l' => f64::from(self.byte()?),
            b'n' | b'w' => integer(self.short()?),
            b'd' | b't' => integer(self.int()?),
            b'p' => self.index()? as f64,
            _ => {
                return Err(format!(
                    "Unknown Parasolid field type '{}'.",
                    char::from(kind)
                ))
            }
        });
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Nodes
// ---------------------------------------------------------------------------

struct Node {
    kind: u32,
    layout: Layout,
    values: Vec<f64>,
}

impl Node {
    /// The values of a field. Only the last field has a variable length.
    fn get(&self, name: &str) -> &[f64] {
        let mut start = 0;
        for field in self.layout.iter() {
            let width = match field.kind {
                b'i' => 2,
                b'v' | b'h' => 3,
                b'b' => 6,
                _ => 1,
            };
            let end = match field.length {
                Length::Fixed(count) => start + count * width,
                Length::Variable => self.values.len(),
            };
            if field.name == name {
                return self.values.get(start..end).unwrap_or_default();
            }
            start = end;
        }
        &[]
    }

    fn number(&self, name: &str) -> Option<f64> {
        self.get(name).first().copied().filter(|v| v.is_finite())
    }

    fn vector(&self, name: &str) -> Option<DVec3> {
        let values = self.get(name).first_chunk::<3>()?;
        Some(DVec3::from(*values)).filter(|vector| vector.is_finite())
    }

    /// The first pointer of a field; null pointers are `None`.
    fn pointer(&self, name: &str) -> Option<u32> {
        self.pointers(name).first().copied()
    }

    fn pointers(&self, name: &str) -> Vec<u32> {
        self.get(name)
            .iter()
            .filter(|value| **value > 0.0)
            .map(|value| *value as u32)
            .collect()
    }

    fn negative(&self) -> bool {
        self.number("sense") == Some(f64::from(b'-'))
    }
}

struct Model {
    nodes: BTreeMap<u32, Node>,
    edges: RefCell<HashMap<u32, Option<Rc<Vec<DVec3>>>>>,
}

/// Tessellates one transmit stream, starting at its `PS` or `T` flag, and
/// returns the triangles in metres.
pub(super) fn tessellate_stream(data: &[u8]) -> Result<Vec<Triangle>, String> {
    Model::read(data)?.tessellate()
}

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The Parasolid file is empty.".to_owned());
    }
    // The header with the `**PART` sections is optional.
    const END: &[u8] = b"**END_OF_HEADER";
    let start = bytes
        .windows(END.len())
        .position(|window| window == END)
        .map_or(0, |start| {
            let rest = &bytes[start..];
            let line = rest.iter().position(|byte| *byte == b'\n');
            start + line.map_or(rest.len(), |line| line + 1)
        });
    let triangles = tessellate_stream(&bytes[start..])?;
    weld(&triangles, MILLIMETRES)
}

impl Model {
    fn read(data: &[u8]) -> Result<Self, String> {
        let text: Vec<u8>;
        let mut reader = if data.starts_with(b"PS\0\0") {
            Reader {
                data,
                pos: 4,
                text: false,
            }
        } else if data.first() == Some(&b'T') {
            // Lines are wrapped at any position.
            text = data
                .iter()
                .copied()
                .filter(|byte| !matches!(byte, b'\n' | b'\r'))
                .collect();
            Reader {
                data: &text,
                pos: 1,
                text: true,
            }
        } else {
            return Err("The file is not a text or neutral binary Parasolid file.".to_owned());
        };
        let len = reader.short()?;
        reader.take(usize::try_from(len).map_err(|_| truncated())?)?;
        let len = reader.int()?;
        let schema = reader.take(usize::try_from(len).map_err(|_| truncated())?)?;
        let schema = String::from_utf8_lossy(schema).into_owned();
        if !schema.starts_with("SCH_") {
            return Err("The Parasolid schema name is missing.".to_owned());
        }
        let embedded = schema.split('_').count() > 3;
        if embedded {
            // The number of node types.
            reader.short()?;
        }
        if reader.int()? != 0 {
            return Err("Parasolid files with user fields are not supported.".to_owned());
        }
        let start = reader.pos;

        // Only the embedded schema is complete. Otherwise the layout is found
        // by trying the known ones: a wrong one derails after a few nodes.
        let mut variants = Vec::new();
        for short_null_vectors in [false, true] {
            if short_null_vectors && !reader.text {
                continue;
            }
            for (new_nodes, body_extra, body_tail) in [(false, 0, 0), (false, 0, 4)]
                .into_iter()
                .chain((0..=3).rev().flat_map(|extra| {
                    (0..=BODY_TAIL.len())
                        .rev()
                        .flat_map(move |tail| [(true, extra, tail), (false, extra, tail)])
                }))
            {
                let variant = Variant {
                    new_nodes,
                    body_extra,
                    body_tail,
                    short_null_vectors,
                };
                if !embedded || (body_extra, body_tail, new_nodes) == (0, 0, false) {
                    variants.push(variant);
                }
                if embedded {
                    break;
                }
            }
        }
        let mut furthest = (0, String::new());
        for variant in variants {
            reader.pos = start;
            match read_nodes(&mut reader, variant, embedded) {
                Ok(nodes) => {
                    return Ok(Self {
                        nodes,
                        edges: RefCell::default(),
                    })
                }
                Err(error) if reader.pos >= furthest.0 => furthest = (reader.pos, error),
                Err(_) => {}
            }
        }
        Err(format!(
            "Unsupported Parasolid data ({schema}): {}",
            furthest.1
        ))
    }
}

fn read_nodes(
    reader: &mut Reader<'_>,
    variant: Variant,
    embedded: bool,
) -> Result<BTreeMap<u32, Node>, String> {
    let mut schema = variant.schema();
    let mut described = HashSet::new();
    let mut nodes = BTreeMap::new();
    let mut total = 0usize;
    loop {
        let kind = reader.short()?;
        if kind == 1 {
            // A wrong layout can meet the end marker in the middle of the data.
            let rest = reader.index().map(|index| (index, reader.pos));
            return match rest {
                Ok((0, end)) if reader.data.len() - end < 64 => Ok(nodes),
                _ => Err("The Parasolid data is not terminated.".to_owned()),
            };
        }
        let kind = u32::try_from(kind).map_err(|_| "Invalid Parasolid node type.".to_owned())?;
        if embedded && described.insert(kind) {
            if let Some(layout) = read_layout(reader, schema.get(&kind))? {
                schema.insert(kind, layout);
            }
        }
        let layout = schema
            .get(&kind)
            .ok_or_else(|| format!("Unknown Parasolid node type {kind}."))?
            .clone();
        let variable = match layout.last() {
            Some(field) if field.length == Length::Variable => {
                usize::try_from(reader.int()?).map_err(|_| "Invalid array length.".to_owned())?
            }
            _ => 0,
        };
        let index = u32::try_from(reader.index()?)
            .ok()
            .filter(|index| *index > 0)
            .ok_or_else(|| "Invalid Parasolid node index.".to_owned())?;
        let mut values = Vec::with_capacity(layout.len());
        for field in layout.iter() {
            let count = match field.length {
                Length::Fixed(count) => count,
                Length::Variable => variable,
            };
            total = total.saturating_add(count);
            if total > MAX_VALUES {
                return Err("The Parasolid data is too large.".to_owned());
            }
            for _ in 0..count {
                reader.element(field.kind, variant.short_null_vectors, &mut values)?;
            }
        }
        nodes.insert(
            index,
            Node {
                kind,
                layout,
                values,
            },
        );
    }
}

/// Reads the embedded description of a node type as changes to the base.
fn read_layout(reader: &mut Reader<'_>, base: Option<&Layout>) -> Result<Option<Layout>, String> {
    let count = usize::from(reader.byte()?);
    if count == 0xFF {
        return Ok(None);
    }
    let mut fields = Vec::with_capacity(count);
    let Some(base) = base else {
        reader.string()?;
        reader.string()?;
        for _ in 0..count {
            fields.push(read_field(reader)?);
        }
        return Ok(Some(Rc::new(fields)));
    };
    let mut remaining = base.iter();
    loop {
        match reader.array()? {
            [b'C'] => fields.push(
                remaining
                    .next()
                    .cloned()
                    .ok_or_else(|| "The Parasolid schema does not match.".to_owned())?,
            ),
            [b'D'] => {
                remaining.next();
            }
            [b'I' | b'A'] => fields.push(read_field(reader)?),
            [b'Z'] => break,
            _ => return Err("Invalid Parasolid schema change.".to_owned()),
        }
    }
    if fields.len() != count {
        return Err("The Parasolid schema does not match.".to_owned());
    }
    Ok(Some(Rc::new(fields)))
}

fn read_field(reader: &mut Reader<'_>) -> Result<Field, String> {
    let name = reader.string()?;
    let class = reader.short()?;
    let length = match reader.index()? {
        0 => Length::Fixed(1),
        1 => Length::Variable,
        count => Length::Fixed(
            usize::try_from(count)
                .ok()
                .filter(|count| *count < 4096)
                .ok_or_else(|| "Invalid Parasolid array length.".to_owned())?,
        ),
    };
    let kind = if class == 0 {
        let kind = reader.string()?;
        *kind
            .as_bytes()
            .first()
            .ok_or_else(|| "A Parasolid field has no type.".to_owned())?
    } else {
        b'p'
    };
    if length == Length::Variable {
        // Whether the field is transmitted, which it always is here.
        reader.element(b'l', false, &mut Vec::new())?;
    }
    Ok(Field { name, kind, length })
}

// ---------------------------------------------------------------------------
// Topology
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct Placement {
    rotation: DMat3,
    translation: DVec3,
}

impl Model {
    fn node(&self, id: Option<u32>, kind: u32) -> Option<&Node> {
        self.nodes.get(&id?).filter(|node| node.kind == kind)
    }

    /// Follows the pointers in `next` until the end or a repetition.
    fn chain(&self, first: Option<u32>, kind: u32, next: &str) -> Vec<u32> {
        let mut result = Vec::new();
        let mut seen = HashSet::new();
        let mut current = first;
        while let Some((id, node)) = current.and_then(|id| Some((id, self.node(current, kind)?))) {
            if !seen.insert(id) {
                break;
            }
            result.push(id);
            current = node.pointer(next);
        }
        result
    }

    fn tessellate(&self) -> Result<Vec<Triangle>, String> {
        let mut bodies: BTreeMap<Option<u32>, Vec<FaceJob>> = BTreeMap::new();
        let mut found = false;
        for node in self.nodes.values().filter(|node| node.kind == FACE) {
            found = true;
            let body = ["shell", "front_shell"].into_iter().find_map(|name| {
                let shell = self.node(node.pointer(name), 13)?;
                self.node(shell.pointer("region"), 19)
                    .and_then(|region| region.pointer("body"))
                    .or_else(|| shell.pointer("body"))
            });
            bodies.entry(body).or_default().push(self.face(node));
        }
        if !found {
            return Err("The Parasolid data does not contain any faces.".to_owned());
        }
        let bodies: BTreeMap<Option<u32>, Vec<Triangle>> = bodies
            .into_iter()
            .map(|(body, faces)| (body, tessellate_faces(&faces)))
            .collect();

        let mut output = Vec::new();
        let instanced: HashSet<u32> = self
            .nodes
            .values()
            .filter(|node| node.kind == INSTANCE)
            .filter_map(|node| node.pointer("part"))
            .collect();
        for (body, triangles) in &bodies {
            if body.is_none_or(|body| !instanced.contains(&body)) {
                output.extend(triangles);
            }
        }
        let identity = Placement {
            rotation: DMat3::IDENTITY,
            translation: DVec3::ZERO,
        };
        for (id, node) in &self.nodes {
            if node.kind == ASSEMBLY && !instanced.contains(id) {
                self.place(*id, identity, &bodies, 0, &mut 0, &mut output)?;
            }
        }
        if output.is_empty() {
            return Err("The Parasolid faces could not be tessellated.".to_owned());
        }
        Ok(output)
    }

    fn place(
        &self,
        assembly: u32,
        parent: Placement,
        bodies: &BTreeMap<Option<u32>, Vec<Triangle>>,
        depth: usize,
        visits: &mut usize,
        output: &mut Vec<Triangle>,
    ) -> Result<(), String> {
        *visits += 1;
        if depth > MAX_DEPTH || *visits > 1_000_000 {
            return Err("The Parasolid assembly is nested too deeply.".to_owned());
        }
        let first = self
            .node(Some(assembly), ASSEMBLY)
            .and_then(|node| node.pointer("sub_instance"));
        for id in self.chain(first, INSTANCE, "next_in_part") {
            let instance = &self.nodes[&id];
            let mut placement = parent;
            if let Some(transform) = self.node(instance.pointer("transform"), 100) {
                let scale = transform.number("scale").unwrap_or(1.0);
                let matrix = transform.get("rotation_matrix");
                if let Some(matrix) = matrix.first_chunk::<9>() {
                    let local = DMat3::from_cols_array(matrix).transpose() * scale;
                    let offset = transform.vector("translation_vector").unwrap_or_default();
                    placement.translation += parent.rotation * (offset * scale);
                    placement.rotation = parent.rotation * local;
                }
            }
            let part = instance.pointer("part");
            if let Some(triangles) = bodies.get(&part) {
                if output.len() + triangles.len() > MAX_TRIANGLES {
                    return Err("The Parasolid assembly is too large.".to_owned());
                }
                let mirrored = placement.rotation.determinant() < 0.0;
                output.extend(triangles.iter().map(|triangle| {
                    let mut triangle =
                        triangle.map(|point| placement.rotation * point + placement.translation);
                    if mirrored {
                        triangle.swap(1, 2);
                    }
                    triangle
                }));
            } else if let Some(part) = part {
                self.place(part, placement, bodies, depth + 1, visits, output)?;
            }
        }
        Ok(())
    }

    fn vertex(&self, id: Option<u32>) -> Option<DVec3> {
        self.node(self.node(id, 18)?.pointer("point"), 29)?
            .vector("pvec")
    }

    fn face(&self, face: &Node) -> FaceJob {
        let mut loops = Vec::new();
        for id in self.chain(face.pointer("loop"), 15, "next") {
            let mut edges = Vec::new();
            for fin in self.chain(self.nodes[&id].pointer("fin"), 17, "forward") {
                let fin = &self.nodes[&fin];
                let Some(edge) = fin.pointer("edge") else {
                    continue;
                };
                let end = self.vertex(fin.pointer("vertex"));
                let start = self
                    .node(fin.pointer("backward"), 17)
                    .and_then(|previous| self.vertex(previous.pointer("vertex")));
                let ends = start.zip(end);
                let negative = fin.negative();
                let Some(points) = self.edge_points(edge, fin, ends, negative) else {
                    continue;
                };
                let mut points = points.to_vec();
                if negative {
                    points.reverse();
                }
                edges.push((edge as usize, points));
            }
            if !edges.is_empty() {
                loops.push(edges);
            }
        }
        let points: Vec<Vec<DVec3>> = loops
            .iter()
            .map(|edges| {
                edges
                    .iter()
                    .flat_map(|(_, points)| points.iter().copied())
                    .collect()
            })
            .collect();
        let surface = face
            .pointer("surface")
            .and_then(|id| self.surface(id, &points, 0));
        FaceJob {
            surface,
            loops,
            reversed: face.negative(),
            turned: false,
        }
    }

    /// The points of an edge in its own direction. Cached so that both
    /// adjacent faces use identical points.
    fn edge_points(
        &self,
        id: u32,
        fin: &Node,
        ends: Option<(DVec3, DVec3)>,
        negative: bool,
    ) -> Option<Rc<Vec<DVec3>>> {
        if let Some(points) = self.edges.borrow().get(&id) {
            return points.clone();
        }
        let ends = ends.map(|(start, end)| if negative { (end, start) } else { (start, end) });
        let curve = self
            .node(Some(id), 16)
            .and_then(|edge| edge.pointer("curve"))
            .and_then(|curve| self.curve(curve, 0))
            .or_else(|| {
                // Tolerant edges have a curve for each fin instead.
                let mut curve = self.curve(fin.pointer("curve")?, 0)?;
                curve.reversed ^= negative;
                Some(curve)
            });
        let points = match (curve, ends) {
            (Some(curve), Some((start, end))) => curve
                .points(start, end, None)
                .or_else(|| Some(vec![start, end])),
            (Some(curve), None) => curve.closed_points(),
            (None, Some((start, end))) => Some(vec![start, end]),
            (None, None) => None,
        };
        let points = points.map(Rc::new);
        self.edges.borrow_mut().insert(id, points.clone());
        points
    }

    // -----------------------------------------------------------------------
    // Geometry
    // -----------------------------------------------------------------------

    fn curve(&self, id: u32, depth: usize) -> Option<Curve> {
        if depth > MAX_DEPTH {
            return None;
        }
        let node = self.nodes.get(&id)?;
        let kind = match node.kind {
            30 => CurveKind::Line,
            31 | 32 => {
                let normal = node.vector("normal")?.try_normalize()?;
                let x = perpendicular(normal, node.vector("x_axis")?);
                let (major, minor) = if node.kind == 31 {
                    (node.number("radius")?, node.number("radius")?)
                } else {
                    (node.number("major_radius")?, node.number("minor_radius")?)
                };
                CurveKind::Ellipse {
                    center: node.vector("centre")?,
                    major: x * major,
                    minor: normal.cross(x) * minor,
                }
            }
            38 => CurveKind::Nurbs(polyline(&self.chart(node)?)?),
            133 => {
                let mut curve = self.curve(node.pointer("basis_curve")?, depth + 1)?;
                curve.reversed ^= node.negative();
                return Some(curve);
            }
            134 => {
                let (degree, knots, poles) = self.spline_curve(id)?;
                let poles = homogeneous(&poles, 3)?;
                CurveKind::Nurbs(SplineCurve::new(degree, knots, poles)?)
            }
            137 => {
                let support = node.pointer("surface")?;
                let (degree, knots, poles) = self.spline_curve(node.pointer("b_curve")?)?;
                let spline = SplineCurve::new(degree, knots, homogeneous(&poles, 2)?)?;
                let support = self.support(support, depth + 1)?;
                let points = embedded_points(spline, |uv| support.at(uv));
                CurveKind::Nurbs(polyline(&points?)?)
            }
            _ => return None,
        };
        Some(Curve {
            kind,
            reversed: node.negative(),
        })
    }

    /// The surface that the parameters of a curve refer to.
    fn support(&self, id: u32, depth: usize) -> Option<Support> {
        let node = self.nodes.get(&id)?;
        match node.kind {
            60 if depth <= MAX_DEPTH => {
                let mut support = self.support(node.pointer("surface")?, depth + 1)?;
                support.offset += node.number("offset")?;
                Some(support)
            }
            68 => {
                let profile = node.pointer("profile")?;
                Some(Support {
                    basis: Basis::Revolved {
                        profile: self.profile(profile, depth)?,
                        reversed: self.nodes.get(&profile)?.negative(),
                        base: node.vector("base")?,
                        axis: node.vector("axis")?.try_normalize()?,
                    },
                    offset: 0.0,
                })
            }
            _ => {
                let surface = self.surface(id, &[], depth)?;
                let turned = surface.inward != node.negative();
                Some(Support {
                    basis: Basis::Surface { surface, turned },
                    offset: 0.0,
                })
            }
        }
    }

    /// The points of an intersection curve, including its exact ends.
    fn chart(&self, node: &Node) -> Option<Vec<DVec3>> {
        let vectors = |node: &Node| -> Vec<DVec3> {
            node.get("hvec")
                .as_chunks::<3>()
                .0
                .iter()
                .map(|chunk| DVec3::from(*chunk))
                .filter(|point| point.is_finite())
                .collect()
        };
        let terminator = |name: &str| {
            self.node(node.pointer(name), 41)
                .filter(|limit| limit.number("type") == Some(f64::from(b'T')))
                .and_then(|limit| vectors(limit).first().copied())
        };
        let mut points: Vec<DVec3> = terminator("start").into_iter().collect();
        points.extend(vectors(self.node(node.pointer("chart"), 40)?));
        points.extend(terminator("end"));
        Some(points)
    }

    /// The degree, the knots, and the raw poles of a B-curve.
    fn spline_curve(&self, id: u32) -> Option<(usize, Vec<f64>, Poles<'_>)> {
        let nurbs = self.node(self.node(Some(id), 134)?.pointer("nurbs"), 136)?;
        let knots = self.knots(nurbs, "knots", "knot_mult")?;
        Some((nurbs.number("degree")? as usize, knots, self.poles(nurbs)?))
    }

    fn poles(&self, nurbs: &Node) -> Option<Poles<'_>> {
        let vertices = self.node(nurbs.pointer("bspline_vertices"), 45)?;
        Some(Poles {
            values: vertices.get("vertices"),
            dimension: nurbs.number("vertex_dim")? as usize,
            rational: nurbs.number("rational")? != 0.0,
        })
    }

    fn knots(&self, nurbs: &Node, knots: &str, multiplicities: &str) -> Option<Vec<f64>> {
        let knots = self.node(nurbs.pointer(knots), 128)?.get("knots");
        let multiplicities = self.node(nurbs.pointer(multiplicities), 127)?.get("mult");
        if knots.len() != multiplicities.len() || multiplicities.iter().any(|m| *m > 64.0) {
            return None;
        }
        Some(
            knots
                .iter()
                .zip(multiplicities)
                .flat_map(|(knot, count)| std::iter::repeat_n(*knot, *count as usize))
                .collect(),
        )
    }

    fn profile(&self, id: u32, depth: usize) -> Option<Profile> {
        if let Some(line) = self.node(Some(id), 30) {
            let direction = line.vector("direction")?;
            return Some(Profile::Line {
                origin: line.vector("pvec")?,
                direction: if line.negative() {
                    -direction
                } else {
                    direction
                },
            });
        }
        Some(Profile::Curve(self.curve(id, depth + 1)?))
    }

    fn surface(&self, id: u32, loops: &[Vec<DVec3>], depth: usize) -> Option<Surface> {
        if depth > MAX_DEPTH {
            return None;
        }
        let node = self.nodes.get(&id)?;
        // The normal, or the axis, and both axes perpendicular to it.
        let axes = |name: &str| -> Option<[DVec3; 3]> {
            let z = node.vector(name)?.try_normalize()?;
            let x = perpendicular(z, node.vector("x_axis").unwrap_or(DVec3::ZERO));
            Some([x, z.cross(x), z])
        };
        let mut inward = node.negative();
        let kind = match node.kind {
            50 => {
                let [u, v, _] = axes("normal")?;
                SurfaceKind::Plane {
                    origin: node.vector("pvec")?,
                    u,
                    v,
                }
            }
            51 => {
                let [x, y, axis] = axes("axis")?;
                SurfaceKind::Cone {
                    center: node.vector("pvec")?,
                    axis,
                    x,
                    y,
                    radius: node.number("radius")?,
                    slope: 0.0,
                }
            }
            52 => {
                let [x, y, axis] = axes("axis")?;
                // The cone widens along its axis. The published formula has the
                // opposite sign, but the edges in real files contradict it.
                SurfaceKind::Cone {
                    center: node.vector("pvec")?,
                    axis,
                    x,
                    y,
                    radius: node.number("radius")?,
                    slope: node.number("sin_half_angle")? / node.number("cos_half_angle")?,
                }
            }
            53 => SurfaceKind::Sphere {
                center: node.vector("centre")?,
                radius: node.number("radius")?,
                axes: axes("axis")?,
            },
            54 => SurfaceKind::Torus {
                center: node.vector("centre")?,
                axes: axes("axis")?,
                major: node.number("major_radius")?,
                minor: node.number("minor_radius")?,
            },
            56 => {
                let mut supports = Vec::new();
                for support in node.pointers("surface") {
                    supports.push(self.surface(support, loops, depth + 1)?);
                }
                let radius = node.number("range")?.abs();
                let [a, b] = supports.as_slice() else {
                    return None;
                };
                let spine = self.spine(node.pointer("spine")?, loops, depth + 1)?;
                let mut blend = Surface::blend(&spine, radius, [a, b])?;
                blend.inward = inward;
                return Some(blend);
            }
            60 => {
                let mut basis = self.surface(node.pointer("surface")?, loops, depth + 1)?;
                let natural = basis.inward != self.nodes[&node.pointer("surface")?].negative();
                basis.inward = natural != inward;
                return basis.offset(node.number("offset")?);
            }
            67 => {
                let profile = self.profile(node.pointer("section")?, depth)?;
                let mut surface = Surface::extruded(&profile, node.vector("sweep")?, loops)?;
                surface.inward ^= inward;
                return Some(surface);
            }
            68 => {
                let profile = self.profile(node.pointer("profile")?, depth)?;
                let (base, axis) = (node.vector("base")?, node.vector("axis")?);
                let mut surface = Surface::revolved(&profile, base, axis, loops)?;
                // The profile is the first parameter here.
                inward = !inward;
                surface.inward ^= inward;
                return Some(surface);
            }
            124 => {
                let nurbs = self.node(node.pointer("nurbs"), 126)?;
                let count = [
                    nurbs.number("n_u_vertices")? as usize,
                    nurbs.number("n_v_vertices")? as usize,
                ];
                let degree = [
                    nurbs.number("u_degree")? as usize,
                    nurbs.number("v_degree")? as usize,
                ];
                let knots = [
                    self.knots(nurbs, "u_knots", "u_knot_mult")?,
                    self.knots(nurbs, "v_knots", "v_knot_mult")?,
                ];
                let poles = homogeneous(&self.poles(nurbs)?, 3)?;
                if count[0].checked_mul(count[1]) != Some(poles.len()) || poles.is_empty() {
                    return None;
                }
                // Poles are stored along v for every u. The boundary tells if
                // a writer used the other order.
                let build = |along_v: bool| {
                    let columns: Vec<Vec<DVec4>> = (0..count[0])
                        .map(|u| {
                            (0..count[1])
                                .map(|v| {
                                    poles[if along_v {
                                        u * count[1] + v
                                    } else {
                                        v * count[0] + u
                                    }]
                                })
                                .collect()
                        })
                        .collect();
                    SplineSurface::from_columns(degree, knots.clone(), &columns).map(|spline| {
                        Surface {
                            kind: SurfaceKind::Nurbs(spline),
                            inward,
                        }
                    })
                };
                let surface = build(true)?;
                let boundary = loops.concat();
                if !surface.contains(&boundary) {
                    if let Some(other) = build(false).filter(|other| other.contains(&boundary)) {
                        return Some(other);
                    }
                }
                return Some(surface);
            }
            _ => return None,
        };
        Some(Surface { kind, inward })
    }

    /// Points along the spine of a blend, as far as the face reaches.
    fn spine(&self, id: u32, loops: &[Vec<DVec3>], depth: usize) -> Option<Vec<DVec3>> {
        const STEPS: usize = 32;
        if let Some(line) = self.node(Some(id), 30) {
            let (origin, direction) = (line.vector("pvec")?, line.vector("direction")?);
            let (low, high) = loops
                .iter()
                .flatten()
                .map(|point| (*point - origin).dot(direction))
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), t| {
                    (low.min(t), high.max(t))
                });
            return (low < high).then(|| {
                (0..=STEPS)
                    .map(|step| {
                        origin + direction * (low + (high - low) * step as f64 / STEPS as f64)
                    })
                    .collect()
            });
        }
        let curve = self.curve(id, depth)?;
        let CurveKind::Nurbs(spline) = &curve.kind else {
            return curve.closed_points();
        };
        // Unlike other splines here, a spine may be open.
        let (low, high) = spline.domain();
        let (low, high) = if curve.reversed {
            (-high, -low)
        } else {
            (low, high)
        };
        let parameters = curve.sample(low, high).into_iter();
        Some(parameters.filter_map(|t| curve.eval(t)).collect())
    }
}

/// Control points as stored: rational poles are multiplied by their weight.
struct Poles<'a> {
    values: &'a [f64],
    dimension: usize,
    rational: bool,
}

fn homogeneous(poles: &Poles<'_>, dimension: usize) -> Option<Vec<DVec4>> {
    if poles.dimension != dimension + usize::from(poles.rational) {
        return None;
    }
    let result: Vec<DVec4> = poles
        .values
        .chunks_exact(poles.dimension)
        .map(|chunk| {
            let mut pole = DVec4::W;
            pole.as_mut()[..dimension].copy_from_slice(&chunk[..dimension]);
            if poles.rational {
                pole.w = chunk[dimension];
            }
            pole
        })
        .collect();
    result.iter().all(|pole| pole.is_finite()).then_some(result)
}

/// A curve through points, parameterised by their distance.
fn polyline(points: &[DVec3]) -> Option<SplineCurve> {
    let mut points = points.to_vec();
    points.dedup();
    let mut knots = vec![0.0, 0.0];
    let mut length = 0.0;
    for pair in points.windows(2) {
        length += pair[0].distance(pair[1]);
        knots.push(length);
    }
    knots.push(length);
    let poles = points.iter().map(|point| point.extend(1.0)).collect();
    SplineCurve::new(1, knots, poles)
}

/// A surface for the curves on it. Offsets are exact here, while those of
/// spline surfaces are approximated for faces.
struct Support {
    basis: Basis,
    offset: f64,
}

enum Basis {
    /// The parameters are the one of the profile, and the angle.
    Revolved {
        profile: Profile,
        reversed: bool,
        base: DVec3,
        axis: DVec3,
    },
    /// `turned` tells that the normal is opposite to the one of the file.
    Surface { surface: Surface, turned: bool },
}

impl Support {
    fn at(&self, uv: DVec2) -> Option<DVec3> {
        let point = self.basis.at(uv)?;
        if self.offset == 0.0 {
            return Some(point);
        }
        Some(point + self.basis.normal(uv, point)? * self.offset)
    }
}

impl Basis {
    fn at(&self, uv: DVec2) -> Option<DVec3> {
        match self {
            Self::Revolved {
                profile,
                reversed,
                base,
                axis,
            } => {
                let t = if *reversed { -uv.x } else { uv.x };
                let point = match profile {
                    Profile::Line { origin, direction } => *origin + *direction * t,
                    Profile::Curve(curve) => curve.eval(t)?,
                };
                Some(*base + DQuat::from_axis_angle(*axis, uv.y) * (point - *base))
            }
            Self::Surface { surface, .. } => surface.at(uv),
        }
    }

    fn normal(&self, uv: DVec2, point: DVec3) -> Option<DVec3> {
        match self {
            Self::Revolved { base, axis, .. } => {
                let step = DVec2::X * 1.0e-6;
                let along = self.at(uv + step)? - self.at(uv - step)?;
                along.cross(axis.cross(point - *base)).try_normalize()
            }
            Self::Surface { surface, turned } => {
                let normal = surface.natural_normal(uv)?;
                Some(if *turned { -normal } else { normal })
            }
        }
    }
}

/// Samples a curve in the parameter space of a surface.
fn embedded_points(
    spline: SplineCurve,
    surface: impl Fn(DVec2) -> Option<DVec3>,
) -> Option<Vec<DVec3>> {
    const MIN_STEPS: usize = 8;
    const MAX_STEPS: usize = 128;
    let (low, high) = spline.domain();
    let mut breaks: Vec<f64> = spline
        .knots
        .iter()
        .copied()
        .filter(|knot| (low..=high).contains(knot))
        .collect();
    breaks.dedup();
    let curve = Curve {
        kind: CurveKind::Nurbs(spline),
        reversed: false,
    };
    let at = |t: f64| {
        let uv = curve.eval(t)?;
        surface(DVec2::new(uv.x, uv.y))
    };
    let mut points = vec![at(low)?];
    for span in breaks.windows(2) {
        let mut steps = MIN_STEPS;
        loop {
            let mut part = vec![at(span[0])?];
            for step in 1..=steps {
                part.push(at(
                    span[0] + (span[1] - span[0]) * step as f64 / steps as f64
                )?);
            }
            let smooth = part.windows(3).all(|p| {
                let (first, second) = (p[1] - p[0], p[2] - p[1]);
                first.angle_between(second) <= ANGULAR_STEP
                    || !first.angle_between(second).is_finite()
            });
            if smooth || steps >= MAX_STEPS {
                points.extend(part.drain(1..));
                break;
            }
            steps *= 2;
        }
    }
    Some(points)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(triangles: &[Triangle]) -> f64 {
        triangles
            .iter()
            .map(|[a, b, c]| a.dot(b.cross(*c)) / 6.0)
            .sum()
    }

    fn open_edges(mesh: &RawMesh) -> usize {
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &mesh.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *edges.entry((a, b)).or_default() += 1;
                *edges.entry((b, a)).or_default() -= 1;
            }
        }
        edges.values().filter(|count| **count != 0).count()
    }

    #[test]
    fn parses_example_xt_file() {
        let bytes = std::fs::read("tests/fixtures/example.x_t").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(!mesh.triangles.is_empty());
        assert_eq!(open_edges(&mesh), 0);
    }

    /// A text file with one body whose faces are given with their geometry.
    fn text_file(nodes: &str) -> Vec<u8> {
        format!("T5 : XT 18 SCH_1200000_12006 0 {nodes}1 0 ").into_bytes()
    }

    #[test]
    fn tessellates_cones_between_ring_edges() {
        // Radius 2 at z = 0 and 1 at z = 1; the axis points to the wide end.
        let nodes = "14 2 1 0 ?0 0 3 0 4 +0 0 0 0 0 \
            15 3 2 0 5 2 6 15 6 3 0 7 2 0 \
            17 5 0 3 5 5 0 0 8 0 0 +17 7 0 6 7 7 0 0 9 0 0 -\
            16 8 4 0 ?5 0 0 10 0 0 0 16 9 5 0 ?7 0 0 11 0 0 0 \
            31 10 6 0 0 0 0 0 +0 0 0 0 0 1 1 0 0 2 \
            31 11 7 0 0 0 0 0 +0 0 1 0 0 1 1 0 0 1 \
            52 4 8 0 0 0 0 0 -0 0 0 0 0 -1 2 .7071067811865476 .7071067811865476 1 0 0 \
            14 12 9 0 ?0 0 13 0 14 -0 0 0 0 0 15 13 10 0 15 12 0 \
            17 15 0 13 15 15 0 0 8 0 0 -50 14 11 0 0 0 0 0 +0 0 0 0 0 1 1 0 0 \
            14 16 12 0 ?0 0 17 0 18 +0 0 0 0 0 15 17 13 0 19 16 0 \
            17 19 0 17 19 19 0 0 9 0 0 +50 18 14 0 0 0 0 0 +0 0 1 0 0 1 1 0 0 ";
        let triangles = tessellate_stream(&text_file(nodes)).unwrap();
        let expected = std::f64::consts::PI / 3.0 * 7.0;
        let volume = volume(&triangles);
        assert!((volume / expected - 1.0).abs() < 0.012, "{volume}");
        assert_eq!(open_edges(&weld(&triangles, 1.0).unwrap()), 0);
    }

    #[test]
    fn reads_both_kinds_of_threads() {
        // Only the one for curves has a point on the helix, and only the one
        // for surfaces has a gap.
        let nodes = "184 2 0 0 0 0 0 1 1 0 0 +0 5 .5 .001 \
            163 3 0 0 0 0 0 1 +0 5 .5 .1 .001 ";
        let model = Model::read(&text_file(nodes)).unwrap();
        assert_eq!(model.nodes[&2].vector("point"), Some(DVec3::X));
        assert_eq!(model.nodes[&3].number("gap"), Some(0.1));
    }

    #[test]
    fn rejects_invalid_xt_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"solid test").is_err());
        assert!(parse(b"PS\0\0\0\x05").is_err());
        assert!(parse(&text_file("")).is_err());
        assert!(parse(&text_file("999 1 ")).is_err());
        assert!(parse(&text_file("82 99999999 1 5 ")).is_err());
    }

    #[test]
    fn samples_rings_on_surfaces_of_revolution() {
        let ring = || {
            // The angle changes, and the profile parameter stays the same.
            let poles = vec![
                DVec4::new(2.0, 0.0, 0.0, 1.0),
                DVec4::new(2.0, std::f64::consts::TAU, 0.0, 1.0),
            ];
            SplineCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], poles).unwrap()
        };
        for (offset, radius) in [(0.0, 5.0), (0.5, 4.5)] {
            let support = Support {
                basis: Basis::Revolved {
                    profile: Profile::Line {
                        origin: DVec3::X * 5.0,
                        direction: DVec3::Z,
                    },
                    reversed: false,
                    base: DVec3::ZERO,
                    axis: DVec3::Z,
                },
                offset,
            };
            let points = embedded_points(ring(), |uv| support.at(uv)).unwrap();
            assert!(points.len() > 48, "{}", points.len());
            for point in points {
                assert!((point.z - 2.0).abs() < 1.0e-9);
                assert!(
                    (point.truncate().length() - radius).abs() < 1.0e-6,
                    "{point}"
                );
            }
        }
    }
}
