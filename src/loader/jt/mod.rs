//! Siemens JT (`.jt`) loader for versions 8 to 10.
//!
//! A JT file has a tree of parts, and their shapes in different levels of
//! detail. This reads the triangles of the finest level. The exact surfaces,
//! which only some of the files have, are not needed for that. The format is
//! described in the JT File Format Reference and ISO 14306.

mod codec;
mod reader;
mod scene;
mod shape;
mod topology;

use super::brep::map_parallel;
use super::files::{file_name, names, Finder};
use crate::mesh::RawMesh;
use glam::{Affine3A, DMat4, DVec3};
use reader::{Id, Reader, Version};
use scene::{Kind, Scene, END};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::rc::Rc;

const TRUNCATED: &str = "The JT file is truncated.";
/// The second part of most ids of object types.
const FAMILY: u16 = 0x2ac8;
const VERSION_LEN: usize = 80;
const PACKED_ZLIB: u8 = 2;
const PACKED_XZ: u8 = 3;
const MAX_SCENE_BYTES: u64 = 1 << 30;
const MAX_DEPTH: usize = 256;
const MAX_FILE_DEPTH: usize = 16;
const MAX_PLACED: usize = 1_000_000;
const MAX_TRIANGLES: usize = 50_000_000;
const EXTENSIONS: &[&str] = &[".jt"];

struct File {
    data: Vec<u8>,
    big_endian: bool,
    version: Version,
    segments: HashMap<Id, (usize, usize)>,
    scene: Scene,
}

/// A shape by the number of its file and its segment.
type ShapeKey = (usize, Id);

struct Placer {
    files: Vec<Rc<File>>,
    /// The numbers of the other files. Those that can't be read have none.
    known: HashMap<PathBuf, Option<usize>>,
    finder: Option<Finder>,
    places: BTreeMap<ShapeKey, Vec<DMat4>>,
    missing: BTreeSet<String>,
    count: usize,
}

/// Where a node is, and how long a unit is in millimetres.
#[derive(Clone, Copy)]
struct Place {
    transform: DMat4,
    unit: f64,
    depth: usize,
    file_depth: usize,
}

/// Returns the model, the number of shapes, and why some are missing.
pub fn parse(
    bytes: &[u8],
    base_dir: Option<&Path>,
) -> Result<(RawMesh, usize, Option<String>), String> {
    let file = Rc::new(File::read(bytes.to_vec())?);
    let mut placer = Placer {
        files: vec![Rc::clone(&file)],
        known: HashMap::new(),
        finder: base_dir.map(|folder| Finder::new(folder, "", EXTENSIONS)),
        places: BTreeMap::new(),
        missing: BTreeSet::new(),
        count: 0,
    };
    let start = Place {
        transform: DMat4::IDENTITY,
        unit: file.scene.unit.unwrap_or(1.0),
        depth: 0,
        file_depth: 0,
    };
    if let Some(root) = file.scene.root {
        placer.place(0, root, start)?;
    }

    let shapes: Vec<(&[u8], &File)> = placer
        .places
        .keys()
        .map(|(number, id)| {
            let file = &*placer.files[*number];
            (file.segment(*id).unwrap_or_default(), file)
        })
        .collect();
    let meshes = map_parallel(&shapes, |(data, file)| shape::read(file.reader(data)));
    let mut output = RawMesh::default();
    let mut shown = 0;
    let mut broken = 0;
    let mut other = false;
    for (mesh, places) in meshes.iter().zip(placer.places.values()) {
        let mesh = match mesh {
            Ok(Some(mesh)) => mesh,
            Ok(None) => {
                other = true;
                continue;
            }
            Err(_) => {
                broken += places.len();
                continue;
            }
        };
        for place in places {
            if output.triangles.len() + mesh.triangles.len() > MAX_TRIANGLES {
                return Err("The JT file has too many triangles.".to_owned());
            }
            let transform = Affine3A::from_mat4(place.as_mat4());
            if place.determinant() < 0.0 {
                let mut triangles = mesh.triangles.clone();
                triangles.iter_mut().for_each(|corners| corners.swap(1, 2));
                output.append_transformed(&mesh.vertices, &triangles, transform)?;
            } else {
                output.append_transformed(&mesh.vertices, &mesh.triangles, transform)?;
            }
            shown += 1;
        }
    }
    let missing = placer.missing;
    if output.is_empty() {
        return Err(if !missing.is_empty() {
            format!(
                "The parts of the assembly can't be shown: {}. They have to be in the same folder or near it.",
                names(&missing)
            )
        } else if broken > 0 {
            "The shapes in the JT file can't be read.".to_owned()
        } else if other {
            "The JT file only has lines or points, which are not supported.".to_owned()
        } else {
            "The JT file does not have any visible triangles.".to_owned()
        });
    }
    let mut warnings = Vec::new();
    if !missing.is_empty() {
        warnings.push(format!("Some parts are missing: {}.", names(&missing)));
    }
    if broken > 0 {
        warnings.push(format!("Shapes that can't be read: {broken}."));
    }
    let warning = (!warnings.is_empty()).then(|| warnings.join(" "));
    Ok((output, shown, warning))
}

impl Reader<'_> {
    /// Skips the length, the type and the number of an object, and returns
    /// the type.
    fn skip_header(&mut self) -> Result<Id, String> {
        self.u32()?;
        let id = self.id()?;
        self.u8()?;
        if self.version != Version::V8 {
            self.u32()?;
        }
        Ok(id)
    }
}

impl<'a> Reader<'a> {
    /// Reads the type of an object, its base type, its number from version 9,
    /// and its data. There is nothing at the end of a list.
    fn element(&mut self) -> Result<Option<(Id, u8, u32, Reader<'a>)>, String> {
        let len = self.count(1)?;
        let data = self.take(len)?;
        let mut data = self.with(data);
        let id = data.id()?;
        if id == END {
            return Ok(None);
        }
        let base = data.u8()?;
        let object = match self.version {
            Version::V8 => 0,
            _ => data.u32()?,
        };
        Ok(Some((id, base, object, data)))
    }
}

impl File {
    fn read(data: Vec<u8>) -> Result<Self, String> {
        let text = data.get(..VERSION_LEN).ok_or(TRUNCATED)?;
        let text = String::from_utf8_lossy(text);
        let number = text
            .trim_start()
            .strip_prefix("Version ")
            .and_then(|text| text.split_whitespace().next())
            .ok_or("The file is not a JT file.")?
            .to_owned();
        let version = match number.split('.').next() {
            Some("8") => Version::V8,
            Some("9") => Version::V9,
            Some("10") => Version::V10,
            _ => return Err(format!("JT version {number} is not supported.")),
        };
        let big_endian = match data.get(VERSION_LEN) {
            Some(0) => false,
            Some(1) => true,
            _ => return Err("The JT file has an invalid header.".to_owned()),
        };
        let mut reader = Reader::new(&data[VERSION_LEN + 1..], big_endian, version);
        reader.u32()?;
        let long = version == Version::V10;
        let offset = |reader: &mut Reader<'_>| -> Result<usize, String> {
            let value = if long {
                reader.u64()?
            } else {
                reader.u32()?.into()
            };
            usize::try_from(value).map_err(|_| TRUNCATED.to_owned())
        };
        let contents = offset(&mut reader)?;
        let scene_id = reader.id()?;

        let mut reader = reader.with(data.get(contents..).ok_or(TRUNCATED)?);
        let mut segments = HashMap::new();
        for _ in 0..reader.count(if long { 32 } else { 28 })? {
            let id = reader.id()?;
            let start = offset(&mut reader)?;
            let len = reader.u32()? as usize;
            reader.u32()?;
            segments.insert(id, (start, len));
        }
        let mut file = Self {
            data: Vec::new(),
            big_endian,
            version,
            segments,
            scene: Scene::default(),
        };
        let packed = segment(&data, &file.segments, scene_id).ok_or(TRUNCATED)?;
        let unpacked = unpack(file.reader(packed))?;
        file.scene = Scene::read(file.reader(&unpacked))?;
        file.data = data;
        Ok(file)
    }

    fn reader<'a>(&self, data: &'a [u8]) -> Reader<'a> {
        Reader::new(data, self.big_endian, self.version)
    }

    fn segment(&self, id: Id) -> Option<&[u8]> {
        segment(&self.data, &self.segments, id)
    }
}

/// The data of a segment behind its header, which has the id, the type, and
/// the length again.
fn segment<'a>(data: &'a [u8], segments: &HashMap<Id, (usize, usize)>, id: Id) -> Option<&'a [u8]> {
    const HEADER_LEN: usize = 16 + 4 + 4;
    let (start, len) = *segments.get(&id)?;
    let end = start.checked_add(len)?.min(data.len());
    data.get(start.checked_add(HEADER_LEN)?..end)
}

fn unpack(mut reader: Reader<'_>) -> Result<Vec<u8>, String> {
    const INVALID: &str = "The JT file has invalid compressed data.";
    let flag = reader.u32()?;
    let len = reader.u32()? as usize;
    let kind = reader.u8()?;
    let data = reader.take(len.checked_sub(1).ok_or(INVALID)?)?;
    let mut output = Vec::new();
    let result = match kind {
        PACKED_ZLIB if flag == u32::from(PACKED_ZLIB) => flate2::read::ZlibDecoder::new(data)
            .take(MAX_SCENE_BYTES)
            .read_to_end(&mut output),
        PACKED_XZ if flag == u32::from(PACKED_XZ) => lzma_rust2::XzReader::new(data, false)
            .take(MAX_SCENE_BYTES)
            .read_to_end(&mut output),
        _ => return Ok(data.to_vec()),
    };
    result.map_err(|_| INVALID)?;
    Ok(output)
}

impl Placer {
    /// Collects the places of all shapes below a node. Returns if there are
    /// any.
    fn place(&mut self, number: usize, object: u32, place: Place) -> Result<bool, String> {
        self.count += 1;
        if self.count > MAX_PLACED || place.depth > MAX_DEPTH {
            return Err("The JT file has too many parts.".to_owned());
        }
        let file = Rc::clone(&self.files[number]);
        let Some(node) = file.scene.node(object) else {
            return Ok(false);
        };
        let mut local = file.scene.transform(node);
        local.w_axis = (local.w_axis.truncate() * place.unit).extend(local.w_axis.w);
        let place = Place {
            transform: place.transform * local,
            unit: file.scene.unit(object).unwrap_or(place.unit),
            depth: place.depth + 1,
            ..place
        };
        if node.kind == Kind::Shape {
            let Some(id) = file.scene.shape(object) else {
                return Ok(false);
            };
            let transform = place.transform * DMat4::from_scale(DVec3::splat(place.unit));
            self.places.entry((number, id)).or_default().push(transform);
            return Ok(true);
        }
        if let Some(name) = node.file.as_ref().filter(|_| node.children.is_empty()) {
            return self.place_file(name, place);
        }
        let mut found = false;
        for child in &node.children {
            found |= self.place(number, *child, place)?;
            if found && node.kind == Kind::Details {
                break;
            }
        }
        Ok(found)
    }

    fn place_file(&mut self, name: &str, place: Place) -> Result<bool, String> {
        let path = self.finder.as_mut().and_then(|finder| finder.find(name));
        let number = path.and_then(|path| {
            *self.known.entry(path).or_insert_with_key(|path| {
                let file = File::read(std::fs::read(path).ok()?).ok()?;
                self.files.push(Rc::new(file));
                Some(self.files.len() - 1)
            })
        });
        let Some(number) = number.filter(|_| place.file_depth < MAX_FILE_DEPTH) else {
            self.missing.insert(file_name(name).to_owned());
            return Ok(false);
        };
        let scene = &self.files[number].scene;
        let place = Place {
            unit: scene.unit.unwrap_or(place.unit),
            file_depth: place.file_depth + 1,
            ..place
        };
        match scene.root {
            Some(root) => self.place(number, root, place),
            None => Ok(false),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ROOT: u32 = 0x10dd_103e;
    const GROUP: u32 = 0x10dd_101b;
    const DETAILS: u32 = 0x10dd_102c;
    const SHAPE: u32 = 0x10dd_1077;
    const TRANSFORM: u32 = 0x10dd_1083;
    const TEXT: u32 = 0x10dd_106e;
    const LATE: Id = (
        0xe0b0_5be5,
        0xfbbd,
        0x11d1,
        [0xa3, 0xa7, 0x00, 0xaa, 0x00, 0xd1, 0x09, 0x54],
    );
    const SCENE: Id = (1, 0, 0, [0; 8]);
    const STRIP: Id = (2, 0, 0, [0; 8]);

    fn family(kind: u32) -> Id {
        (kind, FAMILY, 0, [0; 8])
    }

    #[derive(Default)]
    struct Writer(Vec<u8>);

    impl Writer {
        fn add(mut self, data: impl AsRef<[u8]>) -> Self {
            self.0.extend(data.as_ref());
            self
        }

        fn words(mut self, words: &[u32]) -> Self {
            self.0
                .extend(words.iter().flat_map(|word| word.to_le_bytes()));
            self
        }

        fn floats(self, values: &[f32]) -> Self {
            self.words(
                &values
                    .iter()
                    .map(|value| value.to_bits())
                    .collect::<Vec<_>>(),
            )
        }

        fn id(self, id: Id) -> Self {
            self.words(&[id.0])
                .add(id.1.to_le_bytes())
                .add(id.2.to_le_bytes())
                .add(id.3)
        }

        fn text(self, text: &str) -> Self {
            let units: Vec<u8> = text.encode_utf16().flat_map(u16::to_le_bytes).collect();
            self.words(&[text.len() as u32]).add(units)
        }

        fn element(self, id: Id, base: u8, data: Self) -> Self {
            self.words(&[data.0.len() as u32 + 17])
                .id(id)
                .add([base])
                .add(data.0)
        }

        fn end(self) -> Self {
            self.words(&[16]).id(END)
        }
    }

    /// A node of version 8 with its number, attributes and children.
    fn group(number: u32, attributes: &[u32], children: &[u32]) -> Writer {
        node(number, attributes)
            .words(&[children.len() as u32])
            .words(children)
    }

    fn node(number: u32, attributes: &[u32]) -> Writer {
        Writer::default()
            .words(&[number, 0, attributes.len() as u32])
            .words(attributes)
    }

    fn text(number: u32, text: &str) -> Writer {
        Writer::default().words(&[number, 0]).text(text)
    }

    /// A file of version 8 with a scene and one shape with a strip.
    fn file(scene: Writer) -> Vec<u8> {
        let scene = Writer::default()
            .words(&[1, scene.0.len() as u32 + 1])
            .add([1])
            .add(scene.0);
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [2.0, 1.0, 0.0],
        ];
        let strip = Writer::default()
            .add([0; 14])
            .add([0; 3])
            .add([0; 4])
            // Where the strips start and end.
            .add([0])
            .words(&[2, 0, 4])
            .words(&[48, -48i32 as u32])
            .floats(corners.as_flattened());
        let strip = Writer::default().element(family(0x10dd_10ab), 4, strip);
        let mut output = Writer::default()
            .add(format!("{:<75}\n\r\n ", "Version 8.1 JT").as_bytes())
            .add([b' '; 1])
            .add([0])
            .words(&[0, 0])
            .id(SCENE);
        output.0.truncate(VERSION_LEN + 25);
        let mut contents = Writer::default().words(&[2]);
        for (id, data) in [(SCENE, scene), (STRIP, strip)] {
            let start = output.0.len() as u32;
            let len = data.0.len() as u32 + 24;
            contents = contents.id(id).words(&[start, len, 0]);
            output = output.id(id).words(&[1, len]).add(data.0);
        }
        let start = (output.0.len() as u32).to_le_bytes();
        output.0[VERSION_LEN + 5..VERSION_LEN + 9].copy_from_slice(&start);
        output.add(contents.0).0
    }

    /// Two places of a part with two levels of detail, one of them mirrored,
    /// and a hidden one.
    fn assembly(unit: &str) -> Vec<u8> {
        // The diagonal, and the last row.
        let mirrored = Writer::default()
            .words(&[21])
            .add([0])
            .words(&[0])
            .add(0x8008u16.to_le_bytes())
            .floats(&[-1.0, 10.0]);
        let mut hidden = group(5, &[], &[6]);
        hidden.0[4] = 1;
        let scene = Writer::default()
            .element(family(GROUP), 1, group(1, &[], &[2, 3, 5]))
            .element(family(GROUP), 1, group(2, &[], &[4]))
            .element(family(GROUP), 1, group(3, &[21], &[4]))
            .element(family(DETAILS), 1, group(4, &[], &[6, 7]))
            .element(family(GROUP), 1, hidden)
            .element(family(SHAPE), 2, node(6, &[]))
            .element(family(SHAPE), 2, node(7, &[]))
            .element(family(TRANSFORM), 3, mirrored)
            .end()
            .element(family(TEXT), 5, text(31, "JT_LLPROP_SHAPEIMPL"))
            .element(family(TEXT), 5, text(32, "JT_PROP_MEASUREMENT_UNITS::"))
            .element(family(TEXT), 5, text(33, unit))
            .element(
                LATE,
                8,
                Writer::default().words(&[34, 0]).id(STRIP).words(&[7]),
            )
            .end()
            .add([1, 0])
            .words(&[3, 1, 32, 33, 0, 6, 31, 34, 0, 7, 31, 34, 0]);
        file(scene)
    }

    fn bounds(mesh: &RawMesh) -> [[f32; 3]; 2] {
        let points = || mesh.vertices.iter().copied();
        [
            points().reduce(glam::Vec3::min).unwrap().to_array(),
            points().reduce(glam::Vec3::max).unwrap().to_array(),
        ]
    }

    #[test]
    fn loads_example() {
        let bytes = std::fs::read("tests/fixtures/example.jt").unwrap();
        let (mesh, shapes, warning) = parse(&bytes, None).unwrap();
        assert_eq!((shapes, warning), (36, None));
        assert_eq!(mesh.triangles.len(), 269_304);
        let [min, max] = bounds(&mesh).map(glam::Vec3::from);
        let size = glam::Vec3::new(152.4, 101.6, 107.65);
        assert!((max - min).distance(size) < 1.0e-2, "{}", max - min);
    }

    #[test]
    fn places_old_shapes() {
        let (mesh, shapes, warning) = parse(&assembly("Inches"), None).unwrap();
        assert_eq!((shapes, warning), (2, None));
        assert_eq!(mesh.triangles.len(), 4);
        let [min, max] = bounds(&mesh);
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert!((max[0] - 254.0).abs() < 1.0e-3 && (max[1] - 25.4).abs() < 1.0e-4);
        // All triangles still face up.
        for triangle in &mesh.triangles {
            let [a, b, c] = triangle.map(|index| mesh.vertices[index as usize]);
            assert!((b - a).cross(c - a).z > 0.0);
        }
    }

    #[test]
    fn finds_other_files() {
        let folder = std::env::temp_dir().join(format!("cad-viewer-jt-{}", std::process::id()));
        std::fs::create_dir_all(folder.join("parts")).unwrap();
        std::fs::write(folder.join("parts/Part.jt"), assembly("Centimeters")).unwrap();
        let linked = |names: [&str; 2]| {
            let part = |number, name| group(number, &[], &[]).words(&[0]).text(name);
            let scene = Writer::default()
                .element(family(GROUP), 1, group(1, &[], &[2, 3]))
                .element(family(ROOT), 1, part(2, names[0]))
                .element(family(ROOT), 1, part(3, names[1]))
                .end()
                .end()
                .add([1, 0])
                .words(&[0]);
            file(scene)
        };
        let some = parse(&linked(["parts/part.jt", "gone.jt"]), Some(&folder));
        let none = parse(&linked(["gone.jt", "lost.jt"]), Some(&folder));
        // A file that leads to itself has an end.
        std::fs::write(folder.join("loop.jt"), linked(["loop.jt", "loop.jt"])).unwrap();
        let endless = parse(&linked(["loop.jt", "loop.jt"]), Some(&folder));
        std::fs::remove_dir_all(&folder).unwrap();

        let (mesh, shapes, warning) = some.unwrap();
        assert_eq!(shapes, 2);
        assert!((bounds(&mesh)[1][0] - 100.0).abs() < 1.0e-3);
        assert_eq!(warning.unwrap(), "Some parts are missing: gone.jt.");
        assert!(none.unwrap_err().contains("gone.jt, lost.jt"));
        assert!(endless.is_err());
    }

    #[test]
    fn rejects_invalid_files() {
        let bytes = std::fs::read("tests/fixtures/example.jt").unwrap();
        for len in [0, 50, 100, 120, 1000] {
            assert!(parse(&bytes[..len], None).is_err(), "{len}");
        }
        // One of the shapes in the middle is damaged.
        let mut damaged = bytes.clone();
        damaged[200_000..210_000].fill(0xff);
        let (_, shapes, warning) = parse(&damaged, None).unwrap();
        assert!(shapes < 36 && warning.unwrap().contains("can't be read"));
        let text = [b"Version 7.0 ".as_slice(), &[b' '; 200]].concat();
        assert!(parse(&text, None).unwrap_err().contains("7.0"));
        assert!(parse(&[b'x'; 200], None).is_err());
    }
}
