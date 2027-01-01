//! SOLIDWORKS part (`.sldprt`) loader.
//!
//! Parts are containers of named streams: a chain of compressed blocks in
//! current files, an OLE2 compound document in older ones. The stream
//! `Contents/Config-<n>-Partition` holds the finished bodies of a configuration
//! as zlib-compressed Parasolid data. Bodies from other programs can be in
//! `Config-<n>-FeatureBodies/LocalBodies` instead.

use super::brep::{weld, Triangle};
use super::ole::{CompoundFile, OLE_MAGIC};
use super::parasolid;
use super::sldasm::{self, display};
use crate::mesh::RawMesh;
use flate2::read::{DeflateDecoder, ZlibDecoder};
use std::io::Read;

const BLOCK_MAGIC: &[u8] = b"\x14\x00\x06\x00\x08\x00";
const BLOCK_HEADER_LEN: usize = 26;
const MAX_NAME_LEN: usize = 1024;
const NO_BODY: &str = "The file does not contain a SOLIDWORKS part body.";
const MAX_STREAM_BYTES: u64 = 1 << 30;
const PIECE_BYTES: usize = 1 << 20;
/// Parasolid models are stored in metres.
const MILLIMETRES: f64 = 1000.0;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    let stored = display_mesh(bytes);
    // Every configuration has its own bodies. The one that was shown when the
    // part was saved has the size of the display mesh.
    let shown = |mesh: &RawMesh| stored.as_ref().is_none_or(|s| display::same_size(mesh, s));
    let bodies = find_bodies(bytes, None, shown).map(|(mesh, _)| mesh);
    match bodies {
        Err(error) if stored.is_none() => Err(error),
        bodies => display::choose(bodies.ok(), stored).ok_or_else(|| NO_BODY.to_owned()),
    }
}

/// The mesh that SOLIDWORKS showed when the part was saved, in millimetres.
pub(super) fn display_mesh(bytes: &[u8]) -> Option<RawMesh> {
    let lists = |name: &str| sldasm::stream_name(name) == display::LISTS;
    let (name, contents) = streams(bytes, lists).ok()?.pop()?;
    let (_, contents) = sldasm::unpack(&name, contents)?;
    let mesh = display::mesh(&contents).ok()?;
    (!mesh.is_empty()).then_some(mesh)
}

/// Reads the bodies of a configuration, or of the first one with bodies if it
/// has none. Returns the number of the configuration too.
pub(super) fn bodies(bytes: &[u8], wanted: Option<u32>) -> Result<(RawMesh, u32), String> {
    find_bodies(bytes, wanted, |_| true)
}

/// Prefers the bodies that are accepted to the other ones.
fn find_bodies(
    bytes: &[u8],
    wanted: Option<u32>,
    accept: impl Fn(&RawMesh) -> bool,
) -> Result<(RawMesh, u32), String> {
    if bytes.is_empty() {
        return Err("The SLDPRT file is empty.".to_owned());
    }
    let mut bodies: Vec<(u32, bool, Vec<u8>)> = streams(bytes, |name| body_stream(name).is_some())?
        .into_iter()
        .filter_map(|(name, contents)| {
            let (number, local) = body_stream(&name)?;
            Some((number, local, contents))
        })
        .collect();
    if bodies.is_empty() {
        return Err(NO_BODY.to_owned());
    }
    bodies.sort_by_key(|(number, local, _)| (Some(*number) != wanted, *number, *local));
    let mut problem = String::new();
    let mut first = None;
    for (number, local, stream) in &bodies {
        match stream_triangles(stream, *local) {
            Ok(triangles) => {
                let mesh = weld(&triangles, MILLIMETRES)?;
                if accept(&mesh) {
                    return Ok((mesh, *number));
                }
                first.get_or_insert((mesh, *number));
            }
            Err(error) if problem.is_empty() => problem = error,
            Err(_) => {}
        }
    }
    first.ok_or_else(|| format!("The SOLIDWORKS part could not be displayed: {problem}"))
}

/// The configuration number of a stream with bodies, and whether it has the
/// bodies of imported parts, which are missing in the other stream.
fn body_stream(name: &str) -> Option<(u32, bool)> {
    if let Some(number) = configuration(name) {
        return Some((number, false));
    }
    let number = name
        .strip_prefix("Config-")?
        .strip_suffix("-FeatureBodies/LocalBodies")?;
    Some((number.parse().ok()?, true))
}

/// The configuration number of a body stream.
fn configuration(name: &str) -> Option<u32> {
    let name = name.rsplit('/').next()?;
    name.strip_prefix("Config-")?
        .strip_suffix("-Partition")?
        .parse()
        .ok()
}

/// Reads the streams with a wanted name. Names have no folder in older files.
pub(super) fn streams(
    bytes: &[u8],
    wanted: impl Fn(&str) -> bool,
) -> Result<Vec<(String, Vec<u8>)>, String> {
    if bytes.starts_with(OLE_MAGIC) {
        let file = CompoundFile::parse(bytes)?;
        return file
            .streams
            .iter()
            .filter(|stream| wanted(&stream.name))
            .map(|stream| Ok((stream.name.clone(), file.read_stream(stream)?)))
            .collect();
    }
    let mut result = Vec::new();
    let mut pos = 0;
    while let Some(offset) = find(&bytes[pos..], BLOCK_MAGIC) {
        let start = pos + offset;
        pos = start + BLOCK_MAGIC.len();
        let Some((name, contents)) = read_block(&bytes[start..]) else {
            continue;
        };
        if wanted(&name) {
            let mut output = Vec::new();
            let complete = DeflateDecoder::new(contents)
                .take(MAX_STREAM_BYTES)
                .read_to_end(&mut output);
            if complete.is_ok() {
                result.push((name, output));
            }
        }
    }
    Ok(result)
}

/// The name and the compressed contents of a block.
fn read_block(block: &[u8]) -> Option<(String, &[u8])> {
    let size = |offset: usize| -> Option<usize> {
        let bytes = block.get(offset..offset + 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?) as usize)
    };
    // Magic, 4 bytes, checksum, both sizes, and the length of the name.
    let (compressed, name_len) = (size(14)?, size(22)?);
    if name_len == 0 || name_len > MAX_NAME_LEN {
        return None;
    }
    let rest = &block[BLOCK_HEADER_LEN..];
    // The name is obfuscated by swapping the halves of every byte.
    let name: String = rest
        .get(..name_len)?
        .iter()
        .map(|byte| byte.rotate_left(4))
        .map(|byte| byte.is_ascii().then_some(char::from(byte)))
        .collect::<Option<_>>()?;
    let end = name_len.checked_add(compressed)?;
    Some((name, rest.get(name_len..end)?))
}

/// Finds the Parasolid data in a stream. In a partition it is followed by the
/// changes for the feature history, which are not needed. Imported bodies are
/// stored one after the other.
fn stream_triangles(stream: &[u8], local: bool) -> Result<Vec<Triangle>, String> {
    if let Some(start) = find(stream, b"PS\0\0") {
        return parasolid::tessellate_stream(&stream[start..]);
    }
    let mut problem = None;
    let mut triangles = Vec::new();
    let mut start = 0;
    while start < stream.len() {
        let Some((mut data, mut end)) = inflate(stream, start) else {
            start += 1;
            continue;
        };
        if !data.starts_with(b"PS\0\0") {
            start = end;
            continue;
        }
        // Large bodies are split; every piece but the last one is full.
        let mut piece = data.len();
        while piece == PIECE_BYTES && (data.len() as u64) < MAX_STREAM_BYTES {
            let next = (end..stream.len().min(end + 64)).find_map(|start| inflate(stream, start));
            let Some((more, next_end)) = next else {
                break;
            };
            piece = more.len();
            data.extend(more);
            end = next_end;
        }
        match parasolid::tessellate_stream(&data) {
            Ok(body) => triangles.extend(body),
            Err(error) => problem = problem.or(Some(error)),
        }
        if !local && !triangles.is_empty() {
            break;
        }
        start = end;
    }
    if triangles.is_empty() {
        return Err(problem.unwrap_or_else(|| "No Parasolid data was found.".to_owned()));
    }
    Ok(triangles)
}

/// Decompresses zlib data at a position and returns it with its end.
pub(super) fn inflate(stream: &[u8], start: usize) -> Option<(Vec<u8>, usize)> {
    // Any zlib header with the usual window size.
    let [0x78, 0x01 | 0x5E | 0x9C | 0xDA] = stream.get(start..start + 2)? else {
        return None;
    };
    let mut decoder = ZlibDecoder::new(&stream[start..]).take(MAX_STREAM_BYTES);
    let mut data = Vec::new();
    decoder.read_to_end(&mut data).ok()?;
    let end = start + decoder.get_ref().total_in() as usize;
    Some((data, end))
}

fn find(data: &[u8], pattern: &[u8]) -> Option<usize> {
    data.windows(pattern.len())
        .position(|window| window == pattern)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_example_sldprt_file() {
        let bytes = std::fs::read("tests/fixtures/example.sldprt").unwrap();
        let mesh = parse(&bytes).unwrap();
        assert!(!mesh.triangles.is_empty());
    }

    #[test]
    fn recognises_body_streams() {
        assert_eq!(configuration("Contents/Config-0-Partition"), Some(0));
        assert_eq!(configuration("Config-12-Partition"), Some(12));
        assert_eq!(configuration("Contents/Config-0-GhostPartition"), None);
        assert_eq!(configuration("Contents/Config-0-Properties"), None);
        let imported = "Config-3-FeatureBodies/LocalBodies";
        assert_eq!(body_stream(imported), Some((3, true)));
    }

    #[test]
    fn rejects_invalid_sldprt_data() {
        assert!(parse(b"").is_err());
        assert!(parse(b"not a part").is_err());
        assert!(parse(OLE_MAGIC).is_err());
        let bytes = std::fs::read("tests/fixtures/example.sldprt").unwrap();
        assert!(parse(&bytes[..64]).is_err());
    }
}
