//! SOLIDWORKS part (`.sldprt`) loader.
//!
//! Parts are containers of named streams: a chain of compressed blocks in
//! current files, an OLE2 compound document in older ones. The stream
//! `Contents/Config-<n>-Partition` holds the finished bodies of a configuration
//! as zlib-compressed Parasolid data.

use super::brep::weld;
use super::ole::{CompoundFile, OLE_MAGIC};
use super::parasolid;
use crate::mesh::RawMesh;
use flate2::read::{DeflateDecoder, ZlibDecoder};
use std::io::Read;

const BLOCK_MAGIC: &[u8] = b"\x14\x00\x06\x00\x08\x00";
const BLOCK_HEADER_LEN: usize = 26;
const MAX_NAME_LEN: usize = 1024;
const MAX_STREAM_BYTES: u64 = 1 << 30;
const PIECE_BYTES: usize = 1 << 20;
/// Parasolid models are stored in metres.
const MILLIMETRES: f64 = 1000.0;

pub fn parse(bytes: &[u8]) -> Result<RawMesh, String> {
    if bytes.is_empty() {
        return Err("The SLDPRT file is empty.".to_owned());
    }
    let mut partitions = if bytes.starts_with(OLE_MAGIC) {
        compound_partitions(bytes)?
    } else {
        block_partitions(bytes)
    };
    if partitions.is_empty() {
        return Err("The file does not contain a SOLIDWORKS part body.".to_owned());
    }
    // Every configuration has its own bodies; the first one is shown.
    partitions.sort_by_key(|(configuration, _)| *configuration);
    let mut problem = String::new();
    for (_, partition) in &partitions {
        match partition_triangles(partition) {
            Ok(triangles) => return weld(&triangles, MILLIMETRES),
            Err(error) if problem.is_empty() => problem = error,
            Err(_) => {}
        }
    }
    Err(format!(
        "The SOLIDWORKS part could not be displayed: {problem}"
    ))
}

/// The configuration number of a body stream.
fn configuration(name: &str) -> Option<u32> {
    let name = name.rsplit('/').next()?;
    name.strip_prefix("Config-")?
        .strip_suffix("-Partition")?
        .parse()
        .ok()
}

fn compound_partitions(bytes: &[u8]) -> Result<Vec<(u32, Vec<u8>)>, String> {
    let file = CompoundFile::parse(bytes)?;
    file.streams
        .iter()
        .filter_map(|stream| Some((configuration(&stream.name)?, stream)))
        .map(|(number, stream)| Ok((number, file.read_stream(stream)?)))
        .collect()
}

fn block_partitions(bytes: &[u8]) -> Vec<(u32, Vec<u8>)> {
    let mut result = Vec::new();
    let mut pos = 0;
    while let Some(offset) = find(&bytes[pos..], BLOCK_MAGIC) {
        let start = pos + offset;
        pos = start + BLOCK_MAGIC.len();
        let Some((name, contents)) = read_block(&bytes[start..]) else {
            continue;
        };
        if let Some(number) = configuration(&name) {
            let mut output = Vec::new();
            let complete = DeflateDecoder::new(contents)
                .take(MAX_STREAM_BYTES)
                .read_to_end(&mut output);
            if complete.is_ok() {
                result.push((number, output));
            }
        }
    }
    result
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

/// Finds the Parasolid data in a partition stream. It is followed by the
/// changes for the feature history, which are not needed.
fn partition_triangles(stream: &[u8]) -> Result<Vec<super::brep::Triangle>, String> {
    if let Some(start) = find(stream, b"PS\0\0") {
        return parasolid::tessellate_stream(&stream[start..]);
    }
    let mut problem = "No Parasolid data was found.".to_owned();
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
            Ok(triangles) => return Ok(triangles),
            Err(error) => problem = error,
        }
        start = end;
    }
    Err(problem)
}

/// Decompresses zlib data at a position and returns it with its end.
fn inflate(stream: &[u8], start: usize) -> Option<(Vec<u8>, usize)> {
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
