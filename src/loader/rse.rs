//! The segments of Autodesk Inventor files.
//!
//! The `RSeStorage` of an Inventor file holds a pair of streams per segment:
//! `M…` with the name of the segment and the sizes and types of its records,
//! and `B…` with the records. Both are compressed, with zlib or, in newer
//! files, with Zstandard.

use super::ole::CompoundFile;
use flate2::read::ZlibDecoder;
use std::io::Read;

const CONTENTS_HEADER_LEN: usize = 18;
const MAX_SEGMENT_BYTES: u64 = 1 << 30;
const ZSTANDARD_MAGIC: &[u8] = b"\x28\xb5\x2f\xfd";
/// Where the first table starts in the metadata.
const TABLES_OFFSET: usize = 14;
const SIZE_LEN: usize = 4;
const TYPE_LEN: usize = 28;
/// The usual entry lengths of the tables, which are tried first.
const ENTRY_LENGTHS: [usize; 4] = [SIZE_LEN, 10, TYPE_LEN, 0];
const MAX_ENTRY_LEN: usize = 600;
const RECORD_HEADER_LEN: usize = 4;

pub type Id = [u8; 16];

/// Parses an id that is written in the order of its bytes.
pub const fn id(text: &str) -> Id {
    const fn digit(value: u8) -> u8 {
        match value {
            b'0'..=b'9' => value - b'0',
            b'a'..=b'f' => value - b'a' + 10,
            _ => panic!("not a hexadecimal digit"),
        }
    }
    let text = text.as_bytes();
    let mut output = [0; 16];
    let mut index = 0;
    while index < 16 {
        output[index] = digit(text[index * 2]) * 16 + digit(text[index * 2 + 1]);
        index += 1;
    }
    output
}

/// The metadata and the contents of a segment.
pub struct Segment {
    metadata: Vec<u8>,
    contents: Vec<u8>,
}

pub struct Record<'a> {
    pub kind: Id,
    pub data: &'a [u8],
}

fn decompress(data: &[u8]) -> Result<Vec<u8>, String> {
    let mut output = Vec::new();
    let result = if data.starts_with(ZSTANDARD_MAGIC) {
        zstd::stream::read::Decoder::with_buffer(data)
            .and_then(|decoder| decoder.take(MAX_SEGMENT_BYTES).read_to_end(&mut output))
    } else {
        ZlibDecoder::new(data)
            .take(MAX_SEGMENT_BYTES)
            .read_to_end(&mut output)
    };
    result.map_err(|error| format!("Failed to decompress an Inventor segment: {error}"))?;
    Ok(output)
}

fn utf16(text: &str) -> Vec<u8> {
    text.encode_utf16().flat_map(u16::to_le_bytes).collect()
}

fn find(data: &[u8], pattern: &[u8]) -> Option<usize> {
    data.windows(pattern.len()).position(|part| part == pattern)
}

/// The metadata and the contents of a segment.
type Parts = (Vec<u8>, Vec<u8>);

/// Reads the metadata, still compressed, and the contents of a segment.
fn read(file: &CompoundFile<'_>, name: &str) -> Result<Option<Parts>, String> {
    let name = utf16(name);
    for metadata in file.streams.iter().filter(|s| s.name.starts_with('M')) {
        let Some(contents) = file.streams.iter().find(|stream| {
            stream.name.starts_with('B') && stream.name.get(1..) == metadata.name.get(1..)
        }) else {
            continue;
        };
        let bytes = file.read_stream(metadata)?;
        if let Some(start) = find(&bytes, &name) {
            let contents = file.read_stream(contents)?;
            let contents = contents
                .get(CONTENTS_HEADER_LEN..)
                .ok_or("An Inventor segment is truncated.")?;
            let rest = bytes[start + name.len()..].to_vec();
            return Ok(Some((rest, decompress(contents)?)));
        }
    }
    Ok(None)
}

/// The contents of the segment with a name.
pub fn contents(file: &CompoundFile<'_>, name: &str) -> Result<Option<Vec<u8>>, String> {
    Ok(read(file, name)?.map(|(_, contents)| contents))
}

impl Segment {
    pub fn open(file: &CompoundFile<'_>, name: &str) -> Result<Option<Self>, String> {
        let Some((rest, contents)) = read(file, name)? else {
            return Ok(None);
        };
        // A byte with the kind of the compression is in front of the tables.
        let metadata = (1..rest.len())
            .filter(|&start| match rest[start - 1] {
                1 => rest[start] == 0x78,
                2 => rest[start..].starts_with(ZSTANDARD_MAGIC),
                _ => false,
            })
            .find_map(|start| decompress(&rest[start..]).ok())
            .ok_or("The list of Inventor records can't be read.")?;
        Ok(Some(Self { metadata, contents }))
    }

    /// Splits the contents to records, which refer to each other by their
    /// position in the list, starting with one.
    pub fn records(&self) -> Result<Vec<Record<'_>>, String> {
        let error = || "The list of Inventor records is damaged.".to_owned();
        let (sizes, mut next) = self.table(TABLES_OFFSET).ok_or_else(error)?;
        let sizes: Vec<usize> = sizes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|size| (u32::from_le_bytes(*size) & 0x7fff_ffff) as usize)
            .collect();
        let mut kinds: &[u8] = &[];
        while kinds.is_empty() {
            let (entries, end) = self.table(next).ok_or_else(error)?;
            let count = read_u32(&self.metadata, next).unwrap_or(0) as usize;
            if count > 0 && entries.len() == count * TYPE_LEN {
                kinds = entries;
            }
            next = end;
        }
        // Newer files have an additional byte after every record.
        [1, 0]
            .into_iter()
            .find_map(|gap| self.split(&sizes, kinds, gap))
            .ok_or_else(error)
    }

    /// Returns the entries of a table and the end of it. A table has the number
    /// of its entries in front and its length at the end.
    fn table(&self, start: usize) -> Option<(&[u8], usize)> {
        let count = read_u32(&self.metadata, start)? as usize;
        ENTRY_LENGTHS
            .into_iter()
            .chain(1..MAX_ENTRY_LEN)
            .find_map(|length| {
                let length = count.checked_mul(length)?.checked_add(4)?;
                let end = start.checked_add(length)?;
                let found = read_u32(&self.metadata, end)? as usize == length;
                found.then(|| (&self.metadata[start + 4..end], end + 4))
            })
    }

    fn split(&self, sizes: &[usize], kinds: &[u8], gap: usize) -> Option<Vec<Record<'_>>> {
        let kinds = kinds.as_chunks::<TYPE_LEN>().0;
        let mut records = Vec::with_capacity(sizes.len());
        let mut start = 0;
        for &size in sizes {
            let end = start + RECORD_HEADER_LEN + size;
            if read_u32(&self.contents, end)? as usize != size {
                return None;
            }
            let kind = kinds
                .get(usize::from(self.contents[start]))
                .and_then(|kind| kind.first_chunk())
                .copied()
                .unwrap_or_default();
            records.push(Record {
                kind,
                data: &self.contents[start + RECORD_HEADER_LEN..end],
            });
            start = end + 4 + gap;
        }
        Some(records)
    }
}

pub fn read_u32(data: &[u8], offset: usize) -> Option<u32> {
    let bytes = data.get(offset..)?.first_chunk()?;
    Some(u32::from_le_bytes(*bytes))
}

/// Reads a text with its length in front, and returns it with its end.
pub fn read_text(data: &[u8], offset: usize, max_len: usize) -> Option<(String, usize)> {
    let length = read_u32(data, offset)? as usize;
    if length > max_len {
        return None;
    }
    let start = offset + 4;
    let end = start + length * 2;
    let units = data.get(start..end)?.as_chunks::<2>().0;
    let text = char::decode_utf16(units.iter().map(|unit| u16::from_le_bytes(*unit)))
        .map(|unit| unit.unwrap_or(char::REPLACEMENT_CHARACTER))
        .collect();
    Some((text, end))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn table(entries: &[&[u8]]) -> Vec<u8> {
        let data = entries.concat();
        let mut output = (entries.len() as u32).to_le_bytes().to_vec();
        output.extend(&data);
        output.extend((data.len() as u32 + 4).to_le_bytes());
        output
    }

    fn segment(gap: usize) -> Segment {
        let kind = [id("553a6b21d31123656000f587346bfbb0").to_vec(), vec![0; 12]].concat();
        let mut metadata = vec![0; TABLES_OFFSET];
        metadata.extend(table(&[
            &0x8000_0002_u32.to_le_bytes(),
            &3_u32.to_le_bytes(),
        ]));
        metadata.extend(table(&[&[7; 10]]));
        metadata.extend(table(&[&kind]));
        let mut contents = Vec::new();
        for data in [&b"ab"[..], b"cde"] {
            contents.extend([0; RECORD_HEADER_LEN]);
            contents.extend(data);
            contents.extend((data.len() as u32).to_le_bytes());
            contents.extend(vec![0; gap]);
        }
        Segment { metadata, contents }
    }

    #[test]
    fn splits_records_of_old_and_new_files() {
        for gap in [0, 1] {
            let segment = segment(gap);
            let records = segment.records().unwrap();
            let data: Vec<&[u8]> = records.iter().map(|record| record.data).collect();
            assert_eq!(data, [&b"ab"[..], b"cde"]);
            assert_eq!(records[1].kind[..3], [0x55, 0x3a, 0x6b]);
        }
    }

    #[test]
    fn rejects_damaged_records() {
        let mut short = segment(1);
        short.contents.truncate(9);
        assert!(short.records().is_err());
        let mut empty = segment(1);
        empty.metadata.truncate(TABLES_OFFSET + 2);
        assert!(empty.records().is_err());
    }

    #[test]
    fn decompresses_both_kinds() {
        let mut encoder =
            flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
        encoder.write_all(b"records").unwrap();
        let zstandard = zstd::stream::encode_all(&b"records"[..], 0).unwrap();
        for data in [encoder.finish().unwrap(), zstandard] {
            assert_eq!(decompress(&data).unwrap(), b"records");
        }
        assert!(decompress(b"neither").is_err());
    }
}
