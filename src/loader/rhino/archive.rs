//! The chunks and basic values that a `.3dm` file consists of.

use flate2::read::ZlibDecoder;
use glam::DVec3;
use std::io::Read;

pub type Id = [u8; 16];

pub const ANONYMOUS: u32 = 0x4000_8000;
pub const CLASS: u32 = 0x0002_7FFA;
const CLASS_ID: u32 = 0x0002_FFFB;
const CLASS_DATA: u32 = 0x0002_FFFC;
/// Chunks of this type have a value instead of contents.
const SHORT: u32 = 0x8000_0000;
const MAX_DEPTH: usize = 64;

/// The bytes of an id in the order that files have them.
pub const fn id(a: u32, b: u16, c: u16, d: u64) -> Id {
    let (a, b, c, d) = (
        a.to_le_bytes(),
        b.to_le_bytes(),
        c.to_le_bytes(),
        d.to_be_bytes(),
    );
    [
        a[0], a[1], a[2], a[3], b[0], b[1], c[0], c[1], d[0], d[1], d[2], d[3], d[4], d[5], d[6],
        d[7],
    ]
}

#[derive(Clone)]
pub struct Reader<'a> {
    data: &'a [u8],
    /// Version of the file format: 2 to 5, and multiples of ten since Rhino 5.
    pub version: u32,
    /// Date or build number of the library that wrote the file.
    pub library: u32,
    depth: usize,
}

pub struct Chunk<'a> {
    pub code: u32,
    pub value: u64,
    pub contents: Reader<'a>,
}

/// A stored object of one of the openNURBS classes.
pub struct Object<'a> {
    pub class: Id,
    pub data: Reader<'a>,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8], version: u32) -> Self {
        Self {
            data,
            version,
            library: 0,
            depth: 0,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    pub fn bytes(&mut self, count: usize) -> Result<&'a [u8], String> {
        if count > self.data.len() {
            return Err("The 3DM file ends unexpectedly.".to_owned());
        }
        let (bytes, rest) = self.data.split_at(count);
        self.data = rest;
        Ok(bytes)
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut array = [0; N];
        array.copy_from_slice(self.bytes(N)?);
        Ok(array)
    }

    pub fn skip(&mut self, count: usize) -> Result<(), String> {
        self.bytes(count).map(|_| ())
    }

    pub fn u8(&mut self) -> Result<u8, String> {
        Ok(self.array::<1>()?[0])
    }

    pub fn bool(&mut self) -> Result<bool, String> {
        Ok(self.u8()? != 0)
    }

    pub fn u16(&mut self) -> Result<u16, String> {
        self.array().map(u16::from_le_bytes)
    }

    pub fn u32(&mut self) -> Result<u32, String> {
        self.array().map(u32::from_le_bytes)
    }

    pub fn i32(&mut self) -> Result<i32, String> {
        self.array().map(i32::from_le_bytes)
    }

    pub fn f64(&mut self) -> Result<f64, String> {
        self.array().map(f64::from_le_bytes)
    }

    pub fn id(&mut self) -> Result<Id, String> {
        self.array()
    }

    pub fn vector(&mut self) -> Result<DVec3, String> {
        Ok(DVec3::new(self.f64()?, self.f64()?, self.f64()?))
    }

    pub fn interval(&mut self) -> Result<[f64; 2], String> {
        Ok([self.f64()?, self.f64()?])
    }

    /// An index that is negative if there is none.
    pub fn index(&mut self) -> Result<Option<usize>, String> {
        Ok(usize::try_from(self.i32()?).ok())
    }

    /// The length of a list whose items have at least `size` bytes.
    pub fn count(&mut self, size: usize) -> Result<usize, String> {
        let count = self.u32()? as usize;
        if count.saturating_mul(size) > self.data.len() {
            return Err("The 3DM file contains a list with a wrong length.".to_owned());
        }
        Ok(count)
    }

    /// Reads a list with its length.
    pub fn list<T>(
        &mut self,
        size: usize,
        read: impl Fn(&mut Self) -> Result<T, String>,
    ) -> Result<Vec<T>, String> {
        let count = self.count(size)?;
        (0..count).map(|_| read(self)).collect()
    }

    pub fn skip_string(&mut self) -> Result<(), String> {
        let count = self.count(2)?;
        self.skip(count * 2)
    }

    /// Major and minor version of the data that follows.
    pub fn short_version(&mut self) -> Result<(u8, u8), String> {
        let version = self.u8()?;
        Ok((version >> 4, version & 15))
    }

    pub fn next_code(&self) -> Option<u32> {
        let bytes = self.data.get(..4)?;
        Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
    }

    pub fn chunk(&mut self) -> Result<Chunk<'a>, String> {
        let code = self.u32()?;
        let value = if self.version >= 50 {
            self.array().map(u64::from_le_bytes)?
        } else {
            u64::from(self.u32()?)
        };
        let data = if code & SHORT != 0 {
            &[]
        } else {
            let length = usize::try_from(value).unwrap_or(usize::MAX);
            self.bytes(length)?
        };
        if self.depth >= MAX_DEPTH {
            return Err("The 3DM file is nested too deeply.".to_owned());
        }
        let contents = Self {
            data,
            depth: self.depth + 1,
            ..*self
        };
        Ok(Chunk {
            code,
            value,
            contents,
        })
    }

    pub fn anonymous(&mut self) -> Result<Reader<'a>, String> {
        self.expect(ANONYMOUS)
    }

    /// The contents of a chunk that has to be of one type.
    pub fn expect(&mut self, code: u32) -> Result<Reader<'a>, String> {
        let chunk = self.chunk()?;
        if chunk.code != code {
            return Err("The 3DM file contains an unexpected kind of data.".to_owned());
        }
        Ok(chunk.contents)
    }

    /// A chunk that starts with a major and minor version.
    pub fn versioned(&mut self) -> Result<(Reader<'a>, u32), String> {
        let mut contents = self.anonymous()?;
        let (major, minor) = (contents.u32()?, contents.u32()?);
        if major != 1 {
            return Err("The 3DM file contains data of an unknown version.".to_owned());
        }
        Ok((contents, minor))
    }

    /// `None` if the file has an empty object.
    pub fn object(&mut self) -> Result<Option<Object<'a>>, String> {
        let chunk = self.chunk()?;
        if chunk.code != CLASS {
            return Err("The 3DM file does not contain an expected object.".to_owned());
        }
        Object::parse(chunk.contents)
    }

    /// Reads `size` bytes that are normally compressed.
    pub fn buffer(&mut self, size: usize) -> Result<Vec<u8>, String> {
        let stored = self.u32()? as usize;
        if stored == 0 {
            return Ok(Vec::new());
        }
        if stored != size {
            return Err("The 3DM file contains a mesh with a wrong size.".to_owned());
        }
        let _checksum = self.u32()?;
        if self.u8()? == 0 {
            return self.bytes(size).map(<[u8]>::to_vec);
        }
        let packed = self.anonymous()?;
        let mut output = Vec::new();
        ZlibDecoder::new(packed.data)
            .take(size as u64)
            .read_to_end(&mut output)
            .map_err(|error| format!("The 3DM file contains invalid compressed data: {error}"))?;
        if output.len() != size {
            return Err("The 3DM file contains incomplete compressed data.".to_owned());
        }
        Ok(output)
    }
}

impl<'a> Object<'a> {
    pub fn parse(mut reader: Reader<'a>) -> Result<Option<Self>, String> {
        let mut class = reader.chunk()?;
        if class.code != CLASS_ID {
            return Err("The 3DM file contains an object without a class.".to_owned());
        }
        let class = class.contents.id()?;
        if class == [0; 16] {
            return Ok(None);
        }
        let data = reader.chunk()?;
        if data.code != CLASS_DATA {
            return Err("The 3DM file contains an object without data.".to_owned());
        }
        Ok(Some(Self {
            class,
            data: data.contents,
        }))
    }
}
