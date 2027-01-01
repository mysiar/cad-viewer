//! Reads the basic values of a JT file.

use super::TRUNCATED;

/// The first three parts of an id, and the last one.
pub type Id = (u32, u16, u16, [u8; 8]);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Version {
    V8,
    V9,
    V10,
}

#[derive(Clone)]
pub struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
    big_endian: bool,
    pub version: Version,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8], big_endian: bool, version: Version) -> Self {
        Self {
            data,
            pos: 0,
            big_endian,
            version,
        }
    }

    /// Reads other data of the same file.
    pub fn with<'b>(&self, data: &'b [u8]) -> Reader<'b> {
        Reader::new(data, self.big_endian, self.version)
    }

    pub fn take(&mut self, len: usize) -> Result<&'a [u8], String> {
        let end = self.pos.checked_add(len).ok_or(TRUNCATED)?;
        let taken = self.data.get(self.pos..end).ok_or(TRUNCATED)?;
        self.pos = end;
        Ok(taken)
    }

    pub fn rest(&self) -> &'a [u8] {
        &self.data[self.pos..]
    }

    fn array<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut bytes: [u8; N] = self.take(N)?.try_into().map_err(|_| TRUNCATED)?;
        if self.big_endian {
            bytes.reverse();
        }
        Ok(bytes)
    }

    pub fn u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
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

    pub fn u64(&mut self) -> Result<u64, String> {
        self.array().map(u64::from_le_bytes)
    }

    pub fn f32(&mut self) -> Result<f32, String> {
        self.array().map(f32::from_le_bytes)
    }

    pub fn f64(&mut self) -> Result<f64, String> {
        self.array().map(f64::from_le_bytes)
    }

    pub fn id(&mut self) -> Result<Id, String> {
        let parts = (self.u32()?, self.u16()?, self.u16()?);
        let last = self.take(8)?.try_into().map_err(|_| TRUNCATED)?;
        Ok((parts.0, parts.1, parts.2, last))
    }

    /// Reads a number that says how many items of a size follow.
    pub fn count(&mut self, item_size: usize) -> Result<usize, String> {
        let count = self.u32()? as usize;
        if count > self.rest().len() / item_size {
            return Err(TRUNCATED.to_owned());
        }
        Ok(count)
    }

    pub fn words(&mut self, count: usize) -> Result<Vec<u32>, String> {
        if count > self.rest().len() / 4 {
            return Err(TRUNCATED.to_owned());
        }
        (0..count).map(|_| self.u32()).collect()
    }

    pub fn text(&mut self) -> Result<String, String> {
        let count = self.count(2)?;
        let units: Vec<u16> = (0..count).map(|_| self.u16()).collect::<Result<_, _>>()?;
        Ok(String::from_utf16_lossy(&units))
    }

    /// Skips the number of a layout, which takes a different size by version.
    pub fn skip_layout(&mut self) -> Result<(), String> {
        let size = match self.version {
            Version::V8 => 0,
            Version::V9 => 2,
            Version::V10 => 1,
        };
        self.take(size).map(drop)
    }
}

/// Reads single bits, starting at the highest ones.
pub struct Bits<'a> {
    data: &'a [u8],
    /// How many bits were read.
    pub pos: usize,
}

impl<'a> Bits<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn unsigned(&mut self, count: u32) -> Result<u32, String> {
        if count > 32 {
            return Err("The JT file has a number with too many bits.".to_owned());
        }
        let mut value = 0u64;
        let first = self.pos / 8;
        let last = (self.pos + count as usize).div_ceil(8);
        for byte in self.data.get(first..last).ok_or(TRUNCATED)? {
            value = value << 8 | u64::from(*byte);
        }
        self.pos += count as usize;
        let behind = last * 8 - self.pos;
        Ok((value >> behind & ((1 << count) - 1)) as u32)
    }

    pub fn signed(&mut self, count: u32) -> Result<i32, String> {
        let value = self.unsigned(count)?;
        Ok(match count {
            0 => 0,
            _ => (value << (32 - count)) as i32 >> (32 - count),
        })
    }
}
