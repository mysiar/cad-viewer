//! OLE2 compound document reader, the container of Inventor, Solid
//! Edge, and older SOLIDWORKS parts.

pub const OLE_MAGIC: &[u8] = b"\xd0\xcf\x11\xe0\xa1\xb1\x1a\xe1";
const MAX_REGULAR_SECTOR: u32 = 0xFFFF_FFFA;
const HEADER_FAT_ENTRIES: usize = 109;

pub struct Stream {
    pub name: String,
    start: u32,
    size: usize,
}

pub struct CompoundFile<'a> {
    data: &'a [u8],
    sector_size: usize,
    mini_sector_size: usize,
    mini_cutoff: usize,
    fat: Vec<u32>,
    mini_fat: Vec<u32>,
    mini_stream: Vec<u8>,
    pub streams: Vec<Stream>,
}

fn read_u16(data: &[u8], offset: usize) -> Result<u16, String> {
    data.get(offset..offset + 2)
        .and_then(|bytes| bytes.try_into().ok())
        .map(u16::from_le_bytes)
        .ok_or_else(|| "The compound document is truncated.".to_owned())
}

fn read_u32(data: &[u8], offset: usize) -> Result<u32, String> {
    data.get(offset..offset + 4)
        .and_then(|bytes| bytes.try_into().ok())
        .map(u32::from_le_bytes)
        .ok_or_else(|| "The compound document is truncated.".to_owned())
}

fn read_u32_table(data: &[u8]) -> Vec<u32> {
    data.as_chunks::<4>()
        .0
        .iter()
        .map(|bytes| u32::from_le_bytes(*bytes))
        .collect()
}

impl<'a> CompoundFile<'a> {
    pub fn parse(data: &'a [u8]) -> Result<Self, String> {
        let sector_shift = read_u16(data, 30)?;
        let mini_shift = read_u16(data, 32)?;
        if !(7..=20).contains(&sector_shift) || mini_shift >= sector_shift {
            return Err("The compound document has invalid sector sizes.".to_owned());
        }
        let mut file = Self {
            data,
            sector_size: 1 << sector_shift,
            mini_sector_size: 1 << mini_shift,
            mini_cutoff: read_u32(data, 56)? as usize,
            fat: Vec::new(),
            mini_fat: Vec::new(),
            mini_stream: Vec::new(),
            streams: Vec::new(),
        };

        let mut fat_sectors = Vec::new();
        for index in 0..HEADER_FAT_ENTRIES {
            fat_sectors.push(read_u32(data, 76 + index * 4)?);
        }
        let mut next = read_u32(data, 68)?;
        let mut remaining = read_u32(data, 72)?.min((data.len() / file.sector_size) as u32);
        while next < MAX_REGULAR_SECTOR && remaining > 0 {
            let mut entries = read_u32_table(file.sector(next)?);
            next = entries.pop().unwrap_or(u32::MAX);
            fat_sectors.extend(entries);
            remaining -= 1;
        }
        for sector in fat_sectors {
            if sector < MAX_REGULAR_SECTOR {
                let entries = read_u32_table(file.sector(sector)?);
                file.fat.extend(entries);
            }
        }

        let mini_fat_start = read_u32(data, 60)?;
        file.mini_fat = read_u32_table(&file.read_chain(mini_fat_start)?);
        let directory = file.read_chain(read_u32(data, 48)?)?;
        for entry in directory.as_chunks::<128>().0 {
            let name_len = usize::from(read_u16(entry, 64)?).min(64);
            let units: Vec<u16> = entry[..name_len]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|unit| u16::from_le_bytes(*unit))
                .take_while(|unit| *unit != 0)
                .collect();
            let stream = Stream {
                name: String::from_utf16_lossy(&units),
                start: read_u32(entry, 116)?,
                size: read_u32(entry, 120)? as usize,
            };
            match entry[66] {
                2 => file.streams.push(stream),
                5 => file.mini_stream = file.read_chain(stream.start)?,
                _ => {}
            }
        }
        Ok(file)
    }

    fn sector(&self, index: u32) -> Result<&'a [u8], String> {
        (index as usize)
            .checked_add(1)
            .and_then(|index| index.checked_mul(self.sector_size))
            .filter(|&start| start < self.data.len())
            .map(|start| &self.data[start..self.data.len().min(start + self.sector_size)])
            .ok_or_else(|| "The compound document references a missing sector.".to_owned())
    }

    fn read_chain(&self, start: u32) -> Result<Vec<u8>, String> {
        let mut output = Vec::new();
        let mut sector = start;
        let mut visited = 0;
        while sector < MAX_REGULAR_SECTOR {
            if visited >= self.fat.len() {
                return Err("The compound document has a cyclic sector chain.".to_owned());
            }
            output.extend_from_slice(self.sector(sector)?);
            sector = *self
                .fat
                .get(sector as usize)
                .ok_or_else(|| "The compound document has a broken sector chain.".to_owned())?;
            visited += 1;
        }
        Ok(output)
    }

    pub fn read_stream(&self, stream: &Stream) -> Result<Vec<u8>, String> {
        let mut output = if stream.size >= self.mini_cutoff {
            self.read_chain(stream.start)?
        } else {
            let mut output = Vec::new();
            let mut sector = stream.start;
            while sector < MAX_REGULAR_SECTOR && output.len() < stream.size {
                let start = sector as usize * self.mini_sector_size;
                let bytes = self
                    .mini_stream
                    .get(start..start + self.mini_sector_size)
                    .ok_or_else(|| "The compound document is truncated.".to_owned())?;
                output.extend_from_slice(bytes);
                sector = self
                    .mini_fat
                    .get(sector as usize)
                    .copied()
                    .unwrap_or(u32::MAX);
            }
            output
        };
        if output.len() < stream.size {
            return Err(format!("The stream '{}' is truncated.", stream.name));
        }
        output.truncate(stream.size);
        Ok(output)
    }
}
