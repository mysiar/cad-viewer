//! Unpacks the lists of integers in JT files.
//!
//! A list can be stored as it is, with a changing number of bits, by how often
//! each value occurs, or as several other lists.

use super::reader::{Bits, Reader, Version};

const MAX_VALUES: usize = 1 << 24;
/// Lists can consist of other lists.
const MAX_DEPTH: usize = 12;
/// How many values at the start are stored without a prediction.
const UNPREDICTED: usize = 4;
/// Marks a value that is in a separate list, up to version 9.
const SEPARATE: i64 = -2;
const INVALID: &str = "The JT file has an invalid compressed list.";

/// How the next value is guessed from the ones before, so that only the
/// difference is stored.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Predictor {
    None,
    Last,
    Stride,
    Strip,
}

struct Entry {
    separate: bool,
    value: i32,
    /// The sum of the counts before this entry, and with it.
    range: [u32; 2],
    next: usize,
}

/// How often each value occurs.
struct Table {
    entries: Vec<Entry>,
    total: u32,
}

pub fn read_list(reader: &mut Reader<'_>, predictor: Predictor) -> Result<Vec<i32>, String> {
    let mut values = read_values(reader, 0)?;
    if predictor == Predictor::None {
        return Ok(values);
    }
    for index in UNPREDICTED..values.len() {
        let [v1, v2, v4] = [1, 2, 4].map(|back| values[index - back]);
        let stride = v2.wrapping_sub(v4);
        let predicted = match predictor {
            Predictor::None => 0,
            Predictor::Last => v1,
            Predictor::Stride => v1.wrapping_add(v1.wrapping_sub(v2)),
            Predictor::Strip if (-7..8).contains(&stride) => v2.wrapping_add(stride),
            Predictor::Strip => v2.wrapping_add(2),
        };
        values[index] = values[index].wrapping_add(predicted);
    }
    Ok(values)
}

fn read_values(reader: &mut Reader<'_>, depth: usize) -> Result<Vec<i32>, String> {
    if depth > MAX_DEPTH {
        return Err(INVALID.to_owned());
    }
    if reader.version == Version::V8 {
        return read_old_values(reader, depth);
    }
    let count = reader.u32()? as usize;
    if count == 0 {
        return Ok(Vec::new());
    }
    if count > MAX_VALUES {
        return Err(INVALID.to_owned());
    }
    let values = match reader.u8()? {
        0 => {
            // The size is in bytes, and later in bits.
            let size = reader.u32()? as usize;
            let bits = if reader.version == Version::V9 { 8 } else { 1 };
            integers(reader.words(size.div_ceil(32 / bits))?)
        }
        1 => {
            let (code, _) = read_code(reader)?;
            if reader.version == Version::V9 {
                unpack_bits_9(&code, count)?
            } else {
                unpack_bits_10(&code, count)?
            }
        }
        3 => {
            let (code, len) = read_code(reader)?;
            let table = read_table(reader)?;
            let separate = if reader.version == Version::V9
                || table.entries.iter().any(|entry| entry.separate)
            {
                read_values(reader, depth + 1)?
            } else {
                Vec::new()
            };
            if len == 0 && separate.len() == count {
                separate
            } else {
                unpack_ranges(&code, &[table], &separate, count, count)?
            }
        }
        4 => {
            let high_bits = reader.u8()?;
            if high_bits == 0 {
                read_values(reader, depth + 1)?
            } else {
                let bias = reader.i32()?;
                let all_bits = reader.u8()?;
                let low_bits = all_bits.checked_sub(high_bits).ok_or(INVALID)?;
                let high = read_values(reader, depth + 1)?;
                let low = read_values(reader, depth + 1)?;
                if high.len() != low.len() {
                    return Err(INVALID.to_owned());
                }
                let join = |(high, low): (&i32, &i32)| {
                    let high = high.checked_shl(low_bits.into()).unwrap_or(0);
                    (high | low).wrapping_add(bias)
                };
                high.iter().zip(&low).map(join).collect()
            }
        }
        5 if reader.version == Version::V10 => {
            let values = read_values(reader, depth + 1)?;
            let offsets = read_values(reader, depth + 1)?;
            unpack_recent(&values, &offsets)?
        }
        kind => return Err(format!("The JT file has an unknown compression ({kind}).")),
    };
    if values.len() != count {
        return Err(INVALID.to_owned());
    }
    Ok(values)
}

fn read_old_values(reader: &mut Reader<'_>, depth: usize) -> Result<Vec<i32>, String> {
    let kind = reader.u8()?;
    if kind == 0 {
        let count = reader.count(4)?;
        return Ok(integers(reader.words(count)?));
    }
    let mut tables = Vec::new();
    let mut separate = Vec::new();
    if matches!(kind, 2 | 3) {
        tables = read_old_tables(reader)?;
        if reader.u32()? > 0 {
            separate = read_values(reader, depth + 1)?;
        }
    }
    let len = reader.u32()? as usize;
    let count = reader.u32()? as usize;
    let symbols = match tables.len() {
        0 | 1 => count,
        _ => reader.u32()? as usize,
    };
    let words = reader.count(4)?;
    let code = code_bytes(&reader.words(words)?);
    if count.max(symbols) > MAX_VALUES || len > code.len() * 8 {
        return Err(INVALID.to_owned());
    }
    let values = match kind {
        1 => unpack_bits_8(&code, len)?,
        2 => unpack_tree(&code, len, &tables, &separate)?,
        3 => unpack_ranges(&code, &tables, &separate, symbols, count)?,
        _ => return Err(format!("The JT file has an unknown compression ({kind}).")),
    };
    if values.len() != count {
        return Err(INVALID.to_owned());
    }
    Ok(values)
}

fn integers(words: Vec<u32>) -> Vec<i32> {
    words.into_iter().map(|word| word as i32).collect()
}

fn code_bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_be_bytes()).collect()
}

/// Returns compressed data with its length in bits.
fn read_code(reader: &mut Reader<'_>) -> Result<(Vec<u8>, usize), String> {
    let len = reader.u32()? as usize;
    Ok((code_bytes(&reader.words(len.div_ceil(32))?), len))
}

impl Table {
    fn push(&mut self, separate: bool, count: u32, value: i32, next: usize) -> Result<(), String> {
        let end = self.total.checked_add(count).ok_or(INVALID)?;
        self.entries.push(Entry {
            separate,
            value,
            range: [self.total, end],
            next,
        });
        self.total = end;
        Ok(())
    }
}

/// Reads bits from the file up to the next full byte.
fn read_bits<'a, R>(
    reader: &mut Reader<'a>,
    read: impl FnOnce(&mut Bits<'a>) -> Result<R, String>,
) -> Result<R, String> {
    let mut bits = Bits::new(reader.rest());
    let result = read(&mut bits)?;
    reader.take(bits.pos.div_ceil(8))?;
    Ok(result)
}

fn read_table(reader: &mut Reader<'_>) -> Result<Table, String> {
    let old = reader.version == Version::V9;
    read_bits(reader, |bits| {
        let count = bits.unsigned(16)?;
        let symbol_bits = if old { bits.unsigned(6)? } else { 1 };
        let count_bits = bits.unsigned(6)?;
        let value_bits = bits.unsigned(if old { 6 } else { 7 })?;
        let lowest = bits.signed(32)?;
        let mut table = Table {
            entries: Vec::new(),
            total: 0,
        };
        for _ in 0..count {
            let symbol = i64::from(bits.unsigned(symbol_bits)?);
            let separate = if old {
                symbol - 2 == SEPARATE
            } else {
                symbol != 0
            };
            let occurs = bits.unsigned(count_bits)?;
            let value = (bits.unsigned(value_bits)? as i32).wrapping_add(lowest);
            table.push(separate, occurs, value, 0)?;
        }
        Ok(table)
    })
}

/// Reads the tables of version 8, where each value also says which table is
/// used for the next one. Only the first table has the values.
fn read_old_tables(reader: &mut Reader<'_>) -> Result<Vec<Table>, String> {
    let tables = reader.u8()?;
    read_bits(reader, |bits| {
        let mut output = Vec::new();
        let mut value_bits = 0;
        let mut lowest = 0;
        let mut values = std::collections::HashMap::new();
        for index in 0..tables {
            let count = bits.unsigned(32)?;
            let symbol_bits = bits.unsigned(6)?;
            let count_bits = bits.unsigned(6)?;
            if index == 0 {
                value_bits = bits.unsigned(6)?;
            }
            let next_bits = bits.unsigned(6)?;
            if index == 0 {
                lowest = bits.signed(32)?;
            }
            let mut table = Table {
                entries: Vec::new(),
                total: 0,
            };
            if symbol_bits + count_bits == 0 && count > 1 {
                return Err(INVALID.to_owned());
            }
            for _ in 0..count {
                let symbol = i64::from(bits.unsigned(symbol_bits)?) - 2;
                let occurs = bits.unsigned(count_bits)?;
                let value = if index == 0 {
                    let value = (bits.unsigned(value_bits)? as i32).wrapping_add(lowest);
                    values.insert(symbol, value);
                    value
                } else {
                    values.get(&symbol).copied().unwrap_or_default()
                };
                let next = bits.unsigned(next_bits)? as usize;
                table.push(symbol == SEPARATE, occurs, value, next)?;
            }
            output.push(table);
        }
        Ok(output)
    })
}

/// Each value can change the number of bits by steps of two.
fn unpack_bits_8(code: &[u8], len: usize) -> Result<Vec<i32>, String> {
    let mut bits = Bits::new(code);
    let mut width = 0u32;
    let mut output = Vec::new();
    while bits.pos < len {
        if bits.unsigned(1)? == 1 {
            let wider = bits.unsigned(1)?;
            loop {
                width = if wider == 1 {
                    width + 2
                } else {
                    width.checked_sub(2).ok_or(INVALID)?
                };
                if bits.unsigned(1)? != wider {
                    break;
                }
            }
        }
        output.push(bits.signed(width)?);
    }
    Ok(output)
}

fn unpack_bits_9(code: &[u8], count: usize) -> Result<Vec<i32>, String> {
    let mut bits = Bits::new(code);
    if bits.unsigned(1)? == 0 {
        let low_bits = bits.unsigned(6)?;
        let high_bits = bits.unsigned(6)?;
        let lowest = bits.signed(low_bits)?;
        let highest = bits.signed(high_bits)?;
        return unpack_equal(&mut bits, count, [lowest, highest]);
    }
    let mean = bits.signed(32)?;
    let change_bits = bits.unsigned(3)?;
    let run_bits = bits.unsigned(3)?;
    unpack_runs(&mut bits, count, mean, change_bits, run_bits)
}

fn unpack_bits_10(code: &[u8], count: usize) -> Result<Vec<i32>, String> {
    const RUN_BITS: u32 = 4;
    let mut bits = Bits::new(code);
    if bits.unsigned(1)? == 0 {
        let lowest = read_nibbles(&mut bits)?;
        let highest = read_nibbles(&mut bits)?;
        return unpack_equal(&mut bits, count, [lowest, highest]);
    }
    let mean = read_nibbles(&mut bits)?;
    unpack_runs(&mut bits, count, mean, RUN_BITS, RUN_BITS)
}

/// Reads a number in groups of four bits, starting at the lowest ones.
fn read_nibbles(bits: &mut Bits<'_>) -> Result<i32, String> {
    let mut value = 0;
    let mut width = 0;
    loop {
        value |= bits.unsigned(4)? << width;
        width += 4;
        if bits.unsigned(1)? == 0 {
            return Ok((value << (32 - width)) as i32 >> (32 - width));
        }
        if width == 32 {
            return Err(INVALID.to_owned());
        }
    }
}

/// All values have the number of bits that the largest one needs.
fn unpack_equal(
    bits: &mut Bits<'_>,
    count: usize,
    [lowest, highest]: [i32; 2],
) -> Result<Vec<i32>, String> {
    let range = highest.wrapping_sub(lowest) as u32;
    let width = u32::BITS - range.leading_zeros();
    (0..count)
        .map(|_| Ok((bits.unsigned(width)? as i32).wrapping_add(lowest)))
        .collect()
}

/// The number of bits changes after some values.
fn unpack_runs(
    bits: &mut Bits<'_>,
    count: usize,
    mean: i32,
    change_bits: u32,
    run_bits: u32,
) -> Result<Vec<i32>, String> {
    let limit = 1 << change_bits.checked_sub(1).ok_or(INVALID)?;
    let mut width = 0i32;
    let mut output = Vec::new();
    while output.len() < count {
        loop {
            let change = bits.signed(change_bits)?;
            width += change;
            // The largest changes continue with another one.
            if change != -limit && change != limit - 1 {
                break;
            }
        }
        let width = u32::try_from(width).map_err(|_| INVALID)?;
        let run = bits.unsigned(run_bits)? as usize;
        if run > count - output.len() {
            return Err(INVALID.to_owned());
        }
        for _ in 0..run {
            output.push(bits.signed(width)?.wrapping_add(mean));
        }
    }
    Ok(output)
}

/// The values are new ones or one of those that were used last.
fn unpack_recent(values: &[i32], offsets: &[i32]) -> Result<Vec<i32>, String> {
    const WINDOW: usize = 16;
    let mut values = values.iter();
    let mut recent = Vec::with_capacity(WINDOW + 1);
    let mut output = Vec::with_capacity(offsets.len());
    for &offset in offsets {
        let value = if offset == -1 {
            *values.next().ok_or(INVALID)?
        } else {
            let offset = usize::try_from(offset).map_err(|_| INVALID)?;
            if offset >= recent.len() {
                return Err(INVALID.to_owned());
            }
            recent.remove(offset)
        };
        recent.insert(0, value);
        recent.truncate(WINDOW);
        output.push(value);
    }
    Ok(output)
}

/// Unpacks values that take less space the more often they occur, where a
/// value can also take a part of a bit.
fn unpack_ranges(
    code: &[u8],
    tables: &[Table],
    separate: &[i32],
    symbols: usize,
    count: usize,
) -> Result<Vec<i32>, String> {
    let mut position = 0;
    // There are zeros behind the end.
    let mut next_bit = || {
        let bit = code
            .get(position / 8)
            .map_or(0, |byte| byte >> (7 - position % 8) & 1);
        position += 1;
        u32::from(bit)
    };
    let mut current = (0..16).fold(0, |value, _| value << 1 | next_bit());
    let mut low = 0u32;
    let mut high = 0xffffu32;
    let mut separate = separate.iter();
    let mut output = Vec::with_capacity(count);
    let mut table_index = 0;
    for _ in 0..symbols {
        let table = tables.get(table_index).ok_or(INVALID)?;
        let total = u64::from(table.total);
        let size = u64::from((high + 1).checked_sub(low).ok_or(INVALID)?);
        if total == 0 || size == 0 {
            return Err(INVALID.to_owned());
        }
        let above = u64::from((current + 1).checked_sub(low).ok_or(INVALID)?);
        let scaled = (above * total).checked_sub(1).ok_or(INVALID)? / size;
        let index = table
            .entries
            .partition_point(|entry| u64::from(entry.range[1]) <= scaled);
        let entry = table.entries.get(index).ok_or(INVALID)?;
        if !entry.separate {
            output.push(entry.value);
        } else if table_index == 0 {
            output.push(match separate.next() {
                Some(value) => *value,
                None if tables.len() > 1 => entry.value,
                None => return Err(INVALID.to_owned()),
            });
        }
        table_index = entry.next;

        let [start, end] = entry
            .range
            .map(|sum| (size * u64::from(sum) / total) as u32);
        high = (low + end).checked_sub(1).ok_or(INVALID)?;
        low += start;
        loop {
            if (high ^ low) & 0x8000 != 0 {
                if low & 0x4000 == 0 || high & 0x4000 != 0 {
                    break;
                }
                current ^= 0x4000;
                low &= 0x3fff;
                high |= 0x4000;
            }
            low = low << 1 & 0xffff;
            high = (high << 1 | 1) & 0xffff;
            current = (current << 1 | next_bit()) & 0xffff;
        }
    }
    Ok(output)
}

/// A branch has the indices of its parts, and a leaf the one of its entry.
enum Node {
    Branch([usize; 2]),
    Leaf(usize),
}

/// Unpacks values that take fewer bits the more often they occur.
fn unpack_tree(
    code: &[u8],
    len: usize,
    tables: &[Table],
    separate: &[i32],
) -> Result<Vec<i32>, String> {
    let [table] = tables else {
        return Err(INVALID.to_owned());
    };
    let (nodes, root) = build_tree(table).ok_or(INVALID)?;
    let mut bits = Bits::new(code);
    let mut separate = separate.iter();
    let mut output = Vec::new();
    while bits.pos < len {
        let mut node = root;
        loop {
            match nodes[node] {
                Node::Branch(parts) => node = parts[bits.unsigned(1)? as usize],
                Node::Leaf(index) => {
                    // A single entry does not need any bits, but takes one.
                    if node == root {
                        bits.unsigned(1)?;
                    }
                    let entry = &table.entries[index];
                    output.push(if entry.separate {
                        *separate.next().ok_or(INVALID)?
                    } else {
                        entry.value
                    });
                    break;
                }
            }
        }
    }
    Ok(output)
}

/// Joins the two rarest parts until there is one. The order of equally rare
/// ones comes from the heap, so it has to work in the same way as in the
/// program that wrote the file.
fn build_tree(table: &Table) -> Option<(Vec<Node>, usize)> {
    let mut nodes = Vec::new();
    let mut heap: Vec<(u64, usize)> = Vec::new();
    for (index, entry) in table.entries.iter().enumerate() {
        nodes.push(Node::Leaf(index));
        push(
            &mut heap,
            (u64::from(entry.range[1] - entry.range[0]), index),
        );
    }
    while heap.len() > 1 {
        let first = pop(&mut heap)?;
        let second = pop(&mut heap)?;
        nodes.push(Node::Branch([second.1, first.1]));
        push(&mut heap, (first.0 + second.0, nodes.len() - 1));
    }
    let root = pop(&mut heap)?.1;
    Some((nodes, root))
}

fn push(heap: &mut Vec<(u64, usize)>, item: (u64, usize)) {
    heap.push(item);
    let mut place = heap.len();
    while place != 1 && heap[place / 2 - 1].0 > item.0 {
        heap[place - 1] = heap[place / 2 - 1];
        place /= 2;
    }
    heap[place - 1] = item;
}

fn pop(heap: &mut Vec<(u64, usize)>) -> Option<(u64, usize)> {
    let last = heap.pop()?;
    let Some(&top) = heap.first() else {
        return Some(last);
    };
    let size = heap.len();
    let mut place = 1;
    let mut child = 2;
    while child <= size {
        if child < size && heap[child - 1].0 > heap[child].0 {
            child += 1;
        }
        if last.0 < heap[child - 1].0 {
            break;
        }
        heap[place - 1] = heap[child - 1];
        place = child;
        child *= 2;
    }
    heap[place - 1] = last;
    Some(top)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Writer(Vec<bool>);

    impl Writer {
        fn add(&mut self, value: i64, count: u32) -> &mut Self {
            self.0
                .extend((0..count).rev().map(|bit| value >> bit & 1 != 0));
            self
        }

        fn bytes(&self) -> Vec<u8> {
            let byte = |bits: &[bool]| {
                (0..8).fold(0, |byte, bit| {
                    byte << 1 | u8::from(bits.get(bit).copied().unwrap_or(false))
                })
            };
            self.0.chunks(8).map(byte).collect()
        }

        /// The length in bits, and whole words in the order of the file.
        fn code(&self) -> Vec<u8> {
            let mut data = (self.0.len() as u32).to_le_bytes().to_vec();
            for word in self.bytes().chunks(4) {
                data.extend((0..4).rev().map(|index| word.get(index).unwrap_or(&0)));
            }
            data
        }
    }

    fn read(data: &[u8], version: Version, predictor: Predictor) -> Result<Vec<i32>, String> {
        let mut reader = Reader::new(data, false, version);
        let values = read_list(&mut reader, predictor)?;
        assert!(reader.rest().is_empty());
        Ok(values)
    }

    fn packed(count: u32, kind: u8, data: &[u8]) -> Vec<u8> {
        [&count.to_le_bytes()[..], &[kind], data].concat()
    }

    #[test]
    fn unpacks_equal_bits() {
        // The length can have more bits than the values need.
        let mut bits = Writer::default();
        bits.add(0, 1).add(3, 6).add(4, 6).add(-3, 3).add(4, 4);
        for value in [0, 7, 3] {
            bits.add(value, 3);
        }
        bits.add(0, 5);
        let data = packed(3, 1, &bits.code());
        let values = read(&data, Version::V9, Predictor::None).unwrap();
        assert_eq!(values, [-3, 4, 0]);

        // The range takes more than 31 bits.
        let mut bits = Writer::default();
        bits.add(0, 1);
        for number in [i64::from(i32::MIN), i64::from(i32::MAX)] {
            for group in 0..8 {
                bits.add(number >> (group * 4), 4);
                bits.add(i64::from(group < 7), 1);
            }
        }
        bits.add(5, 32).add(0xffff_ffff, 32);
        let data = packed(2, 1, &bits.code());
        let values = read(&data, Version::V10, Predictor::None).unwrap();
        assert_eq!(values, [i32::MIN + 5, i32::MAX]);
    }

    #[test]
    fn unpacks_changing_bits() {
        let mut bits = Writer::default();
        // Three bits for two values, and no bits for three others.
        bits.add(1, 1).add(100, 32).add(3, 3).add(3, 3);
        bits.add(3, 3).add(0, 3).add(2, 3).add(-4, 3).add(3, 3);
        bits.add(-3, 3).add(3, 3);
        let data = packed(5, 1, &bits.code());
        let values = read(&data, Version::V9, Predictor::None).unwrap();
        assert_eq!(values, [96, 103, 100, 100, 100]);
    }

    #[test]
    fn unpacks_old_lists() {
        // The number of bits goes up to four, and back to two.
        let mut bits = Writer::default();
        bits.add(1, 1).add(0b110, 3).add(-8, 4);
        bits.add(0, 1).add(7, 4);
        bits.add(1, 1).add(0b01, 2).add(-1, 2);
        let code = bits.code();
        let words = (code.len() as u32 - 4) / 4;
        let data = [
            &[1],
            &code[..4],
            &3u32.to_le_bytes(),
            &words.to_le_bytes(),
            &code[4..],
        ]
        .concat();
        let values = read(&data, Version::V8, Predictor::None).unwrap();
        assert_eq!(values, [-8, 7, -1]);

        // The most frequent value only takes one bit.
        let mut table = Writer::default();
        table.add(3, 32).add(3, 6).add(4, 6).add(8, 6).add(0, 6);
        table.add(10, 32);
        for (symbol, count, value) in [(2, 5, 1), (0, 1, 0), (3, 2, 20)] {
            table.add(symbol, 3).add(count, 4).add(value, 8);
        }
        let mut bits = Writer::default();
        bits.add(0b0, 1).add(0b10, 2).add(0b11, 2).add(0b0, 1);
        let code = bits.code();
        let data = [
            &[2, 1],
            &table.bytes()[..],
            &1u32.to_le_bytes(),
            &[0],
            &1u32.to_le_bytes(),
            &(-77i32).to_le_bytes(),
            &code[..4],
            &4u32.to_le_bytes(),
            &1u32.to_le_bytes(),
            &code[4..],
        ]
        .concat();
        let values = read(&data, Version::V8, Predictor::None).unwrap();
        assert_eq!(values, [11, 30, -77, 11]);
    }

    #[test]
    fn joins_lists() {
        let list = |values: &[i32]| {
            let size = values.len() as u32 * 32;
            let values: Vec<u8> = values
                .iter()
                .flat_map(|value| value.to_le_bytes())
                .collect();
            packed(size / 32, 0, &[&size.to_le_bytes()[..], &values].concat())
        };
        // Two high bits of six, and something that is added to all.
        let mut data = vec![2];
        data.extend((-10i32).to_le_bytes());
        data.push(6);
        data.extend([list(&[1, 0, 3]), list(&[2, 15, 0])].concat());
        let values = read(&packed(3, 4, &data), Version::V10, Predictor::None);
        assert_eq!(values.unwrap(), [8, 5, 38]);

        let data = [list(&[7, 9]), list(&[-1, -1, 1, 1, 0])].concat();
        let values = read(&packed(5, 5, &data), Version::V10, Predictor::None);
        assert_eq!(values.unwrap(), [7, 9, 7, 9, 9]);
        let data = [list(&[7]), list(&[-1, -1])].concat();
        assert!(read(&packed(2, 5, &data), Version::V10, Predictor::None).is_err());

        let values = read(&list(&[5, 5, 5, 5, 1, 2]), Version::V10, Predictor::Last);
        assert_eq!(values.unwrap(), [5, 5, 5, 5, 6, 8]);
    }

    #[test]
    fn rejects_invalid_lists() {
        for data in [
            &[][..],
            &[1, 0, 0, 0, 9],
            &[0xff; 20],
            &[255, 255, 255, 0, 1],
        ] {
            for version in [Version::V8, Version::V9, Version::V10] {
                let mut reader = Reader::new(data, false, version);
                assert!(read_list(&mut reader, Predictor::None).is_err());
            }
        }
    }
}
