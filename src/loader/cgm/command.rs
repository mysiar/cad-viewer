//! Splits a CGM file into commands, and reads their parameters. The binary and
//! the clear text encoding have the same commands.

use glam::DVec2;

/// The class and number of a command in the standard.
pub type Code = (u8, u8);

/// How a binary file stores real numbers.
#[derive(Clone, Copy)]
pub enum Real {
    Float32,
    Float64,
    Fixed32,
    Fixed64,
}

/// The number of bytes that each kind of value takes in a binary file.
#[derive(Clone, Copy)]
pub struct Precision {
    pub integer: usize,
    pub index: usize,
    pub name: usize,
    pub real: Real,
    pub coordinate_integer: usize,
    pub coordinate_real: Real,
    pub real_coordinates: bool,
    pub color: usize,
    pub color_index: usize,
}

impl Default for Precision {
    fn default() -> Self {
        Self {
            integer: 2,
            index: 2,
            name: 2,
            real: Real::Fixed32,
            coordinate_integer: 2,
            coordinate_real: Real::Fixed32,
            real_coordinates: false,
            color: 1,
            color_index: 1,
        }
    }
}

#[derive(Debug, PartialEq)]
pub enum Token {
    Number(f64),
    Word(String),
}

enum Source<'a> {
    Binary(&'a [u8], Precision),
    Text(&'a [Token]),
}

/// The parameters of a command. All methods return `None` at the end.
pub struct Params<'a>(Source<'a>);

impl<'a> Params<'a> {
    pub fn binary(data: &'a [u8], precision: Precision) -> Self {
        Self(Source::Binary(data, precision))
    }

    pub fn text(tokens: &'a [Token]) -> Self {
        Self(Source::Text(tokens))
    }

    /// Text files don't use any precision.
    pub fn is_text(&self) -> bool {
        matches!(self.0, Source::Text(_))
    }

    fn number(&mut self) -> Option<f64> {
        let Source::Text(tokens) = &mut self.0 else {
            return None;
        };
        let (first, rest) = tokens.split_first()?;
        let Token::Number(value) = first else {
            return None;
        };
        *tokens = rest;
        Some(*value)
    }

    fn signed(&mut self, size: impl Fn(&Precision) -> usize) -> Option<i64> {
        match &mut self.0 {
            Source::Text(_) => self.number().map(|value| value as i64),
            Source::Binary(data, precision) => signed(data, size(precision)),
        }
    }

    pub fn integer(&mut self) -> Option<i64> {
        self.signed(|precision| precision.integer)
    }

    pub fn index(&mut self) -> Option<i64> {
        self.signed(|precision| precision.index)
    }

    pub fn name(&mut self) -> Option<i64> {
        self.signed(|precision| precision.name)
    }

    fn unsigned(&mut self, size: impl Fn(&Precision) -> usize) -> Option<u32> {
        match &mut self.0 {
            Source::Text(_) => self.number().map(|value| value as u32),
            Source::Binary(data, precision) => {
                let bytes = take(data, size(precision))?;
                Some(
                    bytes
                        .iter()
                        .fold(0, |value, byte| value << 8 | u32::from(*byte)),
                )
            }
        }
    }

    pub fn color_index(&mut self) -> Option<u32> {
        self.unsigned(|precision| precision.color_index)
    }

    /// One of the numbers that a colour consists of.
    pub fn color_component(&mut self) -> Option<f64> {
        self.unsigned(|precision| precision.color).map(f64::from)
    }

    /// The position of a word in a list of choices.
    pub fn choice(&mut self, words: &[&str]) -> Option<usize> {
        match &mut self.0 {
            Source::Binary(data, _) => signed(data, 2)?.try_into().ok(),
            Source::Text(tokens) => {
                let (first, rest) = tokens.split_first()?;
                let Token::Word(word) = first else {
                    return None;
                };
                *tokens = rest;
                words.iter().position(|choice| choice == word)
            }
        }
    }

    pub fn real(&mut self) -> Option<f64> {
        match &mut self.0 {
            Source::Text(_) => self.number(),
            Source::Binary(data, precision) => real(data, precision.real),
        }
    }

    /// The last number, which has floating point in every binary file.
    pub fn last_float(&mut self) -> Option<f64> {
        match &mut self.0 {
            Source::Text(_) => self.number(),
            Source::Binary(data, _) if data.len() >= 8 => real(data, Real::Float64),
            Source::Binary(data, _) => real(data, Real::Float32),
        }
    }

    pub fn coordinate(&mut self) -> Option<f64> {
        match &mut self.0 {
            Source::Text(_) => self.number(),
            Source::Binary(data, precision) if precision.real_coordinates => {
                real(data, precision.coordinate_real)
            }
            Source::Binary(data, precision) => {
                signed(data, precision.coordinate_integer).map(|value| value as f64)
            }
        }
    }

    pub fn point(&mut self) -> Option<DVec2> {
        Some(DVec2::new(self.coordinate()?, self.coordinate()?))
    }

    /// All points up to the end.
    pub fn points(&mut self) -> Vec<DVec2> {
        std::iter::from_fn(|| self.point()).collect()
    }
}

fn take<'a>(data: &mut &'a [u8], len: usize) -> Option<&'a [u8]> {
    let (value, rest) = data.split_at_checked(len)?;
    *data = rest;
    Some(value)
}

fn signed(data: &mut &[u8], size: usize) -> Option<i64> {
    let bytes = take(data, size)?;
    let first = i64::from(*bytes.first()? as i8);
    Some(
        bytes[1..]
            .iter()
            .fold(first, |value, byte| value << 8 | i64::from(*byte)),
    )
}

fn real(data: &mut &[u8], kind: Real) -> Option<f64> {
    Some(match kind {
        Real::Float32 => f32::from_be_bytes(take(data, 4)?.try_into().ok()?).into(),
        Real::Float64 => f64::from_be_bytes(take(data, 8)?.try_into().ok()?),
        Real::Fixed32 => signed(data, 4)? as f64 / f64::from(1 << 16),
        Real::Fixed64 => signed(data, 8)? as f64 / (1u64 << 32) as f64,
    })
}

/// The next command of a binary file with its data.
pub fn next_binary(data: &mut &[u8]) -> Option<(Code, Vec<u8>)> {
    let word = |data: &mut &[u8]| Some(u16::from_be_bytes(take(data, 2)?.try_into().ok()?));
    let header = word(data)?;
    let code = ((header >> 12) as u8, (header >> 5 & 127) as u8);
    let mut output = Vec::new();
    let mut part = |data: &mut &[u8], len: usize| {
        // The last command can be cut off.
        output.extend(take(data, len.min(data.len())).unwrap_or_default());
        take(data, (len % 2).min(data.len()));
    };
    let len = usize::from(header & 31);
    if len < 31 {
        part(data, len);
        return Some((code, output));
    }
    // Long commands consist of parts, and the highest bit tells if there are more.
    while let Some(header) = word(data) {
        part(data, usize::from(header & 0x7fff));
        if header & 0x8000 == 0 {
            break;
        }
    }
    Some((code, output))
}

/// The next command of a text file with its name and parameters.
pub fn next_text(text: &mut &str) -> Option<(String, Vec<Token>)> {
    let mut words: Vec<String> = Vec::new();
    loop {
        let start = text.trim_start_matches(|c: char| {
            c.is_whitespace() || c.is_control() || matches!(c, ',' | '(' | ')')
        });
        let Some(first) = start.chars().next() else {
            *text = "";
            break;
        };
        match first {
            '%' => *text = start[1..].split_once('%').map_or("", |(_, rest)| rest),
            // The text of strings is not needed.
            '"' | '\'' => {
                *text = start[1..].split_once(first).map_or("", |(_, rest)| rest);
                words.push("\"".to_owned());
            }
            ';' | '/' => {
                *text = &start[1..];
                if !words.is_empty() {
                    break;
                }
            }
            _ => {
                let end = start
                    .find(|c: char| c.is_whitespace() || c.is_control() || ",()%;/\"'".contains(c))
                    .unwrap_or(start.len());
                // These characters have no meaning.
                words.push(start[..end].replace(['_', '$'], "").to_uppercase());
                *text = &start[end..];
            }
        }
    }
    let mut words = words.into_iter();
    let name = words.next()?;
    Some((name, words.map(token).collect()))
}

fn token(word: String) -> Token {
    let based = || {
        let (base, digits) = word.split_once('#')?;
        let base = base.parse().ok().filter(|base| (2..=36).contains(base))?;
        Some(i64::from_str_radix(digits, base).ok()? as f64)
    };
    // Words like "inf" are no numbers.
    let number = || {
        word.contains(|c: char| c.is_ascii_digit())
            .then(|| word.parse().ok())?
    };
    match number().or_else(based) {
        Some(value) => Token::Number(value),
        None => Token::Word(word),
    }
}

/// The code of a text command, and if its points are relative to each other.
pub fn code(name: &str) -> Option<(Code, bool)> {
    let absolute = match name {
        "BEGMF" => (0, 1),
        "ENDMF" => (0, 2),
        "BEGPIC" => (0, 3),
        "ENDPIC" => (0, 5),
        "BEGSEG" => (0, 6),
        "ENDSEG" => (0, 7),
        "BEGFIGURE" => (0, 8),
        "ENDFIGURE" => (0, 9),
        "BEGPROTREGION" => (0, 13),
        "ENDPROTREGION" => (0, 14),
        "BEGCOMPOTEXTPATH" => (0, 17),
        "ENDCOMPOTEXTPATH" => (0, 18),
        "COLRVALUEEXT" => (1, 10),
        "COLRMODEL" => (1, 19),
        "SCALEMODE" => (2, 1),
        "COLRMODE" => (2, 2),
        "LINEWIDTHMODE" => (2, 3),
        "EDGEWIDTHMODE" => (2, 5),
        "VDCEXT" => (2, 6),
        "BACKCOLR" => (2, 7),
        "CLIPRECT" => (3, 5),
        "CLIP" => (3, 6),
        "NEWREGION" => (3, 10),
        "LINE" => (4, 1),
        "DISJTLINE" => (4, 2),
        "MARKER" | "INCRMARKER" => (4, 3),
        "TEXT" => (4, 4),
        "RESTRTEXT" => (4, 5),
        "POLYGON" => (4, 7),
        "POLYGONSET" => (4, 8),
        "CELLARRAY" => (4, 9),
        "RECT" => (4, 11),
        "CIRCLE" => (4, 12),
        "ARC3PT" => (4, 13),
        "ARC3PTCLOSE" => (4, 14),
        "ARCCTR" => (4, 15),
        "ARCCTRCLOSE" => (4, 16),
        "ELLIPSE" => (4, 17),
        "ELLIPARC" => (4, 18),
        "ELLIPARCCLOSE" => (4, 19),
        "ARCCTRREV" => (4, 20),
        "HYPERBARC" => (4, 22),
        "PARABARC" => (4, 23),
        "NUB" => (4, 24),
        "NURB" => (4, 25),
        "POLYBEZIER" => (4, 26),
        "LINEWIDTH" => (5, 3),
        "LINECOLR" => (5, 4),
        "INTSTYLE" => (5, 22),
        "FILLCOLR" => (5, 23),
        "EDGEWIDTH" => (5, 28),
        "EDGECOLR" => (5, 29),
        "EDGEVIS" => (5, 30),
        "COLRTABLE" => (5, 34),
        "COPYSEG" => (8, 1),
        _ => {
            return Some((
                match name {
                    "INCRLINE" => (4, 1),
                    "INCRDISJTLINE" => (4, 2),
                    "INCRPOLYGON" => (4, 7),
                    "INCRPOLYGONSET" => (4, 8),
                    _ => return None,
                },
                true,
            ))
        }
    };
    Some((absolute, false))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_binary_commands() {
        // An odd length, a command in two parts, and one that is cut off.
        let mut data: &[u8] = &[
            0x40, 0x23, 1, 2, 3, 0, // Short
            0x40, 0xff, 0x80, 1, 9, 0, 0, 2, 8, 7, // Long
            0x40, 0x24, 5,
        ];
        assert_eq!(next_binary(&mut data), Some(((4, 1), vec![1, 2, 3])));
        assert_eq!(next_binary(&mut data), Some(((4, 7), vec![9, 8, 7])));
        assert_eq!(next_binary(&mut data), Some(((4, 1), vec![5])));
        assert_eq!(next_binary(&mut data), None);
    }

    #[test]
    fn splits_text_commands() {
        let mut text = "% note; % Beg_Mf 'it''s; 1' ;;Line(1,-2.5)16#fF chord/ $clip on";
        let (name, _) = next_text(&mut text).unwrap();
        assert_eq!(code(&name), Some(((0, 1), false)));
        let (name, tokens) = next_text(&mut text).unwrap();
        assert_eq!(name, "LINE");
        let mut params = Params::text(&tokens);
        assert_eq!(params.point(), Some(DVec2::new(1.0, -2.5)));
        assert_eq!(params.integer(), Some(255));
        assert_eq!(params.real(), None);
        assert_eq!(params.choice(&["PIE", "CHORD"]), Some(1));
        let (name, tokens) = next_text(&mut text).unwrap();
        assert_eq!((name.as_str(), tokens.len()), ("CLIP", 1));
        assert_eq!(next_text(&mut text), None);
    }

    #[test]
    fn reads_binary_numbers() {
        let precision = Precision::default();
        let data = [0xff, 0xfe, 0, 1, 0x80, 0, 0xff, 0xff, 0x40, 0, 7];
        let mut params = Params::binary(&data, precision);
        assert_eq!(params.integer(), Some(-2));
        assert_eq!(params.real(), Some(1.5));
        assert_eq!(params.real(), Some(-0.75));
        assert_eq!(params.integer(), None);
        let data = 2.5f32.to_be_bytes();
        assert_eq!(Params::binary(&data, precision).last_float(), Some(2.5));
    }
}
