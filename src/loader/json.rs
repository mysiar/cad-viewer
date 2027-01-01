//! A minimal JSON reader.

use std::collections::HashMap;

#[derive(Clone, Debug)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<Json>),
    Object(HashMap<String, Json>),
}

impl Json {
    pub fn as_object(&self) -> Option<&HashMap<String, Json>> {
        match self {
            Self::Object(value) => Some(value),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[Json]> {
        match self {
            Self::Array(value) => Some(value),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(value) => Some(value),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(value) if value.is_finite() => Some(*value),
            _ => None,
        }
    }

    pub fn as_usize(&self) -> Option<usize> {
        let value = self.as_f64()?;
        if value < 0.0 || value.fract() != 0.0 || value > usize::MAX as f64 {
            return None;
        }
        Some(value as usize)
    }

    pub fn get(&self, key: &str) -> Option<&Json> {
        self.as_object()?.get(key)
    }
}

pub struct JsonParser<'a> {
    bytes: &'a [u8],
    position: usize,
    depth: usize,
}

impl<'a> JsonParser<'a> {
    pub fn parse(bytes: &'a [u8]) -> Result<Json, String> {
        let mut parser = Self {
            bytes,
            position: 0,
            depth: 0,
        };
        parser.skip_whitespace();
        let value = parser.parse_value()?;
        parser.skip_whitespace();
        if parser.position != parser.bytes.len() {
            return Err(format!(
                "Invalid JSON: unexpected trailing data at byte {}.",
                parser.position
            ));
        }
        Ok(value)
    }

    fn skip_whitespace(&mut self) {
        while let Some(&byte) = self.bytes.get(self.position) {
            if matches!(byte, b' ' | b'\t' | b'\r' | b'\n') {
                self.position += 1;
            } else {
                break;
            }
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.position).copied()
    }

    fn bump(&mut self) -> Result<u8, String> {
        let byte = self
            .bytes
            .get(self.position)
            .copied()
            .ok_or_else(|| "Invalid JSON: unexpected end of input.".to_owned())?;
        self.position += 1;
        Ok(byte)
    }

    fn expect(&mut self, expected: u8) -> Result<(), String> {
        if self.bump()? != expected {
            return Err(format!(
                "Invalid JSON: expected '{}' at byte {}.",
                expected as char, self.position
            ));
        }
        Ok(())
    }

    fn parse_value(&mut self) -> Result<Json, String> {
        self.skip_whitespace();
        let byte = self
            .peek()
            .ok_or_else(|| "Invalid JSON: unexpected end of input.".to_owned())?;
        match byte {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => self.parse_string().map(Json::String),
            b't' => {
                self.parse_literal(b"true")?;
                Ok(Json::Bool(true))
            }
            b'f' => {
                self.parse_literal(b"false")?;
                Ok(Json::Bool(false))
            }
            b'n' => {
                self.parse_literal(b"null")?;
                Ok(Json::Null)
            }
            b'-' | b'0'..=b'9' => self.parse_number(),
            _ => Err(format!(
                "Invalid JSON: unexpected character '{}' at byte {}.",
                byte as char, self.position
            )),
        }
    }

    fn parse_literal(&mut self, literal: &[u8]) -> Result<(), String> {
        if self.bytes.get(self.position..self.position + literal.len()) == Some(literal) {
            self.position += literal.len();
            Ok(())
        } else {
            Err(format!(
                "Invalid JSON: invalid literal at byte {}.",
                self.position
            ))
        }
    }

    fn parse_number(&mut self) -> Result<Json, String> {
        let start = self.position;
        if self.peek() == Some(b'-') {
            self.position += 1;
        }
        let mut digits = 0usize;
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.position += 1;
            digits += 1;
        }
        if digits == 0 {
            return Err(format!("Invalid JSON: invalid number at byte {start}."));
        }
        if self.peek() == Some(b'.') {
            self.position += 1;
            let mut fraction_digits = 0usize;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
                fraction_digits += 1;
            }
            if fraction_digits == 0 {
                return Err(format!(
                    "Invalid JSON: invalid number fraction at byte {start}."
                ));
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.position += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.position += 1;
            }
            let mut exponent_digits = 0usize;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
                exponent_digits += 1;
            }
            if exponent_digits == 0 {
                return Err(format!(
                    "Invalid JSON: invalid number exponent at byte {start}."
                ));
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.position])
            .map_err(|_| "Invalid JSON number.".to_owned())?;
        let value = text
            .parse::<f64>()
            .map_err(|_| format!("Invalid JSON number '{text}'."))?;
        if !value.is_finite() {
            return Err(format!("Invalid JSON number '{text}'."));
        }
        Ok(Json::Number(value))
    }

    fn parse_hex4(&mut self) -> Result<u32, String> {
        let mut value = 0u32;
        for _ in 0..4 {
            let byte = self.bump()?;
            let digit = (byte as char)
                .to_digit(16)
                .ok_or_else(|| "Invalid JSON unicode escape.".to_owned())?;
            value = (value << 4) | digit;
        }
        Ok(value)
    }

    fn parse_string(&mut self) -> Result<String, String> {
        self.expect(b'"')?;
        let mut output = String::new();
        let mut segment_start = self.position;
        loop {
            let byte = self.bump()?;
            match byte {
                b'"' => {
                    let segment =
                        std::str::from_utf8(&self.bytes[segment_start..self.position - 1])
                            .map_err(|_| "Invalid UTF-8 in glTF JSON string.".to_owned())?;
                    output.push_str(segment);
                    return Ok(output);
                }
                b'\\' => {
                    let segment =
                        std::str::from_utf8(&self.bytes[segment_start..self.position - 1])
                            .map_err(|_| "Invalid UTF-8 in glTF JSON string.".to_owned())?;
                    output.push_str(segment);
                    let escape = self.bump()?;
                    match escape {
                        b'"' => output.push('"'),
                        b'\\' => output.push('\\'),
                        b'/' => output.push('/'),
                        b'b' => output.push('\u{0008}'),
                        b'f' => output.push('\u{000C}'),
                        b'n' => output.push('\n'),
                        b'r' => output.push('\r'),
                        b't' => output.push('\t'),
                        b'u' => {
                            let first = self.parse_hex4()?;
                            let code = if (0xD800..=0xDBFF).contains(&first) {
                                if self.bump()? != b'\\' || self.bump()? != b'u' {
                                    return Err("Invalid JSON unicode surrogate pair.".to_owned());
                                }
                                let second = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&second) {
                                    return Err("Invalid JSON unicode surrogate pair.".to_owned());
                                }
                                0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)
                            } else {
                                first
                            };
                            let character = char::from_u32(code)
                                .ok_or_else(|| "Invalid JSON unicode code point.".to_owned())?;
                            output.push(character);
                        }
                        _ => {
                            return Err(format!(
                                "Invalid JSON escape sequence at byte {}.",
                                self.position
                            ));
                        }
                    }
                    segment_start = self.position;
                }
                _ if byte < 0x20 => {
                    return Err("Invalid control character in glTF JSON string.".to_owned());
                }
                _ => {}
            }
        }
    }

    fn parse_array(&mut self) -> Result<Json, String> {
        if self.depth >= 128 {
            return Err("Invalid JSON: nesting is too deep.".to_owned());
        }
        self.depth += 1;
        self.expect(b'[')?;
        self.skip_whitespace();
        let mut values = Vec::new();
        if self.peek() == Some(b']') {
            self.position += 1;
            self.depth -= 1;
            return Ok(Json::Array(values));
        }
        loop {
            values.push(self.parse_value()?);
            self.skip_whitespace();
            match self.bump()? {
                b',' => {}
                b']' => break,
                _ => {
                    return Err(format!(
                        "Invalid JSON: expected ',' or ']' at byte {}.",
                        self.position
                    ));
                }
            }
        }
        self.depth -= 1;
        Ok(Json::Array(values))
    }

    fn parse_object(&mut self) -> Result<Json, String> {
        if self.depth >= 128 {
            return Err("Invalid JSON: nesting is too deep.".to_owned());
        }
        self.depth += 1;
        self.expect(b'{')?;
        self.skip_whitespace();
        let mut values = HashMap::new();
        if self.peek() == Some(b'}') {
            self.position += 1;
            self.depth -= 1;
            return Ok(Json::Object(values));
        }
        loop {
            self.skip_whitespace();
            let key = self.parse_string()?;
            self.skip_whitespace();
            self.expect(b':')?;
            let value = self.parse_value()?;
            values.insert(key, value);
            self.skip_whitespace();
            match self.bump()? {
                b',' => {}
                b'}' => break,
                _ => {
                    return Err(format!(
                        "Invalid JSON: expected ',' or '}}' at byte {}.",
                        self.position
                    ));
                }
            }
        }
        self.depth -= 1;
        Ok(Json::Object(values))
    }
}
