//! Built-in functions of the OpenSCAD language.

use super::value::Value;
use super::{solid, Interpreter, MAX_LIST};

impl Interpreter {
    pub(super) fn builtin(&mut self, name: &str, args: &[Value]) -> Result<Value, String> {
        let first = args.first().unwrap_or(&Value::Undef);
        let second = args.get(1).unwrap_or(&Value::Undef);
        let math = |function: fn(f64) -> f64| {
            first
                .number()
                .map_or(Value::Undef, |value| Value::Number(function(value)))
        };
        let math2 = |function: fn(f64, f64) -> f64| match (first.number(), second.number()) {
            (Some(a), Some(b)) => Value::Number(function(a, b)),
            _ => Value::Undef,
        };
        Ok(match name {
            "abs" => math(f64::abs),
            "sign" => math(|value| if value == 0.0 { 0.0 } else { value.signum() }),
            "sin" => math(|value| solid::cos_sin(value).1),
            "cos" => math(|value| solid::cos_sin(value).0),
            "tan" => math(|value| {
                let (cos, sin) = solid::cos_sin(value);
                sin / cos
            }),
            "asin" => math(|value| value.asin().to_degrees()),
            "acos" => math(|value| value.acos().to_degrees()),
            "atan" => math(|value| value.atan().to_degrees()),
            "atan2" => math2(|y, x| y.atan2(x).to_degrees()),
            "floor" => math(f64::floor),
            "ceil" => math(f64::ceil),
            "round" => math(f64::round),
            "sqrt" => math(f64::sqrt),
            "exp" => math(f64::exp),
            "ln" => math(f64::ln),
            "log" if args.len() > 1 => math2(|base, value| value.ln() / base.ln()),
            "log" => math(f64::log10),
            "pow" => math2(f64::powf),
            "min" | "max" => {
                let values = if args.len() == 1 { first.list() } else { args };
                let numbers = values.iter().map(Value::number);
                let pick = if name == "min" { f64::min } else { f64::max };
                numbers
                    .collect::<Option<Vec<f64>>>()
                    .and_then(|numbers| numbers.into_iter().reduce(pick))
                    .map_or(Value::Undef, Value::Number)
            }
            "norm" => first.numbers().map_or(Value::Undef, |values| {
                Value::Number(values.iter().map(|value| value * value).sum::<f64>().sqrt())
            }),
            "cross" => match (first.numbers().as_deref(), second.numbers().as_deref()) {
                (Some(&[a, b]), Some(&[c, d])) => Value::Number(a * d - b * c),
                (Some(&[a, b, c]), Some(&[d, e, f])) => Value::List(
                    [b * f - c * e, c * d - a * f, a * e - b * d]
                        .into_iter()
                        .map(Value::Number)
                        .collect(),
                ),
                _ => Value::Undef,
            },
            "len" => match first {
                Value::Text(_) | Value::List(_) => Value::Number(first.count()? as f64),
                _ => Value::Undef,
            },
            "str" => {
                let text: String = args.iter().map(Value::text).collect();
                if text.len() > MAX_LIST {
                    return Err("A text of the model is too long.".to_owned());
                }
                Value::Text(text.into())
            }
            "chr" => {
                let mut text = String::new();
                for value in args {
                    for index in 0..value.count()? {
                        let code = value.nth(index).number().unwrap_or(0.0);
                        text.extend(char::from_u32(code as u32).filter(|char| *char != '\0'));
                    }
                }
                Value::Text(text.into())
            }
            "ord" => match first {
                Value::Text(text) => text.chars().next().map_or(Value::Undef, |char| {
                    Value::Number(f64::from(u32::from(char)))
                }),
                _ => Value::Undef,
            },
            "concat" => {
                let mut joined = Vec::new();
                for value in args {
                    match value {
                        Value::List(items) => joined.extend(items.iter().cloned()),
                        value => joined.push(value.clone()),
                    }
                }
                if joined.len() > MAX_LIST {
                    return Err("A list of the model is too long.".to_owned());
                }
                list(joined)
            }
            "lookup" => lookup(first, second),
            "search" => search(first, second, args.get(2), args.get(3)),
            "rands" => {
                let (Some(min), Some(max)) = (first.number(), second.number()) else {
                    return Ok(Value::Undef);
                };
                let count = args.get(2).and_then(Value::number).unwrap_or(0.0);
                if count > MAX_LIST as f64 {
                    return Err("A list of the model is too long.".to_owned());
                }
                if let Some(seed) = args.get(3).and_then(Value::number) {
                    self.random = seed.to_bits() ^ 0x9E37_79B9_7F4A_7C15;
                }
                list(
                    (0..count.max(0.0) as usize)
                        .map(|_| Value::Number(min + (max - min) * self.next_random()))
                        .collect(),
                )
            }
            "is_undef" => Value::Bool(matches!(first, Value::Undef)),
            "is_bool" => Value::Bool(matches!(first, Value::Bool(_))),
            "is_num" => Value::Bool(first.number().is_some_and(|value| !value.is_nan())),
            "is_string" => Value::Bool(matches!(first, Value::Text(_))),
            "is_list" => Value::Bool(matches!(first, Value::List(_))),
            "is_function" => Value::Bool(matches!(first, Value::Function(..))),
            "version" => list([2021.0, 1.0, 0.0].map(Value::Number).to_vec()),
            "version_num" => Value::Number(20_210_100.0),
            _ => {
                self.warn(format!(
                    "The function {name}() is not known or not supported."
                ));
                Value::Undef
            }
        })
    }

    /// A number from 0 to 1 (SplitMix64).
    fn next_random(&mut self) -> f64 {
        self.random = self.random.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut value = self.random;
        value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (value ^ (value >> 31)) as f64 / u64::MAX as f64
    }
}

/// Interpolates in a table of keys and values.
fn lookup(key: &Value, table: &Value) -> Value {
    let Some(key) = key.number() else {
        return Value::Undef;
    };
    let mut below: Option<(f64, f64)> = None;
    let mut above: Option<(f64, f64)> = None;
    for row in table.list() {
        let Some(&[k, v]) = row.numbers().as_deref() else {
            continue;
        };
        if k <= key && below.is_none_or(|(other, _)| k > other) {
            below = Some((k, v));
        }
        if k >= key && above.is_none_or(|(other, _)| k < other) {
            above = Some((k, v));
        }
    }
    match (below, above) {
        (Some((a, first)), Some((b, last))) if b > a => {
            Value::Number(first + (last - first) * (key - a) / (b - a))
        }
        (Some((_, value)), _) | (None, Some((_, value))) => Value::Number(value),
        _ => Value::Undef,
    }
}

fn search(needle: &Value, table: &Value, limit: Option<&Value>, column: Option<&Value>) -> Value {
    let limit = limit.and_then(Value::number).unwrap_or(1.0).max(0.0) as usize;
    let column = column.cloned().unwrap_or(Value::Number(0.0));
    let find = |needle: &Value| -> Vec<Value> {
        let count = table.count().unwrap_or(0);
        let mut found = Vec::new();
        for index in 0..count {
            let entry = table.nth(index);
            let entry = match entry {
                Value::List(_) => entry.item(&column),
                entry => entry,
            };
            if entry.equals(needle) {
                found.push(Value::Number(index as f64));
                if found.len() == limit {
                    break;
                }
            }
        }
        found
    };
    let needles = match needle {
        Value::Text(_) | Value::List(_) => needle.count().unwrap_or(0),
        needle => return list(find(needle)),
    };
    let mut result = Vec::new();
    for index in 0..needles {
        let mut found = find(&needle.nth(index));
        if limit != 1 {
            result.push(list(found));
        } else if let Some(found) = found.pop() {
            result.push(found);
        } else if matches!(needle, Value::List(_)) {
            result.push(list(Vec::new()));
        }
    }
    list(result)
}

fn list(items: Vec<Value>) -> Value {
    Value::List(items.into())
}
