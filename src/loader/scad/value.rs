//! Values of the OpenSCAD language and their operators.

use super::syntax::{Function, Op};
use super::{Scope, MAX_LIST};
use glam::DVec3;
use std::rc::Rc;

#[derive(Clone)]
pub enum Value {
    Undef,
    Bool(bool),
    Number(f64),
    Text(Rc<str>),
    List(Rc<[Value]>),
    /// Start, step, and end.
    Range(f64, f64, f64),
    Function(Rc<Function>, Rc<Scope>),
}

impl Value {
    pub fn is_true(&self) -> bool {
        match self {
            Self::Undef => false,
            Self::Bool(value) => *value,
            Self::Number(value) => *value != 0.0,
            Self::Text(text) => !text.is_empty(),
            Self::List(list) => !list.is_empty(),
            Self::Range(..) | Self::Function(..) => true,
        }
    }

    pub fn number(&self) -> Option<f64> {
        match self {
            Self::Number(value) => Some(*value),
            _ => None,
        }
    }

    pub fn list(&self) -> &[Value] {
        match self {
            Self::List(list) => list,
            _ => &[],
        }
    }

    pub fn numbers(&self) -> Option<Vec<f64>> {
        match self {
            Self::List(list) => list.iter().map(Self::number).collect(),
            _ => None,
        }
    }

    /// A vector of up to three numbers with a default for missing ones; a
    /// single number is used for all of them.
    pub fn vector(&self, missing: Option<f64>) -> Option<DVec3> {
        match self {
            Self::Number(value) => Some(DVec3::splat(*value)),
            Self::List(list) => {
                let item = |index: usize| match list.get(index) {
                    Some(value) => value.number(),
                    None => missing,
                };
                Some(DVec3::new(item(0)?, item(1)?, item(2)?)).filter(|v| v.is_finite())
            }
            _ => None,
        }
    }

    /// The number of iterations of a loop over this value.
    pub fn count(&self) -> Result<usize, String> {
        Ok(match self {
            Self::Undef => 0,
            Self::Text(text) => text.chars().count(),
            Self::List(list) => list.len(),
            Self::Range(start, step, end) => {
                let steps = ((end - start) / step + 1.0e-9).floor();
                if *step == 0.0 || steps.is_nan() || steps < 0.0 {
                    0
                } else if steps >= MAX_LIST as f64 {
                    return Err("A range of the model is too long.".to_owned());
                } else {
                    steps as usize + 1
                }
            }
            _ => 1,
        })
    }

    pub fn nth(&self, index: usize) -> Self {
        match self {
            Self::Text(text) => text
                .chars()
                .nth(index)
                .map_or(Self::Undef, |char| Self::Text(char.to_string().into())),
            Self::List(list) => list.get(index).cloned().unwrap_or(Self::Undef),
            Self::Range(start, step, _) => Self::Number(start + step * index as f64),
            value => value.clone(),
        }
    }

    /// The value of `self[index]`.
    pub fn item(&self, index: &Self) -> Self {
        let Some(index) = index.number().filter(|index| *index >= 0.0) else {
            return Self::Undef;
        };
        match (self, index as usize) {
            (Self::Text(_) | Self::List(_), index) => self.nth(index),
            (Self::Range(value, ..), 0)
            | (Self::Range(_, value, _), 1)
            | (Self::Range(.., value), 2) => Self::Number(*value),
            _ => Self::Undef,
        }
    }

    pub fn negated(&self) -> Self {
        match self {
            Self::Number(value) => Self::Number(-value),
            Self::List(list) => Self::List(list.iter().map(Self::negated).collect()),
            _ => Self::Undef,
        }
    }

    pub fn equals(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Undef, Self::Undef) => true,
            (Self::Bool(a), Self::Bool(b)) => a == b,
            (Self::Number(a), Self::Number(b)) => a == b,
            (Self::Text(a), Self::Text(b)) => a == b,
            (Self::List(a), Self::List(b)) => {
                a.len() == b.len() && a.iter().zip(b.iter()).all(|(a, b)| a.equals(b))
            }
            (Self::Range(a, b, c), Self::Range(d, e, f)) => a == d && b == e && c == f,
            _ => false,
        }
    }

    /// The text that `str()` returns.
    pub fn text(&self) -> String {
        match self {
            Self::Text(text) => text.to_string(),
            value => value.quoted(),
        }
    }

    fn quoted(&self) -> String {
        match self {
            Self::Undef => "undef".to_owned(),
            Self::Bool(value) => value.to_string(),
            Self::Number(value) => format_number(*value),
            Self::Text(text) => format!("\"{text}\""),
            Self::List(list) => {
                let items: Vec<String> = list.iter().map(Self::quoted).collect();
                format!("[{}]", items.join(", "))
            }
            Self::Range(start, step, end) => {
                let [start, step, end] = [start, step, end].map(|value| format_number(*value));
                format!("[{start} : {step} : {end}]")
            }
            Self::Function(..) => "function".to_owned(),
        }
    }
}

/// Six significant digits, like `%g` in C.
fn format_number(value: f64) -> String {
    if value == 0.0 {
        return "0".to_owned();
    }
    if !value.is_finite() {
        return if value.is_nan() {
            "nan"
        } else if value > 0.0 {
            "inf"
        } else {
            "-inf"
        }
        .to_owned();
    }
    let scientific = format!("{value:.5e}");
    let (digits, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let trim = |text: &str| {
        if text.contains('.') {
            text.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            text.to_owned()
        }
    };
    if (-5..6).contains(&exponent) {
        let decimals = usize::try_from(5 - exponent).unwrap_or(0);
        trim(&format!("{value:.decimals$}"))
    } else {
        let sign = if exponent < 0 { '-' } else { '+' };
        format!("{}e{sign}{}", trim(digits), exponent.abs())
    }
}

pub fn binary(op: Op, left: &Value, right: &Value) -> Value {
    use Value::{Bool, List, Number, Text, Undef};
    match (op, left, right) {
        (Op::Equal, a, b) => Bool(a.equals(b)),
        (Op::NotEqual, a, b) => Bool(!a.equals(b)),
        (Op::Less | Op::LessEq | Op::Greater | Op::GreaterEq, a, b) => {
            let order = match (a, b) {
                (Number(a), Number(b)) => a.partial_cmp(b),
                (Text(a), Text(b)) => Some(a.cmp(b)),
                (Bool(a), Bool(b)) => Some(a.cmp(b)),
                _ => return Undef,
            };
            Bool(order.is_some_and(|order| match op {
                Op::Less => order.is_lt(),
                Op::LessEq => order.is_le(),
                Op::Greater => order.is_gt(),
                _ => order.is_ge(),
            }))
        }
        (Op::Add, Number(a), Number(b)) => Number(a + b),
        (Op::Sub, Number(a), Number(b)) => Number(a - b),
        (Op::Mul, Number(a), Number(b)) => Number(a * b),
        (Op::Div, Number(a), Number(b)) => Number(a / b),
        (Op::Mod, Number(a), Number(b)) => Number(a % b),
        (Op::Pow, Number(a), Number(b)) => Number(a.powf(*b)),
        (Op::Add | Op::Sub, List(a), List(b)) => List(
            a.iter()
                .zip(b.iter())
                .map(|(a, b)| binary(op, a, b))
                .collect(),
        ),
        (Op::Mul, List(list), Number(_)) => {
            List(list.iter().map(|item| binary(op, item, right)).collect())
        }
        (Op::Mul, Number(_), List(list)) => {
            List(list.iter().map(|item| binary(op, left, item)).collect())
        }
        (Op::Div, List(list), Number(_)) => {
            List(list.iter().map(|item| binary(op, item, right)).collect())
        }
        (Op::Div, Number(_), List(list)) => {
            List(list.iter().map(|item| binary(op, left, item)).collect())
        }
        (Op::Mul, List(a), List(b)) => product(a, b),
        _ => Undef,
    }
}

/// The product of vectors and matrices.
fn product(a: &[Value], b: &[Value]) -> Value {
    let is_matrix = |list: &[Value]| matches!(list.first(), Some(Value::List(_)));
    if is_matrix(a) {
        return Value::List(
            a.iter()
                .map(|row| binary(Op::Mul, row, &Value::List(b.into())))
                .collect(),
        );
    }
    if a.len() != b.len() || a.is_empty() {
        return Value::Undef;
    }
    // A row times a matrix is the sum of its scaled rows.
    let mut terms = a.iter().zip(b).map(|(a, b)| binary(Op::Mul, a, b));
    let first = terms.next().unwrap_or(Value::Undef);
    terms.fold(first, |sum, term| binary(Op::Add, &sum, &term))
}
