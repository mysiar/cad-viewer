//! Lexer and parser of the OpenSCAD language.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::rc::Rc;

const MAX_INCLUDE_DEPTH: usize = 64;
const MAX_NESTING: usize = 2_000;

/// An interned identifier. Special variables (`$fn`) have the high bit set.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Name(u32);

impl Name {
    pub fn is_special(self) -> bool {
        self.0 >> 31 != 0
    }
}

#[derive(Default)]
pub struct Names {
    ids: HashMap<Rc<str>, Name>,
    texts: Vec<Rc<str>>,
}

impl Names {
    pub fn intern(&mut self, text: &str) -> Name {
        if let Some(&name) = self.ids.get(text) {
            return name;
        }
        let special = u32::from(text.starts_with('$')) << 31;
        let name = Name(self.texts.len() as u32 | special);
        let text: Rc<str> = text.into();
        self.texts.push(text.clone());
        self.ids.insert(text, name);
        name
    }

    pub fn text(&self, name: Name) -> Rc<str> {
        self.texts[(name.0 & (u32::MAX >> 1)) as usize].clone()
    }
}

pub type Args = Vec<(Option<Name>, Expr)>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Add,
    Sub,
    Mul,
    Div,
    Mod,
    Pow,
    Less,
    LessEq,
    Greater,
    GreaterEq,
    Equal,
    NotEqual,
    And,
    Or,
}

pub enum Expr {
    Undef,
    Bool(bool),
    Number(f64),
    Text(Rc<str>),
    Variable(Name),
    Vector(Vec<Element>),
    Range(Box<Expr>, Option<Box<Expr>>, Box<Expr>),
    Negate(Box<Expr>),
    Not(Box<Expr>),
    Binary(Op, Box<Expr>, Box<Expr>),
    Condition(Box<Expr>, Box<Expr>, Box<Expr>),
    Index(Box<Expr>, Box<Expr>),
    Member(Box<Expr>, Name),
    Call(Box<Expr>, Args),
    Let(Args, Box<Expr>),
    Assert(Args, Box<Expr>),
    Echo(Box<Expr>),
    Function(Rc<Function>),
}

/// An item of a vector, including list comprehensions.
pub enum Element {
    Value(Expr),
    Each(Box<Element>),
    For(Args, Box<Element>),
    /// `for (init; condition; update)`
    Loop(Args, Expr, Args, Box<Element>),
    If(Expr, Box<Element>, Option<Box<Element>>),
    Let(Args, Box<Element>),
    Many(Vec<Element>),
}

pub type Parameters = Vec<(Name, Option<Expr>)>;

pub struct Function {
    pub parameters: Parameters,
    pub body: Expr,
}

pub struct Module {
    pub parameters: Parameters,
    pub body: Rc<Block>,
}

/// A module instantiation such as `cube(10);`.
pub struct Item {
    pub name: Name,
    pub args: Args,
    pub children: Rc<Block>,
    pub otherwise: Option<Rc<Block>>,
    pub disabled: bool,
    pub root: bool,
}

#[derive(Default)]
pub struct Block {
    pub assignments: Vec<(Name, Expr)>,
    pub functions: HashMap<Name, Rc<Function>>,
    pub modules: HashMap<Name, Rc<Module>>,
    pub items: Vec<Item>,
    pub uses: Vec<PathBuf>,
}

impl Block {
    /// The last value assigned to a variable counts, at the first position.
    fn assign(&mut self, name: Name, value: Expr) {
        match self
            .assignments
            .iter_mut()
            .find(|(other, _)| *other == name)
        {
            Some((_, slot)) => *slot = value,
            None => self.assignments.push((name, value)),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Token {
    Number(f64),
    Text(Rc<str>),
    Word(Rc<str>),
    Symbol(&'static str),
    Include(String),
    Use(String),
    End,
}

const SYMBOLS: [&str; 32] = [
    "<=", ">=", "==", "!=", "&&", "||", "(", ")", "[", "]", "{", "}", ",", ";", ":", "?", "=", "+",
    "-", "*", "/", "%", "^", "<", ">", "!", "#", ".", "|", "&", "~", "@",
];

fn tokenize(source: &str) -> Result<Vec<(Token, usize)>, String> {
    let bytes = source.as_bytes();
    let mut tokens = Vec::new();
    let mut pos = 0;
    let mut line = 1;
    let is_word = |byte: u8| byte.is_ascii_alphanumeric() || byte == b'_';
    while let Some(&byte) = bytes.get(pos) {
        let rest = &source[pos..];
        if byte == b'\n' {
            line += 1;
            pos += 1;
        } else if byte.is_ascii_whitespace() {
            pos += 1;
        } else if rest.starts_with('\u{feff}') || rest.starts_with('\u{a0}') {
            pos += rest.chars().next().map_or(1, char::len_utf8);
        } else if rest.starts_with("//") {
            pos += rest.find('\n').unwrap_or(rest.len());
        } else if rest.starts_with("/*") {
            let len = rest
                .find("*/")
                .ok_or_else(|| format!("Line {line}: the comment is not closed."))?;
            line += rest[..len].matches('\n').count();
            pos += len + 2;
        } else if byte.is_ascii_digit()
            || (byte == b'.' && bytes.get(pos + 1).is_some_and(u8::is_ascii_digit))
        {
            let start = pos;
            let digits = |mut at: usize| {
                while bytes.get(at).is_some_and(u8::is_ascii_digit) {
                    at += 1;
                }
                at
            };
            if rest.starts_with("0x") && bytes.get(pos + 2).is_some_and(u8::is_ascii_hexdigit) {
                pos += 2;
                while bytes.get(pos).is_some_and(u8::is_ascii_hexdigit) {
                    pos += 1;
                }
                let value = u64::from_str_radix(&source[start + 2..pos], 16).unwrap_or(u64::MAX);
                tokens.push((Token::Number(value as f64), line));
                continue;
            }
            pos = digits(pos);
            if bytes.get(pos) == Some(&b'.') {
                pos = digits(pos + 1);
            }
            if matches!(bytes.get(pos), Some(b'e' | b'E')) {
                let sign = usize::from(matches!(bytes.get(pos + 1), Some(b'+' | b'-')));
                let end = digits(pos + 1 + sign);
                if end > pos + 1 + sign {
                    pos = end;
                }
            }
            if bytes.get(pos).copied().is_some_and(is_word) {
                // Names may start with a digit.
                while bytes.get(pos).copied().is_some_and(is_word) {
                    pos += 1;
                }
                tokens.push((Token::Word(source[start..pos].into()), line));
            } else {
                let value = source[start..pos]
                    .parse()
                    .map_err(|_| format!("Line {line}: invalid number."))?;
                tokens.push((Token::Number(value), line));
            }
        } else if is_word(byte) || byte == b'$' {
            let start = pos;
            pos += 1;
            while bytes.get(pos).copied().is_some_and(is_word) {
                pos += 1;
            }
            let word = &source[start..pos];
            let after = source[pos..].trim_start();
            if matches!(word, "include" | "use") && after.starts_with('<') {
                let end = after
                    .find('>')
                    .ok_or_else(|| format!("Line {line}: the file name is not closed."))?;
                let path = after[1..end].to_owned();
                pos = source.len() - after.len() + end + 1;
                tokens.push((
                    if word == "use" {
                        Token::Use(path)
                    } else {
                        Token::Include(path)
                    },
                    line,
                ));
            } else {
                tokens.push((Token::Word(word.into()), line));
            }
        } else if byte == b'"' {
            let start_line = line;
            let mut text = String::new();
            let mut chars = rest.char_indices().skip(1);
            let end = loop {
                let Some((offset, char)) = chars.next() else {
                    return Err(format!("Line {start_line}: the text is not closed."));
                };
                match char {
                    '"' => break offset + 1,
                    '\\' => match chars.next().map(|(_, char)| char) {
                        Some('n') => text.push('\n'),
                        Some('t') => text.push('\t'),
                        Some('r') => text.push('\r'),
                        Some(kind @ ('x' | 'u' | 'U')) => {
                            let len = match kind {
                                'x' => 2,
                                'u' => 4,
                                _ => 6,
                            };
                            let code: String =
                                chars.by_ref().take(len).map(|(_, char)| char).collect();
                            text.extend(
                                u32::from_str_radix(&code, 16).ok().and_then(char::from_u32),
                            );
                        }
                        Some(char) => text.push(char),
                        None => {}
                    },
                    char => {
                        line += usize::from(char == '\n');
                        text.push(char);
                    }
                }
            };
            pos += end;
            tokens.push((Token::Text(text.into()), start_line));
        } else if let Some(symbol) = SYMBOLS.iter().find(|symbol| rest.starts_with(**symbol)) {
            pos += symbol.len();
            tokens.push((Token::Symbol(symbol), line));
        } else {
            let char = rest.chars().next().unwrap_or_default();
            return Err(format!("Line {line}: unexpected character '{char}'."));
        }
    }
    tokens.push((Token::End, line));
    Ok(tokens)
}

/// Finds a file named in the source, relative to the file or in a library folder.
pub fn find_file(name: &str, folder: Option<&Path>) -> Option<PathBuf> {
    let mut folders: Vec<PathBuf> = folder.map(Path::to_path_buf).into_iter().collect();
    if let Some(paths) = std::env::var_os("OPENSCADPATH") {
        folders.extend(std::env::split_paths(&paths));
    }
    if let Some(home) = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")) {
        let home = PathBuf::from(home);
        folders.push(home.join(".local/share/OpenSCAD/libraries"));
        folders.push(home.join("Documents/OpenSCAD/libraries"));
    }
    folders.push(PathBuf::from("/usr/share/openscad/libraries"));
    folders
        .into_iter()
        .map(|folder| folder.join(name))
        .find(|path| path.is_file())
}

pub fn read_source(path: &Path) -> Result<String, String> {
    let bytes = std::fs::read(path)
        .map_err(|error| format!("Could not read {}: {error}", path.display()))?;
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}

pub fn parse(source: &str, folder: Option<&Path>, names: &mut Names) -> Result<Block, String> {
    let mut block = Block::default();
    parse_into(source, folder, names, &mut block, 0)?;
    Ok(block)
}

fn parse_into(
    source: &str,
    folder: Option<&Path>,
    names: &mut Names,
    block: &mut Block,
    include_depth: usize,
) -> Result<(), String> {
    if include_depth > MAX_INCLUDE_DEPTH {
        return Err("The files include each other.".to_owned());
    }
    let mut parser = Parser {
        tokens: tokenize(source)?,
        pos: 0,
        folder,
        names,
        include_depth,
        nesting: 0,
    };
    while *parser.peek() != Token::End {
        parser.statement(block)?;
    }
    Ok(())
}

struct Parser<'a> {
    tokens: Vec<(Token, usize)>,
    pos: usize,
    folder: Option<&'a Path>,
    names: &'a mut Names,
    include_depth: usize,
    nesting: usize,
}

impl Parser<'_> {
    fn peek(&self) -> &Token {
        self.peek_at(0)
    }

    fn peek_at(&self, offset: usize) -> &Token {
        self.tokens
            .get(self.pos + offset)
            .map_or(&Token::End, |(token, _)| token)
    }

    fn next(&mut self) -> Token {
        let token = self.peek().clone();
        self.pos += 1;
        token
    }

    fn error<T>(&self, message: &str) -> Result<T, String> {
        let (token, line) = &self.tokens[self.pos.min(self.tokens.len() - 1)];
        let found = match token {
            Token::Number(value) => value.to_string(),
            Token::Text(text) => format!("\"{text}\""),
            Token::Word(word) => word.to_string(),
            Token::Symbol(symbol) => (*symbol).to_owned(),
            Token::Include(_) => "include".to_owned(),
            Token::Use(_) => "use".to_owned(),
            Token::End => "the end of the file".to_owned(),
        };
        Err(format!("Line {line}: {message}, found {found}."))
    }

    fn accept(&mut self, symbol: &str) -> bool {
        let found = matches!(self.peek(), Token::Symbol(other) if *other == symbol);
        self.pos += usize::from(found);
        found
    }

    fn expect(&mut self, symbol: &str) -> Result<(), String> {
        if self.accept(symbol) {
            Ok(())
        } else {
            self.error(&format!("expected '{symbol}'"))
        }
    }

    fn accept_word(&mut self, word: &str) -> bool {
        let found = self.is_word(word);
        self.pos += usize::from(found);
        found
    }

    fn is_word(&self, word: &str) -> bool {
        matches!(self.peek(), Token::Word(other) if **other == *word)
    }

    fn name(&mut self) -> Result<Name, String> {
        if let Token::Word(word) = self.peek().clone() {
            self.pos += 1;
            Ok(self.names.intern(&word))
        } else {
            self.error("expected a name")
        }
    }

    /// Limits recursion, so that hostile files cannot overflow the stack.
    fn nested<T>(
        &mut self,
        parse: impl FnOnce(&mut Self) -> Result<T, String>,
    ) -> Result<T, String> {
        self.nesting += 1;
        if self.nesting > MAX_NESTING {
            return self.error("the file is nested too deeply");
        }
        let result = parse(self);
        self.nesting -= 1;
        result
    }

    fn statement(&mut self, block: &mut Block) -> Result<(), String> {
        self.nested(|parser| parser.statement_inner(block))
    }

    fn statement_inner(&mut self, block: &mut Block) -> Result<(), String> {
        if self.accept(";") {
            return Ok(());
        }
        match self.peek().clone() {
            Token::Include(name) => {
                self.pos += 1;
                let path = self.resolve(&name)?;
                let source = read_source(&path)?;
                return parse_into(
                    &source,
                    path.parent(),
                    self.names,
                    block,
                    self.include_depth + 1,
                )
                .map_err(|error| format!("{name}: {error}"));
            }
            Token::Use(name) => {
                self.pos += 1;
                let lower = name.to_ascii_lowercase();
                // Fonts can be loaded this way as well.
                if !lower.ends_with(".ttf") && !lower.ends_with(".otf") {
                    let path = self.resolve(&name)?;
                    block.uses.push(path);
                }
                return Ok(());
            }
            Token::Word(word) => match (&*word, self.peek_at(1)) {
                ("module", Token::Word(_)) => {
                    self.pos += 1;
                    let name = self.name()?;
                    let parameters = self.parameters()?;
                    let body = Rc::new(self.children()?);
                    block
                        .modules
                        .insert(name, Rc::new(Module { parameters, body }));
                    return Ok(());
                }
                ("function", Token::Word(_)) => {
                    self.pos += 1;
                    let name = self.name()?;
                    let parameters = self.parameters()?;
                    self.expect("=")?;
                    let body = self.expression()?;
                    self.expect(";")?;
                    block
                        .functions
                        .insert(name, Rc::new(Function { parameters, body }));
                    return Ok(());
                }
                (_, Token::Symbol("=")) => {
                    let name = self.name()?;
                    self.pos += 1;
                    let value = self.expression()?;
                    self.expect(";")?;
                    block.assign(name, value);
                    return Ok(());
                }
                _ => {}
            },
            _ => {}
        }
        let item = self.item()?;
        block.items.push(item);
        Ok(())
    }

    fn resolve(&self, name: &str) -> Result<PathBuf, String> {
        find_file(name, self.folder)
            .ok_or_else(|| format!("The file {name} that the model uses was not found."))
    }

    /// The child statements after an instantiation: `;`, `{ ... }`, or one item.
    fn children(&mut self) -> Result<Block, String> {
        let mut block = Block::default();
        if self.accept("{") {
            while !self.accept("}") {
                if *self.peek() == Token::End {
                    return self.error("expected '}'");
                }
                self.statement(&mut block)?;
            }
        } else {
            self.statement(&mut block)?;
        }
        Ok(block)
    }

    fn item(&mut self) -> Result<Item, String> {
        let (mut disabled, mut root) = (false, false);
        loop {
            if self.accept("*") || self.accept("%") {
                disabled = true;
            } else if self.accept("!") {
                root = true;
            } else if !self.accept("#") {
                break;
            }
        }
        if matches!(self.peek(), Token::Symbol("{")) {
            return Ok(Item {
                name: self.names.intern("group"),
                args: Vec::new(),
                children: Rc::new(self.children()?),
                otherwise: None,
                disabled,
                root,
            });
        }
        let is_if = self.is_word("if");
        let name = self.name()?;
        self.expect("(")?;
        let args = self.args(")")?;
        let children = Rc::new(self.children()?);
        let otherwise = if is_if && self.accept_word("else") {
            Some(Rc::new(self.children()?))
        } else {
            None
        };
        Ok(Item {
            name,
            args,
            children,
            otherwise,
            disabled,
            root,
        })
    }

    fn parameters(&mut self) -> Result<Parameters, String> {
        self.expect("(")?;
        let mut parameters = Vec::new();
        while !self.accept(")") {
            let name = self.name()?;
            let default = if self.accept("=") {
                Some(self.expression()?)
            } else {
                None
            };
            parameters.push((name, default));
            if !self.accept(",") && !matches!(self.peek(), Token::Symbol(")")) {
                return self.error("expected ',' or ')'");
            }
        }
        Ok(parameters)
    }

    fn args(&mut self, end: &str) -> Result<Args, String> {
        let mut args = Vec::new();
        while !self.accept(end) {
            if self.accept(",") {
                continue;
            }
            let named = matches!(self.peek(), Token::Word(_))
                && matches!(self.peek_at(1), Token::Symbol("="));
            let name = if named {
                let name = self.name()?;
                self.pos += 1;
                Some(name)
            } else {
                None
            };
            args.push((name, self.expression()?));
            let done = matches!(self.peek(), Token::Symbol(symbol) if *symbol == end);
            if !done && !self.accept(",") {
                return self.error(&format!("expected ',' or '{end}'"));
            }
        }
        Ok(args)
    }

    fn expression(&mut self) -> Result<Expr, String> {
        self.nested(Self::expression_inner)
    }

    fn expression_inner(&mut self) -> Result<Expr, String> {
        if let Token::Word(word) = self.peek().clone() {
            if matches!(self.peek_at(1), Token::Symbol("(")) {
                match &*word {
                    "let" => {
                        self.pos += 2;
                        let args = self.args(")")?;
                        return Ok(Expr::Let(args, Box::new(self.expression()?)));
                    }
                    "assert" | "echo" => {
                        self.pos += 2;
                        let args = self.args(")")?;
                        let ends = matches!(
                            self.peek(),
                            Token::Symbol(")" | "]" | "}" | "," | ";" | ":") | Token::End
                        );
                        let body = Box::new(if ends {
                            Expr::Undef
                        } else {
                            self.expression()?
                        });
                        return Ok(if &*word == "assert" {
                            Expr::Assert(args, body)
                        } else {
                            Expr::Echo(body)
                        });
                    }
                    "function" => {
                        self.pos += 1;
                        let parameters = self.parameters()?;
                        let body = self.expression()?;
                        return Ok(Expr::Function(Rc::new(Function { parameters, body })));
                    }
                    _ => {}
                }
            }
        }
        let condition = self.binary(0)?;
        if self.accept("?") {
            let first = self.expression()?;
            self.expect(":")?;
            let second = self.expression()?;
            return Ok(Expr::Condition(
                Box::new(condition),
                Box::new(first),
                Box::new(second),
            ));
        }
        Ok(condition)
    }

    fn binary(&mut self, level: usize) -> Result<Expr, String> {
        const LEVELS: [&[(&str, Op)]; 6] = [
            &[("||", Op::Or)],
            &[("&&", Op::And)],
            &[("==", Op::Equal), ("!=", Op::NotEqual)],
            &[
                ("<=", Op::LessEq),
                (">=", Op::GreaterEq),
                ("<", Op::Less),
                (">", Op::Greater),
            ],
            &[("+", Op::Add), ("-", Op::Sub)],
            &[("*", Op::Mul), ("/", Op::Div), ("%", Op::Mod)],
        ];
        let Some(operators) = LEVELS.get(level) else {
            return self.unary();
        };
        let mut left = self.binary(level + 1)?;
        while let Some(&(_, op)) = operators.iter().find(|(symbol, _)| self.accept(symbol)) {
            let right = self.binary(level + 1)?;
            left = Expr::Binary(op, Box::new(left), Box::new(right));
        }
        Ok(left)
    }

    fn unary(&mut self) -> Result<Expr, String> {
        self.nested(|parser| {
            if parser.accept("-") {
                Ok(Expr::Negate(Box::new(parser.unary()?)))
            } else if parser.accept("!") {
                Ok(Expr::Not(Box::new(parser.unary()?)))
            } else if parser.accept("+") {
                parser.unary()
            } else {
                let base = parser.postfix()?;
                if parser.accept("^") {
                    let exponent = parser.unary()?;
                    return Ok(Expr::Binary(Op::Pow, Box::new(base), Box::new(exponent)));
                }
                Ok(base)
            }
        })
    }

    fn postfix(&mut self) -> Result<Expr, String> {
        let mut value = self.primary()?;
        loop {
            if self.accept("(") {
                value = Expr::Call(Box::new(value), self.args(")")?);
            } else if self.accept("[") {
                let index = self.expression()?;
                self.expect("]")?;
                value = Expr::Index(Box::new(value), Box::new(index));
            } else if matches!(self.peek(), Token::Symbol(".")) {
                self.pos += 1;
                value = Expr::Member(Box::new(value), self.name()?);
            } else {
                return Ok(value);
            }
        }
    }

    fn primary(&mut self) -> Result<Expr, String> {
        match self.next() {
            Token::Number(value) => Ok(Expr::Number(value)),
            Token::Text(text) => Ok(Expr::Text(text)),
            Token::Word(word) => Ok(match &*word {
                "true" => Expr::Bool(true),
                "false" => Expr::Bool(false),
                "undef" => Expr::Undef,
                word => Expr::Variable(self.names.intern(word)),
            }),
            Token::Symbol("(") => {
                let value = self.expression()?;
                self.expect(")")?;
                Ok(value)
            }
            Token::Symbol("[") => self.vector(),
            _ => {
                self.pos -= 1;
                self.error("expected a value")
            }
        }
    }

    fn vector(&mut self) -> Result<Expr, String> {
        let mut elements = Vec::new();
        while !self.accept("]") {
            if self.accept(",") {
                continue;
            }
            let element = self.element()?;
            if elements.is_empty() && self.accept(":") {
                let Element::Value(start) = element else {
                    return self.error("expected a range");
                };
                let second = self.expression()?;
                let range = if self.accept(":") {
                    let end = self.expression()?;
                    Expr::Range(Box::new(start), Some(Box::new(second)), Box::new(end))
                } else {
                    Expr::Range(Box::new(start), None, Box::new(second))
                };
                self.expect("]")?;
                return Ok(range);
            }
            elements.push(element);
            if !matches!(self.peek(), Token::Symbol("]")) && !self.accept(",") {
                return self.error("expected ',' or ']'");
            }
        }
        Ok(Expr::Vector(elements))
    }

    fn element(&mut self) -> Result<Element, String> {
        self.nested(Self::element_inner)
    }

    fn element_inner(&mut self) -> Result<Element, String> {
        if self.accept_word("each") {
            return Ok(Element::Each(Box::new(self.element()?)));
        }
        if self.accept_word("for") {
            self.expect("(")?;
            // `for (init; condition; update)` has semicolons.
            let mut depth = 0usize;
            let mut offset = 0;
            let is_loop = loop {
                match self.peek_at(offset) {
                    Token::Symbol("(" | "[") => depth += 1,
                    Token::Symbol(")" | "]") if depth == 0 => break false,
                    Token::Symbol(")" | "]") => depth -= 1,
                    Token::Symbol(";") if depth == 0 => break true,
                    Token::End => break false,
                    _ => {}
                }
                offset += 1;
            };
            if is_loop {
                let init = self.args(";")?;
                let condition = self.expression()?;
                self.expect(";")?;
                let update = self.args(")")?;
                let body = Box::new(self.element()?);
                return Ok(Element::Loop(init, condition, update, body));
            }
            let args = self.args(")")?;
            return Ok(Element::For(args, Box::new(self.element()?)));
        }
        if self.accept_word("if") {
            self.expect("(")?;
            let condition = self.expression()?;
            self.expect(")")?;
            let first = Box::new(self.element()?);
            let second = if self.accept_word("else") {
                Some(Box::new(self.element()?))
            } else {
                None
            };
            return Ok(Element::If(condition, first, second));
        }
        let start = self.pos;
        if self.accept_word("let") {
            self.expect("(")?;
            let args = self.args(")")?;
            let comprehension = ["for", "if", "each", "let"]
                .iter()
                .any(|word| self.is_word(word))
                || matches!(self.peek(), Token::Symbol("("));
            if comprehension {
                return Ok(Element::Let(args, Box::new(self.element()?)));
            }
            self.pos = start;
        }
        if matches!(self.peek(), Token::Symbol("("))
            && ["for", "if", "each"]
                .iter()
                .any(|word| matches!(self.peek_at(1), Token::Word(other) if **other == **word))
        {
            self.pos += 1;
            let mut elements = Vec::new();
            while !self.accept(")") {
                elements.push(self.element()?);
                if !self.accept(",") && !matches!(self.peek(), Token::Symbol(")")) {
                    return self.error("expected ')'");
                }
            }
            return Ok(Element::Many(elements));
        }
        Ok(Element::Value(self.expression()?))
    }
}
