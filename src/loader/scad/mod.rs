//! OpenSCAD models. A `.scad` file is a program, so it is interpreted, and the
//! resulting shapes are calculated.

mod functions;
pub(super) mod shape;
mod solid;
mod syntax;
mod value;

use crate::mesh::{MeshWelder, RawMesh};
use glam::{DAffine3, DMat3, DVec2, DVec3};
use i_overlay::core::overlay_rule::OverlayRule;
use shape::Shapes;
use solid::Solids;
use std::cell::{OnceCell, RefCell};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::time::{Duration, Instant};
use syntax::{Args, Block, Element, Expr, Function, Item, Module, Name, Names, Op, Parameters};
use value::Value;

const TIME_LIMIT: Duration = Duration::from_secs(60);
/// The memory is only used when a model needs it.
const STACK_SIZE: usize = 512 << 20;
const MAX_DEPTH: usize = 10_000;
const MAX_LIST: usize = 10_000_000;
const MAX_POLYGONS: usize = 5_000_000;
const MAX_FRAGMENTS: f64 = 10_000.0;

/// Returns the model and the first problem that may have left out a part of it.
pub fn parse(bytes: &[u8], folder: Option<&Path>) -> Result<(RawMesh, Option<String>), String> {
    let source = String::from_utf8_lossy(bytes);
    // Recursive models need more stack than the main thread has.
    std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(STACK_SIZE)
            .spawn_scoped(scope, || run(&source, folder))
            .map_err(|error| format!("Could not start the OpenSCAD interpreter: {error}"))?
            .join()
            .unwrap_or_else(|_| Err("The OpenSCAD interpreter failed.".to_owned()))
    })
}

fn run(source: &str, folder: Option<&Path>) -> Result<(RawMesh, Option<String>), String> {
    let mut names = Names::default();
    let block = Rc::new(syntax::parse(source, folder, &mut names)?);
    let mut interpreter = Interpreter {
        names,
        folder: folder.map(Path::to_path_buf),
        files: HashMap::new(),
        deadline: Instant::now() + TIME_LIMIT,
        steps: 0,
        depth: 0,
        random: 0x2545_F491_4F6C_DD1D,
        polygons: 0,
        root: None,
        warning: None,
    };
    let context = interpreter.enter_file(&block)?;
    let parts = interpreter.items(&block, &context)?;
    let geometry = match interpreter.root.take() {
        Some(root) => root,
        None => join(parts),
    };
    // Functions refer to the scope that they are defined in.
    context.scope.variables.borrow_mut().clear();
    let mesh = to_mesh(&geometry)?;
    if mesh.is_empty() {
        return Err(interpreter
            .warning
            .unwrap_or_else(|| "The OpenSCAD model is empty.".to_owned()));
    }
    Ok((mesh, interpreter.warning))
}

fn to_mesh(geometry: &Geometry) -> Result<RawMesh, String> {
    let mut welder = MeshWelder::new();
    for polygon in geometry.solids.iter().flat_map(|solid| &solid.polygons) {
        let points = &polygon.points;
        for index in 1..points.len() - 1 {
            welder.add_triangle([
                points[0].as_vec3(),
                points[index].as_vec3(),
                points[index + 1].as_vec3(),
            ])?;
        }
    }
    if geometry.solids.is_empty() {
        for shape in shape::merged(&geometry.shapes) {
            for triangle in shape::triangulate(&shape) {
                welder.add_triangle(triangle.map(|p| p.extend(0.0).as_vec3()))?;
            }
        }
    }
    Ok(welder.finish())
}

/// Solids and flat shapes; unions are calculated when they are needed.
#[derive(Clone, Default)]
struct Geometry {
    solids: Solids,
    shapes: Shapes,
}

fn join(parts: Vec<Geometry>) -> Geometry {
    let mut result = Geometry::default();
    for mut part in parts {
        result.solids.append(&mut part.solids);
        result.shapes.append(&mut part.shapes);
    }
    result
}

/// Variables of a block, function, or module, inside of the scope around it.
pub struct Scope {
    variables: RefCell<BTreeMap<Name, Value>>,
    block: Option<Rc<Block>>,
    /// Files whose functions and modules can be used.
    uses: OnceCell<Vec<Rc<Scope>>>,
    parent: Option<Rc<Scope>>,
    children: Option<Children>,
}

/// The child items of a module instantiation.
struct Children {
    block: Rc<Block>,
    scope: Rc<Scope>,
}

/// Special variables such as `$fn` are passed on to everything that is called.
struct Special {
    name: Name,
    value: Value,
    next: Option<Rc<Special>>,
}

#[derive(Clone)]
struct Context {
    scope: Rc<Scope>,
    special: Option<Rc<Special>>,
}

impl Context {
    fn nested(&self, block: Option<Rc<Block>>) -> Self {
        Self {
            scope: Rc::new(Scope {
                variables: RefCell::default(),
                block,
                uses: OnceCell::new(),
                parent: Some(self.scope.clone()),
                children: None,
            }),
            special: self.special.clone(),
        }
    }

    fn set(&mut self, name: Name, value: Value) {
        if name.is_special() {
            self.special = Some(Rc::new(Special {
                name,
                value,
                next: self.special.take(),
            }));
        } else {
            self.scope.variables.borrow_mut().insert(name, value);
        }
    }
}

/// Evaluated arguments of a call.
struct Arguments {
    positional: Vec<Value>,
    named: Vec<(Name, Value)>,
}

enum Outcome {
    Value(Value),
    /// A call in tail position, which does not need any stack.
    Call(Rc<Function>, Rc<Scope>, Arguments),
}

enum Callee {
    Function(Rc<Function>, Rc<Scope>),
    Builtin(Name),
}

struct Interpreter {
    names: Names,
    folder: Option<PathBuf>,
    files: HashMap<PathBuf, Rc<Scope>>,
    deadline: Instant,
    steps: u32,
    depth: usize,
    random: u64,
    /// The number of polygons that were created.
    polygons: usize,
    /// The part marked with `!`, which is shown alone.
    root: Option<Geometry>,
    /// The first problem that does not prevent showing the rest of the model.
    warning: Option<String>,
}

impl Interpreter {
    fn step(&mut self) -> Result<(), String> {
        self.steps = self.steps.wrapping_add(1);
        if self.steps.is_multiple_of(4096) {
            solid::check_time(self.deadline)?;
        }
        Ok(())
    }

    /// Limits the memory for the polygons of the model.
    fn reserve(&mut self, polygons: usize) -> Result<(), String> {
        self.polygons = self.polygons.saturating_add(polygons);
        if self.polygons > MAX_POLYGONS {
            return Err("The model has too many polygons.".to_owned());
        }
        Ok(())
    }

    fn warn(&mut self, message: String) {
        self.warning.get_or_insert(message);
    }

    /// Limits the recursion of functions and modules.
    fn deeper<T>(
        &mut self,
        work: impl FnOnce(&mut Self) -> Result<T, String>,
    ) -> Result<T, String> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err("The OpenSCAD model has an endless recursion.".to_owned());
        }
        let result = work(self);
        self.depth -= 1;
        result
    }

    // -----------------------------------------------------------------------
    // Scopes
    // -----------------------------------------------------------------------

    fn enter_file(&mut self, block: &Rc<Block>) -> Result<Context, String> {
        let mut context = Context {
            scope: Rc::new(Scope {
                variables: RefCell::default(),
                block: Some(block.clone()),
                uses: OnceCell::new(),
                parent: None,
                children: None,
            }),
            special: None,
        };
        for (name, value) in [("$fn", 0.0), ("$fa", 12.0), ("$fs", 2.0), ("$t", 0.0)] {
            let name = self.names.intern(name);
            context.set(name, Value::Number(value));
        }
        let preview = self.names.intern("$preview");
        context.set(preview, Value::Bool(false));
        let pi = self.names.intern("PI");
        context.set(pi, Value::Number(std::f64::consts::PI));

        let mut uses = Vec::new();
        for path in &block.uses {
            uses.push(self.use_file(path)?);
        }
        let _ = context.scope.uses.set(uses);
        self.assign(block, &mut context)?;
        Ok(context)
    }

    fn use_file(&mut self, path: &Path) -> Result<Rc<Scope>, String> {
        let path = path.canonicalize().unwrap_or_else(|_| path.to_path_buf());
        if let Some(scope) = self.files.get(&path) {
            return Ok(scope.clone());
        }
        self.deeper(|this| {
            let source = syntax::read_source(&path)?;
            let block = syntax::parse(&source, path.parent(), &mut this.names)
                .map_err(|error| format!("{}: {error}", path.display()))?;
            let block = Rc::new(block);
            // Files may use each other.
            let placeholder = Context {
                scope: Rc::new(Scope {
                    variables: RefCell::default(),
                    block: Some(block.clone()),
                    uses: OnceCell::new(),
                    parent: None,
                    children: None,
                }),
                special: None,
            };
            this.files.insert(path.clone(), placeholder.scope);
            let scope = this.enter_file(&block)?.scope;
            this.files.insert(path, scope.clone());
            Ok(scope)
        })
    }

    /// Evaluates the assignments of a block.
    fn assign(&mut self, block: &Block, context: &mut Context) -> Result<(), String> {
        for (name, value) in &block.assignments {
            let value = self.value(value, context)?;
            context.set(*name, value);
        }
        Ok(())
    }

    fn enter(&mut self, block: &Rc<Block>, context: &Context) -> Result<Context, String> {
        if block.assignments.is_empty() && block.functions.is_empty() && block.modules.is_empty() {
            return Ok(context.clone());
        }
        let mut context = context.nested(Some(block.clone()));
        self.assign(block, &mut context)?;
        Ok(context)
    }

    fn variable(&mut self, name: Name, context: &Context) -> Value {
        if name.is_special() {
            let mut special = context.special.as_ref();
            while let Some(entry) = special {
                if entry.name == name {
                    return entry.value.clone();
                }
                special = entry.next.as_ref();
            }
            if *self.names.text(name) == *"$children" {
                let children = children_of(&context.scope);
                let count = children.map_or(0, |children| children.block.items.len());
                return Value::Number(count as f64);
            }
            return Value::Undef;
        }
        let mut scope = Some(&context.scope);
        while let Some(current) = scope {
            if let Some(value) = current.variables.borrow().get(&name) {
                return value.clone();
            }
            scope = current.parent.as_ref();
        }
        Value::Undef
    }

    fn find_function(&self, name: Name, context: &Context) -> Option<Callee> {
        let mut scope = Some(&context.scope);
        while let Some(current) = scope {
            if let Some(Value::Function(function, scope)) = current.variables.borrow().get(&name) {
                return Some(Callee::Function(function.clone(), scope.clone()));
            }
            for origin in std::iter::once(current).chain(current.uses.get().into_iter().flatten()) {
                let function = origin.block.as_ref().and_then(|b| b.functions.get(&name));
                if let Some(function) = function {
                    return Some(Callee::Function(function.clone(), origin.clone()));
                }
            }
            scope = current.parent.as_ref();
        }
        None
    }

    fn find_module(&self, name: Name, context: &Context) -> Option<(Rc<Module>, Rc<Scope>)> {
        let mut scope = Some(&context.scope);
        while let Some(current) = scope {
            for origin in std::iter::once(current).chain(current.uses.get().into_iter().flatten()) {
                let module = origin.block.as_ref().and_then(|b| b.modules.get(&name));
                if let Some(module) = module {
                    return Some((module.clone(), origin.clone()));
                }
            }
            scope = current.parent.as_ref();
        }
        None
    }

    fn arguments(&mut self, args: &Args, context: &Context) -> Result<Arguments, String> {
        let mut result = Arguments {
            positional: Vec::new(),
            named: Vec::new(),
        };
        for (name, value) in args {
            let value = self.value(value, context)?;
            match name {
                Some(name) => result.named.push((*name, value)),
                None => result.positional.push(value),
            }
        }
        Ok(result)
    }

    /// Sets the parameters of a function or a module in a new scope.
    fn bind(
        &mut self,
        parameters: &Parameters,
        arguments: Arguments,
        context: &mut Context,
    ) -> Result<(), String> {
        let mut positional = arguments.positional.into_iter();
        for (name, default) in parameters {
            let named = arguments
                .named
                .iter()
                .rev()
                .find(|(other, _)| other == name);
            let value = match named {
                Some((_, value)) => value.clone(),
                None => match (positional.next(), default) {
                    (Some(value), _) => value,
                    (None, Some(default)) => self.value(default, context)?,
                    (None, None) => Value::Undef,
                },
            };
            context.set(*name, value);
        }
        for (name, value) in arguments.named {
            if name.is_special() && parameters.iter().all(|(other, _)| *other != name) {
                context.set(name, value);
            }
        }
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Expressions
    // -----------------------------------------------------------------------

    fn value(&mut self, expr: &Expr, context: &Context) -> Result<Value, String> {
        self.step()?;
        Ok(match expr {
            Expr::Undef => Value::Undef,
            Expr::Bool(value) => Value::Bool(*value),
            Expr::Number(value) => Value::Number(*value),
            Expr::Text(value) => Value::Text(value.clone()),
            Expr::Variable(name) => self.variable(*name, context),
            Expr::Vector(elements) => {
                let mut list = Vec::with_capacity(elements.len());
                for element in elements {
                    self.element(element, context, &mut list)?;
                }
                Value::List(list.into())
            }
            Expr::Range(start, step, end) => {
                let start = self.value(start, context)?;
                let step = step.as_ref().map(|step| self.value(step, context));
                let end = self.value(end, context)?;
                let (Some(mut start), Some(mut end)) = (start.number(), end.number()) else {
                    return Ok(Value::Undef);
                };
                let step = match step.transpose()? {
                    Some(step) => step.number().unwrap_or(f64::NAN),
                    None => {
                        if end < start {
                            std::mem::swap(&mut start, &mut end);
                        }
                        1.0
                    }
                };
                Value::Range(start, step, end)
            }
            Expr::Negate(value) => self.value(value, context)?.negated(),
            Expr::Not(value) => Value::Bool(!self.value(value, context)?.is_true()),
            Expr::Binary(op @ (Op::And | Op::Or), left, right) => {
                let left = self.value(left, context)?.is_true();
                Value::Bool(if left == (*op == Op::Or) {
                    left
                } else {
                    self.value(right, context)?.is_true()
                })
            }
            Expr::Binary(op, left, right) => {
                let left = self.value(left, context)?;
                let right = self.value(right, context)?;
                value::binary(*op, &left, &right)
            }
            Expr::Index(value, index) => {
                let value = self.value(value, context)?;
                value.item(&self.value(index, context)?)
            }
            Expr::Member(value, name) => {
                let value = self.value(value, context)?;
                let index = match (&*self.names.text(*name), &value) {
                    ("x", _) | ("begin", Value::Range(..)) => 0.0,
                    ("y", _) | ("step", Value::Range(..)) => 1.0,
                    ("z", _) | ("end", Value::Range(..)) => 2.0,
                    _ => return Ok(Value::Undef),
                };
                value.item(&Value::Number(index))
            }
            Expr::Function(function) => Value::Function(function.clone(), context.scope.clone()),
            Expr::Condition(..)
            | Expr::Call(..)
            | Expr::Let(..)
            | Expr::Assert(..)
            | Expr::Echo(..) => match self.tail(expr, context)? {
                Outcome::Value(value) => value,
                Outcome::Call(function, scope, arguments) => {
                    self.call(function, scope, arguments, context)?
                }
            },
        })
    }

    /// Evaluates an expression up to the function call that it ends with.
    fn tail(&mut self, expr: &Expr, context: &Context) -> Result<Outcome, String> {
        let mut expr = expr;
        let mut context = context.clone();
        loop {
            match expr {
                Expr::Condition(condition, first, second) => {
                    let condition = self.value(condition, &context)?.is_true();
                    expr = if condition { first } else { second };
                }
                Expr::Let(args, body) => {
                    context = context.nested(None);
                    self.set_all(args, &mut context)?;
                    expr = body;
                }
                Expr::Assert(args, body) => {
                    self.check(args, &context)?;
                    expr = body;
                }
                Expr::Echo(body) => expr = body,
                Expr::Call(callee, args) => {
                    let callee = match &**callee {
                        Expr::Variable(name) => self
                            .find_function(*name, &context)
                            .unwrap_or(Callee::Builtin(*name)),
                        callee => match self.value(callee, &context)? {
                            Value::Function(function, scope) => Callee::Function(function, scope),
                            _ => return Ok(Outcome::Value(Value::Undef)),
                        },
                    };
                    let arguments = self.arguments(args, &context)?;
                    return Ok(match callee {
                        Callee::Function(function, scope) => {
                            Outcome::Call(function, scope, arguments)
                        }
                        Callee::Builtin(name) => {
                            let name = self.names.text(name);
                            Outcome::Value(self.builtin(&name, &arguments.positional)?)
                        }
                    });
                }
                expr => return Ok(Outcome::Value(self.value(expr, &context)?)),
            }
        }
    }

    fn call(
        &mut self,
        function: Rc<Function>,
        scope: Rc<Scope>,
        arguments: Arguments,
        caller: &Context,
    ) -> Result<Value, String> {
        self.deeper(|this| {
            let (mut function, mut scope, mut arguments) = (function, scope, arguments);
            loop {
                this.step()?;
                let mut context = Context {
                    scope,
                    special: caller.special.clone(),
                }
                .nested(None);
                this.bind(&function.parameters, arguments, &mut context)?;
                match this.tail(&function.body, &context)? {
                    Outcome::Value(value) => return Ok(value),
                    Outcome::Call(next, next_scope, next_arguments) => {
                        (function, scope, arguments) = (next, next_scope, next_arguments);
                    }
                }
            }
        })
    }

    /// Sets variables one after another, each visible to the next one.
    fn set_all(&mut self, args: &Args, context: &mut Context) -> Result<(), String> {
        for (name, value) in args {
            let value = self.value(value, context)?;
            if let Some(name) = name {
                context.set(*name, value);
            }
        }
        Ok(())
    }

    fn check(&mut self, args: &Args, context: &Context) -> Result<(), String> {
        let arguments = self.arguments(args, context)?;
        let mut values = arguments
            .positional
            .into_iter()
            .chain(arguments.named.into_iter().map(|(_, value)| value));
        if values.next().is_some_and(|value| value.is_true()) {
            return Ok(());
        }
        Err(match values.next() {
            Some(message) => format!("The model reports: {}", message.text()),
            None => "An assertion of the model failed.".to_owned(),
        })
    }

    /// Calls `body` for all combinations of the values of the loop variables.
    fn each(
        &mut self,
        args: &[(Option<Name>, Expr)],
        context: &Context,
        body: &mut dyn FnMut(&mut Self, &Context) -> Result<(), String>,
    ) -> Result<(), String> {
        let Some(((name, values), rest)) = args.split_first() else {
            return body(self, context);
        };
        let values = self.value(values, context)?;
        for index in 0..values.count()? {
            self.step()?;
            let mut context = context.nested(None);
            if let Some(name) = name {
                context.set(*name, values.nth(index));
            }
            // The other variables can depend on this one.
            self.each(rest, &context, body)?;
        }
        Ok(())
    }

    fn element(
        &mut self,
        element: &Element,
        context: &Context,
        list: &mut Vec<Value>,
    ) -> Result<(), String> {
        if list.len() > MAX_LIST {
            return Err("A list of the model is too long.".to_owned());
        }
        match element {
            Element::Value(expr) => list.push(self.value(expr, context)?),
            Element::Each(element) => {
                let mut values = Vec::new();
                self.element(element, context, &mut values)?;
                for value in values {
                    if matches!(value, Value::List(_) | Value::Range(..) | Value::Text(_)) {
                        list.extend((0..value.count()?).map(|index| value.nth(index)));
                    } else if !matches!(value, Value::Undef) {
                        list.push(value);
                    }
                }
            }
            Element::For(args, body) => {
                self.each(args, context, &mut |this, context| {
                    this.element(body, context, list)
                })?;
            }
            Element::Loop(init, condition, update, body) => {
                let mut context = context.nested(None);
                self.set_all(init, &mut context)?;
                while self.value(condition, &context)?.is_true() {
                    self.element(body, &context, list)?;
                    let arguments = self.arguments(update, &context)?;
                    let mut next = context.nested(None);
                    // Keep the chain of scopes short.
                    if let Some(parent) = context.scope.parent.clone() {
                        next = Context {
                            scope: parent,
                            special: context.special.clone(),
                        }
                        .nested(None);
                        *next.scope.variables.borrow_mut() =
                            context.scope.variables.borrow().clone();
                    }
                    for (name, value) in arguments.named {
                        next.set(name, value);
                    }
                    context = next;
                }
            }
            Element::If(condition, first, second) => {
                if self.value(condition, context)?.is_true() {
                    self.element(first, context, list)?;
                } else if let Some(second) = second {
                    self.element(second, context, list)?;
                }
            }
            Element::Let(args, body) => {
                let mut context = context.nested(None);
                self.set_all(args, &mut context)?;
                self.element(body, &context, list)?;
            }
            Element::Many(elements) => {
                for element in elements {
                    self.element(element, context, list)?;
                }
            }
        }
        Ok(())
    }

    // -----------------------------------------------------------------------
    // Modules
    // -----------------------------------------------------------------------

    /// The geometry of every item of a block that creates any.
    fn items(&mut self, block: &Rc<Block>, context: &Context) -> Result<Vec<Geometry>, String> {
        let mut parts = Vec::new();
        for item in &block.items {
            parts.extend(self.item(item, context)?);
        }
        Ok(parts)
    }

    fn block(&mut self, block: &Rc<Block>, context: &Context) -> Result<Vec<Geometry>, String> {
        let context = self.enter(block, context)?;
        self.items(block, &context)
    }

    fn item(&mut self, item: &Item, context: &Context) -> Result<Option<Geometry>, String> {
        if item.disabled {
            return Ok(None);
        }
        self.step()?;
        let geometry = self.deeper(|this| this.instantiate(item, context))?;
        if item.root && self.root.is_none() {
            self.root.clone_from(&geometry);
        }
        Ok(geometry)
    }

    fn instantiate(&mut self, item: &Item, context: &Context) -> Result<Option<Geometry>, String> {
        let name = self.names.text(item.name);
        match &*name {
            "for" | "intersection_for" => {
                let mut parts = Vec::new();
                self.each(&item.args, context, &mut |this, context| {
                    parts.push(join(this.block(&item.children, context)?));
                    Ok(())
                })?;
                return if &*name == "for" {
                    Ok(Some(join(parts)))
                } else {
                    self.intersection(parts).map(Some)
                };
            }
            "if" => {
                let arguments = self.arguments(&item.args, context)?;
                let condition = arguments.positional.first().is_some_and(Value::is_true);
                let block = if condition {
                    Some(&item.children)
                } else {
                    item.otherwise.as_ref()
                };
                let parts = block.map(|block| self.block(block, context));
                return Ok(Some(join(parts.transpose()?.unwrap_or_default())));
            }
            "let" | "assign" => {
                let mut context = context.nested(None);
                self.set_all(&item.args, &mut context)?;
                return Ok(Some(join(self.block(&item.children, &context)?)));
            }
            "assert" => {
                self.check(&item.args, context)?;
                let parts = self.block(&item.children, context)?;
                return Ok((!parts.is_empty()).then(|| join(parts)));
            }
            "echo" => {
                let parts = self.block(&item.children, context)?;
                return Ok((!parts.is_empty()).then(|| join(parts)));
            }
            _ => {}
        }

        let mut arguments = self.arguments(&item.args, context)?;
        if let Some((module, scope)) = self.find_module(item.name, context) {
            let mut inner = Context {
                scope,
                special: context.special.clone(),
            }
            .nested(Some(module.body.clone()));
            if let Some(scope) = Rc::get_mut(&mut inner.scope) {
                scope.children = Some(Children {
                    block: item.children.clone(),
                    scope: context.scope.clone(),
                });
            }
            self.bind(&module.parameters, arguments, &mut inner)?;
            self.assign(&module.body, &mut inner)?;
            return Ok(Some(join(self.items(&module.body, &inner)?)));
        }

        if &*name == "children" || &*name == "child" {
            let selection = match arguments.positional.pop() {
                None if &*name == "child" => Value::Number(0.0),
                None => Value::Range(0.0, 1.0, f64::from(u32::MAX)),
                Some(selection) => selection,
            };
            let Some(children) = children_of(&context.scope) else {
                return Ok(None);
            };
            let block = children.block.clone();
            let context = Context {
                scope: children.scope.clone(),
                special: context.special.clone(),
            };
            return self.children(&block, &context, &selection).map(Some);
        }

        let mut settings = context.clone();
        for (name, value) in &arguments.named {
            if name.is_special() {
                settings.set(*name, value.clone());
            }
        }
        let parameters = self.named_parameters(&name, arguments);
        let children = self.block(&item.children, &settings)?;
        self.build(&name, &parameters, children, &settings)
    }

    fn children(
        &mut self,
        block: &Rc<Block>,
        context: &Context,
        selection: &Value,
    ) -> Result<Geometry, String> {
        let context = self.enter(block, context)?;
        let all = matches!(selection, Value::Range(start, step, end)
            if *start == 0.0 && *step == 1.0 && *end >= block.items.len() as f64 - 1.0);
        let mut parts = Vec::new();
        if all {
            parts = self.items(block, &context)?;
        } else {
            for index in 0..selection.count()? {
                let index = selection.nth(index).number().unwrap_or(-1.0);
                let item = (index >= 0.0).then(|| block.items.get(index as usize));
                if let Some(item) = item.flatten() {
                    parts.extend(self.item(item, &context)?);
                }
            }
        }
        Ok(join(parts))
    }

    /// Pairs the arguments of a built-in module with its parameter names.
    fn named_parameters(&self, module: &str, arguments: Arguments) -> HashMap<Rc<str>, Value> {
        let order: &[&str] = match module {
            "cube" | "square" => &["size", "center"],
            "sphere" | "circle" => &["r"],
            "cylinder" => &["h", "r1", "r2", "center"],
            "polyhedron" => &["points", "faces", "convexity"],
            "polygon" => &["points", "paths", "convexity"],
            "translate" | "scale" | "mirror" => &["v"],
            "rotate" => &["a", "v"],
            "multmatrix" => &["m"],
            "resize" => &["newsize", "auto"],
            "linear_extrude" => &["height", "center", "convexity", "twist", "slices", "scale"],
            "rotate_extrude" => &["angle", "convexity"],
            "offset" => &["r", "delta", "chamfer"],
            "text" => &["text", "size", "font"],
            "import" => &["file", "convexity", "layer"],
            "projection" => &["cut"],
            "surface" => &["file", "center", "convexity"],
            _ => &[],
        };
        let mut parameters: HashMap<Rc<str>, Value> = order
            .iter()
            .zip(arguments.positional)
            .map(|(name, value)| ((*name).into(), value))
            .collect();
        for (name, value) in arguments.named {
            parameters.insert(self.names.text(name), value);
        }
        parameters
    }

    /// The number of sides of a circle.
    fn fragments(&mut self, radius: f64, context: &Context) -> usize {
        let [count, angle, size] = ["$fn", "$fa", "$fs"].map(|name| {
            let name = self.names.intern(name);
            self.variable(name, context).number().unwrap_or(0.0)
        });
        if radius < 1.0e-6 || !radius.is_finite() {
            return 3;
        }
        let fragments = if count > 0.0 {
            count.floor().max(3.0)
        } else {
            let by_angle = 360.0 / angle.max(0.01);
            let by_size = radius * std::f64::consts::TAU / size.max(0.01);
            by_angle.min(by_size).max(5.0).ceil()
        };
        fragments.min(MAX_FRAGMENTS) as usize
    }

    fn build(
        &mut self,
        name: &str,
        parameters: &HashMap<Rc<str>, Value>,
        children: Vec<Geometry>,
        context: &Context,
    ) -> Result<Option<Geometry>, String> {
        let get = |name: &str| parameters.get(name).unwrap_or(&Value::Undef);
        let number = |name: &str| get(name).number();
        let flag = |name: &str| get(name).is_true();
        let radius =
            |name: &str, diameter: &str| number(diameter).map(|value| value / 2.0).or(number(name));
        let solid = |solid: Option<Rc<solid::Solid>>| {
            Ok(Some(Geometry {
                solids: solid.into_iter().collect(),
                shapes: Vec::new(),
            }))
        };
        let flat = |shapes: Shapes| {
            Ok(Some(Geometry {
                solids: Vec::new(),
                shapes,
            }))
        };
        // A few loops can create millions of shapes.
        self.reserve(1)?;
        match name {
            "cube" => {
                let size = match get("size") {
                    Value::Undef => DVec3::ONE,
                    size => size.vector(None).unwrap_or(DVec3::ONE),
                };
                solid(solid::cuboid(size, flag("center")))
            }
            "sphere" => {
                let radius = radius("r", "d").unwrap_or(1.0);
                let fragments = self.fragments(radius, context);
                self.reserve(fragments * fragments / 2)?;
                solid(solid::sphere(radius, fragments))
            }
            "cylinder" => {
                let both = radius("r", "d");
                let bottom = radius("r1", "d1").or(both).unwrap_or(1.0);
                let top = radius("r2", "d2").or(both).unwrap_or(1.0);
                let fragments = self.fragments(bottom.max(top), context);
                let height = number("h").unwrap_or(1.0);
                self.reserve(fragments)?;
                solid(solid::cylinder(
                    height,
                    bottom,
                    top,
                    flag("center"),
                    fragments,
                ))
            }
            "polyhedron" => {
                let points: Vec<Option<DVec3>> = get("points")
                    .list()
                    .iter()
                    .map(|point| point.vector(Some(0.0)))
                    .collect();
                let faces = match get("faces") {
                    Value::Undef => get("triangles"),
                    faces => faces,
                };
                let mut corners = Vec::new();
                for face in faces.list() {
                    let face: Option<Vec<DVec3>> = face
                        .list()
                        .iter()
                        .rev()
                        .map(|index| *points.get(index.number()? as usize)?)
                        .collect();
                    corners.push(face.ok_or("polyhedron() has an invalid face.")?);
                }
                solid(solid::Solid::from_faces(corners))
            }
            "square" => {
                let size = get("size").vector(Some(0.0)).unwrap_or(DVec3::ONE);
                let size = if size.x > 0.0 && size.y > 0.0 {
                    size
                } else {
                    return flat(Vec::new());
                };
                let start = if flag("center") {
                    -size / 2.0
                } else {
                    DVec3::ZERO
                };
                let end = start + size;
                flat(vec![vec![vec![
                    [start.x, start.y],
                    [end.x, start.y],
                    [end.x, end.y],
                    [start.x, end.y],
                ]]])
            }
            "circle" => {
                let radius = radius("r", "d").unwrap_or(1.0);
                if !(radius > 0.0 && radius.is_finite()) {
                    return flat(Vec::new());
                }
                let fragments = self.fragments(radius, context);
                flat(vec![vec![solid::circle(radius, fragments)]])
            }
            "polygon" => {
                let points: Vec<Option<[f64; 2]>> = get("points")
                    .list()
                    .iter()
                    .map(|point| point.vector(Some(0.0)).map(|p| [p.x, p.y]))
                    .collect();
                let paths = get("paths").list();
                let contours: Option<Vec<shape::Contour>> = if paths.is_empty() {
                    points.into_iter().collect::<Option<_>>().map(|p| vec![p])
                } else {
                    let single = [get("paths").clone()];
                    let paths = if paths[0].number().is_some() {
                        &single
                    } else {
                        paths
                    };
                    paths
                        .iter()
                        .map(|path| {
                            path.list()
                                .iter()
                                .map(|index| *points.get(index.number()? as usize)?)
                                .collect()
                        })
                        .collect()
                };
                let contours = contours.ok_or("polygon() has an invalid point.")?;
                flat(shape::from_contours(contours))
            }
            "text" => {
                let size = number("size").unwrap_or(10.0);
                let word = |name: &str| match get(name) {
                    Value::Text(text) => text.clone(),
                    _ => "".into(),
                };
                let font = word("font").to_ascii_lowercase();
                let count = self.names.intern("$fn");
                let count = self.variable(count, context).number().unwrap_or(0.0);
                let style = shape::TextStyle {
                    size,
                    spacing: number("spacing").unwrap_or(1.0),
                    horizontal: &word("halign"),
                    vertical: &word("valign"),
                    steps: (count / 8.0).clamp(4.0, 32.0) as usize,
                    bold: font.contains("bold"),
                };
                flat(shape::text(&get("text").text(), &style))
            }
            "import" => {
                let layer = match get("layer") {
                    Value::Text(layer) if !layer.is_empty() => Some(layer.clone()),
                    _ => None,
                };
                let part = self.import(&get("file").text(), layer.as_deref())?;
                if part.shapes.is_empty() {
                    return Ok(Some(part));
                }
                let origin = get("origin").vector(Some(0.0)).unwrap_or_default();
                let scale = DVec3::splat(number("scale").unwrap_or(1.0));
                let matrix =
                    DAffine3::from_scale(scale) * DAffine3::from_translation(-origin.with_z(0.0));
                transformed(vec![part], &matrix)
            }
            "surface" => {
                let Some(rows) = self.heights(&get("file").text(), flag("invert"))? else {
                    return Ok(None);
                };
                self.reserve(rows.len() * rows.first().map_or(0, Vec::len) * 4)?;
                solid(solid::surface(&rows, flag("center")))
            }

            "group" | "union" | "color" | "render" => Ok(Some(join(children))),
            "translate" => {
                let vector = get("v").vector(Some(0.0)).unwrap_or_default();
                transformed(children, &DAffine3::from_translation(vector))
            }
            "scale" => {
                let factor = match get("v") {
                    Value::Number(factor) => DVec3::splat(*factor),
                    factor => factor.vector(Some(1.0)).unwrap_or(DVec3::ONE),
                };
                transformed(children, &DAffine3::from_scale(factor))
            }
            "rotate" => transformed(children, &rotation(get("a"), get("v"))),
            "mirror" => {
                let axis = get("v").vector(Some(0.0)).unwrap_or(DVec3::X);
                let Some(axis) = axis.try_normalize() else {
                    return Ok(Some(join(children)));
                };
                let column = |unit: DVec3| unit - 2.0 * axis * axis.dot(unit);
                let matrix = DMat3::from_cols(column(DVec3::X), column(DVec3::Y), column(DVec3::Z));
                transformed(children, &DAffine3::from_mat3(matrix))
            }
            "multmatrix" => {
                let mut rows = [[0.0; 4]; 3];
                for (index, row) in rows.iter_mut().enumerate() {
                    row[index] = 1.0;
                    if let Some(values) = get("m").list().get(index) {
                        for (slot, value) in row.iter_mut().zip(values.list()) {
                            *slot = value.number().unwrap_or(*slot);
                        }
                    }
                }
                let column = |index: usize| DVec3::from(rows.map(|row| row[index]));
                let matrix = DMat3::from_cols(column(0), column(1), column(2));
                transformed(
                    children,
                    &DAffine3::from_mat3_translation(matrix, column(3)),
                )
            }
            "resize" => {
                let size = get("newsize").vector(Some(0.0)).unwrap_or_default();
                let auto = match get("auto") {
                    Value::List(list) => {
                        [0, 1, 2].map(|index| list.get(index).is_some_and(Value::is_true))
                    }
                    value => [value.is_true(); 3],
                };
                Ok(Some(resized(join(children), size, auto)))
            }
            "difference" => {
                let mut children = children.into_iter();
                let mut result = children.next().unwrap_or_default();
                let tools = join(children.collect());
                result.solids = solid::difference(result.solids, &tools.solids, self.deadline)?;
                if !tools.shapes.is_empty() {
                    result.shapes =
                        shape::combine(&result.shapes, &tools.shapes, OverlayRule::Difference);
                }
                Ok(Some(result))
            }
            "intersection" => self.intersection(children).map(Some),
            "hull" => {
                let children = join(children);
                if children.solids.is_empty() {
                    let points = children.shapes.iter().flatten().flatten();
                    let outline = shape::hull(points.copied());
                    return flat(if outline.is_empty() {
                        Vec::new()
                    } else {
                        vec![vec![outline]]
                    });
                }
                let points = children.solids.iter().flat_map(|solid| solid.points());
                solid(solid::hull(points, self.deadline)?)
            }
            "minkowski" => {
                let mut children = children.into_iter();
                let mut result = children.next().unwrap_or_default();
                for child in children {
                    if !child.solids.is_empty() && !result.solids.is_empty() {
                        result.solids =
                            solid::minkowski(&result.solids, &child.solids, self.deadline)?;
                    }
                    if !child.shapes.is_empty() && !result.shapes.is_empty() {
                        result.shapes = shape::minkowski(&result.shapes, &child.shapes);
                    }
                }
                Ok(Some(result))
            }
            "offset" => {
                let shapes = join(children).shapes;
                let (distance, join) = match (number("r"), number("delta")) {
                    (None, Some(delta)) if flag("chamfer") => (delta, shape::Join::Chamfer),
                    (None, Some(delta)) => (delta, shape::Join::Sharp),
                    (radius, _) => {
                        let radius = radius.unwrap_or(1.0);
                        let fragments = self.fragments(radius.abs(), context);
                        (radius, shape::Join::Round(fragments))
                    }
                };
                flat(shape::offset(&shapes, distance, join))
            }
            "projection" => {
                let solids = join(children).solids;
                flat(if flag("cut") {
                    solid::slice(&solids)
                } else {
                    solid::shadow(&solids)
                })
            }
            "linear_extrude" => {
                let shapes = join(children).shapes;
                let twist = number("twist").unwrap_or(0.0);
                let slices = number("slices").map(|slices| slices.clamp(1.0, 100_000.0) as usize);
                let scale = match get("scale") {
                    Value::Number(scale) => DVec2::splat(*scale),
                    scale => scale
                        .vector(Some(1.0))
                        .map_or(DVec2::ONE, |scale| scale.truncate()),
                };
                let slices = match slices {
                    Some(slices) => slices,
                    None if twist == 0.0 => 1,
                    None => {
                        let points = shapes.iter().flatten().flatten();
                        let radius = points.map(|p| p[0].hypot(p[1])).fold(0.0, f64::max)
                            * scale.max_element().max(1.0);
                        let fragments = self.fragments(radius, context) as f64;
                        ((fragments * twist.abs() / 360.0).ceil()).clamp(2.0, 100_000.0) as usize
                    }
                };
                self.reserve(slices.saturating_mul(corner_count(&shapes)))?;
                Ok(Some(Geometry {
                    solids: solid::linear_extrude(
                        &shapes,
                        &solid::LinearExtrusion {
                            height: number("height").or(number("h")).unwrap_or(100.0),
                            center: flag("center"),
                            twist,
                            scale,
                            slices,
                        },
                    ),
                    shapes: Vec::new(),
                }))
            }
            "rotate_extrude" => {
                let shapes = join(children).shapes;
                let angle = number("angle").unwrap_or(360.0).clamp(-360.0, 360.0);
                if angle == 0.0 {
                    return Ok(Some(Geometry::default()));
                }
                let points = shapes.iter().flatten().flatten();
                let radius = points.map(|point| point[0].abs()).fold(0.0, f64::max);
                let fragments = self.fragments(radius, context) as f64;
                let fragments = (fragments * angle.abs() / 360.0).floor().max(1.0) as usize;
                self.reserve(fragments.saturating_mul(corner_count(&shapes)))?;
                let start = if angle.abs() == 360.0 { 180.0 } else { 0.0 };
                let start = number("start").unwrap_or(start);
                Ok(Some(Geometry {
                    solids: solid::rotate_extrude(&shapes, start, angle, fragments)?,
                    shapes: Vec::new(),
                }))
            }
            _ => {
                self.warn(format!(
                    "The module {name}() is not known or not supported."
                ));
                Ok(None)
            }
        }
    }

    fn intersection(&mut self, children: Vec<Geometry>) -> Result<Geometry, String> {
        let mut children = children.into_iter();
        let mut result = children.next().unwrap_or_default();
        for child in children {
            result.solids = solid::intersection(&result.solids, &child.solids, self.deadline)?;
            result.shapes = shape::combine(&result.shapes, &child.shapes, OverlayRule::Intersect);
        }
        Ok(result)
    }

    /// Reads a file next to the model. A missing one is only a warning.
    fn read(&mut self, name: &str) -> Option<(PathBuf, Vec<u8>)> {
        let path = syntax::find_file(name, self.folder.as_deref());
        let bytes = path.and_then(|path| Some((path.clone(), std::fs::read(path).ok()?)));
        if bytes.is_none() {
            self.warn(format!("The file {name} was not found."));
        }
        bytes
    }

    /// The rows of a height map, starting at the front.
    fn heights(&mut self, name: &str, invert: bool) -> Result<Option<Vec<Vec<f64>>>, String> {
        let Some((_, bytes)) = self.read(name) else {
            return Ok(None);
        };
        if !name.to_ascii_lowercase().ends_with(".png") {
            let text = String::from_utf8_lossy(&bytes);
            let rows = text
                .lines()
                .filter(|line| !line.trim().is_empty() && !line.starts_with('#'))
                .map(|line| line.split_whitespace().map(str::parse).collect())
                .collect::<Result<_, _>>()
                .map_err(|_| format!("{name}: invalid number."))?;
            return Ok(Some(rows));
        }
        let image = image::load_from_memory_with_format(&bytes, image::ImageFormat::Png)
            .map_err(|error| format!("{name}: {error}"))?
            .to_rgb8();
        let height = |pixel: &image::Rgb<u8>| {
            let [r, g, b] = pixel.0.map(f64::from);
            let light = 0.2126 * r + 0.7152 * g + 0.0722 * b;
            let light = if invert { 255.0 - light } else { light };
            light * 100.0 / 255.0
        };
        let rows = image.rows().rev().map(|row| row.map(height).collect());
        Ok(Some(rows.collect()))
    }

    fn import(&mut self, name: &str, layer: Option<&str>) -> Result<Geometry, String> {
        let lower = name.to_ascii_lowercase();
        if lower.ends_with(".scad") || lower.ends_with(".svg") {
            self.warn(format!("The file {name} cannot be imported."));
            return Ok(Geometry::default());
        }
        let Some((path, bytes)) = self.read(name) else {
            return Ok(Geometry::default());
        };
        let mesh = if lower.ends_with(".dxf") {
            super::dxf::parse_layer(&bytes, layer)
        } else {
            super::parse_model(&lower, &bytes, path.parent()).map(|(mesh, ..)| mesh)
        };
        let mesh = mesh.map_err(|error| format!("{name}: {error}"))?;
        self.reserve(mesh.triangles.len())?;
        let point = |index: u32| {
            let point = mesh.vertices.get(index as usize).copied();
            point.unwrap_or_default().as_dvec3()
        };
        if lower.ends_with(".dxf") {
            let lines: Vec<[DVec2; 2]> = mesh
                .lines
                .iter()
                .map(|line| line.map(|index| point(index).truncate()))
                .collect();
            return Ok(Geometry {
                solids: Vec::new(),
                shapes: shape::from_contours(shape::chain(&lines)),
            });
        }
        let faces = mesh.triangles.iter().map(|t| t.map(point).to_vec());
        Ok(Geometry {
            solids: solid::Solid::from_faces(faces).into_iter().collect(),
            shapes: Vec::new(),
        })
    }
}

fn corner_count(shapes: &Shapes) -> usize {
    shapes.iter().flatten().map(Vec::len).sum()
}

fn children_of(scope: &Rc<Scope>) -> Option<&Children> {
    let mut scope = Some(scope);
    while let Some(current) = scope {
        if current.children.is_some() {
            return current.children.as_ref();
        }
        scope = current.parent.as_ref();
    }
    None
}

fn transformed(children: Vec<Geometry>, matrix: &DAffine3) -> Result<Option<Geometry>, String> {
    let geometry = join(children);
    if !matrix.is_finite() {
        return Ok(Some(geometry));
    }
    Ok(Some(Geometry {
        solids: solid::transform(&geometry.solids, matrix),
        shapes: shape::transform(&geometry.shapes, matrix),
    }))
}

fn rotation(angle: &Value, axis: &Value) -> DAffine3 {
    // Exact for multiples of 90 degrees.
    let about = |axis: usize, degrees: f64| {
        let (cos, sin) = solid::cos_sin(degrees);
        DMat3::from_cols_array(&match axis {
            0 => [1.0, 0.0, 0.0, 0.0, cos, sin, 0.0, -sin, cos],
            1 => [cos, 0.0, -sin, 0.0, 1.0, 0.0, sin, 0.0, cos],
            _ => [cos, sin, 0.0, -sin, cos, 0.0, 0.0, 0.0, 1.0],
        })
    };
    let matrix = match angle {
        Value::Number(degrees) => match axis.vector(Some(0.0)).and_then(DVec3::try_normalize) {
            Some(DVec3::Z) => about(2, *degrees),
            None if axis.list().is_empty() => about(2, *degrees),
            None => DMat3::IDENTITY,
            Some(axis) => DMat3::from_axis_angle(axis, degrees.to_radians()),
        },
        angles => {
            let angles = angles.vector(Some(0.0)).unwrap_or_default();
            about(2, angles.z) * about(1, angles.y) * about(0, angles.x)
        }
    };
    DAffine3::from_mat3(matrix)
}

fn resized(geometry: Geometry, size: DVec3, auto: [bool; 3]) -> Geometry {
    let (mut min, mut max) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    for solid in &geometry.solids {
        min = min.min(solid.bounds().0);
        max = max.max(solid.bounds().1);
    }
    for &[x, y] in geometry.shapes.iter().flatten().flatten() {
        min = min.min(DVec3::new(x, y, 0.0));
        max = max.max(DVec3::new(x, y, 0.0));
    }
    let current = max - min;
    let factor = |index: usize| {
        (size[index] > 0.0 && current[index] > 0.0).then(|| size[index] / current[index])
    };
    let factors = [0, 1, 2].map(factor);
    let common = factors.iter().flatten().copied().fold(0.0, f64::max);
    let scale = [0, 1, 2].map(|index| match factors[index] {
        Some(factor) => factor,
        None if auto[index] && common > 0.0 => common,
        None => 1.0,
    });
    let matrix = DAffine3::from_scale(DVec3::from(scale));
    Geometry {
        solids: solid::transform(&geometry.solids, &matrix),
        shapes: shape::transform(&geometry.shapes, &matrix),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn load(source: &str) -> RawMesh {
        parse(source.as_bytes(), None).unwrap().0
    }

    fn error(source: &str) -> String {
        parse(source.as_bytes(), None).unwrap_err()
    }

    fn bounds(mesh: &RawMesh) -> [Vec3; 2] {
        let points = || mesh.vertices.iter().copied();
        [
            points().reduce(Vec3::min).unwrap(),
            points().reduce(Vec3::max).unwrap(),
        ]
    }

    fn volume(mesh: &RawMesh) -> f32 {
        let corner = |index: u32| mesh.vertices[index as usize];
        let volumes = mesh.triangles.iter().map(|t| {
            let [a, b, c] = t.map(corner);
            a.dot(b.cross(c)) / 6.0
        });
        volumes.sum()
    }

    fn assert_bounds(source: &str, min: [f32; 3], max: [f32; 3]) {
        let found = bounds(&load(source));
        for (value, expected) in found.into_iter().zip([min, max]) {
            let error = (value - Vec3::from(expected)).abs().max_element();
            assert!(error < 1.0e-3, "{source}: {found:?}");
        }
    }

    fn assert_volume(source: &str, expected: f32) {
        let found = volume(&load(source));
        assert!(
            (found - expected).abs() < 1.0e-3 * expected.abs().max(1.0),
            "{source}: {found} instead of {expected}"
        );
    }

    /// Evaluates an expression to its text.
    fn assert_value(expression: &str, expected: &str) {
        let message = error(&format!("assert(false, str({expression}));"));
        assert_eq!(
            message,
            format!("The model reports: {expected}"),
            "{expression}"
        );
    }

    #[test]
    fn parses_example_scad_file() {
        let bytes = std::fs::read("tests/fixtures/example.scad").unwrap();
        let (mesh, warning) = parse(&bytes, None).unwrap();
        assert_eq!(warning, None);
        let [min, max] = bounds(&mesh);
        assert!((min - Vec3::new(-10.0, -10.0, 0.0)).abs().max_element() < 0.01);
        assert!((max - Vec3::new(10.0, 10.0, 40.0)).abs().max_element() < 0.01);
    }

    #[test]
    fn evaluates_expressions() {
        for (expression, expected) in [
            ("1 + 2 * 3 - 4 / 2", "5"),
            ("-2 ^ 2", "-4"),
            ("7 % 4", "3"),
            ("1 / 3", "0.333333"),
            ("1e10", "1e+10"),
            ("1 < 2 && !(3 == 4)", "true"),
            ("[1, 2] + [3, 4]", "[4, 6]"),
            ("[1, 2, 3] * [4, 5, 6]", "32"),
            ("[[1, 2], [3, 4]] * [1, 1]", "[3, 7]"),
            ("[for (i = [0 : 2 : 6]) i]", "[0, 2, 4, 6]"),
            (
                "[for (i = [3 : -1 : 1]) if (i != 2) i else \"x\"]",
                "[3, \"x\", 1]",
            ),
            (
                "[for (a = 0, b = 1; a < 4; a = a + 1, b = b * 2) b]",
                "[1, 2, 4, 8]",
            ),
            ("[each [1, 2], 3]", "[1, 2, 3]"),
            ("let (a = 2, b = a * 3) a + b", "8"),
            ("(function (x) x * 2)(4)", "8"),
            ("sin(30) + cos(90)", "0.5"),
            ("len(\"abc\") + len([1, 2])", "5"),
            ("concat([1], 2, [3, 4])", "[1, 2, 3, 4]"),
            ("lookup(2.5, [[0, 1], [5, 11]])", "6"),
            ("search(\"b\", \"abc\")", "[1]"),
            ("max([1, 5, 3]) - min(4, 2)", "3"),
            ("cross([1, 0, 0], [0, 1, 0])", "[0, 0, 1]"),
            ("chr([65, 66])", "AB"),
            ("undef == missing", "true"),
            ("[1, 2, 3].y + [5][0]", "7"),
        ] {
            assert_value(expression, expected);
        }
    }

    #[test]
    fn creates_primitives() {
        assert_bounds("cube([1, 2, 3]);", [0.0; 3], [1.0, 2.0, 3.0]);
        assert_bounds("cube(2, center = true);", [-1.0; 3], [1.0; 3]);
        assert_volume("cylinder(h = 3, r = 2, $fn = 4);", 24.0);
        assert_volume("cylinder(h = 3, r1 = 2, r2 = 0, $fn = 4);", 8.0);
        // The rings of a sphere do not reach its poles.
        let height = 10.0 * 5.625_f32.to_radians().cos();
        assert_bounds(
            "sphere(10, $fn = 32);",
            [-10.0 * 5.625_f32.to_radians().cos(), -9.952, -height],
            [9.952, 9.952, height],
        );
        assert_volume(
            "polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[0,1,2],[0,3,1],[1,3,2],[0,2,3]]);",
            1.0 / 6.0,
        );
    }

    #[test]
    fn transforms_and_mirrors_solids() {
        assert_bounds(
            "rotate([0, 0, 90]) translate([1, 0, 0]) cube(1);",
            [-1.0, 1.0, 0.0],
            [0.0, 2.0, 1.0],
        );
        // An axis of zero does not turn anything.
        assert_bounds(
            "rotate(90, [0, 0, 0]) cube([1, 2, 3]);",
            [0.0; 3],
            [1.0, 2.0, 3.0],
        );
        assert_volume("mirror([1, 0, 0]) cube(2);", 8.0);
        assert_bounds(
            "resize([10, 0, 0], auto = true) cube([1, 2, 3]);",
            [0.0; 3],
            [10.0, 20.0, 30.0],
        );
    }

    #[test]
    fn calculates_boolean_operations() {
        assert_volume(
            "difference() { cube(10); translate([2, 2, -1]) cube([3, 3, 20]); }",
            910.0,
        );
        // Tools that share faces with the solid.
        assert_volume("difference() { cube(10); cube([5, 10, 10]); }", 500.0);
        assert_volume(
            "intersection() { cube(10); translate([5, 5, 5]) cube(10); }",
            125.0,
        );
        assert_volume(
            "difference() { cube(10); translate([1, 1, 1]) difference() { cube(8); cube(4); } }",
            1000.0 - 512.0 + 64.0,
        );
        assert!(error("difference() { cube(1); cube(3, center = true); }").contains("empty"));
    }

    #[test]
    fn calculates_hulls_and_minkowski_sums() {
        assert_volume("hull() { cube(1); translate([4, 0, 0]) cube(1); }", 5.0);
        assert_volume("minkowski() { cube(2); cube(1); }", 27.0);
        assert_volume(
            "linear_extrude(1) hull() { square(1); translate([2, 0]) square(1); }",
            3.0,
        );
    }

    #[test]
    fn extrudes_shapes() {
        assert_volume(
            "linear_extrude(2) difference() { square(4); translate([1, 1]) square(2); }",
            24.0,
        );
        assert_volume(
            "linear_extrude(3, scale = 0) square(2, center = true);",
            4.0,
        );
        assert_bounds(
            "linear_extrude(5, center = true) offset(delta = 1) square(2);",
            [-1.0, -1.0, -2.5],
            [3.0, 3.0, 2.5],
        );
        // Pappus: the area times the way of its center for a square ring.
        assert_volume("rotate_extrude($fn = 4) translate([1, 0]) square(1);", 6.0);
        assert_volume("rotate_extrude(angle = 90, $fn = 4) square([2, 1]);", 2.0);
        assert_volume("rotate_extrude(angle = -90, $fn = 4) square([2, 1]);", 2.0);
        assert_volume("linear_extrude(1) projection() cube([2, 3, 4]);", 6.0);
        assert_volume(
            "linear_extrude(1) projection(cut = true) cube(2, center = true);",
            4.0,
        );
    }

    #[test]
    fn shows_flat_shapes_and_text() {
        let mesh = load("square([2, 3]);");
        assert_eq!(bounds(&mesh), [Vec3::ZERO, Vec3::new(2.0, 3.0, 0.0)]);
        assert!(!load("text(\"Hi\");").is_empty());
    }

    #[test]
    fn runs_modules_with_children() {
        assert_bounds(
            "module row(n, d = 2) { for (i = [0 : n - 1]) translate([i * d, 0, 0]) children(); }
             row(3) cube(1);",
            [0.0; 3],
            [5.0, 1.0, 1.0],
        );
        assert_bounds(
            "module second() children(1); second() { cube(9); cube($children + 1); }",
            [0.0; 3],
            [1.0; 3],
        );
        // The last assignment counts everywhere in a scope.
        assert_bounds("x = 1; cube(x); x = 3;", [0.0; 3], [3.0; 3]);
        assert_bounds(
            "if (false) cube(9); else cube(2); *cube(8); %cube(7);",
            [0.0; 3],
            [2.0; 3],
        );
        assert_bounds("cube(9); !cube(2);", [0.0; 3], [2.0; 3]);
    }

    #[test]
    fn loads_files_next_to_the_model() {
        let folder = std::env::temp_dir().join(format!("cad-viewer-scad-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let write = |name: &str, text: &str| std::fs::write(folder.join(name), text).unwrap();
        write("used.scad", "size = 4; module part() cube(size); cube(99);");
        write(
            "included.scad",
            "width = 3; module slab() cube([width, 1, 1]);",
        );
        write(
            "tetra.off",
            "OFF\n4 4 0\n0 0 0\n1 0 0\n0 1 0\n0 0 9\n3 0 2 1\n3 0 1 3\n3 1 2 3\n3 0 3 2\n",
        );
        write("heights.dat", "1 1 1\n1 5 1\n");
        let load = |source: &str| parse(source.as_bytes(), Some(&folder));
        let max = |source: &str| bounds(&load(source).unwrap().0)[1];

        let used = max("use <used.scad>\npart();");
        let included = max("include <included.scad>\nslab(); width = 7;");
        let imported = max("import(\"tetra.off\");");
        let surface = max("surface(\"heights.dat\");");
        let missing = load("cube(1); import(\"missing.stl\");").unwrap().1;
        let not_included = load("include <missing.scad>\ncube(1);");
        std::fs::remove_dir_all(&folder).unwrap();

        assert_eq!(used, Vec3::splat(4.0));
        assert_eq!(included, Vec3::new(7.0, 1.0, 1.0));
        assert_eq!(imported, Vec3::new(1.0, 1.0, 9.0));
        assert_eq!(surface, Vec3::new(2.0, 1.0, 5.0));
        assert!(missing.unwrap().contains("missing.stl"));
        assert!(not_included.unwrap_err().contains("missing.scad"));
    }

    #[test]
    fn reports_problems() {
        assert!(error("cube(1)").contains("Line 1"));
        assert!(error("\n\ncube(1;").contains("Line 3"));
        assert!(error("").contains("empty"));
        assert!(error("wibble(3);").contains("wibble()"));
        assert!(error("assert(1 > 2, \"too small\");").contains("too small"));
    }

    #[test]
    fn stops_endless_and_oversized_models() {
        assert!(error("function f(x) = 1 + f(x); cube(f(1));").contains("endless"));
        assert!(error("module m() { m(); } m();").contains("endless"));
        assert!(error("a = [for (i = [0 : 1e9]) i]; cube(1);").contains("too long"));
        assert!(error("sphere(1, $fn = 1e9);").contains("too many"));
        assert!(error(&format!("x = {};", "(".repeat(100_000))).contains("too deeply"));
        // Calls in tail position are loops.
        assert_volume(
            "function f(n, a = 0) = n == 0 ? a : f(n - 1, a + 1); cube([f(100000) / 1e5, 1, 1]);",
            1.0,
        );
    }
}
