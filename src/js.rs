//! A small JavaScript interpreter for the dash screens' own scripts.
//!
//! Every car's display page comes with a hand-written script that turns its
//! needles, cuts its bars and fills its lists from the car state, on top of
//! one shared class (basecardisplay.js). This runs them: the language those
//! scripts use (closures, classes with fields, spread, destructuring,
//! template strings, optional chaining), the parts of the standard library
//! and the DOM they call (domjs.rs), nothing else. No crate: the scripts need
//! a small, slow and safe interpreter, not an engine.
//!
//! Anything it does not know is a script exception, and costs the page that
//! one update, as it would in the game. A step limit ends a runaway loop.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::rc::Rc;

pub type Atom = u32;

#[derive(Clone, Debug)]
pub enum Val {
    Undef,
    Null,
    Bool(bool),
    Num(f64),
    Str(Rc<str>),
    Obj(Rc<Obj>),
    Host(Host),
    /// an optional chain that met null (never seen by a script)
    Short,
}

/// Things the page's surroundings answer for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Host {
    Window,
    Document,
    El(u32),
    Style(u32),
    ClassList(u32),
    Dataset(u32),
    Ns(Ns),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ns {
    Math,
    Object,
    Array,
    Date,
    Number,
    String,
    Console,
    Engine,
    /// a promise that is already settled (engine.whenReady)
    Ready,
    /// a promise nobody settles (engine.call: there is no game to ask)
    Never,
    KsUi,
    Dollar,
}

#[derive(Debug)]
pub struct Obj {
    pub props: RefCell<Vec<(Atom, Val)>>,
    pub kind: Kind,
}

#[derive(Debug)]
pub enum Kind {
    Plain,
    Array(RefCell<Vec<Val>>),
    Func { def: Rc<FuncDef>, scope: Rc<Scope> },
    Class { def: Rc<ClassDef>, scope: Rc<Scope> },
    /// a built-in taken as a value: `const abs = Math.abs`
    Method(Val, Atom),
    /// milliseconds
    Date(f64),
}

#[derive(Debug)]
pub struct Scope {
    vars: RefCell<Vec<(Atom, Val)>>,
    this: Option<Val>,
    parent: Option<Rc<Scope>>,
}

pub type R = Result<Val, Val>;

impl Val {
    pub fn str(s: &str) -> Val {
        Val::Str(Rc::from(s))
    }
    pub fn obj(props: Vec<(Atom, Val)>) -> Val {
        Val::Obj(Rc::new(Obj { props: RefCell::new(props), kind: Kind::Plain }))
    }
    pub fn arr(v: Vec<Val>) -> Val {
        Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Array(RefCell::new(v)) }))
    }
    pub fn truthy(&self) -> bool {
        match self {
            Val::Undef | Val::Null | Val::Short => false,
            Val::Bool(b) => *b,
            Val::Num(n) => *n != 0.0 && !n.is_nan(),
            Val::Str(s) => !s.is_empty(),
            _ => true,
        }
    }
    pub fn nullish(&self) -> bool {
        matches!(self, Val::Undef | Val::Null)
    }
    pub fn num(&self) -> f64 {
        match self {
            Val::Num(n) => *n,
            Val::Bool(b) => *b as u8 as f64,
            Val::Null => 0.0,
            Val::Str(s) => str_num(s),
            Val::Obj(o) => match &o.kind {
                Kind::Date(t) => *t,
                Kind::Array(a) if a.borrow().len() <= 1 => a.borrow().first().map_or(0.0, Val::num),
                _ => f64::NAN,
            },
            _ => f64::NAN,
        }
    }
    pub fn text(&self) -> String {
        match self {
            Val::Undef | Val::Short => "undefined".into(),
            Val::Null => "null".into(),
            Val::Bool(b) => b.to_string(),
            Val::Num(n) => num_text(*n),
            Val::Str(s) => s.to_string(),
            Val::Obj(o) => match &o.kind {
                Kind::Array(_) => {
                    let mut o = String::new();
                    self.list_text(&mut o, 0);
                    o
                }
                Kind::Plain => "[object Object]".into(),
                Kind::Date(t) => num_text(*t),
                _ => "function".into(),
            },
            Val::Host(_) => "[object]".into(),
        }
    }
    /// An array's text, cut at MAX_TEXT; one that holds itself ends too.
    fn list_text(&self, o: &mut String, deep: u32) {
        let Some(a) = self.array().filter(|_| deep < 8) else { return };
        for (i, v) in a.borrow().iter().enumerate() {
            if o.len() > MAX_TEXT {
                return;
            }
            if i > 0 {
                o.push(',');
            }
            if v.array().is_some() { v.list_text(o, deep + 1) } else if !v.nullish() { o.push_str(&v.text()) }
        }
    }
    pub fn array(&self) -> Option<&RefCell<Vec<Val>>> {
        match self {
            Val::Obj(o) => match &o.kind { Kind::Array(a) => Some(a), _ => None },
            _ => None,
        }
    }
    pub fn callable(&self) -> bool {
        matches!(self, Val::Obj(o) if matches!(o.kind, Kind::Func { .. } | Kind::Method(..)))
    }
}

fn str_num(s: &str) -> f64 {
    let t = s.trim();
    if t.is_empty() { 0.0 } else if t.contains(['n', 'i', 'N', 'I']) { f64::NAN } else { t.parse().unwrap_or(f64::NAN) }
}

/// A number as JavaScript prints it.
pub fn num_text(n: f64) -> String {
    if n.is_nan() {
        return "NaN".into();
    }
    if n.is_infinite() {
        return if n > 0.0 { "Infinity" } else { "-Infinity" }.into();
    }
    if n == 0.0 {
        return "0".into();
    }
    if n.abs() < 1e-6 { format!("{n:e}") } else { format!("{n}") }
}

/// Number.prototype.toFixed: halves away from zero, on the exact value.
pub fn to_fixed(n: f64, d: usize) -> String {
    if n.is_nan() || n.is_infinite() {
        return num_text(n);
    }
    let k = 10f64.powi(d as i32);
    let s = n.abs() * k;
    let a = if s < 1e15 && s.fract() == 0.5 && s / k == n.abs() { (s + 0.5).floor() / k } else { n.abs() };
    let t = format!("{a:.d$}");
    if n < 0.0 { format!("-{t}") } else { t }
}

fn same(a: &Val, b: &Val) -> bool {
    match (a, b) {
        (Val::Undef, Val::Undef) | (Val::Null, Val::Null) => true,
        (Val::Bool(a), Val::Bool(b)) => a == b,
        (Val::Num(a), Val::Num(b)) => a == b,
        (Val::Str(a), Val::Str(b)) => a == b,
        (Val::Obj(a), Val::Obj(b)) => Rc::ptr_eq(a, b),
        (Val::Host(a), Val::Host(b)) => a == b,
        _ => false,
    }
}

fn loose(a: &Val, b: &Val) -> bool {
    match (a, b) {
        (a, b) if a.nullish() || b.nullish() => a.nullish() && b.nullish(),
        (Val::Num(_) | Val::Bool(_), Val::Str(_) | Val::Bool(_) | Val::Num(_)) | (Val::Str(_), Val::Num(_) | Val::Bool(_)) => a.num() == b.num(),
        _ => same(a, b),
    }
}

// ----------------------------------------------------------------- tokens --

#[derive(Clone, Debug, PartialEq)]
enum T {
    Num(f64),
    Str(Rc<str>),
    /// the texts between, and the tokens of, its `${}` parts
    Tpl(Vec<Rc<str>>, Vec<Vec<Tok>>),
    Regex,
    Id(Rc<str>),
    P(&'static str),
    End,
}

#[derive(Clone, Debug, PartialEq)]
struct Tok {
    t: T,
    /// first on its line
    nl: bool,
}

const PUNCT: &[&str] = &[
    ">>>=", "...", "===", "!==", "**=", "&&=", "||=", "??=", ">>>", "<<=", ">>=",
    "=>", "==", "!=", "<=", ">=", "&&", "||", "??", "?.", "++", "--", "+=", "-=", "*=", "/=", "%=", "**", "<<", ">>", "|=", "&=",
    "{", "}", "(", ")", "[", "]", ";", ",", "<", ">", "+", "-", "*", "/", "%", "!", "~", "?", ":", "=", ".", "&", "|", "^", "#", "@",
];

fn escape(b: &[char], i: &mut usize, out: &mut String) {
    // at the character after the backslash
    let c = b.get(*i).copied().unwrap_or('\\');
    *i += 1;
    match c {
        'n' => out.push('\n'),
        't' => out.push('\t'),
        'r' => out.push('\r'),
        '0' => out.push('\0'),
        '\n' => {}
        'u' | 'x' => {
            let hex: String = if b.get(*i) == Some(&'{') {
                let e = b[*i..].iter().position(|&c| c == '}').map_or(b.len(), |p| *i + p);
                let h = b[*i + 1..e].iter().collect();
                *i = (e + 1).min(b.len());
                h
            } else {
                let n = if c == 'u' { 4 } else { 2 };
                let e = (*i + n).min(b.len());
                let h = b[*i..e].iter().collect();
                *i = e;
                h
            };
            out.push(u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32).unwrap_or('?'));
        }
        c => out.push(c),
    }
}

fn lex(b: &[char]) -> Result<Vec<Tok>, String> {
    let mut out: Vec<Tok> = Vec::new();
    let mut i = 0;
    let mut nl = true;
    while i < b.len() {
        let c = b[i];
        if c == '\n' {
            nl = true;
            i += 1;
            continue;
        }
        if c.is_whitespace() || c == '\u{feff}' {
            i += 1;
            continue;
        }
        if c == '/' && b.get(i + 1) == Some(&'/') {
            while i < b.len() && b[i] != '\n' {
                i += 1;
            }
            continue;
        }
        if c == '/' && b.get(i + 1) == Some(&'*') {
            i += 2;
            while i < b.len() && !(b[i] == '*' && b.get(i + 1) == Some(&'/')) {
                nl |= b[i] == '\n';
                i += 1;
            }
            i += 2;
            continue;
        }
        let mut push = |t: T| {
            out.push(Tok { t, nl });
            nl = false;
        };
        if c.is_ascii_digit() || c == '.' && b.get(i + 1).map_or(false, |d| d.is_ascii_digit()) {
            if c == '0' && matches!(b.get(i + 1), Some('x' | 'X')) {
                let s = i + 2;
                i = s;
                while i < b.len() && b[i].is_ascii_hexdigit() {
                    i += 1;
                }
                push(T::Num(u64::from_str_radix(&b[s..i].iter().collect::<String>(), 16).unwrap_or(0) as f64));
                continue;
            }
            let s = i;
            while i < b.len() && (b[i].is_ascii_digit() || b[i] == '.' || b[i] == '_'
                || matches!(b[i], 'e' | 'E') || matches!(b[i], '+' | '-') && matches!(b[i - 1], 'e' | 'E')) {
                i += 1;
            }
            let t: String = b[s..i].iter().filter(|c| **c != '_').collect();
            push(T::Num(t.parse().map_err(|_| format!("bad number {t}"))?));
            continue;
        }
        if c.is_alphabetic() || c == '_' || c == '$' {
            let s = i;
            while i < b.len() && (b[i].is_alphanumeric() || b[i] == '_' || b[i] == '$') {
                i += 1;
            }
            push(T::Id(Rc::from(b[s..i].iter().collect::<String>().as_str())));
            continue;
        }
        if c == '"' || c == '\'' {
            let mut s = String::new();
            i += 1;
            while i < b.len() && b[i] != c {
                if b[i] == '\\' {
                    i += 1;
                    escape(b, &mut i, &mut s);
                } else {
                    s.push(b[i]);
                    i += 1;
                }
            }
            i += 1;
            push(T::Str(Rc::from(s.as_str())));
            continue;
        }
        if c == '`' {
            let (mut texts, mut parts, mut s) = (Vec::new(), Vec::new(), String::new());
            i += 1;
            while i < b.len() && b[i] != '`' {
                if b[i] == '\\' {
                    i += 1;
                    escape(b, &mut i, &mut s);
                } else if b[i] == '$' && b.get(i + 1) == Some(&'{') {
                    let st = i + 2;
                    i = st;
                    let (mut depth, mut q) = (1, None);
                    while i < b.len() {
                        match (q, b[i]) {
                            (Some(k), c) if k == c => q = None,
                            (Some(_), '\\') => i += 1,
                            (Some(_), _) => {}
                            (None, k @ ('"' | '\'' | '`')) => q = Some(k),
                            (None, '{') => depth += 1,
                            (None, '}') => {
                                depth -= 1;
                                if depth == 0 {
                                    break;
                                }
                            }
                            _ => {}
                        }
                        i += 1;
                    }
                    parts.push(lex(&b[st..i.min(b.len())])?);
                    texts.push(Rc::from(s.as_str()));
                    s.clear();
                    i += 1;
                } else {
                    s.push(b[i]);
                    i += 1;
                }
            }
            i += 1;
            texts.push(Rc::from(s.as_str()));
            push(T::Tpl(texts, parts));
            continue;
        }
        // a slash after a value divides; anywhere else it opens a regex
        if c == '/' {
            let value = match out.last().map(|t| &t.t) {
                Some(T::Num(_) | T::Str(_) | T::Tpl(..) | T::Regex) => true,
                Some(T::Id(k)) => !matches!(&**k, "return" | "typeof" | "case" | "in" | "of"),
                Some(T::P(p)) => matches!(*p, ")" | "]" | "}"),
                _ => false,
            };
            if !value {
                let mut class = false;
                i += 1;
                while i < b.len() && (class || b[i] != '/') {
                    match b[i] {
                        '\\' => i += 1,
                        '[' => class = true,
                        ']' => class = false,
                        '\n' => return Err("open regex".into()),
                        _ => {}
                    }
                    i += 1;
                }
                i += 1;
                while i < b.len() && b[i].is_alphabetic() {
                    i += 1;
                }
                out.push(Tok { t: T::Regex, nl });
                nl = false;
                continue;
            }
        }
        let Some(p) = PUNCT.iter().find(|p| p.chars().enumerate().all(|(k, c)| b.get(i + k) == Some(&c))) else {
            return Err(format!("unexpected {c:?}"));
        };
        // `a?.5:1` is a condition
        let p = if *p == "?." && b.get(i + 2).map_or(false, |d| d.is_ascii_digit()) { "?" } else { p };
        i += p.len();
        out.push(Tok { t: T::P(p), nl });
        nl = false;
    }
    Ok(out)
}

// -------------------------------------------------------------------- AST --

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Op {
    Add, Sub, Mul, Div, Rem, Pow, Eq, Ne, Same, NotSame, Lt, Gt, Le, Ge, In, Inst, And, Or, Nul,
    BitAnd, BitOr, BitXor, Shl, Shr, Ushr,
}

#[derive(Debug)]
pub enum Ex {
    Lit(Val),
    Tpl(Vec<Rc<str>>, Vec<Ex>),
    Id(Atom),
    This,
    Arr(Vec<(bool, Ex)>),
    Obj(Vec<Prop>),
    Func(Rc<FuncDef>),
    Class(Rc<ClassDef>),
    Not(Box<Ex>),
    Neg(Box<Ex>),
    Plus(Box<Ex>),
    Typeof(Box<Ex>),
    Void(Box<Ex>),
    Delete(Box<Ex>),
    Bin(Op, Box<Ex>, Box<Ex>),
    Cond(Box<Ex>, Box<Ex>, Box<Ex>),
    Assign(Option<Op>, Box<Ex>, Box<Ex>),
    /// step, prefix, target
    Update(f64, bool, Box<Ex>),
    /// object, name, `?.`
    Member(Box<Ex>, Atom, bool),
    Index(Box<Ex>, Box<Ex>, bool),
    Call(Box<Ex>, Vec<(bool, Ex)>, bool),
    New(Box<Ex>, Vec<(bool, Ex)>),
    Chain(Box<Ex>),
    Seq(Box<Ex>, Box<Ex>),
}

#[derive(Debug)]
pub enum Prop {
    Set(Key, Ex),
    Spread(Ex),
}

#[derive(Debug)]
pub enum Key {
    Name(Atom),
    Expr(Ex),
}

#[derive(Debug)]
pub enum Pat {
    Id(Atom),
    Obj(Vec<(Atom, Pat)>),
    Arr(Vec<Option<Pat>>),
    Rest(Box<Pat>),
    Def(Box<Pat>, Ex),
}

#[derive(Debug)]
pub struct FuncDef {
    params: Vec<Pat>,
    body: Vec<St>,
    arrow: bool,
}

#[derive(Debug)]
pub struct ClassDef {
    fields: Vec<(Atom, Option<Ex>)>,
    methods: Vec<(Atom, Rc<FuncDef>)>,
    ctor: Option<Rc<FuncDef>>,
}

#[derive(Debug)]
pub enum St {
    Ex(Ex),
    Var(Vec<(Pat, Option<Ex>)>),
    Func(Atom, Rc<FuncDef>),
    Class(Atom, Rc<ClassDef>),
    If(Ex, Box<St>, Option<Box<St>>),
    For(Option<Box<St>>, Option<Ex>, Option<Ex>, Box<St>),
    /// pattern, `in` instead of `of`, what
    Each(Pat, bool, Ex, Box<St>),
    While(Ex, Box<St>),
    Do(Box<St>, Ex),
    Return(Option<Ex>),
    Break,
    Continue,
    Throw(Ex),
    Try(Vec<St>, Option<(Option<Pat>, Vec<St>)>, Option<Vec<St>>),
    Switch(Ex, Vec<(Option<Ex>, Vec<St>)>),
    Block(Vec<St>),
    None,
}

pub struct Atoms {
    names: Vec<Rc<str>>,
    ix: HashMap<Rc<str>, Atom>,
}

impl Atoms {
    pub fn get(&mut self, s: &str) -> Atom {
        if let Some(a) = self.ix.get(s) {
            return *a;
        }
        let r: Rc<str> = Rc::from(s);
        self.names.push(r.clone());
        self.ix.insert(r, self.names.len() as Atom - 1);
        self.names.len() as Atom - 1
    }
    pub fn name(&self, a: Atom) -> Rc<str> {
        self.names[a as usize].clone()
    }
}

struct Parser<'a> {
    t: Vec<Tok>,
    i: usize,
    deep: u32,
    atoms: &'a mut Atoms,
}

type P<X> = Result<X, String>;

/// One more link of a chain; the tree of it is that deep.
fn links(n: &mut u32) -> P<()> {
    *n += 1;
    if *n > CHAIN_LIMIT { Err("the expression is too long".into()) } else { Ok(()) }
}

impl Parser<'_> {
    fn peek(&self) -> &T {
        self.t.get(self.i).map_or(&T::End, |t| &t.t)
    }
    fn peek_at(&self, k: usize) -> &T {
        self.t.get(self.i + k).map_or(&T::End, |t| &t.t)
    }
    fn is(&self, p: &str) -> bool {
        matches!(self.peek(), T::P(q) if *q == p)
    }
    fn is_id(&self, w: &str) -> bool {
        matches!(self.peek(), T::Id(q) if &**q == w)
    }
    fn eat(&mut self, p: &str) -> bool {
        let y = self.is(p);
        self.i += y as usize;
        y
    }
    fn eat_id(&mut self, w: &str) -> bool {
        let y = self.is_id(w);
        self.i += y as usize;
        y
    }
    fn want(&mut self, p: &str) -> P<()> {
        if self.eat(p) { Ok(()) } else { Err(format!("expected {p} near {:?} (token {})", self.peek(), self.i)) }
    }
    fn name(&mut self) -> P<Atom> {
        match self.peek().clone() {
            T::Id(s) => {
                self.i += 1;
                Ok(self.atoms.get(&s))
            }
            t => Err(format!("expected a name, got {t:?} (token {})", self.i)),
        }
    }
    fn semi(&mut self) {
        self.eat(";");
    }

    fn block(&mut self) -> P<Vec<St>> {
        self.want("{")?;
        let mut v = Vec::new();
        while !self.eat("}") {
            if matches!(self.peek(), T::End) {
                return Err("open block".into());
            }
            v.push(self.stmt()?);
        }
        Ok(v)
    }

    fn program(&mut self) -> P<Vec<St>> {
        let mut v = Vec::new();
        while !matches!(self.peek(), T::End) {
            v.push(self.stmt()?);
        }
        Ok(v)
    }

    fn vars(&mut self) -> P<St> {
        let mut v = Vec::new();
        loop {
            let p = self.pattern()?;
            let e = if self.eat("=") { Some(self.assign()?) } else { None };
            v.push((p, e));
            if !self.eat(",") {
                return Ok(St::Var(v));
            }
        }
    }

    /// One level further in, or an error.
    fn inside<X>(&mut self, f: impl FnOnce(&mut Self) -> P<X>) -> P<X> {
        if self.deep >= NEST_LIMIT {
            return Err("nested too deep".into());
        }
        self.deep += 1;
        let r = f(self);
        self.deep -= 1;
        r
    }

    fn stmt(&mut self) -> P<St> {
        self.inside(Self::stmt_at)
    }

    fn stmt_at(&mut self) -> P<St> {
        if self.is("{") {
            return Ok(St::Block(self.block()?));
        }
        if self.eat(";") {
            return Ok(St::None);
        }
        let T::Id(w) = self.peek().clone() else {
            let e = self.expr()?;
            self.semi();
            return Ok(St::Ex(e));
        };
        let labelled = |s: &Self| matches!(s.peek_at(1), T::P("=" | "." | "(" | ")" | ";" | "," | "["));
        match &*w {
            "export" => {
                self.i += 1;
                self.eat_id("default");
                self.stmt()
            }
            "import" => {
                while !matches!(self.peek(), T::End) && !self.eat(";") {
                    self.i += 1;
                }
                Ok(St::None)
            }
            "var" | "const" => {
                self.i += 1;
                let s = self.vars()?;
                self.semi();
                Ok(s)
            }
            "let" if !labelled(self) || matches!(self.peek_at(1), T::P("[")) => {
                self.i += 1;
                let s = self.vars()?;
                self.semi();
                Ok(s)
            }
            "function" => {
                self.i += 1;
                let n = self.name()?;
                Ok(St::Func(n, self.func_rest(false)?))
            }
            "async" if matches!(self.peek_at(1), T::Id(f) if &**f == "function") => {
                self.i += 1;
                self.stmt()
            }
            "class" => {
                self.i += 1;
                let n = self.name()?;
                Ok(St::Class(n, self.class_rest()?))
            }
            "if" => {
                self.i += 1;
                self.want("(")?;
                let c = self.expr()?;
                self.want(")")?;
                let a = self.stmt()?;
                let b = if self.eat_id("else") { Some(Box::new(self.stmt()?)) } else { None };
                Ok(St::If(c, Box::new(a), b))
            }
            "while" => {
                self.i += 1;
                self.want("(")?;
                let c = self.expr()?;
                self.want(")")?;
                Ok(St::While(c, Box::new(self.stmt()?)))
            }
            "do" => {
                self.i += 1;
                let b = self.stmt()?;
                if !self.eat_id("while") {
                    return Err("do without while".into());
                }
                self.want("(")?;
                let c = self.expr()?;
                self.want(")")?;
                self.semi();
                Ok(St::Do(Box::new(b), c))
            }
            "for" => {
                self.i += 1;
                self.want("(")?;
                let decl = self.eat_id("var") || self.eat_id("let") || self.eat_id("const");
                let mut init = None;
                if !self.is(";") {
                    let at = self.i;
                    // `for (x of y)` / `for (const x in y)`
                    if let Ok(p) = self.pattern_plain() {
                        let of = self.eat_id("of");
                        if of || self.eat_id("in") {
                            let e = self.expr()?;
                            self.want(")")?;
                            return Ok(St::Each(p, !of, e, Box::new(self.stmt()?)));
                        }
                    }
                    self.i = at;
                    init = Some(Box::new(if decl { self.vars()? } else { St::Ex(self.expr()?) }));
                }
                self.want(";")?;
                let c = if self.is(";") { None } else { Some(self.expr()?) };
                self.want(";")?;
                let s = if self.is(")") { None } else { Some(self.expr()?) };
                self.want(")")?;
                Ok(St::For(init, c, s, Box::new(self.stmt()?)))
            }
            "return" => {
                self.i += 1;
                let end = self.is(";") || self.is("}") || self.t.get(self.i).map_or(true, |t| t.nl);
                let e = if end { None } else { Some(self.expr()?) };
                self.semi();
                Ok(St::Return(e))
            }
            "break" => {
                self.i += 1;
                self.semi();
                Ok(St::Break)
            }
            "continue" => {
                self.i += 1;
                self.semi();
                Ok(St::Continue)
            }
            "throw" => {
                self.i += 1;
                let e = self.expr()?;
                self.semi();
                Ok(St::Throw(e))
            }
            "try" => {
                self.i += 1;
                let a = self.block()?;
                let mut c = None;
                if self.eat_id("catch") {
                    let p = if self.eat("(") {
                        let p = self.pattern()?;
                        self.want(")")?;
                        Some(p)
                    } else { None };
                    c = Some((p, self.block()?));
                }
                let f = if self.eat_id("finally") { Some(self.block()?) } else { None };
                Ok(St::Try(a, c, f))
            }
            "switch" => {
                self.i += 1;
                self.want("(")?;
                let v = self.expr()?;
                self.want(")")?;
                self.want("{")?;
                let mut cases = Vec::new();
                while !self.eat("}") {
                    let c = if self.eat_id("default") { None } else if self.eat_id("case") { Some(self.expr()?) } else { return Err("bad switch".into()) };
                    self.want(":")?;
                    let mut b = Vec::new();
                    while !self.is("}") && !self.is_id("case") && !self.is_id("default") {
                        b.push(self.stmt()?);
                    }
                    cases.push((c, b));
                }
                Ok(St::Switch(v, cases))
            }
            _ => {
                let e = self.expr()?;
                self.semi();
                Ok(St::Ex(e))
            }
        }
    }

    fn pattern(&mut self) -> P<Pat> {
        let p = self.pattern_plain()?;
        Ok(p)
    }

    fn pattern_plain(&mut self) -> P<Pat> {
        if self.eat("...") {
            return Ok(Pat::Rest(Box::new(self.pattern_plain()?)));
        }
        if self.eat("[") {
            let mut v = Vec::new();
            while !self.eat("]") {
                if self.eat(",") {
                    v.push(None);
                    continue;
                }
                v.push(Some(self.param()?));
                if !self.is("]") {
                    self.want(",")?;
                }
            }
            return Ok(Pat::Arr(v));
        }
        if self.eat("{") {
            let mut v = Vec::new();
            while !self.eat("}") {
                let k = self.name()?;
                let mut p = if self.eat(":") { self.pattern_plain()? } else { Pat::Id(k) };
                if self.eat("=") {
                    p = Pat::Def(Box::new(p), self.assign()?);
                }
                v.push((k, p));
                if !self.is("}") {
                    self.want(",")?;
                }
            }
            return Ok(Pat::Obj(v));
        }
        Ok(Pat::Id(self.name()?))
    }

    /// a pattern with its default
    fn param(&mut self) -> P<Pat> {
        let p = self.pattern_plain()?;
        if self.eat("=") { Ok(Pat::Def(Box::new(p), self.assign()?)) } else { Ok(p) }
    }

    /// from the parameter list on
    fn func_rest(&mut self, arrow: bool) -> P<Rc<FuncDef>> {
        self.want("(")?;
        let mut params = Vec::new();
        while !self.eat(")") {
            params.push(self.param()?);
            if !self.is(")") {
                self.want(",")?;
            }
        }
        Ok(Rc::new(FuncDef { params, body: self.block()?, arrow }))
    }

    fn arrow_body(&mut self, params: Vec<Pat>) -> P<Ex> {
        self.want("=>")?;
        let body = if self.is("{") { self.block()? } else { vec![St::Return(Some(self.assign()?))] };
        Ok(Ex::Func(Rc::new(FuncDef { params, body, arrow: true })))
    }

    fn class_rest(&mut self) -> P<Rc<ClassDef>> {
        if self.is_id("extends") {
            return Err("extends".into());
        }
        self.want("{")?;
        let mut c = ClassDef { fields: Vec::new(), methods: Vec::new(), ctor: None };
        while !self.eat("}") {
            if self.eat(";") {
                continue;
            }
            let n = self.name()?;
            if self.is("(") {
                let f = self.func_rest(false)?;
                if &*self.atoms.name(n) == "constructor" { c.ctor = Some(f) } else { c.methods.push((n, f)) }
            } else {
                let e = if self.eat("=") { Some(self.assign()?) } else { None };
                self.semi();
                c.fields.push((n, e));
            }
        }
        Ok(Rc::new(c))
    }

    fn expr(&mut self) -> P<Ex> {
        let mut e = self.assign()?;
        let mut n = 0;
        while self.eat(",") {
            links(&mut n)?;
            e = Ex::Seq(Box::new(e), Box::new(self.assign()?));
        }
        Ok(e)
    }

    /// Is the `(` here an arrow function's parameter list?
    fn arrow_ahead(&self) -> bool {
        let (mut d, mut k) = (0, self.i);
        while let Some(t) = self.t.get(k) {
            match &t.t {
                T::P("(" | "[" | "{") => d += 1,
                T::P(")" | "]" | "}") => {
                    d -= 1;
                    if d == 0 {
                        return matches!(self.t.get(k + 1).map(|t| &t.t), Some(T::P("=>")));
                    }
                }
                _ => {}
            }
            k += 1;
        }
        false
    }

    fn assign(&mut self) -> P<Ex> {
        self.inside(Self::assign_at)
    }

    fn assign_at(&mut self) -> P<Ex> {
        if self.is_id("async") && matches!(self.peek_at(1), T::P("(") | T::Id(_)) {
            self.i += 1;
        }
        if matches!(self.peek(), T::Id(_)) && matches!(self.peek_at(1), T::P("=>")) {
            let p = Pat::Id(self.name()?);
            return self.arrow_body(vec![p]);
        }
        if self.is("(") && self.arrow_ahead() {
            self.i += 1;
            let mut params = Vec::new();
            while !self.eat(")") {
                params.push(self.param()?);
                if !self.is(")") {
                    self.want(",")?;
                }
            }
            return self.arrow_body(params);
        }
        let l = self.cond()?;
        let op = match self.peek() {
            T::P("=") => None,
            T::P("+=") => Some(Op::Add),
            T::P("-=") => Some(Op::Sub),
            T::P("*=") => Some(Op::Mul),
            T::P("/=") => Some(Op::Div),
            T::P("%=") => Some(Op::Rem),
            T::P("**=") => Some(Op::Pow),
            T::P("&&=") => Some(Op::And),
            T::P("||=") => Some(Op::Or),
            T::P("??=") => Some(Op::Nul),
            T::P("|=") => Some(Op::BitOr),
            T::P("&=") => Some(Op::BitAnd),
            _ => return Ok(l),
        };
        if !matches!(l, Ex::Id(_) | Ex::Member(..) | Ex::Index(..) | Ex::Arr(_) | Ex::Obj(_)) {
            return Err(format!("assignment to an expression (token {})", self.i));
        }
        self.i += 1;
        let r = self.assign()?;
        Ok(Ex::Assign(op, Box::new(l), Box::new(r)))
    }

    fn cond(&mut self) -> P<Ex> {
        let c = self.binary(0)?;
        if !self.eat("?") {
            return Ok(c);
        }
        let a = self.assign()?;
        self.want(":")?;
        let b = self.assign()?;
        Ok(Ex::Cond(Box::new(c), Box::new(a), Box::new(b)))
    }

    fn op(&self) -> Option<(Op, u8)> {
        Some(match self.peek() {
            T::P(p) => match *p {
                "??" => (Op::Nul, 1),
                "||" => (Op::Or, 2),
                "&&" => (Op::And, 3),
                "|" => (Op::BitOr, 4),
                "^" => (Op::BitXor, 5),
                "&" => (Op::BitAnd, 6),
                "==" => (Op::Eq, 7),
                "!=" => (Op::Ne, 7),
                "===" => (Op::Same, 7),
                "!==" => (Op::NotSame, 7),
                "<" => (Op::Lt, 8),
                ">" => (Op::Gt, 8),
                "<=" => (Op::Le, 8),
                ">=" => (Op::Ge, 8),
                "<<" => (Op::Shl, 9),
                ">>" => (Op::Shr, 9),
                ">>>" => (Op::Ushr, 9),
                "+" => (Op::Add, 10),
                "-" => (Op::Sub, 10),
                "*" => (Op::Mul, 11),
                "/" => (Op::Div, 11),
                "%" => (Op::Rem, 11),
                "**" => (Op::Pow, 12),
                _ => return None,
            },
            T::Id(w) if &**w == "in" => (Op::In, 8),
            T::Id(w) if &**w == "instanceof" => (Op::Inst, 8),
            _ => return None,
        })
    }

    fn binary(&mut self, min: u8) -> P<Ex> {
        let mut l = self.unary()?;
        let mut n = 0;
        while let Some((op, p)) = self.op() {
            if p < min {
                break;
            }
            links(&mut n)?;
            self.i += 1;
            // ** binds to the right
            let r = self.binary(if op == Op::Pow { p } else { p + 1 })?;
            l = Ex::Bin(op, Box::new(l), Box::new(r));
        }
        Ok(l)
    }

    fn unary(&mut self) -> P<Ex> {
        self.inside(Self::unary_at)
    }

    fn unary_at(&mut self) -> P<Ex> {
        let k = self.peek().clone();
        let mk: Option<fn(Box<Ex>) -> Ex> = match &k {
            T::P("!") => Some(Ex::Not),
            T::P("-") => Some(Ex::Neg),
            T::P("+") => Some(Ex::Plus),
            T::Id(w) => match &**w {
                "typeof" => Some(Ex::Typeof),
                "void" => Some(Ex::Void),
                "delete" => Some(Ex::Delete),
                "await" => Some(|e| *e),
                _ => None,
            },
            _ => None,
        };
        if let Some(mk) = mk {
            self.i += 1;
            return Ok(mk(Box::new(self.unary()?)));
        }
        if let T::P(p @ ("++" | "--")) = k {
            self.i += 1;
            let e = self.unary()?;
            return Ok(Ex::Update(if p == "++" { 1.0 } else { -1.0 }, true, Box::new(e)));
        }
        let e = self.postfix()?;
        if let Some(Tok { t: T::P(p @ ("++" | "--")), nl: false }) = self.t.get(self.i) {
            let d = if *p == "++" { 1.0 } else { -1.0 };
            self.i += 1;
            return Ok(Ex::Update(d, false, Box::new(e)));
        }
        Ok(e)
    }

    fn call_args(&mut self) -> P<Vec<(bool, Ex)>> {
        // after the "("
        let mut a = Vec::new();
        while !self.eat(")") {
            let s = self.eat("...");
            a.push((s, self.assign()?));
            if !self.is(")") {
                self.want(",")?;
            }
        }
        Ok(a)
    }

    fn postfix(&mut self) -> P<Ex> {
        let mut e = self.primary()?;
        let mut chain = false;
        let mut n = 0;
        loop {
            links(&mut n)?;
            if self.eat(".") {
                e = Ex::Member(Box::new(e), self.name()?, false);
            } else if self.eat("?.") {
                chain = true;
                e = if self.eat("(") {
                    Ex::Call(Box::new(e), self.call_args()?, true)
                } else if self.eat("[") {
                    let k = self.expr()?;
                    self.want("]")?;
                    Ex::Index(Box::new(e), Box::new(k), true)
                } else {
                    Ex::Member(Box::new(e), self.name()?, true)
                };
            } else if self.eat("[") {
                let k = self.expr()?;
                self.want("]")?;
                e = Ex::Index(Box::new(e), Box::new(k), false);
            } else if self.eat("(") {
                e = Ex::Call(Box::new(e), self.call_args()?, false);
            } else {
                return Ok(if chain { Ex::Chain(Box::new(e)) } else { e });
            }
        }
    }

    fn primary(&mut self) -> P<Ex> {
        let t = self.peek().clone();
        self.i += 1;
        Ok(match t {
            T::Num(n) => Ex::Lit(Val::Num(n)),
            T::Str(s) => Ex::Lit(Val::Str(s)),
            T::Regex => Ex::Lit(Val::Undef),
            T::Tpl(texts, parts) => {
                let mut v = Vec::new();
                for t in parts {
                    let mut p = Parser { t, i: 0, deep: self.deep + 1, atoms: self.atoms };
                    v.push(p.expr()?);
                }
                Ex::Tpl(texts, v)
            }
            T::P("(") => {
                let e = self.expr()?;
                self.want(")")?;
                e
            }
            T::P("[") => {
                let mut v = Vec::new();
                while !self.eat("]") {
                    if self.eat(",") {
                        v.push((false, Ex::Lit(Val::Undef)));
                        continue;
                    }
                    let s = self.eat("...");
                    v.push((s, self.assign()?));
                    if !self.is("]") {
                        self.want(",")?;
                    }
                }
                Ex::Arr(v)
            }
            T::P("{") => {
                let mut v = Vec::new();
                while !self.eat("}") {
                    if self.eat("...") {
                        v.push(Prop::Spread(self.assign()?));
                    } else {
                        let k = match self.peek().clone() {
                            T::Str(s) => { self.i += 1; Key::Name(self.atoms.get(&s)) }
                            T::Num(n) => { self.i += 1; Key::Name(self.atoms.get(&num_text(n))) }
                            T::P("[") => {
                                self.i += 1;
                                let e = self.expr()?;
                                self.want("]")?;
                                Key::Expr(e)
                            }
                            _ => Key::Name(self.name()?),
                        };
                        if self.is("(") {
                            v.push(Prop::Set(k, Ex::Func(self.func_rest(false)?)));
                        } else if self.eat(":") {
                            v.push(Prop::Set(k, self.assign()?));
                        } else if let Key::Name(a) = k {
                            v.push(Prop::Set(Key::Name(a), Ex::Id(a)));
                        } else {
                            return Err("bad object".into());
                        }
                    }
                    if !self.is("}") {
                        self.want(",")?;
                    }
                }
                Ex::Obj(v)
            }
            T::Id(w) => match &*w {
                "true" => Ex::Lit(Val::Bool(true)),
                "false" => Ex::Lit(Val::Bool(false)),
                "null" => Ex::Lit(Val::Null),
                "undefined" => Ex::Lit(Val::Undef),
                "NaN" => Ex::Lit(Val::Num(f64::NAN)),
                "Infinity" => Ex::Lit(Val::Num(f64::INFINITY)),
                "this" => Ex::This,
                "function" => {
                    if !self.is("(") {
                        self.name()?;
                    }
                    Ex::Func(self.func_rest(false)?)
                }
                "class" => {
                    if !self.is("{") {
                        self.name()?;
                    }
                    Ex::Class(self.class_rest()?)
                }
                "new" => {
                    let mut c = self.primary()?;
                    while self.eat(".") {
                        c = Ex::Member(Box::new(c), self.name()?, false);
                    }
                    let a = if self.eat("(") { self.call_args()? } else { Vec::new() };
                    Ex::New(Box::new(c), a)
                }
                _ => Ex::Id(self.atoms.get(&w)),
            },
            t => return Err(format!("unexpected {t:?} (token {})", self.i - 1)),
        })
    }
}

// ------------------------------------------------------------ interpreter --

enum Flow {
    Next,
    Break,
    Continue,
    Return(Val),
}

type F = Result<Flow, Val>;

/// A callback to run later: when (ms, or frames left), its id.
struct Timer {
    id: f64,
    at: f64,
    /// 0 = once
    every: f64,
    frames: u32,
    f: Val,
}

pub struct Js {
    pub atoms: Atoms,
    pub globals: HashMap<Atom, Val>,
    root: Rc<Scope>,
    pub dom: crate::domjs::Dom,
    timers: Vec<Timer>,
    next_id: f64,
    /// Date.now(), ms
    pub now: f64,
    /// `window.addEventListener("load", f)`
    pub on_load: Vec<Val>,
    steps: Cell<u32>,
    /// expressions inside expressions right now, calls included
    deep: Cell<u32>,
    a_length: Atom,
}

/// steps one call from outside may take (the heaviest page needs ~20 000)
const STEP_LIMIT: u32 = 2_000_000;
/// how deep expressions and calls may nest: a mod's page that calls itself
/// for ever must end in a script exception, not on the end of the stack
const DEEP_LIMIT: u32 = 150;
/// the same for the parser, and how long a chain (a + b + c ..., a.b.c ...) may get
const NEST_LIMIT: u32 = 60;
const CHAIN_LIMIT: u32 = 500;
/// the longest string a script may make, bytes
const MAX_TEXT: usize = 1 << 20;
/// what stops a page for good (dash.rs)
pub const TOO_LONG: &str = "the script ran too long";

pub fn err(s: impl AsRef<str>) -> Val {
    Val::str(s.as_ref())
}

impl Js {
    pub fn new(dom: crate::domjs::Dom) -> Js {
        let mut atoms = Atoms { names: Vec::new(), ix: HashMap::new() };
        let mut globals = HashMap::new();
        for (n, v) in [
            ("window", Host::Window), ("globalThis", Host::Window), ("document", Host::Document),
            ("Math", Host::Ns(Ns::Math)), ("Object", Host::Ns(Ns::Object)), ("Array", Host::Ns(Ns::Array)),
            ("Date", Host::Ns(Ns::Date)), ("Number", Host::Ns(Ns::Number)), ("String", Host::Ns(Ns::String)),
            ("console", Host::Ns(Ns::Console)), ("engine", Host::Ns(Ns::Engine)), ("ksUI", Host::Ns(Ns::KsUi)),
            ("$", Host::Ns(Ns::Dollar)),
        ] {
            globals.insert(atoms.get(n), Val::Host(v));
        }
        for f in ["setTimeout", "clearTimeout", "setInterval", "clearInterval", "requestAnimationFrame", "cancelAnimationFrame",
                  "parseInt", "parseFloat", "isNaN", "Boolean"] {
            let a = atoms.get(f);
            globals.insert(a, Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Method(Val::Host(Host::Window), a) })));
        }
        let a_length = atoms.get("length");
        Js {
            atoms, globals, dom, timers: Vec::new(), next_id: 1.0, now: 0.0, on_load: Vec::new(), steps: Cell::new(0), deep: Cell::new(0), a_length,
            root: Rc::new(Scope { vars: RefCell::new(Vec::new()), this: Some(Val::Host(Host::Window)), parent: None }),
        }
    }

    pub fn parse(&mut self, src: &str) -> Result<Vec<St>, String> {
        let b: Vec<char> = src.chars().collect();
        let t = lex(&b)?;
        Parser { t, i: 0, deep: 0, atoms: &mut self.atoms }.program()
    }

    pub fn parse_expr(&mut self, src: &str) -> Result<Ex, String> {
        let b: Vec<char> = src.chars().collect();
        let t = lex(&b)?;
        let mut p = Parser { t, i: 0, deep: 0, atoms: &mut self.atoms };
        let e = p.expr()?;
        p.semi();
        if matches!(p.peek(), T::End) { Ok(e) } else { Err(format!("more after the expression: {:?}", p.peek())) }
    }

    /// Run a script at the top level.
    pub fn run(&mut self, src: &str) -> Result<(), String> {
        let p = self.parse(src)?;
        self.steps.set(0);
        let root = self.root.clone();
        self.stmts(&p, &root).map(|_| ()).map_err(|e| e.text())
    }

    /// Evaluate a parsed expression at the top level.
    pub fn eval_top(&mut self, e: &Ex) -> R {
        self.steps.set(0);
        let root = self.root.clone();
        self.ev(e, &root)
    }

    pub fn atom(&mut self, s: &str) -> Atom {
        self.atoms.get(s)
    }

    pub fn global(&mut self, s: &str) -> Val {
        let a = self.atoms.get(s);
        self.globals.get(&a).cloned().unwrap_or(Val::Undef)
    }

    pub fn call_from_outside(&mut self, f: &Val, args: &[Val]) -> R {
        self.steps.set(0);
        self.call(f, Val::Undef, args)
    }

    // ---- timers ----

    fn timer(&mut self, f: Val, wait: f64, every: f64, frames: u32) -> Val {
        let id = self.next_id;
        self.next_id += 1.0;
        // (a page that starts one a frame and never stops any)
        if self.timers.len() >= 1000 {
            return Val::Num(id);
        }
        self.timers.push(Timer { id, at: self.now + wait, every, frames, f });
        Val::Num(id)
    }

    /// Move the page's clock to `now` (ms) by one frame, and run what is due.
    /// Err: only a callback that never ended.
    pub fn frame(&mut self, now: f64) -> Result<(), Val> {
        self.now = now;
        for t in &mut self.timers {
            t.frames = t.frames.saturating_sub(1);
        }
        let last = self.next_id;
        while let Some(k) = self.timers.iter().position(|t| t.frames == 0 && t.at <= now && t.id < last) {
            let t = self.timers.remove(k);
            if t.every > 0.0 {
                let at = now + t.every;
                self.next_id += 1.0;
                self.timers.push(Timer { id: t.id, at, every: t.every, frames: 0, f: t.f.clone() });
            }
            if let Err(e) = self.call_from_outside(&t.f, &[]) {
                if e.text() == TOO_LONG {
                    return Err(e);
                }
            }
        }
        Ok(())
    }

    // ---- properties ----

    fn plain_get(o: &Obj, k: Atom) -> Option<Val> {
        o.props.borrow().iter().find(|p| p.0 == k).map(|p| p.1.clone())
    }

    pub fn set_prop(o: &Obj, k: Atom, v: Val) {
        let mut p = o.props.borrow_mut();
        match p.iter_mut().find(|p| p.0 == k) {
            Some(p) => p.1 = v,
            None => p.push((k, v)),
        }
    }

    fn method(&self, of: &Val, k: Atom) -> Val {
        Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Method(of.clone(), k) }))
    }

    pub fn get(&mut self, o: &Val, k: Atom) -> R {
        match o {
            Val::Obj(ob) => {
                if let Some(v) = Self::plain_get(ob, k) {
                    return Ok(v);
                }
                if let Kind::Array(a) = &ob.kind {
                    if k == self.a_length {
                        return Ok(Val::Num(a.borrow().len() as f64));
                    }
                }
                Ok(Val::Undef)
            }
            Val::Str(s) if k == self.a_length => Ok(Val::Num(s.chars().count() as f64)),
            Val::Host(Host::Window) => match self.globals.get(&k) {
                Some(v) => Ok(v.clone()),
                None => Ok(self.window_get(k)),
            },
            Val::Host(h) => {
                let n = self.atoms.name(k);
                if let Host::Ns(ns) = h {
                    return Ok(match (ns, &*n) {
                        (Ns::Math, "PI") => Val::Num(std::f64::consts::PI),
                        (Ns::Math, "E") => Val::Num(std::f64::consts::E),
                        (Ns::Engine, "whenReady") => Val::Host(Host::Ns(Ns::Ready)),
                        // every write goes through: the DOM drops equal ones
                        (Ns::KsUi, "dedupDomWrites") => Val::Bool(false),
                        _ => self.method(o, k),
                    });
                }
                match self.dom.get(*h, &n) {
                    Some(v) => Ok(v),
                    None => Ok(match h {
                        Host::El(i) => self.dom.expando(*i).and_then(|e| Self::plain_get(&e, k)).unwrap_or(Val::Undef),
                        _ => Val::Undef,
                    }),
                }
            }
            Val::Undef | Val::Null => Err(err(format!("reading {} of {}", self.atoms.name(k), o.text()))),
            _ => Ok(Val::Undef),
        }
    }

    /// what the shared script defines on window with a getter
    fn window_get(&mut self, k: Atom) -> Val {
        match &*self.atoms.name(k) {
            "DisplayPage" => self.dom.body_data("data-page"),
            "DisplayMode" => self.dom.body_data("data-mode"),
            _ => Val::Undef,
        }
    }

    fn get_index(&mut self, o: &Val, k: &Val) -> R {
        if let (Some(a), Val::Num(n)) = (o.array(), k) {
            return Ok(if *n >= 0.0 { a.borrow().get(*n as usize).cloned().unwrap_or(Val::Undef) } else { Val::Undef });
        }
        if let (Val::Str(s), Val::Num(n)) = (o, k) {
            return Ok(s.chars().nth(*n as usize).map_or(Val::Undef, |c| Val::str(&c.to_string())));
        }
        let t = k.text();
        if let (Some(a), Ok(n)) = (o.array(), t.parse::<usize>()) {
            return Ok(a.borrow().get(n).cloned().unwrap_or(Val::Undef));
        }
        let a = self.atoms.get(&t);
        self.get(o, a)
    }

    pub fn set(&mut self, o: &Val, k: Atom, v: Val) -> Result<(), Val> {
        match o {
            Val::Obj(ob) => {
                if let Kind::Array(a) = &ob.kind {
                    if k == self.a_length {
                        a.borrow_mut().resize(v.num().max(0.0) as usize, Val::Undef);
                        return Ok(());
                    }
                }
                Self::set_prop(ob, k, v);
                Ok(())
            }
            Val::Host(Host::Window) => {
                self.globals.insert(k, v);
                Ok(())
            }
            Val::Host(Host::Ns(_)) => Ok(()),
            Val::Host(h) => {
                let n = self.atoms.name(k);
                if !self.dom.set(*h, &n, &v) {
                    if let Host::El(i) = h {
                        Self::set_prop(&self.dom.expando_mut(*i), k, v);
                    }
                }
                Ok(())
            }
            Val::Undef | Val::Null => Err(err(format!("setting {} of {}", self.atoms.name(k), o.text()))),
            _ => Ok(()),
        }
    }

    fn set_index(&mut self, o: &Val, k: &Val, v: Val) -> Result<(), Val> {
        if let (Some(a), Val::Num(n)) = (o.array(), k) {
            let (mut a, n) = (a.borrow_mut(), *n as usize);
            if n >= a.len() {
                if n > 100_000 {
                    return Err(err("array too long"));
                }
                a.resize(n + 1, Val::Undef);
            }
            a[n] = v;
            return Ok(());
        }
        let a = self.atoms.get(&k.text());
        self.set(o, a, v)
    }

    fn lookup(&mut self, k: Atom, s: &Rc<Scope>) -> R {
        let mut at = Some(s);
        while let Some(sc) = at {
            if let Some(p) = sc.vars.borrow().iter().find(|p| p.0 == k) {
                return Ok(p.1.clone());
            }
            at = sc.parent.as_ref();
        }
        if let Some(v) = self.globals.get(&k) {
            return Ok(v.clone());
        }
        match self.window_get(k) {
            Val::Undef => Err(err(format!("{} is not defined", self.atoms.name(k)))),
            v => Ok(v),
        }
    }

    fn assign_id(&mut self, k: Atom, v: Val, s: &Rc<Scope>) {
        let mut at = Some(s);
        while let Some(sc) = at {
            if let Some(p) = sc.vars.borrow_mut().iter_mut().find(|p| p.0 == k) {
                p.1 = v;
                return;
            }
            at = sc.parent.as_ref();
        }
        self.globals.insert(k, v);
    }

    fn declare(&mut self, k: Atom, v: Val, s: &Rc<Scope>) {
        if Rc::ptr_eq(s, &self.root) {
            self.globals.insert(k, v);
            return;
        }
        let mut vars = s.vars.borrow_mut();
        match vars.iter_mut().find(|p| p.0 == k) {
            Some(p) => p.1 = v,
            None => vars.push((k, v)),
        }
    }

    fn bind(&mut self, p: &Pat, v: Val, s: &Rc<Scope>) -> Result<(), Val> {
        match p {
            Pat::Id(a) => self.declare(*a, v, s),
            Pat::Def(p, d) => {
                let v = if matches!(v, Val::Undef) { self.ev(d, s)? } else { v };
                self.bind(p, v, s)?;
            }
            Pat::Obj(f) => {
                for (k, p) in f {
                    let x = self.get(&v, *k)?;
                    self.bind(p, x, s)?;
                }
            }
            Pat::Arr(f) => {
                let list = self.list(&v)?;
                for (i, p) in f.iter().enumerate() {
                    match p {
                        Some(Pat::Rest(p)) => self.bind(p, Val::arr(list.get(i..).unwrap_or(&[]).to_vec()), s)?,
                        Some(p) => self.bind(p, list.get(i).cloned().unwrap_or(Val::Undef), s)?,
                        None => {}
                    }
                }
            }
            Pat::Rest(p) => self.bind(p, v, s)?,
        }
        Ok(())
    }

    /// what spreading or `of` walks over
    fn list(&self, v: &Val) -> Result<Vec<Val>, Val> {
        match v {
            Val::Str(s) => { self.charge(s.len())?; Ok(s.chars().map(|c| Val::str(&c.to_string())).collect()) }
            v => match v.array() {
                Some(a) => { self.charge(a.borrow().len())?; Ok(a.borrow().clone()) }
                None => Err(err("not a list")),
            },
        }
    }

    // ---- calls ----

    pub fn call(&mut self, f: &Val, this: Val, args: &[Val]) -> R {
        match f {
            Val::Host(Host::Ns(Ns::Number)) => return Ok(Val::Num(args.first().map_or(0.0, Val::num))),
            Val::Host(Host::Ns(Ns::String)) => return Ok(Val::str(&args.first().map_or(String::new(), Val::text))),
            _ => {}
        }
        let Val::Obj(o) = f else { return Err(err(format!("{} is not a function", f.text()))) };
        match &o.kind {
            Kind::Func { def, scope } => {
                let s = Rc::new(Scope {
                    vars: RefCell::new(Vec::with_capacity(def.params.len() + 4)),
                    this: if def.arrow { None } else { Some(this) },
                    parent: Some(scope.clone()),
                });
                self.enter(def, &s, args)
            }
            Kind::Method(of, k) => {
                let (of, k) = (of.clone(), *k);
                self.builtin(&of, k, args)
            }
            _ => Err(err("not a function")),
        }
    }

    fn enter(&mut self, def: &Rc<FuncDef>, s: &Rc<Scope>, args: &[Val]) -> R {
        for (i, p) in def.params.iter().enumerate() {
            match p {
                Pat::Rest(p) => self.bind(p, Val::arr(args.get(i..).unwrap_or(&[]).to_vec()), s)?,
                p => self.bind(p, args.get(i).cloned().unwrap_or(Val::Undef), s)?,
            }
        }
        let r = self.stmts(&def.body, s);
        // functions declared in here and kept by nobody hold the scope that
        // holds them: let go, or each call leaks both
        let own = s.vars.borrow().iter().filter(|v| matches!(&v.1, Val::Obj(o)
            if Rc::strong_count(o) == 1 && matches!(&o.kind, Kind::Func { scope, .. } if Rc::ptr_eq(scope, s)))).count();
        if own > 0 && Rc::strong_count(s) == own + 1 {
            let v = std::mem::take(&mut *s.vars.borrow_mut());
            drop(v);
        }
        match r? {
            Flow::Return(v) => Ok(v),
            _ => Ok(Val::Undef),
        }
    }

    fn args(&mut self, a: &[(bool, Ex)], s: &Rc<Scope>) -> Result<Vec<Val>, Val> {
        let mut v = Vec::with_capacity(a.len());
        for (spread, e) in a {
            let x = self.ev(e, s)?;
            if *spread { v.extend(self.list(&x)?) } else { v.push(x) }
        }
        Ok(v)
    }

    fn construct(&mut self, c: &Val, args: &[Val]) -> R {
        match c {
            Val::Host(Host::Ns(Ns::Date)) => Ok(Val::Obj(Rc::new(Obj {
                props: RefCell::new(Vec::new()), kind: Kind::Date(args.first().map_or(self.now, Val::num)) }))),
            Val::Host(Host::Ns(Ns::Array)) => Ok(match args {
                [Val::Num(n)] => Val::arr(vec![Val::Undef; (*n).clamp(0.0, 1e5) as usize]),
                a => Val::arr(a.to_vec()),
            }),
            Val::Obj(o) => match &o.kind {
                Kind::Class { def, scope } => {
                    let me = Val::obj(Vec::new());
                    let s = Rc::new(Scope { vars: RefCell::new(Vec::new()), this: Some(me.clone()), parent: Some(scope.clone()) });
                    let Val::Obj(mo) = &me else { unreachable!() };
                    for (k, f) in &def.methods {
                        Self::set_prop(mo, *k, Self::closure(f, &s));
                    }
                    for (k, e) in &def.fields {
                        let v = match e { Some(e) => self.ev(e, &s)?, None => Val::Undef };
                        Self::set_prop(mo, *k, v);
                    }
                    if let Some(f) = &def.ctor {
                        self.enter(f, &Rc::new(Scope { vars: RefCell::new(Vec::new()), this: Some(me.clone()), parent: Some(s) }), args)?;
                    }
                    Ok(me)
                }
                Kind::Func { .. } => {
                    let me = Val::obj(Vec::new());
                    let r = self.call(c, me.clone(), args)?;
                    Ok(if matches!(r, Val::Obj(_)) { r } else { me })
                }
                _ => Err(err("not a constructor")),
            },
            _ => Err(err("not a constructor")),
        }
    }

    fn closure(f: &Rc<FuncDef>, s: &Rc<Scope>) -> Val {
        Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Func { def: f.clone(), scope: s.clone() } }))
    }

    // ---- statements ----

    fn stmts(&mut self, b: &[St], s: &Rc<Scope>) -> F {
        for st in b {
            if let St::Func(n, f) = st {
                let c = Self::closure(f, s);
                self.declare(*n, c, s);
            }
        }
        for st in b {
            match self.st(st, s)? {
                Flow::Next => {}
                f => return Ok(f),
            }
        }
        Ok(Flow::Next)
    }

    fn sub(s: &Rc<Scope>) -> Rc<Scope> {
        Rc::new(Scope { vars: RefCell::new(Vec::new()), this: None, parent: Some(s.clone()) })
    }

    fn step(&self) -> Result<(), Val> {
        let n = self.steps.get() + 1;
        self.steps.set(n);
        if n > STEP_LIMIT { Err(err(TOO_LONG)) } else { Ok(()) }
    }

    /// Making or walking `n` things costs steps, before it is done: doubling
    /// a list or a string forty times would fill the memory in forty steps.
    fn charge(&self, n: usize) -> Result<(), Val> {
        self.steps.set(self.steps.get().saturating_add(u32::try_from(n).unwrap_or(u32::MAX)));
        if self.steps.get() > STEP_LIMIT { Err(err(TOO_LONG)) } else { Ok(()) }
    }

    fn charge_text(&self, bytes: usize) -> Result<(), Val> {
        if bytes > MAX_TEXT {
            return Err(err("the string is too long"));
        }
        self.charge(bytes / 64)
    }

    fn st(&mut self, st: &St, s: &Rc<Scope>) -> F {
        match st {
            St::Ex(e) => { self.ev(e, s)?; }
            St::Var(v) => {
                for (p, e) in v {
                    let x = match e { Some(e) => self.ev(e, s)?, None => Val::Undef };
                    self.bind(p, x, s)?;
                }
            }
            St::Func(..) | St::None => {}
            St::Class(n, c) => {
                let v = Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Class { def: c.clone(), scope: s.clone() } }));
                self.declare(*n, v, s);
            }
            St::If(c, a, b) => {
                if self.ev(c, s)?.truthy() {
                    return self.st(a, s);
                }
                if let Some(b) = b {
                    return self.st(b, s);
                }
            }
            St::Block(b) => {
                let decl = b.iter().any(|x| matches!(x, St::Var(_) | St::Func(..) | St::Class(..)));
                return if decl { self.stmts(b, &Self::sub(s)) } else { self.stmts(b, s) };
            }
            St::For(i, c, step, b) => {
                let s = Self::sub(s);
                if let Some(i) = i {
                    self.st(i, &s)?;
                }
                loop {
                    self.step()?;
                    if let Some(c) = c {
                        if !self.ev(c, &s)?.truthy() {
                            break;
                        }
                    }
                    match self.st(b, &s)? {
                        Flow::Break => break,
                        f @ Flow::Return(_) => return Ok(f),
                        _ => {}
                    }
                    if let Some(e) = step {
                        self.ev(e, &s)?;
                    }
                }
            }
            St::Each(p, keys, e, b) => {
                let v = self.ev(e, s)?;
                let list = if *keys { self.keys(&v) } else { self.list(&v)? };
                for x in list {
                    self.step()?;
                    let s = Self::sub(s);
                    self.bind(p, x, &s)?;
                    match self.st(b, &s)? {
                        Flow::Break => break,
                        f @ Flow::Return(_) => return Ok(f),
                        _ => {}
                    }
                }
            }
            St::While(c, b) => {
                while self.ev(c, s)?.truthy() {
                    self.step()?;
                    match self.st(b, s)? {
                        Flow::Break => break,
                        f @ Flow::Return(_) => return Ok(f),
                        _ => {}
                    }
                }
            }
            St::Do(b, c) => loop {
                self.step()?;
                match self.st(b, s)? {
                    Flow::Break => break,
                    f @ Flow::Return(_) => return Ok(f),
                    _ => {}
                }
                if !self.ev(c, s)?.truthy() {
                    break;
                }
            },
            St::Return(e) => return Ok(Flow::Return(match e { Some(e) => self.ev(e, s)?, None => Val::Undef })),
            St::Break => return Ok(Flow::Break),
            St::Continue => return Ok(Flow::Continue),
            St::Throw(e) => {
                let v = self.ev(e, s)?;
                return Err(v);
            }
            St::Try(a, c, f) => {
                let mut r = self.stmts(a, &Self::sub(s));
                if let (Err(e), Some((p, b))) = (&r, c) {
                    let sc = Self::sub(s);
                    if let Some(p) = p {
                        self.bind(p, e.clone(), &sc)?;
                    }
                    r = self.stmts(b, &sc);
                }
                if let Some(f) = f {
                    match self.stmts(f, &Self::sub(s))? {
                        Flow::Next => {}
                        x => return Ok(x),
                    }
                }
                return r;
            }
            St::Switch(e, cases) => {
                let v = self.ev(e, s)?;
                let s = Self::sub(s);
                let mut at = None;
                for (i, (c, _)) in cases.iter().enumerate() {
                    if let Some(c) = c {
                        let x = self.ev(c, &s)?;
                        if same(&x, &v) {
                            at = Some(i);
                            break;
                        }
                    }
                }
                if let Some(i) = at.or_else(|| cases.iter().position(|c| c.0.is_none())) {
                    for (_, b) in &cases[i..] {
                        match self.stmts(b, &s)? {
                            Flow::Next => {}
                            Flow::Break => break,
                            f => return Ok(f),
                        }
                    }
                }
            }
        }
        Ok(Flow::Next)
    }

    // ---- expressions ----

    fn this(&self, s: &Rc<Scope>) -> Val {
        let mut at = Some(s);
        while let Some(sc) = at {
            if let Some(t) = &sc.this {
                return t.clone();
            }
            at = sc.parent.as_ref();
        }
        Val::Undef
    }

    fn ev(&mut self, e: &Ex, s: &Rc<Scope>) -> R {
        self.step()?;
        let d = self.deep.get();
        if d >= DEEP_LIMIT {
            return Err(err("too much recursion"));
        }
        self.deep.set(d + 1);
        let r = self.ev_at(e, s);
        self.deep.set(d);
        r
    }

    fn ev_at(&mut self, e: &Ex, s: &Rc<Scope>) -> R {
        Ok(match e {
            Ex::Lit(v) => v.clone(),
            Ex::Id(a) => return self.lookup(*a, s),
            Ex::This => self.this(s),
            Ex::Tpl(t, p) => {
                let mut o = t[0].to_string();
                for (e, t) in p.iter().zip(&t[1..]) {
                    let v = self.ev(e, s)?;
                    o.push_str(&v.text());
                    o.push_str(t);
                    self.charge_text(o.len())?;
                }
                Val::str(&o)
            }
            Ex::Arr(a) => Val::arr(self.args(a, s)?),
            Ex::Obj(ps) => {
                let v = Val::obj(Vec::with_capacity(ps.len()));
                let Val::Obj(o) = &v else { unreachable!() };
                for p in ps {
                    match p {
                        Prop::Set(k, e) => {
                            let k = match k {
                                Key::Name(a) => *a,
                                Key::Expr(e) => { let t = self.ev(e, s)?.text(); self.atoms.get(&t) }
                            };
                            let x = self.ev(e, s)?;
                            Self::set_prop(o, k, x);
                        }
                        Prop::Spread(e) => {
                            if let Val::Obj(f) = self.ev(e, s)? {
                                for (k, x) in f.props.borrow().iter() {
                                    Self::set_prop(o, *k, x.clone());
                                }
                            }
                        }
                    }
                }
                v
            }
            Ex::Func(f) => Self::closure(f, s),
            Ex::Class(c) => Val::Obj(Rc::new(Obj { props: RefCell::new(Vec::new()), kind: Kind::Class { def: c.clone(), scope: s.clone() } })),
            Ex::Not(e) => Val::Bool(!self.ev(e, s)?.truthy()),
            Ex::Neg(e) => Val::Num(-self.ev(e, s)?.num()),
            Ex::Plus(e) => Val::Num(self.ev(e, s)?.num()),
            Ex::Void(e) => { self.ev(e, s)?; Val::Undef }
            Ex::Typeof(e) => {
                // (an undeclared name is no error here)
                let v = match &**e { Ex::Id(a) => self.lookup(*a, s).unwrap_or(Val::Undef), e => self.ev(e, s)? };
                Val::str(match &v {
                    Val::Undef | Val::Short => "undefined",
                    Val::Bool(_) => "boolean",
                    Val::Num(_) => "number",
                    Val::Str(_) => "string",
                    v if v.callable() => "function",
                    _ => "object",
                })
            }
            Ex::Delete(e) => {
                let (o, k) = match &**e {
                    Ex::Member(o, k, _) => (self.ev(o, s)?, *k),
                    Ex::Index(o, k, _) => { let o = self.ev(o, s)?; let t = self.ev(k, s)?.text(); (o, self.atoms.get(&t)) }
                    _ => return Ok(Val::Bool(true)),
                };
                match &o {
                    Val::Obj(o) => o.props.borrow_mut().retain(|p| p.0 != k),
                    Val::Host(Host::Dataset(i)) => { let n = self.atoms.name(k); self.dom.del_data(*i, &n) }
                    _ => {}
                }
                Val::Bool(true)
            }
            Ex::Bin(op, a, b) => {
                let l = self.ev(a, s)?;
                match op {
                    Op::And => return if l.truthy() { self.ev(b, s) } else { Ok(l) },
                    Op::Or => return if l.truthy() { Ok(l) } else { self.ev(b, s) },
                    Op::Nul => return if l.nullish() { self.ev(b, s) } else { Ok(l) },
                    _ => {}
                }
                let r = self.ev(b, s)?;
                return self.bin(*op, &l, &r);
            }
            Ex::Cond(c, a, b) => return if self.ev(c, s)?.truthy() { self.ev(a, s) } else { self.ev(b, s) },
            Ex::Seq(a, b) => { self.ev(a, s)?; return self.ev(b, s); }
            Ex::Assign(op, l, r) => {
                let v = match op {
                    None => self.ev(r, s)?,
                    Some(op) => {
                        let a = self.ev(l, s)?;
                        match op {
                            Op::And if !a.truthy() => return Ok(a),
                            Op::Or if a.truthy() => return Ok(a),
                            Op::Nul if !a.nullish() => return Ok(a),
                            Op::And | Op::Or | Op::Nul => self.ev(r, s)?,
                            op => { let b = self.ev(r, s)?; self.bin(*op, &a, &b)? }
                        }
                    }
                };
                self.store(l, v.clone(), s)?;
                v
            }
            Ex::Update(d, prefix, t) => {
                let a = self.ev(t, s)?.num();
                self.store(t, Val::Num(a + d), s)?;
                Val::Num(if *prefix { a + d } else { a })
            }
            Ex::Member(o, k, opt) => {
                let o = self.ev(o, s)?;
                if *opt && o.nullish() {
                    return Err(Val::Short);
                }
                return self.get(&o, *k);
            }
            Ex::Index(o, k, opt) => {
                let o = self.ev(o, s)?;
                if *opt && o.nullish() {
                    return Err(Val::Short);
                }
                let k = self.ev(k, s)?;
                return self.get_index(&o, &k);
            }
            Ex::Chain(e) => match self.ev(e, s) {
                Err(Val::Short) => Val::Undef,
                r => return r,
            },
            Ex::New(c, a) => {
                let c = self.ev(c, s)?;
                let a = self.args(a, s)?;
                return self.construct(&c, &a);
            }
            Ex::Call(f, a, opt) => {
                let (this, f, k) = match &**f {
                    Ex::Member(o, k, mo) => {
                        let o = self.ev(o, s)?;
                        if *mo && o.nullish() {
                            return Err(Val::Short);
                        }
                        // an object's or the window's own function, else a built-in
                        let f = match &o {
                            Val::Obj(ob) => Self::plain_get(ob, *k),
                            Val::Host(Host::Window) => self.globals.get(k).cloned(),
                            Val::Undef | Val::Null => return Err(err(format!("calling {} of {}", self.atoms.name(*k), o.text()))),
                            _ => None,
                        };
                        match f {
                            Some(f) => (o, f, None),
                            None => (o, Val::Undef, Some(*k)),
                        }
                    }
                    Ex::Index(o, k, _) => {
                        let o = self.ev(o, s)?;
                        let k = self.ev(k, s)?;
                        let f = self.get_index(&o, &k)?;
                        (o, f, None)
                    }
                    e => (Val::Undef, self.ev(e, s)?, None),
                };
                if *opt && k.is_none() && f.nullish() {
                    return Err(Val::Short);
                }
                let a = self.args(a, s)?;
                return match k {
                    Some(k) => self.builtin(&this, k, &a),
                    None => self.call(&f, this, &a),
                };
            }
        })
    }

    fn store(&mut self, l: &Ex, v: Val, s: &Rc<Scope>) -> Result<(), Val> {
        match l {
            Ex::Id(a) => {
                self.assign_id(*a, v, s);
                Ok(())
            }
            Ex::Member(o, k, _) => {
                let o = self.ev(o, s)?;
                self.set(&o, *k, v)
            }
            Ex::Index(o, k, _) => {
                let o = self.ev(o, s)?;
                let k = self.ev(k, s)?;
                self.set_index(&o, &k, v)
            }
            Ex::Arr(t) => {
                let list = self.list(&v)?;
                for (i, (_, t)) in t.iter().enumerate() {
                    self.store(t, list.get(i).cloned().unwrap_or(Val::Undef), s)?;
                }
                Ok(())
            }
            _ => Err(err("cannot assign to this")),
        }
    }

    fn bin(&mut self, op: Op, a: &Val, b: &Val) -> R {
        let n = |f: fn(f64, f64) -> f64| Val::Num(f(a.num(), b.num()));
        let i = |f: fn(i32, i32) -> i32| Val::Num(f(to_i32(a.num()), to_i32(b.num())) as f64);
        let cmp = |f: fn(f64, f64) -> bool, g: fn(&str, &str) -> bool| Val::Bool(match (a, b) {
            (Val::Str(x), Val::Str(y)) => g(x, y),
            _ => f(a.num(), b.num()),
        });
        Ok(match op {
            Op::Add => match (a, b) {
                (Val::Num(x), Val::Num(y)) => Val::Num(x + y),
                (Val::Undef | Val::Null | Val::Bool(_) | Val::Num(_), Val::Undef | Val::Null | Val::Bool(_) | Val::Num(_)) => n(|x, y| x + y),
                _ => {
                    let (a, b) = (a.text(), b.text());
                    self.charge_text(a.len() + b.len())?;
                    Val::str(&(a + &b))
                }
            },
            Op::Sub => n(|x, y| x - y),
            Op::Mul => n(|x, y| x * y),
            Op::Div => n(|x, y| x / y),
            Op::Rem => n(|x, y| x % y),
            Op::Pow => n(f64::powf),
            Op::Eq => Val::Bool(loose(a, b)),
            Op::Ne => Val::Bool(!loose(a, b)),
            Op::Same => Val::Bool(same(a, b)),
            Op::NotSame => Val::Bool(!same(a, b)),
            Op::Lt => cmp(|x, y| x < y, |x, y| x < y),
            Op::Gt => cmp(|x, y| x > y, |x, y| x > y),
            Op::Le => cmp(|x, y| x <= y, |x, y| x <= y),
            Op::Ge => cmp(|x, y| x >= y, |x, y| x >= y),
            Op::BitAnd => i(|x, y| x & y),
            Op::BitOr => i(|x, y| x | y),
            Op::BitXor => i(|x, y| x ^ y),
            Op::Shl => i(|x, y| x.wrapping_shl(y as u32)),
            Op::Shr => i(|x, y| x.wrapping_shr(y as u32)),
            Op::Ushr => i(|x, y| ((x as u32).wrapping_shr(y as u32)) as i32),
            Op::In => {
                let t = a.text();
                Val::Bool(self.keys(b).iter().any(|k| *k.text() == t))
            }
            Op::Inst => Val::Bool(false),
            Op::And | Op::Or | Op::Nul => unreachable!(),
        })
    }

    fn keys(&self, v: &Val) -> Vec<Val> {
        match v {
            Val::Obj(o) => {
                let mut k: Vec<Val> = o.kind.items().map_or(0..0, |n| 0..n).map(|i| Val::str(&i.to_string())).collect();
                k.extend(o.props.borrow().iter().map(|p| Val::Str(self.atoms.name(p.0))));
                k
            }
            _ => Vec::new(),
        }
    }

    // ---- built-ins ----

    fn builtin(&mut self, of: &Val, k: Atom, a: &[Val]) -> R {
        let name = self.atoms.name(k);
        let name = &*name;
        let n = |i: usize| a.get(i).map_or(f64::NAN, Val::num);
        // a number argument with a default
        let nd = |i: usize, d: f64| match a.get(i) { None | Some(Val::Undef) => d, Some(v) => v.num() };
        let arg = |i: usize| a.get(i).cloned().unwrap_or(Val::Undef);
        let unknown = || Err(err(format!("no built-in {name} on {}", of.text())));
        match of {
            Val::Host(Host::Ns(ns)) => match ns {
                Ns::Console => Ok(Val::Undef),
                Ns::Math => Ok(Val::Num(match name {
                    "abs" => n(0).abs(),
                    // JS rounds halves up, not away from zero
                    "round" => (n(0) + 0.5).floor(),
                    "floor" => n(0).floor(),
                    "ceil" => n(0).ceil(),
                    "trunc" => n(0).trunc(),
                    "sign" => if n(0) > 0.0 { 1.0 } else if n(0) < 0.0 { -1.0 } else { n(0) },
                    "min" | "max" => {
                        let mut r = if name == "min" { f64::INFINITY } else { f64::NEG_INFINITY };
                        for v in a {
                            let v = v.num();
                            if v.is_nan() {
                                r = v;
                                break;
                            }
                            r = if name == "min" { r.min(v) } else { r.max(v) };
                        }
                        r
                    }
                    "sqrt" => n(0).sqrt(),
                    "pow" => n(0).powf(n(1)),
                    "hypot" => a.iter().map(|v| v.num().powi(2)).sum::<f64>().sqrt(),
                    "sin" => n(0).sin(),
                    "cos" => n(0).cos(),
                    "tan" => n(0).tan(),
                    "atan" => n(0).atan(),
                    "atan2" => n(0).atan2(n(1)),
                    "asin" => n(0).asin(),
                    "acos" => n(0).acos(),
                    "exp" => n(0).exp(),
                    "log" => n(0).ln(),
                    "log10" => n(0).log10(),
                    "random" => 0.5,
                    _ => return unknown(),
                })),
                Ns::Object => match name {
                    "keys" => Ok(Val::arr(self.keys(&arg(0)))),
                    "values" | "entries" => {
                        let mut v = Vec::new();
                        for k in self.keys(&arg(0)) {
                            let x = self.get_index(&arg(0), &k)?;
                            v.push(if name == "values" { x } else { Val::arr(vec![k, x]) });
                        }
                        Ok(Val::arr(v))
                    }
                    "assign" => {
                        for f in a.iter().skip(1) {
                            for k in self.keys(f) {
                                let x = self.get_index(f, &k)?;
                                self.set_index(&arg(0), &k, x)?;
                            }
                        }
                        Ok(arg(0))
                    }
                    // DisplayPage / DisplayMode: window_get
                    "defineProperty" | "freeze" => Ok(arg(0)),
                    _ => unknown(),
                },
                Ns::Array => match name {
                    "isArray" => Ok(Val::Bool(arg(0).array().is_some())),
                    "from" => Ok(Val::arr(self.list(&arg(0)).unwrap_or_default())),
                    _ => unknown(),
                },
                Ns::Date => match name {
                    "now" => Ok(Val::Num(self.now)),
                    _ => unknown(),
                },
                Ns::Number => match name {
                    "isNaN" => Ok(Val::Bool(matches!(arg(0), Val::Num(x) if x.is_nan()))),
                    "isFinite" => Ok(Val::Bool(n(0).is_finite())),
                    "isInteger" => Ok(Val::Bool(n(0).fract() == 0.0)),
                    "parseFloat" | "parseInt" => { let k = self.atoms.get(name); self.builtin(&Val::Host(Host::Window), k, a) }
                    _ => unknown(),
                },
                Ns::String => unknown(),
                Ns::Engine => match name {
                    "call" => Ok(Val::Host(Host::Ns(Ns::Never))),
                    _ => Ok(Val::Undef),
                },
                Ns::Ready => {
                    if name == "then" {
                        self.call(&arg(0), Val::Undef, &[])?;
                    }
                    Ok(of.clone())
                }
                Ns::Never => Ok(of.clone()),
                Ns::Dollar => match name {
                    "q" | "qAll" | "qAllArray" => {
                        let at = match arg(1) { Val::Host(Host::El(i)) => Some(i), _ => None };
                        let sel = arg(0).text();
                        if name == "q" {
                            return Ok(self.dom.query(&sel, at).map_or(Val::Null, |i| Val::Host(Host::El(i))));
                        }
                        Ok(Val::arr(self.dom.query_all(&sel, at).into_iter().map(|i| Val::Host(Host::El(i))).collect()))
                    }
                    "waitForFrames" => Ok(self.timer(arg(0), 0.0, 0.0, nd(1, 3.0) as u32)),
                    "roundTo" => Ok(Val::Num((n(0) / n(1) + 0.5).floor() * n(1))),
                    _ => unknown(),
                },
                Ns::KsUi => self.ksui(name, a),
            },
            Val::Host(Host::Window) => match name {
                "setTimeout" => Ok(self.timer(arg(0), nd(1, 0.0).max(0.0), 0.0, 1)),
                "setInterval" => Ok(self.timer(arg(0), nd(1, 0.0).max(1.0), nd(1, 0.0).max(1.0), 1)),
                "requestAnimationFrame" => Ok(self.timer(arg(0), 0.0, 0.0, 1)),
                "clearTimeout" | "clearInterval" | "cancelAnimationFrame" => {
                    let id = n(0);
                    self.timers.retain(|t| t.id != id);
                    Ok(Val::Undef)
                }
                "addEventListener" => {
                    if &*arg(0).text() == "load" {
                        self.on_load.push(arg(1));
                    }
                    Ok(Val::Undef)
                }
                "parseFloat" | "parseInt" => {
                    let t = arg(0).text();
                    let t = t.trim();
                    let e = t.char_indices().take_while(|(i, c)| c.is_ascii_digit() || *i == 0 && matches!(c, '-' | '+') || *c == '.' && name == "parseFloat")
                        .last().map_or(0, |(i, _)| i + 1);
                    Ok(Val::Num(t[..e].parse().unwrap_or(f64::NAN)))
                }
                "isNaN" => Ok(Val::Bool(n(0).is_nan())),
                "Boolean" => Ok(Val::Bool(arg(0).truthy())),
                "getComputedStyle" => Ok(match arg(0) { Val::Host(Host::El(i)) => Val::Host(Host::Style(i)), v => v }),
                _ => Err(err(format!("{name} is not a function"))),
            },
            Val::Host(h) => {
                let h = *h;
                match self.dom.call(h, name, a) {
                    Some(v) => Ok(v),
                    None => unknown(),
                }
            }
            Val::Num(x) => match name {
                "toFixed" => Ok(Val::str(&to_fixed(*x, nd(0, 0.0).clamp(0.0, 20.0) as usize))),
                "toString" => Ok(Val::str(&num_text(*x))),
                _ => unknown(),
            },
            Val::Str(s) => self.string(s, name, a),
            Val::Obj(o) => match &o.kind {
                Kind::Array(v) => self.array(of, v, name, a),
                Kind::Date(t) => {
                    let d = crate::domjs::date(*t);
                    Ok(match name {
                        "getTime" | "valueOf" => Val::Num(*t),
                        "getFullYear" => Val::Num(d.year as f64),
                        "getMonth" => Val::Num(d.month as f64 - 1.0),
                        "getDate" => Val::Num(d.day as f64),
                        "getDay" => Val::Num(d.weekday as f64),
                        "getHours" => Val::Num(d.h as f64),
                        "getMinutes" => Val::Num(d.m as f64),
                        "getSeconds" => Val::Num(d.s as f64),
                        "getMilliseconds" => Val::Num(t.rem_euclid(1000.0).floor()),
                        "toDateString" => Val::str(&d.text()),
                        _ => return unknown(),
                    })
                }
                Kind::Func { .. } if name == "call" => self.call(of, arg(0), a.get(1..).unwrap_or(&[])),
                Kind::Plain if name == "hasOwnProperty" => {
                    let k = self.atoms.get(&arg(0).text());
                    Ok(Val::Bool(Self::plain_get(o, k).is_some()))
                }
                Kind::Plain if name == "toString" => Ok(Val::str(&of.text())),
                _ => Err(err(format!("{name} is not a function"))),
            },
            Val::Bool(b) if name == "toString" => Ok(Val::str(&b.to_string())),
            _ => unknown(),
        }
    }

    fn string(&mut self, s: &Rc<str>, name: &str, a: &[Val]) -> R {
        let arg = |i: usize| a.get(i).map_or(String::new(), Val::text);
        self.charge(s.len() / 8)?;
        let len = s.chars().count() as f64;
        let nd = |i: usize, d: f64| match a.get(i) { None | Some(Val::Undef) => d, Some(v) => v.num() };
        let cut = |from: f64, to: f64| -> Val {
            let (f, t) = (from.clamp(0.0, len) as usize, to.clamp(0.0, len) as usize);
            Val::str(&s.chars().skip(f).take(t.saturating_sub(f)).collect::<String>())
        };
        Ok(match name {
            "toString" | "valueOf" => Val::Str(s.clone()),
            "toUpperCase" => Val::str(&s.to_uppercase()),
            "toLowerCase" => Val::str(&s.to_lowercase()),
            "trim" => Val::str(s.trim()),
            "split" => Val::arr(match a.first() {
                None | Some(Val::Undef) => vec![Val::Str(s.clone())],
                Some(p) if p.text().is_empty() => { self.charge(s.len())?; s.chars().map(|c| Val::str(&c.to_string())).collect() }
                Some(p) => s.split(&*p.text()).map(Val::str).collect(),
            }),
            "indexOf" => Val::Num(s.find(&*arg(0)).map_or(-1.0, |b| s[..b].chars().count() as f64)),
            "includes" => Val::Bool(s.contains(&*arg(0))),
            "startsWith" => Val::Bool(s.starts_with(&*arg(0))),
            "endsWith" => Val::Bool(s.ends_with(&*arg(0))),
            "charAt" => cut(nd(0, 0.0), nd(0, 0.0) + 1.0),
            "substring" => { let (x, y) = (nd(0, 0.0).max(0.0), nd(1, len).max(0.0)); cut(x.min(y), x.max(y)) }
            "substr" => { let x = nd(0, 0.0); let x = if x < 0.0 { (len + x).max(0.0) } else { x }; cut(x, x + nd(1, len)) }
            "slice" => { let f = |x: f64| if x < 0.0 { len + x } else { x }; cut(f(nd(0, 0.0)), f(nd(1, len))) }
            "replace" => Val::str(&s.replacen(&*arg(0), &arg(1), 1)),
            "replaceAll" => {
                let (from, to) = (arg(0), arg(1));
                self.charge_text(s.len() + (s.matches(&*from).count()).saturating_mul(to.len()))?;
                Val::str(&s.replace(&*from, &to))
            }
            "padStart" | "padEnd" => {
                let fill: Vec<char> = if a.len() > 1 { arg(1).chars().collect() } else { vec![' '] };
                let n = (nd(0, 0.0) - len).clamp(0.0, 1000.0) as usize;
                let p: String = fill.iter().cycle().take(if fill.is_empty() { 0 } else { n }).collect();
                Val::str(&if name == "padStart" { p + s } else { s.to_string() + &p })
            }
            "concat" => {
                let more: Vec<String> = (0..a.len()).map(arg).collect();
                self.charge_text(s.len() + more.iter().map(String::len).sum::<usize>())?;
                Val::str(&(s.to_string() + &more.concat()))
            }
            _ => return Err(err(format!("no string method {name}"))),
        })
    }

    fn array(&mut self, of: &Val, v: &RefCell<Vec<Val>>, name: &str, a: &[Val]) -> R {
        let arg = |i: usize| a.get(i).cloned().unwrap_or(Val::Undef);
        let f = arg(0);
        Ok(match name {
            "forEach" | "map" | "filter" | "find" | "findIndex" | "some" | "every" => {
                let list = v.borrow().clone();
                let mut out = Vec::new();
                for (i, x) in list.into_iter().enumerate() {
                    let r = self.call(&f, Val::Undef, &[x.clone(), Val::Num(i as f64), of.clone()])?;
                    match name {
                        "map" => out.push(r),
                        "filter" if r.truthy() => out.push(x),
                        "find" if r.truthy() => return Ok(x),
                        "findIndex" if r.truthy() => return Ok(Val::Num(i as f64)),
                        "some" if r.truthy() => return Ok(Val::Bool(true)),
                        "every" if !r.truthy() => return Ok(Val::Bool(false)),
                        _ => {}
                    }
                }
                match name {
                    "map" | "filter" => Val::arr(out),
                    "findIndex" => Val::Num(-1.0),
                    "some" => Val::Bool(false),
                    "every" => Val::Bool(true),
                    _ => Val::Undef,
                }
            }
            "reduce" => {
                let list = v.borrow().clone();
                let mut it = list.into_iter().enumerate();
                let mut acc = match a.get(1) {
                    Some(x) => x.clone(),
                    None => it.next().ok_or_else(|| err("reduce of an empty array"))?.1,
                };
                for (i, x) in it {
                    acc = self.call(&f, Val::Undef, &[acc, x, Val::Num(i as f64)])?;
                }
                acc
            }
            "push" => { v.borrow_mut().extend(a.iter().cloned()); Val::Num(v.borrow().len() as f64) }
            "pop" => v.borrow_mut().pop().unwrap_or(Val::Undef),
            "shift" => { let mut v = v.borrow_mut(); if v.is_empty() { Val::Undef } else { v.remove(0) } }
            "unshift" => { v.borrow_mut().splice(0..0, a.iter().cloned()); Val::Num(v.borrow().len() as f64) }
            "indexOf" => Val::Num(v.borrow().iter().position(|x| same(x, &f)).map_or(-1.0, |i| i as f64)),
            "includes" => Val::Bool(v.borrow().iter().any(|x| same(x, &f))),
            "join" => {
                let sep = if a.is_empty() { ",".into() } else { f.text() };
                let all: usize = v.borrow().iter().map(|x| sep.len() + if let Val::Str(s) = x { s.len() } else { 8 }).sum();
                self.charge_text(all)?;
                Val::str(&v.borrow().iter().map(|x| if x.nullish() { String::new() } else { x.text() }).collect::<Vec<_>>().join(&sep))
            }
            "slice" | "splice" => {
                let len = v.borrow().len();
                let at = |i: usize, d: f64| -> usize {
                    let x = match a.get(i) { None | Some(Val::Undef) => d, Some(x) => x.num() };
                    (if x < 0.0 { len as f64 + x } else { x }).clamp(0.0, len as f64) as usize
                };
                let from = at(0, 0.0);
                if name == "slice" {
                    let to = at(1, len as f64).max(from);
                    return Ok(Val::arr(v.borrow()[from..to].to_vec()));
                }
                let n = (a.get(1).map_or(len as f64, Val::num).max(0.0) as usize).min(len - from);
                Val::arr(v.borrow_mut().splice(from..from + n, a.get(2..).unwrap_or(&[]).iter().cloned()).collect())
            }
            "concat" => {
                self.charge(a.iter().filter_map(Val::array).map(|y| y.borrow().len()).sum())?;
                let mut o = v.borrow().clone();
                for x in a {
                    match x.array() { Some(y) => o.extend(y.borrow().iter().cloned()), None => o.push(x.clone()) }
                }
                Val::arr(o)
            }
            "fill" => { v.borrow_mut().iter_mut().for_each(|x| *x = f.clone()); of.clone() }
            "reverse" => { v.borrow_mut().reverse(); of.clone() }
            "sort" => {
                let mut l = v.borrow().clone();
                // (an insertion sort: the comparison is a script call that may fail)
                for i in 1..l.len() {
                    let mut j = i;
                    while j > 0 {
                        let more = if f.callable() { self.call(&f, Val::Undef, &[l[j - 1].clone(), l[j].clone()])?.num() > 0.0 } else { l[j - 1].text() > l[j].text() };
                        if !more {
                            break;
                        }
                        l.swap(j - 1, j);
                        j -= 1;
                    }
                }
                *v.borrow_mut() = l;
                of.clone()
            }
            _ => return Err(err(format!("no array method {name}"))),
        })
    }

    /// The helpers the game's UI library gives the scripts (ksUI).
    fn ksui(&mut self, name: &str, a: &[Val]) -> R {
        let n = |i: usize| a.get(i).map_or(f64::NAN, Val::num);
        let nd = |i: usize, d: f64| match a.get(i) { None | Some(Val::Undef) => d, Some(v) => v.num() };
        let yes = |i: usize, d: bool| match a.get(i) { None | Some(Val::Undef) => d, Some(v) => v.truthy() };
        let sd = |i: usize, d: &str| match a.get(i) { None | Some(Val::Undef) => d.to_string(), Some(v) => v.text() };
        let clamp = |v: f64, lo: f64, hi: f64| if v.is_nan() { v } else { v.max(lo).min(hi) };
        Ok(match name {
            "clamp" => Val::Num(clamp(n(0), nd(1, 0.0), nd(2, 1.0))),
            "range" => {
                let t = clamp((n(0) - n(1)) / (n(2) - n(1)), 0.0, 1.0);
                Val::Num(n(3) * (1.0 - t) + n(4) * t)
            }
            "roundTo" => Val::Num((n(0) / n(1) + 0.5).floor() * n(1)),
            "pad" => {
                let (t, w) = (a.first().map_or(String::new(), Val::text), nd(1, 2.0).clamp(0.0, 40.0) as usize);
                Val::str(&format!("{t:0>w$}"))
            }
            // a quadratic through (s1, t1) and (s2, t2) with the control
            // point `slope` of the way up at s2, read backwards
            "bezier" => {
                let (v, s1, s2, t1, t2) = (n(0), n(1), n(2), n(3), n(4));
                let k = { let k = nd(5, 0.5); if k == 0.0 { 0.5 } else { k } };
                if v < s1.min(s2) {
                    return Ok(Val::Num(if s1 <= s2 { t1 } else { t2 }));
                }
                if v > s1.max(s2) {
                    return Ok(Val::Num(if s1 >= s2 { t1 } else { t2 }));
                }
                let p = (s2 - v) / (s2 - s1);
                let mid = t1 + k.abs() * (t2 - t1);
                Val::Num(t1 * p * p + mid * 2.0 * p * (1.0 - p) + t2 * (1.0 - p) * (1.0 - p))
            }
            "formatTime" => Val::str(&crate::dash::format_time(n(0), yes(1, true), nd(3, 3.0) as usize, &sd(4, ""), &sd(5, "."), yes(6, false))),
            "formatTimeExt" => {
                let zero = match a.get(6) { None | Some(Val::Undef | Val::Null) => None, Some(v) => Some(v.text()) };
                Val::str(&crate::dash::format_time_ext(n(0), nd(1, 1.0) as i64, nd(3, 3.0) as usize, &sd(4, ""), &sd(5, ":"), zero))
            }
            "minutesToTime" => {
                let (h, m) = ((n(0) / 60.0).floor(), n(0) % 60.0);
                if yes(1, false) { Val::arr(vec![Val::Num(h), Val::Num(m)]) } else { Val::str(&format!("{}:{:0>2}", num_text(h), num_text(m))) }
            }
            "getClosestInArray" => {
                let mut best = (f64::INFINITY, Val::Undef);
                for x in self.list(&a.get(1).cloned().unwrap_or(Val::Undef))? {
                    let d = (x.num() - n(0)).abs();
                    if d < best.0 {
                        best = (d, x);
                    }
                }
                best.1
            }
            _ => return Err(err(format!("ksUI.{name} is not a function"))),
        })
    }
}

impl Kind {
    fn items(&self) -> Option<usize> {
        match self { Kind::Array(a) => Some(a.borrow().len()), _ => None }
    }
}

fn to_i32(x: f64) -> i32 {
    if x.is_finite() { x.trunc().rem_euclid(4294967296.0) as u32 as i32 } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What a hostile page (a mod's) may throw: every one ends in an error
    /// or a value, on a main thread's 1 MB of stack, and soon.
    #[test]
    fn a_bad_script_cannot_take_the_program_down() {
        let nest = |a: &str, b: &str, n: usize| format!("x = {}1{};", a.repeat(n), b.repeat(n));
        let bad = [
            "function f() { return f(); } f();".to_string(),
            "const f = (n) => [1].map(() => f(n + 1)); f(0);".into(),
            "while (true) {}".into(),
            "let s = 'ab'; for (let i = 0; i < 64; i++) { s = s + s; }".into(),
            "let s = 'ab'; for (let i = 0; i < 64; i++) { s = `${s}${s}`; }".into(),
            "let s = 'aaaaaaaa'; for (let i = 0; i < 64; i++) { s = s.replaceAll('a', s); }".into(),
            "let a = [1, 2]; for (let i = 0; i < 64; i++) { a = [...a, ...a]; }".into(),
            "let a = [1, 2]; for (let i = 0; i < 64; i++) { a = a.concat(a); }".into(),
            "let a = [1, 2]; for (let i = 0; i < 64; i++) { a.push(...a); }".into(),
            "let a = []; a.push(a); a.push(a); x = '' + a;".into(),
            "let a = ['x'.padEnd(1000)]; for (let i = 0; i < 64; i++) { a = [a.join(a.join('')), a.join('')]; }".into(),
            nest("(", ")", 100_000),
            nest("[", "]", 100_000),
            nest("-", "", 100_000),
            nest("`${", "}`", 2_000),
            format!("{}{}", "{".repeat(100_000), "}".repeat(100_000)),
            format!("x = 1{};", "+1".repeat(100_000)),
            format!("x = window{};", ".a".repeat(100_000)),
            format!("x = 1{};", ",1".repeat(100_000)),
        ];
        std::thread::Builder::new().stack_size(1 << 20).spawn(move || {
            for s in &bad {
                let t = std::time::Instant::now();
                let mut js = Js::new(crate::domjs::Dom::new(&crate::dash::Node::default(), Default::default()));
                let r = js.run(s);
                assert!(t.elapsed().as_secs_f32() < 4.0, "{:?} took {:?}", &s[..s.len().min(60)], t.elapsed());
                // and the interpreter still works
                js.run("var ok = [1, 2, 3].map(x => x * 2).join('-');").unwrap();
                println!("{:<62} {:?} {:.0?}", &s[..s.len().min(60)], r, t.elapsed());
            }
        }).unwrap().join().unwrap();
    }
}
