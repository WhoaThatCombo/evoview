//! The stylesheets of the dash screens: selectors, the cascade, and the
//! values the pages use as typed fields. Laid out and drawn by dashlay.rs.

use crate::domjs::{Dom, El};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

// -------------------------------------------------------------- selectors --

#[derive(Clone, Debug)]
enum Part {
    Tag(String),
    Id(String),
    Class(String),
    Attr(String, Option<String>),
    /// `:nth-child(an+b)`, `:first-child`
    Nth(i32, i32),
    Last,
    Root,
    Not(Vec<Part>),
    /// a state or pseudo-class that never holds on a dash (`:hover`)
    Never,
}

#[derive(Clone, Debug)]
pub struct Selector {
    /// right-most first; true: the next one to the left is the parent (`>`)
    chain: Vec<(Vec<Part>, bool)>,
    spec: (u32, u32, u32),
}

fn parse_compound(s: &str) -> Vec<Part> {
    let mut parts = Vec::new();
    let b: Vec<char> = s.chars().collect();
    let mut i = 0;
    let ident = |i: &mut usize| -> String {
        let st = *i;
        while *i < b.len() && (b[*i].is_alphanumeric() || b[*i] == '-' || b[*i] == '_') {
            *i += 1;
        }
        b[st..*i].iter().collect()
    };
    while i < b.len() {
        match b[i] {
            '#' if b[i + 1..].starts_with(&['#']) => {
                // "##after": an element of ours, not an id (parse_selector)
                i += 2;
                let t = ident(&mut i);
                parts.push(Part::Tag(format!("#{t}")));
            }
            '#' => { i += 1; parts.push(Part::Id(ident(&mut i))); }
            '.' => { i += 1; parts.push(Part::Class(ident(&mut i))); }
            '[' => {
                let e = b[i..].iter().position(|&c| c == ']').map_or(b.len(), |p| i + p);
                let inner: String = b[i + 1..e].iter().collect();
                i = e + 1;
                parts.push(match inner.split_once('=') {
                    Some((k, v)) => Part::Attr(k.trim().to_string(), Some(v.trim().trim_matches(['"', '\'']).to_string())),
                    None => Part::Attr(inner.trim().to_string(), None),
                });
            }
            ':' => {
                i += 1;
                let name = ident(&mut i);
                let mut arg = String::new();
                if i < b.len() && b[i] == '(' {
                    let e = b[i..].iter().position(|&c| c == ')').map_or(b.len(), |p| i + p);
                    arg = b[i + 1..e].iter().collect();
                    i = e + 1;
                }
                parts.push(match name.as_str() {
                    "first-child" => Part::Nth(0, 1),
                    "last-child" => Part::Last,
                    "root" => Part::Root,
                    "not" => Part::Not(parse_compound(&arg)),
                    "nth-child" => {
                        let a = arg.replace(' ', "");
                        match a.as_str() {
                            "odd" => Part::Nth(2, 1),
                            "even" => Part::Nth(2, 0),
                            _ => match a.split_once('n') {
                                Some((k, o)) => Part::Nth(match k { "" | "+" => 1, "-" => -1, k => k.parse().unwrap_or(0) }, o.parse().unwrap_or(0)),
                                None => Part::Nth(0, a.parse().unwrap_or(0)),
                            },
                        }
                    }
                    _ => Part::Never,
                });
            }
            c if c.is_alphanumeric() => parts.push(Part::Tag(ident(&mut i).to_lowercase())),
            _ => i += 1,
        }
    }
    parts
}

pub fn parse_selector(s: &str) -> Option<Selector> {
    if s.contains(['+', '~']) && !s.contains('(') {
        return None;
    }
    // a pseudo-element is a child of ours (Page::load puts them in)
    let mut s = s.replace("::", ":");
    for p in ["after", "before"] {
        s = s.replace(&format!(":{p}"), &format!(" > ##{p}"));
    }
    // spaces inside brackets are not combinators
    let (mut toks, mut cur, mut depth) = (Vec::new(), String::new(), 0);
    for c in s.chars() {
        match c {
            '(' | '[' => depth += 1,
            ')' | ']' => depth -= 1,
            _ => {}
        }
        if depth == 0 && (c.is_whitespace() || c == '>') {
            if !cur.is_empty() {
                toks.push(std::mem::take(&mut cur));
            }
            if c == '>' {
                toks.push(">".into());
            }
        } else {
            cur.push(c);
        }
    }
    if !cur.is_empty() {
        toks.push(cur);
    }
    let mut chain: Vec<(Vec<Part>, bool)> = Vec::new();
    for t in toks.iter().rev() {
        if t == ">" {
            chain.last_mut()?.1 = true;
        } else {
            chain.push((parse_compound(t), false));
        }
    }
    if chain.is_empty() {
        return None;
    }
    let mut spec = (0, 0, 0);
    fn count(p: &Part, s: &mut (u32, u32, u32)) {
        match p {
            Part::Id(_) => s.0 += 1,
            Part::Tag(_) => s.2 += 1,
            Part::Not(p) => p.iter().for_each(|p| count(p, s)),
            _ => s.1 += 1,
        }
    }
    chain.iter().flat_map(|c| &c.0).for_each(|p| count(p, &mut spec));
    Some(Selector { chain, spec })
}

fn holds(p: &Part, d: &Dom, i: El) -> bool {
    let n = d.n(i);
    let nth = |last: bool| -> i32 {
        let Some(p) = n.parent else { return 1 };
        let mut it = d.n(p).children.iter().filter(|c| !d.n(**c).tag.starts_with('#'));
        let k = if last { it.rev().position(|c| *c == i) } else { it.position(|c| *c == i) };
        k.map_or(0, |k| k as i32 + 1)
    };
    match p {
        Part::Never => false,
        Part::Tag(t) => n.tag == *t,
        Part::Id(x) => n.id == *x,
        Part::Class(c) => n.classes.iter().any(|x| x == c),
        Part::Attr(k, v) => match (d.attr(i, k), v) {
            (Some(_), None) => true,
            (Some(g), Some(w)) => g == w,
            _ => false,
        },
        Part::Nth(a, b) => {
            let k = nth(false) - b;
            if *a == 0 { k == 0 } else { k % a == 0 && k / a >= 0 }
        }
        Part::Last => nth(true) == 1,
        Part::Root => n.tag == "html",
        Part::Not(p) => !p.iter().all(|p| holds(p, d, i)),
    }
}

pub fn matches(s: &Selector, d: &Dom, i: El) -> bool {
    fn from(c: &[(Vec<Part>, bool)], d: &Dom, i: El) -> bool {
        if d.n(i).tag == "#text" || !c[0].0.iter().all(|p| holds(p, d, i)) {
            return false;
        }
        if c.len() == 1 {
            return true;
        }
        let mut at = d.n(i).parent;
        while let Some(p) = at {
            if from(&c[1..], d, p) {
                return true;
            }
            if c[0].1 {
                return false;
            }
            at = d.n(p).parent;
        }
        false
    }
    from(&s.chain, d, i)
}

// ------------------------------------------------------------------ sheet --

type Decl = (String, String, bool);

#[derive(Default, Debug)]
pub struct Sheet {
    /// selector, its rule's declarations, where in the sheet
    rules: Vec<(Selector, usize)>,
    decls: Vec<Vec<Decl>>,
    /// rules by what their right-most part must have
    by: HashMap<String, Vec<usize>>,
    any: Vec<usize>,
    pub vars: HashMap<String, String>,
    pub frames: HashMap<String, std::sync::Arc<Frames>>,
    /// (family, url, weight, italic)
    pub faces: Vec<(String, String, u32, bool)>,
}

/// @keyframes: (0..1, declarations), in order
pub type Frames = Vec<(f32, Vec<(String, String)>)>;

fn strip_comments(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while let Some(p) = s[i..].find("/*") {
        out.push_str(&s[i..i + p]);
        i += p + 2;
        i += s[i..].find("*/").map_or(s.len() - i, |e| e + 2);
    }
    out.push_str(&s[i..]);
    out
}

/// `a: b; c: d` split at the semicolons outside brackets and quotes.
pub fn declarations(s: &str) -> Vec<(String, String)> {
    let (mut out, mut cur, mut depth, mut q) = (Vec::new(), String::new(), 0, None);
    let mut end = |cur: &mut String| {
        if let Some((k, v)) = cur.split_once(':') {
            out.push((k.trim().to_lowercase(), v.trim().to_string()));
        }
        cur.clear();
    };
    for c in s.chars() {
        match (q, c) {
            (Some(k), c) if k == c => q = None,
            (Some(_), _) => {}
            (None, '"' | '\'') => q = Some(c),
            (None, '(') => depth += 1,
            (None, ')') => depth -= 1,
            (None, ';') if depth <= 0 => {
                end(&mut cur);
                continue;
            }
            _ => {}
        }
        cur.push(c);
    }
    end(&mut cur);
    out
}

/// blocks of a sheet: (what stands before the brace, what is inside)
fn blocks(s: &str) -> Vec<(&str, &str)> {
    let b = s.as_bytes();
    let (mut out, mut i) = (Vec::new(), 0);
    while let Some(ob) = s[i..].find('{') {
        let (mut depth, mut j) = (0, i + ob);
        while j < b.len() {
            match b[j] {
                b'{' => depth += 1,
                b'}' => {
                    depth -= 1;
                    if depth == 0 {
                        break;
                    }
                }
                _ => {}
            }
            j += 1;
        }
        out.push((s[i..i + ob].trim(), &s[i + ob + 1..j.min(s.len())]));
        i = (j + 1).min(s.len());
    }
    out
}

pub fn css_url(v: &str) -> Option<String> {
    let p = v.find("url(")?;
    let rest = &v[p + 4..];
    let e = rest.find(')')?;
    Some(rest[..e].trim().trim_matches(['"', '\'']).to_string())
}

fn commas(s: &str) -> Vec<&str> {
    let (mut out, mut depth, mut st) = (Vec::new(), 0, 0);
    for (i, c) in s.char_indices() {
        match c {
            '(' => depth += 1,
            ')' => depth -= 1,
            ',' if depth == 0 => {
                out.push(s[st..i].trim());
                st = i + 1;
            }
            _ => {}
        }
    }
    out.push(s[st..].trim());
    out
}

/// words split at spaces outside brackets
fn words(s: &str) -> Vec<&str> {
    let (mut out, mut depth, mut st) = (Vec::new(), 0, None);
    for (i, c) in s.char_indices() {
        if c.is_whitespace() && depth == 0 {
            if let Some(a) = st.take() {
                out.push(&s[a..i]);
            }
            continue;
        }
        st.get_or_insert(i);
        match c {
            '(' => depth += 1,
            ')' => depth -= 1,
            _ => {}
        }
    }
    if let Some(a) = st {
        out.push(&s[a..]);
    }
    out
}

impl Sheet {
    /// Add a stylesheet; its relative urls come back through `url`.
    pub fn add(&mut self, src: &str, url: &mut dyn FnMut(&str) -> String) {
        let s = strip_comments(src);
        for (head, body) in blocks(&s) {
            // `@import url(..);` and the like stand before the next rule
            let head = head.rsplit(';').next().unwrap_or("").trim();
            let ds: Vec<Decl> = if head.starts_with("@keyframes") { Vec::new() } else {
                declarations(body).into_iter().map(|(k, v)| {
                    let imp = v.contains("!important");
                    let mut v = v.replace("!important", "").trim().to_string();
                    // a url is known by its path from here on
                    let mut at = 0;
                    while let Some(p) = v[at..].find("url(") {
                        let a = at + p + 4;
                        let Some(e) = v[a..].find(')') else { break };
                        let u = url(v[a..a + e].trim().trim_matches(['"', '\'']));
                        v.replace_range(a..a + e, &u);
                        at = a + u.len();
                    }
                    (k, v, imp)
                }).collect()
            };
            if head.starts_with("@font-face") {
                let g = |n: &str| ds.iter().find(|d| d.0 == n).map(|d| d.1.as_str());
                if let (Some(f), Some(u)) = (g("font-family"), g("src").and_then(css_url)) {
                    self.faces.push((f.trim_matches(['"', '\'']).to_lowercase(), u, g("font-weight").map_or(400, weight), g("font-style") == Some("italic")));
                }
                continue;
            }
            if let Some(name) = head.strip_prefix("@keyframes") {
                let mut f: Frames = Vec::new();
                for (at, b) in blocks(body) {
                    for a in at.split(',') {
                        let k = match a.trim() { "from" => 0.0, "to" => 1.0, p => p.trim_end_matches('%').parse::<f32>().unwrap_or(0.0) / 100.0 };
                        f.push((k, declarations(b)));
                    }
                }
                f.sort_by(|a, b| a.0.total_cmp(&b.0));
                self.frames.insert(name.trim().to_string(), std::sync::Arc::new(f));
                continue;
            }
            if head.starts_with('@') {
                continue;
            }
            for (k, v, _) in &ds {
                if k.starts_with("--") {
                    if head == ":root" {
                        self.vars.insert(k.clone(), v.clone());
                    }
                }
            }
            let mut used = false;
            for x in commas(head) {
                let Some(sel) = parse_selector(x) else { continue };
                if sel.chain.iter().flat_map(|c| &c.0).any(|p| matches!(p, Part::Never)) {
                    continue;
                }
                used = true;
                let r = self.rules.len();
                let first = &sel.chain[0].0;
                let key = first.iter().find_map(|p| if let Part::Id(i) = p { Some(format!("#{i}")) } else { None })
                    .or_else(|| first.iter().find_map(|p| if let Part::Class(c) = p { Some(format!(".{c}")) } else { None }))
                    .or_else(|| first.iter().find_map(|p| if let Part::Tag(t) = p { Some(t.clone()) } else { None }));
                match key {
                    Some(k) => self.by.entry(k).or_default().push(r),
                    None => self.any.push(r),
                }
                self.rules.push((sel, self.decls.len()));
            }
            if used {
                self.decls.push(ds);
            }
        }
    }

    /// class and attribute names any rule asks about
    pub fn watched(&self) -> HashSet<String> {
        fn add(p: &Part, o: &mut HashSet<String>) {
            match p {
                Part::Class(c) => { o.insert(c.clone()); }
                Part::Attr(k, _) => { o.insert(k.clone()); }
                Part::Not(p) => p.iter().for_each(|p| add(p, o)),
                _ => {}
            }
        }
        let mut o = HashSet::new();
        for (s, _) in &self.rules {
            s.chain.iter().flat_map(|c| &c.0).for_each(|p| add(p, &mut o));
        }
        o
    }

    /// the font families the rules set
    pub fn families(&self) -> HashSet<String> {
        let mut o = HashSet::new();
        for (k, v, _) in self.decls.iter().flatten() {
            if k == "font-family" || k == "font" {
                let v = v.strip_prefix("var(").map_or(v.as_str(), |n| self.vars.get(n.trim_end_matches(')').trim()).map_or("", |s| s.as_str()));
                o.insert(commas(v)[0].trim_matches(['"', '\'']).to_lowercase());
            }
        }
        o
    }

    /// Every url() in the rules and the frames.
    pub fn urls(&self) -> Vec<String> {
        let mut o = Vec::new();
        for (k, v, _) in self.decls.iter().flatten() {
            if (k.starts_with("background") || k.starts_with("mask")) && v.contains("url(") {
                o.extend(commas(v).into_iter().filter_map(css_url));
            }
        }
        o
    }

    /// elements some `::after` rule could give a box (their right-most part)
    pub fn pseudo(&self, d: &mut Dom, tag: &str) {
        let mut on: Vec<El> = Vec::new();
        for (s, _) in &self.rules {
            if matches!(&s.chain[0].0[..], [Part::Tag(t)] if t == tag) && s.chain.len() > 1 {
                for i in 0..d.nodes.len() as El {
                    if !d.n(i).tag.starts_with('#') && s.chain[1].0.iter().all(|p| holds(p, d, i)) && !on.contains(&i) {
                        on.push(i);
                    }
                }
            }
        }
        for i in on {
            let c = d.nodes.len() as El;
            d.nodes.push(crate::domjs::DNode { tag: tag.into(), parent: Some(i), ..Default::default() });
            let ch = &mut d.nodes[i as usize].children;
            if tag == "#before" { ch.insert(0, c) } else { ch.push(c) }
        }
    }

    /// The cascade for one element, its inline style on top.
    pub fn style(&self, d: &Dom, i: El, env: &Env) -> Css {
        let n = d.n(i);
        let mut hit: Vec<((u32, u32, u32), usize)> = Vec::new();
        let mut look = |l: Option<&Vec<usize>>| {
            for &r in l.into_iter().flatten() {
                let (s, k) = &self.rules[r];
                if matches(s, d, i) {
                    hit.push((s.spec, *k));
                }
            }
        };
        look(Some(&self.any));
        look(self.by.get(&n.tag));
        if !n.id.is_empty() {
            look(self.by.get(&format!("#{}", n.id)));
        }
        for c in &n.classes {
            look(self.by.get(&format!(".{c}")));
        }
        hit.sort_unstable();
        hit.dedup();
        let mut c = Css::new(&n.tag);
        for (_, k) in &hit {
            for (k, v, _) in self.decls[*k].iter().filter(|d| !d.2) {
                c.apply(k, v, env);
            }
        }
        for (k, v) in &n.style {
            c.apply(k, v, env);
        }
        for (_, k) in &hit {
            for (k, v, _) in self.decls[*k].iter().filter(|d| d.2) {
                c.apply(k, v, env);
            }
        }
        c
    }
}

// ----------------------------------------------------------------- values --

/// px + share of the box + share of the font size
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Len {
    pub px: f32,
    pub pct: f32,
    pub em: f32,
}

impl Len {
    pub const fn px(px: f32) -> Len {
        Len { px, pct: 0.0, em: 0.0 }
    }
    pub const fn pct(p: f32) -> Len {
        Len { px: 0.0, pct: p, em: 0.0 }
    }
    pub fn of(&self, whole: f32, em: f32) -> f32 {
        self.px + self.pct * whole + self.em * em
    }
}

/// What a value is worked out against.
pub struct Env<'a> {
    pub vars: &'a HashMap<String, String>,
    pub images: &'a HashMap<String, usize>,
    pub rem: f32,
    pub page: (f32, f32),
}

fn len(v: &str, e: &Env) -> Option<Len> {
    let v = v.trim();
    if let Some(c) = v.strip_prefix("calc(").and_then(|c| c.strip_suffix(')')) {
        return calc(c, e);
    }
    let split = v.find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+'))).unwrap_or(v.len());
    // "1e-7px" (a script's rounding)
    let split = if v[split..].starts_with("e-") || v[split..].starts_with("e+") {
        split + 2 + v[split + 2..].find(|c: char| !c.is_ascii_digit()).unwrap_or(v.len() - split - 2)
    } else { split };
    let n: f32 = v[..split].parse().ok()?;
    Some(match &v[split..] {
        "" | "px" => Len::px(n),
        "%" => Len::pct(n / 100.0),
        "em" => Len { em: n, ..Default::default() },
        "rem" => Len::px(n * e.rem),
        "vh" => Len::px(n / 100.0 * e.page.1),
        "vw" => Len::px(n / 100.0 * e.page.0),
        _ => return None,
    })
}

/// `a + b * c` over lengths; a plain number is a length in px.
fn calc(s: &str, e: &Env) -> Option<Len> {
    let mut spaced = String::new();
    let b: Vec<char> = s.chars().collect();
    for (i, &c) in b.iter().enumerate() {
        // `-` and `+` are operators only after a value
        let after = b[..i].iter().rev().find(|c| !c.is_whitespace()).map_or(false, |c| c.is_alphanumeric() || *c == '%' || *c == ')');
        if matches!(c, '*' | '/') || matches!(c, '+' | '-') && after {
            spaced.push(' ');
            spaced.push(c);
            spaced.push(' ');
        } else {
            spaced.push(c);
        }
    }
    let w = words(&spaced);
    let mut sum = Len::default();
    let (mut term, mut sign) = (len(w.first()?, e)?, 1.0);
    let mut i = 1;
    let add = |s: &mut Len, t: Len, k: f32| { s.px += t.px * k; s.pct += t.pct * k; s.em += t.em * k; };
    while i + 1 < w.len() {
        let r = len(w[i + 1], e)?;
        match w[i] {
            "*" => {
                // one side is a plain number
                let (l, k) = if r.pct == 0.0 && r.em == 0.0 && w[i + 1].parse::<f32>().is_ok() { (term, r.px) } else { (r, term.px) };
                term = Len { px: l.px * k, pct: l.pct * k, em: l.em * k };
            }
            "/" => term = Len { px: term.px / r.px, pct: term.pct / r.px, em: term.em / r.px },
            op => {
                add(&mut sum, term, sign);
                term = r;
                sign = if op == "-" { -1.0 } else { 1.0 };
            }
        }
        i += 2;
    }
    add(&mut sum, term, sign);
    Some(sum)
}

/// degrees
fn angle(v: &str) -> Option<f32> {
    let v = v.trim();
    for (u, k) in [("deg", 1.0), ("grad", 0.9), ("rad", 57.29578), ("turn", 360.0)] {
        if let Some(n) = v.strip_suffix(u) {
            return n.trim().parse::<f32>().ok().map(|x| x * k);
        }
    }
    v.parse().ok()
}

fn weight(v: &str) -> u32 {
    match v.trim() { "bold" | "bolder" => 700, "lighter" => 300, "normal" => 400, n => n.parse().unwrap_or(400) }
}

pub fn parse_color(v: &str) -> Option<[f32; 4]> {
    let v = v.trim().to_lowercase();
    if let Some(h) = v.strip_prefix('#') {
        if !h.is_ascii() {
            return None;
        }
        let n = |s: &str| u8::from_str_radix(s, 16).ok().map(|x| x as f32 / 255.0);
        return match h.len() {
            3 | 4 => {
                let mut c = [1.0; 4];
                for (i, x) in h.chars().enumerate() {
                    c[i] = n(&format!("{x}{x}"))?;
                }
                Some(c)
            }
            6 | 8 => Some([n(&h[0..2])?, n(&h[2..4])?, n(&h[4..6])?, if h.len() == 8 { n(&h[6..8])? } else { 1.0 }]),
            _ => None,
        };
    }
    if v.starts_with("rgb") {
        let inner = v.split_once('(')?.1.trim_end_matches(')').replace(['/', ' '], ",");
        let p: Vec<f32> = inner.split(',').filter(|x| !x.is_empty()).map(|x| match x.strip_suffix('%') {
            Some(p) => p.parse::<f32>().map(|p| p * 2.55),
            None => x.parse::<f32>(),
        }).collect::<Result<_, _>>().ok()?;
        return if p.len() >= 3 {
            Some([p[0] / 255.0, p[1] / 255.0, p[2] / 255.0, p.get(3).map_or(1.0, |a| a.clamp(0.0, 1.0))])
        } else { None };
    }
    let hex = match v.as_str() {
        "transparent" => return Some([0.0; 4]),
        "white" => 0xffffff,
        "black" => 0x000000,
        "red" => 0xff0000,
        "green" => 0x008000,
        "lime" => 0x00ff00,
        "blue" => 0x0000ff,
        "yellow" => 0xffff00,
        "orange" => 0xffa500,
        "orangered" => 0xff4500,
        "cyan" | "aqua" => 0x00ffff,
        "magenta" | "fuchsia" => 0xff00ff,
        "purple" => 0x800080,
        "pink" => 0xffc0cb,
        "gold" => 0xffd700,
        "grey" | "gray" => 0x808080,
        "darkgrey" | "darkgray" => 0xa9a9a9,
        "lightgrey" | "lightgray" => 0xd3d3d3,
        "silver" => 0xc0c0c0,
        "maroon" => 0x800000,
        "navy" => 0x000080,
        "teal" => 0x008080,
        "darkred" => 0x8b0000,
        "crimson" => 0xdc143c,
        "cornflowerblue" => 0x6495ed,
        "dodgerblue" => 0x1e90ff,
        _ => return None,
    };
    Some([(hex >> 16 & 255) as f32 / 255.0, (hex >> 8 & 255) as f32 / 255.0, (hex & 255) as f32 / 255.0, 1.0])
}

#[derive(Clone, Debug, PartialEq)]
pub enum GradKind {
    /// degrees, 0 = to the top, clockwise; None: towards a corner (x, y signs)
    Linear(Result<f32, (f32, f32)>),
    /// circle, reach (0 farthest corner, 1 closest side, 2 farthest side, 3 closest corner), own radii
    Radial(bool, u8, Option<(Len, Len)>),
    /// from, degrees
    Conic(f32),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Grad {
    pub kind: GradKind,
    pub at: (Len, Len),
    /// a conic's places are shares of the turn
    pub stops: Vec<([f32; 4], Option<Len>)>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Paint {
    Image(usize),
    Grad(Rc<Grad>),
}

/// `at` positions: 50% 50%, left bottom, 12px
fn place(w: &[&str], e: &Env) -> Option<(Len, Len)> {
    let one = |s: &str| match s {
        "center" => Some(Len::pct(0.5)),
        "left" | "top" => Some(Len::default()),
        "right" | "bottom" => Some(Len::pct(1.0)),
        s => len(s, e),
    };
    match w {
        [a] if matches!(*a, "top" | "bottom") => Some((Len::pct(0.5), one(a)?)),
        [a] => Some((one(a)?, Len::pct(0.5))),
        [a, b, ..] if matches!(*a, "top" | "bottom") || matches!(*b, "left" | "right") => Some((one(b)?, one(a)?)),
        [a, b, ..] => Some((one(a)?, one(b)?)),
        [] => None,
    }
}

fn paint(v: &str, e: &Env) -> Option<Paint> {
    let v = v.trim();
    if v.starts_with("url(") {
        return e.images.get(&css_url(v)?.to_lowercase()).map(|i| Paint::Image(*i));
    }
    let (f, rest) = v.split_once("-gradient(")?;
    let args = commas(rest.strip_suffix(')')?);
    let mut kind = match f { "linear" => GradKind::Linear(Ok(180.0)), "radial" => GradKind::Radial(false, 0, None), "conic" => GradKind::Conic(0.0), _ => return None };
    let mut at = (Len::pct(0.5), Len::pct(0.5));
    let first = args.first()?;
    let mut skip = 0;
    if words(first).first().and_then(|w| parse_color(w)).is_none() {
        skip = 1;
        let w = words(first);
        let ap = w.iter().position(|x| *x == "at");
        if let Some(p) = ap {
            at = place(&w[p + 1..], e)?;
        }
        let head = &w[..ap.unwrap_or(w.len())];
        match &mut kind {
            GradKind::Linear(a) => *a = match head {
                ["to", s] => Ok(match *s { "top" => 0.0, "right" => 90.0, "bottom" => 180.0, _ => 270.0 }),
                ["to", a, b] => Err((if [a, b].contains(&&"right") { 1.0 } else { -1.0 }, if [a, b].contains(&&"bottom") { 1.0 } else { -1.0 })),
                [d] => Ok(angle(d)?),
                _ => return None,
            },
            GradKind::Conic(a) => if let ["from", d] = head { *a = angle(d)? },
            GradKind::Radial(circle, reach, own) => {
                let mut r = Vec::new();
                for h in head {
                    match *h {
                        "circle" => *circle = true,
                        "ellipse" => {}
                        "farthest-corner" => *reach = 0,
                        "closest-side" => *reach = 1,
                        "farthest-side" => *reach = 2,
                        "closest-corner" => *reach = 3,
                        l => r.push(len(l, e)?),
                    }
                }
                if let Some(a) = r.first() {
                    *own = Some((*a, *r.get(1).unwrap_or(a)));
                    *circle |= r.len() == 1;
                }
            }
        }
    }
    let conic = matches!(kind, GradKind::Conic(_));
    let mut stops = Vec::new();
    for a in &args[skip..] {
        let w = words(a);
        let c = parse_color(w.first()?)?;
        let pos = |s: &str| if conic && !s.ends_with('%') { angle(s).map(|d| Len::pct(d / 360.0)) } else { len(s, e) };
        if w.len() == 1 {
            stops.push((c, None));
        }
        for p in &w[1..] {
            stops.push((c, Some(pos(p)?)));
        }
    }
    Some(Paint::Grad(Rc::new(Grad { kind, at, stops })))
}

#[derive(Clone, Debug, PartialEq)]
pub enum Clip {
    Polygon(Vec<(Len, Len)>),
    Ellipse(Len, Len, Len, Len),
    /// outlines in px, already flattened
    Path(Vec<Vec<(f32, f32)>>),
}

/// An SVG path's outlines, one polygon each.
pub fn path_points(d: &str) -> Vec<Vec<(f32, f32)>> {
    let b = d.as_bytes();
    let mut i = 0;
    let mut num = |i: &mut usize| -> Option<f32> {
        while *i < b.len() && (b[*i].is_ascii_whitespace() || b[*i] == b',') {
            *i += 1;
        }
        let st = *i;
        let mut dot = false;
        while *i < b.len() {
            match b[*i] {
                b'-' | b'+' if *i > st && !matches!(b[*i - 1], b'e' | b'E') => break,
                b'.' if dot => break,
                b'.' => dot = true,
                b'0'..=b'9' | b'-' | b'+' => {}
                b'e' | b'E' if *i > st => {}
                _ => break,
            }
            *i += 1;
        }
        std::str::from_utf8(&b[st..*i]).ok()?.parse().ok()
    };
    let mut all: Vec<Vec<(f32, f32)>> = Vec::new();
    let mut p: Vec<(f32, f32)> = Vec::new();
    let (mut at, mut start, mut ctrl) = ((0.0f32, 0.0f32), (0.0, 0.0), (0.0, 0.0));
    let mut cmd = b' ';
    while i < b.len() {
        if b[i].is_ascii_whitespace() || b[i] == b',' {
            i += 1;
            continue;
        }
        if b[i].is_ascii_alphabetic() {
            cmd = b[i];
            i += 1;
        }
        let rel = cmd.is_ascii_lowercase();
        let o = if rel { at } else { (0.0, 0.0) };
        let mut n = |k: usize| -> Option<Vec<f32>> { (0..k).map(|_| num(&mut i)).collect() };
        let curve = |p: &mut Vec<(f32, f32)>, a: (f32, f32), b: (f32, f32), c: (f32, f32), d: (f32, f32)| {
            for k in 1..=16 {
                let t = k as f32 / 16.0;
                let u = 1.0 - t;
                let f = |a: f32, b: f32, c: f32, d: f32| u * u * u * a + 3.0 * u * u * t * b + 3.0 * u * t * t * c + t * t * t * d;
                p.push((f(a.0, b.0, c.0, d.0), f(a.1, b.1, c.1, d.1)));
            }
        };
        let last = at;
        match cmd.to_ascii_uppercase() {
            b'M' => {
                let Some(v) = n(2) else { break };
                at = (o.0 + v[0], o.1 + v[1]);
                start = at;
                if p.len() > 2 { all.push(std::mem::take(&mut p)); }
                p.clear();
                p.push(at);
                cmd = if rel { b'l' } else { b'L' };
            }
            b'L' => { let Some(v) = n(2) else { break }; at = (o.0 + v[0], o.1 + v[1]); p.push(at); }
            b'H' => { let Some(v) = n(1) else { break }; at.0 = o.0 + v[0]; p.push(at); }
            b'V' => { let Some(v) = n(1) else { break }; at.1 = o.1 + v[0]; p.push(at); }
            b'C' => {
                let Some(v) = n(6) else { break };
                let (c1, c2, e) = ((o.0 + v[0], o.1 + v[1]), (o.0 + v[2], o.1 + v[3]), (o.0 + v[4], o.1 + v[5]));
                curve(&mut p, last, c1, c2, e);
                at = e;
                ctrl = c2;
            }
            b'S' => {
                let Some(v) = n(4) else { break };
                let (c2, e) = ((o.0 + v[0], o.1 + v[1]), (o.0 + v[2], o.1 + v[3]));
                curve(&mut p, last, (2.0 * at.0 - ctrl.0, 2.0 * at.1 - ctrl.1), c2, e);
                at = e;
                ctrl = c2;
            }
            b'Q' => {
                let Some(v) = n(4) else { break };
                let (c, e) = ((o.0 + v[0], o.1 + v[1]), (o.0 + v[2], o.1 + v[3]));
                let k = |a: f32, b: f32| a + (b - a) * 2.0 / 3.0;
                curve(&mut p, last, (k(last.0, c.0), k(last.1, c.1)), (k(e.0, c.0), k(e.1, c.1)), e);
                at = e;
            }
            b'A' => {
                let Some(v) = n(7) else { break };
                let e = (o.0 + v[5], o.1 + v[6]);
                arc(&mut p, last, e, v[0].abs(), v[1].abs(), v[2], v[3] != 0.0, v[4] != 0.0);
                at = e;
            }
            b'Z' => { at = start; cmd = b' '; }
            _ => break,
        }
        if !matches!(cmd.to_ascii_uppercase(), b'C' | b'S') {
            ctrl = at;
        }
    }
    if p.len() > 2 { all.push(p); }
    all
}

/// An elliptical arc by its end points (SVG 1.1 F.6).
#[allow(clippy::too_many_arguments)]
fn arc(p: &mut Vec<(f32, f32)>, a: (f32, f32), b: (f32, f32), rx: f32, ry: f32, rot: f32, large: bool, sweep: bool) {
    if rx < 1e-3 || ry < 1e-3 || a == b {
        p.push(b);
        return;
    }
    let (sn, cs) = rot.to_radians().sin_cos();
    let (dx, dy) = ((a.0 - b.0) / 2.0, (a.1 - b.1) / 2.0);
    let (x1, y1) = (cs * dx + sn * dy, -sn * dx + cs * dy);
    let k = ((x1 / rx).powi(2) + (y1 / ry).powi(2)).sqrt().max(1.0);
    let (rx, ry) = (rx * k, ry * k);
    let q = (rx * ry).powi(2) - (rx * y1).powi(2) - (ry * x1).powi(2);
    let mut f = (q.max(0.0) / ((rx * y1).powi(2) + (ry * x1).powi(2))).sqrt();
    if large == sweep {
        f = -f;
    }
    let (cx, cy) = (f * rx * y1 / ry, -f * ry * x1 / rx);
    let (mx, my) = (cs * cx - sn * cy + (a.0 + b.0) / 2.0, sn * cx + cs * cy + (a.1 + b.1) / 2.0);
    let t0 = ((y1 - cy) / ry).atan2((x1 - cx) / rx);
    let t1 = ((-y1 - cy) / ry).atan2((-x1 - cx) / rx);
    let tau = std::f32::consts::TAU;
    let mut dt = (t1 - t0) % tau;
    if sweep && dt < 0.0 { dt += tau } else if !sweep && dt > 0.0 { dt -= tau }
    let n = ((dt.abs() / 0.06).ceil() as usize).clamp(1, 128);
    for i in 1..=n {
        let (s, c) = (t0 + dt * i as f32 / n as f32).sin_cos();
        p.push((mx + cs * rx * c - sn * ry * s, my + sn * rx * c + cs * ry * s));
    }
}

fn clip(v: &str, e: &Env) -> Option<Clip> {
    let v = v.trim().trim_start_matches("border-box").trim();
    let (f, a) = v.split_once('(')?;
    let a = a.strip_suffix(')')?.trim();
    match f {
        "polygon" => {
            let mut p = Vec::new();
            for q in commas(a) {
                if let [x, y] = words(q)[..] {
                    p.push((len(x, e)?, len(y, e)?));
                }
            }
            Some(Clip::Polygon(p))
        }
        "ellipse" | "circle" => {
            let (r, at) = a.split_once("at").unwrap_or((a, "50% 50%"));
            let r: Vec<Len> = words(r).iter().filter_map(|x| len(x, e)).collect();
            let at = place(&words(at), e)?;
            let rx = *r.first()?;
            Some(Clip::Ellipse(rx, *r.get(1).unwrap_or(&rx), at.0, at.1))
        }
        "inset" => {
            let r: Vec<Len> = words(a).iter().filter_map(|x| len(x, e)).collect();
            let g = |i: usize| *r.get(i).or(r.get(i.wrapping_sub(2))).or(r.first()).unwrap_or(&Len::default());
            let far = |l: Len| Len { px: -l.px, pct: 1.0 - l.pct, em: -l.em };
            let (t, rt, b, l) = (g(0), g(1), g(2), g(3));
            Some(Clip::Polygon(vec![(l, t), (far(rt), t), (far(rt), far(b)), (l, far(b))]))
        }
        "path" => Some(Clip::Path(path_points(a.trim_matches(['"', '\''])))),
        _ => None,
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tf {
    Move(Len, Len),
    Scale(f32, f32),
    /// degrees
    Turn(f32),
    Skew(f32, f32),
}

fn transform(v: &str, e: &Env) -> Option<Vec<Tf>> {
    let mut o = Vec::new();
    for w in words(v) {
        let Some((f, a)) = w.split_once('(') else { return if w == "none" { Some(o) } else { None } };
        let a = commas(a.strip_suffix(')')?);
        let n = |i: usize| a.get(i).and_then(|x| x.parse::<f32>().ok());
        let l = |i: usize| a.get(i).map_or(Some(Len::default()), |x| len(x, e));
        o.push(match f {
            "translate" | "translate3d" => Tf::Move(l(0)?, l(1)?),
            "translateX" => Tf::Move(l(0)?, Len::default()),
            "translateY" => Tf::Move(Len::default(), l(0)?),
            "scale" | "scale3d" => Tf::Scale(n(0)?, n(1).unwrap_or(n(0)?)),
            "scaleX" => Tf::Scale(n(0)?, 1.0),
            "scaleY" => Tf::Scale(1.0, n(0)?),
            "rotate" | "rotateZ" => Tf::Turn(angle(a[0])?),
            "skewX" | "skew" => Tf::Skew(angle(a[0])?, 0.0),
            "skewY" => Tf::Skew(0.0, angle(a[0])?),
            // no depth here: a tilt away is a squeeze
            "rotateX" => Tf::Scale(1.0, angle(a[0])?.to_radians().cos()),
            "rotateY" => Tf::Scale(angle(a[0])?.to_radians().cos(), 1.0),
            _ => continue,
        });
    }
    Some(o)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Display {
    None,
    Block,
    Flex,
    Inline,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pos {
    Static,
    Relative,
    Absolute,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Just {
    Start,
    Center,
    End,
    Between,
    Around,
    Evenly,
    Stretch,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Anim {
    pub name: String,
    /// seconds
    pub dur: f32,
    pub delay: f32,
    /// infinity: for ever
    pub count: f32,
    pub reverse: bool,
    pub alternate: bool,
    pub forwards: bool,
    pub backwards: bool,
    pub paused: bool,
    /// steps(n); 0 = smooth
    pub steps: u32,
    pub linear: bool,
}

impl Default for Anim {
    fn default() -> Self {
        Anim { name: String::new(), dur: 0.0, delay: 0.0, count: 1.0, reverse: false, alternate: false, forwards: false, backwards: false, paused: false, steps: 0, linear: false }
    }
}

/// background-size / mask-size
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Size {
    Auto,
    Contain,
    Cover,
    Own(Option<Len>, Option<Len>),
}

/// a background or mask picture and where it goes
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    pub paint: Option<Paint>,
    pub x: Len,
    pub y: Len,
    pub size: Size,
    pub repeat: bool,
}

/// top right bottom left
type Sides<X> = [X; 4];

#[derive(Clone, Debug, PartialEq)]
pub struct Css {
    pub display: Display,
    pub pos: Pos,
    pub inset: Sides<Option<Len>>,
    pub w: Option<Len>,
    pub h: Option<Len>,
    pub min: (Option<Len>, Option<Len>),
    pub max: (Option<Len>, Option<Len>),
    /// None: auto
    pub margin: Sides<Option<Len>>,
    pub padding: Sides<Len>,
    pub border: Sides<(f32, [f32; 4])>,
    /// top left, top right, bottom right, bottom left
    pub radius: Sides<Len>,
    /// the engine's default, unlike a browser's: two 153 px cells with borders
    /// stand side by side in 306 px (M4 GT3)
    pub border_box: bool,
    pub column: bool,
    pub wrap: bool,
    pub justify: Just,
    pub align: Just,
    pub align_self: Option<Just>,
    pub grow: f32,
    pub shrink: f32,
    pub basis: Option<Len>,
    pub color: Option<[f32; 4]>,
    pub font_size: Option<Len>,
    pub family: Option<String>,
    pub weight: Option<u32>,
    pub italic: Option<bool>,
    pub spacing: Option<Len>,
    /// None inherits; Some(None): normal
    pub line: Option<Option<Len>>,
    pub text_align: Option<u8>,
    /// wraps, keeps its spaces
    pub white: Option<(bool, bool)>,
    pub shadow: Option<Rc<Vec<(f32, f32, f32, [f32; 4])>>>,
    /// an outline round the letters: colour, width in px
    pub text_stroke: (Option<[f32; 4]>, Option<f32>),
    pub fit: bool,
    pub bg: [f32; 4],
    pub back: Layer,
    /// a second picture, under the first and placed like it
    pub under: Option<Paint>,
    pub mask: Layer,
    pub clip: Option<Rc<Clip>>,
    pub opacity: f32,
    pub visible: Option<bool>,
    pub hidden: bool,
    pub z: Option<i32>,
    pub tf: Option<Rc<Vec<Tf>>>,
    pub origin: (Len, Len),
    /// brightness, saturation, hue turn (degrees)
    pub filter: (f32, f32, f32),
    pub anim: Option<Rc<Anim>>,
    /// the engine's own radial wipe: x, y, radius, from, to, kind
    pub wipe: Option<[f32; 6]>,
    pub fill: Option<[f32; 4]>,
    pub stroke: Option<([f32; 4], f32)>,
    pub content: Option<String>,
    /// 0 over, 1 multiply, 2 screen
    pub blend: u8,
}

impl Css {
    pub fn new(tag: &str) -> Css {
        let l = Layer { paint: None, x: Len::default(), y: Len::default(), size: Size::Auto, repeat: true };
        Css {
            display: match tag { "span" | "i" | "b" | "a" | "em" | "strong" | "small" | "sup" | "sub" | "br" | "#text" | "#after" | "#before" | "img" | "svg" => Display::Inline,
                                 "script" | "style" | "head" | "link" | "meta" | "title" => Display::None, _ => Display::Block },
            pos: Pos::Static, inset: [None; 4], w: None, h: None, min: (None, None), max: (None, None),
            margin: [Some(Len::default()); 4], padding: [Len::default(); 4], border: [(0.0, [0.0; 4]); 4], radius: [Len::default(); 4],
            border_box: true, column: false, wrap: false, justify: Just::Start, align: Just::Stretch, align_self: None,
            grow: 0.0, shrink: 1.0, basis: None, color: None, font_size: None, family: None,
            weight: if matches!(tag, "b" | "strong") { Some(700) } else { None }, italic: None,
            spacing: None, line: None, text_align: None, white: None, shadow: None, text_stroke: (None, None), fit: false, bg: [0.0; 4],
            back: l.clone(), under: None, mask: l, clip: None, opacity: 1.0, visible: None, hidden: false, z: None, tf: None,
            origin: (Len::pct(0.5), Len::pct(0.5)), filter: (1.0, 1.0, 0.0), anim: None, wipe: None, fill: None, stroke: None,
            content: None, blend: 0,
        }
    }

    fn anim_mut(&mut self) -> &mut Anim {
        Rc::make_mut(self.anim.get_or_insert_with(Default::default))
    }

    /// One declaration; what is not understood changes nothing.
    pub fn apply(&mut self, k: &str, v: &str, e: &Env) {
        let sub;
        let mut v = v.trim();
        if v.contains("var(") {
            let mut s = v.to_string();
            while let Some(p) = s.find("var(") {
                let Some(q) = s[p..].find(')') else { return };
                let inner = &s[p + 4..p + q];
                let (n, dflt) = inner.split_once(',').unwrap_or((inner, ""));
                let r = e.vars.get(n.trim()).cloned().unwrap_or(dflt.trim().to_string());
                s.replace_range(p..p + q + 1, &r);
            }
            sub = s;
            v = &sub;
        }
        let l = |v: &str| len(v, e);
        let auto = |v: &str| if matches!(v, "auto" | "none") { Some(None) } else { len(v, e).map(Some) };
        let just = |v: &str| Some(match v {
            "flex-start" | "start" | "left" | "top" | "baseline" => Just::Start,
            "center" => Just::Center,
            "flex-end" | "end" | "right" | "bottom" => Just::End,
            "space-between" => Just::Between,
            "space-around" => Just::Around,
            "space-evenly" => Just::Evenly,
            "stretch" | "normal" => Just::Stretch,
            _ => return None,
        });
        // 1..4 values around the box
        let four = |n: usize, i: usize| match n { 1 => 0, 2 => i % 2, 3 => [0, 1, 2, 1][i], _ => i };
        let secs = |v: &str| v.strip_suffix("ms").and_then(|x| x.parse::<f32>().ok()).map(|x| x / 1000.0)
            .or_else(|| v.strip_suffix('s').and_then(|x| x.parse::<f32>().ok()));
        let first = || words(commas(v)[0]).first().copied().unwrap_or("");
        macro_rules! put { ($t:expr, $v:expr) => { if let Some(x) = $v { $t = x; } } }
        match k {
            "display" => self.display = match v { "none" => Display::None, "flex" | "inline-flex" => Display::Flex, "inline" | "inline-block" => Display::Inline, _ => Display::Block },
            "position" => self.pos = match v { "absolute" | "fixed" => Pos::Absolute, "relative" => Pos::Relative, _ => Pos::Static },
            "top" => put!(self.inset[0], auto(v)),
            "right" => put!(self.inset[1], auto(v)),
            "bottom" => put!(self.inset[2], auto(v)),
            "left" => put!(self.inset[3], auto(v)),
            "width" => put!(self.w, auto(v)),
            "height" => put!(self.h, auto(v)),
            "min-width" => put!(self.min.0, auto(v)),
            "min-height" => put!(self.min.1, auto(v)),
            "max-width" => put!(self.max.0, auto(v)),
            "max-height" => put!(self.max.1, auto(v)),
            "margin" => { let w = words(v); for i in 0..4 { put!(self.margin[i], w.get(four(w.len(), i)).and_then(|x| auto(x))); } }
            "margin-top" => put!(self.margin[0], auto(v)),
            "margin-right" => put!(self.margin[1], auto(v)),
            "margin-bottom" => put!(self.margin[2], auto(v)),
            "margin-left" => put!(self.margin[3], auto(v)),
            "padding" => { let w = words(v); for i in 0..4 { put!(self.padding[i], w.get(four(w.len(), i)).and_then(|x| l(x))); } }
            "padding-top" => put!(self.padding[0], l(v)),
            "padding-right" => put!(self.padding[1], l(v)),
            "padding-bottom" => put!(self.padding[2], l(v)),
            "padding-left" => put!(self.padding[3], l(v)),
            "border" | "border-top" | "border-right" | "border-bottom" | "border-left" => {
                let (mut b, mut c, mut on) = (1.0, [0.0, 0.0, 0.0, 1.0], false);
                for w in words(v) {
                    if let Some(x) = l(w) { b = x.px; on = true; }
                    else if let Some(x) = parse_color(w) { c = x; }
                    else if w == "none" { on = false; b = 0.0; }
                }
                let b = if on { (b, c) } else { (0.0, c) };
                let one = ["border-top", "border-right", "border-bottom", "border-left"].iter().position(|x| *x == k);
                for i in 0..4 { if one.map_or(true, |o| o == i) { self.border[i] = b; } }
            }
            "border-color" => if let Some(c) = parse_color(v) { self.border.iter_mut().for_each(|b| b.1 = c) },
            "border-width" => { let w = words(v); for i in 0..4 { put!(self.border[i].0, w.get(four(w.len(), i)).and_then(|x| l(x)).map(|x| x.px)); } }
            "border-radius" => { let w = words(v); for i in 0..4 { put!(self.radius[i], w.get(four(w.len(), i)).and_then(|x| l(x))); } }
            "border-top-left-radius" => put!(self.radius[0], words(v).first().and_then(|x| l(x))),
            "border-top-right-radius" => put!(self.radius[1], words(v).first().and_then(|x| l(x))),
            "border-bottom-right-radius" => put!(self.radius[2], words(v).first().and_then(|x| l(x))),
            "border-bottom-left-radius" => put!(self.radius[3], words(v).first().and_then(|x| l(x))),
            "box-sizing" => self.border_box = v == "border-box",
            "flex-direction" => self.column = v.starts_with("column"),
            "flex-wrap" => self.wrap = v.starts_with("wrap"),
            "justify-content" => put!(self.justify, just(v)),
            "align-items" => put!(self.align, just(v)),
            "align-self" => self.align_self = just(v),
            "flex" => {
                let w = words(v);
                if v == "none" { self.grow = 0.0; self.shrink = 0.0; self.basis = None; return; }
                if let Some(g) = w.first().and_then(|x| x.parse().ok()) {
                    self.grow = g;
                    self.shrink = w.get(1).and_then(|x| x.parse().ok()).unwrap_or(1.0);
                    self.basis = match w.last() { Some(b) if w.len() > 1 && b.parse::<f32>().is_err() || w.len() == 3 => l(b), _ => Some(Len::default()) };
                }
            }
            "flex-grow" => put!(self.grow, v.parse().ok()),
            "flex-shrink" => put!(self.shrink, v.parse().ok()),
            "flex-basis" => put!(self.basis, auto(v)),
            "color" => if let Some(c) = parse_color(v) { self.color = Some(c) },
            "font-size" => if let Some(x) = l(v) { self.font_size = Some(x) },
            "font-family" | "font" => {
                let f = commas(v)[0].trim_matches(['"', '\'']).to_lowercase();
                if !f.is_empty() { self.family = Some(f) }
            }
            "font-weight" => self.weight = Some(weight(v)),
            "font-style" => self.italic = Some(v == "italic"),
            "letter-spacing" => self.spacing = if v == "normal" { Some(Len::default()) } else { l(v) },
            "line-height" => self.line = if v == "normal" { Some(None) } else {
                // a bare number counts font sizes
                match v.parse::<f32>() { Ok(n) => Some(Some(Len { em: n, ..Default::default() })), Err(_) => l(v).map(|x| Some(Len { em: x.em + x.pct, pct: 0.0, px: x.px })) }
            },
            "text-align" => self.text_align = Some(match v { "center" => 1, "right" | "end" => 2, _ => 0 }),
            "white-space" => self.white = Some(match v { "nowrap" => (false, false), "pre" => (false, true), "pre-wrap" => (true, true), _ => (true, false) }),
            "text-shadow" => self.shadow = if v == "none" { None } else {
                Some(Rc::new(commas(v).into_iter().filter_map(|s| {
                    let w = words(s);
                    let n: Vec<f32> = w.iter().filter_map(|x| l(x)).map(|x| x.px + x.em * 16.0).collect();
                    let c = w.iter().find_map(|x| parse_color(x))?;
                    Some((*n.first()?, *n.get(1)?, n.get(2).copied().unwrap_or(0.0), c))
                }).collect()))
            },
            "text-stroke-color" | "-webkit-text-stroke-color" => if let Some(c) = parse_color(v) { self.text_stroke.0 = Some(c) },
            "text-stroke-width" | "-webkit-text-stroke-width" => if let Some(x) = l(v) { self.text_stroke.1 = Some(x.px) },
            "coh-font-fit-mode" => self.fit = matches!(v, "shrink" | "fit"),
            "background-color" => put!(self.bg, parse_color(v)),
            "background" | "background-image" => {
                if k == "background" && !v.contains('(') {
                    self.back.paint = None;
                    self.bg = parse_color(v).unwrap_or([0.0; 4]);
                    return;
                }
                let mut p = commas(v).into_iter().filter_map(|x| paint(words(x).first()?, e));
                self.back.paint = p.next();
                self.under = p.next();
            }
            "background-position" => put!((self.back.x, self.back.y), place(&words(commas(v)[0]), e)),
            "background-position-x" => put!(self.back.x, place(&[v, "0"], e).map(|p| p.0)),
            "background-position-y" => put!(self.back.y, place(&["0", v], e).map(|p| p.1)),
            "background-size" => put!(self.back.size, size(first(), v, e)),
            "background-repeat" => self.back.repeat = !v.contains("no-repeat"),
            // (what does not parse leaves the value as it was)
            "mask-image" | "-webkit-mask-image" => {
                let p = commas(v).into_iter().find_map(|x| paint(x, e));
                if p.is_some() || v == "none" || v.contains("url(") { self.mask.paint = p }
            }
            "mask-position" => put!((self.mask.x, self.mask.y), place(&words(commas(v)[0]), e)),
            "mask-size" => put!(self.mask.size, size(first(), v, e)),
            "mask-repeat" => self.mask.repeat = !v.contains("no-repeat"),
            "clip-path" => if v == "none" { self.clip = None } else { put!(self.clip, clip(v, e).map(|c| Some(Rc::new(c)))) },
            "opacity" => put!(self.opacity, v.parse::<f32>().ok().filter(|x| !x.is_nan()).map(|x| x.clamp(0.0, 1.0))),
            "visibility" => self.visible = Some(v == "visible"),
            "overflow" => self.hidden = v == "hidden",
            "z-index" => self.z = v.parse().ok(),
            "transform" => put!(self.tf, transform(v, e).map(|t| if t.is_empty() { None } else { Some(Rc::new(t)) })),
            "transform-origin" => put!(self.origin, { let w = words(v); place(&w[..w.len().min(2)], e) }),
            "filter" => {
                self.filter = (1.0, 1.0, 0.0);
                for w in words(v) {
                    let Some((f, a)) = w.split_once('(') else { continue };
                    let a = a.trim_end_matches(')');
                    let n = a.strip_suffix('%').and_then(|x| x.parse::<f32>().ok()).map(|x| x / 100.0).or_else(|| a.parse().ok());
                    match (f, n) {
                        ("brightness", Some(n)) => self.filter.0 *= n,
                        ("saturate", Some(n)) => self.filter.1 *= n,
                        ("grayscale", Some(n)) => self.filter.1 *= 1.0 - n.min(1.0),
                        ("opacity", Some(n)) => self.opacity *= n,
                        ("hue-rotate", _) => self.filter.2 += angle(a).unwrap_or(0.0),
                        _ => {} // a blur or a drop shadow: drawn sharp, without
                    }
                }
            }
            "mix-blend-mode" => self.blend = match v { "multiply" => 1, "screen" | "lighten" | "color-dodge" | "plus-lighter" => 2, _ => 0 },
            "animation" => {
                let mut a = Anim::default();
                let mut times = 0;
                for w in words(commas(v)[0]) {
                    if let Some(t) = secs(w) { if times == 0 { a.dur = t } else { a.delay = t } times += 1; }
                    else if let Ok(n) = w.parse::<f32>() { a.count = n; }
                    else if !anim_word(&mut a, w) { a.name = w.to_string(); }
                }
                self.anim = if a.name.is_empty() || a.name == "none" { None } else { Some(Rc::new(a)) };
            }
            "animation-name" => self.anim_mut().name = if v == "none" { String::new() } else { v.to_string() },
            "animation-duration" => if let Some(t) = secs(v) { self.anim_mut().dur = t },
            "animation-delay" => if let Some(t) = secs(v) { self.anim_mut().delay = t },
            "animation-iteration-count" => self.anim_mut().count = v.parse().unwrap_or(f32::INFINITY),
            "animation-direction" => { let a = self.anim_mut(); a.reverse = false; a.alternate = false; anim_word(a, v); }
            "animation-fill-mode" => { anim_word(self.anim_mut(), v); }
            "animation-play-state" => self.anim_mut().paused = v == "paused",
            "animation-timing-function" => { anim_word(self.anim_mut(), v); }
            "coh-custom-effect-name" => self.wipe = if v == "radial-wipe" { Some(self.wipe.unwrap_or([0.0; 6])) } else { None },
            "fill" => self.fill = parse_color(v),
            "stroke" => { let w = self.stroke.map_or(1.0, |s| s.1); self.stroke = parse_color(v).map(|c| (c, w)); }
            "stroke-width" => if let (Some(s), Some(x)) = (self.stroke.as_mut(), l(v)) { s.1 = x.px },
            "content" => self.content = Some(v.trim_matches(['"', '\'']).to_string()),
            _ => if let Some(i) = k.strip_prefix("coh-custom-effect-float-param").and_then(|i| i.parse::<usize>().ok()) {
                if let (Some(w), Ok(x), 1..=6) = (self.wipe.as_mut(), v.parse(), i) { w[i - 1] = x; }
            },
        }
    }
}

fn anim_word(a: &mut Anim, w: &str) -> bool {
    match w {
        "infinite" => a.count = f32::INFINITY,
        "alternate" => a.alternate = true,
        "reverse" => a.reverse = true,
        "alternate-reverse" => { a.alternate = true; a.reverse = true }
        "normal" => {}
        "forwards" => a.forwards = true,
        "backwards" => a.backwards = true,
        "both" => { a.forwards = true; a.backwards = true }
        "paused" => a.paused = true,
        "running" => a.paused = false,
        "linear" => a.linear = true,
        "ease" | "ease-in" | "ease-out" | "ease-in-out" => a.linear = false,
        w if w.starts_with("steps(") => a.steps = w[6..].split([',', ')']).next().and_then(|n| n.trim().parse().ok()).unwrap_or(1),
        w if w.starts_with("cubic-bezier(") => {}
        _ => return false,
    }
    true
}

fn size(first: &str, v: &str, e: &Env) -> Option<Size> {
    Some(match first {
        "contain" => Size::Contain,
        "cover" => Size::Cover,
        "auto" if !v.trim().contains(' ') => Size::Auto,
        _ => {
            let w = words(commas(v)[0]);
            let g = |x: &str| if x == "auto" { Some(None) } else { len(x, e).map(Some) };
            Size::Own(g(w.first()?)?, match w.get(1) { Some(x) => g(x)?, None => None })
        }
    })
}

/// Between two values written alike, number by number; else the nearer one.
pub fn between(a: &str, b: &str, t: f32) -> String {
    if let (Some(x), Some(y)) = (parse_color(a), parse_color(b)) {
        let c: Vec<f32> = (0..4).map(|i| x[i] + (y[i] - x[i]) * t).collect();
        return format!("rgba({}, {}, {}, {})", c[0] * 255.0, c[1] * 255.0, c[2] * 255.0, c[3]);
    }
    let split = |s: &str| {
        let (mut text, mut nums, mut cur) = (vec![String::new()], Vec::new(), String::new());
        for c in s.chars().chain(['\0']) {
            if c.is_ascii_digit() || c == '.' || c == '-' && cur.is_empty() {
                cur.push(c);
                continue;
            }
            if !cur.is_empty() {
                match cur.parse::<f32>() {
                    Ok(n) => { nums.push(n); text.push(String::new()); }
                    Err(_) => text.last_mut().unwrap().push_str(&cur),
                }
                cur.clear();
            }
            if c != '\0' { text.last_mut().unwrap().push(c); }
        }
        (text, nums)
    };
    let ((ta, na), (tb, nb)) = (split(a), split(b));
    if ta != tb || na.len() != nb.len() {
        return if t < 0.5 { a } else { b }.to_string();
    }
    let mut o = ta[0].clone();
    for i in 0..na.len() {
        o.push_str(&format!("{}{}", na[i] + (nb[i] - na[i]) * t, ta[i + 1]));
    }
    o
}

/// Where in its frames an animation stands `t` seconds after it began;
/// None: it shows nothing (over, or still waiting).
pub fn progress(a: &Anim, t: f32) -> Option<f32> {
    let t = if a.paused { 0.0 } else { t };
    let t = t - a.delay;
    if t < 0.0 {
        return if a.backwards { Some(a.reverse as u8 as f32) } else { None };
    }
    if a.dur <= 0.0 {
        return if a.forwards { Some(1.0) } else { None };
    }
    let mut turn = t / a.dur;
    if turn >= a.count {
        if !a.forwards {
            return None;
        }
        turn = a.count - 1e-5;
    }
    let (n, f) = (turn.floor(), turn.fract());
    let back = a.reverse != (a.alternate && n % 2.0 == 1.0);
    let f = if turn >= a.count - 2e-5 { 1.0 } else { f };
    Some(if back { 1.0 - f } else { f })
}

/// The values of the frames at `x`.
pub fn frame_values(f: &Frames, x: f32, a: &Anim) -> Vec<(String, String)> {
    let mut o: Vec<(String, String)> = Vec::new();
    let mut names: Vec<&str> = f.iter().flat_map(|k| k.1.iter().map(|d| d.0.as_str())).collect();
    names.sort_unstable();
    names.dedup();
    for n in names {
        let at = |k: &(f32, Vec<(String, String)>)| k.1.iter().find(|d| d.0 == n).map(|d| d.1.clone());
        let lo = f.iter().rev().find_map(|k| if k.0 <= x { at(k).map(|v| (k.0, v)) } else { None });
        let hi = f.iter().find_map(|k| if k.0 > x { at(k).map(|v| (k.0, v)) } else { None });
        let v = match (lo, hi) {
            (Some(l), Some(h)) => {
                let mut t = (x - l.0) / (h.0 - l.0).max(1e-6);
                if a.steps > 0 { t = (t * a.steps as f32).floor() / a.steps as f32 } else if !a.linear { t = t * t * (3.0 - 2.0 * t) }
                between(&l.1, &h.1, t)
            }
            (Some(l), None) => l.1,
            (None, Some(h)) => h.1,
            _ => continue,
        };
        o.push((n.to_string(), v));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_the_pages_use() {
        let (vars, images) = (HashMap::from([("--m".to_string(), "2".to_string())]), HashMap::new());
        let e = Env { vars: &vars, images: &images, rem: 14.0, page: (800.0, 480.0) };
        let mut c = Css::new("div");
        for (k, v) in [("width", "calc(100% - 20px)"), ("font-size", "calc(var(--m) * 1rem)"), ("background-position", "-10px -674px"),
                       ("transform", "scale(1.2) translateX(-3px) rotateZ(-90deg)"), ("transform-origin", "250px 50% 0px"),
                       ("clip-path", "path('M 10 0 L 20 0 L 20 10 Z')"), ("background-size", "contain"), ("filter", "brightness(0.5) saturate(0)")] {
            c.apply(k, v, &e);
        }
        assert_eq!(c.w, Some(Len { px: -20.0, pct: 1.0, em: 0.0 }));
        assert_eq!(c.font_size, Some(Len::px(28.0)));
        assert_eq!((c.back.x, c.back.y), (Len::px(-10.0), Len::px(-674.0)));
        assert_eq!(c.tf.as_deref().unwrap()[2], Tf::Turn(-90.0));
        assert_eq!(c.origin, (Len::px(250.0), Len::pct(0.5)));
        assert_eq!(c.clip.as_deref(), Some(&Clip::Path(vec![vec![(10.0, 0.0), (20.0, 0.0), (20.0, 10.0)]])));
        assert_eq!(c.filter, (0.5, 0.0, 0.0));
        // a gradient whose second stop stands before the first: a hard edge
        c.apply("mask-image", "conic-gradient(from -41deg at 50% 125px, #ffff 90deg, #0000 0deg)", &e);
        let Some(Paint::Grad(g)) = &c.mask.paint else { panic!() };
        assert_eq!(g.kind, GradKind::Conic(-41.0));
        assert_eq!(g.stops[0].1, Some(Len::pct(0.25)));
    }

    #[test]
    fn an_animation_between_its_frames() {
        assert_eq!(between("scale(1) translateX(10px)", "scale(2) translateX(-10px)", 0.5), "scale(1.5) translateX(0px)");
        let mut a = Anim { dur: 1.0, count: f32::INFINITY, ..Default::default() };
        assert_eq!(progress(&a, 2.25), Some(0.25));
        a.count = 1.0;
        assert_eq!(progress(&a, 2.0), None);
        a.forwards = true;
        assert_eq!(progress(&a, 2.0), Some(1.0));
        // the pages' skip-intro: reversed and paused = the last frame
        let p = Anim { dur: 1.5, reverse: true, paused: true, ..Default::default() };
        assert_eq!(progress(&p, 9.0), Some(1.0));
    }
}
