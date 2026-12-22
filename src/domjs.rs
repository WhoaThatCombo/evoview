//! The page tree of a dash screen as its script sees it: elements, their
//! classes, data attributes, inline style and text, and the selectors the
//! script and the stylesheet look them up with. dashcss.rs styles it,
//! dashlay.rs lays it out.

use crate::dashcss::{self, Selector};
use crate::js::{Host, Js, Kind, Obj, Val};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

pub type El = u32;

#[derive(Default)]
pub struct DNode {
    /// "#text" for a run of text
    pub tag: String,
    pub id: String,
    pub classes: Vec<String>,
    pub attrs: Vec<(String, String)>,
    pub text: String,
    /// the inline style, as written: css name, value
    pub style: Vec<(String, String)>,
    pub children: Vec<El>,
    pub parent: Option<El>,
    /// what the stylesheet gives it; None = work it out again
    pub css: Option<Rc<dashcss::Css>>,
    pub expando: Option<Rc<Obj>>,
}

pub struct Dom {
    pub nodes: Vec<DNode>,
    pub root: El,
    pub body: El,
    /// class and attribute names the stylesheet asks about: a change to any
    /// other one restyles nothing
    pub watched: HashSet<String>,
    /// something visible changed since the last layout
    pub dirty: bool,
    selectors: HashMap<String, Rc<Vec<Selector>>>,
}

fn kebab(n: &str) -> String {
    let mut o = String::with_capacity(n.len() + 4);
    for c in n.chars() {
        if c.is_ascii_uppercase() {
            o.push('-');
            o.push(c.to_ascii_lowercase());
        } else {
            o.push(c);
        }
    }
    o
}

/// `widthPX` -> ("width", "px"): the game's typed style properties
fn css_name(n: &str) -> (String, &'static str) {
    for (tail, unit) in [("PX", "px"), ("PERCENT", "%"), ("VH", "vh"), ("VW", "vw")] {
        if let Some(b) = n.strip_suffix(tail) {
            return (kebab(b), unit);
        }
    }
    (kebab(n), "")
}

impl Dom {
    pub fn new(root: &crate::dash::Node, watched: HashSet<String>) -> Dom {
        let mut d = Dom { nodes: Vec::new(), root: 0, body: 0, watched, dirty: true, selectors: HashMap::new() };
        d.root = d.graft(root, None);
        d.body = d.nodes.iter().position(|n| n.tag == "body").unwrap_or(0) as El;
        d
    }

    fn graft(&mut self, n: &crate::dash::Node, parent: Option<El>) -> El {
        let i = self.nodes.len() as El;
        let mut attrs = n.attrs.clone();
        attrs.retain(|(k, _)| k != "style" && k != "class" && k != "id");
        self.nodes.push(DNode {
            tag: n.tag.clone(), id: n.id.clone(), classes: n.classes.clone(), attrs, text: n.text.clone(),
            style: n.attrs.iter().find(|(k, _)| k == "style").map_or(Vec::new(), |(_, v)| dashcss::declarations(v)),
            parent, ..Default::default()
        });
        for c in &n.children {
            let c = self.graft(c, Some(i));
            self.nodes[i as usize].children.push(c);
        }
        i
    }

    pub fn n(&self, i: El) -> &DNode {
        &self.nodes[i as usize]
    }

    /// The rules may match `i` and what is below it differently now.
    fn restyle(&mut self, i: El) {
        self.dirty = true;
        let mut todo = vec![i];
        while let Some(i) = todo.pop() {
            let n = &mut self.nodes[i as usize];
            n.css = None;
            todo.extend(&n.children);
        }
    }

    // ---- selectors ----

    fn selector(&mut self, s: &str) -> Rc<Vec<Selector>> {
        self.selectors.entry(s.to_string())
            .or_insert_with(|| Rc::new(s.split(',').filter_map(|x| dashcss::parse_selector(x.trim())).collect())).clone()
    }

    fn under(&self, i: El, at: El) -> bool {
        let mut p = self.n(i).parent;
        while let Some(q) = p {
            if q == at {
                return true;
            }
            p = self.n(q).parent;
        }
        false
    }

    fn walk(&self, i: El, out: &mut Vec<El>) {
        out.push(i);
        for &c in &self.n(i).children {
            self.walk(c, out);
        }
    }

    pub fn query_all(&mut self, sel: &str, at: Option<El>) -> Vec<El> {
        let s = self.selector(sel);
        let mut all = Vec::new();
        self.walk(at.unwrap_or(self.root), &mut all);
        all.retain(|&i| Some(i) != at && s.iter().any(|s| dashcss::matches(s, self, i)));
        all
    }

    pub fn query(&mut self, sel: &str, at: Option<El>) -> Option<El> {
        self.query_all(sel, at).first().copied()
    }

    // ---- reading ----

    pub fn attr(&self, i: El, k: &str) -> Option<&str> {
        self.n(i).attrs.iter().find(|(a, _)| a == k).map(|(_, v)| v.as_str())
    }

    pub fn text_of(&self, i: El) -> String {
        let n = self.n(i);
        let mut t = n.text.clone();
        for &c in &n.children {
            t.push_str(&self.text_of(c));
        }
        t
    }

    pub fn body_data(&self, k: &str) -> Val {
        self.attr(self.body, k).map_or(Val::Undef, Val::str)
    }

    // ---- writing ----

    pub fn set_attr(&mut self, i: El, k: &str, v: &str) {
        match k {
            "style" => {
                let d = dashcss::declarations(v);
                let n = &mut self.nodes[i as usize];
                if n.style != d {
                    n.style = d;
                    n.css = None;
                    self.dirty = true;
                }
            }
            "class" => self.set_classes(i, v.split_whitespace().map(str::to_string).collect()),
            "id" => {
                self.nodes[i as usize].id = v.to_string();
                self.restyle(i);
            }
            _ => {
                let n = &mut self.nodes[i as usize];
                match n.attrs.iter_mut().find(|(a, _)| a == k) {
                    Some(a) if a.1 == v => return,
                    Some(a) => a.1 = v.to_string(),
                    None => n.attrs.push((k.to_string(), v.to_string())),
                }
                if self.watched.contains(k) {
                    self.restyle(i);
                }
            }
        }
    }

    pub fn del_attr(&mut self, i: El, k: &str) {
        let n = &mut self.nodes[i as usize];
        match k {
            "style" => {
                n.style.clear();
                n.css = None;
                self.dirty = true;
            }
            "class" => self.set_classes(i, Vec::new()),
            _ => {
                n.attrs.retain(|(a, _)| a != k);
                self.restyle(i);
            }
        }
    }

    pub fn del_data(&mut self, i: El, k: &str) {
        self.del_attr(i, &format!("data-{}", kebab(k)));
    }

    fn set_classes(&mut self, i: El, c: Vec<String>) {
        let n = &mut self.nodes[i as usize];
        if n.classes != c {
            n.classes = c;
            self.restyle(i);
        }
    }

    pub fn toggle(&mut self, i: El, c: &str, on: bool) {
        let n = &mut self.nodes[i as usize];
        match (n.classes.iter().position(|x| x == c), on) {
            (Some(k), false) => { n.classes.remove(k); }
            (None, true) => n.classes.push(c.to_string()),
            _ => return,
        }
        if self.watched.contains(c) {
            self.restyle(i);
        }
    }

    pub fn has_class(&self, i: El, c: &str) -> bool {
        self.n(i).classes.iter().any(|x| x == c)
    }

    pub fn set_style(&mut self, i: El, k: &str, v: &str) {
        let n = &mut self.nodes[i as usize];
        match n.style.iter().position(|(a, _)| a == k) {
            Some(p) if n.style[p].1 == v => return,
            Some(p) if v.is_empty() => { n.style.remove(p); }
            Some(p) => n.style[p].1 = v.to_string(),
            None if v.is_empty() => return,
            None => n.style.push((k.to_string(), v.to_string())),
        }
        n.css = None;
        self.dirty = true;
    }

    fn child(&mut self, i: El, n: DNode) -> El {
        let c = self.nodes.len() as El;
        self.nodes.push(DNode { parent: Some(i), ..n });
        self.nodes[i as usize].children.push(c);
        c
    }

    pub fn set_text(&mut self, i: El, t: &str) {
        // the usual case: one text child, rewritten in place
        if let [c] = self.n(i).children[..] {
            if self.n(c).tag == "#text" {
                if self.n(c).text != t {
                    self.nodes[c as usize].text = t.to_string();
                    self.dirty = true;
                }
                return;
            }
        }
        if t.is_empty() && self.n(i).children.is_empty() {
            return;
        }
        self.nodes[i as usize].children.clear();
        self.child(i, DNode { tag: "#text".into(), text: t.to_string(), ..Default::default() });
        self.dirty = true;
    }

    fn set_html(&mut self, i: El, h: &str) {
        if !h.contains(['<', '&']) {
            return self.set_text(i, h);
        }
        let t = crate::dash::parse_html(h);
        self.nodes[i as usize].children.clear();
        for c in &t.children {
            let c = self.graft(c, Some(i));
            self.nodes[i as usize].children.push(c);
        }
        self.dirty = true;
    }

    fn unhook(&mut self, i: El) {
        if let Some(p) = self.nodes[i as usize].parent.take() {
            self.nodes[p as usize].children.retain(|c| *c != i);
            self.dirty = true;
        }
    }

    // ---- what the script calls ----

    pub fn expando(&self, i: El) -> Option<Rc<Obj>> {
        self.n(i).expando.clone()
    }

    pub fn expando_mut(&mut self, i: El) -> Rc<Obj> {
        self.nodes[i as usize].expando.get_or_insert_with(|| Rc::new(Obj { props: Default::default(), kind: Kind::Plain })).clone()
    }

    pub fn get(&mut self, h: Host, k: &str) -> Option<Val> {
        let el = |i: Option<El>| i.map_or(Val::Null, |i| Val::Host(Host::El(i)));
        Some(match h {
            Host::Document => match k {
                "body" => Val::Host(Host::El(self.body)),
                "documentElement" => Val::Host(Host::El(self.root)),
                _ => return None,
            },
            Host::El(i) => match k {
                "style" => Val::Host(Host::Style(i)),
                "classList" => Val::Host(Host::ClassList(i)),
                "dataset" => Val::Host(Host::Dataset(i)),
                "textContent" | "innerText" | "innerHTML" => Val::str(&self.text_of(i)),
                "id" => Val::str(&self.n(i).id),
                "className" => Val::str(&self.n(i).classes.join(" ")),
                "tagName" => Val::str(&self.n(i).tag.to_uppercase()),
                "parentElement" | "parentNode" => el(self.n(i).parent),
                "children" | "childNodes" => {
                    let n = self.n(i);
                    Val::arr(n.children.iter().filter(|c| k == "childNodes" || self.n(**c).tag != "#text").map(|c| Val::Host(Host::El(*c))).collect())
                }
                "firstChild" => el(self.n(i).children.first().copied()),
                "lastChild" => el(self.n(i).children.last().copied()),
                "firstElementChild" => el(self.n(i).children.iter().copied().find(|c| self.n(*c).tag != "#text")),
                _ => return None,
            },
            Host::Style(i) => {
                let (k, _) = css_name(k);
                let n = self.n(i);
                let v = n.style.iter().find(|(a, _)| *a == k).map(|(_, v)| v.as_str());
                Val::str(v.unwrap_or(""))
            }
            Host::Dataset(i) => self.attr(i, &format!("data-{}", kebab(k))).map_or(Val::Undef, Val::str),
            Host::ClassList(i) if k == "length" => Val::Num(self.n(i).classes.len() as f64),
            _ => return None,
        })
    }

    /// false: not one of the DOM's own properties
    pub fn set(&mut self, h: Host, k: &str, v: &Val) -> bool {
        match h {
            Host::El(i) => match k {
                "textContent" | "innerText" => self.set_text(i, &if v.nullish() { String::new() } else { v.text() }),
                "innerHTML" => self.set_html(i, &v.text()),
                "id" => self.set_attr(i, "id", &v.text()),
                "className" => self.set_attr(i, "class", &v.text()),
                _ => return false,
            },
            Host::Style(i) => {
                let (k, unit) = css_name(k);
                let t = match v {
                    v if v.nullish() => String::new(),
                    Val::Num(x) if !unit.is_empty() => if x.is_nan() { return true } else { format!("{}{unit}", crate::js::num_text(*x)) },
                    v => v.text(),
                };
                self.set_style(i, &k, &t);
            }
            Host::Dataset(i) => self.set_attr(i, &format!("data-{}", kebab(k)), &v.text()),
            _ => {}
        }
        true
    }

    pub fn call(&mut self, h: Host, k: &str, a: &[Val]) -> Option<Val> {
        let t = |i: usize| a.get(i).map_or(String::new(), Val::text);
        let el = |i: Option<El>| i.map_or(Val::Null, |i| Val::Host(Host::El(i)));
        let of = |i: usize| match a.get(i) { Some(Val::Host(Host::El(i))) => Some(*i), _ => None };
        let list = |v: Vec<El>| Val::arr(v.into_iter().map(|i| Val::Host(Host::El(i))).collect());
        Some(match h {
            Host::Document | Host::El(_) => {
                let at = if let Host::El(i) = h { Some(i) } else { None };
                match (k, at) {
                    ("querySelector", _) => el(self.query(&t(0), at)),
                    ("querySelectorAll", _) => list(self.query_all(&t(0), at)),
                    ("getElementById", _) => el(self.query(&format!("#{}", t(0)), None)),
                    ("getElementsByClassName", _) => list(self.query_all(&format!(".{}", t(0)), at)),
                    ("getElementsByTagName", _) => list(self.query_all(&t(0), at)),
                    ("addEventListener" | "removeEventListener", _) => Val::Undef,
                    ("createElement", _) => {
                        self.nodes.push(DNode { tag: t(0).to_lowercase(), ..Default::default() });
                        el(Some(self.nodes.len() as El - 1))
                    }
                    ("createTextNode", _) => {
                        self.nodes.push(DNode { tag: "#text".into(), text: t(0), ..Default::default() });
                        el(Some(self.nodes.len() as El - 1))
                    }
                    ("setAttribute", Some(i)) => { self.set_attr(i, &t(0), &t(1)); Val::Undef }
                    ("getAttribute", Some(i)) => match &*t(0) {
                        "id" => Val::str(&self.n(i).id),
                        "class" => Val::str(&self.n(i).classes.join(" ")),
                        k => self.attr(i, k).map_or(Val::Null, Val::str),
                    },
                    ("hasAttribute", Some(i)) => Val::Bool(self.attr(i, &t(0)).is_some()),
                    ("removeAttribute", Some(i)) => { self.del_attr(i, &t(0)); Val::Undef }
                    ("appendChild" | "append" | "prepend", Some(i)) => {
                        let c = match (of(0), a.first()) {
                            (Some(c), _) => { self.unhook(c); c }
                            (None, v) => {
                                self.nodes.push(DNode { tag: "#text".into(), text: v.map_or(String::new(), Val::text), ..Default::default() });
                                self.nodes.len() as El - 1
                            }
                        };
                        if c == i || self.under(i, c) {
                            return None;
                        }
                        self.nodes[c as usize].parent = Some(i);
                        let ch = &mut self.nodes[i as usize].children;
                        if k == "prepend" { ch.insert(0, c) } else { ch.push(c) }
                        self.restyle(c);
                        el(Some(c))
                    }
                    ("removeChild", Some(_)) => { if let Some(c) = of(0) { self.unhook(c); } el(of(0)) }
                    ("remove", Some(i)) => { self.unhook(i); Val::Undef }
                    ("contains", Some(i)) => Val::Bool(of(0).map_or(false, |c| c == i || self.under(c, i))),
                    ("closest", Some(i)) => {
                        let s = self.selector(&t(0));
                        let mut p = Some(i);
                        while let Some(q) = p {
                            if s.iter().any(|s| dashcss::matches(s, self, q)) {
                                break;
                            }
                            p = self.n(q).parent;
                        }
                        el(p)
                    }
                    _ => return None,
                }
            }
            Host::ClassList(i) => match k {
                "add" => { a.iter().for_each(|c| self.toggle(i, &c.text(), true)); Val::Undef }
                "remove" => { a.iter().for_each(|c| self.toggle(i, &c.text(), false)); Val::Undef }
                "toggle" => {
                    let c = t(0);
                    let on = match a.get(1) { None | Some(Val::Undef) => !self.has_class(i, &c), Some(v) => v.truthy() };
                    self.toggle(i, &c, on);
                    Val::Bool(on)
                }
                "contains" => Val::Bool(self.has_class(i, &t(0))),
                "replace" => { self.toggle(i, &t(0), false); self.toggle(i, &t(1), true); Val::Undef }
                _ => return None,
            },
            Host::Style(i) => match k {
                "setProperty" => { self.set_style(i, &t(0), &t(1)); Val::Undef }
                "removeProperty" => { self.set_style(i, &t(0), ""); Val::Undef }
                "getPropertyValue" => {
                    let k = t(0);
                    Val::str(self.n(i).style.iter().find(|(a, _)| *a == k).map_or("", |(_, v)| v))
                }
                _ => return None,
            },
            _ => return None,
        })
    }
}

/// A date in the day-name month-name style of toDateString.
pub struct Date {
    pub year: i64,
    pub month: u32,
    pub day: u32,
    pub weekday: u32,
    pub h: u32,
    pub m: u32,
    pub s: u32,
}

impl Date {
    pub fn text(&self) -> String {
        const D: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
        const M: [&str; 12] = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"];
        format!("{} {} {:02} {}", D[self.weekday as usize], M[self.month as usize - 1], self.day, self.year)
    }
}

/// ms since 1970 as a calendar date (UTC).
pub fn date(ms: f64) -> Date {
    let secs = (ms / 1000.0).floor() as i64;
    let (days, sod) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    // civil from days, counted from 1 March of year 0
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z.rem_euclid(146097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let month = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    Date {
        year: yoe + era * 400 + (month <= 2) as i64, month, day: (doy - (153 * mp + 2) / 5 + 1) as u32,
        weekday: (days + 4).rem_euclid(7) as u32,
        h: (sod / 3600) as u32, m: (sod / 60 % 60) as u32, s: (sod % 60) as u32,
    }
}

/// The page's script engine over `root`, with nothing loaded yet.
pub fn engine(root: &crate::dash::Node, watched: HashSet<String>) -> Js {
    Js::new(Dom::new(root, watched))
}
