//! The car's digital dash screens, run from the game's own pages.
//!
//! In the game a display is an HTML page (`<car>/displays/display*.html` +
//! its CSS, fonts and images) rendered by Coherent GameFace into a texture
//! that the display material (`CarActorData.displays[i].material`) shows. Its
//! values come from `data-bind-*="...{{ModelCurrentCar}}..."` expressions,
//! and its script turns the needles, cuts the bars and picks the page and
//! mode, on top of a class every car shares (basecardisplay.js).
//!
//! Here the page is parsed (this file), its scripts run in a small
//! interpreter (js.rs) over the page's tree (domjs.rs) against a
//! ModelCurrentCar filled from the viewer's car state (`model`), the result
//! is styled (dashcss.rs), laid out (dashlay.rs) and drawn (dashgpu.rs).
//! Converted AC1 pages (acecm-convert) draw text as sprites from a bitmap
//! font strip (`data-ac1-font`, AC1_FONTS metrics in the page); those keep
//! a path of their own and their script does not run.

use crate::asset::TextureEntry;
use crate::dashcss::{Css, Env, Sheet};
use crate::domjs::{Dom, El};
use crate::fxstate::FxState;
use crate::js::{Ex, Js, Val};
use crate::load::Vfs;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

// ---------------------------------------------------------------- HTML tree --

#[derive(Clone, Debug, Default)]
pub struct Node {
    pub tag: String,
    pub id: String,
    pub classes: Vec<String>,
    pub attrs: Vec<(String, String)>,
    /// of a "#text" node, a script or a style
    pub text: String,
    pub children: Vec<Node>,
}

impl Node {
    fn attr(&self, k: &str) -> Option<&str> {
        self.attrs.iter().find(|(a, _)| a == k).map(|(_, v)| v.as_str())
    }
}

const VOID: &[&str] = &["meta", "link", "br", "img", "input", "hr", "source", "base"];

fn parse_attrs(s: &str) -> Vec<(String, String)> {
    let b = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        while i < b.len() && (b[i].is_ascii_whitespace() || b[i] == b'/') {
            i += 1;
        }
        let ks = i;
        while i < b.len() && !b[i].is_ascii_whitespace() && b[i] != b'=' && b[i] != b'/' {
            i += 1;
        }
        let k = s[ks..i].to_lowercase();
        if k.is_empty() {
            i += 1;
            continue;
        }
        while i < b.len() && b[i].is_ascii_whitespace() {
            i += 1;
        }
        let mut v = String::new();
        if i < b.len() && b[i] == b'=' {
            i += 1;
            while i < b.len() && b[i].is_ascii_whitespace() {
                i += 1;
            }
            if i < b.len() && (b[i] == b'"' || b[i] == b'\'') {
                let q = b[i];
                i += 1;
                let vs = i;
                while i < b.len() && b[i] != q {
                    i += 1;
                }
                v = s[vs..i.min(b.len())].to_string();
                i += 1;
            } else {
                let vs = i;
                while i < b.len() && !b[i].is_ascii_whitespace() {
                    i += 1;
                }
                v = s[vs..i].to_string();
            }
        }
        out.push((k, v));
    }
    out
}

/// `&deg;`, `&#176;` and the few others the pages write.
fn entities(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(p) = rest.find('&') {
        o.push_str(&rest[..p]);
        rest = &rest[p..];
        let e = rest.find(';').filter(|e| *e < 9);
        let c = e.and_then(|e| match &rest[1..e] {
            "nbsp" => Some('\u{a0}'),
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "deg" => Some('°'),
            "bull" => Some('•'),
            "middot" => Some('·'),
            n => match n.strip_prefix("#x") {
                Some(h) => u32::from_str_radix(h, 16).ok(),
                None => n.strip_prefix('#').and_then(|d| d.parse().ok()),
            }.and_then(char::from_u32),
        });
        match (c, e) {
            (Some(c), Some(e)) => { o.push(c); rest = &rest[e + 1..]; }
            _ => { o.push('&'); rest = &rest[1..]; }
        }
    }
    o + rest
}

/// A tolerant parser: enough for the display pages (no implied end tags
/// beyond void elements).
pub fn parse_html(src: &str) -> Node {
    let mut stack: Vec<Node> = vec![Node { tag: "#root".into(), ..Default::default() }];
    let mut i = 0;
    let s = src;
    while i < s.len() {
        let rest = &s[i..];
        if rest.starts_with("<!--") {
            i += rest.find("-->").map_or(rest.len(), |e| e + 3);
            continue;
        }
        if rest.starts_with('<') {
            // (a `>` inside an attribute's quotes is a comparison)
            let mut quote = None;
            let Some(end) = rest.bytes().position(|b| {
                match quote {
                    Some(q) if q == b => quote = None,
                    Some(_) => {}
                    None if matches!(b, b'"' | b'\'') && !rest.starts_with("<!") => quote = Some(b),
                    None => return b == b'>',
                }
                false
            }) else { break };
            let inner = &rest[1..end];
            i += end + 1;
            if inner.starts_with('!') || inner.starts_with('?') {
                continue;
            }
            if let Some(name) = inner.strip_prefix('/') {
                let name = name.trim().to_lowercase();
                // pop to the matching open tag
                if let Some(pos) = stack.iter().rposition(|n| n.tag == name) {
                    while stack.len() > pos.max(1) {
                        let n = stack.pop().unwrap();
                        stack.last_mut().unwrap().children.push(n);
                    }
                }
                continue;
            }
            let self_close = inner.ends_with('/');
            let inner = inner.trim_end_matches('/');
            let (name, attrs) = match inner.find(|c: char| c.is_whitespace()) {
                Some(p) => (&inner[..p], &inner[p..]),
                None => (inner, ""),
            };
            let tag = name.to_lowercase();
            let attrs = parse_attrs(attrs);
            let mut n = Node { tag: tag.clone(), ..Default::default() };
            for (k, v) in &attrs {
                match k.as_str() {
                    "id" => n.id = v.clone(),
                    "class" => n.classes = v.split_whitespace().map(str::to_string).collect(),
                    _ => {}
                }
            }
            n.attrs = attrs;
            if tag == "script" || tag == "style" {
                // keep the raw content (AC1_FONTS lives in a script)
                let close = format!("</{tag}");
                // ASCII lowercase: byte lengths unchanged, so the offset is
                // valid in `s` (to_lowercase shifted it off a char boundary
                // past U+0130 / U+212A / U+1E9E and the slice panicked)
                let e = s[i..].to_ascii_lowercase().find(&close).map_or(s.len() - i, |e| e);
                n.text = s[i..i + e].to_string();
                i += e;
                if let Some(g) = s[i..].find('>') {
                    i += g + 1;
                }
                stack.last_mut().unwrap().children.push(n);
                continue;
            }
            if self_close || VOID.contains(&tag.as_str()) {
                stack.last_mut().unwrap().children.push(n);
            } else {
                stack.push(n);
            }
            continue;
        }
        let e = rest.find('<').unwrap_or(rest.len());
        let t = entities(&rest[..e]);
        if !t.trim().is_empty() {
            stack.last_mut().unwrap().children.push(Node { tag: "#text".into(), text: t, ..Default::default() });
        }
        i += e;
    }
    while stack.len() > 1 {
        let n = stack.pop().unwrap();
        stack.last_mut().unwrap().children.push(n);
    }
    stack.pop().unwrap()
}

// ---------------------------------------------------------------- the page --

#[derive(Clone, Debug)]
pub enum Draw {
    Rect { x: f32, y: f32, w: f32, h: f32, color: [f32; 4] },
    /// an image times a colour (an AC1 bitmap-font glyph, ac1/instruments.rs)
    Tinted { x: f32, y: f32, w: f32, h: f32, img: usize, uv: [f32; 4], color: [f32; 4] },
    /// a page's box, picture or gradient (dashlay.rs)
    Shape(Box<crate::dashlay::Shape>),
    Run(Box<crate::dashlay::TextRun>),
}

impl PartialEq for Draw {
    fn eq(&self, o: &Draw) -> bool {
        match (self, o) {
            (Draw::Rect { x, y, w, h, color }, Draw::Rect { x: a, y: b, w: c, h: d, color: e }) => (x, y, w, h, color) == (a, b, c, d, e),
            (Draw::Tinted { x, y, w, h, img, uv, color }, Draw::Tinted { x: a, y: b, w: c, h: d, img: i, uv: u, color: e }) =>
                (x, y, w, h, img, uv, color) == (a, b, c, d, i, u, e),
            (Draw::Shape(a), Draw::Shape(b)) => a == b,
            (Draw::Run(a), Draw::Run(b)) => a == b,
            _ => false,
        }
    }
}

/// A page image: a car texture index (BC, uploaded through TexCache) or
/// decoded RGBA8 pixels from a PNG.
#[derive(Clone, Debug)]
pub enum Image {
    Tex(usize, u32, u32),
    Rgba(u32, u32, Arc<Vec<u8>>),
}

impl Image {
    pub fn size(&self) -> (f32, f32) {
        match self {
            Image::Tex(_, w, h) | Image::Rgba(w, h, _) => (*w as f32, *h as f32),
        }
    }
}

/// An AC1 sprite font: a 4096x64 strip, u ranges per ASCII 32..126.
#[derive(Clone, Debug)]
pub struct SpriteFont {
    pub img: usize,
    pub u: Vec<Option<(f32, f32)>>,
    pub w: f32,
    pub h: f32,
}

impl SpriteFont {
    /// (u from, u to, width) of each glyph `hh` high, and the whole width.
    pub fn glyphs(&self, t: &str, hh: f32) -> (Vec<(f32, f32, f32)>, f32) {
        let k = hh / self.h * self.w;
        let g: Vec<_> = t.chars().filter_map(|c| {
            let (a, b) = self.u.get((c as u32).checked_sub(32)? as usize).copied().flatten()?;
            Some((a, b, (b - a) * k))
        }).collect();
        let w = g.iter().map(|g| g.2).sum();
        (g, w)
    }
}

/// One @font-face the page uses.
#[derive(Clone, Debug)]
pub struct Face {
    pub family: String,
    pub weight: u32,
    pub italic: bool,
    pub font: Arc<ab_glyph::FontVec>,
    /// ascent, descent, line gap and ASCII advances, per font size
    metrics: (f32, f32, f32),
    adv: Arc<Vec<f32>>,
}

#[derive(Clone, Debug)]
pub struct Page {
    pub html_path: String,
    pub material: String,
    pub width: u32,
    pub height: u32,
    pub root: Node,
    pub sheet: Arc<Sheet>,
    pub faces: Vec<Face>,
    /// url (lowercase, from the package root) -> index into `images`
    image_ix: Arc<HashMap<String, usize>>,
    pub images: Vec<Image>,
    sprite_fonts: Arc<HashMap<String, SpriteFont>>,
    /// the shared class, then the page's scripts, in order
    scripts: Vec<Arc<str>>,
    /// the page's directory: what its `<img src>` is relative to
    dir: String,
    /// bound expressions, for --check
    pub bindings: Vec<String>,
    pub missing: Vec<String>,
    /// images that are there but not drawn (SVG)
    pub undrawn: Vec<String>,
    /// an AC1 car's digital instruments (ac1/instruments.rs): drawn from
    /// these instead of an HTML tree, over a transparent page
    pub ac1: Option<Arc<crate::ac1::instruments::Ac1Page>>,
}

impl Page {
    /// A page of an AC1 car's digital instruments on `material`.
    pub fn ac1(material: String, width: u32, height: u32, images: Vec<Image>, page: crate::ac1::instruments::Ac1Page) -> Page {
        Page {
            html_path: String::new(), material, width, height, root: Node::default(), sheet: Default::default(), faces: Vec::new(),
            image_ix: Default::default(), images, sprite_fonts: Default::default(), scripts: Vec::new(), dir: String::new(),
            bindings: Vec::new(), missing: Vec::new(), undrawn: Vec::new(), ac1: Some(Arc::new(page)),
        }
    }

    pub fn image(&self, url: &str) -> Option<usize> {
        self.image_ix.get(&join(&self.dir, url).to_lowercase()).copied()
    }

    /// The face for a style, and whether to lean it over (no italic of its own).
    pub fn face(&self, family: &str, weight: u32, italic: bool) -> (usize, bool) {
        // CSS's order: the asked weight, then outwards, heavier first from 500 up
        let rank = |w: u32| match (weight, w) {
            (a, b) if a == b => 0,
            (400, 500) | (500, 400) => 1,
            (a, b) if a > 500 && b > a => b - a,
            (a, b) if a > 500 => 2000 + a - b,
            (a, b) if b < a => 2 + a - b,
            (a, b) => 2000 + b - a,
        };
        let best = |fam: &dyn Fn(&Face) -> bool| (0..self.faces.len()).filter(|&i| fam(&self.faces[i]))
            .min_by_key(|&i| ((self.faces[i].italic != italic) as u32, rank(self.faces[i].weight)));
        let k = best(&|f| f.family == family).or_else(|| best(&|f| f.family == FALLBACK)).unwrap_or(0);
        (k, italic && self.faces.get(k).map_or(false, |f| !f.italic))
    }

    pub fn metrics(&self, face: usize) -> (f32, f32, f32) {
        self.faces.get(face).map_or((0.9, 0.2, 0.0), |f| f.metrics)
    }

    /// The face that has `c`: this one, else the fallback (a font of
    /// numerals has no point or per cent sign).
    pub fn face_for(&self, face: usize, c: char) -> usize {
        use ab_glyph::Font;
        let has = |f: &Face| f.font.glyph_id(c).0 != 0;
        if c == '\u{a0}' || c == ' ' || self.faces.get(face).map_or(true, has) {
            return face;
        }
        let want = self.faces[face].weight;
        let k = self.face(FALLBACK, want, false).0;
        if has(&self.faces[k]) { k } else { face }
    }

    /// a character's advance at font size 1
    pub fn advance(&self, face: usize, c: char) -> f32 {
        let c = if c == '\u{a0}' { ' ' } else { c };
        let Some(f) = self.faces.get(self.face_for(face, c)) else { return 0.5 };
        f.adv.get(c as usize).copied().unwrap_or_else(|| crate::dashlay::face_advance(&f.font, c))
    }

    fn converted(&self) -> bool {
        !self.sprite_fonts.is_empty()
    }
}

const FALLBACK: &str = "rajdhani";

// ------------------------------------------------------------ a live screen --

/// What a `data-bind-*` attribute drives.
enum Bind {
    Value,
    /// (class, its condition)
    Toggle(String),
    /// a style property, in px
    Style(String),
    /// evaluated for what it does (data-bind-car)
    Run,
}

/// A page with its script running.
pub struct Live {
    js: Js,
    binds: Vec<(El, Bind, Rc<Ex>)>,
    /// animations running: element, name, when it began (ms)
    anims: HashMap<El, (String, f64)>,
    list: Vec<Draw>,
    /// 1970 to the state's time 0, ms
    epoch: f64,
    started: bool,
    /// the page's script (or a binding) threw this; each once
    pub errors: Vec<String>,
}

/// ⚠ Rcs inside (the script's objects, the styles): none of them leaves the
/// `Live`, so all of them move between threads together.
unsafe impl Send for Live {}

fn note(errors: &mut Vec<String>, e: String) {
    if errors.len() < 40 && !errors.contains(&e) {
        errors.push(e);
    }
}

/// `{{Model.field}}` is the expression `(Model.field)`.
fn plain(expr: &str) -> String {
    entities(&expr.replace("{{", "(").replace("}}", ")"))
}

/// What the game's display library sets up round the shared class.
const PRELUDE: &str = r#"
    const PITLIMITDELTALOW = -0.05, PITLIMITDELTAHIGH = 0.01, PITLIMITSPEEDKM = 60;
    window["getNewDisplay"] = (page, ms, reset = true) => new BaseCarDisplay(page, ms, reset);
    window.navigator = { userAgent: "" };
    window.location = { href: "", pathname: "" };
"#;

/// The helpers a converted AC1 page binds with (its script does not run).
const CONVERTED: &str = r#"
    const CarDisplay = {
        ...window.getNewDisplay("race", 0),
        process: (car) => {
            if (!COMMON.process(car)) return;
            document.body.dataset.page = document.body.dataset.mode = $.q(".page")?.id || "race";
        },
        ac1Time: (ms) => {
            if (!(ms > 0)) return "-:--.---";
            const t = Math.floor(ms);
            return `${Math.floor(t / 60000)}:${ksUI.pad(Math.floor(t / 1000) % 60, 2)}.${ksUI.pad(t % 1000, 3)}`;
        },
        ac1Signed: (v, digits = 0, plus = false) => (plus && v >= 0 ? "+" : "") + Number(v).toFixed(digits),
    };
"#;

impl Live {
    pub fn new(page: &Page) -> Live {
        let mut watched = page.sheet.watched();
        // these restyle the whole page whenever they change; the sheets of
        // most pages never ask
        watched.remove("style");
        let mut dom = Dom::new(&page.root, watched);
        page.sheet.pseudo(&mut dom, "#after");
        page.sheet.pseudo(&mut dom, "#before");
        let mut js = Js::new(dom);
        let mut errors = Vec::new();
        let epoch = if cfg!(test) || crate::envc::var_os("EVOVIEW_FIXED_DT").is_some() { 1_781_956_800_000.0 } else {
            std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| (d.as_secs_f64() * 1000.0).floor())
        };
        js.now = epoch;
        if page.ac1.is_none() {
            let none = Val::obj(Vec::new());
            let a = js.atom("ModelCurrentCar");
            js.globals.insert(a, none);
            for (k, s) in page.scripts.iter().enumerate() {
                if let Err(e) = js.run(s) {
                    note(&mut errors, format!("script {k}: {e}"));
                }
                if k == 0 {
                    let _ = js.run(PRELUDE);
                }
            }
            if page.converted() {
                if let Err(e) = js.run(CONVERTED) {
                    note(&mut errors, e);
                }
            }
        }
        let mut binds = Vec::new();
        for i in 0..js.dom.nodes.len() as El {
            for (k, v) in js.dom.n(i).attrs.clone() {
                let Some(what) = k.strip_prefix("data-bind-").filter(|_| !v.trim().is_empty()) else { continue };
                let mut add = |js: &mut Js, b: Bind, e: &str| match js.parse_expr(&plain(e)) {
                    Ok(x) => binds.push((i, b, Rc::new(x))),
                    Err(m) => note(&mut errors, format!("{e}: {m}")),
                };
                match what {
                    "value" => add(&mut js, Bind::Value, &v),
                    "class-toggle" => for p in v.split(';') {
                        if let Some((c, e)) = p.split_once(':') { add(&mut js, Bind::Toggle(c.trim().to_string()), e); }
                    },
                    w => match w.strip_prefix("style-") {
                        Some(p) => add(&mut js, Bind::Style(p.to_string()), &v),
                        None => add(&mut js, Bind::Run, &v),
                    },
                }
            }
        }
        Live { js, binds, anims: HashMap::new(), list: Vec::new(), epoch, started: false, errors }
    }

    /// One update of the page for this car state. The first one plays the
    /// frames a page needs to settle, so it does not open half faded in.
    pub fn step(&mut self, page: &Page, st: &FxState, shift_rpm: f32, limiter_rpm: f32) {
        if page.ac1.is_some() {
            return;
        }
        let now = self.epoch + (st.time as f64 * 1000.0).floor();
        if self.started {
            self.tick(st, now, shift_rpm, limiter_rpm);
            return;
        }
        self.started = true;
        self.epoch += 2000.0;
        let m = model(&mut self.js, st, shift_rpm, limiter_rpm);
        self.set_model(m);
        for f in std::mem::take(&mut self.js.on_load) {
            if let Err(e) = self.js.call_from_outside(&f, &[]) {
                note(&mut self.errors, format!("load: {}", e.text()));
            }
        }
        for k in 0..=60 {
            self.tick(st, now + 2000.0 * k as f64 / 60.0, shift_rpm, limiter_rpm);
        }
    }

    fn set_model(&mut self, m: Val) {
        let a = self.js.atom("ModelCurrentCar");
        self.js.globals.insert(a, m);
    }

    fn tick(&mut self, st: &FxState, now: f64, shift_rpm: f32, limiter_rpm: f32) {
        // a script that never ends would cost every frame its step limit
        if self.errors.iter().any(|e| e.contains(crate::js::TOO_LONG)) {
            return;
        }
        let m = model(&mut self.js, st, shift_rpm, limiter_rpm);
        self.set_model(m);
        if let Err(e) = self.js.frame(now) {
            note(&mut self.errors, e.text());
            return;
        }
        for (i, b, e) in &self.binds {
            let r = self.js.eval_top(e);
            let v = match r {
                Ok(v) => v,
                Err(m) => {
                    note(&mut self.errors, m.text());
                    continue;
                }
            };
            match b {
                Bind::Run => {}
                // (nothing to show: the page's own text stays)
                Bind::Value => if !v.nullish() { self.js.dom.set_text(*i, &v.text()) },
                Bind::Toggle(c) => self.js.dom.toggle(*i, c, v.truthy()),
                Bind::Style(p) => {
                    let t = if let Val::Num(n) = v { format!("{}px", crate::js::num_text(n)) } else { v.text() };
                    self.js.dom.set_style(*i, p, &t);
                }
            }
        }
    }

    /// Style, lay out and list the page as it stands; false: nothing changed.
    pub fn draw(&mut self, page: &Page, st: &FxState) -> bool {
        if let Some(a) = &page.ac1 {
            let on = st.rpm > 0.0;
            let r = crate::ac1::instruments::Readout {
                rpm: st.rpm, kmh: st.speed_mps.abs() * 3.6, gear: st.gear,
                boost: if on { (st.throttle * st.rpm / 7000.0 * 1.2 - 0.6).max(0.0) } else { 0.0 },
                fuel: 42.0, water: if on { 88.0 } else { 20.0 },
            };
            return self.take(a.draws(&r));
        }
        if !self.js.dom.dirty && self.anims.is_empty() && !self.list.is_empty() {
            return false;
        }
        self.js.dom.dirty = false;
        let rem = 14.0;
        let env = Env { vars: &page.sheet.vars, images: &page.image_ix, rem, page: (page.width as f32, page.height as f32) };
        let mut css: Vec<Option<Rc<Css>>> = vec![None; self.js.dom.nodes.len()];
        let mut running = HashMap::new();
        // down from the body; what is not shown needs no style
        let mut todo = vec![self.js.dom.body];
        while let Some(i) = todo.pop() {
            let c = match &self.js.dom.n(i).css {
                Some(c) => c.clone(),
                None => {
                    let c = Rc::new(if self.js.dom.n(i).tag == "#text" { Css::new("#text") } else { page.sheet.style(&self.js.dom, i, &env) });
                    self.js.dom.nodes[i as usize].css = Some(c.clone());
                    c
                }
            };
            let mut c = c;
            if let Some(a) = c.anim.clone().filter(|a| !a.name.is_empty()) {
                if let Some(f) = page.sheet.frames.get(&a.name) {
                    let from = match self.anims.get(&i) { Some((n, t)) if *n == a.name => *t, _ => self.js.now };
                    let t = ((self.js.now - from) / 1000.0) as f32;
                    if let Some(x) = crate::dashcss::progress(&a, t) {
                        let mut k = (*c).clone();
                        for (p, v) in crate::dashcss::frame_values(f, x, &a) {
                            k.apply(&p, &v, &env);
                        }
                        c = Rc::new(k);
                    }
                    running.insert(i, (a.name.clone(), from));
                }
            }
            if c.display != crate::dashcss::Display::None {
                todo.extend(&self.js.dom.n(i).children);
            }
            css[i as usize] = Some(c);
        }
        self.anims = running;
        let l = crate::dashlay::draw_list(page, &self.js.dom, &mut |i| css[i as usize].clone().unwrap());
        self.take(l)
    }

    fn take(&mut self, l: Vec<Draw>) -> bool {
        let new = l != self.list;
        self.list = l;
        new
    }

    pub fn list(&self) -> &[Draw] {
        &self.list
    }

    /// The page's own background, sRGB.
    pub fn background(&self, page: &Page) -> [f32; 4] {
        if page.ac1.is_some() {
            return [0.0; 4];
        }
        let d = &self.js.dom;
        match &d.n(d.body).css { Some(c) if c.bg[3] > 0.0 => c.bg, _ => [0.0, 0.0, 0.0, 1.0] }
    }

    /// What a bound expression shows now, for --check.
    pub fn bound(&mut self) -> Vec<Option<String>> {
        let b: Vec<Rc<Ex>> = self.binds.iter().filter(|b| matches!(b.1, Bind::Value)).map(|b| b.2.clone()).collect();
        b.iter().map(|e| self.js.eval_top(e).ok().filter(|v| !v.nullish()).map(|v| v.text())).collect()
    }

    /// (page, mode) the script has open.
    #[cfg(test)]
    pub fn open(&self) -> (String, String) {
        (self.js.dom.body_data("data-page").text(), self.js.dom.body_data("data-mode").text())
    }
}

// --------------------------------------------------------- the car's model --

/// ModelCurrentCar (the game's UICurrentCarState) for this car state: every
/// field a shipped page reads. Whole numbers where the game sends integers.
/// ⚠ What the viewer does not simulate (temperatures of a warm car, oil and
/// fuel pressure, battery) is a healthy running car's.
fn model(js: &mut Js, st: &FxState, shift_rpm: f32, limiter_rpm: f32) -> Val {
    let t = st.tell.unwrap_or_default();
    let driven = st.tell.is_some();
    let on = st.ignition();
    let live = if driven { t.engine_live } else { st.rpm > 0.0 };
    let kmh = (st.speed_mps.abs() * 3.6) as f64;
    let whole = |x: f64| Val::Num(x.round());
    let num = |x: f32| Val::Num(x as f64);
    // (whole numbers in the game's UICurrentCarState: pages print them as they come)
    let int = |x: f32| Val::Num(x.trunc() as f64);
    let yes = Val::Bool;
    let limit = if t.rpm_limit > 0.0 { t.rpm_limit } else if limiter_rpm > 0.0 { limiter_rpm } else if shift_rpm > 0.0 { shift_rpm } else { 8000.0 };
    let fuel = if driven { t.fuel_l } else { 42.0 };
    let tank = if t.fuel_max > 0.0 { t.fuel_max } else { 65.0f32.max(fuel) };
    let per_lap = 3.1f32;
    let (torque, bhp) = (t.torque, t.torque * st.rpm / 7127.0);
    let water = t.water_c.unwrap_or(if live { 88.0 } else { 20.0 });
    let oil = if live { 98.0 } else { 20.0 };
    let lap = st.lap.unwrap_or_default();
    let clock = crate::sky::clock();
    let mins = if crate::sky::active() { clock.minutes as i64 } else { 12 * 60 };
    let secs = (st.time.max(0.0) as f64) as i64;
    // the weather's own; the road as the physics starts it (rigcar: 30 C)
    let air = crate::weather::now().ambient_c;
    let gear = match st.gear { g if g < 0 => "R".to_string(), 0 => "N".to_string(), g => g.to_string() };
    let level = |v: Option<f32>| num(v.unwrap_or(3.0));
    let mut o = |f: Vec<(&str, Val)>| Val::obj(f.into_iter().map(|(k, v)| (js.atom(k), v)).collect());
    let mut tyre = |k: usize| {
        let bar = st.tyre_bar.map_or(1.85, |b| b[k]);
        let temp = t.tyre_c.map_or(if live { 78.0 } else { air }, |c| c[k]);
        let disc = t.disc_c.map_or(if live { 240.0 } else { air }, |c| c[k]);
        o(vec![
            ("slip", num(t.slip[k].abs())), ("lock", yes(t.slip[k] < -0.9)),
            // psi: the pages convert (psiToBar)
            ("tyre_pression", num(bar * 14.5038)), ("tyre_temperature_c", num(temp)),
            ("tyre_temperature_left", num(temp)), ("tyre_temperature_center", num(temp)), ("tyre_temperature_right", num(temp)),
            ("tyre_normalized_pressure", num(1.0)), ("tyre_normalized_temperature_core", num(1.0)),
            ("tyre_normalized_temperature_left", num(1.0)), ("tyre_normalized_temperature_center", num(1.0)), ("tyre_normalized_temperature_right", num(1.0)),
            ("brake_temperature_c", num(disc)), ("brake_normalized_temperature", num(if live { 1.0 } else { 0.0 })),
            ("brake_pressure", num(st.brake * if k < 2 { 90.0 } else { 55.0 })),
            ("tyre_compound_front", Val::str("")), ("tyre_compound_rear", Val::str("")),
        ])
    };
    let (lf, rf, lr, rr) = (tyre(0), tyre(1), tyre(2), tyre(3));
    let electronics = o(vec![
        ("tc_level", if driven && !t.has_tc { num(0.0) } else { level(st.tc_level) }), ("tc_cut_level", num(3.0)),
        ("abs_level", if driven && !t.has_abs { num(0.0) } else { level(st.abs_level) }), ("esc_level", num(3.0)),
        ("ebb_level", num(3.0)), ("brake_bias", num(st.brake_bias.unwrap_or(0.565))), ("engine_map_level", num(0.0)), ("turbo_level", num(0.0)),
        ("ers_deployment_map", num(1.0)), ("ers_recharge_map", num(1.0)), ("is_ers_heat_charging_on", yes(false)), ("is_ers_overtake_mode_on", yes(false)),
        ("is_drs_open", yes(t.drs_open)), ("diff_power_level", num(3.0)), ("diff_coast_level", num(3.0)),
        ("front_bump_damper_level", num(3.0)), ("front_rebound_damper_level", num(3.0)), ("rear_bump_damper_level", num(3.0)), ("rear_rebound_damper_level", num(3.0)),
        ("is_ignition_on", yes(on)), ("engine_on", yes(live)), ("is_pitlimiter_on", yes(st.pit_limiter)),
        // the mode's place in the car's list, which is also the page's
        ("active_performance_mode", num(t.perf_mode as f32)),
    ]);
    let aid = |on: bool| num(if on || !driven { 11.0 } else { 0.0 });
    let most = o(vec![("tc_level", aid(t.has_tc)), ("abs_level", aid(t.has_abs)), ("esc_level", num(1.0)), ("engine_map_level", num(10.0)), ("brake_bias", num(1.0))]);
    let least = o(vec![("tc_level", num(0.0)), ("abs_level", num(0.0)), ("esc_level", num(0.0)), ("engine_map_level", num(0.0)), ("brake_bias", num(0.0))]);
    use crate::fxstate::Indicator::*;
    // the lamp's own half of the blink; the pages' `blink` runs on top
    let lit = st.blink_phase.unwrap_or(st.time.rem_euclid(1.0) < 0.5);
    let first = o(vec![("current_page_index", num(0.0))]);
    let instrumentation = o(vec![
        ("main_light_stage", num(st.lights as f32)), ("special_light_stage", num(0.0)), ("cockpit_light_stage", num(0.0)),
        ("wiper_level", num(if st.rain > 0.5 { 2.0 } else if st.rain > 0.05 { 1.0 } else { 0.0 })), ("rain_lights", yes(st.fog)),
        ("direction_light_left", yes(st.indicator == Left && lit)), ("direction_light_right", yes(st.indicator == Right && lit)),
        ("flashing_lights", yes(false)), ("warning_lights", yes(st.indicator == Hazard && lit)), ("selected_display_index", num(0.0)),
        ("display_indexes", Val::arr(vec![first; 8])), ("are_headlights_visible", yes(st.lights > 1)),
    ]);
    let flags = o(vec![("flag", Val::str("none")), ("global_flag", Val::str("none"))]);
    let slow = o(vec![
        ("electronics", electronics), ("electronics_max_limit", most), ("electronics_min_limit", least), ("instrumentation", instrumentation),
        ("total_lap_count", num(lap.laps as f32)), ("pit_limiter_on", yes(st.pit_limiter)),
        ("last_laptime_ms", whole(lap.last_ms)), ("best_laptime_ms", whole(lap.best_ms)), ("is_last_lap", yes(false)),
        ("max_gears", num(if t.gears > 0 { t.gears as f32 } else { 6.0 })), ("flags", flags), ("display_htmls", Val::arr(Vec::new())),
        ("current_pos", num(1.0)), ("total_drivers", num(1.0)), ("performance_mode_name", Val::str("")),
    ]);
    let g = o(vec![("x", num(t.g[0])), ("y", num(t.g[1])), ("z", num(t.g[2]))]);
    // the shift light comes a little before the limiter
    let up = if shift_rpm > 0.0 { shift_rpm } else { limit * 0.95 };
    o(vec![
        ("id", num(0.0)), ("has_focused_car", yes(true)),
        ("rpm", whole(st.rpm as f64)), ("rpm_percent", num((st.rpm / limit).clamp(0.0, 1.0))),
        ("speed", Val::Num(kmh.floor())), ("display_speed_kmh", Val::Num(kmh.floor())), ("display_speed_mph", Val::Num((kmh / 1.609344).floor())),
        ("display_speed_ms", num(st.speed_mps.abs())),
        ("gear", Val::str(&gear)), ("gear_int", num((st.gear + 1).max(0) as f32)),
        ("tc_active", yes(t.tc_act)), ("abs_active", yes(t.abs_act)), ("launch_active", yes(t.launch)),
        ("is_change_up_rpm", yes(live && st.rpm >= up)), ("is_change_down_rpm", yes(false)), ("is_rpm_limiter_on", yes(live && st.rpm >= limit * 0.999)),
        ("is_engine_running", yes(live)), ("is_drs_available", yes(t.drs)),
        ("gas_percent", num(st.throttle)), ("brake_percent", num(st.brake)), ("handbrake_percent", num(t.handbrake as u8 as f32)),
        ("water_temperature_c", whole(water as f64)), ("water_temperature_percent", num(water / 130.0)), ("water_pressure_bar", num(1.4)),
        ("oil_temperature", num(oil)), ("oil_pressure", num(if live { 4.2 } else { 0.0 })), ("fuel_pressure_bar", num(if on { 4.0 } else { 0.0 })),
        ("air_temperature_c", int(air)), ("road_temperature_c", num(30.0)), ("exhaust_temperature_c", num(if live { 620.0 } else { air })),
        ("battery_temperature_c", num(32.0)), ("battery_voltage", num(if live { 13.8 } else { 12.4 })),
        ("g_forces", g), ("turbo_boost", num(t.boost)), ("turbo_boost_perc", num(if t.boost_max > 0.0 { (t.boost / t.boost_max).clamp(0.0, 1.0) } else { 0.0 })), ("turbo_boost_level", num(1.0)),
        ("current_torque", num(torque)), ("current_bhp", num(bhp)), ("maxtorque", num(t.torque_max)), ("maxbhp", num(t.bhp_max)),
        ("steer_degrees", int(t.steer_deg)), ("steering_percent", num(t.steer)), ("car_compass", num(t.compass)),
        ("current_km", num(t.km)), ("total_km", whole(t.km as f64)), ("total_driving_time_s", Val::Num(secs as f64)),
        ("time_of_day_hours", Val::Num((mins / 60 % 24) as f64)), ("time_of_day_minutes", Val::Num((mins % 60) as f64)), ("time_of_day_seconds", Val::Num((secs % 60) as f64)),
        ("delta_time_ms", whole(lap.delta_ms)), ("current_lap_time_ms", whole(lap.current_ms)), ("predicted_lap_time_ms", whole(lap.predicted_ms)),
        ("fuel_liter_current_quantity", num(fuel)), ("fuel_liter_current_quantity_percent", num((fuel / tank).clamp(0.0, 1.0))),
        ("fuel_liter_per_km", num(0.11)), ("km_per_fuel_liter", num(9.1)), ("instantaneous_fuel_liter_per_km", num(0.03 + 0.4 * st.throttle)), ("instantaneous_km_per_fuel_liter", num(1.0 / (0.03 + 0.4 * st.throttle))),
        ("fuel_liter_per_lap", num(per_lap)), ("fuel_liter_used", num((t.fuel_start - t.fuel_l).max(0.0))), ("laps_possible_with_fuel", num(fuel / per_lap)),
        ("kers_charge_perc", num(t.ers_charge)), ("kers_current_perc", num(t.ers_power.max(0.0))), ("kers_is_charging", yes(t.ers_power < 0.0)), ("kers_input_active", yes(t.ers_power > 0.0)),
        ("pitspeeding_delta", Val::Num(kmh / 60.0 - 1.0)), ("is_in_pit_box", yes(false)), ("is_in_pit_lane", yes(false)), ("is_valid_lap", yes(true)),
        ("tyre_lf", lf), ("tyre_rf", rf), ("tyre_lr", lr), ("tyre_rr", rr), ("low_frequency", slow),
    ])
}

/// The same as JSON: what a browser needs to show a page for comparison.
#[cfg(test)]
pub fn model_json(st: &FxState, shift_rpm: f32, limiter_rpm: f32) -> String {
    fn put(js: &Js, v: &Val, o: &mut String) {
        match v {
            Val::Str(s) => o.push_str(&format!("{s:?}")),
            Val::Obj(x) => match v.array() {
                Some(a) => {
                    o.push('[');
                    for (i, v) in a.borrow().iter().enumerate() { if i > 0 { o.push(','); } put(js, v, o); }
                    o.push(']');
                }
                None => {
                    o.push('{');
                    for (i, (k, v)) in x.props.borrow().iter().enumerate() { if i > 0 { o.push(','); } o.push_str(&format!("{:?}:", js.atoms.name(*k))); put(js, v, o); }
                    o.push('}');
                }
            },
            v => o.push_str(&v.text()),
        }
    }
    let mut js = Js::new(Dom::new(&Node::default(), Default::default()));
    let v = model(&mut js, st, shift_rpm, limiter_rpm);
    let mut o = String::new();
    put(&js, &v, &mut o);
    o
}

/// The numbers in `list` that say what a converted page's field shows.
pub fn sprite(page: &Page, d: &Dom, i: El) -> Option<(SpriteFont, String, f32)> {
    let f = page.sprite_fonts.get(d.attr(i, "data-ac1-font")?)?;
    let src = d.n(i).children.iter().copied().find(|c| d.has_class(*c, "ac1src"))?;
    let h = d.attr(i, "data-ac1-h").and_then(|v| v.parse().ok()).unwrap_or(f.h);
    Some((f.clone(), d.text_of(src), h))
}

// ----------------------------------------------------------------- loading --

fn scripts(n: &Node, out: &mut Vec<(Option<String>, String)>) {
    if n.tag == "script" {
        out.push((n.attr("src").map(str::to_string), n.text.clone()));
    }
    for c in &n.children {
        scripts(c, out);
    }
}

fn collect_bindings(n: &Node, out: &mut Vec<String>) {
    if let Some(b) = n.attr("data-bind-value") {
        out.push(b.to_string());
    }
    for c in &n.children {
        collect_bindings(c, out);
    }
}

/// `var AC1_FONTS = {...}` from a converted page.
fn ac1_fonts(js: &str) -> Vec<(String, String, f32, f32, Vec<Option<(f32, f32)>>)> {
    let Some(p) = js.find("AC1_FONTS") else { return Vec::new() };
    let Some(b) = js[p..].find('{') else { return Vec::new() };
    let start = p + b;
    let mut depth = 0;
    let mut end = start;
    for (i, ch) in js[start..].char_indices() {
        match ch {
            '{' => depth += 1,
            '}' => { depth -= 1; if depth == 0 { end = start + i + 1; break; } }
            _ => {}
        }
    }
    let Ok(v) = serde_json::from_str::<serde_json::Value>(&js[start..end]) else { return Vec::new() };
    let mut out = Vec::new();
    if let Some(o) = v.as_object() {
        for (name, f) in o {
            let w = f["w"].as_f64().unwrap_or(4096.0) as f32;
            let h = f["h"].as_f64().unwrap_or(64.0) as f32;
            let src = f["src"].as_str().unwrap_or("").to_string();
            let u = f["u"].as_array().map(|a| a.iter().map(|e| {
                e.as_array().and_then(|p| Some((p.first()?.as_f64()? as f32, p.get(1)?.as_f64()? as f32)))
            }).collect()).unwrap_or_default();
            out.push((name.clone(), src, w, h, u));
        }
    }
    out
}

pub fn decode_png(bytes: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
    let mut dec = png::Decoder::new(std::io::Cursor::new(bytes));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut r = dec.read_info().ok()?;
    let mut buf = vec![0u8; r.output_buffer_size()];
    let info = r.next_frame(&mut buf).ok()?;
    let (w, h) = (info.width, info.height);
    let px = (w * h) as usize;
    let rgba = match info.color_type {
        png::ColorType::Rgba => buf[..px * 4].to_vec(),
        png::ColorType::Rgb => buf[..px * 3].chunks_exact(3).flat_map(|c| [c[0], c[1], c[2], 255]).collect(),
        png::ColorType::GrayscaleAlpha => buf[..px * 2].chunks_exact(2).flat_map(|c| [c[0], c[0], c[0], c[1]]).collect(),
        png::ColorType::Grayscale => buf[..px].iter().flat_map(|&g| [g, g, g, 255]).collect(),
        _ => return None,
    };
    Some((w, h, rgba))
}

fn dir_of(p: &str) -> String {
    let p = p.replace('\\', "/");
    match p.rfind('/') {
        Some(i) => p[..i].to_string(),
        None => String::new(),
    }
}

/// `rel` from `dir`; a root url (`/images/icons/wheel.svg`, `/fonts/..`
/// in common_assets displays/css/common.css) is the game's UI root,
/// uiresources/.
fn join(dir: &str, rel: &str) -> String {
    let rel = rel.replace('\\', "/");
    let dir = if rel.starts_with('/') { "uiresources" } else { dir };
    let rel = rel.trim_start_matches('/');
    let mut parts: Vec<&str> = dir.split('/').filter(|s| !s.is_empty()).collect();
    for seg in rel.split('/') {
        match seg {
            ".." => { parts.pop(); }
            "." | "" => {}
            s => parts.push(s),
        }
    }
    parts.join("/")
}

/// Read every display page the actor names.
pub fn load(vfs: &mut Vfs, displays: &[crate::fxdata::DisplayDef], blob: &mut Vec<u8>,
            textures: &mut Vec<TextureEntry>, tex_index: &mut HashMap<String, usize>,
            problems: &mut Vec<String>) -> Vec<Page> {
    let mut pages = Vec::new();
    let mut fonts: HashMap<String, Option<((f32, f32, f32), Arc<ab_glyph::FontVec>)>> = HashMap::new();
    let text = |vfs: &mut Vfs, p: &str| -> Option<String> {
        let k = vfs.find(p, None)?;
        // (find also takes a file of the same name elsewhere)
        if !k.replace('\\', "/").to_lowercase().ends_with(p.to_lowercase().rsplit('/').next()?) {
            return None;
        }
        Some(String::from_utf8_lossy(&vfs.read(&k)).into_owned())
    };
    let shared: Option<Arc<str>> = text(vfs, "content/cars/common_assets/displays/js/basecardisplay.js").map(|s| Arc::from(s.as_str()));
    for d in displays {
        let Some(hk) = vfs.find(&d.html, None) else {
            problems.push(format!("display page not found: {}", d.html));
            continue;
        };
        let html = String::from_utf8_lossy(&vfs.read(&hk)).into_owned();
        let root = parse_html(&html);
        let dir = dir_of(&d.html);
        let mut missing = Vec::new();
        let mut undrawn = Vec::new();
        let mut sheet = Sheet::default();
        fn walk(n: &Node, f: &mut dyn FnMut(&Node)) {
            f(n);
            for c in &n.children { walk(c, f); }
        }
        let (mut links, mut inline, mut imgs) = (Vec::new(), String::new(), Vec::new());
        walk(&root, &mut |n| match n.tag.as_str() {
            "link" => links.extend(n.attr("href").map(str::to_string)),
            "style" => inline.push_str(&n.text),
            "img" => imgs.extend(n.attr("src").map(str::to_string)),
            _ => {}
        });
        for l in &links {
            let p = join(&dir, l);
            match text(vfs, &p) {
                // a sheet's relative url()s are relative to the sheet, not
                // the page that links it
                Some(css) => { let base = dir_of(&p); sheet.add(&css, &mut |u| join(&base, u)) }
                None => missing.push(format!("css {p}")),
            }
        }
        if !inline.is_empty() {
            sheet.add(&inline, &mut |u| join(&dir, u));
        }
        // fonts: the families some rule names (the shared sheet declares a
        // dozen more, the Chinese ones 10 MB each)
        let used = sheet.families();
        let mut faces: Vec<Face> = Vec::new();
        let mut wanted: Vec<(String, String, u32, bool)> = sheet.faces.iter().filter(|f| used.contains(&f.0)).cloned().collect();
        if !wanted.iter().any(|f| f.0 == FALLBACK) {
            wanted.push((FALLBACK.into(), "uiresources/fonts/rajdhani-medium.ttf".into(), 400, false));
        }
        for (family, url, weight, italic) in wanted {
            let f = fonts.entry(url.to_lowercase()).or_insert_with(|| {
                let k = vfs.find(&url, None)?;
                let b = vfs.read(&k);
                let m = crate::dashlay::face_metrics(&b).unwrap_or((0.9, 0.2, 0.0));
                ab_glyph::FontVec::try_from_vec(b).ok().map(|f| (m, Arc::new(f)))
            }).clone();
            match f {
                Some((metrics, font)) => {
                    let adv = (0..128u8).map(|c| crate::dashlay::face_advance(&font, c as char)).collect();
                    faces.push(Face { family, weight, italic, metrics, adv: Arc::new(adv), font });
                }
                None => missing.push(format!("font {url}")),
            }
        }
        // images: every url() in the sheets, then the page's <img>s
        let mut image_ix: HashMap<String, usize> = HashMap::new();
        let mut images = Vec::new();
        let mut load_img = |vfs: &mut Vfs, p: &str, images: &mut Vec<Image>, missing: &mut Vec<String>, undrawn: &mut Vec<String>| -> Option<usize> {
            let low = p.to_lowercase();
            // the game's UI icons are SVG: there, but not drawn here
            if low.ends_with(".svg") {
                match vfs.find(p, None) {
                    Some(k) if k.ends_with(&low) => undrawn.push(p.to_string()),
                    _ => missing.push(format!("image {p}")),
                }
                return None;
            }
            let png_path = if low.ends_with(".texture") { p[..p.len() - 8].to_string() + ".png" } else { p.to_string() };
            if low.ends_with(".texture") {
                if let Some(i) = crate::load::push_fx_texture(vfs, p, blob, textures, tex_index) {
                    let t = &textures[i];
                    images.push(Image::Tex(i, t.width, t.height));
                    return Some(images.len() - 1);
                }
            }
            if let Some(k) = vfs.find(&png_path, None) {
                if let Some((w, h, px)) = decode_png(&vfs.read(&k)) {
                    images.push(Image::Rgba(w, h, Arc::new(px)));
                    return Some(images.len() - 1);
                }
            }
            missing.push(format!("image {p}"));
            None
        };
        let mut urls = sheet.urls();
        urls.extend(imgs.iter().map(|u| join(&dir, u)));
        for u in urls {
            if !image_ix.contains_key(&u.to_lowercase()) {
                if let Some(i) = load_img(vfs, &u, &mut images, &mut missing, &mut undrawn) {
                    image_ix.insert(u.to_lowercase(), i);
                }
            }
        }
        let mut src = Vec::new();
        scripts(&root, &mut src);
        let mut sprite_fonts = HashMap::new();
        for (_, js) in &src {
            for (name, src, w, h, u) in ac1_fonts(js) {
                if let Some(img) = load_img(vfs, &join(&dir, &src), &mut images, &mut missing, &mut undrawn) {
                    sprite_fonts.insert(name, SpriteFont { img, u, w, h });
                }
            }
        }
        let mut code: Vec<Arc<str>> = shared.iter().cloned().collect();
        if shared.is_none() {
            missing.push("basecardisplay.js".into());
        } else if sprite_fonts.is_empty() {
            for (file, js) in src {
                match file {
                    // the engine's bindings and the display library: js.rs
                    Some(f) if ["cohtml.js", "displays.js"].iter().any(|x| f.to_lowercase().ends_with(x)) => {}
                    Some(f) => match text(vfs, &join(&dir, &f)) {
                        Some(s) => code.push(Arc::from(s.as_str())),
                        None => missing.push(format!("script {f}")),
                    },
                    None => code.push(Arc::from(js.as_str())),
                }
            }
        }
        let mut bindings = Vec::new();
        collect_bindings(&root, &mut bindings);
        for m in &missing {
            problems.push(format!("display {}: {m}", crate::load::base_of(&hk)));
        }
        pages.push(Page {
            html_path: d.html.clone(),
            material: crate::load::norm_mat_path(&d.material),
            width: d.width.max(16),
            height: d.height.max(16),
            root,
            sheet: Arc::new(sheet),
            faces,
            image_ix: Arc::new(image_ix),
            images,
            sprite_fonts: Arc::new(sprite_fonts),
            scripts: code,
            dir,
            bindings,
            missing,
            undrawn,
            ac1: None,
        });
    }
    pages
}

// ------------------------------------------------------------------- times --

fn pad(v: u64, n: usize) -> String {
    format!("{v:0n$}")
}

/// ksUI.formatTimeExt (uiresources/js/components.js), for ms.
pub fn format_time_ext(t: f64, format: i64, msec: usize, prefix: &str, sep: &str, whenzero: Option<String>) -> String {
    if t.is_nan() {
        return "-".into();
    }
    if let (Some(z), true) = (whenzero, t == 0.0) {
        return z;
    }
    let mut t = t.round();
    let mut negative = t < 0.0;
    if msec < 3 {
        if msec == 1 {
            t = (t / 100.0).round() * 100.0;
        }
        if msec == 2 {
            t = (t / 10.0).round() * 10.0;
        }
        negative = t + 20.0 / (msec as f64) < 0.0;
    }
    let t = t.abs() as u64;
    let (h, s, m) = (t / 3_600_000, t / 1000, t / 60_000);
    // as the JS: seconds / minutes padded when a bigger unit leads, or format 1
    let mut ss = if m != 0 || format == 1 { pad(s % 60, 2) } else { s.to_string() };
    let mv = if h != 0 || format == 1 { m % 60 } else { m };
    let mut mm = if h != 0 || format == 1 { pad(mv, 2) } else { mv.to_string() };
    let mut ms = pad(t % 1000, 3);
    ms.truncate(msec.min(3));
    let mut out: Vec<String> = Vec::new();
    if h != 0 {
        out.push(h.to_string());
    }
    if format == 3 {
        mm = pad(mv, 2);
        ss = pad(s % 60, 2);
        out.push(mm);
    } else if mv != 0 || format == 2 {
        out.push(mm);
        ss = pad(s % 60, 2);
    }
    out.push(ss);
    let sign = if negative { "-" } else { prefix };
    if format != 1 && msec > 0 {
        out.push(ms);
        let j = out.join(sep);
        let k = j.rfind(sep).unwrap_or(0);
        return format!("{sign}{}.{}", &j[..k], &j[k + sep.len()..]);
    }
    format!("{sign}{}", out.join(sep))
}

/// ksUI.formatTime (same file), for ms.
pub fn format_time(t: f64, hidemsec: bool, msec: usize, prefix: &str, msec_sep: &str, pad_all: bool) -> String {
    if t.is_nan() {
        return "-".into();
    }
    let negative = t < 0.0;
    let t = t.abs().round() as u64;
    let (h, s, m) = (t / 3_600_000, t / 1000, t / 60_000);
    let ss = if m != 0 || hidemsec || pad_all { pad(s % 60, 2) } else { s.to_string() };
    let mv = if h != 0 || hidemsec || pad_all { m % 60 } else { m };
    let mm = if h != 0 || hidemsec || pad_all { pad(mv, 2) } else { mv.to_string() };
    let mut ms = pad(t % 1000, 3);
    ms.truncate(msec.min(3));
    let mut out: Vec<String> = Vec::new();
    if h != 0 {
        out.push(h.to_string());
    }
    if mv != 0 || hidemsec || pad_all {
        out.push(mm);
    }
    out.push(ss);
    let sign = if negative { "-" } else { prefix };
    if hidemsec {
        return format!("{sign}{}", out.join(":"));
    }
    out.push(ms);
    let j = out.join(":");
    let k = j.rfind(':').unwrap_or(0);
    format!("{sign}{}{msec_sep}{}", &j[..k], &j[k + 1..])
}


#[cfg(test)]
mod tests {
    use super::*;

    const SHARED: &str = "class BaseCarDisplay { Pages = []; startupDone = false;
        constructor(page) { window['COMMON'] = this; this.first = page;
            window.addEventListener('load', () => { CarDisplay.init(); if (typeof (eDisplayPages) != 'undefined') CarDisplay.Pages = Object.keys(eDisplayPages); }); }
        init = () => { }
        changePage = (p) => { document.body.dataset.page = isNaN(p) ? p : CarDisplay.Pages[p]; }
        process = (car) => { document.body.classList.toggle('low-fuel', car.fuel_liter_current_quantity < 10); return true; }
        convert = { lin: (x, t) => t[0] + (t[1] - t[0]) * x }
    }
    export default BaseCarDisplay;";

    fn page(html: &str, css: &str, js: &str) -> Page {
        let mut sheet = Sheet::default();
        sheet.add(css, &mut |u| u.to_string());
        Page {
            html_path: String::new(), material: String::new(), width: 100, height: 50, root: parse_html(html), sheet: Arc::new(sheet), faces: Vec::new(),
            image_ix: Default::default(), images: Vec::new(), sprite_fonts: Default::default(), scripts: vec![Arc::from(SHARED), Arc::from(js)], dir: String::new(),
            bindings: Vec::new(), missing: Vec::new(), undrawn: Vec::new(), ac1: None,
        }
    }

    /// A page driven the way the cars' are: the shared class spread into the
    /// car's object, the page picked by index, a needle, a bar, a binding.
    #[test]
    fn a_page_runs_its_own_script() {
        let p = page(r#"<html><body data-bind-car="CarDisplay.process({{ModelCurrentCar}})">
              <div id="a" class="page"><div class="needle"></div><div class="bar"></div></div>
              <div id="b" class="page"><b data-bind-class-toggle="late:{{ModelCurrentCar.rpm}} > 1" data-bind-value="ksUI.formatTime({{ModelCurrentCar.current_lap_time_ms}}, false)"></b></div></body></html>"#,
            ".page { display: none; } [data-page=a] #a { display: block; } .needle { position: absolute; left: 10px; top: 20px; width: 4px; height: 2px; background-color: #f00; transform-origin: 0 0; }
             .bar { position: absolute; width: 50px; height: 5px; background-color: rgba(0, 255, 0, 0.5); } .low-fuel .bar { background-color: blue; }",
            "const eDisplayPages = { a: 'a', b: 'b' };
             const CarDisplay = { ...window.getNewDisplay('b'), bar: null,
                init: () => { CarDisplay.bar = $.q('.bar'); },
                process: (car) => { if (!COMMON.process(car)) return; CarDisplay.changePage(car.low_frequency.instrumentation.display_indexes[0]?.current_page_index ?? 1);
                    $.q('.needle').style.transform = `rotateZ(${CarDisplay.convert.lin(car.rpm / 8000, [0, 180])}deg)`; CarDisplay.bar.style.widthPX = car.gas_percent * 50; } };");
        let mut l = Live::new(&p);
        let st = FxState { rpm: 4000.0, throttle: 0.5, ..Default::default() };
        l.step(&p, &st, 0.0, 0.0);
        assert_eq!(l.errors, Vec::<String>::new());
        assert_eq!(l.open().0, "a");
        assert!(l.draw(&p, &st));
        let shapes: Vec<_> = l.list().iter().filter_map(|d| if let Draw::Shape(s) = d { Some(s.clone()) } else { None }).collect();
        assert_eq!(shapes.len(), 2);
        // 90 degrees about its left top corner: 4 px right becomes 4 px down
        let q = crate::dashlay::at(&shapes[0].m, 4.0, 0.0);
        assert!((q.0 - 10.0).abs() < 1e-3 && (q.1 - 24.0).abs() < 1e-3, "{q:?}");
        assert_eq!((shapes[1].pts[2], shapes[1].color), ((25.0, 5.0), [0.0, 1.0, 0.0, 0.5]));
        // the same state again draws nothing new
        l.step(&p, &st, 0.0, 0.0);
        assert!(!l.draw(&p, &st));
        assert_eq!(l.bound(), vec![Some("0.000".to_string())]);
        // little fuel: a class of the shared script restyles the bar
        let st = FxState { tell: Some(crate::fxstate::Tell { fuel_l: 4.0, engine_live: true, ..Default::default() }), ..st };
        l.step(&p, &st, 0.0, 0.0);
        assert!(l.draw(&p, &st));
    }

    /// A converted AC1 page: glyphs from its font strip, right edge on `left`.
    #[test]
    fn a_converted_page_draws_its_sprites() {
        let mut p = page(r#"<html><body><div data-ac1-font="f" data-ac1-h="20" style="position: absolute; left: 80px; top: 10px; transform: translate(-100%, 0)">
              <span class="ac1src" style="display: none"><span data-bind-value="CarDisplay.ac1Signed({{ModelCurrentCar.speed}}, 1)">x</span></span></div></body></html>"#, "", "");
        let mut u = vec![None; 95];
        for d in 0..10 { u[16 + d] = Some((d as f32 / 100.0, (d + 1) as f32 / 100.0)); }
        u[14] = Some((0.5, 0.505)); // the point, half as wide
        p.images.push(Image::Rgba(1000, 40, Arc::new(Vec::new())));
        p.sprite_fonts = Arc::new(HashMap::from([("f".to_string(), SpriteFont { img: 0, u, w: 1000.0, h: 40.0 })]));
        p.scripts.truncate(1);
        let mut l = Live::new(&p);
        let st = FxState { rpm: 4000.0, speed_mps: 10.0, ..Default::default() };
        l.step(&p, &st, 0.0, 0.0);
        assert_eq!(l.errors, Vec::<String>::new());
        assert!(l.draw(&p, &st));
        let x: Vec<(f32, f32)> = l.list().iter().filter_map(|d| if let Draw::Shape(s) = d { Some((crate::dashlay::at(&s.m, s.pts[0].0, 0.0).0, crate::dashlay::at(&s.m, s.pts[1].0, 0.0).0)) } else { None }).collect();
        // "36.0" at half size: 5 + 5 + 2.5 + 5 px, ending at 80
        assert_eq!(x.len(), 4);
        assert!((x[0].0 - 62.5).abs() < 0.01 && (x[3].1 - 80.0).abs() < 0.01, "{x:?}");
    }

    #[test]
    fn the_language_the_scripts_use() {
        let mut js = Js::new(Dom::new(&Node::default(), Default::default()));
        js.run("function f({x, y = 2}, ...r) { var s = 0; for (let i = 0; i < r.length; i++) { if (i == 1) continue; s += r[i]; } return x * y + s; }
                const o = { ...{ a: 1, n: null }, ['b' + 1]: [1, 2, 3], g() { return this.a; } };
                let log = []; for (const k in o) log.push(k);
                let t = 0; do { t++; } while (t < 5);
                const sw = (v) => { switch (v) { case 1: return 'one'; case 2: default: return 'more'; } };
                let c = 0; try { null.x; } catch (e) { c = 1; } finally { c += 1; }").unwrap();
        for (e, want) in [
            ("f({ x: 3 }, 1, 10, 100)", "107"),
            ("`${o.b1.map(v => v * 2).join('-')} ${o.g()} ${log}`", "2-4-6 1 a,n,b1,g"),
            ("o.n?.deep.er ?? 'none'", "none"),
            ("sw(1) + sw(9)", "onemore"),
            ("[3, 1, 2].sort((a, b) => a - b).reduce((a, b) => a * 10 + b)", "123"),
            ("(2.5).toFixed(0) + ' ' + (1.005).toFixed(2) + ' ' + (0.1 + 0.2)", "3 1.00 0.30000000000000004"),
            ("Math.round(-2.5) + Math.max(...[1, 5, 2]) + (7 % 4) ** 2", "12"),
            ("typeof nothing + c + t", "undefined25"),
            ("Number('4') + 1 + String(7)", "57"),
            ("ksUI.range(5, 0, 10, 100, 200) + ksUI.pad(7, 3)", "150007"),
            ("ksUI.minutesToTime(75) + ' ' + '08'.substr(1) + parseFloat('12.5px')", "1:15 812.5"),
            ("null == undefined && '5' == 5 && null !== undefined && !('a' < 'B')", "true"),
        ] {
            let x = js.parse_expr(e).unwrap_or_else(|m| panic!("{e}: {m}"));
            assert_eq!(js.eval_top(&x).map(|v| v.text()).map_err(|v| v.text()), Ok(want.to_string()), "{e}");
        }
    }
}
