//! Lays a dash page out (blocks, flex rows and columns, lines of text,
//! absolute boxes) and lists what to draw, back to front: shapes with their
//! picture or gradient, masks, clips and transforms, and runs of text.
//! dashgpu.rs draws the list.

use crate::dash::{Draw, Page};
use crate::dashcss::*;
use crate::domjs::{Dom, El};
use ab_glyph::Font;
use std::rc::Rc;
use std::sync::Arc;

/// local -> page: x' = a x + c y + e, y' = b x + d y + f
pub type M = [f32; 6];
pub const ID: M = [1.0, 0.0, 0.0, 1.0, 0.0, 0.0];

/// `n` first, then `m`
pub fn mul(m: &M, n: &M) -> M {
    [m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1], m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3],
     m[0] * n[4] + m[2] * n[5] + m[4], m[1] * n[4] + m[3] * n[5] + m[5]]
}

pub fn at(m: &M, x: f32, y: f32) -> (f32, f32) {
    (m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5])
}

fn invert(m: &M) -> Option<M> {
    let d = m[0] * m[3] - m[1] * m[2];
    if d.abs() < 1e-9 {
        return None;
    }
    let (a, b, c, e) = (m[3] / d, -m[1] / d, -m[2] / d, m[0] / d);
    Some([a, b, c, e, -(a * m[4] + c * m[5]), -(b * m[4] + e * m[5])])
}

pub type Poly = Vec<(f32, f32)>;

/// A gradient over the page: `m` takes a page point to its own plane, where
/// kind 1 (linear) reads x, 2 (radial) the length, 3 (conic) the turn.
#[derive(Clone, Debug, PartialEq)]
pub struct GradOut {
    pub kind: u32,
    pub m: M,
    pub stops: Vec<(f32, [f32; 4])>,
}

/// A picture mask: `m` takes a page point to its uv.
#[derive(Clone, Debug, PartialEq)]
pub struct MaskOut {
    pub img: usize,
    pub m: M,
    pub repeat: bool,
}

/// What a box passes to everything in it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Look {
    /// page-space convex pieces; what is drawn shows inside any of them
    pub clip: Option<Arc<Vec<Poly>>>,
    pub mask: Option<Arc<MaskOut>>,
    pub gmask: Option<Arc<GradOut>>,
    /// brightness, saturation, hue turn
    pub filter: (f32, f32, f32),
    /// 0 over, 1 multiply, 2 screen
    pub blend: u8,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    pub m: M,
    /// convex, local
    pub pts: Poly,
    pub img: Option<usize>,
    /// uv at local (x, y): (x - uv.0) * uv.2, (y - uv.1) * uv.3
    pub uv: (f32, f32, f32, f32),
    pub repeat: bool,
    pub grad: Option<Arc<GradOut>>,
    pub color: [f32; 4],
    pub look: Look,
}

#[derive(Clone, Debug, PartialEq)]
pub struct TextRun {
    pub m: M,
    /// left end of the baseline
    pub x: f32,
    pub y: f32,
    pub size: f32,
    pub font: usize,
    /// a face without its own italic, leant over
    pub lean: bool,
    pub text: String,
    pub color: [f32; 4],
    pub spacing: f32,
    pub look: Look,
}

#[derive(Clone)]
struct Style {
    color: [f32; 4],
    size: f32,
    family: Rc<str>,
    weight: u32,
    italic: bool,
    font: usize,
    lean: bool,
    spacing: f32,
    line: Option<Len>,
    align: u8,
    wrap: bool,
    keep: bool,
    visible: bool,
    shadow: Option<Rc<Vec<(f32, f32, f32, [f32; 4])>>>,
    stroke: ([f32; 4], f32),
}

struct Run {
    x: f32,
    y: f32,
    size: f32,
    text: String,
    of: El,
}

#[derive(Default)]
struct BoxL {
    /// border box, from the parent's border box
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    css: Option<Rc<Css>>,
    st: Option<Rc<Style>>,
    runs: Vec<Run>,
}

struct Lay<'a> {
    page: &'a Page,
    d: &'a Dom,
    b: Vec<BoxL>,
    /// absolute boxes waiting for the positioned box around them, and where
    /// they would have stood in their parent
    pend: Vec<(El, f32, f32)>,
}

fn is_text(d: &Dom, i: El) -> bool {
    matches!(d.n(i).tag.as_str(), "#text" | "#after" | "#before")
}

impl Lay<'_> {
    fn css(&self, i: El) -> Rc<Css> {
        self.b[i as usize].css.clone().unwrap()
    }
    fn st(&self, i: El) -> Rc<Style> {
        self.b[i as usize].st.clone().unwrap()
    }
    fn shown(&self, i: El) -> bool {
        self.b[i as usize].css.as_ref().map_or(false, |c| c.display != Display::None)
    }

    /// the styles that flow down the tree
    fn prep(&mut self, i: El, up: &Rc<Style>, css: &mut dyn FnMut(El) -> Rc<Css>) {
        let c = css(i);
        let n = self.d.n(i);
        if n.tag != "#text" {
            let mut s = (**up).clone();
            if let Some(x) = c.color { s.color = x; }
            if let Some(x) = c.font_size { s.size = x.of(up.size, up.size).max(0.0); }
            if let Some(x) = &c.family { s.family = Rc::from(x.as_str()); }
            if let Some(x) = c.weight { s.weight = x; }
            if let Some(x) = c.italic { s.italic = x; }
            if c.family.is_some() || c.weight.is_some() || c.italic.is_some() {
                (s.font, s.lean) = self.page.face(&s.family, s.weight, s.italic);
            }
            if let Some(x) = c.spacing { s.spacing = x.of(0.0, s.size); }
            if let Some(x) = c.line { s.line = x; }
            if let Some(x) = c.text_align { s.align = x; }
            if let Some((w, k)) = c.white { s.wrap = w; s.keep = k; }
            if let Some(x) = c.visible { s.visible = x; }
            if let Some(x) = &c.shadow { s.shadow = Some(x.clone()); }
            if let Some(x) = c.text_stroke.0 { s.stroke.0 = x; }
            if let Some(x) = c.text_stroke.1 { s.stroke.1 = x; }
            self.b[i as usize].st = Some(Rc::new(s));
        } else {
            self.b[i as usize].st = Some(up.clone());
        }
        let gone = c.display == Display::None;
        self.b[i as usize].css = Some(c);
        if !gone {
            let st = self.st(i);
            for k in 0..self.d.n(i).children.len() {
                self.prep(self.d.n(i).children[k], &st, css);
            }
        }
    }

    // ---- text ----

    fn width(&self, t: &str, s: &Style, size: f32) -> f32 {
        t.chars().map(|c| self.page.advance(s.font, c) * size + s.spacing).sum()
    }

    /// (above, below) the baseline that a line of this style takes
    fn line_box(&self, s: &Style, size: f32) -> (f32, f32) {
        let (a, d, g) = self.page.metrics(s.font);
        let (a, d) = (a * size, d * size);
        let h = s.line.map_or(a + d + g * size, |l| l.of(0.0, size));
        let extra = (h - a - d) / 2.0;
        (a + extra, d + extra)
    }

    /// the pieces of text and boxes in a line, in order
    fn inline(&self, i: El, out: &mut Vec<(El, String)>) {
        if !self.shown(i) {
            return;
        }
        if is_text(self.d, i) {
            let t = if self.d.n(i).tag == "#text" { self.d.n(i).text.clone() } else { self.css(i).content.clone().unwrap_or_default() };
            let t = if self.st(i).keep { t } else {
                // runs of white space are one space
                let mut o = String::new();
                for c in t.chars() {
                    if c.is_ascii_whitespace() { if !o.ends_with(' ') { o.push(' ') } } else { o.push(c) }
                }
                o
            };
            if !t.is_empty() {
                out.push((i, t));
            }
            return;
        }
        for &c in &self.d.n(i).children {
            if self.css(c).pos != Pos::Absolute {
                self.inline(c, out);
            }
        }
    }

    /// Lines of text in `i`, from (x0, y0) and `w` wide; None: as wide as it
    /// is. Gives back (width used, height).
    fn lines(&mut self, i: El, kids: &[El], x0: f32, y0: f32, w: Option<f32>) -> (f32, f32) {
        let mut items = Vec::new();
        for &k in kids {
            self.inline(k, &mut items);
        }
        let own = self.st(i);
        // words: (element, text, width), a break may come after a space
        let mut lines: Vec<Vec<(El, String, f32)>> = vec![Vec::new()];
        let mut used = 0.0;
        for (e, t) in &items {
            let s = self.st(*e);
            for (li, part) in t.split('\n').enumerate() {
                if li > 0 {
                    lines.push(Vec::new());
                    used = 0.0;
                }
                let pieces: Vec<&str> = if s.wrap && w.is_some() { part.split_inclusive(' ').collect() } else { vec![part] };
                for p in pieces {
                    let fresh = lines.last().unwrap().iter().all(|r| r.1.trim().is_empty());
                    let p = if fresh && !s.keep { p.trim_start_matches(' ') } else { p };
                    if p.is_empty() {
                        continue;
                    }
                    let pw = self.width(p, &s, s.size);
                    let bare = self.width(p.trim_end_matches(' '), &s, s.size);
                    if s.wrap && !fresh && w.map_or(false, |w| used + bare > w + 0.01) {
                        lines.push(Vec::new());
                        used = 0.0;
                    }
                    used += pw;
                    let l = lines.last_mut().unwrap();
                    match l.last_mut() {
                        Some(r) if r.0 == *e => { r.1.push_str(p); r.2 += pw; }
                        _ => l.push((*e, p.to_string(), pw)),
                    }
                }
            }
        }
        // the engine's own text fitting: a line too long for its box shrinks
        let fit = self.css(if is_text(self.d, i) { self.d.n(i).parent.unwrap_or(i) } else { i }).fit;
        let (mut most, mut y) = (0.0f32, y0);
        let mut runs = Vec::new();
        for l in lines.iter_mut() {
            if let Some(r) = l.last_mut() {
                if !own.keep && r.1.ends_with(' ') {
                    let t = r.1.trim_end_matches(' ').to_string();
                    let s = self.st(r.0);
                    r.2 = self.width(&t, &s, s.size);
                    r.1 = t;
                }
            }
            let total: f32 = l.iter().map(|r| r.2).sum();
            if l.is_empty() {
                continue;
            }
            most = most.max(total);
            let k = match w { Some(w) if fit && total > w && w > 0.0 => w / total, _ => 1.0 };
            let (mut a, mut d) = (0.0f32, 0.0f32);
            for r in l.iter() {
                let s = self.st(r.0);
                let (x, y) = self.line_box(&s, s.size * k);
                a = a.max(x);
                d = d.max(y);
            }
            // (too long for its box: from the left, whatever the alignment)
            let room = w.map_or(0.0, |w| (w - total * k).max(0.0));
            let mut x = x0 + match own.align { 1 => room / 2.0, 2 => room, _ => 0.0 };
            for (e, t, tw) in l.drain(..) {
                runs.push(Run { x, y: y + a, size: self.st(e).size * k, text: t, of: e });
                x += tw * k;
            }
            y += a + d;
        }
        self.b[i as usize].runs.extend(runs);
        (most, y - y0)
    }

    // ---- boxes ----

    /// Size `i` and place what is in it. `aw`: the room it has (its margins
    /// come off); `fw` / `fh`: a border-box size it must take; `shrink`: only
    /// as wide as its content.
    fn size(&mut self, i: El, aw: f32, ah: Option<f32>, fw: Option<f32>, fh: Option<f32>, shrink: bool) {
        self.b[i as usize].runs.clear();
        let mark = self.pend.len();
        if is_text(self.d, i) {
            let (w, h) = self.lines(i, &[i], 0.0, 0.0, if shrink { None } else { Some(fw.unwrap_or(aw)) });
            let b = &mut self.b[i as usize];
            b.w = fw.unwrap_or(if shrink { w } else { aw });
            b.h = fh.unwrap_or(h);
            return;
        }
        let c = self.css(i);
        let em = self.st(i).size;
        let p = [c.padding[0].of(aw, em) + c.border[0].0, c.padding[1].of(aw, em) + c.border[1].0,
                 c.padding[2].of(aw, em) + c.border[2].0, c.padding[3].of(aw, em) + c.border[3].0];
        let (pw, ph) = (p[1] + p[3], p[0] + p[2]);
        let (bw, bh) = if c.border_box { (pw, ph) } else { (0.0, 0.0) };
        let of_h = |l: &Len| if l.pct != 0.0 && ah.is_none() { None } else { Some(l.of(ah.unwrap_or(0.0), em)) };
        let m = |k: usize| c.margin[k].map_or(0.0, |l| l.of(aw, em));
        let lim_w = |w: f32| {
            let w = c.max.0.map_or(w, |x| w.min(x.of(aw, em) - bw));
            c.min.0.map_or(w, |x| w.max(x.of(aw, em) - bw)).max(0.0)
        };
        let lim_h = |h: f32| {
            let h = c.max.1.and_then(|x| of_h(&x)).map_or(h, |x| h.min(x - bh));
            c.min.1.and_then(|x| of_h(&x)).map_or(h, |x| h.max(x - bh)).max(0.0)
        };
        // the content box, when it is known beforehand
        let mut cw = match (fw, &c.w) {
            (Some(w), _) => Some((w - pw).max(0.0)),
            (_, Some(w)) => Some(lim_w(w.of(aw, em) - bw)),
            _ if shrink => None,
            _ => Some(lim_w(aw - m(1) - m(3) - pw)),
        };
        let ch = match (fh, &c.h) {
            (Some(h), _) => Some((h - ph).max(0.0)),
            (_, Some(h)) => of_h(h).map(|h| lim_h(h - bh)),
            _ => None,
        };
        // pictures with a size of their own
        let own = match self.d.n(i).tag.as_str() {
            "img" => self.d.attr(i, "src").and_then(|u| self.page.image(u)).map(|k| self.page.images[k].size()),
            "svg" => Some(self.view_box(i).map_or((300.0, 150.0), |v| (v[2], v[3]))),
            // a converted AC1 field: as wide as its glyphs
            _ => crate::dash::sprite(self.page, self.d, i).map(|(f, t, hh)| (f.glyphs(&t, hh).1.max(1e-3), hh)),
        };
        let kids: Vec<El> = self.d.n(i).children.iter().copied().filter(|k| self.shown(*k)).collect();
        let (mut used_w, mut used_h) = (0.0f32, 0.0f32);
        if let Some((w, h)) = own {
            let k = w / h.max(1e-3);
            used_w = match (c.w, ch) { (None, Some(h)) => h * k, _ => cw.filter(|_| c.w.is_some() || fw.is_some()).unwrap_or(w) };
            cw = Some(used_w);
            used_h = ch.unwrap_or(used_w / k);
        } else {
            let (abs, flow): (Vec<El>, Vec<El>) = kids.into_iter().partition(|k| self.css(*k).pos == Pos::Absolute);
            if c.display == Display::Flex {
                (used_w, used_h) = self.flex(i, &c, &flow, (p[3], p[0]), cw, ch);
            } else {
                // runs of inline boxes are lines; blocks stand under each other
                let mut y = 0.0;
                let mut last = 0.0f32;
                let mut k = 0;
                while k < flow.len() {
                    let inl = |s: &Self, e: El| is_text(s.d, e) || s.css(e).display == Display::Inline && !matches!(s.d.n(e).tag.as_str(), "img" | "svg") && s.css(e).w.is_none();
                    let n = flow[k..].iter().take_while(|e| inl(self, **e)).count();
                    if n > 0 {
                        let (w, h) = self.lines(i, &flow[k..k + n], p[3], p[0] + y, cw);
                        used_w = used_w.max(w);
                        y += h;
                        last = 0.0;
                        k += n;
                        continue;
                    }
                    let e = flow[k];
                    let ec = self.css(e);
                    let eem = self.st(e).size;
                    let room = cw.unwrap_or(aw);
                    let em_ = |k: usize| ec.margin[k].map_or(0.0, |l| l.of(room, eem));
                    self.size(e, room, ch, None, None, shrink && cw.is_none());
                    let b = &mut self.b[e as usize];
                    let gap = em_(0).max(last) - if last > 0.0 { last } else { 0.0 };
                    let free = room - b.w;
                    b.x = p[3] + match (ec.margin[3], ec.margin[1]) {
                        (None, None) if cw.is_some() => (free / 2.0).max(0.0),
                        (None, Some(r)) if cw.is_some() => (free - r.of(room, eem)).max(0.0),
                        _ => em_(3),
                    };
                    b.y = p[0] + y + gap;
                    used_w = used_w.max(b.w + em_(1) + em_(3));
                    y += gap + b.h + em_(2);
                    last = em_(2);
                    k += 1;
                }
                used_h = y;
            }
            // where an absolute box without offsets stands: its place in the flow
            for e in abs {
                let (x, y) = (p[3], p[0]);
                // (sized before, for its width alone: once is enough)
                self.pend.retain(|p| p.0 != e);
                self.pend.push((e, x, y));
            }
        }
        let w = fw.unwrap_or(cw.unwrap_or_else(|| lim_w(used_w)) + pw);
        let h = fh.unwrap_or(ch.unwrap_or_else(|| lim_h(used_h)) + ph);
        let b = &mut self.b[i as usize];
        b.w = w;
        b.h = h;
        if c.pos != Pos::Static || c.tf.is_some() || self.d.n(i).tag == "body" {
            let mine = self.pend.split_off(mark.min(self.pend.len()));
            for (e, sx, sy) in mine {
                self.absolute(i, e, sx, sy);
            }
        }
    }

    /// A box taken out of the flow, against its positioned ancestor `cb`.
    fn absolute(&mut self, cb: El, e: El, sx: f32, sy: f32) {
        let c = self.css(e);
        let em = self.st(e).size;
        let bc = self.css(cb);
        let (bl, bt) = (bc.border[3].0, bc.border[0].0);
        let w = self.b[cb as usize].w - bl - bc.border[1].0;
        let h = self.b[cb as usize].h - bt - bc.border[2].0;
        let g = |k: usize, whole: f32| c.inset[k].map(|l| l.of(whole, em));
        let (t, r, b, l) = (g(0, h), g(1, w), g(2, h), g(3, w));
        let m = |k: usize| c.margin[k].map_or(0.0, |x| x.of(w, em));
        let pad = |a: usize, b: usize| c.padding[a].of(w, em) + c.padding[b].of(w, em) + c.border[a].0 + c.border[b].0;
        let replaced = matches!(self.d.n(e).tag.as_str(), "img" | "svg");
        let fw = match (l, r) { (Some(l), Some(r)) if c.w.is_none() && !replaced => Some((w - l - r - m(1) - m(3)).max(pad(1, 3))), _ => None };
        let fh = match (t, b) { (Some(t), Some(b)) if c.h.is_none() && !replaced => Some((h - t - b - m(0) - m(2)).max(pad(0, 2))), _ => None };
        let shrink = fw.is_none() && c.w.is_none();
        self.size(e, w, Some(h), fw, fh, shrink);
        if shrink && self.b[e as usize].w > w && !is_text(self.d, e) {
            // too wide for its room: wrap there
            self.size(e, w, Some(h), Some(w), fh, false);
        }
        let (ew, eh) = (self.b[e as usize].w, self.b[e as usize].h);
        // from cb's border box down to e's parent
        let (mut px, mut py) = (0.0, 0.0);
        let mut p = self.d.n(e).parent;
        let parent = p;
        while let Some(q) = p {
            if q == cb {
                break;
            }
            px += self.b[q as usize].x;
            py += self.b[q as usize].y;
            p = self.d.n(q).parent;
        }
        let free = |a: Option<f32>, b: Option<f32>, whole: f32, size: f32, m0: Option<Len>, m1: Option<Len>, k0: f32, k1: f32| -> Option<f32> {
            match (a, b) {
                (Some(a), Some(b)) if m0.is_none() && m1.is_none() => Some(a + (whole - a - b - size) / 2.0),
                (Some(a), _) => Some(a + k0),
                (None, Some(b)) => Some(whole - b - size - k1),
                _ => None,
            }
        };
        let x = free(l, r, w, ew, c.margin[3], c.margin[1], m(3), m(1)).map(|x| x + bl - px);
        let y = free(t, b, h, eh, c.margin[0], c.margin[2], m(0), m(2)).map(|y| y + bt - py);
        // no offsets: where its parent's flex alignment would put it alone
        let (mut stx, mut sty) = (sx + m(3), sy + m(0));
        if let Some(q) = parent {
            let pc = self.css(q);
            if pc.display == Display::Flex {
                let (qw, qh) = (self.b[q as usize].w, self.b[q as usize].h);
                let put = |j: Just, room: f32| match j { Just::Center | Just::Around | Just::Evenly => room / 2.0, Just::End => room, _ => 0.0 };
                let (main, cross) = (pc.justify, c.align_self.unwrap_or(pc.align));
                let (jx, jy) = if pc.column { (cross, main) } else { (main, cross) };
                stx += put(jx, qw - 2.0 * sx - ew);
                sty += put(jy, qh - 2.0 * sy - eh);
            }
        }
        let b = &mut self.b[e as usize];
        b.x = x.unwrap_or(stx);
        b.y = y.unwrap_or(sty);
    }

    /// the widest thing in `i` that cannot break
    fn min_width(&self, i: El) -> f32 {
        let mut t = Vec::new();
        self.inline(i, &mut t);
        t.iter().flat_map(|(e, t)| {
            let s = self.st(*e);
            if s.wrap { t.split(' ').map(|w| self.width(w, &s, s.size)).collect::<Vec<_>>() } else { vec![self.width(t, &s, s.size)] }
        }).fold(0.0, f32::max)
    }

    fn flex(&mut self, _i: El, c: &Css, kids: &[El], o: (f32, f32), cw: Option<f32>, ch: Option<f32>) -> (f32, f32) {
        // `least`: what an item keeps however little room there is
        struct It { e: El, least: f32, main: f32, cross: f32, m: [f32; 4], auto: [bool; 4], css: Rc<Css> }
        let col = c.column;
        let (room, croom) = if col { (ch, cw) } else { (cw, ch) };
        let pct_w = cw.unwrap_or(0.0);
        let mut it: Vec<It> = Vec::new();
        for &e in kids {
            let ec = self.css(e);
            let em = self.st(e).size;
            let mut m = [0.0; 4];
            let mut auto = [false; 4];
            for k in 0..4 {
                match ec.margin[k] { Some(l) => m[k] = l.of(pct_w, em), None => auto[k] = true }
            }
            let stretch = ec.align_self.unwrap_or(c.align) == Just::Stretch;
            let pad = ec.padding[1].of(pct_w, em) + ec.padding[3].of(pct_w, em) + ec.border[1].0 + ec.border[3].0;
            let padv = ec.padding[0].of(pct_w, em) + ec.padding[2].of(pct_w, em) + ec.border[0].0 + ec.border[2].0;
            // its size on its own, before anything grows or shrinks
            if col {
                let fw = match cw { Some(w) if stretch && ec.w.is_none() => Some((w - m[1] - m[3]).max(0.0)), _ => None };
                self.size(e, cw.unwrap_or(1e6), ch, fw, None, fw.is_none() && ec.w.is_none());
                if fw.is_none() && ec.w.is_none() && cw.map_or(false, |w| self.b[e as usize].w > w) {
                    self.size(e, cw.unwrap(), ch, cw, None, false);
                }
            } else {
                self.size(e, cw.unwrap_or(1e6), ch, None, None, ec.w.is_none());
            }
            let b = &self.b[e as usize];
            let (mut main, cross) = if col { (b.h, b.w) } else { (b.w, b.h) };
            let least = match (col, ec.h.is_some(), ec.w.is_some()) {
                (true, true, _) => 0.0,
                (true, ..) => main,
                (_, _, own) => { let l = self.min_width(e) + pad; if own { l.min(main) } else { l } }
            };
            if let Some(l) = ec.basis {
                if l.pct == 0.0 || room.is_some() {
                    main = l.of(room.unwrap_or(0.0), em) + if ec.border_box { 0.0 } else if col { padv } else { pad };
                }
            }
            it.push(It { e, least, main, cross, m, auto, css: ec });
        }
        let (a, z) = if col { (0, 2) } else { (3, 1) };
        let (ca, cz) = if col { (3, 1) } else { (0, 2) };
        // lines
        let mut lines: Vec<std::ops::Range<usize>> = Vec::new();
        let (mut st, mut sum) = (0, 0.0);
        for (k, x) in it.iter().enumerate() {
            let s = x.main + x.m[a] + x.m[z];
            if c.wrap && k > st && room.map_or(false, |r| sum + s > r + 0.01) {
                lines.push(st..k);
                st = k;
                sum = 0.0;
            }
            sum += s;
        }
        if st < it.len() {
            lines.push(st..it.len());
        }
        let mut used_main = 0.0f32;
        let mut heights = Vec::new();
        for l in &lines {
            let total: f32 = it[l.clone()].iter().map(|x| x.main + x.m[a] + x.m[z]).sum();
            used_main = used_main.max(total);
            if let Some(room) = room {
                let free = room - total;
                let grow: f32 = it[l.clone()].iter().map(|x| x.css.grow).sum();
                let shrink: f32 = it[l.clone()].iter().map(|x| x.css.shrink * x.main).sum();
                for k in l.clone() {
                    let old = it[k].main;
                    if free > 0.0 && grow > 0.0 {
                        it[k].main = (it[k].main + free * it[k].css.grow / grow.max(1.0)).max(it[k].least);
                    } else if free < -0.01 && shrink > 0.0 {
                        let was = it[k].main;
                        it[k].main = (was + free * it[k].css.shrink * was / shrink).max(it[k].least.min(was));
                    }
                    if it[k].main != old {
                        let (e, m) = (it[k].e, it[k].main);
                        let b = &self.b[e as usize];
                        if col {
                            let w = b.w;
                            self.size(e, cw.unwrap_or(1e6), ch, Some(w), Some(m), false);
                        } else {
                            self.size(e, cw.unwrap_or(1e6), ch, Some(m), None, false);
                            it[k].cross = self.b[e as usize].h;
                        }
                    }
                }
            }
            heights.push(it[l.clone()].iter().map(|x| x.cross + x.m[ca] + x.m[cz]).fold(0.0, f32::max));
        }
        let used_cross: f32 = heights.iter().sum();
        if let Some(cr) = croom {
            if heights.len() == 1 {
                if !c.wrap { heights[0] = cr; } else { heights[0] = heights[0].max(cr); }
            } else if cr > used_cross {
                let more = (cr - used_cross) / heights.len().max(1) as f32;
                heights.iter_mut().for_each(|h| *h += more);
            }
        }
        let mut cross0 = 0.0;
        for (l, lh) in lines.iter().zip(&heights) {
            let total: f32 = it[l.clone()].iter().map(|x| x.main + x.m[a] + x.m[z]).sum();
            let n = l.len() as f32;
            let free = room.map_or(0.0, |r| r - total);
            let autos = it[l.clone()].iter().map(|x| x.auto[a] as u32 + x.auto[z] as u32).sum::<u32>();
            let (mut at, mut gap) = (0.0, 0.0);
            let each = if autos > 0 { free.max(0.0) / autos as f32 } else {
                match c.justify {
                    Just::Center => at = free / 2.0,
                    Just::End => at = free,
                    Just::Between if n > 1.0 && free > 0.0 => gap = free / (n - 1.0),
                    Just::Around if free > 0.0 => { gap = free / n; at = gap / 2.0; }
                    Just::Evenly if free > 0.0 => { gap = free / (n + 1.0); at = gap; }
                    Just::Around | Just::Evenly => at = free / 2.0,
                    _ => {}
                }
                0.0
            };
            for k in l.clone() {
                let x = &it[k];
                let how = x.css.align_self.unwrap_or(c.align);
                let own = if col { x.css.w } else { x.css.h };
                if how == Just::Stretch && own.is_none() && !is_text(self.d, x.e) && !x.auto[ca] && !x.auto[cz] {
                    let want = (lh - x.m[ca] - x.m[cz]).max(0.0);
                    if (want - x.cross).abs() > 0.01 {
                        if col { self.size(x.e, cw.unwrap_or(want), ch, Some(want), Some(x.main), false) } else { self.size(x.e, cw.unwrap_or(1e6), Some(*lh), Some(x.main), Some(want), false) }
                    }
                }
                at += x.m[a] + if x.auto[a] { each } else { 0.0 };
                let b = &mut self.b[x.e as usize];
                let cross = if col { b.w } else { b.h };
                let slack = lh - cross - x.m[ca] - x.m[cz];
                let off = x.m[ca] + match (x.auto[ca], x.auto[cz], how) {
                    (true, true, _) | (false, false, Just::Center) => slack / 2.0,
                    (true, false, _) | (false, false, Just::End) => slack,
                    _ => 0.0,
                };
                if col { b.x = o.0 + cross0 + off; b.y = o.1 + at; } else { b.x = o.0 + at; b.y = o.1 + cross0 + off; }
                at += x.main + x.m[z] + if x.auto[z] { each } else { 0.0 } + gap;
            }
            cross0 += lh;
        }
        if col { (used_cross, used_main) } else { (used_main, used_cross) }
    }

    /// Relative offsets, once every box has its place.
    fn shift(&mut self, i: El, pw: f32, ph: f32) {
        let c = self.css(i);
        if c.pos == Pos::Relative {
            let em = self.st(i).size;
            let g = |k: usize, w: f32| c.inset[k].map(|l| l.of(w, em));
            let dx = g(3, pw).or(g(1, pw).map(|x| -x)).unwrap_or(0.0);
            let dy = g(0, ph).or(g(2, ph).map(|x| -x)).unwrap_or(0.0);
            let b = &mut self.b[i as usize];
            b.x += dx;
            b.y += dy;
        }
        let (w, h) = (self.b[i as usize].w, self.b[i as usize].h);
        for k in 0..self.d.n(i).children.len() {
            let e = self.d.n(i).children[k];
            if self.shown(e) {
                self.shift(e, w, h);
            }
        }
    }

    fn view_box(&self, i: El) -> Option<[f32; 4]> {
        let v: Vec<f32> = self.d.attr(i, "viewbox")?.split([' ', ',']).filter_map(|x| x.parse().ok()).collect();
        v.try_into().ok()
    }

    // ---- drawing ----

    fn paint(&self, i: El, m: &M, look: &Look, alpha: f32, items: &mut Vec<Item>, cur: usize) {
        let b = &self.b[i as usize];
        let c = self.css(i);
        let st = self.st(i);
        let body = self.d.n(i).tag == "body";
        let mut m = mul(m, &[1.0, 0.0, 0.0, 1.0, b.x, b.y]);
        if let Some(t) = &c.tf {
            let (ox, oy) = (c.origin.0.of(b.w, st.size), c.origin.1.of(b.h, st.size));
            m = mul(&m, &[1.0, 0.0, 0.0, 1.0, ox, oy]);
            for t in t.iter() {
                m = mul(&m, &match t {
                    Tf::Move(x, y) => [1.0, 0.0, 0.0, 1.0, x.of(b.w, st.size), y.of(b.h, st.size)],
                    Tf::Scale(x, y) => [*x, 0.0, 0.0, *y, 0.0, 0.0],
                    Tf::Turn(d) => { let (s, c) = d.to_radians().sin_cos(); [c, s, -s, c, 0.0, 0.0] }
                    Tf::Skew(x, y) => [1.0, y.to_radians().tan(), x.to_radians().tan(), 1.0, 0.0, 0.0],
                });
            }
            m = mul(&m, &[1.0, 0.0, 0.0, 1.0, -ox, -oy]);
        }
        let alpha = alpha * c.opacity;
        if alpha <= 0.004 {
            return;
        }
        // its own stacking context: everything in it goes in one place
        let own = c.opacity < 1.0 || c.tf.is_some() || c.z.is_some() && (c.pos != Pos::Static) || c.mask.paint.is_some() || c.clip.is_some() || c.wipe.is_some()
            || c.filter != (1.0, 1.0, 0.0) || c.blend != 0;
        if own && !body {
            let mut inner = vec![Item { z: 0, late: false, draws: Vec::new() }];
            self.fill(i, &c, &m, look, alpha, &mut inner, 0);
            items.push(Item { z: c.z.unwrap_or(0), late: true, draws: flatten(inner) });
        } else if c.pos != Pos::Static && !body {
            items.push(Item { z: 0, late: true, draws: Vec::new() });
            let at = items.len() - 1;
            self.fill(i, &c, &m, look, alpha, items, at);
        } else {
            self.fill(i, &c, &m, look, alpha, items, cur);
        }
    }

    fn layer(&self, l: &Layer, w: f32, h: f32, em: f32, iw: f32, ih: f32) -> (f32, f32, f32, f32) {
        let (sw, sh) = match l.size {
            Size::Auto => (iw, ih),
            Size::Contain => { let k = (w / iw).min(h / ih); (iw * k, ih * k) }
            Size::Cover => { let k = (w / iw).max(h / ih); (iw * k, ih * k) }
            Size::Own(a, b) => match (a.map(|a| a.of(w, em)), b.map(|b| b.of(h, em))) {
                (Some(a), Some(b)) => (a, b),
                (Some(a), None) => (a, a * ih / iw),
                (None, Some(b)) => (b * iw / ih, b),
                _ => (iw, ih),
            },
        };
        let x = l.x.px + l.x.em * em + l.x.pct * (w - sw);
        let y = l.y.px + l.y.em * em + l.y.pct * (h - sh);
        (x, y, sw.max(1e-3), sh.max(1e-3))
    }

    fn grad(&self, g: &Grad, w: f32, h: f32, em: f32, m: &M) -> Option<Arc<GradOut>> {
        let inv = invert(m)?;
        let (cx, cy) = (g.at.0.of(w, em), g.at.1.of(h, em));
        // the length the stops' places are shares of, and the plane
        let (kind, whole, own): (u32, f32, M) = match &g.kind {
            GradKind::Linear(a) => {
                let d = match a {
                    Ok(a) => { let (s, c) = a.to_radians().sin_cos(); (s, -c) }
                    // towards a corner: across the other diagonal
                    Err((x, y)) => { let l = (w * w + h * h).sqrt().max(1e-3); (x * h / l, y * w / l) }
                };
                let l = (w * d.0).abs() + (h * d.1).abs();
                let l = l.max(1e-3);
                (1, l, [d.0 / l, 0.0, d.1 / l, 0.0, 0.5 - (w * 0.5 * d.0 + h * 0.5 * d.1) / l, 0.0])
            }
            GradKind::Radial(circle, reach, own) => {
                let (nx, fx) = (cx.abs().min((w - cx).abs()), cx.abs().max((w - cx).abs()));
                let (ny, fy) = (cy.abs().min((h - cy).abs()), cy.abs().max((h - cy).abs()));
                let (rx, ry) = match (own, reach, circle) {
                    (Some((a, b)), _, _) => (a.of(w, em), b.of(h, em)),
                    (_, 1, true) => { let r = nx.min(ny); (r, r) }
                    (_, 1, false) => (nx, ny),
                    (_, 2, true) => { let r = fx.max(fy); (r, r) }
                    (_, 2, false) => (fx, fy),
                    (_, 3, true) => { let r = nx.hypot(ny); (r, r) }
                    (_, 3, false) => (nx * 2f32.sqrt(), ny * 2f32.sqrt()),
                    (_, _, true) => { let r = fx.hypot(fy); (r, r) }
                    _ => (fx * 2f32.sqrt(), fy * 2f32.sqrt()),
                };
                let (rx, ry) = (rx.max(1e-3), ry.max(1e-3));
                (2, rx, [1.0 / rx, 0.0, 0.0, 1.0 / ry, -cx / rx, -cy / ry])
            }
            GradKind::Conic(from) => {
                let (s, c) = (-from).to_radians().sin_cos();
                (3, 1.0, [c, s, -s, c, -(c * cx - s * cy), -(s * cx + c * cy)])
            }
        };
        let n = g.stops.len();
        let mut p: Vec<Option<f32>> = g.stops.iter().map(|s| s.1.map(|l| l.pct + (l.px + l.em * em) / whole)).collect();
        if n == 0 {
            return None;
        }
        p[0].get_or_insert(0.0);
        p[n - 1].get_or_insert(1.0);
        let mut most = f32::MIN;
        for x in p.iter_mut().flatten() {
            most = most.max(*x);
            *x = most;
        }
        let mut k = 0;
        while k < n {
            if p[k].is_none() {
                let e = (k..n).find(|j| p[*j].is_some())?;
                let (a, b) = (p[k - 1]?, p[e]?);
                for j in k..e {
                    p[j] = Some(a + (b - a) * (j - k + 1) as f32 / (e - k + 1) as f32);
                }
                k = e;
            }
            k += 1;
        }
        let stops = p.into_iter().zip(&g.stops).map(|(p, s)| (p.unwrap(), s.0)).collect();
        Some(Arc::new(GradOut { kind, m: mul(&own, &inv), stops }))
    }

    /// Show only what is inside one of these (local) outlines.
    fn clip_to(&self, l: &mut Look, m: &M, p: &[Poly]) {
        let new: Vec<Poly> = p.iter().flat_map(|p| convex(&p.iter().map(|q| at(m, q.0, q.1)).collect::<Poly>())).collect();
        // a clip round the whole page (an opening iris, wide open) is none
        let (w, h) = (self.page.width as f32, self.page.height as f32);
        if let [c] = &new[..] {
            let whole = rect(0.0, 0.0, w, h);
            if (0..c.len()).all(|i| whole.iter().all(|q| cross(c[i], c[(i + 1) % c.len()], *q) >= 0.0)) {
                return;
            }
        }
        l.clip = Some(Arc::new(match &l.clip {
            None => new,
            Some(old) => old.iter().flat_map(|a| new.iter().map(move |b| cut(a, b))).filter(|p| p.len() > 2).collect(),
        }));
    }

    /// Everything of `i` itself, then what is in it.
    #[allow(clippy::too_many_arguments)]
    fn fill(&self, i: El, c: &Css, m: &M, look: &Look, alpha: f32, items: &mut Vec<Item>, cur: usize) {
        let b = &self.b[i as usize];
        let st = self.st(i);
        let (w, h, em) = (b.w, b.h, st.size);
        let mut look = look.clone();
        if let Some(k) = &c.clip {
            // several outlines: inside any of them
            let p: Vec<Poly> = match &**k {
                Clip::Polygon(p) => vec![p.iter().map(|(x, y)| (x.of(w, em), y.of(h, em))).collect()],
                Clip::Ellipse(rx, ry, x, y) => vec![ellipse(x.of(w, em), y.of(h, em), rx.of(w, em), ry.of(h, em))],
                Clip::Path(p) => p.clone(),
            };
            self.clip_to(&mut look, m, &p);
        }
        if let Some([x, y, r, a, z, _]) = c.wipe {
            self.clip_to(&mut look, m, &[pie(x, y, r, a, z)]);
        }
        match &c.mask.paint {
            Some(Paint::Image(k)) => {
                let (iw, ih) = self.page.images[*k].size();
                let (x, y, sw, sh) = self.layer(&c.mask, w, h, em, iw, ih);
                if let Some(inv) = invert(m) {
                    look.mask = Some(Arc::new(MaskOut { img: *k, m: mul(&[1.0 / sw, 0.0, 0.0, 1.0 / sh, -x / sw, -y / sh], &inv), repeat: c.mask.repeat }));
                }
            }
            Some(Paint::Grad(g)) => if let Some(g) = self.grad(g, w, h, em, m) { look.gmask = Some(g) },
            None => {}
        }
        if c.filter != (1.0, 1.0, 0.0) {
            look.filter = (look.filter.0 * c.filter.0, look.filter.1 * c.filter.1, look.filter.2 + c.filter.2);
        }
        if c.blend != 0 {
            look.blend = c.blend;
        }
        let body = self.d.n(i).tag == "body";
        let round = [c.radius[0].of(w, em), c.radius[1].of(w, em), c.radius[2].of(w, em), c.radius[3].of(w, em)];
        let shape = |pts: Poly, color: [f32; 4]| Shape { m: *m, pts, img: None, uv: (0.0, 0.0, 0.0, 0.0), repeat: false, grad: None,
            color: [color[0], color[1], color[2], color[3] * alpha], look: look.clone() };
        if st.visible && w > 0.0 && h > 0.0 {
            let out = &mut items[cur].draws;
            if c.bg[3] > 0.0 && !body {
                out.push(Draw::Shape(Box::new(shape(rounded(0.0, 0.0, w, h, round), c.bg))));
            }
            // pictures start inside the border
            let (bx, by) = (c.border[3].0, c.border[0].0);
            let (pw, ph) = (w - bx - c.border[1].0, h - by - c.border[2].0);
            for paint in c.under.iter().chain(&c.back.paint) { match paint {
                Paint::Image(k) => {
                    let (iw, ih) = self.page.images[*k].size();
                    let (x, y, sw, sh) = self.layer(&c.back, pw, ph, em, iw, ih);
                    let (x, y) = (x + bx, y + by);
                    let rep = c.back.repeat && (sw < pw - 0.5 || sh < ph - 0.5 || x > bx || y > by || x + sw < bx + pw || y + sh < by + ph);
                    let (x0, y0, x1, y1) = if rep { (bx, by, bx + pw, by + ph) } else { (x.max(bx), y.max(by), (x + sw).min(bx + pw), (y + sh).min(by + ph)) };
                    if x1 > x0 && y1 > y0 {
                        let pts = if round == [0.0; 4] { rect(x0, y0, x1, y1) } else { rounded(x0, y0, x1 - x0, y1 - y0, round) };
                        let mut s = shape(pts, [1.0; 4]);
                        s.img = Some(*k);
                        s.uv = (x, y, 1.0 / sw, 1.0 / sh);
                        s.repeat = rep;
                        out.push(Draw::Shape(Box::new(s)));
                    }
                }
                Paint::Grad(g) => {
                    let mut s = shape(rounded(0.0, 0.0, w, h, round), [1.0; 4]);
                    s.grad = self.grad(g, w, h, em, m);
                    if s.grad.is_some() {
                        out.push(Draw::Shape(Box::new(s)));
                    }
                }
            } }
            if c.border.iter().any(|b| b.0 > 0.0 && b.1[3] > 0.0) {
                let bw = [c.border[0].0, c.border[1].0, c.border[2].0, c.border[3].0];
                let outer = corners(0.0, 0.0, w, h, round);
                let inner = corners(bw[3], bw[0], w - bw[1] - bw[3], h - bw[0] - bw[2],
                    [round[0] - bw[0].max(bw[3]), round[1] - bw[0].max(bw[1]), round[2] - bw[2].max(bw[1]), round[3] - bw[2].max(bw[3])]);
                let n = outer.len();
                for k in 0..n {
                    let q = (k + 1) % n;
                    // corners() goes top left, top right, ...: the side is known by the quarter
                    let side = ((k + CORNER / 2) / CORNER) % 4;
                    if bw[side] > 0.0 {
                        out.push(Draw::Shape(Box::new(shape(vec![outer[k], outer[q], inner[q], inner[k]], c.border[side].1))));
                    }
                }
            }
            if self.d.n(i).tag == "img" {
                if let Some(k) = self.d.attr(i, "src").and_then(|u| self.page.image(u)) {
                    let mut s = shape(rect(0.0, 0.0, w, h), [1.0; 4]);
                    s.img = Some(k);
                    s.uv = (0.0, 0.0, 1.0 / w, 1.0 / h);
                    out.push(Draw::Shape(Box::new(s)));
                }
            }
        }
        if self.d.n(i).tag == "svg" {
            if st.visible {
                let v = self.view_box(i).unwrap_or([0.0, 0.0, w, h]);
                let k = (w / v[2]).min(h / v[3]);
                let sm = mul(m, &[k, 0.0, 0.0, k, (w - v[2] * k) / 2.0 - v[0] * k, (h - v[3] * k) / 2.0 - v[1] * k]);
                self.svg(i, &sm, &look, alpha, (c.fill, c.stroke), &mut items[cur].draws);
            }
            return;
        }
        if let Some((f, t, hh)) = crate::dash::sprite(self.page, self.d, i) {
            if st.visible {
                // on the box's lower edge, by its alignment
                let (g, total) = f.glyphs(&t, hh);
                let mut x = match st.align { 1 => (w - total) / 2.0, 2 => w - total, _ => 0.0 };
                for (u0, u1, gw) in g {
                    let mut s = shape(rect(x, h - hh, x + gw, h), [1.0; 4]);
                    s.img = Some(f.img);
                    let k = (u1 - u0) / gw.max(1e-6);
                    s.uv = (x - u0 / k, h - hh, k, 1.0 / hh);
                    items[cur].draws.push(Draw::Shape(Box::new(s)));
                    x += gw;
                }
            }
            return;
        }
        for r in &b.runs {
            let s = self.st(r.of);
            if !s.visible || r.text.trim().is_empty() {
                continue;
            }
            // an inline element's own opacity
            let mut a = alpha;
            let mut p = Some(r.of);
            while let Some(q) = p {
                if q == i { break; }
                a *= self.css(q).opacity;
                p = self.d.n(q).parent;
            }
            let run = |dx: f32, dy: f32, col: [f32; 4]| Draw::Run(Box::new(TextRun { m: *m, x: r.x + dx, y: r.y + dy, size: r.size, font: s.font, lean: s.lean,
                text: r.text.clone(), color: [col[0], col[1], col[2], col[3] * a], spacing: s.spacing * r.size / s.size.max(1e-3), look: look.clone() }));
            // the pages' shadows are mostly hard ones that fatten a thin font
            if let Some(sh) = &s.shadow {
                for x in sh.iter().rev().filter(|x| x.2 <= 0.5) {
                    items[cur].draws.push(run(x.0, x.1, x.3));
                }
            }
            if s.color[3] > 0.0 {
                items[cur].draws.push(run(0.0, 0.0, s.color));
            }
            if s.stroke.1 > 0.0 && s.stroke.0[3] > 0.0 {
                self.outline(r, &s, m, &look, a, &mut items[cur].draws);
            }
        }
        if c.hidden && !body {
            self.clip_to(&mut look, m, &[rounded(0.0, 0.0, w, h, round)]);
        }
        for &e in &self.d.n(i).children {
            if self.shown(e) && !is_text(self.d, e) {
                // an inline element whose words are in our lines has no box
                let ec = self.css(e);
                if ec.display == Display::Inline && c.display != Display::Flex && ec.pos != Pos::Absolute && ec.w.is_none() && !matches!(self.d.n(e).tag.as_str(), "img" | "svg") {
                    continue;
                }
                self.paint(e, m, &look, alpha, items, cur);
            } else if self.shown(e) && !self.b[e as usize].runs.is_empty() {
                // text that is a flex item
                self.paint(e, m, &look, alpha, items, cur);
            }
        }
    }

    /// The letters' outlines as thin quads (hollow gear digits).
    fn outline(&self, r: &Run, s: &Style, m: &M, look: &Look, alpha: f32, out: &mut Vec<Draw>) {
        let color = [s.stroke.0[0], s.stroke.0[1], s.stroke.0[2], s.stroke.0[3] * alpha];
        let half = s.stroke.1 / 2.0;
        let mut pen = r.x;
        for c in r.text.chars() {
            if let Some(f) = self.page.faces.get(self.page.face_for(s.font, c)) {
                let k = r.size / f.font.units_per_em().unwrap_or(1000.0);
                let at = |p: ab_glyph::Point| (pen + p.x * k, r.y - p.y * k);
                let curves = f.font.outline(f.font.glyph_id(c)).map_or(Vec::new(), |o| o.curves);
                for q in curves {
                    use ab_glyph::OutlineCurve::*;
                    let p: Poly = match q {
                        Line(a, b) => vec![at(a), at(b)],
                        Quad(a, b, c) => (0..=6).map(|i| { let t = i as f32 / 6.0; let (a, b, c) = (at(a), at(b), at(c)); let u = 1.0 - t;
                            (u * u * a.0 + 2.0 * u * t * b.0 + t * t * c.0, u * u * a.1 + 2.0 * u * t * b.1 + t * t * c.1) }).collect(),
                        Cubic(a, b, c, d) => (0..=8).map(|i| { let t = i as f32 / 8.0; let (a, b, c, d) = (at(a), at(b), at(c), at(d)); let u = 1.0 - t;
                            let f = |a: f32, b: f32, c: f32, d: f32| u * u * u * a + 3.0 * u * u * t * b + 3.0 * u * t * t * c + t * t * t * d;
                            (f(a.0, b.0, c.0, d.0), f(a.1, b.1, c.1, d.1)) }).collect(),
                    };
                    for w in p.windows(2) {
                        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
                        let l = dx.hypot(dy);
                        if l > 1e-3 {
                            // a little longer than the piece: closes the corners
                            let (ux, uy) = (dx / l * half, dy / l * half);
                            let (e0, e1) = ((w[0].0 - ux, w[0].1 - uy), (w[1].0 + ux, w[1].1 + uy));
                            out.push(Draw::Shape(Box::new(Shape { m: *m, pts: vec![(e0.0 - uy, e0.1 + ux), (e1.0 - uy, e1.1 + ux), (e1.0 + uy, e1.1 - ux), (e0.0 + uy, e0.1 - ux)],
                                img: None, uv: (0.0, 0.0, 0.0, 0.0), repeat: false, grad: None, color, look: look.clone() })));
                        }
                    }
                }
            }
            pen += self.page.advance(s.font, c) * r.size + s.spacing * r.size / s.size.max(1e-3);
        }
    }

    fn svg(&self, i: El, m: &M, look: &Look, alpha: f32, up: (Option<[f32; 4]>, Option<([f32; 4], f32)>), out: &mut Vec<Draw>) {
        for &e in &self.d.n(i).children {
            if !self.shown(e) || is_text(self.d, e) {
                continue;
            }
            let c = self.css(e);
            let f = |k: &str| self.d.attr(e, k).and_then(|x| x.parse::<f32>().ok()).unwrap_or(0.0);
            let fill = c.fill.or(self.d.attr(e, "fill").and_then(parse_color)).or(up.0);
            let width = self.d.attr(e, "stroke-width").and_then(|x| x.trim_end_matches("px").parse().ok());
            let stroke = c.stroke.or(self.d.attr(e, "stroke").and_then(parse_color).map(|c| (c, width.unwrap_or(1.0)))).or(up.1);
            let p = match self.d.n(e).tag.as_str() {
                "path" => {
                    let mut all = path_points(self.d.attr(e, "d").unwrap_or(""));
                    if all.is_empty() { continue; }
                    all.swap_remove(0)
                }
                "rect" => rect(f("x"), f("y"), f("x") + f("width"), f("y") + f("height")),
                "polygon" => path_points(&format!("M{}", self.d.attr(e, "points").unwrap_or(""))).pop().unwrap_or_default(),
                "circle" => ellipse(f("cx"), f("cy"), f("r"), f("r")),
                _ => {
                    self.svg(e, m, look, alpha * c.opacity, (fill, stroke), out);
                    continue;
                }
            };
            let mut push = |pts: Poly, k: [f32; 4]| if k[3] > 0.0 {
                out.push(Draw::Shape(Box::new(Shape { m: *m, pts, img: None, uv: (0.0, 0.0, 0.0, 0.0), repeat: false, grad: None,
                    color: [k[0], k[1], k[2], k[3] * alpha * c.opacity], look: look.clone() })));
            };
            let k = fill.unwrap_or([0.0, 0.0, 0.0, 1.0]);
            if k[3] > 0.0 {
                for q in convex(&p) {
                    push(q, k);
                }
            }
            if let Some((k, w)) = stroke {
                for s in 0..p.len() {
                    let (a, b) = (p[s], p[(s + 1) % p.len()]);
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let l = dx.hypot(dy);
                    if l > 1e-3 {
                        let (nx, ny) = (-dy / l * w / 2.0, dx / l * w / 2.0);
                        push(vec![(a.0 + nx, a.1 + ny), (b.0 + nx, b.1 + ny), (b.0 - nx, b.1 - ny), (a.0 - nx, a.1 - ny)], k);
                    }
                }
            }
        }
    }
}

/// One layer of a stacking context: drawn by z, positioned ones after the
/// flow at the same z.
struct Item {
    z: i32,
    late: bool,
    draws: Vec<Draw>,
}

fn flatten(mut v: Vec<Item>) -> Vec<Draw> {
    v.sort_by_key(|i| (i.z, i.late));
    v.into_iter().flat_map(|i| i.draws).collect()
}

fn rect(x0: f32, y0: f32, x1: f32, y1: f32) -> Poly {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

const CORNER: usize = 7;

/// The outline of a rounded box, CORNER points per corner from the top left.
fn corners(x: f32, y: f32, w: f32, h: f32, r: [f32; 4]) -> Poly {
    let most = w.min(h).max(0.0) / 2.0;
    let mut o = Vec::with_capacity(4 * CORNER);
    for (k, (cx, cy, sx, sy)) in [(x, y, 1.0, 1.0), (x + w, y, -1.0, 1.0), (x + w, y + h, -1.0, -1.0), (x, y + h, 1.0, -1.0)].into_iter().enumerate() {
        let r = r[k].clamp(0.0, most);
        for s in 0..CORNER {
            let a = (s as f32 / (CORNER - 1) as f32 + k as f32) * std::f32::consts::FRAC_PI_2;
            // from the corner's centre, clockwise from the left
            o.push((cx + sx * r - r * a.cos(), cy + sy * r - r * a.sin()));
        }
    }
    o
}

fn rounded(x: f32, y: f32, w: f32, h: f32, r: [f32; 4]) -> Poly {
    if r.iter().all(|r| *r <= 0.0) { rect(x, y, x + w, y + h) } else { corners(x, y, w, h, r) }
}

fn ellipse(x: f32, y: f32, rx: f32, ry: f32) -> Poly {
    (0..64).map(|i| { let (s, c) = (i as f32 / 64.0 * std::f32::consts::TAU).sin_cos(); (x + rx * c, y + ry * s) }).collect()
}

/// The wedge the engine's radial wipe leaves: degrees from the top, clockwise.
fn pie(x: f32, y: f32, r: f32, a: f32, z: f32) -> Poly {
    let d = (z - a).clamp(0.0, 360.0);
    if d >= 359.99 {
        return ellipse(x, y, r, r);
    }
    let n = (d / 4.0).ceil().max(1.0) as usize;
    let mut p: Poly = (0..=n).map(|k| { let (s, c) = (a + d * k as f32 / n as f32).to_radians().sin_cos(); (x + r * s, y - r * c) }).collect();
    p.push((x, y));
    p
}

fn cross(a: (f32, f32), b: (f32, f32), c: (f32, f32)) -> f32 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn area(p: &[(f32, f32)]) -> f32 {
    (0..p.len()).map(|i| { let (a, b) = (p[i], p[(i + 1) % p.len()]); a.0 * b.1 - b.0 * a.1 }).sum::<f32>() / 2.0
}

/// A polygon as convex ones (clockwise on the page).
pub fn convex(p: &[(f32, f32)]) -> Vec<Poly> {
    let mut p: Poly = p.to_vec();
    p.dedup();
    if p.len() > 1 && p[0] == p[p.len() - 1] {
        p.pop();
    }
    let a = area(&p);
    if p.len() < 3 || a.abs() < 1e-4 {
        return Vec::new();
    }
    if a < 0.0 {
        p.reverse();
    }
    let n = p.len();
    let eps = -1e-3 * a.abs().sqrt();
    if (0..n).all(|i| cross(p[i], p[(i + 1) % n], p[(i + 2) % n]) >= eps) {
        return vec![p];
    }
    // a wedge: every triangle from one corner points the same way
    for hub in [n - 1, 0] {
        let at = |k: usize| p[(hub + k) % n];
        if (1..n - 1).all(|k| cross(at(0), at(k), at(k + 1)) >= eps) {
            let (mut out, mut from) = (Vec::new(), 1);
            while from < n - 1 {
                let mut to = from + 1;
                // as many as still make a convex piece
                while to + 1 < n && cross(at(0), at(from), at(to + 1)) > 0.0 && cross(at(to - 1), at(to), at(to + 1)) >= eps {
                    to += 1;
                }
                let mut q = vec![at(0)];
                q.extend((from..=to).map(at));
                out.push(q);
                from = to;
            }
            return out;
        }
    }
    let mut out = Vec::new();
    while p.len() > 3 {
        let n = p.len();
        let ear = (0..n).find(|&i| {
            let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
            cross(a, b, c) > 0.0 && !p.iter().any(|&q| q != a && q != b && q != c && cross(a, b, q) >= 0.0 && cross(b, c, q) >= 0.0 && cross(c, a, q) >= 0.0)
        });
        let Some(i) = ear else { break };
        out.push(vec![p[(i + n - 1) % n], p[i], p[(i + 1) % n]]);
        p.remove(i);
    }
    out.push(p);
    out
}

/// The part of convex `p` inside convex `c`.
pub fn cut(p: &[(f32, f32)], c: &[(f32, f32)]) -> Poly {
    let sign = if area(c) < 0.0 { -1.0 } else { 1.0 };
    let mut p = p.to_vec();
    for i in 0..c.len() {
        let (a, b) = (c[i], c[(i + 1) % c.len()]);
        if a == b {
            continue;
        }
        let side = |q: (f32, f32)| cross(a, b, q) * sign;
        let mut o = Vec::with_capacity(p.len() + 1);
        for k in 0..p.len() {
            let (q, r) = (p[k], p[(k + 1) % p.len()]);
            let (sq, sr) = (side(q), side(r));
            if sq >= 0.0 {
                o.push(q);
            }
            if (sq > 0.0 && sr < 0.0) || (sq < 0.0 && sr > 0.0) {
                let t = sq / (sq - sr);
                o.push((q.0 + (r.0 - q.0) * t, q.1 + (r.1 - q.1) * t));
            }
        }
        p = o;
        if p.len() < 3 {
            return Vec::new();
        }
    }
    p
}

/// Lay `d` out and list what it shows.
pub fn draw_list(page: &Page, d: &Dom, css: &mut dyn FnMut(El) -> Rc<Css>) -> Vec<Draw> {
    let mut l = Lay { page, d, b: Vec::new(), pend: Vec::new() };
    l.b.resize_with(d.nodes.len(), Default::default);
    let (font, lean) = page.face("", 400, false);
    let st = Rc::new(Style {
        color: [0.0, 0.0, 0.0, 1.0], size: 16.0, family: Rc::from(""), weight: 400, italic: false, font, lean, spacing: 0.0,
        line: None, align: 0, wrap: true, keep: false, visible: true, shadow: None, stroke: ([0.0; 4], 0.0),
    });
    l.prep(d.body, &st, css);
    if !l.shown(d.body) {
        return Vec::new();
    }
    let (w, h) = (page.width as f32, page.height as f32);
    // the body fills the screen, however little is in it
    let c = l.css(d.body);
    l.size(d.body, w, Some(h), c.w.is_none().then_some(w), c.h.is_none().then_some(h), false);
    l.shift(d.body, w, h);
    let mut items = vec![Item { z: 0, late: false, draws: Vec::new() }];
    let look = Look { filter: (1.0, 1.0, 0.0), ..Default::default() };
    l.paint(d.body, &ID, &look, 1.0, &mut items, 0);
    flatten(items)
}

/// (ascent, descent, line gap) of a font file, per font size, as Windows
/// reads them (OS/2's win values, or its typo ones when the font says so).
/// The pages are laid out for these: by hhea the S2000's speed stood out of
/// its box and the readouts beside baked labels a few px too high.
pub fn face_metrics(b: &[u8]) -> Option<(f32, f32, f32)> {
    let u16_ = |o: usize| Some(u16::from_be_bytes(b.get(o..o + 2)?.try_into().ok()?));
    let i16_ = |o: usize| Some(u16_(o)? as i16 as f32);
    let table = |t: &[u8; 4]| (0..u16_(4)? as usize).map(|k| 12 + k * 16).find(|&r| b.get(r..r + 4) == Some(t))
        .and_then(|r| Some(u32::from_be_bytes(b.get(r + 8..r + 12)?.try_into().ok()?) as usize));
    let u = u16_(table(b"head")? + 18)? as f32;
    let h = table(b"hhea")?;
    let (a, d, g) = (i16_(h + 4)?, -i16_(h + 6)?, i16_(h + 8)?);
    let r = match table(b"OS/2") {
        Some(o) if u16_(o + 62)? & 128 != 0 => (i16_(o + 68)?, -i16_(o + 70)?, i16_(o + 72)?),
        Some(o) if u16_(o + 74)? > 0 => {
            let (wa, wd) = (u16_(o + 74)? as f32, u16_(o + 76)? as f32);
            (wa, wd, (g - ((wa + wd) - (a + d))).max(0.0))
        }
        _ => (a, d, g),
    };
    Some((r.0 / u, r.1 / u, r.2 / u))
}

pub fn face_advance(f: &ab_glyph::FontVec, c: char) -> f32 {
    f.h_advance_unscaled(f.glyph_id(c)) / f.units_per_em().unwrap_or(1000.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wedges_and_clips() {
        // a pie of 270 degrees is no convex shape; its pieces are and cover it
        let p = pie(0.0, 0.0, 10.0, -180.0, 90.0);
        let c = convex(&p);
        assert!(c.len() >= 2, "{}", c.len());
        let a: f32 = c.iter().map(|p| area(p).abs()).sum();
        assert!((a - 0.75 * std::f32::consts::PI * 100.0).abs() < 1.0, "{a}");
        // cut by a square over its missing quarter: nothing (it runs from the
        // bottom clockwise to the right, so the bottom right is open)
        let q = rect(0.5, 0.5, 5.0, 5.0);
        let left: f32 = c.iter().map(|p| area(&cut(&q, p)).abs()).sum();
        assert!(left < 0.01, "{left}");
        let q = rect(-5.0, -5.0, -0.5, -0.5);
        let left: f32 = c.iter().map(|p| area(&cut(&q, p)).abs()).sum();
        assert!((left - 20.25).abs() < 0.1, "{left}");
    }
}
