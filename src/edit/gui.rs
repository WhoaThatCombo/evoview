//! The panels' parts: buttons, fields, lists, drawn with hud.rs in pixels
//! and answering the mouse as they are drawn.

use crate::hud::{theme as t, Hud, Weight};

/// What the mouse and the keyboard did since the last frame.
#[derive(Default, Clone)]
pub struct Input {
    pub m: [f32; 2],
    pub left: bool,
    pub right: bool,
    pub middle: bool,
    /// pressed, let go since the last frame
    pub click: bool,
    pub up: bool,
    pub rclick: bool,
    pub rup: bool,
    pub double: bool,
    pub wheel: f32,
    pub ctrl: bool,
    pub shift: bool,
    pub alt: bool,
    /// letters typed
    pub text: String,
    /// keys pressed, by winit's name
    pub keys: Vec<winit::keyboard::KeyCode>,
}

/// A field being typed into.
#[derive(Clone)]
pub struct Typing {
    pub id: String,
    pub text: String,
    /// the next letter takes the place of all of it
    pub fresh: bool,
}

/// What stays from frame to frame.
#[derive(Default)]
pub struct Keep {
    pub typing: Option<Typing>,
    /// a number being dragged: the field, its value and the mouse then
    pub drag: Option<(String, f32, f32, bool)>,
    pub scroll: std::collections::HashMap<&'static str, f32>,
    /// opened (or closed) sections
    pub open: std::collections::HashSet<String>,
    /// what the mouse rests on, and for how long
    pub rest: (String, f32),
    pub tip: Option<(String, [f32; 2])>,
}

pub struct Gui<'a> {
    pub h: &'a mut Hud,
    pub i: &'a Input,
    pub k: &'a mut Keep,
    /// pixels a unit
    pub s: f32,
    pub w: f32,
    pub hh: f32,
    pub dt: f32,
    /// where panels are: the mouse there is not on the map
    pub panels: Vec<[f32; 4]>,
    /// an open list or dialog over everything: the rest does not answer
    pub blocked: bool,
}

pub type C = [f32; 4];

impl Gui<'_> {
    pub fn over(&self, r: [f32; 4]) -> bool {
        let m = self.i.m;
        !self.blocked && m[0] >= r[0] && m[0] < r[0] + r[2] && m[1] >= r[1] && m[1] < r[1] + r[3]
    }

    pub fn rect(&mut self, r: [f32; 4], c: C) {
        let (w, h) = (self.w, self.hh);
        self.h.rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, c);
    }

    pub fn round(&mut self, r: [f32; 4], rad: f32, c: C) {
        let (w, h) = (self.w, self.hh);
        self.h.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, rad * self.s, c);
    }

    pub fn panel(&mut self, r: [f32; 4], rad: f32) {
        let (w, h) = (self.w, self.hh);
        self.h.panel(r[0] / w, r[1] / h, r[2] / w, r[3] / h, rad * self.s, t::hex(0x1c2027, 0.965), t::line(0.9));
        self.panels.push(r);
    }

    /// `px`: the letters' size in units. Returns the width in pixels.
    pub fn text(&mut self, s: &str, x: f32, y: f32, px: f32, wt: Weight, c: C) -> f32 {
        let (w, h) = (self.w, self.hh);
        self.h.label(s, x / w, y / h, px * self.s / h, wt, c) * w
    }

    pub fn text_w(&mut self, s: &str, px: f32, wt: Weight) -> f32 {
        let (w, h) = (self.w, self.hh);
        self.h.label_w(s, px * self.s / h, wt) * w
    }

    /// Text in the middle of a height, cut to a width.
    pub fn line(&mut self, s: &str, r: [f32; 4], px: f32, wt: Weight, c: C) -> f32 {
        let y = r[1] + (r[3] - px * self.s * 1.33) * 0.5;
        if self.text_w(s, px, wt) <= r[2] {
            return self.text(s, r[0], y, px, wt, c);
        }
        let mut t: String = s.into();
        while !t.is_empty() && self.text_w(&format!("{t}…"), px, wt) > r[2] {
            t.pop();
        }
        self.text(&format!("{t}…"), r[0], y, px, wt, c)
    }

    pub fn right_text(&mut self, s: &str, r: [f32; 4], px: f32, wt: Weight, c: C) {
        let w = self.text_w(s, px, wt);
        self.line(s, [r[0] + (r[2] - w).max(0.0), r[1], r[2], r[3]], px, wt, c);
    }

    pub fn centre(&mut self, s: &str, r: [f32; 4], px: f32, wt: Weight, c: C) {
        let w = self.text_w(s, px, wt).min(r[2]);
        self.line(s, [r[0] + (r[2] - w) * 0.5, r[1], r[2], r[3]], px, wt, c);
    }

    /// Text over several lines; returns the height used.
    pub fn wrap(&mut self, s: &str, x: f32, y: f32, w: f32, px: f32, c: C) -> f32 {
        let lh = px * self.s * 1.36;
        let (mut cur, mut at) = (String::new(), y);
        for word in s.split_whitespace() {
            let next = if cur.is_empty() { word.to_string() } else { format!("{cur} {word}") };
            if !cur.is_empty() && self.text_w(&next, px, Weight::Regular) > w {
                self.text(&cur, x, at, px, Weight::Regular, c);
                at += lh;
                cur = word.into();
            } else {
                cur = next;
            }
        }
        if !cur.is_empty() {
            self.text(&cur, x, at, px, Weight::Regular, c);
            at += lh;
        }
        at - y
    }

    /// A picture in the middle of `r`. The two the font lacks are drawn.
    pub fn icon(&mut self, ch: char, r: [f32; 4], px: f32, c: C) {
        let s = self.s * px;
        let (cx, cy) = (r[0] + r[2] * 0.5, r[1] + r[3] * 0.5);
        let (w, h) = (self.w, self.hh);
        let mut tri = |p: [(f32, f32); 3]| self.h.tri(p.map(|(x, y)| ((cx + x * s) / w, (cy + y * s) / h)), c);
        match ch {
            // hills
            '\u{1}' => {
                tri([(-0.55, 0.38), (-0.12, -0.3), (0.22, 0.38)]);
                tri([(0.0, 0.38), (0.28, -0.06), (0.58, 0.38)]);
            }
            // a road going away
            '\u{2}' => {
                for m in [-1.0, 1.0] {
                    tri([(0.5 * m, 0.42), (0.14 * m, -0.42), (0.06 * m, -0.42)]);
                    tri([(0.5 * m, 0.42), (0.06 * m, -0.42), (0.34 * m, 0.42)]);
                }
                for (a, b, k) in [(-0.42, -0.24, 0.02), (-0.12, 0.08, 0.035), (0.2, 0.42, 0.05)] {
                    tri([(-k, a), (k, a), (k, b)]);
                    tri([(-k, a), (k, b), (-k, b)]);
                }
            }
            _ => {
                let t = ch.to_string();
                let tw = self.text_w(&t, px, Weight::Icon);
                self.text(&t, (cx - tw * 0.5).round(), (cy - s * 0.5).round(), px, Weight::Icon, c);
            }
        }
    }

    /// The mouse on `r` for a while shows `t` beside it.
    pub fn tip(&mut self, r: [f32; 4], t: &str) {
        if self.over(r) && !t.is_empty() {
            if self.k.rest.0 == t {
                self.k.rest.1 += self.dt;
            } else {
                self.k.rest = (t.into(), 0.0);
            }
            if self.k.rest.1 > 0.45 {
                self.k.tip = Some((t.into(), [r[0], r[1] + r[3]]));
            }
        }
    }

    /// A button; `on`: lit. True when clicked.
    pub fn button(&mut self, r: [f32; 4], label: &str, icon: Option<char>, on: bool) -> bool {
        let over = self.over(r);
        let bg = if on { t::accent(0.95) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) };
        self.round(r, 5.0, bg);
        let c = if on { [1.0; 4] } else { t::fg(1.0) };
        let mut x = r[0] + 8.0 * self.s;
        if label.is_empty() {
            if let Some(i) = icon {
                self.icon(i, r, 14.0, c);
            }
        } else {
            let (iw, tw) = (if icon.is_some() { 21.0 * self.s } else { 0.0 }, self.text_w(label, 12.5, Weight::Semibold));
            x = (r[0] + (r[2] - iw - tw) * 0.5).max(x);
            if let Some(i) = icon {
                self.icon(i, [x, r[1], 15.0 * self.s, r[3]], 13.5, c);
            }
            self.line(label, [x + iw, r[1], r[0] + r[2] - x - iw - 3.0 * self.s, r[3]], 12.5, Weight::Semibold, c);
        }
        over && self.i.click
    }

    /// A button with a colour of its own (Test, Build).
    pub fn big_button(&mut self, r: [f32; 4], label: &str, icon: char, c: C) -> bool {
        let over = self.over(r);
        self.round(r, 6.0, if over { [c[0] * 1.25, c[1] * 1.25, c[2] * 1.25, c[3]] } else { c });
        let tw = self.text_w(label, 13.5, Weight::Semibold);
        let x = r[0] + (r[2] - tw - 22.0 * self.s) * 0.5;
        self.icon(icon, [x, r[1], 14.0 * self.s, r[3]], 13.0, [1.0; 4]);
        self.line(label, [x + 22.0 * self.s, r[1], r[2], r[3]], 13.5, Weight::Semibold, [1.0; 4]);
        over && self.i.click
    }

    /// A switch with its name; the new value when clicked.
    pub fn switch(&mut self, r: [f32; 4], name: &str, v: bool) -> Option<bool> {
        let s = self.s;
        self.line(name, [r[0], r[1], r[2] - 44.0 * s, r[3]], 12.5, Weight::Regular, t::label(1.0));
        let b = [r[0] + r[2] - 34.0 * s, r[1] + (r[3] - 18.0 * s) * 0.5, 34.0 * s, 18.0 * s];
        let over = self.over(r);
        self.round(b, 9.0, if v { t::ok(1.0) } else if over { t::hex(0x4a5362, 1.0) } else { t::hex(0x3a414d, 1.0) });
        let k = [b[0] + if v { 18.0 * s } else { 2.0 * s }, b[1] + 2.0 * s, 14.0 * s, 14.0 * s];
        self.round(k, 7.0, [0.95, 0.95, 0.95, 1.0]);
        (over && self.i.click).then_some(!v)
    }

    /// A field typed into: true while `id` is, its text so far.
    fn typed(&mut self, id: &str) -> Option<String> {
        self.k.typing.as_ref().filter(|t| t.id == id).map(|t| t.text.clone())
    }

    /// Ends typing: what was typed, when it was this field.
    fn done(&mut self, id: &str, r: [f32; 4]) -> Option<String> {
        use winit::keyboard::KeyCode as K;
        let t = self.k.typing.as_ref().filter(|t| t.id == id)?;
        let enter = self.i.keys.iter().any(|k| matches!(k, K::Enter | K::NumpadEnter | K::Tab));
        let away = self.i.click && !self.over(r);
        if enter || away {
            let t = t.text.clone();
            self.k.typing = None;
            return Some(t);
        }
        None
    }

    fn well(&mut self, r: [f32; 4], on: bool) {
        let over = self.over(r);
        self.round(r, 4.0, if on { t::accent(0.9) } else if over { t::hex(0x4a5362, 1.0) } else { t::hex(0x353c48, 1.0) });
        let p = 1.0f32.max(self.s.round());
        self.round([r[0] + p, r[1] + p, r[2] - 2.0 * p, r[3] - 2.0 * p], 3.0, t::hex(0x14171c, 1.0));
    }

    /// Words to type. The text when it was finished.
    pub fn field(&mut self, r: [f32; 4], id: &str, v: &str, ghost: &str) -> Option<String> {
        let now = self.typed(id);
        self.well(r, now.is_some());
        let s = self.s;
        let inner = [r[0] + 7.0 * s, r[1], r[2] - 12.0 * s, r[3]];
        match &now {
            Some(t) => {
                let fresh = self.k.typing.as_ref().is_some_and(|k| k.fresh);
                let tw = self.text_w(t, 12.5, Weight::Regular).min(inner[2]);
                if fresh && !t.is_empty() {
                    self.rect([inner[0], r[1] + 4.0 * s, tw, r[3] - 8.0 * s], t::accent(0.55));
                }
                self.line(t, inner, 12.5, Weight::Regular, t::fg(1.0));
                self.rect([inner[0] + tw + 1.0, r[1] + 5.0 * s, s.max(1.0), r[3] - 10.0 * s], t::fg(1.0));
            }
            None if v.is_empty() => {
                self.line(ghost, inner, 12.5, Weight::Regular, t::dim2(1.0));
            }
            None => {
                self.line(v, inner, 12.5, Weight::Regular, t::fg(1.0));
            }
        }
        let out = self.done(id, r);
        if self.over(r) && self.i.click && now.is_none() {
            self.k.typing = Some(Typing { id: id.into(), text: v.into(), fresh: true });
        }
        out
    }

    /// A number with its name: dragged sideways, or clicked and typed.
    /// (the value, whether it is final)
    #[allow(clippy::too_many_arguments)]
    pub fn number(&mut self, r: [f32; 4], id: &str, name: &str, v: f32, lo: f32, hi: f32, step: f32, unit: &str) -> Option<(f32, bool)> {
        let s = self.s;
        let fw = if name.is_empty() { r[2] } else { (r[2] * 0.46).min(120.0 * s) };
        self.line(name, [r[0], r[1], r[2] - fw - 6.0 * s, r[3]], 12.5, Weight::Regular, t::label(1.0));
        let b = [r[0] + r[2] - fw, r[1], fw, r[3]];
        let digits = if step >= 1.0 { 0 } else if step >= 0.1 { 1 } else { 2 };
        let show = format!("{v:.digits$}");
        if self.typed(id).is_some() {
            let out = self.field(b, id, &show, "");
            let t = out?.replace(',', ".");
            return t.trim().trim_end_matches(unit).trim().parse::<f32>().ok().filter(|v| v.is_finite()).map(|v| (v.clamp(lo, hi), true));
        }
        let drag = self.k.drag.clone().filter(|d| d.0 == id);
        self.well(b, drag.is_some());
        let part = ((v - lo) / (hi - lo)).clamp(0.0, 1.0);
        if hi - lo < 1000.0 * step && lo.is_finite() {
            let p = s.round().max(1.0);
            self.rect([b[0] + p, b[1] + b[3] - 3.0 * s, (b[2] - 2.0 * p) * part, 2.0 * s], t::hex(0x5b6677, 1.0));
        }
        let uw = if unit.is_empty() { 0.0 } else { self.text_w(unit, 11.0, Weight::Regular) + 5.0 * s };
        self.right_text(&show, [b[0], b[1], b[2] - 7.0 * s - uw, b[3]], 12.5, Weight::Semibold, t::fg(1.0));
        if uw > 0.0 {
            self.right_text(unit, [b[0], b[1], b[2] - 7.0 * s, b[3]], 11.0, Weight::Regular, t::dim(1.0));
        }
        if let Some((_, v0, x0, moved)) = drag {
            let dx = self.i.m[0] - x0;
            if dx.abs() > 3.0 * s || moved {
                self.k.drag = Some((id.into(), v0, x0, true));
                // a wide range goes faster
                let per = step.max((hi - lo).min(2.0e4) / 900.0) * if self.i.shift { 5.0 } else if self.i.alt { 0.2 } else { 1.0 };
                let mut n = v0 + dx / s * per * 0.5;
                n = ((n / step).round() * step).clamp(lo, hi);
                if self.i.up {
                    self.k.drag = None;
                    return Some((n, true));
                }
                return (n != v).then_some((n, false));
            }
            if self.i.up {
                self.k.drag = None;
                self.k.typing = Some(Typing { id: id.into(), text: show, fresh: true });
            }
            return None;
        }
        if self.over(b) {
            if self.i.click {
                self.k.drag = Some((id.into(), v, self.i.m[0], false));
            }
            if self.i.wheel != 0.0 && self.i.ctrl {
                return Some(((v + self.i.wheel.signum() * step).clamp(lo, hi), true));
            }
        }
        None
    }

    /// A slider with its name and value.
    #[allow(clippy::too_many_arguments)]
    pub fn slider(&mut self, r: [f32; 4], id: &str, name: &str, v: f32, lo: f32, hi: f32, show: &str) -> Option<f32> {
        let s = self.s;
        self.line(name, [r[0], r[1], r[2] * 0.6, 17.0 * s], 12.5, Weight::Regular, t::label(1.0));
        self.right_text(show, [r[0], r[1], r[2], 17.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
        let y = r[1] + 25.0 * s;
        // (low values need the room: the scale is a square)
        let part = ((v - lo) / (hi - lo)).clamp(0.0, 1.0).sqrt();
        self.round([r[0], y - 2.0 * s, r[2], 4.0 * s], 2.0, t::hex(0x3a414d, 1.0));
        self.round([r[0], y - 2.0 * s, r[2] * part, 4.0 * s], 2.0, t::accent(1.0));
        let grab = [r[0] - 6.0 * s, r[1] + 16.0 * s, r[2] + 12.0 * s, 18.0 * s];
        let on = self.k.drag.as_ref().is_some_and(|d| d.0 == id);
        let k = if on || self.over(grab) { 7.5 } else { 6.5 };
        self.round([r[0] + r[2] * part - k * s, y - k * s, 2.0 * k * s, 2.0 * k * s], k, [0.95, 0.95, 0.95, 1.0]);
        if self.over(grab) && self.i.click {
            self.k.drag = Some((id.into(), v, 0.0, true));
        }
        if self.k.drag.as_ref().is_some_and(|d| d.0 == id) {
            if self.i.up || !self.i.left {
                self.k.drag = None;
            }
            let p = ((self.i.m[0] - r[0]) / r[2]).clamp(0.0, 1.0);
            return Some(lo + (hi - lo) * p * p);
        }
        None
    }

    /// One of a few, side by side.
    pub fn choice(&mut self, r: [f32; 4], names: &[&str], now: Option<usize>) -> Option<usize> {
        let n = names.len() as f32;
        let g = 3.0 * self.s;
        let w = (r[2] - g * (n - 1.0)) / n;
        let mut out = None;
        for (i, t) in names.iter().enumerate() {
            if self.button([r[0] + i as f32 * (w + g), r[1], w, r[3]], t, None, now == Some(i)) {
                out = Some(i);
            }
        }
        out
    }

    /// A small title.
    pub fn title(&mut self, x: f32, y: f32, s: &str) {
        self.text(&s.to_uppercase(), x, y, 10.5, Weight::Semibold, t::dim(1.0));
    }

    /// A key as on the keyboard, then what it does. Returns the width.
    pub fn key(&mut self, x: f32, y: f32, key: &str, what: &str) -> f32 {
        let s = self.s;
        let mut at = x;
        if !key.is_empty() {
            let kw = self.text_w(key, 11.0, Weight::Semibold) + 11.0 * s;
            self.round([at, y - 1.0 * s, kw, 19.0 * s], 4.0, t::hex(0x4a5362, 1.0));
            self.round([at + s, y, kw - 2.0 * s, 16.5 * s], 3.0, t::hex(0x2a303b, 1.0));
            self.centre(key, [at, y - 1.0 * s, kw, 18.0 * s], 11.0, Weight::Semibold, t::fg(1.0));
            at += kw + 6.0 * s;
        }
        at += self.line(what, [at, y - 1.0 * s, 900.0 * s, 19.0 * s], 12.5, Weight::Regular, t::label(1.0));
        at - x
    }
}
