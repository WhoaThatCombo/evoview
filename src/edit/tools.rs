//! The mouse on the map: what is under it, picking, dragging, putting
//! things down, drawing roads and shaping the ground, and the lines and
//! handles that show it.

use super::gpu::Draw3;
use super::kinds::{self, Shape};
use super::library::place;
use super::mesh::rgb;
use super::ops::{crossings, flat};
use super::project::{as_vec, dir_of, right_of, yaw_of, Node, Object, State};
use super::roads::{self, Curve};
use super::terrain::{Brush, Stroke};
use super::things::{self, Body};
use super::view::Editor;
use super::world::{Hit, On};
use super::{Sel, Tool};
use glam::{Mat4, Vec2, Vec3};
use std::sync::Arc;

type C = [f32; 4];

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Axis {
    X,
    Z,
    Up,
    Turn,
}

pub enum Drag {
    Look,
    Pan,
    /// a box over things to pick
    Box([f32; 2]),
    /// a press on something: a move once the mouse has gone far enough
    Items { from: State, at: Vec3, level: f32, moved: bool },
    Handle { axis: Axis, from: State, c: Vec3, start: f32 },
    /// pressed to put something down: held, it turns
    Put { at: Vec3, yaw: Option<f32> },
    Stroke { level: f32, done: bool },
    Ramp { a: Vec3 },
}

#[derive(Default)]
pub struct Mouse {
    pub last_click: Option<(std::time::Instant, [f32; 2])>,
    pub over_ui: bool,
    /// the ground under the mouse
    pub at: Option<Hit>,
    pub hover: Option<Sel>,
    pub handle: Option<Axis>,
    pub drag: Option<Drag>,
    pub down: [f32; 2],
    last: [f32; 2],
    /// what would be put down here
    pub ghosts: Vec<(Body, Mat4, [f32; 4])>,
}

/// A thing the base track has of its own, as something under the mouse.
fn own_sel(i: usize) -> Sel {
    Sel::Object(format!("\u{1}{i}"))
}

/// One of the track's things (scenery.rs), not yet the map's.
pub fn scene_no(s: &Sel) -> Option<usize> {
    s.id().strip_prefix('\u{2}')?.parse().ok()
}

pub fn own_no(s: &Sel) -> Option<usize> {
    s.id().strip_prefix('\u{1}')?.parse().ok()
}

/// A colour for lines: the kind's own, brighter.
pub fn colour(h: u32, a: f32) -> C {
    let c = rgb(h);
    [c[0], c[1], c[2], a]
}

const PICKED: C = [1.0, 0.36, 0.05, 1.0];
const HOT: C = [1.0, 0.85, 0.45, 1.0];
const WHITE: C = [1.0, 1.0, 1.0, 0.9];

/// A flyover's views: (from, to, degrees, seconds).
pub fn flight(o: &Object) -> Vec<(Vec3, Vec3, f32, f32)> {
    o.x.get("keys").and_then(|k| k.as_array()).map_or(Vec::new(), |a| a.iter().filter_map(|k| {
        let f = |n: &str, d: f64| k.get(n).and_then(|v| v.as_f64()).unwrap_or(d) as f32;
        Some((as_vec(k.get("pos")?)?, as_vec(k.get("look")?)?, f("fov", 50.0), f("t", 0.0)))
    }).collect())
}

/// Where the camera of a flyover is after `t` seconds.
pub fn flight_at(k: &[(Vec3, Vec3, f32, f32)], t: f32) -> (Vec3, Vec3, f32) {
    let n = k.len();
    let i = k.partition_point(|x| x.3 <= t).clamp(1, n - 1) - 1;
    let u = ((t - k[i].3) / (k[i + 1].3 - k[i].3).max(1e-3)).clamp(0.0, 1.0);
    let g = |j: i64| &k[j.clamp(0, n as i64 - 1) as usize];
    let i = i as i64;
    let (a, b, c, d) = (g(i - 1), g(i), g(i + 1), g(i + 2));
    let cr = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| b + 0.5 * u * (c - a + u * (2.0 * a - 5.0 * b + 4.0 * c - d + u * (3.0 * (b - c) + d - a)));
    (cr(a.0, b.0, c.0, d.0), cr(a.1, b.1, c.1, d.1), b.2 + (c.2 - b.2) * u)
}

fn plane(o: Vec3, d: Vec3, y: f32) -> Option<Vec3> {
    let t = (y - o.y) / d.y;
    (d.y.abs() > 0.02 && t > 0.0 && t < 6000.0).then(|| o + d * t)
}

fn seg_dist(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let (p, a, b) = (Vec2::from(p), Vec2::from(a), Vec2::from(b));
    let t = ((p - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
    p.distance(a + (b - a) * t)
}

impl Editor {
    fn px(&self) -> f32 {
        super::ui::scale(self.size)
    }

    fn hidden(&self, o: &Object) -> bool {
        self.ui.hidden.contains(kinds::kind(&o.kind).group)
    }

    /// What the mouse is on.
    fn under(&self) -> Option<Sel> {
        let (o, d) = self.mouse_ray();
        let m = self.inp.m;
        let px = self.px();
        let far = self.t.at.map_or(f32::MAX, |h| h.p.distance(o));
        let near = |p: Vec3, r: f32| self.on_screen(p).map(|s| (s[0] - m[0]).hypot(s[1] - m[1])).filter(|q| *q < r * px);
        // points of what is picked, and of roads while one is worked on
        let mut best: Option<(f32, Sel)> = None;
        let mut take = |d: f32, s: Sel| if best.as_ref().map_or(true, |b| d < b.0) { best = Some((d, s)) };
        for id in self.c.sel.iter().map(|s| s.id()).collect::<std::collections::BTreeSet<_>>() {
            if let Some(x) = self.c.s.object(id) {
                for (i, p) in x.points().into_iter().enumerate() {
                    if let Some(q) = near(p, 11.0) {
                        take(q, Sel::Point(id.into(), i));
                    }
                }
            }
        }
        for r in self.c.s.roads.iter().filter(|r| self.c.tool == Tool::Road || self.c.sel.iter().any(|s| s.id() == r.id)) {
            for (i, n) in r.nodes.iter().enumerate() {
                if let Some(q) = near(n.pos, 12.0) {
                    take(q, Sel::Node(r.id.clone(), i));
                }
            }
        }
        if let Some(b) = best {
            return Some(b.1);
        }
        // things: the nearest shape the ray goes through, not behind a hill
        let mut hit: Option<(f32, Sel)> = None;
        for x in self.c.s.objects.iter().filter(|x| !self.hidden(x)) {
            let mut take = |t: f32| if t < far * 1.02 + 2.0 && hit.as_ref().map_or(true, |h| t < h.0) { hit = Some((t, Sel::Object(x.id.clone()))) };
            for i in self.things.of(&x.id) {
                let r = match i.body {
                    Body::Asset(a) => self.c.lib.assets.get(a as usize).map_or(1.0, |a| a.size.length()),
                    Body::Car => 2.6,
                    Body::Figure(k) => { let (a, b) = self.figs.size(k); a.abs().max(b.abs()).length() }
                    _ => 1.8,
                } * i.at.x_axis.truncate().length();
                let c = i.at.w_axis.truncate() + Vec3::Y * if r > 2.0 { 0.0 } else { 0.5 };
                let along = (c - o).dot(d);
                if along < -r || (o + d * along).distance_squared(c) > r * r {
                    continue;
                }
                let (lo, hi) = match i.body {
                    Body::Asset(a) => self.c.lib.assets.get(a as usize).map_or((Vec3::ZERO, Vec3::ZERO), |a| (a.lo, a.hi)),
                    Body::Car => (Vec3::new(-1.0, 0.0, -2.3), Vec3::new(1.0, 1.4, 2.3)),
                    Body::Person => (Vec3::new(-0.4, 0.0, -0.4), Vec3::new(0.4, 1.8, 0.4)),
                    Body::Figure(k) => self.figs.size(k),
                    Body::Camera | Body::Bulb => (Vec3::splat(-0.45), Vec3::splat(0.45)),
                };
                if let Some(t) = ray_box(&i.at, o, d, lo - 0.1, hi + 0.1) {
                    take(t);
                }
            }
            if x.kind == "scenery" {
                if let (Some(at), Some((lo, hi))) = (self.scenery.now(x), self.scenery.size(x.s("mesh"))) {
                    if let Some(t) = ray_box(&at, o, d, lo - 0.1, hi + 0.1) {
                        take(t);
                    }
                }
            }
            let k = kinds::kind(&x.kind);
            if matches!(k.shape, Shape::Point | Shape::Camera | Shape::Flight | Shape::Car) && near(x.pos, 13.0).is_some() {
                take(x.pos.distance(o));
            }
        }
        if let Some(h) = hit {
            return Some(h.1);
        }
        // lines and outlines
        let mut best: Option<(f32, Sel)> = None;
        for x in self.c.s.objects.iter().filter(|x| !self.hidden(x)) {
            for (p, closed) in outlines(x) {
                let s: Vec<Option<[f32; 2]>> = p.iter().map(|p| self.on_screen(*p)).collect();
                for i in 0..if closed { s.len() } else { s.len().saturating_sub(1) } {
                    if let (Some(a), Some(b)) = (s[i], s[(i + 1) % s.len()]) {
                        let q = seg_dist(m, a, b);
                        if q < 8.0 * px && best.as_ref().map_or(true, |b| q < b.0) {
                            best = Some((q, Sel::Object(x.id.clone())));
                        }
                    }
                }
            }
        }
        // what the base track has of its own
        for (i, w) in self.c.own.iter().enumerate().filter(|(i, _)| self.c.own_left(*i)) {
            for x in &w.objects {
                if let Some(q) = near(x.pos + Vec3::Y * 0.5, 14.0) {
                    if best.as_ref().map_or(true, |b| q < b.0) {
                        best = Some((q, own_sel(i)));
                    }
                }
            }
        }
        if let Some(b) = best {
            return Some(b.1);
        }
        // its trees, barriers, stands
        if self.c.tool == Tool::Select && !self.scenery.list.is_empty() {
            if let Some((i, _)) = self.scenery.hit(o, d, far * 1.02 + 0.5, &self.scenery_gone) {
                return Some(Sel::Object(format!("\u{2}{i}")));
            }
        }
        let g = self.t.at?;
        if let On::Road(i, ..) = g.on {
            return self.c.s.roads.get(i).map(|r| Sel::Road(r.id.clone()));
        }
        // inside an area, the smallest first
        self.c.s.objects.iter().filter(|x| !self.hidden(x) && kinds::kind(&x.kind).shape == Shape::Area)
            .filter_map(|x| { let p = x.list("points"); things::inside(&p, g.p.x, g.p.z).then(|| (things::area(&p), x.id.clone())) })
            .min_by(|a, b| a.0.total_cmp(&b.0)).map(|x| Sel::Object(x.1))
    }

    // ------------------------------------------------------ the handles --

    fn handle_size(&self, c: Vec3) -> f32 {
        self.cam.metres_a_pixel(c, self.size.1 as f32) * 85.0 * self.px()
    }

    /// The handles of what is picked: their middle; whether they turn.
    fn handles(&self) -> Option<Vec3> {
        if self.c.tool != Tool::Select || self.c.sel.is_empty() || matches!(self.t.drag, Some(Drag::Box(_))) {
            return None;
        }
        self.c.middle()
    }

    fn handle_under(&self) -> Option<Axis> {
        let c = self.handles()?;
        let r = self.handle_size(c);
        let m = self.inp.m;
        let px = self.px();
        let s = self.on_screen(c)?;
        for (a, d) in [(Axis::X, Vec3::X), (Axis::Z, Vec3::Z), (Axis::Up, Vec3::Y)] {
            if a == Axis::Up && self.cam.top.is_some() {
                continue;
            }
            // (not in the middle, where the three meet and the thing is)
            if let (Some(p), Some(q)) = (self.on_screen(c + d * r * 0.3), self.on_screen(c + d * r * 1.1)) {
                if (q[0] - s[0]).hypot(q[1] - s[1]) > 14.0 * px && seg_dist(m, p, q) < 8.0 * px {
                    return Some(a);
                }
            }
        }
        let ring: Vec<[f32; 2]> = (0..=40).filter_map(|i| { let (s, k) = (i as f32 / 40.0 * std::f32::consts::TAU).sin_cos(); self.on_screen(c + Vec3::new(k, 0.0, s) * r * 0.78) }).collect();
        ring.windows(2).any(|w| seg_dist(m, w[0], w[1]) < 7.0 * px).then_some(Axis::Turn)
    }

    /// Where a spot of the handles is on the screen (scripts): `x,0.8` along
    /// an arrow, `t,30` on the ring.
    pub fn handle_spot(&self, s: &str) -> Option<[f32; 2]> {
        let c = self.handles()?;
        let r = self.handle_size(c);
        let (a, k) = s.split_once(',')?;
        let k: f32 = k.parse().ok()?;
        self.on_screen(c + match a {
            "x" => Vec3::X * r * k,
            "z" => Vec3::Z * r * k,
            "y" => Vec3::Y * r * k,
            _ => dir_of(k) * r * 0.78,
        })
    }

    /// How far along a handle the mouse is.
    fn along(&self, axis: Axis, c: Vec3) -> f32 {
        let (o, d) = self.mouse_ray();
        match axis {
            Axis::Turn => plane(o, d, c.y).map_or(0.0, |p| yaw_of(p - c)),
            _ => {
                let a = match axis { Axis::X => Vec3::X, Axis::Z => Vec3::Z, _ => Vec3::Y };
                // the closest point of the axis to the ray
                let (w, b) = (c - o, a.dot(d));
                let den = 1.0 - b * b;
                if den < 1e-4 { 0.0 } else { ((b * d.dot(w) - a.dot(w)) / den).clamp(-5000.0, 5000.0) }
            }
        }
    }

    // --------------------------------------------------------- a frame --

    pub fn mouse(&mut self, dt: f32) {
        self.t.ghosts.clear();
        let i = self.inp.clone();
        let (dx, dy) = (i.m[0] - self.t.last[0], i.m[1] - self.t.last[1]);
        self.t.last = i.m;
        let (o, d) = self.mouse_ray();
        let free = !self.t.over_ui && self.ask.is_none() && self.play.is_none() && self.tv.is_none();
        self.t.at = if free || self.t.drag.is_some() { self.c.world.ray(o, d) } else { None };
        // the camera's own buttons
        if free && self.t.drag.is_none() {
            if i.rclick {
                self.t.drag = Some(if self.cam.top.is_some() { Drag::Pan } else { Drag::Look });
                self.t.down = i.m;
            } else if i.middle {
                self.t.drag = Some(Drag::Pan);
                self.t.down = i.m;
            }
        }
        match self.t.drag {
            Some(Drag::Look) => {
                self.cam.yaw -= dx * 0.0036 / self.px();
                self.cam.pitch = (self.cam.pitch - dy * 0.0036 / self.px()).clamp(-1.54, 1.54);
                if i.wheel != 0.0 {
                    self.cam.speed = (self.cam.speed * 1.2f32.powf(i.wheel)).clamp(1.0, 800.0);
                }
                if !i.right {
                    self.t.drag = None;
                    if (i.m[0] - self.t.down[0]).hypot(i.m[1] - self.t.down[1]) < 4.0 {
                        self.right_click();
                    }
                }
            }
            Some(Drag::Pan) => {
                let at = self.c.world.ray(self.cam.eye(), self.cam.fwd()).map_or(60.0, |h| h.p.distance(self.cam.eye()));
                let k = self.cam.metres_a_pixel(self.cam.eye() + self.cam.fwd() * at.min(3000.0), self.size.1 as f32);
                let mv = (self.cam.right() * -dx + self.cam.up() * dy) * k;
                self.cam.pos += if self.cam.top.is_some() { Vec3::new(mv.x, 0.0, mv.z) } else { mv };
                if !i.right && !i.middle {
                    self.t.drag = None;
                    if i.rup && (i.m[0] - self.t.down[0]).hypot(i.m[1] - self.t.down[1]) < 4.0 {
                        self.right_click();
                    }
                }
            }
            _ => {}
        }
        if free && i.wheel != 0.0 && !matches!(self.t.drag, Some(Drag::Look)) {
            self.wheel(i.wheel, d);
        }
        if matches!(self.t.drag, Some(Drag::Look | Drag::Pan)) {
            self.t.hover = None;
            self.t.handle = None;
            return;
        }
        self.t.handle = if free && self.t.drag.is_none() { self.handle_under() } else { self.t.handle.filter(|_| self.t.drag.is_some()) };
        if self.t.drag.is_none() {
            let picks = matches!(self.c.tool, Tool::Select) || (self.c.tool == Tool::Road && self.c.drawing.is_none() && self.c.draft.is_empty());
            self.t.hover = if free && picks && self.t.handle.is_none() { self.under() } else { None };
        }
        if i.click && free {
            self.t.down = i.m;
        }
        match self.c.tool {
            Tool::Select => self.select(free),
            Tool::Place(k) => self.putting(k, free),
            Tool::Brush(b) => self.brush(b, free, dt),
            Tool::Ramp => self.ramp(free),
            Tool::Road => self.road(free),
            Tool::Mark(k) => self.marking(k, free),
            Tool::Piece(k) => self.piecing(k, free),
            Tool::Set(k) => self.setting(k, free),
            Tool::Strew => self.strewing(free),
            Tool::Pits => self.pitting(free),
        }
        if i.up && !matches!(self.t.drag, Some(Drag::Look | Drag::Pan)) {
            self.t.drag = None;
        }
    }

    fn wheel(&mut self, w: f32, d: Vec3) {
        if self.inp.ctrl && matches!(self.c.tool, Tool::Brush(_)) {
            self.c.opts.radius = (self.c.opts.radius * 1.15f32.powf(w)).clamp(2.0, 400.0);
            return;
        }
        if let Some(h) = self.cam.top {
            // in and out at the mouse
            let n = (h * 0.84f32.powf(w)).clamp(20.0, 20_000.0);
            if let Some(a) = self.t.at {
                let to = Vec3::new(a.p.x - self.cam.pos.x, 0.0, a.p.z - self.cam.pos.z);
                self.cam.pos += to * (1.0 - n / h);
            }
            self.cam.top = Some(n);
            return;
        }
        let far = self.t.at.map_or(80.0, |h| h.p.distance(self.cam.pos)).clamp(4.0, 1500.0);
        self.cam.pos += d * (far * (1.0 - 0.82f32.powf(w.abs())) * w.signum()).min(far - 2.0);
    }

    /// The right button without a drag: done with this.
    fn right_click(&mut self) {
        if !self.c.draft.is_empty() || self.c.drawing.is_some() {
            self.finish();
        } else if self.c.tool != Tool::Select {
            self.c.set_tool(Tool::Select);
        }
    }

    // --------------------------------------------------------- picking --

    fn select(&mut self, free: bool) {
        let i = self.inp.clone();
        let (o, d) = self.mouse_ray();
        if i.click && free {
            if let (Some(a), Some(c)) = (self.t.handle, self.handles()) {
                self.t.drag = Some(Drag::Handle { axis: a, from: self.c.s.clone(), c, start: self.along(a, c) });
                return;
            }
            match self.t.hover.clone() {
                Some(s) if own_no(&s).is_some() => self.c.bring_one(own_no(&s).unwrap()),
                Some(s) if scene_no(&s).is_some() => self.take_thing(scene_no(&s).unwrap()),
                Some(s) => {
                    // a double click: a road gets a point there, anything else is gone to
                    if i.double {
                        match (&s, self.t.at) {
                            (Sel::Road(r), Some(h)) => {
                                let r = r.clone();
                                if let Some(n) = self.c.insert_node(&r, h.p) {
                                    self.c.sel = vec![Sel::Node(r, n)];
                                    self.c.commit("Add a road point");
                                }
                            }
                            _ => {
                                self.c.sel = vec![s];
                                self.focus();
                            }
                        }
                        return;
                    }
                    if i.ctrl || i.shift {
                        match self.c.sel.iter().position(|x| *x == s) {
                            Some(k) => { self.c.sel.remove(k); }
                            None => self.c.sel.push(s),
                        }
                        return;
                    }
                    if !self.c.sel.contains(&s) {
                        self.c.sel = vec![s.clone()];
                        // a road or a wood is picked before it can be dragged
                        // off: not by a careless click
                        if matches!(&s, Sel::Road(_)) || self.c.s.object(s.id()).is_some_and(|o| matches!(kinds::kind(&o.kind).shape, Shape::Area | Shape::Path)) {
                            return;
                        }
                    }
                    let level = self.c.middle().map_or(0.0, |m| m.y);
                    let at = self.grab(o, d, level);
                    if let Some(at) = at {
                        self.t.drag = Some(Drag::Items { from: self.c.s.clone(), at, level, moved: false });
                    }
                }
                None => {
                    if !(i.ctrl || i.shift) {
                        self.c.sel.clear();
                    }
                    self.t.drag = Some(Drag::Box(i.m));
                }
            }
            return;
        }
        let far = (i.m[0] - self.t.down[0]).hypot(i.m[1] - self.t.down[1]) > 4.0 * self.px();
        match self.t.drag.take() {
            Some(Drag::Items { from, at, level, moved }) => {
                let moved = moved || far;
                if moved {
                    if let Some(p) = self.grab(o, d, level) {
                        let mut mv = Vec3::new(p.x - at.x, 0.0, p.z - at.z);
                        if i.ctrl {
                            mv = (mv).round();
                        }
                        let stick = self.c.opts.stick;
                        self.c.shifted(&from, mv, stick);
                        // one thing alone snaps, if that is wanted
                        if let (true, [Sel::Object(id)]) = (self.c.opts.snap, self.c.sel.clone().as_slice()) {
                            if let Some(o) = self.c.s.object(id).filter(|o| o.kind == "prop").cloned() {
                                if let Some((p, y)) = self.c.snap_prop(o.s("asset"), o.pos, Some(id)) {
                                    self.c.s.edit(id, |o| (o.pos, o.yaw) = (p, y));
                                }
                            }
                        }
                    }
                    if i.up {
                        self.end_drag("Move");
                        return;
                    }
                }
                self.t.drag = Some(Drag::Items { from, at, level, moved });
            }
            Some(Drag::Handle { axis, from, c, start }) => {
                let now = self.along(axis, c);
                let mut by = now - start;
                match axis {
                    Axis::Turn => {
                        by = super::project::wrap_deg(by);
                        if !i.shift {
                            by = by.round();
                        }
                        if i.ctrl {
                            by = (by / 15.0).round() * 15.0;
                        }
                        self.c.turned(&from, c, by);
                    }
                    a => {
                        if i.ctrl {
                            by = by.round();
                        }
                        let v = match a { Axis::X => Vec3::X, Axis::Z => Vec3::Z, _ => Vec3::Y } * by;
                        let stick = self.c.opts.stick || a == Axis::Up;
                        self.c.shifted(&from, v, stick && a != Axis::Up);
                    }
                }
                if i.up {
                    self.end_drag(match axis { Axis::Turn => "Turn", Axis::Up => "Lift", _ => "Move" });
                    return;
                }
                self.t.drag = Some(Drag::Handle { axis, from, c, start });
            }
            Some(Drag::Box(a)) => {
                if far {
                    let (lo, hi) = ([a[0].min(i.m[0]), a[1].min(i.m[1])], [a[0].max(i.m[0]), a[1].max(i.m[1])]);
                    if i.up {
                        let inside = |p: Vec3| self.on_screen(p).is_some_and(|s| s[0] >= lo[0] && s[0] <= hi[0] && s[1] >= lo[1] && s[1] <= hi[1]);
                        let mut v: Vec<Sel> = self.c.s.objects.iter().filter(|o| !self.hidden(o) && inside(o.pos)).map(|o| Sel::Object(o.id.clone())).collect();
                        // points of a picked road before anything else
                        if let Some(Sel::Road(r) | Sel::Node(r, _)) = self.c.sel.first() {
                            if let Some(r) = self.c.s.road(r) {
                                v = r.nodes.iter().enumerate().filter(|(_, n)| inside(n.pos)).map(|(k, _)| Sel::Node(r.id.clone(), k)).collect();
                            }
                        }
                        for s in v {
                            if !self.c.sel.contains(&s) {
                                self.c.sel.push(s);
                            }
                        }
                    }
                }
                self.t.drag = Some(Drag::Box(a));
            }
            d => self.t.drag = d,
        }
    }

    /// Where something is held while it is moved: on its own level, or on
    /// the ground when the view is too flat for that.
    fn grab(&self, o: Vec3, d: Vec3, level: f32) -> Option<Vec3> {
        if d.y < -0.12 { plane(o, d, level) } else { self.t.at.map(|h| h.p) }
    }

    // ------------------------------------------------------ putting down --

    fn putting(&mut self, k: usize, free: bool) {
        let kind = &kinds::KINDS[k];
        let i = self.inp.clone();
        let Some(h) = self.t.at.filter(|_| free || self.t.drag.is_some()) else { return };
        let view_yaw = self.cam.yaw.to_degrees();
        match kind.shape {
            Shape::Area | Shape::Path | Shape::Lines3 => {
                if i.click && free {
                    // back on the first point: done
                    if kind.shape == Shape::Area && self.c.draft.len() >= 3 && self.on_screen(self.c.draft[0]).is_some_and(|s| (s[0] - i.m[0]).hypot(s[1] - i.m[1]) < 14.0 * self.px()) {
                        return self.finish();
                    }
                    if i.double && self.c.draft.len() >= 2 {
                        return self.finish();
                    }
                    // (a row beside a road goes with it)
                    if let ("line_of_props", Some(a)) = (kind.id, self.c.draft.last().copied()) {
                        let between = self.c.along_edge(a, h.p);
                        self.c.draft.extend(between);
                    }
                    self.c.draft.push(h.p);
                    if kind.shape == Shape::Lines3 && self.c.draft.len() == 3 {
                        self.finish();
                    }
                }
            }
            Shape::Flight => {
                if i.click && free {
                    self.space();
                }
            }
            _ => {
                if i.click && free {
                    self.t.drag = Some(Drag::Put { at: h.p, yaw: None });
                }
                let (mut at, mut yaw, mut held) = (h.p, None, false);
                if let Some(Drag::Put { at: a, yaw: y }) = &mut self.t.drag {
                    let far = (i.m[0] - self.t.down[0]).hypot(i.m[1] - self.t.down[1]) > 14.0;
                    if (far || y.is_some()) && flat(h.p, *a) > 0.3 {
                        let v = yaw_of(h.p - *a);
                        *y = Some(if i.ctrl { (v / 15.0).round() * 15.0 } else { v });
                    }
                    (at, yaw, held) = (*a, *y, true);
                }
                // (snapped to a road's edge, or to the piece before)
                if let ("prop", true, None) = (kind.id, self.c.opts.snap, yaw) {
                    if let Some((p, y)) = self.c.snap_prop(&self.c.opts.asset, at, None) {
                        (at, yaw) = (p, Some(y));
                    }
                }
                if held && i.up {
                    let ids = self.c.place(kind.id, at, yaw, view_yaw);
                    // (the next one goes on from there: the picked thing is not in the way)
                    self.t.drag = None;
                    let _ = ids;
                    return;
                }
                self.ghost(kind, at, yaw, view_yaw);
            }
        }
    }

    /// The way one of the game's figures goes while it moves, when it goes
    /// anywhere.
    fn goes(&self, i: &things::Item) -> Option<Vec3> {
        let Body::Figure(k) = i.body else { return None };
        Some(i.at.transform_vector3(self.figs.roams(k) * Vec3::new(1.0, 0.0, 1.0))).filter(|r| r.length() > 1.5)
    }

    /// Shows what a click would put down.
    fn ghost(&mut self, kind: &kinds::Kind, at: Vec3, yaw: Option<f32>, else_yaw: f32) {
        let y = yaw.unwrap_or_else(|| self.c.heading(at, else_yaw));
        let c = rgb(kind.colour);
        let t = [c[0] * 1.3, c[1] * 1.3, c[2] * 1.3, 0.8];
        match kind.shape {
            Shape::Car => {
                let n = if matches!(kind.id, "hotlap_start" | "freeroam_place") { 1 } else { self.c.opts.count.max(1) };
                for (p, y) in self.c.row(kind.id, at, yaw, y, n) {
                    self.t.ghosts.push((Body::Car, place(p, y, 0.0, 0.0, 1.0), t));
                    let f = dir_of(y);
                    self.d3.line(p + Vec3::Y * 0.1 + f * 2.4, p + Vec3::Y * 0.1 + f * 5.0, 3.0, colour(kind.colour, 1.0));
                    self.d3.cone(p + Vec3::Y * 0.1 + f * 5.0, f, 0.55, 1.2, colour(kind.colour, 1.0));
                }
            }
            Shape::Line => {
                let (l, r) = self.c.line_at(at, y);
                self.d3.line(l + Vec3::Y * 0.05, r + Vec3::Y * 0.05, 5.0, colour(kind.colour, 1.0));
            }
            Shape::Camera => {
                let p = at + Vec3::Y * 3.5;
                let look = self.c.world.along(at, 160.0).map_or(p + dir_of(y) * 10.0, |s| s.pos);
                self.t.ghosts.push((Body::Camera, things::camera_at(p, look), t));
                self.d3.line(at, p, 2.0, colour(kind.colour, 0.8));
                self.d3.line(p, look, 1.5, colour(kind.colour, 0.6));
            }
            _ => match kind.id {
                "prop" => {
                    if let Some((i, a)) = self.c.lib.get(&self.c.opts.asset) {
                        let (i, r) = (i as u32, a.size.x.max(a.size.z) * 0.5);
                        self.t.ghosts.push((Body::Asset(i), place(at, y, 0.0, 0.0, 1.0), [1.0, 1.0, 1.0, 0.25]));
                        self.d3.ring(at + Vec3::Y * 0.1, Vec3::X, Vec3::Z, r.max(0.5), 2.0, colour(kind.colour, 0.9));
                        let f = dir_of(y);
                        self.d3.line(at + Vec3::Y * 0.1 + f * r, at + Vec3::Y * 0.1 + f * (r + 1.5), 2.5, colour(kind.colour, 0.9));
                    }
                }
                "person" | "figure" => {
                    let y = if kind.id == "person" { yaw.unwrap_or_else(|| self.c.world.along(at, 60.0).map_or(y, |s| yaw_of(s.pos - at))) } else { y };
                    let mut o = Object::new(kind.id, at, y);
                    o.set("pose", self.c.opts.pose.clone());
                    o.set("what", self.c.opts.animal.clone());
                    let i = if kind.id == "person" { super::figures::person(&o) } else { super::figures::figure(&o) };
                    self.t.ghosts.push((i.body, i.at, [1.0, 1.0, 1.0, 0.15]));
                    if let Some(r) = self.goes(&i) {
                        self.d3.line(at + Vec3::Y * 0.1, at + r + Vec3::Y * 0.1, 3.0, colour(kind.colour, 1.0));
                        self.d3.cone(at + r + Vec3::Y * 0.1, r.normalize(), 0.4, 1.0, colour(kind.colour, 1.0));
                    }
                }
                "light" => {
                    self.t.ghosts.push((Body::Bulb, Mat4::from_translation(at + Vec3::Y * 5.0), [1.0, 0.85, 0.6, 1.0]));
                    self.d3.line(at, at + Vec3::Y * 5.0, 2.0, colour(kind.colour, 0.8));
                }
                _ => self.d3.ring(at + Vec3::Y * 0.1, Vec3::X, Vec3::Z, 1.0, 2.0, colour(kind.colour, 1.0)),
            },
        }
    }

    /// The Space bar: the camera's view into the flyover; play and stop.
    pub fn space(&mut self) {
        let fly = self.c.sel.first().map(|s| s.id().to_string()).filter(|i| self.c.s.object(i).is_some_and(|o| o.kind == "flyover_camera"));
        if matches!(self.c.tool, Tool::Place(k) if kinds::KINDS[k].id == "flyover_camera") {
            let (p, f) = (self.cam.eye(), self.cam.fwd());
            let at = self.c.world.ray(p, f).map_or(p + f * 60.0, |h| h.p);
            let fov = self.cam.fov.to_degrees();
            self.c.flyover_key(fly.as_deref(), p, at, fov);
            self.c.say("This view is in the flyover. Move on and press Space for the next one");
        } else if let Some(i) = fly {
            self.play = if self.play.is_some() { None } else { Some((i, 0.0)) };
        }
    }

    /// Enter, or a double click: what was begun is done.
    pub fn finish(&mut self) {
        match self.c.tool {
            Tool::Place(k) => {
                let p = std::mem::take(&mut self.c.draft);
                if !p.is_empty() {
                    if self.c.place_points(kinds::KINDS[k].id, &p).is_none() {
                        self.c.draft = p;
                    }
                }
            }
            Tool::Road => {
                self.c.stop_drawing();
                self.c.say("The road ends here");
            }
            _ => {}
        }
    }

    /// Backspace: the last point back, else what is picked away.
    pub fn step_back(&mut self) {
        if self.c.draft.pop().is_some() {
            return;
        }
        if let Some((id, start)) = self.c.drawing.clone() {
            let n = self.c.s.road(&id).map_or(0, |r| r.nodes.len());
            if n > 2 {
                let last = if start { 0 } else { n - 1 };
                self.c.sel = vec![Sel::Node(id.clone(), last)];
                self.c.delete();
                self.c.drawing = Some((id.clone(), start));
                self.c.sel = vec![Sel::Road(id)];
            } else {
                self.c.stop_drawing();
                self.c.sel = vec![Sel::Road(id)];
                self.c.delete();
            }
            return;
        }
        self.c.delete();
    }

    pub fn escape(&mut self) {
        if self.ui.help {
            self.ui.help = false;
        } else if self.through.is_some() {
            self.look_out();
        } else if self.ui.check.is_some() {
            (self.ui.check, self.ui.before_build) = (None, false);
        } else if self.t.drag.is_some() {
            self.t.drag = None;
            self.c.revert();
        } else if !self.c.draft.is_empty() || self.c.drawing.is_some() {
            self.c.stop_drawing();
        } else if self.c.tool != Tool::Select {
            self.c.set_tool(Tool::Select);
        } else {
            self.c.sel.clear();
        }
    }

    // ---------------------------------------------------------- the ground --

    fn no_ground(&mut self) -> bool {
        if self.c.s.terrain.is_some() {
            return false;
        }
        if self.inp.click {
            self.c.warn("The ground belongs to the track this map is based on: only new maps have ground to shape");
        }
        true
    }

    fn brush(&mut self, b: Brush, free: bool, dt: f32) {
        if self.no_ground() {
            return;
        }
        let i = self.inp.clone();
        let Some(h) = self.t.at.filter(|_| free || self.t.drag.is_some()) else { return };
        // shift turns it round, ctrl smooths
        let b = match b {
            Brush::Raise if i.shift => Brush::Lower,
            Brush::Lower if i.shift => Brush::Raise,
            Brush::Paint => b,
            _ if i.ctrl => Brush::Smooth,
            b => b,
        };
        let o = &self.c.opts;
        let (r, hard) = (o.radius, o.hard);
        let k = match b { Brush::Lower => 0x6fb7e8, Brush::Smooth => 0x9fe0b0, Brush::Paint => 0xe2b04a, Brush::Flatten => 0xd0b0f0, _ => 0xffffff };
        for (q, w, a) in [(r, 2.5, 0.95), (r * hard.max(0.15), 1.5, 0.45)] {
            let p: Vec<Vec3> = (0..64).map(|i| {
                let (s, c) = (i as f32 / 64.0 * std::f32::consts::TAU).sin_cos();
                let p = h.p + Vec3::new(c, 0.0, s) * q;
                self.c.world.ground.as_ref().and_then(|g| g.sample(p.x, p.z)).map_or(p, |g| Vec3::new(p.x, g.0 + 0.15, p.z))
            }).collect();
            self.d3.path(&p, true, w, colour(k, a));
        }
        if i.click && free {
            self.t.drag = Some(Drag::Stroke { level: h.p.y, done: false });
        }
        if let Some(Drag::Stroke { level, done }) = &mut self.t.drag {
            if i.left {
                let s = Stroke { brush: b, at: Vec2::new(h.p.x, h.p.z), radius: r, strength: o.strength, hard, kind: o.paint, level: *level, seed: 1 };
                *done = true;
                if let Some(t) = self.c.s.terrain.as_mut() {
                    t.stroke(&s, dt.min(0.05));
                }
            }
            if i.up {
                if *done {
                    self.c.commit(match b { Brush::Raise => "Raise the ground", Brush::Lower => "Lower the ground", Brush::Smooth => "Smooth the ground", Brush::Flatten => "Level the ground",
                                            Brush::Noise => "Bumps", Brush::Paint => "Paint the ground" });
                }
                self.t.drag = None;
            }
        }
    }

    fn ramp(&mut self, free: bool) {
        if self.no_ground() {
            return;
        }
        let i = self.inp.clone();
        let Some(h) = self.t.at.filter(|_| free || self.t.drag.is_some()) else { return };
        let w = self.c.opts.ramp_width;
        if i.click && free {
            self.t.drag = Some(Drag::Ramp { a: h.p });
        }
        let a = match &self.t.drag { Some(Drag::Ramp { a }) => *a, _ => { self.d3.ring(h.p + Vec3::Y * 0.1, Vec3::X, Vec3::Z, w * 0.5, 2.0, WHITE); return } };
        let r = right_of(h.p - a) * w * 0.5;
        self.d3.path(&[a - r, a + r, h.p + r, h.p - r], true, 2.5, WHITE);
        self.d3.quad([a - r, a + r, h.p + r, h.p - r], [1.0, 1.0, 1.0, 0.12]);
        if i.up {
            if flat(a, h.p) > 2.0 {
                if let Some(t) = self.c.s.terrain.as_mut() {
                    t.ramp(a, h.p, w, w * 0.8);
                }
                self.c.commit("Ramp");
            }
            self.t.drag = None;
        }
    }

    // ----------------------------------------------------------- roads --

    fn road(&mut self, free: bool) {
        let i = self.inp.clone();
        let drawing = self.c.drawing.is_some() || !self.c.draft.is_empty();
        // not drawing: points of roads can be taken and moved as when picking
        if !drawing && (matches!(self.t.drag, Some(Drag::Items { .. })) || (i.click && free && matches!(self.t.hover, Some(Sel::Node(..))) && !self.free_end())) {
            let clicked = i.up && matches!(self.t.drag, Some(Drag::Items { moved: false, .. }));
            self.select(free);
            // a click that moved nothing: a road branches off at that point
            if let (true, Some(Sel::Node(r, n))) = (clicked, self.c.sel.first().cloned()) {
                if let Some(p) = self.c.s.road(&r).and_then(|r| r.nodes.get(n)).map(|n| n.pos) {
                    self.c.road_click(p);
                    self.c.say("A road branches off here: click where it goes");
                }
            }
            return;
        }
        let Some(h) = self.t.at.filter(|_| free) else { return };
        let me = self.c.drawing.as_ref().map(|d| d.0.clone());
        let w = roads::PRESETS[self.c.opts.preset].width;
        // where it would join a road
        let meet = self.c.road_near(h.p, me.as_deref());
        let p = meet.as_ref().map_or(h.p, |m| m.1);
        // the road as it would be
        let (mut nodes, at_start) = match &self.c.drawing {
            Some((id, s)) => (self.c.s.road(id).map_or(Vec::new(), |r| r.nodes.clone()), *s),
            None => (self.c.draft.iter().map(|p| Node::at(*p, w)).collect(), false),
        };
        let mut closing = false;
        if !nodes.is_empty() {
            let width = if at_start { nodes[0].width } else { nodes[nodes.len() - 1].width };
            let other = if at_start { nodes[nodes.len() - 1].pos } else { nodes[0].pos };
            closing = nodes.len() >= 3 && flat(other, h.p) < super::ops::SNAP.max(width * 0.6);
            if !closing {
                if at_start { nodes.insert(0, Node::at(p, width)) } else { nodes.push(Node::at(p, width)) }
            }
            let c = Curve::through(&nodes, closing);
            let bad = c.s.iter().enumerate().any(|(i, s)| c.radius(i) < s.width * 0.5);
            let col = if bad { [1.0, 0.12, 0.08, 1.0] } else if closing || meet.is_some() { [0.25, 1.0, 0.35, 1.0] } else { [1.0, 0.75, 0.2, 1.0] };
            for side in [-0.5f32, 0.5] {
                let e: Vec<Vec3> = c.s.iter().map(|s| s.at(side * s.width, 0.12)).collect();
                self.d3.path(&e, false, 2.5, col);
            }
            // how long and how steep the new stretch is
            if let Some(q) = if at_start { nodes.get(1) } else { nodes.len().checked_sub(2).and_then(|k| nodes.get(k)) } {
                let l = flat(q.pos, p).max(0.1);
                self.ui.mouse_note = Some(format!("{l:.0} m, {:+.0} %{}", (p.y - q.pos.y) / l * 100.0, if bad { ": too tight" } else if closing { ": closes the loop" } else if meet.is_some() { ": joins the road" } else { "" }));
            }
        }
        self.d3.ring(p + Vec3::Y * 0.12, Vec3::X, Vec3::Z, w * 0.5, 3.0, if meet.is_some() || closing { [0.25, 1.0, 0.35, 1.0] } else { WHITE });
        if i.click {
            if i.double && drawing {
                return self.finish();
            }
            let open = self.c.drawing.as_ref().map(|d| d.0.clone());
            self.c.road_click(h.p);
            // the loop is closed: no other road begins with the next click
            if open.and_then(|id| self.c.s.road(&id).map(|r| r.closed)) == Some(true) {
                let said = self.c.said.take();
                self.c.set_tool(Tool::Select);
                self.c.sel.clear();
                self.c.said = said;
            }
        }
    }

    /// The point under the mouse is the free end of a road: a click there
    /// goes on with it.
    fn free_end(&self) -> bool {
        let Some(Sel::Node(id, n)) = &self.t.hover else { return false };
        self.c.s.road(id).is_some_and(|r| !r.closed && (*n == 0 || n + 1 == r.nodes.len()) && !self.c.s.junctions.iter().any(|j| flat(j.pos, r.nodes[*n].pos) < 3.0))
    }

    // --------------------------------------------------- what is drawn --

    /// The lines of everything on the map.
    pub fn draw_map(&mut self, _sea: Option<f32>) {
        let mut d = std::mem::take(&mut self.d3);
        let picked: std::collections::HashSet<&str> = self.c.sel.iter().map(|s| s.id()).collect();
        let hot = self.t.hover.as_ref().map(|s| s.id());
        let eye = self.cam.eye();
        let up = Vec3::Y * 0.12;
        if let Some(p) = self.mark.take() {
            // where the mouse is in the side view
            d.ring(p + up, Vec3::X, Vec3::Z, 3.0, 3.0, WHITE);
            d.line(p, p + Vec3::Y * 12.0, 3.0, WHITE);
        }
        for o in self.c.s.objects.iter() {
            let k = kinds::kind(&o.kind);
            if self.ui.hidden.contains(k.group) {
                continue;
            }
            let on = picked.contains(o.id.as_str());
            let lit = on || hot == Some(o.id.as_str());
            let c = if on { PICKED } else if lit { HOT } else { colour(k.colour, 0.95) };
            let w = if lit { 3.5 } else { 2.0 };
            let far = o.pos.distance(eye);
            if on && matches!(k.id, "figure" | "person") {
                let i = if k.id == "person" { super::figures::person(o) } else { super::figures::figure(o) };
                if let Some(r) = self.goes(&i) {
                    d.line(o.pos + up, o.pos + r + up, 3.0, c);
                    d.cone(o.pos + r + up, r.normalize(), 0.4, 1.0, c);
                }
            }
            if far > 4000.0 && self.cam.top.is_none() && !lit {
                continue;
            }
            match k.shape {
                Shape::Car if o.kind != "parked_car" || lit => {
                    if far < 700.0 || lit {
                        let spots: Vec<(Vec3, f32)> = if o.kind == "freeroam_place" {
                            o.x.get("spots").and_then(|v| v.as_array()).map_or(Vec::new(), |a| a.iter().filter_map(|s| Some((as_vec(s)?, s.get(3).and_then(|y| y.as_f64()).unwrap_or(0.0) as f32))).collect())
                        } else {
                            vec![(o.pos, o.yaw)]
                        };
                        for (p, y) in spots {
                            car_box(&mut d, p, y, c, w);
                        }
                    }
                }
                Shape::Line => {
                    if let (Some(l), Some(r)) = (o.v("left"), o.v("right")) {
                        line_across(&mut d, l, r, c, w + 2.0);
                    }
                }
                Shape::Lines3 => {
                    for (n, name) in ["detect", "start", "end"].iter().enumerate() {
                        let p = o.list(name);
                        if p.len() == 2 {
                            line_across(&mut d, p[0], p[1], if on { PICKED } else { colour([0xe2d04a, 0x57b37c, 0xe5534b][n], 0.95) }, w + 1.0);
                        }
                    }
                }
                Shape::Area => {
                    let p: Vec<Vec3> = o.list("points").iter().map(|p| *p + up).collect();
                    let g = self.on_ground(&p);
                    let quiet = !lit && o.kind != "pit_zone";
                    d.path(&g, true, if quiet { 1.5 } else { w }, if quiet { [c[0], c[1], c[2], 0.4] } else { c });
                    if on || o.kind == "pit_zone" {
                        d.area(&p, [c[0], c[1], c[2], if on { 0.16 } else { 0.10 }]);
                    }
                    if o.kind == "pit_zone" {
                        for (n, col) in [("entry", 0x57b37c), ("exit", 0xe5534b)] {
                            let q = o.list(n);
                            if q.len() == 2 {
                                d.line(q[0] + up, q[1] + up, 4.0, colour(col, 1.0));
                            }
                        }
                    }
                }
                Shape::Path => {
                    let p: Vec<Vec3> = o.list("points").iter().map(|p| *p + up).collect();
                    if lit || far < 900.0 {
                        d.path(&p, false, if lit { 3.0 } else { 1.2 }, if lit { c } else { [c[0], c[1], c[2], 0.5] });
                    }
                }
                Shape::Camera => {
                    let at = things::target(o, &self.c.world);
                    if (lit || far < 1500.0) && far > 1.5 {
                        let foot = self.c.world.drop(o.pos);
                        d.line(foot, o.pos, 1.5, [c[0], c[1], c[2], 0.6]);
                        let fov = o.f("fov_near", 40.0).to_radians();
                        let len = if lit { at.distance(o.pos) } else { 9.0f32.min(at.distance(o.pos)) };
                        cone(&mut d, o.pos, (at - o.pos).normalize_or(Vec3::Z), fov, len, c, on);
                    }
                    if lit {
                        self.stretch(&mut d, o, c);
                    }
                }
                Shape::Flight => {
                    let k = flight(o);
                    if k.len() > 1 {
                        let end = k[k.len() - 1].3;
                        let p: Vec<Vec3> = (0..=(k.len() - 1) * 14).map(|i| flight_at(&k, end * i as f32 / ((k.len() - 1) * 14) as f32).0).collect();
                        d.path(&p, false, w, c);
                    }
                    for q in &k {
                        cone(&mut d, q.0, (q.1 - q.0).normalize_or(Vec3::Z), q.2.to_radians(), 7.0, [c[0], c[1], c[2], 0.8], false);
                    }
                }
                _ if o.kind == "light" => {
                    let foot = self.c.world.drop(o.pos);
                    d.line(foot, o.pos, 1.5, [c[0], c[1], c[2], 0.7]);
                    if lit {
                        d.ring(foot + up, Vec3::X, Vec3::Z, o.f("radius", 25.0), 2.0, c);
                    }
                }
                _ if o.kind == "sound" => {
                    d.ring(o.pos + up, Vec3::X, Vec3::Z, if lit { o.f("radius", 50.0) } else { 1.5 }, w, c);
                }
                _ if lit => {
                    for i in self.things.of(&o.id).iter().take(1) {
                        if let Body::Asset(a) = i.body {
                            if let Some(a) = self.c.lib.assets.get(a as usize) {
                                wire_box(&mut d, &i.at, a.lo, a.hi, c, 2.0);
                            }
                        }
                    }
                }
                _ => {}
            }
            // the points that can be taken
            if on {
                for (i, p) in o.points().into_iter().enumerate() {
                    let s = Sel::Point(o.id.clone(), i);
                    let me = self.c.sel.contains(&s);
                    self.knob(&mut d, p, if me { PICKED } else if self.t.hover.as_ref() == Some(&s) { HOT } else { WHITE }, 1.0);
                }
            }
        }
        // its things: the one under the mouse, and the picked ones
        if let Some(i) = self.t.hover.as_ref().and_then(scene_no) {
            if let Some(p) = self.scenery.list.get(i) {
                if let Some((lo, hi)) = self.scenery.size(&p.path) {
                    wire_box(&mut d, &p.at, lo, hi, HOT, 1.5);
                }
            }
        }
        for o in self.c.s.objects.iter().filter(|o| o.kind == "scenery") {
            let c = if picked.contains(o.id.as_str()) { PICKED } else if hot == Some(o.id.as_str()) { HOT } else { continue };
            if let (Some(at), Some((lo, hi))) = (self.scenery.now(o), self.scenery.size(o.s("mesh"))) {
                wire_box(&mut d, &at, lo, hi, c, 2.0);
            }
        }
        // the base track's own places and lines, still its own
        for (i, w) in self.c.own.iter().enumerate().filter(|(i, _)| self.c.own_left(*i)) {
            let hot = self.t.hover.as_ref().and_then(own_no) == Some(i);
            for o in w.objects.iter().filter(|o| hot || o.pos.distance(eye) < 500.0 || self.cam.top.is_some_and(|h| h < 1500.0)) {
                let c = if hot { HOT } else { [0.62, 0.70, 0.80, 0.55] };
                match kinds::kind(&o.kind).shape {
                    Shape::Car => car_box(&mut d, o.pos, o.yaw, c, 1.5),
                    Shape::Line => if let (Some(l), Some(r)) = (o.v("left"), o.v("right")) { line_across(&mut d, l, r, c, 2.5) },
                    Shape::Area => d.path(&o.list("points").iter().map(|p| *p + up).collect::<Vec<_>>(), true, 1.5, c),
                    Shape::Camera => cone(&mut d, o.pos, (things::target(o, &self.c.world) - o.pos).normalize_or(Vec3::Z), 0.6, 5.0, c, false),
                    _ => {}
                }
            }
        }
        // the roads: the picked ones, and all of them while roads are drawn
        for (r, k) in self.c.s.roads.iter().zip(&self.c.world.curves) {
            let on = picked.contains(r.id.as_str());
            let lit = on || hot == Some(r.id.as_str());
            if !(lit || self.c.tool == Tool::Road) || k.s.len() < 2 {
                continue;
            }
            let c = if on { PICKED } else if lit { HOT } else { [1.0, 1.0, 1.0, 0.45] };
            // (the one being drawn shows as it will be)
            let drawn = self.c.drawing.as_ref().is_some_and(|q| q.0 == r.id);
            for side in [-0.5f32, 0.5].into_iter().filter(|_| !drawn) {
                let e: Vec<Vec3> = k.s.iter().map(|s| s.at(side * s.width, 0.1)).collect();
                d.path(&e, false, if lit { 3.0 } else { 1.5 }, c);
            }
            // which way it goes
            let step = (k.len / 6.0).clamp(30.0, 200.0);
            let mut s = step * 0.5;
            while s < k.len && lit {
                if let Some(q) = k.at(s) {
                    let z = q.width * 0.18;
                    d.tri([q.at(0.0, 0.12) + q.fwd * z, q.at(-z * 0.7, 0.12) - q.fwd * z * 0.4, q.at(z * 0.7, 0.12) - q.fwd * z * 0.4], [c[0], c[1], c[2], 0.75]);
                }
                s += step;
            }
            for (i, n) in r.nodes.iter().enumerate() {
                let s = Sel::Node(r.id.clone(), i);
                let me = self.c.sel.contains(&s);
                self.knob(&mut d, n.pos + up, if me { PICKED } else if self.t.hover.as_ref() == Some(&s) { HOT } else { [1.0, 1.0, 1.0, if lit { 1.0 } else { 0.6 }] }, if n.tight { 0.75 } else { 1.0 });
            }
        }
        for j in self.c.s.junctions.iter().filter(|_| self.c.tool == Tool::Road || self.c.sel.iter().any(|s| matches!(s, Sel::Road(_) | Sel::Node(..)))) {
            d.ring(j.pos + up * 2.0, Vec3::X, Vec3::Z, 4.0, 2.5, [0.25, 1.0, 0.35, 0.9]);
        }
        // crossings that are not joined yet
        if self.c.tool == Tool::Road && self.c.drawing.is_none() && self.c.world.curves.len() < 40 {
            let cs: Vec<Arc<Curve>> = self.c.world.curves.clone();
            for a in 0..cs.len() {
                for b in a + 1..cs.len() {
                    for p in crossings(&cs[a], &cs[b]) {
                        if !self.c.s.junctions.iter().any(|j| flat(j.pos, p) < 8.0) {
                            d.ring(p + up * 2.0, Vec3::X, Vec3::Z, 5.0, 2.5, [1.0, 0.2, 0.1, 0.9]);
                        }
                    }
                }
            }
        }
        // the base track's line, faint
        if self.c.s.roads.is_empty() {
            for g in &self.c.world.guides {
                let p: Vec<Vec3> = g.s.iter().filter(|s| s.pos.distance(eye) < 1500.0 || self.cam.top.is_some()).map(|s| s.pos + up).collect();
                if p.windows(2).all(|w| w[0].distance(w[1]) < 60.0) {
                    d.path(&p, false, 1.5, [0.3, 0.7, 1.0, 0.35]);
                }
            }
        }
        // what is begun: its points so far and the mouse
        if let (Tool::Place(k), false) = (self.c.tool, self.c.draft.is_empty()) {
            let k = &kinds::KINDS[k];
            let mut p: Vec<Vec3> = self.c.draft.clone();
            p.extend(self.t.at.map(|h| h.p));
            let c = colour(k.colour, 1.0);
            match k.shape {
                Shape::Lines3 => for q in &p {
                    let (l, r) = self.c.line_at(*q, self.cam.yaw.to_degrees());
                    d.line(l + up, r + up, 4.0, c);
                },
                s => {
                    let q: Vec<Vec3> = p.iter().map(|p| *p + up).collect();
                    let g = self.on_ground(&q);
                    d.path(&g, s == Shape::Area, 3.0, c);
                    if s == Shape::Area && q.len() > 2 {
                        d.area(&q, [c[0], c[1], c[2], 0.15]);
                    }
                }
            }
            for q in &self.c.draft {
                self.knob(&mut d, *q + up, WHITE, 1.0);
            }
        } else if let (Tool::Place(k), Some(h)) = (self.c.tool, self.t.at) {
            let k = &kinds::KINDS[k];
            match k.shape {
                Shape::Lines3 => {
                    let (l, r) = self.c.line_at(h.p, self.cam.yaw.to_degrees());
                    d.line(l + up, r + up, 4.0, colour(k.colour, 1.0));
                }
                Shape::Area | Shape::Path => self.knob(&mut d, h.p + up, colour(k.colour, 1.0), 1.2),
                _ => {}
            }
        }
        // the handles of what is picked
        if let Some(c) = self.handles() {
            let r = self.handle_size(c);
            let hot = match &self.t.drag { Some(Drag::Handle { axis, .. }) => Some(*axis), _ => self.t.handle };
            let quiet = matches!(self.t.drag, Some(Drag::Items { moved: true, .. }));
            if !quiet {
                d.through = 1.0;
                for (a, v, col) in [(Axis::X, Vec3::X, [0.95, 0.16, 0.13, 1.0]), (Axis::Z, Vec3::Z, [0.14, 0.42, 1.0, 1.0]), (Axis::Up, Vec3::Y, [0.22, 0.85, 0.2, 1.0])] {
                    if a == Axis::Up && self.cam.top.is_some() {
                        continue;
                    }
                    let col = if hot == Some(a) { HOT } else { col };
                    d.line(c + v * r * 0.16, c + v * r * 0.95, if hot == Some(a) { 5.0 } else { 3.5 }, col);
                    d.cone(c + v * r * 0.92, v, r * 0.065, r * 0.2, col);
                }
                let col = if hot == Some(Axis::Turn) { HOT } else { [1.0, 0.8, 0.12, 0.95] };
                d.ring(c, Vec3::X, Vec3::Z, r * 0.78, if hot == Some(Axis::Turn) { 5.0 } else { 3.0 }, col);
                d.through = 0.25;
            }
        }
        self.d3 = d;
    }

    /// A line's points with more in between, laid on the ground.
    fn on_ground(&self, p: &[Vec3]) -> Vec<Vec3> {
        let mut out = Vec::new();
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let n = ((a.distance(b) / 6.0) as usize).clamp(1, 40);
            for k in 0..n {
                let q = a.lerp(b, k as f32 / n as f32);
                let y = if k == 0 { q.y } else { self.c.world.probe(q.x, q.z, q.y + 6.0).map_or(q.y, |h| if (h.p.y - q.y).abs() < 8.0 { h.p.y + 0.15 } else { q.y }) };
                out.push(Vec3::new(q.x, y, q.z));
            }
        }
        out
    }

    /// A point to take: a dot of an even size on the screen.
    fn knob(&self, d: &mut Draw3, p: Vec3, c: C, k: f32) {
        let r = self.cam.metres_a_pixel(p, self.size.1 as f32) * 6.0 * self.px() * k;
        let (x, y) = (self.cam.right(), self.cam.up());
        let t = d.through;
        d.through = 0.8;
        let ring: Vec<Vec3> = (0..12).map(|i| { let (s, k) = (i as f32 / 12.0 * std::f32::consts::TAU).sin_cos(); p + (x * k + y * s) * r }).collect();
        for i in 1..11 {
            d.tri([ring[0], ring[i], ring[i + 1]], c);
        }
        d.path(&ring, true, 1.5, [0.02, 0.02, 0.03, 0.9]);
        d.through = t;
    }

    /// The stretch of the lap a TV camera films.
    fn stretch(&self, d: &mut Draw3, o: &Object, c: C) {
        let Some((_, l)) = self.c.lap_line() else { return };
        let (a, b) = (o.f("from", 0.0), o.f("to", 0.0));
        let len = if b >= a { b - a } else { b + l.len - a };
        if len < 1.0 {
            return;
        }
        let n = (len / 8.0).clamp(2.0, 400.0) as usize;
        let p: Vec<Vec3> = (0..=n).filter_map(|i| l.at(a + len * i as f32 / n as f32)).map(|s| s.pos + Vec3::Y * 0.2).collect();
        d.path(&p, false, 6.0, [c[0], c[1], c[2], 0.7]);
    }

    /// Names over places, cameras and what the mouse is on.
    pub fn labels(&mut self) {
        let mut out: Vec<([f32; 2], String, C, bool)> = Vec::new();
        let eye = self.cam.eye();
        let reach = self.cam.top.map_or(260.0, |h| if h < 700.0 { f32::MAX } else { 0.0 });
        for o in self.c.s.objects.iter().filter(|o| !self.hidden(o)) {
            let k = kinds::kind(&o.kind);
            let lit = self.t.hover.as_ref().is_some_and(|s| s.id() == o.id);
            let on = self.c.sel.iter().any(|s| s.id() == o.id);
            let quiet = matches!(k.id, "prop" | "line_of_props" | "scatter" | "person" | "crowd" | "parked_car" | "light" | "figure" | "herd" | "walkway" | "");
            let near = match k.id { "pit_spot" | "grid_spot" => reach.min(130.0), _ => reach };
            if !lit && !(on && self.c.sel.len() < 6) && (quiet || o.pos.distance(eye) > near) {
                continue;
            }
            let h = match k.shape { Shape::Car => 2.1, Shape::Camera => 0.9, _ => 1.2 };
            if let Some(s) = self.on_screen(o.pos + Vec3::Y * h) {
                out.push((s, kinds::label(o, &self.c.lib), colour(k.colour, 1.0), lit || on));
            }
        }
        if let Some(o) = self.t.hover.as_ref().and_then(own_no).and_then(|i| self.c.own.get(i)).and_then(|w| w.objects.first()) {
            if let Some(s) = self.on_screen(o.pos + Vec3::Y * 2.1) {
                out.push((s, format!("{} (the track's own)", kinds::label(o, &self.c.lib)), [0.62, 0.70, 0.80, 1.0], true));
            }
        }
        if let Some(p) = self.t.hover.as_ref().and_then(scene_no).and_then(|i| self.scenery.list.get(i)) {
            out.push(([self.inp.m[0], self.inp.m[1] - 26.0 * self.px()], format!("{} (the track's own: click to take it)", super::scenery::title(&p.path)), [0.62, 0.70, 0.80, 1.0], true));
        }
        if let Some(Sel::Road(r) | Sel::Node(r, _)) = &self.t.hover {
            if let Some(r) = self.c.s.road(r) {
                out.push(([self.inp.m[0], self.inp.m[1] - 26.0 * self.px()], r.name.clone(), WHITE, true));
            }
        }
        let boxed = match self.t.drag { Some(Drag::Box(a)) if self.inp.left => Some((a, self.inp.m)), _ => None };
        let note = self.ui.mouse_note.take();
        self.with_hud(|e, hud| super::ui::labels(e, hud, &out, boxed, note));
    }
}

fn outlines(o: &Object) -> Vec<(Vec<Vec3>, bool)> {
    match kinds::kind(&o.kind).shape {
        Shape::Line => vec![([o.v("left"), o.v("right")].into_iter().flatten().collect(), false)],
        Shape::Lines3 => ["detect", "start", "end"].iter().map(|k| (o.list(k), false)).collect(),
        Shape::Area => vec![(o.list("points"), true)],
        Shape::Path => vec![(o.list("points"), false)],
        Shape::Flight => vec![(flight(o).iter().map(|k| k.0).collect(), false)],
        _ => Vec::new(),
    }
}

/// How far along a ray a box is met (its frame, half open is fine).
fn ray_box(m: &Mat4, o: Vec3, d: Vec3, lo: Vec3, hi: Vec3) -> Option<f32> {
    let i = m.inverse();
    let (p, v) = (i.transform_point3(o), i.transform_vector3(d));
    let (mut a, mut b) = (0.0f32, f32::MAX);
    for k in 0..3 {
        if v[k].abs() < 1e-9 {
            if p[k] < lo[k] || p[k] > hi[k] {
                return None;
            }
            continue;
        }
        let (x, y) = ((lo[k] - p[k]) / v[k], (hi[k] - p[k]) / v[k]);
        a = a.max(x.min(y));
        b = b.min(x.max(y));
    }
    (a <= b).then_some(a)
}

/// A car-sized box on the ground with an arrow in front.
fn car_box(d: &mut Draw3, p: Vec3, yaw: f32, c: C, w: f32) {
    let f = dir_of(yaw);
    let r = right_of(f);
    let u = Vec3::Y * 0.08;
    let q = [p + f * 2.4 - r * 1.05 + u, p + f * 2.4 + r * 1.05 + u, p - f * 2.4 + r * 1.05 + u, p - f * 2.4 - r * 1.05 + u];
    d.path(&q, true, w, c);
    d.quad(q, [c[0], c[1], c[2], 0.13]);
    let t = p + f * 4.4 + u;
    d.line(p + f * 2.4 + u, t, w, c);
    d.tri([t + f * 1.1, t + r * 0.6, t - r * 0.6], c);
}

/// A line across the road, with posts at its ends.
fn line_across(d: &mut Draw3, l: Vec3, r: Vec3, c: C, w: f32) {
    let u = Vec3::Y * 0.1;
    d.line(l + u, r + u, w, c);
    for p in [l, r] {
        d.line(p, p + Vec3::Y * 2.2, w * 0.6, c);
    }
    let t = Vec3::Y * 2.2;
    d.quad([l, r, r + t, l + t], [c[0], c[1], c[2], 0.10]);
    d.line(l + t, r + t, 1.0, [c[0], c[1], c[2], 0.6]);
}

/// What a camera sees: four edges and the far side.
fn cone(d: &mut Draw3, p: Vec3, f: Vec3, fov: f32, len: f32, c: C, fill: bool) {
    let r = f.cross(Vec3::Y).normalize_or(Vec3::X);
    let u = r.cross(f);
    let (h, w) = ((fov * 0.5).tan() * len, (fov * 0.5).tan() * len * 1.78);
    let q = [f * len - r * w + u * h, f * len + r * w + u * h, f * len + r * w - u * h, f * len - r * w - u * h].map(|v| p + v);
    for a in q {
        d.line(p, a, 1.5, [c[0], c[1], c[2], c[3] * 0.8]);
    }
    d.path(&q, true, 1.5, c);
    if fill {
        for k in 0..4 {
            d.tri([p, q[k], q[(k + 1) % 4]], [c[0], c[1], c[2], 0.06]);
        }
    }
}

fn wire_box(d: &mut Draw3, m: &Mat4, lo: Vec3, hi: Vec3, c: C, w: f32) {
    let p = |i: usize| m.transform_point3(Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z }));
    for (a, b) in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
        d.line(p(a), p(b), w, c);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_flight_passes_its_views_at_their_times() {
        let k = vec![(Vec3::ZERO, Vec3::Z, 40.0, 0.0), (Vec3::X * 10.0, Vec3::Z, 60.0, 2.0), (Vec3::X * 40.0, Vec3::Z, 30.0, 5.0)];
        for v in &k {
            let (p, _, f) = flight_at(&k, v.3);
            assert!(p.distance(v.0) < 1e-3 && (f - v.2).abs() < 1e-3, "{p:?} {f}");
        }
        assert!(flight_at(&k, 1.0).0.x > 3.0);
        assert!(flight_at(&k, 99.0).0.distance(k[2].0) < 1e-3);
    }

    #[test]
    fn a_ray_meets_a_turned_box() {
        let m = place(Vec3::new(10.0, 0.0, 0.0), 90.0, 0.0, 0.0, 2.0);
        // 2 x 1 x 4 m before scale, its length along x now
        let (lo, hi) = (Vec3::new(-1.0, 0.0, -2.0), Vec3::new(1.0, 1.0, 2.0));
        let t = ray_box(&m, Vec3::new(0.0, 1.0, 0.0), Vec3::X, lo, hi).unwrap();
        assert!((t - 6.0).abs() < 1e-3, "{t}");
        assert!(ray_box(&m, Vec3::new(0.0, 1.0, 3.0), Vec3::X, lo, hi).is_none());
    }
}
