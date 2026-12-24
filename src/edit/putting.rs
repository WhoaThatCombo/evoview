//! The newer tools in the window: road paint, crossings, sets, the brush for
//! things, the pit lane, the racing line and the cameras played through; and
//! their panels.

use super::gui::Gui;
use super::kinds;
use super::marks::{self, MARKS};
use super::ops::flat;
use super::project::{dir_of, right_of, yaw_of, Object};
use super::racing::{self, RaceLine};
use super::roadwork::PIECES;
use super::things::{self, Body};
use super::tools::{colour, Drag};
use super::ui::Act;
use super::view::Editor;
use super::{Sel, Tool};
use crate::hud::{theme as t, Weight};
use glam::Vec3;
use std::sync::Arc;

type C = super::gui::C;
const WHITE: C = [1.0, 1.0, 1.0, 0.9];

/// The TV cameras played through: seconds into the lap, the camera now, its
/// view so far.
#[derive(Clone, Debug)]
pub struct Tv {
    pub t: f32,
    cam: String,
    fov: f32,
    look: Vec3,
    /// how fast time goes
    pub speed: f32,
}

/// When the sun comes up and goes down on the clock's day, in minutes.
fn sun_times(c: &crate::sky::Clock) -> (f64, f64) {
    let up = |m: usize| crate::sky::sun_angles(&crate::sky::Clock { minutes: m as f64 * 5.0, ..*c }).1 < 90.0;
    let day: Vec<bool> = (0..288).map(up).collect();
    // (where it does not at all: six and six)
    let turn = |to: bool| (1..288).find(|m| day[*m] == to && day[m - 1] != to).map(|m| m as f64 * 5.0);
    (turn(true).unwrap_or(360.0), turn(false).unwrap_or(1080.0))
}

impl Editor {
    /// The place and heading being chosen: a click, turned while held. Some
    /// with true when the button was let go.
    fn chosen(&mut self, free: bool) -> Option<(Vec3, Option<f32>, bool)> {
        let i = self.inp.clone();
        let h = self.t.at.filter(|_| free || self.t.drag.is_some())?;
        if i.click && free {
            self.t.drag = Some(Drag::Put { at: h.p, yaw: None });
        }
        if let Some(Drag::Put { at, yaw }) = &mut self.t.drag {
            let far = (i.m[0] - self.t.down[0]).hypot(i.m[1] - self.t.down[1]) > 14.0;
            if (far || yaw.is_some()) && flat(h.p, *at) > 0.3 {
                let v = yaw_of(h.p - *at);
                *yaw = Some(if i.ctrl { (v / 15.0).round() * 15.0 } else { v });
            }
            let out = (*at, *yaw, i.up);
            if i.up {
                self.t.drag = None;
            }
            return Some(out);
        }
        Some((h.p, None, false))
    }

    pub fn marking(&mut self, k: usize, free: bool) {
        let view = self.cam.yaw.to_degrees();
        let Some((at, yaw, done)) = self.chosen(free) else { return };
        let kind = MARKS[k].0;
        if done {
            self.c.mark(kind, at, yaw, view);
            return;
        }
        let (id, p, yaw) = self.c.mark_at(kind, at, yaw, view);
        let h = self.c.world.probe(p.x, p.z, p.y + 2.0);
        let m = marks::matrix(h.map_or(p, |h| h.p), yaw, h.map_or(Vec3::Y, |h| h.n));
        for q in marks::outline(&id) {
            let q: Vec<Vec3> = q.iter().map(|v| m.transform_point3(*v + Vec3::Y * 0.03)).collect();
            for k in 1..q.len() - 1 {
                self.d3.tri([q[0], q[k], q[k + 1]], [1.0, 1.0, 1.0, 0.75]);
            }
        }
    }

    pub fn piecing(&mut self, k: usize, free: bool) {
        let view = self.cam.yaw.to_degrees();
        let Some((at, yaw, done)) = self.chosen(free) else { return };
        let what = PIECES[k].0;
        if done {
            self.c.piece(what, at, yaw.unwrap_or(view));
            return;
        }
        // how it would lie
        let near = self.c.road_near(at, None);
        let c = colour(0xffc46b, 0.95);
        let up = Vec3::Y * 0.4;
        let mid = if what == "round" {
            self.c.s.junctions.iter().map(|j| j.pos).filter(|p| flat(*p, at) < 14.0).min_by(|a, b| flat(*a, at).total_cmp(&flat(*b, at)))
        } else { None }.or(near.as_ref().map(|n| n.1)).unwrap_or(at);
        let f = match &near {
            Some((id, _, s)) => self.c.s.roads.iter().position(|r| r.id == *id).and_then(|i| self.c.world.curves[i].at(*s)).map_or(dir_of(view), |q| q.fwd),
            None => dir_of(yaw.unwrap_or(view)),
        };
        let f = Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::Z);
        let r = right_of(f);
        if what == "round" {
            self.d3.ring(mid + up, Vec3::X, Vec3::Z, 13.5, 3.0, c);
            self.d3.ring(mid + up, Vec3::X, Vec3::Z, 20.5, 3.0, c);
            if near.is_none() {
                for d in [f, -f, r, -r] {
                    self.d3.line(mid + up + d * 20.5, mid + up + d * 60.0, 4.0, c);
                }
            }
        } else {
            let side = if near.is_some() && (at - mid).dot(r) < 0.0 { -r } else { r };
            if near.is_none() {
                self.d3.line(mid + up - f * 45.0, mid + up + f * 45.0, 5.0, c);
            }
            self.d3.line(mid + up - side * if what == "cross" { 45.0 } else { 0.0 }, mid + up + side * 45.0, 5.0, c);
        }
    }

    pub fn setting(&mut self, k: usize, free: bool) {
        let view = self.cam.yaw.to_degrees();
        let Some((at, yaw, done)) = self.chosen(free) else { return };
        let Some(set) = self.c.sets.get(k).cloned() else { return self.c.set_tool(Tool::Select) };
        let (p, yaw) = self.c.set_at(&set, at, yaw, view);
        if done {
            self.c.put_set(&set, p, yaw, &format!("Put down: {}", set.name));
            // (the next click is the next one: nothing is in the way)
            return;
        }
        let r = set.reach().min(80.0);
        let c = colour(0x9ad1ff, 0.9);
        self.d3.ring(p + Vec3::Y * 0.2, Vec3::X, Vec3::Z, r, 2.0, c);
        let f = dir_of(yaw);
        self.d3.line(p + Vec3::Y * 0.2 + f * r, p + Vec3::Y * 0.2 + f * (r + 5.0), 3.0, c);
        self.d3.cone(p + Vec3::Y * 0.2 + f * (r + 5.0), f, 0.9, 2.0, c);
        let turn = |q: Vec3| { let mut o = Object::new("", q, 0.0); o.turn(Vec3::ZERO, yaw); o.pos + p };
        let on = |w: &super::world::World, q: Vec3| { let y = q.y - p.y; w.probe(q.x, q.z, p.y + 40.0).map_or(q, |h| Vec3::new(q.x, h.p.y + y, q.z)) };
        for o in set.objects.iter().take(400) {
            let mut o = o.clone();
            o.pos = on(&self.c.world, turn(o.pos));
            o.yaw += yaw;
            let w = &self.c.world;
            o.edit_points(|_, q| *q = on(w, turn(*q)));
            for i in things::items(&o, &self.c.lib, &self.c.world) {
                let t = if matches!(i.body, Body::Asset(_)) { [1.0, 1.0, 1.0, 0.2] } else { [i.tint[0], i.tint[1], i.tint[2], i.tint[3].max(0.5)] };
                self.t.ghosts.push((i.body, i.at, t));
            }
        }
        for q in &set.roads {
            let pts: Vec<Vec3> = q.nodes.iter().map(|n| on(&self.c.world, turn(n.pos)) + Vec3::Y * 0.4).collect();
            self.d3.path(&pts, q.closed, 4.0, colour(0xffc46b, 0.9));
        }
    }

    /// The brush for things: held down it strews, with Shift it takes away.
    pub fn strewing(&mut self, free: bool) {
        let i = self.inp.clone();
        let Some(h) = self.t.at.filter(|_| free || self.t.drag.is_some()) else { return };
        let r = self.c.opts.radius.min(80.0);
        let p: Vec<Vec3> = (0..64).map(|k| {
            let (s, c) = (k as f32 / 64.0 * std::f32::consts::TAU).sin_cos();
            let q = h.p + Vec3::new(c, 0.0, s) * r;
            self.c.world.probe(q.x, q.z, h.p.y + 60.0).map_or(q, |h| h.p + Vec3::Y * 0.15)
        }).collect();
        self.d3.path(&p, true, 2.5, colour(if i.shift { 0xff8a7a } else { 0xa8e08a }, 0.95));
        if i.click && free {
            self.t.drag = Some(Drag::Stroke { level: h.p.y, done: false });
        }
        let Some(Drag::Stroke { done, .. }) = &self.t.drag else { return };
        let mut any = *done;
        if i.left {
            any |= if i.shift { self.c.unstrew(h.p, r) } else { self.c.strew(h.p, r, &mut self.seed) };
        }
        self.t.drag = Some(Drag::Stroke { level: h.p.y, done: any });
        if i.up {
            if any {
                self.c.commit(if i.shift { "Take strewn things away" } else { "Strew things" });
            }
            self.t.drag = None;
        }
    }

    /// A pit lane in two clicks.
    pub fn pitting(&mut self, free: bool) {
        let i = self.inp.clone();
        let Some(h) = self.t.at.filter(|_| free) else { return };
        let Some((_, l)) = self.c.lap_line() else {
            if i.click {
                self.c.warn("Draw the lap first: the pit lane leaves it and comes back to it");
            }
            return;
        };
        let near = |p: Vec3| l.nearest(p).map(|(k, u, side)| (l.lerp(k, u), side));
        let c = colour(0x58b7ff, 1.0);
        let up = Vec3::Y * 0.4;
        if let Some((q, side)) = near(h.p) {
            let w = q.width * 0.5;
            self.d3.line(q.at(-w, 0.0) + up, q.at(w, 0.0) + up, 4.0, c);
            match self.c.draft.first().copied().and_then(|a| near(a)) {
                None => self.d3.cone(q.pos + up + q.fwd * 3.0, q.fwd, 1.0, 2.4, c),
                Some((a, _)) => {
                    // the lane as it would run
                    let len = if l.closed { (q.s - a.s).rem_euclid(l.len) } else { (q.s - a.s).max(0.0) };
                    let k = if side.abs() > 2.0 { side.signum() } else { 1.0 };
                    let bad = !(120.0..1200.0).contains(&len) || (l.closed && len > l.len * 0.6);
                    let c = if bad { colour(0xff6a5a, 1.0) } else { c };
                    let far = a.width * 0.5 + 17.0;
                    let n = (len / 8.0).ceil().clamp(2.0, 200.0) as usize;
                    let e = |u: f32| { let v = (u.min(1.0 - u) / 0.22).min(1.0); v * v * (3.0 - 2.0 * v) };
                    let p: Vec<Vec3> = (0..=n).filter_map(|j| { let u = j as f32 / n as f32; l.at(a.s + len * u).map(|s| s.at(k * far * e(u), 0.0) + up) }).collect();
                    self.d3.path(&p, false, 6.0, c);
                    self.ui.mouse_note = Some(if bad { "120 m to 1200 m, the way the lap goes".into() } else { format!("{len:.0} m") });
                }
            }
        }
        if i.click {
            if let Some(a) = self.c.draft.first().copied() {
                if self.c.pits_between(a, h.p) {
                    self.c.draft.clear();
                    self.c.set_tool(Tool::Select);
                }
            } else {
                self.c.draft.push(h.p);
            }
        }
    }

    // -------------------------------------------------- the line, the lap --

    /// The racing line of the lap as it is now.
    pub fn race_line(&mut self) -> Option<Arc<RaceLine>> {
        let rev = self.c.world.rev;
        if self.line.as_ref().map_or(true, |l| l.0 != rev) {
            let (_, l) = self.c.lap_line()?;
            self.line = Some((rev, Arc::new(racing::line(&l))));
        }
        self.line.as_ref().map(|l| l.1.clone()).filter(|l| l.p.len() > 7)
    }

    /// The line over the road: green where a car pulls, red where it brakes.
    pub fn draw_line(&mut self) {
        if !self.c.opts.line || self.filming() || self.inp.left && matches!(self.t.drag, Some(Drag::Items { .. } | Drag::Handle { .. })) {
            return;
        }
        let Some(l) = self.race_line() else { return };
        let n = l.p.len();
        let eye = self.cam.eye();
        let far = self.cam.top.map_or(1500.0, |h| h * 3.0);
        for i in 0..if l.closed { n } else { n - 1 } {
            let j = (i + 1) % n;
            if l.p[i].distance(eye) > far {
                continue;
            }
            let a = (l.v[j].powi(2) - l.v[i].powi(2)) / (2.0 * l.p[i].distance(l.p[j]).max(0.1));
            let c = if a < -1.5 { [0.95, 0.12, 0.05, 0.95] } else if a > 0.6 { [0.15, 0.85, 0.25, 0.9] } else { [0.95, 0.75, 0.1, 0.9] };
            self.d3.line(l.p[i] + Vec3::Y * 0.12, l.p[j] + Vec3::Y * 0.12, 4.0, c);
        }
    }

    /// The car drives the lap by itself, timed.
    pub fn ai_lap(&mut self) {
        let Some(l) = self.race_line() else {
            return self.c.warn("There is no lap to drive: draw a road that goes round");
        };
        self.auto = true;
        self.auto_line = Some(l);
        self.test();
    }

    /// Where the AI's lap begins: a little before the start line.
    pub fn ai_place(&self) -> Option<(Vec3, f32)> {
        let l = self.auto_line.as_ref()?;
        let (_, c) = self.c.lap_line()?;
        let s = self.c.s.objects.iter().find(|o| o.kind == "start_line").and_then(|o| c.nearest(o.pos)).map_or(0.0, |(i, u, _)| c.lerp(i, u).s);
        let s = if c.closed { (s - 40.0).rem_euclid(c.len) } else { (s - 25.0).max(3.0) };
        let i = l.at.partition_point(|x| *x <= s).clamp(1, l.p.len()) - 1;
        let j = (i + 1) % l.p.len();
        Some((l.p[i], yaw_of(l.p[j] - l.p[i])))
    }

    pub fn play_cameras(&mut self) {
        if self.tv.take().is_some() {
            return self.tv_over();
        }
        if !self.c.s.objects.iter().any(|o| o.kind == "tv_camera") {
            return self.c.warn("There are no TV cameras yet: \"Cameras all round the lap\" puts them there");
        }
        let Some(l) = self.race_line() else { return self.c.warn("There is no lap for the cameras to follow a car on") };
        // from the camera that is picked, else from the start
        let at = self.c.sel.first().and_then(|s| self.c.s.object(s.id())).filter(|o| o.kind == "tv_camera").map(|o| o.f("from", 0.0));
        let at = at.or_else(|| { let (_, c) = self.c.lap_line()?; let o = self.c.s.objects.iter().find(|o| o.kind == "start_line")?; let (i, u, _) = c.nearest(o.pos)?; Some(c.lerp(i, u).s - 30.0) }).unwrap_or(0.0);
        self.tv = Some(Tv { t: l.when(at), cam: String::new(), fov: 40.0, look: Vec3::ZERO, speed: 1.0 });
        self.look_out();
        self.cam.top = None;
        self.wake();
    }

    fn tv_over(&mut self) {
        self.tv = None;
        self.look_out();
        self.cam.fov = super::view::OWN_FOV;
        self.wake();
    }

    pub fn tv_step(&mut self, dt: f32) {
        let Some(mut v) = self.tv.take() else { return };
        let Some(l) = self.race_line() else { return self.tv_over() };
        if self.inp.keys.contains(&winit::keyboard::KeyCode::Escape) || self.inp.rclick {
            self.inp.keys.clear();
            return self.tv_over();
        }
        v.t += dt * v.speed;
        if !l.closed && v.t > l.time {
            return self.tv_over();
        }
        let Some((p, way, s, kmh)) = l.car(v.t) else { return self.tv_over() };
        let set = self.c.sel.first().and_then(|s| self.c.s.object(s.id())).filter(|o| o.kind == "tv_camera").map_or(1, |o| o.f("set", 1.0) as i64);
        let cam = self.c.camera_for(s, set).or_else(|| self.c.s.objects.iter().filter(|o| o.kind == "tv_camera").min_by(|a, b| a.pos.distance(p).total_cmp(&b.pos.distance(p)))).cloned();
        let Some(o) = cam else { return self.tv_over() };
        let aim = o.v("target").unwrap_or(p + Vec3::Y * 0.6);
        // near it looks wide, far off long, as set on the camera
        let d = o.pos.distance(p);
        let (near, far) = (o.f("fov_near", 40.0), o.f("fov_far", 8.0));
        let want = near + (far - near) * ((d - 12.0) / 180.0).clamp(0.0, 1.0);
        if v.cam != o.id {
            (v.cam, v.fov, v.look) = (o.id.clone(), want, aim);
        }
        let k = 1.0 - (-dt * 6.0).exp();
        v.fov += (want - v.fov) * k;
        v.look += (aim - v.look) * (1.0 - (-dt * 14.0).exp());
        self.cam.look_at(o.pos, v.look);
        self.cam.fov = v.fov.to_radians().clamp(0.03, 1.6);
        // the car it films, with its shadow under it
        self.shadows = true;
        self.t.ghosts.push((Body::Car, super::library::place(p, yaw_of(way), 0.0, 0.0, 1.0), [0.75, 0.05, 0.04, 0.9]));
        self.tv_said = format!("{}   {}   {:.0} km/h", kinds::label(&o, &self.c.lib), racing::clock(v.t.rem_euclid(l.time.max(1.0))), kmh * 3.6);
        self.tv = Some(v);
        self.wake();
    }

    // -------------------------------------------------------------- panels --

    /// More ways to put things down than the kinds have: sets and the brush.
    pub fn extra_rows(&mut self, g: &mut Gui, acts: &mut Vec<Act>, group: &str, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let rows: &[(&str, &str, char, Tool)] = match group {
            "Things" => &[("Set", "a farm, a car park, a village corner; and your own", '\u{F168}', Tool::Set(usize::MAX)), ("Brush", "trees, bushes and rocks, held down like a spray can", '\u{E771}', Tool::Strew)],
            "Start" => &[("Pit lane, by two clicks", "where it leaves the lap and where it comes back", '\u{E804}', Tool::Pits)],
            _ => &[],
        };
        for (name, about, icon, tool) in rows {
            let on = std::mem::discriminant(tool) == std::mem::discriminant(&self.c.tool);
            let r = [x - 4.0 * s, y, w + 8.0 * s, 34.0 * s];
            let over = g.over(r);
            if on || over {
                g.round(r, 5.0, if on { t::accent(0.9) } else { t::hex(0x2f3642, 1.0) });
            }
            g.icon(*icon, [x, y, 24.0 * s, r[3]], 15.0, if on { [1.0; 4] } else { t::hex(0x9ad1ff, 1.0) });
            g.line(name, [x + 30.0 * s, y + 1.0 * s, w - 30.0 * s, 18.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
            g.line(about, [x + 30.0 * s, y + 16.0 * s, w - 30.0 * s, 16.0 * s], 10.5, Weight::Regular, if on { [1.0, 1.0, 1.0, 0.85] } else { t::dim(1.0) });
            if over && g.i.click {
                acts.push(Act::Tool(if matches!(tool, Tool::Set(_)) { Tool::Set(self.ui.set.min(self.c.sets.len().saturating_sub(1))) } else { *tool }));
            }
            y += 36.0 * s;
        }
        y
    }

    /// The sets, to pick one from.
    pub fn sets_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, k: usize, x: f32, mut y: f32, w: f32, end: f32) -> f32 {
        let s = g.s;
        self.ui.set = k;
        let rh = 38.0 * s;
        let n = self.c.sets.len();
        let view = (n as f32 * rh).min((end - y - 40.0 * s).max(rh * 3.0));
        let mut at = *g.k.scroll.get("sets").unwrap_or(&0.0);
        if g.over([x, y, w, view]) {
            at -= g.i.wheel * rh;
        }
        at = (at.clamp(0.0, (n as f32 * rh - view).max(0.0)) / rh).round() * rh;
        g.k.scroll.insert("sets", at);
        let mut gone = None;
        for (i, q) in self.c.sets.iter().enumerate().skip((at / rh) as usize).take((view / rh + 0.01) as usize) {
            let r = [x, y + (i as f32 * rh - at), w, rh - 3.0 * s];
            let (me, over) = (i == k, g.over(r));
            g.round(r, 5.0, if me { t::accent(0.85) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x242932, 1.0) });
            let own = q.file.is_some();
            g.line(&q.name, [r[0] + 10.0 * s, r[1] + 1.0 * s, w - 40.0 * s, 18.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
            let about = if own { format!("your own, {} thing{}", q.objects.len() + q.roads.len(), if q.objects.len() + q.roads.len() == 1 { "" } else { "s" }) } else { q.about.clone() };
            g.line(&about, [r[0] + 10.0 * s, r[1] + 17.0 * s, w - 40.0 * s, 16.0 * s], 10.5, Weight::Regular, if me { [1.0, 1.0, 1.0, 0.85] } else { t::dim(1.0) });
            let del = [r[0] + w - 28.0 * s, r[1], 26.0 * s, r[3]];
            if own && over {
                g.icon('\u{E74D}', del, 12.0, if g.over(del) { t::red(1.0) } else { t::label(1.0) });
                g.tip(del, "Take this set out of the list (the file goes to the recycle bin's place: sets\\old)");
            }
            if over && g.i.click {
                if own && g.over(del) { gone = Some(i) } else { acts.push(Act::Tool(Tool::Set(i))) }
            }
        }
        if let Some(i) = gone {
            self.drop_set(i);
        }
        y += view + 6.0 * s;
        g.wrap("Pick things on the map and press \"Keep as a set\": it is then here, on every map.", x, y, w, 11.5, t::dim(1.0));
        y + 34.0 * s
    }

    /// Keeps what is picked under a name.
    pub fn keep_set(&mut self, name: &str) {
        let name = name.trim();
        if name.is_empty() {
            return;
        }
        let mut set = self.c.keep(name);
        if set.is_empty() {
            return self.c.warn("Pick the things that belong together first");
        }
        if let Some(d) = self.known.sets_dir() {
            let _ = std::fs::create_dir_all(&d);
            let base = super::project::clean_id(name);
            let f = (0..).map(|n| d.join(if n == 0 { format!("{base}.json") } else { format!("{base}_{n}.json") })).find(|f| !f.exists()).unwrap();
            if let Err(e) = std::fs::write(&f, serde_json::to_vec_pretty(&set.to_json()).unwrap()) {
                return self.c.warn(format!("The set could not be written: {e}"));
            }
            set.file = Some(f);
        }
        self.c.sets.push(set);
        self.c.say(format!("\"{name}\" is with the sets now: Things, Set"));
    }

    fn drop_set(&mut self, i: usize) {
        let Some(f) = self.c.sets.get(i).and_then(|s| s.file.clone()) else { return };
        // (not away for good: a slip of the mouse)
        if let Some(d) = f.parent().map(|d| d.join("old")) {
            let _ = std::fs::create_dir_all(&d);
            if std::fs::rename(&f, d.join(f.file_name().unwrap_or_default())).is_err() {
                return self.c.warn("The set could not be taken away");
            }
        }
        self.c.sets.remove(i);
        self.c.set_tool(Tool::Select);
    }

    /// Crossings and paint, under the kinds of road.
    pub fn pieces_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        y += 6.0 * s;
        g.title(x, y, "Put in");
        y += 19.0 * s;
        let b = (w - 6.0 * s) / 3.0;
        for (i, (_, name, _, tip)) in PIECES.iter().enumerate() {
            let r = [x + i as f32 * (b + 3.0 * s), y, b, 50.0 * s];
            let (on, over) = (self.c.tool == Tool::Piece(i), g.over(r));
            g.round(r, 6.0, if on { t::accent(0.95) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) });
            // (a little picture of it)
            let (c, m) = (t::fg(0.95), [r[0] + b * 0.5, r[1] + 17.0 * s]);
            let z = 4.0 * s;
            match i {
                0 => { g.rect([m[0] - 13.0 * s, m[1] - z * 0.5, 26.0 * s, z], c); g.rect([m[0] - z * 0.5, m[1], z, 12.0 * s], c); }
                1 => { g.rect([m[0] - 13.0 * s, m[1] - z * 0.5, 26.0 * s, z], c); g.rect([m[0] - z * 0.5, m[1] - 12.0 * s, z, 24.0 * s], c); }
                _ => {
                    g.rect([m[0] - 14.0 * s, m[1] - z * 0.5, 28.0 * s, z], c);
                    g.rect([m[0] - z * 0.5, m[1] - 13.0 * s, z, 26.0 * s], c);
                    g.round([m[0] - 9.0 * s, m[1] - 9.0 * s, 18.0 * s, 18.0 * s], 9.0, c);
                    g.round([m[0] - 4.5 * s, m[1] - 4.5 * s, 9.0 * s, 9.0 * s], 4.5, if on { t::accent(1.0) } else { t::hex(0x2a303b, 1.0) });
                }
            }
            g.centre(name, [r[0], r[1] + 32.0 * s, b, 16.0 * s], 11.0, Weight::Semibold, t::fg(1.0));
            g.tip(r, tip);
            if over && g.i.click {
                acts.push(Act::Tool(Tool::Piece(i)));
            }
        }
        y += 58.0 * s;
        g.title(x, y, "Paint on the road");
        y += 19.0 * s;
        let b = (w - 3.0 * s) / 2.0;
        for (i, (_, name, tip)) in MARKS.iter().enumerate() {
            let r = [x + (i % 2) as f32 * (b + 3.0 * s), y + (i / 2) as f32 * 29.0 * s, b, 26.0 * s];
            if g.button(r, name, None, self.c.tool == Tool::Mark(i)) {
                acts.push(Act::Tool(Tool::Mark(i)));
            }
            g.tip(r, tip);
        }
        y + (MARKS.len().div_ceil(2)) as f32 * 29.0 * s + 6.0 * s
    }

    /// What the map looks like at another hour, and in the rain. Nothing of
    /// it is kept in the map.
    pub fn light_box(&mut self, g: &mut Gui) {
        let s = g.s;
        let r = [g.w - (326.0 + 312.0) * s, 64.0 * s, 312.0 * s, 178.0 * s];
        g.panel(r, 8.0);
        let (x, w) = (r[0] + 14.0 * s, r[2] - 28.0 * s);
        let mut y = r[1] + 10.0 * s;
        g.title(x, y, "Time of day");
        y += 20.0 * s;
        let c = crate::sky::clock();
        let (up, down) = sun_times(&c);
        let hours = [("Dawn", up + 10.0), ("Day", 14.5 * 60.0), ("Dusk", down - 5.0), ("Night", 22.5 * 60.0_f64.max((down + 60.0) / 22.5))];
        let names: Vec<&str> = hours.iter().map(|h| h.0).collect();
        let now = hours.iter().position(|h| (h.1 - c.minutes).abs() < 2.0);
        let mut set: Option<(f64, f32)> = None;
        if let Some(i) = g.choice([x, y, w, 27.0 * s], &names, now) {
            set = Some((hours[i].1, self.rain));
        }
        y += 33.0 * s;
        let m = c.minutes.round() as u32;
        if let Some(v) = g.slider([x, y, w, 36.0 * s], "light_hour", "Hour", c.minutes as f32 / 60.0, 0.0, 23.95, &format!("{}:{:02}", m / 60, m % 60)) {
            // (in steps of five minutes)
            set = Some(((v as f64 * 12.0).round() * 5.0, self.rain));
        }
        y += 43.0 * s;
        g.title(x, y, "Weather");
        y += 20.0 * s;
        if let Some(i) = g.choice([x, y, w, 27.0 * s], &["Dry", "Rain", "Heavy rain"], Some(if self.rain <= 0.0 { 0 } else if self.rain < 0.9 { 1 } else { 2 })) {
            set = Some((c.minutes, [0.0, 0.45, 1.0][i]));
        }
        g.tip([x, y, w, 27.0 * s], "Only to look at and to test drive: in the game the session says what the weather is");
        if let Some((m, rain)) = set {
            self.light(m, rain);
        }
    }

    /// Several things picked: in a line, the same distance, kept as a set.
    pub fn many_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let n = self.c.sel.iter().filter(|q| matches!(q, Sel::Object(_))).count();
        if n >= 2 {
            let b = (w - 6.0 * s) / 3.0;
            for (i, (name, what, tip)) in [("In a line", "align", "Onto the line between the two farthest"), ("Even gaps", "even", "In a line, the same distance apart"), ("Same way", "sameway", "All turned like the first one picked")].iter().enumerate() {
                let r = [x + i as f32 * (b + 3.0 * s), y, b, 27.0 * s];
                if g.button(r, name, None, false) {
                    acts.push(Act::Do(what));
                }
                g.tip(r, tip);
            }
            y += 33.0 * s;
        }
        if n + self.c.sel.iter().filter(|q| matches!(q, Sel::Road(_))).count() >= 2 {
            g.line("Keep as a set", [x, y, 90.0 * s, 26.0 * s], 12.5, Weight::Regular, t::label(1.0));
            if let Some(v) = g.field([x + 94.0 * s, y, w - 94.0 * s, 26.0 * s], "set_name", "", "its name") {
                self.keep_set(&v);
            }
            y += 34.0 * s;
        }
        y
    }
}
