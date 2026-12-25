//! The editor's panels: the tools along the top, what is on the map on the
//! left, what is picked (or the tool's settings) on the right, and a line at
//! the bottom that says what a click does.

use super::gui::{Gui, C};
use super::kinds::{self, Edit, Kind, Shape, KINDS};
use super::project::{num, wrap_deg};
use super::roads::{self, EDGES, MARKINGS, PRESETS, SURFACES};
use super::terrain::{self, Brush};
use super::things;
use super::tools::{own_no, Drag};
use super::view::{Ask, Editor};
use super::{Sel, Tool};
use crate::hud::{theme as t, Hud, Weight};
use glam::Vec3;
use serde_json::{json, Value};
use std::collections::HashSet;

pub const GREEN: C = [0.03, 0.27, 0.10, 1.0];

/// Pixels a unit of the panels: 1 on a 1080 line screen.
pub fn scale(size: (u32, u32)) -> f32 {
    (size.1 as f32 / 1080.0).min(size.0 as f32 / 1500.0).clamp(0.62, 3.0)
}

/// The groups along the top that put things down.
pub const GROUPS: &[(&str, char, &[&str], &str)] = &[
    ("Start", '\u{E7C1}', &["start_line", "grid_spot", "hotlap_start", "pit_spot", "pit_zone", "sector_line", "finish_line", "drs_zone"], "Start line, grid, pits, sectors"),
    ("Free roam", '\u{E707}', &["freeroam_place"], "Places to start from"),
    ("Things", '\u{E7B8}', &["prop", "line_of_props", "scatter", "clear_area"], "Barriers, signs, buildings, trees"),
    ("Cameras", '\u{E714}', &["tv_camera", "flyover_camera"], "TV cameras and flyovers"),
    ("Lights", '\u{EA80}', &["light"], "Lights for the night"),
    ("Life", '\u{E716}', &["person", "crowd", "fence_crowd", "walkway", "figure", "herd", "parked_car", "sound"], "People, animals, parked cars, sounds"),
];

const GROUND: &[(Tool, &str, char, &str)] = &[
    (Tool::Brush(Brush::Raise), "Raise", '\u{E74A}', "Hold the mouse down to raise the ground"),
    (Tool::Brush(Brush::Lower), "Lower", '\u{E74B}', "Hold the mouse down to lower the ground"),
    (Tool::Brush(Brush::Smooth), "Smooth", '\u{E9D9}', "Takes bumps out"),
    (Tool::Brush(Brush::Flatten), "Level", '\u{E738}', "Makes the ground as high as where you press"),
    (Tool::Ramp, "Ramp", '\u{E8AD}', "Drag from one height to another"),
    (Tool::Brush(Brush::Noise), "Bumps", '\u{E9E9}', "Makes hills and hollows"),
    (Tool::Brush(Brush::Paint), "Paint", '\u{E790}', "Grass, gravel, sand, asphalt"),
];

#[derive(Default)]
pub struct Ui {
    /// which group's things are offered while putting down
    pub group: usize,
    pub hidden: HashSet<&'static str>,
    pub help: bool,
    /// no panels (H)
    pub off: bool,
    pub build_open: bool,
    /// every word of the builder's, not the four steps
    pub build_details: bool,
    /// what "Check my map" found, and of which state of the map
    pub check: Option<Vec<super::check::Finding>>,
    pub checked: u64,
    /// it was asked for by Build
    pub before_build: bool,
    /// the picked road from the side
    pub profile: bool,
    /// the light and the weather are being chosen
    pub light: bool,
    /// the set last put down
    pub set: usize,
    /// a word beside the mouse
    pub mouse_note: Option<String>,
    /// the library: which group, what is searched
    lib_group: Option<String>,
    lib_for: &'static str,
    lib_fav: bool,
    search: String,
    /// an open list of choices: the field it is for
    pick: Option<String>,
    /// the last message, while it fades
    said: Option<(String, bool)>,
}

/// What a panel asked for, done once all are drawn.
pub enum Act {
    Tool(Tool),
    Group(usize),
    Pick(Sel, bool),
    Go(Sel),
    Set(&'static str, Value, bool),
    Do(&'static str),
    Row(f32),
}

impl Editor {
    pub fn panels(&mut self, hud: &mut Hud, dt: f32) {
        let s = scale(self.size);
        let (w, h) = (self.size.0 as f32, self.size.1 as f32);
        let mut keep = std::mem::take(&mut self.keep);
        keep.tip = None;
        // typing takes the letters
        if let Some(k) = keep.typing.as_mut() {
            use winit::keyboard::KeyCode as K;
            if !self.inp.text.is_empty() {
                if std::mem::take(&mut k.fresh) {
                    k.text.clear();
                }
                k.text.push_str(&self.inp.text);
            }
            for q in &self.inp.keys {
                match q {
                    K::Backspace if k.fresh => k.text.clear(),
                    K::Backspace => { k.text.pop(); }
                    _ => {}
                }
                k.fresh = false;
            }
            if self.inp.keys.contains(&K::Escape) {
                keep.typing = None;
                self.inp.keys.clear();
            }
        }
        let inp = self.inp.clone();
        let mut acts = Vec::new();
        let mut g = Gui { h: hud, i: &inp, k: &mut keep, s, w, hh: h, dt, panels: Vec::new(), blocked: self.ask.is_some() || self.ui.help || self.bring.is_some() };
        // while the camera is turned or something dragged the panels sleep
        if matches!(self.t.drag, Some(_)) {
            g.blocked = true;
        }
        if !self.ui.off && !self.filming() {
            self.top(&mut g, &mut acts);
            self.list(&mut g, &mut acts);
            self.right(&mut g, &mut acts);
        }
        if self.ui.light && !self.ui.off && !self.filming() {
            self.light_box(&mut g);
        }
        self.bottom(&mut g);
        g.blocked = false;
        if self.ui.build_open {
            self.build_box(&mut g);
        }
        if self.ui.help {
            self.help_box(&mut g);
        }
        if self.ask.is_some() {
            self.ask_box(&mut g);
        }
        // the message of the moment
        if let Some((m, bad)) = self.c.said.take() {
            self.toast = (if bad { 6.0 } else { 3.2 } as f32).max(m.len() as f32 * 0.055);
            self.ui.said = Some((m, bad));
        }
        if self.toast > 0.0 {
            self.toast -= dt;
            if let Some((m, bad)) = self.ui.said.clone() {
                let a = (self.toast * 3.0).min(1.0);
                // (a long one in smaller letters)
                let px = (13.5 * w * 0.8 / g.text_w(&m, 13.5, Weight::Semibold).max(1.0)).clamp(9.0, 13.5);
                let tw = g.text_w(&m, px, Weight::Semibold);
                let up = if self.ui.build_open { 372.0 } else if self.ui.check.is_some() { 350.0 } else if self.ui.profile { 262.0 } else if self.steps.on { 176.0 } else { 84.0 };
                let r = [(w - tw) * 0.5 - 16.0 * s, h - up * s, tw + 32.0 * s, 34.0 * s];
                let bg = if bad { t::hex(0x8f2a22, 0.96 * a) } else { t::hex(0x2a303b, 0.96 * a) };
                g.round(r, 8.0, bg);
                g.centre(&m, r, px, Weight::Semibold, t::fg(a));
                self.wake();
            }
        }
        if let Some((tip, at)) = g.k.tip.clone() {
            let tw = g.text_w(&tip, 12.0, Weight::Regular);
            let x = at[0].min(w - tw - 24.0 * s);
            let r = [x, at[1] + 5.0 * s, tw + 16.0 * s, 24.0 * s];
            g.round(r, 4.0, t::hex(0x0e1014, 0.97));
            g.line(&tip, [r[0] + 8.0 * s, r[1], r[2], r[3]], 12.0, Weight::Regular, t::fg(1.0));
        }
        let over = g.panels.iter().any(|r| inp.m[0] >= r[0] && inp.m[0] < r[0] + r[2] && inp.m[1] >= r[1] && inp.m[1] < r[1] + r[3]);
        if g.k.rest.1 > 0.0 && g.k.rest.1 < 0.6 {
            self.wake();
        }
        self.t.over_ui = over || g.k.drag.is_some();
        self.keep = keep;
        acts.into_iter().for_each(|a| self.act(a));
    }

    fn act(&mut self, a: Act) {
        match a {
            Act::Tool(t) => {
                self.c.set_tool(t);
                if t == Tool::Road {
                    self.first_road();
                }
            }
            Act::Group(i) => {
                self.ui.group = i;
                self.c.set_tool(Tool::Place(kinds::index(GROUPS[i].2[0])));
            }
            Act::Pick(s, add) => {
                self.c.set_tool(Tool::Select);
                match self.c.sel.iter().position(|x| *x == s) {
                    Some(k) if add => { self.c.sel.remove(k); }
                    _ if add => self.c.sel.push(s),
                    _ => self.c.sel = vec![s],
                }
            }
            Act::Go(s) => {
                self.c.sel = vec![s];
                self.focus();
            }
            Act::Set(k, v, done) => {
                self.c.set_field(k, v);
                if done {
                    self.c.tidy_junctions();
                    self.c.commit(&format!("Change: {}", field_name(k)));
                }
            }
            Act::Row(side) => {
                if let Some(id) = self.c.sel.first().map(|s| s.id().to_string()) {
                    let out = 2.5;
                    if self.c.row_along(&id, side, out).is_some() {
                        self.c.say("The row stands beside the road: pick what it is made of on the right");
                    }
                }
            }
            Act::Do(w) => self.do_named(w),
        }
    }

    pub fn do_named(&mut self, w: &str) {
        let first = self.c.sel.first().cloned();
        let id = first.as_ref().map(|s| s.id().to_string()).unwrap_or_default();
        match w {
            "undo" => { self.c.undo(); }
            "redo" => { self.c.redo(); }
            "save" => self.save(),
            "test" => self.test(),
            "cars" => self.show_cars(),
            "scenery_back" => self.c.scenery_back(),
            "build" => if self.build.as_ref().is_some_and(|b| b.busy()) { self.ui.build_open = true } else if self.check_first() { self.start_build() },
            "build_now" => self.start_build(),
            "check" => self.check_now(),
            "tool_road" => { self.c.set_tool(Tool::Road); self.first_road(); }
            "tool_place" => { self.ui.group = GROUPS.iter().position(|q| q.0 == "Free roam").unwrap_or(0); self.c.set_tool(Tool::Place(kinds::index("freeroam_place"))); }
            "houses" => {
                let n = self.c.auto_houses(&id);
                self.c.say(if n > 0 { format!("{n} houses. Ctrl+Z takes them back; again: more, where there is room") } else { "There is no room for houses along this road".into() });
            }
            "steps_done" => self.steps_end(),
            "steps_open" => self.steps.open = true,
            "close_lap" => {
                if let Some(i) = self.c.lap_line().and_then(|l| l.0) {
                    self.c.close_road(&i);
                }
            }
            "profile" => self.ui.profile = !self.ui.profile,
            "level_road" => self.level_road(&id),
            "align" => { self.c.align(false); }
            "even" => { self.c.align(true); }
            "sameway" => { self.c.same_way(); }
            "share" => self.share(),
            "listen" => self.listen = !self.listen,
            "line" => self.c.opts.line = !self.c.opts.line,
            "ailap" => self.ai_lap(),
            "tv" => self.play_cameras(),
            "spans" => match self.c.auto_spans(&id) {
                (0, 0) => self.c.say("The road is nowhere 3 m over the ground, nor 8 m under it"),
                (t, b) => self.c.say(format!("{b} bridge{} and {t} tunnel{}", if b == 1 { "" } else { "s" }, if t == 1 { "" } else { "s" })),
            },
            "rails" => {
                let all: Vec<String> = if id.is_empty() { self.c.s.roads.iter().map(|r| r.id.clone()).collect() } else { vec![id] };
                let steps = self.c.undo.steps();
                let n: usize = all.iter().map(|r| self.c.rail_drops(r)).sum();
                self.c.undo.join(steps, "Guard rails where it goes down");
                if n == 0 {
                    self.c.say("It goes down nowhere beside it without a rail");
                }
            }
            "kerb" => if let Some(Sel::Node(r, n)) = first.clone() { self.c.kerb_here(&r, n); },
            "mirror" => { let r = self.cam.right(); self.c.mirror(r); }
            "turn90" => self.c.turn_by(90.0),
            "top" => self.toggle_top(),
            "night" => self.day_night(),
            "light" => self.ui.light = !self.ui.light,
            "file" => self.bring_pick(),
            "help" => self.ui.help = true,
            "delete" => { self.c.delete(); }
            "copy" => { self.c.duplicate(); }
            "ground" => self.c.to_ground(),
            "focus" => self.focus(),
            "look" => self.look_through(&id),
            "here" => self.put_here(&id),
            "play" => self.play = Some((id, 0.0)),
            "view" => {
                let (p, f) = (self.cam.eye(), self.cam.fwd());
                let at = self.c.world.ray(p, f).map_or(p + f * 60.0, |h| h.p);
                let fov = self.cam.fov.to_degrees();
                self.c.flyover_key(Some(&id), p, at, fov);
            }
            "unview" => {
                self.c.s.edit(&id, |o| if let Some(Value::Array(k)) = o.x.get_mut("keys") { k.pop(); });
                self.c.commit("Take the last view out");
            }
            "close" => self.c.close_road(&id),
            "open" => {
                self.c.s.edit_road(&id, |r| r.closed = false);
                self.c.commit("Open the loop");
            }
            "join" => { self.c.join_crossings(&id); }
            "smooth" => self.c.smooth_road(&id),
            "bank" => self.c.bank_road(&id, 8.0),
            "flat" => {
                self.c.s.edit_road(&id, |r| r.nodes.iter_mut().for_each(|n| n.bank = 0.0));
                self.c.commit("No banking");
            }
            "reverse" => self.c.reverse_road(&id),
            "lap" => {
                let closed = self.c.s.road(&id).is_some_and(|r| r.closed);
                let mut l = self.c.s.meta.get("layout").and_then(|l| l.as_object()).cloned().unwrap_or_default();
                l.insert("racing_line".into(), json!(id));
                l.insert("closed".into(), json!(closed));
                self.c.s.set_meta("layout", Value::Object(l));
                self.c.share_cameras();
                self.c.commit("The lap goes round this road");
            }
            "goon" => {
                // draws on from the picked end
                self.c.set_tool(Tool::Road);
                self.c.stop_drawing();
                if let Some(Sel::Node(r, n)) = &first {
                    self.c.drawing = Some((r.clone(), *n == 0));
                } else {
                    self.c.drawing = Some((id, false));
                }
            }
            "split" => if let Some(Sel::Node(r, n)) = &first { self.c.split_road(r, *n); },
            "bring" => { self.c.bring_in(&[]); }
            "ends_free" => {
                let v: Vec<_> = self.c.s.objects.iter().filter(|o| o.kind == "tv_camera" && o.id == id).map(|o| o.id.clone()).collect();
                for i in v {
                    self.c.s.edit(&i, |o| { o.x.remove("fixed"); });
                }
                self.c.share_cameras();
                self.c.commit("Share the lap between the cameras");
            }
            "auto_start" => { self.c.auto_start(); }
            "auto_pits" => { self.c.auto_pits(); }
            "auto_cams" => { self.c.auto_cameras(); }
            "flip" => {
                self.c.s.edit(&id, |o| {
                    let p: Vec<Vec3> = o.list("points").into_iter().rev().collect();
                    o.set_list("points", &p);
                });
                self.c.commit("Turn the row round");
            }
            "spot" => {
                // one more car spot beside the last
                self.c.s.edit(&id, |o| if let Some(Value::Array(a)) = o.x.get_mut("spots") {
                    if let Some(l) = a.last().cloned() {
                        let y = l.get(3).and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
                        if let Some(p) = super::project::as_vec(&l) {
                            let q = p + super::project::right_of(super::project::dir_of(y)) * 3.2;
                            a.push(json!([num(q.x), num(q.y), num(q.z), num(y)]));
                        }
                    }
                });
                self.c.commit("One more car spot");
            }
            "unspot" => {
                self.c.s.edit(&id, |o| if let Some(Value::Array(a)) = o.x.get_mut("spots") { if a.len() > 1 { a.pop(); } });
                self.c.commit("One car spot less");
            }
            _ => {}
        }
    }

    // --------------------------------------------------------------- top --

    fn top(&mut self, g: &mut Gui, acts: &mut Vec<Act>) {
        let s = g.s;
        let bar = [0.0, 0.0, g.w, 56.0 * s];
        g.rect(bar, t::hex(0x181b21, 0.985));
        g.rect([0.0, bar[3] - s.max(1.0), g.w, s.max(1.0)], t::line(1.0));
        g.panels.push(bar);
        // the map's name, and whether it is saved
        let name = self.c.s.meta_str("name").to_string();
        g.line(&name, [14.0 * s, 7.0 * s, 200.0 * s, 24.0 * s], 15.0, Weight::Semibold, t::fg(1.0));
        let dirty = self.c.unsaved();
        g.line(if dirty { "Not saved yet" } else { "Saved" }, [14.0 * s, 29.0 * s, 200.0 * s, 18.0 * s], 11.5, Weight::Regular, if dirty { t::gold(1.0) } else { t::dim(1.0) });
        let mut x = 226.0 * s;
        let mut tool = |g: &mut Gui, icon: char, name: &str, on: bool, tip: &str, x: &mut f32| -> bool {
            let bw = (g.text_w(name, 11.0, Weight::Semibold) + 16.0 * s).max(56.0 * s);
            let r = [*x, 4.0 * s, bw, 47.0 * s];
            let over = g.over(r);
            if on || over {
                g.round(r, 6.0, if on { t::accent(0.95) } else { t::hex(0x2f3642, 1.0) });
            }
            let c = if on { [1.0; 4] } else { t::fg(0.95) };
            g.icon(icon, [r[0], r[1] + 3.0 * s, bw, 25.0 * s], 18.0, c);
            g.centre(name, [r[0], r[1] + 28.0 * s, bw, 16.0 * s], 11.0, Weight::Semibold, c);
            g.tip(r, tip);
            *x += bw + 3.0 * s;
            over && g.i.click
        };
        let now = self.c.tool;
        if tool(g, '\u{E8B0}', "Select", now == Tool::Select, "Pick, move and turn things (1)", &mut x) {
            acts.push(Act::Tool(Tool::Select));
        }
        x += 9.0 * s;
        if tool(g, '\u{2}', "Road", matches!(now, Tool::Road | Tool::Mark(_) | Tool::Piece(_)), "Draw roads point by point (2)", &mut x) {
            acts.push(Act::Tool(Tool::Road));
        }
        if self.c.s.terrain.is_some() && tool(g, '\u{1}', "Ground", matches!(now, Tool::Brush(_) | Tool::Ramp), "Shape and paint the ground (3)", &mut x) {
            acts.push(Act::Tool(Tool::Brush(Brush::Raise)));
        }
        x += 9.0 * s;
        let in_group = match now { Tool::Place(k) => GROUPS.iter().position(|q| q.2.contains(&KINDS[k].id)), Tool::Set(_) | Tool::Strew => GROUPS.iter().position(|q| q.0 == "Things"), Tool::Pits => GROUPS.iter().position(|q| q.0 == "Start"), _ => None };
        if let Some(i) = in_group {
            self.ui.group = i;
        }
        for (i, q) in GROUPS.iter().enumerate() {
            if tool(g, q.1, q.0, in_group == Some(i), q.3, &mut x) {
                acts.push(Act::Group(i));
            }
        }
        // the right end, from the right
        let mut r = g.w - 12.0 * s;
        let mut put = |w: f32| {
            r -= w * s;
            let q = [r, 10.0 * s, w * s, 36.0 * s];
            r -= 7.0 * s;
            q
        };
        let q = put(92.0);
        let busy = self.build.as_ref().and_then(|b| b.part()).map(|p| format!("{:.0} %", p * 100.0));
        if g.big_button(q, busy.as_deref().unwrap_or("Build"), '\u{E90F}', t::hex(0x3a5f8a, 1.0)) {
            acts.push(Act::Do("build"));
        }
        g.tip(q, "Make the track for the game (F9)");
        let q = put(92.0);
        if g.big_button(q, "Test", '\u{E768}', GREEN) {
            acts.push(Act::Do("test"));
        }
        g.tip(q, "Drive the map now, from where you look (F5)");
        let car = self.car_name();
        let q = put(30.0);
        let over = g.over(q);
        g.round(q, 6.0, if over { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) });
        g.icon('\u{E804}', q, 16.0, t::fg(1.0));
        g.tip(q, &format!("Test drives the {car}. Click for another car (F6)"));
        if over && g.i.click {
            acts.push(Act::Do("cars"));
        }
        put(4.0);
        let (u, d) = self.c.undo.names();
        let (u, d) = (u.map(str::to_string), d.map(str::to_string));
        for (icon, what, tip) in [('\u{E897}', "help", "All keys (F1)".to_string()), ('\u{E74E}', "save", "Save (Ctrl+S)".into()),
                                  ('\u{E7A6}', "redo", d.as_ref().map_or("Nothing to do again".into(), |n| format!("Do again: {n} (Ctrl+Y)"))),
                                  ('\u{E7A7}', "undo", u.as_ref().map_or("Nothing to undo".into(), |n| format!("Undo: {n} (Ctrl+Z)"))),
                                  ('\u{E81E}', "top", if self.cam.top.is_some() { "Back into the map (T)".into() } else { "From above (T)".to_string() }),
                                  (if self.rain > 0.0 { '\u{EB42}' } else if self.is_night() { '\u{E708}' } else { '\u{E706}' }, "light", "Time of day and weather (N: day and night)".to_string())] {
            let q = put(34.0);
            let on = (what == "top" && self.cam.top.is_some()) || (what == "light" && self.ui.light);
            let dim = (what == "undo" && u.is_none()) || (what == "redo" && d.is_none()) || (what == "save" && !dirty);
            let over = g.over(q);
            if on || over {
                g.round(q, 5.0, if on { t::accent(0.95) } else { t::hex(0x2f3642, 1.0) });
            }
            g.icon(icon, q, 16.0, if dim { t::dim2(0.7) } else { t::fg(1.0) });
            // (a tip at the right edge comes in by itself)
            g.tip(q, &tip);
            if over && g.i.click {
                acts.push(Act::Do(what));
            }
        }
    }

    // -------------------------------------------------------------- left --

    fn list(&mut self, g: &mut Gui, acts: &mut Vec<Act>) {
        let s = g.s;
        let r = [10.0 * s, 66.0 * s, 226.0 * s, g.hh - 110.0 * s];
        // the groups: their name, whether shown, the things in them
        struct Row { sel: Option<Sel>, text: String, icon: char, colour: u32, head: Option<(&'static str, usize, bool)> }
        let mut rows: Vec<Row> = Vec::new();
        let open = |k: &std::collections::HashSet<String>, n: &str| k.contains(n);
        let roads = &self.c.s.roads;
        rows.push(Row { sel: None, text: "Roads".into(), icon: '\u{2}', colour: 0xe4e7ec, head: Some(("Roads", roads.len(), true)) });
        if open(&g.k.open, "Roads") {
            for q in roads.iter() {
                rows.push(Row { sel: Some(Sel::Road(q.id.clone())), text: q.name.clone(), icon: '\u{2}', colour: 0x9aa3ad, head: None });
            }
        }
        let mut groups: Vec<&'static str> = Vec::new();
        for k in KINDS {
            if !groups.contains(&k.group) {
                groups.push(k.group);
            }
        }
        groups.push(kinds::UNKNOWN.group);
        for n in groups {
            let mut v: Vec<_> = self.c.s.objects.iter().filter(|o| kinds::kind(&o.kind).group == n).collect();
            if v.is_empty() {
                continue;
            }
            let k = kinds::kind(&v[0].kind);
            rows.push(Row { sel: None, text: n.into(), icon: k.icon, colour: k.colour, head: Some((n, v.len(), !self.ui.hidden.contains(n))) });
            if open(&g.k.open, n) {
                v.sort_by_key(|o| (kinds::index(&o.kind), o.f("order", 0.0) as i64));
                for o in v {
                    let k = kinds::kind(&o.kind);
                    rows.push(Row { sel: Some(Sel::Object(o.id.clone())), text: kinds::label(o, &self.c.lib), icon: k.icon, colour: k.colour, head: None });
                }
            }
        }
        let own_left = (0..self.c.own.len()).filter(|i| self.c.own_left(*i)).map(|i| self.c.own[i].objects.len()).sum::<usize>();
        let rh = 25.0 * s;
        let foot = if own_left > 0 { 96.0 * s } else { 0.0 };
        let head = 32.0 * s;
        let want = head + rows.len() as f32 * rh + 8.0 * s + foot;
        let r = [r[0], r[1], r[2], want.min(r[3])];
        g.panel(r, 8.0);
        g.title(r[0] + 12.0 * s, r[1] + 10.0 * s, "On this map");
        let n = self.c.s.objects.len() + roads.len();
        g.right_text(&n.to_string(), [r[0], r[1] + 6.0 * s, r[2] - 12.0 * s, 20.0 * s], 11.5, Weight::Regular, t::dim(1.0));
        let view = r[3] - head - 8.0 * s - foot;
        let most = (rows.len() as f32 * rh - view).max(0.0);
        let mut at = *g.k.scroll.get("list").unwrap_or(&0.0);
        if g.over(r) {
            at -= g.i.wheel * rh * 3.0;
        }
        at = at.clamp(0.0, most);
        g.k.scroll.insert("list", at);
        let first = (at / rh) as usize;
        let y0 = r[1] + head;
        for (i, q) in rows.iter().enumerate().skip(first).take((view / rh + 0.01) as usize) {
            let y = y0 + (i - first) as f32 * rh;
            let row = [r[0] + 5.0 * s, y, r[2] - 10.0 * s, rh - 1.0 * s];
            let on = q.sel.as_ref().is_some_and(|x| self.c.sel.contains(x));
            let over = g.over(row);
            if on || over {
                g.round(row, 4.0, if on { t::accent(0.85) } else { t::hex(0x2f3642, 1.0) });
            }
            let c = t::hex(q.colour, 1.0);
            match q.head {
                Some((name, n, shown)) => {
                    let is = open(&g.k.open, name);
                    g.icon(if is { '\u{E70D}' } else { '\u{E76C}' }, [row[0] + 2.0 * s, y, 16.0 * s, rh], 9.0, t::dim(1.0));
                    g.icon(q.icon, [row[0] + 19.0 * s, y, 18.0 * s, rh], 14.0, c);
                    let w = g.line(&q.text, [row[0] + 43.0 * s, y, 120.0 * s, rh], 12.5, Weight::Semibold, t::fg(if shown { 1.0 } else { 0.45 }));
                    g.line(&n.to_string(), [row[0] + 50.0 * s + w, y, 50.0 * s, rh], 11.5, Weight::Regular, t::dim(1.0));
                    let e = [row[0] + row[2] - 26.0 * s, y, 24.0 * s, rh];
                    if name != "Roads" && (over || !shown) {
                        g.icon(if shown { '\u{E7B3}' } else { '\u{ED1A}' }, e, 13.0, t::dim(1.0));
                    }
                    if over && g.i.click {
                        if g.over(e) && name != "Roads" {
                            if !self.ui.hidden.remove(name) {
                                self.ui.hidden.insert(name);
                            }
                        } else if !g.k.open.remove(name) {
                            g.k.open.insert(name.into());
                        }
                    }
                }
                None => {
                    g.icon(q.icon, [row[0] + 19.0 * s, y, 18.0 * s, rh], 11.0, if on { [1.0; 4] } else { c });
                    g.line(&q.text, [row[0] + 43.0 * s, y, row[2] - 48.0 * s, rh], 12.5, Weight::Regular, t::fg(1.0));
                    if over && g.i.click {
                        let x = q.sel.clone().unwrap();
                        if g.i.double { acts.push(Act::Go(x)) } else { acts.push(Act::Pick(x, g.i.ctrl)) }
                    }
                }
            }
        }
        if most > 0.0 {
            let k = view / (rows.len() as f32 * rh);
            g.round([r[0] + r[2] - 5.0 * s, y0 + (view * (1.0 - k)) * (at / most), 3.0 * s, view * k], 1.5, t::hex(0x4a5362, 1.0));
        }
        if own_left > 0 {
            let y = r[1] + r[3] - foot;
            g.rect([r[0] + 10.0 * s, y, r[2] - 20.0 * s, s.max(1.0)], t::line(1.0));
            g.wrap(&format!("The track has {own_left} places, lines and cameras of its own."), r[0] + 12.0 * s, y + 8.0 * s, r[2] - 24.0 * s, 11.5, t::dim(1.0));
            if g.button([r[0] + 10.0 * s, y + 52.0 * s, r[2] - 20.0 * s, 32.0 * s], "Bring them in to change", Some('\u{E896}'), false) {
                acts.push(Act::Do("bring"));
            }
        }
    }

    // ------------------------------------------------------------- right --

    fn right(&mut self, g: &mut Gui, acts: &mut Vec<Act>) {
        let s = g.s;
        let w = 292.0 * s;
        let r = [g.w - w - 10.0 * s, 66.0 * s, w, g.hh - 110.0 * s];
        // (the height it had last time: panels are as high as what is in them)
        let last = *g.k.scroll.get("right_h").unwrap_or(&(200.0 * s));
        let shown = !(self.c.tool == Tool::Select && self.c.sel.is_empty());
        let hh = last.min(r[3]);
        g.panel([r[0], r[1], r[2], hh], 8.0);
        let (x, iw) = (r[0] + 14.0 * s, w - 28.0 * s);
        let mut y = r[1] + 12.0 * s;
        if !shown {
            y = self.map_box(g, acts, x, y, iw);
        } else {
            y = match self.c.tool {
                Tool::Select => self.props(g, acts, x, y, iw),
                Tool::Place(k) => self.place_box(g, acts, &KINDS[k], x, y, iw, r[1] + r[3]),
                Tool::Road | Tool::Mark(_) | Tool::Piece(_) => { let y = self.road_box(g, acts, x, y, iw); self.pieces_box(g, acts, x, y, iw) }
                Tool::Set(_) | Tool::Strew | Tool::Pits => self.group_box(g, acts, x, y, iw, r[1] + r[3]),
                _ => self.ground_box(g, acts, x, y, iw),
            };
        }
        g.k.scroll.insert("right_h", y + 12.0 * s - r[1]);
    }

    /// Nothing picked: the map itself.
    fn map_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        g.title(x, y, "The map");
        y += 22.0 * s;
        for (key, name, ghost) in [("name", "Name", "My map"), ("author", "By", "your name"), ("description", "About it", "a few words")] {
            g.line(name, [x, y, 70.0 * s, 26.0 * s], 12.5, Weight::Regular, t::label(1.0));
            let v = self.c.s.meta_str(key).to_string();
            if let Some(n) = g.field([x + 74.0 * s, y, w - 74.0 * s, 26.0 * s], &format!("map_{key}"), &v, ghost) {
                if n != v {
                    self.c.s.set_meta(key, json!(n));
                    self.c.commit("Change the map's name and words");
                }
            }
            y += 32.0 * s;
        }
        let side = self.c.s.meta.get("traffic").and_then(|t| t.get("side")).and_then(|v| v.as_str()).unwrap_or("right") == "right";
        g.line("Traffic keeps", [x, y, w, 26.0 * s], 12.5, Weight::Regular, t::label(1.0));
        if let Some(i) = g.choice([x + 104.0 * s, y, w - 104.0 * s, 26.0 * s], &["left", "right"], Some(side as usize)) {
            let mut m = self.c.s.meta.get("traffic").and_then(|t| t.as_object()).cloned().unwrap_or_default();
            m.insert("side".into(), json!(["left", "right"][i]));
            self.c.s.set_meta("traffic", Value::Object(m));
            self.c.commit("The side traffic keeps to");
        }
        y += 34.0 * s;
        for (key, name) in [("traffic", "Traffic"), ("crowd", "People")] {
            let v = self.c.s.meta.get(key).and_then(|t| t.get("density")).and_then(|v| v.as_f64()).unwrap_or(1.0) as f32;
            if let Some((n, done)) = g.number([x, y, w, 26.0 * s], &format!("dens_{key}"), name, v, 0.0, 4.0, 0.1, "x") {
                let mut m = self.c.s.meta.get(key).and_then(|t| t.as_object()).cloned().unwrap_or_default();
                m.insert("density".into(), num(n));
                self.c.s.set_meta(key, Value::Object(m));
                if done {
                    self.c.commit("How much traffic and people");
                }
            }
            y += 31.0 * s;
        }
        y += 6.0 * s;
        // what a track still needs
        g.title(x, y, "Ready to build?");
        y += 20.0 * s;
        let line = self.c.lap_line().is_some();
        let lap_time = if line && self.c.opts.line { self.race_line().map(|l| l.time) } else { None };
        let everyday = self.c.everyday();
        let own = |k: &str| self.c.own.iter().any(|o| o.objects.iter().any(|x| x.kind == k));
        let has = |k: &str| self.c.s.objects.iter().any(|o| o.kind == k) || own(k);
        // (a yard needs neither a road nor a line)
        let yard = !line && (has("pit_spot") || has("hotlap_start") || has("freeroam_place"));
        for (ok, t1, need, id) in [(line, "A road to drive", !yard, ""), (has("start_line"), "A start line", false, "start_line"), (has("grid_spot"), "Grid places", false, "grid_spot"), (has("pit_spot"), "Pit places", false, "pit_spot"),
                                   (has("hotlap_start"), "A hot lap start", false, "hotlap_start"), (has("tv_camera"), "TV cameras", false, "tv_camera"), (has("freeroam_place"), "Free roam places", false, "freeroam_place")] {
            // (a click does it, or takes the tool for it)
            let does = match id { "start_line" | "grid_spot" | "hotlap_start" if line && !everyday => "auto_start", "pit_spot" if line && !everyday => "auto_pits", "tv_camera" if line => "auto_cams", _ => "" };
            let r = [x - 4.0 * s, y, w + 8.0 * s, 20.0 * s];
            if g.over(r) {
                g.round(r, 4.0, t::hex(0x2f3642, 1.0));
                if g.i.click {
                    acts.push(if id.is_empty() { Act::Do("tool_road") } else if !ok && !does.is_empty() { Act::Do(does) } else { Act::Tool(Tool::Place(kinds::index(id))) });
                }
                g.tip(r, if ok { "Put down more" } else if does.is_empty() { "Click: put it down yourself" } else { "Click: it is set up for you" });
            }
            let c = if ok { t::ok(1.0) } else if need { t::red(1.0) } else { t::dim2(1.0) };
            g.icon(if ok { '\u{E73E}' } else { '\u{E738}' }, [x, y, 16.0 * s, 20.0 * s], 11.0, c);
            g.line(t1, [x + 22.0 * s, y, w, 20.0 * s], 12.5, Weight::Regular, t::fg(if ok { 1.0 } else { 0.7 }));
            if !ok && !need {
                g.right_text(if line && matches!(id, "start_line" | "grid_spot" | "pit_spot" | "hotlap_start") { "by itself" } else { "if you like" }, [x, y, w, 20.0 * s], 11.0, Weight::Regular, t::dim2(1.0));
            }
            y += 21.0 * s;
        }
        y += 8.0 * s;
        let r = [x, y, w, 30.0 * s];
        let half = (w - 3.0 * s) / 2.0;
        if g.button([x, y, half, r[3]], "Check my map", Some('\u{E9D5}'), self.ui.check.is_some()) {
            acts.push(Act::Do("check"));
        }
        g.tip([x, y, half, r[3]], "Looks for what would not work once it is built");
        let q = [x + half + 3.0 * s, y, half, r[3]];
        if g.button(q, "Share", Some('\u{E72D}'), false) {
            acts.push(Act::Do("share"));
        }
        g.tip(q, "The track to drive, or the project to change, as one file");
        y += 33.0 * s;
        if line {
            let b = (w - 3.0 * s) / 2.0;
            let q = [x, y, b, 28.0 * s];
            if g.button(q, "Racing line", None, self.c.opts.line) {
                acts.push(Act::Do("line"));
            }
            g.tip(q, "The quickest way round: green where a car pulls, red where it brakes");
            let q = [x + b + 3.0 * s, y, b, 28.0 * s];
            if g.button(q, "AI lap", Some('\u{E768}'), false) {
                acts.push(Act::Do("ailap"));
            }
            g.tip(q, "The car drives the lap by itself, timed (Shift+F5)");
            y += 31.0 * s;
            if let Some(v) = lap_time {
                g.line(&format!("A fast car: about {}", super::racing::clock(v)), [x, y, w, 20.0 * s], 12.0, Weight::Regular, t::label(1.0));
                y += 23.0 * s;
            }
        }
        if everyday && !has("freeroam_place") && !has("start_line") {
            y += 6.0 * s;
            if g.big_button([x, y, w, 32.0 * s], "A place to start from", '\u{E707}', t::accent(0.95)) {
                acts.push(Act::Do("tool_place"));
            }
            y += 34.0 * s;
        } else if line && !everyday && !has("start_line") {
            y += 6.0 * s;
            if g.big_button([x, y, w, 32.0 * s], "Set up the start for me", '\u{E945}', t::accent(0.95)) {
                acts.push(Act::Do("auto_start"));
            }
            y += 34.0 * s;
        }
        y
    }

    /// What is picked: its fields.
    fn props(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let row = |y: f32| [x, y, w, 26.0 * s];
        if let Some(Sel::Road(id) | Sel::Node(id, _)) = self.c.sel.first().cloned() {
            return self.road_props(g, acts, &id, x, y, w);
        }
        let ids: Vec<String> = self.c.sel.iter().map(|s| s.id().to_string()).collect();
        let Some(o) = self.c.s.object(&ids[0]).cloned() else { return y };
        let k = kinds::kind(&o.kind);
        let same = ids.iter().all(|i| self.c.s.object(i).is_some_and(|q| q.kind == o.kind));
        let many = ids.iter().collect::<HashSet<_>>().len();
        g.icon(if same { k.icon } else { '\u{E8FD}' }, [x, y, 22.0 * s, 24.0 * s], 18.0, t::hex(if same { k.colour } else { 0xb9c0ca }, 1.0));
        let title = if many == 1 { kinds::label(&o, &self.c.lib) } else if same { format!("{many} {}", k.many.to_lowercase()) } else { format!("{many} things") };
        g.line(&title, [x + 30.0 * s, y, w - 30.0 * s, 24.0 * s], 15.0, Weight::Semibold, t::fg(1.0));
        y += 25.0 * s;
        if same {
            y += g.wrap(k.about, x + 30.0 * s, y, w - 30.0 * s, 11.5, t::dim(1.0));
        }
        y += 8.0 * s;
        if same {
            if k.shape == Shape::Camera || k.shape == Shape::Flight {
                y = self.camera_buttons(g, acts, &o, x, y, w);
            }
            for f in k.fields {
                y = self.field(g, acts, f, &o, x, y, w);
            }
            if matches!(o.kind.as_str(), "sound" | "crowd" | "herd") {
                y = self.listen_button(g, acts, x, y, w);
            }
            if let ("figure", 1) = (o.kind.as_str(), many) {
                y += g.wrap(super::figures::moves(o.s("what")), x, y, w, 12.0, t::label(1.0)) + 6.0 * s;
            }
            if o.kind == "freeroam_place" && many == 1 {
                let n = o.x.get("spots").and_then(|v| v.as_array()).map_or(0, |a| a.len());
                g.line(&format!("Car spots: {n}"), row(y), 12.5, Weight::Regular, t::label(1.0));
                let b = 30.0 * s;
                if g.button([x + w - b, y, b, 26.0 * s], "", Some('\u{E710}'), false) {
                    acts.push(Act::Do("spot"));
                }
                if g.button([x + w - 2.0 * b - 4.0 * s, y, b, 26.0 * s], "", Some('\u{E738}'), false) {
                    acts.push(Act::Do("unspot"));
                }
                y += 32.0 * s;
            }
            if o.kind == "line_of_props" {
                if g.button([x, y, w, 28.0 * s], "Turn its front to the other side", Some('\u{E8AB}'), false) {
                    acts.push(Act::Do("flip"));
                }
                y += 34.0 * s;
            }
            if o.kind == "scenery" {
                if g.button([x, y, w, 28.0 * s], "Back where the track has it", Some('\u{E7A7}'), false) {
                    acts.push(Act::Do("scenery_back"));
                }
                y += 34.0 * s;
            }
            if matches!(k.shape, Shape::Area | Shape::Path) && many == 1 {
                let n = self.things.of(&o.id).len();
                let a = if k.shape == Shape::Area { format!("{:.0} m2", things::area(&o.list("points"))) } else { format!("{:.0} m", o.list("points").windows(2).map(|p| p[0].distance(p[1])).sum::<f32>()) };
                g.line(&if n > 0 { format!("{n} on {a}") } else { a }, row(y), 12.0, Weight::Regular, t::dim(1.0));
                y += 26.0 * s;
            }
        }
        // where it is
        if many == 1 {
            if matches!(k.shape, Shape::Car | Shape::Point) || k.shape == Shape::Camera && o.v("target").is_none() && self.c.world.along(o.pos, 160.0).is_none() {
                if let Some((v, done)) = g.number(row(y), "yaw", "Turned", wrap_deg(o.yaw), -180.0, 180.0, 1.0, "deg") {
                    acts.push(Act::Set("yaw", num(v), done));
                }
                y += 31.0 * s;
            }
            let up = self.c.world.probe(o.pos.x, o.pos.z, o.pos.y + 2.0).map_or(0.0, |h| o.pos.y - h.p.y);
            if matches!(k.shape, Shape::Car | Shape::Point | Shape::Camera) {
                if let Some((v, done)) = g.number(row(y), "height", "Over the ground", up, -50.0, 200.0, 0.1, "m") {
                    let from = self.c.s.clone();
                    self.c.shifted(&from, Vec3::Y * (v - up), false);
                    if done {
                        self.c.end_move("Change the height");
                    }
                }
                y += 31.0 * s;
            }
            g.line(&format!("at {:.1}, {:.1}, {:.1}", o.pos.x, o.pos.y, o.pos.z), row(y), 11.0, Weight::Regular, t::dim2(1.0));
            y += 24.0 * s;
        }
        self.buttons(g, acts, x, y, w)
    }

    /// Copy, delete and the like.
    fn buttons(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, y: f32, w: f32) -> f32 {
        let s = g.s;
        let b = (w - 9.0 * s) / 4.0;
        for (i, (icon, what, tip)) in [('\u{E8C8}', "copy", "One more like it (Ctrl+D)"), ('\u{E896}', "ground", "Down on the ground (End)"), ('\u{E721}', "focus", "Look at it (F)"), ('\u{E74D}', "delete", "Delete (Del)")].iter().enumerate() {
            let r = [x + i as f32 * (b + 3.0 * s), y + 4.0 * s, b, 32.0 * s];
            if g.button(r, "", Some(*icon), false) {
                acts.push(Act::Do(what));
            }
            g.tip(r, tip);
        }
        let y = self.many_box(g, acts, x, y + 40.0 * s, w) - 40.0 * s;
        let b = (w - 3.0 * s) / 2.0;
        for (i, (icon, name, what, tip)) in [('\u{E8AB}', "Mirror", "mirror", "Left becomes right, as seen from here (M)"), ('\u{E7AD}', "Turn", "turn90", "A quarter turn (R: 15 degrees)")].iter().enumerate() {
            let r = [x + i as f32 * (b + 3.0 * s), y + 40.0 * s, b, 28.0 * s];
            if g.button(r, name, Some(*icon), false) {
                acts.push(Act::Do(what));
            }
            g.tip(r, tip);
        }
        y + 72.0 * s
    }

    fn camera_buttons(&mut self, g: &mut Gui, acts: &mut Vec<Act>, o: &super::project::Object, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let h = 30.0 * s;
        if o.kind == "tv_camera" {
            if g.button([x, y, w, h], "Look through this camera", Some('\u{E7B3}'), false) {
                acts.push(Act::Do("look"));
            }
            y += 34.0 * s;
            if g.button([x, y, w, h], "Put it where I am now", Some('\u{E819}'), false) {
                acts.push(Act::Do("here"));
            }
            y += 38.0 * s;
            let car = o.v("target").is_none();
            g.line("Looks at", [x, y, w, 26.0 * s], 12.5, Weight::Regular, t::label(1.0));
            if let Some(i) = g.choice([x + 84.0 * s, y, w - 84.0 * s, 26.0 * s], &["the cars", "one spot"], Some(!car as usize)) {
                let v = if i == 0 { json!("car") } else { super::project::vec(things::target(o, &self.c.world)) };
                self.c.s.edit(&o.id, |o| o.set("target", v));
                self.c.commit("What the camera looks at");
            }
            y += 34.0 * s;
            if o.b("fixed", false) {
                if g.button([x, y, w, h], "Share the lap out again", Some('\u{E72C}'), false) {
                    acts.push(Act::Do("ends_free"));
                }
                y += 36.0 * s;
            }
            return y;
        }
        let k = super::tools::flight(o);
        let secs = k.last().map_or(0.0, |k| k.3);
        g.line(&format!("{} views, {secs:.1} s", k.len()), [x, y, w, 22.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
        y += 26.0 * s;
        if g.button([x, y, w, h], "Add this view", Some('\u{E710}'), false) {
            acts.push(Act::Do("view"));
        }
        y += 34.0 * s;
        if k.len() > 1 {
            if g.button([x, y, w * 0.5 - 2.0 * s, h], "Play", Some('\u{E768}'), self.play.is_some()) {
                acts.push(Act::Do("play"));
            }
            if g.button([x + w * 0.5 + 2.0 * s, y, w * 0.5 - 2.0 * s, h], "Last out", Some('\u{E738}'), false) {
                acts.push(Act::Do("unview"));
            }
            y += 38.0 * s;
            if let Some((v, done)) = g.number([x, y, w, 26.0 * s], "secs", "Takes", secs, 1.0, 120.0, 0.5, "s") {
                let f = v / secs.max(0.1);
                self.c.s.edit(&o.id, |o| if let Some(Value::Array(a)) = o.x.get_mut("keys") {
                    for k in a.iter_mut() {
                        let n = k.get("t").and_then(|t| t.as_f64()).unwrap_or(0.0) as f32 * f;
                        k["t"] = num(n);
                    }
                });
                if done {
                    self.c.commit("How long the flyover takes");
                }
            }
            y += 34.0 * s;
        }
        y
    }

    /// One field of what is picked.
    #[allow(clippy::too_many_arguments)]
    fn field(&mut self, g: &mut Gui, acts: &mut Vec<Act>, f: &'static kinds::Field, o: &super::project::Object, x: f32, y: f32, w: f32) -> f32 {
        let s = g.s;
        let r = [x, y, w, 26.0 * s];
        let id = format!("{}_{}", o.id, f.key);
        match f.edit {
            Edit::Num(lo, hi, step, unit) => {
                let d = if f.key == "scale" { 1.0 } else { lo };
                if let Some((v, done)) = g.number(r, &id, f.name, o.f(f.key, d), lo, hi, step, unit) {
                    acts.push(Act::Set(f.key, num(v), done));
                }
            }
            Edit::Int(lo, hi) => {
                if let Some((v, done)) = g.number(r, &id, f.name, o.f(f.key, lo as f32), lo as f32, hi as f32, 1.0, "") {
                    acts.push(Act::Set(f.key, json!(v as i64), done));
                }
            }
            Edit::Order => {
                if let Some((v, done)) = g.number(r, &id, f.name, o.f(f.key, 0.0) + 1.0, 1.0, 200.0, 1.0, "") {
                    acts.push(Act::Set(f.key, json!(v as i64 - 1), done));
                }
            }
            Edit::Yes => {
                if let Some(v) = g.switch(r, f.name, o.b(f.key, true)) {
                    acts.push(Act::Set(f.key, json!(v), true));
                }
            }
            Edit::Text => {
                g.line(f.name, r, 12.5, Weight::Regular, t::label(1.0));
                if let Some(v) = g.field([x + 84.0 * s, y, w - 84.0 * s, r[3]], &id, o.s(f.key), "...") {
                    acts.push(Act::Set(f.key, json!(v), true));
                }
            }
            Edit::Pick(list) => {
                g.line(f.name, r, 12.5, Weight::Regular, t::label(1.0));
                let now = list.iter().position(|q| q.0 == o.s(f.key));
                if let Some(i) = self.drop(g, [x + 104.0 * s, y, w - 104.0 * s, r[3]], &id, &list.iter().map(|q| q.1).collect::<Vec<_>>(), now) {
                    acts.push(Act::Set(f.key, json!(list[i].0), true));
                }
                return y + 31.0 * s + self.drop_h(&id, list.len(), s);
            }
            Edit::Colour => {
                g.line(f.name, r, 12.5, Weight::Regular, t::label(1.0));
                let c = o.list3(f.key).unwrap_or([1.0; 3]);
                let some = [[1.0, 0.85, 0.6], [1.0, 0.95, 0.88], [0.75, 0.87, 1.0], [1.0, 0.45, 0.1], [1.0, 0.1, 0.08], [0.15, 1.0, 0.3], [0.2, 0.4, 1.0]];
                let b = 21.0 * s;
                for (i, q) in some.iter().enumerate() {
                    let p = [x + w - (some.len() - i) as f32 * (b + 3.0 * s), y + 2.0 * s, b, b];
                    let on = (0..3).all(|k| (q[k] - c[k]).abs() < 0.03);
                    g.round(p, 4.0, if on { [1.0; 4] } else { t::hex(0x3a414d, 1.0) });
                    let m = 2.0 * s;
                    g.round([p[0] + m, p[1] + m, b - 2.0 * m, b - 2.0 * m], 3.0, [q[0], q[1], q[2], 1.0]);
                    if g.over(p) && g.i.click {
                        acts.push(Act::Set(f.key, json!(q.map(|v| v)), true));
                    }
                }
            }
            Edit::Asset | Edit::Assets => {
                let ids: Vec<String> = match o.x.get(f.key) {
                    Some(Value::Array(a)) => a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect(),
                    Some(Value::String(v)) => vec![v.clone()],
                    _ => Vec::new(),
                };
                let many = f.edit == Edit::Assets;
                g.line(f.name, r, 12.5, Weight::Regular, t::label(1.0));
                let names = ids.iter().map(|i| self.c.lib.get(i).map_or(i.clone(), |a| a.1.name.clone())).collect::<Vec<_>>().join(", ");
                let open = self.ui.pick.as_deref() == Some(&id);
                if g.button([x + 84.0 * s, y, w - 84.0 * s, r[3]], if names.is_empty() { "Pick one" } else { &names }, Some(if open { '\u{E70D}' } else { '\u{E76C}' }), false) {
                    self.ui.pick = if open { None } else { Some(id.clone()) };
                }
                if open {
                    let most = y + 330.0 * s;
                    let (h, got) = self.library(g, x, y + 32.0 * s, w, most, &ids);
                    if let Some(a) = got {
                        let v = if many {
                            let mut n = ids.clone();
                            match n.iter().position(|q| *q == a) { Some(i) if n.len() > 1 => { n.remove(i); } Some(_) => {} None => n.push(a) }
                            json!(n)
                        } else {
                            self.ui.pick = None;
                            json!(a)
                        };
                        acts.push(Act::Set(f.key, v, true));
                    }
                    return h + 6.0 * s;
                }
            }
        }
        y + 31.0 * s
    }

    /// A list that opens under its button.
    fn drop(&mut self, g: &mut Gui, r: [f32; 4], id: &str, names: &[&str], now: Option<usize>) -> Option<usize> {
        let open = self.ui.pick.as_deref() == Some(id);
        if g.button(r, now.map_or("...", |i| names[i]), Some(if open { '\u{E70D}' } else { '\u{E76C}' }), false) {
            self.ui.pick = if open { None } else { Some(id.into()) };
            return None;
        }
        let mut out = None;
        if open {
            for (i, n) in names.iter().enumerate() {
                let q = [r[0], r[1] + r[3] + (i as f32 * 25.0 + 3.0) * g.s, r[2], 23.0 * g.s];
                if g.button(q, n, None, now == Some(i)) {
                    self.ui.pick = None;
                    out = Some(i);
                }
            }
        }
        out
    }

    fn drop_h(&self, id: &str, n: usize, s: f32) -> f32 {
        if self.ui.pick.as_deref() == Some(id) { n as f32 * 25.0 * s } else { 0.0 }
    }

    /// The library to pick from: groups, a search, small cards. Returns
    /// where it ends and what was clicked.
    fn library(&mut self, g: &mut Gui, x: f32, mut y: f32, w: f32, end: f32, on: &[String]) -> (f32, Option<String>) {
        let s = g.s;
        let mut got = None;
        if let Some(v) = g.field([x, y, w, 26.0 * s], "lib_search", &self.ui.search.clone(), "Search") {
            self.ui.search = v;
        }
        let q = g.k.typing.as_ref().filter(|t| t.id == "lib_search").map_or(self.ui.search.clone(), |t| if t.fresh { String::new() } else { t.text.clone() }).to_lowercase();
        y += 31.0 * s;
        let groups = self.c.lib.groups();
        if q.is_empty() {
            let mut cx = x;
            if !self.known.favourites.is_empty() {
                let r = [cx, y, 26.0 * s, 22.0 * s];
                g.round(r, 11.0, if self.ui.lib_fav { t::accent(0.9) } else if g.over(r) { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) });
                g.icon('\u{E735}', r, 11.0, t::fg(1.0));
                g.tip(r, "Your favourites");
                if g.over(r) && g.i.click {
                    self.ui.lib_fav = true;
                    g.k.scroll.insert("lib", 0.0);
                }
                cx += 30.0 * s;
            }
            for n in &groups {
                let bw = g.text_w(n, 11.5, Weight::Semibold) + 14.0 * s;
                if cx + bw > x + w {
                    cx = x;
                    y += 25.0 * s;
                }
                let r = [cx, y, bw, 22.0 * s];
                let me = !self.ui.lib_fav && self.ui.lib_group.as_ref().unwrap_or(&groups[0]) == n;
                let over = g.over(r);
                g.round(r, 11.0, if me { t::accent(0.9) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) });
                g.centre(n, r, 11.5, Weight::Semibold, t::fg(1.0));
                if over && g.i.click {
                    self.ui.lib_group = Some(n.clone());
                    self.ui.lib_fav = false;
                    g.k.scroll.insert("lib", 0.0);
                }
                cx += bw + 4.0 * s;
            }
            y += 29.0 * s;
        }
        let group = self.ui.lib_group.clone().unwrap_or_else(|| groups.first().cloned().unwrap_or_default());
        let list: Vec<_> = self.c.lib.assets.iter().filter(|a| if q.is_empty() && self.ui.lib_fav { self.known.favourites.contains(&a.id) } else if q.is_empty() { a.group == group } else { a.name.to_lowercase().contains(&q) || a.id.contains(&q) }).cloned().collect();
        let rh = 30.0 * s;
        let view = (list.len() as f32 * rh).min((end - y).max(rh * 3.0));
        let most = list.len() as f32 * rh - view;
        let mut at = *g.k.scroll.get("lib").unwrap_or(&0.0);
        if g.over([x, y, w, view]) {
            at -= g.i.wheel * rh * 2.0;
        }
        at = (at.clamp(0.0, most.max(0.0)) / rh).round() * rh;
        g.k.scroll.insert("lib", at);
        for (i, a) in list.iter().skip((at / rh) as usize).take((view / rh + 0.01) as usize).enumerate() {
            let r = [x, y + i as f32 * rh, w, rh - 3.0 * s];
            let me = on.contains(&a.id);
            let over = g.over(r);
            g.round(r, 5.0, if me { t::accent(0.85) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x242932, 1.0) });
            shape(g, [r[0] + 4.0 * s, r[1] + 1.0 * s, 26.0 * s, r[3] - 2.0 * s], a);
            // a star for the ones used all the time
            let star = [r[0] + r[2] - 24.0 * s, r[1], 22.0 * s, r[3]];
            let liked = self.known.favourites.contains(&a.id);
            if liked || over {
                g.icon(if liked { '\u{E735}' } else { '\u{E734}' }, star, 12.0, if liked { t::gold(1.0) } else { t::label(1.0) });
                g.tip(star, if liked { "No favourite any more" } else { "A favourite" });
            }
            g.line(&a.name, [r[0] + 37.0 * s, r[1], w - 132.0 * s, r[3]], 12.5, Weight::Semibold, t::fg(1.0));
            g.right_text(&format!("{:.0} x {:.0} x {:.0} m", a.size.x.max(1.0), a.size.z.max(1.0), a.size.y.max(1.0)), [r[0], r[1], r[2] - 27.0 * s, r[3]], 10.5, Weight::Regular, t::label(if me { 1.0 } else { 0.75 }));
            if g.over(star) && g.i.click {
                self.known.flip(&a.id);
            } else if over && g.i.click {
                got = Some(a.id.clone());
            }
        }
        if list.is_empty() {
            g.line("Nothing is called that", [x, y, w, rh], 12.5, Weight::Regular, t::dim(1.0));
            y += rh;
        }
        (y + view, got)
    }

    /// The kinds of a group, and the other ways to put things down.
    fn kind_rows(&mut self, g: &mut Gui, acts: &mut Vec<Act>, now: Option<&str>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let q = &GROUPS[self.ui.group];
        g.title(x, y, "Put down");
        y += 20.0 * s;
        for id in q.2.iter().filter(|i| **i != "clear_area" || self.c.s.base_track().is_some()) {
            let n = kinds::kind(id);
            let on = Some(n.id) == now;
            let r = [x - 4.0 * s, y, w + 8.0 * s, 34.0 * s];
            let over = g.over(r);
            if on || over {
                g.round(r, 5.0, if on { t::accent(0.9) } else { t::hex(0x2f3642, 1.0) });
            }
            g.icon(n.icon, [x, y, 24.0 * s, r[3]], 15.0, if on { [1.0; 4] } else { t::hex(n.colour, 1.0) });
            g.line(n.name, [x + 30.0 * s, y + 1.0 * s, w - 30.0 * s, 18.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
            g.line(n.about, [x + 30.0 * s, y + 16.0 * s, w - 30.0 * s, 16.0 * s], 10.5, Weight::Regular, if on { [1.0, 1.0, 1.0, 0.85] } else { t::dim(1.0) });
            if over && g.i.click {
                acts.push(Act::Tool(Tool::Place(kinds::index(n.id))));
            }
            y += 36.0 * s;
        }
        self.extra_rows(g, acts, q.0, x, y, w)
    }

    /// Sets, the brush and the pit lane: what of them is chosen.
    #[allow(clippy::too_many_arguments)]
    fn group_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32, end: f32) -> f32 {
        let s = g.s;
        y = self.kind_rows(g, acts, None, x, y, w) + 8.0 * s;
        match self.c.tool {
            Tool::Set(k) => self.sets_box(g, acts, k, x, y, w, end),
            Tool::Strew => {
                let o = &mut self.c.opts;
                if let Some(v) = g.slider([x, y, w, 36.0 * s], "radius", "Size", o.radius.min(80.0), 2.0, 80.0, &format!("{:.0} m", o.radius.min(80.0))) {
                    o.radius = v.round();
                }
                y += 40.0 * s;
                if let Some((v, _)) = g.number([x, y, w, 26.0 * s], "opt_dens", "How dense (on 100 m2)", o.per_100m2, 0.05, 30.0, 0.05, "") {
                    o.per_100m2 = v;
                }
                y += 34.0 * s;
                if self.ui.lib_for != "strew" {
                    self.ui.lib_for = "strew";
                    self.ui.lib_fav = false;
                    if self.c.lib.assets.iter().any(|a| a.group == "Plants") {
                        self.ui.lib_group = Some("Plants".into());
                    }
                }
                let on = self.c.opts.scatter.clone();
                let (h, got) = self.library(g, x, y, w, end - 20.0 * s, &on);
                if let Some(a) = got {
                    self.scatter_flip(a);
                }
                h
            }
            _ => y + g.wrap("Click on the lap where the pit lane leaves it, then where it comes back - on the side the pits are to lie. Places, garages and the speed zone come by themselves.", x, y, w, 12.0, t::label(1.0)) + 4.0 * s,
        }
    }

    /// Hearing the map from where one looks.
    fn listen_button(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, y: f32, w: f32) -> f32 {
        let r = [x, y, w, 28.0 * g.s];
        if g.button(r, if self.listen { "Listening from here" } else { "Listen from here" }, Some('\u{E767}'), self.listen) {
            acts.push(Act::Do("listen"));
        }
        g.tip(r, "The map's sounds as they are heard where you look from");
        y + 34.0 * g.s
    }

    fn scatter_flip(&mut self, a: String) {
        let v = &mut self.c.opts.scatter;
        match v.iter().position(|q| *q == a) { Some(i) if v.len() > 1 => { v.remove(i); } Some(_) => {} None => v.push(a) }
    }

    /// Putting down: which kind, and its settings.
    #[allow(clippy::too_many_arguments)]
    fn place_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, k: &'static Kind, x: f32, mut y: f32, w: f32, end: f32) -> f32 {
        let s = g.s;
        // (a wood is made of plants, a row mostly of rails)
        if self.ui.lib_for != k.id {
            self.ui.lib_for = k.id;
            self.ui.lib_fav = false;
            let want = match k.id { "scatter" => "Plants", "line_of_props" => "Barriers", _ => "" };
            if self.c.lib.assets.iter().any(|a| a.group == want) {
                self.ui.lib_group = Some(want.into());
            }
        }
        let q = &GROUPS[self.ui.group];
        // the usual ones at one press, first
        let auto: &[(&str, &'static str, &str)] = match q.0 {
            "Start" => &[("Set up the start for me", "auto_start", "Start line, grid, sectors and hot lap start on the longest straight"), ("Lay a pit lane for me", "auto_pits", "Beside the start, with places, garages and the speed zone")],
            "Cameras" => &[("Cameras all round the lap", "auto_cams", "Outside every bend, sharing out the lap"), ("Play them through", "tv", "They follow a car round the lap, as in a replay")],
            _ => &[],
        };
        for (name, what, tip) in auto {
            let r = [x, y, w, 30.0 * s];
            if g.button(r, name, Some('\u{E945}'), false) {
                acts.push(Act::Do(what));
            }
            g.tip(r, tip);
            y += 34.0 * s;
        }
        if !auto.is_empty() {
            y += 6.0 * s;
        }
        y = self.kind_rows(g, acts, Some(k.id), x, y, w);
        y += 8.0 * s;
        let row = |y: f32| [x, y, w, 26.0 * s];
        match k.id {
            "pit_spot" | "grid_spot" | "parked_car" => {
                let o = &mut self.c.opts;
                if let Some((v, _)) = g.number(row(y), "opt_count", "How many at once", o.count as f32, 1.0, 60.0, 1.0, "") {
                    o.count = v as u32;
                }
                y += 31.0 * s;
                if o.count > 1 {
                    if let Some((v, _)) = g.number(row(y), "opt_apart", "Apart", o.apart, 2.0, 50.0, 0.5, "m") {
                        o.apart = v;
                    }
                    y += 31.0 * s;
                }
                if k.id == "parked_car" {
                    g.line("Car", row(y), 12.5, Weight::Regular, t::label(1.0));
                    let now = kinds::MODELS.iter().position(|m| m.0 == o.model);
                    let names: Vec<&str> = kinds::MODELS.iter().map(|m| m.1).collect();
                    if let Some(i) = self.drop(g, [x + 104.0 * s, y, w - 104.0 * s, 26.0 * s], "opt_model", &names, now) {
                        self.c.opts.model = kinds::MODELS[i].0.into();
                    }
                    y += 31.0 * s + self.drop_h("opt_model", names.len(), s);
                }
            }
            "person" | "crowd" | "fence_crowd" | "figure" | "herd" => {
                let (list, now, name): (&[(&str, &str)], &str, &str) = match k.id { "figure" => (super::figures::ANIMAL_NAMES, &self.c.opts.animal, "Which"), "herd" => (super::figures::HERDS, &self.c.opts.herd, "Which"), _ => (kinds::POSES, &self.c.opts.pose, "What they do") };
                let now = list.iter().position(|m| m.0 == now);
                if k.id == "fence_crowd" {
                    if let Some((v, _)) = g.number(row(y), "opt_depth", "So deep", self.c.opts.depth, 0.6, 40.0, 0.2, "m") {
                        self.c.opts.depth = v;
                    }
                    y += 31.0 * s;
                }
                g.line(name, row(y), 12.5, Weight::Regular, t::label(1.0));
                y += 24.0 * s;
                // (all of them to be seen: two and two)
                let b = (w - 3.0 * s) / 2.0;
                for (i, (id, n)) in list.iter().enumerate() {
                    if g.button([x + (i % 2) as f32 * (b + 3.0 * s), y + (i / 2) as f32 * 28.0 * s, b, 25.0 * s], n, None, now == Some(i)) {
                        let o = &mut self.c.opts;
                        *(match k.id { "figure" => &mut o.animal, "herd" => &mut o.herd, _ => &mut o.pose }) = id.to_string();
                    }
                }
                y += list.len().div_ceil(2) as f32 * 28.0 * s + 4.0 * s;
                if k.id == "figure" {
                    y += g.wrap(super::figures::moves(&self.c.opts.animal), x, y, w, 12.0, t::label(1.0)) + 4.0 * s;
                }
            }
            "sound" => {
                g.line("Which", row(y), 12.5, Weight::Regular, t::label(1.0));
                y += 24.0 * s;
                let b = (w - 3.0 * s) / 2.0;
                for (i, q) in super::sounds::SOUNDS.iter().enumerate() {
                    if g.button([x + (i % 2) as f32 * (b + 3.0 * s), y + (i / 2) as f32 * 28.0 * s, b, 25.0 * s], q.name, None, self.c.opts.sound == i) {
                        self.c.opts.sound = i;
                    }
                }
                y += super::sounds::SOUNDS.len().div_ceil(2) as f32 * 28.0 * s + 4.0 * s;
                let q = &super::sounds::SOUNDS[self.c.opts.sound];
                y += g.wrap(&format!("{} Heard within {:.0} m.", q.about, q.radius), x, y, w, 12.0, t::label(1.0)) + 6.0 * s;
                y += g.wrap("Crowds and cow herds are heard by themselves.", x, y, w, 12.0, t::dim(1.0)) + 6.0 * s;
                y = self.listen_button(g, acts, x, y, w);
            }
            "prop" => {
                let snap = self.c.opts.snap;
                if let Some(v) = g.switch(row(y), "Snap to road edges and fences", snap) {
                    self.c.opts.snap = v;
                }
                y += 32.0 * s;
                let on = vec![self.c.opts.asset.clone()];
                let (h, got) = self.library(g, x, y, w, end - 20.0 * s, &on);
                y = h;
                if let Some(a) = got {
                    self.c.opts.asset = a;
                }
            }
            "line_of_props" => {
                if let Some((v, _)) = g.number(row(y), "opt_every", "Every (0: closed up)", self.c.opts.row_every, 0.0, 200.0, 0.5, "m") {
                    self.c.opts.row_every = v;
                }
                y += 34.0 * s;
                let on = vec![self.c.opts.row_asset.clone()];
                let (h, got) = self.library(g, x, y, w, end - 20.0 * s, &on);
                y = h;
                if let Some(a) = got {
                    self.c.opts.row_asset = a;
                }
            }
            "scatter" => {
                if let Some((v, _)) = g.number(row(y), "opt_dens", "How dense (on 100 m2)", self.c.opts.per_100m2, 0.05, 30.0, 0.05, "") {
                    self.c.opts.per_100m2 = v;
                }
                y += 34.0 * s;
                let on = self.c.opts.scatter.clone();
                let (h, got) = self.library(g, x, y, w, end - 20.0 * s, &on);
                y = h;
                if let Some(a) = got {
                    self.scatter_flip(a);
                }
            }
            "flyover_camera" => {
                y += g.wrap("Fly to where the shot begins and press Space. Fly on, press Space again: the camera will glide from view to view.", x, y, w, 12.0, t::label(1.0)) + 6.0 * s;
                let fly = self.c.sel.first().and_then(|q| self.c.s.object(q.id())).filter(|o| o.kind == "flyover_camera").cloned();
                if let Some(o) = fly {
                    y = self.camera_buttons(g, acts, &o, x, y, w);
                } else if g.button([x, y, w, 30.0 * s], "Begin with this view", Some('\u{E710}'), false) {
                    self.space();
                    y += 36.0 * s;
                } else {
                    y += 36.0 * s;
                }
            }
            _ => {}
        }
        y
    }

    /// Drawing roads: which kind.
    fn road_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        g.title(x, y, "Draw a road");
        y += 20.0 * s;
        for (i, p) in PRESETS.iter().enumerate() {
            let on = self.c.opts.preset == i && !matches!(self.c.tool, Tool::Mark(_));
            let r = [x - 4.0 * s, y, w + 8.0 * s, 38.0 * s];
            let over = g.over(r);
            if on || over {
                g.round(r, 5.0, if on { t::accent(0.9) } else { t::hex(0x2f3642, 1.0) });
            }
            // how it looks from above
            let q = [x + 1.0 * s, y + 4.0 * s, 26.0 * s, 30.0 * s];
            g.round(q, 3.0, t::hex(match p.edge { "pavement" => 0x9b978d, _ => 0x55702f }, 1.0));
            let rw = (p.width / 15.0 * 22.0).clamp(7.0, 22.0) * s;
            let c = q[0] + q[2] * 0.5;
            g.rect([c - rw * 0.5, q[1], rw, q[3]], t::hex(match p.surface { "gravel" => 0x9a8f7e, "concrete" => 0x8f8d88, _ => 0x3b3d41 }, 1.0));
            if p.markings != "none" {
                for m in [-1.0f32, 1.0] {
                    g.rect([c + m * (rw * 0.5 - 1.5 * s) - 0.5 * s, q[1], 1.0 * s, q[3]], t::hex(0xe8e8e4, 0.9));
                }
            }
            for l in 1..if p.markings == "race" || p.markings == "edge_lines" || p.markings == "none" { 1 } else { p.lanes.0 + p.lanes.1 } {
                let lx = c - rw * 0.5 + rw * l as f32 / (p.lanes.0 + p.lanes.1) as f32;
                for d in 0..3 {
                    g.rect([lx - 0.5 * s, q[1] + (2.0 + d as f32 * 10.0) * s, 1.0 * s, 6.0 * s], t::hex(0xe8e8e4, 0.9));
                }
            }
            g.line(p.name, [x + 37.0 * s, y + 2.0 * s, w - 40.0 * s, 19.0 * s], 12.5, Weight::Semibold, t::fg(1.0));
            g.line(&if p.about.contains(" m ") { p.about.to_string() } else { format!("{:.0} m: {}", p.width, p.about) }, [x + 37.0 * s, y + 19.0 * s, w - 38.0 * s, 16.0 * s], 10.5, Weight::Regular, if on { [1.0, 1.0, 1.0, 0.85] } else { t::dim(1.0) });
            if over && g.i.click {
                self.c.opts.preset = i;
                if matches!(self.c.tool, Tool::Mark(_)) {
                    acts.push(Act::Tool(Tool::Road));
                }
            }
            y += 40.0 * s;
        }
        y
    }

    /// A road, or a point of one.
    fn road_props(&mut self, g: &mut Gui, acts: &mut Vec<Act>, id: &str, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        let row = |y: f32| [x, y, w, 26.0 * s];
        let Some(r) = self.c.s.road(id).cloned() else { return y };
        let i = self.c.s.roads.iter().position(|q| q.id == id).unwrap();
        let len = self.c.world.curves.get(i).map_or(0.0, |c| c.len);
        g.icon('\u{2}', [x, y, 22.0 * s, 24.0 * s], 18.0, t::fg(1.0));
        let nodes: Vec<usize> = self.c.sel.iter().filter_map(|q| match q { Sel::Node(r, n) if r == id => Some(*n), _ => None }).collect();
        if let Some(&n) = nodes.first().filter(|_| nodes.len() == self.c.sel.len()) {
            let Some(q) = r.nodes.get(n) else { return y };
            g.line(&if nodes.len() > 1 { format!("{} points of {}", nodes.len(), r.name) } else { format!("Point {} of {}", n + 1, r.name) }, [x + 30.0 * s, y, w - 30.0 * s, 24.0 * s], 15.0, Weight::Semibold, t::fg(1.0));
            y += 34.0 * s;
            for (key, name, v, lo, hi, step, unit) in [("width", "Width", q.width, 2.0, 60.0, 0.5, "m"), ("bank", "Leans to the right", q.bank, -30.0, 30.0, 0.5, "deg"), ("height", "Height", q.pos.y, -500.0, 3000.0, 0.1, "m")] {
                if let Some((v, done)) = g.number(row(y), &format!("{id}_{n}_{key}"), name, v, lo, hi, step, unit) {
                    acts.push(Act::Set(key, num(v), done));
                }
                y += 31.0 * s;
            }
            if let Some(v) = g.switch(row(y), "Sharp corner", q.tight) {
                acts.push(Act::Set("tight", json!(v), true));
            }
            y += 31.0 * s;
            for (key, name, v) in [("left", "Left from here", &q.left), ("right", "Right from here", &q.right)] {
                g.line(name, row(y), 12.5, Weight::Regular, t::label(1.0));
                let mut names = vec!["as before"];
                names.extend(EDGES.iter().map(|e| e.1));
                let now = v.as_ref().map_or(Some(0), |v| EDGES.iter().position(|e| e.0 == v).map(|i| i + 1));
                let did = format!("{id}_{n}_{key}");
                if let Some(i) = self.drop(g, [x + 104.0 * s, y, w - 104.0 * s, 26.0 * s], &did, &names, now) {
                    acts.push(Act::Set(key, json!(if i == 0 { "" } else { EDGES[i - 1].0 }), true));
                }
                y += 31.0 * s + self.drop_h(&did, names.len(), s);
            }
            let end = !r.closed && (n == 0 || n + 1 == r.nodes.len());
            if nodes.len() == 1 && (r.closed || n + 1 < r.nodes.len()) {
                g.line("To the next point", row(y), 12.5, Weight::Regular, t::label(1.0));
                y += 24.0 * s;
                let now = match self.c.piece_is(id, n) { "bridge" => 1, "tunnel" => 2, _ => 0 };
                if let Some(i) = g.choice([x, y, w, 26.0 * s], &["on the ground", "a bridge", "a tunnel"], Some(now)) {
                    self.c.set_piece(id, n, ["", "bridge", "tunnel"][i]);
                }
                y += 34.0 * s;
            }
            if nodes.len() == 1 {
                if g.button([x, y, w, 28.0 * s], "Kerb in this bend", None, false) {
                    acts.push(Act::Do("kerb"));
                }
                y += 32.0 * s;
                if g.button([x, y, w, 30.0 * s], if end { "Go on drawing from here" } else { "Cut the road here" }, Some(if end { '\u{E710}' } else { '\u{E8C6}' }), false) {
                    acts.push(Act::Do(if end { "goon" } else { "split" }));
                }
                y += 34.0 * s;
            }
            return self.buttons(g, acts, x, y, w);
        }
        if let Some(v) = g.field([x + 30.0 * s, y - 1.0 * s, w - 30.0 * s, 27.0 * s], &format!("{id}_name"), &r.name, "Name") {
            acts.push(Act::Set("name", json!(v), true));
        }
        y += 32.0 * s;
        let lap = self.c.lap_line().and_then(|l| l.0).as_deref() == Some(id);
        g.line(&format!("{:.2} km, {} points{}", len / 1000.0, r.nodes.len(), if lap { ", the lap" } else { "" }), row(y), 12.0, Weight::Regular, t::dim(1.0));
        y += 26.0 * s;
        let preset = PRESETS.iter().position(|p| p.id == r.preset);
        for (key, name, list, now) in [
            ("preset", "Kind", PRESETS.iter().map(|p| (p.id, p.name)).collect::<Vec<_>>(), preset),
            ("surface", "Made of", SURFACES.to_vec(), SURFACES.iter().position(|q| q.0 == r.surface)),
            ("markings", "Lines", MARKINGS.to_vec(), MARKINGS.iter().position(|q| q.0 == r.markings)),
            ("edge_left", "On the left", EDGES.to_vec(), EDGES.iter().position(|q| q.0 == r.edge_left)),
            ("edge_right", "On the right", EDGES.to_vec(), EDGES.iter().position(|q| q.0 == r.edge_right)),
        ] {
            g.line(name, row(y), 12.5, Weight::Regular, t::label(1.0));
            let did = format!("{id}_{key}");
            if let Some(i) = self.drop(g, [x + 104.0 * s, y, w - 104.0 * s, 26.0 * s], &did, &list.iter().map(|q| q.1).collect::<Vec<_>>(), now) {
                acts.push(Act::Set(key, json!(list[i].0), true));
            }
            y += 30.0 * s + self.drop_h(&did, list.len(), s);
        }
        let width = r.nodes.first().map_or(7.0, |n| n.width);
        for (key, name, v, lo, hi, step, unit) in [("width", "Width, all of it", width, 2.0, 60.0, 0.5, "m"), ("shape_terrain", "Ground beside it", r.shape_terrain, 0.0, 120.0, 1.0, "m"), ("speed_kmh", "Speed limit", r.speed_kmh, 10.0, 300.0, 10.0, "km/h")] {
            if let Some((v, done)) = g.number(row(y), &format!("{id}_{key}"), name, v, lo, hi, step, unit) {
                acts.push(Act::Set(key, num(v), done));
            }
            y += 30.0 * s;
        }
        let half = w * 0.5 - 2.0 * s;
        g.line("Lanes there / back", row(y), 12.5, Weight::Regular, t::label(1.0));
        for (k, (key, v)) in [("forward", r.lanes.0), ("back", r.lanes.1)].iter().enumerate() {
            if let Some((v, done)) = g.number([x + w - (2 - k) as f32 * 46.0 * s, y, 43.0 * s, 26.0 * s], &format!("{id}_{key}"), "", *v as f32, 0.0, 6.0, 1.0, "") {
                acts.push(Act::Set(key, num(v), done));
            }
        }
        y += 30.0 * s;
        if let Some(v) = g.switch(row(y), "Traffic uses it", r.traffic) {
            acts.push(Act::Set("traffic", json!(v), true));
        }
        y += 34.0 * s;
        if roads::is_race(&r) {
            let all = r.x.get("kerbs").and_then(|k| k.as_str()) != Some("own");
            if let Some(v) = g.switch(row(y), "Kerbs in every bend", all) {
                self.c.s.edit_road(id, |r| if v { r.x.remove("kerbs"); } else { r.x.insert("kerbs".into(), json!("own")); });
                self.c.commit("Kerbs");
            }
            g.tip(row(y), "Off: only where a point's \"Kerb in this bend\" puts one");
            y += 34.0 * s;
        }
        let banked = r.nodes.iter().any(|n| n.bank != 0.0);
        let mut bs: Vec<(&str, char, &'static str)> = vec![
            (if r.closed { "Open the loop" } else { "Close the loop" }, '\u{E72C}', if r.closed { "open" } else { "close" }),
            ("Smooth it", '\u{E9D9}', "smooth"),
            (if banked { "No banking" } else { "Bank bends" }, '\u{E8AD}', if banked { "flat" } else { "bank" }),
            ("Join crossings", '\u{E71B}', "join"),
            ("Other way round", '\u{E8AB}', "reverse"),
            ("Is the lap", '\u{E916}', "lap"),
            ("Row on the left", '\u{E8FD}', "row_left"),
            ("Row on the right", '\u{E8FD}', "row_right"),
            ("Side view", '\u{E9D2}', "profile"),
            ("Onto the ground", '\u{E896}', "level_road"),
            ("Rails at drops", '\u{E7BA}', "rails"),
            ("Bridges, tunnels", '\u{E8AD}', "spans"),
        ];
        if r.traffic {
            bs.push(("Houses along it", '\u{E80F}', "houses"));
        }
        for (k, (name, icon, what)) in bs.iter().enumerate() {
            let q = [x + (k % 2) as f32 * (half + 4.0 * s), y + (k / 2) as f32 * 32.0 * s, half, 29.0 * s];
            if g.button(q, name, Some(*icon), *what == "lap" && lap || *what == "profile" && self.ui.profile) {
                acts.push(match *what { "row_left" => Act::Row(-1.0), "row_right" => Act::Row(1.0), w => Act::Do(w) });
            }
            g.tip(q, match *what {
                "houses" => "Homes on both sides, their fronts to the road, where there is room",
                "reverse" => "It is driven the other way: matters for a race track and a one way street",
                "open" | "close" => "A road that goes round, or one from here to there",
                "smooth" => "Takes the bumps out of its height",
                "bank" => "Leans every bend for the speed it is driven at",
                "join" => "Where it runs across other roads",
                "profile" => "Its heights seen from the side, to drag up and down (P)",
                "spans" => "A bridge where the road is high over the ground, a tunnel where it is deep in a hill",
                "rails" => "Guard rails wherever it goes down beside the road",
                "level_road" => "Goes with the hills again, no steeper than 15 %",
                "lap" => "The AI and the lap time go round this road",
                "row_left" | "row_right" => "Guard rails, fences or trees all along that side",
                _ => "",
            });
        }
        y += bs.len().div_ceil(2) as f32 * 32.0 * s;
        self.buttons(g, acts, x, y, w)
    }

    fn ground_box(&mut self, g: &mut Gui, acts: &mut Vec<Act>, x: f32, mut y: f32, w: f32) -> f32 {
        let s = g.s;
        g.title(x, y, "The ground");
        y += 20.0 * s;
        let now = self.c.tool;
        let b = (w - 9.0 * s) / 4.0;
        for (i, (tool, name, icon, tip)) in GROUND.iter().enumerate() {
            let r = [x + (i % 4) as f32 * (b + 3.0 * s), y + (i / 4) as f32 * 52.0 * s, b, 48.0 * s];
            let on = now == *tool;
            let over = g.over(r);
            g.round(r, 6.0, if on { t::accent(0.95) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x2a303b, 1.0) });
            g.icon(*icon, [r[0], r[1] + 5.0 * s, b, 20.0 * s], 16.0, t::fg(1.0));
            g.centre(name, [r[0], r[1] + 27.0 * s, b, 17.0 * s], 11.5, Weight::Semibold, t::fg(1.0));
            g.tip(r, tip);
            if over && g.i.click {
                acts.push(Act::Tool(*tool));
            }
        }
        y += 110.0 * s;
        y = file_button(g, acts, x, y, w);
        let o = &mut self.c.opts;
        if now == Tool::Ramp {
            if let Some(v) = g.slider([x, y, w, 36.0 * s], "ramp_w", "Width", o.ramp_width, 3.0, 100.0, &format!("{:.0} m", o.ramp_width)) {
                o.ramp_width = v.round();
            }
            return y + 42.0 * s;
        }
        if let Some(v) = g.slider([x, y, w, 36.0 * s], "radius", "Size", o.radius, 2.0, 400.0, &format!("{:.0} m", o.radius)) {
            o.radius = v.round();
        }
        y += 40.0 * s;
        if now != Tool::Brush(Brush::Paint) {
            if let Some(v) = g.slider([x, y, w, 36.0 * s], "strength", "Strength", o.strength, 0.02, 1.0, &format!("{:.0} %", o.strength * 100.0)) {
                o.strength = v;
            }
            y += 40.0 * s;
        }
        if let Some(v) = g.slider([x, y, w, 36.0 * s], "hard", "Hard edge", o.hard, 0.0, 0.95, &format!("{:.0} %", o.hard * 100.0)) {
            o.hard = v;
        }
        y += 44.0 * s;
        if now == Tool::Brush(Brush::Paint) {
            g.title(x, y, "Paint with");
            y += 18.0 * s;
            for (i, n) in terrain::KINDS.iter().enumerate() {
                let r = [x + (i % 3) as f32 * (w + 4.0 * s) / 3.0, y + (i / 3) as f32 * 47.0 * s, (w - 8.0 * s) / 3.0, 43.0 * s];
                let on = o.paint == i as u8;
                let over = g.over(r);
                g.round(r, 5.0, if on { [1.0; 4] } else if over { t::hex(0x5b6677, 1.0) } else { t::hex(0x2a303b, 1.0) });
                let c = super::gpu::ground_colour(i as u8).0.map(|c| c * 1.5);
                let m = 2.0 * s;
                g.round([r[0] + m, r[1] + m, r[2] - 2.0 * m, r[3] - 2.0 * m], 4.0, [c[0], c[1], c[2], 1.0]);
                g.rect([r[0] + m, r[1] + r[3] - 19.0 * s, r[2] - 2.0 * m, 17.0 * s], [0.0, 0.0, 0.0, 0.45]);
                g.centre(n, [r[0], r[1] + r[3] - 19.0 * s, r[2], 17.0 * s], 11.0, Weight::Semibold, [1.0; 4]);
                if over && g.i.click {
                    o.paint = i as u8;
                }
            }
            y += 3.0 * 47.0 * s;
        }
        y
    }

    // ------------------------------------------------------------ bottom --

    /// What the mouse and the keys do right now.
    fn hints(&self) -> Vec<(&'static str, String)> {
        let h = |k: &'static str, w: &str| (k, w.to_string());
        if self.play.is_some() {
            return vec![h("Esc", "stop")];
        }
        if self.tv.is_some() {
            return vec![h("", &self.tv_said), h("Esc", "stop")];
        }
        if self.through.is_some() && self.t.drag.is_none() {
            return vec![h("", "Through the TV camera"), h("Right button + W A S D", "move it, then: Put it where I am now"), h("Esc", "back to your own eyes")];
        }
        match (&self.t.drag, self.c.tool) {
            (Some(Drag::Look), _) => return vec![h("W A S D", "fly"), h("Q E", "down, up"), h("Shift", "fast"), h("Wheel", &format!("speed: {:.0} m/s", self.cam.speed))],
            (Some(Drag::Items { moved: true, .. }), _) => return vec![h("", "Let go to put it here"), h("Ctrl", "whole metres"), h("Esc", "back")],
            (Some(Drag::Handle { .. }), _) => return vec![h("", "Let go when it is right"), h("Ctrl", "in steps"), h("Esc", "back")],
            (Some(Drag::Put { .. }), _) => return vec![h("", "Drag to turn it, let go to put it down"), h("Ctrl", "in steps of 15"), h("Esc", "not here")],
            _ => {}
        }
        match self.c.tool {
            Tool::Select => match (&self.t.hover, self.c.sel.is_empty()) {
                (Some(Sel::Road(_)), _) => vec![h("Click", "pick the road, then drag its points"), h("Double click", "a new point here"), h("Right button", "look round")],
                (Some(q), _) if own_no(q).is_some() => vec![h("Click", "the track's own: a click makes it yours to move or delete")],
                (Some(_), _) => vec![h("Click", "pick it"), h("Ctrl+Click", "one more"), h("Drag", "move it"), h("Double click", "go there"), h("Right button", "look round")],
                (None, false) => vec![h("Drag the arrows", "move"), h("the ring", "turn"), h("Ctrl+D", "one more"), h("Del", "delete"), h("F", "look at it"), h("Esc", "let go")],
                (None, true) => vec![h("Click", "pick a thing or a road"), h("Drag", "a box over several"), h("Right button + W A S D", "fly"), h("Wheel", "closer"), h("T", "from above"), h("F1", "all keys")],
            },
            Tool::Place(k) => {
                let k = &KINDS[k];
                match k.shape {
                    Shape::Area if self.c.draft.is_empty() => vec![h("Click", "the first corner of the area"), h("Esc", "done")],
                    Shape::Area => vec![h("Click", "the next corner"), h("Enter", "finish"), h("Backspace", "the last one back"), h("Esc", "drop it")],
                    Shape::Path if self.c.draft.is_empty() => vec![h("Click", "where the row begins"), h("Esc", "done")],
                    Shape::Path => vec![h("Click", "the next bend"), h("Enter", "finish"), h("Backspace", "the last one back"), h("Esc", "drop it")],
                    Shape::Lines3 => vec![h("Click", ["where the gap is measured", "where the wing may open", "where it closes"][self.c.draft.len().min(2)]), h("Esc", "stop")],
                    Shape::Flight => vec![h("Space", "this view into the flyover"), h("Right button + W A S D", "fly on"), h("Esc", "done")],
                    Shape::Line => vec![h("Click", "a line across the road here"), h("Esc", "done")],
                    _ => vec![h("Click", &format!("put down: {}", k.name.to_lowercase())), h("Hold and drag", "turn it yourself"), h("Esc", "done")],
                }
            }
            Tool::Road => {
                if self.c.drawing.is_some() || !self.c.draft.is_empty() {
                    vec![h("Click", "the next point"), h("Backspace", "the last one back"), h("Click the first point", "close the loop"), h("Enter", "the road ends"), h("Wheel", "closer")]
                } else {
                    match &self.t.hover {
                        Some(Sel::Node(..)) => vec![h("Drag", "move the point"), h("Click an end", "go on with that road")],
                        _ => vec![h("Click", "where the road begins"), h("on a road", "it branches off there"), h("Esc", "done")],
                    }
                }
            }
            Tool::Brush(Brush::Paint) => vec![h("Hold", &format!("paint: {}", terrain::KINDS[self.c.opts.paint as usize].to_lowercase())), h("[ ]", &format!("size {:.0} m", self.c.opts.radius)), h("Esc", "done")],
            Tool::Brush(b) => vec![h("Hold", match b { Brush::Raise => "raise", Brush::Lower => "lower", Brush::Smooth => "smooth", Brush::Flatten => "level to where you pressed", Brush::Noise => "bumps", Brush::Paint => "paint" }),
                                   h("Shift", "the other way"), h("Ctrl", "smooth"), h("[ ]", &format!("size {:.0} m", self.c.opts.radius)), h("Esc", "done")],
            Tool::Ramp => vec![h("Drag", "from the low end to the high end"), h("Esc", "done")],
            Tool::Mark(_) => vec![h("Click", "paint it here"), h("Hold and drag", "turn it yourself"), h("Esc", "done")],
            Tool::Piece(2) => vec![h("Click", "on a road or a crossing: it takes its place"), h("Esc", "done")],
            Tool::Piece(_) => vec![h("Click", "on a road, to the side the new one goes"), h("in the open", "both roads are new"), h("Esc", "done")],
            Tool::Set(_) => vec![h("Click", "put the set down, its front to the road"), h("Hold and drag", "turn it yourself"), h("Esc", "done")],
            Tool::Strew => vec![h("Hold", "strew"), h("Shift", "take away"), h("[ ]", &format!("size {:.0} m", self.c.opts.radius.min(80.0))), h("Esc", "done")],
            Tool::Pits if self.c.draft.is_empty() => vec![h("Click", "where the pit lane leaves the lap"), h("Esc", "done")],
            Tool::Pits => vec![h("Click", "where it comes back, on the side it is to lie"), h("Backspace", "the first click back"), h("Esc", "stop")],
        }
    }

    fn bottom(&mut self, g: &mut Gui) {
        let s = g.s;
        let r = [0.0, g.hh - 32.0 * s, g.w, 32.0 * s];
        g.rect(r, t::hex(0x181b21, 0.95));
        g.panels.push(r);
        let y = r[1] + 8.0 * s;
        let info = {
            let at = self.t.at.map_or(String::new(), |h| format!("{:.0}, {:.0}, {:.1} m high", h.p.x, h.p.z, h.p.y));
            let speed = if self.cam.top.is_some() { "from above".into() } else { format!("{:.0} m/s", self.cam.speed) };
            format!("{at}     {speed}     {:.0} fps", self.fps)
        };
        let iw = g.text_w(&info, 11.5, Weight::Regular) + 16.0 * s;
        g.line(&info, [g.w - iw, y - 1.0 * s, iw, 19.0 * s], 11.5, Weight::Regular, t::dim(1.0));
        let mut x = 14.0 * s;
        if self.starting {
            g.key(x, y, "", "Getting the road ready to drive...");
            return;
        }
        for (k, what) in self.hints() {
            let n = g.text_w(k, 11.0, Weight::Semibold) + g.text_w(&what, 12.5, Weight::Regular) + 17.0 * s;
            if x + n > g.w - iw - 10.0 * s {
                break;
            }
            x += g.key(x, y, k, &what) + 18.0 * s;
        }
    }

    // ----------------------------------------------------------- dialogs --

    fn veil(&self, g: &mut Gui) {
        let all = [0.0, 0.0, g.w, g.hh];
        g.rect(all, [0.0, 0.0, 0.0, 0.45]);
        g.panels.push(all);
    }

    fn ask_box(&mut self, g: &mut Gui) {
        if !matches!(self.ask, Some(Ask::Tour(_))) {
            self.veil(g);
        }
        // (the editor's own keys rest meanwhile)
        let esc = g.i.keys.contains(&winit::keyboard::KeyCode::Escape);
        match self.ask {
            Some(Ask::Share | Ask::Coming) if esc => return (self.ask, self.coming) = (None, None),
            Some(Ask::Tour(n)) => return self.tour_box(g, n),
            Some(Ask::Versions | Ask::Car) if esc => return self.ask = None,
            Some(Ask::Car) => return self.cars_box(g),
            Some(Ask::Versions) => return self.versions_box(g),
            Some(Ask::Share) => return self.share_box(g),
            Some(Ask::Coming) => return self.coming_box(g),
            _ => {}
        }
        let s = g.s;
        let r = [(g.w - 460.0 * s) * 0.5, g.hh * 0.36, 460.0 * s, 158.0 * s];
        g.panel(r, 10.0);
        let quit = self.ask == Some(Ask::Quit);
        g.text(if quit { "Save the map before closing?" } else { "There are changes from last time" }, r[0] + 22.0 * s, r[1] + 18.0 * s, 17.0, Weight::Semibold, t::fg(1.0));
        g.wrap(if quit { "Without saving, the changes go to the older versions of this map (F1)." } else { "evoview was closed before they were saved. Go on with them, or with the map as it was saved?" },
               r[0] + 22.0 * s, r[1] + 48.0 * s, r[2] - 44.0 * s, 13.0, t::label(1.0));
        let names: &[&str] = if quit { &["Save", "Do not save", "Back"] } else { &["Go on with them", "The saved map"] };
        let mut x = r[0] + 22.0 * s;
        for (i, n) in names.iter().enumerate() {
            let w = g.text_w(n, 12.5, Weight::Semibold) + 34.0 * s;
            if g.button([x, r[1] + r[3] - 50.0 * s, w, 32.0 * s], n, None, i == 0) {
                self.ask = None;
                match (quit, i) {
                    (true, 0) => {
                        self.save();
                        if !self.c.unsaved() {
                            self.leave();
                        }
                    }
                    (true, 1) => {
                        super::project::put_aside(Some(&self.c.s), &self.c.dir);
                        self.leave();
                    }
                    (false, 0) => {
                        if let Some(st) = super::project::unsaved(&self.c.dir) {
                            self.c.s = st;
                            self.c.commit("Changes from last time");
                            self.c.say("Your changes are back. Save them with Ctrl+S");
                        }
                    }
                    (false, _) => super::project::put_aside(None, &self.c.dir),
                    _ => {}
                }
            }
            x += w + 8.0 * s;
        }
    }

    fn help_box(&mut self, g: &mut Gui) {
        self.veil(g);
        let s = g.s;
        let r = [(g.w - 900.0 * s) * 0.5, (g.hh - 606.0 * s) * 0.5, 900.0 * s, 606.0 * s];
        g.panel(r, 10.0);
        g.text("Keys and mouse", r[0] + 26.0 * s, r[1] + 18.0 * s, 18.0, Weight::Semibold, t::fg(1.0));
        let cols: [&[(&str, &str)]; 2] = [
            &[("", "Looking round"), ("Right button", "look; with it W A S D fly, Q E down and up"), ("Wheel", "closer; with the right button: how fast you fly"), ("Middle button", "slide the view"),
              ("Shift / Alt", "fly fast / slow"), ("T", "from above, and back"), ("N", "by night, and back"), ("F", "look at what is picked"), ("L", "look through a TV camera"), ("P", "a road's heights from the side"), ("H", "hide the panels"),
              ("", "Picking and moving"), ("Click", "pick; Ctrl+click one more; drag a box over several"), ("Drag", "move on the ground; Ctrl: whole metres"), ("Arrows, ring", "move one way, lift, turn"),
              ("R / Shift+R", "turn by 15 degrees"), ("M", "mirror"), ("Page up / down", "up and down 10 cm (Shift: 1 m)"), ("End", "down on the ground"), ("G", "things follow the ground, or keep their height")],
            &[("", "Changing"), ("Ctrl+D", "one more of what is picked"), ("Ctrl+C / V", "copy, put where the mouse is"), ("Del", "delete"), ("Ctrl+Z / Y", "undo, do again"), ("Ctrl+S", "save"),
              ("", "Drawing"), ("Enter, double click", "finish an area, a row or a road"), ("Backspace", "the last point back"), ("Esc", "stop, then back to picking"), ("[ ]", "size of the ground tools"),
              ("Shift / Ctrl", "ground: the other way / smooth"), ("Space", "a view into a flyover; play it"), ("", "Tools"), ("1  2  3", "select, road, ground"), ("F5", "drive the map; Esc comes back"), ("Shift+F5", "the AI drives a lap"), ("F9", "build the track for the game")],
        ];
        for (c, list) in cols.iter().enumerate() {
            let x = r[0] + (26.0 + c as f32 * 438.0) * s;
            let mut y = r[1] + 56.0 * s;
            for (k, w) in *list {
                if k.is_empty() {
                    y += 8.0 * s;
                    g.title(x, y, w);
                    y += 22.0 * s;
                    continue;
                }
                let kw = g.text_w(k, 11.0, Weight::Semibold) + 11.0 * s;
                g.key(x, y, k, "");
                g.line(w, [x + kw.max(112.0 * s) + 10.0 * s, y - 1.0 * s, 300.0 * s, 19.0 * s], 12.5, Weight::Regular, t::label(1.0));
                y += 25.0 * s;
            }
        }
        if g.button([r[0] + r[2] - 110.0 * s, r[1] + 14.0 * s, 92.0 * s, 28.0 * s], "Close", None, false) {
            self.ui.help = false;
        }
        if g.button([r[0] + r[2] - 256.0 * s, r[1] + 14.0 * s, 138.0 * s, 28.0 * s], "Show me round", None, false) {
            (self.ui.help, self.ask) = (false, Some(Ask::Tour(0)));
        }
        if g.button([r[0] + r[2] - 402.0 * s, r[1] + 14.0 * s, 138.0 * s, 28.0 * s], "Older versions", None, false) {
            self.ui.help = false;
            self.show_versions();
        }
    }
}

/// A thing of the library, small, from the side.
fn shape(g: &mut Gui, r: [f32; 4], a: &super::library::Asset) {
    let (lo, hi) = (a.lo, a.hi);
    let turn = |p: Vec3| {
        // from a little above and to one side
        let (x, z) = (p.x * 0.82 + p.z * 0.57, -p.x * 0.57 + p.z * 0.82);
        (x, -p.y + z * 0.28, z)
    };
    let c: Vec<(f32, f32, f32)> = (0..8).map(|i| turn(Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z }))).collect();
    let (x0, x1) = c.iter().fold((f32::MAX, f32::MIN), |q, p| (q.0.min(p.0), q.1.max(p.0)));
    let (y0, y1) = c.iter().fold((f32::MAX, f32::MIN), |q, p| (q.0.min(p.1), q.1.max(p.1)));
    let k = (r[2] / (x1 - x0).max(0.01)).min(r[3] / (y1 - y0).max(0.01));
    let (cx, cy) = (r[0] + r[2] * 0.5 - (x0 + x1) * 0.5 * k, r[1] + r[3] * 0.5 - (y0 + y1) * 0.5 * k);
    // far to near; a big shape every few triangles
    let step = (a.mesh.i.len() / 3 / 220).max(1);
    let mut ts: Vec<(f32, [(f32, f32); 3], C)> = a.mesh.i.chunks_exact(3).step_by(step).filter_map(|t| {
        let v = [0, 1, 2].map(|i| &a.mesh.v[t[i] as usize]);
        let p = v.map(|v| turn(v.p.into()));
        let n = (Vec3::from(v[1].p) - Vec3::from(v[0].p)).cross(Vec3::from(v[2].p) - Vec3::from(v[0].p)).normalize_or_zero();
        // (the camera looks along -z of the turned frame, a little down)
        if n.dot(Vec3::new(0.55, 0.28, 0.79)) < 0.0 {
            return None;
        }
        let l = 0.45 + 0.75 * n.dot(Vec3::new(0.35, 0.8, 0.45)).max(0.0);
        let q = v[0].c;
        let col = [q[0], q[1], q[2]].map(|c| (c as f32 / 255.0 * l * 1.5 + 0.01).min(1.0));
        Some((p[0].2 + p[1].2 + p[2].2, p.map(|p| ((cx + p.0 * k) / g.w, (cy + p.1 * k) / g.hh)), [col[0], col[1], col[2], 1.0]))
    }).collect();
    ts.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, p, c) in ts {
        g.h.tri(p, c);
    }
}

/// Real land and roads: the way to a file, wherever it helps.
fn file_button(g: &mut Gui, acts: &mut Vec<Act>, x: f32, y: f32, w: f32) -> f32 {
    let r = [x, y, w, 30.0 * g.s];
    if g.button(r, "Bring in a real place...", Some('\u{E909}'), false) {
        acts.push(Act::Do("file"));
    }
    g.tip(r, "Land from a height map, roads from an OpenStreetMap file. Files can also be dropped on the window");
    y + 40.0 * g.s
}

fn field_name(k: &str) -> String {
    if let Some(n) = [("yaw", "heading"), ("left", "left side"), ("right", "right side"), ("edge_left", "left side"), ("edge_right", "right side"), ("tight", "sharp corner"), ("bank", "banking"),
                         ("speed_kmh", "speed limit"), ("shape_terrain", "ground beside it"), ("preset", "kind of road")].iter().find(|n| n.0 == k) {
        return n.1.into();
    }
    KINDS.iter().flat_map(|q| q.fields).find(|f| f.key == k).map_or_else(|| k.replace('_', " "), |f| f.name.to_lowercase())
}

/// Names over the map's things, the box being drawn, a word at the mouse.
pub fn labels(e: &Editor, hud: &mut Hud, l: &[([f32; 2], String, C, bool)], boxed: Option<([f32; 2], [f32; 2])>, note: Option<String>) {
    if e.ui.off && note.is_none() && boxed.is_none() {
        return;
    }
    let s = scale(e.size);
    let (w, h) = (e.size.0 as f32, e.size.1 as f32);
    let edge = 60.0 * s;
    // (the panels are drawn already: names stay clear of them)
    let covered = e.ask.is_some() || e.ui.help || e.bring.is_some();
    let low = if e.ui.build_open { 334.0 } else if e.ui.check.is_some() { 300.0 } else if e.ui.profile { 226.0 } else { 40.0 };
    let clear = |x: f32, y: f32, tw: f32| !covered && y > edge && y < h - low * s && (e.ui.off || (x - tw * 0.5 > 244.0 * s && x + tw * 0.5 < w - 308.0 * s));
    let mut put: Vec<[f32; 4]> = Vec::new();
    for (p, text, c, lit) in l.iter().filter(|x| x.3).chain(l.iter().filter(|x| !x.3)) {
        let px = if *lit { 13.0 } else { 11.5 };
        let tw = hud.label_w(text, px * s / h, Weight::Semibold) * w;
        let r = [p[0] - tw * 0.5 - 6.0 * s, p[1] - 19.0 * s, tw + 12.0 * s, 19.0 * s];
        if !clear(p[0], p[1], tw) || put.iter().any(|q| r[0] < q[0] + q[2] && q[0] < r[0] + r[2] && r[1] < q[1] + q[3] && q[1] < r[1] + r[3]) {
            continue;
        }
        put.push(r);
        hud.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, 4.0 * s, t::hex(0x14171c, if *lit { 0.95 } else { 0.72 }));
        hud.round_rect(r[0] / w, r[1] / h, 3.0 * s / w, r[3] / h, 1.0, *c);
        hud.label(text, (r[0] + 7.0 * s) / w, (r[1] + 1.0 * s) / h, px * s / h, Weight::Semibold, t::fg(if *lit { 1.0 } else { 0.9 }));
    }
    if let Some((a, b)) = boxed {
        let (x0, y0, x1, y1) = (a[0].min(b[0]), a[1].min(b[1]), a[0].max(b[0]), a[1].max(b[1]));
        hud.rect(x0 / w, y0 / h, (x1 - x0) / w, (y1 - y0) / h, t::accent(0.14));
        let p = s.max(1.0);
        for r in [[x0, y0, x1 - x0, p], [x0, y1 - p, x1 - x0, p], [x0, y0, p, y1 - y0], [x1 - p, y0, p, y1 - y0]] {
            hud.rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, t::accent(0.9));
        }
    }
    if let Some(n) = note {
        let m = e.inp.m;
        let tw = hud.label_w(&n, 12.5 * s / h, Weight::Semibold) * w;
        let r = [m[0] + 18.0 * s, m[1] + 14.0 * s, tw + 14.0 * s, 23.0 * s];
        hud.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, 4.0 * s, t::hex(0x14171c, 0.9));
        hud.label(&n, (r[0] + 7.0 * s) / w, (r[1] + 2.5 * s) / h, 12.5 * s / h, Weight::Semibold, t::fg(1.0));
    }
}

/// While driving: how to come back.
pub fn driving(hud: &mut Hud, size: (u32, u32), laps: &super::racing::Laps, keys: f32) {
    let s = scale(size);
    let (w, h) = (size.0 as f32, size.1 as f32);
    let m = "Esc: back to the editor, here";
    let tw = hud.label_w(m, 12.5 * s / h, Weight::Semibold) * w;
    let r = [(w - tw) * 0.5 - 12.0 * s, 10.0 * s, tw + 24.0 * s, 26.0 * s];
    hud.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, 6.0 * s, t::glass());
    hud.label(m, (r[0] + 12.0 * s) / w, (r[1] + 4.0 * s) / h, 12.5 * s / h, Weight::Semibold, t::fg(1.0));
    if keys > 0.0 {
        // what drives the car, for who has no wheel
        let list = [("\u{2191}", "gas"), ("\u{2193}", "brake, then back"), ("\u{2190} \u{2192}", "steer"), ("Space", "handbrake"), ("X  Z", "gear up, down (it changes by itself until you do)"), ("C", "another camera")];
        let px = 14.0;
        let cap = |hud: &mut Hud, k: &str| (hud.label_w(k, px * s / h, Weight::Semibold) * w + 16.0 * s).max(30.0 * s);
        let wide: f32 = list.iter().map(|(k, m)| cap(hud, k) + hud.label_w(m, px * s / h, Weight::Regular) * w + 26.0 * s).sum::<f32>() + 10.0 * s;
        let r = [(w - wide) * 0.5, 44.0 * s, wide, 42.0 * s];
        let fade = |c: C, a: f32| [c[0], c[1], c[2], c[3] * a];
        hud.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, 8.0 * s, fade(t::hex(0x14171c, 0.88), keys));
        let mut x = r[0] + 14.0 * s;
        for (k, m) in list {
            let c = cap(hud, k);
            hud.round_rect(x / w, (r[1] + 8.0 * s) / h, c / w, 26.0 * s / h, 5.0 * s, fade(t::hex(0x39414e, 1.0), keys));
            let kw = hud.label_w(k, px * s / h, Weight::Semibold) * w;
            hud.label(k, (x + (c - kw) * 0.5) / w, (r[1] + 11.0 * s) / h, px * s / h, Weight::Semibold, t::fg(keys));
            x += c + 8.0 * s;
            hud.label(m, x / w, (r[1] + 11.0 * s) / h, px * s / h, Weight::Regular, fade(t::label(1.0), keys));
            x += hud.label_w(m, px * s / h, Weight::Regular) * w + 18.0 * s;
        }
    }
    if !laps.any() {
        return;
    }
    // the lap's time, at the top right
    let clock = super::racing::clock;
    let splits = laps.splits();
    let r = [w - 236.0 * s, 14.0 * s, 220.0 * s, if splits.is_empty() { 92.0 } else { 112.0 } * s];
    hud.round_rect(r[0] / w, r[1] / h, r[2] / w, r[3] / h, 8.0 * s, t::glass());
    let mut put = |text: &str, x: f32, y: f32, px: f32, wt: Weight, c: C| { hud.label(text, (r[0] + x * s) / w, (r[1] + y * s) / h, px * s / h, wt, c); };
    put(&if laps.count > 0 { format!("Lap {}", laps.count + 1) } else if laps.now.is_some() { "Lap 1".into() } else { "To the start line".to_string() }, 14.0, 7.0, 12.0, Weight::Regular, t::label(1.0));
    put(&laps.now.map_or("-:--.---".into(), clock), 14.0, 22.0, 24.0, Weight::Semibold, t::fg(1.0));
    put(&format!("Last  {}", laps.last.map_or("-".into(), clock)), 14.0, 64.0, 12.0, Weight::Regular, t::label(1.0));
    put(&format!("Best  {}", laps.best.map_or("-".into(), clock)), 118.0, 64.0, 12.0, Weight::Regular, t::ok(1.0));
    for (i, d) in splits.iter().enumerate().take(3) {
        put(&format!("S{} {}", i + 1, d.map_or("-".into(), |d| format!("{d:.2}"))), 14.0 + i as f32 * 66.0, 84.0, 12.0, Weight::Regular, t::fg(0.9));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_can_be_put_down_from_the_bar() {
        for k in KINDS {
            assert_eq!(GROUPS.iter().filter(|g| g.2.contains(&k.id)).count(), (k.id != "scenery") as usize, "{}", k.id);
        }
        for g in GROUPS {
            assert!(g.2.iter().all(|i| !kinds::kind(i).id.is_empty()));
        }
    }

    #[test]
    fn roads_have_names_for_everything_they_can_be() {
        for p in roads::PRESETS {
            assert!(SURFACES.iter().any(|s| s.0 == p.surface) && MARKINGS.iter().any(|s| s.0 == p.markings) && EDGES.iter().any(|s| s.0 == p.edge), "{}", p.id);
        }
    }
}
