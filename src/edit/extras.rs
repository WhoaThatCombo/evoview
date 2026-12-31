//! Beside the panels of ui.rs: the first steps of somebody new, "Check my
//! map", a road's heights seen from the side, and what is remembered of the
//! person at the keyboard (favourite things, that the first steps were seen).

use super::check::{check, Finding};
use super::gui::Gui;
use super::ui::GREEN;
use super::view::Editor;
use super::{Sel, Tool};
use crate::hud::{theme as t, Hud, Weight};
use glam::Vec3;
use serde_json::{json, Value};
use std::collections::{BTreeSet, HashSet};
use std::path::PathBuf;

/// What the editor remembers from map to map: %APPDATA%/evoview/editor.json.
#[derive(Default, Clone)]
pub struct Known {
    pub favourites: BTreeSet<String>,
    /// the first steps were done or put away
    pub steps_seen: bool,
    /// the tour of the window was shown
    pub tour_seen: bool,
    /// the car of the last test drives (cars.rs)
    pub car: Option<String>,
    /// the map is shown the simple way only (look.rs)
    pub plain: bool,
    file: Option<PathBuf>,
}

impl Known {
    pub fn load() -> Known {
        // (EVOVIEW_EDIT_HOME: another folder, for tests)
        let file = crate::envc::var_os("EVOVIEW_EDIT_HOME").map(PathBuf::from).or_else(|| Some(PathBuf::from(crate::envc::var_os("APPDATA")?).join("evoview"))).map(|d| d.join("editor.json"));
        Known::from(file)
    }

    fn from(file: Option<PathBuf>) -> Known {
        let v: Value = file.as_ref().and_then(|f| std::fs::read(f).ok()).and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or(Value::Null);
        Known {
            favourites: v.get("favourites").and_then(|a| a.as_array()).map_or(BTreeSet::new(), |a| a.iter().filter_map(|s| s.as_str().map(str::to_string)).collect()),
            steps_seen: v.get("steps_seen").and_then(|b| b.as_bool()).unwrap_or(false),
            tour_seen: v.get("tour_seen").and_then(|b| b.as_bool()).unwrap_or(false),
            car: v.get("car").and_then(|c| c.as_str()).map(str::to_string),
            plain: v.get("plain").and_then(|b| b.as_bool()).unwrap_or(false),
            file,
        }
    }

    pub fn save(&self) {
        let Some(f) = &self.file else { return };
        if let Some(d) = f.parent() {
            let _ = std::fs::create_dir_all(d);
        }
        let v = json!({"favourites": self.favourites, "steps_seen": self.steps_seen, "tour_seen": self.tour_seen, "car": self.car, "plain": self.plain});
        if let Err(e) = std::fs::write(f, serde_json::to_vec_pretty(&v).unwrap()) {
            eprintln!("edit: {} could not be written: {e}", f.display());
        }
    }

    /// (without a file there is nobody to remember it for: a script)
    pub fn tour_due(&self) -> bool {
        self.file.is_some() && !self.tour_seen
    }

    /// The person's own sets of things.
    pub fn sets_dir(&self) -> Option<PathBuf> {
        Some(self.file.as_ref()?.parent()?.join("sets"))
    }

    /// Where a map goes that cannot be saved in its own folder.
    pub fn rescue_dir(&self) -> Option<PathBuf> {
        Some(self.file.as_ref()?.parent()?.join("rescued"))
    }

    /// What was copied last, for the next map.
    pub fn clip(&self) -> Option<PathBuf> {
        Some(self.file.as_ref()?.parent()?.join("editor_copied.json"))
    }

    pub fn flip(&mut self, id: &str) {
        if !self.favourites.remove(id) {
            self.favourites.insert(id.into());
        }
        self.save();
    }
}

/// The first steps: shown on an empty map until they are done or put away.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Steps {
    pub on: bool,
    pub driven: bool,
    pub built: bool,
    /// a road that is to stay open
    pub open: bool,
}

/// A height being dragged in the side view.
#[derive(Clone)]
pub struct Lift {
    road: String,
    node: usize,
    mouse: f32,
    y: f32,
    /// metres a pixel and the lowest height, as they were
    view: (f32, f32),
}

impl Editor {
    /// Which of the first steps is next: 0 draw, 1 close, 2 start, 3 drive,
    /// 4 build, 5 all done.
    pub fn step_now(&self) -> usize {
        let drawing = self.c.drawing.is_some() || !self.c.draft.is_empty();
        let road = self.c.s.roads.iter().any(|r| r.nodes.len() > 2);
        let lap = self.c.lap_line();
        // (an everyday road need not go round, and cars start from a place)
        let everyday = self.c.everyday();
        let shut = lap.as_ref().is_some_and(|l| l.1.closed) || self.steps.open || (everyday && !drawing);
        if !road || (drawing && !shut) {
            if road { 1 } else { 0 }
        } else if !shut {
            1
        } else if !self.c.s.objects.iter().any(|o| o.kind == "start_line" || (everyday && o.kind == "freeroam_place")) {
            2
        } else if !self.steps.driven {
            3
        } else if !self.steps.built {
            4
        } else {
            5
        }
    }

    pub fn steps_box(&mut self, hud: &mut Hud, dt: f32) {
        if !self.steps.on || self.ui.off || self.ui.build_open || self.ui.check.is_some() || self.ask.is_some() || self.bring.is_some() || self.ui.help || self.ui.profile {
            return;
        }
        let s = super::ui::scale(self.size);
        let (w, h) = (self.size.0 as f32, self.size.1 as f32);
        let mut keep = std::mem::take(&mut self.keep);
        let inp = self.inp.clone();
        let mut g = Gui { h: hud, i: &inp, k: &mut keep, s, w, hh: h, dt, panels: Vec::new(), blocked: self.t.drag.is_some() };
        let now = self.step_now();
        let drawing = self.c.drawing.is_some() || !self.c.draft.is_empty();
        let (title, text, button): (&str, &str, Option<(&str, char, &str)>) = match now {
            0 if self.c.tool == Tool::Road => ("Draw a road", "Click on the grass where it goes, point by point. The points can be moved later.", None),
            0 => ("Draw a road", "Every map begins with one. You draw it from above; T brings you back down.", Some(("Road", '\u{2}', "tool_road"))),
            1 if drawing => ("Close the loop", "Go on clicking. A click on the first point again closes the loop.", None),
            1 => ("Close the loop", "A race track goes round. A road from A to B can stay open.", Some(("Close it", '\u{E72C}', "close_lap"))),
            2 if self.c.everyday() => ("A place to start from", "Where cars stand at first when somebody roams here: beside the road.", Some(("Put one", '\u{E707}', "tool_place"))),
            2 => ("Set up the start", "The start line, the grid and the timing lines, on the longest straight.", Some(("Set it up", '\u{E945}', "auto_start"))),
            3 => ("Drive it", "At once, as it is now. Esc brings you back to the editor.", Some(("Test", '\u{E768}', "test"))),
            4 if self.c.everyday() => ("Build it", "Makes the map for the game. Before that: more roads, houses along them, trees, as you like.", Some(("Build", '\u{E90F}', "build"))),
            4 => ("Build it", "Makes the track for the game. Before that: pits, cameras, trees and stands, as you like.", Some(("Build", '\u{E90F}', "build"))),
            _ => ("That is all there is to it", "Things, cameras and people are in the tools at the top. F1 shows all keys.", Some(("Done", '\u{E73E}', "steps_done"))),
        };
        let bw = 640.0 * s;
        let r = [(w - bw) * 0.5, h - 136.0 * s, bw, 66.0 * s];
        g.panel(r, 10.0);
        // how far one is
        for i in 0..5 {
            let q = [r[0] + (18.0 + i as f32 * 17.0) * s, r[1] + 13.0 * s, 11.0 * s, 4.0 * s];
            g.round(q, 2.0, if i < now { t::ok(1.0) } else if i == now { t::accent(1.0) } else { t::hex(0x3a424f, 1.0) });
        }
        g.line(&format!("{}{title}", if now < 5 { format!("{}. ", now + 1) } else { String::new() }), [r[0] + 18.0 * s, r[1] + 21.0 * s, bw - 200.0 * s, 20.0 * s], 14.5, Weight::Semibold, t::fg(1.0));
        g.line(text, [r[0] + 18.0 * s, r[1] + 41.0 * s, bw - 175.0 * s, 18.0 * s], 12.0, Weight::Regular, t::label(1.0));
        let mut act = None;
        if let Some((n, icon, what)) = button {
            if g.big_button([r[0] + bw - 146.0 * s, r[1] + 12.0 * s, 132.0 * s, 28.0 * s], n, icon, if now == 3 { GREEN } else { t::accent(0.95) }) {
                act = Some(what);
            }
        }
        let skip = [r[0] + bw - 146.0 * s, r[1] + 43.0 * s, 132.0 * s, 18.0 * s];
        if now < 5 {
            let words = if now == 1 && !drawing { "Leave it open" } else { "Hide these steps" };
            g.centre(words, skip, 11.0, Weight::Regular, if g.over(skip) { t::fg(1.0) } else { t::dim(1.0) });
            if g.over(skip) && g.i.click {
                act = Some(if now == 1 && !drawing { "steps_open" } else { "steps_done" });
            }
        }
        let over = g.over(r);
        self.keep = keep;
        self.t.over_ui |= over;
        if let Some(a) = act {
            self.do_named(a);
        }
    }

    pub fn steps_end(&mut self) {
        self.steps.on = false;
        self.known.steps_seen = true;
        self.known.save();
        self.wake();
    }

    // ---------------------------------------------------- older versions --

    pub fn show_versions(&mut self) {
        let list = super::project::versions(&self.c.dir);
        self.versions = list.into_iter().take(12).filter_map(|(at, p)| {
            let v: Value = serde_json::from_slice(&std::fs::read(p.join("map.json")).ok()?).ok()?;
            let n = |k: &str| v.get(k).and_then(|a| a.as_array()).map_or(0, |a| a.iter().filter(|o| o.get("of").is_none()).count());
            Some((at, p, n("roads"), n("objects")))
        }).collect();
        self.ask = Some(super::view::Ask::Versions);
        self.wake();
    }

    pub fn versions_box(&mut self, g: &mut Gui) {
        let s = g.s;
        let n = self.versions.len();
        let r = [(g.w - 520.0 * s) * 0.5, g.hh * 0.16, 520.0 * s, (132.0 + 32.0 * n.max(1) as f32) * s];
        g.panel(r, 10.0);
        let (x, w) = (r[0] + 24.0 * s, r[2] - 48.0 * s);
        g.text("Older versions of this map", x, r[1] + 16.0 * s, 18.0, Weight::Semibold, t::fg(1.0));
        g.wrap("Kept each time it is saved, and when changes were not wanted. Taking one is a step like any other: Ctrl+Z brings back what is here now.", x, r[1] + 44.0 * s, w, 12.0, t::label(1.0));
        let mut y = r[1] + 82.0 * s;
        if n == 0 {
            g.line("There are none yet.", [x, y, w, 26.0 * s], 12.5, Weight::Regular, t::dim(1.0));
        }
        let mut take = None;
        for (i, (at, _, roads, things)) in self.versions.iter().enumerate() {
            g.line(&super::project::ago(*at), [x, y, 160.0 * s, 27.0 * s], 13.0, Weight::Semibold, t::fg(1.0));
            g.line(&format!("{roads} road{}, {things} thing{}", if *roads == 1 { "" } else { "s" }, if *things == 1 { "" } else { "s" }), [x + 160.0 * s, y, 200.0 * s, 27.0 * s], 12.5, Weight::Regular, t::label(1.0));
            if g.button([x + w - 90.0 * s, y, 90.0 * s, 27.0 * s], "Take it", None, false) {
                take = Some(i);
            }
            y += 32.0 * s;
        }
        if g.button([r[0] + r[2] - 114.0 * s, r[1] + r[3] - 42.0 * s, 90.0 * s, 30.0 * s], "Close", None, false) {
            self.ask = None;
        }
        if let Some(i) = take {
            self.ask = None;
            match super::project::load(&self.versions[i].1) {
                Ok(st) => {
                    self.c.stop_drawing();
                    self.c.s = st;
                    self.c.sel.clear();
                    self.c.need_marks();
                    self.c.commit("An older version");
                    self.c.say(format!("The version from {}. Ctrl+Z goes back to the other", super::project::ago(self.versions[i].0)));
                }
                Err(e) => self.c.warn(format!("That version cannot be read: {e}")),
            }
        }
    }

    // ---------------------------------------------------------- the checks --

    pub fn check_now(&mut self) {
        self.ui.check = Some(check(&self.c));
        self.ui.checked = self.solid_rev();
        self.ui.build_open = false;
        self.wake();
    }

    /// Before building: what is wrong is shown first, once.
    pub fn check_first(&mut self) -> bool {
        if self.ui.check.is_some() {
            return true;
        }
        self.check_now();
        if self.ui.check.as_ref().is_some_and(|l| l.iter().any(|f| f.bad)) {
            self.ui.before_build = true;
            return false;
        }
        self.ui.check = None;
        true
    }

    pub fn check_box(&mut self, hud: &mut Hud, dt: f32) {
        if self.ui.check.is_none() || self.ui.off {
            return;
        }
        // (mended things go from the list by themselves)
        if self.ui.checked != self.solid_rev() && self.t.drag.is_none() && !self.inp.left {
            self.ui.check = Some(check(&self.c));
            self.ui.checked = self.solid_rev();
        }
        let list: Vec<Finding> = self.ui.check.take().unwrap();
        let s = super::ui::scale(self.size);
        let (w, h) = (self.size.0 as f32, self.size.1 as f32);
        let mut keep = std::mem::take(&mut self.keep);
        let inp = self.inp.clone();
        let mut g = Gui { h: hud, i: &inp, k: &mut keep, s, w, hh: h, dt, panels: Vec::new(), blocked: self.t.drag.is_some() || self.ask.is_some() || self.bring.is_some() };
        let rows = list.len().min(9);
        let rh = 27.0 * s;
        let tall = 52.0 * s + rh * rows.max(1) as f32 + 10.0 * s;
        let r = [246.0 * s, h - 42.0 * s - tall, w - 246.0 * s - 318.0 * s, tall];
        g.panel(r, 8.0);
        let bad = list.iter().filter(|f| f.bad).count();
        let title = if list.is_empty() { "Nothing to complain about".into() } else if bad == 0 { "Good to build. These are only worth a look".to_string() } else { format!("{bad} thing{} to mend", if bad == 1 { "" } else { "s" }) };
        g.icon(if bad > 0 { '\u{E7BA}' } else { '\u{E73E}' }, [r[0] + 12.0 * s, r[1] + 9.0 * s, 22.0 * s, 24.0 * s], 16.0, if bad > 0 { t::gold(1.0) } else { t::ok(1.0) });
        g.text(&title, r[0] + 42.0 * s, r[1] + 10.0 * s, 14.5, Weight::Semibold, t::fg(1.0));
        let (mut act, mut go, mut shut) = (None, None, false);
        if g.button([r[0] + r[2] - 80.0 * s, r[1] + 8.0 * s, 70.0 * s, 26.0 * s], "Close", None, false) {
            shut = true;
        }
        if self.ui.before_build && g.button([r[0] + r[2] - 198.0 * s, r[1] + 8.0 * s, 112.0 * s, 26.0 * s], if bad > 0 { "Build anyway" } else { "Build" }, None, bad == 0) {
            act = Some("build_now");
            shut = true;
        }
        let most = list.len() - rows;
        let mut first = *g.k.scroll.get("check").unwrap_or(&0.0);
        if g.over(r) {
            first -= g.i.wheel;
        }
        first = first.clamp(0.0, most as f32);
        g.k.scroll.insert("check", first);
        for (i, f) in list.iter().skip(first as usize).take(rows).enumerate() {
            let q = [r[0] + 10.0 * s, r[1] + 46.0 * s + i as f32 * rh, r[2] - 20.0 * s, rh - 2.0 * s];
            let over = g.over(q);
            if over && f.at.is_some() {
                g.round(q, 5.0, t::hex(0x2f3642, 1.0));
            }
            g.icon(if f.bad { '\u{E711}' } else { '\u{E7B3}' }, [q[0] + 4.0 * s, q[1], 20.0 * s, q[3]], 12.0, if f.bad { t::red(1.0) } else { t::gold(1.0) });
            let mut right = q[0] + q[2] - 6.0 * s;
            let mut on_button = false;
            if let Some((n, what)) = f.mend {
                let bw = g.text_w(n, 12.5, Weight::Semibold) + 24.0 * s;
                let b = [right - bw, q[1] + 1.0 * s, bw, q[3] - 2.0 * s];
                on_button = g.over(b);
                if g.button(b, n, None, false) {
                    act = Some(what);
                    go = f.sel.clone().map(|s| (Some(s), None));
                }
                right -= bw + 8.0 * s;
            }
            if f.at.is_some() {
                g.right_text("show me", [q[0], q[1], right - q[0], q[3]], 11.5, Weight::Regular, if over && !on_button { t::fg(1.0) } else { t::dim(1.0) });
                if over && !on_button && g.i.click {
                    go = Some((f.sel.clone(), f.at));
                }
            }
            g.line(&f.what, [q[0] + 30.0 * s, q[1], right - q[0] - 90.0 * s, q[3]], 12.5, Weight::Regular, t::fg(1.0));
        }
        if list.is_empty() {
            g.line("The map has all it needs, and nothing stands where it should not.", [r[0] + 42.0 * s, r[1] + 44.0 * s, r[2] - 60.0 * s, rh], 12.5, Weight::Regular, t::label(1.0));
        }
        let over = g.over(r);
        self.keep = keep;
        self.t.over_ui |= over;
        if shut {
            self.ui.before_build = false;
        } else {
            self.ui.check = Some(list);
        }
        if let Some((sel, at)) = go {
            self.c.set_tool(Tool::Select);
            self.c.sel = sel.into_iter().collect();
            if let Some(p) = at {
                self.look_out();
                self.cam.top = None;
                let f = self.cam.fwd();
                let f = Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::Z);
                self.cam.go(p - f * 32.0 + Vec3::Y * 20.0, p);
            }
            self.wake();
        }
        if let Some(a) = act {
            self.do_named(a);
        }
    }

    // ---------------------------------------------------- a road's heights --

    /// The road picked, seen from the side: its points go up and down with
    /// the mouse.
    pub fn profile_box(&mut self, hud: &mut Hud, dt: f32) {
        let id = match self.c.sel.first() {
            Some(Sel::Road(i) | Sel::Node(i, _)) if self.ui.profile && !self.ui.off && !self.ui.build_open && self.ui.check.is_none() && self.c.tool == Tool::Select => i.clone(),
            _ => {
                self.lift = None;
                return;
            }
        };
        let Some(i) = self.c.s.roads.iter().position(|r| r.id == id) else { return };
        let Some(c) = self.c.world.curves.get(i).filter(|c| c.s.len() > 2).cloned() else { return };
        let r0 = self.c.s.roads[i].clone();
        let s = super::ui::scale(self.size);
        let (w, h) = (self.size.0 as f32, self.size.1 as f32);
        let mut keep = std::mem::take(&mut self.keep);
        let inp = self.inp.clone();
        let mut g = Gui { h: hud, i: &inp, k: &mut keep, s, w, hh: h, dt, panels: Vec::new(), blocked: self.ask.is_some() || self.bring.is_some() || (self.t.drag.is_some() && self.lift.is_none()) };
        let r = [246.0 * s, h - 222.0 * s, w - 246.0 * s - 318.0 * s, 180.0 * s];
        g.panel(r, 8.0);
        g.line(&format!("{}: heights", r0.name), [r[0] + 14.0 * s, r[1] + 7.0 * s, 300.0 * s, 24.0 * s], 13.5, Weight::Semibold, t::fg(1.0));
        let mut act = None;
        let mut bx = r[0] + r[2] - 12.0 * s;
        for (n, what) in [("Close", "profile"), ("Lay it on the land", "level_road"), ("Even it out", "smooth")] {
            let bw = g.text_w(n, 12.5, Weight::Semibold) + 24.0 * s;
            bx -= bw;
            if g.button([bx, r[1] + 7.0 * s, bw, 24.0 * s], n, None, false) {
                act = Some(what);
            }
            bx -= 6.0 * s;
        }
        let q = [r[0] + 52.0 * s, r[1] + 42.0 * s, r[2] - 66.0 * s, r[3] - 62.0 * s];
        let cols = (q[2] / (2.0 * s)) as usize;
        let at: Vec<(Vec3, Option<f32>)> = (0..=cols).filter_map(|k| c.at(c.len * k as f32 / cols as f32 * 0.9999)).map(|x| (x.pos, self.c.land(x.pos))).collect();
        let (lo, hi) = at.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.0.y).min(p.1.unwrap_or(p.0.y)), b.max(p.0.y).max(p.1.unwrap_or(p.0.y))));
        // never so stretched that a bump looks like a mountain
        let span = (hi - lo).max(c.len * 0.02).max(6.0) * 1.15;
        let (mpp, base) = self.lift.as_ref().map_or((span / q[3], (lo + hi) * 0.5 - span * 0.5), |l| l.view);
        let py = |y: f32| (q[1] + q[3] - (y - base) / mpp).clamp(q[1] - 4.0 * s, q[1] + q[3]);
        // lines of height
        let step = [1.0f32, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0].into_iter().find(|v| v / mpp > 26.0 * s).unwrap_or(500.0);
        let mut y = (base / step).ceil() * step;
        while y < base + mpp * q[3] {
            g.rect([q[0], py(y), q[2], 1.0], t::hex(0x333b47, 1.0));
            g.right_text(&format!("{y:.0} m"), [r[0], py(y) - 9.0 * s, 46.0 * s, 18.0 * s], 10.5, Weight::Regular, t::dim(1.0));
            y += step;
        }
        let cw = q[2] / cols as f32;
        for (k, (p, land)) in at.iter().enumerate() {
            let x = q[0] + k as f32 * cw;
            if let Some(l) = land {
                let top = py(*l);
                g.rect([x, top, cw + 0.5, q[1] + q[3] - top], t::hex(0x3d4a2c, 1.0));
            }
            // how steep: white, then amber from 10 %, red from 18 %
            let b = at[(k + 1).min(at.len() - 1)].0;
            let a = at[k.saturating_sub(1)].0;
            let d = super::ops::flat(a, b).max(0.1);
            let up = ((b.y - a.y) / d).abs();
            let col = if up > 0.18 { t::red(1.0) } else if up > 0.10 { t::gold(1.0) } else { t::fg(1.0) };
            let (y0, y1) = (py(p.y), py(at[(k + 1).min(at.len() - 1)].0.y));
            g.rect([x, y0.min(y1) - 1.2 * s, cw + 0.6, (y0 - y1).abs() + 2.4 * s], col);
        }
        // its points
        let mut hot = None;
        for (n, node) in r0.nodes.iter().enumerate() {
            let Some(d) = c.s.iter().find(|x| x.node >= n).map(|x| x.s) else { continue };
            let m = [q[0] + d / c.len * q[2], py(node.pos.y)];
            let near = (g.i.m[0] - m[0]).hypot(g.i.m[1] - m[1]) < 9.0 * s && !g.blocked;
            let on = self.lift.as_ref().map_or(near && hot.is_none(), |l| l.node == n);
            let picked = self.c.sel.iter().any(|s| matches!(s, Sel::Node(r, k) if *r == id && *k == n));
            if on {
                hot = Some((n, m, node.pos.y));
            }
            let e = if on || picked { 6.0 } else { 4.0 } * s;
            g.round([m[0] - e, m[1] - e, e * 2.0, e * 2.0], e, if on { t::accent(1.0) } else if picked { t::gold(1.0) } else { t::fg(1.0) });
        }
        // where the mouse is along it
        let inside = g.over([q[0], r[1] + 34.0 * s, q[2], r[3] - 36.0 * s]);
        if inside && self.lift.is_none() {
            let k = (((g.i.m[0] - q[0]) / q[2] * cols as f32) as usize).min(at.len() - 1);
            let (a, b) = (at[k.saturating_sub(2)].0, at[(k + 2).min(at.len() - 1)].0);
            let up = (b.y - a.y) / super::ops::flat(a, b).max(0.1) * 100.0;
            g.rect([g.i.m[0], q[1], 1.0, q[3]], t::dim(0.6));
            g.line(&format!("{:.0} m along, {:.1} m high, {up:+.0} %", c.len * k as f32 / cols as f32, at[k].0.y), [q[0], r[1] + r[3] - 19.0 * s, q[2], 16.0 * s], 11.0, Weight::Regular, t::label(1.0));
            self.mark = Some(at[k].0);
        } else if self.lift.is_none() {
            g.line("Drag a point up or down (Shift: finer). Green is the land.", [q[0], r[1] + r[3] - 19.0 * s, q[2], 16.0 * s], 11.0, Weight::Regular, t::dim(1.0));
        }
        let over = g.over(r);
        if let (true, Some((n, m, y))) = (g.i.click && self.lift.is_none(), hot) {
            let _ = m;
            self.lift = Some(Lift { road: id.clone(), node: n, mouse: g.i.m[1], y, view: (mpp, base) });
            self.c.sel = vec![Sel::Node(id.clone(), n)];
        }
        if let Some(l) = self.lift.clone() {
            // (Shift: ten times finer)
            let v = ((l.y + (l.mouse - g.i.m[1]) * l.view.0 * if g.i.shift { 0.1 } else { 1.0 }) * 20.0).round() / 20.0;
            g.line(&format!("{v:.2} m high"), [q[0], r[1] + r[3] - 19.0 * s, q[2], 16.0 * s], 11.5, Weight::Semibold, t::fg(1.0));
            let was = r0.nodes.get(l.node).map_or(v, |n| n.pos.y);
            if (was - v).abs() > 1e-4 && (l.mouse - g.i.m[1]).abs() > 1.0 {
                self.c.s.edit_road(&l.road, |r| if let Some(n) = r.nodes.get_mut(l.node) { n.pos.y = v });
                // (roads that meet there come along)
                self.c.lift_joined(&l.road, l.node, v);
            }
            if g.i.up || !g.i.left {
                self.lift = None;
                self.end_drag("Lift a road point");
            }
            self.wake();
        }
        self.keep = keep;
        self.t.over_ui |= over || self.lift.is_some();
        if let Some(a) = act {
            self.c.sel = vec![Sel::Road(id)];
            self.do_named(a);
        }
    }

    /// One road laid over the land again.
    pub fn level_road(&mut self, id: &str) {
        self.c.lay_roads(&HashSet::from([id.to_string()]));
        self.c.tidy_junctions();
        self.c.commit("Lay the road on the land");
        self.c.say("The road goes with the land now, no steeper than 15 %");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn favourites_are_kept() {
        let d = super::super::project::tmp("known");
        let f = Some(d.join("evoview").join("editor.json"));
        let mut k = Known::from(f.clone());
        assert!(!k.steps_seen && k.favourites.is_empty());
        k.flip("house_a");
        k.flip("tree_oak");
        k.flip("tree_oak");
        k.steps_seen = true;
        k.save();
        let k = Known::from(f);
        assert!(k.steps_seen && k.favourites.len() == 1 && k.favourites.contains("house_a"));
        std::fs::remove_dir_all(&d).unwrap();
    }
}
