//! The car a test drive is in: picked from everything this PC has, and
//! remembered from map to map (extras.rs Known).
//!
//! Another car is another load: its model, physics and sound come in with the
//! track. So the editor starts itself again with it, on the same map, with
//! the changes that were not saved and the view as they were.

use super::acecm::Link;
use super::gui::Gui;
use super::view::{Ask, Editor};
use crate::hud::{theme as t, Weight};
use std::path::Path;

/// `x y z yaw pitch top` of the view, for the editor that takes over.
pub const AGAIN: &str = "EVOVIEW_EDIT_AGAIN";

#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub id: String,
    pub name: String,
    /// "", "mod" or "AC1"
    pub what: &'static str,
}

#[derive(Default)]
pub struct Cars {
    /// the one Test drives
    pub now: String,
    list: Vec<Entry>,
    asked: Option<std::thread::JoinHandle<Vec<Entry>>>,
    search: String,
}

/// Can this car still be driven here? (a mod that was taken out, no AC1)
pub fn there(have: &[String], id: &str) -> bool {
    if crate::ac1::is_ac1(id) {
        return crate::ac1::parse(id).is_some_and(|(f, _)| crate::ac1::car_dir(&f).is_some());
    }
    have.iter().any(|h| h == id)
}

/// The car a new editor drives: the asked one, the last one, else a small one
/// everybody has.
pub fn first(have: &[String], asked: Option<String>, last: Option<&str>) -> String {
    asked.or_else(|| last.filter(|c| there(have, c)).map(str::to_string))
        .or_else(|| ["ks_mazda_mx5_na", "ks_toyota_gr86"].iter().find(|c| have.iter().any(|h| h == **c)).map(|s| s.to_string()))
        .or_else(|| have.first().cloned()).unwrap_or_else(|| "ks_mazda_mx5_na".into())
}

/// Everything there is to drive. ACECM knows the names, the mods and the AC1
/// cars that open; without it the game's own cars by their folders.
fn gather(pkg: &Path) -> Vec<Entry> {
    let mut v: Vec<Entry> = Vec::new();
    if let Some(l) = Link::from_env() {
        match l.cars() {
            Ok(c) => v = c,
            Err(e) => println!("edit: the cars, as ACECM knows them: {e}"),
        }
    }
    if v.is_empty() {
        v = crate::load::list_package(pkg).unwrap_or_default().into_iter().map(|id| Entry { name: crate::splash::title(&id), id, what: "" }).collect();
    }
    v.sort_by_key(|e| (e.what, e.name.to_lowercase()));
    v.dedup_by(|a, b| a.id == b.id);
    v
}

/// The cars all words of `q` are in.
fn found<'a>(list: &'a [Entry], q: &str) -> Vec<&'a Entry> {
    let q = q.to_lowercase();
    let words: Vec<&str> = q.split_whitespace().collect();
    list.iter().filter(|e| {
        let s = format!("{} {} {}", e.name, e.id.replace('_', " "), e.what).to_lowercase();
        words.iter().all(|w| s.contains(w))
    }).collect()
}

impl Editor {
    /// The name of the car Test drives.
    pub fn car_name(&self) -> String {
        self.cars.list.iter().find(|e| e.id == self.cars.now).map_or_else(|| crate::splash::title(&self.cars.now), |e| e.name.clone())
    }

    pub fn show_cars(&mut self) {
        if self.driving {
            return;
        }
        if self.cars.list.is_empty() && self.cars.asked.is_none() {
            if let Some(p) = self.figs.pkg.clone() {
                self.cars.asked = std::thread::Builder::new().name("cars".into()).spawn(move || gather(&p)).ok();
            }
        }
        self.cars.search.clear();
        // (typed into at once)
        self.keep.typing = Some(super::gui::Typing { id: "car_search".into(), text: String::new(), fresh: true });
        self.ask = Some(Ask::Car);
        self.wake();
    }

    pub fn cars_step(&mut self) {
        if self.cars.asked.is_none() {
            return;
        }
        self.wake();
        if self.cars.asked.as_ref().is_some_and(|j| j.is_finished()) {
            self.cars.list = self.cars.asked.take().unwrap().join().unwrap_or_default();
            println!("edit: {} cars to choose from", self.cars.list.len());
        }
    }

    /// For a script: how many cars the search finds; None while they are asked for.
    pub fn cars_found(&self, q: &str) -> Option<usize> {
        (self.cars.asked.is_none() && !self.cars.list.is_empty()).then(|| found(&self.cars.list, q).len())
    }

    pub fn cars_box(&mut self, g: &mut Gui) {
        let s = g.s;
        let r = [(g.w - 480.0 * s) * 0.5, g.hh * 0.12, 480.0 * s, g.hh * 0.74];
        g.panel(r, 10.0);
        let (x, w) = (r[0] + 24.0 * s, r[2] - 48.0 * s);
        g.text("The car for test drives", x, r[1] + 16.0 * s, 18.0, Weight::Semibold, t::fg(1.0));
        g.wrap("The editor starts again with it, on this map. Changes you have not saved stay; only Undo begins anew.", x, r[1] + 44.0 * s, w, 12.0, t::label(1.0));
        let mut y = r[1] + 84.0 * s;
        if let Some(v) = g.field([x, y, w, 28.0 * s], "car_search", &self.cars.search.clone(), "Search") {
            self.cars.search = v;
        }
        let q = g.k.typing.as_ref().filter(|t| t.id == "car_search").map_or(self.cars.search.clone(), |t| if t.fresh { String::new() } else { t.text.clone() });
        y += 36.0 * s;
        let end = r[1] + r[3] - 56.0 * s;
        let list = found(&self.cars.list, &q);
        let rh = 30.0 * s;
        let view = end - y;
        let rows = (view / rh).floor().max(1.0);
        let most = (list.len() as f32 - rows).max(0.0) * rh;
        let mut at = *g.k.scroll.get("cars").unwrap_or(&0.0);
        if g.over([x, y, w, view]) {
            at -= g.i.wheel * rh * 3.0;
        }
        at = (at.clamp(0.0, most) / rh).round() * rh;
        g.k.scroll.insert("cars", at);
        let mut got = None;
        for (i, e) in list.iter().skip((at / rh) as usize).take(rows as usize).enumerate() {
            let b = [x, y + i as f32 * rh, w, rh - 3.0 * s];
            let (me, over) = (e.id == self.cars.now, g.over(b));
            g.round(b, 5.0, if me { t::accent(0.85) } else if over { t::hex(0x39414e, 1.0) } else { t::hex(0x242932, 1.0) });
            g.line(&e.name, [b[0] + 12.0 * s, b[1], w - 80.0 * s, b[3]], 12.5, Weight::Semibold, t::fg(1.0));
            g.right_text(if me { "now" } else { e.what }, [b[0], b[1], b[2] - 12.0 * s, b[3]], 11.0, Weight::Regular, t::label(1.0));
            if over && g.i.click {
                got = Some(e.id.clone());
            }
        }
        if list.is_empty() {
            g.line(if self.cars.asked.is_some() { "Looking for your cars..." } else if self.cars.list.is_empty() { "No cars were found." } else { "No car is called that." }, [x, y, w, 26.0 * s], 12.5, Weight::Regular, t::dim(1.0));
        }
        if most > 0.0 {
            let (bar, h) = (rows * rh, (rows / list.len() as f32 * rows * rh).max(24.0 * s));
            g.round([x + w + 6.0 * s, y + (bar - h) * at / most, 4.0 * s, h], 2.0, t::hex(0x4a5362, 1.0));
        }
        if g.button([r[0] + r[2] - 114.0 * s, r[1] + r[3] - 44.0 * s, 90.0 * s, 30.0 * s], "Back", None, false) {
            self.ask = None;
        }
        if let Some(id) = got {
            self.ask = None;
            g.k.typing = None;
            if id != self.cars.now {
                self.take_car(&id);
            }
        }
    }

    /// Goes on in another editor with that car.
    pub fn take_car(&mut self, id: &str) {
        if self.build.as_ref().is_some_and(|b| b.busy()) || self.share.busy() {
            return self.c.warn("The map is being built: choose the car when that is done");
        }
        self.c.stop_drawing();
        // what is not saved goes along as an autosave, written before we go
        if self.c.unsaved() {
            if let Err(e) = super::project::autosave(&self.c.s, &self.c.dir, super::project::saves()) {
                return self.c.warn(format!("Your changes could not be kept safe, so the car stays: {e}"));
            }
        }
        let view = self.cam_text();
        let was = std::mem::replace(&mut self.cars.now, id.to_string());
        self.known.car = Some(id.to_string());
        self.known.save();
        println!("edit: again with {id}, from {view}");
        if self.scripted() {
            return;
        }
        // (the new one waits for nobody: the map is let go first)
        self.held_map = None;
        if let Err(e) = super::share::start_again(&self.c.dir, id, &view) {
            self.held_map = super::project::hold(&self.c.dir);
            self.cars.now = was;
            return self.c.warn(e);
        }
        self.quit = true;
    }

    fn cam_text(&self) -> String {
        let c = &self.cam;
        format!("{} {} {} {} {} {}", c.pos.x, c.pos.y, c.pos.z, c.yaw, c.pitch, c.top.unwrap_or(0.0))
    }

    /// The view the editor before this one had.
    pub fn view_as(&mut self, t: &str) {
        let v: Vec<f32> = t.split_whitespace().filter_map(|x| x.parse().ok()).filter(|x: &f32| x.is_finite()).collect();
        if let [x, y, z, yaw, pitch, top] = v[..] {
            (self.cam.pos, self.cam.yaw, self.cam.pitch) = (glam::Vec3::new(x, y, z), yaw, pitch);
            self.cam.top = (top > 0.0).then_some(top);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cars() -> Vec<Entry> {
        [("ks_mazda_mx5_na", "Mazda MX-5 NA", ""), ("my_drift", "Silvia S15", "mod"), ("ac1:ks_mazda_mx5_nd", "Mazda MX-5 ND", "AC1")].map(|(id, name, what)| Entry { id: id.into(), name: name.into(), what }).to_vec()
    }

    #[test]
    fn cars_are_found_by_any_word() {
        let l = cars();
        let n = |q: &str| found(&l, q).iter().map(|e| e.id.as_str()).collect::<Vec<_>>();
        assert_eq!(n("").len(), 3);
        assert_eq!(n("mazda"), ["ks_mazda_mx5_na", "ac1:ks_mazda_mx5_nd"]);
        assert_eq!(n("mx5 AC1"), ["ac1:ks_mazda_mx5_nd"]);
        assert_eq!(n("drift"), ["my_drift"]);
        assert!(n("tractor").is_empty());
    }

    #[test]
    fn a_car_that_is_gone_is_not_driven() {
        let have: Vec<String> = ["ks_abarth", "ks_mazda_mx5_na", "my_drift"].map(String::from).to_vec();
        assert_eq!(first(&have, None, Some("my_drift")), "my_drift");
        assert_eq!(first(&have, None, Some("taken_out")), "ks_mazda_mx5_na");
        assert_eq!(first(&have, Some("asked".into()), Some("my_drift")), "asked");
        assert_eq!(first(&have[..1], None, None), "ks_abarth");
    }
}
