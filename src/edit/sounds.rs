//! The sounds of a map: what of the game's can be put down, and hearing it
//! in the editor and on a test drive.
//!
//! The game's own tracks place these events as zones: a place, a radius, and
//! fading towards the edge (loud within 0.7 of it). The builder makes a
//! `sound` object into such a zone; it is told the `bank` and `fade`.

use super::project::{num, Object, State};
use crate::soundzone::Zone;
use glam::Vec3;
use serde_json::json;

pub struct Sound {
    pub event: &'static str,
    pub name: &'static str,
    pub about: &'static str,
    /// the radius the game's own tracks give it, m
    pub radius: f32,
    /// softer towards the edge; the others start as a car gets there
    pub fade: bool,
}

const fn s(event: &'static str, name: &'static str, radius: f32, fade: bool, about: &'static str) -> Sound {
    Sound { event, name, about, radius, fade }
}

pub const SOUNDS: &[Sound] = &[
    s("event:/environment/crowd_narrow", "A few people", 100.0, true, "Voices of a small group."),
    s("event:/environment/crowd_mid", "A crowd", 125.0, true, "People at a fence or on a stand."),
    s("event:/environment/crowd_wide", "A big crowd", 150.0, true, "Many people, heard from far."),
    s("event:/environment/crowd_horns", "Air horns", 200.0, true, "Fans with horns and drums."),
    s("event:/free_roam/town_life", "A town", 400.0, true, "Streets with people in them."),
    s("event:/free_roam/city_life", "A city", 350.0, true, "Busier than a town."),
    s("event:/free_roam/forest", "A forest", 750.0, true, "Birds and leaves."),
    s("event:/free_roam/cows", "Cows", 75.0, true, "A herd, with its bells."),
    s("event:/free_roam/sea", "The sea", 300.0, true, "Waves on a shore."),
    s("event:/environment/airport", "An airport", 2000.0, true, "Planes, now and then."),
    s("event:/environment/swoosh", "Whoosh", 15.0, false, "Under a bridge or a gantry: heard as the car goes through."),
];

/// The same for a list to pick from.
pub const NAMES: &[(&str, &str)] = &[
    (SOUNDS[0].event, SOUNDS[0].name), (SOUNDS[1].event, SOUNDS[1].name), (SOUNDS[2].event, SOUNDS[2].name), (SOUNDS[3].event, SOUNDS[3].name), (SOUNDS[4].event, SOUNDS[4].name), (SOUNDS[5].event, SOUNDS[5].name),
    (SOUNDS[6].event, SOUNDS[6].name), (SOUNDS[7].event, SOUNDS[7].name), (SOUNDS[8].event, SOUNDS[8].name), (SOUNDS[9].event, SOUNDS[9].name), (SOUNDS[10].event, SOUNDS[10].name),
];

pub fn sound(event: &str) -> Option<&'static Sound> {
    SOUNDS.iter().find(|s| s.event == event)
}

fn bank(event: &str) -> &'static str {
    if event.starts_with("event:/free_roam/") { "content\\sfx\\free_roam.bank" } else { "content\\sfx\\environment.bank" }
}

/// What the builder is told besides the event.
pub fn tell(o: &mut Object) {
    let Some(s) = sound(o.s("event")) else { return };
    o.set("bank", json!(bank(s.event)));
    o.set("fade", json!(s.fade));
}

/// ... and what of it a map does not keep when it is read again.
pub fn untell(o: &mut Object) {
    if sound(o.s("event")).is_some() {
        o.x.remove("bank");
        o.x.remove("fade");
    }
}

/// What a crowd or a herd is heard as: the event, how far.
pub fn of_life(o: &Object, many: usize, wide: f32) -> Option<(&'static Sound, f32)> {
    if !o.b("heard", true) {
        return None;
    }
    let s = match o.kind.as_str() {
        "crowd" if many >= 300 => &SOUNDS[2],
        "crowd" if many >= 60 => &SOUNDS[1],
        "crowd" if many >= 12 => &SOUNDS[0],
        "herd" if many >= 3 && o.s("what") != "deer" => &SOUNDS[7],
        _ => return None,
    };
    Some((s, (s.radius + wide * 0.5).round()))
}

/// One as an object for the builder.
pub fn object(event: &str, at: Vec3, radius: f32) -> Object {
    let mut o = Object::new("sound", at, 0.0);
    o.set("event", json!(event));
    o.set("radius", num(radius));
    o
}

/// The zones of a map as the builder would write them (`s`: with what crowds
/// and herds are spread out into, figures::for_builder).
pub fn zones(s: &State) -> Vec<Zone> {
    s.objects.iter().filter(|o| o.kind == "sound" && o.s("event").starts_with("event:/"))
        .map(|o| Zone::sphere(&o.id, o.s("event"), o.pos, o.f("radius", 40.0).clamp(1.0, 5000.0), o.b("fade", false), o.f("volume", 1.0).clamp(0.0, 4.0))).collect()
}

#[cfg(test)]
mod tests {
    use super::super::{figures, project, script::run_all, templates};
    use super::*;

    #[test]
    fn crowds_and_herds_are_heard_unless_told_not_to() {
        let mut c = templates::make("empty", project::tmp("snd"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -200 0 200 0\npoints crowd -40 8 40 8 40 14 -40 14\npoints herd 60 20 120 20 120 80 60 80\nplace sound 0 -40").unwrap();
        let z = zones(&figures::for_builder(&c.s, &c.world));
        let heard = |z: &[Zone], e: &str| z.iter().filter(|z| z.event.ends_with(e)).count();
        assert_eq!((heard(&z, "crowd_mid"), heard(&z, "cows")), (2, 1), "{:?}", z.iter().map(|z| &z.event).collect::<Vec<_>>());
        // loud in the middle, softer outside, nothing beyond
        let q = z.iter().find(|z| z.event.ends_with("cows")).unwrap();
        let p = q.pos();
        let v = |d: f32| q.volume(p + Vec3::X * d);
        assert!(v(0.0) == 1.0 && v(q.radius * 0.6) == 1.0 && v(q.radius * 0.85) < 0.6 && v(q.radius * 0.85) > 0.3 && v(q.radius * 1.01) == 0.0);
        for i in ["o1", "o2"] {
            c.s.edit(i, |o| o.set("heard", false));
        }
        assert_eq!(zones(&figures::for_builder(&c.s, &c.world)).len(), 1);
        // the builder reads the bank and the fading; the map does not keep them
        c.save().unwrap();
        let t = std::fs::read_to_string(c.dir.join("map.json")).unwrap();
        assert!(t.contains("environment.bank") && t.contains("\"fade\": true"));
        assert_eq!(project::load(&c.dir).unwrap().to_json(), c.s.to_json());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    #[ignore = "are the sounds offered here the ones the game's tracks have: EVOVIEW_PKG=<content.kspkg>"]
    fn stock_has_them() {
        let p = std::path::PathBuf::from(std::env::var("EVOVIEW_PKG").unwrap());
        let mut by: std::collections::BTreeMap<String, Vec<(f32, bool)>> = Default::default();
        for t in crate::load::list_tracks(&p).unwrap() {
            for z in crate::soundzone::load(&p, &t) {
                by.entry(z.event.clone()).or_default().push((z.radius, z.fading));
            }
        }
        for s in SOUNDS {
            let l = by.get(s.event).unwrap_or_else(|| panic!("{} is on no track", s.event));
            println!("{} x{}: radius {:?}", s.name, l.len(), l.iter().map(|z| z.0).take(6).collect::<Vec<_>>());
            assert_eq!(l.iter().all(|z| z.1), s.fade, "{}", s.name);
        }
    }
}
