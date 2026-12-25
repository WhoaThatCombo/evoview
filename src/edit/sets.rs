//! Sets: several things kept together and put down in one go - a pit box, a
//! farm, a village corner. Some come with the editor, the rest are the map
//! maker's own (%APPDATA%\evoview\sets). What is copied is a set too, so it
//! can be pasted into another map.

use super::ops::{flat, node_no};
use super::project::{dir_of, vec, wrap_deg, yaw_of, Junction, Object, Road};
use super::world::On;
use super::{kinds, Core, Sel};
use glam::Vec3;
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Things round their own middle; every height is over the ground there.
#[derive(Clone, Debug, Default)]
pub struct Set {
    pub name: String,
    pub about: String,
    pub objects: Vec<Object>,
    pub roads: Vec<Road>,
    pub junctions: Vec<Junction>,
    /// a map maker's own: where it is kept
    pub file: Option<PathBuf>,
}

const FORMAT: &str = "acecm-map-set";

impl Set {
    pub fn is_empty(&self) -> bool {
        self.objects.is_empty() && self.roads.is_empty()
    }

    pub fn to_json(&self) -> Value {
        json!({
            "format": FORMAT, "version": 1, "name": self.name, "about": self.about,
            "objects": self.objects.iter().map(|o| o.to_json()).collect::<Vec<_>>(),
            "roads": self.roads.iter().map(|r| r.to_json()).collect::<Vec<_>>(),
            "junctions": self.junctions.iter().map(|j| j.to_json()).collect::<Vec<_>>(),
        })
    }

    pub fn from_json(v: &Value) -> Option<Set> {
        if v.get("format")?.as_str()? != FORMAT {
            return None;
        }
        let s = |k: &str| v.get(k).and_then(|v| v.as_str()).unwrap_or("").to_string();
        let list = |k: &str| v.get(k).and_then(|v| v.as_array()).cloned().unwrap_or_default();
        Some(Set {
            name: s("name"), about: s("about"), file: None,
            objects: list("objects").iter().filter_map(Object::from_json).collect(),
            roads: list("roads").iter().filter_map(Road::from_json).collect(),
            junctions: list("junctions").iter().filter_map(Junction::from_json).collect(),
        })
    }

    pub fn read(p: &Path) -> Option<Set> {
        // (a set somebody sent: not without end)
        if std::fs::metadata(p).ok()?.len() > 64 << 20 {
            return None;
        }
        let mut s = Set::from_json(&serde_json::from_slice(&std::fs::read(p).ok()?).ok()?)?;
        s.file = Some(p.to_path_buf());
        Some(s)
    }

    /// The same, turned round its middle.
    fn turned(mut self, deg: f32) -> Set {
        let turn = |p: Vec3| { let mut q = Object::new("", p, 0.0); q.turn(Vec3::ZERO, deg); q.pos };
        for o in &mut self.objects {
            o.pos = turn(o.pos);
            o.yaw = wrap_deg(o.yaw + deg);
            o.edit_points(|_, p| *p = turn(*p));
            if let Some(l) = o.v("look") {
                o.set("look", vec(turn(l)));
            }
            if let Some(Value::Array(a)) = o.x.get_mut("spots") {
                for s in a.iter_mut().filter_map(|s| s.as_array_mut()) {
                    if let Some(y) = s.get(3).and_then(|y| y.as_f64()) {
                        s[3] = super::project::num(wrap_deg(y as f32 + deg));
                    }
                }
            }
        }
        self.roads.iter_mut().flat_map(|r| r.nodes.iter_mut()).for_each(|n| n.pos = turn(n.pos));
        self.junctions.iter_mut().for_each(|j| j.pos = turn(j.pos));
        self
    }

    /// From its middle to its farthest thing.
    pub fn reach(&self) -> f32 {
        self.objects.iter().flat_map(|o| std::iter::once(o.pos).chain(o.points())).chain(self.roads.iter().flat_map(|r| r.nodes.iter().map(|n| n.pos))).map(|p| flat(p, Vec3::ZERO)).fold(2.0, f32::max)
    }
}

/// The sets that come with the editor, of what the library has.
pub fn delivered(has: &dyn Fn(&str) -> bool) -> Vec<Set> {
    let o = |kind: &str, x: f32, z: f32, yaw: f32| Object::new(kind, Vec3::new(x, 0.0, z), yaw);
    let p = |a: &str, x: f32, z: f32, yaw: f32| { let mut q = o("prop", x, z, yaw); q.set("asset", json!(a)); q };
    // the game's own where it is there, else ours
    let or = |a: &'static str, b: &'static str| if has(a) { a } else { b };
    let row = |a: &str, pts: &[(f32, f32)]| { let mut q = o("line_of_props", 0.0, 0.0, 0.0); q.set("asset", json!(a)); q.set_list("points", &pts.iter().map(|p| Vec3::new(p.0, 0.0, p.1)).collect::<Vec<_>>()); q.centre(); q };
    let who = |pose: &str, x: f32, z: f32, yaw: f32| { let mut q = o("person", x, z, yaw); q.set("pose", json!(pose)); q };
    let car = |m: &str, x: f32, z: f32, yaw: f32| { let mut q = o("parked_car", x, z, yaw); q.set("model", json!(m)); q };
    let crowd = |pts: &[(f32, f32)], look: (f32, f32)| {
        let mut q = o("crowd", 0.0, 0.0, 0.0);
        q.set_list("points", &pts.iter().map(|p| Vec3::new(p.0, 0.0, p.1)).collect::<Vec<_>>());
        q.centre();
        q.set("per_100m2", json!(18));
        q.set("seed", json!(3));
        q.set("look", vec(Vec3::new(look.0, 0.0, look.1)));
        q
    };
    // (a set's front is +z: it is turned to the road)
    let all: Vec<(&str, &str, Vec<Object>)> = vec![
        ("Pit box", "a garage with its place, tyres and mechanics", vec![
            p("garage", 0.0, -5.0, 0.0), o("pit_spot", 0.0, 3.6, 90.0), who("mechanic", 1.9, 0.9, 20.0), who("mechanic", -1.7, 1.2, -30.0), p("cone", 2.7, 1.2, 0.0), p("cone", -2.7, 1.2, 0.0), p("bin", 2.5, -0.3, 0.0),
            p("game_tool_trolley_red", -2.7, -0.4, 0.0), p("game_parts_trolley", -1.6, -0.9, 90.0), p("game_fire_extinguisher", 2.1, -0.9, 0.0),
        ]),
        ("Paddock", "tents, trucks and containers behind the pits", vec![
            p(or("game_open_gazebo_blue", "tent"), -9.0, 0.0, 0.0), p(or("game_open_gazebo_white", "tent"), -2.0, 0.0, 0.0), p(or("game_open_gazebo_red", "tent"), 5.0, 0.0, 0.0),
            p(or("game_team_truck", "container"), -4.0, -9.0, 90.0), p("game_flight_case", -4.6, -3.0, 20.0), p("game_generator", -11.6, -3.0, 0.0), p("game_paddock_flag", 7.6, 4.4, 0.0), p("container", 11.5, -7.0, 0.0), p("container", 15.0, -7.0, 0.0),
            car("van", 12.0, 1.0, 20.0), who("mechanic", -6.0, 3.6, 10.0), who("talk", 1.6, 4.4, -30.0), who("phone", 9.0, 4.6, 60.0), p("banner", 0.0, 7.0, 0.0), p("bin", 8.6, 2.4, 0.0),
        ]),
        ("Marshal post", "a post behind a barrier, with its marshals", vec![
            p("marshal_post", 0.0, -2.0, 0.0), who("marshal", 1.8, 0.0, 0.0), who("flag", -1.6, 0.1, 10.0), row(or("game_tyre_stack_black", "tyre_wall"), &[(6.0, 2.0), (-6.0, 2.0)]), p("game_light_panel_left", 3.6, 0.6, 0.0), p("game_fire_extinguisher", -2.8, -0.6, 0.0),
        ]),
        ("Grandstand corner", "seats, people on the grass and a fence", vec![
            p("bleachers", -8.0, -5.0, 0.0), p("bleachers", 4.0, -5.0, 0.0), crowd(&[(-14.0, 1.2), (10.0, 1.2), (10.0, 4.0), (-14.0, 4.0)], (0.0, 60.0)), row("catch_fence", &[(14.0, 6.5), (-18.0, 6.5)]), p("bin", 10.6, -1.6, 0.0), who("photographer", 12.0, 5.0, 0.0), p("banner", -16.0, 1.0, 30.0),
        ]),
        ("Farm", "house, barn, animals' fence and a garden", vec![
            p("house_a", -13.0, 0.0, 0.0), p("barn", 12.0, -12.0, 90.0), p("shed", 2.0, -14.0, 0.0), p("well", -3.0, -3.0, 0.0), p("log_pile", -6.5, -7.5, 90.0), p("hay_bale", 6.0, -3.0, 20.0), p("hay_bale", 7.6, -3.6, 70.0), p("hay_bale", 6.8, -1.4, 0.0), p("game_tractor", 16.0, -1.5, 25.0), p("game_plough", 20.0, -4.0, 60.0),
            row("fence_wood", &[(-24.0, -24.0), (24.0, -24.0), (24.0, 4.0), (6.0, 6.0)]), row("fence_wood", &[(-24.0, -24.0), (-24.0, 6.0), (-6.0, 7.0)]), car("van", 1.0, 1.0, 35.0), p("tree_oak", -20.0, -15.0, 0.0), p("tree_small", -19.0, 3.0, 40.0), p("garden_bed", -20.0, -5.0, 0.0), who("worker", 3.8, -6.5, 120.0), who("dog", -5.0, 2.5, 60.0),
        ]),
        ("Village corner", "houses round a bakery, a bus stop, neighbours", vec![
            p("bakery", 0.0, -8.0, 0.0), p("house_b", -17.0, -8.0, 0.0), p("house_d", 16.0, -9.0, 0.0), p("bus_stop", -8.0, 2.4, 0.0), p("bench", 5.0, 0.6, 0.0), p("bin", 7.0, 0.8, 0.0), p("letter_box", 3.0, 0.4, 0.0), p("lamp", 11.0, 3.6, 0.0),
            p("tree_small", -13.0, 0.5, 0.0), p("tree_small", 13.0, 0.0, 60.0), car("golf", 17.0, 1.6, 90.0), car("fiat", -20.0, 1.6, 90.0), who("talk", 1.0, 1.6, 20.0), who("stand", -7.0, 1.4, 0.0), row("picket_fence", &[(-10.4, -1.0), (-24.0, -1.0)]), row("garden_wall", &[(23.0, -2.0), (10.0, -2.0)]),
        ]),
        ("Church with its yard", "a wall round old trees", vec![
            p("church", 0.0, -14.0, 0.0), row("garden_wall", &[(16.0, 2.0), (16.0, -32.0), (-16.0, -32.0), (-16.0, 2.0), (-3.0, 2.0)]), row("garden_wall", &[(3.0, 2.0), (16.0, 2.0)]), p("tree_oak", 11.0, -5.0, 0.0), p("tree_beech", -11.5, -6.0, 90.0), p("tree_oak", 11.5, -26.0, 40.0), p("bench", -7.0, -0.5, 0.0), who("sit", -7.0, -0.4, 0.0),
        ]),
        ("Car park", "a place to start from, with cars in it", {
            let mut v = vec![p("sign_parking", 11.0, 3.6, 0.0), p("lamp", 10.4, -4.4, 180.0), p("bin", -10.6, 2.4, 0.0)];
            let mut b = p("mark_bays_60", 0.0, 0.0, 180.0);
            b.set("solid", json!(false));
            v.push(b);
            for (i, m) in ["golf", "", "bmw_e30", "", "toyota", ""].iter().enumerate() {
                if !m.is_empty() {
                    v.push(car(m, -6.25 + i as f32 * 2.5, 0.0, 0.0));
                }
            }
            let mut f = o("freeroam_place", 0.0, 7.0, 90.0);
            f.set("name", json!("Car park"));
            f.set("type", json!("parking"));
            f.set("spots", json!([[-3.75, 0.0, 0.0, 0.0], [1.25, 0.0, 0.0, 0.0], [6.25, 0.0, 0.0, 0.0]]));
            v.push(f);
            v
        }),
        ("Petrol station", "with a car at the pump and the way in marked", vec![
            p("petrol_station", 0.0, -8.0, 0.0), car("audi", -1.7, -8.0, 0.0), who("stand", -3.2, -9.0, 80.0), p("lamp", 13.0, 1.0, 0.0), p("bin", 7.0, -14.0, 0.0),
        ]),
        ("Rest place", "benches under trees by the road", vec![
            p("bench", -2.5, 0.0, 0.0), p("bench", 2.5, 0.0, 0.0), p("bin", 5.0, 0.0, 0.0), p("tree_beech", -7.0, -4.0, 0.0), p("tree_oak", 6.5, -5.5, 70.0), p("bush", 0.0, -3.5, 0.0), p("bush", 3.0, -4.0, 80.0), p("game_picnic_table", -5.4, 1.6, 20.0), who("sit", -2.5, 0.1, 0.0), who("phone", 0.0, 1.6, 40.0), car("camper", 12.0, 0.5, 90.0),
        ]),
        ("Roadworks", "cones, barriers and the man with the shovel", vec![
            p("sign_danger", 16.0, 0.0, 90.0), row(or("game_work_barrier_orange", "plastic_barrier"), &[(9.0, 1.2), (-9.0, 1.2)]), p("game_skid_loader", -1.0, -4.6, 60.0), p("game_sand_heap", -9.5, -3.5, 0.0), p("game_cement_mixer", 2.4, -4.6, 200.0), p("cone", 12.0, 1.0, 0.0), p("cone", 14.0, 0.6, 0.0), p("cone", -11.0, 1.0, 0.0), p("container", -4.0, -8.5, 90.0), car("truck_low", 7.5, -4.0, 90.0), who("worker", 0.0, -0.8, 0.0), who("worker", 2.2, -1.4, -60.0), who("phone", -7.0, -1.2, 30.0),
        ]),
        ("Fan zone", "a big screen, tables, parasols and flags", vec![
            p("game_big_screen", 0.0, -9.0, 0.0), p("game_picnic_table", -5.0, -1.0, 10.0), p("game_picnic_table", 0.5, 0.4, -15.0), p("game_picnic_table", 5.2, -1.2, 30.0), p("game_parasol_green", -7.6, 0.6, 0.0), p("game_parasol_white", 3.0, 2.2, 0.0),
            p("game_open_gazebo_red", -11.0, -4.5, 90.0), p("game_open_gazebo_white", 11.0, -4.5, -90.0), p("game_paddock_flag", -8.0, -8.0, 0.0), p("game_paddock_flag", 8.0, -8.0, 0.0), p("game_waste_bin_big", 9.0, 1.6, 0.0), p("game_toilet_cabin", 13.0, 0.6, -90.0), p("game_toilet_cabin", 13.0, 2.4, -90.0),
            row("game_crowd_barrier", &[(12.0, 5.0), (-12.0, 5.0)]), who("talk", -2.4, 1.4, 160.0), who("stand", 2.0, -2.4, 180.0), who("cheer", -1.0, -3.0, 180.0), who("phone", 7.0, 1.0, 200.0),
        ]),
        ("Building site", "scaffold, diggers and heaps behind a fence", vec![
            p("game_scaffold_wide", -5.0, -9.0, 0.0), p("game_telehandler", 5.0, -8.0, -60.0), p("game_skid_loader", -1.0, -3.0, 40.0), p("game_gravel_heap", 9.0, -2.0, 0.0), p("game_brick_heap", -9.0, -3.5, 0.0), p("game_cement_mixer", -5.6, -3.0, 120.0),
            p("game_loaded_pallet", -3.4, -6.0, 10.0), p("game_timber_pack", 1.6, -6.4, 80.0), p("game_skip_green", 11.0, -10.0, 0.0), p("game_toilet_cabin", -11.0, -8.5, 90.0), p("game_wheelbarrow", -7.0, -1.6, 200.0),
            row("game_site_fence", &[(13.0, 1.5), (-13.0, 1.5)]), who("worker", -4.0, -1.4, 0.0), who("worker", 1.0, -1.0, -60.0), who("phone", 4.0, -2.6, 90.0),
        ]),
        ("Playground", "slide, swings and a bench for the grown-ups", vec![
            p("game_slide_and_swing", -4.0, -5.0, 0.0), p("game_see_saws", 3.4, -3.0, 20.0), p("game_climbing_frame", 7.0, -6.0, -20.0), p("bench", 0.0, 1.0, 180.0), p("bin", 2.0, 1.2, 0.0), p("tree_beech", -9.0, -1.0, 0.0), p("tree_oak", 10.0, -1.0, 60.0),
            row("picket_fence", &[(12.0, 3.0), (-12.0, 3.0)]), who("sit", 0.0, 1.0, 180.0), who("talk", 4.0, 0.2, 200.0),
        ]),
    ];
    let have = |q: &Object| { let a = q.s("asset"); a.is_empty() || a.starts_with("mark_") || has(a) };
    all.into_iter().map(|(name, about, list)| Set { name: name.into(), about: about.into(), objects: list.into_iter().filter(|q| have(q)).collect(), ..Default::default() })
        // (one whose heart the library lacks is none)
        .filter(|s| s.objects.iter().filter(|q| matches!(q.kind.as_str(), "prop" | "line_of_props")).count() >= 2).collect()
}

/// The sets of a folder, by name.
pub fn own(dir: &Path) -> Vec<Set> {
    let mut v: Vec<Set> = std::fs::read_dir(dir).into_iter().flatten().flatten().map(|f| f.path()).filter(|p| p.extension().is_some_and(|e| e == "json")).filter_map(|p| Set::read(&p)).collect();
    v.sort_by(|a, b| a.name.to_lowercase().cmp(&b.name.to_lowercase()));
    v
}

impl Core {
    /// What is picked, as a set.
    pub fn take_set(&self, name: &str) -> Set {
        let ids: HashSet<&str> = self.sel.iter().map(|s| s.id()).collect();
        let whole: HashSet<&str> = self.sel.iter().filter_map(|s| if let Sel::Road(i) = s { Some(i.as_str()) } else { None }).collect();
        let objects: Vec<Object> = self.s.objects.iter().filter(|o| ids.contains(o.id.as_str())).map(|o| (**o).clone()).collect();
        let roads: Vec<Road> = self.s.roads.iter().filter(|r| whole.contains(r.id.as_str())).map(|r| (**r).clone()).collect();
        let all: Vec<Vec3> = objects.iter().map(|o| o.pos).chain(roads.iter().flat_map(|r| r.nodes.iter().map(|n| n.pos))).collect();
        if all.is_empty() {
            return Set::default();
        }
        let (lo, hi) = all.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), p| (a.min(*p), b.max(*p)));
        let mid = (lo + hi) * 0.5;
        let up = |p: Vec3| {
            let y = self.world.probe(p.x, p.z, p.y + 1.0).filter(|h| h.on != On::Nothing).map_or(p.y, |h| h.p.y);
            Vec3::new(p.x - mid.x, if (p.y - y).abs() < 0.03 { 0.0 } else { p.y - y }, p.z - mid.z)
        };
        let mut s = Set { name: name.into(), objects, roads, ..Default::default() };
        for o in &mut s.objects {
            o.pos = up(o.pos);
            o.edit_points(|_, p| *p = up(*p));
            // (where a crowd looks is no place on the ground)
            if let Some(l) = o.v("look") {
                o.set("look", vec(l - mid));
            }
            for k in ["order", "from_track", "from", "to", "fixed"] {
                if k != "order" || !matches!(o.kind.as_str(), "sector_line") {
                    o.x.remove(k);
                }
            }
        }
        for r in &mut s.roads {
            r.nodes.iter_mut().for_each(|n| n.pos = Vec3::new(n.pos.x - mid.x, n.pos.y - self.land(n.pos).unwrap_or(n.pos.y), n.pos.z - mid.z));
        }
        s.junctions = self.s.junctions.iter().filter(|j| j.ends.iter().all(|e| whole.contains(e.0.as_str()))).map(|j| Junction { pos: j.pos - mid, ..(**j).clone() }).collect();
        s
    }

    /// What is picked as a set for keeps: its front is the side to the road.
    pub fn keep(&self, name: &str) -> Set {
        let s = self.take_set(name);
        let mid = self.middle().unwrap_or(Vec3::ZERO);
        let near = s.roads.is_empty() && self.world.along(mid, s.reach() + 30.0).is_some();
        if !near { return s }
        let yaw = self.set_at(&s, mid, None, 0.0).1;
        s.turned(-yaw)
    }

    /// Puts a set down with its middle at `at`, turned to `yaw`. One step;
    /// what came is picked.
    pub fn put_set(&mut self, set: &Set, at: Vec3, yaw: f32, name: &str) -> Vec<String> {
        if set.is_empty() {
            return Vec::new();
        }
        let set = &set.clone().turned(yaw);
        let turn = |p: Vec3| p + Vec3::new(at.x, 0.0, at.z);
        let mut new: HashMap<String, String> = HashMap::new();
        let mut ids = Vec::new();
        for r in &set.roads {
            let mut r = r.clone();
            let id = self.s.free_id("r");
            new.insert(std::mem::replace(&mut r.id, id.clone()), id.clone());
            for n in &mut r.nodes {
                let q = turn(n.pos);
                n.pos = Vec3::new(q.x, n.pos.y + self.land(Vec3::new(q.x, at.y, q.z)).unwrap_or(at.y), q.z);
            }
            Arc::make_mut(&mut self.s.roads).push(Arc::new(r));
            ids.push(id);
        }
        for j in &set.junctions {
            let mut j = j.clone();
            j.id = self.s.free_id("j");
            j.ends.iter_mut().for_each(|e| if let Some(n) = new.get(&e.0) { e.0 = n.clone() });
            let r = j.ends.first().and_then(|e| Some((self.s.road(&e.0)?.clone(), e.1.clone())));
            j.pos = r.and_then(|(r, e)| match e.as_str() { Some("start") => r.nodes.first(), Some("end") => r.nodes.last(), _ => r.nodes.get(node_no(&e)?) }.map(|n| n.pos)).unwrap_or(turn(j.pos));
            Arc::make_mut(&mut self.s.junctions).push(Arc::new(j));
        }
        self.world.sync(&self.s);
        let roads = ids.len();
        for o in &set.objects {
            let mut o = o.clone();
            o.id = String::new();
            let w = &self.world;
            let on = |p: Vec3| { let q = turn(p); let y = w.probe(q.x, q.z, at.y + 40.0).map_or(at.y, |h| h.p.y); Vec3::new(q.x, y + p.y, q.z) };
            o.pos = on(o.pos);
            o.edit_points(|_, p| *p = on(*p));
            if let Some(l) = o.v("look") {
                o.set("look", vec(on(l)));
            }
            if o.s("asset").starts_with("mark_") {
                let n = self.world.probe(o.pos.x, o.pos.z, o.pos.y + 1.0).map_or(Vec3::Y, |h| h.n);
                let (p, r) = super::marks::lean(o.yaw, n);
                o.set("pitch", super::project::num((p * 100.0).round() / 100.0));
                o.set("roll", super::project::num((r * 100.0).round() / 100.0));
            }
            if matches!(o.kind.as_str(), "pit_spot" | "grid_spot") {
                o.set("order", json!(self.next_order(&o.kind)));
            }
            ids.push(self.s.add(o));
        }
        self.sel = ids.iter().enumerate().map(|(i, id)| if i < roads { Sel::Road(id.clone()) } else { Sel::Object(id.clone()) }).collect();
        self.need_marks();
        self.share_cameras();
        self.tidy_junctions();
        self.commit(name);
        ids
    }

    /// How a set lies when it is clicked down at `at`: where, and its heading
    /// - its front to a road that is near.
    pub fn set_at(&self, set: &Set, at: Vec3, yaw: Option<f32>, else_yaw: f32) -> (Vec3, f32) {
        if let Some(y) = yaw {
            return (at, y);
        }
        match self.world.along(at, set.reach() + 30.0).filter(|_| set.roads.is_empty()) {
            Some(q) => { let to = q.pos - at; (at, if flat(q.pos, at) < 1.0 { yaw_of(-q.right) } else { let s = if to.dot(q.right) > 0.0 { q.right } else { -q.right }; yaw_of(s) }) }
            None => (at, if set.roads.is_empty() { wrap_deg(else_yaw + 180.0) } else { 0.0 }),
        }
    }

    // ---------------------------------------------------- lines and order --

    fn picked_ids(&self) -> Vec<String> {
        let mut seen = HashSet::new();
        self.sel.iter().filter(|s| matches!(s, Sel::Object(_))).map(|s| s.id().to_string()).filter(|i| seen.insert(i.clone())).collect()
    }

    /// The picked things onto the line between the two farthest of them; with
    /// `even` also the same distance apart.
    pub fn align(&mut self, even: bool) -> bool {
        let ids = self.picked_ids();
        let mut p: Vec<(String, Vec3)> = ids.iter().filter_map(|i| self.s.object(i).map(|o| (i.clone(), o.pos))).collect();
        if p.len() < 3 {
            self.warn("Pick three things or more: they go on the line between the two that are farthest apart");
            return false;
        }
        let (mut a, mut b, mut far) = (0, 1, -1.0f32);
        for i in 0..p.len() {
            for j in i + 1..p.len() {
                let d = flat(p[i].1, p[j].1);
                if d > far {
                    (a, b, far) = (i, j, d);
                }
            }
        }
        let (from, to) = (p[a].1, p[b].1);
        let d = Vec3::new(to.x - from.x, 0.0, to.z - from.z);
        let t = |q: Vec3| (q - from).dot(d) / d.length_squared().max(1e-6);
        p.sort_by(|x, y| t(x.1).total_cmp(&t(y.1)));
        let n = p.len() as f32 - 1.0;
        for (k, (i, q)) in p.iter().enumerate() {
            let u = if even { k as f32 / n } else { t(*q) };
            let to = from + d * u;
            let up = q.y - self.world.probe(q.x, q.z, q.y + 1.0).map_or(q.y, |h| h.p.y);
            let y = self.world.probe(to.x, to.z, q.y + 6.0).map_or(q.y, |h| h.p.y) + up;
            let by = Vec3::new(to.x - q.x, y - q.y, to.z - q.z);
            self.s.edit(i, |o| o.shift(by));
        }
        self.end_move(if even { "The same distance apart" } else { "In a line" });
        true
    }

    /// All picked things look the way of the first one.
    pub fn same_way(&mut self) -> bool {
        let ids = self.picked_ids();
        let Some(y) = ids.first().and_then(|i| self.s.object(i)).map(|o| o.yaw).filter(|_| ids.len() > 1) else {
            self.warn("Pick two things or more: they turn like the first one");
            return false;
        };
        for i in &ids[1..] {
            self.s.edit(i, |o| if kinds::kind(&o.kind).shape != kinds::Shape::Area { o.yaw = y });
        }
        self.end_move("Turned the same way");
        true
    }

    /// Where a thing snaps to near `p`: a piece of the same fence or wall it
    /// goes on from, else the edge of a road, its front to it.
    pub fn snap_prop(&self, asset: &str, p: Vec3, but: Option<&str>) -> Option<(Vec3, f32)> {
        let (_, a) = self.lib.get(asset)?;
        if a.chain {
            // (a piece runs along its own z, `spacing` long)
            let near = self.s.objects.iter().filter(|o| o.kind == "prop" && o.s("asset") == asset && Some(o.id.as_str()) != but).filter_map(|o| {
                let k = a.spacing * o.f("scale", 1.0);
                [1.0f32, -1.0].into_iter().map(|s| (o.pos + dir_of(o.yaw) * k * s, o.yaw)).min_by(|x, y| flat(x.0, p).total_cmp(&flat(y.0, p)))
            }).filter(|q| flat(q.0, p) < a.spacing * 0.8).min_by(|x, y| flat(x.0, p).total_cmp(&flat(y.0, p)));
            if let Some((q, y)) = near {
                return Some((self.world.drop(q + Vec3::Y), y));
            }
        }
        let s = self.world.along(p, 14.0)?;
        let side = (p - s.pos).dot(s.right);
        let out = side.abs() - s.width * 0.5;
        if !(-3.0..7.0).contains(&out) {
            return None;
        }
        let k = side.signum();
        // its front 60 cm off the tarmac, or 1.5 m behind a pavement
        let gap = if out > 2.6 { 2.9 } else { 0.6 };
        let depth = if a.chain { a.hi.x } else { a.hi.z };
        let q = s.at(k * (s.width * 0.5 + gap + depth.max(0.0)), 0.0);
        // (a chain's front is +x, to the left of the way it runs)
        let yaw = if a.chain { yaw_of(s.fwd * k) } else { yaw_of(s.right * -k) };
        Some((self.world.drop(q + Vec3::Y), yaw))
    }

    // ------------------------------------------------------ strewn things --

    /// The brush: things of the wood's list strewn within `r` metres of `at`,
    /// up to as many as wanted on 100 m2. True when any came.
    pub fn strew(&mut self, at: Vec3, r: f32, seed: &mut u64) -> bool {
        let kinds: Vec<(String, f32)> = self.opts.scatter.iter().filter_map(|a| self.lib.get(a).map(|(_, x)| (a.clone(), (x.hi.x - x.lo.x).max(x.hi.z - x.lo.z) * 0.5))).collect();
        if kinds.is_empty() {
            return false;
        }
        let mut rand = || {
            *seed ^= *seed << 13;
            *seed ^= *seed >> 7;
            *seed ^= *seed << 17;
            (*seed >> 40) as f32 / (1u64 << 24) as f32
        };
        let apart = (100.0 / self.opts.per_100m2.max(0.05)).sqrt() * 0.72;
        let mut near: Vec<Vec3> = self.s.objects.iter().filter(|o| o.b("strewn", false) && flat(o.pos, at) < r + apart).map(|o| o.pos).collect();
        let want = (self.opts.per_100m2 * r * r * std::f32::consts::PI / 100.0).ceil() as usize;
        let mut any = false;
        // (a few tries a call: it is called every frame while the button is down)
        for _ in 0..(want / 3).clamp(3, 60) {
            let (d, w) = (rand().sqrt() * r, rand() * std::f32::consts::TAU);
            let (what, turn, size) = (rand(), rand() * 360.0, 0.8 + 0.45 * rand());
            let p = Vec3::new(at.x + d * w.sin(), at.y, at.z + d * w.cos());
            let (id, wide) = &kinds[(what * kinds.len() as f32) as usize % kinds.len()];
            if near.iter().any(|q| flat(*q, p) < apart) {
                continue;
            }
            let Some(h) = self.world.probe(p.x, p.z, p.y + 60.0).filter(|h| matches!(h.on, On::Ground(_) | On::Base) && h.n.y > 0.72) else { continue };
            // not over a road
            if self.world.along(h.p, wide * 0.4 + 12.0).is_some_and(|s| (h.p - s.pos).dot(s.right).abs() < s.width * 0.5 + 1.0 + wide * size * 0.45) {
                continue;
            }
            let mut o = Object::new("prop", h.p, (wrap_deg(turn) * 10.0).round() / 10.0);
            o.set("asset", json!(id));
            o.set("scale", super::project::num((size * 100.0).round() / 100.0));
            o.set("strewn", json!(true));
            self.s.add(o);
            near.push(h.p);
            any = true;
        }
        any
    }

    /// The brush the other way round: strewn things within `r` metres go.
    pub fn unstrew(&mut self, at: Vec3, r: f32) -> bool {
        let n = self.s.objects.len();
        if self.s.objects.iter().any(|o| o.b("strewn", false) && flat(o.pos, at) < r) {
            Arc::make_mut(&mut self.s.objects).retain(|o| !(o.b("strewn", false) && flat(o.pos, at) < r));
        }
        self.s.objects.len() < n
    }
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use super::*;

    #[test]
    fn a_set_goes_from_map_to_map() {
        let mut a = templates::make("empty", project::tmp("set_a"), "a", "a").unwrap();
        run_all(&mut a, "road two_lane -40 0 40 0\nroad two_lane 0 0 0 50\nopt asset house_a\nplace prop 20 20\nopt row fence_wood\npoints line_of_props 10 10 30 10\nplace pit_spot 5 -20\nselect all").unwrap();
        let s = a.take_set("Corner");
        assert_eq!((s.objects.len(), s.roads.len(), s.junctions.len()), (3, 2, 1));
        assert!(s.objects.iter().all(|o| o.pos.y.abs() < 0.3), "over the ground");
        // through a file, as between two editors
        let f = project::tmp("set_f").join("corner.json");
        std::fs::write(&f, serde_json::to_vec(&s.to_json()).unwrap()).unwrap();
        let t = Set::read(&f).unwrap();
        let mut b = templates::make("touge", project::tmp("set_b"), "b", "b").unwrap();
        let (n, r) = (b.s.objects.len(), b.s.roads.len());
        let before = b.s.to_json();
        let at = b.world.drop(Vec3::new(500.0, 1e5, 500.0));
        let ids = b.put_set(&t, at, 90.0, "Put down: Corner");
        assert_eq!((ids.len(), b.s.objects.len() - n, b.s.roads.len() - r), (5, 3, 2));
        assert_eq!(b.sel.len(), 5);
        // turned a quarter: what was east of the middle is north or south now
        let house = b.s.objects.iter().rev().find(|o| o.s("asset") == "house_a").unwrap();
        let was = t.objects.iter().find(|o| o.s("asset") == "house_a").unwrap();
        assert!((flat(house.pos, at) - flat(was.pos, Vec3::ZERO)).abs() < 0.1 && (house.yaw - wrap_deg(was.yaw + 90.0)).abs() < 0.1);
        assert!((house.pos.y - b.world.drop(house.pos + Vec3::Y).y).abs() < 0.3, "on the ground of the other map");
        let j = b.s.junctions.last().unwrap();
        assert!(j.ends.iter().all(|e| b.s.road(&e.0).is_some()) && ids.contains(&j.ends[0].0));
        run_all(&mut b, "undo").unwrap();
        assert_eq!(b.s.to_json(), before);
        // one for keeps: a house that looks at its road looks at the next one
        run_all(&mut a, "delete\nroad two_lane 0 -200 0 200\nopt asset house_a").unwrap();
        let p = a.world.drop(Vec3::new(20.0, 50.0, 0.0));
        let id = a.place("prop", p, Some(-90.0), 0.0)[0].clone();
        let p = a.world.drop(Vec3::new(24.0, 50.0, 14.0));
        let id2 = a.place("prop", p, Some(-90.0), 0.0)[0].clone();
        a.sel = vec![Sel::Object(id), Sel::Object(id2)];
        let k = a.keep("two");
        assert!(k.objects.iter().all(|o| o.yaw.abs() < 1.0), "{:?}", k.objects.iter().map(|o| o.yaw).collect::<Vec<_>>());
        assert!(Set::from_json(&json!({"format": "else"})).is_none());
        for c in [&a, &b] {
            std::fs::remove_dir_all(&c.dir).unwrap();
        }
    }

    /// A map with every set on it, to look at: EVOVIEW_MAP_LIBRARY, SETS_MAP=<folder>
    #[test]
    #[ignore = "writes a map: EVOVIEW_MAP_LIBRARY, SETS_MAP"]
    fn a_map_of_all_sets() {
        let dir = std::path::PathBuf::from(std::env::var("SETS_MAP").unwrap());
        let mut c = templates::make("empty", dir.clone(), "sets_test", "Sets test").unwrap();
        c.lib = super::super::library::Library::load(&dir);
        let all = delivered(&|a| c.lib.get(a).is_some());
        for (i, s) in all.iter().enumerate() {
            let at = Vec3::new((i % 4) as f32 * 62.0 - 93.0, 0.0, (i / 4) as f32 * 62.0);
            println!("{} at {:.0} {:.0}", s.name, at.x, at.z);
            c.put_set(s, at, 0.0, &s.name);
        }
        super::super::project::save(&super::super::figures::for_builder(&c.s, &c.world), &dir, false).unwrap();
    }

    #[test]
    fn the_sets_that_come_with_it() {
        let lib = super::super::library::Library::load(Path::new("."));
        let v = delivered(&|a| lib.get(a).is_some());
        assert!(v.len() >= 5, "{:?}", v.iter().map(|s| &s.name).collect::<Vec<_>>());
        assert!(v.iter().all(|s| s.reach() < 50.0));
        assert!(delivered(&|_| false).is_empty());
        // with everything there, nothing stands in something else's middle
        for s in delivered(&|_| true) {
            let p: Vec<&Object> = s.objects.iter().filter(|o| matches!(o.kind.as_str(), "prop" | "person" | "parked_car") && o.s("pose") != "sit" && !o.s("asset").starts_with("mark_")).collect();
            for i in 0..p.len() {
                for j in 0..i {
                    assert!(flat(p[i].pos, p[j].pos) > 0.6, "{}: {} and {}", s.name, p[i].s("asset"), p[j].s("asset"));
                }
            }
        }
    }

    #[test]
    fn in_a_line_and_snapped() {
        let mut c = templates::make("empty", project::tmp("align"), "a", "a").unwrap();
        run_all(&mut c, "opt asset bush\nplace prop 0 60\nplace prop 10 64\nplace prop 33 58\nplace prop 40 60\nselect all").unwrap();
        assert!(c.align(true));
        let x: Vec<f32> = c.s.objects.iter().map(|o| o.pos.x).collect();
        assert!((x[1] - 40.0 / 3.0).abs() < 0.1 && (x[2] - 80.0 / 3.0).abs() < 0.1 && c.s.objects.iter().all(|o| (o.pos.z - 60.0).abs() < 0.1), "{x:?}");
        run_all(&mut c, "turn 30\nselect o2\nturn 20\nselect all").unwrap();
        assert!(c.same_way());
        assert!(c.s.objects.iter().all(|o| (o.yaw - c.s.objects[0].yaw).abs() < 0.01));
        // a house beside a road looks at it, a barrier goes on from the last
        run_all(&mut c, "road two_lane -100 0 100 0").unwrap();
        let at = |c: &Core, x: f32, z: f32| c.world.drop(Vec3::new(x, 50.0, z));
        let (p, yaw) = c.snap_prop("house_a", at(&c, 0.0, 5.0), None).unwrap();
        assert!(dir_of(yaw).z < -0.95 && p.z > 6.0, "{p} {yaw}");
        assert!(c.snap_prop("house_a", at(&c, 0.0, 40.0), None).is_none());
        let id = c.place("prop", at(&c, 0.0, 30.0), Some(90.0), 0.0)[0].clone();
        c.s.edit(&id, |o| o.set("asset", json!("armco")));
        let len = c.lib.get("armco").unwrap().1.spacing;
        let o = c.s.object(&id).unwrap().pos;
        let (q, y) = c.snap_prop("armco", o + Vec3::X * (len + 0.6), None).unwrap();
        assert!((flat(q, o) - len).abs() < 0.05 && (y - 90.0).abs() < 0.1);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn the_brush_keeps_its_distance_and_off_the_road() {
        let mut c = templates::make("empty", project::tmp("strew"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -100 0 100 0").unwrap();
        c.opts.per_100m2 = 2.0;
        let mut seed = 77;
        let at = c.world.drop(Vec3::new(0.0, 50.0, 0.0));
        for _ in 0..60 {
            c.strew(at, 25.0, &mut seed);
        }
        let n = c.s.objects.len();
        assert!((12..45).contains(&n), "{n}");
        assert!(c.s.objects.iter().all(|o| o.pos.z.abs() > 4.0));
        c.commit("Strew");
        assert!(c.unstrew(at, 10.0) && c.s.objects.len() < n && c.s.objects.iter().all(|o| flat(o.pos, at) >= 10.0));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
