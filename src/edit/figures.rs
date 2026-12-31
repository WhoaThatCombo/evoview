//! Life on the map: which of the game's figures a person, a crowd, an animal
//! or a parked car is, where a crowd's people stand (as the builder places
//! them), and the figures themselves for the editor to show, read from the
//! game bit by bit while it runs.
//!
//! The builder knows `person`, `crowd` and `parked_car`. What it is asked for
//! besides is one kind: `figure`, with `mesh`, a mesh of the game's that moves
//! by itself. A herd and a walking place are spread out into figures and
//! persons when the map is saved; those carry `of`, the id of what they came
//! from, and are left out when the map is read again.

use super::kinds;
use super::library::place;
use super::mesh::{mat, Mesh};
use super::project::{num, wrap_deg, yaw_of, Object};
use super::things::{area, inside, strewn, Body, Item};
use super::world::World;
use glam::{Mat4, Vec3};
use serde_json::json;
use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;
use std::sync::OnceLock;

const NPC: &str = "content\\characters\\npc_characters\\";
const CARS: &str = "content\\tracks\\common_assets\\meshes\\props\\ow_cars\\static\\ow_static_";

pub struct Fig {
    pub mesh: String,
    /// its origin over the ground
    pub up: f32,
    /// how big the game's own tracks place it
    pub size: f32,
    /// the model of a parked car
    pub car: Option<&'static str>,
    /// the most triangles worth drawing
    most: usize,
    /// the moment of its movement shown
    part: f32,
}

/// (what, its name, mesh, the moment shown, size). The game's own tracks have
/// cows and tube men; deer and birds are only in its files.
pub const ANIMALS: &[(&str, &str, &str, f32, f32)] = &[
    ("cow", "Cow", "animated_various\\cattle\\anim_mesh\\cow_standing", 0.0, 0.41),
    ("cow_lying", "Cow, lying", "animated_various\\cattle\\anim_mesh\\cow_sitting", 0.0, 0.41),
    ("cow_walking", "Cow, walking", "animated_various\\cattle\\anim_mesh\\cow_walking", 0.0, 0.41),
    ("deer", "Deer", "animated_various\\deer\\deer_lod0", 0.0, 1.0),
    ("deer_crossing", "Deer over the road", "animated_various\\deer\\deer_crossing_lod0", 0.0, 1.0),
    ("pigeons", "Pigeons flying up", "animated_various\\pigeon_storm_a", 0.3, 1.0),
    ("birds", "A flock of birds", "animated_various\\pigeons\\bird_flock\\bird_flock", 0.0, 1.0),
    ("bird", "Bird", "animated_various\\pigeons\\bird\\bird_anim", 0.0, 1.0),
    ("tube_man", "Dancing tube man", "animated_various\\skydancer\\skydancerbake", 0.0, 1.0),
];
/// Those to choose from (the game moves loose birds only along a path, so the
/// builder leaves them out).
pub const ANIMAL_NAMES: &[(&str, &str)] = &[("cow", "Cow"), ("cow_lying", "Cow, lying"), ("cow_walking", "Cow, walking"), ("deer", "Deer"), ("deer_crossing", "Deer over the road"),
    ("pigeons", "Pigeons flying up"), ("tube_man", "Dancing tube man")];
pub const HERDS: &[(&str, &str)] = &[("cows", "Cows"), ("deer", "Deer")];

/// Whether it moves in the game, in words.
pub fn moves(what: &str) -> &'static str {
    match what {
        "cow" => "Stands there and moves its head.",
        "cow_lying" => "Lies there and moves its head.",
        "cow_walking" => "Walks 3 m, then begins again.",
        "deer" => "Stands quite still.",
        "deer_crossing" => "Runs 18 m, along the arrow, then begins again.",
        "pigeons" => "Fly up and 60 m away, then begin again.",
        "tube_man" => "Waves about all the time.",
        _ => "Not built: the game can only move it along a path, it would hang still in the air.",
    }
}

/// The parked cars as the builder has them: model, mesh.
const PARKED: [(&str, &str); 14] = [
    ("golf", "car_wolkswagen_golf"), ("audi", "car_audi_sportback"), ("bmw", "car_bmw_coupe"), ("bmw_e30", "car_bmw_m3e30"), ("fiat", "car_fiat_695_biposto"), ("hyundai", "car_hyundai-i30"),
    ("mercedes", "car_mercedesa45"), ("nissan", "car_nissan_gtr"), ("porsche", "car_porsche911"), ("toyota", "car_toyota_gr86"), ("van", "van"), ("truck", "car_truck"), ("truck_low", "car_trucklower"), ("camper", "camper"),
];

struct Table {
    all: Vec<Fig>,
    /// pose (and crowd or not) -> its figures
    poses: HashMap<(&'static str, bool), std::ops::Range<u16>>,
    animals: u16,
    cars: u16,
}

fn table() -> &'static Table {
    static T: OnceLock<Table> = OnceLock::new();
    T.get_or_init(|| {
        let mut all: Vec<Fig> = Vec::new();
        let mut poses = HashMap::new();
        for (pose, _) in kinds::POSES {
            for crowd in [false, true] {
                let from = all.len() as u16;
                let mut put = |m: String, up: f32| all.push(Fig { mesh: format!("{NPC}{m}.mesh"), up, size: 1.0, car: None, most: if crowd { 1500 } else { 5000 }, part: if *pose == "walk" { 0.02 } else { 0.3 } });
                let mut some = |v: &[&str]| v.iter().for_each(|m| put(m.to_string(), 0.0));
                match *pose {
                    "stand" if crowd => "abcdefghilmnopqr".chars().for_each(|c| put(format!("spectartors_etc\\meshes\\spectator_standing_{c}"), 0.0)),
                    "stand" => (1..=23).for_each(|i| put(format!("fr_spectators\\meshes\\spec{i:02}"), 0.0)),
                    "sit" => "abdefghilmnopqr".chars().for_each(|c| put(format!("spectartors_etc\\meshes\\spectator_seated_{c}"), 0.5)),
                    "cheer" => "abcd".chars().for_each(|c| put(format!("spectartors_etc\\meshes\\spectator_gesture_{c}"), 0.0)),
                    "fan" => some(&["fr_spectators\\meshes\\fan\\fan_v1", "fr_spectators\\meshes\\fan\\fan_v2", "fr_spectators\\meshes\\fan\\fan_v3"]),
                    "flag" => some(&["spectartors_etc\\meshes\\spectator_flagger_a"]),
                    "phone" => some(&["fr_spectators\\meshes\\spec07_phone", "fr_spectators\\meshes\\spec13_phone"]),
                    "film" => some(&["pitlane_crew\\mesh\\pitlane_cellphone_photo_a", "pitlane_crew\\mesh\\pitlane_cellphone_photo_b"]),
                    "talk" => some(&["fr_spectators\\meshes\\talkers\\talkersv1", "fr_spectators\\meshes\\talkers\\talkersv2"]),
                    "walk" => some(&["spectartors_etc\\meshes\\spectator_3_walkers", "spectartors_etc\\meshes\\spectator_3_walkers_2"]),
                    "dog" => some(&["fr_spectators\\meshes\\spec05_dog", "fr_spectators\\meshes\\spec15_dog", "fr_spectators\\meshes\\spec16_dog"]),
                    "marshal" => some(&["marshall\\marshall_summer_a", "marshall\\marshall_summer_b", "marshall\\marshall_summer_c"]),
                    "photographer" => some(&["pitlane_crew\\mesh\\photographer_a", "pitlane_crew\\mesh\\photographer_b", "pitlane_crew\\mesh\\photographer_c", "pitlane_crew\\mesh\\photographer_d"]),
                    "worker" => "abcde".chars().for_each(|c| put(format!("workers\\meshes\\worker_{c}_lod0"), 0.0)),
                    "medic" => some(&["pitlane_crew\\mesh\\pitcrew_medic_a", "pitlane_crew\\mesh\\pitcrew_medic_b"]),
                    _ => some(&["pitlane_crew\\mesh\\mechanic_generic_a", "pitlane_crew\\mesh\\mechanic_generic_b", "pitlane_crew\\mesh\\mechanic_generic_c"]),
                }
                poses.insert((*pose, crowd), from..all.len() as u16);
            }
        }
        let animals = all.len() as u16;
        all.extend(ANIMALS.iter().map(|a| Fig { mesh: format!("{NPC}{}.mesh", a.2), up: 0.0, size: a.4, car: None, most: 5000, part: a.3 }));
        let cars = all.len() as u16;
        all.extend(PARKED.iter().map(|c| Fig { mesh: format!("{CARS}{}.mesh", c.1), up: 0.0, size: 1.0, car: Some(c.0), most: 7000, part: 0.0 }));
        Table { all, poses, animals, cars }
    })
}

pub fn fig(k: u16) -> &'static Fig {
    &table().all[k as usize]
}

fn of_pose(pose: &str, crowd: bool) -> std::ops::Range<u16> {
    let t = table();
    t.poses.iter().find(|p| p.0 .0 == pose && p.0 .1 == crowd).map_or_else(|| t.poses[&("stand", crowd)].clone(), |p| p.1.clone())
}

fn animal(what: &str) -> u16 {
    let t = table();
    t.animals + ANIMALS.iter().position(|a| a.0 == what).unwrap_or(0) as u16
}

/// Is it a parked car (and nobody who moves)?
pub fn parks(k: u16) -> bool {
    fig(k).car.is_some()
}

pub fn fnv(s: &str) -> u64 {
    s.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3))
}

/// The builder's dice (its people.rs): the same crowd stands in the editor.
struct Dice(u64);

impl Dice {
    fn new(seed: u32, salt: u64) -> Dice {
        Dice((seed as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ salt)
    }
    fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 40) as f32 / (1u64 << 24) as f32
    }
    fn pick(&mut self, n: usize) -> usize {
        ((self.next() * n as f32) as usize).min(n - 1)
    }
}

const PLAIN: [f32; 4] = [1.0, 1.0, 1.0, 0.0];

fn stands(k: u16, p: Vec3, yaw: f32) -> Item {
    Item { body: Body::Figure(k), at: place(p + Vec3::Y * fig(k).up, yaw, 0.0, 0.0, fig(k).size), tint: PLAIN }
}

pub fn person(o: &Object) -> Item {
    let r = of_pose(o.s("pose"), false);
    // (the same place keeps its person)
    let h = Dice::new(0, fnv(&format!("{:.1} {:.1}", o.pos.x, o.pos.z))).pick(r.len());
    stands(r.start + h as u16, o.pos, o.yaw)
}

pub fn figure(o: &Object) -> Item {
    stands(animal(o.s("what")), o.pos, o.yaw)
}

/// Which car: its model's, else one of the everyday ones, by its place.
pub fn car(o: &Object) -> u16 {
    let m = PARKED.iter().position(|p| p.0 == o.s("model")).unwrap_or_else(|| (fnv(&format!("{:.1} {:.1} {}", o.pos.x, o.pos.z, o.s("model"))) % 11) as usize);
    table().cars + m as u16
}

/// Everybody of a crowd, as the builder stands them.
pub fn crowd(o: &Object, w: &World) -> Vec<Item> {
    const ELBOW: f32 = 0.6;
    const MOST: usize = 4000;
    let pts = o.list("points");
    if pts.len() < 3 {
        return Vec::new();
    }
    let want = ((area(&pts) / 100.0 * o.f("per_100m2", 12.0).clamp(0.0, 200.0)).round() as usize).min(MOST);
    let mut dice = Dice::new(o.f("seed", 1.0) as u32, 0x5eed);
    let all = of_pose(o.s("pose"), true);
    let mut cast: Vec<u16> = all.collect();
    for i in (1..cast.len()).rev() {
        let j = dice.pick(i + 1);
        cast.swap(i, j);
    }
    cast.truncate(10);
    let (lo, hi) = pts.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), p| (a.min(*p), b.max(*p)));
    let y = pts.iter().map(|p| p.y).sum::<f32>() / pts.len() as f32;
    // the roads that matter: near enough to look at
    let mid = (lo + hi) * 0.5;
    let near: Vec<_> = w.curves.iter().chain(&w.guides).filter(|c| c.nearest(mid).is_some_and(|(k, u, _)| super::ops::flat(c.lerp(k, u).pos, mid) < 400.0 + super::ops::flat(lo, hi))).collect();
    let road = |p: Vec3| near.iter().filter_map(|c| c.nearest(p).map(|(k, u, _)| { let s = c.lerp(k, u); (super::ops::flat(s.pos, p) - s.width * 0.5, s.pos) })).min_by(|a, b| a.0.total_cmp(&b.0));
    let turned = if o.s("pose") == "walk" { 90.0 } else { 0.0 };
    let mut taken: HashMap<(i32, i32), Vec<[f32; 2]>> = HashMap::new();
    let mut out = Vec::new();
    for _ in 0..want * 30 {
        if out.len() == want {
            break;
        }
        let x = lo.x + (hi.x - lo.x) * dice.next();
        let z = lo.z + (hi.z - lo.z) * dice.next();
        if !inside(&pts, x, z) {
            continue;
        }
        let c = ((x / ELBOW).floor() as i32, (z / ELBOW).floor() as i32);
        if (-1..=1).any(|i| (-1..=1).any(|j| taken.get(&(c.0 + i, c.1 + j)).is_some_and(|v| v.iter().any(|q| (q[0] - x).powi(2) + (q[1] - z).powi(2) < ELBOW * ELBOW)))) {
            continue;
        }
        let r = road(Vec3::new(x, y, z));
        if r.is_some_and(|r| r.0 < 0.8) {
            continue;
        }
        let Some(h) = w.probe(x, z, y + 6.0).filter(|h| (h.p.y - y).abs() < 6.0) else { continue };
        if h.n.y < 0.7 {
            continue;
        }
        let any = 360.0 * dice.next();
        let yaw = o.v("look").or(r.map(|r| r.1)).map_or(any, |q| yaw_of(q - h.p) + turned) + (dice.next() - 0.5) * 40.0;
        let k = cast[dice.pick(cast.len())];
        out.push(stands(k, h.p, yaw));
        taken.entry(c).or_default().push([x, z]);
    }
    out
}

/// What a herd or a walking place is made of, for the builder and to show.
pub fn spread(o: &Object, w: &World) -> Vec<Object> {
    let mut out: Vec<Object> = Vec::new();
    let mut put = |kind: &str, key: &str, what: &str, p: Vec3, yaw: f32| {
        let mut q = Object::new(kind, p, (wrap_deg(yaw) * 10.0).round() / 10.0);
        q.id = format!("{}_{}", o.id, out.len());
        q.set(key, json!(what));
        q.set("of", json!(o.id));
        out.push(q);
    };
    // what it is heard as, from its middle
    let heard = |many: usize| -> Option<Object> {
        let p = o.list("points");
        let (lo, hi) = p.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
        let (s, r) = super::sounds::of_life(o, many, super::ops::flat(lo, hi))?;
        let mut q = super::sounds::object(s.event, (lo + hi) * 0.5 + Vec3::Y * 1.5, r);
        (q.id, _) = (format!("{}_heard", o.id), q.set("of", json!(o.id)));
        Some(q)
    };
    match o.kind.as_str() {
        "crowd" => {
            // (as many as were asked for: counting them costs more than it tells)
            let p = o.list("points");
            return heard((area(&p) / 100.0 * o.f("per_100m2", 12.0)) as usize).into_iter().collect();
        }
        "herd" => {
            let way = fnv(&o.id) as f32 % 360.0;
            let mut have: Vec<Vec3> = Vec::new();
            for (p, a, b) in strewn(o, w) {
                if have.iter().any(|q| super::ops::flat(*q, p) < 2.6) {
                    continue;
                }
                have.push(p);
                let what = match o.s("what") { "deer" => "deer", _ if a < 0.45 => "cow", _ if a < 0.78 => "cow_lying", _ => "cow_walking" };
                // (more or less the same way, as they graze)
                put("figure", "what", what, p, way + (b - 0.5) * 220.0);
            }
            out.extend(heard(have.len()));
        }
        "walkway" => {
            let line = o.list("points");
            let every = o.f("every", 25.0).max(6.0);
            let mut dice = Dice::new(o.f("seed", 1.0) as u32, 0x3a1c);
            let mut next = 3.0 + dice.next() * every * 0.5;
            let mut at = 0.0;
            for s in line.windows(2) {
                let long = super::ops::flat(s[0], s[1]);
                while next < at + long {
                    let t = (next - at) / long;
                    let back = dice.next() < 0.5;
                    let p = w.drop(s[0].lerp(s[1], t) + Vec3::Y);
                    // (they go 6 m ahead and come back: not past a bend)
                    let room = if back { next - at } else { at + long - next };
                    let yaw = yaw_of(s[1] - s[0]) + if back != (room < 7.0) { 180.0 } else { 0.0 };
                    put("person", "pose", "walk", p, yaw);
                    next += every * (0.6 + 0.8 * dice.next());
                }
                at += long;
            }
        }
        _ => {}
    }
    out
}

/// Fills in what the builder reads: the mesh of every figure, and what
/// herds and walking places are made of.
pub fn for_builder(s: &super::project::State, w: &World) -> super::project::State {
    let mut s = s.clone();
    if !s.objects.iter().any(|o| matches!(o.kind.as_str(), "figure" | "herd" | "walkway" | "crowd" | "sound")) {
        return s;
    }
    let extra: Vec<Object> = s.objects.iter().flat_map(|o| spread(o, w)).collect();
    let list = std::sync::Arc::make_mut(&mut s.objects);
    list.extend(extra.into_iter().map(std::sync::Arc::new));
    for o in list.iter_mut().filter(|o| o.kind == "figure") {
        let f = fig(animal(o.s("what")));
        let o = std::sync::Arc::make_mut(o);
        o.set("mesh", json!(f.mesh));
        o.set("scale", num(f.size));
    }
    for o in list.iter_mut().filter(|o| o.kind == "sound") {
        super::sounds::tell(std::sync::Arc::make_mut(o));
    }
    s
}

/// The strip behind a line people stand along: `side` 1 to the right of the
/// way it was drawn.
pub fn strip(line: &[Vec3], side: f32, from: f32, to: f32) -> Vec<Vec3> {
    let n = line.len();
    let out = |d: f32| -> Vec<Vec3> {
        (0..n).map(|i| {
            let f = |a: Vec3, b: Vec3| Vec3::new(b.x - a.x, 0.0, b.z - a.z).normalize_or_zero();
            let (a, b) = (if i > 0 { f(line[i - 1], line[i]) } else { Vec3::ZERO }, if i + 1 < n { f(line[i], line[i + 1]) } else { Vec3::ZERO });
            let m = (a + b).normalize_or(if i > 0 { a } else { b });
            // (a corner is farther out than its sides)
            let k = 1.0 / m.dot(if i > 0 { a } else { b }).clamp(0.4, 1.0);
            line[i] + super::project::right_of(m) * side * d * k
        }).collect()
    };
    let mut p = out(from);
    p.extend(out(to).into_iter().rev());
    p
}

// ------------------------------------------------------------- the shapes --

type Read = (u16, Option<(Mesh, Vec3)>);

/// The figures read from the game so far.
#[derive(Default)]
pub struct Figures {
    pub pkg: Option<PathBuf>,
    /// where each lies: its corners, and how far it moves about
    have: HashMap<u16, Option<(Vec3, Vec3, Vec3)>>,
    wanted: BTreeSet<u16>,
    job: Option<std::thread::JoinHandle<Vec<Read>>>,
}

fn read(pkg: &std::path::Path, list: Vec<u16>) -> Vec<Read> {
    let mut vfs = crate::load::figure::open(pkg);
    list.into_iter().map(|k| {
        let f = fig(k);
        let m = vfs.as_mut().and_then(|v| crate::load::figure::read(v, &f.mesh, f.part, f.most));
        if m.is_none() {
            eprintln!("edit: {} is not in the game or cannot be read", f.mesh);
        }
        (k, m.map(|m| {
            let mut q = Mesh::default();
            for (p, n, c) in &m.v {
                q.push(*p, *n, *c, mat::PLAIN, [0.0; 2], [0.0; 2]);
            }
            q.i = m.i;
            (q, m.roams)
        }))
    }).collect()
}

impl Figures {
    /// Still reading: the picture is not done.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    /// Puts a stand-in for what is not read yet, and asks for it.
    pub fn stand_in(&mut self, items: &mut [(Body, Mat4, [f32; 4])]) {
        for i in items {
            let Body::Figure(k) = i.0 else { continue };
            match self.have.get(&k) {
                Some(Some(_)) => continue,
                Some(None) => {}
                None => { self.wanted.insert(k); }
            }
            let f = fig(k);
            (i.0, i.1) = match f.car {
                Some(m) => { let (l, h) = kinds::model_size(m); (Body::Car, i.1 * Mat4::from_scale(Vec3::new(if l > 1.1 { 1.12 } else { 1.0 }, h, l))) }
                None => (Body::Person, i.1 * Mat4::from_scale(Vec3::splat(1.0 / f.size)) * Mat4::from_translation(Vec3::NEG_Y * f.up)),
            };
        }
    }

    /// What came from the game since the last time; starts on the next.
    pub fn step(&mut self) -> Vec<(u16, Mesh)> {
        let mut out = Vec::new();
        if self.job.as_ref().is_some_and(|j| j.is_finished()) {
            for (k, m) in self.job.take().unwrap().join().unwrap_or_default() {
                self.have.insert(k, m.map(|(m, roams)| { let (lo, hi) = m.bounds(); out.push((k, m)); (lo, hi, roams) }));
            }
            self.wanted.retain(|k| !self.have.contains_key(k));
        }
        if self.job.is_none() && !self.wanted.is_empty() {
            if let Some(p) = self.pkg.clone() {
                // (a few at a time: they come as they are read)
                let list: Vec<u16> = self.wanted.iter().copied().take(8).collect();
                self.job = std::thread::Builder::new().name("edit figures".into()).spawn(move || read(&p, list)).ok();
            }
        }
        out
    }

    /// The box round one.
    pub fn size(&self, k: u16) -> (Vec3, Vec3) {
        match self.have.get(&k) {
            Some(Some(b)) => (b.0, b.1),
            _ if fig(k).car.is_some() => (Vec3::new(-1.0, 0.0, -2.3), Vec3::new(1.0, 1.4, 2.3)),
            _ => (Vec3::new(-0.4, 0.0, -0.4), Vec3::new(0.4, 1.8, 0.4)),
        }
    }

    /// How far it goes while it moves.
    pub fn roams(&self, k: u16) -> Vec3 {
        self.have.get(&k).copied().flatten().map_or(Vec3::ZERO, |b| b.2)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use super::*;

    fn pkg() -> PathBuf {
        std::env::var("EVOVIEW_PKG").unwrap().into()
    }

    #[test]
    #[ignore = "reads every figure of the game's the editor knows: EVOVIEW_PKG=<content.kspkg>"]
    fn every_figure_is_there() {
        let t = std::time::Instant::now();
        let n = table().all.len() as u16;
        let got = read(&pkg(), (0..n).collect());
        println!("{n} in {:.1?}", t.elapsed());
        let mut bad = 0;
        for (k, m) in &got {
            let f = fig(*k);
            let name = f.mesh.rsplit('\\').next().unwrap();
            let Some((m, roams)) = m else { bad += 1; println!("MISSING {name}"); continue };
            let (lo, hi) = m.bounds();
            let c = m.v.iter().fold([0u32; 3], |a, v| [a[0] + v.c[0] as u32, a[1] + v.c[1] as u32, a[2] + v.c[2] as u32]).map(|x| x / m.v.len() as u32);
            println!("{k:3} {name}: {} tri, {:.1?} .. {:.1?}, colour {c:?}, roams {:.1?}", m.i.len() / 3, lo.to_array(), hi.to_array(), roams.to_array());
            if f.car.is_none() && *k < table().animals && !(0.7..3.3).contains(&(hi.y - lo.y)) {
                bad += 1;
                println!("ODD {name}");
            }
        }
        assert_eq!(bad, 0);
    }

    #[test]
    fn crowds_keep_off_the_road_and_look_at_it() {
        let mut c = templates::make("empty", project::tmp("life"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -100 0 100 0\npoints crowd -20 -8 20 -8 20 14 -20 14").unwrap();
        let o = c.s.objects.last().unwrap().clone();
        let mut o = (*o).clone();
        o.x.remove("look");
        let v = crowd(&o, &c.world);
        assert!(v.len() > 100);
        for i in &v {
            let p = i.at.w_axis.truncate();
            assert!(p.z.abs() > 4.2, "{p}");
            assert!(i.at.z_axis.z * -p.z > 0.0, "it looks at the road");
        }
        for (n, a) in v.iter().enumerate() {
            assert!(v[..n].iter().all(|b| a.at.w_axis.distance(b.at.w_axis) > 0.55));
        }
        assert!(v.iter().zip(crowd(&o, &c.world)).all(|(a, b)| a.at == b.at && a.body == b.body));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn herds_and_walks_go_to_the_builder_and_come_back_as_one() {
        let mut c = templates::make("empty", project::tmp("herd"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -100 0 100 0\npoints herd 20 20 80 20 80 70 20 70\npoints walkway -60 10 0 10 0 60\nplace figure 5 -20").unwrap();
        let n = c.s.objects.len();
        c.save().unwrap();
        let v: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(c.dir.join("map.json")).unwrap()).unwrap();
        let l = v["objects"].as_array().unwrap();
        let of = |k: &str| l.iter().filter(|o| o["type"] == k || o["kind"] == k).count();
        assert!(of("figure") > 10 && of("person") >= 3, "{} {}", of("figure"), of("person"));
        assert!(l.iter().filter(|o| o["type"] == "figure" || o["kind"] == "figure").all(|o| o["mesh"].as_str().is_some_and(|m| m.ends_with(".mesh"))));
        let d = project::load(&c.dir).unwrap();
        assert_eq!(d.objects.len(), n, "what was spread out is not read back");
        assert_eq!(d.to_json(), c.s.to_json());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    #[ignore = "how the game's scenes place animals: EVOVIEW_PKG=<content.kspkg>"]
    fn how_the_game_places_them() {
        let mut v = crate::load::figure::open(&pkg()).unwrap();
        let l = crate::load::figure::placed(&mut v, &|m| m.contains("animated_various") || m.contains("walkers"));
        let mut n: HashMap<String, u32> = HashMap::new();
        for (scene, mesh, pos, turn, size) in &l {
            let m = mesh.rsplit(['/', '\\']).next().unwrap().to_string();
            let k = n.entry(m.clone()).or_default();
            *k += 1;
            if *k <= 8 {
                println!("{m} {scene} at {pos:.1?} turn {turn:.1?} size {size:.2?}");
            }
        }
        println!("{n:?}");
    }

    #[test]
    #[ignore = "lists what the game has of life: EVOVIEW_PKG=<content.kspkg>"]
    fn list_life() {
        crate::pkg::Package::open_whole(&pkg()).unwrap().any_under("content\\characters\\npc_characters\\", |n| { if n.ends_with(".mesh") { println!("{n}"); } false });
    }
}
