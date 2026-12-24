//! The traffic a map has once it is built, for driving it at once: the
//! builder's own rules make the lanes, and evoview's traffic drives on them.
//!
//! `traffic.rs` is the builder's file of that name (its src/map/traffic.rs)
//! up to the part about AI lines, with one `use` line of its own; what it
//! needs around it is here, as small as it can be. Take it over again when
//! the builder's changes.

#[allow(dead_code)]
mod traffic;

use super::roads::Curve;
use super::Core;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use traffic::{At, Input, Junction, Point, Road, Rule, Side};

// ------------------------------------------------ what traffic.rs builds on --

#[derive(Clone, Debug)]
pub enum Val {
    Varint(u64),
    F64([u8; 8]),
    F32([u8; 4]),
    Bytes(Vec<u8>),
    Msg(Msg),
}

/// A protobuf message: its fields in order.
#[derive(Clone, Debug, Default)]
pub struct Msg {
    pub fields: Vec<(u32, Val)>,
}

impl Msg {
    pub fn push(&mut self, num: u32, val: Val) {
        self.fields.push((num, val));
    }

    fn set(&mut self, num: u32, val: Val) {
        match self.fields.iter_mut().find(|f| f.0 == num) {
            Some(f) => f.1 = val,
            None => self.push(num, val),
        }
    }

    pub fn set_varint(&mut self, num: u32, v: u64) {
        self.set(num, Val::Varint(v));
    }

    pub fn set_f32(&mut self, num: u32, v: f32) {
        self.set(num, Val::F32(v.to_le_bytes()));
    }

    pub fn encode(&self) -> Vec<u8> {
        fn varint(out: &mut Vec<u8>, mut v: u64) {
            while v >= 0x80 {
                out.push(v as u8 | 0x80);
                v >>= 7;
            }
            out.push(v as u8);
        }
        let mut out = Vec::new();
        for (n, v) in &self.fields {
            let key = |k: u64| (*n as u64) << 3 | k;
            let mut bytes = |b: &[u8]| {
                varint(&mut out, key(2));
                varint(&mut out, b.len() as u64);
                out.extend_from_slice(b);
            };
            match v {
                Val::Bytes(b) => bytes(b),
                Val::Msg(m) => bytes(&m.encode()),
                Val::Varint(x) => { varint(&mut out, key(0)); varint(&mut out, *x); }
                Val::F64(b) => { varint(&mut out, key(1)); out.extend_from_slice(b); }
                Val::F32(b) => { varint(&mut out, key(5)); out.extend_from_slice(b); }
            }
        }
        out
    }
}

pub fn v3(v: [f32; 3]) -> Msg {
    let mut m = Msg::default();
    v.iter().enumerate().filter(|x| *x.1 != 0.0).for_each(|(i, x)| m.set_f32(i as u32 + 1, *x));
    m
}

pub fn transform(pos: [f32; 3], rot: [f32; 3], scale: [f32; 3]) -> Msg {
    let mut t = Msg::default();
    t.push(1, Val::Msg(v3(pos)));
    t.push(2, Val::Msg(v3(rot)));
    t.push(3, Val::Msg(v3(scale)));
    t
}

/// Numbers for names, never the same for two.
pub struct Ids {
    track: String,
    given: HashMap<String, u64>,
    used: HashSet<u64>,
}

impl Ids {
    pub fn new(track: &str) -> Ids {
        Ids { track: track.into(), given: HashMap::new(), used: HashSet::new() }
    }

    pub fn of(&mut self, kind: &str, name: &str) -> u64 {
        let key = format!("{}/{kind}/{name}", self.track);
        if let Some(h) = self.given.get(&key) {
            return *h;
        }
        let mut h = key.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)).max(1);
        while !self.used.insert(h) {
            h = h.wrapping_add(1).max(1);
        }
        self.given.insert(key, h);
        h
    }

    /// For names that repeat: the next one is `name#1`, and so on.
    pub fn unique(&mut self, kind: &str, name: &str) -> u64 {
        let mut n = 0;
        loop {
            let nm = if n == 0 { name.to_string() } else { format!("{name}#{n}") };
            if !self.given.contains_key(&format!("{}/{kind}/{nm}", self.track)) {
                return self.of(kind, &nm);
            }
            n += 1;
        }
    }
}

/// An actor of a scene.
#[derive(Clone, Debug)]
pub struct Entity {
    pub name: String,
    pub kinds: Vec<String>,
    pub position: [f32; 3],
    pub rotation: [f32; 3],
    pub scale: [f32; 3],
    pub bounds: Option<([f32; 2], [f32; 2])>,
    pub active_distance: f32,
    pub distance_override: Option<f32>,
    pub actor: (u32, Msg),
}

impl Entity {
    pub fn new(name: &str, kind: &str, field: u32, data: Msg) -> Entity {
        Entity { name: name.into(), kinds: vec![kind.into()], position: [0.0; 3], rotation: [0.0; 3], scale: [1.0; 3], bounds: None, active_distance: 0.0, distance_override: None, actor: (field, data) }
    }

    fn encode(&self, id: u64) -> Msg {
        let mut e = Msg::default();
        e.push(1, Val::Bytes(self.name.clone().into_bytes()));
        e.push(2, Val::Varint(1));
        e.push(4, Val::Msg(transform(self.position, self.rotation, self.scale)));
        e.push(12, Val::F64(id.to_le_bytes()));
        let mut a = Msg::default();
        a.push(self.actor.0, Val::Msg(self.actor.1.clone()));
        e.push(50, Val::Msg(a));
        e
    }
}

// ----------------------------------------------------------- map -> lanes --

/// What the lanes are made of; it can go to another thread.
pub struct Plan(Input);

/// The roads and crossings of a map as traffic has them; None where nothing
/// drives (the builder's src/map/roam.rs `lanes`).
pub fn plan(c: &Core) -> Option<Plan> {
    let drives = |r: &super::project::Road| r.traffic && !race(r) && r.preset != "pit_lane";
    let density = c.s.meta.get("traffic").and_then(|t| t.get("density")).and_then(|v| v.as_f64()).unwrap_or(1.0) as f32;
    if density <= 0.0 || !c.s.roads.iter().any(|r| drives(r)) || c.world.curves.len() != c.s.roads.len() {
        return None;
    }
    let left = c.s.meta.get("traffic").and_then(|t| t.get("side")).and_then(|v| v.as_str()) == Some("left");
    let curve = |i: usize| -> &Arc<Curve> { &c.world.curves[i] };
    let roads = c.s.roads.iter().enumerate().map(|(i, r)| Road {
        id: r.id.clone(), closed: curve(i).closed, forward: r.lanes.0, back: r.lanes.1, speed_kmh: r.speed_kmh, traffic: drives(r),
        line: curve(i).s.iter().map(|s| Point { pos: s.pos.to_array(), half: s.width * 0.5, bank: s.bank.to_radians() }).collect(),
    }).collect();
    let no = |id: &str| c.s.roads.iter().position(|r| r.id == id);
    let along = |i: usize, p: glam::Vec3| curve(i).nearest(p).map_or(0.0, |(k, u, _)| curve(i).lerp(k, u).s);
    let mut junctions: Vec<Junction> = c.s.junctions.iter().filter(|j| j.ends.iter().any(|e| c.s.road(&e.0).is_some_and(|r| drives(r)))).map(|j| Junction {
        id: j.id.clone(), pos: j.pos.to_array(), rule: Rule::of(&j.kind), radius: None,
        ends: j.ends.iter().filter_map(|(id, e)| {
            let i = no(id)?;
            Some((id.clone(), match e.as_str() { Some("start") if !curve(i).closed => At::Start, Some("end") if !curve(i).closed => At::End, _ => At::Along(along(i, j.pos)) }))
        }).collect(),
    }).collect();
    // roads that run across each other with nothing said about it are joined
    // as well: the builder does the same
    let box_of = |i: usize| curve(i).s.iter().fold((glam::Vec3::splat(f32::MAX), glam::Vec3::splat(f32::MIN)), |(a, b), s| (a.min(s.pos), b.max(s.pos)));
    let boxes: Vec<_> = (0..c.s.roads.len()).map(box_of).collect();
    for a in 0..c.s.roads.len() {
        for b in a + 1..c.s.roads.len() {
            if !drives(&c.s.roads[a]) || !drives(&c.s.roads[b]) || boxes[a].0.cmpgt(boxes[b].1).any() || boxes[b].0.cmpgt(boxes[a].1).any() {
                continue;
            }
            for (k, p) in super::ops::crossings(curve(a), curve(b)).into_iter().enumerate() {
                if junctions.iter().any(|j| super::ops::flat(glam::Vec3::from(j.pos), p) < 12.0) {
                    continue;
                }
                junctions.push(Junction { id: format!("x{a}_{b}_{k}"), pos: p.to_array(), rule: Rule::Plain, radius: None,
                    ends: [a, b].map(|i| (c.s.roads[i].id.clone(), At::Along(along(i, p)))).to_vec() });
            }
        }
    }
    Some(Plan(Input { track: "edit".into(), roads, junctions, side: if left { Side::Left } else { Side::Right }, density }))
}

/// (the builder takes these for race tracks: no traffic on them)
fn race(r: &super::project::Road) -> bool {
    r.markings == "race" || r.preset.contains("race") || r.preset.contains("circuit")
}

impl Plan {
    /// The road and crossing actors as a scene of the game has them.
    pub fn scene(&self) -> Vec<u8> {
        let mut s = Msg::default();
        for (id, e) in &traffic::build(&self.0).entities {
            s.push(2, Val::Msg(e.encode(*id)));
        }
        s.encode()
    }
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates};
    use crate::traffic::Net;

    #[test]
    fn roads_of_a_map_become_lanes_that_join() {
        let mut c = templates::make("empty", project::tmp("lanes"), "l", "l").unwrap();
        assert!(super::plan(&c).is_none());
        run_all(&mut c, "road two_lane -300 0 300 0\nroad two_lane 0 -300 0 0\nroad race -300 200 300 200\nroad pit_lane -300 260 300 260").unwrap();
        let n = Net::from_scene(&super::plan(&c).unwrap().scene());
        // two lanes on each of the two roads, and ways through the crossing
        assert!(n.stats.roads >= 3 && n.lanes.len() > 8, "{}", n.report());
        // where a car can go on from: everywhere (dead ends turn round)
        assert!(n.report().contains("0 dead end") || n.stats.dead_ends == 0, "{}", n.report());
        c.s.set_meta("traffic", serde_json::json!({"side": "left", "density": 0.0}));
        assert!(super::plan(&c).is_none());
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
