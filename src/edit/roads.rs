//! Roads: the curve through a road's nodes, what is drawn of it, and the
//! kinds of road to pick from.
//!
//! The curve itself is curve.rs, the builder's own file.

use super::curve;
use super::mesh::{mat, Mesh};
use super::project::{right_of, Junction, Node, Road};
use glam::{Vec2, Vec3};
use std::sync::Arc;

#[derive(Clone, Copy, Debug)]
pub struct Sample {
    pub pos: Vec3,
    /// level, unit length
    pub fwd: Vec3,
    pub right: Vec3,
    pub width: f32,
    pub bank: f32,
    /// 1 / radius, positive in a left bend
    pub curv: f32,
    /// metres from the start
    pub s: f32,
    /// the node this lies after, and how far on to the next (0..1)
    pub node: usize,
    pub u: f32,
}

impl Sample {
    /// The road's surface `side` metres to the right of the middle.
    pub fn at(&self, side: f32, up: f32) -> Vec3 {
        self.pos + self.right * side + Vec3::Y * (up - side * self.bank.to_radians().tan())
    }
}

#[derive(Clone, Debug, Default)]
pub struct Curve {
    pub s: Vec<Sample>,
    pub len: f32,
    pub closed: bool,
}

impl Curve {
    pub fn new(r: &Road) -> Curve {
        Curve::through(&r.nodes, r.closed)
    }

    /// Over the ground of the track a map is based on, as the builder lays it
    /// (aceconv src/map/over.rs).
    pub fn laid(r: &Road, ground: &dyn Fn(f32, f32, f32) -> Option<f32>) -> Curve {
        let up: Vec<bool> = r.nodes.iter().map(|n| ground(n.pos.x, n.pos.y + 0.5, n.pos.z).is_some_and(|y| n.pos.y - y > 1.2)).collect();
        let br: Vec<bool> = r.nodes.iter().map(|n| n.x.get("bridge").and_then(|b| b.as_bool()).unwrap_or(false)).collect();
        let (n, closed) = (r.nodes.len(), r.closed && r.nodes.len() > 2);
        let air = |node: f32| {
            let a = (node as usize).min(n - 1);
            let b = if closed { (a + 1) % n } else { (a + 1).min(n - 1) };
            up[a] || up[b] || (br[a] && br[b])
        };
        Curve::made(&r.nodes, r.closed, &|l| curve::lay(l, closed, &air, ground))
    }

    pub fn through(nodes: &[Node], closed: bool) -> Curve {
        Curve::made(nodes, closed, &|_| {})
    }

    fn made(nodes: &[Node], closed: bool, lay: &dyn Fn(&mut [curve::Station])) -> Curve {
        let k: Vec<curve::Knot> = nodes.iter()
            .map(|n| curve::Knot { pos: n.pos.to_array(), width: n.width, bank: n.bank, tight: n.tight }).collect();
        let mut st = curve::stations(&k, closed);
        lay(&mut st);
        let mut s: Vec<Sample> = st.iter().map(|s| Sample {
            pos: s.pos.into(),
            fwd: Vec3::new(s.fwd[0], 0.0, s.fwd[2]).normalize_or(Vec3::Z),
            right: -Vec3::from(s.left),
            width: s.half * 2.0,
            bank: s.bank.to_degrees(),
            curv: s.curv,
            s: s.s,
            node: (s.node as usize).min(nodes.len().saturating_sub(1)),
            u: s.node.fract(),
        }).collect();
        let closed = closed && nodes.len() > 2;
        // a closed road ends where it began
        if let (true, Some(&a), Some(&b)) = (closed, s.first(), s.last()) {
            s.push(Sample { s: b.s + b.pos.distance(a.pos), node: b.node, u: 1.0, ..a });
        }
        Curve { len: s.last().map_or(0.0, |s| s.s), s, closed }
    }

    /// The closest place on the road's middle: (sample before it, how far on,
    /// metres to the right of it).
    pub fn nearest(&self, p: Vec3) -> Option<(usize, f32, f32)> {
        let q = Vec2::new(p.x, p.z);
        let mut best: Option<(f32, usize, f32)> = None;
        for i in 0..self.s.len().saturating_sub(1) {
            let (a, b) = (self.s[i].pos, self.s[i + 1].pos);
            let (a, b) = (Vec2::new(a.x, a.z), Vec2::new(b.x, b.z));
            let u = ((q - a).dot(b - a) / (b - a).length_squared().max(1e-6)).clamp(0.0, 1.0);
            let d = q.distance_squared(a + (b - a) * u);
            if best.map_or(true, |x| d < x.0) {
                best = Some((d, i, u));
            }
        }
        best.map(|(_, i, u)| {
            let s = self.lerp(i, u);
            (i, u, (p - s.pos).dot(s.right))
        })
    }

    pub fn lerp(&self, i: usize, u: f32) -> Sample {
        let (a, b) = (self.s[i], self.s[(i + 1).min(self.s.len() - 1)]);
        let fwd = a.fwd.lerp(b.fwd, u).normalize_or_zero();
        Sample {
            pos: a.pos.lerp(b.pos, u), fwd, right: right_of(fwd),
            width: a.width + (b.width - a.width) * u, bank: a.bank + (b.bank - a.bank) * u,
            s: a.s + (b.s - a.s) * u, ..a
        }
    }

    /// The place `s` metres along (round again on a closed road).
    pub fn at(&self, s: f32) -> Option<Sample> {
        if self.s.len() < 2 {
            return None;
        }
        let s = if self.closed { s.rem_euclid(self.len) } else { s.clamp(0.0, self.len) };
        let i = self.s.partition_point(|x| x.s <= s).clamp(1, self.s.len() - 1) - 1;
        let d = (self.s[i + 1].s - self.s[i].s).max(1e-6);
        Some(self.lerp(i, ((s - self.s[i].s) / d).clamp(0.0, 1.0)))
    }

    /// The tightest bend, metres (infinite: straight).
    pub fn radius(&self, i: usize) -> f32 {
        let n = self.s.len();
        let (a, b) = (self.s[i.saturating_sub(2)], self.s[(i + 2).min(n - 1)]);
        let t = a.fwd.dot(b.fwd).clamp(-1.0, 1.0).acos();
        (b.s - a.s) / t.max(1e-5)
    }
}

/// A kind of road to pick: (id, name, width, surface, markings, edge,
/// lanes forward / back, km/h, what it is).
pub struct Preset {
    pub id: &'static str,
    pub name: &'static str,
    pub width: f32,
    pub surface: &'static str,
    pub markings: &'static str,
    pub edge: &'static str,
    pub lanes: (u32, u32),
    pub kmh: f32,
    pub about: &'static str,
}

pub const PRESETS: &[Preset] = &[
    Preset { id: "race", name: "Race track", width: 12.0, surface: "asphalt", markings: "race", edge: "grass", lanes: (1, 0), kmh: 250.0, about: "12 m wide, white lines, kerbs in the bends" },
    Preset { id: "two_lane", name: "Country road", width: 7.0, surface: "asphalt", markings: "two_lane", edge: "grass", lanes: (1, 1), kmh: 80.0, about: "two lanes, grass beside it" },
    Preset { id: "touge", name: "Mountain road", width: 6.2, surface: "asphalt", markings: "two_lane", edge: "barrier", lanes: (1, 1), kmh: 60.0, about: "narrow, guard rails" },
    Preset { id: "city", name: "City street", width: 8.0, surface: "asphalt", markings: "two_lane", edge: "pavement", lanes: (1, 1), kmh: 50.0, about: "two lanes, pavements" },
    Preset { id: "motorway", name: "Motorway", width: 15.0, surface: "asphalt", markings: "one_way", edge: "barrier", lanes: (3, 0), kmh: 130.0, about: "three lanes one way, guard rails" },
    Preset { id: "narrow", name: "Lane", width: 4.0, surface: "asphalt", markings: "none", edge: "grass", lanes: (1, 1), kmh: 40.0, about: "one car wide, no lines" },
    Preset { id: "pit_lane", name: "Pit lane", width: 10.0, surface: "concrete", markings: "edge_lines", edge: "grass", lanes: (1, 0), kmh: 80.0, about: "wide and flat, no traffic" },
    Preset { id: "gravel", name: "Gravel road", width: 5.0, surface: "gravel", markings: "none", edge: "grass", lanes: (1, 1), kmh: 50.0, about: "loose, for rally" },
];

pub const SURFACES: &[(&str, &str)] = &[("asphalt", "Asphalt"), ("concrete", "Concrete"), ("cobbles", "Cobbles"), ("gravel", "Gravel"), ("dirt", "Dirt"), ("sand", "Sand")];
pub const MARKINGS: &[(&str, &str)] = &[("none", "None"), ("two_lane", "Two lanes"), ("one_way", "One way"), ("edge_lines", "Edge lines"), ("race", "Race track")];
pub const EDGES: &[(&str, &str)] = &[("grass", "Grass"), ("kerb", "Kerb"), ("pavement", "Pavement"), ("asphalt", "Run-off"), ("gravel", "Gravel"), ("sand", "Sand"), ("dirt", "Dirt"), ("barrier", "Guard rail"), ("wall", "Wall"), ("none", "Nothing")];

pub fn preset(id: &str) -> &'static Preset {
    PRESETS.iter().find(|p| p.id == id).unwrap_or(&PRESETS[1])
}

impl Preset {
    pub fn road(&self, name: &str) -> Road {
        Road {
            id: String::new(), name: name.into(), preset: self.id.into(), closed: false, nodes: Vec::new(),
            surface: self.surface.into(), markings: self.markings.into(), edge_left: self.edge.into(), edge_right: self.edge.into(),
            lanes: self.lanes, speed_kmh: self.kmh, traffic: self.id != "race" && self.id != "pit_lane",
            shape_terrain: if self.id == "race" { 25.0 } else { 12.0 }, x: Default::default(),
        }
    }
}

pub fn surface_mat(s: &str) -> u8 {
    match s {
        "concrete" => mat::CONCRETE,
        "cobbles" => mat::COBBLES,
        "gravel" => mat::GRAVEL,
        "dirt" => mat::DIRT,
        "sand" => mat::SAND,
        _ => mat::ASPHALT,
    }
}

fn marking_no(s: &str) -> f32 {
    match s { "two_lane" => 1.0, "one_way" => 2.0, "edge_lines" => 3.0, "race" => 4.0, _ => 0.0 }
}

/// One point across a road's side: metres out from its edge, up, what it is.
type Rim = (f32, f32, u8, [f32; 3]);

fn rim(edge: &str, surface: &str) -> Vec<Rim> {
    const GRASS: [f32; 3] = [1.0, 1.0, 1.0];
    match edge {
        "kerb" => vec![(0.0, 0.01, mat::KERB, GRASS), (0.9, 0.055, mat::KERB, GRASS), (1.1, 0.0, mat::KERB, GRASS), (2.6, -0.16, mat::GRASS, GRASS)],
        "pavement" => vec![(0.0, 0.0, mat::CONCRETE, [0.62; 3]), (0.02, 0.13, mat::CONCRETE, [0.62; 3]), (0.18, 0.135, mat::PAVING, GRASS), (2.2, 0.15, mat::PAVING, GRASS),
                           (2.3, 0.0, mat::CONCRETE, [0.62; 3]), (3.4, -0.18, mat::GRASS, GRASS)],
        "gravel" | "sand" | "dirt" | "asphalt" => {
            let m = surface_mat(edge);
            vec![(0.0, 0.0, m, GRASS), (5.0, -0.02, m, GRASS), (6.4, -0.18, mat::GRASS, GRASS)]
        }
        "none" => vec![(0.0, 0.0, surface_mat(surface), GRASS), (0.25, -0.3, surface_mat(surface), GRASS)],
        _ => vec![(0.0, 0.0, mat::GRASS, GRASS), (0.5, -0.01, mat::GRASS, GRASS), (1.9, -0.17, mat::GRASS, GRASS)],
    }
}

/// How far past the road's edge its side reaches level (for the ground
/// under a wheel and a click).
pub fn rim_width(edge: &str) -> f32 {
    match edge { "kerb" => 1.1, "pavement" => 2.2, "gravel" | "sand" | "dirt" | "asphalt" => 5.0, "none" => 0.0, _ => 0.5 }
}

/// The edge on a side (-1 left, 1 right) after node `n`: the road's own, or
/// what the last node before it that names one says.
pub fn edge_at(r: &Road, n: usize, side: f32) -> &str {
    let own = if side < 0.0 { &r.edge_left } else { &r.edge_right };
    r.nodes.iter().take(n + 1).rev().find_map(|n| if side < 0.0 { n.left.as_deref() } else { n.right.as_deref() }).unwrap_or(own)
}

/// A race track has kerbs in its bends.
pub fn is_race(r: &Road) -> bool {
    r.markings == "race" || r.preset.contains("race") || r.preset.contains("circuit")
}

/// Bends of a race track tighter than this have kerbs.
const KERB_BEND: f32 = 190.0;

/// Where a race track's kerbs lie, [left, right] a sample: inside every bend
/// and outside its exit, as the builder lays them (its roadmesh.rs).
fn kerbs(r: &Road, c: &Curve) -> Vec<[bool; 2]> {
    let n = c.s.len();
    let mut want = vec![[false; 2]; n];
    // (a race track whose kerbs are only where they were put)
    if !is_race(r) || r.x.get("kerbs").and_then(|k| k.as_str()) == Some("own") {
        return want;
    }
    let bent = |s: &Sample| s.curv.abs() > 1.0 / KERB_BEND;
    let mut i = 0;
    while i < n {
        if !bent(&c.s[i]) {
            i += 1;
            continue;
        }
        let left = c.s[i].curv > 0.0;
        let mut j = i;
        while j + 1 < n && bent(&c.s[j + 1]) && (c.s[j + 1].curv > 0.0) == left {
            j += 1;
        }
        let long = c.s[j].s - c.s[i].s;
        if long > 14.0 {
            let (a, b) = (c.s[i].s + long * 0.18, c.s[j].s - long * 0.12);
            (i..=j).filter(|k| c.s[*k].s >= a && c.s[*k].s <= b).for_each(|k| want[k][!left as usize] = true);
            let (a, b) = (c.s[j].s - long.min(60.0) * 0.12, c.s[j].s + (long * 0.5).clamp(14.0, 34.0));
            for k in 0..n {
                let s = c.s[k].s;
                if (s >= a && s <= b) || (c.closed && s + c.len >= a && s + c.len <= b) {
                    want[k][left as usize] = true;
                }
            }
        }
        i = j + 1;
    }
    want
}

/// What is drawn of a road. `ground`: the kind of the ground at a spot, which
/// the strip beside the road is made of (None: grass). `over`: the height
/// of a road joined to this one where a spot lies on it: no rail, kerb or strip stands there.
/// `under`: the road ends on another one, and lies just under it there.
pub fn mesh(r: &Road, c: &Curve, ground: &dyn Fn(f32, f32) -> Option<u8>, over: &dyn Fn(Vec3) -> Option<f32>, under: bool, spans: &super::spans::Spans) -> Mesh {
    let mut m = Mesh::default();
    if c.s.len() < 2 {
        return m;
    }
    let (sm, mk) = (surface_mat(&r.surface), marking_no(&r.markings));
    let lanes = (r.lanes.0 + r.lanes.1).max(1) as f32;
    let nrm = |s: &Sample| {
        let k = s.bank.to_radians().tan();
        (Vec3::Y + s.right * k).normalize()
    };
    // the surface, three points across
    let base = m.v.len() as u32;
    for (i, s) in c.s.iter().enumerate() {
        let slope = {
            let (a, b) = (c.s[i.saturating_sub(1)], c.s[(i + 1).min(c.s.len() - 1)]);
            (b.pos.y - a.pos.y) / (b.s - a.s).max(1e-3)
        };
        let n = (nrm(s) - s.fwd * slope).normalize();
        let h = s.width * 0.5;
        for side in [-h, 0.0, h] {
            let at = s.at(side, 0.0);
            // (just under the other road's own surface, however it leans)
            let lies = if under { over(at) } else { None };
            m.push(lies.map_or(at, |y| Vec3::new(at.x, y - 0.035, at.z)), n, [1.0; 3], sm, [side, s.s], [h, mk + lanes * 0.01]);
        }
        if i > 0 {
            let b = base + (i as u32 - 1) * 3;
            for k in 0..2 {
                // (right is clockwise from the driver: counter-clockwise seen from above)
                m.quad(b + k, b + k + 1, b + 3 + k + 1, b + 3 + k);
            }
        }
    }
    // the sides, a run at a time of one kind
    let bend = kerbs(r, c);
    for side in [-1.0f32, 1.0] {
        let what = |i: usize| {
            let e = edge_at(r, c.s[i].node, side);
            // (nor may its outer edge lie on the other road)
            let out = |d: f32| over(c.s[i].at(side * (c.s[i].width * 0.5 + d), 0.0)).is_some();
            if spans.bored(c.s[i].s) || open_at(&c.s[i], side, over) || out(1.9) || (e == "pavement" && out(3.4)) {
                return "open".to_string();
            }
            if bend[i][(side > 0.0) as usize] && !matches!(e, "barrier" | "wall" | "pavement") { "kerb".to_string() } else { e.to_string() }
        };
        let mut i = 0;
        while i + 1 < c.s.len() {
            let e = what(i);
            let mut j = i + 1;
            while j + 1 < c.s.len() && what(j) == e {
                j += 1;
            }
            // (up to where it opens, not into it)
            let last = if e != "open" && j > i + 1 && what(j) == "open" { j - 1 } else { j };
            let run = &c.s[i..=last];
            if e == "open" || (j == i + 1 && what(j) == "open") {
                i = j;
                continue;
            }
            let pts = rim(&e, &r.surface);
            for w in pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                let d = Vec2::new(b.0 - a.0, b.1 - a.1).normalize();
                let base = m.v.len() as u32;
                for s in run {
                    let h = s.width * 0.5;
                    let n = (Vec3::Y * d.x - s.right * side * d.y).normalize();
                    // (one kind across the strip: that where the ground begins)
                    let kind = (a.2 == mat::GRASS).then(|| { let q = s.at(side * (h + pts[pts.len() - 1].0 + 1.0), 0.0); ground(q.x, q.z) }).flatten();
                    for p in [a, b] {
                        let at = s.at(side * (h + p.0), p.1);
                        match kind {
                            Some(k) => {
                                let (col, grass) = super::gpu::ground_colour(k);
                                m.push(at, n, col, mat::GROUND, [grass, 0.0], [0.0; 2]);
                            }
                            None => { m.push(at, n, p.3, a.2, [side * p.0, s.s], [h, 0.0]); }
                        }
                    }
                }
                for k in 0..run.len() as u32 - 1 {
                    let q = base + k * 2;
                    if side > 0.0 { m.quad(q, q + 1, q + 3, q + 2) } else { m.quad(q + 1, q, q + 2, q + 3) }
                }
            }
            if e == "barrier" || e == "wall" {
                barrier(&mut m, run, side, e == "wall");
            }
            i = j;
        }
    }
    m
}

/// Whether another road runs in or out over this side here.
pub fn open_at(s: &Sample, side: f32, over: &dyn Fn(Vec3) -> Option<f32>) -> bool {
    over(s.at(side * (s.width * 0.5 + 0.7), 0.0)).is_some()
}

/// Where a guard rail or a wall beside the road stands (from its edge).
pub fn barrier_out(wall: bool) -> f32 {
    if wall { 0.8 } else { 1.0 }
}

fn barrier(m: &mut Mesh, run: &[Sample], side: f32, wall: bool) {
    let out = barrier_out(wall);
    let prof: &[(f32, f32)] = if wall { &[(0.0, -0.2), (0.12, 0.95), (0.3, 0.95), (0.42, -0.2)] } else { &[(0.05, 0.44), (0.0, 0.52), (0.05, 0.6), (0.0, 0.68), (0.05, 0.76)] };
    let (col, k) = if wall { ([0.72, 0.71, 0.68], mat::CONCRETE) } else { ([0.62, 0.64, 0.66], mat::METAL) };
    for w in prof.windows(2) {
        let d = Vec2::new(w[1].0 - w[0].0, w[1].1 - w[0].1).normalize();
        let base = m.v.len() as u32;
        for s in run {
            let h = s.width * 0.5 + out;
            // (facing the road)
            let n = (Vec3::Y * d.x - s.right * side * d.y).normalize();
            for p in w {
                m.push(s.at(side * h, 0.0) + s.right * side * p.0 + Vec3::Y * p.1, n, col, k, [p.1, s.s], [0.0; 2]);
            }
        }
        for i in 0..run.len() as u32 - 1 {
            let q = base + i * 2;
            m.quad(q, q + 1, q + 3, q + 2);
        }
    }
    if !wall {
        let mut next = run[0].s;
        for s in run {
            if s.s >= next {
                next += 4.0;
                let p = s.at(side * (s.width * 0.5 + out), 0.0) + s.right * side * 0.12;
                m.cuboid(p + Vec3::Y * 0.3, s.right, s.fwd, Vec3::new(0.06, 0.5, 0.05), [0.5, 0.51, 0.52], mat::METAL);
            }
        }
    }
}

/// The curve sample a junction's end is at, and the way out of the junction.
fn end_of(c: &Curve, r: &Road, e: &serde_json::Value) -> Vec<(Sample, f32)> {
    let Some(last) = c.s.len().checked_sub(1).filter(|l| *l > 0) else { return Vec::new() };
    let node = e.as_u64().or_else(|| e.as_str().and_then(|s| s.parse().ok()));
    match (e.as_str(), node) {
        (Some("start"), _) => vec![(c.s[0], 1.0)],
        (Some("end"), _) => vec![(c.s[last], -1.0)],
        // on the way: both ways out
        (_, Some(n)) if (n as usize) < r.nodes.len() => match c.nearest(r.nodes[n as usize].pos) {
            Some((i, u, _)) => vec![(c.lerp(i, u), 1.0), (c.lerp(i, u), -1.0)],
            None => Vec::new(),
        },
        _ => Vec::new(),
    }
}

/// The open space where roads meet: a level patch over their ends.
pub fn junction_mesh(j: &Junction, roads: &[Arc<Road>], curves: &[Arc<Curve>]) -> Mesh {
    let mut m = Mesh::default();
    let mut arms: Vec<(f32, [Vec3; 2])> = Vec::new();
    let mut surface = mat::ASPHALT;
    let mut wide: f32 = 0.0;
    let ends: Vec<(usize, Sample, f32)> = j.ends.iter().filter_map(|(id, e)| {
        let i = roads.iter().position(|r| r.id == *id)?;
        Some(end_of(&curves[i], &roads[i], e).into_iter().map(move |(s, d)| (i, s, d)).collect::<Vec<_>>())
    }).flatten().collect();
    for e in &ends {
        wide = wide.max(e.1.width);
        surface = surface_mat(&roads[e.0].surface);
    }
    for (i, s, d) in ends {
        // back along the road until the corner between two has room
        let c = &curves[i];
        let Some(b) = c.at(s.s + d * (wide * 0.5 + 3.0)) else { continue };
        let h = b.width * 0.5;
        let (l, r) = (b.at(-h * d, 0.03), b.at(h * d, 0.03));
        let out = b.pos - j.pos;
        arms.push((out.x.atan2(out.z), [l, r]));
    }
    if arms.len() < 2 {
        return m;
    }
    // one that slides into another needs no open space between them
    let slides = (0..arms.len()).any(|i| (0..i).any(|j| { let d = (arms[i].0 - arms[j].0).rem_euclid(std::f32::consts::TAU); d.min(std::f32::consts::TAU - d) < 0.65 }));
    if slides {
        return m;
    }
    arms.sort_by(|a, b| a.0.total_cmp(&b.0));
    // round the arms, the corners between two pulled in to a curve
    let mut ring: Vec<Vec3> = Vec::new();
    let n = arms.len();
    let centre = arms.iter().flat_map(|a| a.1).sum::<Vec3>() / (2 * n) as f32;
    for i in 0..n {
        let (a, b) = (arms[i].1, arms[(i + 1) % n].1);
        let by = |p: Vec3| (p.x - centre.x).atan2(p.z - centre.z);
        let turn = |x: f32| (x + std::f32::consts::TAU * 1.5).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
        // each arm's two points in the ring's direction
        let (a0, a1) = if turn(by(a[1]) - by(a[0])) > 0.0 { (a[0], a[1]) } else { (a[1], a[0]) };
        let b0 = if turn(by(b[1]) - by(b[0])) > 0.0 { b[0] } else { b[1] };
        ring.push(a0);
        for k in 0..7 {
            let t = k as f32 / 6.0;
            let c = (a1 + b0) * 0.5 + (centre - (a1 + b0) * 0.5) * 0.45;
            ring.push(a1 * ((1.0 - t) * (1.0 - t)) + c * (2.0 * t * (1.0 - t)) + b0 * (t * t));
        }
    }
    let mid = m.push(centre, Vec3::Y, [1.0; 3], surface, [0.0, 0.0], [99.0, 0.0]);
    let first = m.v.len() as u32;
    for p in &ring {
        m.push(*p, Vec3::Y, [1.0; 3], surface, [p.x - centre.x, p.z - centre.z], [99.0, 0.0]);
    }
    for i in 0..ring.len() as u32 {
        m.i.extend([mid, first + i, first + (i + 1) % ring.len() as u32]);
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    fn road(p: &[(f32, f32)], closed: bool) -> Road {
        let mut r = preset("two_lane").road("t");
        r.nodes = p.iter().map(|p| Node::at(Vec3::new(p.0, 0.0, p.1), 7.0)).collect();
        r.closed = closed;
        r
    }

    #[test]
    fn the_curve_runs_through_its_nodes_evenly() {
        let r = road(&[(0.0, 0.0), (100.0, 10.0), (120.0, 120.0), (0.0, 200.0)], true);
        let c = Curve::new(&r);
        for n in &r.nodes {
            let d = c.s.iter().map(|s| s.pos.distance(n.pos)).fold(f32::MAX, f32::min);
            assert!(d < 1.3, "{d}");
        }
        assert!(c.s[0].pos.distance(c.s[c.s.len() - 1].pos) < 0.05);
        assert_eq!(c.s[c.s.len() - 1].node, 3);
        for w in c.s.windows(2) {
            assert!(w[0].pos.distance(w[1].pos) < 2.6);
            assert!(w[1].s > w[0].s);
            assert!(w[0].fwd.dot(w[1].fwd) > 0.97, "no kinks");
        }
        assert!((c.at(c.len + 5.0).unwrap().s - 5.0).abs() < 0.01);
    }

    #[test]
    fn a_tight_node_is_cut() {
        let mut r = road(&[(0.0, 0.0), (0.0, 100.0), (100.0, 100.0)], false);
        r.nodes[1].tight = true;
        let c = Curve::new(&r);
        let d = c.s.iter().map(|s| s.pos.distance(r.nodes[1].pos)).fold(f32::MAX, f32::min);
        assert!((1.0..8.0).contains(&d), "{d}");
        // straight before it
        assert!(c.at(50.0).unwrap().pos.x.abs() < 0.3);
        assert!(c.len < 200.0 && c.len > 185.0);
    }

    #[test]
    fn right_and_banking() {
        let mut r = road(&[(0.0, 0.0), (0.0, 50.0)], false);
        r.nodes.iter_mut().for_each(|n| n.bank = 10.0);
        let c = Curve::new(&r);
        let s = c.at(20.0).unwrap();
        assert!(s.right.x < -0.99, "{:?}", s.right);
        assert!(s.at(3.0, 0.0).y < -0.4, "right is lower");
        let (_, _, side) = c.nearest(Vec3::new(-2.0, 0.0, 20.0)).unwrap();
        assert!((side - 2.0).abs() < 1e-3);
    }

    #[test]
    fn faces_look_up() {
        let r = road(&[(0.0, 0.0), (0.0, 50.0), (40.0, 90.0)], false);
        let m = mesh(&r, &Curve::new(&r), &|_, _| None, &|_| None, false, &Default::default());
        let mut n = 0;
        for t in m.i.chunks_exact(3) {
            let p = |i: usize| Vec3::from(m.v[t[i] as usize].p);
            let f = (p(1) - p(0)).cross(p(2) - p(0));
            if f.length() > 1e-4 && f.y.abs() > 0.5 * f.length() {
                assert!(f.y > 0.0);
                n += 1;
            }
        }
        assert!(n > 100);
    }
}
