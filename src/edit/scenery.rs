//! The scenery of the track a map is based on: its trees, barriers, stands
//! and signs, to be moved, copied and taken away.
//!
//! The loader hands over where it put everything (`keep`), the renderer the
//! shapes (`measure`). What one picks becomes a `scenery` object of the map:
//! which mesh, where it stood (`was`), where it stands now. The original is
//! left out through `removed`: "<mesh> @ x y z". A `clear_area` leaves out
//! everything in its outline. The renderer goes on drawing the track's own
//! meshes, only with those placements changed (cull.rs `rearrange`), so they
//! look as they do on the track; the builder does the same to the scenes
//! (aceconv src/map/scenery.rs, the same rules).

use super::project::{as_vec, vec, yaw_of, Object, State};
use super::things::inside;
use crate::asset::Car;
use crate::track::Collision;
use glam::{Mat4, Vec3};
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex};

/// Copies one mesh can have more than the track has of it.
pub const SPARE: usize = 24;
/// Where the spare ones wait.
pub const PARKED: f32 = -9000.0;
/// Two of one mesh nearer than this are the same one (load.rs keeps one).
const SAME: f32 = 0.16;
/// A mesh of more triangles than this is not picked by a click: the ground
/// and rows of barriers round the whole track are one mesh.
const FINE: usize = 60_000;

#[derive(Clone)]
pub struct Placed {
    /// as in the scene, with slashes
    pub path: Arc<str>,
    pub at: Mat4,
    /// one of many of its mesh, or a mesh of its own
    pub set: bool,
    /// cars hit it or drive on it
    pub surface: Option<String>,
}

struct Shape {
    lo: Vec3,
    hi: Vec3,
    /// None: too big to be picked
    tris: Option<(Vec<Vec3>, Vec<u32>)>,
}

#[derive(Default)]
pub struct Scenery {
    pub list: Vec<Placed>,
    /// by the mesh's name without folders
    shapes: HashMap<String, Shape>,
    /// the list's numbers by that name
    named: HashMap<String, Vec<usize>>,
    sorts: Arc<Vec<(String, String)>>,
}

static LOADED: Mutex<Vec<Placed>> = Mutex::new(Vec::new());

pub fn base_name(path: &str) -> String {
    let n = path.rsplit(['/', '\\']).next().unwrap_or(path).to_lowercase();
    n.strip_suffix(".mesh").map(str::to_string).unwrap_or(n)
}

/// What a mesh is, by where the game keeps it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Sort {
    Grass,
    Plant,
    Person,
    Thing,
}

pub fn sort_of(path: &str) -> Sort {
    let l = path.to_lowercase().replace('\\', "/");
    if l.contains("/vegetation/low/") || l.contains("/grass/") { Sort::Grass } else if l.contains("/vegetation/") { Sort::Plant } else if l.contains("content/characters/") { Sort::Person } else { Sort::Thing }
}

/// The loader's list of what it placed.
pub fn keep(list: impl Iterator<Item = Placed>) {
    let mut l = LOADED.lock().unwrap();
    l.clear();
    l.extend(list.filter(|p| sort_of(&p.path) != Sort::Grass && p.at.w_axis.y > PARKED + 500.0));
}

impl Scenery {
    /// The shapes of what the loader placed, before the scene goes to the GPU.
    pub fn measure(car: &Car) -> Scenery {
        let list = std::mem::take(&mut *LOADED.lock().unwrap());
        let names: HashSet<String> = list.iter().map(|p| base_name(&p.path)).collect();
        let mut shapes: HashMap<String, Shape> = HashMap::new();
        for m in &car.meshes {
            let n = base_name(&m.name);
            // (the finest level: the others' names go on after a #)
            if n.contains('#') || !names.contains(&n) || shapes.contains_key(&n) {
                continue;
            }
            let p = car.floats(m.positions);
            let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
            for q in p.chunks_exact(3) {
                let v = Vec3::new(q[0], q[1], q[2]);
                (lo, hi) = (lo.min(v), hi.max(v));
            }
            if !(lo.is_finite() && hi.is_finite() && lo.x <= hi.x) {
                continue;
            }
            let i = car.u32s(m.indices);
            let tris = (i.len() / 3 <= FINE).then(|| (p.chunks_exact(3).map(|q| Vec3::new(q[0], q[1], q[2])).collect(), i.to_vec()));
            shapes.insert(n, Shape { lo, hi, tris });
        }
        println!("edit: {} of the track's things can be changed, {} shapes, {} of them picked by a click", list.len(), shapes.len(), shapes.values().filter(|s| s.tris.is_some()).count());
        Scenery::of(list, shapes)
    }

    fn of(list: Vec<Placed>, shapes: HashMap<String, Shape>) -> Scenery {
        let mut named: HashMap<String, Vec<usize>> = HashMap::new();
        list.iter().enumerate().for_each(|(i, p)| named.entry(base_name(&p.path)).or_default().push(i));
        let sorts = Arc::new(named.iter().map(|(n, l)| (n.clone(), list[l[0]].path.to_string())).collect());
        Scenery { list, shapes, named, sorts }
    }

    fn find(&self, name: &str, was: Vec3) -> Option<&Placed> {
        self.named.get(name)?.iter().map(|i| &self.list[*i]).find(|p| p.at.w_axis.truncate().distance(was) < SAME)
    }

    fn shape(&self, i: usize) -> Option<&Shape> {
        self.shapes.get(&base_name(&self.list.get(i)?.path))
    }

    /// The box of a mesh, unturned.
    pub fn size(&self, path: &str) -> Option<(Vec3, Vec3)> {
        self.shapes.get(&base_name(path)).map(|s| (s.lo, s.hi))
    }

    /// The point a thing is held by: a placed one's own origin, the middle
    /// of the foot of a mesh made where it stands.
    fn pivot(&self, i: usize) -> Vec3 {
        let p = &self.list[i];
        let o = p.at.w_axis.truncate();
        match self.shape(i) {
            Some(s) if !p.set || (s.lo + s.hi).length() > (s.hi - s.lo).length() * 2.0 => {
                let (lo, hi) = world_box(&p.at, s.lo, s.hi);
                Vec3::new((lo.x + hi.x) * 0.5, lo.y, (lo.z + hi.z) * 0.5)
            }
            _ => o,
        }
    }

    /// The first thing a ray meets before `far`, that `gone` does not have.
    pub fn hit(&self, o: Vec3, d: Vec3, far: f32, gone: &HashSet<String>) -> Option<(usize, f32)> {
        let mut best: Option<(usize, f32)> = None;
        for (i, p) in self.list.iter().enumerate() {
            let Some(s) = self.shape(i).filter(|s| s.tris.is_some()) else { continue };
            if ground(p, s) {
                continue;
            }
            // a ball round it first
            let c = p.at.transform_point3((s.lo + s.hi) * 0.5);
            let k = p.at.x_axis.length().max(p.at.y_axis.length()).max(p.at.z_axis.length());
            let r = (s.hi - s.lo).length() * 0.5 * k;
            let along = (c - o).dot(d);
            let most = best.map_or(far, |b| b.1);
            if along < -r || along - r > most || (o + d * along).distance_squared(c) > r * r {
                continue;
            }
            let back = p.at.inverse();
            let (a, b) = (back.transform_point3(o), back.transform_vector3(d));
            let (v, t) = s.tris.as_ref().unwrap();
            if !through_box(a, b, s.lo - 0.05, s.hi + 0.05) {
                continue;
            }
            let near = t.chunks_exact(3).filter_map(|t| tri(a, b, *v.get(t[0] as usize)?, *v.get(t[1] as usize)?, *v.get(t[2] as usize)?)).fold(f32::MAX, f32::min);
            if near < most && !gone.contains(&key(&p.path, p.at.w_axis.truncate())) {
                best = Some((i, near));
            }
        }
        best
    }

    /// The object that stands for the track's `i`-th thing.
    pub fn object(&self, i: usize) -> Object {
        let p = &self.list[i];
        let f = p.at.transform_vector3(Vec3::Z);
        let yaw = if f.x.hypot(f.z) > 1e-3 { yaw_of(f) } else { 0.0 };
        let mut o = Object::new("scenery", self.pivot(i), yaw);
        o.set("mesh", p.path.replace('/', "\\"));
        o.set("was", vec(p.at.w_axis.truncate()));
        o.set("pivot", vec(o.pos));
        o.set("yaw0", super::project::num(o.yaw));
        o.set("scale", 1.0);
        if p.set {
            o.set("many", true);
        }
        o
    }

    /// Where the track has the thing an object stands for.
    fn origin(&self, o: &Object) -> Option<&Placed> {
        self.find(&base_name(o.s("mesh")), as_vec(o.x.get("was")?)?)
    }

    /// Where an object has it now.
    pub fn now(&self, o: &Object) -> Option<Mat4> {
        Some(put(o) * self.origin(o)?.at)
    }

    /// What is changed about the track: for the renderer and the collision.
    /// `mown`: outlines of the map's roads, where the track's plants go.
    pub fn changes(&self, s: &State, mown: Vec<Vec<Vec3>>) -> Changes {
        let mut c = Changes { sorts: self.sorts.clone(), ..Default::default() };
        let mut spare: HashMap<String, usize> = HashMap::new();
        let mut taken: HashSet<String> = HashSet::new();
        let gone: HashSet<&str> = s.removed.iter().map(String::as_str).collect();
        for o in s.objects.iter().filter(|o| o.kind == "scenery") {
            let Some(p) = self.origin(o) else { continue };
            let (at, was) = (put(o) * p.at, p.at.w_axis.truncate());
            let k = key(&p.path, was);
            // the first one is the thing itself, others are copies of it
            let from = if gone.contains(k.as_str()) && taken.insert(k) { was } else {
                let n = spare.entry(base_name(&p.path)).or_default();
                if *n >= SPARE || !p.set {
                    continue;
                }
                *n += 1;
                Vec3::new(0.0, PARKED - (*n - 1) as f32, 0.0)
            };
            c.list.push(Change { name: base_name(&p.path), was: from, to: Some(at), path: p.path.clone(), first: p.at, solid: p.surface.is_some() });
        }
        for r in s.removed.iter() {
            if let Some((path, was)) = unkey(r).filter(|_| !taken.contains(r)) {
                let first = self.find(&base_name(path), was);
                c.list.push(Change { name: base_name(path), was, to: None, path: path.into(), first: first.map_or(Mat4::from_translation(was), |p| p.at), solid: first.is_some_and(|p| p.surface.is_some()) });
            }
        }
        for o in s.objects.iter().filter(|o| o.kind == "clear_area") {
            let p = o.list("points");
            if p.len() < 3 {
                continue;
            }
            let a = Area { p, plants: o.b("plants", true), things: o.b("things", true), people: o.b("people", true), walls: o.b("walls", true) };
            // the meshes made where they stand: only ones wholly inside
            for (i, q) in self.list.iter().enumerate().filter(|(_, q)| !q.set && a.takes(sort_of(&q.path))) {
                let Some(s) = self.shape(i) else { continue };
                let (lo, hi) = world_box(&q.at, s.lo, s.hi);
                if a.holds(lo, hi) && !ground(q, s) {
                    c.list.push(Change { name: base_name(&q.path), was: q.at.w_axis.truncate(), to: None, path: q.path.clone(), first: q.at, solid: q.surface.is_some() });
                }
            }
            c.areas.push(a);
        }
        c.areas.extend(mown.into_iter().map(|p| Area { p, plants: true, things: false, people: false, walls: false }));
        c
    }

    /// The base track's collision with the changes in it.
    pub fn solid(&self, base: &Collision, c: &Changes) -> Collision {
        let mut out = base.clone();
        // ---- walls: what went or moved, and what an area opens
        let gone: Vec<(String, Vec3, Vec3)> = c.list.iter().filter_map(|x| { let s = self.shapes.get(&x.name)?; let (lo, hi) = world_box(&x.first, s.lo, s.hi); (x.was.y > PARKED + 500.0).then(|| (x.name.clone(), lo - 0.3, hi + 0.3)) }).collect();
        let open: Vec<&Area> = c.areas.iter().filter(|a| a.walls).collect();
        let (mut walls, mut src, mut surf) = (Vec::new(), Vec::new(), Vec::new());
        for (i, w) in base.walls.iter().enumerate() {
            let from = base.wall_src.get(i).cloned().unwrap_or_else(|| "".into());
            let of = base.wall_surf.get(i).copied().unwrap_or(u16::MAX);
            let mid = Vec3::new((w[0] + w[2]) * 0.5, (w[4] + w[5]) * 0.5, (w[1] + w[3]) * 0.5);
            let name = base_name(&from);
            if gone.iter().any(|g| g.0 == name && mid.cmpge(g.1).all() && mid.cmple(g.2).all()) {
                continue;
            }
            let (a, b) = (Vec3::new(w[0], 0.0, w[1]), Vec3::new(w[2], 0.0, w[3]));
            let near = open.iter().any(|o| { let (lo, hi) = o.bounds(); a.x.min(b.x) <= hi.x && a.x.max(b.x) >= lo.x && a.z.min(b.z) <= hi.z && a.z.max(b.z) >= lo.z });
            let mut take = |p: Vec3, q: Vec3| { walls.push([p.x, p.z, q.x, q.z, w[4], w[5]]); src.push(from.clone()); surf.push(of); };
            if !near {
                take(a, b);
                continue;
            }
            // (in pieces of half a metre: the ones outside stay)
            let n = (a.distance(b) / 0.5).ceil().max(1.0) as usize;
            let mut start: Option<usize> = None;
            for k in 0..=n {
                let out = k < n && { let m = a.lerp(b, (k as f32 + 0.5) / n as f32); !open.iter().any(|o| inside(&o.p, m.x, m.z)) };
                match (out, start) {
                    (true, None) => start = Some(k),
                    (false, Some(f)) => { take(a.lerp(b, f as f32 / n as f32), a.lerp(b, k as f32 / n as f32)); start = None; }
                    _ => {}
                }
            }
        }
        // what was moved or copied is hit where it is now: by its box
        for x in c.list.iter().filter(|x| x.solid) {
            let (Some(at), Some(s)) = (x.to, self.shapes.get(&x.name)) else { continue };
            let (y0, y1) = { let (a, b) = world_box(&at, s.lo, s.hi); (a.y, b.y) };
            let q = [(s.lo.x, s.lo.z), (s.hi.x, s.lo.z), (s.hi.x, s.hi.z), (s.lo.x, s.hi.z)].map(|(px, pz)| at.transform_point3(Vec3::new(px, s.lo.y, pz)));
            for k in 0..4 {
                let (a, b) = (q[k], q[(k + 1) % 4]);
                walls.push([a.x, a.z, b.x, b.z, y0, y1]);
                src.push(x.path.clone());
                surf.push(u16::MAX);
            }
        }
        (out.walls, out.wall_src, out.wall_surf) = (walls.into(), src.into(), surf);
        // ---- triangles of what stood there: upright ones, or over the ground
        if !gone.is_empty() || !open.is_empty() {
            let v = |i: u32| Vec3::from(base.verts[i as usize]);
            let keep: Vec<bool> = base.tris.iter().map(|t| {
                let (a, b, c) = (v(t[0]), v(t[1]), v(t[2]));
                let m = (a + b + c) / 3.0;
                let flat = (b - a).cross(c - a).normalize_or(Vec3::Y).y.abs() > 0.7;
                let at = |lo: Vec3, hi: Vec3| m.cmpge(lo).all() && m.cmple(hi).all();
                let stood = gone.iter().any(|g| at(g.1, g.2) && !(flat && m.y < g.1.y + 0.9));
                let opened = !flat && open.iter().any(|o| inside(&o.p, m.x, m.z));
                !(stood || opened)
            }).collect();
            if keep.iter().any(|k| !k) {
                out.tris = base.tris.iter().zip(&keep).filter(|x| *x.1).map(|x| *x.0).collect::<Vec<_>>().into();
                out.tri_surf = base.tri_surf.iter().zip(&keep).filter(|x| *x.1).map(|x| *x.0).collect::<Vec<_>>().into();
            }
        }
        out
    }
}

/// A flat mesh, or one cars drive on: it stays, whatever is cleared.
fn ground(p: &Placed, s: &Shape) -> bool {
    if p.set {
        return false;
    }
    let l = p.surface.as_deref().unwrap_or("").to_lowercase();
    let drivable = !l.is_empty() && !["wall", "poly", "plastic", "barrier", "fence", "guard"].iter().any(|w| l.contains(w));
    let d = s.hi - s.lo;
    drivable || d.y < 0.4 || d.x.max(d.z) > 1500.0
}

#[derive(Clone, Debug)]
pub struct Change {
    pub name: String,
    pub path: Arc<str>,
    pub was: Vec3,
    /// None: it is gone
    pub to: Option<Mat4>,
    /// where the track has it (a copy: what it is a copy of)
    pub first: Mat4,
    pub solid: bool,
}

/// The outlines of a road, 40 m each (the builder's src/map/over.rs `mown`).
pub fn mown(c: &super::roads::Curve) -> Vec<Vec<Vec3>> {
    let (mut out, mut from, n) = (Vec::new(), 0, c.s.len());
    while from + 1 < n {
        let mut to = from + 1;
        while to + 1 < n && c.s[to].s - c.s[from].s < 40.0 {
            to += 1;
        }
        let edge = |k: usize, sg: f32| c.s[k].pos + c.s[k].right * sg * (c.s[k].width * 0.5 + 0.4);
        out.push((from..=to).map(|k| edge(k, -1.0)).chain((from..=to).rev().map(|k| edge(k, 1.0))).collect());
        from = to;
    }
    out
}

#[derive(Clone, Debug, PartialEq)]
pub struct Area {
    pub p: Vec<Vec3>,
    pub plants: bool,
    pub things: bool,
    pub people: bool,
    pub walls: bool,
}

impl Area {
    pub fn takes(&self, s: Sort) -> bool {
        match s { Sort::Grass | Sort::Plant => self.plants, Sort::Person => self.people, Sort::Thing => self.things }
    }
    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.p.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(*v), b.max(*v)))
    }
    fn holds(&self, lo: Vec3, hi: Vec3) -> bool {
        [(lo.x, lo.z), (hi.x, lo.z), (hi.x, hi.z), (lo.x, hi.z)].iter().all(|(x, z)| inside(&self.p, *x, *z))
    }
}

#[derive(Clone, Debug, Default)]
pub struct Changes {
    /// what the meshes with many places are: name, path
    pub sorts: Arc<Vec<(String, String)>>,
    pub list: Vec<Change>,
    pub areas: Vec<Area>,
}

/// From where the track has a thing to where the object has it.
fn put(o: &Object) -> Mat4 {
    let pivot = o.x.get("pivot").and_then(as_vec).unwrap_or(o.pos);
    let k = o.f("scale", 1.0).clamp(0.05, 20.0);
    Mat4::from_translation(o.pos) * Mat4::from_rotation_y((o.yaw - o.f("yaw0", o.yaw)).to_radians()) * Mat4::from_scale(Vec3::splat(k)) * Mat4::from_translation(-pivot)
}

/// How `removed` names one of the track's things.
pub fn key(path: &str, at: Vec3) -> String {
    format!("{} @ {:.2} {:.2} {:.2}", path.replace('/', "\\"), at.x + 0.0, at.y + 0.0, at.z + 0.0)
}

pub fn unkey(s: &str) -> Option<(&str, Vec3)> {
    let (p, at) = s.split_once(" @ ")?;
    let v: Vec<f32> = at.split(' ').filter_map(|x| x.parse().ok()).collect();
    (v.len() == 3).then(|| (p, Vec3::new(v[0], v[1], v[2])))
}

/// "tyre_wall_02_red_a" as something to read.
pub fn title(mesh: &str) -> String {
    // (TyreBarriers5 is three words)
    let stem = mesh.rsplit(['/', '\\']).next().unwrap_or(mesh);
    let mut n = String::new();
    for c in stem.strip_suffix(".mesh").unwrap_or(stem).chars() {
        let p = n.chars().last();
        if p.is_some_and(|p| (p.is_lowercase() && c.is_uppercase()) || (p.is_alphabetic() && p.is_lowercase() && c.is_ascii_digit())) {
            n.push(' ');
        }
        n.extend(c.to_lowercase());
    }
    let w: Vec<&str> = n.split(['_', ' ']).filter(|w| !w.is_empty() && !(w.len() == 1 && w.bytes().all(|b| b.is_ascii_alphabetic())) && !matches!(*w, "lod" | "lod0" | "mesh" | "geo" | "prop" | "sm")).collect();
    let t = if w.is_empty() { n.clone() } else { w.join(" ") };
    let mut c = t.chars();
    c.next().map_or(t.clone(), |f| f.to_uppercase().chain(c).collect())
}

pub fn world_box(at: &Mat4, lo: Vec3, hi: Vec3) -> (Vec3, Vec3) {
    (0..8).map(|k| at.transform_point3(Vec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z })))
        .fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(v), b.max(v)))
}

fn through_box(o: Vec3, d: Vec3, lo: Vec3, hi: Vec3) -> bool {
    let (mut a, mut b) = (0.0f32, f32::MAX);
    for k in 0..3 {
        if d[k].abs() < 1e-9 {
            if o[k] < lo[k] || o[k] > hi[k] {
                return false;
            }
            continue;
        }
        let (p, q) = ((lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]);
        (a, b) = (a.max(p.min(q)), b.min(p.max(q)));
    }
    a <= b
}

fn tri(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f32> {
    let (e, f) = (b - a, c - a);
    let p = d.cross(f);
    let det = e.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = o - a;
    let u = s.dot(p) / det;
    let q = s.cross(e);
    let v = d.dot(q) / det;
    let t = f.dot(q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.05).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(k: f32) -> Shape {
        let v: Vec<Vec3> = (0..8).map(|i| Vec3::new((i & 1) as f32 - 0.5, (i >> 1 & 1) as f32, (i >> 2 & 1) as f32 - 0.5) * k).collect();
        let i = [0, 1, 3, 0, 3, 2, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 0, 2, 6, 0, 6, 4, 1, 3, 7, 1, 7, 5].map(|x| x as u32).to_vec();
        Shape { lo: Vec3::new(-0.5, 0.0, -0.5) * k, hi: Vec3::new(0.5, 1.0, 0.5) * k, tris: Some((v, i)) }
    }

    fn some() -> Scenery {
        let p = |n: &str, x: f32, z: f32, set: bool| Placed { path: format!("content/tracks/t/{n}.mesh").into(), at: Mat4::from_translation(Vec3::new(x, 1.0, z)) * Mat4::from_rotation_y(0.5), set, surface: Some("WALL".into()) };
        Scenery::of(vec![p("tyre", 0.0, 0.0, true), p("tyre", 10.0, 0.0, true), p("hut", 0.0, 20.0, false)], [("tyre".to_string(), cube(2.0)), ("hut".to_string(), cube(4.0))].into())
    }

    #[test]
    fn a_thing_is_picked_moved_copied_and_taken_away() {
        let c = some();
        let none = HashSet::new();
        let down = |x: f32, z: f32| c.hit(Vec3::new(x, 50.0, z), Vec3::NEG_Y, 1e6, &none).map(|h| h.0);
        assert_eq!((down(0.1, 0.1), down(10.1, 0.1), down(5.0, 0.0), down(0.0, 20.5)), (Some(0), Some(1), None, Some(2)));
        let mut s = State::blank("m", "M", Some("t"));
        let o = c.object(1);
        // untouched it stands where it stood
        assert!(c.now(&o).unwrap().abs_diff_eq(c.list[1].at, 1e-3));
        let k = key(&c.list[1].path, Vec3::new(10.0, 1.0, 0.0));
        assert_eq!(unkey(&k).unwrap(), ("content\\tracks\\t\\tyre.mesh", Vec3::new(10.0, 1.0, 0.0)));
        let mut o2 = o.clone();
        (o2.pos.x, o2.yaw) = (30.0, o.yaw + 90.0);
        s.add(o2.clone());
        Arc::make_mut(&mut s.removed).push(k.clone());
        let l = c.changes(&s, Vec::new()).list;
        assert_eq!(l.len(), 1);
        assert!(l[0].was.distance(Vec3::new(10.0, 1.0, 0.0)) < 0.01 && l[0].to.unwrap().w_axis.truncate().distance(Vec3::new(30.0, 1.0, 0.0)) < 0.01);
        // once more: a spare one
        o2.pos.x = 40.0;
        s.add(o2);
        let l = c.changes(&s, Vec::new()).list;
        assert!(l.len() == 2 && l[1].was.y <= PARKED);
        // only taken away
        s.objects = Arc::new(Vec::new());
        let l = c.changes(&s, Vec::new()).list;
        assert!(l.len() == 1 && l[0].to.is_none());
        assert!(c.hit(Vec3::new(10.1, 50.0, 0.1), Vec3::NEG_Y, 1e6, &[k].into()).is_none());
    }

    #[test]
    fn an_area_is_cleared_and_its_walls_opened() {
        let c = some();
        let mut s = State::blank("m", "M", Some("t"));
        let mut o = Object::new("clear_area", Vec3::ZERO, 0.0);
        o.set_list("points", &[Vec3::new(-4.0, 0.0, 14.0), Vec3::new(4.0, 0.0, 14.0), Vec3::new(4.0, 0.0, 26.0), Vec3::new(-4.0, 0.0, 26.0)]);
        s.add(o);
        let ch = c.changes(&s, Vec::new());
        assert!(ch.list.len() == 1 && ch.list[0].name == "hut" && ch.areas.len() == 1);
        let mut b = Collision::default();
        // a wall through the area and one beside it
        b.walls = vec![[-20.0, 20.0, 20.0, 20.0, 0.0, 1.0], [-20.0, 40.0, 20.0, 40.0, 0.0, 1.0]].into();
        b.wall_src = vec!["a".into(), "b".into()].into();
        b.wall_surf = vec![0, 0];
        let w = c.solid(&b, &ch);
        assert_eq!(w.walls.len(), 3);
        assert!(w.walls[0][2] <= -3.4 && w.walls[1][0] >= 3.4 && w.wall_src.len() == 3 && w.wall_surf.len() == 3);
    }

    #[test]
    fn names_to_read() {
        assert_eq!(title("content\\tracks\\t\\tyre_wall_02_a.mesh"), "Tyre wall 02");
        assert_eq!(title("content/tracks/t/TyreBarriers5.mesh"), "Tyre barriers 5");
        assert_eq!(title("x"), "X");
        assert_eq!(sort_of("content\\tracks\\common_assets\\meshes\\vegetation\\low\\grass.mesh"), Sort::Grass);
        assert_eq!(sort_of("content\\characters\\a.mesh"), Sort::Person);
    }
}
