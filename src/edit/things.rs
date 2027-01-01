//! What stands on the map as drawn: each placed thing as one or many
//! shapes (a row of fences, a wood), made again only when it changed.

use super::kinds::{self, Shape};
use super::library::{place, Asset, Library};
use super::project::{dir_of, yaw_of, Object};
use crate::track::TrackLight;
use super::world::{On, World};
use glam::{Mat4, Vec3};
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, PartialOrd, Ord)]
pub enum Body {
    /// the library's n-th
    Asset(u32),
    Car,
    Camera,
    Person,
    Bulb,
    /// one of the game's people, animals or parked cars (figures.rs)
    Figure(u16),
}

#[derive(Clone, Copy, Debug)]
pub struct Item {
    pub body: Body,
    pub at: Mat4,
    /// the colour mixed in, and how much of it
    pub tint: [f32; 4],
}

/// The most shapes one area or row makes.
pub const MOST: usize = 30_000;

fn rnd(seed: &mut u32) -> f32 {
    *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
    let x = *seed ^ (*seed >> 15);
    (x.wrapping_mul(0x2C1B_3C6D) >> 8) as f32 / (1u32 << 24) as f32
}

/// Is (x, z) inside the outline?
pub fn inside(p: &[Vec3], x: f32, z: f32) -> bool {
    let mut c = false;
    let mut j = p.len().wrapping_sub(1);
    for i in 0..p.len() {
        let (a, b) = (p[i], p[j]);
        if (a.z > z) != (b.z > z) && x < (b.x - a.x) * (z - a.z) / (b.z - a.z) + a.x {
            c = !c;
        }
        j = i;
    }
    c
}

pub fn area(p: &[Vec3]) -> f32 {
    (0..p.len()).map(|i| {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        a.x * b.z - b.x * a.z
    }).sum::<f32>().abs() * 0.5
}

/// Spots strewn over an outline: `per` on 100 m2, on the ground, not on a
/// road. With each a number 0..1 of its own.
pub fn strewn(o: &Object, w: &World) -> Vec<(Vec3, f32, f32)> {
    let p = o.list("points");
    if p.len() < 3 {
        return Vec::new();
    }
    let per = o.f("per_100m2", 1.0).clamp(0.001, 1000.0);
    let want = (area(&p) * per / 100.0).round().min(MOST as f32) as usize;
    if want == 0 {
        return Vec::new();
    }
    // one a square of a grid, moved about in it: even, but no rows
    let step = (area(&p) / want as f32).sqrt().max(0.2);
    let (lo, hi) = p.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
    let mut seed = (o.f("seed", 1.0) as u32).wrapping_mul(7919).wrapping_add(17);
    let mut out = Vec::new();
    let mut z = lo.z;
    while z < hi.z + step {
        let mut x = lo.x;
        while x < hi.x + step {
            let (a, b, c, t) = (rnd(&mut seed), rnd(&mut seed), rnd(&mut seed), rnd(&mut seed));
            let (px, pz) = (x + (a - 0.5) * step * 0.9, z + (b - 0.5) * step * 0.9);
            if inside(&p, px, pz) && out.len() < MOST {
                match w.probe(px, pz, hi.y + 200.0) {
                    Some(h) if matches!(h.on, On::Road(..)) => {}
                    Some(h) => out.push((h.p, c, t)),
                    None => out.push((Vec3::new(px, o.pos.y, pz), c, t)),
                }
            }
            x += step;
        }
        z += step;
    }
    out
}

/// A fixed stream of numbers (the builder's src/map/v.rs Rng).
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ 0x5851_f42d_4c95_7f2d)
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn f(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }

    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.f()
    }
}

/// The plants (or whatever it is of) of a wood, each where the builder will
/// have it (its src/map/props.rs `scatter`: the same squares, the same dice).
fn wood(o: &Object, ids: &[u32], lib: &Library, w: &World) -> Vec<(Mat4, u32)> {
    let poly = o.list("points");
    if poly.len() < 3 || ids.is_empty() {
        return Vec::new();
    }
    // (how far each keeps from a road)
    let room: Vec<f32> = ids.iter().map(|i| { let a = &lib.assets[*i as usize]; let wide = a.hi.x - a.lo.x; if a.group == "Plants" { wide.max(0.5) * 0.28 } else { wide * 0.5 } }).collect();
    let (lo, hi) = poly.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), v| (a.min(*v), b.max(*v)));
    let per = o.f("per_100m2", 1.0).clamp(0.001, 100.0);
    let mut side = (100.0 / per).sqrt();
    while ((hi.x - lo.x) / side) * ((hi.z - lo.z) / side) > 4.0e6 {
        side *= 1.3;
    }
    let most = room.iter().fold(0.0f32, |a, b| a.max(*b)) + 1.8;
    // (the stretches of road that come near it: from, to, half as wide)
    let near: Vec<(glam::Vec2, glam::Vec2, f32)> = w.curves.iter().flat_map(|c| c.s.windows(2)).filter(|s| {
        let r = s[0].width * 0.5 + most + s[0].pos.distance(s[1].pos);
        let p = s[0].pos;
        p.x > lo.x - r && p.x < hi.x + r && p.z > lo.z - r && p.z < hi.z + r
    }).map(|s| (glam::Vec2::new(s[0].pos.x, s[0].pos.z), glam::Vec2::new(s[1].pos.x, s[1].pos.z), s[0].width.max(s[1].width) * 0.5)).collect();
    let clear = |x: f32, z: f32| {
        // (nothing grows in the water)
        let wet = w.water.as_ref().map_or(f32::MAX, |w| 0.8 - w.depth(x, z));
        let q = glam::Vec2::new(x, z);
        near.iter().map(|(a, b, half)| { let d = *b - *a; q.distance(*a + d * ((q - *a).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0)) - half }).fold(wet, f32::min)
    };
    let seed = o.f("seed", 1.0) as u64 ^ super::figures::fnv(&o.id);
    let (nx, nz) = (((hi.x - lo.x) / side).ceil() as usize, ((hi.z - lo.z) / side).ceil() as usize);
    let mut out = Vec::new();
    for j in 0..nz {
        for i in 0..nx {
            let mut r = Rng::new(seed ^ (((j as u64) << 32 | i as u64) + 1).wrapping_mul(0xd6e8_feb8_6659_fd93));
            let (x, z) = (lo.x + (i as f32 + r.f()) * side, lo.z + (j as f32 + r.f()) * side);
            let (k, yaw, size) = ((r.next() % ids.len() as u64) as usize, r.range(0.0, 360.0), r.range(0.78, 1.22));
            let tall = r.range(0.92, 1.1);
            if out.len() >= MOST || !inside(&poly, x, z) || clear(x, z) < 1.8 + room[k] {
                continue;
            }
            let p = match w.probe(x, z, hi.y + 200.0) {
                Some(h) if matches!(h.on, On::Road(..)) || h.n.y < 0.6 => continue,
                Some(h) => h.p,
                None => Vec3::new(x, o.pos.y, z),
            };
            out.push((place(p - Vec3::Y * 0.04, yaw, 0.0, 0.0, size) * Mat4::from_scale(Vec3::new(1.0, tall, 1.0)), ids[k]));
        }
    }
    out
}

/// A row's pieces as the builder sets them. A chain: whole pieces end to end,
/// stretched to end on the last point (where, the way it goes, how much
/// longer); other things: from the first point on, `step` metres apart.
pub fn row(p: &[Vec3], step: f32, chain: bool) -> Vec<(Vec3, Vec3, f32)> {
    let mut l: Vec<Vec3> = Vec::new();
    for q in p {
        if l.last().map_or(true, |a| super::ops::flat(*a, *q) > 0.05) {
            l.push(*q);
        }
    }
    if l.len() < 2 {
        return Vec::new();
    }
    let mut cum = vec![0.0f32];
    for w in l.windows(2) {
        cum.push(cum[cum.len() - 1] + super::ops::flat(w[0], w[1]));
    }
    let total = cum[cum.len() - 1];
    let step = step.max(0.2);
    let at = |d: f32| {
        let i = cum.partition_point(|x| *x <= d).clamp(1, l.len() - 1) - 1;
        l[i].lerp(l[i + 1], ((d - cum[i]) / (cum[i + 1] - cum[i]).max(1e-6)).clamp(0.0, 1.0))
    };
    if chain {
        let n = ((total / step).round().max(1.0) as usize).min(MOST);
        return (0..n).map(|i| {
            let (a, b) = (at(total * i as f32 / n as f32), at(total * (i + 1) as f32 / n as f32));
            ((a + b) * 0.5, (b - a).normalize_or(Vec3::Z), a.distance(b) / step * 1.004)
        }).collect();
    }
    (0..((total / step).floor() as usize + 1).min(MOST)).map(|i| {
        let d = (i as f32 * step).min(total);
        (at(d), (at((d + 0.5).min(total)) - at((d - 0.5).max(0.0))).normalize_or(Vec3::Z), 1.0)
    }).collect()
}

/// How far apart a row of `a` stands, `spacing` as set on it.
pub fn row_step(a: &Asset, spacing: f32) -> f32 {
    if a.chain { a.spacing.max(0.2) } else if spacing > 0.2 { spacing } else if a.spacing > 0.0 { a.spacing } else { 10.0 }
}

/// The library shapes a thing is made of.
fn library_items(o: &Object, lib: &Library, w: &World) -> Vec<(Mat4, u32)> {
    let find = |id: &str| lib.get(id).map(|(i, _)| i as u32);
    match o.kind.as_str() {
        "prop" => find(o.s("asset")).map(|i| (super::library::place_sized(o.pos, o.yaw, o.f("pitch", 0.0), o.f("roll", 0.0), o.size()), i)).into_iter().collect(),
        "line_of_props" => {
            let Some((i, a)) = lib.get(o.s("asset")) else { return Vec::new() };
            let down = |p: Vec3| w.probe(p.x, p.z, p.y + 1.5).filter(|h| p.y - h.p.y < 1.5).map_or(p, |h| h.p);
            let p: Vec<Vec3> = o.list("points");
            let step = row_step(a, o.f("spacing", 0.0));
            row(&p, step, a.chain).into_iter().map(|(p, d, k)| {
                if a.chain {
                    // each piece from ground to ground
                    let half = Vec3::new(d.x, 0.0, d.z).normalize_or(Vec3::Z) * step * k * 0.5;
                    let (q, r) = (down(p - half), down(p + half));
                    let f = (r - q).normalize_or(d);
                    let x = Vec3::Y.cross(f).normalize_or(Vec3::X);
                    let m = Mat4::from_cols(x.extend(0.0), f.cross(x).extend(0.0), (f * k).extend(0.0), ((q + r) * 0.5).extend(1.0));
                    return (m, i as u32);
                }
                (place(down(p), yaw_of(d) + 90.0, 0.0, 0.0, 1.0), i as u32)
            }).collect()
        }
        "scatter" => {
            let ids: Vec<u32> = o.x.get("assets").and_then(|v| v.as_array()).map_or(Vec::new(), |a| a.iter().filter_map(|v| find(v.as_str()?)).collect());
            wood(o, &ids, lib, w)
        }
        _ => Vec::new(),
    }
}

/// Every library shape on the map, for what a car hits.
pub fn placed(objects: &[Arc<Object>], lib: &Library, w: &World) -> Vec<(Mat4, Option<Arc<Asset>>)> {
    let mut out = Vec::new();
    for o in objects {
        if o.kind == "scatter" || o.b("solid", true) {
            out.extend(library_items(o, lib, w).into_iter().map(|(m, i)| (m, lib.assets.get(i as usize).cloned())));
        }
    }
    out
}

/// Everything drawn of a thing.
pub fn items(o: &Object, lib: &Library, w: &World) -> Vec<Item> {
    let k = kinds::kind(&o.kind);
    let c = super::mesh::rgb(k.colour);
    let tint = |a: f32| [c[0], c[1], c[2], a];
    match k.shape {
        Shape::Car if o.kind == "freeroam_place" => {
            let spots = o.x.get("spots").and_then(|v| v.as_array());
            let mut v: Vec<Item> = spots.into_iter().flatten().filter_map(|s| {
                let p = super::project::as_vec(s)?;
                let y = s.get(3).and_then(|y| y.as_f64()).map_or(o.yaw, |y| y as f32);
                Some(Item { body: Body::Car, at: place(p, y, 0.0, 0.0, 1.0), tint: tint(0.85) })
            }).collect();
            if v.is_empty() {
                v.push(Item { body: Body::Car, at: place(o.pos, o.yaw, 0.0, 0.0, 1.0), tint: tint(0.85) });
            }
            v
        }
        Shape::Car if o.kind == "parked_car" => vec![Item { body: Body::Figure(super::figures::car(o)), at: on_slope(o, w), tint: [1.0, 1.0, 1.0, 0.0] }],
        Shape::Car => vec![Item { body: Body::Car, at: on_slope(o, w) * Mat4::from_scale({ let (l, h) = kinds::model_size(o.s("model")); Vec3::new(if l > 1.1 { 1.12 } else { 1.0 }, h, l) }), tint: tint(if o.kind == "parked_car" { 0.6 } else { 0.85 }) }],
        Shape::Camera => vec![Item { body: Body::Camera, at: camera_at(o.pos, target(o, w)), tint: tint(0.7) }],
        Shape::Point if o.kind == "person" => vec![super::figures::person(o)],
        Shape::Point if o.kind == "figure" => vec![super::figures::figure(o)],
        Shape::Point if o.kind == "light" => {
            let l = o.list3("color").unwrap_or([1.0, 0.85, 0.6]);
            vec![Item { body: Body::Bulb, at: place(o.pos, o.yaw, 0.0, 0.0, 1.0), tint: [l[0], l[1], l[2], 1.0] }]
        }
        _ if o.kind == "crowd" => super::figures::crowd(o, w),
        _ if matches!(o.kind.as_str(), "herd" | "walkway") => super::figures::spread(o, w).iter().filter(|q| q.kind != "sound").map(|q| if q.kind == "person" { super::figures::person(q) } else { super::figures::figure(q) }).collect(),
        _ => library_items(o, lib, w).into_iter().map(|(at, i)| Item { body: Body::Asset(i), at, tint: [1.0, 1.0, 1.0, 0.0] }).collect(),
    }
}

/// A car standing on the ground as it lies there.
fn on_slope(o: &Object, w: &World) -> Mat4 {
    let n = w.probe(o.pos.x, o.pos.z, o.pos.y + 1.0).filter(|h| (h.p.y - o.pos.y).abs() < 1.0).map_or(Vec3::Y, |h| h.n);
    let f = dir_of(o.yaw);
    let f = (f - n * f.dot(n)).normalize_or(Vec3::Z);
    Mat4::from_cols(n.cross(f).normalize_or(Vec3::X).extend(0.0), n.extend(0.0), f.extend(0.0), o.pos.extend(1.0))
}

/// Where a TV camera looks: its target, else the road it films, else ahead.
pub fn target(o: &Object, w: &World) -> Vec3 {
    if let Some(p) = o.v("target") {
        return p;
    }
    match w.along(o.pos, 160.0) {
        Some(s) => s.pos + Vec3::Y * 0.6,
        None => o.pos + dir_of(o.yaw) * 20.0 - Vec3::Y * 2.0,
    }
}

pub fn camera_at(eye: Vec3, look: Vec3) -> Mat4 {
    let f = (look - eye).normalize_or(Vec3::Z);
    let r = Vec3::Y.cross(f).normalize_or(Vec3::X);
    Mat4::from_cols(r.extend(0.0), f.cross(r).extend(0.0), f.extend(0.0), eye.extend(1.0))
}

impl Object {
    pub fn list3(&self, k: &str) -> Option<[f32; 3]> {
        self.x.get(k).and_then(super::project::as_vec).map(|v| v.to_array())
    }
}

/// The items of every thing, kept until the thing (or the ground) changes.
#[derive(Default, Clone)]
pub struct Things {
    have: HashMap<String, (Arc<Object>, u64, Arc<Vec<Item>>)>,
}

/// The lamps in the builder's shapes that shine: where in it, the way down
/// (z), colour, reach, cone, lumens (its library.rs).
fn shines(id: &str) -> Vec<(Vec3, Vec3, [f32; 3], f32, f32, f32)> {
    let down = Vec3::NEG_Y;
    match id {
        "lamp" => vec![(Vec3::new(0.0, 8.6, 1.85), down, [1.0, 0.82, 0.58], 24.0, 125.0, 8000.0)],
        "lamp_double" => [1.85, -1.85].map(|z| (Vec3::new(0.0, 8.6, z), down, [1.0, 0.82, 0.58], 24.0, 125.0, 8000.0)).to_vec(),
        "floodlight" => vec![(Vec3::new(0.0, 20.0, 0.4), Vec3::new(0.0, -0.75, 0.66), [1.0, 0.97, 0.9], 75.0, 100.0, 60000.0)],
        "garage" => vec![(Vec3::new(0.0, 3.9, 0.0), down, [1.0, 0.96, 0.88], 9.0, 130.0, 2500.0)],
        "pit_building" => (0..5).map(|k| (Vec3::new(-12.0 + 6.0 * k as f32, 3.9, 0.0), down, [1.0, 0.96, 0.88], 9.0, 130.0, 2500.0)).collect(),
        "petrol_station" => [-4.0, 4.0].map(|x| (Vec3::new(x, 4.6, 0.0), down, [1.0, 0.98, 0.93], 14.0, 140.0, 6000.0)).to_vec(),
        "tunnel" => [-3.0, 3.0].map(|z| (Vec3::new(0.0, 5.9, z), down, [1.0, 0.9, 0.72], 12.0, 150.0, 4000.0)).to_vec(),
        _ => Vec::new(),
    }
}

/// A lamp as bright and wide as the builder makes it.
fn shine(pos: Vec3, dir: Vec3, color: [f32; 3], reach: f32, cone: f32, lumens: f32, by_day: bool) -> TrackLight {
    let outer = (cone.min(160.0) * 0.5).clamp(5.0, 80.0);
    let base = if reach < 40.0 { 5.0 } else if reach < 80.0 { 75.0 } else { 150.0 };
    TrackLight {
        pos: pos.to_array(), dir: dir.normalize_or(Vec3::NEG_Y).to_array(), color, radius: reach,
        intensity: base * (lumens / 8000.0).clamp(0.02, 60.0).sqrt().clamp(0.3, 3.0),
        inner: (outer * 0.55).max(1.0), outer, falloff: 2.0, spot: cone < 300.0, always_on: by_day, gloss: 1.0, casts: crate::lampshadow::Casts::No,
    }
}

impl Things {
    /// Everything on the map that shines at night.
    pub fn lamps(&self, objects: &[Arc<Object>], lib: &Library, w: &World) -> Vec<TrackLight> {
        // (a tunnel's shine by day as well)
        let mut out: Vec<TrackLight> = w.curves.iter().zip(&w.spans).flat_map(|(c, s)| super::spans::lamps(c, s)).map(|p| shine(p, Vec3::NEG_Y, [1.0, 0.9, 0.72], 12.0, 150.0, 4000.0, true)).collect();
        for o in objects {
            if o.kind == "light" {
                let dir = match o.v("look") {
                    Some(l) => l - o.pos,
                    None => {
                        let p = o.f("pitch", 90.0).to_radians();
                        dir_of(o.yaw) * p.cos() - Vec3::Y * p.sin()
                    }
                };
                out.push(shine(o.pos, dir, o.list3("color").unwrap_or([1.0, 0.93, 0.82]), o.f("radius", 20.0).clamp(1.0, 400.0), o.f("cone", 360.0), o.f("lumens", 8000.0), !o.b("night_only", true)));
                continue;
            }
            for i in self.of(&o.id) {
                let Body::Asset(a) = i.body else { break };
                for (at, dir, c, reach, cone, lm) in lib.assets.get(a as usize).map_or(Vec::new(), |a| shines(&a.id)) {
                    out.push(shine(i.at.transform_point3(at), i.at.transform_vector3(dir), c, reach, cone, lm, false));
                }
            }
        }
        out
    }

    /// (id, its items) for every thing; true when any was made anew.
    pub fn sync(&mut self, objects: &[Arc<Object>], lib: &Library, w: &World) -> bool {
        let mut changed = self.have.len() != objects.len();
        for o in objects {
            let old = self.have.get(&o.id);
            if old.is_some_and(|h| Arc::ptr_eq(&h.0, o) && h.1 == w.rev) {
                continue;
            }
            // the ground changed, but not where this is
            if let Some(h) = self.have.get_mut(&o.id).filter(|h| Arc::ptr_eq(&h.0, o)) {
                let mut p = o.points();
                p.push(o.pos);
                let far = glam::Vec2::splat(if o.kind == "tv_camera" { 170.0 } else { 6.0 });
                let (lo, hi) = p.iter().fold((glam::Vec2::splat(f32::MAX), glam::Vec2::splat(f32::MIN)), |(a, b), p| (a.min(glam::Vec2::new(p.x, p.z)), b.max(glam::Vec2::new(p.x, p.z))));
                if !w.changed(h.1, lo - far, hi + far) {
                    h.1 = w.rev;
                    continue;
                }
            }
            changed = true;
            let v = Arc::new(items(o, lib, w));
            self.have.insert(o.id.clone(), (o.clone(), w.rev, v));
        }
        if self.have.len() != objects.len() {
            let ids: std::collections::HashSet<&str> = objects.iter().map(|o| o.id.as_str()).collect();
            self.have.retain(|k, _| ids.contains(k.as_str()));
        }
        changed
    }

    pub fn of(&self, id: &str) -> &[Item] {
        self.have.get(id).map_or(&[], |h| h.2.as_slice())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::project::right_of;

    #[test]
    fn a_wood_fills_its_outline() {
        let mut o = kinds::make("scatter", Vec3::ZERO, 0.0);
        let p = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 0.0), Vec3::new(100.0, 0.0, 50.0), Vec3::new(0.0, 0.0, 50.0)];
        o.set_list("points", &p);
        o.set("per_100m2", 2.0);
        assert_eq!(area(&p), 5000.0);
        let w = World::new();
        let a = strewn(&o, &w);
        assert!((85..=115).contains(&a.len()), "{}", a.len());
        assert!(a.iter().all(|s| inside(&p, s.0.x, s.0.z)));
        assert_eq!(a.len(), strewn(&o, &w).len(), "the same every time");
    }

    /// (the same numbers as in the builder's props.rs
    /// a_wood_stands_as_the_editor_shows_it)
    #[test]
    fn a_wood_stands_as_the_builder_sets_it() {
        let c = super::super::templates::make("empty", super::super::project::tmp("wood"), "t", "t").unwrap();
        let mut o = kinds::make("scatter", Vec3::ZERO, 0.0);
        o.id = "w1".into();
        o.set_list("points", &[Vec3::ZERO, Vec3::X * 40.0, Vec3::new(40.0, 0.0, 40.0), Vec3::Z * 40.0]);
        o.set("per_100m2", 2.0);
        o.set("seed", 1);
        let ids = [c.lib.get("tree_oak").unwrap().0 as u32, c.lib.get("bush").unwrap().0 as u32];
        let at = |w: &World| wood(&o, &ids, &c.lib, w).into_iter().map(|(m, i)| (m.w_axis.x, m.w_axis.z, i)).collect::<Vec<_>>();
        let l = at(&World::new());
        assert_eq!(l.len(), 33);
        for (g, w) in l.iter().zip([(1.166, 2.519, 1), (13.745, 5.607, 1), (16.254, 6.669, 0), (22.432, 0.377, 1)]) {
            assert!((g.0 - w.0).abs() < 2e-3 && (g.1 - w.1).abs() < 2e-3 && g.2 == ids[w.2], "{g:?} {w:?}");
        }
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn rows_stand_as_the_builder_sets_them() {
        let p = [Vec3::ZERO, Vec3::X * 10.0, Vec3::new(10.0, 0.0, 10.0)];
        // rails: whole pieces, stretched to the end
        let s = row(&p, 4.0, true);
        assert_eq!(s.len(), 5);
        assert!((s[0].0 - Vec3::X * 2.0).length() < 1e-4 && (s[4].0 - Vec3::new(10.0, 0.0, 8.0)).length() < 1e-4);
        assert!((s[4].1 - Vec3::Z).length() < 1e-5);
        // cones: from the first point on
        let s = row(&p, 6.0, false);
        assert_eq!(s.len(), 4);
        assert!(s[0].0.length() < 1e-4 && (s[3].0 - Vec3::new(10.0, 0.0, 8.0)).length() < 1e-4);
        // its front is on the left of the way it goes: +z looking along ... -x's left
        let a = place(Vec3::ZERO, yaw_of(Vec3::Z) + 90.0, 0.0, 0.0, 1.0).transform_vector3(Vec3::Z);
        assert!((a + right_of(Vec3::Z)).length() < 1e-5);
    }

    #[test]
    fn only_things_where_the_ground_changed_are_made_again() {
        let mut c = super::super::templates::make("empty", super::super::project::tmp("things"), "t", "t").unwrap();
        super::super::script::run_all(&mut c, "points scatter 0 0 50 0 50 50 0 50\npoints scatter 300 300 350 300 350 350 300 350").unwrap();
        let mut t = Things::default();
        assert!(t.sync(&c.s.objects, &c.lib, &c.world));
        let at = |t: &Things, i: &str| t.have[i].2.as_ptr();
        let was = (at(&t, "o1"), at(&t, "o2"));
        super::super::script::run_all(&mut c, "opt radius 20\nbrush raise 20 20 0.5").unwrap();
        assert!(t.sync(&c.s.objects, &c.lib, &c.world));
        assert!(at(&t, "o1") != was.0 && at(&t, "o2") == was.1);
        assert!(t.of("o1").iter().any(|i| i.at.w_axis.y > 0.5));
        assert!(!t.sync(&c.s.objects, &c.lib, &c.world));
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn lamps_shine_where_they_stand() {
        let mut c = super::super::templates::make("empty", super::super::project::tmp("lamps"), "t", "t").unwrap();
        super::super::script::run_all(&mut c, "opt row lamp\npoints line_of_props 0 0 90 0\nplace light 10 50\nplace prop 0 90").unwrap();
        let mut t = Things::default();
        t.sync(&c.s.objects, &c.lib, &c.world);
        let l = t.lamps(&c.s.objects, &c.lib, &c.world);
        assert_eq!(l.len(), t.of("o1").len() + 1);
        // over the side the row faces, pointing down, only at night
        let (p, l0) = (t.of("o1")[0].at.w_axis, l[0]);
        assert!((l0.pos[1] - p.y - 8.6).abs() < 0.1 && ((l0.pos[2] - p.z).abs() - 1.85).abs() < 0.1, "{l0:?} {p}");
        assert!(l0.dir[1] < -0.99 && l0.spot && !l0.always_on);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_camera_looks_at_its_target() {
        let m = camera_at(Vec3::new(5.0, 3.0, 0.0), Vec3::ZERO);
        let f = m.transform_vector3(Vec3::Z);
        assert!((f - Vec3::new(-5.0, -3.0, 0.0).normalize()).length() < 1e-5);
        assert!(m.determinant() > 0.99);
    }
}
