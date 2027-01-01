//! The map's waters (`water` and `stream` things): read as the builder reads
//! them (its src/map/project.rs `water`), cut into the editor's ground; and
//! how they come out of an OpenStreetMap file: what is water there, how high
//! it stands, which way it falls.

use super::land::LatLon;
use super::osm::{area, cut, metres, thin, Osm, Way};
use super::project::{num, vec, Object};
use super::terrain::{Terrain, TILE};
use super::water::{Body, Water};
use glam::{Vec2, Vec3};
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

/// Metres under water a lake's or river's bed lies, and a stream's.
const DEEP: f32 = 1.8;
const BROOK: f32 = 0.5;

pub fn is_water(o: &Object) -> bool {
    matches!(o.kind.as_str(), "water" | "stream")
}

/// The waters among the things. `least`: no stream narrower than that (a
/// coarse ground has no room for a brook).
pub fn read(objects: &[Arc<Object>], sea: Option<f32>, least: f32) -> Option<Water> {
    let arr = |l: Vec<Vec3>| l.into_iter().map(|p| p.to_array()).collect::<Vec<_>>();
    let bodies = objects.iter().filter_map(|o| match o.kind.as_str() {
        "water" => {
            let holes = o.x.get("holes").and_then(|v| v.as_array()).into_iter().flatten().filter_map(|h| Some(h.as_array()?.iter().filter_map(super::project::as_vec).map(|p| p.to_array()).collect()));
            Body::area(&o.id, &std::iter::once(arr(o.list("points"))).chain(holes).collect::<Vec<_>>(), arr(o.list("course")), o.f("deep", DEEP))
        }
        "stream" => Body::stream(&o.id, arr(o.list("points")), o.f("width", 3.0).max(least), o.f("deep", BROOK)),
        _ => None,
    }).collect();
    Water::new(bodies, sea)
}

/// The land with the water's beds and banks in it. `old`: the land, the
/// water and what came of them last time; a tile that is as it was stays the
/// same one.
pub fn carve(t: &Terrain, w: Option<&Water>, old: Option<(&Terrain, bool, &Terrain)>) -> Terrain {
    let old = old.filter(|o| (o.0.nx, o.0.nz, o.0.cell, o.0.x0, o.0.z0) == (t.nx, t.nz, t.cell, t.x0, t.z0));
    let Some(w) = w else { return t.clone() };
    let mut out = t.clone();
    let tiles = Arc::make_mut(&mut out.tiles);
    let n = tiles.len().div_ceil(4).max(1);
    std::thread::scope(|s| for (c, part) in tiles.chunks_mut(n).enumerate() {
        s.spawn(move || for (k, slot) in part.iter_mut().enumerate() {
            let i = c * n + k;
            // (the same water: only where the land is another one)
            if let Some(o) = old.filter(|o| o.1 && Arc::ptr_eq(&o.0.tiles[i], &t.tiles[i])) {
                *slot = o.2.tiles[i].clone();
                continue;
            }
            let (tx, tz) = (i % t.tx * TILE, i / t.tx * TILE);
            let mut new = None;
            for j in 0..TILE * TILE {
                let p = t.world((tx + j % TILE).min(t.nx - 1), (tz + j / TILE).min(t.nz - 1));
                let (h, kind) = (slot.h[j], slot.paint[j]);
                let y = w.shape(p.x, p.y, h);
                let q = if w.depth(p.x, p.y) > 0.0 { 4 } else { kind };
                if y != h || q != kind {
                    let m = new.get_or_insert_with(|| (**slot).clone());
                    (m.h[j], m.paint[j]) = (y, q);
                }
            }
            if let Some(m) = new {
                *slot = match old.map(|o| &o.2.tiles[i]).filter(|x| ***x == m) { Some(x) => x.clone(), None => Arc::new(m) };
            }
        });
    });
    out
}

/// The land a height map has under water is noise, or a hole of kilometres
/// where it was measured from above: there it becomes the water's own level.
pub fn settle(t: &mut Terrain, w: &Water) {
    t.edit(Vec2::splat(-1.0e6), Vec2::splat(1.0e6), |p, _, _, h, _| {
        // (the points round it too, where they are far below it)
        if let Some(q) = w.at(p.x, p.y).filter(|q| q.depth > 0.0 || (q.depth > -40.0 && *h < q.level - 60.0)) {
            *h = q.level - 0.3;
        }
    });
}

// ------------------------------------------------- from a file of roads --

/// What an area's tags say of its water: None: there is none, or none that
/// stays. Some(Some(true)): it flows; Some(None): they do not say.
fn says(t: &HashMap<String, String>) -> Option<Option<bool>> {
    let g = |k: &str| t.get(k).map_or("", |s| s.as_str());
    if matches!(g("intermittent"), "yes") || matches!(g("covered"), "yes") || matches!(g("location"), "underground") || (!g("tunnel").is_empty() && g("tunnel") != "no") {
        return None;
    }
    match (g("natural"), g("waterway"), g("landuse")) {
        (_, "riverbank", _) => Some(Some(true)),
        ("water", ..) => match g("water") {
            "river" | "canal" | "stream" | "rapids" | "ditch" => Some(Some(true)),
            "wastewater" => None,
            "" | "yes" => Some(None),
            _ => Some(Some(false)),
        },
        (_, _, "reservoir") => Some(Some(false)),
        _ => None,
    }
}

/// A line of flowing water: how wide, how much it matters.
fn flow(w: &Way) -> Option<(f32, u8)> {
    let g = |k: &str| w.tags.get(k).map_or("", |s| s.as_str());
    let (wide, rank) = match g("waterway") { "river" => (10.0, 0), "canal" => (10.0, 1), "stream" => (2.4, 2), _ => return None };
    // (under a road it only is a pipe: the road is laid over it anyway)
    let gone = (!g("tunnel").is_empty() && !matches!(g("tunnel"), "no" | "culvert")) || g("intermittent") == "yes" || g("covered") == "yes";
    (!gone).then(|| (metres(g("width")).filter(|v| *v > 0.3).unwrap_or(wide).clamp(1.6, 60.0), rank))
}

/// Rings out of ways, by the edges they have: what two areas share is no
/// shore. Ends that are left open (the file held only a part of it) are
/// joined where they lie outside the map.
fn rings(ways: &[&[i64]], at: &HashMap<i64, Vec2>, half: f32) -> Vec<Vec<i64>> {
    let mut edges: BTreeMap<(i64, i64), bool> = BTreeMap::new();
    for w in ways {
        for e in w.windows(2).filter(|e| e[0] != e[1]) {
            let k = (e[0].min(e[1]), e[0].max(e[1]));
            *edges.entry(k).or_insert(false) ^= true;
        }
    }
    let mut from: BTreeMap<i64, Vec<i64>> = BTreeMap::new();
    for (a, b) in edges.into_iter().filter(|e| e.1).map(|e| e.0) {
        from.entry(a).or_default().push(b);
        from.entry(b).or_default().push(a);
    }
    let walk = |start: i64, from: &mut BTreeMap<i64, Vec<i64>>| {
        let mut l = vec![start];
        loop {
            let a = l[l.len() - 1];
            let Some(b) = from.get_mut(&a).and_then(|v| v.pop()) else { return l };
            if let Some(v) = from.get_mut(&b) {
                if let Some(k) = v.iter().position(|x| *x == a) {
                    v.swap_remove(k);
                }
            }
            l.push(b);
            if b == start {
                return l;
            }
        }
    };
    // the open ones first: from their ends
    let ends: Vec<i64> = from.iter().filter(|e| e.1.len() % 2 == 1).map(|e| *e.0).collect();
    let mut open: Vec<Vec<i64>> = Vec::new();
    for e in ends {
        if from[&e].len() % 2 == 1 {
            let l = walk(e, &mut from);
            if l.len() > 1 { open.push(l) }
        }
    }
    let mut out = Vec::new();
    while let Some(k) = from.iter().find(|e| !e.1.is_empty()).map(|e| *e.0) {
        let mut l = walk(k, &mut from);
        if l.len() > 3 && l[0] == l[l.len() - 1] {
            l.pop();
            out.push(l);
        }
    }
    let gone = |n: i64| at.get(&n).is_none_or(|p| p.x.abs() > half || p.y.abs() > half);
    open.retain(|l| gone(l[0]) && gone(l[l.len() - 1]));
    while let Some(mut l) = open.pop() {
        loop {
            let p = |n: i64| at.get(&n).copied().unwrap_or_default();
            let (a, b) = (p(l[0]), p(l[l.len() - 1]));
            // the next one's nearest end, or its own beginning
            let next = open.iter().enumerate().flat_map(|(i, o)| [(p(o[0]).distance(b), i, false), (p(o[o.len() - 1]).distance(b), i, true)]).min_by(|x, y| x.0.total_cmp(&y.0));
            match next.filter(|n| n.0 < a.distance(b)) {
                Some((_, i, turn)) => {
                    let mut o = open.swap_remove(i);
                    if turn { o.reverse() }
                    l.extend(o);
                }
                None => break,
            }
        }
        if l.len() > 2 { out.push(l) }
    }
    out
}

/// Heights that only fall, as near as can be to the ones given (how much
/// each counts). No steps: between the middles of what came out level.
fn fall(h: &[(f32, f32)]) -> (Vec<f32>, f32) {
    // blocks of (sum, weight, points)
    let mut b: Vec<(f64, f64, usize)> = Vec::new();
    for (v, w) in h {
        b.push((*v as f64 * *w as f64, *w as f64, 1));
        while b.len() > 1 && b[b.len() - 1].0 / b[b.len() - 1].1 > b[b.len() - 2].0 / b[b.len() - 2].1 {
            let q = b.pop().unwrap();
            let l = b.last_mut().unwrap();
            *l = (l.0 + q.0, l.1 + q.1, l.2 + q.2);
        }
    }
    let mut knots = Vec::new();
    let mut n = 0;
    for (s, w, k) in &b {
        knots.push((n as f32 + (*k as f32 - 1.0) * 0.5, (s / w) as f32));
        n += k;
    }
    let y: Vec<f32> = (0..h.len()).map(|i| {
        let k = knots.partition_point(|q| q.0 <= i as f32);
        if k == 0 { knots[0].1 } else if k == knots.len() { knots[k - 1].1 } else { let (a, b) = (knots[k - 1], knots[k]); a.1 + (b.1 - a.1) * (i as f32 - a.0) / (b.0 - a.0) }
    }).collect();
    let off = h.iter().zip(&y).map(|(h, y)| (h.0 - y).powi(2) * h.1).sum();
    (y, off)
}

fn share(mut v: Vec<f32>, k: f32) -> Option<f32> {
    v.sort_by(f32::total_cmp);
    (!v.is_empty()).then(|| v[((v.len() - 1) as f32 * k) as usize])
}

fn round(v: f32) -> f32 {
    (v * 100.0).round() / 100.0
}

/// An outline with no more points than one can see.
fn outline(p: &[Vec2], most: usize) -> Vec<Vec2> {
    let mut ring = p.to_vec();
    ring.push(p[0]);
    let mut half = vec![false; ring.len()];
    half[ring.len() / 2] = true;
    let mut off = 0.8;
    loop {
        let keep = thin(&ring, &half, off);
        let q: Vec<Vec2> = ring.iter().zip(&keep).take(p.len()).filter(|x| *x.1).map(|x| *x.0).collect();
        if q.len() <= most {
            return q;
        }
        off *= 1.5;
    }
}

/// Runs of a line within the square, cut at its sides.
fn clip(p: &[Vec2], r: f32) -> Vec<Vec<Vec2>> {
    let mut out: Vec<Vec<Vec2>> = Vec::new();
    for w in p.windows(2) {
        let d = w[1] - w[0];
        let (mut a, mut b) = (0.0f32, 1.0f32);
        for k in 0..2 {
            let (o, v) = (w[0][k], d[k]);
            if v.abs() < 1e-6 {
                if o.abs() > r { b = -1.0 }
                continue;
            }
            let (s, t) = ((-r - o) / v, (r - o) / v);
            (a, b) = (a.max(s.min(t)), b.min(s.max(t)));
        }
        if a >= b {
            continue;
        }
        let (p, q) = (w[0] + d * a, w[0] + d * b);
        match out.last_mut().filter(|l| l[l.len() - 1].distance(p) < 0.01) {
            Some(l) => l.push(q),
            None => out.push(vec![p, q]),
        }
    }
    out
}

/// An area of water on its way to become a thing.
struct Pool {
    rings: Vec<Vec<Vec2>>,
    flows: bool,
    course: Vec<Vec3>,
}

impl Pool {
    fn flat(&self, y: f32) -> Vec<Vec<[f32; 3]>> {
        self.rings.iter().map(|r| r.iter().map(|p| [p.x, y, p.y]).collect()).collect()
    }

    fn size(&self) -> f32 {
        // (islands lie inside: the largest ring less the others)
        let mut a: Vec<f32> = self.rings.iter().map(|r| area(r)).collect();
        a.sort_by(|a, b| b.total_cmp(a));
        a[0] - a[1..].iter().sum::<f32>()
    }

    fn water(&self, y: f32) -> Option<Water> {
        Water::new(vec![Body::area("", &self.flat(y), self.course.iter().map(|p| p.to_array()).collect(), DEEP)?], None)
    }

    /// Places every `step` metres along its edges, a little outside.
    fn shore(&self, w: &Water, step: f32) -> Vec<Vec2> {
        let mut out = Vec::new();
        for r in &self.rings {
            for i in 0..r.len() {
                let (a, b) = (r[i], r[(i + 1) % r.len()]);
                let n = (a.distance(b) / step).ceil().max(1.0) as usize;
                let side = (b - a).perp().normalize_or_zero() * 7.0;
                for k in 0..n {
                    let p = a.lerp(b, (k as f32 + 0.5) / n as f32);
                    out.extend([p + side, p - side].into_iter().filter(|q| (-9.0..-4.0).contains(&w.depth(q.x, q.y))));
                }
            }
        }
        out
    }

    /// A level one: what most of the land in it is drawn at, and not over
    /// where its shore is low.
    fn still(&mut self, land: &dyn Fn(Vec2) -> Option<f32>, sea: Option<f32>) -> bool {
        let Some(w) = self.water(0.0) else { return false };
        let (lo, hi) = self.rings.iter().flatten().fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
        let step = ((hi - lo).max_element() / 70.0).max(1.5);
        let (mut all, mut deep) = (Vec::new(), Vec::new());
        let mut mid: Option<(f32, Vec2)> = None;
        let mut z = lo.y + step * 0.5;
        while z < hi.y {
            let mut x = lo.x + step * 0.5;
            while x < hi.x {
                let (p, d) = (Vec2::new(x, z), w.depth(x, z));
                if let Some(h) = land(p).filter(|_| d > 0.0) {
                    all.push(h);
                    if d > 15.0 { deep.push(h) }
                    if mid.map_or(true, |m| d > m.0) { mid = Some((d, p)) }
                }
                x += step;
            }
            z += step;
        }
        let (Some(h), Some((_, p))) = (share(if deep.len() > 12 { deep } else { all }, 0.5), mid) else { return false };
        let bank = share(self.shore(&w, 10.0).into_iter().filter_map(land).collect(), 0.1);
        let y = bank.map_or(h, |b| h.min(b + 0.3)).max(sea.unwrap_or(f32::MIN));
        self.course = vec![Vec3::new(p.x, round(y), p.y)];
        true
    }

    /// A flowing one: its course from end to end, and the land's heights
    /// along it made to fall. `way`: lines that say which way it flows.
    /// `lakes`: where it runs into one it is as high as that.
    fn flowing(&mut self, land: &dyn Fn(Vec2) -> Option<f32>, sea: Option<f32>, way: &[(Vec2, Vec2)], lakes: &Option<Water>, half: f32) -> bool {
        let Some(w) = self.water(0.0) else { return false };
        let (lo, hi) = self.rings.iter().flatten().fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
        let long: f32 = self.rings.iter().map(|r| (0..r.len()).map(|i| r[i].distance(r[(i + 1) % r.len()])).sum::<f32>()).sum();
        // squares small enough to go through where it is narrow
        let s = (self.size() / long * 2.0 / 3.0).clamp(2.0, 12.0).max(((hi - lo).x * (hi - lo).y / 1.0e6).sqrt());
        let n = (((hi.x - lo.x) / s).ceil() as usize + 1, ((hi.y - lo.y) / s).ceil() as usize + 1);
        let at = |k: usize| lo + Vec2::new((k % n.0) as f32 + 0.5, (k / n.0) as f32 + 0.5) * s;
        let inn: Vec<bool> = (0..n.0 * n.1).map(|k| { let p = at(k); w.depth(p.x, p.y) > 0.0 }).collect();
        // how far each square is from one of them, by water; whence
        let walk = |start: usize, seen: &mut Vec<(f32, u32)>| -> usize {
            #[derive(PartialEq)]
            struct D(f32, usize);
            impl Eq for D {}
            impl PartialOrd for D { fn partial_cmp(&self, o: &D) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
            impl Ord for D { fn cmp(&self, o: &D) -> std::cmp::Ordering { o.0.total_cmp(&self.0).then(o.1.cmp(&self.1)) } }
            let mut heap = std::collections::BinaryHeap::from([D(0.0, start)]);
            seen[start] = (0.0, u32::MAX);
            let mut last = (0.0, start);
            while let Some(D(d, k)) = heap.pop() {
                if d > seen[k].0 { continue }
                if d > last.0 { last = (d, k) }
                let (x, z) = ((k % n.0) as i64, (k / n.0) as i64);
                for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                    let (a, b) = (x + dx, z + dz);
                    if a < 0 || b < 0 || a >= n.0 as i64 || b >= n.1 as i64 { continue }
                    let q = b as usize * n.0 + a as usize;
                    let e = d + if dx * dz == 0 { s } else { s * std::f32::consts::SQRT_2 };
                    if inn[q] && e < seen[q].0 {
                        seen[q] = (e, k as u32);
                        heap.push(D(e, q));
                    }
                }
            }
            last.1
        };
        // each piece of it: (course, heights and what they count)
        let none = (f32::INFINITY, u32::MAX);
        let mut done = vec![false; inn.len()];
        let mut pieces: Vec<(Vec<Vec2>, Vec<(f32, f32)>)> = Vec::new();
        let shore = self.shore(&w, 12.0);
        for k in 0..inn.len() {
            if !inn[k] || done[k] { continue }
            let mut a = vec![none; inn.len()];
            let one = walk(k, &mut a);
            (0..inn.len()).for_each(|q| done[q] |= a[q].0 < f32::INFINITY);
            let mut a = vec![none; inn.len()];
            let end = walk(one, &mut a);
            let long = a[end].0;
            if long < 4.0 * s { continue }
            let bins = ((long / 40.0).ceil() as usize).clamp(2, 90);
            let bin = |d: f32| ((d / long * bins as f32) as usize).min(bins - 1);
            let mut path = vec![(Vec2::ZERO, 0.0f32); bins];
            let mut q = end;
            loop {
                let b = &mut path[bin(a[q].0)];
                *b = (b.0 + at(q), b.1 + 1.0);
                if a[q].1 == u32::MAX { break }
                q = a[q].1 as usize;
            }
            let mut h: Vec<Vec<f32>> = vec![Vec::new(); bins];
            for q in (0..inn.len()).filter(|q| a[*q].0 < f32::INFINITY) {
                h[bin(a[q].0)].extend(land(at(q)));
            }
            let line: Vec<Vec2> = path.iter().map(|p| p.0 / p.1.max(1.0)).collect();
            let has: Vec<bool> = path.iter().map(|p| p.1 > 0.0).collect();
            let mut bank: Vec<Vec<f32>> = vec![Vec::new(); bins];
            for p in &shore {
                let Some((i, d)) = (0..bins).filter(|i| has[*i]).map(|i| (i, line[i].distance(*p))).min_by(|x, y| x.1.total_cmp(&y.1)) else { continue };
                if d < 400.0 { bank[i].extend(land(*p)) }
            }
            let (mut c, mut v) = (Vec::new(), Vec::new());
            for i in (0..bins).filter(|i| has[*i]) {
                let lake = lakes.as_ref().and_then(|l| l.at(line[i].x, line[i].y)).filter(|q| q.depth > -s - 8.0).map(|q| (q.level, 1.0e5));
                let m = h[i].len() as f32;
                let own = share(std::mem::take(&mut h[i]), 0.3).map(|y| (share(std::mem::take(&mut bank[i]), 0.2).map_or(y, |b| y.min(b + 0.3)), m));
                if let Some(q) = lake.or(own) {
                    c.push(line[i]);
                    v.push(q);
                }
            }
            if c.is_empty() { continue }
            // downhill, by the lines there, else by the land
            let with: f32 = way.iter().filter_map(|(a, b)| {
                let m = (*a + *b) * 0.5;
                let (i, d) = c.iter().enumerate().map(|(i, p)| (i, p.distance(m))).min_by(|x, y| x.1.total_cmp(&y.1))?;
                (d < 200.0 && m.abs().max_element() < half).then(|| (*b - *a).dot((c[(i + 1).min(c.len() - 1)] - c[i.saturating_sub(1)]).normalize_or_zero()))
            }).sum();
            let back: Vec<(f32, f32)> = v.iter().rev().copied().collect();
            if if with.abs() > 30.0 { with < 0.0 } else { fall(&back).1 < fall(&v).1 } {
                c.reverse();
                v = back;
            }
            pieces.push((c, v));
        }
        // (cut in pieces by the map's edge: the higher ones come first)
        let mean = |v: &[(f32, f32)]| v.iter().map(|q| q.0 * q.1).sum::<f32>() / v.iter().map(|q| q.1).sum::<f32>();
        pieces.sort_by(|a, b| mean(&b.1).total_cmp(&mean(&a.1)));
        let (c, v): (Vec<Vec<Vec2>>, Vec<Vec<(f32, f32)>>) = pieces.into_iter().unzip();
        let (c, v) = (c.concat(), v.concat());
        if c.is_empty() {
            return false;
        }
        let y = fall(&v).0;
        self.course = c.iter().zip(y).map(|(p, y)| Vec3::new(p.x, round(y.max(sea.unwrap_or(f32::MIN))), p.y)).collect();
        true
    }
}

/// So much of streams a map can have, metres, and areas.
const STREAMS: f32 = 15_000.0;
const POOLS: usize = 150;
/// A stream whose channel would be cut deeper than this is not where the
/// land has its valley.
pub const TRENCH: f32 = 3.0;

/// The waters of the file as things of the map. `land`: its height before
/// any road; `half`: from the middle to the map's edge; `sea`: its level.
pub fn make(o: &Osm, c: LatLon, half: f32, land: &dyn Fn(Vec2) -> Option<f32>, sea: Option<f32>, mut id: impl FnMut() -> String) -> (Vec<Object>, Vec<String>) {
    // (a little past the edge: no shore along it)
    let r = half + 60.0;
    let mut at: HashMap<i64, Vec2> = HashMap::new();
    let mut know = |w: &Way| w.nodes.iter().for_each(|n| if let Some(p) = o.place(*n, c) { at.insert(*n, p); });
    o.ways.values().filter(|w| says(&w.tags).is_some() || flow(w).is_some()).for_each(&mut know);
    o.areas.iter().filter(|a| says(&a.tags).is_some()).flat_map(|a| a.outer.iter().chain(&a.inner)).filter_map(|w| o.ways.get(w)).for_each(&mut know);
    // ---- areas: what shares a shore is one
    let mut list: Vec<(Option<bool>, Vec<&[i64]>)> = Vec::new();
    let mut used: HashSet<i64> = HashSet::new();
    for a in &o.areas {
        let Some(f) = says(&a.tags) else { continue };
        used.extend(&a.outer);
        list.push((f, a.outer.iter().chain(&a.inner).filter_map(|w| o.ways.get(w)).map(|w| w.nodes.as_slice()).collect()));
    }
    for (i, w) in &o.ways {
        if let (Some(f), true) = (says(&w.tags), !used.contains(i) && w.nodes.len() > 3 && w.nodes[0] == w.nodes[w.nodes.len() - 1]) {
            list.push((f, vec![w.nodes.as_slice()]));
        }
    }
    let mut of: HashMap<(i64, i64), usize> = HashMap::new();
    let mut root: Vec<usize> = (0..list.len()).collect();
    fn top(r: &[usize], mut i: usize) -> usize { while r[i] != i { i = r[i]; } i }
    for (i, (_, ways)) in list.iter().enumerate() {
        for e in ways.iter().flat_map(|w| w.windows(2)) {
            let k = (e[0].min(e[1]), e[0].max(e[1]));
            match of.get(&k).copied() {
                // (a lake and the river out of it stay two)
                Some(j) if (list[i].0 == Some(false)) == (list[j].0 == Some(false)) => { let (a, b) = (top(&root, i), top(&root, j)); root[a.max(b)] = a.min(b); }
                Some(_) => {}
                None => { of.insert(k, i); }
            }
        }
    }
    let mut groups: BTreeMap<usize, (bool, bool, Vec<&[i64]>)> = BTreeMap::new();
    for (i, (f, ways)) in list.iter().enumerate() {
        let g = groups.entry(top(&root, i)).or_default();
        g.0 |= *f == Some(true);
        g.1 |= *f == Some(false);
        g.2.extend(ways);
    }
    let mut pools: Vec<Pool> = Vec::new();
    for (flows, still, ways) in groups.into_values() {
        let rings: Vec<Vec<Vec2>> = rings(&ways, &at, half).into_iter().map(|l| cut(&l.iter().filter_map(|n| at.get(n)).copied().collect::<Vec<_>>(), r)).filter(|p| p.len() > 2 && area(p) > 12.0).collect();
        if rings.is_empty() { continue }
        let mut p = Pool { rings, flows, course: Vec::new() };
        p.rings.sort_by(|a, b| area(b).total_cmp(&area(a)));
        let size = p.size();
        if size < 80.0 { continue }
        // nobody said: long and narrow flows
        let round: f32 = (0..p.rings[0].len()).map(|i| p.rings[0][i].distance(p.rings[0][(i + 1) % p.rings[0].len()])).sum();
        p.flows |= !still && size / (round * round) < 0.02 && round > 300.0;
        pools.push(p);
    }
    pools.sort_by(|a, b| b.size().total_cmp(&a.size()));
    let mut notes = Vec::new();
    if pools.len() > POOLS {
        notes.push(format!("{} lakes and ponds: the {POOLS} largest were taken", pools.len()));
        pools.truncate(POOLS);
    }
    for p in &mut pools {
        for (k, r) in p.rings.iter_mut().enumerate() {
            *r = outline(r, if k == 0 { 600 } else { 120 });
        }
        p.rings.retain(|r| r.len() > 2);
        p.rings.truncate(80);
    }
    pools.retain(|p| !p.rings.is_empty());
    let whole = |l: &[&Pool]| Water::new(l.iter().filter_map(|p| Body::area("", &p.flat(0.0), p.course.iter().map(|p| p.to_array()).collect(), DEEP)).collect(), None);
    pools.retain_mut(|p| p.flows || p.still(land, sea));
    let lakes = whole(&pools.iter().filter(|p| !p.flows).collect::<Vec<_>>());
    let way: Vec<(Vec2, Vec2)> = o.ways.values().filter(|w| flow(w).is_some()).flat_map(|w| w.nodes.windows(2)).filter_map(|e| Some((*at.get(&e[0])?, *at.get(&e[1])?))).collect();
    pools.retain_mut(|p| !p.flows || p.flowing(land, sea, &way, &lakes, half));
    let wide = whole(&pools.iter().collect::<Vec<_>>());
    let mut out: Vec<Object> = pools.iter().map(|p| {
        let y = p.course.iter().map(|q| q.y).fold(f32::INFINITY, f32::min);
        let ring = |r: &[Vec2]| -> Vec<Vec3> { r.iter().map(|p| Vec3::new(round(p.x), y, round(p.y))).collect() };
        let mut b = Object::new("water", p.course[p.course.len() / 2], 0.0);
        b.id = id();
        b.set_list("points", &ring(&p.rings[0]));
        if p.rings.len() > 1 {
            b.set("holes", Value::Array(p.rings[1..].iter().map(|r| Value::Array(ring(r).into_iter().map(vec).collect())).collect()));
        }
        b.set_list("course", &p.course);
        b.set("deep", num(DEEP));
        b
    }).collect();
    // ---- streams
    for (p, w, rank) in lines(o, &at, r, land, &wide, sea, &mut notes) {
        let mut b = Object::new("stream", p[p.len() / 2], 0.0);
        b.id = id();
        b.set_list("points", &p);
        b.set("width", num(w));
        b.set("deep", num(if rank < 2 { BROOK * 2.0 } else { BROOK }));
        out.push(b);
    }
    for b in &mut out {
        b.set("source", json!("osm"));
    }
    (out, notes)
}

/// The streams: their courses with the water's level, width, rank.
fn lines(o: &Osm, at: &HashMap<i64, Vec2>, r: f32, land: &dyn Fn(Vec2) -> Option<f32>, wide: &Option<Water>, sea: Option<f32>, notes: &mut Vec<String>) -> Vec<(Vec<Vec3>, f32, u8)> {
    // a way goes on in the one that begins where it ends
    let mut ways: BTreeMap<i64, (Vec<i64>, f32, u8)> = o.ways.iter().filter_map(|(i, w)| flow(w).map(|f| (*i, (w.nodes.clone(), f.0, f.1)))).collect();
    let starts: HashMap<i64, i64> = ways.iter().rev().map(|(i, w)| (w.0[0], *i)).collect();
    let mut order: Vec<i64> = ways.keys().copied().collect();
    order.sort_by_key(|i| (ways[i].2, *i));
    for i in order {
        let Some(mut w) = ways.remove(&i) else { continue };
        while let Some(n) = starts.get(&w.0[w.0.len() - 1]).filter(|n| **n != i).and_then(|n| ways.remove(n)) {
            (w.1, w.2) = (w.1.max(n.1), w.2.min(n.2));
            w.0.extend(&n.0[1..]);
        }
        ways.insert(i, w);
    }
    const STEP: f32 = 8.0;
    let mut out: Vec<(Vec<Vec3>, f32, u8)> = Vec::new();
    for (n, width, rank) in ways.into_values() {
        let p: Vec<Vec2> = n.iter().filter_map(|n| at.get(n)).copied().collect();
        for run in clip(&p, r) {
            // evenly along it, with the land there
            let mut q: Vec<Vec2> = vec![run[0]];
            for w in run.windows(2) {
                let k = (w[0].distance(w[1]) / STEP).ceil().max(1.0) as usize;
                q.extend((1..=k).map(|i| w[0].lerp(w[1], i as f32 / k as f32)));
            }
            q.dedup_by(|a, b| a.distance(*b) < 0.5);
            let under = if rank < 2 { 0.7 } else { 0.4 };
            let h: Vec<Option<f32>> = q.iter().map(|p| land(p.clamp(Vec2::splat(60.5 - r), Vec2::splat(r - 60.5)))).collect();
            let even = |i: usize| -> Option<f32> {
                // (the land's own small bumps are not the stream's)
                let l: Vec<f32> = (i.saturating_sub(3)..(i + 4).min(h.len())).filter_map(|k| h[k]).collect();
                (!l.is_empty()).then(|| l.iter().sum::<f32>() / l.len() as f32)
            };
            let mut low = f32::INFINITY;
            let mut now: Vec<Vec3> = Vec::new();
            let mut flush = |now: &mut Vec<Vec3>| {
                let l: f32 = now.windows(2).map(|w| w[0].distance(w[1])).sum();
                if now.len() > 2 && l > 60.0 { out.push((slim(now), width, rank)) }
                now.clear();
            };
            for (i, p) in q.iter().enumerate() {
                let Some(e) = even(i) else { flush(&mut now); continue };
                // into a lake or a river: as high as that, and there it ends; out
                // of it again it begins there
                if let Some(w) = wide.as_ref().and_then(|w| w.at(p.x, p.y)).filter(|w| w.depth > 0.0) {
                    low = if now.is_empty() { w.level } else { low.min(w.level) };
                    now.push(Vec3::new(p.x, low, p.y));
                    if w.depth > 2.0 {
                        now.iter_mut().for_each(|q| q.y = q.y.max(w.level));
                        flush(&mut now);
                        now.push(Vec3::new(p.x, w.level, p.y));
                        low = w.level;
                    }
                    continue;
                }
                let y = low.min(e - under).max(sea.unwrap_or(f32::MIN));
                low = low.min(y);
                // the land there and at both sides of it
                let top = h[i].unwrap_or(e);
                if top.min(e) - y > TRENCH {
                    flush(&mut now);
                    continue;
                }
                now.push(Vec3::new(p.x, round(y), p.y));
            }
            flush(&mut now);
        }
    }
    let len = |l: &[Vec3]| l.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>();
    out.sort_by(|a, b| a.2.cmp(&b.2).then(len(&b.0).total_cmp(&len(&a.0))));
    let (all, mut sum) = (out.iter().map(|s| len(&s.0)).sum::<f32>(), 0.0);
    out.retain(|s| { sum += len(&s.0); sum <= STREAMS });
    if all > STREAMS {
        notes.push(format!("{:.0} km of streams: the longest {:.0} km were taken", all / 1000.0, STREAMS / 1000.0));
    }
    out
}

/// The points a stream needs: within a metre of its way, 20 cm of its fall.
pub fn slim(p: &[Vec3]) -> Vec<Vec3> {
    let mut keep = vec![false; p.len()];
    (keep[0], keep[p.len() - 1]) = (true, true);
    let mut todo = vec![(0, p.len() - 1)];
    while let Some((a, b)) = todo.pop() {
        let flat = |v: Vec3| Vec2::new(v.x, v.z);
        let d = flat(p[b]) - flat(p[a]);
        let far = (a + 1..b).map(|i| {
            let u = ((flat(p[i]) - flat(p[a])).dot(d) / d.length_squared().max(1e-6)).clamp(0.0, 1.0);
            (flat(p[i]).distance(flat(p[a]) + d * u).max((p[a].y + (p[b].y - p[a].y) * u - p[i].y).abs() * 5.0), i)
        }).max_by(|x, y| x.0.total_cmp(&y.0));
        if let Some((_, i)) = far.filter(|x| x.0 > 1.0) {
            keep[i] = true;
            todo.extend([(a, i), (i, b)]);
        }
    }
    p.iter().zip(keep).filter(|x| x.1).map(|x| *x.0).collect()
}

#[cfg(test)]
mod tests {
    use super::super::land::{earth, tests::make_tiff, to_utm};
    use super::super::script::run_all;
    use super::super::{project, templates};
    use super::*;

    const C: LatLon = LatLon { lat: 50.33, lon: 6.94 };

    /// A valley that falls to the north by 8 m in 2.4 km, a river in two
    /// pieces in it, drawn without saying which way it flows; an island; a
    /// lake of two ways on the hill; a brook from the lake down to the river;
    /// a road along the river, one over it on a bridge, one over the brook
    /// without; a house in the river.
    fn valley(d: &std::path::Path) {
        std::fs::create_dir_all(d).unwrap();
        let (x, y) = to_utm(C, 32, false);
        let bump = |i: usize, j: usize| ((i * 7919 + j * 104_729) % 97) as f64 / 97.0 * 3.0 - 1.5;
        // (x east, n north of the middle)
        let land = |i: usize, j: usize| {
            let (e, n) = (i as f64 * 30.0 - 1515.0, 1515.0 - j as f64 * 30.0);
            200.0 - n * 8.0 / 2400.0 + ((e.abs() - 40.0).max(0.0) * 0.12).min(60.0) + bump(i, j) + if (i, j) == (51, 30) { -7000.0 } else { 0.0 }
        };
        std::fs::write(d.join("land.tif"), make_tiff(101, 101, land, true, 1, 1, 0, Some(("utm", 32632, [x - 1515.0, y + 1515.0, 30.0, 30.0])))).unwrap();
        let mut s = String::from("<osm version=\"0.6\">");
        let mut node = |id: i64, e: f64, n: f64| { let p = earth(e, n, C); s += &format!("<node id=\"{id}\" lat=\"{:.8}\" lon=\"{:.8}\"/>", p.lat, p.lon) };
        for (k, n) in [-2000.0, -900.0, 0.0, 900.0, 2000.0].iter().enumerate() {
            node(1 + k as i64, -40.0, *n);
            node(11 + k as i64, 40.0, *n);
            node(21 + k as i64, 64.0, *n * 0.5);
        }
        for (k, (e, n)) in [(-10.0, 380.0), (10.0, 380.0), (10.0, 460.0), (-10.0, 460.0)].iter().enumerate() { node(31 + k as i64, *e, *n); }
        for k in 0..16 { let a = k as f64 / 16.0 * std::f64::consts::TAU; node(41 + k, 600.0 + 90.0 * a.cos(), -300.0 + 60.0 * a.sin()); }
        for (k, (e, n)) in [(560.0, -300.0), (500.0, -250.0), (300.0, -200.0), (0.0, -150.0)].iter().enumerate() { node(61 + k as i64, *e, *n); }
        for (k, (e, n)) in [(-400.0, 200.0), (-45.0, 200.0), (45.0, 200.0), (400.0, 200.0), (300.0, -700.0), (300.0, 190.0), (0.0, -500.0), (10.0, -500.0), (10.0, -488.0), (0.0, -488.0)].iter().enumerate() { node(71 + k as i64, *e, *n); }
        let mut way = |id: i64, n: &[i64], t: &[(&str, &str)]| s += &format!("<way id=\"{id}\">{}{}</way>", n.iter().map(|n| format!("<nd ref=\"{n}\"/>")).collect::<String>(), t.iter().map(|t| format!("<tag k=\"{}\" v=\"{}\"/>", t.0, t.1)).collect::<String>());
        way(1, &[1, 2, 3, 13, 12, 11, 1], &[("natural", "water"), ("water", "river")]);
        way(2, &[3, 4, 5], &[]);
        way(3, &[5, 15, 14, 13, 3], &[]);
        way(4, &[31, 32, 33, 34, 31], &[("landuse", "grass")]);
        way(5, &(41..=49).collect::<Vec<_>>(), &[]);
        way(6, &(49..57).chain([41]).collect::<Vec<_>>(), &[]);
        way(7, &[61, 62, 63, 64], &[("waterway", "stream")]);
        way(8, &[63, 62], &[("waterway", "ditch")]);
        way(9, &[21, 22, 23, 24, 25], &[("highway", "secondary"), ("name", "River Road")]);
        way(10, &[71, 72], &[("highway", "tertiary"), ("name", "Over")]);
        way(11, &[72, 73], &[("highway", "tertiary"), ("name", "Over"), ("bridge", "yes")]);
        way(12, &[73, 74], &[("highway", "tertiary"), ("name", "Over")]);
        way(13, &[75, 76], &[("highway", "residential"), ("name", "Brook Lane")]);
        way(14, &[77, 78, 79, 80, 77], &[("building", "house")]);
        s += "<relation id=\"1\"><member type=\"way\" ref=\"2\" role=\"outer\"/><member type=\"way\" ref=\"3\" role=\"outer\"/><member type=\"way\" ref=\"4\" role=\"inner\"/><tag k=\"type\" v=\"multipolygon\"/><tag k=\"natural\" v=\"water\"/><tag k=\"water\" v=\"river\"/></relation>";
        s += "<relation id=\"2\"><member type=\"way\" ref=\"5\" role=\"outer\"/><member type=\"way\" ref=\"6\" role=\"outer\"/><tag k=\"type\" v=\"multipolygon\"/><tag k=\"natural\" v=\"water\"/></relation></osm>";
        std::fs::write(d.join("roads.osm"), s).unwrap();
    }

    #[test]
    fn a_valley_comes_in_with_its_waters() {
        let d = project::tmp("waters");
        valley(&d);
        let mut m = templates::make("empty", d.join("map"), "m", "m").unwrap();
        run_all(&mut m, &format!("land {} side 2560 smooth 0 grain 30\nosm {} reach 1200", d.join("land.tif").display(), d.join("roads.osm").display())).unwrap();
        let of = |k: &str| m.s.objects.iter().filter(|o| o.kind == k).cloned().collect::<Vec<_>>();
        // the river is one, with its island; the lake is level
        let wide = of("water");
        assert_eq!(wide.len(), 2, "{:?}", wide.iter().map(|o| o.to_json()).collect::<Vec<_>>());
        let river = wide.iter().find(|o| o.list("course").len() > 1).unwrap();
        let lake = wide.iter().find(|o| o.list("course").len() == 1).unwrap();
        assert_eq!(river.x["holes"].as_array().unwrap().len(), 1);
        let c = river.list("course");
        let (a, b) = (c[0], c[c.len() - 1]);
        // downhill to the north (-z), about as much as the valley
        assert!(a.z > 1000.0 && b.z < -1000.0 && c.windows(2).all(|w| w[1].y <= w[0].y), "{a} {b}");
        assert!((5.0..11.0).contains(&(a.y - b.y)), "{}", a.y - b.y);
        let w = m.world.water.clone().unwrap();
        assert!(w.depth(0.0, -420.0) < 0.0 && w.depth(0.0, 0.0) > 30.0 && w.depth(0.0, 1279.0) > 10.0);
        // nothing of the hole in the height map is left, the bed is where it should be
        let g = m.world.ground.as_ref().unwrap();
        for j in 0..g.nz {
            for i in 0..g.nx {
                let p = g.world(i, j);
                assert!(g.h(i, j) > -60.0, "{p} {}", g.h(i, j));
                if let Some(q) = w.at(p.x, p.y).filter(|q| !w.bodies[q.body].is_stream()) {
                    let road = m.world.curves.iter().any(|c| c.nearest(Vec3::new(p.x, 0.0, p.y)).is_some_and(|n| n.2.abs() < 26.0));
                    if q.depth > 1.0 && !road { assert!((g.h(i, j) - (q.level - w.bodies[q.body].bed(q.depth))).abs() < 0.02, "{p}") }
                    // and no water over its banks
                    if (-3.0..-1.6).contains(&q.depth) { assert!(g.h(i, j) > q.level, "{p} {} {q:?}", g.h(i, j)) }
                }
            }
        }
        // the brook runs from the lake into the river, always down
        let s = of("stream");
        assert_eq!(s.len(), 1);
        let p = s[0].list("points");
        let (top, end) = (lake.list("course")[0].y, w.at(0.0, 150.0).unwrap().level);
        assert!(p.windows(2).all(|w| w[1].y <= w[0].y) && (p[0].y - top).abs() < 0.02 && p[p.len() - 1].y >= end - 0.02 && p[p.len() - 1].y < end + 1.0, "{top} {end} {p:?}");
        // every road lies over the water, the bridge well over it
        for (r, c) in m.s.roads.iter().zip(&m.world.curves) {
            for q in &c.s {
                for side in [-0.5, 0.0, 0.5] {
                    let p = q.pos + q.right * side * q.width;
                    for h in w.near(p.x, p.z).filter(|h| h.depth > if w.bodies[h.body].is_stream() { -1.0 } else { -12.0 }) {
                        let over = p.y - h.level;
                        let bridge = super::super::spans::is(r, q.node, "bridge") && super::super::spans::is(r, q.node + 1, "bridge");
                        assert!(over > if bridge && h.depth > 0.0 && !w.bodies[h.body].is_stream() { 2.8 } else { 0.25 }, "{} at {p}: {over} over {h:?}", r.name);
                    }
                }
            }
        }
        assert!(m.world.spans.iter().any(|s| s.decks.iter().any(|d| d.1 - d.0 > 70.0)));
        // no house in the river, nothing wrong found
        assert!(of("prop").is_empty());
        let f = super::super::check::check(&m);
        assert!(!f.iter().any(|f| f.what.contains("water")), "{:?}", f.iter().map(|f| &f.what).collect::<Vec<_>>());
        // kept as it is, moved as one and level
        run_all(&mut m, "save\nexpect_saved").unwrap();
        let (id, was) = (lake.id.clone(), lake.list("points"));
        run_all(&mut m, &format!("select {id}\nmove 30 40 1\nground")).unwrap();
        let now = m.s.object(&id).unwrap();
        assert!(now.list("points").iter().zip(&was).all(|(a, b)| a.distance(*b + Vec3::new(30.0, 1.0, 40.0)) < 0.01));
        assert!((m.world.water.as_ref().unwrap().at(630.0, 340.0).unwrap().level - top - 1.0).abs() < 0.01);
        run_all(&mut m, "undo\nexpect_saved").unwrap();
        // without it the land is what it was
        let before = m.world.ground.clone().unwrap();
        run_all(&mut m, "select kind water\ndelete\nselect kind stream\ndelete").unwrap();
        assert!(m.world.water.is_none() && m.world.water_meshes.is_empty());
        run_all(&mut m, "undo 2").unwrap();
        let after = m.world.ground.clone().unwrap();
        assert!(before.tiles.iter().zip(after.tiles.iter()).all(|(a, b)| a == b));
        let mut all = super::super::world::World::new();
        all.sync(&m.s);
        assert!(all.ground.unwrap().tiles.iter().zip(after.tiles.iter()).all(|(a, b)| a.h.iter().zip(&b.h).all(|(x, y)| (x - y).abs() < 0.01)));
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_map_without_water_is_what_it_was() {
        let m = templates::make("touge", project::tmp("dry"), "dry", "dry").unwrap();
        assert!(m.world.water.is_none() && m.world.water_meshes.is_empty());
        let t = m.s.terrain.as_ref().unwrap();
        assert!(carve(t, None, None).same(t));
        std::fs::remove_dir_all(&m.dir).unwrap();
    }

    #[test]
    fn a_lake_is_drawn_by_hand() {
        let mut m = templates::make("empty", project::tmp("pond"), "pond", "pond").unwrap();
        run_all(&mut m, "points water 0 0 90 0 90 70 0 70\npoints stream 200 0 260 30 330 30").unwrap();
        let w = m.world.water.clone().unwrap();
        let q = w.at(45.0, 35.0).unwrap();
        let g = m.world.ground.as_ref().unwrap();
        assert!(q.depth > 30.0 && (g.sample(45.0, 35.0).unwrap().0 - (q.level - w.bodies[0].bed(q.depth))).abs() < 0.3);
        assert!(w.at(260.0, 30.0).unwrap().depth > 1.0);
        // deeper, and a corner pulled out
        run_all(&mut m, "select kind water\nset deep 4\nselect point o1 2\nmove 30 30").unwrap();
        let w = m.world.water.clone().unwrap();
        assert!(w.depth(105.0, 85.0) > 0.0 && (w.at(45.0, 35.0).unwrap().level - q.level).abs() < 1e-3);
        assert!(m.world.ground.as_ref().unwrap().sample(45.0, 35.0).unwrap().0 < q.level - 3.9);
        std::fs::remove_dir_all(&m.dir).unwrap();
    }

    #[test]
    fn heights_are_made_to_fall() {
        let (y, off) = fall(&[(5.0, 1.0), (6.0, 1.0), (4.0, 1.0), (4.5, 1.0), (1.0, 1.0)]);
        assert!(y.windows(2).all(|w| w[1] <= w[0]) && (y[0] - 5.5).abs() < 1e-5 && (y[4] - 1.0).abs() < 1e-5 && off > 0.0);
        assert_eq!(fall(&[(3.0, 1.0), (2.0, 1.0)]).1, 0.0);
    }

    #[test]
    fn rings_that_are_cut_off_are_closed_outside() {
        // both banks of a river, each a way of its own, the rest of it missing
        let at: HashMap<i64, Vec2> = [(1, (-900.0, 0.0)), (2, (0.0, 5.0)), (3, (900.0, 0.0)), (4, (-900.0, 50.0)), (5, (0.0, 55.0)), (6, (900.0, 50.0))].into_iter().map(|(i, p)| (i, Vec2::new(p.0, p.1))).collect();
        let r = rings(&[&[1, 2, 3], &[6, 5, 4]], &at, 500.0);
        assert_eq!(r.len(), 1);
        let p: Vec<Vec2> = r[0].iter().map(|n| at[n]).collect();
        assert!((area(&p) - 90_000.0).abs() < 1.0, "{r:?}");
        // one that ends inside the map is no area
        assert!(rings(&[&[1, 2, 3]], &at, 5000.0).is_empty());
        // two that share an edge are one
        assert_eq!(rings(&[&[1, 2, 5, 4, 1], &[2, 3, 6, 5, 2]], &at, 500.0).len(), 1);
    }
}
