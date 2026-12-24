//! Bridges and tunnels: stretches of a road between two points marked for
//! it. Where they really are goes by the land, as the builder has it: a
//! bridge where the road is well over it, a tunnel where there is enough of
//! it over the road; there the land stays as it is.

use super::mesh::{mat, Mesh};
use super::project::Road;
use super::roads::{self, Curve, Sample};
use super::terrain::Terrain;
use glam::{Vec2, Vec3};

/// Height of a tunnel's roof, outside, over the road.
pub const ROOF: f32 = 6.5;
/// The walk between the road and a tunnel's wall.
pub const WALK: f32 = 0.9;
/// Metres between a tunnel's lamps.
const LAMPS: f32 = 14.0;

/// (from, to) along a road.
pub type Stretch = (f32, f32);

/// Where one road runs over and through the land.
#[derive(Clone, Default, PartialEq, Debug)]
pub struct Spans {
    pub decks: Vec<Stretch>,
    pub bores: Vec<Stretch>,
}

impl Spans {
    pub fn none(&self) -> bool {
        self.decks.is_empty() && self.bores.is_empty()
    }

    /// In a tunnel at `s`.
    pub fn bored(&self, s: f32) -> bool {
        self.bores.iter().any(|b| s > b.0 && s < b.1)
    }

    /// The land is left alone there. (In a tunnel from a square of the ground
    /// on, `inset`: the cliff over its mouth stands behind the wall.)
    pub fn free(&self, a: f32, b: f32, inset: f32) -> bool {
        self.decks.iter().any(|d| a >= d.0 && b <= d.1) || self.inside(a, inset) && self.inside(b, inset)
    }

    pub fn inside(&self, s: f32, inset: f32) -> bool {
        self.bores.iter().any(|d| s > d.0 + inset && s < d.1 - inset)
    }
}

pub fn is(r: &Road, n: usize, what: &str) -> bool {
    r.nodes.get(n % r.nodes.len().max(1)).is_some_and(|n| n.x.get(what).and_then(|b| b.as_bool()) == Some(true))
}

/// The stretches between points marked `what` ("bridge", "tunnel").
pub fn marked(r: &Road, c: &Curve, what: &str) -> Vec<Stretch> {
    let mut out: Vec<Stretch> = Vec::new();
    for w in c.s.windows(2) {
        let i = w[0].node;
        if !is(r, i, what) || !is(r, i + 1, what) || (!r.closed && i + 1 >= r.nodes.len()) {
            continue;
        }
        match out.last_mut() {
            Some(l) if (l.1 - w[0].s).abs() < 0.01 => l.1 = w[1].s,
            _ => out.push((w[0].s, w[1].s)),
        }
    }
    out
}

/// Where this road runs over and through `land`.
pub fn spans(r: &Road, c: &Curve, land: &Terrain) -> Spans {
    let mut out = Spans::default();
    if !r.nodes.iter().any(|n| n.x.contains_key("bridge") || n.x.contains_key("tunnel")) {
        return out;
    }
    // the pieces of a marked stretch where `fits` holds, joined over gaps
    let runs = |what: &str, step: f32, gap: f32, fits: &dyn Fn(&Sample) -> bool| {
        let mut l: Vec<Stretch> = Vec::new();
        for (a, b) in marked(r, c, what) {
            let n = ((b - a) / step).ceil().max(1.0) as usize;
            for k in 0..n {
                let (s, e) = (a + (b - a) * k as f32 / n as f32, a + (b - a) * (k + 1) as f32 / n as f32);
                if c.at((s + e) * 0.5).is_some_and(|q| fits(&q)) {
                    match l.last_mut() {
                        Some(l) if s - l.1 < gap => l.1 = e,
                        _ => l.push((s, e)),
                    }
                }
            }
        }
        l
    };
    let over = |q: &Sample, u: f32| { let p = q.pos + q.right * u * q.width * 0.5; land.sample(p.x, p.z).map(|h| h.0) };
    out.decks = runs("bridge", 2.0, 12.0, &|q| [-1.0f32, 0.0, 1.0].iter().filter_map(|u| over(q, *u)).fold(f32::NEG_INFINITY, f32::max) < q.pos.y - 0.9);
    out.decks.retain(|d| d.1 - d.0 > 3.0);
    out.bores = runs("tunnel", 1.0, 25.0, &|q| [-1.3f32, 0.0, 1.3].iter().map(|u| over(q, *u).unwrap_or(f32::NEG_INFINITY)).fold(f32::INFINITY, f32::min) > q.pos.y + ROOF + 0.2);
    if !r.closed {
        out.bores.iter_mut().for_each(|d| *d = (d.0.max(6.0), d.1.min(c.len - 6.0)));
    }
    out.bores.retain(|d| d.1 - d.0 > 12.0);
    out
}

/// The hill stays over a tunnel's roof, over a dip in it too.
/// How far into a tunnel the ground is still cut down to the road.
pub fn inset(cell: f32) -> f32 {
    1.0 + cell
}

pub fn cover(g: &mut Terrain, c: &Curve, s: &Spans) {
    let inset = inset(g.cell);
    for &(a, b) in &s.bores {
        let mut at = a + inset;
        while at < b - inset {
            let Some(q) = c.at(at) else { break };
            let (r, y) = (q.width * 0.5 + 1.5, q.pos.y + ROOF + 0.3);
            let p = Vec2::new(q.pos.x, q.pos.z);
            // (only where it dips: most of it is high enough)
            if [-1.0f32, 0.0, 1.0].iter().any(|u| { let e = q.pos + q.right * u * r; g.sample(e.x, e.z).is_some_and(|h| h.0 < y) }) {
                g.edit(p - Vec2::splat(r), p + Vec2::splat(r), |w, _, _, h, _| {
                    // (abreast of this place only: nothing comes out in front of a mouth)
                    let d = Vec3::new(w.x - p.x, 0.0, w.y - p.y);
                    if d.dot(q.fwd).abs() < 0.8 && d.dot(q.right).abs() < r {
                        *h = h.max(y);
                    }
                });
            }
            at += 1.0;
        }
    }
}

/// The squares of the ground (their first point) that would stand across a
/// tunnel's mouth.
pub fn holes(g: &Terrain, c: &Curve, s: &Spans, out: &mut std::collections::HashSet<(u32, u32)>) {
    for (at, dir) in ends(s) {
        let Some(q) = c.at(at) else { continue };
        let f = q.fwd * dir;
        let w = q.width * 0.5 + WALK + 0.9;
        let far = 2.0 + g.cell * 2.6;
        let n = |v: f32, o: f32| ((v - o) / g.cell).floor();
        let r = w + far;
        for j in n(q.pos.z - r, g.z0).max(0.0) as usize..=(n(q.pos.z + r, g.z0).max(0.0) as usize).min(g.nz - 2) {
            for i in n(q.pos.x - r, g.x0).max(0.0) as usize..=(n(q.pos.x + r, g.x0).max(0.0) as usize).min(g.nx - 2) {
                let p = g.world(i, j) + Vec2::splat(g.cell * 0.5);
                let d = Vec3::new(p.x - q.pos.x, 0.0, p.y - q.pos.z);
                let h = [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(a, b)| g.h(i + a, j + b));
                let (lo, hi) = (h.iter().copied().fold(f32::MAX, f32::min), h.iter().copied().fold(f32::MIN, f32::max));
                if (-1.5 - g.cell * 0.5..far).contains(&d.dot(f)) && d.dot(q.right).abs() < w + g.cell * 0.4 && hi - lo > 1.5 && lo < q.pos.y + 2.0 {
                    out.insert((i as u32, j as u32));
                }
            }
        }
    }
}

/// Every mouth: where, and which way along the road the hill lies.
fn ends(s: &Spans) -> impl Iterator<Item = (f32, f32)> + '_ {
    s.bores.iter().flat_map(|b| [(b.0, 1.0f32), (b.1, -1.0)])
}

/// The opening from the right foot over the top to the left one: (metres
/// right of the middle, height).
fn arch(half: f32) -> Vec<(f32, f32)> {
    let w = half + WALK;
    let mut l = vec![(w, 0.13), (w, 3.4)];
    for k in 1..=7 {
        let a = std::f32::consts::FRAC_PI_2 * k as f32 / 8.0;
        l.push((w * a.cos().powf(0.7), 3.4 + (ROOF - 3.9) * a.sin().powf(0.9)));
    }
    let mut out = l.clone();
    out.push((0.0, ROOF - 0.5));
    out.extend(l.iter().rev().map(|p| (-p.0, p.1)));
    out
}

const STONE: [f32; 3] = [0.44, 0.42, 0.39];
const LINING: [f32; 3] = [0.50, 0.49, 0.46];

/// A face that looks towards `to`.
fn towards(m: &mut Mesh, f: [Vec3; 4], to: Vec3, c: [f32; 3], k: u8) {
    let n = (f[1] - f[0]).cross(f[2] - f[0]) + (f[2] - f[0]).cross(f[3] - f[0]);
    m.face(if n.dot(to) >= 0.0 { f } else { [f[3], f[2], f[1], f[0]] }, c, k);
}

/// How a road's bridges and tunnels look.
pub fn mesh(c: &Curve, s: &Spans, g: &Terrain) -> Mesh {
    let mut m = Mesh::default();
    let land = |p: Vec3| g.sample(p.x, p.z).map_or(p.y, |h| h.0);
    for &(a, b) in &s.bores {
        let n = ((b - a + 0.6) / 2.5).ceil().max(2.0) as usize;
        let st: Vec<Sample> = (0..=n).filter_map(|i| c.at((a - 0.3 + (b - a + 0.6) * i as f32 / n as f32).clamp(0.0, c.len))).collect();
        let level = |q: &Sample, u: f32, y: f32| q.pos + q.right * u + Vec3::Y * y;
        for w in st.windows(2) {
            let ring = |q: &Sample| -> Vec<Vec3> {
                let h = q.width * 0.5;
                let mut l = vec![q.at(h, -0.05), q.at(h, 0.13)];
                l.extend(arch(h).iter().map(|p| level(q, p.0, p.1)));
                l.extend([q.at(-h, 0.13), q.at(-h, -0.05)]);
                l
            };
            let (p, q) = (ring(&w[0]), ring(&w[1]));
            let mid = (w[0].pos + w[1].pos) * 0.5 + Vec3::Y * 2.5;
            for i in 0..p.len() - 1 {
                let f = [p[i], q[i], q[i + 1], p[i + 1]];
                towards(&mut m, f, mid - (f[0] + f[2]) * 0.5, LINING, mat::CONCRETE);
            }
        }
        for p in lamps_of(c, (a, b)) {
            let Some(q) = c.nearest(p).map(|(i, u, _)| c.lerp(i, u)) else { continue };
            let (f, r) = (q.fwd * 0.9, q.right * 0.14);
            towards(&mut m, [p - f - r, p - f + r, p + f + r, p + f - r], Vec3::NEG_Y, [0.95, 0.85, 0.66], mat::GLOW);
        }
    }
    for (at, dir) in ends(s) {
        let Some(q) = c.at(at) else { continue };
        let f = q.fwd * dir;
        let deep = 2.9f32.max(1.5 + g.cell * 2.3);
        let place = |u: f32, d: f32| q.pos + q.right * u + f * d;
        let hill = |u: f32| [0.4, 1.6, deep, deep + 0.8].iter().map(|d| land(place(u, *d))).fold(f32::MIN, f32::max);
        let low = |u: f32| [-0.5f32, 0.4].iter().map(|d| land(place(u, *d))).fold(f32::MAX, f32::min);
        let hole = arch(q.width * 0.5);
        let w = q.width * 0.5 + WALK;
        let mut us: Vec<f32> = hole.iter().map(|p| p.0).collect();
        for side in [-1.0f32, 1.0] {
            let mut u = w + 1.0;
            while u < w + 45.0 {
                us.push(side * u);
                // (where the cutting has run out the wall ends: no more of a
                // step than the hillside goes up by itself behind it)
                let rise = land(place(side * u, deep * 2.0 + 2.1)) - land(place(side * u, deep + 0.8));
                if u > w + 2.0 && hill(side * u) - low(side * u) < 0.5 + rise.max(0.0) * 1.3 {
                    break;
                }
                u += 1.5;
            }
        }
        us.sort_by(|a, b| b.total_cmp(a));
        us.dedup_by(|a, b| (*a - *b).abs() < 0.01);
        let tops: Vec<f32> = us.iter().map(|u| hill(*u).max(if u.abs() < w + 1.2 { q.pos.y + ROOF + 0.3 } else { f32::MIN }) + 0.45).collect();
        let top = |i: usize| (i.saturating_sub(1)..=(i + 1).min(us.len() - 1)).map(|k| tops[k]).fold(f32::MIN, f32::max);
        let foot = |u: f32| -> f32 {
            if u.abs() < w - 1e-3 {
                for h in hole.windows(2) {
                    if u <= h[0].0 + 1e-4 && u >= h[1].0 - 1e-4 && h[0].0 - h[1].0 > 1e-5 {
                        let t = (h[0].0 - u) / (h[0].0 - h[1].0);
                        return q.pos.y + h[0].1 + (h[1].1 - h[0].1) * t;
                    }
                }
            }
            low(u).min(q.pos.y) - 0.4
        };
        let set = |mut p: Vec3, y: f32| { p.y = y; p };
        for i in 0..us.len() - 1 {
            let (u, v) = (us[i], us[i + 1]);
            // (the two sides of the opening's edge: the wall beside it goes to the ground)
            let (a, b) = if u >= w - 1e-3 && v < w { (foot(u - 0.002), foot(v)) } else if v <= -w + 1e-3 && u > -w { (foot(u), foot(v + 0.002)) } else { (foot(u), foot(v)) };
            let (p, r) = (place(u, -0.3), place(v, -0.3));
            towards(&mut m, [set(p, a), set(r, b), set(r, top(i + 1)), set(p, top(i))], -f, STONE, mat::CONCRETE);
            let (p2, r2) = (place(u, deep), place(v, deep));
            towards(&mut m, [set(p, top(i)), set(r, top(i + 1)), set(r2, top(i + 1)), set(p2, top(i))], Vec3::Y, STONE, mat::CONCRETE);
        }
    }
    // ---- bridges: a slab with walls at its sides, on pillars
    for &(a, b) in &s.decks {
        let n = ((b - a) / 3.0).ceil().max(1.0) as usize;
        let st: Vec<Sample> = (0..=n).filter_map(|i| c.at(((a - 1.5) + (b - a + 3.0) * i as f32 / n as f32).clamp(0.0, c.len))).collect();
        let ring = |q: &Sample| -> Vec<Vec3> {
            let h = q.width * 0.5;
            let p = |u: f32, y: f32| q.at(u.clamp(-h, h), 0.0) + q.right * (u - u.clamp(-h, h)) + Vec3::Y * y;
            vec![p(h, -0.02), p(h, 0.85), p(h + 0.45, 0.85), p(h + 0.45, -0.7), p(h * 0.7, -1.25), p(-h * 0.7, -1.25), p(-h - 0.45, -0.7), p(-h - 0.45, 0.85), p(-h, 0.85), p(-h, -0.02)]
        };
        for w in st.windows(2) {
            let (p, q) = (ring(&w[0]), ring(&w[1]));
            for i in 0..p.len() - 1 {
                m.face([p[i], p[i + 1], q[i + 1], q[i]], LINING, mat::CONCRETE);
            }
        }
        let mut next = a + 11.0;
        while next < b - 6.0 {
            let Some(q) = c.at(next) else { break };
            next += 22.0;
            let y = land(q.pos);
            if q.pos.y - y > 3.2 {
                let (hi, lo) = (q.pos.y - 1.2, y - 1.0);
                m.cuboid(Vec3::new(q.pos.x, (hi + lo) * 0.5, q.pos.z), q.right, q.fwd, Vec3::new((q.width * 0.275).max(0.9), (hi - lo) * 0.5, 0.55), LINING, mat::CONCRETE);
            }
        }
    }
    m
}

fn lamps_of(c: &Curve, (a, b): Stretch) -> Vec<Vec3> {
    let mut out = Vec::new();
    let mut s = a + 5.0;
    while s < b - 3.0 {
        out.extend(c.at(s).map(|q| q.pos + Vec3::Y * (ROOF - 0.58)));
        s += LAMPS;
    }
    out
}

/// The lamps in a road's tunnels.
pub fn lamps(c: &Curve, s: &Spans) -> Vec<Vec3> {
    s.bores.iter().flat_map(|b| lamps_of(c, *b)).map(|p| p - Vec3::Y * 0.15).collect()
}

/// What a car hits: along a tunnel, round its mouths, at a bridge's sides.
pub fn walls(c: &Curve, s: &Spans, wall: &mut dyn FnMut(Vec3, Vec3, f32, f32)) {
    let mut along = |a: f32, b: f32, out: f32, lo: f32, hi: f32| {
        let n = ((b - a) / 5.0).ceil().max(1.0) as usize;
        for side in [-1.0f32, 1.0] {
            let p: Vec<Vec3> = (0..=n).filter_map(|i| c.at((a + (b - a) * i as f32 / n as f32).clamp(0.0, c.len))).map(|q| q.at(side * q.width * 0.5, 0.0) + q.right * side * out).collect();
            for w in p.windows(2) {
                wall(w[0], w[1], w[0].y.min(w[1].y) + lo, w[0].y.max(w[1].y) + hi);
            }
        }
    };
    s.bores.iter().for_each(|b| along(b.0 - 0.3, b.1 + 0.3, WALK, -0.3, 3.4));
    s.decks.iter().for_each(|d| along(d.0 - 1.5, d.1 + 1.5, 0.0, -0.5, 0.85));
    for (at, _) in ends(s) {
        let Some(q) = c.at(at) else { continue };
        for side in [-1.0f32, 1.0] {
            let u = q.width * 0.5 + WALK;
            wall(q.pos + q.right * side * u, q.pos + q.right * side * (u + 8.0), q.pos.y - 0.5, q.pos.y + ROOF);
        }
    }
}

// ------------------------------------------------------------ marking them --

impl super::Core {
    /// What the piece of a road from point `n` on is marked as: "bridge",
    /// "tunnel" or "".
    pub fn piece_is(&self, road: &str, n: usize) -> &'static str {
        let Some(r) = self.s.road(road) else { return "" };
        if !r.closed && n + 1 >= r.nodes.len() {
            return "";
        }
        ["bridge", "tunnel"].into_iter().find(|w| is(r, n, w) && is(r, n + 1, w)).unwrap_or("")
    }

    /// Makes the piece from point `n` to the next one a bridge, a tunnel or
    /// plain road again.
    pub fn set_piece(&mut self, road: &str, n: usize, what: &str) -> bool {
        let Some(r) = self.s.road(road).cloned() else { return false };
        let len = r.nodes.len();
        if len < 2 || (!r.closed && n + 1 >= len) {
            self.warn("Pick a point with more road after it");
            return false;
        }
        let was = self.piece_is(road, n);
        if was == what {
            return false;
        }
        let to = (n + 1) % len;
        // what the pieces before and after are stays
        let before = if n > 0 || r.closed { self.piece_is(road, (n + len - 1) % len) } else { "" };
        let after = self.piece_is(road, to);
        self.s.edit_road(road, |r| {
            if !was.is_empty() {
                if before != was { r.nodes[n].x.remove(was); }
                if after != was { r.nodes[to].x.remove(was); }
                if before == was && after == was {
                    // (a point of neither kind between the two)
                    r.nodes[to].x.remove(was);
                }
            }
            if !what.is_empty() {
                for k in [n, to] {
                    r.nodes[k].x.insert(what.into(), serde_json::json!(true));
                }
            }
        });
        self.commit(match what { "bridge" => "A bridge", "tunnel" => "A tunnel", _ => "No bridge or tunnel" });
        // whether the land is right for it
        if let (Some(i), false) = (self.s.roads.iter().position(|r| r.id == road), what.is_empty()) {
            let s = self.world.spans.get(i).cloned().unwrap_or_default();
            let c = &self.world.curves[i];
            let mine = |l: &[Stretch]| l.iter().any(|b| c.s.iter().any(|q| q.node == n && q.s > b.0 && q.s < b.1));
            match what {
                "tunnel" if !mine(&s.bores) => self.warn("Marked. A tunnel is there once the hill is 7 m higher than the road: lower the road's points, or raise the ground"),
                "bridge" if !mine(&s.decks) => self.warn("Marked. A bridge is there once the road is 1 m over the ground: raise the road's points, or lower the ground"),
                _ => {}
            }
        }
        true
    }

    /// Bridges and tunnels where the land asks for them: points are put in
    /// and marked. Returns how many of each.
    pub fn auto_spans(&mut self, road: &str) -> (usize, usize) {
        let mut done = (0, 0);
        let Some(i) = self.s.roads.iter().position(|r| r.id == road) else { return done };
        let (c, land) = (self.world.curves[i].clone(), self.s.terrain.clone());
        let Some(land) = land else { return done };
        let mut want: Vec<(&str, f32, f32)> = Vec::new();
        for q in &c.s {
            let Some(h) = land.sample(q.pos.x, q.pos.z).map(|h| h.0 - q.pos.y) else { continue };
            let what = if h > ROOF + 1.0 { "tunnel" } else if h < -3.0 { "bridge" } else { continue };
            match want.last_mut() {
                Some(l) if l.0 == what && q.s - l.2 < 20.0 => l.2 = q.s,
                _ => want.push((what, q.s, q.s)),
            }
        }
        want.retain(|w| w.2 - w.1 > if w.0 == "tunnel" { 20.0 } else { 8.0 });
        for (what, a, b) in want {
            // (its ends a little outside: where it really is goes by the land)
            let (a, b) = ((a - 8.0).max(0.5), (b + 8.0).min(c.len - 0.5));
            let r = self.s.road(road).unwrap().clone();
            let near = |r: &Road, p: Vec3| (0..r.nodes.len()).min_by(|x, y| super::ops::flat(r.nodes[*x].pos, p).total_cmp(&super::ops::flat(r.nodes[*y].pos, p))).unwrap_or(0);
            let (Some(pa), Some(pb)) = (c.at(a), c.at(b)) else { continue };
            for p in [pb.pos, pa.pos] {
                if super::ops::flat(self.s.road(road).unwrap().nodes[near(self.s.road(road).unwrap(), p)].pos, p) > 3.0 {
                    self.insert_node(road, p);
                    self.world.sync(&self.s);
                }
            }
            let _ = r;
            let r = self.s.road(road).unwrap().clone();
            let (x, y) = (near(&r, pa.pos), near(&r, pb.pos));
            if x == y {
                continue;
            }
            self.s.edit_road(road, |r| {
                let n = r.nodes.len();
                let mut k = x;
                loop {
                    r.nodes[k].x.insert(what.into(), serde_json::json!(true));
                    if k == y { break }
                    k = (k + 1) % n;
                }
            });
            if what == "tunnel" { done.0 += 1 } else { done.1 += 1 }
        }
        if done != (0, 0) {
            self.world.sync(&self.s);
            self.commit("Bridges and tunnels");
        }
        done
    }
}

/// (a road's edge is not drawn in a tunnel: its walk lies there)
pub fn edge_open(s: &Spans, q: &roads::Sample) -> bool {
    s.bored(q.s)
}

#[cfg(test)]
mod tests {
    use super::super::{project, script::run_all, templates, world::On, Core};
    use super::*;

    /// A ridge 14 m high across a road that runs level through it.
    fn ridge(name: &str) -> Core {
        let mut c = templates::make("empty", project::tmp(name), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -200 0 -60 0 60 0 200 0").unwrap();
        c.s.terrain.as_mut().unwrap().edit(Vec2::new(-90.0, -200.0), Vec2::new(90.0, 200.0), |p, _, _, h, _| *h = 14.0 * (1.0 - (p.x.abs() / 45.0).powi(2)).max(0.0));
        c.commit("hill");
        c
    }

    #[test]
    fn a_road_goes_through_a_hill() {
        let mut c = ridge("tunnel");
        assert!(c.world.spans[0].none());
        // (unmarked it lies in a cutting)
        let hill = |c: &Core, x: f32| c.world.ground.as_ref().unwrap().sample(x, 0.0).unwrap().0;
        assert!(hill(&c, 0.0) < 0.1);
        assert!(c.set_piece("r1", 1, "tunnel"));
        let b = c.world.spans[0].bores.clone();
        assert_eq!(b.len(), 1);
        assert!((55.0..72.0).contains(&(b[0].1 - b[0].0)), "{b:?}");
        assert!(hill(&c, 0.0) > 13.5 && hill(&c, 45.0) < 0.1, "the hill stays over it");
        // on the hill, and in the tunnel
        assert!((c.world.probe(0.0, 0.0, 1000.0).unwrap().p.y - 14.0).abs() < 0.3);
        assert!(matches!(c.world.probe(0.0, 0.0, 3.0).unwrap().on, On::Road(..)));
        // a car gets through: nothing drivable or solid stands across it
        let (k, _) = c.world.collision(None, &[], &[], &c.lib);
        for t in k.tris.iter() {
            let p = t.map(|i| Vec3::from(k.verts[i as usize]));
            let (lo, hi) = (p[0].min(p[1]).min(p[2]), p[0].max(p[1]).max(p[2]));
            let across = lo.z < 2.0 && hi.z > -2.0 && lo.x.abs().min(hi.x.abs()) < 60.0 && hi.y - lo.y > 1.5 && lo.y < 2.5;
            assert!(!across, "{p:?}");
        }
        for w in k.walls.iter() {
            assert!(!(w[1].min(w[3]) < 3.0 && w[1].max(w[3]) > -3.0 && w[0].abs() < 70.0), "{w:?}");
        }
        assert!(c.world.span_meshes[0].i.len() > 1000 && !lamps(&c.world.curves[0], &c.world.spans[0]).is_empty());
        // not a tunnel any more: everything as before
        assert!(c.set_piece("r1", 1, ""));
        assert!(c.world.spans[0].none() && hill(&c, 0.0) < 0.1 && c.world.holes.is_empty());
        // lowering the hill over a tunnel opens it
        run_all(&mut c, "undo").unwrap();
        assert!(!c.world.spans[0].none());
        c.s.terrain.as_mut().unwrap().edit(Vec2::splat(-90.0), Vec2::splat(90.0), |_, _, _, h, _| *h *= 0.3);
        c.commit("lower");
        assert!(c.world.spans[0].none() && hill(&c, 0.0) < 0.1);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn bridges_and_tunnels_by_themselves() {
        let mut c = ridge("spans");
        // a valley further on, the road over it
        c.s.terrain.as_mut().unwrap().edit(Vec2::new(110.0, -200.0), Vec2::new(170.0, 200.0), |p, _, _, h, _| *h = -8.0 * (1.0 - ((p.x - 140.0) / 25.0).powi(2)).max(0.0));
        c.commit("valley");
        assert_eq!(c.auto_spans("r1"), (1, 1));
        let s = &c.world.spans[0];
        assert!(s.bores.len() == 1 && s.decks.len() == 1, "{s:?}");
        let y = c.world.ground.as_ref().unwrap().sample(140.0, 0.0).unwrap().0;
        assert!(y < -7.0, "the valley stays under the bridge: {y}");
        // told twice it changes nothing
        let n = c.s.road("r1").unwrap().nodes.len();
        c.auto_spans("r1");
        assert!(c.s.road("r1").unwrap().nodes.len() <= n + 1);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_tunnel_from_a_map_goes_straight_through() {
        let mut c = ridge("tunnel_osm");
        for n in [1, 2] {
            c.s.edit_road("r1", |r| { r.nodes[n].x.insert("tunnel".into(), serde_json::json!(true)); });
        }
        c.world.sync(&c.s);
        c.lay_roads(&["r1".to_string()].into());
        let r = c.s.road("r1").unwrap();
        assert!(r.nodes.iter().all(|n| n.pos.y.abs() < 1.5), "{:?}", r.nodes.iter().map(|n| n.pos.y).collect::<Vec<_>>());
        assert!(c.world.spans[0].bores.len() == 1, "{:?}", c.world.spans[0]);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn marking_one_piece_leaves_the_others() {
        let mut c = templates::make("empty", project::tmp("pieces"), "a", "a").unwrap();
        run_all(&mut c, "road two_lane -200 0 -100 0 0 0 100 0 200 0").unwrap();
        let all = |c: &Core| (0..4).map(|n| c.piece_is("r1", n)).collect::<Vec<_>>();
        c.set_piece("r1", 0, "tunnel");
        c.set_piece("r1", 1, "tunnel");
        assert_eq!(all(&c), ["tunnel", "tunnel", "", ""]);
        c.set_piece("r1", 1, "bridge");
        assert_eq!(all(&c), ["tunnel", "bridge", "", ""]);
        c.set_piece("r1", 0, "");
        assert_eq!(all(&c), ["", "bridge", "", ""]);
        std::fs::remove_dir_all(&c.dir).unwrap();
    }
}
