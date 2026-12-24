//! The ground of a map made from nothing: heights and a kind per point, in
//! tiles that are shared until one is changed. The brushes work on it here;
//! what roads do to it on top is `shaped`.

use super::roads::Curve;
use glam::{Vec2, Vec3};
use serde_json::{json, Map, Value};
use std::path::Path;
use std::sync::Arc;

/// Points a side of a tile.
pub const TILE: usize = 64;

/// The ground kinds of the paint file, by number.
pub const KINDS: [&str; 9] = ["Grass", "Dry grass", "Dirt", "Gravel", "Sand", "Rock", "Asphalt", "Concrete", "Forest floor"];

#[derive(Clone, PartialEq)]
pub struct Tile {
    pub h: Vec<f32>,
    pub paint: Vec<u8>,
}

#[derive(Clone)]
pub struct Terrain {
    pub nx: usize,
    pub nz: usize,
    pub cell: f32,
    pub x0: f32,
    pub z0: f32,
    /// tiles a row and a column, the last ones partly used
    pub tx: usize,
    pub tz: usize,
    pub tiles: Arc<Vec<Arc<Tile>>>,
    pub heights: String,
    pub paint: String,
    x: Arc<Map<String, Value>>,
}

/// The most points a side: 4 km at 2 m is 2049.
pub const MAX_SIDE: usize = 2049;

impl Terrain {
    /// Level ground of `nx` x `nz` points round the origin.
    pub fn flat(nx: usize, nz: usize, cell: f32, y: f32, kind: u8) -> Terrain {
        let (tx, tz) = (nx.div_ceil(TILE), nz.div_ceil(TILE));
        let t = Arc::new(Tile { h: vec![y; TILE * TILE], paint: vec![kind; TILE * TILE] });
        Terrain {
            nx, nz, cell, x0: -((nx - 1) as f32) * cell * 0.5, z0: -((nz - 1) as f32) * cell * 0.5,
            tx, tz, tiles: Arc::new(vec![t; tx * tz]),
            heights: "terrain.f32".into(), paint: "terrain.u8".into(), x: Default::default(),
        }
    }

    pub fn same(&self, o: &Terrain) -> bool {
        Arc::ptr_eq(&self.tiles, &o.tiles) && (self.x0, self.z0, self.cell, self.nx, self.nz) == (o.x0, o.z0, o.cell, o.nx, o.nz)
    }

    pub fn load(v: &Value, dir: &Path) -> Result<Terrain, String> {
        let mut m = v.as_object().cloned().unwrap_or_default();
        let mut n = |k: &str, d: f64| m.remove(k).and_then(|v| v.as_f64()).unwrap_or(d);
        let (nx, nz) = (n("nx", 0.0) as usize, n("nz", 0.0) as usize);
        let (cell, x0, z0) = (n("cell", 4.0) as f32, n("x0", 0.0) as f32, n("z0", 0.0) as f32);
        if !(2..=8193).contains(&nx) || !(2..=8193).contains(&nz) || !(cell > 0.05) {
            return Err(format!("the ground's size {nx} x {nz} at {cell} m is not usable"));
        }
        let mut s = |k: &str, d: &str| m.remove(k).and_then(|v| v.as_str().map(str::to_string)).unwrap_or_else(|| d.into());
        let (hf, pf) = (s("heights", "terrain.f32"), s("paint", "terrain.u8"));
        for f in [&hf, &pf] {
            // a map somebody sent does not read outside its folder
            if f.contains("..") || f.contains(':') || f.starts_with(['/', '\\']) {
                return Err(format!("the ground file's name {f:?} is not usable"));
            }
        }
        let b = std::fs::read(dir.join(&hf)).map_err(|e| format!("the ground heights {hf} cannot be read: {e}"))?;
        if b.len() != nx * nz * 4 {
            return Err(format!("{hf} holds {} heights, {} expected", b.len() / 4, nx * nz));
        }
        let paint = std::fs::read(dir.join(&pf)).ok().filter(|p| p.len() == nx * nz).unwrap_or_else(|| vec![0; nx * nz]);
        let mut t = Terrain::flat(nx, nz, cell, 0.0, 0);
        (t.x0, t.z0, t.heights, t.paint, t.x) = (x0, z0, hf, pf, Arc::new(m));
        t.fill(|i, j| {
            let k = j * nx + i;
            let h = f32::from_le_bytes(b[k * 4..k * 4 + 4].try_into().unwrap());
            (if h.is_finite() { h } else { 0.0 }, paint[k].min(KINDS.len() as u8 - 1))
        });
        Ok(t)
    }

    pub fn to_json(&self) -> Value {
        let mut m = Map::new();
        m.insert("nx".into(), json!(self.nx));
        m.insert("nz".into(), json!(self.nz));
        m.insert("cell".into(), super::project::num(self.cell));
        m.insert("x0".into(), super::project::num(self.x0));
        m.insert("z0".into(), super::project::num(self.z0));
        m.insert("heights".into(), json!(self.heights));
        m.insert("paint".into(), json!(self.paint));
        m.extend((*self.x).clone());
        Value::Object(m)
    }

    /// The two files beside map.json.
    pub fn files(&self) -> [(String, Vec<u8>); 2] {
        let (mut h, mut p) = (Vec::with_capacity(self.nx * self.nz * 4), Vec::with_capacity(self.nx * self.nz));
        for j in 0..self.nz {
            for i in 0..self.nx {
                h.extend_from_slice(&self.h(i, j).to_le_bytes());
                p.push(self.kind(i, j));
            }
        }
        [(self.heights.clone(), h), (self.paint.clone(), p)]
    }

    /// Every point from `f(i, j)` = (height, kind).
    pub fn fill(&mut self, mut f: impl FnMut(usize, usize) -> (f32, u8)) {
        let mut v = Vec::with_capacity(self.tx * self.tz);
        for tz in 0..self.tz {
            for tx in 0..self.tx {
                let mut t = Tile { h: vec![0.0; TILE * TILE], paint: vec![0; TILE * TILE] };
                for j in 0..TILE {
                    for i in 0..TILE {
                        let (gi, gj) = ((tx * TILE + i).min(self.nx - 1), (tz * TILE + j).min(self.nz - 1));
                        (t.h[j * TILE + i], t.paint[j * TILE + i]) = f(gi, gj);
                    }
                }
                v.push(Arc::new(t));
            }
        }
        self.tiles = Arc::new(v);
    }

    #[inline]
    fn at(&self, i: usize, j: usize) -> (&Tile, usize) {
        (&self.tiles[(j / TILE) * self.tx + i / TILE], (j % TILE) * TILE + i % TILE)
    }

    #[inline]
    pub fn h(&self, i: usize, j: usize) -> f32 {
        let (t, k) = self.at(i, j);
        t.h[k]
    }

    #[inline]
    pub fn kind(&self, i: usize, j: usize) -> u8 {
        let (t, k) = self.at(i, j);
        t.paint[k]
    }

    pub fn world(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new(self.x0 + i as f32 * self.cell, self.z0 + j as f32 * self.cell)
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new((self.nx - 1) as f32, (self.nz - 1) as f32) * self.cell
    }

    pub fn inside(&self, x: f32, z: f32) -> bool {
        let (s, p) = (self.size(), Vec2::new(x - self.x0, z - self.z0));
        p.x >= 0.0 && p.y >= 0.0 && p.x <= s.x && p.y <= s.y
    }

    /// Height and normal on the drawn triangles (the diagonal goes from
    /// (0, 0) to (1, 1) of each square, as `mesh` cuts it).
    pub fn sample(&self, x: f32, z: f32) -> Option<(f32, Vec3, u8)> {
        if !self.inside(x, z) {
            return None;
        }
        let (fx, fz) = ((x - self.x0) / self.cell, (z - self.z0) / self.cell);
        let (i, j) = ((fx as usize).min(self.nx - 2), (fz as usize).min(self.nz - 2));
        let (u, v) = (fx - i as f32, fz - j as f32);
        let (a, b, c, d) = (self.h(i, j), self.h(i + 1, j), self.h(i, j + 1), self.h(i + 1, j + 1));
        let (gx, gz) = if u >= v { (b - a, d - b) } else { (d - c, c - a) };
        let kind = self.kind(i + (u > 0.5) as usize, j + (v > 0.5) as usize);
        Some((a + gx * u + gz * v, Vec3::new(-gx, self.cell, -gz).normalize(), kind))
    }

    /// The points within the box, clipped to the ground.
    fn span(&self, lo: Vec2, hi: Vec2) -> (std::ops::Range<usize>, std::ops::Range<usize>) {
        let f = |a: f32, b: f32, o: f32, n: usize| {
            let lo = ((a - o) / self.cell).ceil().max(0.0) as usize;
            let hi = ((b - o) / self.cell).floor();
            lo.min(n)..if hi < 0.0 { 0 } else { (hi as usize + 1).min(n) }
        };
        (f(lo.x, hi.x, self.x0, self.nx), f(lo.y, hi.y, self.z0, self.nz))
    }

    /// Runs `f(where, height, kind)` over the points in a box; a tile is
    /// made a new one only when something in it changed.
    pub fn edit(&mut self, lo: Vec2, hi: Vec2, mut f: impl FnMut(Vec2, usize, usize, &mut f32, &mut u8)) {
        let (is, js) = self.span(lo, hi);
        if is.is_empty() || js.is_empty() {
            return;
        }
        let me = self.clone_grid();
        let tiles = Arc::make_mut(&mut self.tiles);
        for tz in js.start / TILE..=(js.end - 1) / TILE {
            for tx in is.start / TILE..=(is.end - 1) / TILE {
                let slot = &mut tiles[tz * me.0 + tx];
                let mut new: Option<Tile> = None;
                for j in js.start.max(tz * TILE)..js.end.min((tz + 1) * TILE) {
                    for i in is.start.max(tx * TILE)..is.end.min((tx + 1) * TILE) {
                        let k = (j % TILE) * TILE + i % TILE;
                        let src = new.as_ref().unwrap_or(slot);
                        let (h0, p0) = (src.h[k], src.paint[k]);
                        let (mut h, mut p) = (h0, p0);
                        f(Vec2::new(me.1 + i as f32 * me.3, me.2 + j as f32 * me.3), i, j, &mut h, &mut p);
                        if h != h0 || p != p0 {
                            let t = new.get_or_insert_with(|| (**slot).clone());
                            (t.h[k], t.paint[k]) = (h, p);
                        }
                    }
                }
                if let Some(t) = new {
                    *slot = Arc::new(t);
                }
            }
        }
    }

    fn clone_grid(&self) -> (usize, f32, f32, f32) {
        (self.tx, self.x0, self.z0, self.cell)
    }
}

/// What a press of the ground tool does.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Brush {
    Raise,
    Lower,
    Smooth,
    Flatten,
    Noise,
    Paint,
}

/// 1 in the middle of a brush, 0 at its edge. `hard` 0..1: how much of it
/// is level.
fn falloff(d: f32, r: f32, hard: f32) -> f32 {
    let t = ((d / r - hard) / (1.0 - hard).max(0.02)).clamp(0.0, 1.0);
    let s = 1.0 - t;
    s * s * (3.0 - 2.0 * s)
}

fn hash(i: i32, j: i32, s: u32) -> f32 {
    let mut h = (i as u32).wrapping_mul(0x9E37_79B1) ^ (j as u32).wrapping_mul(0x85EB_CA77) ^ s.wrapping_mul(0xC2B2_AE3D);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    h = h.wrapping_mul(0x297A_2D39);
    h ^= h >> 15;
    h as f32 / u32::MAX as f32 * 2.0 - 1.0
}

/// Smooth noise, -1..1, one bump per unit.
pub fn noise(x: f32, z: f32, seed: u32) -> f32 {
    let (i, j) = (x.floor(), z.floor());
    let (u, v) = (x - i, z - j);
    let (u, v) = (u * u * u * (u * (u * 6.0 - 15.0) + 10.0), v * v * v * (v * (v * 6.0 - 15.0) + 10.0));
    let (i, j) = (i as i32, j as i32);
    let a = hash(i, j, seed) + (hash(i + 1, j, seed) - hash(i, j, seed)) * u;
    let b = hash(i, j + 1, seed) + (hash(i + 1, j + 1, seed) - hash(i, j + 1, seed)) * u;
    a + (b - a) * v
}

/// Hills: noise over noise, -1..1, the largest bumps `size` metres.
pub fn hills(x: f32, z: f32, size: f32, octaves: u32, seed: u32) -> f32 {
    let (mut f, mut a, mut s, mut n) = (1.0 / size, 1.0, 0.0, 0.0);
    for o in 0..octaves {
        s += a * noise(x * f, z * f, seed + o * 131);
        n += a;
        f *= 2.03;
        a *= 0.45;
    }
    s / n
}

#[derive(Clone, Copy, Debug)]
pub struct Stroke {
    pub brush: Brush,
    pub at: Vec2,
    pub radius: f32,
    /// 0..1
    pub strength: f32,
    pub hard: f32,
    /// the ground kind painted
    pub kind: u8,
    /// the height flattened to
    pub level: f32,
    pub seed: u32,
}

impl Terrain {
    /// One moment (`dt` seconds) of a brush held down.
    pub fn stroke(&mut self, s: &Stroke, dt: f32) {
        let r = s.radius.max(self.cell * 0.6);
        let old = matches!(s.brush, Brush::Smooth).then(|| self.clone());
        let (nx, nz, cell) = (self.nx, self.nz, self.cell);
        // metres a second at full strength: a big brush moves more
        let rate = (2.0 + r * 0.25) * s.strength * dt;
        let ease = 1.0 - (-8.0 * s.strength * dt).exp();
        self.edit(s.at - Vec2::splat(r), s.at + Vec2::splat(r), |p, i, j, h, k| {
            let d = p.distance(s.at);
            if d >= r {
                return;
            }
            let w = falloff(d, r, s.hard);
            match s.brush {
                Brush::Raise => *h += rate * w,
                Brush::Lower => *h -= rate * w,
                Brush::Flatten => *h += (s.level - *h) * ease * w,
                Brush::Noise => *h += hills(p.x, p.y, (r * 0.6).max(cell * 4.0), 4, s.seed) * rate * 2.0 * w,
                Brush::Smooth => {
                    let o = old.as_ref().unwrap();
                    let (mut a, mut n) = (0.0, 0.0);
                    for dj in -1i32..=1 {
                        for di in -1i32..=1 {
                            let (x, z) = (i as i32 + di, j as i32 + dj);
                            if x >= 0 && z >= 0 && (x as usize) < nx && (z as usize) < nz {
                                a += o.h(x as usize, z as usize);
                                n += 1.0;
                            }
                        }
                    }
                    *h += (a / n - *h) * (ease * 1.6).min(1.0) * w;
                }
                // (a clean edge: paint is one kind a point)
                Brush::Paint => {
                    if d < r * (0.75 + 0.25 * hash(i as i32, j as i32, 7)) || d < r * s.hard {
                        *k = s.kind;
                    }
                }
            }
        });
    }

    /// A slope from `a` to `b` (heights included), `width` wide.
    pub fn ramp(&mut self, a: Vec3, b: Vec3, width: f32, blend: f32) {
        let (p, q) = (Vec2::new(a.x, a.z), Vec2::new(b.x, b.z));
        let (d, len) = (q - p, p.distance(q).max(0.1));
        let half = width * 0.5;
        let m = Vec2::splat(half + blend);
        self.edit(p.min(q) - m, p.max(q) + m, |c, _, _, h, _| {
            let t = ((c - p).dot(d) / (len * len)).clamp(0.0, 1.0);
            let dist = c.distance(p + d * t);
            if dist < half + blend {
                let w = falloff(dist, half + blend, half / (half + blend));
                *h += (a.y + (b.y - a.y) * t - *h) * w;
            }
        });
    }
}

/// How far under a road the ground lies.
pub const UNDER: f32 = 0.12;

/// What the roads want of the ground: per tile, for each point the height
/// and how much of it (0: nothing, 1: all). It goes by the roads alone, so
/// shaping the ground does not make it again.
#[derive(Clone, Default)]
pub struct Bed {
    pub tiles: Vec<Option<Arc<Vec<(f32, f32)>>>>,
}

/// Under a road the ground is level with it, and beside it goes back to what
/// it was within the road's `shape_terrain`.
/// (Not where a road runs over a bridge or through a tunnel.)
pub fn bed(t: &Terrain, roads: &[(Arc<Curve>, f32, super::spans::Spans)]) -> Bed {
    let n = t.tiles.len();
    // (weight x height, weight, share, the lowest road over it)
    type Sum = Vec<(f32, f32, f32, f32)>;
    let mut sum: Vec<Option<Sum>> = vec![None; n];
    // level past the edge for one square, so no triangle under the road has
    // a corner that is not
    let flat = t.cell * 1.45 + 0.6;
    let inset = super::spans::inset(t.cell);
    for (c, reach, spans) in roads {
        if *reach <= 0.0 || c.s.len() < 2 {
            continue;
        }
        // this road's closest place to each point: how far, its height, how
        // far past the level strip
        let mut mine: Vec<Option<Vec<(f32, f32, f32)>>> = vec![None; n];
        for w in c.s.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            if spans.free(a.s, b.s, inset) {
                continue;
            }
            let r = a.width.max(b.width) * 0.5 + flat + reach;
            let (p, q) = (Vec2::new(a.pos.x, a.pos.z), Vec2::new(b.pos.x, b.pos.z));
            let d = q - p;
            let l2 = d.length_squared().max(1e-6);
            let (is, js) = t.span(p.min(q) - Vec2::splat(r), p.max(q) + Vec2::splat(r));
            for j in js {
                for i in is.clone() {
                    let g = t.world(i, j);
                    let u = (g - p).dot(d) / l2;
                    // (past a tunnel's mouth the road has no say)
                    if !spans.bores.is_empty() {
                        let s = a.s + (b.s - a.s) * u;
                        if spans.inside(s, inset) {
                            continue;
                        }
                    }
                    let u = u.clamp(0.0, 1.0);
                    let c = p + d * u;
                    let half = (a.width + (b.width - a.width) * u) * 0.5;
                    let dist = g.distance(c);
                    if dist > half + flat + reach {
                        continue;
                    }
                    let e = &mut mine[(j / TILE) * t.tx + i / TILE].get_or_insert_with(|| vec![(f32::MAX, 0.0, 0.0); TILE * TILE])[(j % TILE) * TILE + i % TILE];
                    if dist >= e.0 {
                        continue;
                    }
                    // the road's height there, its banking carried on past
                    // the edge as far as the ground is level with it
                    let right = a.right.lerp(b.right, u);
                    let side = (g - c).dot(Vec2::new(right.x, right.z)).clamp(-half - 1.0, half + 1.0);
                    let bank = (a.bank + (b.bank - a.bank) * u).to_radians().tan();
                    *e = (dist, a.pos.y + (b.pos.y - a.pos.y) * u - side * bank - UNDER, (dist - half - flat).max(0.0));
                }
            }
        }
        for (m, s) in mine.into_iter().zip(&mut sum) {
            let Some(m) = m else { continue };
            let s = s.get_or_insert_with(|| vec![(0.0, 0.0, 0.0, f32::MAX); TILE * TILE]);
            for ((dist, y, over), e) in m.into_iter().zip(s) {
                if dist == f32::MAX {
                    continue;
                }
                // under a road the lowest one counts: a bridge's road does
                // not lift the ground under it
                if over == 0.0 {
                    e.3 = e.3.min(y);
                }
                // roads that meet share the ground between them
                let w = 1.0 / (over + 0.05).powi(2);
                e.0 += w * y;
                e.1 += w;
                e.2 = e.2.max(1.0 - over / reach);
            }
        }
    }
    Bed {
        tiles: sum.into_iter().map(|s| s.map(|s| Arc::new(s.into_iter().map(|(y, w, m, low)| {
            let m = m.clamp(0.0, 1.0);
            (if low < f32::MAX { low } else if w > 0.0 { y / w } else { 0.0 }, m * m * (3.0 - 2.0 * m))
        }).collect()))).collect(),
    }
}

impl Bed {
    /// Tiles as good as the ones of `old` become those.
    pub fn settle(&mut self, old: &Bed) {
        if old.tiles.len() != self.tiles.len() {
            return;
        }
        for (a, b) in self.tiles.iter_mut().zip(&old.tiles) {
            if let (Some(x), Some(y)) = (&a, b) {
                if x.iter().zip(y.iter()).all(|(p, q)| (p.0 - q.0).abs() < 0.002 && (p.1 - q.1).abs() < 0.001) {
                    *a = b.clone();
                }
            }
        }
    }

    /// The ground with the roads laid in; tiles nothing changed for are the
    /// ones of `old` (the ground, the bed and what came of them last time).
    pub fn lay(&self, t: &Terrain, old: Option<(&Terrain, &Bed, &Terrain)>) -> Terrain {
        let mut out = t.clone();
        let same = |a: &Option<Arc<Vec<(f32, f32)>>>, b: &Option<Arc<Vec<(f32, f32)>>>| match (a, b) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        };
        let old = old.filter(|o| o.0.tiles.len() == t.tiles.len() && o.1.tiles.len() == t.tiles.len() && o.2.tiles.len() == t.tiles.len());
        let tiles = Arc::make_mut(&mut out.tiles);
        for (i, b) in self.tiles.iter().enumerate() {
            if let Some((r, s, g)) = old.filter(|o| Arc::ptr_eq(&o.0.tiles[i], &t.tiles[i]) && same(&o.1.tiles[i], b)) {
                let _ = (r, s);
                tiles[i] = g.tiles[i].clone();
                continue;
            }
            let Some(b) = b else { continue };
            let mut n = (*tiles[i]).clone();
            for (h, (y, m)) in n.h.iter_mut().zip(b.iter()) {
                *h += (y - *h) * m;
            }
            tiles[i] = Arc::new(n);
        }
        out
    }
}

/// The ground with the roads laid into it.
#[cfg(test)]
pub fn shaped(t: &Terrain, roads: &[(Arc<Curve>, f32)]) -> Terrain {
    bed(t, &roads.iter().map(|r| (r.0.clone(), r.1, Default::default())).collect::<Vec<_>>()).lay(t, None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_changed_tile_is_a_new_one_the_rest_are_shared() {
        let a = Terrain::flat(200, 130, 2.0, 1.0, 0);
        assert_eq!((a.tx, a.tz), (4, 3));
        let mut b = a.clone();
        b.stroke(&Stroke { brush: Brush::Raise, at: Vec2::new(-190.0, -120.0), radius: 8.0, strength: 1.0, hard: 0.0, kind: 0, level: 0.0, seed: 1 }, 0.5);
        let new = a.tiles.iter().zip(b.tiles.iter()).filter(|(x, y)| !Arc::ptr_eq(x, y)).count();
        assert_eq!(new, 1);
        assert!(b.sample(-190.0, -120.0).unwrap().0 > 1.3);
        assert_eq!(b.sample(50.0, 50.0).unwrap().0, 1.0);
        assert_eq!(a.sample(-190.0, -120.0).unwrap().0, 1.0);
        assert!(!a.same(&b));
    }

    #[test]
    fn files_and_back() {
        let d = super::super::project::tmp("ground");
        let mut t = Terrain::flat(70, 66, 3.0, 0.0, 2);
        t.fill(|i, j| (i as f32 + j as f32 * 0.5, ((i + j) % 9) as u8));
        for (n, b) in t.files() {
            std::fs::write(d.join(n), b).unwrap();
        }
        let u = Terrain::load(&t.to_json(), &d).unwrap();
        assert_eq!((u.nx, u.nz, u.cell, u.x0), (70, 66, 3.0, t.x0));
        for (i, j) in [(0, 0), (69, 65), (64, 3), (63, 64)] {
            assert_eq!((u.h(i, j), u.kind(i, j)), (t.h(i, j), t.kind(i, j)));
        }
        assert!(Terrain::load(&json!({"nx": 70, "nz": 66, "cell": 3.0, "heights": "..\\x"}), &d).is_err());
        std::fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn ramp_and_flatten() {
        let mut t = Terrain::flat(129, 129, 2.0, 0.0, 0);
        t.ramp(Vec3::new(-50.0, 0.0, 0.0), Vec3::new(50.0, 10.0, 0.0), 12.0, 10.0);
        assert!((t.sample(0.0, 0.0).unwrap().0 - 5.0).abs() < 0.2);
        assert!((t.sample(0.0, 4.0).unwrap().0 - 5.0).abs() < 0.3);
        assert_eq!(t.sample(0.0, 60.0).unwrap().0, 0.0);
        for _ in 0..200 {
            t.stroke(&Stroke { brush: Brush::Flatten, at: Vec2::ZERO, radius: 20.0, strength: 1.0, hard: 0.5, kind: 0, level: 3.0, seed: 0 }, 0.02);
        }
        assert!((t.sample(0.0, 0.0).unwrap().0 - 3.0).abs() < 0.05);
    }
}
