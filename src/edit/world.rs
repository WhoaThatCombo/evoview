//! What a map's parts make together: the ground with the roads in it, the
//! roads' curves and shapes, and where a ray or a wheel meets them. Only
//! what changed is made again (`sync`).

use super::library::Library;
use super::mesh::{mat, Mesh};
use super::project::{Junction, Object, Road, State};
use super::roads::{self, Curve};
use super::terrain::{self, Terrain};
use super::water::Water;
use crate::track::{Collision, SurfaceDef};
use crate::trackdrive::Ground;
use glam::{Vec2, Vec3};
use std::collections::HashMap;
use std::sync::Arc;

const CELL: f32 = 12.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum On {
    /// the track the map is based on
    Base,
    /// the map's own ground, its kind
    Ground(u8),
    /// a road (its number in the list), metres right of its middle, metres along
    Road(usize, f32, f32),
    /// nothing there: the level everything else is on
    Nothing,
}

#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub p: Vec3,
    pub n: Vec3,
    pub on: On,
}

/// A road joined to one: which, where, and whether the one asked for ends there.
#[derive(Clone, Copy, Debug)]
struct Join {
    road: usize,
    at: Vec3,
    ends_here: bool,
}

fn joined(i: usize, roads: &[Arc<Road>], js: &[Arc<Junction>]) -> Vec<Join> {
    let mut out = Vec::new();
    for j in js {
        let Some(me) = j.ends.iter().find(|e| e.0 == roads[i].id) else { continue };
        for e in j.ends.iter().filter(|e| e.0 != roads[i].id) {
            if let Some(road) = roads.iter().position(|r| r.id == e.0) {
                // (one ends on the other: the one that ends gives way)
                let gives = super::ops::node_no(&me.1).is_none() && super::ops::node_no(&e.1).is_some();
                out.push(Join { road, at: j.pos, ends_here: gives });
            }
        }
    }
    out
}

#[derive(Clone)]
pub struct World {
    joins: Vec<Vec<Join>>,
    join_keys: HashMap<usize, Vec<(usize, Vec3, bool, usize)>>,
    pub roads: Vec<Arc<Road>>,
    pub curves: Vec<Arc<Curve>>,
    pub meshes: Vec<Arc<Mesh>>,
    junctions: Vec<Arc<Junction>>,
    pub junction_meshes: Vec<Arc<Mesh>>,
    /// per road: where it runs over and through the land, how that looks
    pub spans: Vec<super::spans::Spans>,
    pub span_meshes: Vec<Arc<Mesh>>,
    /// squares of the ground that are open: a tunnel's mouth
    pub holes: std::collections::HashSet<(u32, u32)>,
    /// the ground as drawn: the map's with the roads laid in
    pub ground: Option<Terrain>,
    /// the map's own, as drawn
    drawn: Option<Terrain>,
    /// that with the beds of its waters: what roads are laid into
    raw: Option<Terrain>,
    /// the waters there are, and what they were read from
    pub water: Option<Arc<Water>>,
    waters: (Vec<Arc<Object>>, Option<f32>),
    /// how each of them looks, and how they go on past the map's edge
    pub water_meshes: Vec<Arc<Mesh>>,
    pub bed: terrain::Bed,
    grid: Arc<HashMap<(i32, i32), Vec<(u32, u32)>>>,
    pub base: Option<Arc<Ground>>,
    /// the way round the track the map is based on
    pub guides: Vec<Arc<Curve>>,
    /// where nothing is: the level clicked on
    pub level: f32,
    /// counts up with every change of the roads / the ground
    pub rev: u64,
    /// where the last changes were: (rev, from, to)
    log: Vec<(u64, Vec2, Vec2)>,
    log_from: u64,
}

impl World {
    pub fn new() -> World {
        World {
            joins: Vec::new(), join_keys: HashMap::new(), roads: Vec::new(), curves: Vec::new(), meshes: Vec::new(), junctions: Vec::new(), junction_meshes: Vec::new(),
            spans: Vec::new(), span_meshes: Vec::new(), holes: Default::default(),
            ground: None, drawn: None, raw: None, water: None, waters: Default::default(), water_meshes: Vec::new(), bed: Default::default(), grid: Default::default(), base: None, guides: Vec::new(), level: 0.0, rev: 0, log: Vec::new(), log_from: 0,
        }
    }

    fn same_water(&self, s: &State) -> bool {
        let mut l = s.objects.iter().filter(|o| super::waters::is_water(o));
        self.waters.0.iter().all(|a| l.next().is_some_and(|b| Arc::ptr_eq(a, b))) && l.next().is_none() && (self.waters.0.is_empty() || self.waters.1 == sea(s))
    }

    /// Is it what `s` makes: the roads / the crossings and the ground?
    pub fn fits(&self, s: &State) -> (bool, bool) {
        let roads = self.roads.len() == s.roads.len() && self.roads.iter().zip(s.roads.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let j = self.junctions.len() == s.junctions.len() && self.junctions.iter().zip(s.junctions.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let t = match (&self.drawn, &s.terrain) {
            (Some(a), Some(b)) => a.same(b),
            (None, None) => true,
            _ => false,
        };
        (roads, j && t && self.same_water(s))
    }

    /// Brings everything up to `s`; true when a road or the ground changed.
    pub fn sync(&mut self, s: &State) -> bool {
        let same_roads = self.roads.len() == s.roads.len() && self.roads.iter().zip(s.roads.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let same_j = self.junctions.len() == s.junctions.len() && self.junctions.iter().zip(s.junctions.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let same_d = match (&self.drawn, &s.terrain) {
            (Some(a), Some(b)) => a.same(b),
            (None, None) => true,
            _ => false,
        };
        let same_w = self.same_water(s);
        let same_t = same_d && same_w;
        if same_roads && same_j && same_t {
            return false;
        }
        // the land with the waters' beds in it
        let land: Option<Terrain> = if same_t { self.raw.clone() } else {
            let mut broad = None;
            if !same_w || !same_d {
                self.waters = (s.objects.iter().filter(|o| super::waters::is_water(o)).cloned().collect(), sea(s));
                let cell = s.terrain.as_ref().map_or(0.0, |t| t.cell);
                let read = |least: f32| super::waters::read(&self.waters.0, self.waters.1, least).filter(|_| s.terrain.is_some());
                if !same_w || self.water.is_none() {
                    self.water = read(0.0).map(Arc::new);
                }
                // (a brook as wide as this ground can show)
                broad = if self.water.is_some() { read(cell * 1.3) } else { None };
            }
            let new = s.terrain.as_ref().map(|t| {
                let old = match (&self.drawn, &self.raw) { (Some(a), Some(b)) => Some((a, same_w, b)), _ => None };
                super::waters::carve(t, broad.as_ref(), old)
            });
            self.water_meshes = match (&broad, &new) { (Some(w), Some(t)) => water_meshes(w, t), _ => Vec::new() };
            self.drawn = s.terrain.clone();
            new
        };
        let was_ground = self.ground.clone();
        let mut made: Vec<Option<Arc<Mesh>>> = self.meshes.iter().cloned().map(Some).collect();
        let mut near: Vec<(Vec2, Vec2)> = Vec::new();
        let span = |c: &Curve| c.s.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), s| (a.min(Vec2::new(s.pos.x, s.pos.z)), b.max(Vec2::new(s.pos.x, s.pos.z))));
        if !same_roads {
            // the roads that go and the ones that come
            for (r, c) in self.roads.iter().zip(&self.curves) {
                if !s.roads.iter().any(|n| Arc::ptr_eq(n, r)) {
                    near.push(span(c));
                }
            }
            let old: HashMap<*const Road, usize> = self.roads.iter().enumerate().map(|(i, r)| (Arc::as_ptr(r), i)).collect();
            let (mut c, mut m) = (Vec::new(), Vec::new());
            for r in s.roads.iter() {
                match old.get(&Arc::as_ptr(r)) {
                    Some(&i) => {
                        c.push(self.curves[i].clone());
                        m.push(Some(self.meshes[i].clone()));
                    }
                    None => {
                        m.push(None);
                        c.push(Arc::new(match (&self.base, &s.terrain) {
                            (Some(b), None) => Curve::laid(r, &|x, y, z| b.probe(x, z, y).map(|h| h.y)),
                            _ => Curve::new(r),
                        }));
                        near.push(span(&c[c.len() - 1]));
                    }
                }
            }
            (self.curves, made, self.roads) = (c, m, s.roads.to_vec());
            let mut grid: HashMap<(i32, i32), Vec<(u32, u32)>> = HashMap::new();
            for (ri, c) in self.curves.iter().enumerate() {
                for i in 0..c.s.len().saturating_sub(1) {
                    let (a, b) = (&c.s[i], &c.s[i + 1]);
                    let r = a.width.max(b.width) * 0.5 + 6.5;
                    let g = |v: f32| (v / CELL).floor() as i32;
                    for z in g(a.pos.z.min(b.pos.z) - r)..=g(a.pos.z.max(b.pos.z) + r) {
                        for x in g(a.pos.x.min(b.pos.x) - r)..=g(a.pos.x.max(b.pos.x) + r) {
                            grid.entry((x, z)).or_default().push((ri as u32, i as u32));
                        }
                    }
                }
            }
            self.grid = Arc::new(grid);
        }
        // where roads run over and through the land: by the land as it is
        // without them
        let spans: Vec<super::spans::Spans> = self.roads.iter().zip(&self.curves).map(|(r, c)| land.as_ref().map_or(Default::default(), |t| super::spans::spans(r, c, t))).collect();
        let same_spans = spans == self.spans || (spans.len() != self.spans.len() && same_roads);
        for (i, (a, m)) in spans.iter().zip(made.iter_mut()).enumerate() {
            if self.spans.get(i).is_some_and(|b| b != a) || (self.spans.len() != spans.len() && !a.none()) {
                *m = None;
            }
        }
        self.spans = spans;
        if !same_roads || !same_j || !same_spans {
            self.junctions = s.junctions.to_vec();
            // what each road is joined to; a road whose joins (or the roads
            // there) are others now is drawn anew
            let joins: Vec<Vec<Join>> = (0..self.roads.len()).map(|i| joined(i, &self.roads, &self.junctions)).collect();
            for (i, j) in joins.iter().enumerate() {
                let now: Vec<(usize, Vec3, bool, usize)> = j.iter().map(|j| (Arc::as_ptr(&self.curves[j.road]) as usize, j.at, j.ends_here, j.road)).collect();
                let was = self.join_keys.get(&(Arc::as_ptr(&self.roads[i]) as usize));
                if was != Some(&now) && !(was.is_none() && now.is_empty()) {
                    made[i] = None;
                }
            }
            self.join_keys = joins.iter().enumerate().map(|(i, j)| (Arc::as_ptr(&self.roads[i]) as usize, j.iter().map(|j| (Arc::as_ptr(&self.curves[j.road]) as usize, j.at, j.ends_here, j.road)).collect())).collect();
            self.joins = joins;
            self.meshes = (0..self.roads.len()).map(|i| made[i].take().unwrap_or_else(|| Arc::new(self.road_mesh(i, land.as_ref())))).collect();
            self.junction_meshes = self.junctions.iter().map(|j| Arc::new(roads::junction_mesh(j, &self.roads, &self.curves))).collect();
        }
        // where the paint changed, the strips beside the roads there go with it
        if let (true, false, Some(old), Some(new)) = (same_roads, same_t, &self.raw, &land) {
            if old.tiles.len() == new.tiles.len() && old.nx == new.nx {
                let side = terrain::TILE as f32 * new.cell;
                let gone: std::collections::HashSet<(i32, i32)> = old.tiles.iter().zip(new.tiles.iter()).enumerate()
                    .filter(|(_, (a, b))| !Arc::ptr_eq(a, b) && a.paint != b.paint).map(|(i, _)| ((i % new.tx) as i32, (i / new.tx) as i32)).collect();
                let mut redo = Vec::new();
                for (i, c) in self.curves.iter().enumerate().filter(|_| !gone.is_empty()) {
                    if c.s.iter().step_by(4).any(|s| gone.contains(&(((s.pos.x - new.x0) / side) as i32, ((s.pos.z - new.z0) / side) as i32))) {
                        redo.push(i);
                    }
                }
                for i in redo {
                    self.meshes[i] = Arc::new(self.road_mesh(i, land.as_ref()));
                }
            }
        }
        if !same_roads || !same_t {
            let was = (self.raw.take(), std::mem::take(&mut self.bed), self.ground.take());
            let raw = land.clone();
            self.ground = raw.as_ref().map(|t| {
                let grid = |a: &Terrain| (a.nx, a.nz, a.cell, a.x0, a.z0);
                let fits = was.0.as_ref().is_some_and(|o| grid(o) == grid(t));
                self.bed = if same_roads && same_spans && fits {
                    was.1.clone()
                } else {
                    let list: Vec<(Arc<Curve>, f32, super::spans::Spans)> = self.curves.iter().zip(&self.roads).zip(&self.spans).map(|((c, r), s)| (c.clone(), r.shape_terrain, s.clone())).collect();
                    let mut b = terrain::bed(t, &list);
                    if fits {
                        b.settle(&was.1);
                    }
                    b
                };
                self.bed.lay(t, match (&was.0, &was.2) { (Some(r), Some(g)) if fits => Some((r, &was.1, g)), _ => None })
            });
            self.raw = raw;
            if let (Some(_), Some(g), Some(r), Some(d)) = (&self.water, &mut self.ground, &self.raw, &self.drawn) {
                dry_banks(g, r, d);
            }
            // over the tunnels, and at their mouths
            self.holes.clear();
            let mut meshes = Vec::with_capacity(self.curves.len());
            let none = Arc::new(Mesh::default());
            for (c, s) in self.curves.iter().zip(&self.spans) {
                match self.ground.as_mut().filter(|_| !s.none()) {
                    Some(g) => {
                        super::spans::cover(g, c, s);
                        super::spans::holes(g, c, s, &mut self.holes);
                        meshes.push(Arc::new(super::spans::mesh(c, s, g)));
                    }
                    None => meshes.push(none.clone()),
                }
            }
            self.span_meshes = meshes;
        }
        self.rev += 1;
        near.iter_mut().for_each(|n| *n = (n.0 - Vec2::splat(20.0), n.1 + Vec2::splat(20.0)));
        // the ground's tiles that are others now
        if let Some(g) = &self.ground {
            let side = Vec2::splat(terrain::TILE as f32 * g.cell);
            let was = was_ground.as_ref().filter(|w| w.tiles.len() == g.tiles.len());
            for i in 0..g.tiles.len() {
                if was.map_or(true, |w| !Arc::ptr_eq(&w.tiles[i], &g.tiles[i])) {
                    let lo = Vec2::new(g.x0, g.z0) + Vec2::new((i % g.tx) as f32, (i / g.tx) as f32) * side;
                    near.push((lo, lo + side));
                }
            }
        }
        let rev = self.rev;
        self.log.extend(near.into_iter().map(|(a, b)| (rev, a, b)));
        let n = self.log.len();
        if n > 4096 {
            // (older ones are taken as everywhere)
            self.log_from = self.log[n - 2048].0;
            self.log.drain(..n - 2048);
        }
        true
    }

    /// Did the ground or a road change within a box since `rev`?
    pub fn changed(&self, rev: u64, lo: Vec2, hi: Vec2) -> bool {
        rev < self.log_from || self.log.iter().rev().take_while(|l| l.0 > rev).any(|l| l.1.x <= hi.x && l.2.x >= lo.x && l.1.y <= hi.y && l.2.y >= lo.y)
    }

    fn road_mesh(&self, i: usize, land: Option<&Terrain>) -> Mesh {
        let j = &self.joins[i];
        roads::mesh(&self.roads[i], &self.curves[i], &|x, z| match land {
            Some(t) => t.sample(x, z).map(|h| h.2),
            None => self.base.as_ref()?.paint_at(x, z, self.curves[i].nearest(Vec3::new(x, 0.0, z)).map_or(f32::MAX, |(k, u, _)| self.curves[i].lerp(k, u).pos.y + 2.0)),
        }, &|p| self.on_joined(i, p), j.iter().any(|j| j.ends_here), self.spans.get(i).unwrap_or(&Default::default()))
    }

    /// How high a road joined to road `i` is at `p`, if `p` lies on one near
    /// where they join.
    fn on_joined(&self, i: usize, p: Vec3) -> Option<f32> {
        self.joins[i].iter().filter(|j| super::ops::flat(j.at, p) < 90.0).find_map(|j| {
            let (k, u, side) = self.curves[j.road].nearest(p)?;
            let s = self.curves[j.road].lerp(k, u);
            (side.abs() < s.width * 0.5 && super::ops::flat(s.pos, p) < s.width * 0.5 + 0.1 && (s.pos.y - p.y).abs() < 2.5).then(|| s.at(side, 0.0).y)
        })
    }

    /// The road surface at a spot, no higher than `top`.
    fn road_at(&self, x: f32, z: f32, top: f32) -> Option<(f32, Vec3, On)> {
        let l = self.grid.get(&((x / CELL).floor() as i32, (z / CELL).floor() as i32))?;
        let q = Vec2::new(x, z);
        let mut best: Option<(f32, Vec3, On)> = None;
        for &(ri, i) in l {
            let c = &self.curves[ri as usize];
            let (a, b) = (&c.s[i as usize], &c.s[i as usize + 1]);
            let (p, d) = (Vec2::new(a.pos.x, a.pos.z), Vec2::new(b.pos.x - a.pos.x, b.pos.z - a.pos.z));
            let u = (q - p).dot(d) / d.length_squared().max(1e-6);
            if !(-0.05..=1.05).contains(&u) {
                continue;
            }
            let s = c.lerp(i as usize, u.clamp(0.0, 1.0));
            let side = (Vec3::new(x, 0.0, z) - Vec3::new(s.pos.x, 0.0, s.pos.z)).dot(s.right);
            let r = &self.roads[ri as usize];
            if side.abs() > s.width * 0.5 + roads::rim_width(roads::edge_at(r, s.node, side)) {
                continue;
            }
            let k = s.bank.to_radians().tan();
            let y = s.pos.y - side * k;
            if y <= top && best.map_or(true, |b| y > b.0) {
                let slope = (b.pos.y - a.pos.y) / d.length().max(1e-3);
                best = Some((y, (Vec3::Y + s.right * k - s.fwd * slope).normalize(), On::Road(ri as usize, side, s.s)));
            }
        }
        best
    }

    /// The highest ground at a spot, no higher than `top`.
    pub fn probe(&self, x: f32, z: f32, top: f32) -> Option<Hit> {
        let mut best = self.road_at(x, z, top);
        let mut take = |y: f32, n: Vec3, on: On| {
            if y <= top && best.map_or(true, |b| y > b.0 + 0.001) {
                best = Some((y, n, on));
            }
        };
        if let Some((y, n, k)) = self.ground.as_ref().and_then(|g| g.sample(x, z)) {
            take(y, n, On::Ground(k));
        }
        if let Some(h) = self.base.as_ref().and_then(|b| b.probe(x, z, top)) {
            take(h.y, h.n, On::Base);
        }
        best.map(|(y, n, on)| Hit { p: Vec3::new(x, y, z), n, on })
    }

    /// `p` put on the ground under it (or a little over it).
    pub fn drop(&self, p: Vec3) -> Vec3 {
        self.probe(p.x, p.z, p.y + 3.0).or_else(|| self.probe(p.x, p.z, f32::MAX)).map_or(p, |h| h.p)
    }

    /// Where a ray meets the ground; past it all, the level everything is on.
    pub fn ray(&self, o: Vec3, d: Vec3) -> Option<Hit> {
        let mut t = 0.0f32;
        let mut prev = o;
        while t < 12_000.0 {
            let clear = self.probe(prev.x, prev.z, prev.y + 0.05).map_or(20.0, |h| prev.y - h.p.y);
            t += (clear * 0.45).clamp(0.25 + t * 0.002, 6.0 + t * 0.03);
            let p = o + d * t;
            let over = |q: Vec3, top: f32| self.probe(q.x, q.z, top).filter(|h| h.p.y >= q.y);
            if over(p, prev.y + 0.05).is_some() {
                // between the last two points
                let (mut a, mut b) = (prev, p);
                for _ in 0..18 {
                    let m = (a + b) * 0.5;
                    if over(m, prev.y + 0.05).is_some() { b = m } else { a = m }
                }
                return over(b, prev.y + 0.05).map(|h| Hit { p: Vec3::new(b.x, h.p.y, b.z), ..h });
            }
            if d.y > 0.0 && p.y > self.level + 3000.0 {
                break;
            }
            prev = p;
        }
        let t = (self.level - o.y) / d.y;
        (d.y < -1e-3 && t > 0.0 && t < 12_000.0).then(|| Hit { p: o + d * t, n: Vec3::Y, on: On::Nothing })
    }

    /// The way a car goes at `p`: the closest road's (or the base track's)
    /// place, direction and width, within `reach` of its middle.
    pub fn along(&self, p: Vec3, reach: f32) -> Option<roads::Sample> {
        let mut best: Option<(f32, roads::Sample)> = None;
        for c in self.curves.iter().chain(&self.guides) {
            if let Some((i, u, side)) = c.nearest(p) {
                let s = c.lerp(i, u);
                let d = Vec2::new(p.x - s.pos.x, p.z - s.pos.z).length().max(side.abs());
                if d < reach && (p.y - s.pos.y).abs() < 15.0 + reach && best.map_or(true, |b| d < b.0) {
                    best = Some((d, s));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// How far the ground a car can use goes to each side of `p`, looking
    /// along `fwd` (for a line across a track with no road of ours).
    pub fn sides(&self, p: Vec3, fwd: Vec3) -> (f32, f32) {
        let right = super::project::right_of(fwd);
        let Some(b) = self.base.as_ref() else { return (6.0, 6.0) };
        let on = |q: Vec3| b.probe(q.x, q.z, q.y + 1.5).filter(|h| (h.y - q.y).abs() < 1.5).map(|h| (h.y, b.surf_name(h.surf).to_string(), b.kind(h.surf)));
        let go = |s: f32| {
            let (mut y, mut d) = (p.y, 0.5);
            while d < 14.0 {
                let q = p + right * s * d;
                match on(Vec3::new(q.x, y, q.z)) {
                    // the road: asphalt and kerbs
                    Some((h, _, k)) if k == 0 || k == 2 || k == 5 => y = h,
                    _ => break,
                }
                d += 0.25;
            }
            d.max(2.0)
        };
        (go(-1.0), go(1.0))
    }

    /// What a car drives on and hits: the base track's, with this map's
    /// roads, ground and solid things added.
    pub fn collision(&self, base: Option<&Collision>, defs: &[SurfaceDef], objects: &[Arc<Object>], lib: &Library) -> (Collision, Vec<SurfaceDef>) {
        let mut c = base.cloned().unwrap_or_default();
        let mut defs = defs.to_vec();
        let mut index: HashMap<u8, u16> = HashMap::new();
        for (m, id, kind, grip, damp, dirt) in [
            (mat::GRASS, "GRASS", 3, 0.6, 0.0, 1.0), (1, "GRASS", 3, 0.6, 0.0, 1.0), (mat::DIRT, "DIRT", 4, 0.72, 0.0, 1.0),
            (mat::GRAVEL, "GRAVEL", 4, 0.66, 0.05, 1.0), (mat::SAND, "SAND", 4, 0.55, 0.1, 1.0), (5, "ROCK", 0, 0.8, 0.0, 0.2),
            (mat::ASPHALT, "ROAD", 0, 1.0, 0.0, 0.0), (mat::CONCRETE, "CONCRETE", 0, 0.98, 0.0, 0.0), (8, "FOREST", 3, 0.6, 0.0, 1.0),
            (mat::GROUND, "GRASS", 3, 0.6, 0.0, 1.0), (mat::KERB, "KERB", 2, 0.95, 0.0, 0.0), (mat::PAVING, "CONCRETE", 0, 0.98, 0.0, 0.0), (mat::COBBLES, "COBBLES", 0, 0.92, 0.0, 0.0),
        ] {
            let id = format!("MAP_{id}");
            let i = c.surfaces.iter().position(|s| *s == id).unwrap_or_else(|| {
                c.surfaces.push(id.clone());
                defs.push(SurfaceDef { id: id.clone(), category: 1, grip, kind, damping: damp, dirt_k: dirt, valid: kind == 0 || kind == 2, vibration_length: 1.5, ..Default::default() });
                c.surfaces.len() - 1
            });
            index.insert(m, i as u16);
        }
        let mut add = |m: &Mesh, lift: f32| {
            let base = c.verts.len() as u32;
            c.verts.extend(m.v.iter().map(|v| [v.p[0], v.p[1] + lift, v.p[2]]));
            for t in m.i.chunks_exact(3) {
                if let Some(&s) = index.get(&m.v[t[0] as usize].c[3]) {
                    c.tris.push([base + t[0], base + t[1], base + t[2]]);
                    c.tri_surf.push(s);
                }
            }
        };
        self.meshes.iter().for_each(|m| add(m, 0.0));
        self.junction_meshes.iter().for_each(|m| add(m, 0.0));
        if let Some(g) = &self.ground {
            let base = c.verts.len() as u32;
            for j in 0..g.nz {
                for i in 0..g.nx {
                    let p = g.world(i, j);
                    c.verts.push([p.x, g.h(i, j), p.y]);
                }
            }
            for j in 0..g.nz - 1 {
                for i in 0..g.nx - 1 {
                    if self.holes.contains(&(i as u32, j as u32)) {
                        continue;
                    }
                    let a = base + (j * g.nx + i) as u32;
                    let n = g.nx as u32;
                    let s = index[&g.kind(i, j)];
                    c.tris.push([a, a + n + 1, a + 1]);
                    c.tris.push([a, a + n, a + n + 1]);
                    c.tri_surf.push(s);
                    c.tri_surf.push(s);
                }
            }
        }
        let src: Arc<str> = "map".into();
        let mut wall = |a: Vec3, b: Vec3, lo: f32, hi: f32| {
            c.walls.push([a.x, a.z, b.x, b.z, lo, hi]);
            c.wall_src.push(src.clone());
            c.wall_surf.push(u16::MAX);
        };
        // the rails beside the roads
        for (ri, (r, k)) in self.roads.iter().zip(&self.curves).enumerate() {
            for side in [-1.0f32, 1.0] {
                for w in k.s.windows(2) {
                    let e = roads::edge_at(r, w[0].node, side);
                    if (e == "barrier" || e == "wall") && !self.spans[ri].bored(w[0].s) && !roads::open_at(&w[0], side, &|p| self.on_joined(ri, p)) {
                        let at = |s: &roads::Sample| s.at(side * (s.width * 0.5 + roads::barrier_out(e == "wall")), 0.0);
                        let (a, b) = (at(&w[0]), at(&w[1]));
                        wall(a, b, a.y.min(b.y) - 0.3, a.y.max(b.y) + 0.9);
                    }
                }
            }
        }
        for (c, s) in self.curves.iter().zip(&self.spans) {
            super::spans::walls(c, s, &mut wall);
        }
        for (m, a) in super::things::placed(objects, lib, self) {
            let Some(a) = a.filter(|a| a.solid) else { continue };
            let y = m.transform_point3(Vec3::ZERO).y;
            let s = m.y_axis.truncate().length();
            for (lo, hi) in &a.hits {
                let p = [(lo.x, lo.z), (hi.x, lo.z), (hi.x, hi.z), (lo.x, hi.z)].map(|(x, z)| m.transform_point3(Vec3::new(x, 0.0, z)));
                for k in 0..4 {
                    wall(p[k], p[(k + 1) % 4], y + lo.y * s, y + hi.y * s);
                }
            }
        }
        // and into parked cars
        for o in objects.iter().filter(|o| o.kind == "parked_car") {
            let (long, high) = super::kinds::model_size(o.s("model"));
            let (f, r) = (super::project::dir_of(o.yaw) * 2.2 * long, super::project::right_of(super::project::dir_of(o.yaw)) * 0.95);
            let p = [o.pos + f + r, o.pos + f - r, o.pos - f - r, o.pos - f + r];
            for k in 0..4 {
                wall(p[k], p[(k + 1) % 4], o.pos.y - 0.2, o.pos.y + 1.4 * high);
            }
        }
        (c, defs)
    }
}

/// The level of the sea round a map.
pub fn sea(s: &State) -> Option<f32> {
    s.meta.get("sea_level").and_then(|v| v.as_f64()).map(|v| v as f32).filter(|v| v.is_finite())
}

/// Where a road's bank lies over a water's bed the ground is what it was.
fn dry_banks(g: &mut Terrain, bed: &Terrain, drawn: &Terrain) {
    let tiles = Arc::make_mut(&mut g.tiles);
    for ((t, b), d) in tiles.iter_mut().zip(bed.tiles.iter()).zip(drawn.tiles.iter()).filter(|q| !Arc::ptr_eq(q.0.0, q.0.1)) {
        let l: Vec<usize> = (0..t.h.len()).filter(|&k| t.paint[k] != d.paint[k] && t.h[k] > b.h[k] + 0.9).collect();
        if !l.is_empty() {
            let m = Arc::make_mut(t);
            l.into_iter().for_each(|k| m.paint[k] = d.paint[k]);
        }
    }
}

fn water_meshes(w: &Water, t: &Terrain) -> Vec<Arc<Mesh>> {
    let g = super::water::Grid { x0: t.x0, z0: t.z0, cell: t.cell, nx: t.nx, nz: t.nz };
    (0..w.bodies.len()).map(|k| w.sheet(k, g, &|_, _, _, _| false)).chain([w.beyond(g)]).map(|s| {
        let mut m = Mesh::default();
        for p in s.pos {
            m.push(p.into(), Vec3::Y, super::mesh::rgb(0x2a5a6e), mat::GLASS, [0.0; 2], [0.0; 2]);
        }
        m.i = s.idx;
        Arc::new(m)
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::super::project::Node;
    use super::*;

    fn state() -> State {
        let mut s = State::blank("t", "T", None);
        let mut t = Terrain::flat(129, 129, 4.0, 0.0, 0);
        t.fill(|i, _| (i as f32 * 0.2, 0));
        s.terrain = Some(t);
        let mut r = roads::preset("two_lane").road("a");
        r.id = "r1".into();
        r.nodes = vec![Node::at(Vec3::new(0.0, 5.0, -100.0), 7.0), Node::at(Vec3::new(0.0, 5.0, 100.0), 7.0)];
        Arc::make_mut(&mut s.roads).push(Arc::new(r));
        s
    }

    #[test]
    fn the_ground_lies_under_the_road_and_clicks_meet_it() {
        let s = state();
        let mut w = World::new();
        assert!(w.sync(&s) && !w.sync(&s));
        // the ground was 12.8 m high there
        let g = w.ground.as_ref().unwrap();
        assert!((g.sample(0.0, 0.0).unwrap().0 - (5.0 - terrain::UNDER)).abs() < 0.01);
        assert!((g.sample(100.0, 0.0).unwrap().0 - s.terrain.as_ref().unwrap().sample(100.0, 0.0).unwrap().0).abs() < 1e-6);
        let h = w.probe(1.0, 3.0, 100.0).unwrap();
        assert!((h.p.y - 5.0).abs() < 1e-3);
        assert!(matches!(h.on, On::Road(0, side, _) if (side + 1.0).abs() < 1e-3), "{:?}", h.on);
        let d = (Vec3::new(1.0, 5.0, 3.0) - Vec3::new(40.0, 40.0, 20.0)).normalize();
        let r = w.ray(Vec3::new(40.0, 40.0, 20.0), d).unwrap();
        assert!(r.p.distance(Vec3::new(1.0, 5.0, 3.0)) < 0.1, "{:?}", r.p);
        assert!(w.along(Vec3::new(3.0, 5.0, 0.0), 10.0).unwrap().fwd.z > 0.99);
        assert!(w.ray(Vec3::Y * 50.0, Vec3::Y).is_none());
    }

    #[test]
    fn only_what_changed_is_made_again() {
        let mut c = super::super::templates::make("touge", super::super::project::tmp("inc"), "inc", "inc").unwrap();
        let n = c.world.ground.as_ref().unwrap().tiles.len();
        let changed = |a: &Terrain, b: &Terrain| a.tiles.iter().zip(b.tiles.iter()).filter(|(a, b)| !Arc::ptr_eq(a, b)).count();
        // a small brush far from the road, one on it, a point of the road moved
        for (what, most, f) in [
            ("brush", 4, &(|c: &mut super::super::Core| { let _ = super::super::script::run(c, "opt radius 12"); let _ = super::super::script::run(c, "brush raise 800 0 0.1"); }) as &dyn Fn(&mut super::super::Core)),
            ("node", n / 3, &|c| { c.sel = vec![super::super::Sel::Node("r1".into(), 12)]; c.move_by(Vec3::new(3.0, 0.0, 2.0), true); }),
        ] {
            let was = c.world.ground.clone().unwrap();
            let t0 = std::time::Instant::now();
            f(&mut c);
            let t = t0.elapsed();
            let k = changed(&was, c.world.ground.as_ref().unwrap());
            println!("{what}: {k} of {n} tiles in {t:.1?}");
            assert!(k > 0 && k <= most, "{what}: {k} of {n} tiles");
        }
        // and it is what making all of it would give
        let mut w = World::new();
        w.sync(&c.s);
        let (a, b) = (w.ground.unwrap(), c.world.ground.clone().unwrap());
        for j in (0..a.nz).step_by(3) {
            for i in (0..a.nx).step_by(3) {
                assert!((a.h(i, j) - b.h(i, j)).abs() < 0.01, "{i} {j}: {} {}", a.h(i, j), b.h(i, j));
            }
        }
        std::fs::remove_dir_all(&c.dir).unwrap();
    }

    #[test]
    fn a_car_can_drive_on_it() {
        let s = state();
        let mut w = World::new();
        w.sync(&s);
        let lib = Library::load(std::path::Path::new("."));
        let (c, d) = w.collision(None, &[], &s.objects, &lib);
        assert_eq!(c.tris.len(), c.tri_surf.len());
        let g = Ground::new(&c, &d);
        let h = g.probe(1.0, 0.0, 50.0).unwrap();
        assert!((h.y - 5.0).abs() < 0.01);
        assert_eq!(g.surf_name(h.surf), "MAP_ROAD");
        assert_eq!(g.surf_name(g.probe(80.0, 0.0, 50.0).unwrap().surf), "MAP_GRASS");
    }
}
