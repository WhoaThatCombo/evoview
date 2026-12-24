//! What a map's parts make together: the ground with the roads in it, the
//! roads' curves and shapes, and where a ray or a wheel meets them. Only
//! what changed is made again (`sync`).

use super::library::Library;
use super::mesh::{mat, Mesh};
use super::project::{Junction, Object, Road, State};
use super::roads::{self, Curve};
use super::terrain::{self, Terrain};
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

#[derive(Clone)]
pub struct World {
    roads: Vec<Arc<Road>>,
    pub curves: Vec<Arc<Curve>>,
    pub meshes: Vec<Arc<Mesh>>,
    junctions: Vec<Arc<Junction>>,
    pub junction_meshes: Vec<Arc<Mesh>>,
    /// the ground as drawn: the map's with the roads laid in
    pub ground: Option<Terrain>,
    raw: Option<Terrain>,
    grid: Arc<HashMap<(i32, i32), Vec<(u32, u32)>>>,
    pub base: Option<Arc<Ground>>,
    /// the way round the track the map is based on
    pub guides: Vec<Arc<Curve>>,
    /// where nothing is: the level clicked on
    pub level: f32,
    /// counts up with every change of the roads / the ground
    pub rev: u64,
}

impl World {
    pub fn new() -> World {
        World {
            roads: Vec::new(), curves: Vec::new(), meshes: Vec::new(), junctions: Vec::new(), junction_meshes: Vec::new(),
            ground: None, raw: None, grid: Default::default(), base: None, guides: Vec::new(), level: 0.0, rev: 0,
        }
    }

    /// Brings everything up to `s`; true when a road or the ground changed.
    pub fn sync(&mut self, s: &State) -> bool {
        let same_roads = self.roads.len() == s.roads.len() && self.roads.iter().zip(s.roads.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let same_j = self.junctions.len() == s.junctions.len() && self.junctions.iter().zip(s.junctions.iter()).all(|(a, b)| Arc::ptr_eq(a, b));
        let same_t = match (&self.raw, &s.terrain) {
            (Some(a), Some(b)) => a.same(b),
            (None, None) => true,
            _ => false,
        };
        if same_roads && same_j && same_t {
            return false;
        }
        if !same_roads {
            let old: HashMap<*const Road, usize> = self.roads.iter().enumerate().map(|(i, r)| (Arc::as_ptr(r), i)).collect();
            let (mut c, mut m) = (Vec::new(), Vec::new());
            for r in s.roads.iter() {
                match old.get(&Arc::as_ptr(r)) {
                    Some(&i) => {
                        c.push(self.curves[i].clone());
                        m.push(self.meshes[i].clone());
                    }
                    None => {
                        let k = Curve::new(r);
                        m.push(Arc::new(roads::mesh(r, &k)));
                        c.push(Arc::new(k));
                    }
                }
            }
            (self.curves, self.meshes, self.roads) = (c, m, s.roads.to_vec());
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
        if !same_roads || !same_j {
            self.junctions = s.junctions.to_vec();
            self.junction_meshes = self.junctions.iter().map(|j| Arc::new(roads::junction_mesh(j, &self.roads, &self.curves))).collect();
        }
        if !same_roads || !same_t {
            self.raw = s.terrain.clone();
            let list: Vec<(Arc<Curve>, f32)> = self.curves.iter().cloned().zip(self.roads.iter().map(|r| r.shape_terrain)).collect();
            let new = self.raw.as_ref().map(|t| terrain::shaped(t, &list));
            // a tile that came out the same stays the same one
            self.ground = match (new, &self.ground) {
                (Some(mut n), Some(o)) if n.tiles.len() == o.tiles.len() => {
                    for (a, b) in Arc::make_mut(&mut n.tiles).iter_mut().zip(o.tiles.iter()) {
                        if !Arc::ptr_eq(a, b) && **a == **b {
                            *a = b.clone();
                        }
                    }
                    Some(n)
                }
                (n, _) => n,
            };
        }
        self.rev += 1;
        true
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
            (mat::KERB, "KERB", 2, 0.95, 0.0, 0.0), (mat::PAVING, "CONCRETE", 0, 0.98, 0.0, 0.0), (mat::COBBLES, "COBBLES", 0, 0.92, 0.0, 0.0),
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
        for (r, k) in self.roads.iter().zip(&self.curves) {
            for side in [-1.0f32, 1.0] {
                for w in k.s.windows(2) {
                    let e = roads::edge_at(r, w[0].node, side);
                    if e == "barrier" || e == "wall" {
                        let at = |s: &roads::Sample| s.at(side * (s.width * 0.5 + roads::barrier_out(e == "wall")), 0.0);
                        let (a, b) = (at(&w[0]), at(&w[1]));
                        wall(a, b, a.y.min(b.y) - 0.3, a.y.max(b.y) + 0.9);
                    }
                }
            }
        }
        for (m, a) in super::things::placed(objects, lib, self) {
            let Some(a) = a.filter(|a| a.solid) else { continue };
            // a tree is hit at its trunk
            let (lo, hi) = (a.lo, a.hi);
            let (lo, hi) = if a.wild && a.size.y > 3.0 { (Vec3::new(-0.25, 0.0, -0.25), Vec3::new(0.25, 3.0, 0.25)) } else { (lo, hi) };
            let y = m.transform_point3(Vec3::ZERO).y;
            let s = m.y_axis.truncate().length();
            let p = [(lo.x, lo.z), (hi.x, lo.z), (hi.x, hi.z), (lo.x, hi.z)].map(|(x, z)| m.transform_point3(Vec3::new(x, 0.0, z)));
            for k in 0..4 {
                wall(p[k], p[(k + 1) % 4], y + lo.y * s, y + hi.y * s);
            }
        }
        (c, defs)
    }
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
