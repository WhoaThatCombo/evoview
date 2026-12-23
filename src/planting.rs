//! The free roam map's own trees, shrubs and grass (TerrainDataNew f6,
//! TerrainVegatationData): each ground material lists layers of plants, and
//! the game sows them around the camera while driving.
//!
//! What it does (FUN_140c7e2f0, build 20261209): tiles of 32 m x 2^level,
//! those within three tile sizes of the camera; a layer belongs to one level
//! (trees 4 and 5: 1.5 and 3 km). In a tile a grid of `spacing`, each cell
//! with its own random numbers (splitmix64, seeded by the tile, the level,
//! the material, the layer and the cell): a place in the cell's middle 80 %,
//! one of the layer's meshes, whether it stands (Perlin noise through an ease
//! curve), whether the splatmap's material is the layer's in the four texels
//! round it, the slope, a turn, a scale. The same plants stand at the same
//! places each time, and here where they stand in the game.
//!
//! ⚠ Not ported: the plants' tint noise and their colliders.

use glam::{Mat4, Quat, Vec3};
use std::sync::Arc;

/// Levels sown: 5 and 4 the woods, below them shrubs, logs and grass.
pub const TOP: i32 = 5;

#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// its place in the file: the material's list and the layer in it
    pub at: [i32; 2],
    pub material: u32,
    pub level: i32,
    pub spacing: f32,
    /// into `Plan::species`; None: a mesh the package does not hold
    pub meshes: Vec<Option<usize>>,
    /// frequency, density, sharpness (randomize_presence)
    pub presence: Option<[f32; 3]>,
    pub turned: bool,
    pub scale: Option<[f32; 2]>,
    /// degrees (limit_by_slope)
    pub slope: Option<[f32; 2]>,
    /// stands along the ground's normal
    pub leans: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Species {
    pub path: String,
    /// MeshType_Grass: thinned by the GrassDensity setting
    pub grass: bool,
    /// on level 4 or 5: a tree (or a hay bale), not undergrowth
    pub tree: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub layers: Vec<Layer>,
    pub species: Vec<Species>,
    /// bit per material that has plants
    pub planted: u64,
}

/// Lowest level sown (EVOVIEW_PLANTS=0 none, =n from level 6 - n up).
pub fn lowest() -> Option<i32> {
    let n = crate::envc::var("EVOVIEW_PLANTS").ok().and_then(|v| v.parse::<i32>().ok()).unwrap_or(6);
    (n > 0).then_some((TOP + 1 - n).max(0))
}

impl Plan {
    /// From a .terrainnew. `mesh`: the vfs key's MeshType of a mesh path.
    pub fn parse(d: &[u8], lowest: i32, mut mesh: impl FnMut(&str) -> Option<u32>) -> Plan {
        use crate::proto::{fields, Val};
        let mut out = Plan::default();
        let on = |v: Val| matches!(v, Val::Varint(n) if n != 0);
        let nums = |a: usize, b: usize| {
            let mut v = [0.0f32; 5];
            fields(d, a, b, |k, w| if let (1..=4, Val::F32(x)) = (k, w) { v[k as usize] = x });
            v
        };
        let mut list = 0;
        fields(d, 0, d.len(), |f, v| {
            let (6, Some((a, b))) = (f, v.range()) else { return };
            fields(d, a, b, |f, v| {
                let (2, Some((a, b))) = (f, v.range()) else { return };
                let (mut id, mut n) = (0u32, 0);
                fields(d, a, b, |f, v| if let (1, Val::Varint(x)) = (f, v) { id = x as u32 });
                out.planted |= 1 << (id & 63);
                fields(d, a, b, |f, v| {
                    let (2, Some((a, b))) = (f, v.range()) else { return };
                    let mut l = Layer { at: [list, n], material: id, level: 0, spacing: 0.0, meshes: Vec::new(), presence: None,
                                        turned: false, scale: None, slope: None, leans: false };
                    n += 1;
                    let (mut enabled, mut paths) = (false, Vec::new());
                    let (mut pres, mut scaled, mut sloped) = (false, false, false);
                    let (mut noise, mut size, mut lean) = ([0.0; 5], [0.0; 5], [0.0; 5]);
                    fields(d, a, b, |f, v| match (f, v) {
                        (2, v) => enabled = on(v),
                        (4, Val::Bytes(a, b)) => paths.push(String::from_utf8_lossy(&d[a..b]).to_lowercase().replace('\\', "/")),
                        (5, Val::Varint(x)) => l.level = x as i32,
                        (6, Val::F32(x)) => l.spacing = x,
                        (7, v) => l.turned = on(v),
                        (8, v) => scaled = on(v),
                        (10, v) => pres = on(v),
                        (16, v) => l.leans = on(v),
                        (17, v) => sloped = on(v),
                        (9, Val::Bytes(a, b)) => size = nums(a, b),
                        (11, Val::Bytes(a, b)) => noise = nums(a, b),
                        (18, Val::Bytes(a, b)) => lean = nums(a, b),
                        _ => {}
                    });
                    if !enabled || l.level < lowest || l.level > TOP || l.spacing <= 0.0 || paths.is_empty() {
                        return;
                    }
                    l.presence = pres.then_some([noise[1], noise[3], noise[4]]);
                    l.scale = scaled.then_some([size[1], size[2]]);
                    l.slope = sloped.then_some([lean[1], lean[2]]);
                    for p in paths {
                        // (7: a particle flipbook, swarms of insects. ⚠ Left out)
                        let k = out.species.iter().position(|s| s.path == p).or_else(|| mesh(&p).filter(|t| *t != 7).map(|t| {
                            out.species.push(Species { path: p.clone(), grass: t == 2, tree: false });
                            out.species.len() - 1
                        }));
                        if let Some(k) = k {
                            out.species[k].tree |= l.level > 3;
                        }
                        l.meshes.push(k);
                    }
                    out.layers.push(l);
                });
                list += 1;
            });
        });
        out
    }
}

// ------------------------------------------------------------- random ----

const GOLDEN: u64 = 0x9e37_79b9_7f4a_7c15;

fn mixed(mut x: u64) -> u64 {
    x = (x >> 30 ^ x).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    x = (x >> 27 ^ x).wrapping_mul(0x94d0_49bb_1331_11eb);
    x >> 31 ^ x
}

fn hash(p: u64, q: u64) -> u64 {
    (p.wrapping_mul(64).wrapping_add(mixed(q.wrapping_add(GOLDEN))).wrapping_add(GOLDEN).wrapping_add(p >> 2)) ^ p
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(GOLDEN);
        mixed(self.0)
    }
    fn float(&mut self, a: f32, b: f32) -> f32 {
        self.next() as f32 * (1.0 / 18_446_744_073_709_551_616.0) * (b - a) + a
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

/// FastNoiseLite's Perlin noise (seed 1337), -1 to 1 or so.
struct Noise([f32; 256]);

impl Noise {
    fn new() -> Noise {
        // 24 directions 15 degrees apart, five times, then every third
        Noise(std::array::from_fn(|i| {
            let k = i / 2;
            let a = if k < 120 { 82.5 - 15.0 * (k % 24) as f64 } else { 67.5 - 45.0 * (k - 120) as f64 }.to_radians();
            (if i % 2 == 0 { a.cos() } else { a.sin() }) as f32
        }))
    }

    fn at(&self, x: f32, y: f32) -> f32 {
        let floor = |v: f32| if v < 0.0 { v as i32 - 1 } else { v as i32 };
        let (x0, y0) = (floor(x), floor(y));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let (px, py) = (0x1dde_90c9i32, 0x43c4_2e4di32);
        let (ix, iy) = (x0.wrapping_mul(px), y0.wrapping_mul(py));
        let grad = |ix: i32, iy: i32, dx: f32, dy: f32| {
            let h = (1337 ^ ix ^ iy).wrapping_mul(0x27d4_eb2d);
            let h = ((h ^ h >> 15) & 254) as usize;
            dx * self.0[h] + dy * self.0[h | 1]
        };
        let ease = |t: f32| t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
        let mix = |a: f32, b: f32, t: f32| a + t * (b - a);
        let (jx, jy) = (ix.wrapping_add(px), iy.wrapping_add(py));
        let a = mix(grad(ix, iy, fx, fy), grad(jx, iy, fx - 1.0, fy), ease(fx));
        let b = mix(grad(ix, jy, fx, fy - 1.0), grad(jx, jy, fx - 1.0, fy - 1.0), ease(fx));
        mix(a, b, ease(fy)) * 1.424_769_1
    }
}

/// Share of the cells a noise value of 0..1 fills, in 1000 steps.
fn curve(density: f32, sharpness: f32) -> Vec<f32> {
    (0..1000).map(|i| {
        let x = i as f32 / 999.0 * density;
        if x >= 0.5 {
            1.0 - (2.0 - (x + x)).powf(sharpness) * 0.5
        } else {
            (2f64.powf(sharpness as f64) * 0.5 * x.powf(sharpness) as f64) as f32
        }
    }).collect()
}

// --------------------------------------------------------------- tiles ----

/// One plant: its matrix, and its place and scale for the culler.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plant {
    pub m: [f32; 16],
    pub at: [f32; 4],
}

pub fn tile_size(level: i32) -> i32 {
    32 << level
}

/// Tiles of `level` round `eye` (the camera's x and z), three sizes out.
/// ⚠ The game takes whole pairs and keeps up to six out; past three its trees
/// are a pixel or two.
fn tiles_at(level: i32, eye: [f32; 2]) -> impl Iterator<Item = [i32; 3]> {
    let s = tile_size(level) as f32;
    let lo = eye.map(|v| ((v - 3.0 * s) / s).floor() as i32);
    let hi = eye.map(|v| ((v + 3.0 * s) / s).floor() as i32);
    (lo[1]..=hi[1]).flat_map(move |z| (lo[0]..=hi[0]).map(move |x| [level, x, z]))
}

/// Sow one tile. `texels`: the splatmap at 1 m from (x0 - 1, z0 - 1), `w` a
/// row, at least the tile + 3 each way. `out`: per species.
fn sow(plan: &Plan, noise: &Noise, curves: &[Vec<f32>], grass: f32, [level, tx, tz]: [i32; 3], texels: &[u32], w: i32, out: &mut [Vec<Plant>]) {
    let size = tile_size(level) as f32;
    let (x0, z0) = (tx * tile_size(level), tz * tile_size(level));
    let mut there = 0u64;
    for t in texels {
        there |= 1 << (t >> 16 & 63);
    }
    let get = |x: i32, z: i32| texels[((z - z0 + 1) * w + x - x0 + 1) as usize];
    let height = |t: u32| (t & 0xffff) as f32 * 0.015625;
    let id = |t: u32| t >> 16 & 63;
    for (l, curve) in plan.layers.iter().zip(curves) {
        if l.level != level || there >> l.material & 1 == 0 {
            continue;
        }
        let n = (size / l.spacing) as i32;
        let h = hash(tx as u32 as u64, tz as u32 as u64);
        let h = hash(hash(hash(h, level as i64 as u64), l.at[0] as i64 as u64), l.at[1] as i64 as u64);
        for i in 0..n {
            let hi = hash(h, i as i64 as u64);
            for j in 0..n {
                let mut r = Rng(hash(hi, j as i64 as u64));
                let jz = r.float(0.1, 0.9);
                let z = (jz + j as f32) * l.spacing + size * tz as f32;
                let jx = r.float(0.1, 0.9);
                let x = (jx + i as f32) * l.spacing + size * tx as f32;
                let mesh = l.meshes[r.below(l.meshes.len() as u64) as usize];
                let share = r.below(0xffff);
                let Some(k) = mesh else { continue };
                if plan.species[k].grass && share > (grass.clamp(0.0, 1.0) * 65535.0) as u64 {
                    continue;
                }
                if let Some([f, ..]) = l.presence {
                    let v = ((noise.at(x * f, z * f) * 0.5 + 0.5) * 1000.0) as i32;
                    // (a NaN of the curve's stands, as in the game)
                    if curve[v.clamp(0, 999) as usize] < r.float(0.0, 1.0) {
                        continue;
                    }
                }
                let (cx, cz) = (x.floor(), z.floor());
                let (fx, fz) = (x - cx, z - cz);
                let (cx, cz) = (cx as i32, cz as i32);
                let q = [get(cx, cz), get(cx + 1, cz), get(cx, cz + 1), get(cx + 1, cz + 1)];
                let mut it = q.map(|t| if id(t) == l.material { 1.0f32 } else { 0.0 });
                let sum = (it[1] * fx + it[0] * (1.0 - fx)) * (1.0 - fz) + (it[3] * fx + it[2] * (1.0 - fx)) * fz;
                if sum < 1.0 {
                    // the material's edge: thinner towards it, and only
                    // against ground that has plants of its own
                    let s = (sum - 0.5) * 2.0;
                    if q.iter().any(|&t| plan.planted >> id(t) & 1 == 0) || s <= 0.0 || r.float(0.0, 1.0) > s {
                        continue;
                    }
                }
                // bit 25: kept clear (roads, houses); bit 31: no ground
                if q.iter().any(|&t| t & (1 << 25 | 1 << 31) != 0) {
                    continue;
                }
                it = q.map(height);
                let y = (it[0] * (1.0 - fx) + it[1] * fx) * (1.0 - fz) + (it[2] * (1.0 - fx) + it[3] * fx) * fz;
                let mut turn = Quat::IDENTITY;
                if l.leans || l.slope.is_some() {
                    // (over 4, not 2: the game's own slip, its slopes are half)
                    let up = Vec3::new((height(get(cx - 1, cz)) - it[1]) / 4.0, 1.0, (height(get(cx, cz - 1)) - it[2]) / 4.0).normalize();
                    if let Some([a, b]) = l.slope {
                        let deg = up.y.clamp(-1.0, 1.0).acos().to_degrees();
                        if deg < a || deg > b {
                            continue;
                        }
                    }
                    if l.leans {
                        turn = Quat::from_rotation_arc(Vec3::Y, up);
                    }
                }
                if l.turned {
                    turn *= Quat::from_rotation_y(r.float(0.0, std::f32::consts::TAU));
                }
                let s = l.scale.map_or(1.0, |[a, b]| r.float(a, b));
                let m = Mat4::from_scale_rotation_translation(Vec3::splat(s), turn, Vec3::new(x, y, z));
                out[k].push(Plant { m: m.to_cols_array(), at: [x, y, z, s] });
            }
        }
    }
}

/// All that stands of one species round the camera, in cells the culler
/// takes or leaves whole.
#[derive(Debug, Default)]
pub struct Stand {
    pub plants: Vec<Plant>,
    pub cells: Vec<Cell>,
}

#[derive(Clone, Copy, Debug)]
pub struct Cell {
    pub from: u32,
    pub to: u32,
    /// box of the plants' places, and their largest scale
    pub lo: Vec3,
    pub hi: Vec3,
    pub scale: f32,
}

fn stand(parts: &[Arc<Vec<Plant>>]) -> Stand {
    let mut s = Stand::default();
    s.plants.reserve(parts.iter().map(|p| p.len()).sum());
    for p in parts.iter().filter(|p| !p.is_empty()) {
        let mut from = 0;
        let key = |p: &Plant| [(p.at[0] / 128.0).floor() as i32, (p.at[2] / 128.0).floor() as i32];
        while from < p.len() {
            let k = key(&p[from]);
            let to = from + p[from..].iter().take_while(|q| key(q) == k).count();
            let (mut lo, mut hi, mut scale) = (Vec3::MAX, Vec3::MIN, 0.0f32);
            for q in &p[from..to] {
                let v = Vec3::new(q.at[0], q.at[1], q.at[2]);
                (lo, hi, scale) = (lo.min(v), hi.max(v), scale.max(q.at[3]));
            }
            let o = s.plants.len() as u32;
            s.plants.extend_from_slice(&p[from..to]);
            s.cells.push(Cell { from: o, to: o + (to - from) as u32, lo, hi, scale });
            from = to;
        }
    }
    s
}

/// What the hills hide: round the camera, for each cell of 128 m, how steep
/// a line from the eye has to rise (height over distance) to clear the ground
/// before the cell. Woods below that are behind a hill.
#[derive(Debug, Default)]
pub struct Horizon {
    at: [i32; 2],
    rise: Vec<f32>,
}

const HORIZON: i32 = 56;
/// Ground heights kept for it: the lowest of each square this wide, m.
const COARSE: i32 = 32;

impl Horizon {
    fn new(eye: Vec3, ground: impl Fn(i32, i32) -> Option<f32>) -> Horizon {
        let c = [eye.x, eye.z].map(|v| (v / 128.0).floor() as i32 - HORIZON / 2);
        let mut rise = Vec::with_capacity((HORIZON * HORIZON) as usize);
        for z in c[1]..c[1] + HORIZON {
            for x in c[0]..c[0] + HORIZON {
                let mid = Vec3::new(x as f32 * 128.0 + 64.0 - eye.x, 0.0, z as f32 * 128.0 + 64.0 - eye.z);
                // the lowest way over: rays to seven places across the cell
                let side = Vec3::new(-mid.z, 0.0, mid.x).normalize_or_zero() * 90.0;
                rise.push((-3..=3).map(|k| {
                    let to = mid + side * (k as f32 / 3.0);
                    let (far, dir) = (to.length() - 91.0, to.normalize_or_zero());
                    let (mut t, mut top) = (48.0f32, f32::MIN);
                    while t < far {
                        let (gx, gz) = (eye.x + dir.x * t, eye.z + dir.z * t);
                        if let Some(h) = ground((gx / COARSE as f32).floor() as i32, (gz / COARSE as f32).floor() as i32) {
                            top = top.max((h - eye.y) / t);
                        }
                        t += COARSE as f32 * 0.75;
                    }
                    top
                }).fold(f32::MAX, f32::min));
            }
        }
        Horizon { at: c, rise }
    }

    /// Is everything up to height `top` in the cell round (x, z), `near` m
    /// off at least, behind a hill seen from `eye`?
    pub fn hides(&self, eye: Vec3, x: f32, z: f32, top: f32, near: f32, far: f32) -> bool {
        let (i, j) = ((x / 128.0).floor() as i32 - self.at[0], (z / 128.0).floor() as i32 - self.at[1]);
        if self.rise.is_empty() || !(0..HORIZON).contains(&i) || !(0..HORIZON).contains(&j) || near < 1.0 {
            return false;
        }
        let up = top - eye.y;
        up / (if up > 0.0 { near } else { far }) < self.rise[(j * HORIZON + i) as usize]
    }
}

/// The worker: keeps the tiles round the camera, sends the species whose
/// stand changed.
struct Sower {
    plan: Arc<Plan>,
    ground: Arc<crate::terrain::Source>,
    noise: Noise,
    curves: Vec<Vec<f32>>,
    grass: f32,
    tiles: std::collections::HashMap<[i32; 3], Vec<Arc<Vec<Plant>>>>,
    /// a top level tile's ground, `COARSE` a value
    low: std::collections::HashMap<[i32; 2], Vec<f32>>,
    /// the stands sent, until the culler has let go of them: tens of
    /// megabytes are freed here, not in the middle of a frame
    sent: Vec<Arc<Stand>>,
}

#[derive(Default)]
pub struct News {
    pub stands: Vec<(usize, Arc<Stand>)>,
    pub horizon: Option<Arc<Horizon>>,
}

impl Sower {
    fn step(&mut self, eye3: Vec3) -> News {
        let eye = [eye3.x, eye3.z];
        let mut levels: Vec<i32> = self.plan.layers.iter().map(|l| l.level).collect();
        levels.sort_unstable();
        levels.dedup();
        let want: std::collections::HashSet<[i32; 3]> = levels.iter().flat_map(|&l| tiles_at(l, eye)).collect();
        let mut stale = vec![false; self.plan.species.len()];
        let mut touch = |t: &[Arc<Vec<Plant>>]| for (s, p) in stale.iter_mut().zip(t) { *s |= !p.is_empty() };
        self.tiles.retain(|k, t| want.contains(k) || { touch(t); false });
        for &k in want.iter().filter(|k| !self.tiles.contains_key(*k)).collect::<Vec<_>>() {
            let (s, w) = (tile_size(k[0]), tile_size(k[0]) + 4);
            let texels = self.ground.texels_1m(k[1] * s - 1, k[2] * s - 1, w, w);
            if k[0] == TOP {
                let n = s / COARSE;
                self.low.insert([k[1], k[2]], (0..n * n).map(|c| {
                    let (x0, z0) = (c % n * COARSE + 1, c / n * COARSE + 1);
                    (z0..z0 + COARSE).step_by(4).flat_map(|z| (x0..x0 + COARSE).step_by(4).map(move |x| (z * w + x) as usize))
                        .map(|i| if texels[i] >> 31 != 0 { f32::MIN } else { (texels[i] & 0xffff) as f32 / 64.0 }).fold(f32::MAX, f32::min)
                }).collect());
            }
            let mut out = vec![Vec::new(); self.plan.species.len()];
            sow(&self.plan, &self.noise, &self.curves, self.grass, k, &texels, w, &mut out);
            let t: Vec<Arc<Vec<Plant>>> = out.into_iter().map(|mut v| {
                v.sort_by_key(|p| ((p.at[2] / 128.0).floor() as i32, (p.at[0] / 128.0).floor() as i32));
                v.shrink_to_fit();
                Arc::new(v)
            }).collect();
            touch(&t);
            self.tiles.insert(k, t);
        }
        let mut keys: Vec<[i32; 3]> = self.tiles.keys().copied().collect();
        keys.sort_unstable();
        let stands: Vec<(usize, Arc<Stand>)> = stale.iter().enumerate().filter(|s| *s.1).map(|(i, _)| {
            (i, Arc::new(stand(&keys.iter().map(|k| self.tiles[k][i].clone()).collect::<Vec<_>>())))
        }).collect();
        self.sent.retain(|s| Arc::strong_count(s) > 1);
        self.sent.extend(stands.iter().map(|s| s.1.clone()));
        self.low.retain(|k, _| want.contains(&[TOP, k[0], k[1]]));
        let n = tile_size(TOP) / COARSE;
        let horizon = Horizon::new(eye3, |x, z| {
            self.low.get(&[x.div_euclid(n), z.div_euclid(n)]).map(|t| t[(z.rem_euclid(n) * n + x.rem_euclid(n)) as usize])
        });
        News { stands, horizon: Some(Arc::new(horizon)) }
    }
}

/// This thread gives way to every other: sowing a square kilometre may take
/// its time, a frame may not.
fn quiet() {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        extern "system" {
            fn GetCurrentThread() -> isize;
            fn SetThreadPriority(thread: isize, priority: i32) -> i32;
        }
        // SAFETY: the pseudo handle of the calling thread is always valid
        unsafe { SetThreadPriority(GetCurrentThread(), -2) };
    }
}

/// The plants round the camera, kept up by a thread.
pub struct Planting {
    ask: std::sync::mpsc::Sender<Vec3>,
    news: std::sync::mpsc::Receiver<News>,
    last: Option<Vec3>,
    /// the first plants have been handed out
    begun: bool,
    pub species: usize,
}

impl Planting {
    pub fn new(plan: Arc<Plan>, ground: Arc<crate::terrain::Source>) -> Planting {
        let (ask, asked) = std::sync::mpsc::channel::<Vec3>();
        let (tell, news) = std::sync::mpsc::channel();
        let species = plan.species.len();
        std::thread::Builder::new().name("planting".into()).spawn(move || {
            // the game's GrassDensity: Low 0.05, Medium 0.1, High 0.2, Ultra 0.4
            let grass = crate::envc::var("EVOVIEW_PLANT_GRASS").ok().and_then(|v| v.parse().ok()).unwrap_or(0.1);
            let curves = plan.layers.iter().map(|l| l.presence.map_or(Vec::new(), |p| curve(p[1], p[2]))).collect();
            let mut s = Sower { plan, ground, noise: Noise::new(), curves, grass, tiles: Default::default(), low: Default::default(), sent: Vec::new() };
            // (the first frame waits for the first ones)
            let mut first = true;
            while let Ok(mut at) = asked.recv() {
                while let Ok(a) = asked.try_recv() {
                    at = a;
                }
                if tell.send(s.step(at)).is_err() {
                    break;
                }
                if std::mem::take(&mut first) {
                    quiet();
                }
            }
        }).expect("planting thread");
        Planting { ask, news, last: None, begun: false, species }
    }

    /// Begin where the camera will be, while the rest of the scene is still
    /// being made: sowing the first tiles takes seconds.
    pub fn prime(&mut self, eye: Vec3) {
        self.last = Some(eye);
        let _ = self.ask.send(eye);
    }

    /// The camera is at `eye`: what changed since the last call. The first
    /// call waits for the first plants.
    pub fn update(&mut self, eye: Vec3) -> News {
        let first = !std::mem::replace(&mut self.begun, true);
        if self.last.map_or(true, |l| (l - eye).abs().max_element() > 6.0) {
            self.last = Some(eye);
            let _ = self.ask.send(eye);
        }
        let mut out = if first { crate::perf::time("first plants (wait)", || self.news.recv().unwrap_or_default()) } else { News::default() };
        while let Ok(n) = self.news.try_recv() {
            crate::bench::note(|| format!("plants {} species, {} in all", n.stands.len(), n.stands.iter().map(|s| s.1.plants.len()).sum::<usize>()));
            out.stands.extend(n.stands);
            out.horizon = n.horizon.or(out.horizon);
        }
        if first {
            let n: usize = out.stands.iter().map(|s| s.1.plants.len()).sum();
            println!("planting: {} species, {n} plants round the camera", out.stands.len());
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hash_and_noise_are_the_games() {
        assert_eq!(hash(hash(5, 7), 4), 0x8c00_4014_2ec3_7881);
        let n = Noise::new();
        // on the lattice Perlin noise is nothing; between, in its range
        assert_eq!(n.at(3.0, -4.0), 0.0);
        let v: Vec<f32> = (0..4000).map(|i| n.at(i as f32 * 0.37 - 700.0, i as f32 * 0.21 + 3.0)).collect();
        assert!(v.iter().all(|v| v.abs() <= 1.05) && v.iter().any(|v| *v > 0.5) && v.iter().any(|v| *v < -0.5));
        let c = curve(1.0, 2.0);
        assert!(c[0] == 0.0 && (c[999] - 1.0).abs() < 1e-6 && c.windows(2).all(|w| w[0] <= w[1]));
    }

    fn plan() -> Plan {
        let l = |at, level, spacing| Layer { at, material: 6, level, spacing, meshes: vec![Some(0)], presence: None, turned: true,
                                             scale: Some([1.0, 2.0]), slope: None, leans: false };
        Plan { layers: vec![l([0, 0], 1, 7.0), l([0, 1], 0, 3.0)], species: vec![Species { path: "a".into(), grass: false, tree: false }], planted: 1 << 6 }
    }

    #[test]
    fn plants_stand_on_their_ground_and_nowhere_else() {
        let (p, w) = (plan(), 64 + 4);
        // material 6 at 10 m west of x = 32, 3 east of it; a cleared strip
        let texels: Vec<u32> = (0..w * w).map(|i| {
            let (x, z) = (i % w - 1, i / w - 1);
            640 | (if x < 32 { 6 } else { 3 }) << 16 | ((z < 8) as u32) << 25
        }).collect();
        let sown = || {
            let mut out = vec![Vec::new()];
            sow(&p, &Noise::new(), &[vec![], vec![]], 1.0, [1, 0, 0], &texels, w, &mut out);
            out.remove(0)
        };
        let v = sown();
        assert!(v.len() > 15 && v.len() < 40, "{}", v.len());
        for q in &v {
            assert!(q.at[0] < 32.0 && q.at[2] >= 7.0 && q.at[1] == 10.0 && (1.0..=2.0).contains(&q.at[3]), "{:?}", q.at);
        }
        assert_eq!(v, sown());
        let s = stand(&[Arc::new(v.clone()), Arc::new(vec![])]);
        assert_eq!((s.plants.len(), s.cells.len()), (v.len(), 1));
    }

    /// A ridge 100 m high 1 km off, the eye at 2 m on a plain.
    #[test]
    fn a_ridge_hides_the_woods_behind_it() {
        let eye = Vec3::new(10.0, 2.0, 10.0);
        let h = Horizon::new(eye, |x, _| Some(if x == 1000 / COARSE { 100.0 } else { 0.0 }));
        assert!(h.hides(eye, 2000.0, 10.0, 30.0, 1950.0, 2080.0));
        assert!(!h.hides(eye, 2000.0, 10.0, 230.0, 1950.0, 2080.0));
        assert!(!h.hides(eye, 800.0, 10.0, 30.0, 750.0, 900.0));
        assert!(!h.hides(eye, -2000.0, 10.0, 30.0, 1950.0, 2080.0));
        assert!(!Horizon::default().hides(eye, 0.0, 0.0, 0.0, 10.0, 10.0));
    }

    #[test]
    fn tiles_reach_three_sizes_out() {
        let t: Vec<_> = tiles_at(4, [100.0, -100.0]).collect();
        assert_eq!(t.len(), 49);
        assert!(t.contains(&[4, -3, -4]) && t.contains(&[4, 3, 2]) && !t.contains(&[4, 4, 0]));
    }
}
