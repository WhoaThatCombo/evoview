//! CPU frustum + screen-size culling for static scenery.
//!
//! Tracks are vertex bound, not fill bound: Brands Hatch submits ~78 M
//! instanced triangles a frame (barriers, tyre walls, trees, grass) whether
//! or not they are on screen, and the frame time does not move between
//! 1600x900 and 400x225. Culling each INSTANCE against the view frustum and
//! dropping ones smaller than a pixel cuts that without touching the shader,
//! the vertex layout or the bind groups: visible instances are compacted into
//! the mesh's existing instance buffer and the draw uses the shorter count.
//!
//! Only static meshes are culled. Skinned car parts move with animation and
//! replay cars rewrite their own instance buffers, so both are left alone.

use crate::asset::Car;
use crate::render::GpuMesh;
use glam::{Mat4, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

/// Objects whose projected radius is below this many pixels are dropped.
/// Half a pixel: at that size a mesh covers at most a sample or two and
/// its triangles are pure vertex cost.
const MIN_PIXELS: f32 = 0.5;
/// The mirrors, the rear-view camera and the reflection probe leave out what
/// is farther than this and small in them (EVOVIEW_VIEW_FAR=m; the game's own
/// mirror view distance is 200 m on Medium): on the Nurburgring that was two
/// thirds of the rear camera's 4 M triangles, all behind the next hill.
const VIEW_FAR: f32 = 1000.0;
/// ... small: under this many times the size that is dropped at any distance
/// (1.5 px of radius in a mirror, 2 in the probe).
const VIEW_SPECK: f32 = 5.0;

/// Set in an instance's number: it is a plant of `Entry::stand` (planting.rs),
/// not one of the scene's placements.
const PLANT: u32 = 1 << 31;

/// The plants' LOD distances are this many times the scenery's: the woods
/// round a road are thousands of trees where a circuit has rows of them, and
/// at the scenery's own (the 3,000 triangle level to 375 m) they cost 2.5 ms
/// in the Ahr valley. ⚠ Our choice (the step from the game's Medium LOD
/// preset to its Low is 0.5). EVOVIEW_PLANT_LOD=x.
const PLANT_LOD: f32 = 0.3;
/// A tree of a smaller radius than this is not drawn, px, and undergrowth
/// (EVOVIEW_PLANT_PX, EVOVIEW_PLANT_LOW_PX; EVOVIEW_PLANT_HIDE=1: none, read
/// every frame for EVOVIEW_BENCH_AB).
const PLANT_PIXELS: f32 = 4.0;
const LOW_PIXELS: f32 = 12.0;
/// How far a mirror, the rear camera and the reflection probe see plants, m.
const PLANT_VIEWS: f32 = 300.0;
/// A cell of plants a view may see: how near and how far its plants can be.
#[derive(Clone, Copy)]
struct SeenCell {
    near: f32,
    far: f32,
    from: u32,
    to: u32,
}

/// The cells of the species at hand one view may see: the same for all of
/// its LODs, which come one after the other, so worked out once for them.
#[derive(Default)]
struct SeenCells {
    of: Option<Arc<crate::planting::Stand>>,
    cells: Vec<SeenCell>,
}

impl SeenCells {
    /// Those of `e`'s species its planes and `most` (m from `eye`) reach and
    /// no hill hides; every `slice.1`-th. The nearest first, so they hide
    /// the others.
    fn of(&mut self, e: &Entry, planes: &[Vec4], eye: Vec3, most: f32, slice: (u32, u32), hills: Option<&crate::planting::Horizon>) -> &[SeenCell] {
        if e.stand.cells.is_empty() {
            return &[];
        }
        if self.of.as_ref().is_some_and(|o| Arc::ptr_eq(o, &e.stand)) {
            return &self.cells;
        }
        self.of = Some(e.stand.clone());
        self.cells.clear();
        self.cells.extend(e.stand.cells.iter().enumerate().filter_map(|(i, c)| {
            if i as u32 % slice.1 != slice.0 {
                return None;
            }
            let grow = e.reach[1] * c.scale;
            let (lo, hi) = (c.lo - grow, c.hi + Vec3::new(grow, grow + e.reach[0].max(0.0) * c.scale, grow));
            let near = eye.clamp(lo, hi).distance(eye);
            if near >= most {
                return None;
            }
            let far = (eye - lo).abs().max((eye - hi).abs()).length();
            let shown = !planes.iter().any(|p| {
                let v = Vec3::new(if p.x > 0.0 { hi.x } else { lo.x }, if p.y > 0.0 { hi.y } else { lo.y }, if p.z > 0.0 { hi.z } else { lo.z });
                p.truncate().dot(v) + p.w < 0.0
            }) && !hills.is_some_and(|h| h.hides(eye, (c.lo.x + c.hi.x) * 0.5, (c.lo.z + c.hi.z) * 0.5, hi.y, near, far));
            shown.then_some(SeenCell { near, far, from: c.from, to: c.to })
        }));
        self.cells.sort_unstable_by(|a, b| a.near.total_cmp(&b.near));
        &self.cells
    }
}

/// Plants are drawn in rings this far out, m, every species of a ring before
/// the next ring: a near tree of one hides the far ones of all.
/// the views culled for: near, far, two mirrors, the probe, middle, and the
/// lamps' shadow maps (lampshadow.rs)
const SLOTS: usize = 6 + crate::lampshadow::JOBS;
const RINGS: [f32; 6] = [120.0, 250.0, 500.0, 1000.0, 1800.0, f32::INFINITY];
pub type Rings = [u32; RINGS.len()];

fn plant_env(name: &str, v: f32) -> f32 {
    crate::envc::var(name).ok().and_then(|s| s.parse().ok()).unwrap_or(v)
}

struct Entry {
    gpu: usize,
    /// the terrain's species this mesh is a level of, and what stands of it
    /// round the camera now
    species: Option<usize>,
    stand: Arc<crate::planting::Stand>,
    /// the mesh's own sphere for a plant: its centre's height, and a radius
    /// that holds however it is turned (both x its scale)
    own: [f32; 2],
    /// the largest `own` of its species' levels (what SeenCells tests with)
    reach: [f32; 2],
    /// plants the GPU mesh's instance buffer has room for
    room: usize,
    /// no placement of the scene's is mirrored (a plant never is)
    upright: bool,
    /// its species is a tree (planting.rs)
    tree: bool,
    /// `lod` and `band` for the plants (PLANT_LOD)
    plant_lod: Option<[f32; 2]>,
    plant_band: Option<Band>,
    /// what the mesh can cover against what its sphere says: the radius of a
    /// disc of half its surface over the sphere's (1 at most). A stretch of
    /// guard rail 130 m long and under a metre high is 0.1.
    fill: f32,
    tris: u32,
    /// world-space bounding spheres, one per instance (xyz centre, w radius)
    spheres: Vec<Vec4>,
    /// the mesh's own, unturned (only kept for the track editor)
    balls: Option<Vec4>,
    /// The instance rows (16 matrix floats + facing, bone base, wind
    /// height bounds), same order, as the placements' matrices - ONE list
    /// (the same Arc) for every LOD level of a prop standing at the same
    /// places, not 80 B per row per level (2.64 M rows for the
    /// Nordschleife's 527 k placements) - and this mesh's floats 16..20: one
    /// for all rows, or one per row (an animated prop's variant per instance).
    place: Arc<Vec<[f32; 16]>>,
    tail: Vec<[f32; 4]>,
    /// Shadow caster rows past `place`: placements of levels that send their
    /// casters here (shadow_to) where this mesh itself does not stand.
    extra: Vec<[f32; 16]>,
    /// those as the scene had them, once `rearrange` changed some
    extra_was: Option<Vec<[f32; 16]>>,
    extra_tail: Vec<[f32; 4]>,
    /// This level's instance -> its caster's row in the shadow_to mesh, when
    /// that does not stand at the same places (None: the same index).
    cast_map: Option<Vec<u32>>,
    /// visible instances last written, to skip identical uploads
    last: Vec<u32>,
    /// The shadow pass sees a different set (the light's box, not the
    /// camera's frustum), so it gets its own compacted buffer. Created on
    /// first use, only for instanced meshes.
    /// per shadow cascade (0 near, 1 far)
    /// per extra view: 0 near shadow, 1 far shadow, 2 mirror, 3 reflection probe, 4 rear-view camera,
    /// 5 middle shadow cascade
    shadow_buf: [Option<wgpu::Buffer>; SLOTS],
    shadow_count: [u32; SLOTS],
    /// the instances last uploaded per view, to skip identical uploads
    shadow_last: [Vec<u32>; SLOTS],
    /// squared [near, far) distance band when this is one LOD of a prop,
    /// x the current lodDistanceScale
    lod: Option<[f32; 2]>,
    /// that band and its fades in raw MeshLodData metres (lod_fade layout)
    raw_lod: Option<[f32; 2]>,
    raw_fade: [f32; 4],
    /// shadow cascades: whose buffer this LOD's casters go to (MeshEntry
    /// shadow_mesh as an entry index): None = its own, Some(None) = none
    shadow_to: Option<Option<usize>>,
    /// that, still as a Car::meshes index (resolved after build)
    shadow_src: Option<Option<usize>>,
    /// the dithered crossfade around that band (camera view only)
    band: Option<Band>,
    /// per visible instance last written: its dither-out amount (row[3])
    last_fade: Vec<f32>,
    /// Instance indices grouped by grid cell (Grid), each run in ascending
    /// order: (cell, start, end) into `order`. Empty for meshes with few
    /// instances, which are tested one by one.
    runs: Vec<(u32, u32, u32)>,
    /// per run: its largest instance radius (a run too small to show is
    /// skipped whole, see `Tiny`)
    run_r: Vec<f32>,
    order: Vec<u32>,
    /// mesh name (EVOVIEW_LOD_LOG)
    name: String,
    /// a placement of it is not where the scene had it (`rearrange`)
    moved: bool,
    /// what the game's mirrors and reflections make of it (`Others`), and
    /// half its box's diagonal, metres (placed once: the sphere it goes by)
    others: Option<Others>,
    wide: f32,
    /// how far the car's reflection cube has lost it (Side::lost): 0 all there
    lost: f32,
}

/// What a mesh file says of the views beside the main one (MeshData). A bit 1
/// is the mirrors, a bit 2 the cars' reflections.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Others {
    /// MeshType (f14): 1 tree, 2 grass, 3 crowd, 5 terrain, 6 road,
    /// 7 particle, 8 bush, 9 rain
    pub kind: u8,
    /// doNotRender (f135)
    pub hide: u8,
    /// extendedVisibility (f134): its own distance is twice as far
    pub far: u8,
    /// disableVisibilityCulling (f22)
    pub always: bool,
    /// irradianceVolumeGroundLevel (f15): it is ground
    pub ground: bool,
    /// lodOut (f4), metres before any scale; 0: none
    pub out: f32,
}

/// A view beside the main one and how far it sees what. The rules are the
/// client exe's of 20261211: 0x14213b4e0 for a mesh placed once, 0x14212a650
/// for a set of copies, 0x142134160 for the mirrors' distances.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Side {
    /// a mirror, and its lodDistanceScale
    Mirror(f32),
    /// a face of the car's reflection cube
    Cube,
}

/// The game's View Distance setting for mirrors (Medium), metres.
const MIRROR_FAR: f32 = 200.0;

impl Side {
    /// A mirror of that vertical field of view: Medium's lodDistanceScale 0.2
    /// (0x141eb4420) over min(1, fov / 80).
    pub fn mirror(fov_y: f32) -> Side {
        Side::Mirror(0.2 / (fov_y.to_degrees() / 80.0).clamp(1e-3, 1.0))
    }

    /// lodDistanceScale
    pub fn lod(&self) -> f32 {
        match self {
            Side::Mirror(s) => *s,
            Side::Cube => 1.0e-5,
        }
    }

    /// From how near this view sees a mesh, metres (of one placed once the
    /// sphere round its box counts, which may be 0 m away); None: never.
    pub fn reach(&self, o: &Others) -> Option<f32> {
        let bit = if matches!(self, Side::Cube) { 2 } else { 1 };
        if o.hide & bit != 0 || o.kind == 2 {
            return None;
        }
        if o.always {
            return Some(f32::INFINITY);
        }
        let twice = if o.far & bit != 0 { 2.0 } else { 1.0 };
        let own = if o.out > 0.0 { o.out * twice } else { f32::INFINITY };
        match self {
            // whichever is nearer: its own distance, or its kind's (0x14201a700)
            Side::Mirror(_) => Some(own.min(match o.kind {
                8 => return None,
                1 => MIRROR_FAR * 0.5,
                3 => MIRROR_FAR * 0.25,
                4 => MIRROR_FAR,
                5 => 2000.0,
                6 => 1000.0,
                0 if o.ground => 1000.0,
                0 => MIRROR_FAR,
                _ => f32::INFINITY,
            })),
            // (Medium: trees to the cube's 60 m, things to 15 m times the
            // scale: only what surrounds the car)
            Side::Cube => match o.kind {
                7 | 9 => None,
                1 => Some(60.0 * twice),
                5 => Some(own * self.lod()),
                _ => Some(15.0 * twice * self.lod()),
            },
        }
    }

    /// The distance of a placement's middle from which on this view has it no
    /// more. `wide`: of a mesh placed once, whose nearest side counts, half its
    /// box's diagonal; of a set of copies it is each one's middle, and `fade`
    /// metres more (ditheredLodOut).
    fn gone(&self, o: &Others, wide: Option<f32>, fade: f32) -> f32 {
        self.reach(o).map_or(0.0, |m| m + wide.unwrap_or(fade))
    }

    /// How far a mesh placed once, its middle `d` metres off, is gone from the
    /// cube round the car, 0 to 1. The game has it there or not, by `gone`. ⚠
    /// Ours fades it over a few metres to either side of that: a stand's roof
    /// came into the cube in one frame, and a wet road beside it went dark.
    fn lost(&self, o: &Others, wide: f32, d: f32) -> f32 {
        let (at, half) = (self.gone(o, Some(wide), 0.0), Self::half_fade(wide));
        if matches!(self, Side::Cube) && at.is_finite() { ((d - at) / half * 0.5 + 0.5).clamp(0.0, 1.0) } else { 0.0 }
    }

    fn half_fade(wide: f32) -> f32 {
        (0.15 * wide).min(10.0)
    }
}

impl Entry {
    /// Rows a shadow caster buffer of this mesh can hold: its own and the
    /// casters' `extra`.
    fn cast_len(&self) -> usize {
        // spheres: one per placement, in the Entry itself (place.len() is
        // behind the Arc - a cache miss per mesh per view)
        self.spheres.len() + self.extra.len()
    }

    /// Instance `k`'s bounding sphere.
    fn sphere(&self, k: u32) -> Vec4 {
        if k & PLANT == 0 {
            return self.spheres[k as usize];
        }
        self.plant_sphere(&self.stand.plants[(k & !PLANT) as usize])
    }

    fn plant_sphere(&self, p: &crate::planting::Plant) -> Vec4 {
        let [x, y, z, s] = p.at;
        Vec4::new(x, y + self.own[0] * s, z, self.own[1] * s)
    }

    /// The plants of `cells` (this species', see `SeenCells`) that may stand
    /// `near`..`far` from the eye, with the ring each cell is in.
    fn plants<'a>(&self, cells: &'a [SeenCell], near: f32, far: f32) -> impl Iterator<Item = (u32, usize)> + 'a {
        // (the nearest first)
        cells.iter().take_while(move |c| c.near < far).filter(move |c| c.far >= near).flat_map(|c| {
            let ring = RINGS.iter().position(|r| c.near < *r).unwrap_or(0);
            (c.from..c.to).map(move |k| (k | PLANT, ring))
        })
    }

    /// Append rows `ks` (`push_row`; the common case - one tail, no extras -
    /// without the per-row branches).
    fn push_rows(&self, ks: &[u32], out: &mut Vec<f32>) {
        out.reserve(ks.len() * 20);
        if self.tail.len() == 1 && self.extra.is_empty() {
            let t = self.tail[0];
            for &k in ks {
                out.extend_from_slice(if k & PLANT == 0 { &self.place[k as usize] } else { &self.stand.plants[(k & !PLANT) as usize].m });
                out.extend_from_slice(&t);
            }
        } else {
            for &k in ks {
                self.push_row(k as usize, out);
            }
        }
    }

    /// Append row `k` (past `place`: an `extra` row).
    fn push_row(&self, k: usize, out: &mut Vec<f32>) {
        let n = self.place.len();
        if k as u32 & PLANT != 0 {
            out.extend_from_slice(&self.stand.plants[k & !PLANT as usize].m);
            out.extend_from_slice(&self.tail[0]);
        } else if k < n {
            out.extend_from_slice(&self.place[k]);
            out.extend_from_slice(&self.tail[if self.tail.len() > 1 { k } else { 0 }]);
        } else {
            out.extend_from_slice(&self.extra[k - n]);
            out.extend_from_slice(&self.extra_tail[k - n]);
        }
    }
}

/// `Entry::fill` of mesh `src`, whose sphere's radius is `r`.
fn fill(car: &Car, src: usize, r: f32) -> f32 {
    let Some(m) = car.meshes.get(src) else { return 1.0 };
    let (p, i) = (car.floats(m.positions), car.u32s(m.indices));
    let at = |k: u32| p.get(k as usize * 3..k as usize * 3 + 3).map(|p| Vec3::new(p[0], p[1], p[2]));
    let area: f32 = i.chunks_exact(3).filter_map(|t| {
        let (a, b, c) = (at(t[0])?, at(t[1])?, at(t[2])?);
        Some((b - a).cross(c - a).length() * 0.5)
    }).sum();
    let q = (area / std::f32::consts::TAU).sqrt() / r.max(1e-3);
    if q.is_finite() { q.min(1.0) } else { 1.0 }
}

/// A matrix's bits (placement identity; NaN-safe, unlike f32 ==).
fn bits(m: &[f32; 16]) -> [u32; 16] {
    m.map(f32::to_bits)
}

/// The rows' floats 16..20 for mesh `src` at `n` rows: facing, then what
/// track::skin_rows / wind_rows write (as render.rs does for its buffer).
fn tails(car: &Car, src: usize, facing: f32, animated: bool, n: usize) -> Vec<[f32; 4]> {
    let mut flat = vec![0.0f32; n * 20];
    for r in flat.chunks_exact_mut(20) {
        r[16] = facing;
    }
    if animated || car.track_env.is_some() {
        crate::track::skin_rows(car, src, &mut flat);
        if car.track_env.is_some() {
            crate::track::wind_rows(&car.floats(car.meshes[src].positions), &mut flat);
        }
    }
    flat.chunks_exact(20).map(|r| [r[16], r[17], r[18], r[19]]).collect()
}

/// A coarse world grid over the instances' bounding spheres, so a view
/// rejects whole cells (frustum, LOD distance) before testing instances.
/// The Nordschleife places 529k instances; testing each one against every
/// view (main, mirror, probe, rear camera) was 20 ms of CPU a frame.
/// Results are identical: a cell passes whenever any sphere in it could,
/// and the visible instances are kept in their original order.
///
/// Only OCCUPIED cells are stored and walked (ascending by grid index): a
/// view walking every cell of the square cost +0.4 ms per Nordschleife-sized
/// tile of map (cells over empty land), and each mesh walking all of its
/// runs cost the same again. A view now walks the occupied cells once and,
/// in those that pass, the meshes' runs there (`refs`).
struct Grid {
    origin: Vec3,
    cell: f32,
    nx: u32,
    nz: u32,
    /// grid index -> occupied cell (u32::MAX: empty)
    dense_of: Vec<u32>,
    /// per occupied cell: the box of its spheres (centre +- radius) and of their centres
    boxes: Vec<[Vec3; 4]>,
    /// per occupied cell: its meshes' runs, refs[at[c]..at[c + 1]] as (entry, run)
    at: Vec<u32>,
    refs: Vec<(u32, u32)>,
    /// per occupied cell this update: frustum test passed, (min, max) squared distance
    vis: Vec<bool>,
    dist: Vec<[f32; 2]>,
    /// per occupied cell this update (main view): the least view depth
    /// (`row3` . centre) over its centres' box
    wmin: Vec<f32>,
}

/// Grid cell size in metres; meshes with fewer instances skip the grid.
const CELL: f32 = 96.0;
/// The most cells a grid gets (1 M: a 98 km square at CELL).
const GRID_MAX: f32 = 1_048_576.0;
const GRID_MIN: usize = 64;

impl Grid {
    fn build(spheres: &[&[Vec4]]) -> Option<Grid> {
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for s in spheres.iter().flat_map(|s| s.iter()) {
            lo = lo.min(s.truncate());
            hi = hi.max(s.truncate());
        }
        if lo.x > hi.x || !lo.is_finite() || !hi.is_finite() {
            return None;
        }
        // at most GRID_MAX cells, growing the cell for huge extents: one
        // stray instance ~400 km out made 4096 x 4096 cells (~800 MB, walked
        // four times a frame). In float: `as u32 + 1` overflowed past 4e11 m
        let (ex, ez) = ((hi.x - lo.x).max(0.0), (hi.z - lo.z).max(0.0));
        let mut cell = CELL;
        while ((ex / cell).floor() + 1.0) * ((ez / cell).floor() + 1.0) > GRID_MAX {
            cell *= 2.0;
        }
        let nx = ((ex / cell).floor() + 1.0).min(4096.0) as u32;
        let nz = ((ez / cell).floor() + 1.0).min(4096.0) as u32;
        let empty = [Vec3::splat(f32::MAX), Vec3::splat(f32::MIN), Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)];
        let mut g = Grid { origin: lo, cell, nx, nz, dense_of: vec![u32::MAX; (nx * nz) as usize], boxes: Vec::new(),
                           at: Vec::new(), refs: Vec::new(), vis: Vec::new(), dist: Vec::new(), wmin: Vec::new() };
        // the occupied cells, numbered in grid order
        for s in spheres.iter().flat_map(|s| s.iter()) {
            let c = g.full_cell(s.truncate()) as usize;
            g.dense_of[c] = 0;
        }
        let mut n = 0u32;
        for d in g.dense_of.iter_mut().filter(|d| **d != u32::MAX) {
            *d = n;
            n += 1;
        }
        g.boxes = vec![empty; n as usize];
        for s in spheres.iter().flat_map(|s| s.iter()) {
            let c = g.cell_of(s.truncate());
            let b = &mut g.boxes[c as usize];
            let (p, r) = (s.truncate(), Vec3::splat(s.w));
            b[0] = b[0].min(p - r);
            b[1] = b[1].max(p + r);
            b[2] = b[2].min(p);
            b[3] = b[3].max(p);
        }
        Some(g)
    }

    /// `wmin` for this update's view row (clip w = row3 . (p, 1)).
    fn update_depth(&mut self, row3: Vec4) {
        self.wmin.clear();
        for b in &self.boxes {
            let (lo, hi) = (b[2], b[3]);
            let v = Vec3::new(if row3.x >= 0.0 { lo.x } else { hi.x },
                              if row3.y >= 0.0 { lo.y } else { hi.y },
                              if row3.z >= 0.0 { lo.z } else { hi.z });
            self.wmin.push(row3.truncate().dot(v) + row3.w);
        }
    }

    fn full_cell(&self, p: Vec3) -> u32 {
        let x = (((p.x - self.origin.x) / self.cell).max(0.0) as u32).min(self.nx - 1);
        let z = (((p.z - self.origin.z) / self.cell).max(0.0) as u32).min(self.nz - 1);
        z * self.nx + x
    }

    /// The occupied cell holding `p` (one of the spheres the grid was built
    /// from; any other point may land in an empty cell: u32::MAX).
    fn cell_of(&self, p: Vec3) -> u32 {
        self.dense_of[self.full_cell(p) as usize]
    }

    /// Per occupied cell: whether its sphere box is inside every plane, and
    /// the squared distance range from `eye` to its centres.
    fn update(&mut self, planes: &[Vec4], eye: Vec3) {
        self.vis.clear();
        self.dist.clear();
        for b in &self.boxes {
            let (lo, hi) = (b[0], b[1]);
            let inside = planes.iter().all(|p| {
                // the box corner furthest along the plane normal
                let v = Vec3::new(if p.x >= 0.0 { hi.x } else { lo.x },
                                  if p.y >= 0.0 { hi.y } else { lo.y },
                                  if p.z >= 0.0 { hi.z } else { lo.z });
                p.truncate().dot(v) + p.w >= 0.0
            });
            self.vis.push(inside);
            let (clo, chi) = (b[2], b[3]);
            let near = eye.clamp(clo, chi) - eye;
            let far = (eye - clo).abs().max((chi - eye).abs());
            self.dist.push([near.length_squared(), far.length_squared()]);
        }
    }
}

/// The instances of `e` to test this update: false (test them all) when it
/// has no grid runs, else true with `out` holding those in cells that passed
/// and whose distance range meets the squared window [lo2, hi2) (distances
/// x s2, the LOD scale squared), in their original order.
/// A whole grid run whose largest instance would fail the caller's own
/// too-small test at the run's nearest point is skipped unread - every
/// instance in it fails that test too, so the visible set is unchanged.
#[derive(Clone, Copy)]
enum Tiny {
    No,
    /// radius < k x distance from the grid's focus (update_view): k squared
    Dist(f32),
    /// radius x focal < MIN_PIXELS x view depth (update): focal
    Proj(f32),
}

/// Each level whose shadow caster (shadow_to) stands at other places: its
/// `cast_map`, and the caster's `extra` rows for places it lacks.
fn map_casters(entries: &mut [Entry]) {
    let mut index: HashMap<usize, HashMap<[u32; 16], u32>> = HashMap::new();
    for ei in 0..entries.len() {
        let Some(Some(t)) = entries[ei].shadow_to else { continue };
        if t == ei || Arc::ptr_eq(&entries[ei].place, &entries[t].place) {
            continue;
        }
        let idx = index.entry(t).or_insert_with(|| {
            let mut h = HashMap::new();
            for (k, m) in entries[t].place.iter().enumerate() {
                h.entry(bits(m)).or_insert(k as u32);
            }
            h
        });
        let src = entries[ei].place.clone();
        let mut map = Vec::with_capacity(src.len());
        for m in src.iter() {
            let k = *idx.entry(bits(m)).or_insert_with(|| {
                let tg = &mut entries[t];
                tg.extra.push(*m);
                (tg.cast_len() - 1) as u32
            });
            map.push(k);
        }
        entries[ei].cast_map = Some(map);
    }
    let n = entries.iter().filter(|e| e.cast_map.is_some()).count();
    if n > 0 {
        println!("cull: {n} level(s) cast through a caster standing elsewhere; {} caster row(s) added",
                 entries.iter().map(|e| e.extra.len()).sum::<usize>());
    }
}

/// The grid over the entries with at least GRID_MIN instances, and their
/// runs (instances grouped by occupied cell) and the cells' refs to them.
fn grid_entries(entries: &mut [Entry]) -> Option<Grid> {
    let mut grid = {
        let big: Vec<&[Vec4]> = entries.iter().filter(|e| e.spheres.len() >= GRID_MIN).map(|e| e.spheres.as_slice()).collect();
        Grid::build(&big)
    };
    if let Some(g) = grid.as_ref() {
        for e in entries.iter_mut().filter(|e| e.spheres.len() >= GRID_MIN) {
            let mut keyed: Vec<(u32, u32)> = e.spheres.iter().enumerate()
                .map(|(k, s)| (g.cell_of(s.truncate()), k as u32)).collect();
            keyed.sort_unstable();
            e.order = keyed.iter().map(|k| k.1).collect();
            let mut i = 0;
            while i < keyed.len() {
                let c = keyed[i].0;
                let mut j = i;
                while j < keyed.len() && keyed[j].0 == c {
                    j += 1;
                }
                e.runs.push((c, i as u32, j as u32));
                e.run_r.push(keyed[i..j].iter().map(|k| e.spheres[k.1 as usize].w).fold(0.0f32, f32::max));
                i = j;
            }
        }
    }
    if let Some(g) = grid.as_mut() {
        link(g, entries);
    }
    grid
}

/// Each occupied cell's (entry, run) refs.
fn link(g: &mut Grid, entries: &[Entry]) {
    {
        let n = g.boxes.len();
        let mut at = vec![0u32; n + 1];
        for e in entries.iter() {
            for r in &e.runs {
                at[r.0 as usize + 1] += 1;
            }
        }
        for c in 0..n {
            at[c + 1] += at[c];
        }
        let mut fill = at.clone();
        let mut refs = vec![(0u32, 0u32); at[n] as usize];
        for (ei, e) in entries.iter().enumerate() {
            for (ri, r) in e.runs.iter().enumerate() {
                let f = &mut fill[r.0 as usize];
                refs[*f as usize] = (ei as u32, ri as u32);
                *f += 1;
            }
        }
        g.at = at;
        g.refs = refs;
    }
}

/// Per gridded entry: the instances in cells that passed this update and
/// whose distance range meets the entry's squared window `win(e)` (distances
/// x s2, the LOD scale squared), in their original order. Walks the occupied
/// cells once; a cell that fails costs nothing per mesh.
/// `part` (k, n): only every n-th cell, from the k-th (farmap.rs).
fn gather(g: &Grid, entries: &[Entry], win: impl Fn(&Entry) -> Option<[f32; 2]>, s2: f32, tiny: Tiny,
          part: (u32, u32), out: &mut Vec<Vec<u32>>) {
    out.resize_with(entries.len(), Vec::new);
    for v in out.iter_mut() {
        v.clear();
    }
    for c in (part.0 as usize..g.boxes.len()).step_by(part.1 as usize) {
        if !g.vis[c] {
            continue;
        }
        let [dmin, dmax] = g.dist[c];
        for &(ei, ri) in &g.refs[g.at[c] as usize..g.at[c + 1] as usize] {
            let e = &entries[ei as usize];
            let rmax = e.run_r[ri as usize];
            match tiny {
                Tiny::Dist(k2) if rmax * rmax < k2 * dmin => continue,
                Tiny::Proj(focal) => {
                    if let Some(&w) = g.wmin.get(c) {
                        if w > rmax && rmax * focal < MIN_PIXELS * w {
                            continue;
                        }
                    }
                }
                _ => {}
            }
            if let Some([lo2, hi2]) = win(e) {
                if dmax * s2 < lo2 || dmin * s2 >= hi2 {
                    continue;
                }
            }
            let (_, a, b) = e.runs[ri as usize];
            out[ei as usize].extend_from_slice(&e.order[a as usize..b as usize]);
        }
    }
    // back to the original order (the instances' draw order)
    for v in out.iter_mut().filter(|v| v.len() > 1) {
        v.sort_unstable();
    }
}

/// One LOD's camera-distance window with the game's crossfades (visibility
/// compute shader 033aa890): LOD L draws from lodIn[L] - dlt[L] to
/// lodIn[L+1] + dlt[L+1], fading IN over the first dlt[L] metres and OUT
/// over the last dlt[L+1]; the incoming level reaches full coverage at the
/// switch distance where the outgoing one starts to leave, so the pair never
/// shows a hole. Past lodOut the whole prop fades over ditheredLodOut.
/// Distances in metres, already x lodDistanceScale; the widths are not.
#[derive(Clone, Copy)]
struct Band {
    near: f32,
    far: f32,
    din: f32,
    dout: f32,
    out: f32,
    dlo: f32,
    /// squared: drawn at all [lo2, hi2), fully opaque [op_lo2, op_hi2)
    lo2: f32,
    hi2: f32,
    op_lo2: f32,
    op_hi2: f32,
}

impl Band {
    fn new(lod: [f32; 2], f: [f32; 4]) -> Option<Self> {
        let [near, far] = lod;
        let [din, dout, out, dlo] = f;
        if din <= 0.0 && dout <= 0.0 && out <= 0.0 {
            return None;
        }
        let sq = |x: f32| if x.is_finite() { x.max(0.0) * x.max(0.0) } else { f32::INFINITY };
        let mut hi = far + dout;
        let mut op_hi = far;
        if out > 0.0 {
            hi = hi.min(out + dlo);
            op_hi = op_hi.min(out);
        }
        Some(Band { near, far, din, dout, out, dlo,
                    lo2: sq(near - din), hi2: sq(hi), op_lo2: sq(near), op_hi2: sq(op_hi) })
    }

    /// Coverage 0..1 at `d2` (squared metres) inside [lo2, hi2), in the
    /// shader's 6-bit steps.
    fn coverage(&self, d2: f32) -> f32 {
        if d2 >= self.op_lo2 && d2 < self.op_hi2 {
            return 1.0;
        }
        let d = d2.sqrt();
        let mut t = 1.0f32;
        if self.out > 0.0 && d >= self.out && self.dlo > 0.0 {
            t = 1.0 - (d - self.out) / self.dlo;
        }
        if self.far.is_finite() && self.dout > 0.0 && d + self.dout >= self.far {
            t = 1.0 - (d - self.far) / self.dout;
        }
        if d < self.near && self.din > 0.0 {
            t = (d - (self.near - self.din)) / self.din;
        }
        (t.clamp(0.0, 1.0) * 63.0).floor() / 63.0
    }
}

pub struct Culler {
    entries: Vec<Entry>,
    grid: Option<Grid>,
    /// scratch: per entry, the instances a view tests (Grid)
    cands: Vec<Vec<u32>>,
    /// visible instance count per GPU mesh; None = not culled, draw as is
    counts: Vec<Option<u32>>,
    /// mean radius of what is drawn of each GPU mesh, px (`mean_px`)
    px: Vec<f32>,
    /// `near`, `fades` and `upright` of each GPU mesh
    near: Vec<(f32, bool, bool)>,
    /// GPU mesh -> entry index
    entry_of: Vec<Option<usize>>,
    /// scratch of the threads that share the entries out (`PARTS`)
    parts: Vec<Part>,
    /// scratch: what each entry shows in a view, before `cast`
    own: Vec<Vec<u32>>,
    /// shadow cascades: per entry, the instances it casts for (sources
    /// redirected by shadow_to)
    cast: Vec<Vec<u32>>,
    pub stats: (usize, usize),
    /// EVOVIEW_LOD_LOG: the previous main-view eye and the frame number
    log_eye: Option<Vec3>,
    log_frame: u32,
    /// the lodDistanceScale the bands were last built with
    scale: f32,
    /// rows the device's largest buffer holds
    max_rows: Option<usize>,
    /// (k, n): `set_far_slice`
    far_slice: (u32, u32),
    /// what the hills hide of the plants
    hills: Option<Arc<crate::planting::Horizon>>,
    /// per GPU mesh with plants: its instances up to the end of each ring
    /// (and: none of its own placements is mirrored, a tree)
    pub rings: Vec<(u32, Rings, bool, bool)>,
    /// placements changed by the track editor: entry, number, its sphere and
    /// row before
    changed: Vec<(usize, usize, Vec4, [f32; 16])>,
    /// ... and those the cleared areas hide, and which areas they were
    mown: Vec<(usize, usize, Vec4)>,
    /// meshes with spare copies: where those are parked, the entry, the first
    spares: Vec<(f32, usize, usize)>,
    /// placements of the look left out, and spare ones in use: as `mown` and
    /// `changed`
    left: Vec<(usize, usize, Vec4)>,
    /// some squares of the look are another map by now: its ground and roads
    /// throw no shade meanwhile (the old hill lay in shadow over the new road)
    cut: bool,
    /// the scene's own meshes, before the look's
    mine: usize,
    stood: Vec<(usize, usize, Vec4, [f32; 16])>,
    areas: Vec<crate::edit::scenery::Area>,
}

/// The entries are culled in this many pieces per thread, each by whichever
/// thread is free (simpool.rs): a piece keeps its order and touches its own
/// entries only, so what is drawn does not depend on the threads.
const PARTS: usize = 4;

/// One piece's scratch, and what the main view gets from it.
#[derive(Default)]
struct Part {
    scratch: Vec<f32>,
    vis: Vec<u32>,
    fade: Vec<f32>,
    rings: Vec<(u32, Rings, bool, bool)>,
    /// (GPU mesh, instances, mean radius in px, `near`)
    drawn: Vec<(usize, u32, f32, (f32, bool, bool))>,
    /// (shown, total)
    stats: (usize, usize),
    /// instance buffers that were too small, made anew
    grown: Vec<(usize, wgpu::Buffer)>,
}

/// The session's scenery is culled, so a mesh's instance buffer begins with
/// room for ROWS and grows to what is in sight at once (`Culler::update`),
/// instead of a row for each of its placements: 790 MB of buffers on the free
/// roam map, of which a hundred were written. Set by render::run for the first
/// scene. EVOVIEW_ROWS_ALL=1: a row for each, as before.
pub static GROW_ROWS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
pub const ROWS: usize = 32;

fn rows_buffer(device: &wgpu::Device, rows: usize) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("instances"),
        size: (rows * 80) as u64,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    })
}

/// Local bounding sphere of a mesh's positions: AABB centre, max distance;
/// and half the AABB's diagonal.
fn local_sphere(pos: &[f32]) -> Option<(Vec3, f32, f32)> {
    if pos.len() < 3 {
        return None;
    }
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in pos.chunks_exact(3) {
        let v = Vec3::new(p[0], p[1], p[2]);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let c = (lo + hi) * 0.5;
    let r = pos
        .chunks_exact(3)
        .map(|p| Vec3::new(p[0], p[1], p[2]).distance_squared(c))
        .fold(0.0f32, f32::max)
        .sqrt();
    (r.is_finite() && c.is_finite()).then_some((c, r, (hi - lo).length() * 0.5))
}

impl Culler {
    /// `skip` marks GPU meshes that must never be culled (replay cars).
    pub fn build(car: &Car, meshes: &[GpuMesh], skip: &[usize]) -> Self {
        let mut entries = Vec::new();
        // placement lists already built, by (length, sampled hash)
        let mut shared: HashMap<(usize, u64), Vec<Arc<Vec<[f32; 16]>>>> = HashMap::new();
        // each mesh's own part of it, side by side
        struct Made<'a> {
            src: &'a crate::asset::MeshEntry,
            c: Vec3,
            r: f32,
            wide: f32,
            xfs: std::borrow::Cow<'a, [[f32; 16]]>,
            spheres: Vec<glam::Vec4>,
            tail: Vec<[f32; 4]>,
            key: (usize, u64),
            upright: bool,
            fill: f32,
        }
        let make = |gi: usize| -> Option<Made> {
            let m = &meshes[gi];
            let src = car.meshes.get(m.src)?;
            // skinned geometry moves; its rest-pose bounds are not safe -
            // except the track's animated props, which stay where they stand
            // (their sphere gets some slack for waving arms and flags)
            let animated = crate::track::is_animated(car, m.src);
            if !animated && src.bone_wgt.is_some() && !car.floats(src.bone_wgt).iter().all(|&w| w == 0.0) {
                return None;
            }
            let (c, r, wide) = local_sphere(&car.floats(src.positions))?;
            let r = if animated { r * 1.5 + 0.5 } else { r };
            // Camera-facing cards rotate about their origin in the shader, so
            // bound them by a sphere around the origin instead.
            let (c, r) = if src.facing != 0 { (Vec3::ZERO, c.length() + r) } else { (c, r) };
            let facing = src.facing as f32;
            let xfs: std::borrow::Cow<[[f32; 16]]> = if src.xforms.is_empty() {
                vec![Mat4::IDENTITY.to_cols_array()].into()
            } else {
                (&src.xforms[..]).into()
            };
            let mut spheres = Vec::with_capacity(xfs.len());
            for xf in xfs.iter() {
                let mm = Mat4::from_cols_array(xf);
                let wc = mm.transform_point3(c);
                let s = mm.x_axis.truncate().length()
                    .max(mm.y_axis.truncate().length())
                    .max(mm.z_axis.truncate().length());
                spheres.push(wc.extend(r * s));
            }
            let wide = wide * spheres.first().map_or(1.0, |s| s.w / r.max(1e-6));
            let mut tail = tails(car, m.src, facing, animated, xfs.len());
            if tail.windows(2).all(|w| w[0] == w[1]) {
                tail.truncate(1);
                tail.shrink_to_fit();
            }
            // the LOD levels of a prop share one placement list
            let key = {
                let mut h: u64 = 0xcbf29ce484222325;
                for xf in xfs.iter().step_by((xfs.len() / 64).max(1)) {
                    for b in bits(xf) {
                        h = (h ^ b as u64).wrapping_mul(0x100000001b3);
                    }
                }
                (xfs.len(), h)
            };
            let upright = upright(&xfs);
            Some(Made { src, c, r, wide, spheres, tail, key, upright, fill: fill(car, m.src, r), xfs })
        };
        let mut made: Vec<(usize, Option<Made>)> = (0..meshes.len()).filter(|gi| !skip.contains(gi)).map(|gi| (gi, None)).collect();
        crate::simpool::Pool::new(std::thread::available_parallelism().map_or(4, |n| n.get() / 2).clamp(1, 8))
            .for_each_mut(&mut made, |_, (gi, d)| *d = make(*gi));
        for (gi, d) in made {
            let Some(Made { src, c, r, wide, xfs, spheres, tail, key, upright, fill }) = d else { continue };
            let m = &meshes[gi];
            let same = shared.entry(key).or_default();
            let place = match same.iter().find(|a| bytemuck::cast_slice::<_, u8>(&a[..]) == bytemuck::cast_slice::<_, u8>(&xfs[..])) {
                Some(a) => a.clone(),
                None => {
                    let a = Arc::new(xfs.into_owned());
                    same.push(a.clone());
                    a
                }
            };
            entries.push(Entry {
                species: car.track_env.as_ref().and_then(|t| t.planted.iter().find(|p| p.0 == m.src)).map(|p| p.1),
                stand: Default::default(),
                own: [c.y, r + Vec3::new(c.x, 0.0, c.z).length()],
                reach: [c.y, r + Vec3::new(c.x, 0.0, c.z).length()],
                room: 0,
                upright,
                tree: false,
                plant_lod: None,
                plant_band: None,
                fill,
                tris: m.draws.iter().map(|d| d.1 / 3).sum(),
                gpu: gi, balls: crate::edit::on().then(|| c.extend(r)), spheres, place, tail, extra: Vec::new(), extra_was: None, extra_tail: Vec::new(), cast_map: None,
                last: Vec::new(), shadow_buf: Default::default(), shadow_count: [0; SLOTS], shadow_last: Default::default(),
                lod: None,
                band: None,
                raw_lod: src.lod,
                raw_fade: src.lod_fade,
                shadow_to: None,
                shadow_src: src.shadow_mesh,
                last_fade: Vec::new(),
                runs: Vec::new(),
                run_r: Vec::new(),
                order: Vec::new(),
                name: src.name.clone(),
                moved: false,
                others: src.others,
                wide,
                lost: 0.0,
            });
        }
        // EVOVIEW_CULL_GRID=0: test every instance in every view
        let grid = if crate::envc::var("EVOVIEW_CULL_GRID").map_or(true, |v| v != "0") {
            grid_entries(&mut entries)
        } else {
            None
        };
        let mut entry_of = vec![None; meshes.len()];
        for (k, e) in entries.iter().enumerate() {
            entry_of[e.gpu] = Some(k);
        }
        // shadow casters by Car::meshes index -> entry index
        let by_src: std::collections::HashMap<usize, usize> = meshes.iter().enumerate()
            .filter_map(|(gi, m)| entry_of[gi].map(|k| (m.src, k))).collect();
        for e in entries.iter_mut() {
            e.shadow_to = match e.shadow_src {
                None => None,
                Some(None) => Some(None),
                // a target that was not built (culled away) keeps the old way
                Some(Some(t)) => by_src.get(&t).map(|&k| Some(k)),
            };
        }
        // a level whose shadow caster does not stand where it does: its
        // casters go to that mesh's rows by placement, the missing ones
        // added after its own (indexing the caster's rows with the level's
        // own instance numbers drew the wrong places - or ran off the end)
        map_casters(&mut entries);
        for e in entries.iter_mut().filter(|e| !e.extra.is_empty()) {
            let src = meshes[e.gpu].src;
            let animated = crate::track::is_animated(car, src);
            let all = tails(car, src, e.tail[0][0], animated, e.cast_len());
            e.extra_tail = all[e.place.len()..].to_vec();
        }
        Culler {
            entries,
            grid,
            cands: Vec::new(),
            entry_of,
            counts: vec![None; meshes.len()],
            px: vec![f32::MAX; meshes.len()],
            near: vec![(0.0, true, false); meshes.len()],
            parts: Vec::new(),
            own: Vec::new(),
            cast: Vec::new(),
            stats: (0, 0),
            log_eye: None,
            log_frame: 0,
            scale: 0.0,
            max_rows: None,
            far_slice: (0, 1),
            hills: None,
            rings: Vec::new(),
            changed: Vec::new(),
            mown: Vec::new(),
            spares: Vec::new(),
            left: Vec::new(),
            mine: usize::MAX,
            cut: false,
            stood: Vec::new(),
            areas: Vec::new(),
        }.with_scale(lod_scale(None))
    }

    /// The track editor has moved, copied and taken away some of the scenery
    /// (src/edit/scenery.rs): draws it so, from the scene as it was loaded.
    pub fn rearrange(&mut self, c: &crate::edit::scenery::Changes) {
        use crate::edit::scenery::{sort_of, Sort};
        let own = self.mine;
        let mut touched = std::collections::HashSet::new();
        for (i, e) in self.entries.iter_mut().enumerate() {
            if let Some(w) = e.extra_was.take() {
                e.extra = w;
                touched.insert(i);
            }
        }
        for (e, k, s, m) in self.changed.drain(..).rev() {
            let x = &mut self.entries[e];
            x.spheres[k] = s;
            if x.place[k] != m {
                Arc::make_mut(&mut x.place)[k] = m;
            }
            touched.insert(e);
        }
        const GONE: Vec4 = Vec4::new(0.0, -1.0e9, 0.0, 0.0);
        // (a level's or a shadow's name goes on after a #)
        let names: Vec<String> = self.entries.iter().map(|e| crate::edit::scenery::base_name(e.name.split('#').next().unwrap_or(""))).collect();
        // ---- areas: what stands in many places by where it stands (gone
        // through again only when they are others: a million tufts of grass)
        let fresh = self.areas != c.areas;
        if fresh {
            for (e, k, s) in self.mown.drain(..) {
                self.entries[e].spheres[k] = s;
                touched.insert(e);
            }
            self.areas = c.areas.clone();
        }
        let paths: HashMap<&str, Sort> = c.sorts.iter().map(|(n, p)| (n.as_str(), sort_of(p))).collect();
        for a in c.areas.iter().filter(|_| fresh) {
            let (lo, hi) = a.bounds();
            for (i, e) in self.entries.iter_mut().enumerate().filter(|(_, e)| e.spheres.len() > 1 && e.gpu < own) {
                if !a.takes(paths.get(names[i].as_str()).copied().unwrap_or(Sort::Grass)) {
                    continue;
                }
                for k in 0..e.spheres.len() {
                    let (x, z) = (e.place[k][12], e.place[k][14]);
                    if x >= lo.x && x <= hi.x && z >= lo.z && z <= hi.z && e.spheres[k] != GONE && crate::edit::things::inside(&a.p, x, z) {
                        self.mown.push((i, k, e.spheres[k]));
                        e.spheres[k] = GONE;
                        touched.insert(i);
                    }
                }
            }
        }
        // ---- single ones
        let mut by: HashMap<&str, Vec<&crate::edit::scenery::Change>> = HashMap::new();
        c.list.iter().for_each(|x| by.entry(x.name.as_str()).or_default().push(x));
        for (i, e) in self.entries.iter_mut().enumerate().filter(|(_, e)| e.gpu < own) {
            let Some(l) = by.get(names[i].as_str()) else { continue };
            // (as they were: a copy has the colour of what it was made from)
            let was = e.place.clone();
            for k in 0..e.spheres.len() {
                let p = Vec3::new(e.place[k][12], e.place[k][13], e.place[k][14]);
                let Some(x) = l.iter().find(|x| x.was.distance_squared(p) < 0.16 * 0.16) else { continue };
                // (a copy of one that an area has cleared is still a copy)
                self.changed.push((i, k, e.spheres[k], e.place[k]));
                touched.insert(i);
                let Some(to) = x.to else { e.spheres[k] = GONE; continue };
                // the ball round it, from the mesh's own
                let from = Mat4::from_cols_array(&e.place[k]);
                let s = |m: &Mat4| m.x_axis.truncate().length().max(m.y_axis.truncate().length()).max(m.z_axis.truncate().length()).max(1e-6);
                let old = self.changed.last().map(|c| c.2).filter(|s| *s != GONE).unwrap_or(e.balls.map_or(GONE, |b| from.transform_point3(b.truncate()).extend(b.w * s(&from))));
                e.spheres[k] = carried(&from, &to, old.truncate()).extend(old.w / s(&from) * s(&to));
                Arc::make_mut(&mut e.place)[k] = numbered(&to, was.iter().find(|m| x.first.w_axis.truncate().distance_squared(Vec3::new(m[12], m[13], m[14])) < 0.16 * 0.16).unwrap_or(&was[k]));
                e.moved = true;
                // (its cell of the grid is the old one: tested one by one now)
                (e.runs, e.run_r, e.order) = Default::default();
            }
            let was = e.extra.clone();
            let mut any = false;
            for r in e.extra.iter_mut() {
                let p = Vec3::new(r[12], r[13], r[14]);
                if let Some(x) = l.iter().find(|x| x.was.distance_squared(p) < 0.16 * 0.16) {
                    *r = numbered(&x.to.unwrap_or(Mat4::from_scale(Vec3::splat(1e-6))), r);
                    any = true;
                }
            }
            e.extra_was = any.then_some(was);
        }
        // (the grid no longer leads to those tested one by one)
        if let Some(g) = self.grid.as_mut() {
            link(g, &self.entries);
        }
        for i in touched {
            let e = &mut self.entries[i];
            e.last = vec![u32::MAX];
            e.shadow_last.iter_mut().for_each(|l| *l = vec![u32::MAX]);
        }
    }

    /// Its meshes are the scene's from number `by` on, of `total` in all (the
    /// track editor's look of the map: built on its own, then appended).
    pub fn shift(&mut self, by: usize, total: usize) {
        for e in &mut self.entries {
            e.gpu += by;
            // the ground and the roads lie by themselves: the shader cuts out
            // of them what is another by now (edit.wgsl), and knows them by this
            if e.place.len() == 1 && e.place[0][12..15] == [0.0; 3] {
                Arc::make_mut(&mut e.place)[0][11] = 1.0;
                e.moved = true;
            }
        }
        fn front<T: Clone>(v: &mut Vec<T>, by: usize, total: usize, x: T) {
            v.splice(0..0, std::iter::repeat(x.clone()).take(by));
            v.resize(total, x);
        }
        front(&mut self.entry_of, by, total, None);
        front(&mut self.counts, by, total, None);
        front(&mut self.px, by, total, f32::MAX);
        front(&mut self.near, by, total, (0.0, true, false));
    }

    /// The look of what a map adds to the track it is based on goes on after
    /// the track's own meshes.
    pub fn join(&mut self, mut l: Culler, by: usize, total: usize) {
        l.shift(by, total);
        self.mine = by;
        let at = self.entries.len();
        for e in &mut l.entries {
            e.shadow_to = e.shadow_to.map(|t| t.map(|t| t + at));
            // (not in this one's grid: tested one by one)
            (e.runs, e.run_r, e.order) = Default::default();
        }
        self.entry_of.resize(total, None);
        self.counts.resize(total, None);
        self.px.resize(total, f32::MAX);
        self.near.resize(total, (0.0, true, false));
        for (gi, k) in l.entry_of.iter().enumerate().filter_map(|(gi, k)| Some((gi, (*k)?))) {
            self.entry_of[gi] = Some(k + at);
        }
        self.entries.append(&mut l.entries);
    }

    /// Without the meshes from number `n` on.
    pub fn part(&mut self, n: usize) {
        let keep = self.entries.iter().take_while(|e| e.gpu < n).count();
        self.entries.truncate(keep);
        self.entry_of.truncate(n);
        self.counts.truncate(n);
        self.px.truncate(n);
        self.near.truncate(n);
        self.left.retain(|m| m.0 < keep);
        self.stood.retain(|m| m.0 < keep);
        self.spares.clear();
        if let Some(g) = self.grid.as_mut() {
            link(g, &self.entries);
        }
    }

    /// Leaves out what stands in the squares of the map that were changed
    /// since the look was made (src/edit/look.rs); None: everything is there.
    /// Its meshes are those from `from` on.
    pub fn leave_out(&mut self, m: Option<&crate::edit::look::Mask>, from: usize) {
        const GONE: Vec4 = Vec4::new(0.0, -1.0e9, 0.0, 0.0);
        let mut touched = std::collections::HashSet::new();
        for (e, k, s) in self.left.drain(..) {
            self.entries[e].spheres[k] = s;
            touched.insert(e);
        }
        self.cut = m.is_some_and(|m| m.any);
        // (what stands in for the map's new things stands there now)
        let new: std::collections::HashSet<(usize, usize)> = self.stood.iter().map(|c| (c.0, c.1)).collect();
        if let Some(m) = m.filter(|m| m.any) {
            for (i, e) in self.entries.iter_mut().enumerate().filter(|(_, e)| e.gpu >= from) {
                for k in 0..e.spheres.len() {
                    let p = &e.place[k];
                    if !new.is_empty() && new.contains(&(i, k)) {
                        continue;
                    }
                    // (the ground and the roads lie where they were made:
                    // the shader cuts them)
                    if (p[12], p[13], p[14]) != (0.0, 0.0, 0.0) && m.has(p[12], p[14]) {
                        self.left.push((i, k, e.spheres[k]));
                        e.spheres[k] = GONE;
                        touched.insert(i);
                    }
                }
            }
        }
        for i in touched {
            let e = &mut self.entries[i];
            e.last = vec![u32::MAX];
            e.shadow_last.iter_mut().for_each(|l| *l = vec![u32::MAX]);
        }
    }

    /// Spare copies put where the map has something its look does not have yet
    /// (src/edit/look.rs): which mesh's (where they are parked), which of
    /// them, where to. Those of the last time go back.
    pub fn stand_in(&mut self, l: &[(f32, usize, Mat4)], from: usize) {
        let parked = crate::edit::scenery::PARKED + 500.0;
        if self.spares.is_empty() {
            for (i, e) in self.entries.iter_mut().enumerate().filter(|(_, e)| e.gpu >= from) {
                if let Some(k) = e.place.iter().position(|p| p[13] < parked) {
                    self.spares.push((e.place[k][12], i, k));
                    // (their cell of the grid is the parked one: one by one)
                    (e.runs, e.run_r, e.order) = Default::default();
                }
            }
            if let Some(g) = self.grid.as_mut() {
                link(g, &self.entries);
            }
        }
        let mut touched = std::collections::HashSet::new();
        for (e, k, s, m) in self.stood.drain(..).rev() {
            let x = &mut self.entries[e];
            x.spheres[k] = s;
            Arc::make_mut(&mut x.place)[k] = m;
            touched.insert(e);
        }
        for (x, n, to) in l {
            for (_, i, first) in self.spares.iter().filter(|s| (s.0 - x).abs() < 0.5) {
                let e = &mut self.entries[*i];
                let k = first + n;
                if k >= e.place.len() {
                    continue;
                }
                self.stood.push((*i, k, e.spheres[k], e.place[k]));
                let was = Mat4::from_cols_array(&e.place[k]);
                let s = |m: &Mat4| m.x_axis.truncate().length().max(m.y_axis.truncate().length()).max(m.z_axis.truncate().length()).max(1e-6);
                let old = e.spheres[k];
                e.spheres[k] = carried(&was, to, old.truncate()).extend(old.w / s(&was) * s(to));
                // (a tree's colour by where it stands, as the game's do)
                Arc::make_mut(&mut e.place)[k] = numbered(to, &e.place[k].clone());
                e.moved = true;
                touched.insert(*i);
            }
        }
        for i in touched {
            let e = &mut self.entries[i];
            e.last = vec![u32::MAX];
            e.shadow_last.iter_mut().for_each(|l| *l = vec![u32::MAX]);
        }
    }

    /// Rebuild every LOD band for lodDistanceScale `s` (switch distances and
    /// lodOut scale; the dither widths are plain metres, as in 033aa890).
    fn with_scale(mut self, s: f32) -> Self {
        self.set_scale(s);
        self
    }

    fn set_scale(&mut self, s: f32) {
        if (s - self.scale).abs() <= 1e-4 * s.max(1.0) {
            return;
        }
        self.scale = s;
        if lod_log() || crate::envc::var_os("EVOVIEW_LOD_DUMP").is_some() {
            println!("lodDistanceScale {s:.3}");
        }
        for e in self.entries.iter_mut() {
            let Some([a, b]) = e.raw_lod else { continue };
            let f = e.raw_fade;
            // (the distance a prop goes out at stays the scenery's; the
            // plants' crossfades shrink with their switches, or a level
            // narrower than its own fade never stands whole)
            let at = |s: f32, out: f32, wide: f32| {
                let (a, b) = (a * s, b * s);
                (Some([a * a, if b.is_finite() { b * b } else { f32::INFINITY }]), Band::new([a, b], [f[0] * wide, f[1] * wide, f[2] * out, f[3]]))
            };
            // (grass changes its levels as the carpet does: track.rs)
            let grass = e.others.as_ref().is_some_and(|o| o.kind == 2);
            (e.lod, e.band) = at(if grass { crate::track::carpet_lod_scale(s) } else { s }, s, 1.0);
            if e.species.is_some() {
                let k = plant_env("EVOVIEW_PLANT_LOD", PLANT_LOD);
                (e.plant_lod, e.plant_band) = at(s * k, s, k);
            }
            // ⚠ no `e.last.clear()`: update's vis + fade compare already
            // catches every real change, and clearing it re-uploaded every
            // LOD'd instance buffer each frame under a zooming TV camera
        }
    }

    /// Instances to draw for GPU mesh `i`.
    pub fn count(&self, i: usize, default: u32) -> u32 {
        self.counts.get(i).copied().flatten().unwrap_or(default)
    }

    /// How far in front of the main view GPU mesh `i`'s nearest placement
    /// drawn begins, metres.
    pub fn near(&self, i: usize) -> f32 {
        self.near.get(i).map_or(0.0, |n| n.0)
    }

    /// Is any placement of GPU mesh `i` dithering in or out of a LOD?
    pub fn fades(&self, i: usize) -> bool {
        self.near.get(i).map_or(true, |n| n.1)
    }

    /// Is no placement of GPU mesh `i` mirrored?
    pub fn upright(&self, i: usize) -> bool {
        self.near.get(i).map_or(false, |n| n.2)
    }

    /// How big GPU mesh `i`'s placements are in the main view: their mean
    /// radius, px.
    pub fn mean_px(&self, i: usize) -> f32 {
        self.px.get(i).copied().unwrap_or(f32::MAX)
    }

    /// How many times GPU mesh `i`'s placements would cover a picture of
    /// `area` px, were they discs.
    pub fn layers(&self, i: usize, area: f32) -> f32 {
        let r = self.px.get(i).copied().unwrap_or(0.0);
        self.counts.get(i).copied().flatten().unwrap_or(0) as f32 * r * r * std::f32::consts::PI / area.max(1.0)
    }

    /// Cull for the shadow pass against an ORTHOGRAPHIC light matrix (all six
    /// planes, no size floor) into the per-mesh shadow buffers.
    /// LODs are chosen by distance from `focus`, the shadow box centre, so
    /// the cached map does not depend on where the camera is.
    /// Cull cascade `c` (0 near, 1 far) to `light_vp`'s box. Casters whose
    /// bounding radius is under `min_radius` metres are dropped (the far
    /// cascade's texels are a metre wide).
    /// `tiny`: (eye, k) drops casters whose radius over their distance from
    /// the eye is under k - their shadow would cover a pixel or two on
    /// screen (grass tufts across the field were half the cascade's cost).
    pub fn update_shadow(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, c: usize,
                         light_vp: Mat4, focus: Vec3, min_radius: f32, tiny: Option<(Vec3, f32)>) {
        self.update_view(device, queue, c, light_vp, focus, min_radius, tiny, 1.0, None);
    }

    /// `update_shadow` for a small perspective view (a mirror, a probe face).
    /// `game`: the scenery's LODs, and what of it is there at all, by the
    /// game's rules for such a view (`Side`). The plants, and everything
    /// without `game`, as if `lod_scale` times further away: the main camera's
    /// focal length over this view's, so a prop gets the LOD the main view
    /// would give it at the same size in pixels.
    pub fn update_view(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, c: usize,
                       light_vp: Mat4, focus: Vec3, min_radius: f32, tiny: Option<(Vec3, f32)>, lod_scale: f32, game: Option<Side>) {
        // (`lod` is scaled for the main view)
        let s2 = game.map_or(lod_scale, |g| self.scale / g.lod()).powi(2);
        let p2 = lod_scale * lod_scale;
        let _t = crate::bench::cpu(["cull shadow", "cull far", "cull mirror", "cull probe", "cull rear cam", "cull mid", "cull lamps"][c.min(6)]);
        let rows = [light_vp.row(0), light_vp.row(1), light_vp.row(2), light_vp.row(3)];
        let mut planes = [
            rows[3] + rows[0],
            rows[3] - rows[0],
            rows[3] + rows[1],
            rows[3] - rows[1],
            rows[2],
            rows[3] - rows[2],
        ];
        for p in planes.iter_mut() {
            let l = p.truncate().length();
            if l > 0.0 {
                *p /= l;
            }
        }
        if let Some(g) = self.grid.as_mut() {
            g.update(&planes, focus);
        }
        // runs too small to show skipped whole, when the size test is from
        // the grid's own centre (the views; not the shadow maps)
        let tiny_run = match tiny {
            Some((eye, k)) if eye == focus && min_radius <= 0.0 => Tiny::Dist(k * k),
            _ => Tiny::No,
        };
        // the shadow cascades draw each LOD's casters with its shadow
        // level's geometry (load.rs forceShadowLod); other views draw as seen
        let redirect = matches!(c, 0 | 1 | 5..);
        let slice = if c == 1 { self.far_slice } else { (0, 1) };
        // The mirrors, the rear-view camera and the probe: specks a kilometre
        // off (VIEW_FAR). `tiny` is VIEW_PX pixels of radius there.
        let view_far = if matches!(c, 2 | 3 | 4) {
            crate::envc::var("EVOVIEW_VIEW_FAR").ok().and_then(|v| v.parse().ok()).filter(|&m: &f32| m > 0.0).unwrap_or(VIEW_FAR)
        } else {
            f32::INFINITY
        };
        let hidden = plant_env("EVOVIEW_PLANT_HIDE", 0.0) > 0.0;
        self.cast.resize_with(self.entries.len(), Vec::new);
        for v in self.cast.iter_mut() {
            v.clear();
        }
        if let Some(g) = self.grid.as_ref() {
            gather(g, &self.entries, |e| e.lod, s2, tiny_run, slice, &mut self.cands);
        }
        let most = if view_far.is_finite() { PLANT_VIEWS } else { f32::INFINITY };
        let pool = crate::simpool::shared();
        let size = self.entries.len().div_ceil(pool.threads() * PARTS).max(1);
        self.own.resize_with(self.entries.len(), Vec::new);
        let (entries, cands, on_grid) = (&self.entries, &self.cands, self.grid.is_some());
        let cut = self.cut && redirect;
        pool.for_each_mut(&mut self.own.chunks_mut(size).collect::<Vec<_>>(), |wi, out| {
        let mut seen = SeenCells::default();
        for (ei, vis) in out.iter_mut().enumerate().map(|(i, v)| (wi * size + i, v)) {
            let e = &entries[ei];
            vis.clear();
            if cut && e.place.len() == 1 && e.place[0][11] == 1.0 {
                continue;
            }
            let gridded = on_grid && !e.runs.is_empty();
            let (cand, all) = if gridded {
                (&cands[ei][..], 0..0)
            } else if ei as u32 % slice.1 == slice.0 {
                (&[][..], 0..e.spheres.len() as u32)
            } else {
                (&[][..], 0..0)
            };
            let (near, far) = e.plant_lod.map_or((0.0, f32::INFINITY), |[a, b]| (a.sqrt() / lod_scale, b.sqrt() / lod_scale));
            // past this the scenery's placements are gone
            let gone = match (game, &e.others) {
                (Some(g), Some(o)) => {
                    let one = e.spheres.len() == 1;
                    let fade = if one && g == Side::Cube && g.reach(o).is_some() { Side::half_fade(e.wide) } else { 0.0 };
                    (g.gone(o, one.then_some(e.wide), e.raw_fade[3]) + fade).powi(2)
                }
                _ => f32::INFINITY,
            };
            // (a mirror, the probe: the woods round the car, not the hills)
            // (and undergrowth casts no shadow)
            let far = if !e.tree || hidden { 0.0 } else if view_far.is_finite() { far.min(PLANT_VIEWS) } else { far };
            let cells = if far > 0.0 { seen.of(e, &planes, focus, most, slice, None) } else { &[] };
            let plants = e.plants(cells, near, far);
            for k in cand.iter().copied().chain(all).chain(plants.map(|p| p.0)) {
                let s = &e.sphere(k);
                if s.w < min_radius {
                    continue;
                }
                if let Some((eye, k)) = tiny {
                    let d = s.truncate().distance(eye);
                    if s.w < k * d || (d - s.w > view_far && s.w * e.fill < k * d * VIEW_SPECK) {
                        continue;
                    }
                }
                let centre = s.truncate().extend(1.0);
                if planes.iter().any(|p| p.dot(centre) < -s.w) {
                    continue;
                }
                let d2 = s.truncate().distance_squared(focus);
                let (win, s2, gone) = if k & PLANT == 0 { (e.lod, s2, gone) } else { (e.plant_lod, p2, f32::INFINITY) };
                if d2 >= gone || win.is_some_and(|[a, b]| d2 * s2 < a || d2 * s2 >= b) {
                    continue;
                }
                vis.push(k);
            }
        }
        });
        for ei in 0..self.entries.len() {
            let (e, vis) = (&self.entries[ei], &mut self.own[ei]);
            let to = if redirect { e.shadow_to.unwrap_or(Some(ei)) } else { Some(ei) };
            if let Some(t) = to {
                // to the caster's rows: the same placements, its numbering
                if let Some(map) = e.cast_map.as_ref().filter(|_| t != ei) {
                    for k in vis.iter_mut().filter(|k| **k & PLANT == 0) {
                        *k = map[*k as usize];
                    }
                    vis.sort_unstable();
                    vis.dedup();
                }
                if self.cast[t].is_empty() {
                    std::mem::swap(&mut self.cast[t], vis);
                } else {
                    self.cast[t].extend_from_slice(vis);
                    self.cast[t].sort_unstable();
                    self.cast[t].dedup();
                }
            }
        }
        // a view's buffer holds what it draws (+50 %), not a row for every
        // placement: six of those per mesh were ~150 MB on the Nordschleife,
        // and past 3.36 M placements one was over the 256 MiB buffer limit
        let max_rows = *self.max_rows.get_or_insert_with(|| (device.limits().max_buffer_size / 80) as usize);
        // (EVOVIEW_TRI_DUMP, as in `update`: once per view, the probe's six faces)
        static DUMPED: std::sync::Mutex<[u8; SLOTS]> = std::sync::Mutex::new([0; SLOTS]);
        let dump = c > 1 && c < 5 && crate::bench::held() && crate::envc::var_os("EVOVIEW_TRI_DUMP").is_some()
            && DUMPED.lock().is_ok_and(|mut d| {
                let left = d[c] < if c == 3 { 6 } else { 1 };
                d[c] += left as u8;
                left
            });
        self.parts.resize_with(self.entries.len().div_ceil(size), Default::default);
        let mut work: Vec<_> = self.entries.chunks_mut(size).zip(self.cast.chunks(size)).zip(self.parts.iter_mut()).collect();
        pool.for_each_mut(&mut work, |_, ((entries, cast), part)| {
        let scratch = &mut part.scratch;
        for (e, vis) in entries.iter_mut().zip(cast.iter()) {
            let mut n = vis.len();
            if dump && n > 0 {
                let focal = tiny.map_or(1.0, |t| 1.0 / t.1.max(1e-9));
                let px = vis.iter().map(|&k| { let s = e.sphere(k); s.w * focal / s.truncate().distance(focus).max(s.w) }).sum::<f32>() / n as f32;
                let d = vis.iter().map(|&k| e.sphere(k).truncate().distance(focus)).sum::<f32>() / n as f32;
                println!("TRIV{c} {} {} {} {px:.1} {d:.0} {}", e.tris as u64 * n as u64, e.tris, n, e.name);
            }
            // (what comes into the cube, a sixteenth at a time)
            let lost = match (game, &e.others) {
                (Some(g), Some(o)) if n == 1 && e.spheres.len() == 1 => (g.lost(o, e.wide, e.spheres[0].truncate().distance(focus)) * 16.0).ceil() / 16.0,
                _ => 0.0,
            };
            let stale = c == 3 && lost != e.lost;
            if c == 3 {
                e.lost = lost;
            }
            // a single placement with LOD bands gets its own buffer too:
            // the mesh's own one carries the MAIN view's dither-out amount
            if n > 0 && (e.cast_len() > 1 || e.band.is_some() || e.species.is_some() || e.moved || lost > 0.0) {
                n = n.min(max_rows);
                if stale || e.shadow_last[c] != *vis {
                    e.shadow_last[c].clone_from(vis);
                    scratch.clear();
                    e.push_rows(&vis[..n], scratch);
                    if lost > 0.0 {
                        scratch[17] = lost;
                    }
                    let need = (n * 80) as u64;
                    if e.shadow_buf[c].as_ref().map_or(true, |b| b.size() < need) {
                        let cap = (n + n / 2).max(256).min(if e.species.is_some() { max_rows } else { e.cast_len() }).min(max_rows).max(n);
                        e.shadow_buf[c] = Some(device.create_buffer(&wgpu::BufferDescriptor {
                            label: Some("shadow-inst"),
                            size: (cap * 80) as u64,
                            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                            mapped_at_creation: false,
                        }));
                    }
                    queue.write_buffer(e.shadow_buf[c].as_ref().unwrap(), 0, bytemuck::cast_slice(scratch));
                }
            }
            e.shadow_count[c] = n as u32;
        }
        });
    }

    /// Give the meshes of the terrain's species instance buffers with room
    /// for plants: `rows` for a tree's level that reaches the distance, a
    /// sixth of them for the nearer ones and for undergrowth.
    pub fn make_room(&mut self, device: &wgpu::Device, meshes: &mut [GpuMesh], rows: usize, plan: &crate::planting::Plan) {
        let mut reach = vec![[0.0f32; 2]; plan.species.len()];
        for e in &self.entries {
            if let Some(k) = e.species {
                reach[k] = [reach[k][0].max(e.own[0]), reach[k][1].max(e.own[1])];
            }
        }
        for e in self.entries.iter_mut().filter(|e| e.species.is_some()) {
            e.reach = reach[e.species.unwrap_or(0)];
            // (a level only shadows draw is never in the main view)
            if e.raw_lod.is_some_and(|l| l[0].is_infinite()) {
                continue;
            }
            e.tree = e.species.is_some_and(|k| plan.species[k].tree);
            e.room = if e.tree && e.raw_lod.map_or(true, |l| l[1].is_infinite()) { rows } else { rows / 6 };
            if !GROW_ROWS.load(std::sync::atomic::Ordering::Relaxed) {
                meshes[e.gpu].instances = rows_buffer(device, e.spheres.len() + e.room);
            }
        }
    }

    /// What stands of some species now.
    pub fn plant(&mut self, news: crate::planting::News) {
        self.hills = news.horizon.or(self.hills.take());
        for (k, stand) in news.stands {
            for e in self.entries.iter_mut().filter(|e| e.species == Some(k)) {
                e.stand = stand.clone();
                // (the same numbers may be other plants)
                e.last.clear();
                e.shadow_last.iter_mut().for_each(|l| l.clear());
            }
        }
    }

    /// The far cascade's next `update_shadow` takes the `k`-th of `n` parts
    /// of the scenery (farmap.rs).
    pub fn set_far_slice(&mut self, k: u32, n: u32) {
        self.far_slice = (k, n.max(1));
    }

    /// Casters the last `update_shadow` of cascade `c` left to draw.
    pub fn casters(&self, c: usize) -> u32 {
        self.entries.iter().map(|e| e.shadow_count[c]).sum()
    }

    /// What the shadow pass should draw for GPU mesh `i`: None = not culled
    /// (use the mesh's own buffer and count); Some((buffer, count)) where a
    /// None buffer means the mesh's own (single identity row).
    pub fn shadow(&self, c: usize, i: usize) -> Option<(Option<&wgpu::Buffer>, u32)> {
        let e = &self.entries[self.entry_of.get(i).copied().flatten()?];
        // (a banded single placement: its own fade-0 copy, not the main
        // buffer - mirrors / probe / rear view drew it main-view dithered)
        Some((e.shadow_buf[c].as_ref().filter(|_| e.cast_len() > 1 || e.band.is_some() || e.species.is_some() || (c == 3 && e.lost > 0.0)), e.shadow_count[c]))
    }

    /// The GPU meshes the car's reflection cube has in part (`Side::lost`).
    pub fn half_lost(&self) -> Vec<usize> {
        self.entries.iter().filter(|e| e.lost > 0.0 && e.shadow_count[3] > 0).map(|e| e.gpu).collect()
    }

    /// Cull against `view_proj` (wgpu clip space, z in 0..1) for a viewport
    /// `height` pixels tall, and rewrite the instance buffers that changed.
    pub fn update(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, meshes: &mut [GpuMesh], view_proj: Mat4, eye: Vec3,
                  height: u32) {
        let _t = crate::bench::cpu("cull main");
        let rows = [view_proj.row(0), view_proj.row(1), view_proj.row(2), view_proj.row(3)];
        let mut planes = [
            rows[3] + rows[0],
            rows[3] - rows[0],
            rows[3] + rows[1],
            rows[3] - rows[1],
            rows[2], // near; the far plane is at infinity
        ];
        for p in planes.iter_mut() {
            let l = p.truncate().length();
            if l > 0.0 {
                *p /= l;
            }
        }
        // focal length in pixels: |row1.xyz| is 1/tan(fov/2) for an
        // orthonormal view, and clip w is the view depth
        let focal = rows[1].truncate().length() * height as f32 * 0.5;
        // the game's lodDistanceScale follows the main view's vertical fov
        let fov_y = 2.0 * (1.0 / rows[1].truncate().length().max(1e-6)).atan();
        self.set_scale(lod_scale(Some(fov_y)));
        if lod_log() {
            self.log_switches(&planes, rows[3], focal, eye);
        }
        if let Some(g) = self.grid.as_mut() {
            g.update(&planes, eye);
            g.update_depth(rows[3]);
        }
        let tiny_run = if focal > 0.0 { Tiny::Proj(focal) } else { Tiny::No };
        if let Some(g) = self.grid.as_ref() {
            gather(g, &self.entries, |e| e.band.map(|b| [b.lo2, b.hi2]).or(e.lod), 1.0, tiny_run, (0, 1), &mut self.cands);
        }
        let gridded_on = self.grid.is_some();
        self.rings.clear();
        let hidden = plant_env("EVOVIEW_PLANT_HIDE", 0.0) > 0.0;
        let (tree_px, low_px) = (plant_env("EVOVIEW_PLANT_PX", PLANT_PIXELS), plant_env("EVOVIEW_PLANT_LOW_PX", LOW_PIXELS));
        // EVOVIEW_TRI_DUMP=1 (with EVOVIEW_BENCH_HOLD): once, what the main view
        // draws - triangles, a mesh's, placements, their mean radius in px, name
        static DUMPED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
        let dump = crate::bench::held() && crate::envc::var_os("EVOVIEW_TRI_DUMP").is_some()
            && !DUMPED.swap(true, std::sync::atomic::Ordering::Relaxed);
        let pool = crate::simpool::shared();
        let size = self.entries.len().div_ceil(pool.threads() * PARTS).max(1);
        self.parts.resize_with(self.entries.len().div_ceil(size), Default::default);
        let (cands, hills) = (&self.cands, self.hills.as_deref());
        let rows_of: &[GpuMesh] = meshes;
        let mut work: Vec<(&mut [Entry], &mut Part)> = self.entries.chunks_mut(size).zip(self.parts.iter_mut()).collect();
        pool.for_each_mut(&mut work, |wi, (entries, part)| {
        let mut seen = SeenCells::default();
        let Part { scratch, vis, fade, rings: all_rings, drawn, stats: (shown, total), grown } = &mut **part;
        (*shown, *total) = (0, 0);
        all_rings.clear();
        drawn.clear();
        for (ei, e) in entries.iter_mut().enumerate().map(|(i, e)| (wi * size + i, e)) {
            vis.clear();
            fade.clear();
            let (mut px, mut near) = (0.0f32, f32::MAX);
            let gridded = gridded_on && !e.runs.is_empty();
            let (cand, all) = if gridded { (&cands[ei][..], 0..0) } else { (&[][..], 0..e.spheres.len() as u32) };
            let (lo, hi) = e.plant_band.map(|b| (b.lo2, b.hi2)).or(e.plant_lod.map(|l| (l[0], l[1]))).unwrap_or((0.0, f32::INFINITY));
            let hi = if hidden { 0.0 } else { hi };
            let cells = if hi > 0.0 { seen.of(e, &planes, eye, f32::INFINITY, (0, 1), hills) } else { &[] };
            let (mut left, plants) = (e.room, e.plants(cells, lo.sqrt(), hi.sqrt()));
            let mut rings = Rings::default();
            for (k, ring) in cand.iter().copied().chain(all).map(|k| (k, 0)).chain(plants) {
                let s = &e.sphere(k);
                let c = s.truncate().extend(1.0);
                let r = s.w;
                if planes.iter().any(|p| p.dot(c) < -r) {
                    continue;
                }
                let mut out = 0.0f32;
                let (band, lod, least) = if k & PLANT == 0 { (&e.band, e.lod, MIN_PIXELS) } else { (&e.plant_band, e.plant_lod, if e.tree { tree_px } else { low_px }) };
                if let Some(b) = band {
                    let d2 = s.truncate().distance_squared(eye);
                    if d2 < b.lo2 || d2 >= b.hi2 {
                        continue;
                    }
                    out = 1.0 - b.coverage(d2);
                    if out >= 1.0 {
                        continue;
                    }
                } else if let Some([a, b]) = lod {
                    let d2 = s.truncate().distance_squared(eye);
                    if d2 < a || d2 >= b {
                        continue;
                    }
                }
                let w = rows[3].dot(c);
                if w > r && r * focal < least * w {
                    continue;
                }
                if k & PLANT != 0 {
                    if left == 0 {
                        break;
                    }
                    left -= 1;
                }
                near = near.min(w - r);
                px += r * focal / w.max(r);
                vis.push(k);
                fade.push(out);
                rings[ring] += 1;
            }
            if e.species.is_some() {
                let mut n = 0;
                for r in rings.iter_mut() {
                    n += *r;
                    *r = n;
                }
                all_rings.push((e.gpu as u32, rings, e.upright, e.tree));
            }
            drawn.push((e.gpu, vis.len() as u32, px / vis.len().max(1) as f32, (near, fade.iter().any(|&f| f > 0.0), e.upright)));
            *total += e.spheres.len();
            *shown += vis.len();
            if dump {
                let px = vis.iter().map(|&k| { let s = e.sphere(k); s.w * focal / rows[3].dot(s.truncate().extend(1.0)).max(s.w) }).sum::<f32>() / vis.len().max(1) as f32;
                let tris: u32 = rows_of[e.gpu].draws.iter().map(|d| d.1 / 3).sum();
                println!("TRID {} {} {} {px:.1} {}", tris as u64 * vis.len() as u64, tris, vis.len(), e.name);
            }
            if vis.is_empty() || (*vis == e.last && *fade == e.last_fade) {
                continue;
            }
            // A single un-instanced mesh only needs its count; its one row
            // (identity) is already in the buffer - unless it fades.
            if e.spheres.len() > 1 || e.band.is_some() || e.species.is_some() || e.moved {
                scratch.clear();
                e.push_rows(vis, scratch);
                for (row, &f) in scratch.chunks_exact_mut(20).zip(fade.iter()) {
                    // the matrix's unused [0][3]: the shader reads it as the
                    // instance's dither-out amount (track.wgsl lod_dither)
                    row[3] = f;
                }
                let have = &rows_of[e.gpu].instances;
                if have.size() < (vis.len() * 80) as u64 {
                    let b = rows_buffer(device, (vis.len() + vis.len() / 2).min(e.spheres.len() + e.room).max(vis.len()));
                    queue.write_buffer(&b, 0, bytemuck::cast_slice(scratch));
                    grown.push((e.gpu, b));
                } else {
                    queue.write_buffer(have, 0, bytemuck::cast_slice(scratch));
                }
            }
            std::mem::swap(&mut e.last, vis);
            std::mem::swap(&mut e.last_fade, fade);
        }
        });
        drop(work);
        let (mut shown, mut total) = (0usize, 0usize);
        for p in &mut self.parts {
            for (gi, b) in p.grown.drain(..) {
                meshes[gi].instances = b;
            }
            self.rings.extend_from_slice(&p.rings);
            for &(gi, n, px, near) in &p.drawn {
                self.counts[gi] = Some(n);
                self.px[gi] = px;
                self.near[gi] = near;
            }
            shown += p.stats.0;
            total += p.stats.1;
        }
        self.stats = (shown, total);
    }
}

/// The game's lodDistanceScale for the main view (FUN_141dbce80 + the
/// VideoSettings getters, build 20260907): the LOD preset's scale divided by
/// min(1, vertical fov / 80 deg), so a narrow view keeps detail further out
/// (a 40 deg view switches twice as far as an 80 deg one; wider views do
/// not go below the preset).
///   preset: Low 0.5, Medium 1.0, High 1.25, Ultra 1.5, Custom = the
///   mainLodDistanceScale field, "experimental static LOD" 4.0.
/// EVOVIEW_LOD_QUALITY=low|medium|high|ultra|static|<number> picks the
/// preset (default medium, Josh's setting). EVOVIEW_LOD_SCALE=x fixes the
/// whole scale with no fov term (the old behaviour was 3).
pub fn lod_scale(fov_y: Option<f32>) -> f32 {
    static FIXED: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
    if let Some(x) = *FIXED.get_or_init(|| crate::envc::var("EVOVIEW_LOD_SCALE").ok().and_then(|v| v.parse().ok())) {
        return x;
    }
    // (read every time: the menu changes it, gfxset.rs)
    let p = {
        match crate::envc::var("EVOVIEW_LOD_QUALITY").unwrap_or_default().trim().to_lowercase().as_str() {
            "low" => 0.5,
            "high" => 1.25,
            "ultra" => 1.5,
            "static" => 4.0,
            v => v.parse().unwrap_or(1.0),
        }
    };
    // FUN_141dbce80: fVar33 = 1 / min(1, max(0, fov / 80))
    let k = fov_y.map_or(1.0, |f| (f.to_degrees() / 80.0).clamp(1e-3, 1.0));
    p / k
}

/// The game's View Distance video settings, metres (VideoSettings f2
/// graphics -> f53 ViewDistance in Saved Games/ACE/video.videosettings:
/// 1 overall, 2 object, 3 tree, 4 vegetation = "grass and bushes",
/// 5 crowd, 6 quality (0 Low .. 3 Ultra, 4 Custom), 7 shadow, 9 mirror).
/// The defaults are the Medium values the file holds on Josh's PC.
/// EVOVIEW_VEG_DIST=<m> overrides the vegetation distance.
#[derive(Clone, Copy, Debug)]
pub struct ViewDistances {
    pub vegetation: f32,
    pub shadow: f32,
}

pub fn view_distances() -> ViewDistances {
    static V: std::sync::OnceLock<ViewDistances> = std::sync::OnceLock::new();
    *V.get_or_init(|| {
        let mut v = ViewDistances { vegetation: 300.0, shadow: 500.0 };
        let file = crate::envc::var_os("USERPROFILE")
            .map(|h| std::path::Path::new(&h).join("Saved Games").join("ACE").join("video.videosettings"));
        if let Some(d) = file.and_then(|p| std::fs::read(p).ok()) {
            crate::proto::fields(&d, 0, d.len(), |f, g| {
                let (2, Some((a, b))) = (f, g.range()) else { return };
                crate::proto::fields(&d, a, b, |f, g| {
                    let (53, Some((a, b))) = (f, g.range()) else { return };
                    crate::proto::fields(&d, a, b, |f, x| match (f, x) {
                        (4, crate::proto::Val::Varint(n)) => v.vegetation = n as f32,
                        (7, crate::proto::Val::Varint(n)) => v.shadow = n as f32,
                        _ => {}
                    });
                });
            });
        }
        if let Some(x) = crate::envc::var("EVOVIEW_VEG_DIST").ok().and_then(|s| s.parse().ok()) {
            v.vegetation = x;
        }
        v
    })
}

fn lod_log() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| crate::envc::var_os("EVOVIEW_LOD_LOG").is_some())
}

impl Culler {
    /// EVOVIEW_LOD_LOG=1: every on-screen instance whose LOD band or lodOut
    /// state changed since the last main-view update, as
    /// `LODSW frame mesh inst dist px in|out|fade` (px = projected radius).
    fn log_switches(&mut self, planes: &[Vec4], w_row: Vec4, focal: f32, eye: Vec3) {
        let prev = self.log_eye.replace(eye);
        self.log_frame += 1;
        let Some(prev) = prev else { return };
        for e in &self.entries {
            let Some([a, b]) = e.lod else { continue };
            let win = e.band.map(|b| [b.lo2, b.hi2]).unwrap_or([a, b]);
            for (k, s) in e.spheres.iter().enumerate() {
                let c = s.truncate().extend(1.0);
                if planes.iter().any(|p| p.dot(c) < -s.w) {
                    continue;
                }
                let (d0, d1) = (s.truncate().distance_squared(prev), s.truncate().distance_squared(eye));
                let inside = |d2: f32| d2 >= win[0] && d2 < win[1];
                let full = |d2: f32| e.band.map_or(inside(d2), |b| b.coverage(d2) >= 1.0);
                let what = if inside(d0) != inside(d1) {
                    if inside(d1) { "in" } else { "out" }
                } else if full(d0) != full(d1) {
                    "fade"
                } else {
                    continue;
                };
                let w = w_row.dot(c).max(1e-3);
                // hard: it appears (or leaves) at full coverage - a pop
                let cov = |d2: f32| e.band.map_or(1.0, |b| b.coverage(d2));
                let hard = match what { "in" => cov(d1) >= 0.99, "out" => cov(d0) >= 0.99, _ => false };
                println!("LODSW {} {} {} {:.1} {:.1} {} band {:.1}..{:.1} {}", self.log_frame, e.name, k, d1.sqrt(),
                         s.w * focal / w, what, win[0].sqrt(), win[1].sqrt(), if hard { "hard" } else { "soft" });
            }
        }
    }
}

/// Front-to-back order for the opaque and cutout draws of a car.
///
/// The car fragment shader is the expensive part of a car frame (area-light
/// rig, IBL, several maps), and a car is many layers deep: the body shell in
/// front of the cabin, the cabin in front of the engine bay. Drawn in load
/// order, much of that is shaded and then covered. Sorting by distance lets
/// the depth test reject hidden layers before they are shaded. Pixels come
/// out identical; only the amount of work changes.
pub struct DrawOrder {
    /// (gpu mesh, draw index within it, rest-pose centre of the draw)
    items: Vec<(usize, usize, Vec3)>,
    keyed: Vec<(f32, usize, usize)>,
}

impl DrawOrder {
    pub fn build(car: &Car, meshes: &[GpuMesh]) -> Self {
        let mut items = Vec::new();
        for (gi, m) in meshes.iter().enumerate() {
            let src = car.meshes.get(m.src);
            let pos = src.map(|s| car.floats(s.positions)).unwrap_or_default();
            let idx = src.map(|s| car.u32s(s.indices)).unwrap_or_default();
            for (k, &(start, count, _)) in m.draws.iter().enumerate() {
                let (s, e) = (start as usize, (start + count) as usize);
                let mut c = Vec3::ZERO;
                let mut n = 0.0f32;
                if e <= idx.len() && pos.len() >= 3 {
                    let step = ((e - s) / 256).max(1);
                    for &v in idx[s..e].iter().step_by(step) {
                        let v = v as usize * 3;
                        if v + 2 < pos.len() {
                            c += Vec3::new(pos[v], pos[v + 1], pos[v + 2]);
                            n += 1.0;
                        }
                    }
                }
                // no geometry to look at (the studio floor): draw it last
                let c = if n > 0.0 { c / n } else { Vec3::splat(f32::INFINITY) };
                items.push((gi, k, c));
            }
        }
        DrawOrder { items, keyed: Vec::new() }
    }

    /// (gpu mesh, draw index) pairs, nearest first.
    pub fn sorted(&mut self, eye: Vec3) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.keyed.clear();
        self.keyed.extend(self.items.iter().map(|&(g, k, c)| {
            let d = if c.is_finite() { c.distance_squared(eye) } else { f32::INFINITY };
            (d, g, k)
        }));
        self.keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.keyed.iter().map(|&(_, g, k)| (g, k))
    }
}

/// Is none of the placements mirrored? By the axes alone: a placement carries
/// its copy's number in [1].w (signals.rs), and with that the sign of the whole
/// matrix says nothing. ⚠ It did ask that one: the walls, roads and stands of
/// Spa all counted as mirrored and missed the pipeline without discards.
fn upright(xfs: &[[f32; 16]]) -> bool {
    xfs.iter().all(|m| glam::Mat3::from_mat4(Mat4::from_cols_array(m)).determinant() > 0.0)
}

/// Where a point of a thing placed `from` is when it stands `to`. ⚠ Without the
/// number in [1].w: the inverse of a matrix with it is another one altogether,
/// and what the track editor moved was culled metres away from where it stood.
fn carried(from: &Mat4, to: &Mat4, p: Vec3) -> Vec3 {
    let mut m = *from;
    m.y_axis.w = 0.0;
    to.transform_point3(m.inverse().transform_point3(p))
}

/// The placement `m` with the copy's number that `of` has.
fn numbered(m: &Mat4, of: &[f32; 16]) -> [f32; 16] {
    let mut m = m.to_cols_array();
    m[7] = of[7];
    m
}

#[cfg(test)]
mod grid_tests {
    use super::*;

    #[test]
    fn what_the_editor_moves_keeps_its_number_and_its_ball() {
        let old = Mat4::from_rotation_translation(glam::Quat::from_rotation_y(0.7), Vec3::new(800.0, 3.0, 1200.0));
        let to = Mat4::from_rotation_translation(glam::Quat::from_rotation_y(-1.1), Vec3::new(806.0, 3.0, 1206.0));
        let up = Vec3::new(0.0, 1.0, 0.0);
        let from = numbered(&old, &[7.0; 16]);
        assert_eq!(from[7], 7.0);
        let at = Mat4::from_cols_array(&from);
        assert!(carried(&at, &to, at.transform_point3(up)).distance(Vec3::new(806.0, 4.0, 1206.0)) < 1e-2);
    }

    /// What the game's mirrors and reflections have of a track's things.
    #[test]
    fn mirrors_and_reflections_see_what_the_game_shows() {
        let (m, c) = (Side::mirror(60f32.to_radians()), Side::Cube);
        assert!((m.lod() - 0.2 / 0.75).abs() < 1e-5 && (Side::mirror(1.6).lod() - 0.2).abs() < 1e-5);
        let thing = Others { out: 400.0, ..Default::default() };
        // a building 150 m off is in the mirror and not in the paint; what
        // stands round the car is in both, however far its middle
        assert!(m.gone(&thing, Some(30.0), 0.0) == 230.0 && c.gone(&thing, Some(30.0), 0.0) < 30.01);
        assert!(m.gone(&thing, None, 5.0) == 205.0 && c.gone(&thing, None, 0.0) < 0.01);
        // it comes into the paint little by little, half there where the game's does
        let at = [25.0, 30.0, 35.0].map(|d| c.lost(&thing, 30.0, d));
        assert!(at[0] == 0.0 && (at[1] - 0.5).abs() < 1e-3 && at[2] == 1.0, "{at:?}");
        assert_eq!((c.lost(&Others { always: true, ..thing }, 30.0, 500.0), m.lost(&thing, 30.0, 230.0)), (0.0, 0.0));
        // its own distance when that is shorter, and twice that where the mesh asks for it
        let near = Others { out: 60.0, ..thing };
        assert_eq!((m.reach(&near), m.reach(&Others { far: 1, ..near }), m.reach(&Others { far: 2, ..near })), (Some(60.0), Some(120.0), Some(60.0)));
        // the ground and the road further than things, the crowd less far
        let far = Others::default();
        let of = |kind| m.reach(&Others { kind, ..far });
        assert_eq!((m.reach(&Others { ground: true, ..far }), of(6), of(3), of(1)), (Some(1000.0), Some(1000.0), Some(50.0), Some(100.0)));
        assert_eq!((of(2), of(8), m.reach(&Others { hide: 1, ..far }), c.reach(&Others { hide: 1, ..far }).is_some()), (None, None, None, true));
        assert_eq!((c.reach(&Others { kind: 1, ..far }), c.reach(&Others { hide: 2, ..far })), (Some(60.0), None));
        assert_eq!(c.reach(&Others { always: true, ..thing }), Some(f32::INFINITY));
    }

    #[test]
    fn a_numbered_placement_is_not_mirrored() {
        let mut m = Mat4::from_translation(Vec3::new(-900.0, 400.0, 1200.0)).to_cols_array();
        m[7] = 5.0;
        assert!(upright(&[m]));
        m[0] = -1.0;
        assert!(!upright(&[m]));
    }

    #[test]
    fn a_stray_far_instance_does_not_blow_up_the_grid() {
        let s = [Vec4::new(0.0, 0.0, 0.0, 1.0), Vec4::new(400_000.0, 0.0, 400_000.0, 1.0)];
        let g = Grid::build(&[&s[..]]).unwrap();
        assert!(g.boxes.len() as f32 <= GRID_MAX);
        let far = [Vec4::new(-1e12, 0.0, -1e12, 1.0), Vec4::new(1e12, 0.0, 1e12, 1.0)];
        let g = Grid::build(&[&far[..]]).unwrap();
        assert!(g.nx >= 1 && !g.boxes.is_empty() && g.boxes.len() as f32 <= GRID_MAX);
        let _ = g.cell_of(Vec3::ZERO);
    }

    #[test]
    fn a_track_sized_grid_keeps_its_cell() {
        let s = [Vec4::new(0.0, 0.0, 0.0, 1.0), Vec4::new(5000.0, 0.0, 3000.0, 1.0)];
        let g = Grid::build(&[&s[..]]).unwrap();
        assert_eq!(g.cell, CELL);
    }

    /// A small LCG: the tests' scenes are random but repeatable.
    struct Rng(u64);
    impl Rng {
        fn f(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 40) as f32 / (1u64 << 24) as f32
        }
    }

    pub(super) fn test_entry(spheres: Vec<Vec4>, lod: Option<[f32; 2]>) -> Entry {
        let n = spheres.len();
        Entry {
            species: None, stand: Default::default(), own: [0.0; 2], reach: [0.0; 2], room: 0, upright: true, tree: false, plant_lod: None, plant_band: None,
            tris: 1,
            fill: 1.0,
            gpu: 0, balls: None, moved: false, extra_was: None, spheres, place: Arc::new(vec![[0.0; 16]; n]), tail: vec![[0.0; 4]], extra: Vec::new(),
            extra_tail: Vec::new(), cast_map: None, last: Vec::new(), shadow_buf: Default::default(),
            shadow_count: [0; SLOTS], shadow_last: Default::default(), lod, raw_lod: None, raw_fade: [0.0; 4],
            shadow_to: None, shadow_src: None, band: None, last_fade: Vec::new(), runs: Vec::new(),
            run_r: Vec::new(), order: Vec::new(), name: String::new(), others: None, wide: 0.0, lost: 0.0,
        }
    }

    /// Meshes scattered in clumps over a `span` metre square with gaps of
    /// empty cells, some LOD-banded, some too few for the grid.
    fn scene(r: &mut Rng, span: f32) -> Vec<Entry> {
        let mut out = Vec::new();
        for m in 0..24 {
            let n = if m % 5 == 0 { 20 } else { 60 + (r.f() * 400.0) as usize };
            let lod = match m % 3 {
                0 => None,
                1 => Some([0.0, (200.0 + r.f() * 800.0).powi(2)]),
                _ => Some([(100.0 + r.f() * 300.0).powi(2), f32::INFINITY]),
            };
            let mut sp = Vec::with_capacity(n);
            let clumps: Vec<(f32, f32)> = (0..6).map(|_| (r.f() * span, r.f() * span)).collect();
            for k in 0..n {
                let (cx, cz) = clumps[k % clumps.len()];
                sp.push(Vec4::new(cx + r.f() * 150.0, r.f() * 30.0, cz + r.f() * 150.0, 0.05 + r.f() * r.f() * 6.0));
            }
            out.push(test_entry(sp, lod));
        }
        out
    }

    fn frustum(eye: Vec3, at: Vec3) -> [Vec4; 6] {
        let vp = Mat4::perspective_rh(1.0, 1.6, 0.1, 5000.0) * Mat4::look_at_rh(eye, at, Vec3::Y);
        let rows = [vp.row(0), vp.row(1), vp.row(2), vp.row(3)];
        let mut planes = [rows[3] + rows[0], rows[3] - rows[0], rows[3] + rows[1], rows[3] - rows[1], rows[2], rows[3] - rows[2]];
        for p in planes.iter_mut() {
            *p /= p.truncate().length();
        }
        planes
    }

    /// The per-instance test of update_view.
    fn passes(e: &Entry, s: Vec4, planes: &[Vec4], eye: Vec3, k: f32) -> bool {
        let c = s.truncate().extend(1.0);
        if s.w < k * s.truncate().distance(eye) || planes.iter().any(|p| p.dot(c) < -s.w) {
            return false;
        }
        e.lod.map_or(true, |[a, b]| {
            let d2 = s.truncate().distance_squared(eye);
            d2 >= a && d2 < b
        })
    }

    /// A level whose shadow caster stands elsewhere sends its casters to
    /// the caster's rows BY PLACEMENT; places the caster lacks are added.
    #[test]
    fn shadow_casters_map_by_placement() {
        let m = |x: f32| { let mut a = Mat4::IDENTITY.to_cols_array(); a[12] = x; a };
        let mut a = test_entry(vec![Vec4::ONE; 3], None);
        a.place = Arc::new(vec![m(1.0), m(2.0), m(3.0)]);
        a.shadow_to = Some(Some(1));
        let mut b = test_entry(vec![Vec4::ONE; 2], None);
        b.place = Arc::new(vec![m(2.0), m(4.0)]);
        // a level at the same places as its caster keeps its numbering
        let mut c = test_entry(vec![Vec4::ONE; 2], None);
        c.place = b.place.clone();
        c.shadow_to = Some(Some(1));
        let mut es = vec![a, b, c];
        map_casters(&mut es);
        assert_eq!(es[0].cast_map.as_deref(), Some(&[2, 0, 3][..]));
        assert_eq!(es[1].extra, vec![m(1.0), m(3.0)]);
        assert_eq!(es[1].cast_len(), 4);
        assert!(es[2].cast_map.is_none());
        es[1].extra_tail = vec![[0.0; 4]; 2];
        let mut row = Vec::new();
        es[1].push_row(3, &mut row);
        assert_eq!(row[12], 3.0);
    }

    /// The occupied-cell walk keeps every instance the per-instance test
    /// passes, and hands each mesh exactly what walking its own runs did.
    #[test]
    fn occupied_cells_give_the_same_candidates() {
        let mut r = Rng(7);
        for trial in 0..12 {
            let span = if trial < 6 { 3000.0 } else { 40_000.0 };
            let mut entries = scene(&mut r, span);
            let mut g = grid_entries(&mut entries).unwrap();
            // only occupied cells are stored
            assert!(g.boxes.len() < (g.nx * g.nz) as usize);
            assert_eq!(g.refs.len(), entries.iter().map(|e| e.runs.len()).sum::<usize>());
            for v in 0..8 {
                let eye = Vec3::new(r.f() * span, 2.0 + r.f() * 40.0, r.f() * span);
                let at = eye + Vec3::new(r.f() - 0.5, -0.1, r.f() - 0.5);
                let planes = frustum(eye, at);
                let k = if v % 2 == 0 { 0.0 } else { 0.002 };
                g.update(&planes, eye);
                let tiny = if k > 0.0 { Tiny::Dist(k * k) } else { Tiny::No };
                let mut out = Vec::new();
                gather(&g, &entries, |e| e.lod, 1.0, tiny, (0, 1), &mut out);
                // in slices (the far cascade): together the same instances, each once
                let mut parts: Vec<Vec<u32>> = vec![Vec::new(); entries.len()];
                for k in 0..5 {
                    let mut one = Vec::new();
                    gather(&g, &entries, |e| e.lod, 1.0, tiny, (k, 5), &mut one);
                    parts.iter_mut().zip(one).for_each(|(a, b)| a.extend(b));
                }
                parts.iter_mut().for_each(|p| p.sort_unstable());
                assert_eq!(parts, out);
                for (ei, e) in entries.iter().enumerate() {
                    if e.runs.is_empty() {
                        assert!(out[ei].is_empty());
                        continue;
                    }
                    // the old way: this mesh's own runs, every one checked
                    let mut old = Vec::new();
                    for (ri, &(c, a, b)) in e.runs.iter().enumerate() {
                        let c = c as usize;
                        if !g.vis[c] || (k > 0.0 && e.run_r[ri].powi(2) < k * k * g.dist[c][0]) {
                            continue;
                        }
                        if let Some([lo2, hi2]) = e.lod {
                            if g.dist[c][1] < lo2 || g.dist[c][0] >= hi2 {
                                continue;
                            }
                        }
                        old.extend_from_slice(&e.order[a as usize..b as usize]);
                    }
                    old.sort_unstable();
                    assert_eq!(out[ei], old, "trial {trial} view {v} entry {ei}");
                    for (i, s) in e.spheres.iter().enumerate() {
                        if passes(e, *s, &planes, eye, k) {
                            assert!(out[ei].binary_search(&(i as u32)).is_ok(), "visible instance dropped");
                        }
                    }
                }
            }
        }
    }
}
