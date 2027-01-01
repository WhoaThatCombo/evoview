//! The map as the game will show it, while it is edited.
//!
//! The editor's own drawing is quick and simple. What the game gets is made
//! by the builder: its textures, the game's own trees and grass, worn tarmac,
//! rails, pit buildings. So the builder makes that beside the window
//! (`map build --look`, a few seconds) whenever the map has rested for a
//! moment, a thread loads it as any track is loaded, and render.rs puts it in
//! the scene in one step (`Swap`).
//!
//! What has been changed since is drawn the simple way until the next one is
//! there: `Mask` has the squares of the map where that is so. In them the
//! built scenery is left out (cull.rs and track.rs by where a thing stands,
//! edit.wgsl by the pixel for the ground and the roads), and only in them the
//! editor's own is drawn.

use super::project::State;
use super::things::{Body, Things};
use super::world::World;
use crate::render::GpuMesh;
use crate::track::TrackRender;
use glam::{Mat4, Vec2, Vec3};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::time::Instant;

/// A look is being loaded: the loader leaves out what only a drive or the
/// changing of a base track needs.
static LOADING: AtomicBool = AtomicBool::new(false);

pub fn loading() -> bool {
    LOADING.load(Ordering::Relaxed)
}

/// Copies of each mesh the look has to spare, for what the map gets before
/// its next look: moved and new things are drawn by them.
pub const SPARES: usize = 96;
/// Whose they are, by where they are parked (scenery.rs PARKED): the mesh's
/// path to its x.
static PARK: RwLock<Vec<String>> = RwLock::new(Vec::new());

fn plain(p: &str) -> String {
    p.replace('/', "\\").to_lowercase()
}

pub fn spare_at(i: usize) -> f32 {
    i as f32 * 2.0
}

pub fn spares(names: &[Arc<str>]) {
    *PARK.write().unwrap_or_else(|e| e.into_inner()) = names.iter().map(|n| plain(n)).collect();
}

/// How a mesh of the look becomes a thing of the library (the builder's
/// ui\\look.json): where its spare copies are, and its own way into the shape.
type Way = Option<(f32, Mat4)>;

fn ways(dir: &Path) -> HashMap<String, Vec<Way>> {
    let park = PARK.read().unwrap_or_else(|e| e.into_inner());
    let v: serde_json::Value = std::fs::read(dir.join("ui").join("look.json")).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default();
    let way = |w: &serde_json::Value| -> Way {
        let f = |i: usize| w.get(i).and_then(|x| x.as_f64()).unwrap_or(0.0) as f32;
        let p = plain(w.get(0)?.as_str()?);
        let i = park.iter().position(|q| *q == p)?;
        Some((spare_at(i), Mat4::from_translation(Vec3::new(f(3), f(4), f(5))) * Mat4::from_rotation_y(f(1).to_radians()) * Mat4::from_scale(Vec3::splat(f(2)))))
    };
    v.as_object().into_iter().flatten().map(|(k, l)| (k.clone(), l.as_array().into_iter().flatten().map(way).collect())).collect()
}

/// Which of a tree's kinds stands at a place (the builder's props.rs
/// real_trees).
fn dice(x: f32, z: f32) -> u64 {
    let at = |v: f32| (v * 10.0).round() as i64 as u64;
    format!("{} {}", at(x), at(z)).bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100_0000_01b3)) >> 7
}

/// Squares a side of the mask, and the numbers it is on the GPU: whether a
/// look is shown at all, its corner, squares a metre, then a bit a square.
pub const SIDE: usize = 1024;
pub const WORDS: usize = 4 + SIDE * SIDE / 32;

/// Where the map is another one than the look shows.
#[derive(Clone, PartialEq)]
pub struct Mask {
    pub at: Vec2,
    pub cell: f32,
    bits: Vec<u32>,
    pub any: bool,
}

impl Mask {
    fn new(lo: Vec2, hi: Vec2) -> Mask {
        // (a little land all round: a road may lead off the ground)
        let (lo, hi) = (lo - Vec2::splat(64.0), hi + Vec2::splat(64.0));
        Mask { at: lo, cell: ((hi - lo).max_element() / SIDE as f32).max(1.5), bits: vec![0; SIDE * SIDE / 32], any: false }
    }

    fn square(&self, x: f32, z: f32) -> Option<(usize, usize)> {
        let (i, j) = ((x - self.at.x) / self.cell, (z - self.at.y) / self.cell);
        (i >= 0.0 && j >= 0.0 && i < SIDE as f32 && j < SIDE as f32).then_some((i as usize, j as usize))
    }

    pub fn has(&self, x: f32, z: f32) -> bool {
        self.any && self.square(x, z).is_some_and(|(i, j)| self.bits[(j * SIDE + i) / 32] >> (i % 32) & 1 == 1)
    }

    /// Every square within `r` metres of a point.
    fn disc(&mut self, x: f32, z: f32, r: f32) {
        self.rect(Vec2::new(x - r, z - r), Vec2::new(x + r, z + r), |_, _| true);
    }

    fn rect(&mut self, lo: Vec2, hi: Vec2, takes: impl Fn(f32, f32) -> bool) {
        let c = |v: f32| (v / self.cell).floor().clamp(0.0, SIDE as f32) as usize;
        if hi.x < self.at.x || hi.y < self.at.y {
            return;
        }
        let (i0, j0, i1, j1) = (c(lo.x - self.at.x), c(lo.y - self.at.y), c(hi.x - self.at.x), c(hi.y - self.at.y));
        for j in j0..=j1.min(SIDE - 1) {
            for i in i0..=i1.min(SIDE - 1) {
                if takes(self.at.x + (i as f32 + 0.5) * self.cell, self.at.y + (j as f32 + 0.5) * self.cell) {
                    self.bits[(j * SIDE + i) / 32] |= 1 << (i % 32);
                    self.any = true;
                }
            }
        }
    }

    fn all(&mut self) {
        self.bits.fill(u32::MAX);
        self.any = true;
    }

    /// As the shader reads it (edit.wgsl ed_fresh).
    pub fn words(&self) -> Vec<u32> {
        let mut v = vec![1u32, self.at.x.to_bits(), self.at.y.to_bits(), (1.0 / self.cell).to_bits()];
        v.extend(&self.bits);
        v
    }

    /// Does anything in the box differ (or a few metres beside it, where the
    /// editor's own ground still lies: edit.wgsl ed_beside)?
    pub fn touches(&self, lo: Vec3, hi: Vec3) -> bool {
        if !self.any {
            return false;
        }
        let (lo, hi) = (lo - 6.0, hi + 6.0);
        let c = |v: f32| (v / self.cell).floor().clamp(0.0, SIDE as f32 - 1.0) as usize;
        let (i0, j0, i1, j1) = (c(lo.x - self.at.x), c(lo.z - self.at.y), c(hi.x - self.at.x), c(hi.z - self.at.y));
        (j0..=j1).any(|j| (i0 / 32..=i1 / 32).any(|w| {
            let mut b = self.bits[j * SIDE / 32 + w];
            if w == i0 / 32 { b &= u32::MAX << (i0 % 32); }
            if w == i1 / 32 { b &= u32::MAX >> (31 - i1 % 32); }
            b != 0
        }))
    }
}

/// The mask of the look being shown; None: none is.
static MASK: RwLock<Option<Arc<Mask>>> = RwLock::new(None);

pub fn mask() -> Option<Arc<Mask>> {
    MASK.read().unwrap_or_else(|e| e.into_inner()).clone()
}

/// The map a look was made from, to tell what is another since.
struct Of {
    s: State,
    world: World,
    things: Things,
    sea: Option<f64>,
}

impl Of {
    fn new(s: &State, world: &World, things: &Things) -> Of {
        Of { s: s.clone(), world: world.clone(), things: things.clone(), sea: s.meta.get("sea_level").and_then(|v| v.as_f64()) }
    }

    /// The squares where the map now is another one.
    /// `hidden`: groups of things that are not to be seen.
    fn mask(&self, s: &State, world: &World, things: &Things, hidden: &[&'static str]) -> Mask {
        let (mut lo, mut hi) = (Vec2::splat(-256.0), Vec2::splat(256.0));
        for g in [&self.world.ground, &world.ground].into_iter().flatten() {
            let a = g.world(0, 0);
            (lo, hi) = (lo.min(a), hi.max(a + g.size()));
        }
        if self.world.ground.is_none() && world.ground.is_none() {
            // (based on a track: where the map has something)
            let mut take = |p: Vec3| (lo, hi) = (lo.min(Vec2::new(p.x, p.z)), hi.max(Vec2::new(p.x, p.z)));
            for (s, t, w) in [(&self.s, &self.things, &self.world), (s, things, world)] {
                s.objects.iter().for_each(|o| {
                    take(o.pos);
                    o.points().into_iter().for_each(&mut take);
                    t.of(&o.id).iter().for_each(|i| take(i.at.w_axis.truncate()));
                });
                w.curves.iter().flat_map(|c| &c.s).for_each(|s| take(s.pos));
            }
        }
        let mut m = Mask::new(lo, hi);
        if self.sea != s.meta.get("sea_level").and_then(|v| v.as_f64()) {
            m.all();
            return m;
        }
        // ---- the things: where each part of one stood and stands
        if !Arc::ptr_eq(&self.s.objects, &s.objects) || self.world.rev != world.rev {
            let was: std::collections::HashMap<&str, &Arc<super::project::Object>> = self.s.objects.iter().map(|o| (o.id.as_str(), o)).collect();
            let mut left: std::collections::HashSet<&str> = was.keys().copied().collect();
            for o in s.objects.iter() {
                left.remove(o.id.as_str());
                let old = was.get(o.id.as_str());
                let (a, b) = (self.things.of(&o.id), things.of(&o.id));
                if old.is_some_and(|w| Arc::ptr_eq(w, o) || w == &o) && a.len() == b.len() && a.iter().zip(b).all(|(p, q)| p.body == q.body && p.at.abs_diff_eq(q.at, 0.004)) {
                    continue;
                }
                a.iter().chain(b).filter(|i| solid(&i.body)).for_each(|i| m.disc(i.at.w_axis.x, i.at.w_axis.z, 0.1));
                old.into_iter().chain([&o]).for_each(|o| outline(&mut m, o));
            }
            for id in left {
                self.things.of(id).iter().filter(|i| solid(&i.body)).for_each(|i| m.disc(i.at.w_axis.x, i.at.w_axis.z, 0.1));
                outline(&mut m, was[id]);
            }
        }
        for o in s.objects.iter().filter(|o| !hidden.is_empty() && hidden.contains(&super::kinds::kind(&o.kind).group)) {
            things.of(&o.id).iter().filter(|i| solid(&i.body)).for_each(|i| m.disc(i.at.w_axis.x, i.at.w_axis.z, 0.1));
        }
        // ---- the roads: along every stretch that was made anew
        for (a, b) in [(&self.world.meshes, &world.meshes), (&self.world.junction_meshes, &world.junction_meshes), (&self.world.span_meshes, &world.span_meshes)] {
            let set = |v: &[Arc<super::mesh::Mesh>]| v.iter().map(Arc::as_ptr).collect::<std::collections::HashSet<_>>();
            let (sa, sb) = (set(a), set(b));
            for r in a.iter().filter(|r| !sb.contains(&Arc::as_ptr(r))).chain(b.iter().filter(|r| !sa.contains(&Arc::as_ptr(r)))) {
                for v in &r.v {
                    m.disc(v.p[0], v.p[2], 2.5);
                }
            }
        }
        // ---- the ground, point by point where a tile is another one
        match (&self.world.ground, &world.ground) {
            (Some(a), Some(b)) if (a.nx, a.nz, a.cell, a.x0, a.z0) == (b.nx, b.nz, b.cell, b.x0, b.z0) => {
                use super::terrain::TILE;
                for (t, (p, q)) in a.tiles.iter().zip(b.tiles.iter()).enumerate() {
                    if Arc::ptr_eq(p, q) {
                        continue;
                    }
                    for k in 0..TILE * TILE {
                        if (p.h[k] - q.h[k]).abs() > 0.004 || p.paint[k] != q.paint[k] {
                            let w = b.world(t % b.tx * TILE + k % TILE, t / b.tx * TILE + k / TILE);
                            m.disc(w.x, w.y, b.cell);
                        }
                    }
                }
            }
            (None, None) => {}
            _ => m.all(),
        }
        m
    }
}

/// Is the shape there in the look of the map (and not a mark of the editor's)?
/// (People move by clips the look of a based map cannot play: the editor's.)
pub fn solid(b: &Body) -> bool {
    match b {
        Body::Asset(_) => true,
        Body::Figure(k) => !ADDS.load(Ordering::Relaxed) || super::figures::parks(*k),
        Body::Person => !ADDS.load(Ordering::Relaxed),
        _ => false,
    }
}

static ADDS: AtomicBool = AtomicBool::new(false);

/// The map is based on a track; the look is what it adds to that.
pub fn adds() -> bool {
    ADDS.load(Ordering::Relaxed)
}

/// What a thing covers that has no shape of its own: a field, painted lines.
fn outline(m: &mut Mask, o: &super::project::Object) {
    let p = o.points();
    if p.is_empty() || !matches!(o.kind.as_str(), "water" | "stream" | "field" | "marking" | "clear_area" | "level_place" | "freeroam_place" | "start_line" | "finish_line") {
        return;
    }
    let (lo, hi) = p.iter().fold((Vec2::MAX, Vec2::MIN), |(a, b), q| (a.min(Vec2::new(q.x, q.z)), b.max(Vec2::new(q.x, q.z))));
    if matches!(o.kind.as_str(), "field" | "water") {
        m.rect(lo - 1.0, hi + 1.0, |x, z| super::things::inside(&p, x, z));
    }
    for w in p.windows(2).map(|w| (w[0], w[1])).chain([(p[p.len() - 1], p[0])]) {
        let n = (w.0.distance(w.1) / m.cell).ceil().max(1.0) as usize;
        (0..=n).for_each(|k| { let q = w.0.lerp(w.1, k as f32 / n as f32); m.disc(q.x, q.z, 1.0) });
    }
}

/// What the renderer was set up with, for the look's own track renderer.
#[derive(Clone)]
pub struct Gfx {
    pub device: Arc<wgpu::Device>,
    pub queue: Arc<wgpu::Queue>,
    pub format: wgpu::TextureFormat,
    pub samples: u32,
    pub shadow: Arc<wgpu::TextureView>,
    pub hero: Arc<wgpu::TextureView>,
    pub lamps: Arc<wgpu::TextureView>,
    pub samp: Arc<wgpu::Sampler>,
    pub lut: Arc<wgpu::TextureView>,
    pub clouds: Arc<crate::clouds::CloudGpu>,
    pub cube: Option<Arc<wgpu::TextureView>>,
    /// the game's files
    pub pkg: Option<PathBuf>,
}

/// A look ready to be shown. Its meshes and materials are numbered from 0:
/// render.rs puts them after the car's.
pub struct Swap {
    pub meshes: Vec<GpuMesh>,
    pub materials: crate::material::Materials,
    pub track: TrackRender,
    pub culler: crate::cull::Culler,
    pub lights: Vec<crate::track::TrackLight>,
    /// it is only what the map adds to the track it is based on
    pub adds: bool,
    ways: HashMap<String, Vec<Way>>,
}

struct SendSwap(Swap);
// SAFETY: made on one thread and handed over whole; what in it is not Send
// (the material's texture cache cell) is used by one thread at a time
unsafe impl Send for SendSwap {}

type Job = std::thread::JoinHandle<Result<SendSwap, String>>;

#[derive(Default)]
pub struct Look {
    gfx: Option<Gfx>,
    /// the map is based on a track: that is on the screen anyway, the look is
    /// of what the map adds
    pub adds: bool,
    /// wanted by the person (on unless a script runs)
    pub on: bool,
    /// the map as it is in the scene now
    shown: Option<Of>,
    job: Option<(Job, Of, Instant)>,
    child: Arc<std::sync::Mutex<Option<std::process::Child>>>,
    /// the state seen last, and since when it is that
    rest: Option<(State, Instant)>,
    /// what the mask was last made from
    marked: Option<(State, u64, u64, Vec<&'static str>)>,
    /// a map the builder could not make: not tried again until it changes
    failed: Option<State>,
    ways: HashMap<String, Vec<Way>>,
    /// what stood in for the map's new things last
    stood: Option<Vec<(f32, usize, Mat4)>>,
    pub said: String,
    pub took: f32,
    dir: Option<PathBuf>,
    /// the project's own folder (its shapes)
    pub own: PathBuf,
}

/// What of the map's top level is to be seen.
fn seen(s: &State) -> Vec<Option<serde_json::Value>> {
    ["sea_level", "place", "traffic", "crowd", "layout"].iter().map(|k| s.meta.get(*k).cloned()).collect()
}

/// The same map to look at?
fn alike(a: &State, b: &State) -> bool {
    let mut c = a.clone();
    c.meta = b.meta.clone();
    c.same(b) && (Arc::ptr_eq(&a.meta, &b.meta) || seen(a) == seen(b))
}

fn builder() -> Option<PathBuf> {
    crate::envc::var_os("EVOVIEW_MAP_BUILDER").map(PathBuf::from).filter(|p| !p.as_os_str().is_empty())
}

impl Drop for Look {
    fn drop(&mut self) {
        self.stop();
        if let Some(d) = self.dir.take() {
            let _ = std::fs::remove_dir_all(d);
        }
    }
}

impl Look {
    pub fn start(&mut self, gfx: Gfx, on: bool) {
        ADDS.store(self.adds, Ordering::Relaxed);
        self.gfx = Some(gfx);
        self.on = on && self.can() && crate::envc::var("EVOVIEW_EDIT_LOOK").map_or(true, |v| v != "0");
    }

    /// There is a builder to make it.
    pub fn can(&self) -> bool {
        self.gfx.is_some() && builder().is_some()
    }

    /// One is on its way.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    pub fn shown(&self) -> bool {
        self.shown.is_some()
    }

    /// Everything on the map is as it will be in the game.
    pub fn current(&self, s: &State) -> bool {
        self.shown.as_ref().is_some_and(|o| alike(&o.s, s))
    }

    /// For the line at the window's foot.
    pub fn state(&self, s: &State) -> Option<(&'static str, bool)> {
        Some(match () {
            _ if !self.on => return None,
            _ if self.current(s) || self.nothing(s) => ("as in the game", true),
            _ if self.failed.as_ref().is_some_and(|f| alike(f, s)) => ("simple view: the builder could not make this map", false),
            _ if self.shown() => ("changes: the game's look is on its way", false),
            _ => ("simple view: the game's look is on its way", false),
        })
    }

    /// A frame is needed: one has come, or the next can begin.
    pub fn due(&self, s: &State) -> bool {
        match &self.job {
            Some(j) => j.0.is_finished(),
            None => self.wanted(s),
        }
    }

    /// A based map that adds nothing yet.
    fn nothing(&self, s: &State) -> bool {
        self.adds && s.roads.is_empty() && s.objects.is_empty()
    }

    /// Something is still to be done for this map.
    pub fn wanted(&self, s: &State) -> bool {
        self.on && self.gfx.is_some() && !self.nothing(s) && (self.busy() || !self.current(s) && !self.failed.as_ref().is_some_and(|f| alike(f, s)))
    }

    pub fn stop(&mut self) {
        if let Some(mut c) = self.child.lock().unwrap_or_else(|e| e.into_inner()).take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }

    /// A frame: a look that is ready, and whether the mask is another one.
    /// `held`: something is being dragged, the map is not at rest.
    pub fn step(&mut self, s: &State, world: &World, things: &Things, things_rev: u64, hidden: &std::collections::HashSet<&'static str>, held: bool) -> (Option<Swap>, bool) {
        let mut out = None;
        if self.job.as_ref().is_some_and(|j| j.0.is_finished()) {
            let (j, of, since) = self.job.take().unwrap();
            self.took = since.elapsed().as_secs_f32();
            match j.join().unwrap_or_else(|_| Err("the loader stopped".into())) {
                Ok(x) if self.on => {
                    println!("edit: the game's look of the map in {:.1} s", self.took);
                    (self.shown, self.marked) = (Some(of), None);
                    self.stood = None;
                    let mut x = x.0;
                    self.ways = std::mem::take(&mut x.ways);
                    out = Some(x);
                }
                Ok(_) => {}
                Err(e) => {
                    println!("edit: no look: {e}");
                    self.said = e;
                    self.failed = Some(of.s);
                }
            }
        }
        // ---- the next one, once the map rests
        if !self.rest.as_ref().is_some_and(|r| r.0.same(s)) || held {
            self.rest = Some((s.clone(), Instant::now()));
        }
        let rested = self.rest.as_ref().is_some_and(|r| r.1.elapsed().as_secs_f32() > if self.shown.is_some() { 0.7 } else { 0.0 });
        if self.job.is_none() && out.is_none() && rested && self.wanted(s) && world.fits(s) == (true, true) {
            self.begin(s, world, things);
        }
        // ---- what is another by now
        let mut hidden: Vec<&'static str> = hidden.iter().copied().collect();
        hidden.sort_unstable();
        let same = self.marked.as_ref().is_some_and(|m| m.0.same(s) && (m.1, m.2) == (world.rev, things_rev) && m.3 == hidden);
        let mut turned = false;
        if let (Some(of), false) = (self.shown.as_ref().filter(|_| self.on), same) {
            let m = of.mask(s, world, things, &hidden);
            let mut now = MASK.write().unwrap_or_else(|e| e.into_inner());
            if now.as_deref() != Some(&m) || out.is_some() {
                *now = Some(Arc::new(m));
                turned = true;
            }
            self.marked = Some((s.clone(), world.rev, things_rev, hidden));
        }
        (out, turned)
    }

    /// Of the shapes to be drawn those the look has no place for yet (or that
    /// are only in the hand: the last `loose`), as spare copies of its own
    /// meshes; they are taken out of `items`. What is to be told to the culler,
    /// when it is something else than last time.
    pub fn stand_ins(&mut self, items: &mut Vec<(Body, Mat4, [f32; 4])>, loose: &mut usize, lib: &super::library::Library) -> Option<Vec<(f32, usize, Mat4)>> {
        let m = mask().filter(|_| self.shown.is_some())?;
        let (mut used, mut out): (HashMap<u32, usize>, Vec<_>) = Default::default();
        let first_loose = items.len() - (*loose).min(items.len());
        let mut i = 0;
        let (ways, mut left) = (&self.ways, 0);
        items.retain(|(b, at, _)| {
            let k = i;
            i += 1;
            let p = at.w_axis;
            let Body::Asset(a) = b else { left += (k >= first_loose) as usize; return true };
            let mut stays = |held: bool| { left += held as usize; true };
            let held = k >= first_loose;
            if !held && !m.has(p.x, p.z) {
                return stays(held);
            }
            let Some(w) = lib.assets.get(*a as usize).and_then(|a| ways.get(&a.id)).filter(|w| !w.is_empty()) else { return stays(held) };
            let d = dice(p.x, p.z) as usize;
            // (in the hand it is not another tree every step)
            let d = if held { 0 } else { d };
            let Some((x, own)) = w[d % w.len()].or_else(|| w.iter().flatten().next().copied()) else { return stays(held) };
            let n = used.entry(x.to_bits()).or_default();
            if *n >= SPARES {
                return stays(held);
            }
            out.push((x, *n, *at * own));
            *n += 1;
            false
        });
        *loose = left;
        if self.stood.as_ref() == Some(&out) || self.stood.is_none() && out.is_empty() {
            return None;
        }
        self.stood = Some(out.clone());
        Some(out)
    }

    /// Switched off: the editor's own drawing everywhere.
    pub fn off(&mut self) {
        self.on = false;
        self.stop();
        (self.shown, self.marked, self.rest, self.failed) = (None, None, None, None);
        *MASK.write().unwrap_or_else(|e| e.into_inner()) = None;
    }

    fn begin(&mut self, s: &State, world: &World, things: &Things) {
        let (Some(gfx), Some(exe)) = (self.gfx.clone(), builder()) else { return };
        let dir = self.dir.get_or_insert_with(|| {
            tidy();
            std::env::temp_dir().join(format!("{PREFIX}{}", std::process::id()))
        }).clone();
        let of = Of::new(s, world, things);
        let (st, child, adds) = (s.clone(), self.child.clone(), self.adds);

        let own = self.own.clone();
        let job = std::thread::Builder::new().name("edit look".into()).spawn(move || {
            let t = Instant::now();
            let built = make(&exe, &dir, &own, &st, &child)?;
            let tb = t.elapsed().as_secs_f32();
            LOADING.store(true, Ordering::Relaxed);
            let r = load(&gfx, &built, adds);
            LOADING.store(false, Ordering::Relaxed);
            println!("edit: look: built in {tb:.1} s, loaded in {:.1} s", t.elapsed().as_secs_f32() - tb);
            r.map(SendSwap)
        });
        if let Ok(j) = job {
            self.job = Some((j, of, Instant::now()));
        }
    }
}

const PREFIX: &str = "evoview_look_";

/// Folders left by an editor that was ended from outside, a day old or more.
fn tidy() {
    for e in std::fs::read_dir(std::env::temp_dir()).into_iter().flatten().flatten() {
        let old = e.metadata().and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).is_some_and(|a| a.as_secs() > 86_400);
        if old && e.file_name().to_string_lossy().starts_with(PREFIX) {
            let _ = std::fs::remove_dir_all(e.path());
        }
    }
}

/// Runs the builder on the map as it is this moment; the track's folder.
fn make(exe: &Path, dir: &Path, own: &Path, s: &State, child: &std::sync::Mutex<Option<std::process::Child>>) -> Result<PathBuf, String> {
    let map = dir.join("map");
    std::fs::create_dir_all(&map).map_err(|e| e.to_string())?;
    super::project::write_copy(s, &map)?;
    // (the shapes the map maker brought along)
    if let Ok(l) = std::fs::read_dir(own.join("assets")) {
        std::fs::create_dir_all(map.join("assets")).map_err(|e| e.to_string())?;
        for f in l.flatten().filter(|f| f.path().is_file()) {
            let to = map.join("assets").join(f.file_name());
            let when = |p: &Path| std::fs::metadata(p).and_then(|m| Ok((m.len(), m.modified()?))).ok();
            if when(&to) != when(&f.path()) {
                std::fs::copy(f.path(), to).map_err(|e| e.to_string())?;
            }
        }
    }
    let out = dir.join("out");
    let log = std::fs::File::create(dir.join("look.log")).map_err(|e| e.to_string())?;
    let mut c = std::process::Command::new(exe);
    c.args(["map", "build"]).arg(&map).arg(&out).arg("--look").stdin(std::process::Stdio::null())
        .stdout(log.try_clone().map_err(|e| e.to_string())?).stderr(log);
    // (half the processors: the window and what else runs go before it)
    c.env("RAYON_NUM_THREADS", std::thread::available_parallelism().map_or(4, |n| n.get() / 2).clamp(2, 16).to_string());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x0800_0000 | 0x0000_4000);
    }
    let run = c.spawn().map_err(|e| format!("the builder could not be started: {e}"))?;
    *child.lock().unwrap_or_else(|e| e.into_inner()) = Some(run);
    let ended = loop {
        std::thread::sleep(std::time::Duration::from_millis(15));
        match child.lock().unwrap_or_else(|e| e.into_inner()).as_mut().map(|c| c.try_wait()) {
            None => return Err("stopped".into()),
            Some(Ok(Some(st))) => break st,
            Some(Ok(None)) => {}
            Some(Err(e)) => return Err(e.to_string()),
        }
    };
    child.lock().unwrap_or_else(|e| e.into_inner()).take();
    if !ended.success() {
        let l = std::fs::read_to_string(dir.join("look.log")).unwrap_or_default();
        return Err(l.lines().rev().find(|l| !l.trim().is_empty()).unwrap_or("the builder stopped without a word").to_string());
    }
    let id = s.meta_str("id").to_string();
    std::fs::read_dir(&out).ok().into_iter().flatten().flatten().map(|e| e.path())
        .find(|p| p.file_name().is_some_and(|n| n.to_string_lossy().eq_ignore_ascii_case(&id)))
        .or_else(|| std::fs::read_dir(&out).ok()?.flatten().map(|e| e.path()).find(|p| p.is_dir()))
        .ok_or_else(|| "the builder made no track".into())
}

/// The built folder on the GPU, ready to be drawn.
fn load(g: &Gfx, dir: &Path, adds: bool) -> Result<Swap, String> {
    crate::load::count_sets_anew();
    let mut car = crate::load::load_track_dir_opts(dir, g.pkg.as_deref(), Some(false))?.car;
    car.appended = true;
    let materials = crate::material::Materials::build(&g.device, &g.queue, &car);
    let (mut meshes, ..) = crate::render::build_scene(&g.device, &car, Some(&materials));
    if adds {
        meshes.retain(|m| !crate::track::is_animated(&car, m.src));
    }
    let track = TrackRender::new(&g.device, &g.queue, &car, g.format, g.samples, &g.shadow, &g.hero, &g.lamps, &g.samp, &g.lut, &materials, &g.clouds, g.cube.as_deref())
        .ok_or("nothing to be seen in the built track")?;
    let culler = crate::cull::Culler::build(&car, &meshes, &[]);
    let lights = car.track_env.as_ref().map_or(Vec::new(), |e| e.lights.clone());
    Ok(Swap { meshes, materials, track, culler, lights, adds, ways: ways(dir) })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mask_knows_its_squares() {
        let mut m = Mask::new(Vec2::splat(-700.0), Vec2::splat(700.0));
        assert!(!m.has(0.0, 0.0) && !m.touches(Vec3::splat(-900.0), Vec3::splat(900.0)));
        m.disc(100.0, -50.0, 5.0);
        assert!(m.has(100.0, -50.0) && m.has(104.0, -46.0) && !m.has(120.0, -50.0) && !m.has(100.0, 50.0));
        assert!(m.touches(Vec3::new(90.0, 0.0, -60.0), Vec3::new(200.0, 0.0, 0.0)) && !m.touches(Vec3::new(125.0, 0.0, -60.0), Vec3::new(200.0, 0.0, 0.0)));
        // off the map: nothing, and no panic
        m.disc(-9000.0, 9000.0, 20.0);
        assert!(!m.has(-9000.0, 9000.0));
        let w = m.words();
        assert_eq!(w.len(), WORDS);
        // the shader's way to the same square
        let (i, j) = (((100.0 - f32::from_bits(w[1])) * f32::from_bits(w[3])) as usize, ((-50.0 - f32::from_bits(w[2])) * f32::from_bits(w[3])) as usize);
        assert_eq!(w[4 + (j * SIDE + i) / 32] >> (i % 32) & 1, 1);
    }

    #[test]
    fn a_moved_thing_marks_both_its_places() {
        let mut c = super::super::templates::make("circuit", std::env::temp_dir().join("evoview_look_t"), "t", "T").unwrap();
        c.world.sync(&c.s);
        let mut th = Things::default();
        th.sync(&c.s.objects, &c.lib, &c.world);
        let of = Of::new(&c.s, &c.world, &th);
        assert!(!of.mask(&c.s, &c.world, &th, &[]).any, "nothing changed");
        let id = c.place("prop", Vec3::new(20.0, 0.0, 30.0), None, 0.0)[0].clone();
        th.sync(&c.s.objects, &c.lib, &c.world);
        let m = of.mask(&c.s, &c.world, &th, &[]);
        assert!(m.has(20.0, 30.0) && !m.has(60.0, 30.0), "{id}");
        // (a hidden group is left out of what was built)
        let of2 = Of::new(&c.s, &c.world, &th);
        assert!(of2.mask(&c.s, &c.world, &th, &[super::super::kinds::kind("prop").group]).has(20.0, 30.0));
        let of = Of::new(&c.s, &c.world, &th);
        c.sel = vec![super::super::Sel::Object(id)];
        let _ = super::super::script::run(&mut c, "move 40 0");
        c.world.sync(&c.s);
        th.sync(&c.s.objects, &c.lib, &c.world);
        let m = of.mask(&c.s, &c.world, &th, &[]);
        assert!(m.has(20.0, 30.0) && m.has(60.0, 30.0) && !m.has(40.0, 30.0));
        // names and descriptions are nothing to look at
        let mut q = c.s.clone();
        Arc::make_mut(&mut q.meta).insert("description".into(), "x".into());
        assert!(alike(&q, &c.s));
        Arc::make_mut(&mut q.meta).insert("sea_level".into(), 3.0.into());
        assert!(!alike(&q, &c.s) && of.mask(&q, &c.world, &th, &[]).has(0.0, 0.0));
    }
}
