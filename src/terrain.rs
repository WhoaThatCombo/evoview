//! The free roam map's ground, drawn: the terrain heightfield (Eifel's
//! .terrainnew) under and between the track's meshes. terrainsplat.rs reads
//! the same splatmaps for the physics.
//!
//! What the game does (lifts 037dfd60 the vertices, 0409cc90 the pixels):
//! - Quadrants 2^quadrant_size m wide. `splatmap_X_Z` holds 32 bits a texel
//!   (terrainsplat.rs decode: height / 64 m, material, hole) at 0.5 m with
//!   mips, `satview_X_Z` an aerial photo at 1 m; both have a border of a
//!   render tile's share round them.
//! - A vertex per texel of a tile's mip, its normal from the four texels
//!   beside it; a triangle touching a hole is dropped, up to the level
//!   `ignore_holes_from_lod`.
//! - A pixel takes the materials of the four texels round it, mixed. Each is
//!   its own albedo map x Basecolor at the world's XZ x world_uv_scale x
//!   UVscale, times the aerial photo in three bands of distance (near,
//!   middle, far), each with a strength, a mip, clamps and a modulation.
//!
//! Here: a quadtree of patches round the camera, each level's vertices
//! sliding onto the next one's before it takes over (no cracks), over small
//! textures that scroll with the camera (a window of every mip) instead of
//! the 230 quadrants' 25 GB. ⚠ Ours: the levels' ranges, and plain bilinear
//! weights where the game roughens the borders between materials by a noise
//! whose constants are not in the package. The terrain casts no sun shadow.
//!
//! EVOVIEW_TERRAIN=0: not drawn.

use crate::pkg::PlainSlice;
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::sync::{mpsc, Arc, Mutex};

/// Height levels: 0.5 m .. 64 m a texel.
const LEVELS: usize = 8;
/// Texels a side of a height level's window, and of a photo level's.
const WIN: i32 = 512;
const SAT_WIN: i32 = 1024;
/// Photo levels: 1 m .. 16 m a texel (coarser ones' borders do not lie on
/// whole compression blocks).
const SAT_LEVELS: usize = 5;
/// The windows move in steps of this many texels.
const STEP: i32 = 16;
/// Quads a side of a patch.
const PATCH: i32 = 16;
/// Level L reaches this far x 2^L, metres (its texels are 0.5 m x 2^L).
const RANGE: f32 = 64.0;
/// The other views (mirrors, reflection probe) take this.
const RANGE_VIEWS: f32 = 24.0;
/// How far out the coarsest level is drawn.
const FAR: f32 = 14_000.0;
/// Detail maps' size and mips in the arrays.
const DETAIL: u32 = 512;
const DETAIL_MIPS: u32 = 10;
/// A texel no quadrant covers (bit 31, unused by the game's).
const NOTHING: u32 = 1 << 31;
const MAX_PATCHES: usize = 6000;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default, Debug)]
pub struct MatRow(pub [[f32; 4]; 9]);

/// What a track's terrain is drawn from.
pub struct Source {
    splat: HashMap<(i32, i32), PlainSlice>,
    sat: HashMap<(i32, i32), PlainSlice>,
    /// log2 of: quadrant m, splatmap texels, render tile m, photo texels
    npot: [u32; 4],
    holes_from: u32,
    rows: Vec<MatRow>,
    /// one entry per distinct material's maps: sRGB albedo + roughness, and
    /// the normal map's xy, every mip in a row
    colour: Vec<Vec<u8>>,
    normal: Vec<Vec<u8>>,
}

impl std::fmt::Debug for Source {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "terrain::Source({} quadrants, {} materials)", self.splat.len(), self.rows.len())
    }
}

/// One page's place: bytes at `page` x 64 KB, `cols` pages a row.
fn pages_before(width: i32, page: (i32, i32), mip: usize) -> u64 {
    (0..mip).map(|m| {
        let w = (width >> m).max(1);
        ((w + page.0 - 1) / page.0) as u64 * ((w + page.1 - 1) / page.1) as u64
    }).sum()
}

impl Source {
    pub fn load(vfs: &mut crate::load::Vfs, key: &str, terrain: &[u8], uv_scale: f32) -> Option<Source> {
        use crate::proto::{fields, Val};
        let int = |v: Val| if let Val::Varint(n) = v { n as u32 } else { 0 };
        let (mut q, mut s, mut r, mut sat, mut holes_from) = (0, 0, 0, 0, 0);
        let mut mats: Vec<String> = Vec::new();
        fields(terrain, 0, terrain.len(), |f, v| match (f, v.range()) {
            (1, Some((a, b))) => fields(terrain, a, b, |k, w| match k {
                1 => q = int(w),
                2 => s = int(w),
                3 => r = int(w),
                5 => sat = int(w),
                _ => {}
            }),
            (5, Some((a, b))) => fields(terrain, a, b, |k, w| if k == 7 { holes_from = int(w) }),
            (4, Some((a, b))) => fields(terrain, a, b, |k, w| {
                if let (6, Some((c, d))) = (k, w.range()) {
                    let mut path = String::new();
                    fields(terrain, c, d, |m, z| if let (2, Some((x, y))) = (m, z.range()) {
                        path = String::from_utf8_lossy(&terrain[x..y]).into_owned();
                    });
                    mats.push(path);
                }
            }),
            _ => {}
        });
        // (the shader's level counts are for 0.5 m texels and a 1 m photo)
        if q != 11 || s != 12 || sat != 11 || r != 5 || mats.is_empty() {
            println!("terrain: sizes {q} {s} {r} {sat} not known, not drawn");
            return None;
        }
        let dir = key.rsplit_once('/').map_or("", |(d, _)| d).to_lowercase();
        let (mut splat, mut photos) = (HashMap::new(), HashMap::new());
        for k in vfs.own_keys("texturemips") {
            let low = k.to_lowercase();
            let Some(rest) = low.strip_prefix(&format!("{dir}/generated/terrain/")) else { continue };
            let Some((kind, at)) = rest.trim_end_matches(".texturemips").split_once('_') else { continue };
            let Some((x, z)) = at.split_once('_') else { continue };
            let (Ok(x), Ok(z)) = (x.parse::<i32>(), z.parse::<i32>()) else { continue };
            let Some(p) = vfs.plain_slice(&k) else { continue };
            match kind {
                "splatmap" => { splat.insert((x, z), p); }
                "satview" => { photos.insert((x, z), p); }
                _ => {}
            }
        }
        if splat.is_empty() {
            return None;
        }
        let (mut colour, mut normal, mut rows) = (Vec::new(), Vec::new(), Vec::new());
        let mut layer_of: HashMap<[String; 3], usize> = HashMap::new();
        for m in &mats {
            let (slots, params, colors) = vfs.find(m, None)
                .map(|k| (vfs.read(&k), k))
                .and_then(|(d, k)| crate::load::material_vfs(vfs, &d, &k))
                .unwrap_or_default();
            let slot = |n: &str| slots.get(n).cloned().unwrap_or_default().to_lowercase();
            let maps = [slot("txDiffuse"), slot("NormalMap"), slot("RoughnessMap")];
            let layer = *layer_of.entry(maps.clone()).or_insert_with(|| {
                let c = detail(vfs, &maps[0]);
                let r = detail(vfs, &maps[2]);
                let n = detail(vfs, &maps[1]);
                let texels = (0..DETAIL_MIPS).map(|k| (DETAIL >> k).max(1).pow(2) as usize).sum::<usize>();
                colour.push((0..texels).flat_map(|i| {
                    let c = c.as_ref().map_or([255; 3], |v| [v[i * 4], v[i * 4 + 1], v[i * 4 + 2]]);
                    [c[0], c[1], c[2], r.as_ref().map_or(255, |v| v[i * 4])]
                }).collect());
                normal.push((0..texels).flat_map(|i| n.as_ref().map_or([128, 128], |v| [v[i * 4], v[i * 4 + 1]])).collect());
                colour.len() - 1
            });
            rows.push(mat_row(&params, &colors, layer, uv_scale));
        }
        println!("terrain: {} quadrant(s) of {} m, {} material(s) on {} set(s) of maps", splat.len(), 1 << q, rows.len(), colour.len());
        Some(Source { splat, sat: photos, npot: [q, s, r, sat], holes_from, rows, colour, normal })
    }
}

/// A map's mips from DETAIL px down as RGBA8, None without the texture.
fn detail(vfs: &mut crate::load::Vfs, path: &str) -> Option<Vec<u8>> {
    if path.is_empty() {
        return None;
    }
    let key = vfs.find(path, None)?;
    let hdr = vfs.read(&key);
    let mips = vfs.read(&crate::load::mips_key(&key));
    let t = crate::load::read_texture_pub(&hdr, &mips)?;
    let (mut off, mut out, mut px) = (0usize, Vec::new(), Vec::new());
    for l in &t.levels {
        let (w, h, n) = (l.width as usize, l.height as usize, l.bytes as usize);
        let d = t.data.get(off..off + n)?;
        off += n;
        if l.width > DETAIL {
            continue;
        }
        if l.width != l.height || out.is_empty() && l.width != DETAIL {
            return None;
        }
        px.clear();
        px.resize(w * h, 0u32);
        match t.format.as_str() {
            "bc1" => texture2ddecoder::decode_bc1(d, w, h, &mut px).ok()?,
            "bc4" => texture2ddecoder::decode_bc4(d, w, h, &mut px).ok()?,
            "bc6h" => texture2ddecoder::decode_bc6(d, w, h, &mut px, false).ok()?,
            "bc7" => texture2ddecoder::decode_bc7(d, w, h, &mut px).ok()?,
            "bc5" => texture2ddecoder::decode_bc5(d, w, h, &mut px).ok()?,
            _ => return None,
        }
        out.extend(px.iter().flat_map(|p| [(p >> 16) as u8, (p >> 8) as u8, *p as u8, 255]));
    }
    // (the file may stop at 4 px: its last level for the rest)
    let want = (0..DETAIL_MIPS).map(|k| (DETAIL >> k).max(1).pow(2) as usize * 4).sum::<usize>();
    while out.len() < want {
        let last = out[out.len() - 4..].to_vec();
        out.extend(last);
    }
    out.truncate(want);
    Some(out)
}

/// A TerrainNew material as the shader reads it (track.wgsl ter_material).
fn mat_row(p: &HashMap<String, f32>, c: &HashMap<String, Vec<f32>>, layer: usize, uv_scale: f32) -> MatRow {
    let f = |n: &str| p.get(n).copied().unwrap_or(0.0);
    let on = |n: &str| f(n) > 0.5;
    let col = |n: &str, d: f32| -> [f32; 3] { std::array::from_fn(|i| c.get(n).and_then(|v| v.get(i)).copied().unwrap_or(d)) };
    let uv: [f32; 2] = std::array::from_fn(|i| c.get("UVscale").and_then(|v| v.get(i)).copied().unwrap_or(1.0) * uv_scale);
    let has_map = on("HasBaseColorMap") as u32 as f32;
    // without modulation the map is the colour (without a map the constant)
    let base = if has_map > 0.5 && !on("Modulation_BaseColor") { [1.0; 3] } else { col("Basecolor", 0.0) };
    // the shader's own bands where the material has none (lift L1229)
    let own = f("Satview_NearIntensity") != 0.0;
    let band = |n: &str, d: [f32; 5]| -> ([f32; 4], [f32; 4]) {
        let g = |k: &str, d: f32| if own { f(&format!("Satview_{n}{k}")) } else { d };
        let max = f(&format!("Satview_{n}ColorMaxClamp"));
        ([g("Intensity", d[0]), g("Distance", d[1]), g("Length", d[2]).max(0.01), g("Mip", d[3])],
         [g("ColorModulation", d[4]), f(&format!("Satview_{n}ColorMinClamp")), if max != 0.0 { max } else { 1.0 }, 0.0])
    };
    let (n0, mut n1) = band("Near", [0.85, 120.0, 11.0, 3.0, 1.0]);
    let (m0, mut m1) = band("Middle", [0.85, 380.0, 20.0, 2.0, 1.0]);
    let (f0, f1) = band("Far", [0.85, 0.0, 0.0, 0.0, 1.0]);
    n1[3] = if on("HasNormalMap") { f("NormalScale") } else { 0.0 };
    m1[3] = f("Reflectance");
    let rough = f("Roughness").clamp(0.15, 1.0);
    // roughness: map x k + constant
    let (rk, rc) = match (on("HasRoughnessMap"), on("Modulation_Roughness")) {
        (true, true) => (rough, 0.0),
        (true, false) => (1.0, 0.0),
        _ => (0.0, rough),
    };
    let spec = if on("SpecularScaleOverDistance") {
        [f("SpecularScaleCloser"), f("SpecularScaleFar"), f("SpecularScaleCloserDistance"), f("SpecularScaleFarDistance")]
    } else {
        [f("SpecularScale"), f("SpecularScale"), 0.0, 1.0]
    };
    let wrap = if on("SunElevationParams_LightWrapEnable") {
        [f("LightWrap"), f("SunElevationParams_LightWrapMultiply"), f("SunElevationParams_LightWrapAdd")]
    } else {
        [f("LightWrap"), 0.0, 1.0]
    };
    MatRow([
        [base[0], base[1], base[2], layer as f32],
        [uv[0], uv[1], rk, rc],
        n0, n1, m0, m1,
        [f0[0], f1[0], f1[1], f1[2]],
        spec,
        [wrap[0], wrap[1], wrap[2], f("MicroShadows").clamp(0.0, 1.0) + 2.0 * has_map],
    ])
}

// ---------------------------------------------------------- streaming ----

/// Pages read lately, for windows that move a strip at a time.
#[derive(Default)]
struct Pages {
    map: HashMap<(bool, usize, i32, i32, u64), (u64, Option<Arc<Vec<u8>>>)>,
    tick: u64,
}

const PAGE: usize = 65536;

impl Pages {
    fn get(&mut self, src: &Source, sat: bool, mip: usize, q: (i32, i32), page: u64) -> Option<Arc<Vec<u8>>> {
        self.tick += 1;
        let k = (sat, mip, q.0, q.1, page);
        if let Some(e) = self.map.get_mut(&k) {
            e.0 = self.tick;
            return e.1.clone();
        }
        if self.map.len() > 384 {
            let mut t: Vec<u64> = self.map.values().map(|e| e.0).collect();
            let mid = t.len() / 2;
            let cut = *t.select_nth_unstable(mid).1;
            self.map.retain(|_, e| e.0 > cut);
        }
        let v = if sat { &src.sat } else { &src.splat }.get(&q)
            .and_then(|p| p.read(page * PAGE as u64, PAGE)).map(Arc::new);
        self.map.insert(k, (self.tick, v.clone()));
        v
    }
}

/// Height texels [x, x + w) x [z, z + h) of level `mip`, in the level's own
/// texels from the world's origin.
fn heights(src: &Source, pages: &mut Pages, mip: usize, x: i32, z: i32, w: i32, h: i32) -> Vec<u32> {
    let [_, s, r, _] = src.npot;
    let (n, border) = (1i32 << (s as usize - mip), 1i32 << (s as usize - r as usize - mip));
    let full = (1i32 << s) + (2i32 << (s - r));
    let cols = ((full >> mip) + 127) / 128;
    let first = pages_before(full, (128, 128), mip);
    let mut out = vec![NOTHING; (w * h) as usize];
    let (mut gz, zend, xend) = (z, z + h, x + w);
    while gz < zend {
        let (qz, lz) = (gz.div_euclid(n), gz.rem_euclid(n) + border);
        // rows of this page
        let nz = (zend - gz).min(128 - lz % 128).min(n + border - lz);
        let mut gx = x;
        while gx < xend {
            let (qx, lx) = (gx.div_euclid(n), gx.rem_euclid(n) + border);
            let nx = (xend - gx).min(128 - lx % 128).min(n + border - lx);
            if let Some(p) = pages.get(src, false, mip, (qx, qz), first + ((lz / 128) * cols + lx / 128) as u64) {
                for k in 0..nz {
                    let o = ((lz % 128 + k) * 128 + lx % 128) as usize * 4;
                    let d = ((gz - z + k) * w + gx - x) as usize;
                    for i in 0..nx as usize {
                        out[d + i] = u32::from_le_bytes(p[o + i * 4..o + i * 4 + 4].try_into().unwrap()) & !NOTHING;
                    }
                }
            }
            gx += nx;
        }
        gz += nz;
    }
    out
}

impl Source {
    /// The splatmap at 1 m a texel (the level the game plants by): height x
    /// 64 in 16 bits, the material in 6, bit 24 a hole, bit 25 kept clear of
    /// plants, bit 31 nothing there.
    pub fn texels_1m(&self, x: i32, z: i32, w: i32, h: i32) -> Vec<u32> {
        self.texels(1, x, z, w, h)
    }

    /// The same at 0.5 m x 2^`mip` a texel.
    pub fn texels(&self, mip: usize, x: i32, z: i32, w: i32, h: i32) -> Vec<u32> {
        heights(self, &mut Pages::default(), mip, x, z, w, h)
    }
}

/// The photo's BC1 blocks over the same (all four a multiple of 4 texels).
fn photo(src: &Source, pages: &mut Pages, mip: usize, x: i32, z: i32, w: i32, h: i32) -> Vec<u8> {
    let [_, _, r, s] = src.npot;
    // in blocks
    let (n, border) = ((1i32 << (s as usize - mip)) / 4, (1i32 << (s as usize - r as usize - mip)) / 4);
    let full = (1i32 << s) + (2i32 << (s - r));
    let cols = ((full >> mip) + 511) / 512;
    let first = pages_before(full, (512, 256), mip);
    let (x, z, w, h) = (x / 4, z / 4, w / 4, h / 4);
    let mut out = vec![0u8; (w * h) as usize * 8];
    for gz in z..z + h {
        let (qz, lz) = (gz.div_euclid(n), gz.rem_euclid(n) + border);
        let mut gx = x;
        while gx < x + w {
            let (qx, lx) = (gx.div_euclid(n), gx.rem_euclid(n) + border);
            let nx = (x + w - gx).min(128 - lx % 128).min(n + border - lx);
            if let Some(p) = pages.get(src, true, mip, (qx, qz), first + ((lz / 64) * cols + lx / 128) as u64) {
                let o = ((lz % 64) * 128 + lx % 128) as usize * 8;
                let d = ((gz - z) * w + gx - x) as usize * 8;
                out[d..d + nx as usize * 8].copy_from_slice(&p[o..o + nx as usize * 8]);
            }
            gx += nx;
        }
    }
    out
}

/// Where a window of `win` texels of `texel` m stands round `c`.
fn window(c: f32, texel: f32, win: i32) -> i32 {
    ((c / texel - (win / 2) as f32) / STEP as f32).round() as i32 * STEP
}

/// The parts of the window at `new` that the one at `old` does not hold:
/// (x, z, w, h).
fn fresh(old: Option<[i32; 2]>, new: [i32; 2], win: i32) -> Vec<[i32; 4]> {
    let Some(o) = old.filter(|o| (o[0] - new[0]).abs() < win && (o[1] - new[1]).abs() < win) else {
        return vec![[new[0], new[1], win, win]];
    };
    let mut v = Vec::new();
    let (dx, dz) = (new[0] - o[0], new[1] - o[1]);
    if dx != 0 {
        v.push([if dx > 0 { o[0] + win } else { new[0] }, new[1], dx.abs(), win]);
    }
    if dz != 0 {
        // the columns the first strip left
        let x0 = new[0].max(o[0]);
        v.push([x0, if dz > 0 { o[1] + win } else { new[1] }, win - dx.abs(), dz.abs()]);
    }
    v
}

/// A rectangle cut where it wraps round a texture of `win` texels.
fn wrapped([x, z, w, h]: [i32; 4], win: i32) -> Vec<[i32; 4]> {
    let cut = |a: i32, n: i32| -> Vec<(i32, i32)> {
        let f = n.min(win - a.rem_euclid(win));
        if f < n { vec![(a, f), (a + f, n - f)] } else { vec![(a, n)] }
    };
    cut(z, h).into_iter().flat_map(|(z, h)| cut(x, w).into_iter().map(move |(x, w)| [x, z, w, h])).collect()
}

struct Patch {
    sat: bool,
    level: usize,
    rect: [i32; 4],
    data: Vec<u8>,
}

/// What the worker hands back: textures' new parts, the windows they make,
/// and each patch cell's lowest and highest ground.
struct Update {
    patches: Vec<Patch>,
    height_at: [[i32; 2]; LEVELS],
    sat_at: [[i32; 2]; SAT_LEVELS],
    bounds: Vec<Option<Vec<[f32; 2]>>>,
}

/// The worker's side: what the textures hold (it keeps the heights to bound
/// the patches).
struct Stream {
    src: Arc<Source>,
    pages: Pages,
    height_at: [Option<[i32; 2]>; LEVELS],
    sat_at: [Option<[i32; 2]>; SAT_LEVELS],
    held: Vec<Vec<u32>>,
}

const CELLS: i32 = WIN / PATCH;

impl Stream {
    fn new(src: Arc<Source>) -> Stream {
        Stream { src, pages: Pages::default(), height_at: [None; LEVELS], sat_at: [None; SAT_LEVELS],
                 held: vec![vec![NOTHING; (WIN * WIN) as usize]; LEVELS] }
    }

    /// Move every window to `c`; None when none has to.
    fn step(&mut self, c: [f32; 2]) -> Option<Update> {
        let mut u = Update { patches: Vec::new(), height_at: [[0; 2]; LEVELS], sat_at: [[0; 2]; SAT_LEVELS], bounds: Vec::new() };
        for l in 0..LEVELS {
            let texel = 0.5 * (1 << l) as f32;
            let at = c.map(|v| window(v, texel, WIN));
            let parts = if self.height_at[l] == Some(at) { Vec::new() } else { fresh(self.height_at[l], at, WIN) };
            for p in &parts {
                for r in wrapped(*p, WIN) {
                    let d = heights(&self.src, &mut self.pages, l, r[0], r[1], r[2], r[3]);
                    for k in 0..r[3] {
                        let o = ((r[1] + k).rem_euclid(WIN) * WIN + r[0].rem_euclid(WIN)) as usize;
                        let s = (k * r[2]) as usize;
                        self.held[l][o..o + r[2] as usize].copy_from_slice(&d[s..s + r[2] as usize]);
                    }
                    u.patches.push(Patch { sat: false, level: l, rect: r, data: bytemuck::cast_slice(&d).to_vec() });
                }
            }
            self.height_at[l] = Some(at);
            u.height_at[l] = at;
            u.bounds.push((!parts.is_empty()).then(|| self.bounds(l, at)));
        }
        for l in 0..SAT_LEVELS {
            let texel = (1 << l) as f32;
            let at = c.map(|v| window(v, texel, SAT_WIN));
            if self.sat_at[l] != Some(at) {
                for r in fresh(self.sat_at[l], at, SAT_WIN).into_iter().flat_map(|p| wrapped(p, SAT_WIN)) {
                    let data = photo(&self.src, &mut self.pages, l, r[0], r[1], r[2], r[3]);
                    u.patches.push(Patch { sat: true, level: l, rect: r, data });
                }
            }
            self.sat_at[l] = Some(at);
            u.sat_at[l] = at;
        }
        (!u.patches.is_empty()).then_some(u)
    }

    /// Lowest and highest vertex of each PATCH-texel cell of level l's
    /// window (row by row from the window's corner); (1, 0) = nothing there.
    fn bounds(&self, l: usize, at: [i32; 2]) -> Vec<[f32; 2]> {
        let h = &self.held[l];
        (0..CELLS * CELLS).map(|c| {
            let (x0, z0) = (at[0] + c % CELLS * PATCH, at[1] + c / CELLS * PATCH);
            let (mut lo, mut hi) = (u32::MAX, 0u32);
            for z in z0..(z0 + PATCH + 1).min(at[1] + WIN) {
                let row = (z.rem_euclid(WIN) * WIN) as usize;
                for x in x0..(x0 + PATCH + 1).min(at[0] + WIN) {
                    let t = h[row + x.rem_euclid(WIN) as usize];
                    if t & NOTHING == 0 {
                        lo = lo.min(t & 0xffff);
                        hi = hi.max(t & 0xffff);
                    }
                }
            }
            if lo > hi { [1.0, 0.0] } else { [lo as f32 / 64.0, hi as f32 / 64.0] }
        }).collect()
    }
}

// ------------------------------------------------------------ patches ----

/// The windows as the renderer knows them (what is in the textures).
#[derive(Clone, Default)]
struct Held {
    height_at: [[i32; 2]; LEVELS],
    bounds: Vec<Vec<[f32; 2]>>,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug, PartialEq)]
pub struct PatchInst {
    /// corner in level texels, level
    pub at: [i32; 3],
    pub pad: i32,
}

fn rect_dist(eye: Vec3, x0: f32, z0: f32, size: f32) -> f32 {
    let dx = (x0 - eye.x).max(eye.x - x0 - size).max(0.0);
    let dz = (z0 - eye.z).max(eye.z - z0 - size).max(0.0);
    dx.hypot(dz)
}

impl Held {
    /// Whether level l holds the patch at (x, z) with a texel to spare all
    /// round, and its heights.
    fn cell(&self, l: usize, x: i32, z: i32) -> Option<[f32; 2]> {
        let (dx, dz) = (x - self.height_at[l][0], z - self.height_at[l][1]);
        let ok = |d: i32| d >= 2 && d + PATCH + 2 < WIN;
        if !ok(dx) || !ok(dz) {
            return None;
        }
        self.bounds.get(l)?.get(((dz / PATCH) * CELLS + dx / PATCH) as usize).copied()
    }

    /// The patches seen by `vp` from `eye` (None: all round it).
    fn select(&self, eye: Vec3, vp: Option<&Mat4>, range: f32, out: &mut Vec<PatchInst>) {
        let top = LEVELS - 1;
        let texel = 0.5 * (1 << top) as f32;
        let size = PATCH as f32 * texel;
        let at = self.height_at[top];
        for cz in 0..CELLS {
            for cx in 0..CELLS {
                let (x, z) = (at[0] + cx * PATCH, at[1] + cz * PATCH);
                if rect_dist(eye, x as f32 * texel, z as f32 * texel, size) < FAR {
                    self.visit(top, x, z, eye, vp, range, out);
                }
            }
        }
    }

    fn visit(&self, l: usize, x: i32, z: i32, eye: Vec3, vp: Option<&Mat4>, range: f32, out: &mut Vec<PatchInst>) {
        let texel = 0.5 * (1 << l) as f32;
        let (fx, fz, size) = (x as f32 * texel, z as f32 * texel, PATCH as f32 * texel);
        let Some([lo, hi]) = self.cell(l, x, z) else { return };
        // (nothing here at this level: nothing at the finer ones either)
        if lo > hi || out.len() >= MAX_PATCHES {
            return;
        }
        let pad = 2.0 * texel + 1.0;
        if let Some(vp) = vp {
            if !box_seen(vp, Vec3::new(fx, lo - pad, fz), Vec3::new(fx + size, hi + pad, fz + size)) {
                return;
            }
        }
        if l > 0 && rect_dist(eye, fx, fz, size) < range * (1 << (l - 1)) as f32 {
            let kids = [(0, 0), (PATCH, 0), (0, PATCH), (PATCH, PATCH)].map(|(a, b)| (2 * x + a, 2 * z + b));
            if kids.iter().all(|k| self.cell(l - 1, k.0, k.1).is_some()) {
                for (a, b) in kids {
                    self.visit(l - 1, a, b, eye, vp, range, out);
                }
                return;
            }
        }
        out.push(PatchInst { at: [x, z, l as i32], pad: 0 });
    }
}

fn box_seen(vp: &Mat4, lo: Vec3, hi: Vec3) -> bool {
    let c: [glam::Vec4; 8] = std::array::from_fn(|i| {
        *vp * Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z }).extend(1.0)
    });
    !(c.iter().all(|p| p.x < -p.w) || c.iter().all(|p| p.x > p.w) || c.iter().all(|p| p.y < -p.w) || c.iter().all(|p| p.y > p.w)
        || c.iter().all(|p| p.w <= 0.0))
}

// ---------------------------------------------------------------- gpu ----

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default)]
struct FrameRow {
    /// xz the camera the levels are chosen for, y RANGE, w a NaN
    eye: [f32; 4],
    /// x ignore_holes_from_lod
    k: [f32; 4],
    /// per photo level: xy the window's centre, m; z half of it less a margin
    sat: [[f32; 4]; SAT_LEVELS],
}

pub struct Terrain {
    group: wgpu::BindGroup,
    /// main (SSR targets), other views
    pipes: [wgpu::RenderPipeline; 2],
    frame: [wgpu::Buffer; 2],
    groups_views: wgpu::BindGroup,
    height: wgpu::Texture,
    sat: wgpu::Texture,
    index: wgpu::Buffer,
    inst: [wgpu::Buffer; 2],
    count: [AtomicU32; 2],
    state: Mutex<State>,
    holes_from: u32,
}

struct State {
    held: Held,
    sat_at: [[i32; 2]; SAT_LEVELS],
    ask: mpsc::Sender<[f32; 2]>,
    got: mpsc::Receiver<Option<Update>>,
    /// a request is out
    busy: bool,
    list: Vec<PatchInst>,
}

pub fn wanted() -> bool {
    crate::envc::var("EVOVIEW_TERRAIN").map_or(true, |v| v != "0")
}

/// The bind group layout of `terrain` pipelines' group 1 (track.wgsl
/// bindings 0, 1 and 30..).
fn layout(device: &wgpu::Device) -> wgpu::BindGroupLayout {
    use wgpu::*;
    let ub = |binding| BindGroupLayoutEntry {
        binding, visibility: ShaderStages::VERTEX_FRAGMENT, count: None,
        ty: BindingType::Buffer { ty: BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
    };
    let tex = |binding, sample_type| BindGroupLayoutEntry {
        binding, visibility: ShaderStages::VERTEX_FRAGMENT, count: None,
        ty: BindingType::Texture { sample_type, view_dimension: TextureViewDimension::D2Array, multisampled: false },
    };
    let f = TextureSampleType::Float { filterable: true };
    device.create_bind_group_layout(&BindGroupLayoutDescriptor {
        label: Some("terrain bgl"),
        entries: &[
            ub(0),
            BindGroupLayoutEntry { binding: 1, visibility: ShaderStages::FRAGMENT, ty: BindingType::Sampler(SamplerBindingType::Filtering), count: None },
            tex(30, TextureSampleType::Uint), tex(31, f), tex(32, f), tex(33, f), ub(34), ub(35),
        ],
    })
}

impl Terrain {
    #[allow(clippy::too_many_arguments)]
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, src: Arc<Source>, frame_bgl: &wgpu::BindGroupLayout,
               shader: &wgpu::ShaderModule, wrap: &wgpu::Sampler, mat: &wgpu::Buffer,
               format: wgpu::TextureFormat, samples: u32) -> Terrain {
        use wgpu::*;
        let array = |label: &str, size: u32, layers: u32, mips: u32, format: TextureFormat| device.create_texture(&TextureDescriptor {
            label: Some(label),
            size: Extent3d { width: size, height: size, depth_or_array_layers: layers },
            mip_level_count: mips, sample_count: 1, dimension: TextureDimension::D2, format,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST, view_formats: &[],
        });
        let height = array("terrain heights", WIN as u32, LEVELS as u32, 1, TextureFormat::R32Uint);
        let sat = array("terrain photo", SAT_WIN as u32, SAT_LEVELS as u32, 1, TextureFormat::Bc1RgbaUnormSrgb);
        // (an array view needs two layers at least to be one everywhere)
        let n = src.colour.len().max(2) as u32;
        let colour = array("terrain albedo + roughness", DETAIL, n, DETAIL_MIPS, TextureFormat::Rgba8UnormSrgb);
        let normal = array("terrain normals", DETAIL, n, DETAIL_MIPS, TextureFormat::Rg8Unorm);
        for (t, maps, bpp) in [(&colour, &src.colour, 4u32), (&normal, &src.normal, 2)] {
            for (layer, m) in maps.iter().enumerate() {
                let mut off = 0usize;
                for mip in 0..DETAIL_MIPS {
                    let w = (DETAIL >> mip).max(1);
                    queue.write_texture(
                        ImageCopyTexture { texture: t, mip_level: mip, origin: Origin3d { x: 0, y: 0, z: layer as u32 }, aspect: TextureAspect::All },
                        &m[off..], ImageDataLayout { offset: 0, bytes_per_row: Some(w * bpp), rows_per_image: Some(w) },
                        Extent3d { width: w, height: w, depth_or_array_layers: 1 });
                    off += (w * w * bpp) as usize;
                }
            }
        }
        use util::DeviceExt;
        let mut rows = src.rows.clone();
        rows.resize(64, MatRow::default());
        let rows_buf = device.create_buffer_init(&util::BufferInitDescriptor {
            label: Some("terrain materials"), contents: bytemuck::cast_slice(&rows), usage: BufferUsages::UNIFORM });
        let frame: [Buffer; 2] = std::array::from_fn(|_| device.create_buffer(&BufferDescriptor {
            label: Some("terrain frame"), size: std::mem::size_of::<FrameRow>() as u64,
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST, mapped_at_creation: false }));
        let bgl = layout(device);
        let view = |t: &Texture| t.create_view(&TextureViewDescriptor { dimension: Some(TextureViewDimension::D2Array), ..Default::default() });
        let (hv, sv, cv, nv) = (view(&height), view(&sat), view(&colour), view(&normal));
        let bind = |f: &Buffer| device.create_bind_group(&BindGroupDescriptor {
            label: Some("terrain"), layout: &bgl,
            entries: &[
                BindGroupEntry { binding: 0, resource: mat.as_entire_binding() },
                BindGroupEntry { binding: 1, resource: BindingResource::Sampler(wrap) },
                BindGroupEntry { binding: 30, resource: BindingResource::TextureView(&hv) },
                BindGroupEntry { binding: 31, resource: BindingResource::TextureView(&sv) },
                BindGroupEntry { binding: 32, resource: BindingResource::TextureView(&cv) },
                BindGroupEntry { binding: 33, resource: BindingResource::TextureView(&nv) },
                BindGroupEntry { binding: 34, resource: f.as_entire_binding() },
                BindGroupEntry { binding: 35, resource: rows_buf.as_entire_binding() },
            ],
        });
        let (group, groups_views) = (bind(&frame[0]), bind(&frame[1]));
        let pl = device.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: Some("terrain layout"), bind_group_layouts: &[frame_bgl, &bgl], push_constant_ranges: &[] });
        let pipe = |ssr: bool| {
            let mut targets = vec![Some(ColorTargetState { format, blend: None, write_mask: ColorWrites::ALL })];
            if ssr {
                targets.extend(crate::ssr::extra_targets(true));
            }
            device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some("terrain"), layout: Some(&pl),
                vertex: VertexState { module: shader, entry_point: "vs_terrain", compilation_options: Default::default(),
                    buffers: &[VertexBufferLayout { array_stride: 16, step_mode: VertexStepMode::Instance,
                                                    attributes: &vertex_attr_array![0 => Sint32x3] }] },
                fragment: Some(FragmentState { module: shader, entry_point: if ssr { "fs_terrain_ssr" } else { "fs_terrain" },
                    compilation_options: Default::default(), targets: &targets }),
                primitive: PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: Some(DepthStencilState { format: TextureFormat::Depth32Float, depth_write_enabled: true,
                    depth_compare: CompareFunction::Less, stencil: Default::default(), bias: Default::default() }),
                multisample: MultisampleState { count: samples, ..Default::default() },
                multiview: None, cache: None,
            })
        };
        let pipes = [pipe(crate::ssr::active()), pipe(false)];
        let v = PATCH as u16 + 1;
        // (the diagonal from (0, 0) to (1, 1), the one the next level's
        // vertices lie on: vs_terrain)
        let ix: Vec<u16> = (0..PATCH as u16).flat_map(|z| (0..PATCH as u16).flat_map(move |x| {
            let a = z * v + x;
            [a, a + v, a + v + 1, a, a + v + 1, a + 1]
        })).collect();
        let index = device.create_buffer_init(&util::BufferInitDescriptor {
            label: Some("terrain patch"), contents: bytemuck::cast_slice(&ix), usage: BufferUsages::INDEX });
        let inst: [Buffer; 2] = std::array::from_fn(|_| device.create_buffer(&BufferDescriptor {
            label: Some("terrain patches"), size: (MAX_PATCHES * 16) as u64,
            usage: BufferUsages::VERTEX | BufferUsages::COPY_DST, mapped_at_creation: false }));
        // the worker reads the package; a first answer comes at once, later
        // ones a frame or two after the camera has moved a step
        let (ask, asked) = mpsc::channel::<[f32; 2]>();
        let (give, got) = mpsc::channel();
        let holes_from = src.holes_from;
        std::thread::Builder::new().name("terrain".into()).spawn(move || {
            let mut s = Stream::new(src);
            while let Ok(c) = asked.recv() {
                if give.send(s.step(c)).is_err() {
                    break;
                }
            }
        }).ok();
        Terrain {
            group, groups_views, pipes, frame, height, sat, index, inst, count: Default::default(), holes_from,
            state: Mutex::new(State { held: Held::default(), sat_at: [[0; 2]; SAT_LEVELS], ask, got, busy: false, list: Vec::new() }),
        }
    }

    fn apply(&self, queue: &wgpu::Queue, s: &mut State, u: Update) {
        use wgpu::*;
        for p in &u.patches {
            let ([x, z, w, h], win, tex) = (p.rect, if p.sat { SAT_WIN } else { WIN }, if p.sat { &self.sat } else { &self.height });
            let row = if p.sat { w as u32 / 4 * 8 } else { w as u32 * 4 };
            queue.write_texture(
                ImageCopyTexture { texture: tex, mip_level: 0, aspect: TextureAspect::All,
                    origin: Origin3d { x: x.rem_euclid(win) as u32, y: z.rem_euclid(win) as u32, z: p.level as u32 } },
                &p.data, ImageDataLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None },
                Extent3d { width: w as u32, height: h as u32, depth_or_array_layers: 1 });
        }
        s.held.height_at = u.height_at;
        s.sat_at = u.sat_at;
        s.held.bounds.resize(LEVELS, Vec::new());
        for (l, b) in u.bounds.into_iter().enumerate() {
            if let Some(b) = b {
                s.held.bounds[l] = b;
            }
        }
    }

    /// This frame's windows and patches.
    pub fn update(&self, queue: &wgpu::Queue, vp: Mat4, eye: Vec3) {
        let Ok(mut st) = self.state.lock() else { return };
        let s = &mut *st;
        let c = [eye.x, eye.z];
        if !c.iter().all(|v| v.is_finite()) {
            return;
        }
        let first = s.held.bounds.is_empty();
        // how far the finest window has been left behind, texels
        let lag = (0..2).map(|k| ((c[k] / 0.5) as i32 - s.held.height_at[0][k] - WIN / 2).abs()).max().unwrap_or(0);
        if !s.busy && (first || lag >= STEP) {
            s.busy = s.ask.send(c).is_ok();
        }
        if s.busy {
            // (the first time, and after a jump, wait for it)
            let r = if first || lag > WIN { crate::perf::time("terrain (wait)", || s.got.recv().ok()) } else { s.got.try_recv().ok() };
            if let Some(u) = r {
                s.busy = false;
                if let Some(u) = u {
                    crate::bench::note(|| "terrain".into());
                    self.apply(queue, s, u);
                }
            }
        }
        let mut f = FrameRow { eye: [eye.x, RANGE, eye.z, f32::NAN], k: [self.holes_from as f32, 0.0, 0.0, 0.0], ..Default::default() };
        for l in 0..SAT_LEVELS {
            let t = (1 << l) as f32;
            let half = (SAT_WIN / 2) as f32;
            f.sat[l] = [(s.sat_at[l][0] as f32 + half) * t, (s.sat_at[l][1] as f32 + half) * t, (half - 4.0) * t, 0.0];
        }
        for (k, (range, vp)) in [(RANGE, Some(&vp)), (RANGE_VIEWS, None)].into_iter().enumerate() {
            f.eye[1] = range;
            queue.write_buffer(&self.frame[k], 0, bytemuck::bytes_of(&f));
            s.list.clear();
            s.held.select(eye, vp, range, &mut s.list);
            self.count[k].store(s.list.len() as u32, Relaxed);
            queue.write_buffer(&self.inst[k], 0, bytemuck::cast_slice(&s.list));
        }
    }

    /// Draw it; `view` as TrackRender::draw_phase_view's. (patches, triangles)
    pub fn draw<'a>(&'a self, pass: &mut wgpu::RenderPass<'a>, frame: &'a wgpu::BindGroup, view: usize) -> (u64, u64) {
        let k = (view != 0) as usize;
        let n = self.count[k].load(Relaxed);
        if n == 0 {
            return (0, 0);
        }
        pass.set_pipeline(&self.pipes[k]);
        pass.set_bind_group(0, frame, &[]);
        pass.set_bind_group(1, if k == 0 { &self.group } else { &self.groups_views }, &[]);
        pass.set_vertex_buffer(0, self.inst[k].slice(..));
        pass.set_index_buffer(self.index.slice(..), wgpu::IndexFormat::Uint16);
        pass.draw_indexed(0..(PATCH * PATCH * 6) as u32, 0, 0..n);
        (1, n as u64 * (PATCH * PATCH * 2) as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The track shader with the terrain in it parses and validates (naga,
    /// as wgpu does it at load; the free roam map takes minutes to get there).
    #[test]
    fn the_track_shader_is_valid() {
        use wgpu::naga;
        let src = crate::taa::with_mip_bias_expr(&crate::clouds::track_source(include_str!("track.wgsl")), "lod_bias()")
            .replace("MV_DEPTH", "texture_depth_multisampled_2d");
        let module = naga::front::wgsl::parse_str(&src).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        let info = naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all())
            .validate(&module).unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        // and the terrain's own stages read none of a material's maps: its
        // bind group has none (`layout`)
        for (i, e) in module.entry_points.iter().enumerate().filter(|(_, e)| e.name.contains("terrain")) {
            for (h, g) in module.global_variables.iter() {
                if let (Some(b), false) = (&g.binding, info.get_entry_point(i)[h].is_empty()) {
                    assert!(b.group != 1 || matches!(b.binding, 0 | 1 | 30..=35), "{} reads {:?}", e.name, g.name);
                }
            }
        }
    }

    #[test]
    fn a_window_that_moves_reads_only_what_it_lacks() {
        assert_eq!(fresh(None, [0, 0], 512), vec![[0, 0, 512, 512]]);
        assert_eq!(fresh(Some([0, 0]), [16, 0], 512), vec![[512, 0, 16, 512]]);
        // back and down: a column, then the rows beside it
        assert_eq!(fresh(Some([0, 0]), [-16, 32], 512), vec![[-16, 32, 16, 512], [0, 512, 496, 32]]);
        assert_eq!(fresh(Some([0, 0]), [600, 0], 512), vec![[600, 0, 512, 512]]);
        // round the texture's edge
        assert_eq!(wrapped([504, -8, 16, 8], 512), vec![[504, -8, 8, 8], [512, -8, 8, 8]]);
        // every texel of the window is written exactly once
        let (o, n) = ([48, -16], [16, 64]);
        let mut seen = std::collections::HashSet::new();
        for [x, z, w, h] in fresh(Some(o), n, 512).into_iter().flat_map(|r| wrapped(r, 512)) {
            for a in x..x + w {
                for b in z..z + h {
                    assert!(seen.insert((a.rem_euclid(512), b.rem_euclid(512))));
                    assert!(a < o[0] || a >= o[0] + 512 || b < o[1] || b >= o[1] + 512);
                }
            }
        }
        assert_eq!(seen.len(), 512 * 512 - (512 - 32) * (512 - 80));
    }

    #[test]
    fn patches_cover_the_ground_once() {
        // flat ground everywhere, every window round the eye
        let eye = Vec3::new(1234.5, 610.0, -777.0);
        let held = Held {
            height_at: std::array::from_fn(|l| [eye.x, eye.z].map(|v| window(v, 0.5 * (1 << l) as f32, WIN))),
            bounds: vec![vec![[600.0, 601.0]; (CELLS * CELLS) as usize]; LEVELS],
        };
        let mut v = Vec::new();
        held.select(eye, None, RANGE, &mut v);
        assert!(v.len() < MAX_PATCHES, "{}", v.len());
        let size = |p: &PatchInst| PATCH as f64 * 0.5 * (1i64 << p.at[2]) as f64;
        // every point near the eye in one patch, at a level that suits it
        for i in 0..60 {
            for k in 0..60 {
                let (x, z) = (eye.x as f64 + (i * i - 900) as f64 * 1.7 + 0.1, eye.z as f64 + (k * k - 900) as f64 * 1.9 + 0.1);
                let hit: Vec<_> = v.iter().filter(|p| {
                    let s = size(p) / PATCH as f64;
                    let (a, b) = (p.at[0] as f64 * s, p.at[1] as f64 * s);
                    x >= a && x < a + size(p) && z >= b && z < b + size(p)
                }).collect();
                assert_eq!(hit.len(), 1, "({x}, {z}) {hit:?}");
                let d = (x - eye.x as f64).hypot(z - eye.z as f64);
                let l = hit[0].at[2];
                assert!(l == 0 || d >= RANGE as f64 * (1 << (l - 1)) as f64, "level {l} at {d} m");
            }
        }
        // neighbours differ by one level at most, so the sliding vertices meet
        for a in v.iter().filter(|p| p.at[2] < 3) {
            for b in &v {
                let (sa, sb) = (size(a), size(b));
                let at = |p: &PatchInst| (p.at[0] as f64 * size(p) / PATCH as f64, p.at[1] as f64 * size(p) / PATCH as f64);
                let ((ax, az), (bx, bz)) = (at(a), at(b));
                if ax <= bx + sb && bx <= ax + sa && az <= bz + sb && bz <= az + sa {
                    assert!((a.at[2] - b.at[2]).abs() <= 1, "{a:?} beside {b:?}");
                }
            }
        }
    }

    #[test]
    fn material_rows() {
        let p: HashMap<String, f32> = [("HasBaseColorMap", 1.0), ("Modulation_BaseColor", 1.0), ("HasRoughnessMap", 1.0),
            ("Roughness", 0.85), ("Modulation_Roughness", 1.0), ("Satview_NearIntensity", 2.0), ("Satview_NearDistance", 100.0),
            ("Satview_NearLength", 35.0), ("Satview_NearMip", 1.0), ("Satview_FarIntensity", 2.9), ("SpecularScale", 0.4)]
            .iter().map(|(k, v)| (k.to_string(), *v)).collect();
        let c: HashMap<String, Vec<f32>> = [("UVscale".to_string(), vec![3.0, 3.0]), ("Basecolor".to_string(), vec![0.963, 1.0, 0.64])].into();
        let r = mat_row(&p, &c, 4, 0.05).0;
        assert_eq!(r[0], [0.963, 1.0, 0.64, 4.0]);
        assert!((r[1][0] - 0.15).abs() < 1e-6 && r[1][2] == 0.85 && r[1][3] == 0.0);
        assert_eq!((r[2], r[6][0], r[7][0]), ([2.0, 100.0, 35.0, 1.0], 2.9, 0.4));
        // a clamp of 0 at the top is none
        assert_eq!(r[3][2], 1.0);
        // no bands of its own: the shader's
        let r = mat_row(&HashMap::new(), &HashMap::new(), 0, 0.05).0;
        assert_eq!((r[2], r[4][1]), ([0.85, 120.0, 11.0, 3.0], 380.0));
    }

    #[test]
    fn pages_in_a_row() {
        // Eifel's headers: the first page of each splatmap / photo mip
        let s: Vec<u64> = (0..8).map(|m| pages_before(4352, (128, 128), m)).collect();
        assert_eq!(s, [0, 1156, 1445, 1526, 1551, 1560, 1564, 1565]);
        let p: Vec<u64> = (0..5).map(|m| pages_before(2176, (512, 256), m)).collect();
        assert_eq!(p, [0, 45, 60, 66, 68]);
    }
}
