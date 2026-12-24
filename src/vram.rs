//! Keeping a session inside the VRAM the GPU really has free.
//!
//! Going past it is a cliff, not a slope: Windows pages every pass's
//! resources over PCIe and a frame goes from ~14 ms to ~340 ms (a 44-player
//! Nordschleife Touristenfahrten lobby at 3440x1440 on a 12 GB card, with
//! ~2 GB held by the desktop - browsers, overlays, a live wallpaper - was
//! 70 MB over). The other players' cars are the part a session can give up:
//! their textures drop whole top mip levels before upload until the session
//! fits. Only when it would not fit otherwise; the player's own car and the
//! track are untouched.
//!
//! The session's size is estimated before anything is on the GPU (the
//! opponents upload before the track renderer), from the data loaded:
//!   base      1.13 x (track + player texture and mesh bytes)
//!             + 88 B per output pixel + 80 MB
//!   opponents their texture and mesh bytes, geometry shared by a model's
//!             looks counted once, + 3 MB per look (its materials, instance
//!             rows and layer arrays)
//!   (fitted on 12 sessions: Imola, Spa, the Nordschleife, Brands Hatch,
//!   Laguna Seca and a free roam mod at 2560x1440, Imola also at 1280x720
//!   and 3840x2160, 1 to 24 opponents of 1 to 4 models: 17 MB under to
//!   148 MB over the OS counter. The factors were 1.85 and 1.25 while every
//!   texture took a power-of-two block - vendor/gpu-alloc/PATCH.md - and the
//!   estimate ran 1.3 to 2.3 GB over once they no longer did: on a card with 7.6 GB
//!   free the Nordschleife's opponents lost 3 mip levels for nothing.)
//! and checked against total VRAM minus what other processes hold, less
//! EVOVIEW_VRAM_MARGIN_MB (800: paging starts before the last byte, and late
//! joiners need room). EVOVIEW_VRAM_FREE_MB pretends that much is free (to
//! test); EVOVIEW_VRAM_PLAN=0 turns the planning off.

use crate::asset::TextureEntry;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering::Relaxed};

const MB: f64 = 1048576.0;

/// VRAM an opponent look takes beyond its textures and (shared) geometry.
const PER_LOOK: f64 = 3.0 * MB;

/// Mip levels the other cars' textures were dropped by at load: late joiners
/// get the same (or more, `late_drop`).
pub static OPP_TEX_DROP: AtomicU32 = AtomicU32::new(0);
/// Bytes the track's texture budget leaves for the other cars (set before
/// the track loads: `reserve_cars`).
pub static CAR_RESERVE: AtomicU64 = AtomicU64::new(0);
/// The part of it for cars not loaded yet (online: late joiners), which
/// `plan` must leave free too.
pub static LATE_RESERVE: AtomicU64 = AtomicU64::new(0);

/// VRAM one other car's look takes once loaded - geometry with its LODs,
/// textures 2 levels down, its bind groups. Measured online on Eifel
/// (Fanatec Community free roam, 465 players): 32 late joiners took
/// 1110 MB (61 looks at the plan's 3 levels down: 1526 MB).
pub const CAR_LOOK_BYTES: u64 = 34 << 20;

/// Hold back VRAM for `looks` other cars' looks from the track's textures.
///
/// ⚠ Without it the track planner took everything free and the cars went
/// on top: Eifel online with 61 players' cars loaded used 9.6 of the 9.7 GB
/// free and every pass paged - 59 ms a frame against 15.6 ms alone at the
/// same spot.
///
/// ⚠ `late` (looks loaded later) is also kept out of `plan`: else the
/// listed players' cars took the room at full size and the late joiners
/// paged again (Eifel 4 min online: back to 9.55 of 9.8 GB).
pub fn reserve_cars(looks: usize, late: usize) {
    let b = (looks + late) as u64 * CAR_LOOK_BYTES;
    CAR_RESERVE.store(b, Relaxed);
    LATE_RESERVE.store(late as u64 * CAR_LOOK_BYTES, Relaxed);
    let looks = looks + late;
    if b > 0 {
        println!("vram: {looks} other car look(s) expected, {:.0} MB held back from the track", b as f64 / MB);
    }
}

/// The output size in pixels (main.rs: the bench size, else the screen).
pub static TARGET_PX: AtomicU64 = AtomicU64::new(0);

/// The primary screen's pixels (a window session is played full screen).
#[cfg(windows)]
pub fn screen_px() -> u64 {
    extern "system" {
        fn GetSystemMetrics(i: i32) -> i32;
        fn EnumDisplaySettingsW(device: *const u16, mode: u32, dm: *mut u32) -> i32;
    }
    // ⚠ This runs before winit makes the process DPI-aware: GetSystemMetrics
    // then gives the scaled size (4K at 150 % read 2560x1440, the plan ~390 MB
    // short). The display mode is physical pixels. DEVMODEW: 220 bytes,
    // dmSize (u16) at 68, dmPelsWidth / dmPelsHeight (u32) at 172 / 176.
    let mut dm = [0u32; 55];
    dm[17] = 220; // dmSize, the low half of the u32 at byte 68
    // SAFETY: a zeroed, 4-aligned DEVMODEW of the size it declares;
    // ENUM_CURRENT_SETTINGS = -1, the primary display
    let (w, h) = if unsafe { EnumDisplaySettingsW(std::ptr::null(), u32::MAX, dm.as_mut_ptr()) } != 0 && dm[43] > 0 && dm[44] > 0 {
        (dm[43] as i32, dm[44] as i32)
    } else {
        // SAFETY: plain Win32 query (SM_CXSCREEN, SM_CYSCREEN)
        unsafe { (GetSystemMetrics(0), GetSystemMetrics(1)) }
    };
    (w.max(0) as u64 * h.max(0) as u64).max(1280 * 720)
}
#[cfg(not(windows))]
pub fn screen_px() -> u64 {
    1920 * 1080
}

fn on() -> bool {
    crate::envc::var("EVOVIEW_VRAM_PLAN").map_or(true, |v| v != "0")
}

fn margin() -> f64 {
    crate::envc::var("EVOVIEW_VRAM_MARGIN_MB").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(800.0) * MB
}

/// The first `free_total`, asked for as the load starts: Windows takes most
/// of a second to open its GPU counters.
static ASKED: std::sync::Mutex<Option<std::thread::JoinHandle<Option<(u64, u64)>>>> = std::sync::Mutex::new(None);

pub fn ask_early() {
    if let (true, Ok(mut a)) = (on(), ASKED.lock()) {
        *a = std::thread::Builder::new().name("vram".into()).spawn(|| crate::perf::time("VRAM query (thread)", crate::perf::vram_free_for_us)).ok();
    }
}

/// EVOVIEW_VRAM_HOG_MB=n: take that much of the card's memory and use it every
/// frame, to see what a smaller card does (the plan is told).
/// EVOVIEW_VRAM_HOG_AT=frame: only from there on, as another program would
/// (the plan is not told).
static HOG: std::sync::Mutex<Vec<wgpu::Buffer>> = std::sync::Mutex::new(Vec::new());

fn hog_mb() -> u64 {
    crate::envc::var("EVOVIEW_VRAM_HOG_MB").ok().and_then(|v| v.parse().ok()).unwrap_or(0)
}

fn hog_at() -> u64 {
    crate::envc::var("EVOVIEW_VRAM_HOG_AT").ok().and_then(|v| v.parse().ok()).unwrap_or(0)
}

pub fn hog(device: &wgpu::Device, frame: u64) {
    if frame != hog_at() {
        return;
    }
    if let (n @ 1.., Ok(mut h)) = (hog_mb().div_ceil(256), HOG.lock()) {
        h.extend((0..n).map(|_| device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("hog"),
            size: 256 << 20,
            usage: wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })));
        println!("vram: {} MB held back (EVOVIEW_VRAM_HOG_MB)", n * 256);
    }
}

pub fn touch_hog(device: &wgpu::Device, enc: &mut wgpu::CommandEncoder, frame: u64) {
    if frame > 0 {
        hog(device, frame);
    }
    if let (1.., Ok(h)) = (hog_mb(), HOG.lock()) {
        h.iter().for_each(|b| enc.clear_buffer(b, 0, Some(4096)));
    }
}

/// Bytes of the track's geometry the card has no room for (`track_tex_budget`).
static GEO_OVER: AtomicU64 = AtomicU64::new(0);

/// Which of a track's meshes stay in system memory, where the card reads them
/// over PCIe: those it reads least, until the rest fits. Empty: none.
///
/// ⚠ Left to Windows the same shortage is a cliff: it pages whole 64 MB blocks
/// in and out for every pass (the free roam map's 2.9 GB of geometry on a card
/// with 3 GB free: see PERF.md). A vertex read from system memory costs some
/// ten times one from the card's own, but only a few MB of what stays there is
/// near enough to be drawn in a frame. EVOVIEW_GEO_RAM_MB=n: so much of it.
///
/// ⚠ Only at the load. Tried and dropped: moving chunks while driving when
/// Windows' budget shrinks (another program takes memory). Each move was a hang
/// of 650 ms, and it ended at 290 ms a frame where Windows, left alone, paged
/// for 2 s once and went on at 31 ms.
pub fn geometry_in_ram(meshes: &[crate::asset::MeshEntry]) -> Vec<bool> {
    let over = crate::envc::var("EVOVIEW_GEO_RAM_MB").ok().and_then(|v| v.parse::<u64>().ok()).map_or(GEO_OVER.load(Relaxed), |mb| mb << 20);
    if over == 0 {
        return Vec::new();
    }
    let bytes = |m: &crate::asset::MeshEntry| mesh_bytes(std::slice::from_ref(m));
    // how often a place on the map is near enough to one of its placements to
    // draw it: their number x the ring its detail level is drawn in
    let mut by: Vec<(f32, usize)> = meshes.iter().enumerate()
        .filter(|(_, m)| m.colors.is_some() || m.uv1.is_some())
        .map(|(i, m)| {
            let [a, b] = m.lod.unwrap_or([0.0, f32::INFINITY]).map(|d| d.min(4000.0));
            (m.xforms.len().max(1) as f32 * (b * b - a * a).max(0.0), i)
        }).collect();
    by.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut out, mut sum) = (vec![false; meshes.len()], 0u64);
    for (_, i) in by {
        if sum >= over {
            break;
        }
        out[i] = true;
        sum += bytes(&meshes[i]);
    }
    println!("vram: {:.0} MB of the track's geometry stay in system memory", sum as f64 / MB);
    out
}

/// Free VRAM for this process, total (bytes).
fn free_total() -> Option<(f64, f64)> {
    let asked = ASKED.lock().ok().and_then(|mut a| a.take());
    let (free, total) = asked.and_then(|j| j.join().ok().flatten()).or_else(crate::perf::vram_free_for_us)?;
    let free = free.saturating_sub(if hog_at() == 0 { hog_mb() << 20 } else { 0 });
    let free = crate::envc::var("EVOVIEW_VRAM_FREE_MB").ok().and_then(|v| v.parse::<f64>().ok()).map_or(free as f64, |m| m * MB);
    Some((free, total as f64))
}

fn bc(t: &TextureEntry) -> bool {
    matches!(t.format.as_str(), "bc1" | "bc4" | "bc7" | "bc6h" | "bc3" | "bc5")
}

/// Levels `drop_top_mips` would really drop from `t` (the same rule as the
/// loader's own mip skip: block-compressed, 8 px or more, one level kept).
fn droppable(t: &TextureEntry, k: u32) -> usize {
    if !bc(t) || t.width < 8 || t.height < 8 {
        return 0;
    }
    (k as usize).min(t.levels.len().saturating_sub(1))
}

/// Bytes per texel of an uncompressed texture `shrink` may box-filter: RGBA8
/// and RGBA16 colour/mask maps. The cars carry several, 20-40 MB each with
/// no mip chain to drop (lamp FunctionMasks ext_lights_f_*, interior decals,
/// dash icon atlases): two thirds of a lobby's car texture memory. Not an LED
/// mask - its red channel is an LED NUMBER, and averaging would make new
/// ones along every edge.
fn filterable(t: &TextureEntry) -> Option<u64> {
    let bpp = match t.format.as_str() {
        "rgba8" => 4,
        "rgba16u" => 8,
        _ => return None,
    };
    let l = t.levels.first()?;
    (!t.name.to_ascii_lowercase().contains("led") && l.bytes == l.width as u64 * l.height as u64 * bpp).then_some(bpp)
}

/// Halvings `shrink` makes of an uncompressed `t` for `k` (down to 8 px).
fn halvings(t: &TextureEntry, k: u32) -> u32 {
    if filterable(t).is_none() {
        return 0;
    }
    let l = &t.levels[0];
    (0..k).take_while(|i| l.width >> (i + 1) >= 8 && l.height >> (i + 1) >= 8).count() as u32
}

/// Bytes of `t` once `k` levels are dropped / halvings made.
fn bytes_after(t: &TextureEntry, k: u32) -> u64 {
    let h = halvings(t, k);
    if h > 0 {
        return t.levels[0].bytes >> (2 * h);
    }
    let n = droppable(t, k);
    t.data[1].saturating_sub(t.levels[..n].iter().map(|l| l.bytes).sum::<u64>())
}

/// `k` levels off every texture of a car: block-compressed ones drop their
/// top mips (`drop_top_mips`), uncompressed colour maps are box-filtered
/// down on the CPU into the start of their own bytes (one level; no blob
/// growth - the merged scene blob is GBs, and growing it can copy it all).
/// ⚠ `tex` must own its bytes: Scene merging gives every opponent entry its
/// own copy (a look sharing the player's map points at the player's entry,
/// outside `tex`). Entries sharing bytes within `tex` are filtered once.
pub fn shrink(tex: &mut [TextureEntry], blob: &mut [u8], k: u32) {
    if k == 0 {
        return;
    }
    let mut done: std::collections::HashMap<[u64; 2], ([u64; 2], u32, u32)> = Default::default();
    for t in tex.iter_mut() {
        let h = halvings(t, k);
        if h == 0 {
            drop_top_mips(t, k);
            continue;
        }
        let bpp = filterable(t).unwrap_or(4) as usize;
        let key = t.data;
        let (data, w, hh) = match done.get(&key) {
            Some(&d) => d,
            None => {
                let (mut w, mut hh) = (t.levels[0].width as usize, t.levels[0].height as usize);
                let mut img = blob[t.data[0] as usize..t.data[0] as usize + w * hh * bpp].to_vec();
                for _ in 0..h {
                    img = halve(&img, w, hh, bpp);
                    w /= 2;
                    hh /= 2;
                }
                let d = ([key[0], img.len() as u64], w as u32, hh as u32);
                blob[key[0] as usize..key[0] as usize + img.len()].copy_from_slice(&img);
                done.insert(key, d);
                d
            }
        };
        t.data = data;
        t.width = w;
        t.height = hh;
        t.levels = vec![crate::asset::Level { width: w, height: hh, bytes: data[1] }];
    }
}

/// 2x2 box filter of a `w` x `h` image of RGBA8 (`bpp` 4) or RGBA16 LE (8).
fn halve(src: &[u8], w: usize, h: usize, bpp: usize) -> Vec<u8> {
    let (nw, nh) = (w / 2, h / 2);
    let mut out = vec![0u8; nw * nh * bpp];
    let row = w * bpp;
    for y in 0..nh {
        for x in 0..nw {
            let a = (2 * y) * row + 2 * x * bpp;
            let o = (y * nw + x) * bpp;
            if bpp == 4 {
                for c in 0..4 {
                    let s = src[a + c] as u32 + src[a + 4 + c] as u32 + src[a + row + c] as u32 + src[a + row + 4 + c] as u32;
                    out[o + c] = ((s + 2) / 4) as u8;
                }
            } else {
                for c in 0..4 {
                    let g = |i: usize| u16::from_le_bytes([src[i], src[i + 1]]) as u32;
                    let s = g(a + 2 * c) + g(a + 8 + 2 * c) + g(a + row + 2 * c) + g(a + row + 8 + 2 * c);
                    out[o + 2 * c..o + 2 * c + 2].copy_from_slice(&(((s + 2) / 4) as u16).to_le_bytes());
                }
            }
        }
    }
    out
}

/// Drops the top `k` mip levels of a loaded texture without copying: the
/// levels sit top-first in its blob range, so the range just starts later.
pub fn drop_top_mips(t: &mut TextureEntry, k: u32) {
    let n = droppable(t, k);
    if n == 0 {
        return;
    }
    let skip: u64 = t.levels[..n].iter().map(|l| l.bytes).sum();
    if skip >= t.data[1] {
        return;
    }
    t.data[0] += skip;
    t.data[1] -= skip;
    t.levels.drain(..n);
    t.width = t.levels[0].width;
    t.height = t.levels[0].height;
}

/// Unique textures (shared looks point at the same bytes) and their bytes
/// after dropping `k` levels.
pub fn tex_bytes(tex: &[TextureEntry], k: u32) -> u64 {
    let mut seen = std::collections::HashSet::new();
    tex.iter().filter(|t| seen.insert(t.data)).map(|t| bytes_after(t, k)).sum()
}

pub fn mesh_bytes(meshes: &[crate::asset::MeshEntry]) -> u64 {
    meshes.iter().map(|m| m.vertices as u64 * 80 + m.indices.map_or(0, |i| i[1])).sum()
}

/// `mesh_bytes`, geometry shared by several entries counted once: the
/// extra looks of an opponent model point at the first look's streams
/// (replayscene merge_shared) and render.rs uploads them once.
pub fn mesh_bytes_shared(meshes: &[crate::asset::MeshEntry]) -> u64 {
    let (mut pos, mut idx) = (std::collections::HashSet::new(), std::collections::HashSet::new());
    meshes.iter().map(|m| {
        let v = if m.positions.map_or(true, |p| pos.insert(p)) { m.vertices as u64 * 80 } else { 0 };
        v + m.indices.filter(|i| idx.insert(*i)).map_or(0, |i| i[1])
    }).sum()
}

/// Bytes of VRAM the track's textures may take: what is free, less a
/// margin (EVOVIEW_VRAM_TRACK_MARGIN_MB, 1500), the geometry (1.13 x `mesh` bytes, as `plan`'s base), the frame's
/// targets (88 B per output pixel + 80 MB) and EVOVIEW_VRAM_TRACK_RESERVE_MB
/// (1000) for what is not loaded yet - the driven car, instance rows, the
/// grass carpet, shadow maps, DLSS. None when planning is off or the free
/// VRAM cannot be read (then the old fixed rule applies).
/// EVOVIEW_VRAM_TRACK_TEX_MB fixes the budget (testing).
pub fn track_tex_budget(mesh: u64) -> Option<u64> {
    let cars = CAR_RESERVE.load(Relaxed) as f64;
    if let Some(mb) = crate::envc::var("EVOVIEW_VRAM_TRACK_TEX_MB").ok().and_then(|v| v.parse::<f64>().ok()) {
        return Some((mb * MB) as u64);
    }
    if !on() {
        return None;
    }
    let (free, _) = free_total()?;
    let px = TARGET_PX.load(Relaxed) as f64;
    let reserve = crate::envc::var("EVOVIEW_VRAM_TRACK_RESERVE_MB").ok().and_then(|v| v.parse::<f64>().ok()).unwrap_or(1000.0) * MB;
    let rest = 1.13 * mesh as f64 + 88.0 * px + 80.0 * MB + reserve + cars;
    // a wider margin than the opponents' plan: the desktop's own use moves
    // by a GB or more within a session (a browser video, an overlay, a game
    // left open), and paging Windows starts short of the last byte
    let track_margin = crate::envc::var("EVOVIEW_VRAM_TRACK_MARGIN_MB").ok().and_then(|v| v.parse::<f64>().ok())
        .map_or(margin().max(1500.0 * MB), |m| m * MB);
    let budget = free - track_margin - rest;
    println!("vram: {:.0} MB free; track geometry {:.0} MB, frame + reserve {:.0} MB, other cars {:.0} MB -> {:.0} MB for its textures",
             free / MB, mesh as f64 / MB, (rest - 1.13 * mesh as f64 - cars) / MB, cars / MB, budget / MB);
    // never below 512 MB: past that the track is unreadable anyway; geometry
    // makes room instead (`geometry_in_ram`; most of the margin is for what
    // others may take later, and Windows sees to that)
    let over = 512.0 * MB - budget - 0.6 * track_margin;
    GEO_OVER.store(over.clamp(0.0, 0.8 * mesh as f64) as u64, Relaxed);
    Some(budget.max(512.0 * MB) as u64)
}

/// Load time (Scene::build_race): how many levels the opponents' textures
/// drop so the session fits, applied to `opp`. `base_bytes`: the track and
/// player car's texture + mesh bytes.
pub fn plan(base_bytes: u64, opp: &mut [TextureEntry], blob: &mut [u8], opp_mesh: u64, looks: usize) {
    if !on() || opp.is_empty() {
        return;
    }
    let Some((free, total)) = free_total() else { return };
    let px = TARGET_PX.load(Relaxed) as f64;
    let base = (1.13 * base_bytes as f64 + 88.0 * px + 80.0 * MB).max(base_bytes as f64);
    let late = LATE_RESERVE.load(Relaxed) as f64;
    let need = |k: u32| base + (tex_bytes(opp, k) + opp_mesh) as f64 + PER_LOOK * looks as f64 + late;
    let room = free - margin();
    if crate::envc::var_os("EVOVIEW_VRAM_LOG").is_some() {
        println!("vram: plan inputs: base {:.1} MB, opponents' textures {:.1} MB + geometry {:.1} MB, {looks} look(s), {px:.0} px",
                 base_bytes as f64 / MB, tex_bytes(opp, 0) as f64 / MB, opp_mesh as f64 / MB);
        let mut by: std::collections::BTreeMap<String, (u64, u64)> = Default::default();
        let mut seen = std::collections::HashSet::new();
        for t in opp.iter().filter(|t| seen.insert(t.data)) {
            let e = by.entry(format!("{} {}", t.format, if droppable(t, 1) + halvings(t, 1) as usize > 0 { "shrinks" } else { "kept" })).or_default();
            e.0 += 1;
            e.1 += t.data[1];
        }
        for (k, (n, b)) in by {
            println!("vram: opponents' {k}: {n} texture(s), {:.0} MB", b as f64 / MB);
        }
    }
    let k = (0..=3).find(|&k| need(k) <= room).unwrap_or(3);
    println!("vram: {:.0} of {:.0} MB free; this session ~{:.0} MB{}",
             free / MB, total / MB, need(k) / MB,
             if k > 0 { format!(" with the other cars' textures {k} more mip(s) down (~{:.0} MB at full)", need(0) / MB) } else { String::new() });
    shrink(opp, blob, k);
    OPP_TEX_DROP.store(k, Relaxed);
}

/// A late joiner's car (worker thread, before upload): drop its textures
/// like the others', and one level more while it would not fit beside what
/// this process holds now. Err when it does not fit even so: the player
/// then borrows a loaded car.
///
/// ⚠ Most of a late joiner's VRAM is geometry (~25 MB with its LODs; its
/// textures already come 2 levels down, EVOVIEW_AI_TEX_SKIP), which no
/// level drop touches: without the refusal 32 joiners on a big free-roam
/// server walked the session into paging (Eifel: 9.37 of 9.93 GB free,
/// every pass ~40 % slower).
pub fn late_drop(tex: &mut [TextureEntry], blob: &mut [u8], mesh: u64) -> Result<(), String> {
    let mut k = OPP_TEX_DROP.load(Relaxed);
    if on() {
        let t = std::time::Instant::now();
        let probe = (free_total(), crate::perf::vram_bytes());
        if crate::envc::var_os("EVOVIEW_VRAM_LOG").is_some() {
            println!("vram: late joiner check {:.1} ms", t.elapsed().as_secs_f64() * 1e3);
        }
        if let (Some((free, _)), Some(ours)) = probe {
            // the margin held back at load is for exactly this; keep a
            // smaller one at run time
            // ⚠ 1 GB short of full, not the 200-480 MB once kept: the
            // desktop's use drifts during a session, and four-minute Eifel
            // joins that ended 0.6-0.8 GB short of full (all passes x1.7 from
            // 90-165 s on, our VRAM flat) paged while one 1.1 GB short did not
            let room = free - ours as f64 - 1.25 * margin();
            while k < 3 && (tex_bytes(tex, k) + mesh) as f64 + PER_LOOK > room {
                k += 1;
            }
            let need = (tex_bytes(tex, k) + mesh) as f64 + PER_LOOK;
            if need > room {
                return Err(format!("no VRAM room ({:.0} MB needed, {:.0} MB left)", need / MB, room.max(0.0) / MB));
            }
        }
    }
    shrink(tex, blob, k);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::asset::Level;

    fn tex(fmt: &str, w: u32, levels: u32) -> TextureEntry {
        let lv: Vec<Level> = (0..levels).map(|i| {
            let s = (w >> i).max(1);
            Level { width: s, height: s, bytes: (s.div_ceil(4) * s.div_ceil(4) * 16) as u64 }
        }).collect();
        let n = lv.iter().map(|l| l.bytes).sum();
        TextureEntry { name: "t".into(), format: fmt.into(), width: w, height: w, levels: lv, srgb: None, data: [1000, n] }
    }

    #[test]
    fn shared_geometry_counts_once() {
        let mesh = |pos: u64, idx: u64| -> crate::asset::MeshEntry {
            serde_json::from_str(&format!(r#"{{"name":"m","vertices":10,"positions":[{pos},120],"indices":[{idx},60]}}"#)).unwrap()
        };
        // two looks of a model sharing one mesh's streams, and a mesh of its own
        let v = [mesh(0, 200), mesh(0, 200), mesh(400, 600)];
        assert_eq!(mesh_bytes(&v), 3 * (800 + 60));
        assert_eq!(mesh_bytes_shared(&v), 2 * (800 + 60));
    }

    #[test]
    fn drops_top_levels_in_place() {
        let mut t = tex("bc7", 1024, 11);
        let top = t.levels[0].bytes + t.levels[1].bytes;
        let n = t.data[1];
        drop_top_mips(&mut t, 2);
        assert_eq!((t.width, t.height, t.levels.len()), (256, 256, 9));
        assert_eq!(t.data, [1000 + top, n - top]);
        assert_eq!(t.levels.iter().map(|l| l.bytes).sum::<u64>(), t.data[1]);
    }

    #[test]
    fn shrinks_uncompressed_once_per_shared_texture() {
        // 16x16 RGBA8, left half 0, right half 200; two looks share it
        let mut blob = vec![9u8; 1000];
        for y in 0..16 {
            for x in 0..16 {
                blob.extend_from_slice(&[if x < 8 { 0 } else { 200 }; 4]);
            }
            let _ = y;
        }
        let t = TextureEntry { name: "ext_lights_f_1".into(), format: "rgba8".into(), width: 16, height: 16,
                               levels: vec![Level { width: 16, height: 16, bytes: 1024 }], srgb: None, data: [1000, 1024] };
        let mut tex = vec![t.clone(), t.clone(), TextureEntry { name: "int_leds_f".into(), ..t.clone() }];
        tex[2].data = [1000, 1024];
        tex[2].name = "int_leds_f".into();
        shrink(&mut tex, &mut blob, 1);
        assert_eq!((tex[0].width, tex[0].height, tex[0].data), (8, 8, [1000, 256]));
        assert_eq!(tex[1].data, tex[0].data);
        assert_eq!(blob.len(), 2024);
        assert_eq!(&blob[1000..1004], &[0, 0, 0, 0]);
        assert_eq!(&blob[1000 + 4 * 4..1000 + 4 * 4 + 4], &[200, 200, 200, 200]);
        // the LED mask: its own bytes (here the same - a test shortcut) untouched as an entry
        assert_eq!((tex[2].width, tex[2].data), (16, [1000, 1024]));
    }

    #[test]
    fn keeps_last_level_and_skips_small_or_uncompressed() {
        let mut t = tex("bc1", 16, 2);
        drop_top_mips(&mut t, 3);
        assert_eq!(t.levels.len(), 1);
        let mut s = tex("bc1", 4, 3);
        drop_top_mips(&mut s, 1);
        assert_eq!(s.width, 4);
        let mut r = tex("rgba8", 256, 9);
        drop_top_mips(&mut r, 1);
        assert_eq!(r.width, 256);
    }
}
