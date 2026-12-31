//! What a session's track starts with: the rubber laid on it and where water
//! gathers (content/tracks/<track>/dynamic_track/<layout>
//! .dynamictrackpresetcompressed, TrackData.proto
//! DynamicTrackPresetCompressedData).
//!
//! The ground is a grid of 256 x 256 tiles, those with a road in the file, each
//! 64 x 64 cells of about 0.37 m: a byte of rubber, a byte of wetness (zlib;
//! FUN_142253510, build 20260907). What a session begins with (FUN_1422557b0,
//! FUN_142256230):
//!   rubber = the session's x cell
//!   wetness = the weather's x clamp(1.5 x cell, 0.225, 1.5), 1 at the most
//! The road shaders (03af24d0, 03b088b0) read it between its four nearest
//! cells; a place without a tile has neither. evoview keeps each tile with a
//! border of its neighbours' cells, so that one filtered read does.

use crate::load::Vfs;
use crate::proto::{fields, Val};
use std::collections::HashMap;
use std::io::Read;
use std::sync::Arc;

/// Tiles along a side of the ground, and cells along a tile's.
const TILES: usize = 256;
const CELLS: usize = 64;
/// A tile as it lies in the texture: its cells and a border.
const SIDE: usize = CELLS + 2;
/// The texture's width; its first TILES rows say where a tile lies (its place
/// + 1 in two bytes, 0 = none), below them the tiles, ROW to a row.
pub const WIDTH: usize = 4096;
const ROW: usize = WIDTH / SIDE;
/// The cells' wetness is kept as this share of the weather's (its most, 1.5).
const WET_TOP: f32 = 1.5;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ground {
    /// the ground's corner (world x, z) and a tile's size, metres
    pub min: [f32; 2],
    pub tile: f32,
    /// two bytes a texel, WIDTH wide: rubber, wetness / WET_TOP
    pub texels: Vec<u8>,
}

impl Ground {
    pub fn height(&self) -> usize {
        self.texels.len() / 2 / WIDTH
    }

    /// Rubber 0..1 and water 0..1.5 at world x, z between the four nearest
    /// cells (track.wgsl road_cell).
    fn at(&self, x: f32, z: f32) -> [f32; 2] {
        let p = [(x - self.min[0]) / self.tile, (z - self.min[1]) / self.tile];
        let t = p.map(f32::floor);
        if t.iter().any(|t| !(0.0..TILES as f32).contains(t)) {
            return [0.0; 2];
        }
        let i = (t[1] as usize * WIDTH + t[0] as usize) * 2;
        let n = u16::from_le_bytes([self.texels[i], self.texels[i + 1]]) as usize;
        if n == 0 {
            return [0.0; 2];
        }
        let q = [0, 1].map(|k| (p[k] - t[k]) * CELLS as f32 + 1.0);
        let c = q.map(|q| (q as usize).min(CELLS));
        let f = [q[0] - c[0] as f32, q[1] - c[1] as f32];
        let o = [(n - 1) % ROW * SIDE + c[0], TILES + (n - 1) / ROW * SIDE + c[1]];
        let cell = |dx: usize, dy: usize, k: usize| self.texels[((o[1] + dy) * WIDTH + o[0] + dx) * 2 + k] as f32 / 255.0;
        [0, 1].map(|k| {
            let row = |y| cell(0, y, k) + (cell(1, y, k) - cell(0, y, k)) * f[0];
            (row(0) + (row(1) - row(0)) * f[1]) * [1.0, WET_TOP][k]
        })
    }
}

/// The file of `layout` among a track's `names`: the one called like it, else
/// the one that starts like it, else the grand prix one, else the first.
fn pick<'a>(names: &'a [String], layout: Option<&str>) -> Option<&'a String> {
    let plain = |s: &str| -> String {
        let s = s.replace('\\', "/").to_lowercase();
        let s = s.rsplit('/').next().unwrap_or("").split('.').next().unwrap_or("").to_string();
        s.trim_start_matches("layout").chars().filter(|c| c.is_ascii_alphanumeric()).collect()
    };
    let want = plain(layout.unwrap_or("gp"));
    let at = |f: &dyn Fn(&str) -> bool| names.iter().find(|n| f(&plain(n)));
    at(&|n| n == want)
        .or_else(|| at(&|n| !want.is_empty() && !n.is_empty() && (n.starts_with(&want) || want.starts_with(n))))
        .or_else(|| at(&|n| n == "gp"))
        .or(names.first())
}

/// The ground of `layout`, or None where the track has no such file (the free
/// roam map, most mods: there the road is as wet everywhere, and clean).
/// EVOVIEW_RUBBER=off: none anywhere.
pub fn load(vfs: &mut Vfs, layout: Option<&str>) -> Option<Ground> {
    if crate::envc::var("EVOVIEW_RUBBER").is_ok_and(|v| v == "off") {
        return None;
    }
    let mut names = vfs.own_keys("dynamictrackpresetcompressed");
    names.sort();
    let key = pick(&names, layout)?.clone();
    let g = parse(&vfs.read(&key));
    match &g {
        Some(g) => println!("track surface: {key} ({:.0} MB)", g.texels.len() as f64 / 1e6),
        None => println!("track surface: {key} cannot be read"),
    }
    g
}

fn parse(d: &[u8]) -> Option<Ground> {
    let (mut lo, mut hi) = ([0.0f32; 3], [0.0f32; 3]);
    let mut packed: Vec<(usize, (usize, usize))> = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        let Some((s, e)) = v.range() else { return };
        match f {
            1 | 2 => fields(d, s, e, |k, v| {
                if let (1..=3, Val::F32(x)) = (k, v) {
                    if f == 1 { lo[k as usize - 1] = x } else { hi[k as usize - 1] = x }
                }
            }),
            3 => {
                let (mut at, mut blob) = (0usize, None);
                fields(d, s, e, |k, v| match (k, v) {
                    (1, Val::Bytes(a, b)) => blob = Some((a, b)),
                    (2, Val::Varint(n)) => at = n as usize,
                    _ => {}
                });
                if let Some(b) = blob.filter(|_| at < TILES * TILES) {
                    packed.push((at, b));
                }
            }
            _ => {}
        }
    });
    let tile = (hi[0] - lo[0]) / TILES as f32;
    if packed.is_empty() || packed.len() >= u16::MAX as usize || !(tile > 0.0 && tile.is_finite()) {
        return None;
    }
    let mut cells: HashMap<usize, Vec<u8>> = HashMap::with_capacity(packed.len());
    for (at, (a, b)) in &packed {
        let mut t = Vec::with_capacity(CELLS * CELLS * 2);
        let ok = flate2::read::ZlibDecoder::new(d.get(*a..*b)?).take((CELLS * CELLS * 2) as u64).read_to_end(&mut t).is_ok();
        if ok && t.len() == CELLS * CELLS * 2 {
            cells.insert(*at, t);
        }
    }
    let mut order: Vec<usize> = cells.keys().copied().collect();
    order.sort_unstable();
    let rows = order.len().div_ceil(ROW);
    let mut texels = vec![0u8; WIDTH * (TILES + rows * SIDE) * 2];
    for (n, &at) in order.iter().enumerate() {
        let i = (at / TILES * WIDTH + at % TILES) * 2;
        texels[i..i + 2].copy_from_slice(&(n as u16 + 1).to_le_bytes());
        let (tx, tz) = ((at % TILES) as i32, (at / TILES) as i32);
        let (ox, oy) = (n % ROW * SIDE, TILES + n / ROW * SIDE);
        for y in 0..SIDE {
            for x in 0..SIDE {
                // (the border: the neighbours' cells, nothing where there is none)
                let (cx, cz) = (x as i32 - 1, y as i32 - 1);
                let c = CELLS as i32;
                let (nx, nz) = (tx + cx.div_euclid(c), tz + cz.div_euclid(c));
                if nx < 0 || nz < 0 || nx >= TILES as i32 || nz >= TILES as i32 {
                    continue;
                }
                let Some(t) = cells.get(&((nz as usize) * TILES + nx as usize)) else { continue };
                let k = (cz.rem_euclid(c) as usize * CELLS + cx.rem_euclid(c) as usize) * 2;
                let o = ((oy + y) * WIDTH + ox + x) * 2;
                texels[o] = t[k];
                // clamp(1.5 x cell, 0.225, 1.5) / 1.5
                texels[o + 1] = t[k + 1].max(38);
            }
        }
    }
    Some(Ground { min: [lo[0], lo[2]], tile, texels })
}

static LIVE: std::sync::RwLock<Option<Arc<Ground>>> = std::sync::RwLock::new(None);

/// The map of the track on screen, or None.
pub fn set_live(g: Option<Arc<Ground>>) {
    *LIVE.write().unwrap() = g;
}

/// Whether the track on screen has such a map.
pub fn live() -> bool {
    LIVE.read().unwrap().is_some()
}

/// How much of the weather's water stands at world x, z (1.5 at the most), as
/// the tyres and the road's shader read it; 1 everywhere without a map.
pub fn water_at(x: f32, z: f32) -> f32 {
    LIVE.read().unwrap().as_ref().map_or(1.0, |g| g.at(x, z)[1])
}

/// How much of the rubber in the file lies on the road, 0..1. The game's
/// sessions say it by their initial grip: Optimum, the usual one, all of it,
/// Fast half (as they stand in its last_season.seasondefinition), Green none.
/// EVOVIEW_RUBBER=0..1.
pub fn session_rubber() -> f32 {
    crate::envc::f32_or("EVOVIEW_RUBBER", 1.0).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn varint(mut n: u64, out: &mut Vec<u8>) {
        while n > 127 {
            out.push(n as u8 | 128);
            n >>= 7;
        }
        out.push(n as u8);
    }

    fn bytes(f: u8, b: &[u8], out: &mut Vec<u8>) {
        out.push(f << 3 | 2);
        varint(b.len() as u64, out);
        out.extend_from_slice(b);
    }

    fn tile(at: u64, cell: impl Fn(usize, usize) -> [u8; 2]) -> Vec<u8> {
        use std::io::Write;
        let raw: Vec<u8> = (0..CELLS * CELLS).flat_map(|i| cell(i % CELLS, i / CELLS)).collect();
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::fast());
        z.write_all(&raw).unwrap();
        let mut t = Vec::new();
        bytes(1, &z.finish().unwrap(), &mut t);
        t.push(2 << 3);
        varint(at, &mut t);
        t
    }

    #[test]
    fn tiles_with_their_neighbours() {
        let v3 = |x: f32| { let mut b = vec![1 << 3 | 5]; b.extend(x.to_le_bytes()); b.push(3 << 3 | 5); b.extend((x * 2.0).to_le_bytes()); b };
        let mut d = Vec::new();
        bytes(1, &v3(-100.0), &mut d);
        bytes(2, &v3(156.0), &mut d);
        // two tiles side by side, the second dry
        bytes(3, &tile(300, |x, y| [x as u8, 100 + y as u8]), &mut d);
        bytes(3, &tile(301, |_, _| [200, 0]), &mut d);
        let g = parse(&d).unwrap();
        assert_eq!((g.min, g.tile), ([-100.0, -200.0], 1.0));
        assert_eq!(g.height(), TILES + SIDE);
        let at = |x: usize, y: usize| { let i = (y * WIDTH + x) * 2; [g.texels[i], g.texels[i + 1]] };
        // (300 = the 44th tile of the second row)
        assert_eq!((at(44, 1), at(45, 1), at(46, 1)), ([1, 0], [2, 0], [0, 0]));
        assert_eq!(at(1 + 7, TILES + 1 + 5), [7, 105]);
        // the border: right of the first tile the second's cells, dry ones at
        // the least the game makes of them; nothing to its left
        assert_eq!(at(SIDE - 1, TILES + 1), [200, 38]);
        assert_eq!(at(0, TILES + 1), [0, 0]);
        assert_eq!(at(SIDE, TILES + 9), [63, 108]);
        assert_eq!(parse(&d[..20]), None);
        // (300 = tile 44, 1: world x -56 to -55, z -199 to -198)
        let near = |a: [f32; 2], b: [f32; 2]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-3);
        let u = |v: f32| v / 255.0;
        assert!(near(g.at(-56.0 + 7.0 / 64.0, -199.0 + 5.0 / 64.0), [u(7.0), u(105.0) * 1.5]));
        assert!(near(g.at(-56.0 + 7.5 / 64.0, -199.0 + 5.5 / 64.0), [u(7.5), u(105.5) * 1.5]));
        assert!(near(g.at(-56.0 + 63.5 / 64.0, -199.0), [u(131.5), u(69.0) * 1.5]));
        assert_eq!((g.at(-50.0, -199.0), g.at(1e4, 0.0), g.at(f32::NAN, 0.0)), ([0.0; 2], [0.0; 2], [0.0; 2]));
    }

    #[test]
    fn the_layouts_file() {
        let n: Vec<String> = ["24h", "gp strecke", "nordschleife", "sprint"].iter().map(|s| format!("content/tracks/x/dynamic_track/{s}.dynamictrackpresetcompressed")).collect();
        let p = |l: Option<&str>| pick(&n, l).unwrap().rsplit('/').next().unwrap().split('.').next().unwrap().to_string();
        assert_eq!(p(Some("layout_nordschleife")), "nordschleife");
        assert_eq!(p(Some("GP_Strecke")), "gp strecke");
        assert_eq!(p(None), "gp strecke");
        assert_eq!(p(Some("other")), "24h");
        assert_eq!(pick(&[], None), None);
    }
}
