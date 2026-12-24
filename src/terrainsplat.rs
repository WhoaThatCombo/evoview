//! The free roam terrain's splat lookup: which of the terrain's materials
//! (and so which surface record) lies under a contact on the terrain.
//!
//! What the game does (20261209):
//! - The physics scene load FUN_141576470 finds the terrain actor, reads
//!   its TerrainDataNew and lists every `generated/terrain/splatmap_X_Z`
//!   texture beside it as one quadrant ("Terrain {} ground collision
//!   streamed around cars, {} quadrants"). It builds one SurfaceDef per
//!   splat material, in the materials' order (each material's f5 surface,
//!   FUN_141585f60).
//! - TerrainSplatmap::createTerrainHeightfield FUN_141927e80 makes one ODE
//!   heightfield per quadrant: 2^quadrant_size_npot m wide (Eifel 2048),
//!   2^(splatmap_size_npot - vegetation_splatmap_lod) samples a side (2048),
//!   centred on ((X + 0.5) q, 0, (Z + 0.5) q), thickness 10, read from the
//!   splatmap's `vegetation_splatmap_lod` mip (FUN_141927ce0: 128 x 128
//!   texel pages of 64 KB, row-major) past a border of
//!   2^(splatmap - lod - rendertile_size_npot) texels (64).
//! - A texel (FUN_141928390 fetches, FUN_1419282e0 decodes) is 32 bits:
//!   height = low 16 bits / 64 m (DAT_14358281c), material = bits 16..21,
//!   bit 24 = a hole (the height callback FUN_141927930 drops it 100 m),
//!   bit 25 another flag.
//! - The surface under a contact (HeightFieldODE vt+8, FUN_1427e3da0):
//!   i = (int)((p.x - (centre.x - w/2)) / w * n), the same in z, each
//!   clamped to 0..n-1, then the surface callback FUN_1419279a0 takes the
//!   record of texel (border + i, border + k)'s material.
//!
//! evoview's ground (trackdrive.rs) now holds this heightfield beside the
//! track's meshes, read a page (128 m square) at a time, the ones around a
//! car's before it gets there (`Pages`), and a hit on it
//! or on an untagged mesh takes the record of the splat material there.
//! EVOVIEW_SPLAT_OLD=1: no heightfield, and untagged ground takes the
//! terrain's most common record everywhere, as before.

use crate::track::SurfaceDef;
use std::collections::HashMap;
use std::sync::atomic::{AtomicU8, Ordering::Relaxed};
use std::sync::{Arc, OnceLock};

/// 64 KB texture pages of 128 x 128 four-byte texels.
const PAGE: u64 = 65536;
const TILE: i32 = 128;

/// One quadrant's lookup mip, its pages read when they are wanted and kept: 64
/// KB for each 128 m square somebody drove over (all the roads of the Eifel:
/// 160 MB).
///
/// ⚠ They were whole quadrants of 19 MB behind one lock, six of them kept.
/// Traffic and opponents stand on more than six, so the physics threw them out
/// and read them again all the time - in the middle of its step, every other
/// car waiting: 5 to 20 ms a time, and up to 1.8 s while the disk was busy.
/// A page a car stands on before it was read is still read there and then (its
/// step may not depend on the disk), and one such read took 3.7 s beside
/// another program's work: so they are read far ahead (`TerrainSplat::ahead`).
struct Pages {
    src: crate::pkg::PlainSlice,
    pages: Box<[OnceLock<Option<Box<[u8]>>>]>,
    /// how far the pages round it were asked for already, in pages
    around: Box<[AtomicU8]>,
}

impl Pages {
    fn page(&self, off: u64, p: usize) -> Option<&[u8]> {
        self.pages.get(p)?.get_or_init(|| self.src.read(off + p as u64 * PAGE, PAGE as usize).map(Vec::into_boxed_slice)).as_deref()
    }
}

pub struct TerrainSplat {
    /// the terrain's splat materials in order: (name, record)
    pub mats: Vec<(String, SurfaceDef)>,
    /// quadrant width, m
    quad: f64,
    /// samples a side
    n: i32,
    /// texels before sample 0
    border: i32,
    /// pages a row at the lookup's mip
    cols: i32,
    /// that mip's offset in the .texturemips
    mip_off: u64,
    tiles: Arc<HashMap<(i32, i32), Pages>>,
    /// (x, z, how many pages round it) for the thread that reads ahead
    asks: std::sync::mpsc::Sender<(f64, f64, i32)>,
    /// what it is drawn from (terrain.rs)
    pub drawn: Option<Arc<crate::terrain::Source>>,
    /// what grows on it (planting.rs)
    pub plan: Option<Arc<crate::planting::Plan>>,
}

impl std::fmt::Debug for TerrainSplat {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TerrainSplat({} quadrants, {} materials)", self.tiles.len(), self.mats.len())
    }
}

/// A texel's fields (FUN_1419282e0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Texel {
    pub height: f32,
    pub mat: u8,
    pub hole: bool,
}

pub fn decode(t: u32) -> Texel {
    Texel {
        height: (t & 0xffff) as f32 * 0.015625,
        mat: ((t >> 16) & 0x3f) as u8,
        hole: (t >> 24) & 1 != 0,
    }
}

/// (quadrant_size_npot, splatmap_size_npot, rendertile_size_npot,
/// vegetation_splatmap_lod) from a TerrainDataNew.
fn settings(d: &[u8]) -> (u32, u32, u32, u32) {
    let int = |v: crate::proto::Val| match v {
        crate::proto::Val::Varint(n) => n as u32,
        _ => 0,
    };
    let (mut q, mut s, mut r, mut lod) = (0, 0, 0, 0);
    crate::proto::fields(d, 0, d.len(), |f, v| match (f, v.range()) {
        (1, Some((a, b))) => crate::proto::fields(d, a, b, |k, w| match k {
            1 => q = int(w),
            2 => s = int(w),
            3 => r = int(w),
            _ => {}
        }),
        (5, Some((a, b))) => crate::proto::fields(d, a, b, |k, w| {
            if k == 6 {
                lod = int(w);
            }
        }),
        _ => {}
    });
    (q, s, r, lod)
}

impl TerrainSplat {
    /// The terrain `terrain` (a .terrainnew's bytes at vfs key `key`) and
    /// its quadrants' splatmaps; None without any.
    pub fn load(vfs: &crate::load::Vfs, key: &str, terrain: &[u8]) -> Option<TerrainSplat> {
        let (q, s, r, lod) = settings(terrain);
        if q == 0 || s == 0 || s < lod + r || q > 16 || s > 16 {
            return None;
        }
        let dir = key.rsplit_once('/').map_or("", |(d, _)| d);
        let prefix = format!("{dir}/generated/terrain/splatmap_").to_lowercase();
        let mut tiles = HashMap::new();
        for k in vfs.own_keys("texturemips") {
            let low = k.to_lowercase();
            let Some(rest) = low.strip_prefix(&prefix) else { continue };
            let Some((x, z)) = rest.trim_end_matches(".texturemips").split_once('_') else { continue };
            let (Ok(x), Ok(z)) = (x.parse::<i32>(), z.parse::<i32>()) else { continue };
            if let Some(p) = vfs.plain_slice(&k) {
                tiles.insert((x, z), p);
            }
        }
        if tiles.is_empty() {
            return None;
        }
        // FUN_141927ce0: the mip-0 width counts a border of one render tile
        // each side; whole 128-texel pages a level, the levels in a row
        let w0 = (2i64 << (s - r)) + (1i64 << s);
        let pages = |m: u32| -> u64 {
            let w = (w0 >> m).max(1);
            let c = (w + TILE as i64 - 1) / TILE as i64;
            (c * c) as u64
        };
        let mip_off: u64 = (0..lod).map(|m| pages(m) * PAGE).sum();
        let w = w0 >> lod;
        let cols = ((w + TILE as i64 - 1) / TILE as i64) as i32;
        let n_pages = pages(lod) as usize;
        let tiles: Arc<HashMap<(i32, i32), Pages>> = Arc::new(tiles.into_iter().map(|(k, src)| (k, Pages {
            src,
            pages: (0..n_pages).map(|_| OnceLock::new()).collect(),
            around: (0..n_pages).map(|_| AtomicU8::new(0)).collect(),
        })).collect());
        let (asks, asked) = std::sync::mpsc::channel::<(f64, f64, i32)>();
        let at = Lookup { quad: (1u64 << q) as f64, n: 1 << (s - lod), border: 1 << (s - lod - r), cols };
        {
            let tiles = tiles.clone();
            let _ = std::thread::Builder::new().name("ground ahead".into()).spawn(move || {
                for (x, z, r) in asked {
                    for (t, p) in at.round(x, z, r) {
                        if let Some(q) = tiles.get(&t) {
                            q.page(mip_off, p);
                        }
                    }
                }
            });
        }
        let mats = crate::track::terrain_surfaces_indexed(terrain);
        Some(TerrainSplat {
            mats,
            quad: (1u64 << q) as f64,
            n: 1 << (s - lod),
            border: 1 << (s - lod - r),
            cols,
            mip_off,
            tiles,
            asks,
            drawn: None,
            plan: None,
        })
    }

    pub fn quadrants(&self) -> usize {
        self.tiles.len()
    }

    /// The texel of sample (i, k) of a quadrant (FUN_141928390).
    fn texel(&self, q: &Pages, i: i32, k: i32) -> Option<Texel> {
        let (x, y) = (self.border + i, self.border + k);
        let d = q.page(self.mip_off, self.page_of(i, k))?;
        let o = ((x % TILE) + TILE * (y % TILE)) as usize * 4;
        Some(decode(u32::from_le_bytes(d.get(o..o + 4)?.try_into().ok()?)))
    }

    fn page_of(&self, i: i32, k: i32) -> usize {
        ((self.border + k) / TILE * self.cols + (self.border + i) / TILE) as usize
    }

    /// The quadrant over (x, z) and the sample the surface lookup takes
    /// there (FUN_1427e3da0).
    fn cell(&self, x: f64, z: f64) -> Option<((i32, i32), i32, i32)> {
        let t = ((x / self.quad).floor() as i32, (z / self.quad).floor() as i32);
        if !self.tiles.contains_key(&t) {
            return None;
        }
        let at = |p: f64, q: i32| -> i32 {
            let lo = (q as f64 + 0.5) * self.quad - self.quad * 0.5;
            (((p - lo) / self.quad * self.n as f64) as i32).clamp(0, self.n - 1)
        };
        Some((t, at(x, t.0), at(z, t.1)))
    }

    /// A car is here: the pages `r` round it (128 m each) are read by a thread,
    /// the nearest first. Cheap to call at every step: it asks once a page.
    pub fn ahead(&self, x: f32, z: f32, r: u8) {
        let (x, z) = (x as f64, z as f64);
        let Some((t, i, k)) = self.cell(x, z) else { return };
        let Some(a) = self.tiles.get(&t).and_then(|q| q.around.get(self.page_of(i, k))) else { return };
        if a.load(Relaxed) < r && a.fetch_max(r, Relaxed) < r {
            let _ = self.asks.send((x, z, r as i32));
        }
    }

    /// The splat material under (x, z), if a quadrant covers it.
    pub fn material(&self, x: f32, z: f32) -> Option<usize> {
        let (t, i, k) = self.cell(x as f64, z as f64)?;
        self.mat_at(self.tiles.get(&t)?, i, k)
    }

    fn mat_at(&self, q: &Pages, i: i32, k: i32) -> Option<usize> {
        let m = self.texel(q, i, k)?.mat as usize;
        (m < self.mats.len()).then_some(m)
    }

    /// The heightfield's height at (x, z).
    pub fn height(&self, x: f32, z: f32) -> Option<f32> {
        self.ground(x, z).map(|g| g.0)
    }

    /// The heightfield at (x, z): height, normal, splat material - ODE's
    /// dHeightfield over the quadrant's samples (width / (n - 1) apart, two
    /// triangles a cell split from (i + 1, k) to (i, k + 1), dxHeightfield's
    /// GetHeight), holes 100 m down (FUN_141927930); the material as the
    /// game's surface lookup takes it (`material`).
    pub fn ground(&self, x: f32, z: f32) -> Option<(f32, glam::Vec3, usize)> {
        let t = ((x as f64 / self.quad).floor() as i32, (z as f64 / self.quad).floor() as i32);
        let q = self.tiles.get(&t)?;
        let step = self.quad / (self.n - 1) as f64;
        let fx = (x as f64 - t.0 as f64 * self.quad) / step;
        let fz = (z as f64 - t.1 as f64 * self.quad) / step;
        let (i, k) = ((fx.floor() as i32).clamp(0, self.n - 2), (fz.floor() as i32).clamp(0, self.n - 2));
        let (dx, dz) = ((fx - i as f64) as f32, (fz - k as f64) as f32);
        let h = |a: i32, b: i32| -> Option<f32> {
            let t = self.texel(q, a, b)?;
            Some(t.height - if t.hole { 100.0 } else { 0.0 })
        };
        let (h00, h10, h01, h11) = (h(i, k)?, h(i + 1, k)?, h(i, k + 1)?, h(i + 1, k + 1)?);
        let s = step as f32;
        let (y, n) = if dx + dz < 1.0 {
            (h00 + (h10 - h00) * dx + (h01 - h00) * dz, glam::Vec3::new(-(h10 - h00) / s, 1.0, -(h01 - h00) / s))
        } else {
            (h11 + (h01 - h11) * (1.0 - dx) + (h10 - h11) * (1.0 - dz), glam::Vec3::new((h01 - h11) / s, 1.0, (h10 - h11) / s))
        };
        let (_, mi, mk) = self.cell(x as f64, z as f64)?;
        Some((y, n.normalize(), self.mat_at(q, mi, mk)?))
    }
}

/// Where a place's page is (`TerrainSplat`'s numbers).
#[derive(Clone, Copy)]
struct Lookup {
    quad: f64,
    n: i32,
    border: i32,
    cols: i32,
}

impl Lookup {
    fn page(&self, x: f64, z: f64) -> ((i32, i32), usize) {
        let of = |p: f64| -> (i32, i32) {
            let t = (p / self.quad).floor();
            (t as i32, (((p / self.quad - t) * self.n as f64) as i32).clamp(0, self.n - 1))
        };
        let ((tx, i), (tz, k)) = (of(x), of(z));
        ((tx, tz), ((self.border + k) / TILE * self.cols + (self.border + i) / TILE) as usize)
    }

    /// The pages within `r` pages of (x, z), the nearest first. (Looked for
    /// every half page: a quadrant's first and last ones are half its border.)
    fn round(&self, x: f64, z: f64, r: i32) -> Vec<((i32, i32), usize)> {
        let half = self.quad / self.n as f64 * TILE as f64 * 0.5;
        let mut seen = std::collections::HashSet::new();
        let mut out = Vec::new();
        for d in 0..=2 * r {
            for dz in -d..=d {
                for dx in (-d..=d).step_by(if dz.abs() == d { 1 } else { 2 * d.max(1) as usize }) {
                    let e = self.page(x + dx as f64 * half, z + dz as f64 * half);
                    if seen.insert(e) {
                        out.push(e);
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pages_around_a_car() {
        // 2048 m, 2048 samples and a border of 64: 17 pages a side
        let l = Lookup { quad: 2048.0, n: 2048, border: 64, cols: 17 };
        let at = |t: (i32, i32), x: i32, y: i32| (t, (y * 17 + x) as usize);
        // sample (960, 576) of quadrant (3, -1): page 8, 5
        let (x, z) = (3.0 * 2048.0 + 960.5, -2048.0 + 576.5);
        assert_eq!(l.page(x, z), at((3, -1), 8, 5));
        let v = l.round(x, z, 1);
        assert_eq!(v[0], at((3, -1), 8, 5));
        assert!([7, 8, 9].iter().all(|&a| [4, 5, 6].iter().all(|&b| v.contains(&at((3, -1), a, b)))), "{v:?}");
        assert!(l.round(x, z, 3).len() >= 49);
        // near its last sample: the next quadrant's first pages
        let v = l.round(4.0 * 2048.0 - 10.0, z, 1);
        assert!(v.contains(&at((4, -1), 0, 5)) && v.contains(&at((4, -1), 1, 5)) && v.contains(&at((3, -1), 15, 5)), "{v:?}");
        let v = l.round(5.0, 5.0, 1);
        assert!(v.contains(&at((-1, 0), 15, 1)) && v.contains(&at((-1, 0), 16, 0)) && v.contains(&at((0, -1), 1, 16)), "{v:?}");
    }

    #[test]
    fn texel_fields() {
        // height 300.5 m (19232 / 64), material 13, hole
        let t = decode(19232 | 13 << 16 | 1 << 24 | 1 << 25);
        assert_eq!(t, Texel { height: 300.5, mat: 13, hole: true });
        assert_eq!(decode(0xffff).height, 1023.984375);
    }
}
