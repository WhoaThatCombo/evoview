//! `--lapsim <track> --car <id> [--layout <l>]`: an ideal lap time from the
//! car's own physics data, quasi-steady-state.
//!
//! Every metre of the racing line gets a cornering limit (lateral grip of all
//! four tyres, with the aero load, against v^2 x curvature), then a forward
//! pass (engine force through the best gear, capped by rear traction on the
//! friction circle, minus drag, rolling resistance and the slope) and a
//! backward pass (braking on all four tyres, plus drag and the slope). Two
//! laps are run so the line's start speed is the flying one.
//!
//! From the game's data: mass, CG split, wheelbase, the torque curve (+
//! turbos, the engine map's power multiplier), gears, final drive, the tyre
//! radius, each axle's tyre model (Dy0 / Dx0 at Fz0 with load sensitivity),
//! every wing (.wing: chord x span, AOA lift / drag curves at the setup's
//! wing angles, ground-height multipliers at the setup's ride heights, gains)
//! and the layout's racing line with its elevation.
//!
//! Verified against the game's code (Ghidra, ksTyreModel / the Car aero):
//! * tyre peak friction mu(Fz) = K Fz^ls / Fz with K = D0 Fz0 / Fz0^ls
//!   (carphys::TyreModel), Dx0 = 0 -> 1.2 Dy0;
//! * wing force 0.5 rho v^2 x chord span x CL(angle) x cl_gain x GH(height);
//! * body maps: every DownForceData point gives 0.5 map(X = rear h, Y =
//!   front h) (+ 0.5 x the angle terms, unset on the GT3s), front pair on
//!   the front map, rear pair on the rear one - per axle the map value
//!   itself, in m^2 (map_at: the axis order).
//!
//! ⚠ Not the game's simulation: no tyre temperature / pressure, no transient
//! slip, no lateral load transfer beyond a flat 5 %, no shift time, banking
//! is not added to the grip, the driver is perfect. The number is what this
//! data allows, i.e. a lower bound.

use crate::carphys::{read_curve, Physics};
use crate::proto::{fields, text};
use glam::Vec3;

struct Wing {
    name: String,
    /// lift (downforce) and drag per (m/s)^2, at the setup's angle and height
    k_l: f32,
    k_d: f32,
    /// share of this wing's load on the front axle
    front: f32,
    /// damage_CL / damage_CD per zone (front, rear, left, right)
    cl_dmg: [f32; 4],
    cd_dmg: [f32; 4],
    /// lift and drag with the DRS open (a DRSData wing connection)
    drs: Option<(f32, f32)>,
    /// its ground-height curves, for the live height (rigcar)
    gh: Option<GhWing>,
}

/// A wing with ground-height multipliers (WingData lutGH_CL_mult f9 /
/// lutGH_CD_mult f10). The game reads them at the wing's own height each
/// step: the aero step (FUN_1422da640, 20260907) hands every wing the
/// height of its position (f6, body frame) over the tyre contact planes
/// (FUN_142403910, metres, no water term) into the wing step FUN_1423c1f10
/// (wing+0x2b4), and the lift FUN_1423c14e0 / drag FUN_1423c1890 multiply by
/// the curves there. `wings()` reads them at the setup's ride height.
#[derive(Clone, Debug)]
pub struct GhWing {
    /// CG-relative body-frame position, m
    pub pos: Vec3,
    /// share of its load on the front axle
    front: f32,
    /// lift and drag per (m/s)^2 before the curves, at the setup's angle
    l0: f32,
    d0: f32,
    g_l: Vec<(f32, f32)>,
    g_d: Vec<(f32, f32)>,
    /// the height `wings()` read the curves at, m
    h0: f32,
}

impl GhWing {
    /// (front lift, rear lift, drag) per (m/s)^2 to ADD to the static
    /// figures with the wing at height h (m)
    pub fn delta(&self, h: f32) -> [f32; 3] {
        let d = |c: &[(f32, f32)], k: f32| if c.is_empty() { 0.0 } else { k * (lut(c, h) - lut(c, self.h0)) };
        let l = d(&self.g_l, self.l0);
        [l * self.front, l * (1.0 - self.front), d(&self.g_d, self.d0)]
    }
}

/// Math.proto Surface3dData: 1 sizeX, 2 sizeY, 3/4 min/max X, 5/6 min/max
/// Y, 7 values (X fastest). Bilinear, clamped at the edges.
#[derive(Clone, Debug)]
struct Surface {
    nx: usize,
    ny: usize,
    x: [f32; 2],
    y: [f32; 2],
    v: Vec<f32>,
}

impl Surface {
    fn read(d: &[u8]) -> Option<Surface> {
        let mut s = Surface { nx: 0, ny: 0, x: [0.0; 2], y: [0.0; 2], v: Vec::new() };
        fields(d, 0, d.len(), |f, v| match f {
            1 => s.nx = v.f32().max(0.0) as usize,
            2 => s.ny = v.f32().max(0.0) as usize,
            3 => s.x[0] = v.f32(),
            4 => s.x[1] = v.f32(),
            5 => s.y[0] = v.f32(),
            6 => s.y[1] = v.f32(),
            7 => if let Some((a, b)) = v.range() {
                s.v = d[a..b].chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
            },
            _ => {}
        });
        (s.nx >= 2 && s.ny >= 2 && s.v.len() >= s.nx * s.ny).then_some(s)
    }

    fn at(&self, x: f32, y: f32) -> f32 {
        let fx = ((x - self.x[0]) / (self.x[1] - self.x[0]).max(1e-6)).clamp(0.0, 1.0) * (self.nx - 1) as f32;
        let fy = ((y - self.y[0]) / (self.y[1] - self.y[0]).max(1e-6)).clamp(0.0, 1.0) * (self.ny - 1) as f32;
        let (i, j) = ((fx as usize).min(self.nx - 2), (fy as usize).min(self.ny - 2));
        let (tx, ty) = (fx - i as f32, fy - j as f32);
        let g = |a: usize, b: usize| self.v[b * self.nx + a];
        let lo = g(i, j) + (g(i + 1, j) - g(i, j)) * tx;
        let hi = g(i, j + 1) + (g(i + 1, j + 1) - g(i, j + 1)) * tx;
        lo + (hi - lo) * ty
    }
}

/// A body map at (front, rear) ride height, mm. The game reads X = the
/// REAR height, Y = the front: a point's map lookup (FUN_1423f8c50 lift /
/// FUN_1423f89e0 drag, 20260907; FUN_14268ac20 20261209) passes (partner
/// height, own height) for the front pair and (own, partner) for the rear
/// pair into the bilinear Surface3d lookup FUN_14287d370 (X = its first
/// argument, along sizeX), with each point coupled to the other axle's
/// (0-2, 1-3, FUN_1422d8a30 "wrong coupling index for df"). The data agrees:
/// every GT front_lift map rises with X and falls fast with Y (M4 GT3
/// frontczmap 1.37 -> 0.20 over Y 35 -> 85 mm), the rear_lift map the other
/// way round. EVOVIEW_AERO_MAP_AXES=old: X = front, as before.
fn map_at(s: &Surface, fh: f32, rh: f32) -> f32 {
    static OLD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *OLD.get_or_init(|| crate::envc::var("EVOVIEW_AERO_MAP_AXES").is_ok_and(|v| v == "old")) {
        s.at(fh, rh)
    } else {
        s.at(rh, fh)
    }
}

fn lut(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 1.0;
    }
    if x <= c[0].0 {
        return c[0].1;
    }
    for w in c.windows(2) {
        if x <= w[1].0 {
            let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
            return w[0].1 + (w[1].1 - w[0].1) * t;
        }
    }
    c[c.len() - 1].1
}

fn sub_range(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, a, b, |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

fn f32_at(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut hit = None;
    fields(d, a, b, |f, v| {
        if f == want {
            hit = Some(v.f32());
        }
    });
    hit
}

/// (front wing angle, rear wing angle, front ride height m, rear ride height m)
/// from the setup the car loaded with (stock, or the player's: carphys)
fn setup(vfs: &mut crate::load::Vfs, p: &Physics) -> (Option<f32>, Option<f32>, f32, f32) {
    if !p.setup_source.is_empty() {
        let out = (p.wing[0], p.wing[1], p.ride_h[0].unwrap_or(0.05), p.ride_h[1].unwrap_or(0.05));
        let src = if p.user_setup.is_empty() { &p.setup_source } else { &p.user_setup };
        println!("lapsim: setup {src}: wings {:?} / {:?} deg, ride {:.0} / {:.0} mm", out.0, out.1, out.2 * 1e3, out.3 * 1e3);
        return out;
    }
    // CarData f19 stock_setup, else any dry setup in data/
    let cd = vfs.read(&p.source);
    let mut stock = String::new();
    fields(&cd, 0, cd.len(), |f, v| {
        if let (19, Some(r)) = (f, v.range()) {
            stock = text(&cd, r);
        }
    });
    let mut keys = vfs.list_rec("data", "carsetup");
    keys.retain(|k| !k.contains("wet"));
    let found = (!stock.is_empty()).then(|| vfs.find(&stock, None)).flatten();
    let Some(k) = found.or_else(|| keys.first().cloned()) else { return (None, None, 0.05, 0.05) };
    let d = vfs.read(&k);
    let mut out = (None, None, 0.05, 0.05);
    fields(&d, 0, d.len(), |f, v| {
        let (6, Some((a, b))) = (f, v.range()) else { return };
        out.0 = f32_at(&d, a, b, 4);
        out.1 = f32_at(&d, a, b, 5);
        if let Some(h) = f32_at(&d, a, b, 2) {
            out.2 = h / 1000.0;
        }
        if let Some(h) = f32_at(&d, a, b, 3) {
            out.3 = h / 1000.0;
        }
    });
    println!("lapsim: setup {k}: wings {:?} / {:?} deg, ride {:.0} / {:.0} mm", out.0, out.1, out.2 * 1e3, out.3 * 1e3);
    out
}

/// The car's aero as (front lift, rear lift, drag) per (m/s)^2, N, at the
/// stock setup: every wing plus the body maps (what `--lapsim` uses).
pub fn aero(vfs: &mut crate::load::Vfs, p: &Physics) -> [f32; 3] {
    aero_full(vfs, p).0
}

/// `aero()` and each wing's share of it with its damage table (src/damage.rs)
pub fn aero_full(vfs: &mut crate::load::Vfs, p: &Physics) -> ([f32; 3], Vec<crate::damage::WingDamage>, Option<[f32; 3]>) {
    let mut k = [0.0f32; 3];
    let mut dmg = Vec::new();
    let mut drs: Option<[f32; 3]> = None;
    for w in wings(vfs, p, false) {
        let lift = [w.k_l * w.front, w.k_l * (1.0 - w.front)];
        if let Some((l, d)) = w.drs {
            let o = drs.get_or_insert([0.0; 3]);
            o[0] += (l - w.k_l) * w.front;
            o[1] += (l - w.k_l) * (1.0 - w.front);
            o[2] += d - w.k_d;
        }
        k[0] += lift[0];
        k[1] += lift[1];
        k[2] += w.k_d;
        if w.cl_dmg.iter().chain(w.cd_dmg.iter()).any(|&x| x != 0.0) {
            dmg.push(crate::damage::WingDamage { lift, drag: w.k_d, cl: w.cl_dmg, cd: w.cd_dmg });
        }
    }
    (k, dmg, drs)
}

/// The body aero maps (GT cars) for a ride-height-live lookup: the game
/// samples AeroData front_lift / rear_lift / drag at every DownForceData
/// point's CURRENT height each step, not at the setup's static ride
/// heights (aero step FUN_1422da640 20260907 / FUN_14253c350 20261209;
/// rigcar::live_aero has the heights). Per point lift 0.5 x map(rear h,
/// front h) x cl_gain (FUN_1423f8c50), drag 0.25 x the drag map. `aero()`
/// keeps the static figures; this gives the change from them.
#[derive(Clone, Debug)]
pub struct AeroMaps {
    maps: [Option<Surface>; 3],
    /// 1/2 rho
    q: f32,
    /// share of the front / rear map's load on the front axle
    sf: f32,
    sr: f32,
    /// the setup's ride heights, mm (where `aero()` sampled the maps)
    pub h0: [f32; 2],
    /// each DownForceData point's position (f1), CG-relative body frame
    /// (x across, y up, z forward), m - in data order: the front map's
    /// pair, then the rear's
    pub pts: Vec<Vec3>,
    /// the wings with ground-height curves
    pub wings: Vec<GhWing>,
    /// each point's DownForceData (cl_gain f2, cd_gain f3, yaw_gain f4), in
    /// `pts` order (point_gains)
    pub gains: Vec<[f32; 3]>,
}

impl AeroMaps {
    /// (front lift, rear lift, drag) per (m/s)^2 to ADD to the static
    /// figures with the ride at (front, rear) mm
    /// `yaw_deg` is each point's yaw angle (FUN_1423f8f40's atan(x / z) of
    /// the point's body-frame velocity, degrees; 0 = straight ahead), in
    /// `pts` order. Per point the game's lift is 0.5 x map x yaw factor x
    /// cl_gain (FUN_1423f8c50) and its drag 0.25 x map x cd_gain
    /// (FUN_1423f89e0), so a map's figure is its points' gain sum; the
    /// static figures (`aero()`) carry the gains at zero yaw.
    pub fn delta(&self, fh: f32, rh: f32, yaw_deg: &[f32]) -> [f32; 3] {
        let n = self.gains.len();
        let nf = n.min(2);
        let g = |r: std::ops::Range<usize>, k: usize, w: f32, live: bool| -> f32 {
            if n == 0 {
                return 1.0;
            }
            r.map(|i| self.gains[i][k] * if live { yaw_factor(self.gains[i][2], yaw_deg.get(i).copied().unwrap_or(0.0)) } else { 1.0 }).sum::<f32>() * w
        };
        let d = |j: usize, live: f32, stat: f32| {
            self.maps[j].as_ref().map_or(0.0, |s| map_at(s, fh, rh) * live - map_at(s, self.h0[0], self.h0[1]) * stat) * self.q
        };
        let f = d(0, g(0..nf, 0, 0.5, true), g(0..nf, 0, 0.5, false));
        let r = d(1, g(nf..n, 0, 0.5, true), g(nf..n, 0, 0.5, false));
        let gd = g(0..n, 1, 0.25, false);
        let c = d(2, gd, gd);
        [f * self.sf + r * self.sr, f * (1.0 - self.sf) + r * (1.0 - self.sr), c]
    }
}

/// The lift's yaw factor (FUN_1423f8c50 20260907 / FUN_14268ac20
/// 20261209, the same in both): with a yaw_gain, max(0, min(1, 1 + sin(|yaw|
/// in degrees x 0.017453) x yaw_gain)) - only ever lowers the lift (the
/// data's gains are all negative).
pub fn yaw_factor(yaw_gain: f32, yaw_deg: f32) -> f32 {
    if yaw_gain == 0.0 {
        return 1.0;
    }
    (1.0 + (yaw_deg.abs() * 0.017453).sin() * yaw_gain).min(1.0).max(0.0)
}

/// EVOVIEW_AERO_GAIN_OLD=1: the body maps without the DownForceData
/// cl_gain / cd_gain / yaw_gain (every point at 1, no yaw term), as before
pub fn aero_gain_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AERO_GAIN_OLD").is_ok_and(|v| v != "0"))
}

/// A DownForceData's (cl_gain f2, cd_gain f3, yaw_gain f4). The point
/// keeps them at +0x24 / +0x28 / +0x2c; each step FUN_1423f8f40 copies
/// cl_gain to the live +0xd0 and yaw_gain to +0xcc (which the downforce
/// controllers' modes 3-6 then change, FUN_1423f91d0; not ported), and the
/// lift / drag read +0xd0 / +0xcc / +0x28. An unset gain is 1 (yaw 0).
fn point_gains(b: &[u8], c: usize, e: usize) -> [f32; 3] {
    if aero_gain_old() {
        return [1.0, 1.0, 0.0];
    }
    [f32_at(b, c, e, 2).unwrap_or(1.0), f32_at(b, c, e, 3).unwrap_or(1.0), f32_at(b, c, e, 4).unwrap_or(0.0)]
}

pub fn aero_maps(vfs: &mut crate::load::Vfs, p: &Physics) -> Option<AeroMaps> {
    const RHO: f32 = 1.22;
    let (_, _, fh, rh) = setup(vfs, p);
    let to_rear = p.wheelbase * p.cg_front;
    let cd_bytes = vfs.read(&p.source);
    let mut paths: [String; 3] = Default::default();
    let mut points: Vec<f32> = Vec::new();
    let mut pts: Vec<Vec3> = Vec::new();
    let mut gains: Vec<[f32; 3]> = Vec::new();
    fields(&cd_bytes, 0, cd_bytes.len(), |f, v| {
        let (12, Some((a, b))) = (f, v.range()) else { return };
        fields(&cd_bytes, a, b, |g, x| match (g, x.range()) {
            (5, Some((c, e))) => {
                gains.push(point_gains(&cd_bytes, c, e));
                let pos = sub_range(&cd_bytes, c, e, 1);
                let at = |k: u32| pos.and_then(|(i, j)| f32_at(&cd_bytes, i, j, k));
                points.push(at(3).unwrap_or(f32::NAN));
                pts.push(Vec3::new(at(1).unwrap_or(0.0), at(2).unwrap_or(0.0), at(3).unwrap_or(0.0)));
            }
            (7, Some(r)) => paths[0] = text(&cd_bytes, r),
            (8, Some(r)) => paths[1] = text(&cd_bytes, r),
            (9, Some(r)) => paths[2] = text(&cd_bytes, r),
            _ => {}
        });
    });
    let mut maps: [Option<Surface>; 3] = Default::default();
    for (j, path) in paths.iter().enumerate() {
        if path.is_empty() {
            continue;
        }
        let Some(k) = vfs.find(path, None) else { continue };
        maps[j] = Surface::read(&vfs.read(&k));
    }
    let gh: Vec<GhWing> = wings(vfs, p, true).into_iter().filter_map(|w| w.gh).collect();
    if maps.iter().all(|m| m.is_none()) && gh.is_empty() {
        return None;
    }
    let share = |pts: &[f32], axle: f32| -> f32 {
        let pts: Vec<_> = pts.iter().filter(|z| z.is_finite()).collect();
        if pts.is_empty() {
            return axle;
        }
        let z = pts.iter().copied().sum::<f32>() / pts.len() as f32;
        ((z + to_rear) / p.wheelbase.max(0.5)).clamp(-0.5, 1.5)
    };
    let (pf, pr) = points.split_at(points.len().min(2));
    Some(AeroMaps { maps, q: 0.5 * RHO, sf: share(pf, 1.0), sr: share(pr, 0.0), h0: [fh * 1000.0, rh * 1000.0], pts, wings: gh, gains })
}

fn wings(vfs: &mut crate::load::Vfs, p: &Physics, quiet: bool) -> Vec<Wing> {
    const RHO: f32 = 1.22;
    let (fa, ra, fh, rh) = setup(vfs, p);
    let mut out = Vec::new();
    let mut curve = |vfs: &mut crate::load::Vfs, path: &str| -> Vec<(f32, f32)> {
        if path.is_empty() {
            return Vec::new();
        }
        vfs.find(path, None).map(|k| read_curve(&vfs.read(&k))).unwrap_or_default()
    };
    // CG -> rear axle distance: the front carries cg_front of the weight
    let to_rear = p.wheelbase * p.cg_front;
    // the wings: data/*.wing (F2004), or CarData.aero's inline wings (f3,
    // GT cars - their wings_path f10 lists the same ones again)
    let mut blobs: Vec<Vec<u8>> = vfs.list("data", "wing").iter().map(|k| vfs.read(k)).collect();
    let had_files = !blobs.is_empty();
    let cd_bytes = vfs.read(&p.source);
    let mut maps: [String; 3] = Default::default();
    // DownForceData f1 position (z) and f2 cl_gain, in order: the first two
    // are the front map's points, the rest the rear's
    let mut points: Vec<(f32, f32)> = Vec::new();
    let mut cd_gains: Vec<f32> = Vec::new();
    // DownForceData f6 damage_CL / f7 damage_CD, per point
    let mut point_dmg: Vec<([f32; 4], [f32; 4])> = Vec::new();
    fields(&cd_bytes, 0, cd_bytes.len(), |f, v| {
        let (12, Some((a, b))) = (f, v.range()) else { return };
        fields(&cd_bytes, a, b, |g, x| match (g, x.range()) {
            (3, Some((c, e))) if !had_files => blobs.push(cd_bytes[c..e].to_vec()),
            (5, Some((c, e))) => {
                let z = sub_range(&cd_bytes, c, e, 1).and_then(|(i, j)| f32_at(&cd_bytes, i, j, 3)).unwrap_or(f32::NAN);
                let gain = point_gains(&cd_bytes, c, e);
                points.push((z, gain[0]));
                cd_gains.push(gain[1]);
                let (mut cl, mut cd) = (Vec::new(), Vec::new());
                fields(&cd_bytes, c, e, |g, x| match g {
                    6 => crate::damage::push_floats(x, &cd_bytes, &mut cl),
                    7 => crate::damage::push_floats(x, &cd_bytes, &mut cd),
                    _ => {}
                });
                point_dmg.push((crate::damage::zone4(&cl), crate::damage::zone4(&cd)));
                if crate::envc::var_os("EVOVIEW_AERO_DUMP").is_some() {
                    let mut s = String::new();
                    fields(&cd_bytes, c, e, |f, v| if f != 1 && f != 9 { s += &format!(" f{f}={}", v.f32()) });
                    println!("AERODUMP downforce point z {z}:{s}");
                }
            }
            (7, Some(r)) => maps[0] = text(&cd_bytes, r),
            (8, Some(r)) => maps[1] = text(&cd_bytes, r),
            (9, Some(r)) => maps[2] = text(&cd_bytes, r),
            _ => {}
        });
    });
    // Body aero (GT cars): front lift, rear lift and drag maps over (front,
    // rear) ride height in mm, in m^2 per axle (F = 1/2 rho v^2 map): the
    // game sums 0.5 x map over the axle's two DownForceData points.
    let mut body = [0.0f32; 3];
    for (j, path) in maps.iter().enumerate() {
        if path.is_empty() {
            continue;
        }
        let Some(k) = vfs.find(path, None) else { continue };
        if let Some(s) = Surface::read(&vfs.read(&k)) {
            body[j] = map_at(&s, fh * 1000.0, rh * 1000.0);
            if crate::envc::var_os("EVOVIEW_AERO_DUMP").is_some() {
                println!("AERODUMP map {j} {path}: X {:?} Y {:?} ({}x{})", s.x, s.y, s.nx, s.ny);
                for rhm in [30.0f32, 45.0, 55.0, 65.0, 80.0] {
                    let row: Vec<String> = [25.0f32, 35.0, 45.0, 55.0, 65.0].iter().map(|f| format!("{:.3}", map_at(&s, *f, rhm))).collect();
                    println!("AERODUMP   rear {rhm:.0} mm: front 25/35/45/55/65 mm -> {}", row.join(" "));
                }
            }
        }
    }
    if body.iter().any(|&b| b != 0.0) {
        if !quiet {
            println!("lapsim: body maps at {:.0} / {:.0} mm: front lift {:.3}, rear lift {:.3}, drag {:.3} m^2",
                     fh * 1e3, rh * 1e3, body[0], body[1], body[2]);
        }
        let q = 0.5 * RHO;
        // where each map acts: its points' mean position (CG-relative z),
        // as a share of the front axle - the axle line when there are none
        let share = |pts: &[(f32, f32)], axle: f32| -> f32 {
            let pts: Vec<_> = pts.iter().filter(|p| p.0.is_finite()).collect();
            if pts.is_empty() {
                return axle;
            }
            let z = pts.iter().map(|p| p.0).sum::<f32>() / pts.len() as f32;
            ((z + to_rear) / p.wheelbase.max(0.5)).clamp(-0.5, 1.5)
        };
        let (pf, pr) = points.split_at(points.len().min(2));
        let (sf, sr) = (share(pf, 1.0), share(pr, 0.0));
        if !quiet { println!("lapsim: downforce points {points:?}: front map at {:.0}% front, rear map at {:.0}% front", sf * 100.0, sr * 100.0) };
        // each map's damage table: the strongest of its points'
        let pd = |r: std::ops::Range<usize>| {
            let mut o = ([0.0f32; 4], [0.0f32; 4]);
            for (cl, cd) in point_dmg.get(r).unwrap_or(&[]) {
                for z in 0..4 {
                    o.0[z] = o.0[z].max(cl[z]);
                    o.1[z] = o.1[z].max(cd[z]);
                }
            }
            o
        };
        let nf = point_dmg.len().min(2);
        let (fd, rd) = (pd(0..nf), pd(nf..point_dmg.len()));
        // the gains (point_gains; yaw 0 here): a map's lift is 0.5 x its
        // points' cl_gain sum, the drag 0.25 x every point's cd_gain
        let (gf, gr, gd) = if points.is_empty() {
            (1.0, 1.0, 1.0)
        } else {
            let s = |r: &[(f32, f32)]| 0.5 * r.iter().map(|p| p.1).sum::<f32>();
            (s(pf), s(pr), 0.25 * cd_gains.iter().sum::<f32>())
        };
        if !quiet && (gf, gr, gd) != (1.0, 1.0, 1.0) {
            println!("lapsim: body map gains (DownForceData cl_gain / cd_gain): front lift x{gf:.3}, rear lift x{gr:.3}, drag x{gd:.3}");
        }
        let body = [body[0] * gf, body[1] * gr, body[2] * gd];
        out.push(Wing { name: "BODY_MAP_F".into(), k_l: q * body[0], k_d: q * body[2], front: sf, cl_dmg: fd.0, cd_dmg: fd.1, drs: None, gh: None });
        out.push(Wing { name: "BODY_MAP_R".into(), k_l: q * body[1], k_d: 0.0, front: sr, cl_dmg: rd.0, cd_dmg: rd.1, drs: None, gh: None });
    }
    // CarData f14 DRSData: f3 wing connections {1 mode (0 scale the
    // angle by f2 effect, 1 set it to f3 angle), 4 connected_wing (1-based)}
    // (loader FUN_1423fa1d0, applied by FUN_1423fa6e0: wing+0x2c4 x angle,
    // or FUN_1423c1ef0's angle override)
    let mut drs_conn: Vec<(usize, u64, f32, f32)> = Vec::new();
    fields(&cd_bytes, 0, cd_bytes.len(), |f, v| {
        let (14, Some((a, b))) = (f, v.range()) else { return };
        fields(&cd_bytes, a, b, |g, x| {
            let (3, Some((c, e))) = (g, x.range()) else { return };
            let (mut mode, mut wing, mut effect, mut angle) = (0u64, 0usize, 0.0f32, 0.0f32);
            fields(&cd_bytes, c, e, |h, y| match (h, y) {
                (1, crate::proto::Val::Varint(m)) => mode = m,
                (2, y) => effect = y.f32(),
                (3, y) => angle = y.f32(),
                (4, crate::proto::Val::Varint(w)) => wing = w as usize,
                _ => {}
            });
            if wing > 0 {
                drs_conn.push((wing - 1, mode, effect, angle));
            }
        });
    });
    for (wing_ix, d) in blobs.into_iter().enumerate() {
        let (mut vertical, mut name) = (false, String::new());
        let (mut chord, mut span, mut cd_gain, mut cl_gain, mut angle) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        let (mut pos, mut cl, mut cd, mut ghl, mut ghd) = (Vec3::ZERO, String::new(), String::new(), String::new(), String::new());
        let (mut dcl, mut dcd) = (Vec::new(), Vec::new());
        fields(&d, 0, d.len(), |f, v| match f {
            1 => vertical = v.f32() != 0.0 || matches!(v, crate::proto::Val::Varint(1)),
            2 => name = text(&d, v.range().unwrap_or((0, 0))),
            3 => chord = v.f32(),
            4 => span = v.f32(),
            6 => if let Some((a, b)) = v.range() {
                pos = Vec3::new(f32_at(&d, a, b, 1).unwrap_or(0.0), f32_at(&d, a, b, 2).unwrap_or(0.0), f32_at(&d, a, b, 3).unwrap_or(0.0));
            },
            7 => cl = text(&d, v.range().unwrap_or((0, 0))),
            8 => cd = text(&d, v.range().unwrap_or((0, 0))),
            9 => ghl = text(&d, v.range().unwrap_or((0, 0))),
            10 => ghd = text(&d, v.range().unwrap_or((0, 0))),
            11 => cd_gain = v.f32(),
            12 => cl_gain = v.f32(),
            13 => angle = v.f32(),
            15 => crate::damage::push_floats(v, &d, &mut dcd),
            16 => crate::damage::push_floats(v, &d, &mut dcl),
            _ => {}
        });
        if vertical {
            continue;
        }
        let up = name.to_uppercase();
        let a = if up == "FRONT" { fa.unwrap_or(angle) } else if up == "REAR" { ra.unwrap_or(angle) } else { angle };
        let h = if up.starts_with("FRONT") || up.ends_with("_F") { fh } else { rh };
        let (c_l, c_d) = (curve(vfs, &cl), curve(vfs, &cd));
        let (g_l, g_d) = (curve(vfs, &ghl), curve(vfs, &ghd));
        let area = chord * span;
        let lift_at = |a: f32| 0.5 * RHO * area * lut(&c_l, a) * cl_gain * if g_l.is_empty() { 1.0 } else { lut(&g_l, h) };
        let drag_at = |a: f32| 0.5 * RHO * area * lut(&c_d, a) * cd_gain * if g_d.is_empty() { 1.0 } else { lut(&g_d, h) };
        let (lift, drag) = (lift_at(a), drag_at(a));
        let drs = drs_conn.iter().find(|c| c.0 == wing_ix).map(|&(_, mode, effect, angle)| {
            let ao = if mode == 1 { angle } else { a * effect };
            if !quiet {
                println!("lapsim: DRS on wing {name} ({}): {a:.1} -> {ao:.1} deg, downforce {:.1} -> {:.1} N, drag {:.1} -> {:.1} N at 100 km/h",
                         wing_ix + 1, lift * 771.6, lift_at(ao) * 771.6, drag * 771.6, drag_at(ao) * 771.6);
            }
            (lift_at(ao), drag_at(ao))
        });
        let front = ((pos.z + to_rear) / p.wheelbase.max(0.5)).clamp(-0.5, 1.5);
        let gh = (!g_l.is_empty() || !g_d.is_empty()).then(|| GhWing {
            pos,
            front,
            l0: 0.5 * RHO * area * lut(&c_l, a) * cl_gain,
            d0: 0.5 * RHO * area * lut(&c_d, a) * cd_gain,
            g_l: g_l.clone(),
            g_d: g_d.clone(),
            h0: h,
        });
        if !quiet {
        println!("lapsim: wing {name:12} {chord:.2} x {span:.2} m at {a:5.1} deg, h {:.0} mm: downforce {:6.1} N, drag {:5.1} N at 100 km/h, {:.0}% front",
                 h * 1e3, lift * 771.6, drag * 771.6, front * 100.0);
        }
        out.push(Wing { name, k_l: lift, k_d: drag, front, cl_dmg: crate::damage::zone4(&dcl), cd_dmg: crate::damage::zone4(&dcd), drs, gh });
    }
    out
}

/// `--aero-table <car ids...>`: each car's static aero at 200 km/h, N
/// (front downforce, rear downforce, drag; the stock setup's heights)
pub fn aero_table(pkg: &std::path::Path, base: Option<&std::path::Path>, cars: &[String]) {
    let v2 = (200.0f32 / 3.6).powi(2);
    for car in cars {
        let Ok(mut vfs) = crate::load::package_vfs(pkg, car, base) else { continue };
        let Some(p) = Physics::read(&mut vfs) else { continue };
        let k = aero(&mut vfs, &p);
        println!("AEROTABLE {car}: 200 km/h front {:.0} N rear {:.0} N drag {:.0} N (front {:.1}%)", k[0] * v2, k[1] * v2, k[2] * v2,
                 100.0 * k[0] / (k[0] + k[1]));
    }
}

pub fn run(pkg: &std::path::Path, base: Option<&std::path::Path>, track: &str, layout: Option<&str>, car: &str) {
    // [ac1 physics] an AC1 car: its physics + summed wings (src/ac1)
    let (p, w) = if crate::ac1::is_ac1(car) {
        match crate::ac1::cardata::load(pkg, car) {
            Ok((p, a, _)) => {
                let k_l = a[0] + a[1];
                let front = if k_l.abs() > 1e-6 { a[0] / k_l } else { 0.5 };
                (p, vec![Wing { name: "ac1 aero.ini".into(), k_l, k_d: a[2], front, cl_dmg: [0.0; 4], cd_dmg: [0.0; 4], drs: None, gh: None }])
            }
            Err(e) => {
                eprintln!("lapsim: {e}");
                return;
            }
        }
    } else {
    let mut vfs = match crate::load::package_vfs(pkg, car, base) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("lapsim: {e}");
            return;
        }
    };
    let Some(p) = Physics::read(&mut vfs) else {
        eprintln!("lapsim: no physics data for {car}");
        return;
    };
    let w = wings(&mut vfs, &p, false);
    (p, w)
    };
    if w.is_empty() {
        eprintln!("lapsim: ⚠ {car}: no aero data found - lap WITHOUT aero (no downforce, no drag)");
    }
    let (k_l, k_d): (f32, f32) = (w.iter().map(|x| x.k_l).sum(), w.iter().map(|x| x.k_d).sum());
    let k_lf: f32 = w.iter().map(|x| x.k_l * x.front).sum();
    let m = p.mass;
    let g = 9.81;
    let r = p.tyre_radius.unwrap_or(0.33);
    let (Some(tf), Some(tr)) = (p.tyres[0], p.tyres[1]) else {
        eprintln!("lapsim: {car} has no tyre model");
        return;
    };
    let cgf = p.cg_front;
    // ---- the line, every metre, smoothed ----
    let src = crate::trackdrive::racing_line_layout(pkg, track, layout);
    if src.len() < 16 {
        eprintln!("lapsim: no racing line for {track} {layout:?}");
        return;
    }
    let n0 = src.len();
    let mut acc0 = vec![0.0f32; n0 + 1];
    for i in 0..n0 {
        acc0[i + 1] = acc0[i] + (src[(i + 1) % n0] - src[i]).length();
    }
    let total = acc0[n0];
    let n = total.round() as usize;
    let ds = total / n as f32;
    let mut pts: Vec<Vec3> = (0..n).map(|j| {
        let s = j as f32 * ds;
        let i = acc0.partition_point(|&a| a <= s).saturating_sub(1).min(n0 - 1);
        let seg = (acc0[i + 1] - acc0[i]).max(1e-4);
        src[i].lerp(src[(i + 1) % n0], (s - acc0[i]) / seg)
    }).collect();
    for _ in 0..4 {
        let prev = pts.clone();
        for j in 0..n {
            let mut sum = Vec3::ZERO;
            for d in -3i32..=3 {
                sum += prev[(j as i32 + d).rem_euclid(n as i32) as usize];
            }
            pts[j] = sum / 7.0;
        }
    }
    let at = |j: i32| pts[j.rem_euclid(n as i32) as usize];
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z).normalize_or_zero();
    let curv: Vec<f32> = (0..n as i32).map(|j| {
        let (d0, d1) = (flat(at(j) - at(j - 6)), flat(at(j + 6) - at(j)));
        (d0.cross(d1).y.abs() / (6.0 * ds)).min(0.5)
    }).collect();
    let slope: Vec<f32> = (0..n as i32).map(|j| ((at(j + 5).y - at(j - 5).y) / (10.0 * ds)).clamp(-0.3, 0.3)).collect();

    // ---- the car ----
    let fz = |v: f32| {
        let df = k_l * v * v;
        let df_f = k_lf * v * v;
        ((m * g * cgf + df_f) * 0.5, (m * g * (1.0 - cgf) + df - df_f) * 0.5)
    };
    // lateral load transfer and the slip a real lap runs at: a flat 5 %
    let lat_max = |v: f32| {
        let (f, rr) = fz(v);
        0.95 * 2.0 * (tf.mu_y(f) * f + tr.mu_y(rr) * rr)
    };
    let eta = 0.92;
    let drive = |v: f32| -> f32 {
        let wheel_rpm = v / r * 60.0 / std::f32::consts::TAU;
        let mut best = 0.0f32;
        for &gr in &p.gears {
            let rpm = wheel_rpm * gr * p.final_drive;
            if rpm > p.limiter_rpm {
                continue;
            }
            let t = p.engine_torque(rpm.max(p.idle_rpm.max(1000.0)), 1.0).unwrap_or(0.0);
            best = best.max(t * gr * p.final_drive * eta / r);
        }
        best
    };
    let driven_all = matches!(p.traction, 2 | 3 | 4);
    let crr = 0.012;
    // cornering limit
    let vmax: Vec<f32> = curv.iter().map(|&k| {
        if k < 1e-5 {
            return 120.0;
        }
        let mut v = 60.0f32;
        for _ in 0..40 {
            v = (lat_max(v) / (m * k)).sqrt().min(120.0);
        }
        v
    }).collect();
    let mut v = vmax.clone();
    // forward: two laps round, so the start is the flying speed
    let mut cur = 20.0f32;
    for pass in 0..2 * n {
        let i = pass % n;
        cur = cur.min(vmax[i]);
        let ay = cur * cur * curv[i];
        let room = (1.0 - (ay / (lat_max(cur) / m)).powi(2)).max(0.0).sqrt();
        let (f, rr) = fz(cur);
        let trac = if driven_all { 2.0 * (tf.mu_x(f) * f + tr.mu_x(rr) * rr) } else { 2.0 * tr.mu_x(rr) * rr } * room;
        let a = (drive(cur).min(trac) - k_d * cur * cur - m * g * (slope[i] + crr)) / m;
        let next = (cur * cur + 2.0 * a * ds).max(1.0).sqrt();
        if pass >= n {
            v[i] = cur;
        }
        cur = next;
    }
    // backward: braking into each limit
    let mut cur = v[0];
    for pass in 0..2 * n {
        let i = (2 * n - 1 - pass) % n;
        let ay = cur * cur * curv[i];
        let room = (1.0 - (ay / (lat_max(cur) / m)).powi(2)).max(0.0).sqrt();
        let (f, rr) = fz(cur);
        let brake = 2.0 * (tf.mu_x(f) * f + tr.mu_x(rr) * rr) * room;
        let a = (brake + k_d * cur * cur + m * g * (slope[i] + crr)) / m;
        let prev = (cur * cur + 2.0 * a.max(0.0) * ds).sqrt();
        v[i] = v[i].min(prev);
        cur = v[i];
    }
    let mut t = 0.0f32;
    for i in 0..n {
        t += ds / ((v[i] + v[(i + 1) % n]) * 0.5).max(0.5);
    }
    let top = v.iter().cloned().fold(0.0, f32::max);
    let low = v.iter().cloned().fold(f32::MAX, f32::min);
    let pk = p.peak_torque().unwrap_or((0.0, 0.0));
    println!("lapsim: {car}: {m:.0} kg, {:.0}% front, {} gears x {:.2}, tyre r {r:.3} m, peak {:.0} N m @ {:.0}, limiter {:.0}",
             cgf * 100.0, p.gears.len(), p.final_drive, pk.1, pk.0, p.limiter_rpm);
    println!("lapsim: tyres F dy0 {:.2} dx0 {:.2} fz0 {:.0} / R dy0 {:.2} dx0 {:.2} fz0 {:.0}", tf.dy0, tf.dx0, tf.fz0, tr.dy0, tr.dx0, tr.fz0);
    println!("lapsim: aero at 200 km/h: downforce {:.0} N ({:.0}% front), drag {:.0} N", k_l * 3086.4, k_lf / k_l.max(1e-6) * 100.0, k_d * 3086.4);
    println!("lapsim: {track} {}: {:.0} m, ideal lap {}:{:06.3} ({:.1} km/h average), top {:.0} km/h, slowest {:.0} km/h",
             layout.unwrap_or("gp"), total, (t / 60.0).floor() as i32, t % 60.0, total / t * 3.6, top * 3.6, low * 3.6);
    if let Ok(dump) = crate::envc::var("EVOVIEW_LAPSIM_DUMP") {
        let mut s = String::from("s_m,x,z,y,curv,v_kmh\n");
        for i in 0..n {
            s += &format!("{:.0},{:.1},{:.1},{:.1},{:.5},{:.1}\n", i as f32 * ds, pts[i].x, pts[i].z, pts[i].y, curv[i], v[i] * 3.6);
        }
        let _ = std::fs::write(&dump, s);
    }
}
