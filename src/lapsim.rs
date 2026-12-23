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
    /// the live wing (rigcar: angle, height, pitch, yaw)
    gh: Option<LiveWing>,
}

/// A wing as the game steps it each physics step (WingData; wing object
/// 0x348 bytes, built by FUN_1423c0bf0 20260907 / FUN_14266a400 20261209).
/// The aero step (FUN_1422da770 20260907 / FUN_14253c350 20261209) first
/// runs the wing's controllers (FUN_1423c21c0 / FUN_14266b9e0, see
/// `WingCtrl`), then hands the wing step (FUN_1423c1f10 / FUN_14266b6f0)
/// the velocity of the wing's position (f6) in the body frame and its
/// height over the tyre contact planes (FUN_142403910, metres, no water).
/// The step takes pitch = atan(vy / vz) and yaw = atan(vx / vz) in degrees
/// (+0x298 / +0x2d0; nothing below |vz| 1 m/s) and:
///   drag (FUN_1423c14e0 / FUN_14266acf0) = 0.5 rho |v|^2 area x
///        lutAOA_CD(angle + pitch) x cd_gain x lutGH_CD_mult(h), along -v
///   lift (FUN_1423c1890 / FUN_14266b0a0) = 0.5 rho (vy^2 + vz^2) area x
///        lutAOA_CL(angle + pitch) x cl_gain x lutGH_CL_mult(h) x
///        max(0, min(1, 1 + sin(|yaw| deg) x yaw_gain)), normal to v
/// (angle = the live angle +0x2ac times the DRS factor +0x2c4; a fin -
/// AeroData f4 - reads yaw for pitch and gets no yaw term). `wings()` gives
/// the static figures at the setup's angle and ride height, straight
/// ahead; `delta` is the change from them.
#[derive(Clone, Debug, Default)]
pub struct LiveWing {
    pub name: String,
    /// CG-relative body-frame position, m
    pub pos: Vec3,
    /// share of its load on the front axle
    pub front: f32,
    /// 0.5 rho area cl_gain / cd_gain: lift and drag per (m/s)^2 per unit
    /// of the AOA curves
    pub kl: f32,
    pub kd: f32,
    pub c_l: Vec<(f32, f32)>,
    pub c_d: Vec<(f32, f32)>,
    pub g_l: Vec<(f32, f32)>,
    pub g_d: Vec<(f32, f32)>,
    /// the height `wings()` read the curves at, m
    pub h0: f32,
    /// the angle `wings()` used (the static figures), deg
    pub a0: f32,
    /// where the controllers start each step (+0x2b0, FUN_1423c21c0): the
    /// data angle (f13), or for the wing named "FRONT" / "REAR" the setup's
    /// angle - the 20261209 setup step (in FUN_1424759xx, the 'FRON' / 'REAR'
    /// compares at 0x1424759ce / 0x142475a16) writes it to both +0x2ac and
    /// +0x2b0; 20260907's (FUN_142231810) wrote +0x2ac only, which the
    /// controllers then overwrote from the data angle
    pub base: f32,
    /// WingData f14 yaw_gain (+0x250)
    pub yaw_gain: f32,
    /// WingData f17 wing_controllers (+0x2f8, 0xa0 bytes each)
    pub ctrls: Vec<WingCtrl>,
    /// a fin (AeroData f4; the wing object's +0x258, set by the aero init
    /// FUN_14253aec0 for the fins - WingData f1 is never read): its lift is
    /// sideways, its angle of attack the yaw, no yaw factor
    pub vertical: bool,
    /// chord x span (+0x254), cl_gain f12 (+0x240), cd_gain f11 (+0x244),
    /// drag_per_cool_transfer f20 (+0x248)
    pub area: f32,
    pub cl_gain: f32,
    pub cd_gain: f32,
    pub dpct: f32,
    /// has_fan f18 (+0x294) with its fan_speed f19 (+0x290): lift from the
    /// fan's speed instead of the car's, forces at a crawl too, none in reverse
    pub fan: Option<f32>,
    /// damage_CL f16 / damage_CD f15 (+0x260 / +0x278), kept only when
    /// both have four entries (FUN_14266a400)
    pub dmg: Option<([f32; 4], [f32; 4])>,
    /// its DRS connection: (mode, effect, angle) (FUN_14268c700: mode 0
    /// scales the angle by effect, mode 1 sets it to angle and stops the
    /// controllers)
    pub drs: Option<(u64, f32, f32)>,
}

/// FUN_14253aba0: the wheel whose brake cooling a wing's drag reads, from
/// its position: 2 when z >= 0 (so a front wing reads a rear wheel, as the
/// game has it), + 1 when x <= 0
pub fn wing_wheel(pos: Vec3) -> usize {
    (if pos.z >= 0.0 { 2 } else { 0 }) + if pos.x <= 0.0 { 1 } else { 0 }
}

/// FUN_142a2b2f0: the game's curve lookup; an empty curve reads 0 (lut()
/// reads 1, which the static figures keep)
pub fn lut0(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        0.0
    } else {
        lut(c, x)
    }
}

/// The damage share a coefficient loses / gains (FUN_14266b0a0,
/// FUN_14266acf0, FUN_14268ac20, FUN_14268a9b0): max(0, max over the four
/// zones (z / 300)^2 x 300 x table), at most 1
pub fn dmg_factor(zones: &[f32; 4], t: &[f32; 4]) -> f32 {
    let mut m = 0.0f32;
    for k in 0..4 {
        m = m.max((zones[k] / 300.0) * (zones[k] / 300.0) * 300.0 * t[k]);
    }
    m.min(1.0).max(0.0)
}

/// EVOVIEW_AERO_XC_OLD=1: evoview's aero before the aero cross-check
/// (src/aeroxc.rs): the static figures plus live changes, lift on the axle
/// lines and clamped at 0, data/*.wing files before the CarData's wings, no
/// fins, no lift ease, the wing controllers each substep
pub fn aero_xc_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AERO_XC_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_AERO_WING_FILES=1 (or EVOVIEW_AERO_XC_OLD=1): the wings from the
/// car's data/*.wing files when it has any, no fins (evoview's old source).
/// The game builds its wings from the CarData's AeroData f3 wings and f4
/// fins only (FUN_14253aec0); the .wing files are the editor's sources
/// (AeroData f10 wings_path lists those it copied in) and some are stale
/// (Renault 5 GT Turbo: FRONT / REAR files, only BODY in the car; Dallara
/// EXP: five files, no wings in the car; SF-25: an older diffuser and a
/// monkey seat)
pub fn wing_files_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| aero_xc_old() || crate::envc::var("EVOVIEW_AERO_WING_FILES").is_ok_and(|v| v != "0"))
}

/// WingControllerData {1 combinator_mode, 2 input, 3 filter, 4 up_limit,
/// 5 down_limit, 6 lut} (init FUN_1424b0760 20260907 / FUN_14277a140
/// 20261209; step FUN_1424b0a30 / FUN_14277a410, inputs FUN_1424b0440 /
/// FUN_142779e20). Each stage keeps a value (0 at start) and eases it toward
/// lut(input) by k = clamp((1 - filter) x 1.3333, 0, 1) a step (snaps when
/// within 0.001); the wing's angle starts at its data angle and each stage
/// adds (mode 1) or multiplies (mode 2) its value in (any other mode leaves
/// it), clamped to [down, up] after every stage (FUN_140970640, always:
/// down 0 when unset). Inputs: 1 brake, 2 gas, 3 lateral g, 4 longitudinal
/// g (body frame, from the velocity change, / 9.806), 5 steer (-1..1), 6
/// speed km/h, 7 / 8 rear-left / rear-right travel mm.
#[derive(Clone, Debug)]
pub struct WingCtrl {
    pub mode: u32,
    pub input: u32,
    pub k: f32,
    pub up: f32,
    pub down: f32,
    pub lut: Vec<(f32, f32)>,
}

/// What a car's aero comes as: (front lift, rear lift, drag) per (m/s)^2 at
/// rest, its live maps and wings, its wings' damage tables, the DRS's change
pub type AeroSet = ([f32; 3], Option<std::sync::Arc<AeroMaps>>, Vec<crate::damage::WingDamage>, Option<[f32; 3]>);

impl LiveWing {
    /// `kl` / `kd` from the area and the gains (a wing built outside)
    pub fn scale(&mut self) {
        (self.kl, self.kd) = (0.5 * 1.22 * self.area * self.cl_gain, 0.5 * 1.22 * self.area * self.cd_gain);
    }

    /// (downforce, drag) per (m/s)^2 at `angle` and the height at rest,
    /// straight ahead
    pub fn still(&self, angle: f32) -> (f32, f32) {
        let gh = |c: &[(f32, f32)]| lut(c, self.h0);
        (if self.vertical { 0.0 } else { self.kl * lut0(&self.c_l, angle) * gh(&self.g_l) }, self.kd * lut0(&self.c_d, angle) * gh(&self.g_d))
    }

    /// The angle its controllers settle at with these inputs (ctrl_angle)
    pub fn steady_angle(&self, inp: &[f32; 9]) -> f32 {
        let mut cur: Vec<f32> = self.ctrls.iter().map(|c| lut(&c.lut, inp.get(c.input as usize).copied().unwrap_or(0.0))).collect();
        self.ctrl_angle(&mut cur, inp)
    }

    /// whether the wing has ground-height curves (needs its live height)
    pub fn has_gh(&self) -> bool {
        !self.g_l.is_empty() || !self.g_d.is_empty()
    }

    /// (front lift, rear lift, drag) per (m/s)^2 to ADD to the static
    /// figures with the wing at height h (m), its curves read at `aoa`
    /// degrees, its lift times `yawf` (lapsim::yaw_factor)
    pub fn delta(&self, h: f32, aoa: f32, yawf: f32) -> [f32; 3] {
        let gh = |c: &[(f32, f32)], h: f32| if c.is_empty() { 1.0 } else { lut(c, h) };
        let l = self.kl * (lut(&self.c_l, aoa) * gh(&self.g_l, h) * yawf - lut(&self.c_l, self.a0) * gh(&self.g_l, self.h0));
        let d = self.kd * (lut(&self.c_d, aoa) * gh(&self.g_d, h) - lut(&self.c_d, self.a0) * gh(&self.g_d, self.h0));
        [l * self.front, l * (1.0 - self.front), d]
    }

    /// The wing's forces in the body frame, as the wing step FUN_14266b6f0
    /// gives them: (lift, drag), N. `vb` the body-frame velocity at the
    /// wing, `h` its height over the tyre contacts (m), `angle` its live
    /// angle (deg), `drs` the DRS factor (+0x2c4), `zones` the damage zones
    /// (front, rear, left, right), `rho` the air's density.
    ///   pitch / yaw = atan(vy / vz) / atan(vx / vz) deg; nothing at |vz| <= 1
    ///   AoA = drs x angle + (yaw for a fin, else pitch)
    ///   drag FUN_14266acf0 = 0.5 rho |v|^2 area CD(AoA) cd_gain (1 + dmg)
    ///        GH_CD(h) + cool x drag_per_cool_transfer, along -v
    ///   lift FUN_14266b0a0 = 0.5 rho (vy^2 or, a fin, vx^2 + vz^2) area
    ///        CL(AoA) cl_gain yaw factor (1 - dmg) GH_CL(h), along v x the
    ///        body's x (a fin: its y) times -1
    pub fn forces(&self, vb: Vec3, rho: f32, h: f32, angle: f32, drs: f32, zones: &[f32; 4], dmg_on: bool, cool: f32) -> (Vec3, Vec3) {
        let slow = vb.z.abs() <= 1.0;
        if if self.fan.is_some() { vb.z <= 0.0 } else { slow } {
            return (Vec3::ZERO, Vec3::ZERO);
        }
        let deg = |a: f32| if slow { 0.0 } else { ((a as f64 / vb.z as f64).atan() * 57.29578018188477) as f32 };
        let (pitch, yaw) = (deg(vb.y), deg(vb.x));
        let aoa = drs * angle + if self.vertical { yaw } else { pitch };
        let v2 = vb.length_squared();
        let vh = vb / v2.sqrt();
        let mut cd = lut0(&self.c_d, aoa) * self.cd_gain;
        let mut cl = lut0(&self.c_l, aoa) * self.cl_gain;
        if let (true, Some((dcl, dcd))) = (dmg_on, self.dmg.as_ref()) {
            cd *= dmg_factor(zones, dcd) + 1.0;
            cl *= 1.0 - dmg_factor(zones, dcl);
        }
        if !self.g_d.is_empty() {
            cd *= lut(&self.g_d, h);
        }
        if self.yaw_gain != 0.0 && !self.vertical {
            cl *= yaw_factor(self.yaw_gain, yaw);
        }
        if !self.g_l.is_empty() {
            cl *= lut(&self.g_l, h);
        }
        // (+ the cooling of the wheel FUN_14253aba0 picks x drag_per_cool_transfer)
        let drag = -vh * (0.5 * v2 * cd * rho * self.area + cool * self.dpct);
        let q = self.fan.map_or(if self.vertical { vb.x * vb.x } else { vb.y * vb.y } + vb.z * vb.z, |f| f * f);
        let dir = match (slow, self.vertical) {
            (true, true) => -Vec3::X,
            (true, false) => Vec3::Y,
            (false, true) => vh.cross(Vec3::Y),
            (false, false) => vh.cross(Vec3::X),
        };
        let lift = -dir * (0.5 * q * cl * rho * self.area);
        (lift, drag)
    }

    /// The wing's angle this step from its controllers (FUN_1423c21c0):
    /// `cur` is each stage's eased value, updated here; `inp` the inputs
    /// indexed by WingControllerData.Input
    pub fn ctrl_angle(&self, cur: &mut [f32], inp: &[f32; 9]) -> f32 {
        let mut acc = self.base;
        for (c, v) in self.ctrls.iter().zip(cur.iter_mut()) {
            let t = lut(&c.lut, inp.get(c.input as usize).copied().unwrap_or(0.0));
            let dv = t - *v;
            *v = if dv.abs() >= 0.001 { c.k.clamp(0.0, 1.0) * dv + *v } else { t };
            acc = match c.mode {
                1 => acc + *v,
                2 => acc * *v,
                _ => acc,
            };
            acc = if acc > c.up { c.up } else { acc.max(c.down) };
        }
        acc
    }
}

/// EVOVIEW_WING_LIVE=0: the wings at their static angle, no pitch / yaw
/// terms, no controllers (only the ground-height curves live), as before
pub fn wing_live() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_WING_LIVE").map_or(true, |v| v != "0"))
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

/// (front wing angle, rear wing angle, front ride height m, rear ride height m,
/// whether a setup was found) from the setup the car loaded with (stock, or
/// the player's: carphys)
fn setup(vfs: &mut crate::load::Vfs, p: &Physics) -> (Option<f32>, Option<f32>, f32, f32, bool) {
    if !p.setup_source.is_empty() {
        let out = (p.wing[0], p.wing[1], p.ride_h[0].unwrap_or(0.05), p.ride_h[1].unwrap_or(0.05), true);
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
    let Some(k) = found.or_else(|| keys.first().cloned()) else { return (None, None, 0.05, 0.05, false) };
    let d = vfs.read(&k);
    let mut out = (None, None, 0.05, 0.05, true);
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
    /// the live wings (EVOVIEW_WING_LIVE=0: only those with ground-height
    /// curves)
    pub wings: Vec<LiveWing>,
    /// each point's DownForceData (cl_gain f2, cd_gain f3, yaw_gain f4), in
    /// `pts` order (point_gains)
    pub gains: Vec<[f32; 3]>,
    /// each point's angle and cooling terms (point_terms), its angle (deg,
    /// point_angles) and its wheel's brake cooling (point_cool)
    pub terms: Vec<PointTerms>,
    pub angle: Vec<f32>,
    pub cool: Vec<f32>,
    /// each wheel's brake cooling (FL FR RL RR) for the wings' drag
    pub wcool: [f32; 4],
    /// the static drag's moment arm: sum over the drag sources of drag per
    /// (m/s)^2 x where it acts (CG-relative body frame, m). The game puts
    /// each DownForceData point's drag on the body at the point itself
    /// (FUN_1423f85b0 20260907 / FUN_14268a580 20261209: -v x 0.5 rho v^2
    /// x drag, body vt+0x130 / +0x158 add-relative-force-at-relative-
    /// position with the point's f1 position) and each wing's at the
    /// wing's position (FUN_1422da770 / FUN_14253c350); `drag_arm` /
    /// `aero()`'s drag is the point the total acts at.
    /// EVOVIEW_AERO_DRAG_CG=1: zero (all of it at the CG, as before)
    pub drag_m0: Vec3,
    /// each point's damage_CL f6 / damage_CD f7 (point +0x38 / +0x50),
    /// kept only when both have four entries (FUN_14253aec0)
    pub pdmg: Vec<Option<([f32; 4], [f32; 4])>>,
    /// whether the game runs the points at all: the aero init loads the
    /// three maps only when the car has a point, throws without one of
    /// them, and the aero step skips the points unless all three loaded
    pub body: bool,
    /// AC1's drs.ini [DEACTIVATION] LIMIT_G: the sideways g the DRS shuts at
    /// (0: none, as for EVO's cars, whose limit_g is not read)
    pub drs_g: f32,
}

/// EVOVIEW_AERO_DRAG_CG=1: the aero drag at the centre of mass (evoview's
/// old way), not at the points and wings it comes from
pub fn drag_at_cg() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_AERO_DRAG_CG").is_ok_and(|v| v != "0"))
}

impl AeroMaps {
    /// A car of wings alone (AC1's; no body maps): `drs_g`, the sideways g
    /// its DRS shuts at (0: none)
    pub fn of_wings(wings: Vec<LiveWing>, drs_g: f32) -> AeroSet {
        let (mut k, mut drs, mut drag_m0) = ([0.0f32; 3], None, Vec3::ZERO);
        for w in &wings {
            let (l, d) = w.still(w.a0);
            for (o, v) in k.iter_mut().zip([l * w.front, l * (1.0 - w.front), d]) {
                *o += v;
            }
            drag_m0 += w.pos * d;
            if let Some((mode, effect, angle)) = w.drs {
                let (l1, d1) = w.still(if mode == 1 { angle } else { w.a0 * effect });
                let o = drs.get_or_insert([0.0f32; 3]);
                for (o, v) in o.iter_mut().zip([(l1 - l) * w.front, (l1 - l) * (1.0 - w.front), d1 - d]) {
                    *o += v;
                }
            }
        }
        if wings.is_empty() {
            return (k, None, Vec::new(), None);
        }
        let m = AeroMaps { maps: Default::default(), q: 0.5 * 1.22, sf: 1.0, sr: 0.0, h0: [50.0; 2], pts: Vec::new(), wings, gains: Vec::new(), terms: Vec::new(),
            angle: Vec::new(), cool: Vec::new(), wcool: [0.0; 4], drag_m0, pdmg: Vec::new(), body: false, drs_g };
        (k, Some(std::sync::Arc::new(m)), Vec::new(), drs)
    }

    /// The mean DownForceData point (CG-relative body frame, m): where the
    /// body maps' drag acts (every point carries 0.25 x the drag map)
    /// Map j (0 front lift, 1 rear lift, 2 drag) at the game's (X, Y):
    /// the Surface3d lookup FUN_142b4ede0, exact bilinear, clamped
    pub fn map_xy(&self, j: usize, x: f32, y: f32) -> f32 {
        self.maps[j].as_ref().map_or(0.0, |s| s.at(x, y))
    }

    pub fn pts_mean(&self) -> Vec3 {
        if self.pts.is_empty() {
            Vec3::ZERO
        } else {
            self.pts.iter().copied().sum::<Vec3>() / self.pts.len() as f32
        }
    }

    /// (front lift, rear lift, drag) per (m/s)^2 to ADD to the static
    /// figures with the ride at (front, rear) mm
    /// `yaw_deg` is each point's yaw angle (FUN_1423f8f40's atan(x / z) of
    /// the point's body-frame velocity, degrees; 0 = straight ahead), in
    /// `pts` order. Per point the game's lift is 0.5 x map x yaw factor x
    /// cl_gain (FUN_1423f8c50) and its drag 0.25 x map x cd_gain
    /// (FUN_1423f89e0), so a map's figure is its points' gain sum; the
    /// static figures (`aero()`) carry the gains at zero yaw.
    /// `pitch_deg` is each point's atan(y / z) of the same velocity
    /// (+0xd8), which the angle terms add to the point's angle.
    pub fn delta(&self, fh: f32, rh: f32, yaw_deg: &[f32], pitch_deg: &[f32]) -> [f32; 3] {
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
        // the angle terms, live (with each point's pitch) less static
        let mut t = [0.0f32; 3];
        if self.terms.len() == n && self.angle.len() == n {
            let live: Vec<f32> = (0..n).map(|i| self.angle[i] + pitch_deg.get(i).copied().unwrap_or(0.0)).collect();
            for i in 0..n {
                let yf = yaw_factor(self.gains[i][2], yaw_deg.get(i).copied().unwrap_or(0.0));
                let (l1, d1) = point_angle_terms(&self.terms, &live, &self.cool, i);
                let (l0, d0) = point_angle_terms(&self.terms, &self.angle, &self.cool, i);
                t[if i < nf { 0 } else { 1 }] += self.gains[i][0] * (l1 * yf - l0);
                t[2] += self.gains[i][1] * (d1 - d0);
            }
        }
        let (f, r, c) = (f + t[0] * self.q, r + t[1] * self.q, c + t[2] * self.q);
        [f * self.sf + r * self.sr, f * (1.0 - self.sf) + r * (1.0 - self.sr), c]
    }
}

/// A DownForceData point's angle and cooling terms: f10 lift_per_front_angle,
/// f11 lift_per_rear_angle, f12 drag_per_front_angle, f13
/// drag_per_rear_angle, f5 drag_per_cool_transfer, and f14 / f15
/// default_front_Angle / default_rear_Angle (point +0x6c..+0x80 and +0x30,
/// copied by FUN_1423f8380 20260907). EVOVIEW_AERO_ANGLE_OLD=1: none.
#[derive(Clone, Copy, Debug, Default)]
pub struct PointTerms {
    pub lpf: f32,
    pub lpr: f32,
    pub dpf: f32,
    pub dpr: f32,
    pub dpct: f32,
    pub def: [f32; 2],
}

fn point_terms(b: &[u8], c: usize, e: usize) -> PointTerms {
    static OLD: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if *OLD.get_or_init(|| crate::envc::var("EVOVIEW_AERO_ANGLE_OLD").is_ok_and(|v| v != "0")) {
        return PointTerms::default();
    }
    let g = |f| f32_at(b, c, e, f).unwrap_or(0.0);
    PointTerms { lpf: g(10), lpr: g(11), dpf: g(12), dpr: g(13), dpct: g(5), def: [g(14), g(15)] }
}

/// Point i's (lift, drag) angle and cooling terms in m^2, before the gains
/// and the yaw factor: the lift FUN_1423f8c50 (20260907) / FUN_14268ac20
/// (20261209) adds 0.5 x (front angle x lift_per_front_angle + rear angle x
/// lift_per_rear_angle) to its 0.5 x map, the drag FUN_1423f89e0 adds 0.5 x
/// (front angle x drag_per_front_angle + rear angle x drag_per_rear_angle)
/// + 0.5 x cooling x drag_per_cool_transfer to its 0.25 x map. The front
/// angle is the front point's of the coupled pair (0-2, 1-3), the rear the
/// rear point's, each the point's own angle (+0xd4) plus its pitch (+0xd8,
/// atan(y / z) of its body-frame velocity, deg). The cooling is the point's
/// wheel's brake convection (brakes+0x8f0[i] / disc surface: the disc's
/// coolTransfer, or the setup's duct, FUN_1422d2fe0).
fn point_angle_terms(t: &[PointTerms], ang: &[f32], cool: &[f32], i: usize) -> (f32, f32) {
    let n = t.len();
    let j = if n == 4 { (i + 2) % 4 } else { i };
    let (fa, ra) = if i < 2 { (ang[i], ang[j]) } else { (ang[j], ang[i]) };
    let p = &t[i];
    let c = cool.get(i).copied().unwrap_or(0.0);
    (0.5 * (fa * p.lpf + ra * p.lpr), 0.5 * (fa * p.dpf + ra * p.dpr) + 0.5 * c * p.dpct)
}

/// Each point's angle, deg: the setup step (FUN_142231810 20260907; the
/// same in 20261209 next to 0x1424759ce, the angle at point +0xd8) copies
/// the setup's AeroSettings front_wing_angle (f4) into points 0-1 and
/// rear_wing_angle (f5) into points 2-3 when the car has exactly four (an
/// unset field is 0); otherwise the point keeps its own default_front_Angle
/// (points 0-1) / default_rear_Angle (FUN_1423f8380).
fn point_angles(t: &[PointTerms], fa: Option<f32>, ra: Option<f32>, setup_found: bool) -> Vec<f32> {
    let n = t.len();
    (0..n)
        .map(|i| {
            let f = i < 2;
            if n == 4 && setup_found {
                if f { fa.unwrap_or(0.0) } else { ra.unwrap_or(0.0) }
            } else {
                t[i].def[if f { 0 } else { 1 }]
            }
        })
        .collect()
}

/// Each point's brake cooling (point_angle_terms): its wheel's (FL FR RL
/// RR) setup duct, else its disc's coolTransfer
fn point_cool(p: &Physics, n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| {
            let w = i.min(3);
            p.brakes.ducts.get(w).copied().unwrap_or_else(|| p.brakes.discs[w / 2].clone().unwrap_or_default().cool_transfer)
        })
        .collect()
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
    // (an unset field is 0: CarData.proto is proto3 and the point init
    // FUN_14268a330 copies the message's floats as they are - the M2 CS
    // Racing's four points set neither gain, so its body maps add nothing
    // in the game. EVOVIEW_AERO_XC_OLD=1: unset gains 1, as before)
    let d = if aero_xc_old() { 1.0 } else { 0.0 };
    [f32_at(b, c, e, 2).unwrap_or(d), f32_at(b, c, e, 3).unwrap_or(d), f32_at(b, c, e, 4).unwrap_or(0.0)]
}

pub fn aero_maps(vfs: &mut crate::load::Vfs, p: &Physics) -> Option<AeroMaps> {
    const RHO: f32 = 1.22;
    let (fa, ra, fh, rh, found) = setup(vfs, p);
    let to_rear = p.wheelbase * p.cg_front;
    let cd_bytes = vfs.read(&p.source);
    let mut paths: [String; 3] = Default::default();
    let mut points: Vec<f32> = Vec::new();
    let mut pts: Vec<Vec3> = Vec::new();
    let mut gains: Vec<[f32; 3]> = Vec::new();
    let mut terms: Vec<PointTerms> = Vec::new();
    let mut pdmg = Vec::new();
    fields(&cd_bytes, 0, cd_bytes.len(), |f, v| {
        let (12, Some((a, b))) = (f, v.range()) else { return };
        fields(&cd_bytes, a, b, |g, x| match (g, x.range()) {
            (5, Some((c, e))) => {
                gains.push(point_gains(&cd_bytes, c, e));
                terms.push(point_terms(&cd_bytes, c, e));
                let (mut cl, mut cd) = (Vec::new(), Vec::new());
                fields(&cd_bytes, c, e, |g, x| match g {
                    6 => crate::damage::push_floats(x, &cd_bytes, &mut cl),
                    7 => crate::damage::push_floats(x, &cd_bytes, &mut cd),
                    _ => {}
                });
                pdmg.push((cl.len() == 4 && cd.len() == 4).then(|| ([cl[0], cl[1], cl[2], cl[3]], [cd[0], cd[1], cd[2], cd[3]])));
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
    let all = wings(vfs, p, true);
    // the static drag's moment arm (drag_m0): the body maps' drag (and
    // their points' angle / cooling terms) at the points' mean, each wing's
    // at its position
    let pm = if pts.is_empty() { Vec3::ZERO } else { pts.iter().copied().sum::<Vec3>() / pts.len() as f32 };
    let drag_m0 = if drag_at_cg() {
        Vec3::ZERO
    } else {
        all.iter().map(|w| w.k_d * w.gh.as_ref().map_or(pm, |g| g.pos)).sum::<Vec3>()
    };
    let gh: Vec<LiveWing> = all.into_iter().filter_map(|w| w.gh).filter(|w| wing_live() || w.has_gh()).collect();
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
    let angle = point_angles(&terms, fa, ra, found);
    let cool = point_cool(p, terms.len());
    let body = !pts.is_empty() && maps.iter().all(|m| m.is_some());
    let wc = point_cool(p, 4);
    let wcool = [wc[0], wc[1], wc[2], wc[3]];
    Some(AeroMaps { maps, q: 0.5 * RHO, sf: share(pf, 1.0), sr: share(pr, 0.0), h0: [fh * 1000.0, rh * 1000.0], pts, wings: gh, gains, terms, angle, cool, wcool, drag_m0, pdmg, body, drs_g: 0.0 })
}

fn wings(vfs: &mut crate::load::Vfs, p: &Physics, quiet: bool) -> Vec<Wing> {
    const RHO: f32 = 1.22;
    let (fa, ra, fh, rh, setup_found) = setup(vfs, p);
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
    // (the game's: the CarData's f3 wings then f4 fins, FUN_14253aec0;
    // wing_files_old: evoview's old data/*.wing files first, no fins)
    let old_src = wing_files_old();
    let mut blobs: Vec<Vec<u8>> = if old_src { vfs.list("data", "wing").iter().map(|k| vfs.read(k)).collect() } else { Vec::new() };
    let had_files = !blobs.is_empty();
    let mut fins: Vec<Vec<u8>> = Vec::new();
    let cd_bytes = vfs.read(&p.source);
    let mut maps: [String; 3] = Default::default();
    // DownForceData f1 position (z) and f2 cl_gain, in order: the first two
    // are the front map's points, the rest the rear's
    let mut points: Vec<(f32, f32)> = Vec::new();
    let mut cd_gains: Vec<f32> = Vec::new();
    let mut pterms: Vec<PointTerms> = Vec::new();
    // DownForceData f6 damage_CL / f7 damage_CD, per point
    let mut point_dmg: Vec<([f32; 4], [f32; 4])> = Vec::new();
    fields(&cd_bytes, 0, cd_bytes.len(), |f, v| {
        let (12, Some((a, b))) = (f, v.range()) else { return };
        fields(&cd_bytes, a, b, |g, x| match (g, x.range()) {
            (3, Some((c, e))) if !had_files => blobs.push(cd_bytes[c..e].to_vec()),
            (4, Some((c, e))) if !old_src => fins.push(cd_bytes[c..e].to_vec()),
            (5, Some((c, e))) => {
                let z = sub_range(&cd_bytes, c, e, 1).and_then(|(i, j)| f32_at(&cd_bytes, i, j, 3)).unwrap_or(f32::NAN);
                let gain = point_gains(&cd_bytes, c, e);
                pterms.push(point_terms(&cd_bytes, c, e));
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
        let mut body = [body[0] * gf, body[1] * gr, body[2] * gd];
        // the points' angle and cooling terms at their static angle
        // (point_angle_terms; zero on most cars)
        let pang = point_angles(&pterms, fa, ra, setup_found);
        let pcool = point_cool(p, pterms.len());
        let nf = pterms.len().min(2);
        let mut add = [0.0f32; 3];
        for i in 0..pterms.len() {
            let (l, d) = point_angle_terms(&pterms, &pang, &pcool, i);
            add[if i < nf { 0 } else { 1 }] += points[i].1 * l;
            add[2] += cd_gains[i] * d;
        }
        if !quiet && add.iter().any(|&a| a != 0.0) {
            println!("lapsim: downforce point angle / cooling terms (angles {pang:?} deg, cooling {pcool:?}): front lift +{:.3}, rear lift +{:.3}, drag +{:.3} m^2", add[0], add[1], add[2]);
        }
        for k in 0..3 {
            body[k] += add[k];
        }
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
    let n_wings = blobs.len();
    blobs.extend(fins);
    for (wing_ix, d) in blobs.into_iter().enumerate() {
        let (mut vertical, mut name) = (false, String::new());
        let (mut dpct, fin) = (0.0f32, wing_ix >= n_wings);
        let (mut chord, mut span, mut cd_gain, mut cl_gain, mut angle) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        let (mut pos, mut cl, mut cd, mut ghl, mut ghd) = (Vec3::ZERO, String::new(), String::new(), String::new(), String::new());
        let (mut dcl, mut dcd) = (Vec::new(), Vec::new());
        let (mut yaw_gain, mut ctrl_raw) = (0.0f32, Vec::new());
        let (mut has_fan, mut fan_speed) = (false, 0.0f32);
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
            14 => yaw_gain = v.f32(),
            18 => has_fan = v.f32() != 0.0,
            19 => fan_speed = v.f32(),
            20 => dpct = v.f32(),
            17 => if let Some((a, b)) = v.range() {
                // WingControllerData {1 mode, 2 input, 3 filter, 4 up, 5 down, 6 lut}
                let (mut mode, mut input, mut filter, mut up, mut down, mut lp) = (0u32, 0u32, 0.0f32, 0.0f32, 0.0f32, String::new());
                fields(&d, a, b, |g, u| match g {
                    1 => mode = u.f32() as u32,
                    2 => input = u.f32() as u32,
                    3 => filter = u.f32(),
                    4 => up = u.f32(),
                    5 => down = u.f32(),
                    6 => lp = text(&d, u.range().unwrap_or((0, 0))),
                    _ => {}
                });
                ctrl_raw.push((mode, input, filter, up, down, lp));
            },
            15 => crate::damage::push_floats(v, &d, &mut dcd),
            16 => crate::damage::push_floats(v, &d, &mut dcl),
            _ => {}
        });
        // (WingData f1 vertical: the game never reads it; a fin is one of
        // AeroData's f4 list)
        if old_src && vertical {
            continue;
        }
        let vertical = fin;
        let up = name.to_uppercase();
        // the setup step (FUN_142231810 20260907; 20261209 at 0x1424759ce)
        // writes the setup's AeroSettings front_wing_angle into the angle
        // (+0x2ac, and in 20261209 the controllers' base +0x2b0 too) of the
        // wing named exactly "FRONT", rear_wing_angle into "REAR"'s (an
        // unset field is 0); every other wing keeps its data angle.
        // EVOVIEW_WING_SETUP_ANGLE=old: any case, unset -> the data angle
        let a = if crate::envc::var("EVOVIEW_WING_SETUP_ANGLE").is_ok_and(|v| v == "old") {
            if up == "FRONT" { fa.unwrap_or(angle) } else if up == "REAR" { ra.unwrap_or(angle) } else { angle }
        } else if name == "FRONT" && setup_found {
            fa.unwrap_or(0.0)
        } else if name == "REAR" && setup_found {
            ra.unwrap_or(0.0)
        } else {
            angle
        };
        let h = if up.starts_with("FRONT") || up.ends_with("_F") { fh } else { rh };
        let (c_l, c_d) = (curve(vfs, &cl), curve(vfs, &cd));
        let (g_l, g_d) = (curve(vfs, &ghl), curve(vfs, &ghd));
        let area = chord * span;
        let lift_at = |a: f32| 0.5 * RHO * area * lut(&c_l, a) * cl_gain * if g_l.is_empty() { 1.0 } else { lut(&g_l, h) };
        let drag_at = |a: f32| 0.5 * RHO * area * lut(&c_d, a) * cd_gain * if g_d.is_empty() { 1.0 } else { lut(&g_d, h) };
        // a fin's lift is sideways: no static downforce
        let (lift, drag) = (if vertical { 0.0 } else { lift_at(a) }, drag_at(a));
        let drs_live = drs_conn.iter().find(|c| c.0 == wing_ix).map(|&(_, mode, effect, angle)| (mode, effect, angle));
        let drs = drs_conn.iter().find(|c| c.0 == wing_ix).map(|&(_, mode, effect, angle)| {
            let ao = if mode == 1 { angle } else { a * effect };
            if !quiet {
                println!("lapsim: DRS on wing {name} ({}): {a:.1} -> {ao:.1} deg, downforce {:.1} -> {:.1} N, drag {:.1} -> {:.1} N at 100 km/h",
                         wing_ix + 1, lift * 771.6, lift_at(ao) * 771.6, drag * 771.6, drag_at(ao) * 771.6);
            }
            (lift_at(ao), drag_at(ao))
        });
        let front = ((pos.z + to_rear) / p.wheelbase.max(0.5)).clamp(-0.5, 1.5);
        let ctrls: Vec<WingCtrl> = ctrl_raw
            .iter()
            .map(|(mode, input, filter, up, down, lp)| WingCtrl {
                mode: *mode,
                input: *input,
                k: (1.0 - filter) * 1.3333334 / 0.003 * 0.003,
                up: *up,
                down: *down,
                lut: curve(vfs, lp),
            })
            .collect();
        if !quiet {
            for c in &ctrls {
                println!("lapsim: wing {name} controller: mode {} input {} k {:.4} limits {} / {} lut {:?}", c.mode, c.input, c.k, c.down, c.up, c.lut);
            }
        }
        let gh = Some(LiveWing {
            name: name.clone(),
            pos,
            front,
            kl: 0.5 * RHO * area * cl_gain,
            kd: 0.5 * RHO * area * cd_gain,
            c_l: c_l.clone(),
            c_d: c_d.clone(),
            g_l: g_l.clone(),
            g_d: g_d.clone(),
            h0: h,
            a0: a,
            base: a,
            yaw_gain,
            ctrls,
            vertical,
            area,
            cl_gain,
            cd_gain,
            dpct,
            fan: has_fan.then_some(fan_speed),
            dmg: (dcl.len() == 4 && dcd.len() == 4).then(|| ([dcl[0], dcl[1], dcl[2], dcl[3]], [dcd[0], dcd[1], dcd[2], dcd[3]])),
            drs: drs_live,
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
            Ok((p, (a, ..), _)) => {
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

#[cfg(test)]
mod tests {
    use super::*;

    fn wing(base: f32, ctrls: Vec<WingCtrl>) -> LiveWing {
        LiveWing {
            name: "w".into(),
            pos: Vec3::ZERO,
            front: 0.0,
            kl: 1.0,
            kd: 1.0,
            c_l: vec![(0.0, 0.0), (20.0, 2.0)],
            c_d: vec![(0.0, 0.0), (20.0, 1.0)],
            g_l: Vec::new(),
            g_d: Vec::new(),
            h0: 0.0,
            a0: base,
            base,
            yaw_gain: 0.0,
            ctrls,
            vertical: false,
            area: 1.0,
            cl_gain: 1.0,
            cd_gain: 1.0,
            dpct: 0.0,
            fan: None,
            dmg: None,
            drs: None,
        }
    }

    /// A fan (FUN_14266b6f0 / FUN_14266b0a0): the same lift at any speed, at
    /// a crawl too, and nothing while the car travels backwards.
    #[test]
    fn a_fan_presses_down_forwards_only() {
        let w = LiveWing { fan: Some(10.0), ..wing(10.0, Vec::new()) };
        let f = |z: f32| w.forces(Vec3::new(0.0, 0.0, z), 1.0, 0.0, 10.0, 1.0, &[0.0; 4], false, 0.0);
        for z in [0.5, 5.0, 80.0] {
            assert!((f(z).0 - Vec3::new(0.0, -50.0, 0.0)).length() < 1e-3, "{z}: {:?}", f(z).0);
        }
        assert_eq!((f(-5.0), f(-0.5)), ((Vec3::ZERO, Vec3::ZERO), (Vec3::ZERO, Vec3::ZERO)));
        // a plain wing's turns over
        assert!(wing(10.0, Vec::new()).forces(Vec3::new(0.0, 0.0, -5.0), 1.0, 0.0, 10.0, 1.0, &[0.0; 4], false, 0.0).0.y > 0.0);
    }

    #[test]
    fn wing_controller_eases_adds_and_clamps() {
        // the AMG GT 63's rear wing: speed stage, brake (LonG) stage
        let speed = WingCtrl { mode: 1, input: 6, k: 0.005 * 1.3333334, up: 24.0, down: 0.0, lut: vec![(80.0, 0.0), (81.0, 6.0)] };
        let brake = WingCtrl { mode: 1, input: 4, k: 0.005 * 1.3333334, up: 24.0, down: 0.0, lut: vec![(-0.7, 24.0), (-0.69, 0.0)] };
        let w = wing(0.0, vec![speed, brake]);
        let mut cur = vec![0.0; 2];
        let mut inp = [0.0f32; 9];
        inp[6] = 200.0;
        let mut a = 0.0;
        for _ in 0..4000 {
            a = w.ctrl_angle(&mut cur, &inp);
        }
        assert!((a - 6.0).abs() < 1e-3, "{a}");
        inp[4] = -1.2;
        for _ in 0..4000 {
            a = w.ctrl_angle(&mut cur, &inp);
        }
        // 6 + 24 clamped at the up limit
        assert_eq!(a, 24.0);
        // one step eases by k
        let mut c1 = vec![0.0; 2];
        inp[4] = 0.0;
        let a1 = w.ctrl_angle(&mut c1, &inp);
        assert!((a1 - 6.0 * 0.005 * 1.3333334).abs() < 1e-5);
    }

    #[test]
    fn wing_delta_pitch_and_yaw() {
        let mut w = wing(10.0, Vec::new());
        w.yaw_gain = -0.5;
        assert_eq!(w.delta(0.0, 10.0, 1.0), [0.0, 0.0, 0.0]);
        // 2 deg more angle of attack: CL 0.1 / deg, CD 0.05 / deg
        let d = w.delta(0.0, 12.0, 1.0);
        assert!((d[1] - 0.2).abs() < 1e-5 && (d[2] - 0.1).abs() < 1e-5);
        let yf = yaw_factor(-0.5, 30.0);
        assert!((yf - 0.75).abs() < 1e-4);
        let d = w.delta(0.0, 10.0, yf);
        assert!((d[1] + 0.25).abs() < 1e-4 && d[2] == 0.0);
    }

    #[test]
    fn point_angle_terms_couple_pairs() {
        // AMG GT2-like: only the rear points carry angle terms
        let r = PointTerms { lpf: -0.0029, lpr: 0.06, dpf: 0.0, dpr: 0.013, dpct: 0.01, def: [0.0, 6.0] };
        let f = PointTerms { dpct: 0.015, ..Default::default() };
        let t = [f, f, r, r];
        let ang = point_angles(&t, None, Some(5.0), true);
        assert_eq!(ang, vec![0.0, 0.0, 5.0, 5.0]);
        assert_eq!(point_angles(&t, None, None, false), vec![0.0, 0.0, 6.0, 6.0]);
        let cool = [0.9; 4];
        let (l, d) = point_angle_terms(&t, &ang, &cool, 2);
        assert!((l - 0.5 * 5.0 * 0.06).abs() < 1e-6);
        assert!((d - (0.5 * 5.0 * 0.013 + 0.5 * 0.9 * 0.01)).abs() < 1e-6);
        let (l, d) = point_angle_terms(&t, &ang, &cool, 0);
        assert_eq!(l, 0.0);
        assert!((d - 0.5 * 0.9 * 0.015).abs() < 1e-6);
    }
}
