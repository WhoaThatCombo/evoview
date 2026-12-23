//! Numeric cross-check of the aerodynamics - RigCar's `aero_wrench` (the
//! lap sim's static figures, lapsim::AeroMaps / LiveWing at the live ride
//! heights, the DRS, damage and the wake's density) and its wing
//! controllers - against the game's 20261209 code, transcribed here from
//! the decompile (test only).
//!
//! The game side, by function:
//!   - the aero init FUN_14253aec0 (20260907 FUN_1422d92e0): AeroData f3
//!     wings and f4 fins into one list of wing objects (ctor FUN_14266a400,
//!     the fins with the vertical flag +0x258 set - WingData f1 is never
//!     read), the DownForceData points (copy FUN_14268a330; point i
//!     coupled to FUN_14253a610(i): 0-2, 1-3), and - only when there is at
//!     least one point - the three body maps (drag f9, front_lift f7,
//!     rear_lift f8; a missing one throws "Missing ... map");
//!   - the Surface3d lookup FUN_142b4ede0 (per-cell a + b x + c y + d x y,
//!     fitted to the four corners by the loader, Sept FUN_14287cde0) and the
//!     curve lookup FUN_142a2b2f0 (an empty curve reads 0);
//!   - the aero step FUN_14253c350: each wing's controllers FUN_14266b9e0
//!     (stages FUN_14277a410, inputs FUN_142779e20, clamp FUN_1409e2050)
//!     unless the DRS overrides its angle, then the wing step FUN_14266b6f0
//!     (drag FUN_14266acf0, lift FUN_14266b0a0) with the body-frame
//!     velocity at the wing and its height over the tyre contacts
//!     (FUN_1426952c0, planes FUN_14244f790); the points' heights (x 1000 -
//!     4 x the wheel's water, the pairs averaged when there are exactly
//!     four), then per point the gains / controllers FUN_14268b180 and the
//!     point step FUN_14268af10: yaw / pitch, lift coefficient
//!     FUN_14268ac20, drag coefficient FUN_14268a9b0, drag force
//!     FUN_14268a580, lift force FUN_14268a6e0 (the coefficient eased at
//!     +0x8c by min(1, |v_yz| x 0.6 x 0.003) a step);
//!   - the DRS FUN_14268c700 (mode 0: wing+0x2c4 = effect, mode 1: angle
//!     override FUN_14266b6d0 / FUN_14266b5f0);
//!   - the wake FUN_14268b3b0 and the density in the car step
//!     FUN_14247e960.
//! Constants from the 20261209 .rdata: 0.6 / 0.003 (DAT_1434982d8 /
//! DAT_1435148c0), 1 (DAT_143481014), 0.017453 (DAT_143481000), 300
//! (DAT_14348109c), 57.29578 (DAT_146035920), 0.5 / 0.25 (DAT_14348100c /
//! DAT_1434982d4), 4 / 1000 (DAT_143481040 / DAT_1434810a4), 1.3333334
//! (DAT_14604a34c), 0.001 (DAT_143480ffc).
//!
//! `cargo test --release aeroxc -- --ignored --nocapture` (needs the game's
//! content.kspkg; EVOVIEW_PKG overrides the path; EVOVIEW_XCHECK_CARS=a,b
//! limits the cars).

use super::{RigCar, DT};
use crate::proto::{fields, Val};
use glam::{DMat3, DQuat, DVec3, Quat, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// FUN_142a2b2f0: the game's curve lookup in f32, clamped at both ends; an
/// empty curve reads 0
fn lut(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 0.0;
    }
    if !(c[0].0 < x) {
        return c[0].1;
    }
    for i in 1..c.len() {
        if x <= c[i].0 {
            return ((c[i].1 - c[i - 1].1) * (x - c[i - 1].0)) / (c[i].0 - c[i - 1].0) + c[i - 1].1;
        }
    }
    c[c.len() - 1].1
}

fn getf(d: &[u8], a: usize, b: usize, want: u32) -> f32 {
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
        }
    });
    v
}

fn geti(d: &[u8], a: usize, b: usize, want: u32) -> i64 {
    let mut v = 0i64;
    fields(d, a, b, |f, x| {
        if f == want {
            v = match x {
                Val::Varint(i) => i as i64,
                Val::F32(f) => f as i64,
                _ => 0,
            };
        }
    });
    v
}

fn subs(d: &[u8], a: usize, b: usize, want: u32) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    fields(d, a, b, |f, x| {
        if f == want {
            if let Some(r) = x.range() {
                out.push(r);
            }
        }
    });
    out
}

fn gets(d: &[u8], a: usize, b: usize, want: u32) -> String {
    subs(d, a, b, want).last().map(|&(x, y)| String::from_utf8_lossy(&d[x..y]).into_owned()).unwrap_or_default()
}

fn floats(d: &[u8], a: usize, b: usize, want: u32) -> Vec<f32> {
    let mut out = Vec::new();
    fields(d, a, b, |f, x| {
        if f == want {
            crate::damage::push_floats(x, d, &mut out);
        }
    });
    out
}

fn vec3(d: &[u8], a: usize, b: usize, want: u32) -> DVec3 {
    // Vector3Data floats, widened to doubles (the ctor's vcvtps2pd)
    match subs(d, a, b, want).last() {
        Some(&(x, y)) => DVec3::new(getf(d, x, y, 1) as f64, getf(d, x, y, 2) as f64, getf(d, x, y, 3) as f64),
        None => DVec3::ZERO,
    }
}

/// A Surface3d as the game keeps it: per cell (a, b, c, d) with value
/// a + b x + c y + d x y in absolute coordinates (the loader solves the 4x4
/// system on the cell's corners, Sept FUN_14287cde0 / FUN_14287e870; here in
/// f64, stored as f32), looked up by FUN_142b4ede0.
#[derive(Clone, Debug)]
struct GSurf {
    nx: i32,
    ny: i32,
    x: [f32; 2],
    y: [f32; 2],
    coef: Vec<[f32; 4]>,
}

impl GSurf {
    fn load(d: &[u8]) -> Option<GSurf> {
        let (mut nx, mut ny, mut x, mut y, mut v) = (0i32, 0i32, [0f32; 2], [0f32; 2], Vec::new());
        fields(d, 0, d.len(), |f, val| match f {
            1 => nx = val.f32().max(0.0) as i32,
            2 => ny = val.f32().max(0.0) as i32,
            3 => x[0] = val.f32(),
            4 => x[1] = val.f32(),
            5 => y[0] = val.f32(),
            6 => y[1] = val.f32(),
            7 => crate::damage::push_floats(val, d, &mut v),
            _ => {}
        });
        if nx < 2 || ny < 2 || v.len() < (nx * ny) as usize {
            return None;
        }
        let (dx, dy) = ((x[1] - x[0]) / (nx - 1) as f32, (y[1] - y[0]) / (ny - 1) as f32);
        let mut coef = Vec::new();
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let (x0, x1) = ((i as f32 * dx + x[0]) as f64, ((i + 1) as f32 * dx + x[0]) as f64);
                let (y0, y1) = ((j as f32 * dy + y[0]) as f64, ((j + 1) as f32 * dy + y[0]) as f64);
                let g = |a: i32, b: i32| v[(b * nx + a) as usize] as f64;
                let (f00, f10, f11, f01) = (g(i, j), g(i + 1, j), g(i + 1, j + 1), g(i, j + 1));
                // bilinear through the corners: d = (f11 - f10 - f01 + f00) / (dx dy)
                let (wx, wy) = (x1 - x0, y1 - y0);
                let dd = (f11 - f10 - f01 + f00) / (wx * wy);
                let b = (f10 - f00) / wx - dd * y0;
                let c = (f01 - f00) / wy - dd * x0;
                let a = f00 - b * x0 - c * y0 - dd * x0 * y0;
                coef.push([a as f32, b as f32, c as f32, dd as f32]);
            }
        }
        Some(GSurf { nx, ny, x, y, coef })
    }

    /// FUN_142b4ede0
    fn at(&self, px: f32, py: f32) -> f32 {
        let xc = (if px <= self.x[1] { px } else { self.x[1] }).max(self.x[0]);
        let yc = (if py <= self.y[1] { py } else { self.y[1] }).max(self.y[0]);
        let i = (((xc - self.x[0]) / ((self.x[1] - self.x[0]) / (self.nx - 1) as f32)) as i32).min(self.nx - 2).max(0);
        let j = (((yc - self.y[0]) / ((self.y[1] - self.y[0]) / (self.ny - 1) as f32)) as i32).min(self.ny - 2).max(0);
        let c = self.coef[(j * (self.nx - 1) + i) as usize];
        xc * c[1] + c[0] + yc * c[2] + xc * c[3] * yc
    }
}

/// a wing controller stage (FUN_14277a140; 0xa0 bytes: [0] value, [1] up,
/// [2] down, [3] mode, [4] input, +0x18 the curve, [0x26] rate)
#[derive(Clone, Debug)]
struct GCtrl {
    value: f32,
    up: f32,
    down: f32,
    mode: i32,
    input: i32,
    lut: Vec<(f32, f32)>,
    rate: f32,
}

impl GCtrl {
    /// FUN_14277a410 (input FUN_142779e20 picked by the caller)
    fn step(&mut self, inp: &[f32; 9]) {
        let x = inp.get(self.input as usize).copied().unwrap_or(0.0);
        let t = lut(&self.lut, x);
        let d = t - self.value;
        if d.abs() >= 0.001 {
            let k = (if 1.0 <= self.rate * 0.003 { 1.0 } else { self.rate * 0.003 }).max(0.0);
            self.value = k * d + self.value;
        } else {
            self.value = t;
        }
    }
}

/// FUN_1409e2050(x, a, b): x > b -> b, else max(x, a) (as x < a ? a : x)
fn clamp_g(x: f32, a: f32, b: f32) -> f32 {
    if x > b {
        b
    } else if x < a {
        a
    } else {
        x
    }
}

/// the damage factor the wing / point coefficients take (FUN_14266b0a0 &
/// co): max(0, max over the four zones (z / 300)^2 x 300 x table), capped
/// at 1
fn dmg_f(zones: &[f32; 4], t: &[f32; 4]) -> f32 {
    let mut m = 0.0f32;
    for k in 0..4 {
        m = m.max((zones[k] / 300.0) * (zones[k] / 300.0) * 300.0 * t[k]);
    }
    (if 1.0 <= m { 1.0 } else { m }).max(0.0)
}

/// a wing object (0x348 bytes, FUN_14266a400)
#[derive(Clone, Debug)]
struct GWing {
    name: String,
    vertical: bool,        // +0x258
    area: f32,             // +0x254 span x chord
    pos: DVec3,            // +0x28
    c_l: Vec<(f32, f32)>,  // +0x40
    c_d: Vec<(f32, f32)>,  // +0xc0
    g_l: Vec<(f32, f32)>,  // +0x140
    g_d: Vec<(f32, f32)>,  // +0x1c0
    cl_gain: f32,          // +0x240
    cd_gain: f32,          // +0x244
    dpct: f32,             // +0x248
    yaw_gain: f32,         // +0x250
    has_fan: bool,         // +0x294
    fan_speed: f32,        // +0x290
    dmg_cl: Option<[f32; 4]>, // +0x260
    dmg_cd: Option<[f32; 4]>, // +0x278
    angle: f32,            // +0x2ac
    base: f32,             // +0x2b0
    drs: f32,              // +0x2c4
    over: Option<f32>,     // +0x310 / +0x314
    ctrls: Vec<GCtrl>,     // +0x2f8
    pitch: f32,            // +0x298
    yaw: f32,              // +0x2d0
    h: f32,                // +0x2b4
    f_lift: DVec3,         // +0x2e0
    f_drag: DVec3,         // +0x330
}

impl GWing {
    fn load(d: &[u8], a: usize, b: usize, vertical: bool, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>) -> GWing {
        let s = |f| gets(d, a, b, f);
        let (cd, cl) = (floats(d, a, b, 15), floats(d, a, b, 16));
        let both = cd.len() == 4 && cl.len() == 4;
        let ctrls = subs(d, a, b, 17)
            .into_iter()
            .map(|(x, y)| GCtrl {
                value: 0.0,
                up: getf(d, x, y, 4),
                down: getf(d, x, y, 5),
                mode: geti(d, x, y, 1) as i32,
                input: geti(d, x, y, 2) as i32,
                lut: curve(&gets(d, x, y, 6)),
                rate: ((1.0 - getf(d, x, y, 3)) * 1.3333334) / 0.003,
            })
            .collect();
        let angle = getf(d, a, b, 13);
        GWing {
            name: s(2),
            vertical,
            area: getf(d, a, b, 4) * getf(d, a, b, 3),
            pos: vec3(d, a, b, 6),
            c_l: curve(&s(7)),
            c_d: curve(&s(8)),
            g_l: if s(9).is_empty() { Vec::new() } else { curve(&s(9)) },
            g_d: if s(10).is_empty() { Vec::new() } else { curve(&s(10)) },
            cl_gain: getf(d, a, b, 12),
            cd_gain: getf(d, a, b, 11),
            dpct: getf(d, a, b, 20),
            yaw_gain: getf(d, a, b, 14),
            has_fan: geti(d, a, b, 18) != 0,
            fan_speed: getf(d, a, b, 19),
            dmg_cl: both.then(|| [cl[0], cl[1], cl[2], cl[3]]),
            dmg_cd: both.then(|| [cd[0], cd[1], cd[2], cd[3]]),
            angle,
            base: angle,
            drs: 1.0,
            over: None,
            ctrls,
            pitch: 0.0,
            yaw: 0.0,
            h: 0.0,
            f_lift: DVec3::ZERO,
            f_drag: DVec3::ZERO,
        }
    }

    /// FUN_14266b9e0
    fn controllers(&mut self, inp: &[f32; 9]) {
        if self.ctrls.is_empty() {
            return;
        }
        let mut acc = self.base;
        for c in self.ctrls.iter_mut() {
            c.step(inp);
            if c.mode == 1 {
                acc += c.value;
            } else if c.mode == 2 {
                acc *= c.value;
            }
            acc = clamp_g(acc, c.down, c.up);
        }
        self.angle = acc;
    }

    /// FUN_14266b6a0: the AoA term, yaw for a fin, pitch for a wing
    fn aoa_add(&self) -> f32 {
        if self.vertical {
            self.yaw
        } else {
            self.pitch
        }
    }

    /// FUN_14266acf0
    fn drag(&mut self, v: DVec3, rho: f32, zones: &[f32; 4], cool: f32, dmg_on: f32) {
        let add = self.aoa_add();
        let v2 = v.length_squared();
        let fv2 = v2 as f32;
        let vh = v * (1.0 / v2.sqrt());
        let c = lut(&self.c_d, self.drs * self.angle + add);
        let mut cd = c * self.cd_gain;
        if 0.0 < dmg_on {
            if let Some(t) = self.dmg_cd {
                cd = (dmg_f(zones, &t) + 1.0) * c * self.cd_gain;
            }
        }
        if !self.g_d.is_empty() {
            cd = lut(&self.g_d, self.h) * cd;
        }
        let dd = (fv2 * cd * rho * self.area) as f64 * 0.5 + (cool * self.dpct) as f64;
        if fv2 != 0.0 {
            self.f_drag = vh * -dd;
        }
    }

    /// FUN_14266b0a0
    fn lift(&mut self, v: DVec3, rho: f32, zones: &[f32; 4], dmg_on: f32) {
        let add = self.aoa_add();
        let side = if self.vertical { v.x * v.x } else { v.y * v.y };
        let mut q = (side + v.z * v.z) as f32;
        let dir = if v.z.abs() <= 1.0 {
            // (only a fan reaches here)
            if self.vertical {
                DVec3::new(-1.0, 0.0, 0.0)
            } else {
                DVec3::new(0.0, 1.0, 0.0)
            }
        } else {
            let vh = v * (1.0 / v.length());
            let ax = if self.vertical { DVec3::Y } else { DVec3::X };
            vh.cross(ax)
        };
        let mut cl = lut(&self.c_l, self.drs * self.angle + add) * self.cl_gain;
        if self.has_fan {
            q = self.fan_speed * self.fan_speed;
        }
        if self.yaw_gain != 0.0 && !self.vertical {
            let s = (self.yaw.abs() * 0.017453).sin();
            let f = s * self.yaw_gain + 1.0;
            cl *= (if 1.0 <= f { 1.0 } else { f }).max(0.0);
        }
        if 0.0 < dmg_on {
            if let Some(t) = self.dmg_cl {
                cl *= 1.0 - dmg_f(zones, &t);
            }
        }
        if !self.g_l.is_empty() {
            cl *= lut(&self.g_l, self.h);
        }
        let f = (q * cl * rho * self.area * 0.5) as f64;
        self.f_lift = dir * -f;
    }

    /// FUN_14266b6f0 (dt only feeds the yaw / pitch rates, unused here)
    fn step(&mut self, v: DVec3, rho: f32, h: f32, zones: &[f32; 4], cool: f32, dmg_on: f32) {
        let keep = self.angle;
        self.h = h;
        if let Some(a) = self.over {
            self.angle = a;
        }
        self.f_lift = DVec3::ZERO;
        self.f_drag = DVec3::ZERO;
        if v.z.abs() <= 1.0 {
            self.pitch = 0.0;
            self.yaw = 0.0;
            if self.has_fan && 0.0 < v.z {
                self.drag(v, rho, zones, cool, dmg_on);
                self.lift(v, rho, zones, dmg_on);
            }
        } else {
            self.pitch = ((v.y / v.z).atan() * 57.29578018188477) as f32;
            self.yaw = ((v.x / v.z).atan() * 57.29578018188477) as f32;
            if !self.has_fan || 0.0 < v.z {
                self.drag(v, rho, zones, cool, dmg_on);
                self.lift(v, rho, zones, dmg_on);
            }
        }
        if self.over.is_some() {
            self.angle = keep;
        }
    }
}

/// a DownForceData point (0x118 bytes, FUN_14268a330)
#[derive(Clone, Debug)]
struct GPoint {
    idx: i32,              // [0]
    pos: DVec3,            // +0x8
    cl_gain: f32,          // +0x24
    cd_gain: f32,          // +0x28
    yaw_gain: f32,         // +0x2c
    dpct: f32,             // +0x30
    dmg_cl: Option<[f32; 4]>, // +0x38
    dmg_cd: Option<[f32; 4]>, // +0x50
    lpf: f32,              // +0x6c
    lpr: f32,              // +0x70
    dpf: f32,              // +0x74
    dpr: f32,              // +0x78
    angle: f32,            // +0xd8
    partner: usize,        // +0xe0
    h: f32,                // +0x94
    ph: f32,               // +0x98
    cl: f32,               // +0x88
    cl_e: f32,             // +0x8c
    cd: f32,               // +0x90
    yaw: f32,              // +0xa8
    pitch: f32,            // +0xdc
    live: [f32; 3],        // +0xcc yaw_gain, +0xd0 cl_gain, +0xd4 cd_gain
    f_drag: DVec3,
    f_lift: DVec3,         // +0xb0
}

/// the whole car's aero object as the init FUN_14253aec0 builds it
#[derive(Clone, Debug)]
pub(super) struct GAero {
    wings: Vec<GWing>,
    pts: Vec<GPoint>,
    /// front lift, rear lift, drag (aero+0x50 / +0x60 / +0x70)
    maps: Option<[GSurf; 3]>,
    /// DRS connections (wing index, mode, effect, angle)
    drs: Vec<(usize, i64, f32, f32)>,
    n_fins: usize,
}

/// FUN_14253a610
fn coupling(i: usize) -> usize {
    match i {
        0 => 2,
        1 => 3,
        2 => 0,
        3 => 1,
        _ => 0,
    }
}

/// what the step needs from the car, all in the game's frame (x left, y
/// up, z forward; wheels FL FR RL RR)
#[derive(Clone, Copy, Debug)]
pub(super) struct GState {
    rot: DMat3,
    cg: DVec3,
    v: DVec3,
    w: DVec3,
    contacts: [DVec3; 4],
    water: [f64; 4],
    rho: f32,
    zones: [f32; 4],
    dmg_on: f32,
    /// the brakes' cooling per wheel (brakes+0x7e0[i] / the disc's surface)
    cool: [f32; 4],
}

impl GState {
    /// vt+0x168 then vt+0x88: the body-frame velocity of a body point
    fn vel_at(&self, p: DVec3) -> DVec3 {
        self.rot.transpose() * (self.v + self.w.cross(self.rot * p))
    }

    /// FUN_1426952c0: a world point's height over the planes through the
    /// FL-FR-RL and FL-FR-RR contacts (planes FUN_14244f790), averaged
    fn height(&self, p: DVec3) -> f64 {
        let plane = |a: DVec3, b: DVec3, c: DVec3| -> (DVec3, f64) {
            let n = DVec3::new(
                (c.z - a.z) * (b.y - a.y) - (c.y - a.y) * (b.z - a.z),
                (c.x - a.x) * (b.z - a.z) - (c.z - a.z) * (b.x - a.x),
                (c.y - a.y) * (b.x - a.x) - (c.x - a.x) * (b.y - a.y),
            );
            let l = n.length_squared();
            if l <= 0.0 {
                return (DVec3::ZERO, 0.0);
            }
            let n = n * (1.0 / l.sqrt());
            (n, -(n.dot(a)))
        };
        let c = &self.contacts;
        let (na, da) = plane(c[0], c[1], c[2]);
        let (nb, db) = plane(c[0], c[1], c[3]);
        let dir = DVec3::new(0.0, -1.0, 0.0);
        let y = p.y;
        let ya = if na.dot(dir) == 0.0 { 0.0 } else { (-(na.dot(p) + da) / na.dot(dir)) * dir.y + y };
        let yb = if nb.dot(dir) == 0.0 { 0.0 } else { (-(nb.dot(p) + db) / nb.dot(dir)) * dir.y + y };
        ((y - yb) + (y - ya)) * 0.5
    }
}

impl GAero {
    /// FUN_14253aec0 with the setup's AeroSettings front / rear_wing_angle
    /// (0x1424759ce: the wings named exactly "FRONT" / "REAR", angle and
    /// base; the points' angles when there are exactly four)
    pub(super) fn load(cd: &[u8], setup: [f32; 2], curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>, surf: &mut dyn FnMut(&str) -> Option<GSurf>) -> GAero {
        let mut g = GAero { wings: Vec::new(), pts: Vec::new(), maps: None, drs: Vec::new(), n_fins: 0 };
        let Some(&(a, b)) = subs(cd, 0, cd.len(), 12).last() else { return g };
        for (x, y) in subs(cd, a, b, 3) {
            g.wings.push(GWing::load(cd, x, y, false, curve));
        }
        for (x, y) in subs(cd, a, b, 4) {
            g.wings.push(GWing::load(cd, x, y, true, curve));
            g.n_fins += 1;
        }
        for w in g.wings.iter_mut() {
            if w.name == "FRONT" {
                w.angle = setup[0];
                w.base = setup[0];
            } else if w.name == "REAR" {
                w.angle = setup[1];
                w.base = setup[1];
            }
        }
        let pts = subs(cd, a, b, 5);
        let n = pts.len();
        for (i, &(x, y)) in pts.iter().enumerate() {
            let (dcl, dcd) = (floats(cd, x, y, 6), floats(cd, x, y, 7));
            let both = dcl.len() == 4 && dcd.len() == 4;
            let def = [getf(cd, x, y, 14), getf(cd, x, y, 15)];
            let mut angle = if i > 1 { def[1] } else { def[0] };
            if n == 4 {
                angle = setup[if i < 2 { 0 } else { 1 }];
            }
            let (cl, cdg, yg) = (getf(cd, x, y, 2), getf(cd, x, y, 3), getf(cd, x, y, 4));
            g.pts.push(GPoint {
                idx: i as i32,
                pos: vec3(cd, x, y, 1),
                cl_gain: cl,
                cd_gain: cdg,
                yaw_gain: yg,
                dpct: getf(cd, x, y, 5),
                dmg_cl: both.then(|| [dcl[0], dcl[1], dcl[2], dcl[3]]),
                dmg_cd: both.then(|| [dcd[0], dcd[1], dcd[2], dcd[3]]),
                lpf: getf(cd, x, y, 10),
                lpr: getf(cd, x, y, 11),
                dpf: getf(cd, x, y, 12),
                dpr: getf(cd, x, y, 13),
                angle,
                partner: coupling(i).min(n.saturating_sub(1)),
                h: 0.0,
                ph: 0.0,
                cl: 0.0,
                cl_e: 0.0,
                cd: 0.0,
                yaw: 0.0,
                pitch: 0.0,
                live: [yg, cl, cdg],
                f_drag: DVec3::ZERO,
                f_lift: DVec3::ZERO,
            });
        }
        if n > 0 {
            let m = [gets(cd, a, b, 7), gets(cd, a, b, 8), gets(cd, a, b, 9)];
            if let (Some(f), Some(r), Some(d)) = (surf(&m[0]), surf(&m[1]), surf(&m[2])) {
                g.maps = Some([f, r, d]);
            }
        }
        // CarData f14 DRSData f3 connections {1 mode, 2 effect, 3 angle, 4
        // connected_wing (1-based)}
        for (x, y) in subs(cd, 0, cd.len(), 14) {
            for (c, e) in subs(cd, x, y, 3) {
                let w = geti(cd, c, e, 4);
                if w > 0 {
                    g.drs.push(((w - 1) as usize, geti(cd, c, e, 1), getf(cd, c, e, 2), getf(cd, c, e, 3)));
                }
            }
        }
        g
    }

    /// FUN_14268c700
    fn set_drs(&mut self, open: bool) {
        for &(w, mode, effect, angle) in &self.drs {
            let Some(wing) = self.wings.get_mut(w) else { continue };
            if mode == 0 {
                wing.drs = if open { effect } else { 1.0 };
            } else if mode == 1 {
                wing.over = open.then_some(angle);
            }
        }
    }

    /// The aero step FUN_14253c350 for one 3 ms step: (force, torque about
    /// the CG), both in the body frame. `ctrl`: the controllers' inputs
    /// (FUN_142779e20 order: 1 brake ... 8 RR travel); `settle`: the lift
    /// coefficient's eased value (+0x8c) set to its target first (a steady
    /// state)
    fn step(&mut self, st: &GState, ctrl: Option<&[f32; 9]>, settle: bool) -> (DVec3, DVec3) {
        let (mut f, mut t) = (DVec3::ZERO, DVec3::ZERO);
        for w in self.wings.iter_mut() {
            if let (None, Some(inp)) = (w.over, ctrl) {
                w.controllers(inp);
            }
            let v = st.vel_at(w.pos);
            let h = st.height(st.cg + st.rot * w.pos) as f32;
            // FUN_14253aba0: the wheel by the wing's position
            let wh = (if w.pos.z >= 0.0 { 2 } else { 0 }) + if w.pos.x <= 0.0 { 1 } else { 0 };
            w.step(v, st.rho, h, &st.zones, st.cool[wh], st.dmg_on);
            if crate::envc::var_os("AEROXC_DEBUG").is_some() {
                println!("  game wing {} angle {} h {h:.4} v {v:.2?} lift {:.2?} drag {:.2?}", w.name, w.angle, w.f_lift, w.f_drag);
            }
            for fc in [w.f_lift, w.f_drag] {
                f += fc;
                t += w.pos.cross(fc);
            }
        }
        if self.pts.is_empty() {
            return (f, t);
        }
        for (i, p) in self.pts.iter_mut().enumerate() {
            let water = if i < 4 { 4.0 * st.water[i] } else { 0.0 };
            let hm = st.height(st.cg + st.rot * p.pos) as f32;
            p.h = ((hm * 1000.0) as f64 - water) as f32;
        }
        if self.pts.len() == 4 {
            let a = (self.pts[1].h + self.pts[0].h) * 0.5;
            self.pts[0].h = a;
            self.pts[1].h = a;
            let b = (self.pts[3].h + self.pts[2].h) * 0.5;
            self.pts[2].h = b;
            self.pts[3].h = b;
        }
        let Some(maps) = self.maps.as_ref() else { return (f, t) };
        for i in 0..self.pts.len() {
            // FUN_14268b180 (no stock car has downforce controllers)
            let p = &mut self.pts[i];
            p.live = [p.yaw_gain, p.cl_gain, p.cd_gain];
            // FUN_14268af10
            let v = st.vel_at(self.pts[i].pos);
            let pi = self.pts[i].partner;
            let (ph, pang, ppitch) = (self.pts[pi].h, self.pts[pi].angle, self.pts[pi].pitch);
            let p = &mut self.pts[i];
            p.ph = ph;
            if v.z == 0.0 {
                p.pitch = 0.0;
                p.yaw = 0.0;
                p.cl = 0.0;
                p.cd = 0.0;
                continue;
            }
            p.yaw = ((v.x / v.z).atan() * 57.29578018188477) as f32;
            p.pitch = ((v.y / v.z).atan() * 57.29578018188477) as f32;
            let own = p.pitch + p.angle;
            let par = ppitch + pang;
            let front = p.idx < 2;
            // FUN_14268ac20: the front points read the front map at (partner
            // h, own h), the rear the rear map at (own h, partner h)
            let (mx, my) = if front { (p.ph, p.h) } else { (p.h, p.ph) };
            let mut cl = (if front { maps[0].at(mx, my) } else { maps[1].at(mx, my) }) * 0.5;
            let (fa, ra) = if front { (own, par) } else { (par, own) };
            cl = (ra * p.lpr + fa * p.lpf) * 0.5 + cl;
            if p.live[0] != 0.0 {
                let s = (p.yaw.abs() * 0.017453).sin();
                let k = s * p.live[0] + 1.0;
                cl *= (if 1.0 <= k { 1.0 } else { k }).max(0.0);
            }
            cl *= p.live[1];
            if 0.0 < st.dmg_on {
                if let Some(tb) = p.dmg_cl {
                    cl *= 1.0 - dmg_f(&st.zones, &tb);
                }
            }
            p.cl = cl;
            // FUN_14268a9b0
            let m = maps[2].at(mx, my) * 0.25;
            let cool = st.cool[(p.idx as usize).min(3)];
            let mut cd = (ra * p.dpr + fa * p.dpf) * 0.5 + m + cool * p.dpct * 0.5;
            if 0.0 < st.dmg_on {
                if let Some(tb) = p.dmg_cd {
                    cd *= dmg_f(&st.zones, &tb) + 1.0;
                }
            }
            p.cd = cd * p.live[2];
            // FUN_14268a580
            let v2 = v.length_squared();
            p.f_drag = DVec3::ZERO;
            if v2 as f32 != 0.0 {
                let ff = ((v2 as f32) * p.cd * st.rho * 0.5) as f64;
                p.f_drag = v * (1.0 / v2.sqrt()) * -ff;
            }
            // FUN_14268a6e0
            let q = (v.z * v.z + v.y * v.y) as f32;
            let k = (if 1.0 <= q.sqrt() * 0.6 * 0.003 { 1.0 } else { q.sqrt() * 0.6 * 0.003 }).max(0.0);
            p.cl_e = if settle { p.cl } else { k * (p.cl - p.cl_e) + p.cl_e };
            let fl = p.cl_e * q * st.rho * 0.5;
            p.f_lift = DVec3::ZERO;
            if q != 0.0 {
                let vh = v * (1.0 / v.length());
                p.f_lift = vh.cross(DVec3::X) * -(fl as f64);
            }
            if crate::envc::var_os("AEROXC_DEBUG").is_some() {
                println!("  game point {i} h {:.2} ph {:.2} cl {:.4} cd {:.4} lift {:.2?} drag {:.2?}", p.h, p.ph, p.cl, p.cd, p.f_lift, p.f_drag);
            }
            for fc in [p.f_drag, p.f_lift] {
                f += fc;
                t += p.pos.cross(fc);
            }
        }
        (f, t)
    }
}

// ------------------------------------------------------------- harness

/// the largest difference, scaled by max(|game|, floor)
#[derive(Default)]
struct Worst {
    e: f64,
    at: String,
}

impl Worst {
    fn add(&mut self, e: f64, at: impl FnOnce() -> String) {
        if e > self.e {
            self.e = e;
            self.at = at();
        }
    }
}

/// evoview's rig as the drive builds it (main.rs: lapsim::aero_full /
/// aero_maps), on wheel centres from the data's wheelbase and tracks
fn ev_rig(p: &crate::carphys::Physics, vfs: &mut crate::load::Vfs) -> RigCar {
    let (aero, dmg, drs) = crate::lapsim::aero_full(vfs, p);
    let maps = crate::lapsim::aero_maps(vfs, p).map(std::sync::Arc::new);
    let (wb, tf, tr) = (p.wheelbase.max(1.0), p.track[0].max(1.0), p.track[1].max(1.0));
    let centres = [Vec3::new(-tf / 2.0, 0.33, wb / 2.0), Vec3::new(tf / 2.0, 0.33, wb / 2.0), Vec3::new(-tr / 2.0, 0.33, -wb / 2.0), Vec3::new(tr / 2.0, 0.33, -wb / 2.0)];
    let mut rc = RigCar::new(p, centres, 0.5, 0.6, 0.0, aero);
    rc.aero_maps = maps;
    rc.damage.wings = dmg;
    rc.drs = drs;
    rc.slipstream = false;
    if let Some(m) = rc.aero_maps.clone() {
        rc.wing_angle = m.wings.iter().map(|w| w.a0).collect();
        rc.wing_cur = m.wings.iter().map(|w| vec![0.0; w.ctrls.len()]).collect();
    }
    rc
}

/// evoview's rig in the state `st` (ours FR FL RR RL <- the game's FL FR
/// RL RR)
fn pose(rc: &mut RigCar, st: &GState) {
    rc.q = Quat::from_mat3(&st.rot.as_mat3());
    // the state's cg is the game's chassis body origin; evoview's body
    // centre sits origin_off from it (fuel, corner bodies)
    rc.cg = st.cg.as_vec3() - rc.rot() * rc.origin_off;
    rc.v = st.v.as_vec3();
    rc.w = st.w.as_vec3();
    for (ours, game) in [(0, 1), (1, 0), (2, 3), (3, 2)] {
        rc.c[ours].contact = Some(st.contacts[game].as_vec3());
    }
    rc.rho = st.rho;
    rc.drs_open = false;
    // damage.rs update(): each table's factors on the zones
    rc.damage.zones = [st.zones[0], st.zones[1], st.zones[2], st.zones[3], 0.0];
    let mut d = [0.0f32; 3];
    if st.dmg_on > 0.0 {
        for w in &rc.damage.wings {
            let (fl, fd) = w.factors(&rc.damage.zones);
            d[0] -= w.lift[0] * fl;
            d[1] -= w.lift[1] * fl;
            d[2] += w.drag * fd;
        }
    }
    rc.damage.aero_delta = d;
}

/// each wheel's brake cooling (brakes+0x7e0[i] / the disc's surface: the
/// setup's duct, else the disc's coolTransfer)
fn cool4(p: &crate::carphys::Physics) -> [f32; 4] {
    [0, 1, 2, 3].map(|w| p.brakes.ducts.get(w).copied().unwrap_or_else(|| p.brakes.discs[w / 2].clone().unwrap_or_default().cool_transfer))
}

/// evoview's aero for the rig's state: (force, torque about the CG), body
/// frame
fn ev_wrench(rc: &mut RigCar) -> (DVec3, DVec3) {
    let (f, t) = if crate::lapsim::aero_xc_old() {
        rc.aero_wrench()
    } else {
        let [a, b] = rc.aero_game();
        (a.0 + b.0, a.1 + b.1)
    };
    let rt = rc.rot().transpose();
    // the torque about the game's chassis origin, as the mirror's
    let (fb, tb) = (rt * f, rt * t);
    let tb = tb - rc.origin_off.cross(fb);
    (fb.as_dvec3(), tb.as_dvec3())
}

/// the car's reference geometry: the points (or the axle lines at -0.3 m)
/// for the ride heights, the wheels for the contacts (CG-relative, game
/// frame)
struct Geo {
    front: (f64, f64),
    rear: (f64, f64),
    wheels: [DVec3; 4],
    ride: [f64; 2],
}

fn geo(p: &crate::carphys::Physics, g: &GAero) -> Geo {
    let wb = p.wheelbase.max(1.0) as f64;
    // (as RigCar::new: unclamped within the data's 0.2..0.8)
    let cgf = p.cg_front.clamp(0.2, 0.8) as f64;
    let (zf, zr) = (wb * (1.0 - cgf), -wb * cgf);
    let (front, rear) = if g.pts.len() >= 4 {
        let m = |a: usize, b: usize| ((g.pts[a].pos.y + g.pts[b].pos.y) * 0.5, (g.pts[a].pos.z + g.pts[b].pos.z) * 0.5);
        (m(0, 1), m(2, 3))
    } else {
        ((-0.3, zf), (-0.3, zr))
    };
    let (tf, tr) = (p.track[0].max(1.0) as f64 / 2.0, p.track[1].max(1.0) as f64 / 2.0);
    let wheels = [DVec3::new(tf, -0.3, zf), DVec3::new(-tf, -0.3, zf), DVec3::new(tr, -0.3, zr), DVec3::new(-tr, -0.3, zr)];
    let ride = [p.ride_h[0].unwrap_or(0.06) as f64, p.ride_h[1].unwrap_or(0.07) as f64];
    Geo { front, rear, wheels, ride }
}

#[derive(Clone, Copy)]
struct Pose {
    hf: f64,
    hr: f64,
    roll: f64,
    kmh: f64,
    beta: f64,
    vy: f64,
    yaw_rate: f64,
    pitch_rate: f64,
    bump: f64,
}

impl Pose {
    fn tag(&self) -> String {
        format!("h {:.0}/{:.0} mm roll {:.1} {:.0} km/h beta {:.0} vy {:+.1} r {:.1} q {:.1}{}", self.hf * 1e3, self.hr * 1e3, self.roll, self.kmh, self.beta, self.vy, self.yaw_rate, self.pitch_rate,
            if self.bump != 0.0 { format!(" bump {:.0} mm", self.bump * 1e3) } else { String::new() })
    }
}

/// a state with the front / rear reference points at hf / hr over flat
/// ground (y = 0), rolled, moving at kmh with sideslip beta (deg)
fn state(g: &Geo, ps: &Pose, rho: f32) -> GState {
    let ((yf, zf), (yr, zr)) = (g.front, g.rear);
    let mut s = 0.0f64;
    for _ in 0..4 {
        let c = (1.0 - s * s).sqrt();
        s = ((yf - yr) * c - (ps.hf - ps.hr)) / (zf - zr);
    }
    let phi = s.asin();
    let rot = DMat3::from_rotation_z(ps.roll.to_radians()) * DMat3::from_rotation_x(phi);
    let hcg = ps.hf - (rot * DVec3::new(0.0, yf, zf)).y;
    let cg = DVec3::new(0.0, hcg, 0.0);
    let mut contacts = g.wheels.map(|w| {
        let p = cg + rot * w;
        DVec3::new(p.x, 0.0, p.z)
    });
    contacts[0].y += ps.bump;
    let b = ps.beta.to_radians();
    let vs = ps.kmh / 3.6;
    let v = rot * DVec3::new(vs * b.sin(), ps.vy, vs * b.cos());
    let w = rot * DVec3::new(ps.pitch_rate, ps.yaw_rate, 0.0);
    GState { rot, cg, v, w, contacts, water: [0.0; 4], rho, zones: [0.0; 4], dmg_on: 1.0, cool: [0.0; 4] }
}

fn poses(g: &Geo, short: bool) -> Vec<Pose> {
    let mut out = Vec::new();
    let d: &[f64] = if short { &[0.0] } else { &[-0.015, 0.0, 0.015] };
    for &df in d {
        for &dr in d {
            for roll in if short { vec![0.0] } else { vec![0.0, 1.5] } {
                for kmh in [50.0, 120.0, 200.0, 290.0] {
                    for beta in if short { vec![0.0, 6.0] } else { vec![0.0, 3.0, 9.0] } {
                        for vy in if short { vec![0.0] } else { vec![0.0, -0.4] } {
                            for yaw_rate in if short { vec![0.0] } else { vec![0.0, 0.6] } {
                                out.push(Pose { hf: g.ride[0] + df, hr: g.ride[1] + dr, roll, kmh, beta, vy, yaw_rate, pitch_rate: 0.0, bump: 0.0 });
                            }
                        }
                    }
                }
            }
        }
    }
    if !short {
        for kmh in [80.0, 220.0] {
            out.push(Pose { hf: g.ride[0], hr: g.ride[1], roll: 0.0, kmh, beta: 0.0, vy: 0.0, yaw_rate: 0.0, pitch_rate: 0.15, bump: 0.0 });
            out.push(Pose { hf: g.ride[0], hr: g.ride[1], roll: 0.0, kmh, beta: 2.0, vy: 0.0, yaw_rate: 0.3, pitch_rate: 0.0, bump: 0.02 });
        }
    }
    out
}

/// the setup's wing angles as the game's setup step writes them (unset ->
/// 0)
fn setup_angles(p: &crate::carphys::Physics) -> [f32; 2] {
    [p.wing[0].unwrap_or(0.0), p.wing[1].unwrap_or(0.0)]
}

fn rho26() -> f32 {
    1.2922 - 0.0041 * 26.0
}

fn cmp(fg: DVec3, tg: DVec3, fe: DVec3, te: DVec3) -> (f64, f64) {
    let sf = fg.length().max(5.0);
    let st = tg.length().max(fg.length() * 0.5).max(5.0);
    ((fe - fg).length() / sf, (te - tg).length() / st)
}

fn fmt3(v: DVec3) -> String {
    format!("({:.1}, {:.1}, {:.1})", v.x, v.y, v.z)
}

#[test]
#[ignore]
fn aeroxc_forces() {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let rho = rho26();
    let (mut n_bad, mut n_cmp, mut n_cars) = (0, 0u64, 0);
    let mut worst_all: Vec<(f64, String)> = Vec::new();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let cd = vfs.read(&p.source);
        let mut surfs: Vec<(String, Option<GSurf>)> = Vec::new();
        for (x, y) in subs(&cd, 0, cd.len(), 12) {
            for f in [7, 8, 9] {
                let s = gets(&cd, x, y, f);
                surfs.push((s, None));
            }
        }
        for s in surfs.iter_mut() {
            if !s.0.is_empty() {
                s.1 = vfs.find(&s.0, None).and_then(|k| GSurf::load(&vfs.read(&k)));
            }
        }
        let mut curve2 = |path: &str| -> Vec<(f32, f32)> {
            if path.is_empty() {
                return Vec::new();
            }
            match vfs.find(path, None) {
                Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
                None => Vec::new(),
            }
        };
        let mut surf = |path: &str| surfs.iter().find(|s| s.0 == path).and_then(|s| s.1.clone());
        let g0 = GAero::load(&cd, setup_angles(&p), &mut curve2, &mut surf);
        let mut rc = ev_rig(&p, &mut vfs);
        n_cars += 1;
        // the loader: what each side has
        let ev_w: Vec<String> = rc.aero_maps.as_ref().map(|m| m.wings.iter().map(|w| format!("{}@{:.2}", w.name, w.pos.z)).collect()).unwrap_or_default();
        let gm_w: Vec<String> = g0.wings.iter().map(|w| format!("{}{}@{:.2}", if w.vertical { "fin:" } else { "" }, w.name, w.pos.z)).collect();
        let empty_aoa: Vec<String> = g0.wings.iter().filter(|w| w.c_l.is_empty() || w.c_d.is_empty()).map(|w| format!("{}{}{}", w.name, if w.c_l.is_empty() { " CL" } else { "" }, if w.c_d.is_empty() { " CD" } else { "" })).collect();
        println!("AEROXC {car} | game wings {gm_w:?} (fins {}) | evoview live wings {ev_w:?} | points {} maps {} | DRS {:?}{}",
            g0.n_fins, g0.pts.len(), g0.maps.is_some(), g0.drs, if empty_aoa.is_empty() { String::new() } else { format!(" | empty AOA curves (game reads 0): {empty_aoa:?}") });
        if crate::envc::var_os("AEROXC_DEBUG").is_some() {
            for s in &surfs {
                if let Some(m) = &s.1 {
                    println!("  map {} {}x{} x {:?} y {:?} at(115,110) {} coef0 {:?}", s.0, m.nx, m.ny, m.x, m.y, m.at(115.0, 110.0), m.coef[0]);
                }
            }
        }
        let geo = geo(&p, &g0);
        let mut bad = false;
        for scen in ["clean", "drs", "damage", "bump"] {
            if scen == "drs" && g0.drs.is_empty() {
                continue;
            }
            let mut ps = poses(&geo, scen != "clean");
            if scen == "bump" {
                for x in ps.iter_mut() {
                    x.bump = 0.02;
                    x.roll = 1.0;
                }
            }
            if crate::envc::var_os("AEROXC_DEBUG").is_some() {
                let b: f64 = crate::envc::var("AEROXC_BETA").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
                ps.retain(|x| x.kmh == 120.0 && x.beta == b && x.vy == 0.0 && x.yaw_rate == 0.0 && x.roll == 0.0 && x.pitch_rate == 0.0);
                ps.truncate(1);
            }
            let (mut wf, mut wt) = (Worst::default(), Worst::default());
            for pz in &ps {
                let mut st = state(&geo, pz, rho);
                st.cool = cool4(&p);
                if scen == "damage" {
                    st.zones = [60.0, 25.0, 40.0, 10.0];
                }
                let mut g = g0.clone();
                g.set_drs(scen == "drs");
                // twice: the coupled points read their partner's last pitch
                g.step(&st, None, true);
                let (fg, tg) = g.step(&st, None, true);
                pose(&mut rc, &st);
                rc.drs_open = scen == "drs";
                // (twice, as the game: the coupled points' pitch from the step before)
                rc.aero_settle = true;
                ev_wrench(&mut rc);
                let (fe, te) = ev_wrench(&mut rc);
                let (ef, et) = cmp(fg, tg, fe, te);
                n_cmp += 1;
                wf.add(ef, || format!("{} | F game {} evoview {}", pz.tag(), fmt3(fg), fmt3(fe)));
                wt.add(et, || format!("{} | M game {} evoview {}", pz.tag(), fmt3(tg), fmt3(te)));
            }
            if wf.e > 0.005 || wt.e > 0.005 {
                bad = true;
            }
            worst_all.push((wf.e.max(wt.e), format!("{car} {scen}: {}", if wf.e >= wt.e { &wf.at } else { &wt.at })));
            println!("AEROXC {car}   {scen:6} force {:.3} % at {} || moment {:.3} % at {}", wf.e * 100.0, wf.at, wt.e * 100.0, wt.at);
        }
        if bad {
            n_bad += 1;
        }
    }
    worst_all.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    for (e, w) in worst_all.iter().take(15) {
        println!("AEROXC worst {:.3} %: {w}", e * 100.0);
    }
    println!("AEROXC forces: {n_cars} cars, {n_cmp} compared states, {n_bad} with a difference > 0.5 %");
}

/// the controllers' inputs at time t (FUN_142779e20 order: 1 brake, 2 gas,
/// 3 lateral g, 4 longitudinal g, 5 steer, 6 km/h, 7 / 8 RL / RR travel mm)
fn ctrl_seq(t: f32) -> [f32; 9] {
    let kmh = if t < 4.0 { 280.0 * t / 4.0 } else { (280.0 - 70.0 * (t - 4.0)).max(30.0) };
    let brake = if (t % 2.0) > 1.3 && (t % 2.0) < 1.7 { 0.85 } else { 0.0 };
    let gas = if brake > 0.0 { 0.0 } else { 0.5 + 0.5 * (t * 2.1).sin() };
    let lat = 1.7 * (t * 1.3).sin();
    let lon = if brake > 0.0 { -1.6 } else { 0.45 * gas };
    let steer = 0.6 * (t * 0.9).sin();
    let tr = 25.0 + 18.0 * (t * 3.1).sin();
    [0.0, brake, gas, lat, lon, steer, kmh, tr, tr - 6.0 * (t * 1.7).cos()]
}

/// evoview's rig set so that ctrl_inputs reads `inp` (identity rotation)
fn set_inputs(rc: &mut RigCar, inp: &[f32; 9]) {
    rc.q = Quat::IDENTITY;
    rc.w = Vec3::ZERO;
    rc.brk = inp[1];
    rc.thr = inp[2];
    rc.acc_prev = Vec3::new(inp[3], 0.0, inp[4]) * 9.81;
    let ss = if super::ctrl_steer_old() { 1.0 } else { -1.0 };
    rc.steer = ss * inp[5] * rc.max_steer;
    let fw = rc.forward();
    rc.v = fw * (inp[6] / 3.6 / fw.z.max(0.5));
    rc.c[3].x = inp[7] / 1000.0;
    rc.c[2].x = inp[8] / 1000.0;
}

#[test]
#[ignore]
fn aeroxc_wings() {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let (mut n_bad, mut n_cmp, mut n_wings) = (0, 0u64, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let cd = vfs.read(&p.source);
        let mut curve = |path: &str| -> Vec<(f32, f32)> {
            if path.is_empty() {
                return Vec::new();
            }
            match vfs.find(path, None) {
                Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
                None => Vec::new(),
            }
        };
        let mut g = GAero::load(&cd, setup_angles(&p), &mut curve, &mut |_| None);
        if g.wings.iter().all(|w| w.ctrls.is_empty()) {
            continue;
        }
        let mut rc = ev_rig(&p, &mut vfs);
        let Some(m) = rc.aero_maps.clone() else {
            println!("AEROXC-W {car}: evoview has no live wings");
            n_bad += 1;
            continue;
        };
        for (j, gw) in g.wings.iter().enumerate().filter(|(_, w)| !w.ctrls.is_empty()) {
            let Some(i) = m.wings.iter().position(|w| w.name == gw.name) else {
                println!("AEROXC-W {car}: wing {} (controlled) missing in evoview", gw.name);
                continue;
            };
            n_wings += 1;
            let mut gw = g.wings[j].clone();
            // (every wing from rest: the rig steps all its wings)
            rc.wing_cur = m.wings.iter().map(|w| vec![0.0; w.ctrls.len()]).collect();
            rc.wing_angle = m.wings.iter().map(|w| w.a0).collect();
            let mut w = Worst::default();
            let n = (8.0 / DT) as usize;
            let mut path = Vec::new();
            for s in 0..n {
                let t = s as f32 * DT;
                let inp = ctrl_seq(t);
                gw.controllers(&inp);
                set_inputs(&mut rc, &inp);
                // as the rig runs them: rigcar::step, once a 3 ms step
                for _ in 0..super::wing_calls_per_step() {
                    rc.step_wings();
                }
                if s < 2 && crate::envc::var_os("AEROXC_DEBUG").is_some() {
                    let ci = rc.ctrl_inputs().0;
                    println!("  t {t:.3} game inputs {inp:?} evoview {:?}", [0.0, ci[1], ci[2], ci[3], ci[4], ci[5], ci[6], ci[23], ci[24]]);
                    for c in &gw.ctrls {
                        println!("  stage mode {} input {} up {} down {} value {}", c.mode, c.input, c.up, c.down, c.value);
                    }
                    println!("  evoview stages {:?} base {} angle {}", rc.wing_cur[i], m.wings[i].base, rc.wing_angle[i]);
                }
                let (ga, ea) = (gw.angle as f64, rc.wing_angle[i] as f64);
                n_cmp += 1;
                w.add((ea - ga).abs() / ga.abs().max(1.0), || format!("t {t:.3} inputs {:?} game {ga:.4} evoview {ea:.4}", inp.map(|x| (x * 100.0).round() / 100.0)));
                if s % 333 == 0 {
                    path.push(format!("{ga:.2}/{ea:.2}"));
                }
            }
            if w.e > 0.005 {
                n_bad += 1;
            }
            println!("AEROXC-W {car} {}{}: {} stages, worst {:.3} % at {} | every 1 s game/evoview {}", gw.name, if w.e > 0.005 { " DIFF" } else { "" }, gw.ctrls.len(), w.e * 100.0, w.at, path.join(" "));
        }
        let _ = &mut g;
    }
    println!("AEROXC wings: {n_wings} controlled wings, {n_cmp} compared steps, {n_bad} with a difference > 0.5 %");
}

/// the lift's ease (+0x8c) and the live heights over time: a heave and
/// pitch oscillation through a speed ramp, 3 ms steps
#[test]
#[ignore]
fn aeroxc_dynamic() {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let rho = rho26();
    let (mut n_bad, mut n_cars) = (0, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let cd = vfs.read(&p.source);
        let mut surfs: Vec<(String, Option<GSurf>)> = Vec::new();
        for (x, y) in subs(&cd, 0, cd.len(), 12) {
            for f in [7, 8, 9] {
                surfs.push((gets(&cd, x, y, f), None));
            }
        }
        for s in surfs.iter_mut() {
            if !s.0.is_empty() {
                s.1 = vfs.find(&s.0, None).and_then(|k| GSurf::load(&vfs.read(&k)));
            }
        }
        let mut curve = |path: &str| -> Vec<(f32, f32)> {
            if path.is_empty() {
                return Vec::new();
            }
            match vfs.find(path, None) {
                Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
                None => Vec::new(),
            }
        };
        let mut surf = |path: &str| surfs.iter().find(|s| s.0 == path).and_then(|s| s.1.clone());
        let mut g = GAero::load(&cd, setup_angles(&p), &mut curve, &mut surf);
        if g.maps.is_none() {
            continue;
        }
        n_cars += 1;
        let mut rc = ev_rig(&p, &mut vfs);
        let geo = geo(&p, &g);
        let n = (3.0 / DT) as usize;
        let (mut wl, mut wd) = (Worst::default(), Worst::default());
        let mut trace = Vec::new();
        for s in 0..n {
            let t = s as f64 * DT as f64;
            let ps = Pose {
                hf: geo.ride[0] + 0.008 * (t * std::f64::consts::TAU * 3.0).sin(),
                hr: geo.ride[1] + 0.006 * (t * std::f64::consts::TAU * 3.0 + 1.2).sin(),
                roll: 0.0,
                kmh: 90.0 + 60.0 * t,
                beta: 0.0,
                vy: 0.25 * (t * std::f64::consts::TAU * 3.0).cos(),
                yaw_rate: 0.0,
                pitch_rate: 0.0,
                bump: 0.0,
            };
            let mut st = state(&geo, &ps, rho);
            st.cool = cool4(&p);
            let (fg, _) = g.step(&st, None, s == 0);
            pose(&mut rc, &st);
            let mut fe = DVec3::ZERO;
            // as the rig runs it: aero_wrench once a substep
            rc.aero_settle = s == 0;
            for _ in 0..super::wing_calls_per_step() {
                fe = ev_wrench(&mut rc).0;
            }
            let sc = fg.length().max(5.0);
            wl.add((fe.y - fg.y).abs() / sc, || format!("t {t:.3} lift game {:.1} evoview {:.1} N", fg.y, fe.y));
            wd.add((fe.z - fg.z).abs() / sc, || format!("t {t:.3} drag game {:.1} evoview {:.1} N", fg.z, fe.z));
            if s % 50 == 25 && s < 400 {
                trace.push(format!("{:.0}/{:.0}", -fg.y, -fe.y));
            }
        }
        let bad = wl.e > 0.005 || wd.e > 0.005;
        if bad {
            n_bad += 1;
        }
        println!("AEROXC-D {car}{}: lift {:.3} % at {} | drag {:.3} % at {} | downforce game/evoview every 0.15 s: {}", if bad { " DIFF" } else { "" }, wl.e * 100.0, wl.at, wd.e * 100.0, wd.at, trace.join(" "));
    }
    println!("AEROXC dynamic: {n_cars} cars with body maps, {n_bad} with a difference > 0.5 %");
}

/// FUN_14268b3b0 against rigcar::Wake::at (the length and axis as
/// FUN_14268b540 sets them; positions in floats)
#[test]
#[ignore]
fn aeroxc_wake() {
    let mut worst = 0.0f32;
    let mut n = 0;
    for (gain, speed) in [(1.0f32, 2.0f32), (1.75, 3.0), (1.0, 1.0)] {
        for kmh in [60.0f32, 150.0, 250.0] {
            for dz in [2.0f32, 8.0, 20.0, 45.0, 90.0] {
                for dx in [0.0f32, 1.0, 3.0, 8.0] {
                    for vy in [0.0f32, 1.5] {
                        let vel = Vec3::new(2.0, vy, kmh / 3.6);
                        let pos = Vec3::new(10.0, 0.5, 100.0);
                        let at = pos - vel.normalize() * dz + Vec3::new(dx, 0.0, 0.0);
                        // the game: +0x54 len (double |v| x 0.5 x speed), +0x48 axis -v / |v|
                        let len = ((vel.as_dvec3().length()) * 0.5 * speed as f64) as f32;
                        let ax = (-vel.as_dvec3()).normalize().as_vec3();
                        let d = at - pos;
                        let dist = d.length();
                        let gm = if dist < len {
                            let c = (1.0 / dist) * d.y * ax.y + (1.0 / dist) * d.x * ax.x + (1.0 / dist) * d.z * ax.z;
                            if 0.3 < c { ((1.0 - dist / len) * (c - 0.3)) / 0.7 * gain } else { 0.0 }
                        } else {
                            0.0
                        };
                        let ev = super::Wake { pos, vel, gain, speed }.at(at);
                        worst = worst.max((ev - gm).abs());
                        n += 1;
                    }
                }
            }
        }
    }
    println!("AEROXC wake: {n} points, largest difference {worst:.2e} (of 0..gain)");
    assert!(worst < 1e-4);
}

/// The auto-clutch against the idle, every stock car: where the coast curve
/// crosses zero, EngineData minimum, the clutch's window (ac1/cardata.rs and
/// the car converter keep the clutch open at the idle, as these do)
#[test]
#[ignore]
fn clutch_and_idle() {
    let pkg = pkg_path();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.sort();
    for c in cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &c, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let idle = p.coast.windows(2).find(|w| w[0].1 > 0.0 && w[1].1 <= 0.0).map_or(0.0, |w| w[0].0 + (w[1].0 - w[0].0) * w[0].1 / (w[0].1 - w[1].1));
        println!("CLIDLE\t{c}\t{idle:.0}\t{:.0}\t{:.0}\t{:.0}\t{}", p.idle_rpm, p.clutch.auto_min_rpm, p.clutch.auto_max_rpm, p.clutch.auto_forced);
    }
}

/// Every stock car's tyres: size, radial rate, damping, spin inertia, mass
#[test]
#[ignore]
fn tyre_carcass() {
    let pkg = pkg_path();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.sort();
    for c in cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &c, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        for ax in 0..2 {
            let (Some(s), Some(h)) = (p.tyres[ax].and_then(|t| t.sctm), p.thermal[ax].as_ref()) else { continue };
            println!("CARCASS\t{c}\t{ax}\t{:.3}\t{:.4}\t{:.4}\t{:.0}\t{:.0}\t{:.3}\t{:.1}", h.width, s.radius, h.rim_radius, s.rate, s.damping, s.inertia, s.mass);
        }
    }
}
