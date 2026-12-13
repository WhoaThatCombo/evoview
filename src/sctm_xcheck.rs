//! Numeric cross-check of sctm.rs against the game's own SCTM tyre step,
//! transcribed line by line from the 20261209 client (test only).
//!
//! The game side here is written from the decompile, not from sctm.rs:
//!   - the solver `SCTM::solve` FUN_1427c84a0 (20260907: FUN_1425086e0) and
//!     its helpers: D(Fz) y / x FUN_1427c83d0 / FUN_1427c8360 (f32 powf), the
//!     water factor FUN_1427c7fe0, the slip speed FUN_1427c80c0, the slip-speed
//!     falloff FUN_1427c8170 through the wrappers FUN_1427c8300 (y: +0x6c..+0x7c)
//!     and FUN_1427c8290 (x: +0x80..+0x90), the brush FUN_1427c7ec0, the
//!     combined-slip p-norm FUN_1427c7d80, pow FUN_142617be0;
//!   - the SCTM object's fields as the compound init FUN_14261b140 fills the
//!     tyre's compound slots (defaults from its struct ctor FUN_1426188a0) and
//!     the copy FUN_142622250 moves them into the SCTM at tyre+0x8e8 (SCTM+X =
//!     tyre+0x8e8+X; compound-init local_N = tyre+(0x5a8-N)); proto field ->
//!     message offset from the TyresModelData / SpeedSensitivity / Camber /
//!     Pressure / Thermal parsers (20260907 str__TyresModelData_wearCurve
//!     0x1424fe4a0 and siblings; the Dec loader reads the same offsets).
//!
//! `cargo test --release sctm_xcheck -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path).

use crate::proto::fields;
use crate::sctm::{Input, Sctm};

/// The game's SCTM object, by byte offset (ctor FUN_1427c7ae0, size 0xe8).
struct G {
    f: [f32; 0x3a],
    nc: bool,
    master: bool,
}

impl G {
    fn f(&self, off: usize) -> f32 {
        self.f[off / 4]
    }
    fn r(&self, off: usize) -> f64 {
        self.f[off / 4] as f64
    }
    fn set(&mut self, off: usize, v: f32) {
        self.f[off / 4] = v;
    }
}

fn top(d: &[u8], want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, 0, d.len(), |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

/// proto3: an absent scalar reads 0
fn get(d: &[u8], m: Option<(usize, usize)>, want: u32) -> f32 {
    let Some((a, b)) = m else { return 0.0 };
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
        }
    });
    v
}

/// The compound init FUN_14261b140 + the copy FUN_142622250, for the fields
/// the solver reads.
fn game_load(td: &[u8]) -> G {
    let (md, th, pr, cm, sp, gr) = (top(td, 4), top(td, 5), top(td, 6), top(td, 7), top(td, 8), top(td, 10));
    let m = |f| get(td, md, f);
    let mut g = G { f: [0.0; 0x3a], nc: m(73) != 0.0, master: get(td, sp, 201) != 0.0 };
    // D(Fz) constants: local_2f0 = Dy0 Fz0 / pow(Fz0, lsY), local_2e8 the
    // same with Dx0 (Dx0 0 -> Dy0 x 1.2, DAT_14349ac98), in double, to float
    let (dy0, ls_y, ls_x, fz0) = (m(1), m(3), m(4), m(5));
    let dx0 = if m(2) == 0.0 { dy0 * 1.2 } else { m(2) };
    let fz0d = fz0 as f64;
    g.set(0x8, (dy0 as f64 * fz0d / fz0d.powf(ls_y as f64)) as f32);
    g.set(0xc, ls_y);
    g.set(0x10, (dx0 as f64 * fz0d / fz0d.powf(ls_x as f64)) as f32);
    g.set(0x14, ls_x);
    g.set(0x18, fz0);
    // friction_limit_angle (0 -> 7.5, DAT_14604a020), x 0.017453 (DAT_146035850)
    let fla = if m(6) != 0.0 { m(6) as f64 } else { 7.5 };
    g.set(0x1c, (fla * 0.01745299994945526).tan() as f32);
    g.set(0x20, ((m(7) as f64 * fla + fla) * 0.01745299994945526).tan() as f32);
    if m(71) != 0.0 {
        g.set(0x24, m(60));
        g.set(0x28, m(70) * m(60) + m(60));
    }
    // camber: f1 gain; dcamber0/1 (either 0 -> 0.1 / -0.8); f8/f9 the x pair
    g.set(0x2c, get(td, cm, 1));
    let (dc0, dc1) = (get(td, cm, 4), get(td, cm, 5));
    let (dc0, dc1) = if dc0 == 0.0 || dc1 == 0.0 { (0.1, -0.8) } else { (dc0, dc1) };
    g.set(0x30, dc0);
    g.set(0x34, dc1);
    g.set(0x38, get(td, cm, 8));
    g.set(0x3c, get(td, cm, 9));
    g.set(0x40, m(8)); // cfXmult, raw
    g.set(0x44, get(td, pr, 1)); // pressure_limit_angle_gain, raw
    g.set(0x48, if m(9) != 0.0 { m(9) + 1.0 } else { 1.0 });
    g.set(0x4c, get(td, gr, 1));
    g.set(0x50, get(td, gr, 2));
    g.set(0x54, get(td, gr, 3));
    g.set(0x58, m(10));
    g.set(0x5c, if m(13) != 0.0 { m(13).clamp(0.0, 1.0) } else { 0.75 });
    g.set(0x60, if m(16) != 0.0 { m(16) } else { 0.01 }); // grainFactor: struct default 0.01
    // speed sensitivity, raw: mu0T, muTSens, muSpeedSens, TrefMuT, ref_speed; then the _x set
    for (o, f) in [(0x6c, 11), (0x70, 12), (0x74, 9), (0x78, 13), (0x7c, 8), (0x80, 112), (0x84, 115), (0x88, 114), (0x8c, 116), (0x90, 113)] {
        g.set(o, get(td, sp, f));
    }
    g.set(0xa0, get(td, th, 27));
    g.set(0xa4, get(td, th, 28));
    g.set(0xa8, m(22));
    g.set(0xac, m(21));
    g.set(0xb0, m(20));
    g.set(0xb4, if m(23) >= 1.0 { m(23) } else { 3.0 });
    g.set(0xbc, m(74));
    g.set(0xc0, m(75));
    g.set(0xc4, m(76));
    g.set(0xc8, m(77));
    if m(79) != 0.0 {
        for (o, f) in [(0xd0, 80), (0xd4, 81), (0xd8, 82), (0xdc, 83), (0xe0, 84), (0xe4, 85)] {
            g.set(o, m(f));
        }
    }
    g
}

/// FUN_142617be0: pow(x, (double)e)
fn powe(x: f64, e: f32) -> f64 {
    x.powf(e as f64)
}

/// FUN_1427c7d80: (|a|^e + |b|^e)^(1/e), euclidean when e <= 0 or e == 2
fn pnorm(e: f32, a: f64, b: f64) -> f64 {
    if 0.0 < e && e != 2.0 {
        (powe(a.abs(), e) + powe(b.abs(), e)).powf(1.0 / e as f64)
    } else {
        (a * a + b * b).sqrt()
    }
}

/// FUN_1427c83d0 / FUN_1427c8360, in f32: powf(Fz, ls) K / Fz
fn dfz(k: f32, ls: f32, fz: f64) -> f64 {
    let f = fz as f32;
    if f != 0.0 { (f.powf(ls) * k / f) as f64 } else { 0.0 }
}

/// FUN_1427c7ec0(D, k, s, rate, exp, min); +0xb4 the brush exponent
fn brush(g: &G, d: f64, k: f64, s: f64, rate: f64, ex: f64, min: f64) -> f64 {
    let x = 1.0 - k * s;
    if 1.0 / k < s {
        if 0.0 < rate && 0.0 < ex {
            return ((1.0 - min) / (((s - 1.0 / k) * rate).powf(ex) + 1.0) + min) * d;
        }
        return d;
    }
    let sign = if x <= 0.0 { if x < 0.0 { -1.0 } else { 0.0 } } else { 1.0 };
    (1.0 - powe(x, g.f(0xb4)) * sign) * d
}

/// FUN_1427c8170(v, D, T, mu0T, sens, Tsens, Tref, ref_speed), result to float
#[allow(clippy::too_many_arguments)]
fn falloff(v: f64, d: f64, t: f32, mu0t: f32, sens: f32, tsens: f32, tref: f32, refs: f32) -> f64 {
    if 0.0 < v {
        let den = ((t - tref) * tsens + refs).max(0.0) as f64 + 9.999999747378752e-05;
        let x = (v / den).abs();
        let gg = ((-x).exp() + x).ln();
        let keep = mu0t as f64 * d;
        return ((-(gg * sens as f64 * gg * sens as f64)).exp() * (d - keep) + keep) as f32 as f64;
    }
    d as f32 as f64
}

/// FUN_1427c7fe0(+0x4c + p13, p12, p1, p2, p4), all float
fn water(g: &G, groove: f32, wet: f32, a: f32, sr: f32, v: f32) -> f64 {
    let q = (groove - a.abs() * g.f(0x50) - sr.abs() * g.f(0x54)).min(1.0).max(0.0);
    let f = 1.0 - (1.0 - q) * 0.025 * wet * v;
    f.min(1.0).max(0.0) as f64
}

/// SCTM::solve, FUN_1427c84a0. p[] as the tyre step FUN_14261ca80 fills it
/// (local_208..): 0 Fz, 1 slip angle, 2 slip ratio, 3 camber, 4 |v|, 5 grip,
/// 7 patch length, 8 grain, 9 blister, 10 P/ideal-1, 11 AI flag, 12 wet,
/// 13 dirt term, 14 tread T, 15 core T, 16 load spread, 17 master curve.
/// out: 0 Fy, 1 Fx, 2 Mz, 3 trail, 4 nd, 5 ky sy, 6 Dy, 7 Dx, 8 slip sum,
/// 9 Cy, 10 Cx.
fn game_solve(g: &G, p: &[f64; 18]) -> [f64; 11] {
    let mut o = [0.0f64; 11];
    let fz = p[0];
    if fz <= 0.0 || (p[1] == 0.0 && p[2] == 0.0 && p[3] == 0.0) {
        return o;
    }
    let cam = g.r(0x2c) * p[3]; // dVar8
    let a = cam + p[1]; // dVar15
    let sy = a.sin() / a.cos().abs().max(0.2); // dVar11
    let fzc = fz * p[16]; // dVar36
    let bl = (p[9] * 0.01).max(0.0).min(1.0) * 0.2 + 1.0; // dVar42
    let mut dy = dfz(g.f(0x8), g.f(0xc), fzc) / bl;
    let dx0 = dfz(g.f(0x10), g.f(0x14), fzc);
    let mut dx = (dx0 / bl) * p[5];
    if p[2] < 0.0 {
        dx *= g.r(0x48);
    }
    let mut gc = p[3].abs();
    if (0.0 <= p[3] && 0.0 <= a) || (p[3] <= 0.0 && a <= 0.0) {
        gc = -gc;
    }
    let cy = g.r(0x30) * gc - g.r(0x34) * gc * gc;
    let cy = if cy <= -1.0 { -0.9 } else { cy };
    dy = (p[5] * dy) / (cy + 1.0);
    let cx = g.r(0x38) * gc - g.r(0x3c) * gc * gc;
    let cx = if cx <= -1.0 { -0.9 } else { cx };
    dx /= cx + 1.0;
    if 0.0 < p[12] {
        let w = water(g, (g.r(0x4c) + p[13]) as f32, p[12] as f32, p[1] as f32, p[2] as f32, p[4] as f32);
        dy *= w;
        dx *= w;
    }
    let ai = p[11] != 0.0;
    let dl = (fz * p[16] - g.r(0x18)) / g.r(0x18);
    let gs = g.r(0x5c) * (p[5] - 1.0) + 1.0;
    let st = if !ai { ((1.0 - p[15] / g.r(0xa0)) * g.r(0xa4)).exp() } else { 1.0 };
    let pk = g.r(0x44) * p[10] + 1.0;
    let ky = ((1.0 / (((g.f(0x20) - g.f(0x1c)) as f64 * dl + g.r(0x1c)) * gs)) * pk * st) / (g.r(0x60) * p[8] + 1.0);
    let kx = if g.f(0x24) <= 0.0 {
        g.r(0x40) * ky
    } else {
        (1.0 / (((g.f(0x28) - g.f(0x24)) as f64 * dl + g.r(0x24)) * gs)) * pk
    };
    o[9] = g.r(0xb4) * ky * dy * fz;
    o[10] = kx * g.r(0xb4) * dx * fz;
    let s = pnorm(g.f(0x58), p[2], sy);
    if !g.master {
        // FUN_1427c80c0
        let v = ((g.r(0x2c) * p[3] + p[1]).sin() * p[4]).powi(2) + (p[1].cos() * p[4] * p[2]).powi(2);
        let v = v.sqrt();
        if !ai {
            dy = falloff(v, dy, p[14] as f32, g.f(0x6c), g.f(0x74), g.f(0x70), g.f(0x78), g.f(0x7c));
            dx = falloff(v, dx, p[14] as f32, g.f(0x80), g.f(0x88), g.f(0x84), g.f(0x8c), g.f(0x90));
        }
    } else {
        let m = s.clamp(0.0, 1.0) * (p[17] - 1.0) + 1.0;
        dx *= m;
        dy *= m;
    }
    let (fy, fx);
    if !g.nc {
        let by = brush(g, dy, ky, s, g.r(0xd4), g.r(0xd8), g.r(0xd0));
        if 0.0 < s {
            let bx = brush(g, dx, kx, s, g.r(0xe0), g.r(0xe4), g.r(0xdc));
            fy = (sy / s) * by * fz;
            fx = bx * (p[2] / s) * fz;
        } else {
            fy = 0.0;
            fx = 0.0;
        }
    } else {
        let ys = pnorm(g.f(0x58), g.r(0xc4) * p[2], sy);
        let xs = pnorm(g.f(0x58), p[2], g.r(0xbc) * sy);
        let cut_y = (p[2].abs() * g.r(0xc8)).min(0.99);
        let by = brush(g, dy, ky, s, g.r(0xd4), g.r(0xd8), g.r(0xd0));
        fx = if xs <= 0.0 {
            0.0
        } else {
            let bx = brush(g, dx, kx, s, g.r(0xe0), g.r(0xe4), g.r(0xdc));
            bx * (1.0 - (sy.abs() * g.r(0xc0)).min(0.99)) * (p[2] / xs) * fz
        };
        fy = if 0.0 < ys { (1.0 - cut_y) * by * (sy / ys) * p[0] } else { 0.0 };
    }
    let nd = s * ky;
    o[0] = fy;
    o[1] = fx;
    o[5] = ky * sy;
    o[4] = nd;
    o[8] = (p[1].abs() + cam.abs()).tan() + p[2].abs();
    let t = (1.0 - g.r(0xac) * nd).max(0.0).min(1.0) as f32;
    let trail = p[4].max(0.0).min(1.0)
        * (((3.0f32 - (t + t)) * t * t) as f64 * (g.f(0xa8) + 1.0f32) as f64 - g.r(0xa8))
        * p[7]
        * g.r(0xb0);
    o[6] = dy;
    o[7] = dx;
    o[2] = -fy * trail;
    o[3] = trail;
    o
}

/// The caller's carcass-mode secant cap on the slip stiffnesses
/// (FUN_14261ca80 under DAT_14673e218, threshold 0.001): what evoview's
/// Output c_y / c_x hold.
fn game_c(g: &G, p: &[f64; 18], o: &[f64; 11]) -> (f64, f64) {
    let (mut cy, mut cx) = (o[9], o[10]);
    let ta = (g.r(0x2c) * p[3] + p[1]).tan().abs();
    if 0.001 < ta {
        cy = cy.min(o[0].abs() / ta);
    }
    if 0.001 < p[2].abs() {
        cx = cx.min(o[1].abs() / p[2].abs());
    }
    (cy, cx)
}

#[derive(Clone, Copy)]
struct Cond {
    name: &'static str,
    temp: f32,
    core: f32,
    pressure: f32,
    speed: f32,
    grip: f32,
    wet: f32,
    conc: f32,
    grain: f32,
    blister: f32,
}

const N: Cond = Cond { name: "nominal", temp: 80.0, core: 80.0, pressure: 0.0, speed: 30.0, grip: 1.0, wet: 0.0, conc: 1.0, grain: 0.0, blister: 0.0 };
const CONDS: [Cond; 6] = [
    N,
    Cond { name: "nominal-fast", speed: 60.0, ..N },
    Cond { name: "hot", temp: 110.0, core: 105.0, pressure: 0.12, grip: 0.97, ..N },
    Cond { name: "cold", temp: 40.0, core: 45.0, pressure: -0.08, speed: 15.0, grip: 0.9, ..N },
    Cond { name: "wet", speed: 40.0, wet: 0.7, grip: 0.8, ..N },
    Cond { name: "uneven-worn", conc: 1.3, grain: 6.0, blister: 25.0, speed: 45.0, ..N },
];

fn inputs(t: &Sctm, c: &Cond, fz: f32, a: f32, sr: f32, cam: f32) -> (Input, [f64; 18]) {
    let patch = t.patch_len(fz);
    let i = Input { fz, alpha: a, sr, camber: cam, speed: c.speed, grip: c.grip, temp: c.temp, core_temp: c.core, trail_base: patch, pressure: c.pressure, wet: c.wet, conc: c.conc, grain: c.grain, wear: c.blister, ..Default::default() };
    let mut p = [0.0f64; 18];
    p[0] = fz as f64;
    p[1] = a as f64;
    p[2] = sr as f64;
    p[3] = cam as f64;
    p[4] = c.speed as f64;
    p[5] = c.grip as f64;
    p[7] = patch as f64;
    p[10] = c.pressure as f64;
    p[14] = c.temp as f64;
    p[15] = c.core as f64;
    p[8] = c.grain as f64;
    p[9] = c.blister as f64;
    p[12] = c.wet as f64;
    p[16] = c.conc as f64;
    (i, p)
}

/// error relative to the larger of the game's value and a floor
fn rel(a: f64, b: f64, floor: f64) -> f64 {
    (a - b).abs() / b.abs().max(floor)
}

#[derive(Default, Clone, Copy)]
struct Worst {
    e: f64,
    at: (f32, f32, f32, f32, usize),
    ev: f64,
    gm: f64,
}

impl Worst {
    fn add(&mut self, e: f64, at: (f32, f32, f32, f32, usize), ev: f64, gm: f64) {
        if e > self.e || e.is_nan() {
            *self = Worst { e: if e.is_nan() { f64::INFINITY } else { e }, at, ev, gm };
        }
    }
    fn show(&self, what: &str) -> String {
        let (fz, a, sr, cam, c) = self.at;
        format!("{what} {:.4}% (fz {fz:.0} a {:.1} sr {sr:.2} cam {:.1} {}: evoview {:.2} game {:.2})", self.e * 100.0,
            a.to_degrees(), cam.to_degrees(), CONDS[c].name, self.ev, self.gm)
    }
}

/// peak lateral mu at load (sr 0, camber `cam`), over 0..20 deg in 0.05 steps
fn peak_mu(f: &dyn Fn(f32) -> f64, fz: f32) -> (f64, f32) {
    let mut best = (0.0, 0.0);
    for k in 1..=400 {
        let a = (k as f32 * 0.05).to_radians();
        let m = f(a) / fz as f64;
        if m > best.0 {
            best = (m, a.to_degrees());
        }
    }
    best
}

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

#[test]
fn game_solver_transcription_sanity() {
    // a synthetic compound through both: protects the transcription itself
    // when the package is not around
    let mut g = G { f: [0.0; 0x3a], nc: false, master: false };
    g.set(0x8, (1.5f64 * 4000.0 / 4000f64.powf(0.85)) as f32);
    g.set(0xc, 0.85);
    g.set(0x18, 4000.0);
    g.set(0x1c, 8f32.to_radians().tan());
    g.set(0x20, 9f32.to_radians().tan());
    g.set(0x5c, 0.75);
    g.set(0xb4, 3.0);
    // TrefFrictionLimitAngle: the game divides by it unguarded (0 -> NaN);
    // every shipped compound sets it
    g.set(0xa0, 80.0);
    let mut p = [0.0; 18];
    p[0] = 4000.0;
    p[1] = 12f64.to_radians();
    p[5] = 1.0;
    p[16] = 1.0;
    let o = game_solve(&g, &p);
    assert!((o[0] - 1.5 * 4000.0).abs() < 1.0, "{o:?}");
}

#[test]
#[ignore]
fn sctm_xcheck() {
    let pkg = crate::pkg::Package::open_filtered(&pkg_path(), &[r"content\cars\common_phsx\tyres", r"content\cars\ks_bmw_m4_gt3", r"content\cars\ks_mazda_mx5_na"])
        .expect("content.kspkg (set EVOVIEW_PKG)");
    // the two cars' compounds: every .tyre name their files mention
    let mut mine: Vec<(String, String)> = Vec::new();
    for car in ["ks_bmw_m4_gt3", "ks_mazda_mx5_na"] {
        let mut keys: Vec<_> = pkg.by_path.keys().filter(|k| k.contains(&format!("cars\\{car}\\"))).cloned().collect();
        keys.sort();
        for k in keys {
            let d = pkg.read(pkg.by_path[&k]);
            let txt = String::from_utf8_lossy(&d).to_lowercase();
            for w in txt.split(|c: char| !(c.is_ascii_alphanumeric() || "_./\\".contains(c))).filter(|w| w.ends_with(".tyre")) {
                let w = w.rsplit(['/', '\\']).next().unwrap().to_string();
                if !mine.iter().any(|(c, x)| c == car && *x == w) {
                    mine.push((car.to_string(), w));
                }
            }
        }
    }
    for (c, w) in &mine {
        println!("XCHECK car {c} uses {w}");
    }
    let mut keys: Vec<_> = pkg.by_path.keys().filter(|k| k.ends_with(".tyre")).cloned().collect();
    keys.sort();
    let deg = |d: f32| d.to_radians();
    let (mut n_bad, mut n) = (0, 0);
    for k in &keys {
        let td = pkg.read(pkg.by_path[k]);
        let Some(t) = Sctm::from_compound(&td) else { continue };
        let g = game_load(&td);
        let short = k.rsplit('\\').next().unwrap().to_string();
        let focus = mine.iter().any(|(_, w)| *w == short);
        // the loader: evoview's fields against the game's slots (1e-4: the
        // game's degree constant is 0.017453, evoview's to_radians exact -
        // tan_peak differs by 1.7e-5 relative, nothing else does)
        let mut ld = Vec::new();
        let mut chk = |name: &str, ev: f32, gm: f32| {
            if (ev - gm).abs() > 1e-4 * gm.abs().max(1.0) {
                ld.push(format!("{name} evoview {ev} game {gm}"));
            }
        };
        chk("K_y +0x8", t.ky, g.f(0x8));
        chk("ls_y +0xc", t.ls_y, g.f(0xc));
        chk("K_x +0x10", t.kx, g.f(0x10));
        chk("ls_x +0x14", t.ls_x, g.f(0x14));
        chk("fz0 +0x18", t.fz0, g.f(0x18));
        chk("tan_peak +0x1c", t.tan_peak, g.f(0x1c));
        chk("tan_peak_loaded +0x20", t.tan_peak_loaded, g.f(0x20));
        chk("sr_peak +0x24", t.sr_peak, g.f(0x24));
        chk("sr_peak_loaded +0x28", t.sr_peak_loaded, g.f(0x28));
        chk("camber_gain +0x2c", t.camber_gain, g.f(0x2c));
        chk("dcamber0 +0x30", t.dcamber0, g.f(0x30));
        chk("dcamber1 +0x34", t.dcamber1, g.f(0x34));
        chk("dcamber0_x +0x38", t.dcamber0_x, g.f(0x38));
        chk("dcamber1_x +0x3c", t.dcamber1_x, g.f(0x3c));
        if t.sr_peak <= 0.0 {
            chk("cf_x_mult +0x40", t.cf_x_mult, g.f(0x40));
        }
        chk("pressure_gain +0x44", t.pressure_gain, g.f(0x44));
        chk("brake_dx +0x48", t.brake_dx, g.f(0x48));
        chk("groove +0x4c", t.groove, g.f(0x4c));
        chk("combined_exp +0x58", t.combined_exp, g.f(0x58));
        chk("grip_slip_factor +0x5c", t.grip_slip_factor, g.f(0x5c));
        chk("grain_factor +0x60", t.grain_factor, g.f(0x60));
        for (nm, ev, o) in [("mu0t", t.falloff_y.mu0t, 0x6c), ("t_sens", t.falloff_y.t_sens, 0x70), ("sens", t.falloff_y.sens, 0x74), ("t_ref", t.falloff_y.t_ref, 0x78), ("ref_speed", t.falloff_y.ref_speed, 0x7c),
                            ("x mu0t", t.falloff_x.mu0t, 0x80), ("x t_sens", t.falloff_x.t_sens, 0x84), ("x sens", t.falloff_x.sens, 0x88), ("x t_ref", t.falloff_x.t_ref, 0x8c), ("x ref_speed", t.falloff_x.ref_speed, 0x90)] {
            chk(&format!("falloff {nm} +0x{o:x}"), ev, g.f(o));
        }
        chk("fla_t_ref +0xa0", t.fla_t_ref, g.f(0xa0));
        chk("fla_t_sens +0xa4", t.fla_t_sens, g.f(0xa4));
        chk("mz_trail_remap +0xa8", t.mz_trail_remap, g.f(0xa8));
        chk("mz_nd_slip_reduction +0xac", t.mz_nd_slip_reduction, g.f(0xac));
        chk("mz_scale +0xb0", t.mz_scale, g.f(0xb0));
        chk("brush_exp +0xb4", t.brush_exp, g.f(0xb4));
        chk("new_combined +0xb8", t.new_combined as u8 as f32, g.nc as u8 as f32);
        chk("fx_shift_sa +0xbc", t.fx_shift_sa, g.f(0xbc));
        chk("fx_scale_sa +0xc0", t.fx_scale_sa, g.f(0xc0));
        chk("fy_shift_sr +0xc4", t.fy_shift_sr, g.f(0xc4));
        chk("fy_scale_sr +0xc8", t.fy_scale_sr, g.f(0xc8));
        chk("post_y min/rate/exp +0xd0..", t.post_y[0] + 10.0 * t.post_y[1] + 100.0 * t.post_y[2], g.f(0xd0) + 10.0 * g.f(0xd4) + 100.0 * g.f(0xd8));
        chk("post_x min/rate/exp +0xdc..", t.post_x[0] + 10.0 * t.post_x[1] + 100.0 * t.post_x[2], g.f(0xdc) + 10.0 * g.f(0xe0) + 100.0 * g.f(0xe4));
        if g.master {
            ld.push("use_master_curve set (not ported)".into());
        }
        // the solver over the grid
        let (mut wy, mut wx, mut wz, mut wcy, mut wcx) = (Worst::default(), Worst::default(), Worst::default(), Worst::default(), Worst::default());
        for (ci, c) in CONDS.iter().enumerate() {
            for fzk in 1..=10 {
                let fz = fzk as f32 * 1000.0;
                for ad in 0..=15 {
                    for srk in -4..=4 {
                        for camd in [-4.0f32, -3.0, -2.0, -1.0, 0.0] {
                            for sgn in [1.0f32, -1.0] {
                                let (a, sr, cam) = (deg(ad as f32) * sgn, srk as f32 * 0.05, deg(camd));
                                let (i, p) = inputs(&t, c, fz, a, sr, cam);
                                let e = t.solve(&i);
                                let gm = game_solve(&g, &p);
                                let at = (fz, a, sr, cam, ci);
                                let fl = 0.01 * fz as f64;
                                wy.add(rel(e.fy as f64, gm[0], fl), at, e.fy as f64, gm[0]);
                                wx.add(rel(e.fx as f64, gm[1], fl), at, e.fx as f64, gm[1]);
                                wz.add(rel(e.mz as f64, gm[2], 0.001 * fz as f64), at, e.mz as f64, gm[2]);
                                let (cy, cx) = game_c(&g, &p, &gm);
                                wcy.add(rel(e.c_y as f64, cy, 1.0), at, e.c_y as f64, cy);
                                wcx.add(rel(e.c_x as f64, cx, 1.0), at, e.c_x as f64, cx);
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
        let bad = ld.len() > 0 || [wy.e, wx.e, wz.e].iter().any(|e| *e > 0.005);
        if bad {
            n_bad += 1;
        }
        if bad || focus {
            println!("XCHECK {short}{}: {} | {} | {} | {} | {}", if focus { " [car]" } else { "" }, wy.show("Fy"), wx.show("Fx"), wz.show("Mz"), wcy.show("Cy"), wcx.show("Cx"));
            for l in &ld {
                println!("XCHECK {short}   loader: {l}");
            }
        }
        if focus {
            // peak lateral mu vs load, both models, at -2 deg camber
            for c in [CONDS[0], CONDS[2], CONDS[5]] {
                let mut line = format!("XCHECK {short} peak mu ({}, cam -2):", c.name);
                for fzk in [1, 2, 3, 4, 5, 6, 7, 8, 10] {
                    let fz = fzk as f32 * 1000.0;
                    let (me, ae) = peak_mu(&|a| t.solve(&inputs(&t, &c, fz, a, 0.0, deg(-2.0)).0).fy as f64, fz);
                    let (mg, ag) = peak_mu(&|a| game_solve(&g, &inputs(&t, &c, fz, a, 0.0, deg(-2.0)).1)[0], fz);
                    line += &format!(" {fzk}k {me:.4}/{mg:.4}@{ae:.1}/{ag:.1}", );
                }
                println!("{line}");
            }
        }
    }
    println!("XCHECK {} compounds, {n} solves, {n_bad} with a difference > 0.5 % or a loader mismatch", keys.len());
}
