//! Numeric cross-check of tyretherm.rs (and the way rigcar.rs drives it)
//! against the game's tyre thermal / pressure / wear / grip-chain code,
//! transcribed from the 20261209 client (test only).
//!
//! The game side is written from the decompile, not from tyretherm.rs:
//!   - TyreThermalModel at tyre+0x6f0: init FUN_14267f700 (12 x 3 patches,
//!     links FUN_14267eee0 = 20260907 FUN_1423eed20), geometry FUN_14267f770
//!     (pi and 2 pi as the floats 3.14159012 / 6.28318548), set-all
//!     FUN_14267fa20 / FUN_14267fba0, column FUN_14267f4c0, contact heat
//!     FUN_14267ebf0, core heat FUN_14267ebd0, step FUN_14267fc00, contact
//!     surface FUN_14267f340, practical FUN_14267f600 -> FUN_14267f220, the
//!     performance curve lookup FUN_142a2b2f0 (f32);
//!   - the tyre around it: rolling resistance (FUN_14261ca80, the block
//!     writing tyre+0x410 / +0x450), tread wear FUN_14261c650, the step's
//!     heat FUN_142626af0, its wrapper FUN_1426268c0 (pressure FUN_1426208d0
//!     + offset - loss), graining / blistering FUN_142625f90, flat spots
//!     FUN_142625e40, blankets FUN_142626df0, the pressure reset FUN_142622a60,
//!     the grip chain FUN_14261fd60 (thermal curve / pressure / wear curve),
//!     the tread under the patch FUN_1426206e0;
//!   - the compound slots as the compound init FUN_14261b140 fills them
//!     (struct defaults FUN_1426188a0) and setCompound FUN_142622250 copies
//!     them (tyre+0x38.. = record+0x300.., thermal floats tyre+0x718.. =
//!     record+0x3a0..; record+X = the init's local_(0x518 - X)).
//! Constants were read from the 20261209 .rdata (0.6 DAT_14673e210, 26
//! DAT_14604a030, 0.16 DAT_146049fa0, 5 psi DAT_1435372b0, 0.05
//! DAT_146039010, 2.5 DAT_1434c8b98, 180 DAT_1460465e8, 30 DAT_143534480,
//! 1.525e-5 / 0.571 / 0.318 / 4 / 0.02624, 3000 N DAT_1435496b8, 65 C the
//! blanket default, 0.05 the rolling resistance load filter).
//!
//! `cargo test --release tyretherm_xcheck -- --ignored --nocapture` (needs
//! the game's content.kspkg; EVOVIEW_PKG overrides the path).
//! EVOVIEW_XCHECK_OLD=1 drives evoview's side the way it was before this
//! check (all the tyretherm switches off).

use crate::proto::fields;
use crate::tyretherm::{Data, Tyre};

fn top(d: &[u8], want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, 0, d.len(), |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

fn sub(d: &[u8], m: Option<(usize, usize)>, want: u32) -> Option<(usize, usize)> {
    let (a, b) = m?;
    let mut hit = None;
    fields(d, a, b, |f, v| {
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

fn get_str(d: &[u8], m: Option<(usize, usize)>, want: u32) -> Option<String> {
    let (a, b) = sub(d, m, want)?;
    std::str::from_utf8(&d[a..b]).ok().filter(|s| !s.is_empty()).map(|s| s.to_string())
}

/// FUN_142a2b2f0: the game's curve lookup, in f32 (clamped at both ends)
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

#[derive(Clone)]
struct Patch {
    t: f64,
    prev: f64,
    q: f64,
    nb: Vec<usize>,
}

/// TyreThermalModel (tyre+0x6f0), by its fields.
#[derive(Clone)]
struct GThermal {
    cols: i32,
    rows: i32,
    p: Vec<Patch>,
    phase: f64,  // +0x20
    core: f64,   // +0x58
    density: f32, // +0x28
    cp: f32,      // +0x2c
    scmr: f32,    // +0x30
    rain: f32,    // +0x34
    cool: f32,    // +0x38
    hp: f32,      // +0x3c
    pts: f32,     // +0x40
    brake: f32,   // +0x44
    imo: f32,     // +0x48
    road_c: f32,  // +0x4c
    cond: f32,    // +0x50
    roll_f: f32,  // +0x54
    curve: Vec<(f32, f32)>, // +0x60
    curve_val: f64, // +0xe8
    practical: f64, // +0xf0
    c_patch: f64, // +0xf8
    c_core: f64,  // +0x100
    area: f64,    // +0x108
    area_nb: f64, // +0x110
    k: f64,       // +0x118
    radius: f64,  // +0x120
    len: f64,     // +0x128
    core_q: f64,  // +0x130
}

impl GThermal {
    /// FUN_14267f700(cols, rows, T0) with the links of FUN_14267eee0
    fn new(cols: i32, rows: i32, t0: f64) -> GThermal {
        let n = (cols * rows) as usize;
        let mut p = vec![Patch { t: t0, prev: 0.0, q: 0.0, nb: Vec::new() }; n];
        let at = |r: i32, c: i32| (cols * r + c) as usize;
        for r in 0..rows {
            for c in 0..cols {
                let i = at(r, c);
                if r > 0 {
                    let j = at(r - 1, c);
                    p[i].nb.push(j);
                    p[j].nb.push(i);
                }
                if c > 0 {
                    let j = at(r, c - 1);
                    p[i].nb.push(j);
                    p[j].nb.push(i);
                }
                if c == cols - 1 {
                    let j = at(r, 0);
                    p[i].nb.push(j);
                    p[j].nb.push(i);
                }
            }
        }
        let mut g = GThermal {
            cols, rows, p, phase: 0.0, core: t0,
            density: 0.0, cp: 0.0, scmr: 0.0, rain: 0.0, cool: 0.0, hp: 0.0, pts: 0.0, brake: 0.0, imo: 0.0, road_c: 0.0, cond: 0.0, roll_f: 0.0,
            curve: Vec::new(), curve_val: 1.0, practical: t0,
            c_patch: 0.0, c_core: 0.0, area: 0.0, area_nb: 0.0, k: 0.0, radius: 0.0, len: 0.0, core_q: 0.0,
        };
        g.geometry(0.2, 0.35, 0.3);
        g
    }

    /// FUN_14267f770(width, radius, rim)
    fn geometry(&mut self, w: f64, r: f64, rim: f64) {
        let pi = 3.141590118408203f64;
        let n = self.p.len() as f64;
        self.radius = r;
        let m = ((r * pi) * r * w - (rim * pi) * rim * w) * 0.27 * self.density as f64;
        self.c_core = ((1.0f32 - self.scmr) as f64 * m * self.cp as f64) / n;
        self.area_nb = (w * 0.01) / self.rows as f64;
        self.c_patch = (self.scmr as f64 * m * self.cp as f64) / n;
        self.len = 1.0 / (1.0 / w + 0.5 / r);
        self.k = self.cond as f64 / 0.02;
        self.area = (r * 6.2831854820251465 * w) / n;
    }

    /// FUN_14267fa20: every patch and the core to `t`, phase 0
    fn set_all(&mut self, t: f64) {
        self.core = t;
        for p in self.p.iter_mut() {
            p.t = t;
        }
        self.phase = 0.0;
    }

    /// FUN_14267fba0 (no phase reset)
    fn set_temps(&mut self, t: f64) {
        self.core = t;
        for p in self.p.iter_mut() {
            p.t = t;
        }
    }

    /// FUN_14267f4c0
    fn col(&self) -> i32 {
        ((self.cols as f64 * self.phase) as i32 as i64 % self.cols as i64) as i32
    }

    fn at(&self, r: i32, c: i32) -> usize {
        (self.cols * r + c) as usize
    }

    /// FUN_14267ebf0(camber, p / ideal - 1, Q, road T)
    fn contact_heat(&mut self, camber: f64, p3: f64, q: f64, road: f64) {
        let c = (self.imo as f64 * camber).clamp(-0.75, 0.75);
        let d12 = p3 * 0.1;
        let d13 = d12 * 0.5;
        let d15 = 1.0 - p3 * 0.5;
        let col = self.col();
        let (a, b, cc) = (self.at(0, col), self.at(1, col), self.at(2, col));
        let d1 = (road - (self.p[b].t + self.p[a].t + self.p[cc].t) / 3.0) * self.road_c as f64 * self.area + q / 3.0;
        self.p[a].q += (((1.0 + c) - d13) * d15).max(0.0) * d1;
        self.p[b].q += ((d12 + 1.0) * d15).max(0.0) * d1;
        self.p[cc].q += (((1.0 - c) - d13) * d15).max(0.0) * d1;
    }

    /// FUN_14267ebd0
    fn add_core(&mut self, q: f64) {
        self.core_q += q;
    }

    /// FUN_14267f340
    fn surface(&self, camber: f64) -> f64 {
        let c = (self.imo as f64 * camber).clamp(-1.0, 1.0);
        let col = self.col();
        ((1.0 - c) * self.p[self.at(2, col)].t + (1.0 + c) * self.p[self.at(0, col)].t + self.p[self.at(1, col)].t) / 3.0
    }

    /// FUN_14267f280
    fn mean(&self) -> f64 {
        self.p.iter().map(|p| p.t).sum::<f64>() / self.p.len() as f64
    }

    /// FUN_14267fc00(dt, omega, camber, -, air, wet, brake radiation)
    fn step(&mut self, dt: f64, om: f64, camber: f64, air: f64, wet: f64, brake: f64) {
        self.phase = ((dt * om) / 6.2831854820251465 + self.phase) % 1.0;
        if self.phase < 0.0 {
            self.phase += 1.0;
        }
        let n = self.p.len() as f64;
        let v = (om * self.radius).abs();
        self.core = self.brake as f64 * brake * dt * 0.001 + (dt * self.core_q) / (n * self.c_core) + self.core;
        self.core_q = 0.0;
        let mut h = 30.0;
        if 1.0 <= v {
            let l = self.len;
            h = ((l * v) / 1.525e-05).powf(0.571) * 0.318 * self.cool as f64 * 4.0 * (0.02624 / l);
        }
        h *= self.rain as f64 * wet + 1.0;
        for p in self.p.iter_mut() {
            p.prev = p.t;
        }
        let prevs: Vec<f64> = self.p.iter().map(|p| p.prev).collect();
        for i in 0..self.p.len() {
            let pr = prevs[i];
            let mut t = (dt * self.p[i].q) / self.c_patch + self.p[i].t;
            self.p[i].q = 0.0;
            let hh = if 180.0 < pr { h * 2.5 } else { h };
            t = ((air - pr) * hh * self.area * dt) / self.c_patch + t;
            for &j in &self.p[i].nb {
                t = ((prevs[j] - pr) * self.k * self.area_nb * dt) / self.c_patch + t;
            }
            self.p[i].t = t;
        }
        let mut sum = 0.0;
        for i in 0..self.p.len() {
            let q = (self.core - prevs[i]) * self.k * self.area * dt;
            self.p[i].t += q / self.c_patch;
            sum += q;
        }
        self.core -= sum / self.c_core;
        // +0xe0 is set by the init: the practical temperature and the curve
        self.practical = (self.surface(camber) - self.core) * self.pts as f64 + self.core;
        if !self.curve.is_empty() {
            self.curve_val = lut(&self.curve, self.practical as f32) as f64;
        }
    }
}

/// The game's tyre, for the parts around the thermal model.
#[derive(Clone)]
struct GTyre {
    th: GThermal,
    radius: f32,
    fz0: f32,      // +0xe0
    rr0: f32,      // +0xe4
    rr1: f32,      // +0xe8
    rr_slip: f32,  // +0xec
    rr_pgain: f32, // +0x104
    gain_d: f32,   // +0x108
    ideal: f32,    // +0x10c
    p_ref: f32,    // +0x110
    tread0: f32,   // +0x94
    tread_k: f32,  // +0x98
    flat_k: f32,   // +0xb0
    soft: f32,     // +0x84
    t_lo: f32,     // +0x50
    t_hi: f32,     // +0x54
    t_hold: f32,   // +0x78
    blanket: f32,  // +0x80
    g_gamma: f32,  // +0x58
    sa_gamma: f32, // +0x5c
    sa_th: f32,    // +0x60
    sa_gain: f32,  // +0x64
    b_gamma: f32,  // +0x68
    g_gain: f32,   // +0x6c
    b_gain: f32,   // +0x70
    wear_imo: f32, // +0x35c
    wear_curve: Vec<(f32, f32)>, // +0x118 (x 0.01)
    // state
    p: f64,        // +0x488
    p_off: f64,    // +0x480
    p_loss: f64,   // +0x530
    tread: [f64; 3], // +0x4f8..
    grain: f64,    // +0x510
    blister: f64,  // +0x518
    flat: f64,     // +0x528
    rr_f: f64,     // +0x410
    rr_t: f64,     // +0x450
    blanket_on: bool, // +0xab0
}

/// Everything one step feeds the tyre (the same to both sides).
#[derive(Clone, Copy, Debug)]
struct Inp {
    fz: f32,
    d_y: f32,
    v_slip: f32,
    omega: f32,
    speed: f32,
    alpha: f32,
    sr: f32,
    nd: f32,
    imo: f32,
    camber: f32,
    conc: f32,
    slip_sum: f32,
    surf: f32,
    air: f32,
    road: f32,
    wet: f32,
    brake: f32,
}

impl GTyre {
    /// FUN_1426208d0
    fn from_core(&self, air: f64) -> f64 {
        ((self.th.core - air) * 0.6 + air - 26.0) * 0.16
    }

    /// FUN_142622a60(psi, air)
    fn set_pressure(&mut self, psi: f64, air: f64) {
        let d = self.from_core(air);
        self.p = psi;
        self.p_off = psi - d;
    }

    /// FUN_1426206e0
    fn tread_at(&self, camber: f64) -> f64 {
        let c = (self.wear_imo as f64 * camber).clamp(-1.0, 1.0);
        ((1.0 - c) * self.tread[2] + (1.0 + c) * self.tread[0] + self.tread[1]) / 3.0
    }

    /// FUN_14261fd60(tyre, 1.0): the grip chain
    fn grip(&self, camber_probe: f64) -> f64 {
        let g = self.th.curve_val;
        let d1 = (self.p - self.ideal as f64).abs() * self.gain_d as f64 + 1.0;
        let mut r = g / d1;
        if !self.wear_curve.is_empty() {
            r *= lut(&self.wear_curve, self.tread_at(camber_probe) as f32) as f64;
        }
        r
    }

    /// One physics step as the 20261209 tyre runs it (the parts with heat).
    fn step(&mut self, i: &Inp, dt: f64) {
        let fz = i.fz as f64;
        let om = i.omega as f64;
        // FUN_14261ca80, the rolling resistance block
        self.rr_f = (fz - self.rr_f) * 0.05 + self.rr_f;
        if 1.0 < om.abs() {
            let v = om * self.radius as f64;
            let pk = if 0.0 < self.p { (self.ideal as f64 / self.p - 1.0) * self.rr_pgain as f64 + 1.0 } else { 0.0 };
            let sgn = if v > 0.0 { 1.0 } else if v < 0.0 { -1.0 } else { 0.0 };
            let mut c = (v * v * self.rr1 as f64 + self.rr0 as f64) * sgn * pk * 1.0; // x (PE+0x58 wet + 1), dry
            if 20.0 < om.abs() {
                c *= (i.slip_sum as f64).clamp(0.0, 1.0) * self.rr_slip as f64 * pk * 0.001 + 1.0;
            }
            // x max(rrWearMult x tyre+0x4f0 + 1, 0): +0x4f0 is never written
            self.rr_t = 1.0 * -c * self.rr_f * 0.001 * self.radius as f64;
        }
        // tread wear FUN_14261c650 (amount: Fz / Fz0 x treadK x p16 x dt x
        // slip speed x rate x the surface's wear factor x 1e-4; camber = the
        // camber angle +0x3a0)
        if self.tread0 > 0.0 {
            let amount = (fz / self.fz0 as f64) * self.tread_k as f64 * i.conc as f64 * dt * i.v_slip as f64 * 1.0 * 1.0 * 0.0001;
            let cam = i.camber as f64;
            let c = (self.wear_imo as f64 * cam).clamp(-1.0, 1.0);
            let _s = self.th.surface(cam);
            let x = (((0.0f64 * (_s - 60.0)).max(0.0) + 1.0) * (amount / 3.0)).max(0.0);
            self.tread[0] -= (1.0 + c) * x;
            self.tread[1] -= x;
            self.tread[2] -= (1.0 - c) * x;
        }
        let d = i.d_y as f64; // +0x440, FUN_1427c83d0(SCTM, Fz)
        // FUN_142626af0
        let mut q = self.th.hp as f64 * d * fz * i.v_slip as f64;
        q *= i.surf as f64;
        let rolling = (self.rr_t * om).abs() * self.th.roll_f as f64;
        if q.is_finite() && 5.0 <= self.p {
            q += self.th.scmr as f64 * rolling;
            if 0.0 < fz {
                self.th.contact_heat(i.imo as f64, self.p / self.ideal as f64 - 1.0, q, i.road as f64);
                self.th.add_core((1.0 - self.th.scmr as f64) * rolling);
            }
        }
        let air = i.air as f64;
        self.th.step(dt, om, i.imo as f64, air, i.wet as f64, i.brake as f64);
        // FUN_142626df0, PE+0x380 on (the ctor's default)
        if self.blanket_on {
            if i.speed as f64 * 3.6 > 10.0 {
                self.blanket_on = false;
            } else {
                self.th.set_temps(self.t_hold.min(self.blanket) as f64);
            }
        }
        // FUN_1426268c0: the pressure, then graining and flat spots
        self.p = (self.from_core(air) + (self.p_off - self.p_loss)).max(0.0);
        self.grain_step(i, dt);
        // FUN_142625e40
        let speed = i.speed as f64;
        if (om.abs() <= 0.3 || (i.sr as f64) < -0.98) && 3.0 < speed && 0.95 <= i.surf as f64 {
            self.flat += self.flat_k as f64 * speed * fz * i.surf as f64 * 1e-5 * dt * (1.0f32 * self.soft) as f64;
            if 1.0 < self.flat {
                self.p_loss = self.ideal as f64;
                self.flat = 1.0;
            }
        }
    }

    /// FUN_142625f90(dt, speed); the session's wear rate tyre+0x1170 = 1
    fn grain_step(&mut self, i: &Inp, dt: f64) {
        let rate = 1.0f64;
        if !(0.0 < i.fz as f64) {
            return;
        }
        let speed = i.speed as f64;
        let surf = i.surf as f64;
        let nd = (i.nd as f64).min(2.5);
        let core = self.th.core;
        let pg = nd.powf(self.g_gamma as f64);
        if self.t_lo != 0.0 && 0.0 < self.g_gain && core < self.t_lo as f64 && 2.0 < speed && 0.95 <= surf {
            let x = surf * speed * self.g_gain as f64 * (self.t_lo as f64 - core) * 0.0001;
            if x.is_finite() {
                self.grain += pg * dt * x * rate;
            }
        }
        let sa = (i.alpha as f64 * 57.295780181884766).abs().min(20.0);
        let th = self.sa_th as f64;
        if th < sa && self.sa_gain != 0.0 && 0.0 < self.sa_th {
            let k = (sa / th).powf(self.sa_gamma as f64);
            self.grain += k * dt * speed * surf * self.sa_gain as f64 * 0.001 * rate;
        }
        let x = speed * surf * self.g_gain as f64 * 5e-05;
        if x.is_finite() && 0.0 < x {
            self.grain -= pg * dt * x * rate;
        }
        if self.t_hi != 0.0 && 0.0 < self.b_gain && (self.t_hi as f64) < core && 2.0 < speed && 0.95 <= surf {
            let x = (core - self.t_hi as f64) * 0.0001 * surf * speed * self.b_gain as f64;
            if x.is_finite() {
                self.blister += nd.powf(self.b_gamma as f64) * dt * x * rate;
            }
        }
        self.grain = self.grain.clamp(0.0, 100.0);
        self.blister = self.blister.clamp(0.0, 100.0);
    }
}

/// The compound init FUN_14261b140 + setCompound FUN_142622250 + the
/// setup's pressure FUN_142622a60, for the slots above.
fn game_tyre(td: &[u8], curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>, psi: Option<f32>, air: f32) -> GTyre {
    let (ty, md, th, pr, rr) = (top(td, 3), top(td, 4), top(td, 5), top(td, 6), top(td, 9));
    let t = |f| get(td, ty, f);
    let m = |f| get(td, md, f);
    let tt = |f| get(td, th, f);
    // the thermal floats (tyre+0x718..): all raw when density >= 1, else
    // the defaults (FUN_1426188a0 record+0x3a0..; the else branch's own)
    let mut g = GThermal::new(12, 3, air as f64);
    if 1.0 <= tt(110) {
        (g.density, g.cp, g.scmr, g.rain, g.cool, g.hp) = (tt(110), tt(111), tt(112), tt(113), tt(114), tt(115));
        (g.pts, g.brake, g.imo, g.road_c, g.cond) = (tt(23), tt(24), tt(26), tt(116), tt(117));
    } else {
        (g.density, g.cp, g.scmr, g.rain, g.cool, g.hp) = (1100.0, 1800.0, 0.15, 5.0, 1.0, 0.5);
        (g.pts, g.brake, g.imo, g.road_c, g.cond) = (tt(23), tt(24), 0.0, 500.0, 0.29);
    }
    g.roll_f = if 0.0 < tt(118) { tt(118) } else { 1.0 };
    let curve_pts = get_str(td, th, 25).map(|p| curve(&p)).unwrap_or_default();
    // the window off the curve: first x with y >= 1 (default 0), the last
    // from index 1 on (default 9000; the hold temperature 80)
    let t_lo = curve_pts.iter().find(|p| p.1 >= 1.0).map_or(0.0, |p| p.0);
    let last = curve_pts.iter().enumerate().skip(1).rev().find(|(_, p)| p.1 >= 1.0).map(|(_, p)| p.0);
    g.curve = curve_pts;
    let width = if t(1) <= 0.0 { 0.15 } else { t(1) };
    let (radius, rim) = (t(2), t(6));
    let blanket = if 0.0 < t(16) { t(16) } else { 65.0 };
    // setCompound: every temperature to the blanket's, then the geometry
    g.set_all(blanket as f64);
    g.geometry(width as f64, radius as f64, rim as f64);
    let tread0 = { let x = t(8); if (x as f64) < 0.01 { 20.0 } else { x } };
    let wear_curve: Vec<(f32, f32)> = get_str(td, md, 14).map(|p| curve(&p)).unwrap_or_default().into_iter().map(|(x, y)| (x, y * 0.01)).collect();
    let (dy0, ls_y, fz0) = (m(1), m(3), m(5));
    let fz0d = fz0 as f64;
    let ky = (dy0 as f64 * fz0d / fz0d.powf(ls_y as f64)) as f32;
    let soft = ((3000f64.powf(ls_y as f64) * ky as f64) / 3000.0) as f32 - 1.0;
    let mut gt = GTyre {
        th: g, radius, fz0, rr0: get(td, rr, 1), rr1: get(td, rr, 2), rr_slip: get(td, rr, 3),
        rr_pgain: get(td, pr, 2), gain_d: get(td, pr, 4), ideal: get(td, pr, 5), p_ref: get(td, pr, 6),
        tread0, tread_k: t(9), flat_k: t(17), soft: soft.max(0.0), t_lo, t_hi: last.unwrap_or(9000.0), t_hold: last.unwrap_or(80.0), blanket,
        g_gamma: tt(17), sa_gamma: tt(19), sa_th: tt(20), sa_gain: tt(18), b_gamma: tt(22), g_gain: tt(16), b_gain: tt(21),
        wear_imo: m(17), wear_curve,
        p: 0.0, p_off: 0.0, p_loss: 0.0, tread: [tread0 as f64; 3], grain: 0.0, blister: 0.0, flat: 0.0, rr_f: 0.0, rr_t: 0.0, blanket_on: true,
    };
    // setCompound: pressure = pressureReference; then the setup's at the air
    gt.p = gt.p_ref as f64;
    gt.p_off = gt.p_ref as f64;
    gt.set_pressure(psi.unwrap_or(gt.p_ref) as f64, air as f64);
    // before the first step the curve slot holds the curve at the start
    if !gt.th.curve.is_empty() {
        gt.th.practical = gt.th.core;
        gt.th.curve_val = lut(&gt.th.curve, gt.th.core as f32) as f64;
    }
    gt
}

/// evoview's side, driven as rigcar.rs drives it (the order of the calls
/// and the arguments of `RigCar::step`'s tyre block).
struct EvTyre {
    d: Data,
    t: Tyre,
}

impl EvTyre {
    fn new(d: Data, psi: Option<f32>, air: f32) -> EvTyre {
        let mut t = Tyre::new(&d, d.start_t(air), air);
        if let Some(p) = psi {
            t.set_pressure(p);
        }
        EvTyre { d, t }
    }

    fn step(&mut self, i: &Inp, dt: f32) {
        let (d, th) = (&self.d, &mut self.t);
        // the grip the force step used (before this step's heat)
        let grip = i.surf * th.grip(d, i.imo);
        th.rr_update(d, i.fz, i.omega);
        th.heat(d, i.fz, i.d_y, i.surf, grip, i.v_slip, i.omega, i.imo, i.road, 1.0, false);
        th.wear(d, i.fz * i.conc, i.v_slip, i.speed, i.alpha, i.nd, i.camber, i.imo, i.surf, dt);
        th.flat_spot(d, i.omega, i.sr, i.speed, i.fz, i.surf, dt);
        th.slip_sum = i.slip_sum;
        th.brake_heat(d, i.brake, dt);
        th.step(d, dt, i.omega, i.air, i.wet);
        th.blanket(d, i.speed);
    }
}

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// A driving scenario: the inputs at time `t` (s).
struct Scen {
    name: &'static str,
    secs: f32,
    f: fn(f32, f32) -> (f32, f32, f32, f32, f32), // (t, radius) -> (fz, speed m/s, alpha rad, sr, nd)
}

fn corner(kmh: f32, fz: f32, deg: f32) -> (f32, f32, f32, f32, f32) {
    (fz, kmh / 3.6, deg.to_radians(), 0.0, 0.9)
}

const SCENS: [Scen; 6] = [
    Scen { name: "corner 60 km/h", secs: 60.0, f: |_, _| corner(60.0, 5500.0, 6.0) },
    Scen { name: "corner 100 km/h", secs: 60.0, f: |_, _| corner(100.0, 6500.0, 5.0) },
    Scen { name: "corner 220 km/h", secs: 60.0, f: |_, _| corner(220.0, 9500.0, 3.5) },
    Scen { name: "straight 250 km/h", secs: 60.0, f: |_, _| (5000.0, 250.0 / 3.6, 0.002, 0.01, 0.05) },
    Scen { name: "braking 250-80 x10", secs: 60.0, f: |t, _| {
        let s = t % 6.0;
        if s < 3.0 { (8000.0, (250.0 - 170.0 * s / 3.0) / 3.6, 0.0, -0.09, 1.0) } else { (4500.0, (80.0 + 170.0 * (s - 3.0) / 3.0) / 3.6, 0.0, 0.04, 0.4) }
    } },
    Scen { name: "pad: 8 s stand, launch, lap-ish", secs: 120.0, f: |t, _| {
        if t < 8.0 { return (4000.0, 0.0, 0.0, 0.0, 0.0) }
        let s = (t - 8.0) % 30.0;
        if s < 10.0 { (4500.0, (40.0 + 21.0 * s) / 3.6, 0.0, 0.06, 0.6) }
        else if s < 13.0 { (8000.0, (250.0 - 50.0 * (s - 10.0)) / 3.6, 0.0, -0.1, 1.0) }
        else if s < 25.0 { (6500.0, 100.0 / 3.6, 5.5f32.to_radians(), 0.0, 1.0) }
        else { (4500.0, (100.0 + 30.0 * (s - 25.0)) / 3.6, 0.0, 0.08, 0.7) }
    } },
];

fn inputs(t: f32, s: &Scen, radius: f32, sctm: &crate::sctm::Sctm, air: f32, road: f32) -> Inp {
    let (fz, v, alpha, sr, nd) = (s.f)(t, radius);
    // the patch's slip speed: lateral v sin a, longitudinal SR v
    let v_slip = ((v * alpha.sin()).powi(2) + (sr * v).powi(2)).sqrt();
    let omega = v * (1.0 + sr) / radius;
    Inp {
        fz, d_y: sctm.d_y(fz), v_slip, omega, speed: v, alpha, sr, nd, imo: 0.006, camber: -3.5f32.to_radians(), conc: 1.1,
        slip_sum: alpha.abs().tan() + sr.abs(), surf: 1.0, air, road, wet: 0.0, brake: if sr < -0.05 { 30000.0 } else { 0.0 },
    }
}

#[derive(Default)]
struct Worst {
    e: f64,
    at: String,
}

impl Worst {
    fn add(&mut self, ev: f64, gm: f64, floor: f64, at: impl FnOnce() -> String) {
        let e = (ev - gm).abs() / gm.abs().max(floor);
        if e > self.e || !e.is_finite() {
            self.e = if e.is_finite() { e } else { f64::INFINITY };
            self.at = at();
        }
    }
}

#[test]
fn game_thermal_transcription_sanity() {
    // a lone thermal model, no heat in: it settles to the air from both sides
    let mut g = GThermal::new(12, 3, 80.0);
    (g.density, g.cp, g.scmr, g.cool, g.cond) = (1300.0, 1600.0, 0.2, 1.3, 0.2);
    g.geometry(0.3, 0.34, 0.23);
    for _ in 0..(600.0 / 0.003) as usize {
        g.step(0.003, 80.0, 0.0, 25.0, 0.0, 0.0);
    }
    assert!((g.core - 25.0).abs() < 5.0 && (g.mean() - 25.0).abs() < 5.0, "{} {}", g.core, g.mean());
    // each patch links to 3 or 4 others (rows: 1-2 across, 2 round)
    assert!(g.p.iter().all(|p| p.nb.len() == 3 || p.nb.len() == 4));
}

#[test]
#[ignore]
fn tyretherm_xcheck() {
    let pkg = crate::pkg::Package::open_filtered(&pkg_path(), &[r"content\cars\common_phsx", r"content\cars\ks_bmw_m4_gt3", r"content\cars\ks_mazda_mx5_na", r"content\cars\ks_ferrari_296_gt3"])
        .expect("content.kspkg (set EVOVIEW_PKG)");
    let old = crate::envc::var_os("EVOVIEW_XCHECK_OLD").is_some();
    let (air, road) = (26.0f32, 30.0f32);
    let mut curve = |p: &str| -> Vec<(f32, f32)> {
        let want = p.to_lowercase().replace('/', "\\");
        let file = want.rsplit('\\').next().unwrap_or(&want).to_string();
        let k = pkg.by_path.keys().find(|k| **k == want || k.ends_with(&format!("\\{want}"))).or_else(|| pkg.by_path.keys().find(|k| k.ends_with(&format!("\\{file}"))));
        k.map(|k| crate::carphys::read_curve(&pkg.read(pkg.by_path[k]))).unwrap_or_default()
    };
    let focus = ["slick_325_680_18.tyre", "slick_325_705_18.tyre", "road_185_60_14_li82.tyre"];
    let mut keys: Vec<_> = pkg.by_path.keys().filter(|k| k.ends_with(".tyre")).cloned().collect();
    keys.sort();
    let (mut n_bad, mut n_cmp, mut n_none) = (0, 0, 0);
    let dt = 0.003f32;
    let mut all = vec![(0.0f64, String::new()); 7];
    for k in &keys {
        let td = pkg.read(pkg.by_path[k]);
        let short = k.rsplit('\\').next().unwrap().to_string();
        let Some(sctm) = crate::sctm::Sctm::from_compound(&td) else { continue };
        let Some(mut d) = Data::read(&td, &mut curve) else {
            n_none += 1;
            println!("XCHECK {short}: evoview has no thermal model (no TyresThermalPatchData density); the game runs its defaults");
            continue;
        };
        if old {
            (d.heat_game, d.rr_dec, d.wear_heat_old, d.flat_game, d.ptemp_game, d.blanket_hold, d.f32_pi) = (false, false, true, false, false, false, false);
        }
        let is_focus = focus.contains(&short.as_str());
        // the loader: evoview's slots against the game's
        let g0 = game_tyre(&td, &mut curve, None, air);
        let mut ld = Vec::new();
        let mut chk = |name: &str, ev: f64, gm: f64| {
            if (ev - gm).abs() > 1e-5 * gm.abs().max(1.0) {
                ld.push(format!("{name} evoview {ev} game {gm}"));
            }
        };
        let gt = &g0.th;
        chk("density +0x28", d.density as f64, gt.density as f64);
        chk("specific_heat +0x2c", d.specific_heat as f64, gt.cp as f64);
        chk("scmr +0x30", d.surface_core_mass_ratio as f64, gt.scmr as f64);
        chk("cool_factor_rain +0x34", d.cool_factor_rain as f64, gt.rain as f64);
        chk("cool_factor +0x38", d.cool_factor as f64, gt.cool as f64);
        chk("heat_partition +0x3c", d.heat_partition as f64, gt.hp as f64);
        chk("practicalTempSource +0x40", d.practical_temp_source as f64, gt.pts as f64);
        chk("brakeTransfer +0x44", d.brake_transfer as f64, gt.brake as f64);
        chk("contactIMO +0x48", d.contact_imo as f64, gt.imo as f64);
        chk("road_conduction +0x4c", d.road_conduction as f64, gt.road_c as f64);
        chk("conductivity +0x50", d.conductivity as f64, gt.cond as f64);
        chk("rolling_factor +0x54", d.rolling_factor as f64, gt.roll_f as f64);
        chk("rim radius tyre+0x74", d.rim_radius as f64, { let r = get(&td, top(&td, 3), 6); r as f64 });
        chk("blanket tyre+0x80", d.blanket.max(0.0) as f64, if d.blanket > 0.0 { g0.blanket as f64 } else { 0.0 });
        chk("tread tyre+0x94", d.tread_mm as f64, g0.tread0 as f64);
        chk("t_lo tyre+0x50", d.t_lo as f64, g0.t_lo as f64);
        chk("softness tyre+0x84", d.softness as f64, g0.soft as f64);
        chk("start temperature (setCompound)", d.start_t(air) as f64, g0.blanket as f64);
        chk("blanket hold tyre+0x78 / +0x80", d.hold_t as f64, g0.t_hold.min(g0.blanket) as f64);
        if d.t_hi != 0.0 || g0.t_hi != 9000.0 {
            chk("t_hi tyre+0x54", d.t_hi as f64, g0.t_hi as f64);
        }
        let ev_rim = d.rim_radius;
        // the scenarios
        let mut lines = Vec::new();
        let mut bad = !ld.is_empty();
        for s in &SCENS {
            let mut g = game_tyre(&td, &mut curve, None, air);
            let mut e = EvTyre::new(d.clone(), None, air);
            let (mut wc, mut ws, mut wp, mut wpr, mut wg, mut wtr, mut wgr) = (Worst::default(), Worst::default(), Worst::default(), Worst::default(), Worst::default(), Worst::default(), Worst::default());
            let n = (s.secs / dt) as usize;
            let mut fin = String::new();
            for st in 0..n {
                let tm = st as f32 * dt;
                let i = inputs(tm, s, d.radius, &sctm, air, road);
                g.step(&i, dt as f64);
                e.step(&i, dt);
                if st < 2 {
                    continue;
                }
                let at = || format!("t {tm:.2}");
                wc.add(e.t.core, g.th.core, 1.0, at);
                ws.add(e.t.mean() as f64, g.th.mean(), 1.0, at);
                wp.add(e.t.pressure_raw_pub() as f64, g.p, 1.0, at);
                wpr.add(e.t.practical(&e.d, i.imo) as f64, g.th.practical, 1.0, at);
                wg.add(e.t.grip(&e.d, i.imo) as f64, g.grip(i.imo as f64), 0.01, at);
                wtr.add(e.t.tread.iter().sum::<f32>() as f64 / 3.0, g.tread.iter().sum::<f64>() / 3.0, 0.1, at);
                wgr.add(e.t.grain as f64, g.grain, 1.0, at);
                if st == n - 1 {
                    fin = format!("end: core {:.2}/{:.2} surf {:.2}/{:.2} prac {:.2}/{:.2} P {:.3}/{:.3} grip {:.4}/{:.4} grain {:.3}/{:.3}",
                        e.t.core, g.th.core, e.t.mean(), g.th.mean(), e.t.practical(&e.d, i.imo), g.th.practical, e.t.pressure_raw_pub(), g.p, e.t.grip(&e.d, i.imo), g.grip(i.imo as f64), e.t.grain, g.grain);
                }
                n_cmp += 1;
            }
            for (g, w) in all.iter_mut().zip([&wc, &ws, &wp, &wpr, &wg, &wtr, &wgr]) {
                if w.e > g.0 {
                    *g = (w.e, format!("{short} {}", s.name));
                }
            }
            let worst = [&wc, &ws, &wp, &wpr, &wg, &wtr, &wgr].iter().map(|w| w.e).fold(0.0, f64::max);
            if worst > 0.005 {
                bad = true;
            }
            lines.push(format!("  {:32} max diff: core {:.3}% ({}) surf {:.3}% P {:.3}% prac {:.3}% grip {:.3}% ({}) tread {:.3}% grain {:.3}% | {fin}",
                s.name, wc.e * 100.0, wc.at, ws.e * 100.0, wp.e * 100.0, wpr.e * 100.0, wg.e * 100.0, wg.at, wtr.e * 100.0, wgr.e * 100.0));
        }
        let _ = ev_rim;
        if bad {
            n_bad += 1;
        }
        if bad || is_focus {
            println!("XCHECK {short}{}{}", if is_focus { " [car]" } else { "" }, if bad { " DIFF" } else { "" });
            for l in &ld {
                println!("XCHECK {short}   loader: {l}");
            }
            for l in &lines {
                println!("XCHECK {short}{l}");
            }
        }
    }
    for (n, (e, at)) in ["core", "mean surface", "pressure", "practical T", "grip chain", "tread", "grain"].iter().zip(&all) {
        println!("XCHECK worst {n}: {:.3} % ({at})", e * 100.0);
    }
    println!("XCHECK {} compounds, {n_cmp} compared steps, {n_bad} with a difference > 0.5 % or a loader mismatch, {n_none} without a thermal model in evoview ({})",
        keys.len(), if old { "evoview as before" } else { "evoview now" });
}
