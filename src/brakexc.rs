//! Numeric cross-check of evoview's brakes and driver aids against the
//! game's code, transcribed from the 20261209 client (test only).
//!
//! The game side is written from the decompile, not from evophys.rs:
//!   - the brake system (car+0x6938): init FUN_1425347a0 (total torque
//!     +0x410 = BrakesData f1, base bias +0 = f2 x 0.01, handbrake +0x10 =
//!     f3, ebbMode +0x414, mode 1's multiplier +0x418 = max(f11, 1.1),
//!     ebbMinSpeed +0x41c), the compounds FUN_1425343c0 / FUN_142533c10
//!     (conduction +0x7c0 = k A / thickness, radiation +0x7d0 = 5.67e-8 e A,
//!     convection +0x7e0 = A x coolTransfer, or x the setup's duct
//!     FUN_142534dd0), the reset FUN_142534b90 (discs at the air, pads and
//!     discs at their mm);
//!   - the brake step FUN_142535110 (EBB, the bias clamped to +0x3f0 /
//!     +0x3f4, the worn pad's pedal curve FUN_142534ad0 of the FL and RL
//!     pads, front / rear torque into wheel+0x1c40, the handbrake into
//!     wheel+0x1c48, the steer-brake controller), ESP's per-wheel request
//!     FUN_142534ce0, the discs FUN_142535de0 = wear FUN_1425359a0 (only with
//!     the player flag +0x400) + heat FUN_142535560 (fade in place, heat,
//!     cooling, radiation, core);
//!   - the wheel's brake torque max(wheel+0x1c48, ABS multiplier
//!     wheel+0x2328 x wheel+0x1c40) (FUN_142624350 / FUN_1426274f0);
//!   - ABS_V2: ctor FUN_142630390, step FUN_142630790, wheel test
//!     FUN_1426302f0;
//!   - TC: init FUN_142633100, TC2 cut FUN_1426334a0, step FUN_1426336a0.
//! Constants from the 20261209 .rdata: 3.6 DAT_143481054, 1 DAT_143481014,
//! 10 DAT_143481064, 273.15 DAT_14603e278, 0.3 DAT_14349a630, 0.1
//! DAT_1434b22a0, 0.2 rad/s DAT_1435c4a18, 2.5e-7 DAT_14603e258, 0.01
//! DAT_14349a618, 1.1 DAT_145180b8c, 0.017453 DAT_143481000, 0.95
//! DAT_14601e4e0, TC 0.1 DAT_143481004 / 0.98 DAT_143513904.
//!
//! The car data reaches both sides through evoview's loader (the same
//! BrakeDisc / Abs / Tc records, the stock setup's bias and power); the
//! controllers (EBB, steer brake) are fed the same synthetic outputs.
//!
//! `cargo test --release brakexc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path).
//! EVOVIEW_XCHECK_OLD=1 drives evoview's side the way it was before this
//! check (EVOVIEW_BRAKE_PATH_OLD / EVOVIEW_EBB_OLD / EVOVIEW_ABS_OLD).

use crate::evophys::{Abs, BrakeDisc, BrakeHeat, BrakeIn, Brakes, Tc};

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

/// vminss / vmaxss as the decompile writes them: `if 1 <= x {1} else {x}`
/// then max(that, 0)
fn clamp01(x: f32) -> f32 {
    let x = if 1.0 <= x { 1.0 } else { x };
    if x < 0.0 { 0.0 } else { x }
}

#[derive(Clone, Copy, Debug)]
struct GSt {
    t: f32,
    core: f32,
    pad: f64,
    disc: f64,
}

/// The brake system object (car+0x6938) and the fields of the four wheels
/// it writes, the game's order FL FR RL RR.
#[derive(Clone)]
struct GBrake {
    base: f32,      // +0
    bias: f32,      // +4
    power: f32,     // +8 the setup's brake power / 100
    ext: f32,       // +0xc a pedal from outside (the pit limiter), reset each step
    hb_t: f32,      // +0x10
    lim: (f32, f32), // +0x3f0 / +0x3f4
    rear_corr: f32, // +0x3f8 the ERS's rear correction (no car in the fleet)
    flag: bool,     // +0x400 the player's car
    total: f32,     // +0x410
    mode: u32,      // +0x414
    mult: f32,      // +0x418
    min_kmh: f32,   // +0x41c
    rec: [BrakeDisc; 4],
    cond_c: [f32; 4], // +0x7c0
    rad_c: [f32; 4],  // +0x7d0
    conv: [f32; 4],   // +0x7e0
    st: [GSt; 4],     // +0x360
    w_ped: [f64; 4],  // wheel+0x1c40
    w_hb: [f64; 4],   // wheel+0x1c48
}

impl GBrake {
    /// FUN_1425347a0 + FUN_1425343c0 / FUN_142533c10 + FUN_142534dd0 +
    /// FUN_142534b90. `bias_pct` the setup's front bias % (clamped to the
    /// limits as every setup write does), `power` the setup's brake %.
    fn new(data_total: f32, bias_pct: f32, power_pct: f32, hb_t: f32, mode: u32, mult: f32, min_kmh: f32, lim: (f32, f32),
           discs: [BrakeDisc; 2], ducts: &[f32], air: f64) -> GBrake {
        let rec = [discs[0].clone(), discs[0].clone(), discs[1].clone(), discs[1].clone()];
        let mut g = GBrake {
            base: 0.0, bias: 0.0, power: power_pct / 100.0, ext: 0.0, hb_t, lim, rear_corr: 0.0, flag: true,
            total: data_total, mode, mult: if mode == 1 { mult.max(1.1) } else { 0.0 }, min_kmh,
            rec, cond_c: [0.0; 4], rad_c: [0.0; 4], conv: [0.0; 4],
            st: [GSt { t: 0.0, core: 0.0, pad: 0.0, disc: 0.0 }; 4], w_ped: [0.0; 4], w_hb: [0.0; 4],
        };
        let b = bias_pct / 100.0;
        g.base = if b < lim.0 { lim.0 } else if lim.1 < b { lim.1 } else { b };
        for i in 0..4 {
            let r = &g.rec[i];
            g.cond_c[i] = (r.conductivity * r.surface) / r.thickness;
            g.rad_c[i] = 5.67e-8f32 * r.emissivity * r.surface;
            g.conv[i] = r.surface * r.cool_transfer;
            if let Some(d) = ducts.get(i) {
                g.conv[i] = *d * r.surface;
            }
        }
        let a = air as f32;
        for i in 0..4 {
            g.st[i] = GSt { t: a, core: a, pad: g.rec[i].pad_mm as f64, disc: g.rec[i].disc_mm as f64 };
        }
        g
    }

    /// FUN_142534ad0: the worn pad's pedal exponent
    fn pad_exp(&self, i: usize) -> f32 {
        let d = self.rec[i].perf_decrease_mm as f64 - self.st[i].pad;
        if d <= 0.0 {
            return 0.0;
        }
        d as f32 * self.rec[i].gamma_mm
    }

    /// FUN_142535110. `speed` m/s, `fz` the wheels' loads (wheel+0x398),
    /// `ebb` / `tq` the EBB controllers' outputs, `steer` the steer-brake
    /// controller's.
    fn step(&mut self, speed: f32, pedal: f32, hb: f32, fz: [f64; 4], ebb: Option<f32>, tq: Option<f32>, steer: Option<f32>) {
        let kmh = speed * 3.6f32;
        let mut bias = self.base;
        let mut total = self.total;
        if self.min_kmh < kmh {
            match self.mode {
                1 => {
                    let f = (fz[0] + fz[1]) as f32;
                    let all = (fz[3] + fz[2]) as f32 + f;
                    if 0.0 < all && 10.0 < kmh {
                        let x = (f / all) * self.mult;
                        let x = if 1.0 <= x { 1.0 } else { x };
                        bias = x.max(0.0);
                    }
                }
                2 => {
                    if let Some(v) = ebb {
                        bias = v;
                    }
                    if let Some(v) = tq {
                        total = v;
                    }
                }
                3 => {
                    if let Some(v) = ebb {
                        bias = v + self.base;
                    }
                    if let Some(v) = tq {
                        total += v;
                    }
                }
                _ => {}
            }
        }
        let mut b = bias;
        if bias < self.lim.0 {
            b = self.lim.0;
        }
        if self.lim.1 < bias {
            b = self.lim.1;
        }
        self.bias = b;
        let (mut pf, mut pr) = (pedal, pedal);
        if self.flag {
            pr = pedal.powf(self.pad_exp(2) + 1.0);
            pf = pedal.powf(self.pad_exp(0) + 1.0);
        }
        let front = (pf.max(self.ext) * total * self.power * b) as f64;
        self.w_ped[0] = front;
        self.w_ped[1] = front;
        let rear = (pr.max(self.ext) * total * self.power * (1.0 - b) - self.rear_corr).max(0.0) as f64;
        self.w_ped[2] = rear;
        self.w_ped[3] = rear;
        let h = (hb * self.hb_t) as f64;
        self.w_hb[2] = h;
        self.w_hb[3] = h;
        if let Some(v) = steer {
            if 0.0 <= v {
                self.w_ped[3] += v as f64;
            } else {
                self.w_ped[2] -= v as f64;
            }
        }
        self.ext = 0.0;
    }

    /// FUN_142534ce0: ESP's request on wheel `i`
    fn esp(&mut self, i: usize, x: f32) {
        let x = clamp01(x);
        let v = (x.powf(self.pad_exp(i) + 1.0) * self.total * self.power) as f64;
        self.w_ped[i] = self.w_ped[i].max(v);
    }

    /// FUN_1425359a0
    fn wear(&mut self, rate: f32, dt: f32, omega: [f64; 4]) {
        let rate = rate as f64;
        if rate == 0.0 {
            return;
        }
        let dts = dt as f64 * 2.5e-7;
        for i in 0..4 {
            let r = (self.st[i].t / self.rec[i].t_ref_wear) as f64;
            let r3 = r * r * r - 1.0;
            let r3 = if r3 <= 0.0 { 0.0 } else { r3 * rate };
            let w = omega[i].abs() * (r3 + rate) * dts * self.w_ped[i];
            if 0.0 < self.st[i].disc {
                self.st[i].disc -= (self.rec[i].disc_rate as f64 * w) as f32 as f64;
            }
            if 0.0 < self.st[i].pad {
                self.st[i].pad -= (self.rec[i].pad_rate as f64 * w) as f32 as f64;
            }
        }
    }

    /// FUN_142535560
    fn heat(&mut self, dt: f32, speed: f32, air: f64, wet: [f64; 4], omega: [f64; 4]) {
        let air = air as f32;
        let kmh = speed * 3.6f32;
        let a = air + 273.15f32;
        let a4 = (a * a) * (a * a);
        for i in 0..4 {
            let r = &self.rec[i];
            let mut perf = 1.0f64;
            if r.perf.len() > 1 && self.flag {
                perf = lut(&r.perf, self.st[i].t) as f64;
            }
            let pad = self.st[i].pad;
            let mut area = 1.0f32;
            let tq;
            if (r.perf_decrease_mm as f64) <= pad {
                tq = (perf as f32) as f64 * self.w_ped[i];
                self.w_ped[i] = tq;
            } else if 0.0 < pad {
                let x = (r.perf_decrease_mm as f64 - pad) as f32;
                area = (1.0 - x * r.area_reduction_mm).max(0.3);
                let mu = (perf - (x * r.mu_reduction_mm) as f64).max(0.1);
                tq = (mu as f32) as f64 * self.w_ped[i];
                self.w_ped[i] = tq;
            } else {
                self.w_ped[i] = 0.0;
                tq = 0.0;
            }
            let t = self.st[i].t;
            let td = (t + 273.15f32) * (t + 273.15f32);
            let om = omega[i].abs();
            let h = (((r.rain_cool * r.surface) as f64 * wet[i] + self.conv[i] as f64) * (kmh * r.cool_speed + 1.0) as f64) as f32;
            let mut q = h * (air - t) * area + (a4 - td * td) * self.rad_c[i] * area;
            if 0.2 < om {
                let m = if tq < self.w_hb[i] { self.w_hb[i] } else { tq };
                q = (m * om * r.torque_k as f64 + q as f64) as f32;
            }
            let cond = (self.st[i].core - t) * self.cond_c[i] * area;
            if 0.0 < r.core_cap {
                self.st[i].core -= (cond * dt) / r.core_cap;
            }
            if 0.0 < r.cap {
                self.st[i].t = ((q + cond) * dt) / r.cap + t;
            }
        }
    }

    /// FUN_142535de0
    fn discs(&mut self, dt: f32, speed: f32, air: f64, wet: [f64; 4], omega: [f64; 4], wear: f32) {
        if self.flag {
            self.wear(wear, dt, omega);
        }
        self.heat(dt, speed, air, wet, omega);
    }

    /// the wheel's brake torque (FUN_142624350 as FUN_1426274f0 reads it)
    fn wheel(&self, i: usize, abs: f64) -> f64 {
        let x = abs * self.w_ped[i];
        if self.w_hb[i] < x { x } else { self.w_hb[i] }
    }
}

/// ABS_V2 (FUN_142630390 / FUN_142630790 / FUN_1426302f0)
#[derive(Clone)]
struct GAbs {
    on: bool,          // +1
    active: bool,      // +0
    timer: f32,        // +0x10
    cur: [f32; 5],     // +0x18 min, max, ref (rad), cut, maxTorqueVariation
    period: f32,       // +0x30
    channels: i32,     // +0x34
    min_speed: f32,    // +0x50
    m: [f64; 4],       // wheel+0x2328
}

impl GAbs {
    fn new(levels: &[[f32; 5]], frequency: f32, channels: i32, min_speed_ms: f32, level: usize) -> GAbs {
        let mut g = GAbs { on: !levels.is_empty(), active: false, timer: 0.0, cur: [0.0; 5], period: 1.0 / frequency, channels,
                           min_speed: min_speed_ms, m: [1.0; 4] };
        if let Some(l) = levels.get(level) {
            g.cur = *l;
        }
        g
    }

    /// FUN_1426302f0
    fn test(&self, sr: f64, alpha: f64) -> bool {
        if 0.0 < sr {
            return false;
        }
        let q = alpha.abs() / self.cur[2] as f64;
        // vmaxsd(0, q) then vminsd(1, that): a NaN q stays NaN
        let q = if q.is_nan() { q } else if q < 0.0 { 0.0 } else { q };
        let q = if q.is_nan() { q } else if 1.0 < q { 1.0 } else { q };
        sr < -(q * (self.cur[0] as f64 - self.cur[1] as f64) + self.cur[1] as f64)
    }

    /// FUN_142630790. `ai_flag` car+0x19f9 (keeps ABS on without the pedal).
    fn step(&mut self, dt: f32, speed: f32, pedal: f32, sr: [f64; 4], alpha: [f64; 4]) {
        if !self.on {
            return;
        }
        let t0 = self.timer;
        self.timer = dt + t0;
        if dt + t0 < self.period {
            return;
        }
        self.timer = 0.0;
        let off_pedal = pedal < 0.01;
        let run = !(self.cur[0] <= 0.0) && !(speed <= self.min_speed || off_pedal);
        if !run {
            self.m = [1.0; 4];
        } else {
            match self.channels {
                1 | 2 => {
                    let f = if self.test(sr[0], alpha[0]) || self.test(sr[1], alpha[1]) { self.cur[3] } else { 1.0 };
                    let r = if self.test(sr[2], alpha[2]) || self.test(sr[3], alpha[3]) { self.cur[3] } else { 1.0 };
                    if self.channels == 1 {
                        let m = (if r < f { r } else { f }) as f64;
                        self.m = [m; 4];
                    } else {
                        self.m = [f as f64, f as f64, r as f64, r as f64];
                    }
                }
                4 => {
                    for i in 0..4 {
                        if !self.test(sr[i], alpha[i]) {
                            self.m[i] = 1.0;
                            continue;
                        }
                        self.m[i] = self.cur[3] as f64;
                        let o = [1, 0, 3, 2][i];
                        let d = self.m[o];
                        if (((self.m[i] - d) / d) as f32) < -self.cur[4] {
                            self.m[i] = (1.0 - self.cur[4] as f64) * d;
                        }
                    }
                }
                _ => {}
            }
        }
        self.active = (self.m[0] < 0.949999988079071 || self.m[2] < 0.949999988079071) && 0.0 < pedal;
    }
}

/// TC (FUN_142633100 / FUN_1426334a0 / FUN_1426336a0)
#[derive(Clone)]
struct GTc {
    active: bool,   // +0
    on: bool,       // +1
    multi: bool,    // +2 more than one level
    cur: [f32; 7],  // +4 min, max, ref, cut, angACC, oversteerGain, activation
    period: f32,    // +0x24
    min_speed: f32, // +0x28
    timer: f32,     // +0x50
    level: usize,   // +0x58
    stored: f32,    // +0x64
}

impl GTc {
    fn new(t: &Tc) -> GTc {
        let n = t.levels.len();
        let mut g = GTc { active: false, on: n > 0, multi: n > 1, cur: [0.0; 7], period: 1.0 / t.frequency, min_speed: t.min_speed,
                          timer: 0.0, level: 0, stored: 1.0 };
        // the init picks level 1 with more than one; the setup's tc1 then
        // (FUN_142633410), and on a hasTC2 car the tc2 knob's cut
        if g.multi {
            g.level = t.level.min(n - 1);
            g.cur = t.levels[g.level];
            if t.has_tc2 && t.tc2 < n {
                g.cur[3] = (t.max_cut - t.min_cut) * t.tc2 as f32 / n as f32 + t.min_cut;
            }
        }
        g
    }

    /// FUN_1426336a0; `out` the car's gas multiplier car+0xfb8 (kept
    /// between steps)
    fn step(&mut self, dt: f32, speed: f32, sr: f32, alpha: f32, oversteer: f32, yaw_acc: f32, throttle: f32, out: &mut f32) {
        if self.on && self.multi && self.level != 0 {
            if self.min_speed <= speed {
                let t0 = self.timer;
                self.timer = dt + t0;
                if self.period <= dt + t0 {
                    self.timer = 0.0;
                    if 0.0 < self.cur[0] {
                        let t = clamp01(alpha / self.cur[2]);
                        let c = if alpha <= self.cur[6] {
                            self.cur[3]
                        } else {
                            let a = clamp01(self.cur[4] * yaw_acc);
                            clamp01((self.cur[3] - self.cur[5] * oversteer) - a)
                        };
                        let mut m = 1.0;
                        if 0.1 < throttle {
                            let x = sr / (t * (self.cur[0] - self.cur[1]) + self.cur[1]);
                            m = clamp01(1.0 - (x * x * (c + 1.0) - c));
                        }
                        self.stored = m;
                        *out = m;
                    }
                    self.active = *out <= 0.98;
                    return;
                }
                if self.active {
                    *out = self.stored;
                }
                return;
            }
            self.timer = 0.0;
        }
        self.active = false;
    }
}

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

#[derive(Default, Clone)]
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

/// One step's inputs, the game's wheel order.
#[derive(Clone, Copy, Default)]
struct Inp {
    v: f32,
    pedal: f32,
    hb: f32,
    sr: [f32; 4],
    alpha: [f32; 4],
    fz: [f32; 4],
    wet: f32,
    ebb: Option<f32>,
    steer: Option<f32>,
    esp: Option<[f32; 4]>,
}

const R_WHEEL: f32 = 0.33;
const AIR: f32 = 25.0;

/// The braking scenarios: (name, seconds, worn pads mm below
/// perfDecrease FL FR RL RR, inputs at t)
struct Scen {
    name: &'static str,
    secs: f32,
    worn: Option<[f64; 4]>,
    f: fn(f32) -> Inp,
}

fn wave(t: f32, hz: f32, ph: f32) -> f32 {
    0.5 + 0.5 * (std::f32::consts::TAU * hz * t + ph).sin()
}

fn stop_inputs(t: f32, v0: f32, g: f32) -> Inp {
    let v = (v0 / 3.6 - g * 9.81 * t).max(0.0);
    let p = (t / 0.1).min(1.0);
    let tr = 0.25 * g * 4000.0;
    Inp {
        v, pedal: p,
        // slips that cross the levels' thresholds (most sit 0.05 .. 0.2)
        sr: [0.0, 1.3, 2.1, 0.7].map(|ph| -(0.02 + 0.2 * wave(t, 6.0, ph)) * p),
        alpha: [0.0, 1.0, 2.0, 3.0].map(|ph| (3.0f32 * (t * 1.3 + ph).sin()).to_radians()),
        fz: [4000.0 + tr, 4100.0 + tr, 3600.0 - tr, 3500.0 - tr],
        ..Default::default()
    }
}

const SCENS: [Scen; 6] = [
    Scen { name: "stop 250-0 ABS slips", secs: 6.0, worn: None, f: |t| stop_inputs(t, 250.0, 1.4) },
    Scen { name: "fade 10x 250-80 + 6 s", secs: 95.0, worn: None, f: |t| {
        let s = t % 9.5;
        if s < 3.5 {
            let mut i = stop_inputs(s, 250.0, 1.38);
            i.sr = [-0.06, -0.065, -0.05, -0.055];
            i
        } else {
            Inp { v: 250.0 / 3.6, fz: [4600.0, 4600.0, 4400.0, 4400.0], ..Default::default() }
        }
    } },
    Scen { name: "trail + handbrake + wet", secs: 20.0, worn: None, f: |t| {
        let v = (120.0 - 3.0 * t) / 3.6;
        let s = t % 3.0;
        Inp {
            v, pedal: 0.4 * wave(t, 0.3, 0.0), hb: if s > 2.4 { 1.0 } else { 0.0 }, wet: 0.5,
            sr: [-0.03, -0.04, -0.08, -0.1].map(|x| x * wave(t, 2.0, 0.5) - if s > 2.4 { 0.3 } else { 0.0 }),
            alpha: [6.0, 5.5, 4.0, 4.2].map(|d: f32| (d * (t * 0.7).sin()).to_radians()),
            fz: [5200.0, 3000.0, 4400.0, 2600.0],
            ..Default::default()
        }
    } },
    Scen { name: "ESP requests + steer brake", secs: 15.0, worn: None, f: |t| Inp {
        v: 100.0 / 3.6, pedal: 0.15 * wave(t, 0.5, 0.0), sr: [-0.01; 4], alpha: [0.05; 4], fz: [4000.0; 4],
        esp: Some([0.0, 0.6, 0.0, 0.9].map(|a| (a * wave(t, 0.8, a * 5.0) - 0.2).max(0.0))),
        steer: Some(400.0 * (t * 0.9).sin()),
        ..Default::default()
    } },
    Scen { name: "worn pads FL 6 FR 2 RL 9 RR 3 mm", secs: 40.0, worn: Some([6.0, 2.0, 9.0, 3.0]), f: |t| {
        let s = t % 8.0;
        if s < 3.0 { stop_inputs(s, 200.0, 1.2) } else { Inp { v: 200.0 / 3.6, fz: [4000.0; 4], ..Default::default() } }
    } },
    Scen { name: "EBB sweep 220-20", secs: 12.0, worn: None, f: |t| {
        let mut i = stop_inputs(t, 220.0, 0.55);
        i.pedal = 0.3 + 0.7 * wave(t, 0.4, 0.0);
        i.ebb = Some(0.25 + 0.7 * wave(t, 0.7, 1.0));
        i
    } },
];

fn omega_of(i: &Inp) -> [f32; 4] {
    i.sr.map(|s| i.v * (1.0 + s) / R_WHEEL)
}

/// evoview's side of one car's brakes, as rigcar.rs drives them.
struct EvSide {
    b: Brakes,
    heat: [Option<(BrakeDisc, BrakeHeat)>; 4],
    abs: Option<Abs>,
    base: f32,
    old: bool,
}

impl EvSide {
    fn step(&mut self, i: &Inp, dt: f32) -> [f32; 4] {
        let kmh = i.v * 3.6;
        let mut tm = 1.0;
        if self.b.ebb_mode != 0 {
            let ff = i.fz[0] + i.fz[1];
            let ft = i.fz.iter().sum::<f32>();
            let (b, t) = self.b.ebb_with(self.base, kmh, ff, ft, i.ebb, None);
            self.b.front_bias = b;
            tm = t;
        }
        let g = [1usize, 0, 3, 2];
        let om = omega_of(i);
        let bin = BrakeIn {
            pedal: i.pedal, hb: i.hb, kmh, air: AIR, dt, wear: 1.0,
            omega: g.map(|k| om[k]), wet: [i.wet; 4], ebb_tm: tm,
            abs: self.abs.as_ref().map(|a| a.mult), steer_brake: i.steer, esp: i.esp, edl: None, hb_sept: false,
        };
        let t = self.b.wheel_torques(&mut self.heat, &bin, self.old);
        if let Some(a) = self.abs.as_mut() {
            a.step(dt, i.v, i.pedal, i.sr, i.alpha);
        }
        // back to the game's order
        [t[1], t[0], t[3], t[2]]
    }
}

#[test]
fn brakexc_game_transcription_sanity() {
    // a lone disc at 600 C with no torque cools towards the air
    let d = BrakeDisc::default();
    let mut g = GBrake::new(2000.0, 60.0, 100.0, 0.0, 0, 1.0, 0.0, (0.0, 1.0), [d.clone(), d.clone()], &[], AIR as f64);
    for s in g.st.iter_mut() {
        s.t = 600.0;
        s.core = 600.0;
    }
    for _ in 0..(120.0 / 0.003) as usize {
        g.step(30.0, 0.0, 0.0, [4000.0; 4], None, None, None);
        g.discs(0.003, 30.0, AIR as f64, [0.0; 4], [90.0; 4], 1.0);
    }
    assert!(g.st[0].t < 300.0 && g.st[0].t > AIR, "{:?}", g.st[0]);
    // full pedal: 2000 N m x 60 % on each front, 40 % on each rear
    g.step(30.0, 1.0, 0.0, [4000.0; 4], None, None, None);
    assert!((g.w_ped[0] - 1200.0).abs() < 1e-3 && (g.w_ped[3] - 800.0).abs() < 1e-3, "{:?}", g.w_ped);
}

#[test]
#[ignore]
fn brakexc_fleet() {
    let pkg = pkg_path();
    let old = crate::envc::var_os("EVOVIEW_XCHECK_OLD").is_some();
    let dt = crate::rigcar::DT;
    let cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(|s| s.to_string()).collect()).unwrap_or_default();
    let (mut n_cars, mut n_bad, mut n_cmp) = (0, 0, 0usize);
    // how often the game's ABS cut and the pads faded, to show the
    // scenarios reach them
    let (mut n_abs, mut n_fade, mut n_hb) = (0usize, 0usize, 0usize);
    let mut all: Vec<(f64, String)> = vec![(0.0, String::new()); 5];
    for car in &cars {
        if !only.is_empty() && !only.iter().any(|o| o == car) {
            continue;
        }
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        n_cars += 1;
        let pb = &p.brakes;
        let lim = p.limits.bias.as_ref().filter(|l| l.max > l.min && l.max > 0.0).map_or((0.0, 1.0), |l| (l.min * 0.01, l.max * 0.01));
        let discs = [pb.discs[0].clone().unwrap_or_default(), pb.discs[1].clone().unwrap_or_default()];
        let power_pct = if p.brake_base > 0.0 { pb.total / p.brake_base * 100.0 } else { 100.0 };
        let mut lines = Vec::new();
        let mut bad = false;
        for s in &SCENS {
            if s.name.starts_with("EBB") && pb.ebb_mode == 0 {
                continue;
            }
            // the game
            let mut g = GBrake::new(pb.data_total, pb.front_bias * 100.0, power_pct, pb.handbrake, pb.ebb_mode, pb.ebb_mult, pb.ebb_min_kmh, lim,
                                    discs.clone(), &pb.ducts, AIR as f64);
            let mut ga = p.abs.as_ref().map(|a| GAbs::new(&a.levels, a.frequency, a.channels, a.min_speed, a.level.min(a.levels.len().saturating_sub(1))));
            // evoview
            let mut b = pb.clone();
            b.ebb_old = old;
            b.bias_lim = lim;
            let heat = [1usize, 0, 3, 2].map(|gi| {
                let d = pb.discs[gi / 2].clone().unwrap_or_default();
                let h = BrakeHeat::new(&d, AIR, pb.ducts.get(gi).copied());
                Some((d, h))
            });
            let mut ev = EvSide {
                base: b.front_bias, b, heat,
                abs: p.abs.clone().map(|mut a| {
                    a.old = old;
                    a
                }),
                old,
            };
            if let Some(w) = s.worn {
                for (gi, k) in [(0usize, 1usize), (1, 0), (2, 3), (3, 2)] {
                    g.st[gi].pad = g.rec[gi].perf_decrease_mm as f64 - w[gi];
                    if let Some((d, h)) = ev.heat[k].as_mut() {
                        h.pad = d.perf_decrease_mm as f64 - w[gi];
                    }
                }
            }
            let (mut wt, mut wtemp, mut wcore, mut wpad, mut wabs) = (Worst::default(), Worst::default(), Worst::default(), Worst::default(), Worst::default());
            let n = (s.secs / dt) as usize;
            for st in 0..n {
                let tm = st as f32 * dt;
                let i = (s.f)(tm);
                // the game: brake step, ESP, discs, then the wheels read
                // max(handbrake, ABS x it); ABS updates after the physics
                g.step(i.v, i.pedal, i.hb, i.fz.map(|x| x as f64), i.ebb, None, i.steer);
                if let Some(e) = i.esp {
                    for w in 0..4 {
                        g.esp(w, e[w]);
                    }
                }
                let om = omega_of(&i).map(|x| x as f64);
                g.discs(dt, i.v, AIR as f64, [i.wet as f64; 4], om, 1.0);
                let gt = [0, 1, 2, 3].map(|w| g.wheel(w, ga.as_ref().map_or(1.0, |a| a.m[w])));
                if ga.as_ref().is_some_and(|a| a.m.iter().any(|m| *m < 1.0)) {
                    n_abs += 1;
                }
                if (0..4).any(|w| g.rec[w].perf.len() > 1 && lut(&g.rec[w].perf, g.st[w].t) < 0.97) {
                    n_fade += 1;
                }
                if (0..4).any(|w| g.w_hb[w] > 0.0 && g.w_hb[w] >= gt[w]) {
                    n_hb += 1;
                }
                if let Some(a) = ga.as_mut() {
                    a.step(dt, i.v, i.pedal, i.sr.map(|x| x as f64), i.alpha.map(|x| x as f64));
                }
                let et = ev.step(&i, dt);
                n_cmp += 1;
                let at = || format!("t {tm:.3}");
                for w in 0..4 {
                    let k = [1usize, 0, 3, 2][w];
                    wt.add(et[w] as f64, gt[w], 20.0, at);
                    if let Some((_, h)) = ev.heat[k].as_ref() {
                        wtemp.add(h.t as f64, g.st[w].t as f64, 1.0, at);
                        wcore.add(h.core as f64, g.st[w].core as f64, 1.0, at);
                        wpad.add(h.pad, g.st[w].pad, 0.1, at);
                    }
                    if let (Some(a), Some(e)) = (ga.as_ref(), ev.abs.as_ref()) {
                        wabs.add(e.mult[w] as f64, a.m[w], 0.05, at);
                    }
                }
            }
            let ws = [&wt, &wtemp, &wcore, &wpad, &wabs];
            for (a, w) in all.iter_mut().zip(ws) {
                if w.e > a.0 {
                    *a = (w.e, format!("{car} {} ({})", s.name, w.at));
                }
            }
            let worst = ws.iter().map(|w| w.e).fold(0.0, f64::max);
            if worst > 0.005 {
                bad = true;
            }
            lines.push(format!("  {:34} torque {:.3}% ({}) disc {:.3}% ({}) core {:.3}% pad {:.3}% ABS {:.3}% ({}) | end disc FL {:.1}/{:.1} C",
                s.name, wt.e * 100.0, wt.at, wtemp.e * 100.0, wtemp.at, wcore.e * 100.0, wpad.e * 100.0, wabs.e * 100.0, wabs.at,
                ev.heat[1].as_ref().map_or(0.0, |(_, h)| h.t), g.st[0].t));
        }
        if bad {
            n_bad += 1;
        }
        let focus = ["ks_bmw_m4_gt3", "ks_mazda_mx5_na", "ks_honda_nsx_r"].contains(&car.as_str());
        if bad || focus {
            println!("BRAKEXC {car}{} (ABS {}, ebb mode {}, bias {:.3} lim {:?}, total {:.0} x {:.0}%)", if bad { " DIFF" } else { "" },
                p.abs.as_ref().map_or("none".to_string(), |a| format!("level {} of {}", a.level, a.levels.len())), pb.ebb_mode, pb.front_bias, lim, pb.data_total, power_pct);
            for l in &lines {
                println!("BRAKEXC {car}{l}");
            }
        }
    }
    for (n, (e, at)) in ["wheel torque", "disc", "core", "pad", "ABS multiplier"].iter().zip(&all) {
        println!("BRAKEXC worst {n}: {:.3} % ({at})", e * 100.0);
    }
    println!("BRAKEXC steps with the game's ABS cutting {n_abs}, a pad below 0.97 grip {n_fade}, the handbrake winning a wheel {n_hb}");
    println!("BRAKEXC {n_cars} cars, {n_cmp} compared steps, {n_bad} with a difference > 0.5 % ({})", if old { "evoview as before" } else { "evoview now" });
}

/// TC: the game's step against evoview's Tc::step on the same inputs, every
/// car's levels and the stock setup's level, from a standstill up (the
/// game's multiplier reset to 1 by the engine step each time).
#[test]
#[ignore]
fn brakexc_tc_fleet() {
    let pkg = pkg_path();
    let dt = crate::rigcar::DT;
    let cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    let (mut n_cars, mut n_bad, mut n_cmp) = (0, 0, 0usize);
    let mut worst = (0.0f64, String::new());
    let (mut n_cut, mut n_os) = (0usize, 0usize);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(tc0) = p.tc.clone() else { continue };
        n_cars += 1;
        let mut line = Vec::new();
        let mut cb = false;
        for lv in 1..tc0.levels.len() {
            let mut tc = tc0.clone();
            tc.level = lv;
            let mut g = GTc::new(&tc);
            let mut out = 1.0f32;
            let mut w = Worst::default();
            // from a standstill up through the data's minSpeedKmh (the
            // game's only floor) to ~180 km/h
            let floor = 0.0;
            for st in 0..(30.0 / dt) as usize {
                let t = st as f32 * dt;
                let v = floor + 50.0 * wave(t, 0.05, 0.0);
                let sr = 0.35 * wave(t, 1.7, 0.3);
                let alpha = (14.0 * wave(t, 0.23, 1.1)).to_radians();
                let os = 0.15 * (t * 0.9).sin();
                let ya = 3.0 * wave(t, 0.6, 2.0);
                let thr = wave(t, 0.4, 0.0);
                // the engine step FUN_14262e920 resets the multiplier
                // (engine+0x438 = car+0xfb8) to 1 after each use
                out = 1.0;
                g.step(dt, v, sr, alpha, os, ya, thr, &mut out);
                if out < 0.98 {
                    n_cut += 1;
                }
                if alpha > g.cur[6] && g.cur[5] != 0.0 {
                    n_os += 1;
                }
                let e = tc.step(dt, v, sr, alpha, thr, os, ya);
                n_cmp += 1;
                w.add(e as f64, out as f64, 0.02, || format!("t {t:.3}"));
            }
            if w.e > 0.005 {
                cb = true;
            }
            if w.e > worst.0 {
                worst = (w.e, format!("{car} level {lv} ({})", w.at));
            }
            line.push(format!("L{lv} {:.3}%", w.e * 100.0));
        }
        if cb {
            n_bad += 1;
            println!("BRAKEXC TC {car} DIFF: {}", line.join(" "));
        }
    }
    println!("BRAKEXC TC worst: {:.3} % ({})", worst.0 * 100.0, worst.1);
    println!("BRAKEXC TC steps cutting {n_cut}, past the oversteer activation {n_os}");
    println!("BRAKEXC TC {n_cars} cars, {n_cmp} compared steps, {n_bad} with a difference > 0.5 %");
}
