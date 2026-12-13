//! Numeric cross-check of evoview's traction control and auto-clutch
//! against the game's code, transcribed line by line from the 20261209
//! client's decompile and disassembly (test only). Written from the game's
//! code, not from evophys.rs / rigcar.rs (src/brakexc.rs holds an earlier,
//! separate transcription of the TC step).
//!
//!   - TC init FUN_142633100: +0x24 period = 1 / frequencyHz, +0x28 min
//!     speed = minSpeedKmh / 3.6 (DAT_143481054), each level's
//!     refSlipAngleDeg and slipAngleActivationDeg x 0.017453 (DAT_143481000,
//!     the game's own degree constant), level 1 picked when there is more
//!     than one (+2 "multi", +0x58 level);
//!   - the setup's electronics (20260907 FUN_142231810 l. 7836632): the
//!     level fn (Dec FUN_142633410, Sept FUN_1423818a0) copies tc1's whole
//!     row; on a hasTC2 car the keep-the-cut level fn (FUN_1426335b0 /
//!     FUN_142381a40) and the TC2 cut FUN_1426334a0 / FUN_142381930: cut =
//!     (maxCutLevel - minCutLevel) x tc2 / levels + minCutLevel;
//!   - TC step FUN_1426336a0 (gas multiplier car+0xfb8 = engine+0x438,
//!     the engine at car+0xb80 = drivetrain+0x4a0; the step writes it only
//!     on an update or while active, and the engine step FUN_14262e920,
//!     called by the drivetrain's FUN_14254b190 every step, multiplies the
//!     gas by it and then sets it back to 1 unconditionally - so a step
//!     that writes nothing leaves the gas x1, not the last value);
//!   - the TC's inputs in the car step FUN_14247a350 (0x14247a6e8 ..
//!     0x14247aa4c): max slip ratio from 0, max |slip angle|, a 2WD car's
//!     driven wheels, an AWD car's rears; the oversteer measure |a_RR +
//!     a_RL| - |a_FR + a_FL| and |yaw acceleration| at the step's start;
//!   - AutoClutch step FUN_14268e8d0 (Sept FUN_1423fc890), past the profile
//!     and launch-control exits.
//! Constants (20261209 .rdata): 1 DAT_143481014, 0.1 DAT_143481004, 0.98
//! DAT_143513904, 3.6 DAT_143481054, 0.017453 DAT_143481000, 5 / 0.2 in
//! FUN_14268e8d0.
//!
//! `cargo test --release tcxc -- --ignored --nocapture` (needs the game's
//! content.kspkg; EVOVIEW_PKG overrides the path).

use crate::evophys::Tc;


fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// x86 maxss as the decompile's vmaxss_avx(x, 0): x if x > 0, else 0 (NaN
/// too)
fn maxss0(x: f32) -> f32 {
    if x > 0.0 { x } else { 0.0 }
}

/// `pfVar = &x; if (1.0 <= x) pfVar = &one;` then vmaxss with 0
fn clamp01g(x: f32) -> f32 {
    maxss0(if 1.0 <= x { 1.0 } else { x })
}

/// The TC object at car+0x1a68, the fields the step reads.
struct GameTc {
    active: bool,       // +0
    on: bool,           // +1 (the car has TCData)
    multi: bool,        // +2 (more than one level)
    cur: [f32; 7],      // +4 min slip, +8 max slip, +0xc ref angle, +0x10 cut, +0x14 angACC, +0x18 oversteerGain, +0x1c activation
    period: f32,        // +0x24
    min_speed: f32,     // +0x28
    table: Vec<[f32; 7]>, // +0x38 levels
    timer: f32,         // +0x50
    level: i32,         // +0x58
    stored: f32,        // +0x64
}

const DEG: f32 = 0.017453; // DAT_143481000 (0.0174530 as a float)

impl GameTc {
    /// FUN_142633100. `raw` the TCData levels as stored in the data
    /// (degrees); frequency Hz, minSpeedKmh.
    fn init(raw: &[[f32; 7]], freq: f32, min_kmh: f32) -> GameTc {
        let table: Vec<[f32; 7]> = raw.iter().map(|r| [r[0], r[1], DEG * r[2], r[3], r[4], r[5], DEG * r[6]]).collect();
        let mut g = GameTc { active: false, on: true, multi: false, cur: [0.0; 7], period: 1.0 / freq, min_speed: min_kmh / 3.6,
                             table, timer: 0.0, level: 0, stored: 0.0 };
        if 1 < g.table.len() {
            g.level = 1;
            g.cur = g.table[1];
            g.multi = true;
        }
        g
    }

    /// FUN_142633410 (Sept FUN_1423818a0): the whole row
    fn set_level(&mut self, lv: i32) {
        if self.on && self.multi && -1 < lv && (lv as usize) < self.table.len() {
            self.level = lv;
            self.cur = self.table[lv as usize];
            self.active = false;
        }
    }

    /// FUN_1426335b0 (Sept FUN_142381a40): the row but the cut
    fn set_level_keep_cut(&mut self, lv: i32) {
        if self.on && self.multi && -1 < lv && (lv as usize) < self.table.len() {
            self.level = lv;
            let r = self.table[lv as usize];
            self.cur[1] = r[1];
            self.cur[0] = r[0];
            self.cur[2] = r[2];
            self.cur[4] = r[4];
            self.cur[5] = r[5];
            self.cur[6] = r[6];
            self.active = false;
        }
    }

    /// FUN_1426334a0: the TC2 cut, (max - min) x tc2 / n + min
    fn set_tc2(&mut self, tc2: i32, min_cut: f32, max_cut: f32) {
        if self.on && self.multi && -1 < tc2 && (tc2 as usize) < self.table.len() {
            let f2 = (max_cut - min_cut) * tc2 as f32;
            self.cur[3] = f2 / self.table.len() as f32 + min_cut;
            self.active = false;
        }
    }

    /// FUN_1426336a0(tc, dt, &speed, &sr, &alpha, &oversteer, &yawacc,
    /// &gas, &out)
    #[allow(clippy::too_many_arguments)]
    fn step(&mut self, dt: f32, speed: f32, sr: f32, alpha: f32, os: f32, yawacc: f32, gas: f32, out: &mut f32) {
        if self.on && self.multi && self.level != 0 {
            if self.min_speed <= speed {
                let f6 = self.timer;
                self.timer = dt + f6;
                if self.period <= dt + f6 {
                    self.timer = 0.0;
                    if 0.0 < self.cur[0] {
                        let a1 = clamp01g(alpha / self.cur[2]);
                        let c = if alpha <= self.cur[6] {
                            self.cur[3]
                        } else {
                            let a2 = clamp01g(self.cur[4] * yawacc);
                            clamp01g((self.cur[3] - self.cur[5] * os) - a2)
                        };
                        let mut f4 = 1.0f32;
                        if 0.1f32 < gas {
                            let x = sr / (a1 * (self.cur[0] - self.cur[1]) + self.cur[1]);
                            f4 = clamp01g(1.0 - (x * x * (c + 1.0) - c));
                        }
                        self.stored = f4;
                        *out = f4;
                    }
                    self.active = *out <= 0.98f32;
                    return;
                }
                if !self.active {
                    return;
                }
                *out = self.stored;
                return;
            }
            self.timer = 0.0;
        }
        self.active = false;
    }
}

/// The car step's TC inputs (FUN_14247a350 0x14247a6e8 .. 0x14247aa4c),
/// game wheel order FL FR RL RR; `traction` drivetrain+0x1150, `flag` the
/// tyres' driven flags (+0x8d8; FUN_1422e3430: RWD rears, FWD fronts, AWD
/// all four).
fn game_tc_wheels(traction: i32, flag: [bool; 4], sr: [f64; 4], alpha: [f64; 4]) -> (f32, f32) {
    let (mut s, mut a) = (0.0f64, 0.0f64); // xmm9 / xmm8 start at 0
    let two = traction == 0 || traction == 1;
    // FL, FR: test eax / cmp eax 1 / jne skip, then the flag
    for k in 0..2 {
        if two && flag[k] {
            s = if sr[k] > s { sr[k] } else { s };
            let ab = alpha[k].abs();
            a = if ab > a { ab } else { a };
        }
    }
    // RL, RR: an AWD type jumps straight in; 0 / 1 test the flag
    for k in 2..4 {
        if !two || flag[k] {
            let ab = alpha[k].abs();
            a = if ab > a { ab } else { a };
            s = if sr[k] > s { sr[k] } else { s };
        }
    }
    (s as f32, a as f32)
}

/// AutoClutch step FUN_14268e8d0 from `if (!LAUNCH && !forcedOn) return`
/// on: `value` +0x1a0, `gi` the game's gear index (0 R, 1 N, 2 1st ..),
/// rpm from drivetrain+0x10, `kmh` FUN_142467ec0 x 3.6, gas car+0x3bc,
/// brake car+0x3c0. Returns (+0x1a0, the clutch written to car+0x3c8).
#[allow(clippy::too_many_arguments)]
fn game_autoclutch(value: f32, gi: i32, rpm: f32, kmh: f32, gas: f32, brake: f32, lo: f32, hi: f32, rate: f32, dt: f32) -> (f32, f32) {
    let mut v = value;
    let f10: f32;
    if gi == 2 || gi == 0 {
        let f1 = lo;
        let mut a11 = 1.0f32;
        if f1 <= rpm && rpm <= hi {
            let f = (rpm - f1) / (hi - f1);
            a11 = f;
            v = f;
        }
        // vcmpss(hi, rpm, LT) -> blend: 1 when hi < rpm
        let mut t = if hi < rpm { 1.0 } else { a11 };
        if rpm < f1 {
            v = 0.0;
            t = 0.0;
        }
        f10 = t;
    } else if gi == 1 {
        if kmh < 5.0 {
            if gas <= 0.2 {
                v = 0.0;
                f10 = 0.0;
            } else {
                v = 1.0;
                f10 = 1.0;
            }
        } else {
            f10 = 1.0;
        }
    } else {
        if rpm < lo {
            v = 0.0;
            f10 = 0.0;
        } else {
            f10 = 1.0;
        }
    }
    let f1 = v;
    let f16 = dt * rate;
    let d = (f10 - f1).abs();
    v = if f16 <= d {
        if f10 <= f1 { f1 - f16 } else { f16 + f1 }
    } else {
        f10
    };
    if (0.2f64) < brake as f64 && kmh < 5.0 {
        v = 0.0;
    }
    let out = maxss0(if 1.0 <= v { 1.0 } else { v });
    (v, out)
}

/// A deterministic 0..1 sequence (64-bit LCG)
struct Lcg(u64);
impl Lcg {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32) / (1u64 << 24) as f32
    }
}

#[derive(Default)]
struct Worst {
    e: f32,
    at: String,
    n: usize,
    n_diff: usize,
}

impl Worst {
    fn add(&mut self, ev: f32, gm: f32, at: impl FnOnce() -> String) {
        self.n += 1;
        let e = (ev - gm).abs();
        if e > 0.005 || !e.is_finite() {
            self.n_diff += 1;
        }
        if e > self.e || !e.is_finite() {
            self.e = if e.is_finite() { e } else { f32::INFINITY };
            self.at = at();
        }
    }
}

/// The TC: every fleet car's TCData, every level (and every tc2 on a
/// hasTC2 car), the game's step against evoview's Tc::step over a grid of
/// slip ratio / slip angle / oversteer / yaw acceleration / speed / gas
/// (each state held 3 steps, so updates and holds both run) and a smooth
/// random drive through the same ranges, from a standstill up through
/// minSpeedKmh (the game's only floor). The multiplier starts each step at
/// 1: the engine step resets it after use (see the header).
#[test]
#[ignore]
fn tcxc_fleet() {
    let pkg = pkg_path();
    let dt = crate::rigcar::DT;
    let cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    let mut all = Worst::default();
    let (mut n_cars, mut n_bad, mut n_os, mut n_cut) = (0, 0, 0usize, 0usize);
    let srs = [-0.1f32, 0.0, 0.02, 0.05, 0.08, 0.1, 0.13, 0.17, 0.22, 0.3, 0.5];
    let als = [0.0f32, 1.0, 2.5, 4.0, 5.5, 6.5, 7.0, 7.5, 8.0, 9.0, 11.0, 14.0, 20.0, 35.0];
    let oss = [-0.3f32, -0.05, 0.0, 0.03, 0.1, 0.3];
    let yas = [0.0f32, 0.1, 0.3, 1.0, 3.0, 12.0];
    let gass = [0.05f32, 0.11, 0.5, 1.0];
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(tc0) = p.tc.clone() else { continue };
        n_cars += 1;
        // the data as stored, in degrees
        // (evoview keeps the angles in radians, x 0.017453 as the game's
        // init; EVOVIEW_TC_DEG_OLD=1: pi / 180)
        let k = if crate::envc::var_os("EVOVIEW_TC_DEG_OLD").is_some() { 1f32.to_radians() } else { DEG };
        let raw: Vec<[f32; 7]> = tc0.levels.iter().map(|l| [l[0], l[1], l[2] / k, l[3], l[4], l[5], l[6] / k]).collect();
        let n = raw.len();
        let mut w = Worst::default();
        let tc2s: Vec<i32> = if tc0.has_tc2 { (0..n as i32).collect() } else { vec![-1] };
        for lv in 1..n {
            for &tc2 in &tc2s {
                let mut ev = tc0.clone();
                ev.level = lv;
                let mut g = GameTc::init(&raw, tc0.frequency, tc0.min_speed * 3.6);
                g.set_level(lv as i32);
                if tc0.has_tc2 {
                    ev.tc2 = tc2 as usize;
                    g.set_level_keep_cut(lv as i32);
                    g.set_tc2(tc2, tc0.min_cut, tc0.max_cut);
                }
                let floor = 0.0f32;
                let mut out = 1.0f32;
                let mut cmp = |g: &mut GameTc, ev: &mut Tc, v: f32, sr: f32, al: f32, os: f32, ya: f32, gas: f32, w: &mut Worst, out: &mut f32| {
                    // FUN_14262e920: engine+0x438 = 1 after each use
                    *out = 1.0;
                    g.step(dt, v, sr, al, os, ya, gas, out);
                    let e = ev.step(dt, v, sr, al, gas, os, ya);
                    if *out < 0.98 {
                        n_cut += 1;
                    }
                    if al > g.cur[6] && g.cur[5] != 0.0 {
                        n_os += 1;
                    }
                    w.add(e, *out, || format!("{car} L{lv} tc2 {tc2}: v {v:.1} sr {sr} a {:.1} deg os {os} ya {ya} gas {gas} -> game {:.4} evoview {e:.4}", al.to_degrees(), *out));
                };
                for &v in &[floor, 0.5 * tc0.min_speed, tc0.min_speed + 0.5, 40.0f32] {
                    for &sr in &srs {
                        for &a in &als {
                            let al = a.to_radians();
                            for &os in &oss {
                                for &ya in &yas {
                                    for &gas in &gass {
                                        for _ in 0..3 {
                                            cmp(&mut g, &mut ev, v, sr, al, os, ya, gas, &mut w, &mut out);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                // a smooth random drive
                let mut r = Lcg(lv as u64 * 977 + (tc2 + 1) as u64 * 131 + n_cars as u64);
                let (mut sr, mut al, mut os, mut ya, mut gas, mut v) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.5f32, 30.0f32);
                for _ in 0..4000 {
                    sr = (sr + 0.02 * (r.f() - 0.5)).clamp(-0.1, 0.5);
                    al = (al + 0.01 * (r.f() - 0.5)).clamp(0.0, 0.6);
                    os = (os + 0.02 * (r.f() - 0.5)).clamp(-0.3, 0.3);
                    ya = (ya + 0.5 * (r.f() - 0.5)).clamp(0.0, 10.0);
                    gas = (gas + 0.1 * (r.f() - 0.5)).clamp(0.0, 1.0);
                    v = (v + 0.5 * (r.f() - 0.5)).clamp(floor, 80.0);
                    cmp(&mut g, &mut ev, v, sr, al, os, ya, gas, &mut w, &mut out);
                }
            }
        }
        if w.e > 0.005 {
            n_bad += 1;
            println!("TCXC TC {car} DIFF: worst {:.4} at {} ({} of {} steps)", w.e, w.at, w.n_diff, w.n);
        }
        if w.e > all.e {
            all.e = w.e;
            all.at = w.at.clone();
        }
        all.n += w.n;
        all.n_diff += w.n_diff;
    }
    println!("TCXC TC worst |game - evoview| gas multiplier {:.5} ({})", all.e, all.at);
    println!("TCXC TC steps with the game cutting {n_cut}, past the oversteer activation {n_os}");
    println!("TCXC TC {n_cars} cars, {} compared steps, {} steps off by > 0.005, {n_bad} cars with a difference", all.n, all.n_diff);
    assert_eq!(n_bad, 0);
}

/// The TC's wheel inputs: the car step's gather against
/// rigcar::tc_wheel_inputs, every traction type, random slips.
#[test]
fn tcxc_wheel_inputs() {
    let mut r = Lcg(7);
    for &old in &[false, true] {
        let mut w = Worst::default();
        for traction in 0..5i32 {
            let fs = match traction {
                0 => 0.0,
                1 => 1.0,
                _ => 0.4,
            };
            let driven = [fs * 0.5, fs * 0.5, (1.0 - fs) * 0.5, (1.0 - fs) * 0.5];
            // the drivetrain init's flags: RWD rears, FWD fronts, AWD all
            let flag = match traction {
                0 => [false, false, true, true],
                1 => [true, true, false, false],
                _ => [true; 4],
            };
            for _ in 0..20000 {
                let sr = [(); 4].map(|_| r.f() * 0.6 - 0.2);
                let al = [(); 4].map(|_| (r.f() - 0.5) * 0.8);
                // evoview's wheels 0 / 1 front, 2 / 3 rear; the game's FL FR RL RR
                let (es, ea) = crate::rigcar::tc_wheel_inputs(traction as u32, driven, sr, al, old);
                let (gs, ga) = game_tc_wheels(traction, flag, sr.map(|x| x as f64), al.map(|x| x as f64));
                w.add(es, gs, || format!("traction {traction} sr {sr:?}"));
                w.add(ea, ga, || format!("traction {traction} alpha {al:?}"));
            }
        }
        println!("TCXC wheel inputs ({}): worst {:.5} ({}), {} of {} off", if old { "EVOVIEW_TC_AWD_ALL" } else { "now" }, w.e, w.at, w.n_diff, w.n);
        if !old {
            assert!(w.e < 1e-6, "{}", w.at);
        } else {
            assert!(w.n_diff > 0, "the old path should read the fronts on an AWD car");
        }
    }
}

/// The auto-clutch: FUN_14268e8d0's rpm / gear / speed logic against
/// rigcar::auto_clutch_rpm (plus the standstill-brake rule the caller
/// applies), every fleet window.
#[test]
fn tcxc_autoclutch_grid() {
    let dt = crate::rigcar::DT;
    let windows = [(1500.0f32, 2500.0f32), (2000.0, 3000.0), (2000.0, 2500.0), (950.0, 1700.0), (4300.0, 4900.0)];
    let mut rpms: Vec<f32> = (0..=95).map(|i| i as f32 * 100.0).collect();
    for (lo, hi) in windows {
        rpms.extend([lo - 0.5, lo, lo + 0.5, hi - 0.5, hi, hi + 0.5]);
    }
    let vals = [0.0f32, 0.002, 0.003, 0.004, 0.3, 0.5, 0.996, 0.997, 1.0];
    for &old in &[false, true] {
        let mut w = Worst::default();
        for (lo, hi) in windows {
            for gear in -1..=6 {
                let gi = gear + 1;
                for &rpm in &rpms {
                    for &kmh in &[0.0f32, 3.0, 4.99, 5.01, 30.0, 150.0] {
                        for &gas in &[0.0f32, 0.2, 0.21, 1.0] {
                            for &brake in &[0.0f32, 0.3] {
                                for &v0 in &vals {
                                    let (_, g) = game_autoclutch(v0, gi, rpm, kmh, gas, brake, lo, hi, 1.0, dt);
                                    let mut e = crate::rigcar::auto_clutch_rpm(v0, gear, rpm, kmh, gas, lo, hi, dt, old);
                                    if brake > 0.2 && kmh < 5.0 {
                                        e = 0.0;
                                    }
                                    let e = e.clamp(0.0, 1.0);
                                    w.add(e, g, || format!("window {lo}-{hi} gear {gear} rpm {rpm} {kmh} km/h gas {gas} brake {brake} value {v0}: game {g} evoview {e}"));
                                }
                            }
                        }
                    }
                }
            }
        }
        println!("TCXC auto-clutch ({}): worst {:.4} ({}), {} of {} states off", if old { "EVOVIEW_AUTOCLUTCH_RATE_OLD" } else { "now" }, w.e, w.at, w.n_diff, w.n);
        if !old {
            assert!(w.e < 1e-6, "{}", w.at);
        }
    }
}
