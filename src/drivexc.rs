//! Numeric cross-check of the engine and the driveline - RigCar's
//! `engine_step` (rigcar.rs), the engine data, maps and turbos as carphys.rs
//! loads them, evophys.rs `Torsion` and `Diff` - against the game's
//! 20261209 code, transcribed here from the decompile (test only).
//!
//! The game side, by function:
//!   - the engine loader FUN_14262cea0 (20260907 FUN_14237b590): minimum
//!     (f5, 1000 when 0), limiter (f6, an int), limiterCycles (f7) ->
//!     (1000 / c) / 3 steps (50 when 0), limiter_type f61, hysteresis f62;
//!     the map records (EngineMapData, 0xa8 bytes: +0 type f9, +4
//!     powerMult f1, +0x10 the response curve f3, +0x90 throttleGainKRPM f4,
//!     +0x98 throttleRefRPMMove f8, +0x9c / +0xa0 the lags f6 / f7 as
//!     ((1 - lag) x 1.3333334) / 0.003, +0xa4 throttling_factor f10; none ->
//!     one type-0 record with the engine's f40 / f41 lags and 0.5); the turbo
//!     records (ctor FUN_14277a800); the peak power engine+0x440
//!     (FUN_14262e1c0 over FUN_14262bc60, every 50 rpm);
//!   - the drivetrain's engine call FUN_14254b190 (the gas, cut to
//!     gas_cut_off_level while the upshift cut runs above 5 km/h, 0 under);
//!   - the engine step FUN_14262e920 (the map FUN_14262c690, the lag, the
//!     limiter, the gas multiplier +0x438 into the lag state);
//!   - the ICE step FUN_14262f160 (curves FUN_142a2b2f0, the turbos
//!     FUN_14262f5a0 -> FUN_14277abf0 / FUN_14277a9d0, below `minimum`
//!     -0.05 x rpm, the map types FUN_14262c3f0 / FUN_14262c490, x air
//!     density / 1.2102);
//!   - the driveline twist FUN_142541b80 with FUN_142546040 (implicit) /
//!     FUN_142546180 (RK4) and the spring FUN_142540720, the clutch's slip
//!     torque FUN_142543730;
//!   - the axle diff's lock and plate heat FUN_142548dc0 (cases 0-5, heat
//!     FUN_1426804d0 / FUN_1426804f0) and its init FUN_142542d40;
//!   - the DCT ratio blend FUN_142549860.
//! Constants from the 20261209 .rdata: 100 / 0.01 (DAT_143481088 /
//! DAT_14349a618), 1.2102 (DAT_1435c3b44), -0.01 / -0.05 (DAT_14369a248 /
//! DAT_1435668c4), pi as 3.14159 and 30 (DAT_143481050 / DAT_143481074),
//! 0.2 / 0.5 (DAT_14348f5ec / DAT_14348100c), the twist's 0.5 / 0.666667 /
//! 1.3333 / 3 / 6 and 0.9f (DAT_1434916f8, DAT_14603e930, DAT_14603e940,
//! DAT_143481030, DAT_14349a658, DAT_146038700), the clutch's 4
//! (DAT_143481040), the diff's 0.01 / 0.1 / 2 pi / 60 / 80 / 5
//! (DAT_14603e910, DAT_1460386e0, DAT_146039030, DAT_146039070,
//! DAT_143685430, DAT_14349a694), the air's 1.2922 / 0.0041 / 0.0001333 at
//! 26 C (FUN_1424fe590, DAT_14603b9d0 / c0 / bc).
//!
//! `cargo test --release drivexc -- --ignored --nocapture` (needs the game's
//! content.kspkg; EVOVIEW_PKG overrides the path; EVOVIEW_XCHECK_CARS=a,b
//! limits the cars). The evoview side runs as the rig runs it: two 1.5 ms
//! substeps per 3 ms game step.

use super::{RigCar, DT};
use crate::proto::{fields, Val};
use glam::Vec3;

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// FUN_142a2b2f0: the game's curve lookup in f32, clamped at both ends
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

/// proto3 scalar (absent = 0), float or varint
fn getf(d: &[u8], a: usize, b: usize, want: u32) -> f32 {
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
        }
    });
    v
}

fn geti(d: &[u8], a: usize, b: usize, want: u32) -> i32 {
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
    v as i32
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

fn gets(d: &[u8], a: usize, b: usize, want: u32) -> Option<String> {
    subs(d, a, b, want).first().map(|&(x, y)| String::from_utf8_lossy(&d[x..y]).into_owned()).filter(|s| !s.is_empty())
}

// ---------------------------------------------------------------- engine

#[derive(Clone, Debug)]
struct GMap {
    kind: i32,
    mult: f32,
    curve: Vec<(f32, f32)>,
    gain: f32,
    refm: f32,
    up: f32,
    dn: f32,
    throttling: f32,
}

/// a turbo record (FUN_14277a800) and its state
#[derive(Clone, Debug)]
struct GTurbo {
    maxb: f32,   // +0x74
    up: f32,     // +0x78
    dn: f32,     // +0x7c
    kpl: f32,    // +0x80
    rref: f32,   // +0x84
    grpm: f32,   // +0x88
    ggas: f32,   // +0x8c
    wg: f32,     // +0x90
    level: f32,  // +0x68
    adj: bool,   // +0x94
    spool: f32,  // +0x6c
    last: f32,   // +0x70
    ctrl: Option<crate::evophys::DynCtrl>,
    wgctrl: Option<crate::evophys::DynCtrl>,
}

impl GTurbo {
    /// FUN_14277abf0(turbo, gas, rpm, dt)
    fn step(&mut self, gas: f32, rpm: f32, dt: f32) {
        let mut tgt = 0.0f32;
        if 0.0 < rpm && 0.0 < gas {
            let a = (rpm / self.rref).min(1.0).max(0.0).powf(self.grpm);
            tgt = a * gas.min(1.0).max(0.0).powf(self.ggas);
        }
        let s = self.spool;
        let k = if tgt <= s {
            dt * self.dn
        } else {
            let d = ((rpm - self.last) / (dt * 1000.0)).max(0.0);
            (self.up / (d * self.kpl + 1.0)) * dt
        };
        let k = k.min(1.0).max(0.0);
        self.spool = s + k * (tgt - s);
        if self.wg != 0.0 {
            let cap = self.wg * self.level;
            if cap < self.maxb * self.spool {
                self.spool = cap / self.maxb;
            }
        }
        self.last = rpm;
    }

    /// FUN_14277aa00(turbo, rpm, gas): the boost with no lag
    fn at(&self, rpm: f32, gas: f32, maxb: f32, wg: f32) -> f32 {
        let mut f = 0.0f32;
        if 0.0 < rpm && 0.0 < gas {
            f = (rpm / self.rref).min(1.0).max(0.0).powf(self.grpm) * gas.min(1.0).max(0.0).powf(self.ggas);
        }
        if wg != 0.0 {
            let cap = wg * self.level;
            if cap < maxb * f {
                f = cap / maxb;
            }
        }
        f * maxb
    }
}

#[derive(Clone, Debug)]
struct GEngine {
    power: Vec<(f32, f32)>,
    coast: Vec<(f32, f32)>,
    inertia: f32,
    minimum: i32,
    limiter: i32,
    steps: i32,
    lim_type: i32,
    hyst: i32,
    maps: Vec<GMap>,
    ix: usize,
    turbos: Vec<GTurbo>,
    pmax: f32,
    // state
    state: f32, // +0x378
    flag: bool, // +0x430
    count: i32, // +0x434
}

fn rate(lag: f32) -> f32 {
    ((1.0 - lag) * 1.3333334f32) / 0.003f32
}

impl GEngine {
    /// FUN_14262cea0 on the engine message d[a..b]
    /// `files`: the TurboData of each turbos_to_load path (f29), which the
    /// car assembler (20261209 FUN_1418cd280) puts in place of the engine
    /// file's own f24 records before this loader runs
    fn load(d: &[u8], a: usize, b: usize, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>, ix: usize, files: &[Vec<u8>]) -> GEngine {
        let minimum = match geti(d, a, b, 5) { 0 => 1000, m => m };
        let cyc = geti(d, a, b, 7);
        let steps = if cyc == 0 { 50 } else { (1000 / cyc) / 3 };
        let mut maps: Vec<GMap> = subs(d, a, b, 4).into_iter().map(|(x, y)| GMap {
            kind: geti(d, x, y, 9),
            mult: getf(d, x, y, 1),
            curve: gets(d, x, y, 3).map(|p| curve(&p)).unwrap_or_default(),
            gain: getf(d, x, y, 4),
            refm: getf(d, x, y, 8),
            up: rate(getf(d, x, y, 6)),
            dn: rate(getf(d, x, y, 7)),
            throttling: getf(d, x, y, 10),
        }).collect();
        if maps.is_empty() {
            maps.push(GMap { kind: 0, mult: 1.0, curve: Vec::new(), gain: 0.0, refm: 0.0, up: rate(getf(d, a, b, 40)), dn: rate(getf(d, a, b, 41)), throttling: 0.5 });
        }
        let rec = |d: &[u8], x: usize, y: usize| GTurbo {
            maxb: getf(d, x, y, 1), up: rate(getf(d, x, y, 2)), dn: rate(getf(d, x, y, 3)), kpl: getf(d, x, y, 15),
            rref: getf(d, x, y, 4), grpm: getf(d, x, y, 5), ggas: getf(d, x, y, 6), wg: getf(d, x, y, 7), level: 1.0,
            adj: getf(d, x, y, 8) != 0.0, spool: 0.0, last: 0.0, ctrl: None, wgctrl: None,
        };
        // (EVOVIEW_TURBO_INLINE=1 on evoview's side: compare with the f24
        // records, as this cross-check did before)
        let mut turbos: Vec<GTurbo> = if crate::carphys::turbo_inline_old() && !subs(d, a, b, 24).is_empty() {
            subs(d, a, b, 24).into_iter().map(|(x, y)| rec(d, x, y)).collect()
        } else {
            files.iter().map(|f| rec(f, 0, f.len())).collect()
        };
        let _ = turbos.iter().any(|t| t.adj);
        let load_ctrl = |x: usize, y: usize, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>| {
            let mut c = crate::evophys::DynCtrl::read(d, x, y);
            for st in &mut c.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = curve(&st.lut_path);
                }
            }
            c
        };
        for (i, (x, y)) in subs(d, a, b, 25).into_iter().enumerate() {
            let c = load_ctrl(x, y, curve);
            if let Some(t) = turbos.get_mut(i) {
                t.ctrl = Some(c).filter(|c| !c.is_empty());
            }
        }
        for (i, (x, y)) in subs(d, a, b, 26).into_iter().enumerate() {
            let c = load_ctrl(x, y, curve);
            if let Some(t) = turbos.get_mut(i) {
                t.wgctrl = Some(c).filter(|c| !c.is_empty());
            }
        }
        let mut g = GEngine {
            power: gets(d, a, b, 2).map(|p| curve(&p)).unwrap_or_default(),
            coast: gets(d, a, b, 3).map(|p| curve(&p)).unwrap_or_default(),
            inertia: getf(d, a, b, 1),
            minimum, limiter: geti(d, a, b, 6), steps, lim_type: geti(d, a, b, 61), hyst: geti(d, a, b, 62),
            maps, ix: ix.min(usize::MAX), turbos, pmax: 0.0, state: 0.0, flag: false, count: 0,
        };
        if g.ix >= g.maps.len() {
            g.ix = 0;
        }
        g.pmax = g.max_power();
        g
    }

    /// FUN_14262e1c0: every 50 rpm, FUN_14262bc60 at full gas
    fn max_power(&self) -> f32 {
        let Some(last) = self.power.last().map(|p| p.0) else { return 0.0 };
        // (run at the load: the first map record, the turbos' level 1)
        let m = &self.maps[0];
        let (mut best, mut i, mut r) = (0.0f32, 0i32, 0.0f32);
        if 0.0 < last {
            loop {
                let mut boost = 0.0;
                for t in &self.turbos {
                    let mut inp = crate::evophys::CtrlInputs([0.0; 33]);
                    (inp.0[2], inp.0[18]) = (1.0, r);
                    let wg = t.wgctrl.clone().map_or(t.wg, |mut c| c.step(&inp));
                    let mb = t.ctrl.clone().map_or(t.maxb, |mut c| c.step(&inp));
                    boost += t.at(r, 1.0, mb, wg);
                }
                let tq = lut(&self.power, r) * m.mult * (boost + 1.0);
                let pw = ((r * 6.28318) / 60.0) * tq;
                if best < pw {
                    best = pw;
                }
                i += 50;
                r = i as f32;
                if !(r < last) {
                    break;
                }
            }
        }
        best
    }

    /// FUN_14262c690: the map's response
    fn response(&self, gas: f32, rpm: f32) -> f32 {
        let m = &self.maps[self.ix];
        if m.curve.is_empty() {
            return gas;
        }
        let y = (lut(&m.curve, gas * 100.0) * 0.01).min(1.0).max(0.0);
        if m.kind != 0 {
            return y;
        }
        let l = self.limiter as f32;
        let f = l * y * m.refm;
        let e = (1.0 - ((l - rpm) * m.gain) / (l - f)).min(1.0).max(0.0);
        let e = if rpm < f { 0.0 } else { e };
        y.powf(e)
    }

    /// FUN_14262c3f0
    fn type1(&self, rpm: f32, gas: f32, p: f32, c: f32, th: f32) -> f32 {
        let w = (rpm * 3.14159) / 30.0;
        let mut f1 = (p - c) * w;
        let lim = th * self.pmax;
        if lim * gas <= f1 {
            f1 = (((1.0 - gas as f64) * lim as f64 + f1 as f64) * gas as f64) as f32;
        }
        (w * c + f1) / w
    }

    /// FUN_14262c490
    fn type2(&self, rpm: f32, gas: f32, p: f32, c: f32, th: f32) -> f32 {
        let w = (rpm * 3.14159) / 30.0;
        let f9 = (p - c) * w;
        let f2 = ((1.0 - th) * gas + th) * f9;
        let f3 = self.pmax * gas;
        let f4 = (self.pmax * th * (1.0 - gas) + f9) * gas;
        let f5 = f3 * 0.2;
        let f6 = f5 * th * (1.0 - gas);
        let out = if 1.0 <= gas || th <= 0.0 || f6 <= 0.0 {
            f4.min(f2)
        } else {
            let x = ((f3 - f9) / f5) * 0.5 + 0.5;
            let x = if 0.0 <= x { x } else { 0.0 };
            let x = if x <= 1.0 { x } else { 1.0 };
            (x * f2 + (1.0 - x) * f4) - x * f6 * (1.0 - x)
        };
        (w * c + out) / w
    }

    /// FUN_14254b190 -> FUN_14262e920 -> FUN_14262f160 (ignition on, not
    /// switched off, no launch control, full health): the torque, N m
    #[allow(clippy::too_many_arguments)]
    fn step(&mut self, car_gas: f32, kmh: f32, rho: f32, rpm: f32, cut: Option<f32>, tc: f32, inp: &crate::evophys::CtrlInputs, dt: f32) -> f32 {
        // the drivetrain's call
        let gas = match cut {
            Some(c) => if 5.0 < kmh { c.min(car_gas) } else { 0.0 },
            None => car_gas,
        };
        // the engine step
        let g = self.response(gas, rpm);
        let m = self.maps[self.ix].clone();
        let s = self.state;
        let r = if g <= s { m.dn } else { m.up };
        let k = (dt * r).min(1.0).max(0.0);
        let mut s = k * (g - s) + s;
        if self.limiter != 0 && (self.limiter as f32) < rpm {
            self.count = self.steps;
            self.flag = true;
        }
        if self.flag {
            if self.lim_type == 0 {
                self.count -= 1;
                if self.count < 1 {
                    self.flag = false;
                }
            } else if self.lim_type == 1 && rpm <= (self.limiter - self.hyst) as f32 {
                self.flag = false;
            }
            s = 0.0;
        }
        self.state = s * tc;
        // the ICE step
        let mut p = lut(&self.power, rpm);
        let mut c = lut(&self.coast, rpm);
        // the turbos (FUN_14262f5a0): controllers, then the spool at 3 ms
        let mut boost = 0.0f32;
        for t in &mut self.turbos {
            if let Some(cc) = t.ctrl.as_mut() {
                t.maxb = cc.step(inp);
            }
            if let Some(cc) = t.wgctrl.as_mut() {
                t.wg = cc.step(inp);
            }
            t.step(self.state, rpm.max(0.0), 0.003);
            boost += t.maxb * t.spool;
        }
        if boost != 0.0 {
            p *= boost + 1.0;
        }
        let rr = rho / 1.2102;
        let mut pm = p * m.mult;
        if rpm <= self.minimum as f32 {
            // (the coast is zeroed first, then both become -0.05 x rpm)
            // running, not cranking: the engine makes no power under minimum
            c = rpm * -0.05;
            pm = c;
        }
        let t = if !self.maps.is_empty() && 0.0 < rpm && m.kind == 1 {
            self.type1(rpm, self.state, pm, c, m.throttling) * rr
        } else if !self.maps.is_empty() && 0.0 < rpm && m.kind == 2 {
            self.type2(rpm, self.state, pm, c, m.throttling) * rr
        } else {
            ((pm - c) * self.state + c) * rr
        };
        t
    }
}

/// the engine message of a car's data (CarData f20's file, else inline f4)
fn engine_bytes(vfs: &mut crate::load::Vfs) -> Option<Vec<u8>> {
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    if let Some(p) = gets(&d, 0, d.len(), 20) {
        if let Some(k) = vfs.find(&p, None) {
            return Some(vfs.read(&k));
        }
    }
    let (a, b) = *subs(&d, 0, d.len(), 4).first()?;
    Some(d[a..b].to_vec())
}

/// the largest difference, scaled by max(|game|, floor)
#[derive(Default)]
struct Worst {
    e: f64,
    at: String,
}

impl Worst {
    fn add(&mut self, ev: f64, gm: f64, floor: f64, at: impl FnOnce() -> String) {
        let e = (ev - gm).abs() / gm.abs().max(floor);
        if e > self.e {
            self.e = e;
            self.at = format!("{} (evoview {ev:.3} game {gm:.3})", at());
        }
    }
}

/// a 3 ms input: (pedal, rpm, tc multiplier, upshift cut on, km/h)
type In = (f32, f32, f32, bool, f32);

fn scenarios(lim: f32, minimum: f32) -> Vec<(&'static str, Vec<In>)> {
    let n = |s: f32| (s / 0.003) as usize;
    let lim = if lim > 0.0 { lim } else { 7000.0 };
    let mut out = Vec::new();
    // steady grid: each (rpm, pedal) held 1.2 s, compared on its last step
    let mut grid = Vec::new();
    let mut r = (minimum + 50.0).max(1100.0);
    while r < lim - 100.0 {
        for p in [0.0, 0.1, 0.25, 0.5, 0.75, 1.0] {
            for _ in 0..n(1.2) {
                grid.push((p, r, 1.0, false, 100.0));
            }
        }
        r += 500.0;
    }
    out.push(("steady grid", grid));
    // pedal steps at 0.7 of the limiter
    let r7 = 0.7 * lim;
    let ps = [0.0, 1.0, 0.3, 0.8, 0.0, 0.5, 1.0, 0.1];
    out.push(("pedal steps", (0..n(4.0)).map(|i| (ps[(i * 8) / n(4.0)], r7, 1.0, false, 100.0)).collect()));
    // full gas, the revs swept up through the limiter and back
    out.push(("limiter sweep", (0..n(3.0)).map(|i| {
        let t = i as f32 / n(3.0) as f32;
        let r = if t < 0.5 { 0.85 * lim + t * 2.0 * 0.2 * lim } else { 1.05 * lim - (t - 0.5) * 2.0 * 0.2 * lim };
        (1.0, r, 1.0, false, 150.0)
    }).collect()));
    // the TC cutting in 30 ms bursts
    let tcs = [1.0, 0.5, 1.0, 0.2, 0.8, 1.0, 0.0, 1.0];
    out.push(("tc cuts", (0..n(2.0)).map(|i| (1.0, r7, if i < n(1.0) { tcs[(i / 10) % 8] } else { 1.0 }, false, 120.0)).collect()));
    // upshift cuts (60 ms every 0.5 s) at 100 km/h and at 3 km/h
    out.push(("upshift cuts", (0..n(2.0)).map(|i| (1.0, 0.8 * lim, 1.0, (i % n(0.5)) < 20, if i < n(1.0) { 100.0 } else { 3.0 })).collect()));
    // part gas, the revs swept up from under the minimum
    out.push(("low revs", (0..n(2.0)).map(|i| (0.3, 300.0 + 1500.0 * i as f32 / n(2.0) as f32, 1.0, false, 20.0)).collect()));
    // a spool: gas 0 -> 1 with the revs climbing to the limiter
    out.push(("spool", (0..n(3.0)).map(|i| {
        let t = i as f32 * 0.003;
        (if t < 0.3 { 0.0 } else { 1.0 }, 2000.0 + (lim - 2300.0) * (t / 3.0), 1.0, false, 80.0)
    }).collect()));
    out
}

fn new_rig(p: &crate::carphys::Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    let mut rc = RigCar::new(p, centres, 0.5, 0.6, 0.0, [0.0; 3]);
    rc.ers = None;
    rc.battery = None;
    rc.fuel0 = 0.0;
    rc.running = true;
    rc.ign_on = true;
    rc
}

#[test]
#[ignore]
fn drivexc_engine() {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let rho = 1.2922 - 0.0041 * 26.0;
    let (mut n_bad, mut n_cmp, mut n_cars) = (0, 0u64, 0);
    let mut worst_all: Vec<(f64, String)> = Vec::new();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        if p.electric {
            println!("DRIVEXC {car}: skipped (electric)");
            continue;
        }
        let Some(ed) = engine_bytes(&mut vfs) else { continue };
        // the car assembler: one TurboData per turbos_to_load path
        let keys: Vec<_> = subs(&ed, 0, ed.len(), 29).into_iter()
            .filter_map(|(x, y)| vfs.find(&String::from_utf8_lossy(&ed[x..y]), None)).collect();
        let files: Vec<Vec<u8>> = keys.iter().map(|k| vfs.read(k)).collect();
        let mut curve = |path: &str| -> Vec<(f32, f32)> {
            match vfs.find(path, None) {
                Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
                None => Vec::new(),
            }
        };
        let mut g0 = GEngine::load(&ed, 0, ed.len(), &mut curve, p.map_ix, &files);
        // the setup's turbo level (FUN_1424b11c0 -> turbo+0x68) on an
        // adjustable turbo, after the load's peak power
        for (gt, et) in g0.turbos.iter_mut().filter(|t| t.maxb > 0.0 || t.ctrl.is_some()).zip(&p.turbos) {
            if gt.adj {
                gt.level = et.level;
            }
        }
        n_cars += 1;
        // the loader: evoview's numbers against the game's
        let mut ld = Vec::new();
        let mut chk = |name: &str, ev: f64, gm: f64| {
            if (ev - gm).abs() > 1e-4 * gm.abs().max(1.0) {
                ld.push(format!("{name}: evoview {ev} game {gm}"));
            }
        };
        let gm = &g0.maps[g0.ix];
        let em = p.maps.get(p.map_ix);
        chk("engine inertia f1", p.engine_inertia as f64, g0.inertia as f64);
        chk("minimum f5 (engine+0x12c; 1000 when 0) / evoview idle", p.idle_rpm as f64, g0.minimum as f64);
        chk("limiter f6 (engine+0x130)", p.limiter_rpm.max(3000.0) as f64, g0.limiter as f64);
        chk("limiter steps (engine+0x13c)", p.limiter_steps() as f64, g0.steps as f64);
        chk("limiter type f61", if p.limiter_hysteretic { 1.0 } else { 0.0 }, g0.lim_type as f64);
        if g0.lim_type == 1 {
            chk("hysteresis f62", p.limiter_hysteresis as f64, g0.hyst as f64);
        }
        chk("map count", p.maps.len() as f64, g0.maps.len() as f64);
        if let Some(em) = em {
            chk("map type", em.kind as f64, gm.kind as f64);
            chk("map powerMult (selected)", p.power_mult as f64, gm.mult as f64);
            chk("map rate up", em.rate_up as f64, gm.up as f64);
            chk("map rate dn", em.rate_dn as f64, gm.dn as f64);
            chk("map gain", em.gain_krpm as f64, gm.gain as f64);
            chk("map ref", em.ref_move as f64, gm.refm as f64);
            chk("map throttling", em.throttling as f64, gm.throttling as f64);
            chk("map curve points", em.curve.len() as f64, gm.curve.len() as f64);
        }
        chk("power curve points", p.torque.len() as f64, g0.power.len() as f64);
        chk("coast curve points", p.coast.len() as f64, g0.coast.len() as f64);
        // (the game keeps a turbo with no max_boost and no controller - the
        // second record of the twin-turbo cars; it adds no boost, evoview
        // drops it)
        let live = g0.turbos.iter().filter(|t| t.maxb > 0.0 || t.ctrl.is_some()).count();
        chk("turbos that can boost", p.turbos.len() as f64, live as f64);
        if p.turbos.len() != live {
            println!("DRIVEXC {car}   game turbos (max_boost, wastegate, controller, wastegate controller): {:?}",
                g0.turbos.iter().map(|t| (t.maxb, t.wg, t.ctrl.is_some(), t.wgctrl.is_some())).collect::<Vec<_>>());
        }
        for (i, (t, g)) in p.turbos.iter().zip(&g0.turbos).enumerate() {
            chk(&format!("turbo {i} max_boost"), t.max_boost as f64, g.maxb as f64);
            chk(&format!("turbo {i} wastegate"), t.wastegate as f64, g.wg as f64);
            chk(&format!("turbo {i} rpm_Ref"), t.rpm_ref as f64, g.rref as f64);
            chk(&format!("turbo {i} gamma_Rpm"), t.gamma_rpm_raw as f64, g.grpm as f64);
            chk(&format!("turbo {i} gamma_Gas"), t.gamma_gas as f64, g.ggas as f64);
            chk(&format!("turbo {i} k_plenum"), t.k_plenum as f64, g.kpl as f64);
            chk(&format!("turbo {i} up rate"), rate(t.lag_up) as f64, g.up as f64);
            chk(&format!("turbo {i} dn rate"), rate(t.lag_dn) as f64, g.dn as f64);
            chk(&format!("turbo {i} controller"), (!t.dyn_ctrl.is_empty()) as u8 as f64, g.ctrl.is_some() as u8 as f64);
            chk(&format!("turbo {i} wastegate controller"), (!t.wg_ctrl.is_empty()) as u8 as f64, g.wgctrl.is_some() as u8 as f64);
        }
        chk("peak power engine+0x440 (W)", p.max_power() as f64, g0.pmax as f64);
        let peak = g0.power.iter().fold(0.0f32, |a, q| a.max(q.1)) as f64 * gm.mult as f64;
        // the scenarios
        let mut lines = Vec::new();
        let mut bad = !ld.is_empty();
        for (name, seq) in scenarios(g0.limiter as f32, g0.minimum as f32) {
            let mut g = g0.clone();
            let mut rc = new_rig(&p);
            rc.rho = rho;
            let (mut wt, mut ws) = (Worst::default(), Worst::default());
            let held = name == "steady grid";
            for (i, &(ped, rpm, tc, cut, kmh)) in seq.iter().enumerate() {
                rc.engine_w = rpm * std::f32::consts::TAU / 60.0;
                rc.rpm = rpm;
                rc.thr = ped;
                rc.tc_mult = tc;
                rc.cut_left = if cut { 0.05 } else { 0.0 };
                rc.v = rc.forward() * (kmh / 3.6);
                let inp = rc.ctrl_inputs();
                let tg = g.step(ped, kmh, rho, rpm, cut.then_some(rc.gb.gas_cut.max(0.0)), tc, &inp, 0.003);
                let mut te = 0.0;
                for _ in 0..2 {
                    te = rc.engine_step(ped, rpm, DT / 2.0).0;
                }
                if held && (i + 1) % 400 != 0 {
                    continue;
                }
                let at = || format!("t {:.3} pedal {ped:.2} rpm {rpm:.0} tc {tc:.1}{}", i as f32 * 0.003, if cut { " cut" } else { "" });
                wt.add(te as f64, tg as f64, 0.05 * peak, at);
                ws.add(rc.thr_state as f64, g.state as f64, 0.05, || format!("t {:.3} pedal {ped:.2} rpm {rpm:.0}", i as f32 * 0.003));
                n_cmp += 1;
            }
            // under EngineData minimum the game's engine makes -0.05 x rpm
            // (FUN_14262f160); with EVOVIEW_IDLE_HOLD_OLD=1 evoview holds its
            // idle with a throttle of its own there (then reported, not
            // counted)
            if (wt.e > 0.005 || ws.e > 0.005) && (name != "low revs" || !crate::rigcar::idle_hold_old()) {
                bad = true;
            }
            worst_all.push((wt.e, format!("{car} {name}: {}", wt.at)));
            lines.push(format!("  {name:14} torque {:.3} % at {} | throttle state {:.3} % at {}", wt.e * 100.0, wt.at, ws.e * 100.0, ws.at));
        }
        if bad {
            n_bad += 1;
        }
        // what the map type does at part gas (no boost, no lag): 10 / 30 %
        // gas at 0.7 of the limiter, type 0's blend against the map's own
        let r7 = 0.7 * g0.limiter as f32;
        let (pw, cs) = (lut(&g0.power, r7) * gm.mult, lut(&g0.coast, r7));
        let part = [0.1f32, 0.3].map(|s| {
            let t0 = (pw - cs) * s + cs;
            let tk = match gm.kind { 1 => g0.type1(r7, s, pw, cs, gm.throttling), 2 => g0.type2(r7, s, pw, cs, gm.throttling), _ => t0 };
            format!("{:.0}% gas {t0:.0} -> {tk:.0} N m", s * 100.0)
        });
        println!("DRIVEXC {car}{} map {} type {} throttling {} | minimum {} (coast there {:.1} N m, idles at {:.0}) limiter {} cycles {} steps {} (evoview {}) | peak power {:.0} kW, {} turbo(s) | at {r7:.0} rpm type 0 -> map type: {}",
            if bad { " DIFF" } else { "" }, g0.ix, gm.kind, gm.throttling, g0.minimum, lut(&g0.coast, g0.minimum as f32 + 1.0), crate::rigcar::idle_start_rpm(&p), g0.limiter, p.limiter_cycles, g0.steps, p.limiter_steps(), g0.pmax / 1000.0, g0.turbos.len(), part.join(", "));
        for l in &ld {
            println!("DRIVEXC {car}   loader: {l}");
        }
        for l in &lines {
            println!("DRIVEXC {car}{l}");
        }
    }
    worst_all.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    for (e, w) in worst_all.iter().take(10) {
        println!("DRIVEXC worst torque {:.3} %: {w}", e * 100.0);
    }
    println!("DRIVEXC engine: {n_cars} cars, {n_cmp} compared steps, {n_bad} with a difference > 0.5 % or a loader mismatch");
}

// ------------------------------------------------------------- driveline

/// a diff as the init FUN_142542d40 keeps it (float index in the comments)
#[derive(Clone, Debug)]
struct GDiff {
    kind: i32,        // [0xc] (1 when power and coast are both >= 1)
    power: f32,       // [0] f1
    coast: f32,       // [1] f2
    preload: f32,     // [2] f3
    ramp: bool,       // +0x14, the setup's flag
    ramp_power: f32,  // [6] f14 x 0.017453
    ramp_coast: f32,  // [7] f15 x 0.017453
    ramp_r: f32,      // [8] f16
    fric_r: f32,      // [9] f17
    mu: f32,          // [10] f18
    faces: f32,       // [0xb] (int) f19
    tbr_coast: f32,   // [0xd] f12
    tbr_power: f32,   // [0xe] f11
    surface: f32,     // [0xf] f6 (0.3)
    htc: f32,         // [0x10] f7 (30)
    cap: f32,         // [0x20] f5 (500)
    temp: f32,        // [0x21]
    mu_temp: Vec<(f32, f32)>,
    mu_rpm: Vec<(f32, f32)>,
}

impl GDiff {
    fn load(d: &[u8], a: usize, b: usize, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>) -> GDiff {
        let (power, coast) = (getf(d, a, b, 1), getf(d, a, b, 2));
        let mut kind = geti(d, a, b, 4);
        if 1.0 <= power && 1.0 <= coast {
            kind = 1;
        }
        let or = |x: f32, v: f32| if x == 0.0 { v } else { x };
        GDiff {
            kind, power, coast, preload: getf(d, a, b, 3), ramp: false,
            ramp_power: 0.017453 * getf(d, a, b, 14), ramp_coast: 0.017453 * getf(d, a, b, 15),
            ramp_r: getf(d, a, b, 16), fric_r: getf(d, a, b, 17), mu: getf(d, a, b, 18), faces: getf(d, a, b, 19) as i32 as f32,
            tbr_coast: getf(d, a, b, 12), tbr_power: getf(d, a, b, 11),
            surface: or(getf(d, a, b, 6), 0.3), htc: or(getf(d, a, b, 7), 30.0), cap: or(getf(d, a, b, 5), 500.0), temp: 25.0,
            mu_temp: gets(d, a, b, 20).map(|p| curve(&p)).unwrap_or_default(),
            mu_rpm: gets(d, a, b, 21).map(|p| curve(&p)).unwrap_or_default(),
        }
    }

    /// FUN_142548dc0: the torque the diff hands FUN_14254b0f0 /
    /// FUN_14254b470 (signed, against dw = w_l - w_r) for cases 0 / 2 / 3 /
    /// 4; None for the spool (1) and the vectoring diff (5)
    fn torque(&self, t: f32, dw: f64, tl: f32, tr: f32) -> Option<f64> {
        match self.kind {
            0 => Some((dw / (dw.abs() + 0.009999999776482582)) * self.lsd_lock(t, dw)),
            2 | 3 => {
                let m = (tr.abs().min(tl.abs()) * if t <= 0.0 { self.tbr_coast } else { self.tbr_power }) as f64;
                let s = if dw > 0.0 { 1.0 } else if dw < 0.0 { -1.0 } else { 0.0 };
                let x = ((tl - tr) as f64).abs() * s;
                Some(x.max(-m).min(m))
            }
            4 => {
                let l = if t <= 0.0 { (self.coast as f64 * t as f64).abs() } else { self.power as f64 * t as f64 };
                Some((dw / (dw.abs() + 0.009999999776482582)) * (l + self.preload as f64))
            }
            _ => None,
        }
    }

    /// case 0's lock before the smoothed sign (diff[0x66], the snap's bound)
    fn lsd_lock(&self, t: f32, dw: f64) -> f64 {
        {
            {
                let rpm = ((dw.abs() / 6.283180236816406) * 60.0) as f32;
                let mut mu = self.mu;
                if !self.mu_temp.is_empty() {
                    mu *= lut(&self.mu_temp, self.temp);
                }
                if !self.mu_rpm.is_empty() {
                    mu *= lut(&self.mu_rpm, rpm);
                }
                let lock = if t <= 0.0 {
                    if self.ramp {
                        let f = t.abs() * self.faces * mu * self.fric_r;
                        (f / (self.ramp_coast.tan() * self.ramp_r)) as f64
                    } else {
                        (self.coast as f64 * t as f64).abs()
                    }
                } else if !self.ramp {
                    self.power as f64 * t as f64
                } else {
                    let f = self.faces * mu * self.fric_r * t;
                    (f / (self.ramp_power.tan() * self.ramp_r)) as f64
                } + self.preload as f64;
                lock
            }
        }
    }

    /// The 2WD axle step (20261209 FUN_142547d40): the rigid update
    /// (FUN_142540a90) moves both shafts and the box by the engine's and both
    /// tyres' torques over every inertia (`i_all`), then the diff
    /// (FUN_142548dc0): case 0 the box speed to both shafts when |w_r -
    /// w_box| < 0.1, |dw| < 0.1 and |T_l - T_r| <= the lock (diff[0x66]),
    /// else FUN_14254b0f0; case 1 both to the box; cases 2 / 3
    /// FUN_14254b0f0. FUN_14254b0f0 (L, I_l, I_r the shafts' +0x10): w_r +=
    /// dt L / (I_l + I_r), w_l -= the same; w_l += dt (T_l - T_r) / (I_l +
    /// I_r), w_r -= the same.
    #[allow(clippy::too_many_arguments)]
    fn axle_step(&self, dt: f64, t_in: f32, w: &mut [f64; 3], tl: f32, tr: f32, i_all: f64, i_shaft: f64) {
        let d = dt * (t_in + tl + tr) as f64 / i_all;
        for x in w.iter_mut() {
            *x += d;
        }
        let dw = w[0] - w[1];
        let snap = match self.kind {
            0 => (w[1] - w[2]).abs() < 0.1 && dw.abs() < 0.1 && ((tl - tr) as f64).abs() <= self.lsd_lock(t_in, dw),
            1 => true,
            _ => false,
        };
        if snap {
            (w[0], w[1]) = (w[2], w[2]);
            return;
        }
        let Some(l) = self.torque(t_in, dw, tl, tr) else { return };
        let s = i_shaft + i_shaft;
        w[1] += dt * l / s;
        w[0] -= dt * l / s;
        w[0] += dt * (tl - tr) as f64 / s;
        w[1] -= dt * (tl - tr) as f64 / s;
    }

    /// the plates' heat (FUN_1426804d0 then FUN_1426804f0), case 0 only
    fn heat(&mut self, lock: f64, dw: f64, speed: f32, amb: f32, dt: f32) {
        let q = (lock * dw).abs() as f32;
        self.temp += dt * q / self.cap;
        let k = (speed / 80.0).min(1.0).max(0.0) * self.htc + 5.0;
        self.temp += k * (amb - self.temp) * self.surface * dt / self.cap;
    }
}

/// a 2WD axle input at t s: (axle torque in, N m; tyre mu left / right;
/// loads left / right, N; road speed m/s; wheel speed at the start, rad/s)
type PairIn = (f32, [f32; 2], [f32; 2], f32, f32);

fn pair_scenarios() -> Vec<(&'static str, Box<dyn Fn(f32) -> PairIn>)> {
    vec![
        ("split-mu launch", Box::new(|t: f32| (if t < 0.2 { 0.0 } else { 2400.0 }, [1.2, 0.45], [4000.0, 4000.0], 0.5 + 4.0 * t, 1.5 / 0.33))),
        ("cornering on power", Box::new(|t: f32| (if t < 0.5 { 150.0 } else { 900.0 }, [1.2, 1.2], [6500.0, 1400.0], 25.0, 25.0 / 0.33))),
        ("coast in a corner", Box::new(|t: f32| (if t < 0.3 { 0.0 } else { -450.0 }, [1.1, 1.1], [2200.0, 5800.0], 30.0 - 3.0 * t, 30.0 / 0.33))),
        ("on / off the gas", Box::new(|t: f32| (700.0 * (t * 6.0).sin(), [1.0, 0.9], [4800.0, 3000.0], 18.0, 18.0 / 0.33))),
        ("straight, even", Box::new(|t: f32| (300.0 + 200.0 * t, [1.1, 1.1], [4000.0, 4000.0], 20.0 + t, 20.0 / 0.33))),
    ]
}

/// the driveline twist FUN_142541b80 (clutch locked or slipping: `t` is
/// the torque in), its implicit step FUN_142546040 or RK4 FUN_142546180
/// with the spring FUN_142540720; returns (engine-side delta x gear,
/// wheel-side delta / final)
#[derive(Clone, Debug, Default)]
struct GTwist {
    k: f32,
    zeta: f32,
    maxt: f32,
    mult: f32,
    nonlin: bool,
    x: f64,
    v: f64,
    th: f64,
    we: f64,
}

impl GTwist {
    #[allow(clippy::too_many_arguments)]
    fn step(&mut self, dt: f64, t: f32, g: f64, iwheels: f64, ieng: f64, gear: f32, fin: f32) -> (f64, f64) {
        let zeta = self.zeta as f64;
        let ie = ieng * (gear * gear) as f64;
        let iw = iwheels / (fin * fin) as f64;
        let wn = ((1.0 / iw + 1.0 / ie) * self.k as f64).sqrt();
        let force = g / fin as f64 - (gear * t) as f64;
        let m = iw + iw;
        let (x, v) = if !self.nonlin {
            let a = force / m;
            let h = dt * 0.5;
            let w2 = wn * wn;
            let gg = ((zeta + zeta) * wn + h * w2) * h;
            let v1 = ((a - w2 * self.x) * h + self.v) / (gg + 1.0);
            let x1 = h * v1 + self.x;
            let x2 = (((a - w2 * x1) * h * 0.6666669845581055 + (v1 * 1.3333300352096558 - self.v / 3.0)) / (gg * 0.6666669845581055 + 1.0)) * h + x1;
            (x2, (x2 - self.x) / dt)
        } else {
            let c = (m + m) * wn * zeta;
            let spring = |x: f64| if x.abs() < self.maxt as f64 { self.k as f64 * x } else { (self.mult * self.k) as f64 * x };
            let (p2, p3) = (self.x, self.v);
            let k1 = ((force - p3 * c) - spring(p2)) / m;
            let h = dt * 0.5;
            let v_a = h * k1 + p3;
            let k2 = ((force - v_a * c) - spring(h * p3 + p2)) / m;
            let v_b = k2 * h + p3;
            let k3 = ((force - v_b * c) - spring(v_a * h + p2)) / m;
            let v_c = k3 * dt + p3;
            let k4 = ((force - v_c * c) - spring(v_b * dt + p2)) / m;
            ((v_a + v_a + p3 + v_b + v_b + v_c) * (dt / 6.0) + p2, (k4 + k2 + k2 + k1 + k3 + k3) * (dt / 6.0) + p3)
        };
        let th = (iw / ie) * -x;
        let we = (th - self.th) / dt;
        let d_eng = (we - self.we) * gear as f64;
        let d_wheel = (v - self.v) / fin as f64;
        (self.x, self.v, self.th, self.we) = (x, v, th, we);
        (d_eng, d_wheel)
    }
}

/// the drivetrain message: CarData f22's file, else the inline f3
fn drivetrain_bytes(vfs: &mut crate::load::Vfs) -> Option<Vec<u8>> {
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    if let Some(p) = gets(&d, 0, d.len(), 22) {
        if let Some(k) = vfs.find(&p, None) {
            return Some(vfs.read(&k));
        }
    }
    let (a, b) = *subs(&d, 0, d.len(), 3).first()?;
    Some(d[a..b].to_vec())
}

#[test]
#[ignore]
fn drivexc_driveline() {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    let (mut n_cars, mut n_bad) = (0, 0);
    let mut kinds = std::collections::BTreeMap::new();
    let (mut w_twist, mut w_twist_sub) = (Worst::default(), Worst::default());
    let mut n_nonlin = 0;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(dd) = drivetrain_bytes(&mut vfs) else { continue };
        let mut curve = |path: &str| -> Vec<(f32, f32)> {
            match vfs.find(path, None) {
                Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
                None => Vec::new(),
            }
        };
        n_cars += 1;
        let mut notes = Vec::new();
        // the axle diff (DrivetrainData f39) and the AWD set (f15: 1 front,
        // 2 rear, 3 centre)
        let mut diffs: Vec<(String, GDiff, crate::evophys::Diff)> = Vec::new();
        if let Some(&(a, b)) = subs(&dd, 0, dd.len(), 39).first() {
            diffs.push(("axle".into(), GDiff::load(&dd, a, b, &mut curve), p.diff));
        }
        if let (Some(&(a, b)), Some(awd)) = (subs(&dd, 0, dd.len(), 15).first(), p.awd.as_ref()) {
            for (f, name, ev) in [(1, "front", awd.front), (2, "rear", awd.rear), (3, "centre", awd.centre)] {
                if let (Some(&(x, y)), Some(ev)) = (subs(&dd, a, b, f).first(), ev) {
                    diffs.push((name.into(), GDiff::load(&dd, x, y, &mut curve), ev));
                }
            }
        }
        for (name, g0, e0) in &mut diffs {
            *kinds.entry(format!("{name} type {}", g0.kind)).or_insert(0) += 1;
            // the setup's diff (CarSetup -> FUN_142231810) writes power,
            // coast, preload and, when both its ramp angles are > 0, the
            // ramps and faces over the data's: take those from evoview's
            // set-up diff, compare the rest
            let k = |x: crate::evophys::DiffKind| match x {
                crate::evophys::DiffKind::Lsd => 0,
                crate::evophys::DiffKind::Spool => 1,
                crate::evophys::DiffKind::Tbr => 2,
                crate::evophys::DiffKind::EpiLsd => 4,
                crate::evophys::DiffKind::Vector => 5,
            };
            if k(e0.kind) != if g0.kind == 3 { 2 } else { g0.kind } {
                notes.push(format!("{name} diff: type {} in the data, evoview's kind {:?}", g0.kind, e0.kind));
            }
            for (what, ev, gm) in [("tbr power", e0.tbr_power, g0.tbr_power), ("tbr coast", e0.tbr_coast, g0.tbr_coast), ("thermal capacity", e0.therm_cap, g0.cap),
                ("surface", e0.therm_surface, g0.surface), ("heat transfer", e0.therm_htc, g0.htc), ("ramp radius", e0.ramp_r, g0.ramp_r), ("friction radius", e0.fric_r, g0.fric_r), ("plate mu", e0.fric_mu, g0.mu)] {
                if (ev - gm).abs() > 1e-4 * gm.abs().max(1.0) {
                    notes.push(format!("{name} diff: {what} evoview {ev} game {gm}"));
                }
            }
            (g0.power, g0.coast, g0.preload) = (e0.power, e0.coast, e0.preload);
            if e0.ramp {
                (g0.ramp_power, g0.ramp_coast, g0.faces) = (e0.ramp_power, e0.ramp_coast, e0.faces);
            }
            let (g0, e0) = (&*g0, &*e0);
            if (!g0.mu_temp.is_empty() && e0.mu_temp.n != g0.mu_temp.len()) || (!g0.mu_rpm.is_empty() && e0.mu_rpm.n != g0.mu_rpm.len()) {
                notes.push(format!("{name} diff: mu curves {} / {} points, evoview holds {} / {}", g0.mu_temp.len(), g0.mu_rpm.len(), e0.mu_temp.n, e0.mu_rpm.n));
            }
            let mut wl = Worst::default();
            let mut wh = Worst::default();
            for ramp in [false, true] {
                if ramp && (g0.kind != 0 || g0.ramp_r <= 0.0 || g0.ramp_power <= 0.0) {
                    continue;
                }
                for temp in [25.0f32, 90.0, 160.0] {
                    let (mut g, mut e) = (g0.clone(), *e0);
                    (g.ramp, e.ramp, g.temp, e.temp) = (ramp, ramp, temp, temp);
                    for t in [-900.0f32, -150.0, 0.0, 40.0, 400.0, 2500.0] {
                        for (tl, tr) in [(300.0f32, 280.0f32), (900.0, 100.0), (-200.0, -650.0), (50.0, -40.0)] {
                            for dw in [-25.0f32, -3.0, -0.2, -0.004, 0.0, 0.004, 0.2, 3.0, 25.0] {
                                let Some(gt) = g.torque(t, dw as f64, tl, tr) else { continue };
                                // evoview's lock with the game's smoothed sign
                                // for the clutch types (Diff::torque) and the
                                // Torsen's hard one (the rig clamps the
                                // speed-equalising impulse to the lock)
                                let l = e.lock_dw(t, tl, tr, dw);
                                let et = match e.kind {
                                    crate::evophys::DiffKind::Tbr => l as f64 * (dw as f64).signum() * (dw != 0.0) as u8 as f64,
                                    _ => (dw as f64 / (dw.abs() as f64 + 0.01)) * l as f64,
                                };
                                wl.add(et, gt, 20.0, || format!("ramp {ramp} temp {temp} T {t} tl {tl} tr {tr} dw {dw}"));
                            }
                        }
                    }
                }
            }
            // the plates' heat: 4 s at 250 N m lock and 8 rad/s, 30 m/s
            if g0.kind == 0 {
                let (mut g, mut e) = (g0.clone(), *e0);
                for _ in 0..(4.0f32 / 0.003) as usize {
                    g.heat(250.0, 8.0, 30.0, 26.0, 0.003);
                    e.heat(250.0, 8.0, 30.0, 26.0, 0.003);
                }
                wh.add(e.temp as f64, g.temp as f64, 1.0, || "4 s at 250 N m x 8 rad/s".into());
            }
            // the axle step itself on a 2WD car: two driven wheels on a
            // simple explicit tyre, the box in 1st gear, the game's form
            // (GDiff::axle_step) against the rig's (rigcar::axle_pair after
            // its spin step), one 3 ms step at a time from the game's run;
            // EpicyclicLSD / vectoring axles (no stock 2WD car) skipped
            let mut wp = Worst::default();
            let mut wo = Worst::default();
            let (mut n_pair, mut n_edge) = (0usize, 0usize);
            // (the rig drives all four only with traction >= 2, RigCar::new)
            if name == "axle" && (p.awd.is_none() || p.traction < 2) && matches!(g0.kind, 0 | 1 | 2 | 3) {
                let r1 = p.gears.first().copied().unwrap_or(3.0) * p.final_drive.max(1.0);
                let ie_r = ((p.engine_inertia + p.clutch.inertia).max(0.05) * r1 * r1) as f64;
                for it in [0.8f32, 1.6] {
                    for (sc, f) in pair_scenarios() {
                        let (mut g, mut e) = (g0.clone(), *e0);
                        (g.temp, e.temp, g.ramp) = (25.0, 25.0, e.ramp);
                        let dt = 0.003f32;
                        let mut gw = [f(0.0).4 as f64; 3];
                        let (mut el, mut er, mut ol, mut or);
                        for i in 0..(3.0 / dt) as usize {
                            let tt = i as f32 * dt;
                            let (t_in, mu, fz, v, _) = f(tt);
                            let tyre = |w: f32, k: usize| -> f32 {
                                let slip = (w * 0.33 - v) / v.abs().max(2.0);
                                -0.33 * mu[k] * fz[k] * (slip / 0.08).clamp(-1.0, 1.0)
                            };
                            // one step each from the game's state (the
                            // explicit lock chatters around dw = 0, so two
                            // free runs part on f32 / f64 rounding alone)
                            (el, er, ol, or) = (gw[0] as f32, gw[1] as f32, gw[0] as f32, gw[1] as f32);
                            // (the difference itself from the f64 state: a
                            // Torsen's sign at dw ~ 1e-9 would read 0 in f32)
                            let dg = (gw[0] - gw[1]) as f32;
                            // the game
                            let (tl, tr) = (tyre(gw[0] as f32, 0), tyre(gw[1] as f32, 1));
                            // a step on the LSD's snap threshold (|dw| = 0.1,
                            // |T_l - T_r| = lock) goes either way on
                            // f32 / f64 rounding: counted, not compared
                            let edge = g.kind == 0 && {
                                let lk = g.lsd_lock(t_in, gw[0] - gw[1]);
                                ((gw[0] - gw[1]).abs() - 0.1).abs() < 1e-5 || (((tl - tr) as f64).abs() - lk).abs() < 1e-4 * lk.max(1.0)
                            };
                            g.axle_step(dt as f64, t_in, &mut gw, tl, tr, 2.0 * it as f64 + ie_r, it as f64);
                            // evoview's rig: the spin step on the tyre plus
                            // half the engine, the same on the tyre alone,
                            // then the pair
                            let iw = it + 0.5 * ie_r as f32;
                            let (tl, tr) = (tyre(el, 0), tyre(er, 1));
                            let (sl, sr) = (el + dt / iw * (0.5 * t_in + tl), er + dt / iw * (0.5 * t_in + tr));
                            let (ql, qr) = (el + dt / it * (0.5 * t_in + tl), er + dt / it * (0.5 * t_in + tr));
                            let d0 = dg;
                            let lock = e.lock_dw(t_in, tl, tr, d0);
                            (el, er) = crate::rigcar::axle_pair(e.kind, lock, 0.5 * (sl + sr), d0 + (ql - el) - (qr - er), d0, tl, tr, it, dt);
                            // evoview's old form
                            let (tl, tr) = (tyre(ol, 0), tyre(or, 1));
                            let (sl, sr) = (ol + dt / iw * (0.5 * t_in + tl), or + dt / iw * (0.5 * t_in + tr));
                            let lock = e.lock_dw(t_in, tl, tr, sl - sr);
                            (ol, or) = crate::rigcar::axle_pair_old(lock, sl, sr, iw, dt);
                            let at = || format!("{sc} wheel inertia {it} t {tt:.3}");
                            if edge {
                                n_edge += 1;
                                continue;
                            }
                            n_pair += 1;
                            for (ev, gm) in [(el, gw[0]), (er, gw[1])] {
                                wp.add(ev as f64, gm, 5.0, at);
                            }
                            wp.add((el - er) as f64, gw[0] - gw[1], 2.0, at);
                            for (ev, gm) in [(ol, gw[0]), (or, gw[1])] {
                                wo.add(ev as f64, gm, 5.0, at);
                            }
                            wo.add((ol - or) as f64, gw[0] - gw[1], 2.0, at);
                        }
                    }
                }
                println!("DRIVEXC {car}   axle pair type {}: {n_pair} steps ({n_edge} on the snap threshold), {:.4} % at {} | evoview's old form {:.2} % at {}", g0.kind, wp.e * 100.0, wp.at, wo.e * 100.0, wo.at);
                if crate::rigcar::axle_diff_old() {
                    wp = Worst::default();
                }
            }
            if wl.e > 0.005 || wh.e > 0.005 || wp.e > 0.005 {
                notes.push(format!("{name} diff type {}: lock {:.3} % at {} | heat {:.3} % {} | pair {:.3} % {}", g0.kind, wl.e * 100.0, wl.at, wh.e * 100.0, wh.at, wp.e * 100.0, wp.at));
            }
        }
        // the twist: the data's spring on the car's 3rd gear, an engine
        // torque sequence against a ground torque that follows the wheels
        if let Some(t0) = p.torsion.as_ref() {
            if t0.non_linear {
                n_nonlin += 1;
            }
            let mut g = GTwist { k: t0.stiffness, zeta: t0.damping, maxt: t0.max_torsion, mult: t0.stiffness_mult, nonlin: t0.non_linear, ..Default::default() };
            let gear = p.gears.get(2).or(p.gears.last()).copied().unwrap_or(1.5);
            let fin = p.final_drive.max(1.0);
            // two driven wheels of 1.2 kg m^2 and the box shaft
            let iw = 2.4 + if p.gearbox.inertia > 0.0 { p.gearbox.inertia } else { 0.01 } as f64;
            let ie = (p.engine_inertia + p.clutch.inertia).max(0.05) as f64;
            let (mut e1, mut e2) = (t0.clone(), t0.clone());
            let (mut mg, mut me, mut ms, mut n) = (0.0f64, 0.0f64, 0.0f64, 0.0f64);
            for i in 0..(3.0f64 / 0.003) as usize {
                let tt = i as f64 * 0.003;
                let t_in = if tt < 0.5 { 0.0 } else if tt < 1.5 { 450.0 } else if tt < 2.2 { -120.0 } else { 300.0 * (tt * 9.0).sin() as f32 };
                let gw = -(g.v * 40.0) - 0.8 * (gear * fin * t_in) as f64;
                let a = g.step(0.003, t_in, gw, iw, ie, gear, fin);
                let b = e1.step(0.003, false, t_in, gw, iw, ie, gear, fin, 0.0, false);
                let (c1, c2) = (e2.step(0.0015, false, t_in, gw, iw, ie, gear, fin, 0.0, false), e2.step(0.0015, false, t_in, gw, iw, ie, gear, fin, 0.0, false));
                let at = || format!("{car} t {tt:.3} T {t_in:.0}");
                w_twist.add(e1.x, g.x, 1e-3, at);
                w_twist.add(b.0, a.0, 0.5, at);
                w_twist.add(b.1, a.1, 0.05, at);
                w_twist_sub.add(e2.x, g.x, 1e-3, at);
                let _ = (c1, c2);
                (mg, me, ms, n) = (mg.max(g.x.abs()), me.max(e2.x.abs()), ms + (e2.x - g.x).powi(2), n + 1.0);
            }
            println!("DRIVEXC {car}   twist (3rd gear {gear:.2} x {fin:.2}): max |x| game 3 ms {:.4} rad, evoview 2 x 1.5 ms {:.4} rad, rms difference {:.5} rad", mg, me, (ms / n).sqrt());
        }
        if !notes.is_empty() {
            n_bad += 1;
        }
        println!("DRIVEXC {car}{} | diffs {} | twist {}", if notes.is_empty() { "" } else { " DIFF" },
            diffs.iter().map(|d| format!("{} type {}", d.0, d.1.kind)).collect::<Vec<_>>().join(", "),
            p.torsion.as_ref().map_or("none".into(), |t| format!("k {:.0} zeta {:.2}{}", t.stiffness, t.damping, if t.non_linear { " non-linear" } else { "" })));
        for n in &notes {
            println!("DRIVEXC {car}   {n}");
        }
    }
    println!("DRIVEXC diff types: {kinds:?}; non-linear twists {n_nonlin}");
    println!("DRIVEXC twist, same 3 ms step: worst {:.4} % at {}", w_twist.e * 100.0, w_twist.at);
    println!("DRIVEXC twist, evoview's 2 x 1.5 ms against the game's 3 ms: worst {:.3} % (of the twist, floor 1 mrad) at {}", w_twist_sub.e * 100.0, w_twist_sub.at);
    println!("DRIVEXC driveline: {n_cars} cars, {n_bad} with a difference > 0.5 %");
}
