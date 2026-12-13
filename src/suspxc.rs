//! Numeric cross-check of the suspension forces and the steering chain -
//! evophys.rs `Coilover` / `Damper` / `BumpStop` as carphys.rs loads them
//! and the stock setup sets them, the heave springs, the anti-roll bars and
//! the rack - against the game's 20261209 code, transcribed here from the
//! decompile (test only).
//!
//! The game side, by function (20261209; 20260907 in brackets):
//!   - the coilover force FUN_1426892f0 [FUN_1423f7540]: c = travel +
//!     collar (+0x1a0) + offset (+0x1a8, new in Dec, 0 for a stock car);
//!     spring = c <= 0 ? (helperRange + c) helperK : (c kprog + k) c +
//!     helperK helperRange, held >= 0; damping = -damper(v); each bump stop
//!     past its range adds its spring and its damping when their sum pushes
//!     the right way;
//!   - the damping part alone FUN_1426895a0 [FUN_1423f77e0];
//!   - a bump stop's spring FUN_142689750 [FUN_1423f7aa0]: force x
//!     (min(depth, length) / reference)^gamma when force > 0 and reference
//!     > 0 (Dec caps the depth at BumpStopData f5 length when it is > 0 and
//!     wants reference > 0; Sept had neither); its damping FUN_142689710
//!     [FUN_1423f7950] -v x damping;
//!   - the damper FUN_142686c40 [FUN_1423f6210]: the LUT x damper_lut_scale
//!     when it has points, else slow / fast slopes split at the thresholds;
//!     the LUT for the setup's clicks FUN_142687850 (round(click) - 1 into
//!     the .dampercurves list, both in range or nothing changes) building it
//!     with FUN_1426867a0 [FUN_1423f5d90] (rebound points below 0 run out
//!     to -6 m/s at the fast rebound slope, (0, 0), bump points above 0 run
//!     out to +6 m/s at the fast bump slope), looked up by FUN_142a2b2f0;
//!   - the coilover's data (20260907 FUN_1423f7b00 / damper FUN_1423f6620;
//!     the Dec setup apply reads the same CoiloverData fields) and the
//!     setup apply FUN_1424747c0 [FUN_142231810], per wheel FL FR RL RR:
//!     collar = collar_positions_mm / 1000, up range = bump_stop_up.range,
//!     down range = -bump_stop_down.range, each stop's force = the setup's
//!     rate (reference and gamma the car data's), k / helperK / helperRange
//!     = wheel_rate / helper_rate / helper_range, the four damper values (or
//!     the LUT clicks), all as the file has them (absent = 0); the heave
//!     springs from entries 4 / 5 when the setup has six;
//!   - the suspension step FUN_1426a99e0 [FUN_142418da0]: spring once from
//!     the step's travel and speed, the damping (damper + stop damping) over
//!     three sub-steps of dt / 3 (v += (F / m_s - F / m_h) dt / 3, x += v dt
//!     / 3), their mean applied; m_s = susp+0x398 = total mass x 0.5 x
//!     longitudinal_cg_location (rear 1 - it) - m_h, m_h = susp+0x3a0 the hub
//!     body's mass (the car builder FUN_14245f610 [FUN_14221e010]);
//!   - the heave spring FUN_142689f70 / FUN_142689d10 [FUN_1423f7fe0 /
//!     FUN_1423f7d70]; the anti-roll bar FUN_142697a20 [FUN_142406040]:
//!     k x (y_right - y_left) at the wheel centres along the chassis' up;
//!   - the steering: the car step [FUN_142236d40 ~line 7839189] sets the
//!     steer car+8 = steer_lock x input / steerRatio (road-wheel degrees),
//!     the racks FUN_14268cb40 [FUN_1423fab20] take -steer x
//!     linearSteerRodRatio (0.003 when 0), the steer setter FUN_1426ad8b0
//!     [FUN_1424360e0] adds the toe and clamps; the setup apply writes
//!     steerRatio = the setup's steer_ratio (sign and all) and steer_lock =
//!     |that| x the car data's road-wheel lock (car+0x410 = lock / |ratio|).
//! Constants read from the 20261209 .rdata: -6 / 6 (DAT_14604d5ac /
//! DAT_14349acac), 3 (DAT_14348104c), 0.5 (DAT_14348100c), 1000
//! (DAT_1434810a4).
//!
//! `cargo test --release suspxc -- --ignored --nocapture` (needs the game's
//! content.kspkg; EVOVIEW_PKG overrides the path; EVOVIEW_XCHECK_CARS=a,b
//! limits the cars).

use super::RigCar;
use crate::proto::fields;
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

/// proto3 scalar (absent = 0)
fn getf(d: &[u8], a: usize, b: usize, want: u32) -> f32 {
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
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

fn sub1(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    subs(d, a, b, want).first().copied()
}

fn text(d: &[u8], r: (usize, usize)) -> String {
    String::from_utf8_lossy(&d[r.0..r.1]).into_owned()
}

// ------------------------------------------------------------ the game

/// a bump stop as the coilover holds it (stop+0 range, +8 length, +0x10
/// damping, +0x18 reference, +0x20 force, +0x28 gamma)
#[derive(Clone, Copy, Debug, Default)]
struct GStop {
    range: f64,
    len: f64,
    damping: f64,
    reference: f64,
    force: f64,
    gamma: f64,
}

impl GStop {
    /// FUN_142689750(stop, depth)
    fn push(&self, depth: f64) -> f64 {
        if 0.0 < self.force && 0.0 < self.reference {
            let d = if 0.0 < self.len { if self.len < depth { self.len } else { depth } } else { depth };
            (d / self.reference).powf(self.gamma) * self.force
        } else {
            0.0
        }
    }

    /// FUN_142689710(stop, v)
    fn damp(&self, v: f64) -> f64 {
        -v * self.damping
    }
}

#[derive(Clone, Debug, Default)]
struct GDamper {
    sb: f32,
    sr: f32,
    fb: f32,
    fr: f32,
    tb: f32,
    tr: f32,
    lut: Vec<(f32, f32)>,
    scale: f32,
    /// the .dampercurves list's curves (damper+0x98)
    curves: Vec<Vec<(f32, f32)>>,
}

impl GDamper {
    /// FUN_142686c40(damper, v)
    fn force(&self, v: f64) -> f64 {
        if !self.lut.is_empty() {
            return (lut(&self.lut, v as f32) * self.scale) as f64;
        }
        if v <= 0.0 {
            let t = self.tr as f64;
            if v < -t {
                return self.sr as f64 * t - (t + v) * self.fr as f64;
            }
            return -v * self.sr as f64;
        }
        let t = self.tb as f64;
        if t < v {
            return (-self.sb) as f64 * t - (v - t) * self.fb as f64;
        }
        self.sb as f64 * -v
    }

    /// FUN_142687850(damper, bump click, rebound click, fast bump, fast
    /// rebound) with the builder FUN_1426867a0
    fn clicks(&mut self, b: i32, r: i32, fb: f32, fr: f32) -> bool {
        let n = self.curves.len() as i32;
        if b < 0 || b >= n || r < 0 || r >= n {
            return false;
        }
        let (bc, rc) = (&self.curves[b as usize], &self.curves[r as usize]);
        let mut l = Vec::new();
        if let Some(&(x0, y0)) = rc.first() {
            if x0 < 0.0 && -6.0 < x0 {
                l.push((-6.0, y0 - (-6.0 - x0) * fr));
            }
            l.extend(rc.iter().filter(|p| p.0 < 0.0));
        }
        l.push((0.0, 0.0));
        let mut last = None;
        for &p in bc {
            if 0.0 < p.0 {
                l.push(p);
                last = Some(p);
            }
        }
        if let Some((x, y)) = last {
            if x < 6.0 {
                l.push((6.0, y - (6.0 - x) * fb));
            }
        }
        self.lut = l;
        true
    }
}

#[derive(Clone, Debug, Default)]
struct GCoil {
    k: f64,
    kprog: f64,
    hk: f64,
    hr: f64,
    collar: f64,
    up: GStop,
    down: GStop,
    d: GDamper,
}

impl GCoil {
    /// FUN_1426892f0(coilover, out, travel, speed): (spring, damping)
    fn force(&self, x: f64, v: f64) -> (f64, f64) {
        let c = x + self.collar;
        let s = if c <= 0.0 { (self.hr + c) * self.hk } else { (c * self.kprog + self.k) * c + self.hk * self.hr };
        let mut s = if 0.0 < s { s } else { 0.0 };
        let mut dm = -self.d.force(v);
        if self.up.range < x {
            let f = self.up.push(x - self.up.range);
            let dv = -self.up.damp(v);
            if 0.0 < dv + f {
                s += f;
                dm += dv;
            }
        }
        if x < self.down.range {
            let f = -self.down.push(self.down.range - x);
            let dv = -self.down.damp(v);
            if dv + f < 0.0 {
                s += f;
                dm += dv;
            }
        }
        (s, dm)
    }

    /// FUN_1426895a0(coilover, travel, speed): the damping part alone
    fn damping(&self, x: f64, v: f64) -> f64 {
        self.force(x, v).1
    }

    /// CoiloverData as the coilover's loader takes it (20260907
    /// FUN_1423f7b00, damper FUN_1423f6620): f1 k, f2 kprog, f5 collar, f7
    /// helperK, f8 helperRange, f3 / f4 stops {1 range (down negated), 2
    /// reference, 3 force, 4 gamma, 5 length, 6 damping}, f6 damper {2 slow
    /// {1 bump, 2 rebound}, 1 fast, 3 / 4 thresholds, 14 scale (1 when not >
    /// 0), 13 lut_list: its curves, the middle one the LUT}
    fn load(d: &[u8], a: usize, b: usize, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>, list: &mut dyn FnMut(&str) -> Vec<String>) -> GCoil {
        let f = |w| getf(d, a, b, w) as f64;
        let stop = |w, neg: bool| {
            sub1(d, a, b, w).map_or(GStop::default(), |(x, y)| {
                let g = |n| getf(d, x, y, n) as f64;
                GStop { range: if neg { -g(1) } else { g(1) }, reference: g(2), force: g(3), gamma: g(4), len: g(5), damping: g(6) }
            })
        };
        let mut dm = GDamper { scale: 1.0, ..Default::default() };
        if let Some((x, y)) = sub1(d, a, b, 6) {
            let two = |w| sub1(d, x, y, w).map_or((0.0, 0.0), |(p, q)| (getf(d, p, q, 1), getf(d, p, q, 2)));
            (dm.sb, dm.sr) = two(2);
            (dm.fb, dm.fr) = two(1);
            dm.tb = getf(d, x, y, 3);
            dm.tr = getf(d, x, y, 4);
            let sc = getf(d, x, y, 14);
            if 0.0 < sc {
                dm.scale = sc;
            }
            if let Some(r) = sub1(d, x, y, 13) {
                let l = text(d, r);
                if !l.is_empty() {
                    let paths = list(&l);
                    if !paths.is_empty() {
                        dm.lut = curve(&paths[paths.len() / 2]);
                    }
                    dm.curves = paths.iter().map(|p| curve(p)).collect();
                }
            }
        }
        GCoil { k: f(1), kprog: f(2), hk: f(7), hr: f(8), collar: f(5), up: stop(3, false), down: stop(4, true), d: dm }
    }

    /// the setup apply FUN_1424747c0 for one wheel (or a heave spring):
    /// `s` the setup's SuspensionSettings scalars, `st` its stops, `dmp` its
    /// DamperSettings, `collar_mm`
    fn setup(&mut self, s: &[Option<f32>; 6], st: &[[Option<f32>; 3]; 2], dmp: Option<&[Option<f32>; 5]>, collar_mm: Option<f32>) {
        let z = |v: Option<f32>| v.unwrap_or(0.0) as f64;
        if let Some(c) = collar_mm {
            self.collar = (c / 1000.0) as f64;
        }
        self.down.range = -(st[1][1].unwrap_or(0.0)) as f64;
        self.up.range = z(st[0][1]);
        self.up.force = z(st[0][2]);
        self.down.force = z(st[1][2]);
        self.k = z(s[1]);
        self.hk = z(s[4]);
        self.hr = z(s[5]);
        if let Some(u) = dmp {
            let z = |v: Option<f32>| v.unwrap_or(0.0);
            if self.d.curves.is_empty() {
                (self.d.sb, self.d.fb, self.d.sr, self.d.fr) = (z(u[1]), z(u[2]), z(u[3]), z(u[4]));
            } else {
                // round half away from zero, - 1 (vroundps on |x| with the
                // 0.5 fix-up, sign put back)
                let click = |x: f32| (x.round() - 1.0) as i32;
                self.d.clicks(click(z(u[1])), click(z(u[3])), z(u[2]), z(u[4]));
            }
        }
    }
}

// ------------------------------------------------------------ evoview

/// evoview's damping over one 3 ms game step: two 1.5 ms sub-steps, the
/// coilover's damping (main damper + stop damping) at each sub-step's
/// start, the two bodies' relative speed then moved by it (an explicit
/// step, the force acting on hub and chassis, reduced mass)
fn evoview_damping_mean(c: &crate::evophys::Coilover, x: f32, v: f32, ms: f32, mh: f32, dt: f32) -> f64 {
    let h = dt / 2.0;
    let (mut x, mut v, mut sum) = (x, v, 0.0f32);
    for _ in 0..2 {
        let f = c.force(x, v).1;
        sum += f;
        // f > 0 pushes hub and body apart, slowing a compression
        v -= f * (1.0 / ms + 1.0 / mh) * h;
        x += v * h;
    }
    (sum / 2.0) as f64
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
            self.at = format!("{} (evoview {ev:.2} game {gm:.2})", at());
        }
    }
}

/// a heave spring as the rig runs it (heave_force)
fn heave_rt(h: &crate::evophys::Coilover, wheel: &crate::evophys::Coilover) -> crate::evophys::Coilover {
    let mut h = *h;
    if wheel.k != 0.0 {
        h.collar = wheel.collar;
    }
    h
}

fn new_rig(p: &crate::carphys::Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

struct Car {
    p: crate::carphys::Physics,
    /// FL, RL (evoview keeps one coilover per axle, from the left wheel)
    g: [GCoil; 2],
    /// FR, RR (to see left / right setups that differ)
    g_right: [GCoil; 2],
    heave: [Option<GCoil>; 2],
    arb: [f32; 2],
    flex: [f32; 2],
    /// SteerControlsData f2 / f3 / f4 and the setup's steer_ratio
    lock: f32,
    ratio: f32,
    rod: f32,
    setup_ratio: Option<f32>,
    /// total mass, SuspensionsData f3 longitudinal_cg_location
    mass: f32,
    cg: f32,
}

fn load_car(pkg: &std::path::Path, car: &str) -> Option<Car> {
    let mut vfs = crate::load::package_vfs(pkg, car, None).ok()?;
    let p = crate::carphys::Physics::read(&mut vfs)?;
    let key = crate::carphys::Physics::car_data_key(&mut vfs)?;
    let d = vfs.read(&key);
    let (sa, sb) = sub1(&d, 0, d.len(), 2)?;
    // the stock setup, as evoview picked it (p.setup_source), applied the
    // game's way
    let s = if p.setup_source.is_empty() { None } else { Some(crate::carphys::Setup::parse(&vfs.read(&p.setup_source))) };
    let mut vfs2 = crate::load::package_vfs(pkg, car, None).ok()?;
    let mut curve = |path: &str| -> Vec<(f32, f32)> {
        match vfs.find(path, None) {
            Some(k) => crate::carphys::read_curve(&vfs.read(&k)),
            None => Vec::new(),
        }
    };
    // DamperCurvesList f1: the curve paths
    let mut list = |l: &str| -> Vec<String> {
        let Some(k) = vfs2.find(l, None) else { return Vec::new() };
        let b = vfs2.read(&k);
        subs(&b, 0, b.len(), 1).into_iter().map(|r| text(&b, r)).collect()
    };
    {
        let coil = |w, curve: &mut dyn FnMut(&str) -> Vec<(f32, f32)>, list: &mut dyn FnMut(&str) -> Vec<String>| {
            sub1(&d, sa, sb, w).map(|(a, b)| GCoil::load(&d, a, b, curve, list))
        };
        let gf = coil(8, &mut curve, &mut list)?;
        let gr = coil(9, &mut curve, &mut list)?;
        let hv: Vec<GCoil> = subs(&d, sa, sb, 17).into_iter().map(|(a, b)| GCoil::load(&d, a, b, &mut curve, &mut list)).collect();
        let arb = |w| sub1(&d, sa, sb, w).map_or((0.0, ()), |(a, b)| (getf(&d, a, b, 1), ()));
        let (af, ar) = (arb(18), arb(19));
        let flex = [arb(24).0, arb(25).0];
        let (lock, ratio, rod) = sub1(&d, 0, d.len(), 8).map_or((0.0, 0.0, 0.0), |(a, b)| (getf(&d, a, b, 2), getf(&d, a, b, 3), getf(&d, a, b, 4)));
        // FUN_142468950(car, 1): the bodies' masses + the fuel's
        let mass = sub1(&d, 0, d.len(), 1).map_or(0.0, |(a, b)| getf(&d, a, b, 1)) + p.fuel_mass();
        let cg = getf(&d, sa, sb, 3);
        let mut g = [gf.clone(), gr.clone()];
        let mut g_right = [gf, gr];
        let mut heave = [hv.first().cloned(), hv.get(1).cloned()];
        let mut arbv = [af.0, ar.0];
        let mut setup_ratio = None;
        if let Some(s) = s.as_ref() {
            for i in 0..4 {
                let c = if i % 2 == 0 { &mut g[i / 2] } else { &mut g_right[i / 2] };
                if let (Some(u), Some(st)) = (s.susp.get(i), s.stops.get(i)) {
                    c.setup(u, st, s.damp.get(i), s.collar_mm.get(i).copied());
                }
            }
            if let Some(v) = s.arbs.first() {
                arbv[0] = *v;
            }
            if let Some(v) = s.arbs.get(1) {
                arbv[1] = *v;
            }
            if s.susp.len() == 6 {
                for ax in 0..2 {
                    if let (Some(h), Some(u), Some(st)) = (heave[ax].as_mut(), s.susp.get(4 + ax), s.stops.get(4 + ax)) {
                        let dmp = if s.damp.len() == 6 { s.damp.get(4 + ax) } else { None };
                        h.setup(u, st, dmp, None);
                    }
                }
            }
            setup_ratio = s.steer_ratio;
        }
        // each step the heave's collar is the mean of its wheels' when
        // either has a spring (FUN_142689f70)
        for ax in 0..2 {
            if let Some(h) = heave[ax].as_mut() {
                if g[ax].k != 0.0 || g_right[ax].k != 0.0 {
                    h.collar = 0.5 * (g[ax].collar + g_right[ax].collar);
                }
            }
        }
        Some(Car { p, g, g_right, heave, arb: arbv, flex, lock, ratio, rod, setup_ratio, mass, cg })
    }
}

fn fleet() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

/// the loader: each parameter evoview runs against the game's
fn loader_diffs(c: &Car) -> Vec<String> {
    let mut out = Vec::new();
    let mut chk = |name: String, ev: f64, gm: f64| {
        if (ev - gm).abs() > 1e-4 * gm.abs().max(1e-3) {
            out.push(format!("{name}: evoview {ev} game {gm}"));
        }
    };
    let pairs: Vec<(String, &crate::evophys::Coilover, &GCoil)> = (0..2)
        .map(|ax| (["front", "rear"][ax].to_string(), &c.p.coilover[ax], &c.g[ax]))
        .collect();
    // the heave springs as the rig runs them (heave_force: the wheel's
    // collar when the wheel has a spring)
    let hv: Vec<(String, crate::evophys::Coilover, &GCoil)> = (0..2)
        .filter_map(|ax| match (c.p.heave[ax].as_ref(), c.heave[ax].as_ref()) {
            (Some(e), Some(g)) => Some((["heave front", "heave rear"][ax].to_string(), heave_rt(e, &c.p.coilover[ax]), g)),
            _ => None,
        })
        .collect();
    let pairs: Vec<(String, &crate::evophys::Coilover, &GCoil)> = pairs.into_iter().chain(hv.iter().map(|(n, e, g)| (n.clone(), e, *g))).collect();
    for (n, e, g) in pairs {
        chk(format!("{n} k"), e.k as f64, g.k);
        chk(format!("{n} k_prog"), e.k_prog as f64, g.kprog);
        chk(format!("{n} helperK"), e.helper_k as f64, g.hk);
        chk(format!("{n} helperRange"), e.helper_range as f64, g.hr);
        chk(format!("{n} collar"), e.collar as f64, g.collar);
        for (sn, es, gs, sign) in [("up", &e.stop_up, &g.up, 1.0), ("down", &e.stop_down, &g.down, -1.0)] {
            chk(format!("{n} stop {sn} range"), es.range as f64 * sign, gs.range);
            chk(format!("{n} stop {sn} reference"), es.reference as f64, gs.reference);
            chk(format!("{n} stop {sn} force"), es.force as f64, gs.force);
            chk(format!("{n} stop {sn} gamma"), es.gamma as f64, gs.gamma);
            chk(format!("{n} stop {sn} length"), es.length as f64, gs.len);
            chk(format!("{n} stop {sn} damping"), es.damping as f64, gs.damping);
        }
        let (ed, gd) = (&e.damper, &g.d);
        chk(format!("{n} damper LUT points"), ed.lut.map_or(0, |l| l.len()) as f64, gd.lut.len() as f64);
        if gd.lut.is_empty() {
            chk(format!("{n} damper slow bump"), ed.slow_bump as f64, gd.sb as f64);
            chk(format!("{n} damper slow rebound"), ed.slow_rebound as f64, gd.sr as f64);
            chk(format!("{n} damper fast bump"), ed.fast_bump as f64, gd.fb as f64);
            chk(format!("{n} damper fast rebound"), ed.fast_rebound as f64, gd.fr as f64);
        } else {
            chk(format!("{n} damper LUT scale"), ed.lut_scale as f64, gd.scale as f64);
        }
        chk(format!("{n} damper threshold bump"), ed.fast_threshold_bump as f64, gd.tb as f64);
        chk(format!("{n} damper threshold rebound"), ed.fast_threshold_rebound as f64, gd.tr as f64);
    }
    for ax in 0..2 {
        chk(format!("{} ARB", ["front", "rear"][ax]), c.p.coil[ax].arb as f64, c.arb[ax] as f64);
        chk(format!("{} flex bar", ["front", "rear"][ax]), c.p.flexbar[ax] as f64, c.flex[ax] as f64);
    }
    out
}

#[test]
fn suspxc_transcription_sanity() {
    // a plain coilover: spring, helper, stops, two-slope damper
    let g = GCoil {
        k: 100000.0,
        kprog: 0.0,
        hk: 0.0,
        hr: 0.0,
        collar: 0.01,
        up: GStop { range: 0.05, len: 0.0, damping: 0.0, reference: 0.01, force: 1000.0, gamma: 2.0 },
        down: GStop { range: -0.08, len: 0.0, damping: 0.0, reference: 0.01, force: 1000.0, gamma: 1.0 },
        d: GDamper { sb: 5000.0, sr: 8000.0, fb: 2000.0, fr: 3000.0, tb: 0.1, tr: 0.1, scale: 1.0, ..Default::default() },
    };
    assert!((g.force(0.0, 0.0).0 - 1000.0).abs() < 1e-6);
    assert!((g.force(0.06, 0.0).0 - (100000.0 * 0.07 + 1000.0)).abs() < 1e-6);
    // bump 0.2 m/s: -(-5000 x 0.1 - 0.1 x 2000) = 700
    assert!((g.force(0.0, 0.2).1 - 700.0).abs() < 1e-3);
    assert!((g.force(0.0, -0.05).1 + 400.0).abs() < 1e-3);
}

#[test]
#[ignore]
fn suspxc_coilover() {
    let (pkg, cars) = fleet();
    let (mut n_cars, mut n_bad, mut n_cmp) = (0, 0, 0u64);
    let mut worst_all: Vec<(f64, String)> = Vec::new();
    let mut lr_diff = Vec::new();
    for car in &cars {
        let Some(c) = load_car(&pkg, car) else { continue };
        n_cars += 1;
        let ld = loader_diffs(&c);
        for ax in 0..2 {
            let (l, r) = (&c.g[ax], &c.g_right[ax]);
            if (l.k - r.k).abs() > 1.0 || (l.collar - r.collar).abs() > 1e-5 || (l.d.sb - r.d.sb).abs() > 1.0 || l.d.lut.len() != r.d.lut.len() {
                lr_diff.push(format!("{car} {}: left k {} collar {} slow bump {} / right {} {} {}", ["front", "rear"][ax], l.k, l.collar, l.d.sb, r.k, r.collar, r.d.sb));
            }
        }
        // the force grids: travel -0.15..0.15 m by 2 mm, speed -2..2 m/s
        let mut lines = Vec::new();
        let mut bad = !ld.is_empty();
        let mut units: Vec<(String, crate::evophys::Coilover, &GCoil)> = (0..2).map(|ax| (["front", "rear"][ax].to_string(), c.p.coilover[ax], &c.g[ax])).collect();
        for ax in 0..2 {
            if let (Some(e), Some(g)) = (c.p.heave[ax].as_ref(), c.heave[ax].as_ref()) {
                units.push((["heave front", "heave rear"][ax].to_string(), heave_rt(e, &c.p.coilover[ax]), g));
            }
        }
        for (name, e, g) in units {
            let (mut ws, mut wd) = (Worst::default(), Worst::default());
            let peak = g.k.max(10000.0) * 0.02;
            for xi in -75..=75 {
                let x = xi as f32 * 0.002;
                for vi in -40..=40 {
                    let v = vi as f32 * 0.05;
                    let (es, ed) = e.force(x, v);
                    let (gs, gd) = g.force(x as f64, v as f64);
                    // a stop's spring + damping summing to ~0 flips its
                    // engage test on rounding (f32 against f64): skip
                    let tie = |gg: &GCoil| {
                        let (a, b) = (gg.force(x as f64, v as f64 * 1.001), gg.force(x as f64, v as f64 * 0.999));
                        (a.0 - b.0).abs() > 1e-3 * gs.abs().max(1.0)
                    };
                    if tie(g) {
                        continue;
                    }
                    ws.add(es as f64, gs, peak, || format!("x {x:+.3} v {v:+.2}"));
                    wd.add(ed as f64, gd, 200.0, || format!("x {x:+.3} v {v:+.2}"));
                    n_cmp += 1;
                }
            }
            if ws.e > 0.005 || wd.e > 0.005 {
                bad = true;
            }
            worst_all.push((ws.e.max(wd.e), format!("{car} {name}: spring {:.3} % at {} | damping {:.3} % at {}", ws.e * 100.0, ws.at, wd.e * 100.0, wd.at)));
            lines.push(format!("  {name:11} spring {:.3} % at {} | damping {:.3} % at {}", ws.e * 100.0, ws.at, wd.e * 100.0, wd.at));
        }
        if bad {
            n_bad += 1;
        }
        let g = &c.g;
        println!("SUSPXC {car}{} k {:.0} / {:.0} collar {:.1} / {:.1} mm stops up {:.1} / {:.1} mm (len {:.1} / {:.1}, gamma {} / {}) damper {} / {}{}",
            if bad { " DIFF" } else { "" }, g[0].k, g[1].k, g[0].collar * 1000.0, g[1].collar * 1000.0, g[0].up.range * 1000.0, g[1].up.range * 1000.0,
            g[0].up.len * 1000.0, g[1].up.len * 1000.0, g[0].up.gamma, g[1].up.gamma,
            if g[0].d.lut.is_empty() { "slopes".to_string() } else { format!("LUT {} pts", g[0].d.lut.len()) },
            if g[1].d.lut.is_empty() { "slopes".to_string() } else { format!("LUT {} pts", g[1].d.lut.len()) },
            if c.heave[0].is_some() { " +heave" } else { "" });
        for l in &ld {
            println!("SUSPXC {car}   loader: {l}");
        }
        if crate::envc::var_os("EVOVIEW_SUSPXC_LUT").is_some() {
            for ax in 0..2 {
                println!("SUSPXC {car}   LUT {ax} evoview {:?}\n    game {:?}", c.p.coilover[ax].damper.lut, c.g[ax].d.lut);
            }
        }
        for l in &lines {
            println!("SUSPXC {car}{l}");
        }
    }
    for l in &lr_diff {
        println!("SUSPXC left/right setups differ: {l}");
    }
    worst_all.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    for (e, w) in worst_all.iter().take(12) {
        println!("SUSPXC worst {:.3} %: {w}", e * 100.0);
    }
    println!("SUSPXC coilover: {n_cars} cars, {n_cmp} compared points, {n_bad} with a difference > 0.5 % or a loader mismatch");
}

/// the damping over one game step: the game's three-sub-step mean
/// (FUN_1426a99e0) against evoview's (rigcar damp_step_mean, and the old
/// two explicit 1.5 ms sub-steps), from the same travel and speed, both
/// wheels of an axle (the heave spring's added), at the game's masses; and
/// the rig's masses against the game's
#[test]
#[ignore]
fn suspxc_damper_step() {
    let (pkg, cars) = fleet();
    let mut rows = Vec::new();
    let mut mass_rows = Vec::new();
    for car in &cars {
        let Some(c) = load_car(&pkg, car) else { continue };
        let rc = new_rig(&c.p);
        let mut line = format!("SUSPXC-DAMP {car}");
        let (mut worst, mut worst_old) = (0.0f64, 0.0f64);
        for ax in 0..2 {
            let mh = rc.m_unsprung[ax];
            let share = if ax == 0 { c.cg } else { 1.0 - c.cg };
            let ms = c.mass * 0.5 * share - mh;
            let (rms, rmh) = rc.damp_mass[ax];
            let me = ((rms - ms) / ms).abs().max(((rmh - mh) / mh).abs());
            if me > 0.005 {
                mass_rows.push(format!("SUSPXC-DAMP mass {car} {}: rig {rms:.1} / {rmh:.1} game {ms:.1} / {mh:.1}", ["F", "R"][ax]));
            }
            let (e, g) = (&c.p.coilover[ax], &c.g[ax]);
            let eh = c.p.heave[ax].as_ref().filter(|_| rc.heave[ax].is_some());
            let gh = c.heave[ax].as_ref().filter(|_| eh.is_some());
            let mut r = Vec::new();
            // travel -40..60 mm, both wheels' speeds -1..1 m/s (one 0.1 off
            // the other)
            for xi in [-0.04f32, 0.0, 0.02, 0.06] {
                for v in [0.02f32, 0.05, 0.2, 0.5, 1.0, -0.02, -0.05, -0.2, -0.5, -1.0] {
                    let st = [(xi, v), (xi + 0.005, v - 0.1)];
                    let hv = (xi + 0.0025, v - 0.05);
                    let (gm, ghm) = game_axle_mean(g, gh, st, hv, ms, mh, 0.003);
                    let (ev, ehm) = super::damp_step_mean(e, eh, st, hv, ms, mh, 0.003);
                    for i in 0..2 {
                        let at_v = g.damping(st[i].0 as f64, st[i].1 as f64).abs().max(50.0);
                        let d = (ev[i] as f64 - gm[i]).abs() / gm[i].abs().max(at_v * 0.1).max(1.0);
                        worst = worst.max(d);
                        let old = evoview_damping_mean(e, st[i].0, st[i].1, ms, mh, 0.003);
                        worst_old = worst_old.max((old - gm[i]).abs() / gm[i].abs().max(at_v * 0.1).max(1.0));
                    }
                    if gh.is_some() {
                        worst = worst.max((ehm as f64 - ghm).abs() / ghm.abs().max(50.0));
                    }
                    if xi == 0.0 && (v == 0.05 || v == -0.05 || v == 0.5) {
                        r.push(format!("{v:+.2}: game {:.0} evoview {:.0} old {:.0}", gm[0], ev[0], evoview_damping_mean(e, st[0].0, st[0].1, ms, mh, 0.003)));
                    }
                }
            }
            line += &format!(" | {} m_h {mh:.1} m_s {ms:.0}: {}", ["F", "R"][ax], r.join(", "));
        }
        rows.push((worst, worst_old, line));
    }
    for (_, _, l) in &rows {
        println!("{l}");
    }
    for l in &mass_rows {
        println!("{l}");
    }
    rows.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    let over = rows.iter().filter(|r| r.0 > 0.005).count();
    let over_old = rows.iter().filter(|r| r.1 > 0.005).count();
    println!("SUSPXC-DAMP: {} cars, {over} with the step's mean damping > 0.5 % off the game's (old explicit sub-steps: {over_old}); worst {:.3} % ({}); {} axles with the rig's masses > 0.5 % off",
        rows.len(), rows.first().map_or(0.0, |r| r.0 * 100.0), rows.first().map_or("", |r| r.2.split(' ').nth(1).unwrap_or("")), mass_rows.len());
}

/// FUN_1426a99e0's damping for an axle, transcribed: the coilovers' and
/// the heave spring's damping (FUN_1426895a0) over three dt / 3 sub-steps
fn game_axle_mean(c: &GCoil, heave: Option<&GCoil>, st: [(f32, f32); 2], hv: (f32, f32), ms: f32, mh: f32, dt: f32) -> ([f64; 2], f64) {
    let h = dt / 3.0;
    let (mut x, mut v) = ([st[0].0, st[1].0], [st[0].1, st[1].1]);
    let (mut hx, mut hvv) = hv;
    let (mut sum, mut hsum) = ([0.0f32; 2], 0.0f32);
    for _ in 0..3 {
        let mut f = [0.0f32; 2];
        for i in 0..2 {
            f[i] = c.damping(x[i] as f64, v[i] as f64) as f32;
            sum[i] += f[i];
        }
        let dh = heave.map_or(0.0, |hc| hc.damping(hx as f64, hvv as f64) as f32);
        hsum += dh;
        for i in 0..2 {
            let ff = dh + f[i];
            v[i] = (ff / ms - ff / mh) * h + v[i];
            x[i] = v[i] * h + x[i];
        }
        hx = (x[1] + x[0]) * 0.5;
        hvv = (v[0] + v[1]) * 0.5;
    }
    ([(sum[0] / 3.0) as f64, (sum[1] / 3.0) as f64], (hsum / 3.0) as f64)
}

/// the steering chain: road-wheel degrees per input and the rack per
/// road-wheel degree, the game's against evoview's
#[test]
#[ignore]
fn suspxc_steer() {
    let (pkg, cars) = fleet();
    let mut n_bad = 0;
    let mut n = 0;
    for car in &cars {
        let Some(c) = load_car(&pkg, car) else { continue };
        n += 1;
        let rc = new_rig(&c.p);
        // the game: road-wheel lock car+0x410 = data lock / |data ratio|;
        // the setup's ratio r' sets the wheel's lock |r'| x that, so at full
        // input the command is the data's road-wheel lock x sign(r')
        let wl = c.lock / c.ratio.abs();
        let r2 = c.setup_ratio.unwrap_or(c.ratio);
        let lock2 = r2.abs() * wl;
        let cmd_full = lock2 * 1.0 / r2;
        let rod = if c.rod == 0.0 { 0.003 } else { c.rod };
        // a wheel at 90 deg: the game's input = 90 / lock', command 90 / r'
        let cmd_90 = lock2 * (90.0 / lock2) / r2;
        // evoview: max_steer = data lock / |setup ratio|, a wheel's angle
        // wd / steer_ratio
        let ev_full = rc.max_steer.to_degrees();
        let ev_90 = 90.0 / rc.steer_ratio;
        let rpr: Vec<f32> = match rc.links.as_ref() {
            Some(l) => (0..2).map(|k| l.rack_per_rad(k) * rc.rack_gain[k] / 57.29578).collect(),
            None => Vec::new(),
        };
        let mut notes = Vec::new();
        if (ev_full - cmd_full.abs()).abs() > 0.005 * cmd_full.abs() {
            notes.push(format!("full lock evoview {ev_full:.2} deg game {:.2}", cmd_full.abs()));
        }
        if (ev_90 - cmd_90.abs()).abs() > 0.005 * cmd_90.abs() {
            notes.push(format!("wheel at 90 deg evoview {ev_90:.3} deg game {:.3}", cmd_90.abs()));
        }
        if r2.signum() != c.ratio.signum() {
            notes.push(format!("setup ratio {r2} flips the data's {}", c.ratio));
        }
        for (k, r) in rpr.iter().enumerate() {
            // the rack's sign is the tie rod's side; compare sizes
            if (r.abs() - rod).abs() > 0.005 * rod {
                notes.push(format!("rack per road-wheel deg {} evoview {:.6} game {rod:.6} ({:+.1} %)", ["FR", "FL"][k], r.abs(), (r.abs() / rod - 1.0) * 100.0));
            }
        }
        if !notes.is_empty() {
            n_bad += 1;
        }
        println!("SUSPXC-STEER {car}{} lock {} ratio {} setup ratio {:?} rod {} links {} | {}", if notes.is_empty() { "" } else { " DIFF" }, c.lock, c.ratio, c.setup_ratio, c.rod, rc.links.is_some(), notes.join("; "));
    }
    println!("SUSPXC-STEER: {n} cars, {n_bad} with a difference > 0.5 %");
}
