//! One 3 ms game step of each tyre and its wheel, as the game takes it,
//! against the rig.
//!
//! The game steps each car once and ODE once per 3 ms (20261209
//! FUN_1425025c0 -> the car step FUN_142478b20 -> FUN_1427d7080 ->
//! dWorldQuickStep FUN_1427eec30; 20260907 FUN_1422a0c10 -> FUN_142235790
//! -> the physics step FUN_142236d40). Inside the car step every tyre's
//! main step (FUN_142624350; 20260907 FUN_142372970) runs the force step
//! (FUN_14261ca80; 20260907 FUN_14236b450) once, at the spin the step
//! started with:
//!   - the relaxed slip (FUN_142b4eff0): s <- e^(-|v| dt / L) (p / |v| + s)
//!     - p / |v|, or s - p dt / L when |v| is ~0; tan(slip angle) with p
//!     the patch's sideways speed (+0x6c0), the slip ratio with p = -(w R
//!     - v) (+0x6c8); L the last step's slip stiffness over the carcass's
//!     (+0x590 / +0x598 over lateral / longitudinal flex K + the radial
//!     rate +0x4d8), at least 0.05 m;
//!   - the model, then the low-speed blend below 2 m/s: b = clamp(0.35 |v|
//!     + 0.3, 0, 1), F = b F_model + (1 - b) clamp(0.035 k (w R - v), +-D
//!     Fz) along, - (1 - b) clamp(0.035 k v_lat, +-D Fz) across;
//!   - the feedback torque (+0x460; 20260907 +0x410): -Fx R -
//!     max(handbrake, ABS x brake) x sign(w) + the rolling resistance
//!     against the spin, sign(0) = 0;
//!   - an undriven wheel's spin, explicitly (FUN_1426273f0; 20260907
//!     FUN_142375a50): first its lock latch is checked (FUN_1426274f0:
//!     kept while |Fx R| <= the brake and |w| < 1 rad/s, else cleared),
//!     then w += dt T / I, a sign change against the last integrated spin
//!     (+0x9d8) latches, a latched wheel is zeroed; a driven wheel's latch
//!     is cleared by the same check every step (its keep test asks
//!     tyre+0x8d8, driven, == 0), set again only when its spin changed
//!     sign since the last step with the patch under 1 m/s, and its shafts move in the drivetrain's rigid
//!     update FUN_142540a90 (w += dt (T_in + T_l + T_r) / I_all; drivexc)
//!     and diff FUN_142548dc0.
//!
//! `onestepxc_states`: four cars (M4 GT3, MX-5 NA, R5 GT Turbo, SF-25) on
//! the flat pad through a full stop from 150 km/h, a coasting corner at 90
//! km/h and a standstill on the brake. Each tyre step the rig took is
//! recorded (RigCar::tyre_rec) and stepped again here from its start and
//! what it read with the transcription above; at the game's stepping
//! (sub_n 1, the explicit spin) the rig must give the same relaxed slip,
//! forces and spin. The same comparison of the rig's 1.5 ms substeps and
//! of its implicit spin against the one step is printed (how far each
//! state moves from the game's step there).
//!
//! `cargo test --release onestepxc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b another set of cars).

use super::{flat_pad, Controls, RigCar, TyreRec, DT};
use glam::Vec3;

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn cars() -> Vec<String> {
    crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect())
        .unwrap_or_else(|_| ["ks_bmw_m4_gt3", "ks_mazda_mx5_na", "ks_renault_5_gt_turbo", "ks_ferrari_sf_25"].map(str::to_string).to_vec())
}

fn new_rig(p: &crate::carphys::Physics, sub: usize, game: bool) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    let mut rc = RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3]);
    rc.sub_n = sub;
    rc.spin_game = game;
    rc.auto_box = false;
    rc
}

/// FUN_142b4eff0: one relaxation step of a slip state
fn relax(l: f32, v: f32, p: f32, prev: f32, dt: f32) -> f32 {
    if v > 1e-4 {
        let q = p / v;
        (-dt * v / l).exp() * (q + prev) - q
    } else {
        prev - p * dt / l
    }
}

fn sgn0(w: f32) -> f32 {
    if w > 0.0 {
        1.0
    } else if w < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// what the game's step writes for one tyre
#[derive(Clone, Copy, Debug, Default)]
struct Game {
    ta: f32,
    sr: f32,
    fx: f32,
    fy: f32,
    /// the spin after the step (a driven wheel's before the diff)
    w: f32,
    latch: bool,
    /// the spin the next step's latch compares with
    w_prev: f32,
    t_fb: f32,
}

/// The game's step of one tyre and its wheel from the record's start and
/// reads, over `dt`. The model's own forces are the rig's (`fx_m`, `fy_m`:
/// the slip model is cross-checked on its own); the relaxed slip, the
/// low-speed blend, the feedback torque, the latch and the spin are the
/// transcription's.
fn game_step(r: &TyreRec, latch0: bool, w_prev0: f32, dt: f32) -> Game {
    let v = r.vl.abs();
    let ta = relax(r.ly, v, r.vt, r.ta0, dt).clamp(-57.0, 57.0);
    let sr = relax(r.lx, v, -(r.w0 * r.re - r.vl), r.sr0, dt).clamp(-3.0, 3.0);
    let (mut fx, mut fy) = (r.fx_m, r.fy_m);
    if v < 2.0 {
        let b = (v * 0.5 * 0.7 + 0.3).clamp(0.0, 1.0);
        let kd = 0.035 * r.k_rad;
        let (dx, dy) = (r.dx * r.fz, r.dy * r.fz);
        fx = b * fx + (1.0 - b) * (kd * (r.w0 * r.re - r.vl)).clamp(-dx, dx);
        fy = b * fy - (1.0 - b) * (kd * r.vt).clamp(-dy, dy);
    }
    let t_fb = -fx * r.re - (r.brake + r.rr) * sgn0(r.w0);
    // FUN_1426274f0 keeps the latch on an undriven wheel only (tyre+0x8d8
    // == 0); a driven wheel's is set again by a sign change alone
    let keep = !r.driven || crate::envc::var("EVOVIEW_DRIVEN_LATCH_OLD").is_ok_and(|v| v != "0");
    let mut latch = latch0 && keep && (fx * r.re).abs() <= r.brake && r.w0.abs() < 1.0;
    let mut w = r.w0 + dt / r.iw * (r.drive + t_fb);
    let w_prev;
    if r.driven {
        if sgn0(r.w0) != sgn0(w_prev0) && (r.vl * r.vl + r.vt * r.vt).sqrt() < 1.0 {
            latch = true;
        }
        w_prev = r.w0;
    } else {
        if sgn0(w) != sgn0(w_prev0) {
            latch = true;
        }
        w_prev = w;
        if latch {
            w = 0.0;
        }
    }
    Game { ta, sr, fx, fy, w, latch, w_prev, t_fb }
}

/// the largest and rms differences of one state over a run
#[derive(Clone, Copy, Default)]
struct Dev {
    max: f32,
    sq: f64,
    n: u32,
}

impl Dev {
    fn add(&mut self, d: f32) {
        self.max = self.max.max(d.abs());
        self.sq += (d as f64).powi(2);
        self.n += 1;
    }
    fn rms(&self) -> f32 {
        if self.n == 0 { 0.0 } else { (self.sq / self.n as f64).sqrt() as f32 }
    }
    fn show(&self, unit: &str) -> String {
        format!("{:.2e} / {:.2e} {unit}", self.max, self.rms())
    }
}

/// slip angle (deg), slip ratio, Fx (N), Fy (N), undriven spin (rad/s),
/// driven spin before the diff (rad/s), latch disagreements
#[derive(Clone, Copy, Default)]
struct Devs {
    ta: Dev,
    sr: Dev,
    fx: Dev,
    fy: Dev,
    w: Dev,
    wd: Dev,
    latch: u32,
}

impl Devs {
    fn show(&self) -> String {
        format!("angle {} | ratio {} | Fx {} | Fy {} | undriven w {} | driven w {} | latch {}",
            self.ta.show("deg"), self.sr.show(""), self.fx.show("N"), self.fy.show("N"), self.w.show("rad/s"), self.wd.show("rad/s"), self.latch)
    }
}

/// The rig's steps against the game's: each 3 ms step's first record of a
/// tyre is stepped again over the whole 3 ms and set against the rig's
/// state after its last substep (its forces averaged over the substeps,
/// what they push for the 3 ms)
fn compare(recs: &[TyreRec], sub: usize, game: bool) -> Devs {
    let mut d = Devs::default();
    // the transcription's own latch and the spin it compares with, per
    // corner (from the rig's on its explicit step; else from the first
    // spin, unlatched)
    let mut st: [Option<(bool, f32)>; 4] = [None; 4];
    let mut i = 0;
    while i < recs.len() {
        // one 3 ms step's records
        let t = recs[i].t;
        let mut j = i;
        while j < recs.len() && (recs[j].t - t).abs() < 1e-6 {
            j += 1;
        }
        let step = &recs[i..j];
        for k in 0..4 {
            let parts: Vec<&TyreRec> = step.iter().filter(|r| r.k == k).collect();
            // on the ground the whole step
            if parts.len() != sub || parts[0].sub != 0 {
                continue;
            }
            let (r0, rl) = (parts[0], parts[sub - 1]);
            let (l0, wp0) = st[k].unwrap_or(if game { (r0.latch0, r0.w_prev0) } else { (false, r0.w0) });
            let (l0, wp0) = if game { (r0.latch0, r0.w_prev0) } else { (l0, wp0) };
            let g = game_step(r0, l0, wp0, DT);
            st[k] = Some((g.latch, g.w_prev));
            d.ta.add((g.ta.atan() - rl.ta1.atan()).to_degrees());
            d.sr.add(g.sr - rl.sr1);
            let n = parts.len() as f32;
            d.fx.add(g.fx - parts.iter().map(|r| r.fx).sum::<f32>() / n);
            d.fy.add(g.fy - parts.iter().map(|r| r.fy).sum::<f32>() / n);
            if r0.driven {
                if sub == 1 {
                    d.wd.add(g.w - rl.w1);
                }
            } else {
                d.w.add(g.w - rl.w1);
            }
            if sub == 1 && g.latch != rl.latch1 {
                d.latch += 1;
            }
        }
        i = j;
    }
    d
}

/// the three scenarios: (name, start speed km/h, controls, seconds)
fn scenarios() -> [(&'static str, f32, Controls, f32); 3] {
    [
        ("stop from 150 km/h", 150.0, Controls { brake: 1.0, ..Default::default() }, 2.0),
        ("corner at 90 km/h", 90.0, Controls { steer: 0.12, analog: true, ..Default::default() }, 2.0),
        ("standstill on the brake", 0.0, Controls { brake: 1.0, ..Default::default() }, 1.5),
    ]
}

/// one scenario on one rig: the tyre records of the run
fn run(p: &crate::carphys::Physics, sub: usize, game: bool, kmh: f32, ctl: &Controls, secs: f32) -> (Vec<TyreRec>, RigCar) {
    let g = flat_pad();
    let mut rc = new_rig(p, sub, game);
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    let mut acc = 0.0;
    // settle on the pad, then up to speed in neutral
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
    }
    rc.gear = 0;
    if kmh > 0.0 {
        rc.v = rc.forward() * (kmh / 3.6);
        for k in 0..4 {
            rc.c[k].omega = kmh / 3.6 / rc.radius(k).max(0.2);
        }
        for _ in 0..(0.3 / DT) as usize {
            rc.step(&Controls::default(), DT, &g, &mut acc);
        }
    }
    rc.tyre_rec = Some(Vec::new());
    for _ in 0..(secs / DT).round() as usize {
        rc.step(ctl, DT, &g, &mut acc);
    }
    (rc.tyre_rec.take().unwrap_or_default(), rc)
}

#[test]
#[ignore]
fn onestepxc_states() {
    let pkg = pkg_path();
    let mut bad = Vec::new();
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        for (name, kmh, ctl, secs) in scenarios() {
            let mut end = Vec::new();
            for (sub, game, label) in [(1usize, true, "game's step (sub 1, explicit spin)"), (1, false, "sub 1, implicit spin"), (2, false, "sub 2, implicit spin (evoview before)"), (2, true, "sub 2, explicit spin")] {
                let (recs, rc) = run(&p, sub, game, kmh, &ctl, secs);
                let d = compare(&recs, sub, game);
                println!("ONESTEPXC {car} {name} {label}: {}", d.show());
                end.push(format!("{label}: {:.2} km/h, {:.2} m", rc.speed() * 3.6, rc.origin().z + 1800.0));
                if sub == 1 && game {
                    let ok = d.ta.max < 1e-3 && d.sr.max < 1e-4 && d.fx.max < 1.0 && d.fy.max < 1.0 && d.w.max < 1e-3 && d.wd.max < 1e-3 && d.latch == 0 && d.ta.n > 0;
                    if !ok {
                        bad.push(format!("{car} {name}"));
                    }
                }
            }
            println!("ONESTEPXC {car} {name} end: {}", end.join(" | "));
        }
    }
    assert!(bad.is_empty(), "the rig at the game's stepping differs from the transcription: {bad:?}");
}

/// (diagnostic) one car (EVOVIEW_XCHECK_CARS, default the SF-25) parked
/// on the flat pad, no controls, at EVOVIEW_ONESTEP_SUB (default 1) with
/// the spin EVOVIEW_ONESTEP_SPIN=game / implicit: every step of the first
/// EVOVIEW_ONESTEP_SECS (0.15) s, each wheel's spin, latch, slip ratio,
/// Fx, load and the patch's speed, and the box's state
#[test]
#[ignore]
fn onestepxc_diag() {
    let pkg = pkg_path();
    let car = crate::envc::var("EVOVIEW_XCHECK_CARS").unwrap_or_else(|_| "ks_ferrari_sf_25".into());
    let sub = crate::envc::var("EVOVIEW_ONESTEP_SUB").ok().and_then(|v| v.parse().ok()).unwrap_or(1usize);
    let game = crate::envc::var("EVOVIEW_ONESTEP_SPIN").map_or(true, |v| v != "implicit");
    let secs: f32 = crate::envc::var("EVOVIEW_ONESTEP_SECS").ok().and_then(|v| v.parse().ok()).unwrap_or(0.15);
    let mut vfs = crate::load::package_vfs(&pkg, &car, None).expect("car");
    let p = crate::carphys::Physics::read(&mut vfs).expect("physics");
    let g = flat_pad();
    let mut rc = new_rig(&p, sub, game);
    rc.auto_box = true;
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    println!("ONESTEPDIAG {car}: tyre inertia F / R {:?} / {:?}, radius {:?}", rc.tyre[0].map(|t| t.inertia), rc.tyre[1].map(|t| t.inertia), rc.tyre[1].map(|t| t.radius));
    let mut acc = 0.0;
    rc.tyre_rec = Some(Vec::new());
    for i in 0..(secs / DT).round() as usize {
        rc.step(&Controls::default(), DT, &g, &mut acc);
        let recs = rc.tyre_rec.replace(Vec::new()).unwrap_or_default();
        let w: Vec<String> = (0..4).map(|k| {
            let c = &rc.c[k];
            let kr = recs.iter().rev().find(|r| r.k == k).map_or(0.0, |r| r.k_rad);
            format!("[w {:+7.3} L{} sr {:+.4} fx {:+6.0} fz {:5.0} k {:.0}]", c.omega, c.latch as u8, c.sr, c.fx, c.fz, kr)
        }).collect();
        println!("ONESTEPDIAG {:5.3} v {:+.4} gear {} e {:.2} | {}", (i + 1) as f32 * DT, rc.speed(), rc.gear, rc.clutch_e, w.join(" "));
    }
}
