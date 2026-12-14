//! A car held on its brakes on a slope, a bank or a warp comes to rest
//! (restsettle). The game's tyre force step blends the slip model's force
//! below 2 m/s with a viscous friction that holds the patch (20261209
//! FUN_14261ca80, 20260907 str__TYRE_GENERATED_NAN_FORCE_14236b450).
//!
//! `cargo test --release restxc -- --ignored --nocapture` (needs the game's
//! content.kspkg; EVOVIEW_PKG overrides the path; EVOVIEW_XCHECK_CARS=a,b
//! limits the cars).

use super::{Controls, RigCar, DT};
use crate::trackdrive::Ground;
use glam::Vec3;

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn fleet() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

fn new_rig(p: &crate::carphys::Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

/// A ground of 0.25 m triangles over 24 x 24 m around the origin at
/// height f(x, z) (one tagged surface), as chassisxc's.
fn ground_of(f: impl Fn(f32, f32) -> f32) -> Ground {
    let (n, s) = (96usize, 0.25f32);
    let mut c = crate::track::Collision { surfaces: vec!["xc_asphalt".into()], ..Default::default() };
    let o = -(n as f32) * s * 0.5;
    for j in 0..=n {
        for i in 0..=n {
            let (x, z) = (o + i as f32 * s, o + j as f32 * s);
            c.verts.push([x, f(x, z), z]);
        }
    }
    for j in 0..n {
        for i in 0..n {
            let a = (j * (n + 1) + i) as u32;
            let (b, d, e) = (a + 1, a + n as u32 + 1, a + n as u32 + 2);
            c.tris.push([a, d, b]);
            c.tris.push([b, d, e]);
            c.tri_surf.push(0);
            c.tri_surf.push(0);
        }
    }
    Ground::new(&c, &[])
}

/// the grounds: chassisxc's 4 % bank and 30 mm warp, and a 10 % slope
/// (nose up)
fn grounds(p: &crate::carphys::Physics) -> Vec<(&'static str, Ground)> {
    let (wb, tf) = (p.wheelbase.max(2.0), p.track[0].max(1.2));
    let a = 0.03 / (0.25 * tf * wb);
    vec![("bank", ground_of(|x, _z| 0.04 * x)), ("warp", ground_of(move |x, z| a * x * z)), ("slope", ground_of(|_x, z| SLOPE * z))]
}

/// the slope's grade (rise over run)
const SLOPE: f32 = 0.1;

/// `place` at the origin, turned onto the ground's grade (the slope: nose
/// up about the origin, which lies on it; the bank and warp start level)
fn place_on(rc: &mut RigCar, ground: &str) {
    rc.place(Vec3::ZERO, 0.0);
    if ground != "slope" {
        return;
    }
    let q = glam::Quat::from_rotation_x(-SLOPE.atan());
    rc.q = q * rc.q;
    rc.cg = q * rc.cg;
    let (cg, rq) = (rc.cg, rc.q);
    let xs = [0, 1, 2, 3].map(|k| rc.x_static[k] - rc.x_ref[k]);
    if let Some(l) = rc.links.as_mut() {
        l.reset(cg, rq, xs);
    }
}

/// one run, brake held: the body's speed over time (every step)
fn run(p: &crate::carphys::Physics, name: &str, ground: &Ground, secs: f32, mut each: impl FnMut(f32, &RigCar)) -> RigCar {
    let mut rc = new_rig(p);
    // (no auto box: a held brake at rest would select reverse)
    rc.auto_box = false;
    place_on(&mut rc, name);
    let mut acc = 0.0;
    let ctl = Controls { brake: 1.0, ..Default::default() };
    let n = (secs / DT).round() as usize;
    for i in 0..n {
        rc.step(&ctl, DT, ground, &mut acc);
        each((i + 1) as f32 * DT, &rc);
    }
    rc
}

/// (diagnostic) one car on one ground (EVOVIEW_XCHECK_CARS, default the
/// M4 CSL; EVOVIEW_REST_GROUND=bank / warp / slope), every 0.05 s: the
/// body's speed and spin, each wheel's slip state, forces, spin and load
#[test]
#[ignore]
fn restxc_diag() {
    let (pkg, cars) = fleet();
    let car = cars.iter().find(|c| c.as_str() == "ks_bmw_m4_csl").or(cars.first()).unwrap();
    let mut vfs = crate::load::package_vfs(&pkg, car, None).unwrap();
    let p = crate::carphys::Physics::read(&mut vfs).unwrap();
    let want = crate::envc::var("EVOVIEW_REST_GROUND").unwrap_or_else(|_| "warp".into());
    let secs = crate::envc::var("EVOVIEW_REST_SECS").ok().and_then(|s| s.parse().ok()).unwrap_or(4.0f32);
    let every = crate::envc::var("EVOVIEW_REST_EVERY").ok().and_then(|s| s.parse().ok()).unwrap_or(0.05f32);
    for (name, g) in grounds(&p) {
        if name != want {
            continue;
        }
        let k_every = (every / DT).round().max(1.0) as usize;
        let mut i = 0usize;
        println!("REST {car} {name} ({})", if new_rig(&p).links.is_some() { "rods" } else { "explicit" });
        // the envelope per 0.25 s: the body's peak speed and spin (world
        // and body axes), each corner's peak travel speed and the sign
        // changes of the body-frame spin's largest component (its
        // frequency)
        let k_env = (0.25 / DT).round() as usize;
        let (mut ev, mut ew, mut exv, mut ewl, mut last_sign, mut flips) = (0.0f32, 0.0f32, [0.0f32; 4], Vec3::ZERO, [0i8; 3], [0u32; 3]);
        let env = crate::envc::var_os("EVOVIEW_REST_ENV").is_some();
        run(&p, name, &g, secs, |t, rc| {
            i += 1;
            if env {
                let wl = rc.rot().transpose() * rc.w;
                ev = ev.max(rc.v.length());
                ew = ew.max(rc.w.length());
                ewl = ewl.max(wl.abs());
                for k in 0..4 {
                    exv[k] = exv[k].max(rc.c[k].xv.abs());
                }
                for a in 0..3 {
                    let sg = if wl[a] > 0.0 { 1 } else { -1 };
                    if last_sign[a] != 0 && sg != last_sign[a] {
                        flips[a] += 1;
                    }
                    last_sign[a] = sg;
                }
                if i % k_env == 0 {
                    println!("ENV t {t:.2} |v| {ev:.5} |w| {ew:.5} (body x / y / z {:.5} {:.5} {:.5}, crossings {:?} in 0.25 s) hub |xv| {:.4} {:.4} {:.4} {:.4}", ewl.x, ewl.y, ewl.z, flips, exv[0], exv[1], exv[2], exv[3]);
                    // each corner now: travel, spring (+ stops) force, the
                    // damper's coefficient, the tyre's load and deflection,
                    // the body's and the hub's vertical speed there
                    let mut cs = String::new();
                    let kin = rc.links.as_ref().map(|l| l.kin());
                    for k in 0..4 {
                        let c = &rc.c[k];
                        let (bv, hv) = match kin.as_ref() {
                            Some(kk) => ((rc.v + rc.w.cross(kk[k].href - rc.cg)).y, kk[k].v.y),
                            None => (0.0, 0.0),
                        };
                        cs += &format!(" [x {:+.4} s {:.0} c {:.0} fz {:.0} d {:.4} vb {:+.4} vh {:+.4}]", c.x, c.dbg_susp[0], c.dbg_susp[1], c.fz, c.defl, bv, hv);
                    }
                    let (f, u) = (rc.rot() * Vec3::Z, rc.rot() * Vec3::Y);
                    println!("ENVC{cs} cg {:+.5} {:+.5} {:+.5} fw {:+.6} {:+.6} {:+.6} up {:+.6} {:+.6} {:+.6}", rc.cg.x, rc.cg.y, rc.cg.z, f.x, f.y, f.z, u.x, u.y, u.z);
                    (ev, ew, exv, ewl, flips) = (0.0, 0.0, [0.0; 4], Vec3::ZERO, [0; 3]);
                }
                return;
            }
            if i % k_every != 0 {
                return;
            }
            let r = rc.rot();
            let vl = r.transpose() * rc.v;
            let mut s = format!("REST t {t:.3} v {:+.4} {:+.4} {:+.4} |w| {:.4} |", vl.x, vl.y, vl.z, rc.w.length());
            for c in &rc.c {
                s += &format!(" [fz {:.0} ta {:+.5} sr {:+.5} fx {:+.0} fy {:+.0} om {:+.3}]", c.fz, c.relax_ta, c.relax_sr, c.fx, c.fy, c.omega);
            }
            println!("{s}");
        });
    }
}

/// the slowest ring-down the settle test lets through: a three-wheeled
/// car's rocking on its light diagonal wheel (see restxc_settle; the
/// fleet's run 0.4-1.4 s, the margin is for their sensitivity: the solid
/// box inertias moved the R8 LMS GT3's from at rest at 2.91 s to 3.35 s)
const TAU_MAX: f32 = 2.0;

/// One run's motion: the body's peak speed and spin per 0.25 s window
/// (max of |v| in m/s and |w| in rad/s), when it last moved (either over
/// 0.005) and the ring-down's time constant - a least-squares fit of the
/// log of the window peaks that end in (1, 4] s and stand above 0.5 mm/s
/// (the rods' jitter floor), None with fewer than 4 such windows.
struct Motion {
    peaks: Vec<f32>,
    t_rest: f32,
    tau: Option<f32>,
    moved: f32,
}

const WIN: f32 = 0.25;

fn motion(p: &crate::carphys::Physics, name: &str, g: &Ground, hold: bool, secs: f32) -> Motion {
    let mut rc = new_rig(p);
    rc.low_hold = hold;
    rc.auto_box = false;
    place_on(&mut rc, name);
    let start = rc.cg;
    let mut acc = 0.0;
    let ctl = Controls { brake: 1.0, ..Default::default() };
    let steps = (secs / DT).round() as usize;
    let per = (WIN / DT).round() as usize;
    let (mut peaks, mut pk, mut t_rest) = (Vec::new(), 0.0f32, 0.0f32);
    for i in 0..steps {
        rc.step(&ctl, DT, g, &mut acc);
        let t = (i + 1) as f32 * DT;
        let (v, w) = (rc.v.length(), rc.w.length());
        if v >= 0.005 || w >= 0.005 {
            t_rest = t;
        }
        pk = pk.max(v.max(w));
        if (i + 1) % per == 0 {
            peaks.push(pk);
            pk = 0.0;
        }
    }
    let pts: Vec<(f32, f32)> = peaks.iter().enumerate().map(|(j, &m)| ((j + 1) as f32 * WIN, m)).filter(|&(t, m)| t > 1.0 && t <= 4.0 + 1e-3 && m > 5e-4).map(|(t, m)| (t, m.ln())).collect();
    let tau = (pts.len() >= 4).then(|| {
        let n = pts.len() as f32;
        let (mt, my) = (pts.iter().map(|q| q.0).sum::<f32>() / n, pts.iter().map(|q| q.1).sum::<f32>() / n);
        let slope = pts.iter().map(|q| (q.0 - mt) * (q.1 - my)).sum::<f32>() / pts.iter().map(|q| (q.0 - mt).powi(2)).sum::<f32>();
        -1.0 / slope
    });
    Motion { peaks, t_rest, tau, moved: (rc.cg - start).length() }
}

/// Every car held on its brakes on chassisxc's 4 % bank and 30 mm warp and
/// on a 10 % slope (nose up) for 6 s. At rest means the body's speed under
/// 5 mm/s and its spin under 0.005 rad/s from then to the end. A run
/// passes at rest by 3 s, or by 4 s when it is a ring-down: its window
/// peaks falling exponentially with a time constant under TAU_MAX.
///
/// Why the second rule: on the 30 mm warp the stiffest rods cars (R8 LMS
/// GT2 / GT3 / GT4) stand on three wheels - one front wheel hangs, the
/// rear on its diagonal carries ~900 N - and rock about the other
/// diagonal at ~1.5 Hz on that wheel's tyre and spring with little
/// damping (damping ratio ~0.08): the peaks fall by a constant ratio,
/// ~0.68 a half second, tau 1.2 s, from 0.056 rad/s at 1 s to 2e-4 at
/// 8 s (R8 LMS GT3; GT2 1.2 s, GT4 1.2 s, 296 GT3 1.4 s; restxc_diag
/// with EVOVIEW_REST_ENV=1 prints the envelope).
/// Every element in that mode is the game's (tyre load and damping:
/// contactxc; dampers: suspxc; ODE ERP 0.6 / CFM 1e-7) and the game adds
/// no damping of its own: its world damping is set to 0 (dWorldSetDamping(w,
/// 0, 0): 20261209 FUN_1427eedd0 from the world setup FUN_1427d1360 /
/// FUN_1427d74f0, 20260907 FUN_14252bbf0), each RigidBodyODE is made with
/// linear and angular damping 0 (20260907 ctor FUN_14250bdf0), and its
/// setDamping (vtable +0x190; 20260907 FUN_14250f050, 20261209
/// FUN_1427cf470) has no direct caller and no call through that slot in
/// the 20260907 decompile.
///
/// EVOVIEW_REST_OLD_TOO=1 also runs each without the low-speed hold
/// (printed, not asserted).
#[test]
#[ignore]
fn restxc_settle() {
    let (pkg, cars) = fleet();
    let old_too = crate::envc::var_os("EVOVIEW_REST_OLD_TOO").is_some();
    let (mut n, mut bad) = (0, Vec::new());
    let (mut worst, mut slow) = ((0.0f32, String::new()), Vec::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        n += 1;
        let rods = new_rig(&p).links.is_some();
        let mut line = Vec::new();
        for (name, g) in grounds(&p) {
            let m = motion(&p, name, &g, true, 6.0);
            let late = m.peaks[(3.0 / WIN) as usize..].iter().fold(0.0f32, |a, &b| a.max(b));
            let tau_s = m.tau.map_or("-".to_string(), |t| format!("{t:.2}"));
            let mut s = format!("{name} at rest from {:.2} s, peak after 3 s {late:.4}, tau {tau_s} s, moved {:.0} mm", m.t_rest, m.moved * 1000.0);
            if old_too {
                let o = motion(&p, name, &g, false, 6.0);
                let lo = o.peaks[(3.0 / WIN) as usize..].iter().fold(0.0f32, |a, &b| a.max(b));
                s += &format!(" (old: peak after 3 s {lo:.3}, at rest from {:.2} s)", o.t_rest);
            }
            line.push(s);
            let ring = m.tau.is_some_and(|t| t > 0.0 && t < TAU_MAX);
            if m.t_rest > 3.0 {
                if ring && m.t_rest <= 4.0 {
                    slow.push(format!("{car} {name} ({:.2} s, tau {tau_s})", m.t_rest));
                } else {
                    bad.push(format!("{car} {name}"));
                }
            }
            if late > worst.0 {
                worst = (late, format!("{car} {name}"));
            }
        }
        println!("RESTXC {car} ({}): {}", if rods { "rods" } else { "explicit" }, line.join(" | "));
    }
    println!("RESTXC settle: {n} cars, worst peak after 3 s {:.4} ({}); ring-downs at rest by 4 s: {slow:?}; not at rest: {bad:?}", worst.0, worst.1);
    assert!(bad.is_empty(), "not at rest: {bad:?}");
}
