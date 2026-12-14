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

pub(super) fn fleet() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

pub(super) fn new_rig(p: &crate::carphys::Physics) -> RigCar {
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
pub(super) fn grounds(p: &crate::carphys::Physics) -> Vec<(&'static str, Ground)> {
    let (wb, tf) = (p.wheelbase.max(2.0), p.track[0].max(1.2));
    let a = 0.03 / (0.25 * tf * wb);
    vec![("bank", ground_of(|x, _z| 0.04 * x)), ("warp", ground_of(move |x, z| a * x * z)), ("slope", ground_of(|_x, z| SLOPE * z))]
}

/// the slope's grade (rise over run)
const SLOPE: f32 = 0.1;

/// `place` at the origin, turned onto the ground's grade (the slope: nose
/// up about the origin, which lies on it; the bank and warp start level)
pub(super) fn place_on(rc: &mut RigCar, ground: &str) {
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
    // (diagnostic) EVOVIEW_REST_REC=1: keep the tyre steps' records
    if crate::envc::var_os("EVOVIEW_REST_REC").is_some() {
        rc.tyre_rec = Some(Vec::new());
    }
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
        // EVOVIEW_REST_TRACE=k,t0,t1: corner k every step between t0 and t1
        let trace: Option<(usize, f32, f32)> = crate::envc::var("EVOVIEW_REST_TRACE").ok().and_then(|s| {
            let v: Vec<f32> = s.split(',').filter_map(|x| x.parse().ok()).collect();
            (v.len() == 3).then(|| (v[0] as usize, v[1], v[2]))
        });
        run(&p, name, &g, secs, |t, rc| {
            i += 1;
            if let Some((k, t0, t1)) = trace.filter(|tr| t >= tr.1 && t <= tr.2) {
                let c = &rc.c[k];
                let rt = rc.rot().transpose();
                let (rel, relw, vcp) = rc.links.as_ref().map_or((Vec3::ZERO, Vec3::ZERO, Vec3::ZERO), |l| {
                    let kk = l.kin();
                    let cp = c.contact.unwrap_or(kk[k].hub);
                    (rt * (kk[k].v - (rc.v + rc.w.cross(kk[k].hub - rc.cg))), rt * (kk[k].w - rc.w), rt * (kk[k].v + kk[k].w.cross(cp - kk[k].hub)))
                });
                let _ = (t0, t1);
                println!("TR t {t:.4} x {:+.5} xv {:+.4} s {:+.0} fz {:.0} d {:.5} fx {:+.0} fy {:+.0} ta {:+.5} sr {:+.5} om {:+.3} rel {:+.4} {:+.4} {:+.4} w {:+.3} {:+.3} {:+.3} vc {:+.4} {:+.4} {:+.4} | v {:+.4} {:+.4} {:+.4}", c.x, c.xv, c.dbg_susp[0], c.fz, c.defl, c.fx, c.fy, c.relax_ta, c.relax_sr, c.omega, rel.x, rel.y, rel.z, relw.x, relw.y, relw.z, vcp.x, vcp.y, vcp.z, rc.v.x, rc.v.y, rc.v.z);
            }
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
                        // the spring side's slope at the wheel (coil +
                        // helper + stops; N/m) and the hub's mass
                        let ax = k / 2;
                        let fw = |x: f32| {
                            let (cx, m) = rc.spring_tab[ax].as_deref().map_or((x * rc.mr[ax], rc.mr[ax]), |t| crate::suspkin::comp_at(t, x));
                            rc.coil[ax].force(cx, 0.0).0 * m
                        };
                        let ks = (fw(c.x + 1e-4) - fw(c.x - 1e-4)) / 2e-4;
                        cs += &format!(" [x {:+.4} s {:.0} ks {:.0} kt {:.0} mh {:.1} c {:.0} fz {:.0} d {:.4} vb {:+.4} vh {:+.4}]", c.x, c.dbg_susp[0], ks, c.tyre_k, rc.m_unsprung[ax], c.dbg_susp[1], c.fz, c.defl, bv, hv);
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
            if let Some(recs) = rc.tyre_rec.as_ref() {
                for r in recs.iter().filter(|r| r.t > t - DT * 0.999 - 1e-4) {
                    println!("REC t {:.4} k {} vl {:+.4} vt {:+.4} w0 {:+.3} w1 {:+.3} L {}{} fz {:.0} fx_m {:+.0} fx {:+.0} brake {:.0} iw {:.2} k_rad {:.0} sr0 {:+.5} sr1 {:+.5}", r.t, r.k, r.vl, r.vt, r.w0, r.w1, r.latch0 as u8, r.latch1 as u8, r.fz, r.fx_m, r.fx, r.brake, r.iw, r.k_rad, r.sr0, r.sr1);
                }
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

/// The dominant line of a signal sampled once a 3 ms step: (frequency Hz,
/// amplitude) of the DFT's largest bin above 0.3 Hz (mean removed), and the
/// amplitude at the step's Nyquist frequency (166.7 Hz: the sample-to-sample
/// alternation, |mean of (-1)^n x_n|)
fn line(x: &[f32]) -> (f32, f32, f32) {
    let n = x.len();
    let m = x.iter().sum::<f32>() / n as f32;
    let (mut best, mut bf) = (0.0f32, 0.0f32);
    for k in 1..=n / 2 {
        let f = k as f32 / (n as f32 * DT);
        if f < 0.3 {
            continue;
        }
        let (mut re, mut im) = (0.0f64, 0.0f64);
        for (i, &v) in x.iter().enumerate() {
            let a = std::f64::consts::TAU * (k * i) as f64 / n as f64;
            re += (v - m) as f64 * a.cos();
            im += (v - m) as f64 * a.sin();
        }
        let amp = ((re * re + im * im).sqrt() * if 2 * k == n { 1.0 } else { 2.0 } / n as f64) as f32;
        if amp > best {
            (best, bf) = (amp, f);
        }
    }
    let nyq = (x.iter().enumerate().map(|(i, &v)| if i % 2 == 0 { v - m } else { m - v }).sum::<f32>() / n as f32).abs();
    (bf, best, nyq)
}

/// (survey) every car held on its brakes on the bank, the warp and the flat
/// for EVOVIEW_REST_SECS (6) s: over the last 2 s the steady residual - the
/// body's peak |v| (m/s) and |w| (rad/s) - the body's dominant line (its
/// largest body-frame velocity component's frequency and amplitude), and
/// the hubs' motion against the chassis (each hub's velocity less the
/// chassis' at that point, body frame): its dominant line, the component
/// and corner it is on, and the largest step-Nyquist (166.7 Hz) amplitude;
/// with each axle's damper step map g at rest (damp_gain). Printed, not
/// asserted. EVOVIEW_XCHECK_CARS limits the cars.
#[test]
#[ignore]
fn restxc_buzz() {
    let (pkg, cars) = fleet();
    let secs = crate::envc::var("EVOVIEW_REST_SECS").ok().and_then(|s| s.parse().ok()).unwrap_or(6.0f32);
    let tail = (2.0 / DT).round() as usize;
    let (mut worst_v, mut worst_w, mut worst_n) = ((0.0f32, String::new()), (0.0f32, String::new()), (0.0f32, String::new()));
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut gs = grounds(&p);
        gs.retain(|g| g.0 != "slope");
        gs.push(("flat", ground_of(|_x, _z| 0.0)));
        let mut line_s = Vec::new();
        for (name, g) in gs {
            let n = (secs / DT).round() as usize;
            let (mut pv, mut pw) = (0.0f32, 0.0f32);
            let mut body: [Vec<f32>; 6] = Default::default();
            let mut hub: Vec<[f32; 12]> = Vec::new();
            let mut i = 0usize;
            run(&p, name, &g, secs, |_t, rc| {
                i += 1;
                if i + tail <= n {
                    return;
                }
                let rt = rc.rot().transpose();
                let (vl, wl) = (rt * rc.v, rt * rc.w);
                pv = pv.max(rc.v.length());
                pw = pw.max(rc.w.length());
                for a in 0..3 {
                    body[a].push(vl[a]);
                    body[3 + a].push(wl[a]);
                }
                let mut h = [0.0f32; 12];
                if let Some(kk) = rc.links.as_ref().map(|l| l.kin()) {
                    for k in 0..4 {
                        let rel = rt * (kk[k].v - (rc.v + rc.w.cross(kk[k].hub - rc.cg)));
                        h[3 * k..3 * k + 3].copy_from_slice(&rel.to_array());
                    }
                } else {
                    for k in 0..4 {
                        h[3 * k + 1] = rc.c[k].xv;
                    }
                }
                hub.push(h);
            });
            // the body's largest component
            let bi = (0..6).max_by(|&a, &b| {
                let pa = body[a].iter().fold(0.0f32, |m, v| m.max(v.abs()));
                let pb = body[b].iter().fold(0.0f32, |m, v| m.max(v.abs()));
                pa.total_cmp(&pb)
            }).unwrap();
            let (bf, ba, bn) = line(&body[bi]);
            let mut hb = (0.0f32, 0.0f32, 0usize, 0.0f32, 0usize);
            for j in 0..12 {
                let s: Vec<f32> = hub.iter().map(|h| h[j]).collect();
                let (f, a, ny) = line(&s);
                if a > hb.1 {
                    hb.0 = f;
                    hb.1 = a;
                    hb.2 = j;
                }
                if ny > hb.3 {
                    hb.3 = ny;
                    hb.4 = j;
                }
            }
            let comp = |j: usize| format!("{}{}", ["FR", "FL", "RR", "RL"][j / 3], ["x", "y", "z"][j % 3]);
            let bname = ["vx", "vy", "vz", "wx", "wy", "wz"][bi];
            let mean = |a: &Vec<f32>| a.iter().sum::<f32>() / a.len().max(1) as f32;
            let dc = Vec3::new(mean(&body[0]), mean(&body[1]), mean(&body[2]));
            let dcw = Vec3::new(mean(&body[3]), mean(&body[4]), mean(&body[5]));
            line_s.push(format!("{name} |v| {pv:.5} |w| {pw:.5} mean v {:.5} w {:.5} body {bname} {bf:.1} Hz {ba:.5} (nyq {bn:.5}) hub {} {:.1} Hz {:.5} nyq {} {:.5}", dc.length(), dcw.length(), comp(hb.2), hb.0, hb.1, comp(hb.4), hb.3));
            let tag = format!("{car} {name}");
            if pv > worst_v.0 {
                worst_v = (pv, tag.clone());
            }
            if pw > worst_w.0 {
                worst_w = (pw, tag.clone());
            }
            if hb.3 > worst_n.0 {
                worst_n = (hb.3, tag);
            }
        }
        // the step map of the game's held damping at zero speed, per axle
        let gs: Vec<String> = (0..2).map(|ax| format!("{:+.2}", damp_gain(&new_rig(&p), ax))).collect();
        println!("BUZZ {car} ({}) g {}: {}", if new_rig(&p).links.is_some() { "rods" } else { "explicit" }, gs.join(" / "), line_s.join(" | "));
    }
    println!("BUZZ worst |v| {:.5} ({}), |w| {:.5} ({}), hub nyquist {:.5} ({})", worst_v.0, worst_v.1, worst_w.0, worst_w.1, worst_n.0, worst_n.1);
}

/// The game's held damping (FUN_1426a99e0) as a map of one 3 ms step at
/// zero shaft speed on axle `ax`, linearised: the damper's slope c at 0
/// (the steeper of bump / rebound: the LUT's first segment or the slow
/// rate), the three dt / 3 sub-steps' a = c dt / 3 (1 / m_h - 1 / m_s)
/// give the mean force c v0 (1 + (1 - a) + (1 - a)^2) / 3, and that force
/// held for dt on the hub and chassis (at the wheel x the motion ratio m)
/// takes the shaft speed to g v0, g = 1 - c M m^2 dt (1 / m_h + 1 / m_s).
/// |g| > 1: the step's alternation grows until the speed leaves the steep
/// segment (a limit cycle at 166.7 Hz).
fn damp_gain(rc: &RigCar, ax: usize) -> f32 {
    let d = &rc.coil[ax].damper;
    let (ms, mh) = rc.damp_mass[ax];
    let x = rc.x_static[ax * 2];
    let m = rc.spring_tab[ax].as_deref().map_or(rc.mr[ax], |t| crate::suspkin::comp_at(t, x).1);
    let e = 1e-5;
    let c = (d.force(e) / e).abs().max((d.force(-e) / e).abs());
    let a = c * DT / 3.0 * (1.0 / mh - 1.0 / ms);
    let mean = (1.0 + (1.0 - a) + (1.0 - a).powi(2)) / 3.0;
    1.0 - c * mean * m * m * DT * (1.0 / mh + 1.0 / ms)
}

/// The game's own step on one corner, transcribed: a chassis share m_s
/// (susp+0x398) and the hub m_h (susp+0x3a0) on the coilover (spring + the
/// stops once a step from the step's travel, FUN_1426892f0; the damping's
/// mean over three dt / 3 sub-steps, FUN_1426a99e0 = rigcar
/// damp_step_mean, suspxc-checked) at the motion ratio m, the hub on the
/// tyre's radial spring and damper, all forces from the state at the
/// step's start and held while ODE's QuickStep integrates the bodies one
/// 3 ms step (v += F / m dt, x += v dt: the game calls dWorldQuickStep once
/// per physics step - 20260907 FUN_1422a0c10 -> core vt+0x10 FUN_1425162d0
/// -> FUN_14252ba50; 20261209 FUN_1425025c0 -> FUN_1427d7080 ->
/// FUN_1427eec30, the car step FUN_142235790 / FUN_142478b20 once before
/// it). Released from 1 mm of travel off its rest; returns, over the last
/// 2 of `secs` s, the step-Nyquist amplitude of the hub's speed against
/// the chassis and the chassis share's dominant line (Hz, m/s).
fn game_corner(rc: &RigCar, k: usize, secs: f32) -> (f32, f32, f32) {
    let ax = k / 2;
    let (ms, mh) = rc.damp_mass[ax];
    let coil = rc.coil[ax];
    let tab = rc.spring_tab[ax].clone();
    let shaft = |x: f32| tab.as_deref().map_or((x * rc.mr[ax], rc.mr[ax]), |t| crate::suspkin::comp_at(t, x));
    let x0 = rc.c[k].x;
    let (kt, ct) = (rc.c[k].tyre_k.max(1.0), rc.c[k].tyre_c);
    // rest: the coilover's force at x0 carries the chassis share, the tyre
    // carries both
    let (cx0, m0) = shaft(x0);
    let f0 = coil.force(cx0, 0.0).0 * m0;
    let (mut ys, mut vs, mut yh, mut vh) = (0.0f32, 0.0f32, 1e-3f32, 0.0f32);
    let n = (secs / DT).round() as usize;
    let tail = (2.0 / DT).round() as usize;
    let (mut sig, mut sch) = (Vec::new(), Vec::new());
    for i in 0..n {
        let x = x0 + (yh - ys);
        let (cx, m) = shaft(x);
        let v = (vh - vs) * m;
        let sp = coil.force(cx, v).0 * m - f0;
        let (d, _) = super::damp_step_mean(&coil, None, [(cx, v), (cx, v)], (cx, v), ms, mh, DT);
        let fc = sp + d[0] * m;
        let fh = -fc - kt * yh - ct * vh;
        vs += fc / ms * DT;
        vh += fh / mh * DT;
        ys += vs * DT;
        yh += vh * DT;
        if i + tail >= n {
            sig.push(vh - vs);
            sch.push(vs);
        }
    }
    let (f, a, _) = line(&sch);
    (line(&sig).2, f, a)
}

/// The rig's hubs' speed along the chassis' up against the chassis at
/// their points, per corner: the step-Nyquist amplitude over the last 2 s
/// of a `secs` s brake-held run on `g`
fn rig_nyq(p: &crate::carphys::Physics, name: &str, g: &Ground, secs: f32) -> [f32; 4] {
    let n = (secs / DT).round() as usize;
    let tail = (2.0 / DT).round() as usize;
    let mut s: [Vec<f32>; 4] = Default::default();
    let mut sx: [Vec<f32>; 4] = Default::default();
    let mut i = 0usize;
    let dbg = crate::envc::var_os("EVOVIEW_BUZZ_DBG").is_some();
    run(p, name, g, secs, |_t, rc| {
        i += 1;
        if i + tail <= n {
            return;
        }
        let up = rc.rot() * Vec3::Y;
        for k in 0..4 {
            let v = match rc.links.as_ref().map(|l| l.kin()) {
                Some(kk) => (kk[k].v - (rc.v + rc.w.cross(kk[k].hub - rc.cg))).dot(up),
                None => rc.c[k].xv,
            };
            s[k].push(v);
            sx[k].push(rc.c[k].xv);
        }
    });
    if dbg {
        println!("BUZZDBG {name} travel-rate nyquist {:?} hub {:?}", [0, 1, 2, 3].map(|k| line(&sx[k]).2), [0, 1, 2, 3].map(|k| line(&s[k]).2));
    }
    [0, 1, 2, 3].map(|k| line(&s[k]).2)
}

/// (survey) game_corner on every car's four corners against the rig's
/// own hub Nyquist (restxc_buzz): the game's step alone, transcribed,
/// carries the same limit cycle where the damper's slope at 0 makes the
/// step's map |g| > 1 (damp_gain).
#[test]
#[ignore]
fn restxc_buzz_game() {
    let (pkg, cars) = fleet();
    let (mut n_cyc, mut bad) = (0, Vec::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let g = ground_of(|_x, _z| 0.0);
        let rc = run(&p, "flat", &g, 2.0, |_t, _rc| {});
        let gm: Vec<(f32, f32, f32)> = (0..4).map(|k| game_corner(&rc, k, 6.0)).collect();
        let rig = rig_nyq(&p, "flat", &g, 6.0);
        let gs = [damp_gain(&rc, 0), damp_gain(&rc, 1)];
        if gm.iter().any(|c| c.0 > 1e-3) {
            n_cyc += 1;
        }
        // the rig buzzes only where the game's damper step is unstable at
        // rest (g < -1), and on the rear (plain wishbones, no rack, the
        // single-corner model's case) as much as the game's step does
        for k in 0..4 {
            let (a, b) = (gm[k].0, rig[k]);
            let name = ["FR", "FL", "RR", "RL"][k];
            if b > 1e-3 && gs[k / 2] >= -1.0 {
                bad.push(format!("{car} {name} rig {b:.5} with a stable damper step (g {:+.2})", gs[k / 2]));
            }
            if k >= 2 && (a > 1e-3 || b > 1e-3) && (b / a.max(1e-6) - 1.0).abs() > 0.35 {
                bad.push(format!("{car} {name} game {a:.5} rig {b:.5}"));
            }
        }
        let c = |k: usize| format!("{:.5} / {:.5}", gm[k].0, rig[k]);
        println!("BUZZGAME {car} g {:+.2} / {:+.2} hub nyquist game / rig FR {} FL {} RR {} RL {}; game chassis share F {:.1} Hz {:.5} R {:.1} Hz {:.5}", gs[0], gs[1], c(0), c(1), c(2), c(3), gm[0].1, gm[0].2, gm[2].1, gm[2].2);
    }
    println!("BUZZGAME {n_cyc} cars where the game's step has a limit cycle over 0.001 m/s; mismatches {bad:?}");
    assert!(bad.is_empty(), "{bad:?}");
}

/// (diagnostic) how much of a force on a hub's patch the 30-iteration
/// QuickStep leaves in the hub's own motion against the chassis: each car
/// (EVOVIEW_XCHECK_CARS) parked on the flat on its brakes for 2 s, then per
/// corner one 3 ms world step with 1 kN along the car at the patch, at 30
/// iterations (the game's) and at 2000 (converged); prints the hub's speed
/// at the patch against the chassis along the force (m/s per kN) and the
/// low-speed hold's loop gain on it, 0.7 x 0.035 x radial rate x that
#[test]
#[ignore]
fn restxc_leak() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let g = ground_of(|_x, _z| 0.0);
        let mut rc = run(&p, "flat", &g, 2.0, |_t, _rc| {});
        let fw = rc.rot() * Vec3::Z;
        let mut s = String::new();
        for k in 0..4 {
            let Some(at) = rc.c[k].contact else { continue };
            let kt = rc.c[k].tyre_k;
            let Some(l) = rc.links.as_mut() else { continue };
            let f = fw * 1000.0;
            let (v30, w30) = l.leak_test(k, at, f, DT, 30);
            let (vc, wc) = l.leak_test(k, at, f, DT, 2000);
            let r = rc.rot().transpose();
            s += &format!(" [{} along {:+.4} / {:+.4} gain {:.2} / {:.2} | v {:+.4} {:+.4} {:+.4} w {:+.3} {:+.3} {:+.3}]",
                ["FR", "FL", "RR", "RL"][k], v30.dot(fw), vc.dot(fw), 0.7 * 0.035 * kt * v30.dot(fw) / 1000.0, 0.7 * 0.035 * kt * vc.dot(fw) / 1000.0,
                (r * v30).x, (r * v30).y, (r * v30).z, (r * w30).x, (r * w30).y, (r * w30).z);
            let _ = wc;
        }
        println!("LEAK {car}{s}");
        if crate::envc::var_os("EVOVIEW_LEAK_GEO").is_some() {
            for ax in 0..2 {
                let ge = &p.geo[ax];
                println!("LEAKGEO {car} axle {ax} {:?} low {:?} up {:?} steer {:?} coil {:?} hub {:.1} kg", ge.kind, ge.low, ge.up, ge.steer, ge.coil, ge.hub_mass);
            }
            // the travel mode: an upward kN at each hub centre, converged
            let up = rc.rot() * Vec3::Y;
            for k in 0..4 {
                let hub = rc.links.as_ref().map(|l| l.kin()[k].hub).unwrap();
                let l = rc.links.as_mut().unwrap();
                let (v, w) = l.leak_test(k, hub, up * 1000.0, DT, 2000);
                let r = rc.rot().transpose();
                println!("LEAKUP {car} {k} hub v {:+.4} {:+.4} {:+.4} w {:+.3} {:+.3} {:+.3} (pitch per travel {:+.2} rad/m)", (r * v).x, (r * v).y, (r * v).z, (r * w).x, (r * w).y, (r * w).z, (r * w).x / (r * v).y);
            }
        }
    }
}
