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
        run(&p, name, &g, secs, |t, rc| {
            i += 1;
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

/// Every car held on its brakes on chassisxc's 4 % bank and 30 mm warp and
/// on a 10 % slope (nose up) for 4 s: after 3 s the body's speed stays
/// under 5 mm/s (and its spin under 0.005 rad/s). EVOVIEW_REST_OLD_TOO=1
/// also runs each without the low-speed hold (printed, not asserted).
#[test]
#[ignore]
fn restxc_settle() {
    let (pkg, cars) = fleet();
    let old_too = crate::envc::var_os("EVOVIEW_REST_OLD_TOO").is_some();
    let (mut n, mut bad) = (0, Vec::new());
    let mut worst = (0.0f32, String::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        n += 1;
        let rods = new_rig(&p).links.is_some();
        let mut line = Vec::new();
        for (name, g) in grounds(&p) {
            let mut one = |hold: bool| {
                let (mut v_late, mut w_late, mut t_rest) = (0.0f32, 0.0f32, 0.0f32);
                let mut rc = new_rig(&p);
                rc.low_hold = hold;
                rc.auto_box = false;
                place_on(&mut rc, name);
                let start = rc.cg;
                let mut acc = 0.0;
                let ctl = Controls { brake: 1.0, ..Default::default() };
                let steps = (4.0 / DT).round() as usize;
                for i in 0..steps {
                    rc.step(&ctl, DT, &g, &mut acc);
                    let t = (i + 1) as f32 * DT;
                    let (v, w) = (rc.v.length(), rc.w.length());
                    if v >= 0.005 || w >= 0.005 {
                        t_rest = t;
                    }
                    if t > 3.0 {
                        v_late = v_late.max(v);
                        w_late = w_late.max(w);
                    }
                }
                // how far it moved along the ground after the first second
                // is not tracked; the drift over 4 s is
                (v_late, w_late, t_rest, (rc.cg - start).length())
            };
            let (v, w, tr, d) = one(true);
            let mut s = format!("{name} {v:.4} m/s {w:.4} rad/s at rest from {tr:.2} s, moved {:.0} mm", d * 1000.0);
            if old_too {
                let (vo, wo, _, d_o) = one(false);
                s += &format!(" (old {vo:.3} m/s {wo:.3} rad/s, {:.0} mm)", d_o * 1000.0);
            }
            line.push(s);
            if v >= 0.005 || w >= 0.005 {
                bad.push(format!("{car} {name}"));
            }
            if v > worst.0 {
                worst = (v, format!("{car} {name}"));
            }
        }
        println!("RESTXC {car} ({}): {}", if rods { "rods" } else { "explicit" }, line.join(" | "));
    }
    println!("RESTXC settle: {n} cars, worst speed after 3 s {:.4} m/s ({}); not at rest: {bad:?}", worst.0, worst.1);
    assert!(bad.is_empty(), "not at rest after 3 s: {bad:?}");
}
