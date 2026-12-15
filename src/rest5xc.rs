//! rest5xc: the car at rest against what the game's setup controller left in
//! the stock setups (agent rest5, 2026-12-15).
//!
//! The game's setup screen holds the car on its forced flat plane and runs a
//! controller (20261209 FUN_14252a5a0, armed by the setup apply FUN_1424747c0
//! through FUN_1425304e0; 20260907 FUN_1423bb1f0, armed at car+0x973c) that
//! moves each axle's collars until the ride height reads the setup's
//! front / rear_target_height (AeroSettings f2 / f3, mm: DownForceData point
//! 0 / 2's height when the car has aero points, else the pickup point's -
//! both over the tyres' contact plane, FUN_142461750 -> FUN_1426952c0), and
//! each wheel's static_camber / toe_out_linear until its camber / toe read
//! the alignment's f2 / f3; then writes them back into the setup. So a stock
//! setup's f5 / f6 are solved wheel by wheel.
//!
//! - rest5xc_contact_plane: RigCar::over_contacts against an f64
//!   transcription of FUN_1426952c0 (the mean of the heights over the
//!   planes through contacts 0, 1, 2 and 0, 1, 3, along the world's down).
//! - rest5xc_align: every car's stock setup, the car settled on the flat
//!   pad with each wheel's own static_camber / toe_out_linear (the default)
//!   and with the axle's left wheel's (EVOVIEW_ALIGN_PER_WHEEL=0): camber
//!   and toe at rest against the setup's f2 / f3, per wheel. The AE86's
//!   rear (a live axle whose lower links are not mirror images: it rests
//!   yawed) must read the setup's toe (0) on both wheels.
//!
//! `cargo test --release rest5xc -- --include-ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::restxc::{fleet, new_rig};
use super::{Controls, RigCar, DT};
use glam::{DVec3, Vec3};

/// FUN_1426952c0 (20261209), f64: the point's height over the plane through
/// the contacts a, b, c and over a, b, d, along the world's y, averaged.
fn game_over(p: DVec3, a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> f64 {
    let over = |a: DVec3, b: DVec3, c: DVec3| {
        let n = (b - a).cross(c - a);
        let w = -n.dot(a);
        // the plane's y under p: n . (x, y, z) + w = 0
        let y = -(n.x * p.x + n.z * p.z + w) / n.y;
        p.y - y
    };
    0.5 * (over(a, b, c) + over(a, b, d))
}

#[test]
#[ignore]
fn rest5xc_contact_plane() {
    let (pkg, cars) = fleet();
    let car = cars.iter().find(|c| c.as_str() == "ks_bmw_m4_gt3").or(cars.first()).expect("a car").clone();
    let mut vfs = crate::load::package_vfs(&pkg, &car, None).expect("vfs");
    let p = crate::carphys::Physics::read(&mut vfs).expect("physics");
    let mut rc = new_rig(&p);
    rc.place(Vec3::ZERO, 0.0);
    // tilted contact sets (pitch, roll, warp) under a point 0.1 m up
    let mut worst = 0.0f64;
    for (i, (pitch, roll, warp)) in [(0.0f32, 0.0f32, 0.0f32), (0.02, 0.0, 0.0), (0.0, -0.03, 0.0), (0.01, 0.02, 0.015), (-0.04, 0.01, -0.02)].into_iter().enumerate() {
        let xy = [(-0.8f32, 1.4f32), (0.8, 1.4), (-0.8, -1.3), (0.8, -1.3)];
        let cp: [Vec3; 4] = std::array::from_fn(|k| {
            let (x, z) = xy[k];
            Vec3::new(x, z * pitch + x * roll + if k == 3 { warp } else { 0.0 }, z)
        });
        let local = Vec3::new(0.05 * i as f32, -0.2, 0.3 - 0.2 * i as f32);
        let got = rc.over_contacts(&cp, local).expect("plane") as f64;
        let w = rc.cg + rc.rot() * (local + rc.origin_off);
        let d = |v: Vec3| v.as_dvec3();
        let want = game_over(d(w), d(cp[0]), d(cp[1]), d(cp[2]), d(cp[3]));
        println!("rest5xc_contact_plane {car} set {i}: evoview {:.4} mm, game {:.4} mm", got * 1000.0, want * 1000.0);
        worst = worst.max((got - want).abs());
    }
    assert!(worst < 2e-5, "over_contacts off FUN_1426952c0 by {:.4} mm", worst * 1000.0);
}

/// the car settled on the flat pad, no inputs: each wheel's (camber, toe-in)
/// at rest, degrees
fn rest_align(p: &crate::carphys::Physics) -> Option<[(f32, f32); 4]> {
    let mut rc: RigCar = new_rig(p);
    rc.links.as_ref()?;
    rc.auto_box = false;
    let g = super::flat_pad();
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    let mut acc = 0.0;
    for _ in 0..(2.0 / DT) as usize {
        rc.step(&Controls::default(), DT, &g, &mut acc);
    }
    Some(rc.wheel_pose().map(|(_, c, t)| (c, t)))
}

#[test]
#[ignore]
fn rest5xc_align() {
    let (pkg, cars) = fleet();
    let (mut new_c, mut new_t, mut old_c, mut old_t) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let mut ae86 = None;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        if p.align_wheel.iter().all(Option::is_none) {
            continue;
        }
        let mut q = p.clone();
        q.align_wheel = [None; 4];
        let (Some(a), Some(b)) = (rest_align(&p), rest_align(&q)) else { continue };
        let mut line = Vec::new();
        for k in 0..4 {
            let Some((cs, ts)) = p.align[k / 2] else { continue };
            // the setup's f2 / f3 per wheel are the same both sides on every
            // stock setup (lrscan): the axle's value is the wheel's target
            let (dc, dt) = (a[k].0 - cs, a[k].1 - ts);
            let (oc, ot) = (b[k].0 - cs, b[k].1 - ts);
            new_c.push(dc.abs());
            new_t.push(dt.abs());
            old_c.push(oc.abs());
            old_t.push(ot.abs());
            if dc.abs().max(oc.abs()) > 0.05 || dt.abs().max(ot.abs()) > 0.03 {
                line.push(format!("{} camber {:+.3} (old {:+.3}) toe {:+.3} (old {:+.3})", ["FR", "FL", "RR", "RL"][k], dc, oc, dt, ot));
            }
        }
        if !line.is_empty() {
            println!("rest5xc_align {car}: off the setup's f2 / f3 at rest: {}", line.join("; "));
        }
        if car == "ks_toyota_ae86_sprinter_trueno" {
            ae86 = Some((a, b));
        }
    }
    let med = |v: &mut Vec<f32>| {
        v.sort_by(|a, b| a.total_cmp(b));
        (v[v.len() / 2], v[v.len() * 9 / 10], v.last().copied().unwrap_or(0.0))
    };
    let (nc, nt, oc, ot) = (med(&mut new_c), med(&mut new_t), med(&mut old_c), med(&mut old_t));
    println!("rest5xc_align: {} wheels; |camber - f2| median / p90 / max {:.3} / {:.3} / {:.3} deg (per axle {:.3} / {:.3} / {:.3}); |toe - f3| {:.3} / {:.3} / {:.3} (per axle {:.3} / {:.3} / {:.3})",
        new_c.len(), nc.0, nc.1, nc.2, oc.0, oc.1, oc.2, nt.0, nt.1, nt.2, ot.0, ot.1, ot.2);
    // toe: each wheel's value reads the setup's f3 better; camber: the same
    // within 0.01 deg at the 90th percentile (a few `_safe` setups carry
    // right wheels 0.2 deg more static camber than the left, which the game
    // read as f2 on its car and evoview's symmetric car does not)
    assert!(nt.1 <= ot.1 + 1e-4 && nt.2 <= ot.2 + 1e-4, "per-wheel alignment reads the setup's toe worse than per axle");
    assert!(nc.1 <= oc.1 + 0.01, "per-wheel alignment reads the setup's camber worse than per axle");
    if let Some((a, b)) = ae86 {
        println!("rest5xc_align AE86 rear toe-in RR / RL: per wheel {:+.3} / {:+.3}, per axle {:+.3} / {:+.3} deg (setup 0)", a[2].1, a[3].1, b[2].1, b[3].1);
        assert!(a[2].1.abs() < 0.03 && a[3].1.abs() < 0.03, "AE86 rear toe at rest off the setup's 0");
        assert!(b[2].1.abs().max(b[3].1.abs()) > 0.2, "AE86 per-axle toe expected off");
    }
}
