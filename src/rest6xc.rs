//! rest6xc: the car at rest as the game's setup screen holds it (agent
//! rest6, 2026-12-15).
//!
//! The stock setups' collars and alignment are what the setup screen's
//! controller solved with the car on the forced flat plane (rest5xc). On
//! that plane the game also flags every coilover (20260907
//! str__Forced_flat_plane_set_at_Y_142230060: each suspension's vt+0x70,
//! the coilover at susp+0xb0, +0x118 = 1), and the damper (20260907
//! FUN_1423f6210, 20261209 FUN_142686c40) is then linear: F = -c v, c =
//! coil+0x120 (Dec +0x11c), which the suspension step (FUN_142418da0)
//! refreshes for every coilover each step through FUN_1423f7970:
//!   k = |F(x + 0.005, v + 0.01) - F(x, v)| / 0.005   (spring part, FUN_1423f7540)
//!   c = 2 sqrt(k m_s) when k > 0 and m_s > 0,
//! m_s = coil+0x1c8 (susp+0x278) = totalMass x 0.5 x the axle's cg share -
//! the hub body's mass (the car builder, 20260907 FUN_14221e010; 20261209
//! FUN_142689c60 with m_s at coil+0x2d8 = susp+0x398) - a critically damped
//! spring, so the car settles onto its springs without bouncing and the
//! tyres' standstill hold locks less scrub in than a drop on the data's
//! dampers does.
//!
//! - rest6xc_setup_damp: evoview's c (RigCar::setup_damp, evophys
//!   `Damper::setup_c`) against an f64 transcription of FUN_1423f7970 /
//!   FUN_1423f7540 at each car's rest travel.
//! - rest6xc_rest: AE86, MX-5 NA, S2000 (the static outliers) and the M4
//!   GT3, settled 2 s on the flat pad with the setup screen's dampers and
//!   with the data's: per corner the load, the side force over the load,
//!   the coilover's travel and spring force (evoview against the
//!   transcription), the ride over the contacts against the setup's target
//!   and the camber at rest against its f2.
//!
//! `cargo test --release rest6xc -- --include-ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b sets the cars).

use super::restxc::{fleet, new_rig};
use super::{Controls, RigCar, DT};
use glam::Vec3;

/// FUN_1423f7540's spring part (20260907; FUN_1426892f0 in 20261209 with
/// the Dec offset +0x1a8 = 0 on a stock car), f64, the stops left out
/// (asserted not reached): c = x + collar; c <= 0: (helperRange + c)
/// helperK, else (c kprog + k) c + helperK helperRange; held >= 0
fn game_spring(co: &crate::evophys::Coilover, x: f64) -> f64 {
    let c = x + co.collar as f64;
    let f = if c <= 0.0 {
        (co.helper_range as f64 + c) * co.helper_k as f64
    } else {
        (c * co.k_prog as f64 + co.k as f64) * c + co.helper_k as f64 * co.helper_range as f64
    };
    f.max(0.0)
}

/// FUN_1423f7970: c = 2 sqrt(k m_s), k the spring's slope over +5 mm
fn game_c(co: &crate::evophys::Coilover, x: f64, ms: f64) -> f64 {
    let k = ((game_spring(co, x + 0.005) - game_spring(co, x)) / 0.005).abs();
    if k > 0.0 && ms > 0.0 { 2.0 * (k * ms).sqrt() } else { 0.0 }
}

fn cars() -> (std::path::PathBuf, Vec<String>) {
    let (pkg, mut cars) = fleet();
    if crate::envc::var("EVOVIEW_XCHECK_CARS").is_err() {
        let want = ["ks_toyota_ae86_sprinter_trueno", "ks_mazda_mx5_na", "ks_honda_s2000_ap1", "ks_bmw_m4_gt3"];
        cars.retain(|c| want.contains(&c.as_str()));
    }
    (pkg, cars)
}

/// the car settled 2 s on the flat pad, the setup screen's dampers on or off
fn settle(p: &crate::carphys::Physics, setup_damp: bool) -> RigCar {
    let mut rc: RigCar = new_rig(p);
    rc.auto_box = false;
    let g = super::flat_pad();
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    rc.setup_damp = setup_damp;
    let mut acc = 0.0;
    for _ in 0..(2.0 / DT) as usize {
        rc.step(&Controls::default(), DT, &g, &mut acc);
    }
    rc
}

/// each axle's coilover travel at rest (the wheels' mean, as the step
/// takes it for setup_damp)
fn coil_x(rc: &RigCar, ax: usize) -> f32 {
    let x = 0.5 * (rc.c[ax * 2].x + rc.c[ax * 2 + 1].x);
    rc.spring_tab[ax].as_deref().map_or(x * rc.mr[ax], |t| crate::suspkin::comp_at(t, x).0)
}

#[test]
#[ignore]
fn rest6xc_setup_damp() {
    let (pkg, cars) = cars();
    let mut worst = 0.0f64;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = settle(&p, true);
        for ax in 0..2 {
            let co = rc.coil[ax];
            let x = coil_x(&rc, ax) as f64;
            assert!(x < co.stop_up.range as f64 && x > -co.stop_down.range as f64, "{car} axle {ax}: on a stop at rest");
            // the game's m_s: totalMass x 0.5 x the axle's share - the hub
            let share = if ax == 0 { p.cg_front } else { 1.0 - p.cg_front } as f64;
            let ms = p.mass.max(400.0) as f64 * 0.5 * share - rc.damp_mass[ax].1 as f64;
            let want = game_c(&co, x, ms);
            let got = co.damper.setup_c.expect("setup_c") as f64;
            println!("rest6xc_setup_damp {car} axle {ax}: travel {:+.4} m, m_s {ms:.1} kg, c evoview {got:.1} / game {want:.1} N s/m (the data's slow bump / rebound {:.0} / {:.0})",
                x, co.damper.slow_bump, co.damper.slow_rebound);
            worst = worst.max((got - want).abs() / want.max(1.0));
        }
    }
    assert!(worst < 2e-3, "setup_c off FUN_1423f7970 by {:.3} %", worst * 100.0);
}

#[test]
#[ignore]
fn rest6xc_rest() {
    let (pkg, cars) = cars();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut ride = [[0.0f32; 2]; 2];
        for (i, on) in [false, true].into_iter().enumerate() {
            let rc = settle(&p, on);
            let tag = if on { "setup dampers" } else { "data dampers " };
            let h = rc.pickup_over_contacts().unwrap_or([f32::NAN; 2]);
            ride[i] = h;
            let tg = p.ride_h.map(|v| v.map_or(f32::NAN, |v| v * 1000.0));
            let cam = rc.link_camber().unwrap_or([f32::NAN; 4]);
            println!("rest6xc_rest {car} {tag}: ride over contacts {:.1} / {:.1} mm (target {:.0} / {:.0}: {:+.1} / {:+.1}), camber FR / RR {:.2} / {:.2} deg (setup {:.2} / {:.2})",
                h[0] * 1000.0, h[1] * 1000.0, tg[0], tg[1], h[0] * 1000.0 - tg[0], h[1] * 1000.0 - tg[1], cam[0], cam[2],
                p.align[0].map_or(f32::NAN, |a| a.0), p.align[1].map_or(f32::NAN, |a| a.0));
            for k in 0..4 {
                let ax = k / 2;
                let c = &rc.c[k];
                let (cx, m) = rc.spring_tab[ax].as_deref().map_or((c.x * rc.mr[ax], rc.mr[ax]), |t| crate::suspkin::comp_at(t, c.x));
                let (sp, _) = rc.coil[ax].force(cx, 0.0);
                let g = game_spring(&rc.coil[ax], cx as f64);
                println!("rest6xc_rest {car} {tag} {}: fz {:.0} N, fy / fz {:+.3}, coilover travel {:+.1} mm, spring {:.0} N (game {:.0}) x ratio {:.3} = {:.0} N at the wheel",
                    ["FR", "FL", "RR", "RL"][k], c.fz, c.fy / c.fz.max(1.0), cx * 1000.0, sp, g, m, sp * m);
                assert!((sp as f64 - g).abs() < 0.5 + 1e-4 * g, "{car} corner {k}: spring {sp} against FUN_1423f7540's {g}");
            }
        }
        println!("rest6xc_rest {car}: setup dampers move the ride {:+.1} / {:+.1} mm", (ride[1][0] - ride[0][0]) * 1000.0, (ride[1][1] - ride[0][1]) * 1000.0);
    }
}
