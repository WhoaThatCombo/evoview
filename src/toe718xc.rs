//! Numeric cross-check of the suspensions' solid bump / droop stops (the
//! 718 GT4 RS rear strut's 53 deg of toe at Imola's Tamburello), against
//! the game's code, transcribed here (test only).
//!
//! The game side, by function:
//!   - the coilover step (20261209 FUN_1426892f0, 20260907 FUN_1423f7540)
//!     writes coil+0x2e8 / +0x2ec (Sept +0x1d8 / +0x1dc) = -1 (0xbf800000),
//!     then, with x the coilover's travel (m, + compression; the strut's
//!     design length less its length, susp+0x20): past the bump stop's range
//!     (coil+0x120 = BumpStopData f1) +0x2e8 = (float)((x - range) -
//!     coil+0x128 (f5 length)); below the droop stop's (coil+0x150 = -f1 of
//!     the droop stop, negated by the loader FUN_1423f7b00) +0x2ec =
//!     (float)-((x - coil+0x150) + coil+0x158 (its length));
//!   - every suspension's force step queues, for each of the two above
//!     0.0001 (20261209 DAT_1434b15e4; Sept the literal), a record (the
//!     coilover's hub point susp+0x48 / Sept +0x38, its unit line toward the
//!     chassis mount +0x60 / +0x50 - negated for the droop - the value, the
//!     chassis body susp+8, the hub body susp+0x10): 20261209 strut
//!     FUN_1426ab410 -> FUN_142688ff0; 20260907 FUN_14241a7b0 (strut),
//!     FUN_1424106e0 (double wishbone), FUN_14241f2b0, FUN_142421c00,
//!     FUN_142427230, FUN_142429450, FUN_14242e630, FUN_142433150;
//!   - after each car's step the physics step (20260907 FUN_1422a0c10) hands
//!     each record to PhysicsCore vt+0x120 (20260907 FUN_1425127f0, 20261209
//!     FUN_1427d2ef0; the experimental core 0x142516da0 / 0x1427d7dc0 differs:
//!     bounce 0, soft ERP 0.1, soft CFM 1e-4), which makes an ODE contact
//!     joint in its group (dJointCreateContact + dJointAttach(chassis, hub))
//!     with mode 0x701c, mu 0.15, bounce 0.3 (double of float), bounce_vel
//!     0, soft ERP 0.9, soft CFM 1e-5 (doubles of floats), the record's
//!     point, normal and depth; the group is emptied after the world step.
//!
//! What is checked:
//!   - toe718xc_depths (pure): Coilover::stop_depths against the
//!     transcription on synthetic stops;
//!   - toe718xc_fleet (needs content.kspkg; EVOVIEW_PKG, EVOVIEW_XCHECK_CARS):
//!     every car's coilovers, front and rear, on a travel grid -250..250 mm
//!     by 0.5 mm: stop_depths against the transcription; prints each axle's
//!     solid bump / droop travel;
//!   - toe718xc_solid (needs content.kspkg): every strut car (and the
//!     MX-5 NA / M4 GT3 for reference) on the rods, chassis held, each hub
//!     pushed up (then pulled down) by a force ramped to 40 kN through the
//!     contacts as rigcar makes them: the coilover's travel must stay within
//!     5 mm of the solid point (the contact is soft: CFM 1e-5, ERP 0.9;
//!     a light hub pulled at 40 kN sits ~4 mm past it), and the 718 GT4 RS rear's toe within 5 deg
//!     of its rest; the same without the contacts is printed beside it.
//!
//! `cargo test --release toe718xc -- --include-ignored --nocapture`

use super::{RigCar, STOP_MIN};
use crate::evophys::{BumpStop, Coilover};
use glam::{Quat, Vec3};

/// FUN_1426892f0's stop part, as the game: the fields widened to doubles
/// at load, the two results stored as floats.
fn game_depths(co: &Coilover, x: f64) -> (f32, f32) {
    let mut c2e8 = f32::from_bits(0xbf800000);
    let mut c2ec = f32::from_bits(0xbf800000);
    let c120 = co.stop_up.range as f64;
    let c128 = co.stop_up.length as f64;
    let c150 = -(co.stop_down.range as f64);
    let c158 = co.stop_down.length as f64;
    if c120 < x {
        let d8 = x - c120;
        c2e8 = (d8 - c128) as f32;
    }
    let d8 = c150;
    if x < d8 {
        c2ec = (-((x - d8) + c158)) as f32;
    }
    (c2e8, c2ec)
}

#[test]
fn toe718xc_depths() {
    let st = |range: f32, length: f32| BumpStop { range, reference: 0.015, force: 1000.0, gamma: 1.5, length, damping: 200.0 };
    let mut worst = 0.0f32;
    for (up, down) in [(st(0.07793, 0.025), st(0.00707, 0.02)), (st(-0.00061, 0.025), st(0.08061, 0.02)), (st(0.05, 0.0), st(0.0, 0.0)), (st(0.0, 0.0), st(-0.01, 0.01))] {
        let co = Coilover { stop_up: up, stop_down: down, ..Default::default() };
        for i in -500..=500 {
            let x = i as f32 * 0.0005;
            let (a, b) = co.stop_depths(x);
            let (ga, gb) = game_depths(&co, x as f64);
            worst = worst.max((a - ga).abs()).max((b - gb).abs());
        }
    }
    println!("TOE718XC depths: worst |evoview - game| {worst:e} m");
    assert!(worst < 1e-7);
}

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
    let c = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    RigCar::new(p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

#[test]
#[ignore]
fn toe718xc_fleet() {
    let (pkg, cars) = fleet();
    let (mut n, mut worst) = (0, 0.0f32);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        n += 1;
        let mut line = Vec::new();
        for ax in 0..2 {
            let co = &rc.coil[ax];
            for i in -500..=500 {
                let x = i as f32 * 0.0005;
                let (a, b) = co.stop_depths(x);
                let (ga, gb) = game_depths(co, x as f64);
                worst = worst.max((a - ga).abs()).max((b - gb).abs());
            }
            line.push(format!("{} solid bump at {:+.1} mm, droop at {:+.1} mm (ranges {:+.1} / {:+.1}, lengths {:.1} / {:.1})", ["front", "rear"][ax],
                (co.stop_up.range + co.stop_up.length) * 1e3, -(co.stop_down.range + co.stop_down.length) * 1e3,
                co.stop_up.range * 1e3, -co.stop_down.range * 1e3, co.stop_up.length * 1e3, co.stop_down.length * 1e3));
        }
        println!("TOE718XC-FLEET {car}: {}", line.join("; "));
    }
    println!("TOE718XC-FLEET: {n} cars, worst |evoview - game| {worst:e} m");
    assert!(n > 0 && worst < 1e-7);
}

/// One corner of a held chassis pushed (dir +1, up) or pulled (-1) by a
/// force ramped from the hub's weight to `f_max` over 1.5 s, held 0.5 s;
/// returns the coilover travel's extreme over the hold (m) and the hub's largest toe
/// change from the start (deg, in the chassis frame).
fn push(rc: &mut RigCar, k: usize, dir: f32, f_max: f32, contacts: bool) -> (f32, f32) {
    let mut l = rc.links.take().unwrap();
    let big = 1e7f32;
    l.set_mass(big, rc.inertia * (big / rc.mass));
    let share = l.torsion_params().map(|t| t.2);
    l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
    l.set_wheel_angles([0.0; 4]);
    let dt = 0.0015;
    let ax = k / 2;
    let yaw = |l: &crate::rigwish::Links| {
        let kin = l.kin();
        let (_, cq) = l.corner_body_pose(k);
        let f = cq.inverse() * (kin[k].rot * Vec3::Z);
        f.x.atan2(f.z).to_degrees()
    };
    let y0 = yaw(&l);
    let (mut ext, mut dyaw) = (0.0f32, 0.0f32);
    let n = (2.0 / dt) as usize;
    let hold = (1.5 / dt) as usize;
    for i in 0..n {
        let kin = l.kin();
        let mut f_hub = [Vec3::ZERO; 4];
        for j in 0..4 {
            let m = rc.m_unsprung[j / 2];
            // the others held about where they are (a soft damped spring)
            let y = (kin[j].hub - kin[j].href).y;
            f_hub[j] = Vec3::Y * (m * 9.806 - 2e5 * (y - (rc.x_static[j] - rc.x_ref[j])) - 2.0 * (2e5 * m).sqrt() * kin[j].v.y);
        }
        let t = (i as f32 * dt / 1.5).min(1.0);
        let m = rc.m_unsprung[ax];
        f_hub[k] = Vec3::Y * (m * 9.806 + dir * f_max * t) - kin[k].v * (2.0 * (2e5 * m).sqrt());
        let mut stops = Vec::new();
        for j in 0..4 {
            let a = j / 2;
            let x = kin[j].travel;
            let (cx, _) = rc.spring_tab[a].as_deref().map_or((x * rc.mr[a], rc.mr[a]), |t| crate::suspkin::comp_at(t, x));
            // (the extreme over the 0.5 s hold at full force: the rig
            // starts at the design travel, already past a droop stop that
            // sits above it - 240Z, A45, 911s, AE86)
            if j == k && i >= hold {
                ext = if i == hold { cx } else if dir > 0.0 { ext.max(cx) } else { ext.min(cx) };
            }
            let (up, down) = rc.coil[a].stop_depths(cx);
            if contacts && up > STOP_MIN {
                stops.push((j, kin[j].bottom, kin[j].axis, up));
            }
            if contacts && down > STOP_MIN {
                stops.push((j, kin[j].bottom, -kin[j].axis, down));
            }
        }
        l.set_stops(&stops);
        let up = Vec3::Y * 9.806 * big;
        let fb = match share {
            Some(s) => [up * s, up * (1.0 - s)],
            None => [up, Vec3::ZERO],
        };
        l.step(fb, [Vec3::ZERO; 2], &f_hub, &[Vec3::ZERO; 4], dt);
        let d = yaw(&l) - y0;
        if d.is_finite() && d.abs() > dyaw.abs() {
            dyaw = d;
        }
    }
    rc.links = Some(l);
    (ext, dyaw)
}

#[test]
#[ignore]
fn toe718xc_solid() {
    let (pkg, cars) = fleet();
    let f_max = 40_000.0f32;
    let (mut n, mut n_bad) = (0, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let strut = p.geo.iter().any(|g| g.kind == crate::carphys::SuspKind::Strut);
        if !strut && !matches!(car.as_str(), "ks_mazda_mx5_na" | "ks_bmw_m4_gt3") {
            continue;
        }
        let rc0 = new_rig(&p);
        if rc0.links.is_none() {
            println!("TOE718XC-SOLID {car}: not on the rods");
            continue;
        }
        n += 1;
        let mut out = Vec::new();
        let mut bad = false;
        for k in [0usize, 2] {
            let ax = k / 2;
            let co = rc0.coil[ax];
            let (bump, droop) = (co.stop_up.range + co.stop_up.length, -(co.stop_down.range + co.stop_down.length));
            let mut r = Vec::new();
            for (dir, solid) in [(1.0f32, bump), (-1.0, droop)] {
                let (e_on, t_on) = push(&mut new_rig(&p), k, dir, f_max, true);
                let (e_off, t_off) = push(&mut new_rig(&p), k, dir, f_max, false);
                let over = (e_on - solid) * dir;
                // (a 40 kN pull below a droop stop the hub's own spring
                // never reaches is not a failure: only past the solid point)
                let fail = over > 0.005 || (car == "ks_porsche_718_cayman_gt4_rs" && ax == 1 && t_on.abs() > 5.0);
                bad |= fail;
                r.push(format!("{}{} solid {:+.1} mm: reached {:+.1} mm, toe {:+.2} deg (no contacts {:+.1} mm, toe {:+.2})", if fail { "FAIL " } else { "" }, if dir > 0.0 { "bump" } else { "droop" }, solid * 1e3, e_on * 1e3, t_on, e_off * 1e3, t_off));
            }
            out.push(format!("{} {}", ["front", "rear"][ax], r.join(", ")));
        }
        n_bad += bad as usize;
        println!("TOE718XC-SOLID {car}{} at {:.0} kN: {}", if bad { " DIFF" } else { "" }, f_max / 1000.0, out.join(" | "));
    }
    println!("TOE718XC-SOLID: {n} cars, {n_bad} past a solid stop by > 5 mm (or the 718 GT4 RS rear > 5 deg of toe)");
    assert!(n > 0);
    assert_eq!(n_bad, 0);
}
