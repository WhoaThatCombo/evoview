//! Numeric cross-check of the live-axle cars' straight-line launch drift
//! (the pad's "PAD launch drift": AE86 665 m, Giulia GTA 217 m, Alfa 75
//! 138 m, Caterham Academy 84 m, G 63 31 m), against the game's 20261209
//! code, transcribed here (test only).
//!
//! The game side:
//!   - the driveline step FUN_142547d40 (20260907 FUN_1422e6120), its tail:
//!     T = drivetrain+0x11f8 (the clutch's engagement: the gearbox step
//!     FUN_1422e7c20 reads it off the clutch curve +0x910 at the pedal
//!     car+0x3e0) x +0x728 (the engine's torque) x +0x111c (the gearbox's
//!     ratio, no final drive: +0x2e0 = +0x111c x +0x4). With the rear a
//!     live axle (car+0x8a54 == 2; 20260907 +0x8c4c) the chassis body
//!     (car+0x348, the MAIN body even with the chassis torsion; 20260907
//!     +0x360) gets addRelTorque (RigidBodyODE vt+0x148; 20260907 +0x120)
//!     (0, 0, tr x T) and the axle body (car+0x360; 20260907 +0x378)
//!     (0, 0, -tr x T), tr = AxleSuspensionData f7 torquereaction
//!     (car+0x8a58; -0.9 on all five cars). The x-torque branch beside it
//!     runs only with the tyre force mode car+0x8af8 == 1, and the Car ctor
//!     sets 2 (squatxc). Nothing else in either build touches the axle's
//!     torque: the reaction is a roll torque between the body and the axle;
//!   - the axle's rods (FUN_142428b20) carSide -> axleSide from the axle's
//!     centre, NOT mirrored: the AE86's two lower links end at
//!     y -0.096 / -0.086 on the axle (10 mm apart), so where it rests
//!     (112 mm into bump, the links pitched) the rods hold the axle yawed:
//!     rear steer with nothing on the wheel (axlexc's rigid solve).
//!
//! What is checked (`cargo test --release axledriftxc -- --include-ignored
//! --nocapture`; needs the game's content.kspkg, EVOVIEW_PKG overrides the
//! path, EVOVIEW_XCHECK_CARS=a,b the cars):
//!   1. axledriftxc_reaction: every rig step of a 6 s full-throttle launch,
//!      the torque reaction the rods applied (world torques on the main
//!      body and the axle) against the transcription fed the rig's own
//!      engine torque, clutch engagement, gear (its ratio from the car
//!      data) and both bodies' rotations;
//!   2. axledriftxc_rest_yaw: the axle's yaw against the body at rest on
//!      the pad, against the game's rigid rod solve (axlexc::GameAxle) at
//!      the rig's own rest wheel heights, and the same solve with the
//!      lower links made symmetric (0);
//!   3. axledriftxc_launch: a 20 s launch with the data, the whole car
//!      mirrored (rods x -> -x, tr -> -tr), the rods' asymmetry taken out
//!      (each right rod the mirror of its left partner) with tr 0, tr 0
//!      alone, and from another start pose (rotated 143 deg, moved): the
//!      drift must be the mirror image's negative, the start pose must not
//!      matter (a car-frame bias, unlike the F40 LM's launch, which grows
//!      the solver's noise) and with neither the asymmetry nor the
//!      reaction the car must run straight.

use super::{flat_pad, Controls, RigCar, DT};
use crate::carphys::{Layout, Physics, SuspKind};
use glam::{DQuat, DVec3, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

/// the five cars with a live rear axle (AxleSuspensionData; none has one in
/// front)
fn cars() -> Vec<String> {
    crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_else(|_| {
        ["ks_toyota_ae86_sprinter_trueno", "ks_caterham_academy", "ks_alfa_romeo_75_turbo_evo", "ks_alfa_romeo_giulia_gta_sprint", "ks_mercedes_amg_g_63"].map(str::to_string).to_vec()
    })
}

fn physics(car: &str) -> Option<Physics> {
    let mut vfs = crate::load::package_vfs(&pkg_path(), car, None).ok()?;
    let p = Physics::read(&mut vfs)?;
    (p.geo[1].kind == SuspKind::Axle && matches!(p.geo[1].layout.as_deref(), Some(Layout::Axle { .. }))).then_some(p)
}

fn new_rig(p: &Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let c = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    let mut rc = RigCar::new(p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3]);
    rc.auto_box = true;
    rc
}

/// the game's tail of FUN_142547d40 for a live axle: (chassis, axle) world
/// torques from the clutch engagement, the engine torque, the gearbox ratio,
/// tr and the two bodies' rotations (addRelTorque: R x the body-frame
/// torque)
fn game_reaction(e: f64, te: f64, gb: f64, tr: f64, qc: DQuat, qa: DQuat) -> (DVec3, DVec3) {
    let t = e * te * gb;
    (qc * DVec3::new(0.0, 0.0, tr * t), qa * DVec3::new(0.0, 0.0, tr * -t))
}

#[test]
fn axledriftxc_transcription() {
    // a body turned 90 deg about y: its z is the world x
    let q = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2);
    let (c, a) = game_reaction(1.0, 100.0, 3.0, -0.9, q, DQuat::IDENTITY);
    assert!((c - DVec3::new(-270.0, 0.0, 0.0)).length() < 1e-9 && (a - DVec3::new(0.0, 0.0, 270.0)).length() < 1e-9, "{c:?} {a:?}");
}

#[test]
#[ignore]
fn axledriftxc_reaction() {
    let g = flat_pad();
    let mut bad = Vec::new();
    for car in cars() {
        let Some(p) = physics(&car) else { continue };
        let Some(Layout::Axle { torque_reaction: tr, .. }) = p.geo[1].layout.as_deref() else { continue };
        let tr = *tr as f64;
        let mut rc = new_rig(&p);
        if rc.links.is_none() {
            bad.push(format!("{car}: not on the rods"));
            continue;
        }
        let mut acc = 0.0;
        rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
        for _ in 0..(1.0 / DT) as usize {
            rc.step(&Controls::default(), DT, &g, &mut acc);
        }
        rc.tr_rec = Some(Vec::new());
        rc.links.as_mut().unwrap().tr_rec = Some(Vec::new());
        for _ in 0..(6.0 / DT) as usize {
            rc.step(&Controls { throttle: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        let ev = rc.tr_rec.take().unwrap();
        let ap = rc.links.as_mut().unwrap().tr_rec.take().unwrap();
        if ev.len() != ap.len() || ev.is_empty() {
            bad.push(format!("{car}: {} driveline records against {} applied", ev.len(), ap.len()));
            continue;
        }
        let (mut worst, mut n, mut shift, mut peak) = (0.0f64, 0usize, 0usize, 0.0f64);
        for ((te, e, ratio, gear, t_box), (t_set, qc, qa, tc, ta)) in ev.iter().zip(&ap) {
            // the game's +0x111c: the car data's ratio of the gear in;
            // while a change is under way evoview's box sits in neutral (or
            // blends, a DCT) - those steps are counted, not compared
            let gb = if *gear > 0 { rc.gears[(*gear as usize - 1).min(rc.gears.len() - 1)] as f64 } else { 0.0 };
            if (*ratio as f64 - gb).abs() > 1e-5 {
                shift += 1;
                continue;
            }
            let (c, a) = game_reaction(*e as f64, *te as f64, gb, tr, qc.as_dquat(), qa.as_dquat());
            let scale = c.length().max(1.0);
            let err = ((tc.as_dvec3() - c).length().max((ta.as_dvec3() - a).length()) / scale).max(((*t_set - *t_box) as f64).abs() / scale);
            worst = worst.max(err);
            peak = peak.max(c.length());
            n += 1;
        }
        println!("AXLEDRIFTXC reaction {car}: tr {tr:+.2}, {n} steps compared ({shift} mid-change), peak {peak:.0} N m on the body, worst relative error {worst:.2e}");
        if n < 1000 || worst > 1e-5 {
            bad.push(format!("{car}: {n} steps, worst {worst:.2e}"));
        }
    }
    assert!(bad.is_empty(), "torque reaction off the game's: {bad:?}");
}

/// The rig at rest on the pad (2 s): the axle's (yaw, roll) against the
/// main body, deg, and the rear wheel centres' heights over the game's
/// design centre in the frame of the body the axle hangs on.
fn rest(rc: &mut RigCar, a0: DVec3) -> ((f64, f64), [f64; 2]) {
    let g = flat_pad();
    let mut acc = 0.0;
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    for _ in 0..(2.0 / DT) as usize {
        rc.step(&Controls::default(), DT, &g, &mut acc);
    }
    let l = rc.links.as_ref().unwrap();
    let (_, qa) = l.corner_hub_pose(2);
    let rel = (rc.q.inverse() * qa).as_dquat();
    let x = rel * DVec3::X;
    let kin = l.kin();
    let (cg, cq) = l.corner_body_pose(2);
    let ci = cq.inverse().as_dquat();
    let loc = |p: Vec3| ci * (p - cg).as_dvec3();
    (((-x.z).atan2(x.x).to_degrees(), x.y.asin().to_degrees()), [loc(kin[3].hub).y - a0.y, loc(kin[2].hub).y - a0.y])
}

#[test]
#[ignore]
fn axledriftxc_rest_yaw() {
    use super::axlexc::GameAxle;
    let mut bad = Vec::new();
    for car in cars() {
        let Some(p) = physics(&car) else { continue };
        let Some(Layout::Axle { attach, links, mass, half_track, .. }) = p.geo[1].layout.as_deref() else { continue };
        let mut rc = new_rig(&p);
        let href = |k: usize| (rc.anchor[k] - rc.cg_local).as_dvec3();
        let a0 = DVec3::new(0.0, 0.5 * (href(2).y + href(3).y), 0.5 * (href(2).z + href(3).z));
        let ((yaw, roll), yw) = rest(&mut rc, a0);
        let ga = |rods: &[(Vec3, Vec3)]| GameAxle { a0, ht: *half_track as f64, attach: *attach as f64, rods: rods.iter().map(|(c, a)| (c.as_dvec3(), a.as_dvec3())).collect(), mass: *mass as f64 };
        // the game's pose for those wheel heights (axlexc: pitch, yaw, roll)
        let (_, _, y_game, _) = ga(links).pose(yw, None);
        // the same with each right rod the mirror of its left partner
        let sym: Vec<(Vec3, Vec3)> = links.iter().map(|&(c, a)| {
            let m = |v: Vec3| Vec3::new(-v.x, v.y, v.z);
            match links.iter().find(|(p, _)| p.x > 1e-4 && (m(*p) - c).length() < 0.05) {
                Some(&(pc, pa)) if c.x < -1e-4 => (m(pc), m(pa)),
                _ => (c, a),
            }
        }).collect();
        let (_, _, y_sym, _) = ga(&sym).pose(yw, None);
        let e = (yaw - y_game.to_degrees()).abs();
        println!("AXLEDRIFTXC rest {car}: wheels {:+.1} / {:+.1} mm over the design centre, axle yaw {yaw:+.4} deg roll {roll:+.4} (game's rods {:+.4} deg, lower links made symmetric {:+.4} deg)",
                 yw[1] * 1e3, yw[0] * 1e3, y_game.to_degrees(), y_sym.to_degrees());
        // (the G 63's four near-parallel rods hold its axle sideways only on
        // ODE's soft joints - axlexc - so its yaw is held to 0.05 deg)
        if e > if car.contains("g_63") { 0.05 } else { 0.02 } || y_sym.to_degrees().abs() > 0.005 && !car.contains("alfa") {
            bad.push(format!("{car}: yaw {yaw:+.4} against {:+.4}, symmetric {:+.4}", y_game.to_degrees(), y_sym.to_degrees()));
        }
    }
    assert!(bad.is_empty(), "axle yaw at rest off the game's rods: {bad:?}");
}

/// The car data with its axle changed for a diagnostic launch.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Variant {
    Data,
    /// rods x -> -x and the torque reaction reversed: the car's mirror image
    Mirror,
    /// each right rod the mirror of its left partner, no torque reaction
    SymNoReaction,
    /// the data's rods, no torque reaction
    NoReaction,
    /// the data, from another start pose
    Pose,
}

fn variant(p: &Physics, v: Variant) -> Physics {
    let mut p = p.clone();
    if let Some(Layout::Axle { links, torque_reaction, .. }) = p.geo[1].layout.as_deref_mut() {
        let m = |x: Vec3| Vec3::new(-x.x, x.y, x.z);
        match v {
            Variant::Mirror => {
                *links = links.iter().map(|&(c, a)| (m(c), m(a))).collect();
                *torque_reaction = -*torque_reaction;
            }
            Variant::SymNoReaction => {
                let src = links.clone();
                *links = src.iter().map(|&(c, a)| match src.iter().find(|(q, _)| q.x > 1e-4 && (m(*q) - c).length() < 0.05) {
                    Some(&(qc, qa)) if c.x < -1e-4 => (m(qc), m(qa)),
                    _ => (c, a),
                }).collect();
                *torque_reaction = 0.0;
            }
            Variant::NoReaction => *torque_reaction = 0.0,
            Variant::Data | Variant::Pose => {}
        }
    }
    // the setup's per-wheel static camber / toe_out_linear (FR FL RR RL)
    // go with the car: swapped left / right for the mirror image, the
    // left wheel's on both sides for the symmetric variant
    match v {
        Variant::Mirror => p.align_wheel = [p.align_wheel[1], p.align_wheel[0], p.align_wheel[3], p.align_wheel[2]],
        Variant::SymNoReaction => p.align_wheel = [p.align_wheel[1], p.align_wheel[1], p.align_wheel[3], p.align_wheel[3]],
        _ => {}
    }
    p
}

/// every axle rod has a mirror partner (x -> -x, within 1 mm) or lies on
/// the car's middle (both ends within 1 cm of x = 0)
fn sym_complete(p: &Physics) -> bool {
    let Some(Layout::Axle { links, .. }) = p.geo[1].layout.as_deref() else { return true };
    let m = |x: Vec3| Vec3::new(-x.x, x.y, x.z);
    links.iter().all(|&(c, a)| (c.x.abs() < 0.01 && a.x.abs() < 0.01) || links.iter().any(|&(q, b)| (q - m(c)).length() < 1e-3 && (b - m(a)).length() < 1e-3))
}

/// A 20 s full-throttle launch: (signed drift to the start's left, m;
/// heading change, deg; distance along the start's heading, m).
fn launch(p: &Physics, v: Variant) -> (f32, f32, f32) {
    let g = flat_pad();
    let mut rc = new_rig(&variant(p, v));
    let (at, yaw) = if v == Variant::Pose { (Vec3::new(250.0, 0.0, -300.0), 143f32.to_radians()) } else { (Vec3::new(0.0, 0.0, -1800.0), 0.0) };
    rc.place(at, yaw);
    let mut acc = 0.0;
    for _ in 0..(2.0 / DT) as usize {
        rc.step(&Controls::default(), DT, &g, &mut acc);
    }
    let x0 = rc.origin();
    for _ in 0..(20.0 / DT) as usize {
        rc.step(&Controls { throttle: 1.0, ..Default::default() }, DT, &g, &mut acc);
    }
    let fw0 = Vec3::new(yaw.sin(), 0.0, yaw.cos());
    let left0 = Vec3::new(fw0.z, 0.0, -fw0.x);
    let off = rc.origin() - x0;
    let fw1 = rc.forward();
    (off.dot(left0), fw1.dot(left0).atan2(fw1.dot(fw0)).to_degrees(), off.dot(fw0))
}

#[test]
#[ignore]
fn axledriftxc_launch() {
    let mut bad = Vec::new();
    for car in cars() {
        let Some(p) = physics(&car) else { continue };
        let r: Vec<(Variant, (f32, f32, f32))> = [Variant::Data, Variant::Mirror, Variant::Pose, Variant::NoReaction, Variant::SymNoReaction].into_iter().map(|v| (v, launch(&p, v))).collect();
        let get = |v: Variant| r.iter().find(|x| x.0 == v).unwrap().1;
        let d = get(Variant::Data);
        println!("AXLEDRIFTXC launch {car} (20 s): {}", r.iter().map(|(v, (s, h, a))| format!("{v:?} {s:+.2} m / {h:+.2} deg over {a:.0} m")).collect::<Vec<_>>().join(" | "));
        let tol = 0.02 * d.0.abs() + 0.5;
        if (get(Variant::Mirror).0 + d.0).abs() > tol {
            bad.push(format!("{car}: mirror {:+.2} against {:+.2}", get(Variant::Mirror).0, d.0));
        }
        if (get(Variant::Pose).0 - d.0).abs() > tol {
            bad.push(format!("{car}: start pose {:+.2} against {:+.2}", get(Variant::Pose).0, d.0));
        }
        // (only when the symmetric variant is symmetric: a rod with no
        // mirror partner - the Giulia GTA Sprint's Panhard rod, car end x
        // -0.535 to axle end +0.535 - stays as it is and steers the axle a
        // little under drive: -0.47 m with the drive's moment on the axle,
        // +1.73 m with tyre force mode 2's on the chassis)
        if get(Variant::SymNoReaction).0.abs() > 1.0 && sym_complete(&variant(&p, Variant::SymNoReaction)) {
            bad.push(format!("{car}: symmetric, no reaction {:+.2} m", get(Variant::SymNoReaction).0));
        }
    }
    assert!(bad.is_empty(), "launch drift not a car-frame effect of the data: {bad:?}");
}
