//! Numeric cross-check of where a tyre's road-plane force goes on the hub
//! and the chassis (the rear squat at speed), against the game's 20261209
//! code, transcribed here (test only).
//!
//! The game side, by function:
//!   - the Car ctor sets car+0x8af8 = 2 (0x14244b0b7, right after the
//!     "Creating car" log; 20260907 car+0x8cf0 = 2 at 0x14220a03b); nothing
//!     else writes it in either build. Each tyre copies it to tyre+0xaa8
//!     (tyre init FUN_142620920, from the struct the car builder fills at
//!     0x14245fe09);
//!   - the tyre force step FUN_14261ca80 (20260907 FUN_14236b450), with
//!     that mode != 0, calls FUN_14261c810 (20260907 FUN_14236b1e0) with the
//!     contact point (tyre+0x640) and the road-plane force (tyre+0x3d0, Fx +
//!     Fy; the load goes on separately, vt+0x20 at the contact): the hub
//!     frame (suspension vt+8: the hub body's transform turned by susp+0xa8
//!     about its z - minus the car data's staticCamber in radians, negated
//!     on the right side; DW FUN_1426a2860, strut FUN_1426ac6c0), the force
//!     and the point taken into it, m = p x f there; mode 2 and the tyre
//!     driven (tyre+0x8d8, set by the drivetrain init per traction type):
//!     torque2 = frame (m.x, 0, 0), torque1 = frame (0, m.y, m.z); undriven:
//!     torque1 = frame m, torque2 = 0 (mode 1: torque1 = frame (0, m.y, m.z)
//!     and no torque2);
//!   - then the suspension's vt+0xc8 (DW FUN_1426a17a0, strut FUN_1426ab850,
//!     axle FUN_1426b7ad0, new multilink FUN_1426befa0 - all alike): the
//!     hub body (susp+0x10; the axle +0x530) gets the force at its centre
//!     (body vt+0x160 with a zero offset) and torque1 (vt+0x180), the
//!     chassis (susp+8) torque2 when non-zero; vt+0xd0 only adds the
//!     force's moment about the steering axis to the rack sum.
//!
//! What is checked:
//!   - squatxc_split: `hub_moment_split` against the transcription on
//!     random hubs, frames, points and forces (both driven and not);
//!   - squatxc_rig (needs the game's content.kspkg; EVOVIEW_PKG overrides
//!     the path; EVOVIEW_XCHECK_CARS=a,b another set of cars): the rig
//!     straight at 100 / 150 / 200 / 250 km/h on the flat pad, every
//!     corner's split as the rig made it against the transcription fed the
//!     rig's own hub, frame, contact and force (the game's frame from the
//!     hub's rotation and the car data's static camber); and per speed the
//!     rear's height over its wheel line, the rear springs' and bump
//!     stops' force, the rear aero load, the rear tyres' Fx / Fy and the
//!     moment moved to the chassis, with the old split (all on the hub)
//!     beside it. The 718 GT4 RS replay (Sept 4, Nurburgring, three
//!     streams) gives the game's rear 173.4 - 18.6 (v / 100 m/s)^2 mm over
//!     its wheel line on straights; the fit is printed against it.
//!   - squatxc_caster (needs content.kspkg; EVOVIEW_PKG, EVOVIEW_XCHECK_CARS):
//!     the setup's caster. The setup apply (20261209 FUN_1424747c0;
//!     20260907 FUN_142231810, there only with car+0x9300 set) writes each
//!     front suspension's alignment f4 over one point's z - the double
//!     wishbone's / wishbone coilover's tyreTop (susp+0x4b8; Sept +0x3a0),
//!     the strut's carStrut (+0x458; Sept +0x338), the strut multilink's
//!     carStrut (+0x468; Sept +0x348) - and rebuilds that corner's joints
//!     when it changed (vt+0xd8). Transcribed here from the raw setup (the
//!     one Physics::read applied) and the raw geometry: every car's front
//!     top point and, on the struts, the spring line's top, against what
//!     evoview built; the rear's top point is the data's.
//!
//! `cargo test --release squatxc -- --include-ignored --nocapture`

use super::{flat_pad, hub_moment_split, pad_roll, Controls, RigCar, SplitRec, DT};
use glam::{DMat3, DVec3, Mat3, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn cars() -> Vec<String> {
    crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect())
        .unwrap_or_else(|_| ["ks_porsche_718_cayman_gt4_rs", "ks_porsche_718_cayman_gt4_cs_mr", "ks_bmw_m4_gt3", "ks_mazda_mx5_na"].map(str::to_string).to_vec())
}

pub(super) fn d3(v: Vec3) -> DVec3 {
    DVec3::new(v.x as f64, v.y as f64, v.z as f64)
}

/// The game's FUN_14261c810 + vt+0xc8 for one tyre, in doubles: the hub
/// frame (`rot`, the hub body's, turned by `a` radians about its z, the
/// susp+0xa8 angle), the hub's centre, the contact, the road-plane force,
/// the mode (tyre+0xaa8) and the driven flag (tyre+0x8d8). Returns the
/// hub's torque (torque1) and the chassis' (torque2); the force itself goes
/// on the hub's centre either way.
pub(super) fn game_split(rot: DMat3, a: f64, hub: DVec3, at: DVec3, f: DVec3, mode: i32, driven: bool) -> (DVec3, DVec3) {
    // vt+8: the hub's transform times a rotation by +0xa8 about (0, 0, 1)
    let (s, c) = a.sin_cos();
    let rz = DMat3::from_cols(DVec3::new(c, s, 0.0), DVec3::new(-s, c, 0.0), DVec3::new(0.0, 0.0, 1.0));
    let m = rot * rz;
    // FUN_14261e060 inverts it; the force rotated (FUN_142b37800), the point
    // transformed (FUN_142b378e0) into the frame
    let fl = m.transpose() * f;
    let pl = m.transpose() * (at - hub);
    let ml = pl.cross(fl);
    match mode {
        1 => (m * DVec3::new(0.0, ml.y, ml.z), DVec3::ZERO),
        2 if driven => (m * DVec3::new(0.0, ml.y, ml.z), m * DVec3::new(ml.x, 0.0, 0.0)),
        2 => (m * ml, DVec3::ZERO),
        // mode 0: addForceAtPos at the contact (vt+0x20) - all on the hub
        _ => ((at - hub).cross(f), DVec3::ZERO),
    }
}

/// a small deterministic generator
struct Lcg(u64);
impl Lcg {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
    }
    fn v(&mut self, s: f32) -> Vec3 {
        Vec3::new(self.f() * s, self.f() * s, self.f() * s)
    }
}

#[test]
fn squatxc_split() {
    let mut g = Lcg(718);
    let mut worst = 0.0f64;
    for i in 0..2000 {
        let rot = Mat3::from_quat(glam::Quat::from_euler(glam::EulerRot::YXZ, g.f() * 3.1, g.f() * 0.3, g.f() * 0.3));
        let a = g.f() * 0.06;
        let hub = g.v(2.0);
        let at = hub + rot * Vec3::new(g.f() * 0.05, -0.33 + g.f() * 0.02, g.f() * 0.04);
        let f_road = rot * Vec3::new(g.f() * 6000.0, g.f() * 300.0, g.f() * 6000.0);
        let f_load = rot * Vec3::new(g.f() * 100.0, 4000.0 + g.f() * 2000.0, g.f() * 100.0);
        let driven = i % 2 == 0;
        // the rig's spin axis: the frame's x (the rods: the hub turned by
        // its camber about its nose)
        let spin = rot * Vec3::new(a.cos(), a.sin(), 0.0);
        let (th, tc) = hub_moment_split(at - hub, f_road, f_load, spin, driven);
        let (gh, gc) = game_split(DMat3::from_cols(d3(rot.x_axis), d3(rot.y_axis), d3(rot.z_axis)), a as f64, d3(hub), d3(at), d3(f_road), 2, driven);
        // the load goes on separately at the contact (vt+0x20): all on the hub
        let gh = gh + (d3(at) - d3(hub)).cross(d3(f_load));
        let scale = (d3(at - hub).length() * (d3(f_road).length() + d3(f_load).length())).max(1.0);
        let e = ((d3(th) - gh).length() + (d3(tc) - gc).length()) / scale;
        worst = worst.max(e);
    }
    println!("SQUATXC split: worst |rig - game| / (|r| |F|) {worst:.2e} over 2000 cases");
    assert!(worst < 1e-5, "hub_moment_split differs from the game's mode-2 split: {worst:e}");
}

/// the rig as the drive builds it (main.rs: lapsim::aero_full / aero_maps)
fn new_rig(p: &crate::carphys::Physics, vfs: &mut crate::load::Vfs) -> RigCar {
    let (aero, dmg, drs) = crate::lapsim::aero_full(vfs, p);
    let maps = crate::lapsim::aero_maps(vfs, p).map(std::sync::Arc::new);
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    let mut rc = RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, aero);
    rc.aero_maps = maps;
    rc.damage.wings = dmg;
    rc.drs = drs;
    rc.slipstream = false;
    if let Some(m) = rc.aero_maps.clone() {
        rc.wing_angle = m.wings.iter().map(|w| w.a0).collect();
        rc.wing_cur = m.wings.iter().map(|w| vec![0.0; w.ctrls.len()]).collect();
    }
    rc.auto_box = true;
    rc
}

/// steady straight at `kmh`: settles, then averages the last 2 of 8 s
struct Straight {
    h_rear: f64,
    h_front: f64,
    spring_r: f64,
    stops_r: f64,
    aero_r: f64,
    fx_r: f64,
    fy_r: f64,
    mx_r: f64,
    travel_r: f64,
}

fn straight(rc: &mut RigCar, kmh: f32, recs: &mut Vec<SplitRec>) -> Straight {
    let g = flat_pad();
    let mut acc = 0.0;
    rc.place(Vec3::new(0.0, 0.0, -1800.0), 0.0);
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
    }
    pad_roll(rc, kmh / 3.6, 0.0);
    let mut i_err = 0.0f32;
    let n = (8.0 / DT) as usize;
    let mut s = [0.0f64; 9];
    let mut cnt = 0.0;
    for i in 0..n {
        let t = i as f32 * DT;
        let err = kmh / 3.6 - rc.speed();
        i_err = (i_err + err * DT).clamp(-2.0, 2.0);
        let thr = (0.3 + err * 0.4 + i_err * 0.3).clamp(0.0, 1.0);
        let last = t >= 6.0;
        rc.split_rec = if last { Some(Vec::new()) } else { None };
        rc.step(&Controls { throttle: thr, analog: true, ..Default::default() }, DT, &g, &mut acc);
        if last {
            let rec = rc.split_rec.take().unwrap_or_default();
            let ka = rc.live_aero().map(|k| k * rc.rho * rc.slip / 1.22 * rc.v.length_squared());
            let c = &rc.c;
            // the body over the wheel-centre lines, as STEADYRIDE (and the
            // replays' squat) measure it
            let rd = rc.ride_diag_full();
            let (mut sp, mut st) = (0.0, 0.0);
            for k in 2..4 {
                let x = c[k].x;
                let (cx, m) = rc.spring_tab[1].as_deref().map_or((x * rc.mr[1], rc.mr[1]), |t| crate::suspkin::comp_at(t, x));
                let co = rc.coil[1];
                let mut bare = co;
                bare.stop_up.force = 0.0;
                bare.stop_down.force = 0.0;
                let (a, _) = co.force(cx, 0.0);
                let (b, _) = bare.force(cx, 0.0);
                sp += (b * m) as f64 * 0.5;
                st += ((a - b) * m) as f64 * 0.5;
            }
            let mx: f64 = rec.iter().filter(|r| r.k >= 2).map(|r| r.t_chassis.dot(r.spin) as f64).sum();
            let v = [
                rd[2] as f64,
                rd[1] as f64,
                sp,
                st,
                ka[1] as f64,
                (c[2].fx + c[3].fx) as f64,
                (c[2].fy.abs() + c[3].fy.abs()) as f64 * 0.5,
                mx,
                (c[2].x + c[3].x) as f64 * 0.5e3,
            ];
            for (a, b) in s.iter_mut().zip(v) {
                *a += b;
            }
            cnt += 1.0;
            recs.extend(rec);
        }
    }
    let a = s.map(|x| x / cnt);
    Straight { h_rear: a[0], h_front: a[1], spring_r: a[2], stops_r: a[3], aero_r: a[4], fx_r: a[5], fy_r: a[6], mx_r: a[7], travel_r: a[8] }
}

/// h = a + b (v / 100 m/s)^2 by least squares
fn fit(pts: &[(f32, f64)]) -> (f64, f64) {
    let xs: Vec<f64> = pts.iter().map(|(k, _)| ((*k as f64 / 3.6) / 100.0).powi(2)).collect();
    let n = xs.len() as f64;
    let (mx, my) = (xs.iter().sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
    let sxy: f64 = xs.iter().zip(pts).map(|(x, p)| (x - mx) * (p.1 - my)).sum();
    let sxx: f64 = xs.iter().map(|x| (x - mx) * (x - mx)).sum();
    let b = sxy / sxx.max(1e-12);
    (my - b * mx, b)
}

#[test]
#[ignore]
fn squatxc_rig() {
    let pkg = pkg_path();
    let mut bad = Vec::new();
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut fits = Vec::new();
        for old in [false, true] {
            let mut pts = Vec::new();
            let mut worst = 0.0f64;
            let mut n_rec = 0usize;
            for kmh in [100.0f32, 150.0, 200.0, 250.0] {
                let mut rc = new_rig(&p, &mut vfs);
                rc.hub_torque_old = old;
                let mut recs = Vec::new();
                let s = straight(&mut rc, kmh, &mut recs);
                // every corner's split against the game's, from the rig's own
                // hub, frame, contact and force
                for r in &recs {
                    let ax = r.k / 2;
                    // susp+0xa8: minus the car data's staticCamber, negated on
                    // the right (the game's odd suspensions; evoview's even k)
                    let sc = p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians() as f64;
                    let a = if r.k % 2 == 0 { sc } else { -sc };
                    let (gh, gc) = game_split(DMat3::from_cols(d3(r.rot.x_axis), d3(r.rot.y_axis), d3(r.rot.z_axis)), a, d3(r.hub), d3(r.at), d3(r.f_road), if old { 0 } else { 2 }, r.driven);
                    let gh = gh + (d3(r.at) - d3(r.hub)).cross(d3(r.f_load));
                    let scale = (d3(r.at - r.hub).length() * (d3(r.f_road).length() + d3(r.f_load).length())).max(1.0);
                    let e = ((d3(r.t_hub) - gh).length() + (d3(r.t_chassis) - gc).length()) / scale;
                    worst = worst.max(e);
                    n_rec += 1;
                }
                println!("SQUATXC {car} {} {kmh:.0} km/h: v {:.1} | rear over its wheel line {:.1} mm (front {:.1}), travel {:.1} mm | rear spring {:.0} N, bump stop {:.0} N per side, rear aero {:.0} N | rear Fx {:.0} N, |Fy| {:.0} N per tyre | moment on the chassis about the rear spin axes {:.0} N m",
                    if old { "old (all on the hub)" } else { "game (mode 2)" }, rc.speed() * 3.6, s.h_rear, s.h_front, s.travel_r, s.spring_r, s.stops_r, s.aero_r, s.fx_r, s.fy_r, s.mx_r);
                pts.push((kmh, s.h_rear));
            }
            let (a, b) = fit(&pts);
            println!("SQUATXC {car} {}: split vs the transcription worst {worst:.2e} over {n_rec} corner steps; rear over its wheel line {a:.1} {b:+.1} x (v / 100 m/s)^2 mm",
                if old { "old" } else { "game" });
            fits.push((a, b));
            // old: the game's mode-0 path (addForceAtPos at the contact)
            if worst > 1e-3 || n_rec == 0 {
                bad.push(format!("{car} old {old}: {worst:e} over {n_rec}"));
            }
        }
        if car == "ks_porsche_718_cayman_gt4_rs" {
            println!("SQUATXC {car}: game replay (Sept 4 Nurburgring, three streams, straights) 173.4 -18.6; evoview game split {:.1} {:+.1}, old {:.1} {:+.1}", fits[0].0, fits[0].1, fits[1].0, fits[1].1);
        }
    }
    assert!(bad.is_empty(), "the rig's split differs from the game's: {bad:?}");
}

fn fleet_all() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

/// the first message `want` under d[a..b]
fn msg(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut out = None;
    crate::proto::fields(d, a, b, |f, v| {
        if f == want && out.is_none() {
            out = v.range();
        }
    });
    out
}

/// a float field; absent = 0 (the proto3 default the game reads)
fn float(d: &[u8], a: usize, b: usize, want: u32) -> f64 {
    let mut out = 0.0;
    crate::proto::fields(d, a, b, |f, v| {
        if f == want {
            if let crate::proto::Val::F32(x) = v {
                out = x as f64;
            }
        }
    });
    out
}

/// The setup's front-left alignment f4 caster: CarSetupData f4 alignments
/// (entry 0 = suspension 0, front left) -> TyreAlignment f4; None when the
/// setup has no alignment (FUN_1424747c0 indexes the list by suspension).
pub(super) fn setup_caster(setup: &[u8]) -> Option<f64> {
    let r = msg(setup, 0, setup.len(), 4)?;
    Some(float(setup, r.0, r.1, 4))
}

/// The front top point the setup's caster moves, as the game loads it:
/// SuspensionGeometryData f2 / f8 (double wishbone, wishbone coilover) ->
/// f5 tyreTop, f3 / f9 (strut, strut multilink) -> f1 carStrut; x less f1
/// basic_data f6 rimOffset (every one of these layouts takes it). Returns
/// (layout, point).
pub(super) fn top_point(geo: &[u8]) -> Option<(u32, DVec3)> {
    let rim = msg(geo, 0, geo.len(), 1).map_or(0.0, |r| float(geo, r.0, r.1, 6));
    for (lay, f) in [(2, 5), (8, 5), (3, 1), (9, 1)] {
        if let Some(r) = msg(geo, 0, geo.len(), lay) {
            let q = msg(geo, r.0, r.1, f)?;
            let v = DVec3::new(float(geo, q.0, q.1, 1), float(geo, q.0, q.1, 2), float(geo, q.0, q.1, 3));
            return Some((lay, v - DVec3::X * rim));
        }
    }
    None
}

/// `cargo test --release squatxc_caster -- --ignored --nocapture`
#[test]
#[ignore]
fn squatxc_caster() {
    let (pkg, cars) = fleet_all();
    let on = crate::carphys::setup_caster_on();
    let (mut n, mut moved, mut worst) = (0, 0, 0.0f64);
    let mut bad = Vec::new();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let setup = (!p.setup_source.is_empty()).then(|| vfs.read(&p.setup_source));
        let caster = setup.as_deref().and_then(setup_caster);
        for ax in 0..2 {
            let Some(raw) = p.geo_raw[ax].clone() else { continue };
            let Some((lay, data)) = top_point(&raw) else { continue };
            let g = &p.geo[ax];
            let got = match lay {
                3 | 9 => g.strut_top,
                _ => g.up.map(|u| u.2),
            };
            let Some(got) = got.map(|v| v.as_dvec3()) else { continue };
            // the game: the front's z is the setup's caster; the rear's the data's
            let want = match (ax, caster, on) {
                (0, Some(c), true) => DVec3::new(data.x, data.y, c),
                _ => data,
            };
            let mut e = (got - want).length();
            // the strut's spring line starts at the same point
            if let (3 | 9, Some((top, _))) = (lay, g.coil_line.as_ref()) {
                e = e.max((top.as_dvec3() - want).length());
            }
            worst = worst.max(e);
            n += 1;
            if ax == 0 && (want.z - data.z).abs() > 5e-4 {
                moved += 1;
            }
            if ax == 0 || e > 1e-6 {
                println!("SQUATXC-CASTER {car} {} layout {lay}: data top z {:+.4} m, setup caster {}, evoview {:+.4} (want {:+.4}) | {}",
                    ["front", "rear"][ax], data.z, caster.map_or("-".into(), |c| format!("{c:+.4}")), got.z, want.z, p.setup_source);
            }
            if e > 1e-6 {
                bad.push(format!("{car} axle {ax}: {e:e}"));
            }
        }
    }
    println!("SQUATXC-CASTER: {n} axles, {moved} fronts moved by the setup's caster (EVOVIEW_SETUP_CASTER {}), worst |evoview - game| {worst:e} m", if on { "on" } else { "=0" });
    assert!(n > 0 && bad.is_empty(), "{bad:?}");
}
