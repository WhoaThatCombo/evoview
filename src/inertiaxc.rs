//! Numeric cross-check of every rigid body's mass, centre of mass and
//! inertia against the game's car builder (20261209, the 20260907 build
//! alike), transcribed here (test only).
//!
//! The game side, by function (each body is an ODE body; RigidBodyODE
//! vt+0x50 - 20260907 FUN_14250f0e0, 20261209 FUN_1427cf590 - is
//! dMassSetZero, dMassSetBoxTotal(m, x, y, z) (20260907 FUN_14252e180: the
//! solid box, m / 12 (y^2 + z^2, x^2 + z^2, x^2 + y^2)), dBodySetMass):
//!   - the chassis: two bodies at the chassis origin (the car ctor's flag
//!     Dec +0x8aba is always 1: "Using chassis torsion"), each a box of
//!     GeneralCarData f9 body_box_sizes (car+0x8f90 / Sept +0x9120, read
//!     as is by FUN_142228810) at its mass - the re-mass once a second
//!     (Dec FUN_14247ebd0, Sept FUN_14223b220): chassis = totalMass less the
//!     four hub bodies' masses (vt+0x98: the hub body's getMass; the
//!     axle's half its one body) + the ballast (0 here), main r / (r + 1)
//!     of it, r = -z_rear / z_front of the design points, the second the
//!     rest. (The builder, Dec FUN_14245f610 / Sept 0x14221e010, first sets
//!     each chassis body to the whole totalMass (car+0x4a8 / +0x4a0) and the
//!     fuel to 1 kg; the re-mass replaces that after the first second - not
//!     modelled by evoview, which starts re-massed.)
//!   - the fuel: a 0.5 m box of max(fuel L x kgPerLiter, 0.1) kg at the
//!     origin + tankPosition, welded to the main body;
//!   - the hubs, at the design points (x = +-track / 2, y = base_y, z =
//!     (1 - cg) x wb front, -cg x wb rear; FUN_1424123d0) with a box of
//!     (0.2, 0.6, 0.6) (the data's hub box is a vector BasicSuspensionData
//!     no longer carries - zero - so the ctors' fallback): double wishbone
//!     (FUN_14240fae0) and wishbone coilover (FUN_142432b10) hubMass (20
//!     when <= 0); strut (FUN_142419fd0) and strut multilink
//!     (FUN_142421550) 0.8 of it; trailing arm (FUN_142428b90) 0.75; the
//!     old multilink (FUN_142420410) and new multilink (FUN_1424308f0) the
//!     data's hubMass (no 20 fallback); the axle (FUN_142425930) ONE body of
//!     AxleSuspensionData f5 hubMass at (0, base_y rear, -cg x wb), a box of
//!     (2 x half track, 0.2, 0.5) (Dec 0x1426b69a3 the same);
//!   - the corner bodies: the strut body (0.2 hubMass, a box of (0.05, 0.5,
//!     0.2), its y along the strut, 0.1 m below the top mount: FUN_14241cbe0
//!     with susp+0x538 = 0.2), the trailing arm (0.25 hubMass, (0.2, 0.6,
//!     0.6) at the wheel). The chassis' mass keeps them (vt+0x98 gives only
//!     the hub body), so the game's car weighs totalMass + its corner
//!     bodies.
//!
//! What is checked, every car at its starting fuel, both integrators:
//!   - on the rods (rigwish): each ODE body's mass, place and full inertia
//!     tensor against the game's, and the whole car's (all bodies rigid)
//!     about its centre of mass;
//!   - off them (the explicit integrator: one body plus hub sliders): the
//!     body's mass and centre of mass against the game's chassis + fuel +
//!     corner bodies, its tensor against theirs plus the hubs as it carries
//!     them (held in the body's x and z, free on its up: rigcar
//!     hub_tensor), and the car's yaw against the game's whole car.
//! Printed per car: the game's whole-car yaw / pitch / roll inertia and
//! evoview's.
//!
//! `cargo test --release inertiaxc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::RigCar;
use crate::carphys::{Layout, SuspKind};
use crate::proto::fields;
use glam::{DMat3, DVec3, Mat3, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn getf(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut v = None;
    fields(d, a, b, |f, x| {
        if f == want {
            v = Some(x.f32());
        }
    });
    v
}

fn sub1(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut out = None;
    fields(d, a, b, |f, x| {
        if f == want && out.is_none() {
            out = x.range();
        }
    });
    out
}

fn vec3(d: &[u8], r: Option<(usize, usize)>) -> Vec3 {
    r.map_or(Vec3::ZERO, |(a, b)| Vec3::new(getf(d, a, b, 1).unwrap_or(0.0), getf(d, a, b, 2).unwrap_or(0.0), getf(d, a, b, 3).unwrap_or(0.0)))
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

/// The car's raw GeneralCarData / SuspensionsData the game reads here.
pub(super) struct Raw {
    pub total_mass: f32,
    pub kpl: f32,
    pub tank: Vec3,
    pub body_box: Vec3,
    pub wb: f32,
    pub cg: f32,
}

pub(super) fn raw(vfs: &mut crate::load::Vfs) -> Option<Raw> {
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    let (ga, gb) = sub1(&d, 0, d.len(), 1)?;
    let (sa, sb) = sub1(&d, 0, d.len(), 2)?;
    Some(Raw {
        total_mass: getf(&d, ga, gb, 1)?,
        kpl: getf(&d, ga, gb, 8).unwrap_or(0.0),
        tank: vec3(&d, sub1(&d, ga, gb, 4)),
        body_box: vec3(&d, sub1(&d, ga, gb, 9)),
        wb: getf(&d, sa, sb, 2).unwrap_or(0.0),
        cg: getf(&d, sa, sb, 3).unwrap_or(0.0),
    })
}

// ------------------------------------------------------------ the game

/// A body: (role, mass, centre from the chassis origin, inertia about the
/// centre, chassis frame)
pub(super) type Body = (String, f64, DVec3, DMat3);

pub(super) fn box_i(m: f64, s: DVec3) -> DMat3 {
    DMat3::from_diagonal(DVec3::new(s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y) * (m / 12.0))
}

/// the parallel-axis term of a point mass at d from the reference
pub(super) fn pa(m: f64, d: DVec3) -> DMat3 {
    (DMat3::IDENTITY * d.length_squared() - DMat3::from_cols(d * d.x, d * d.y, d * d.z)) * m
}

/// The hub body's mass (the ctor's setMassBox) and the corner body's (the
/// strut body, the trailing arm) for one suspension.
pub(super) fn game_hub(g: &crate::carphys::Geometry) -> (f64, f64) {
    let h = g.hub_mass as f64;
    let h20 = if g.hub_mass > 0.0 { h } else { 20.0 };
    match (g.kind, g.layout.as_deref()) {
        (SuspKind::Axle, Some(Layout::Axle { mass, .. })) => (0.5 * *mass as f64, 0.0),
        (SuspKind::Strut, _) => (0.8 * h20, 0.2 * h20),
        (SuspKind::TrailingArm, _) => (0.75 * h20, 0.25 * h20),
        // the old and new multilinks: the data's hubMass, no fallback
        (SuspKind::MultiLink, _) => (h, 0.0),
        _ => (h20, 0.0),
    }
}

/// FUN_142460d60: the chassis mass, in the game's precision
fn game_chassis(total: f32, hubs: [f64; 4]) -> f32 {
    let mut s = 0.0f32;
    for h in hubs {
        s = (h + s as f64) as f32;
    }
    total - s
}

/// The strut body (FUN_14241cbe0): its centre 0.1 m down the strut from
/// the top mount, its y along the strut. `slider`: (carStrut, tyreStrut)
/// from the hub as the data has them; the data's x mirrored for a hub at
/// x > 0 (the game's ctors flip the points' x when the design point's
/// x > 0).
pub(super) fn game_strut_body(m: f64, hub: DVec3, slider: (Vec3, Vec3)) -> (DVec3, DMat3) {
    let mir = |q: Vec3| {
        let q = q.as_dvec3();
        if hub.x > 0.0 { DVec3::new(-q.x, q.y, q.z) } else { q }
    };
    let (top, bot) = (hub + mir(slider.0), hub + mir(slider.1));
    let u = (bot - top).normalize();
    let ex = (DVec3::X - u * u.x).normalize();
    let r = DMat3::from_cols(ex, u, ex.cross(u));
    (top + u * 0.1, r * box_i(m, DVec3::new(0.05, 0.5, 0.2)) * r.transpose())
}

/// The hub's design point (FUN_1424123d0) from the chassis origin.
pub(super) fn design_point(p: &crate::carphys::Physics, g: &Raw, k: usize) -> DVec3 {
    let ax = k / 2;
    let x = if k % 2 == 0 { -0.5 } else { 0.5 } * p.track[ax].max(1.2) as f64;
    let z = if ax == 0 { (1.0 - g.cg as f64) * g.wb as f64 } else { -(g.cg as f64) * g.wb as f64 };
    DVec3::new(x, p.base_y[ax] as f64, z)
}

/// The strut's (carStrut, tyreStrut) as evoview reads them.
pub(super) fn slider(g: &crate::carphys::Geometry) -> Option<(Vec3, Vec3)> {
    match g.kin.as_deref() {
        Some(crate::suspkin::Def::Rods(l)) => l.slider,
        _ => None,
    }
}

/// Every body the game builds for the car, `fuel` litres in the tank.
pub(super) fn game_bodies(p: &crate::carphys::Physics, g: &Raw, fuel: f32) -> Vec<Body> {
    let hub = [game_hub(&p.geo[0]), game_hub(&p.geo[1])];
    let m_ch = game_chassis(g.total_mass, [hub[0].0, hub[0].0, hub[1].0, hub[1].0]);
    let zf = (1.0 - g.cg as f64) * g.wb as f64;
    let zr = -(g.wb as f64) * g.cg as f64;
    let r = (-zr) as f32 / zf as f32;
    let main = (r / (r + 1.0)) * m_ch;
    let bx = g.body_box.as_dvec3();
    let tank = ((fuel * g.kpl).max(0.1f32)) as f64;
    let mut v: Vec<Body> = vec![
        ("main".into(), main as f64, DVec3::ZERO, box_i(main as f64, bx)),
        ("second".into(), (m_ch - main) as f64, DVec3::ZERO, box_i((m_ch - main) as f64, bx)),
        ("fuel".into(), tank, g.tank.as_dvec3(), box_i(tank, DVec3::splat(0.5))),
    ];
    for k in 0..4 {
        let ax = k / 2;
        let at = design_point(p, g, k);
        match (p.geo[ax].kind, p.geo[ax].layout.as_deref()) {
            (SuspKind::Axle, Some(Layout::Axle { .. })) => {
                if k == 2 {
                    let c = 0.5 * (at + design_point(p, g, 3));
                    let track = p.track[1].max(1.2) as f64;
                    v.push(("axle".into(), 2.0 * hub[1].0, c, box_i(2.0 * hub[1].0, DVec3::new(track, 0.2, 0.5))));
                }
            }
            _ => v.push((format!("hub {k}"), hub[ax].0, at, box_i(hub[ax].0, DVec3::new(0.2, 0.6, 0.6)))),
        }
        let m = hub[ax].1;
        match p.geo[ax].kind {
            SuspKind::Strut if m > 0.0 => {
                let (c, i) = slider(&p.geo[ax]).map_or((at, DMat3::ZERO), |s| game_strut_body(m, at, s));
                v.push((format!("strut {k}"), m, c, i));
            }
            SuspKind::TrailingArm if m > 0.0 => v.push((format!("arm {k}"), m, at, box_i(m, DVec3::new(0.2, 0.6, 0.6)))),
            _ => {}
        }
    }
    v
}

/// (mass, centre, inertia about it) of bodies taken rigid together
pub(super) fn composite<'a>(parts: impl Iterator<Item = &'a Body> + Clone) -> (f64, DVec3, DMat3) {
    let m: f64 = parts.clone().map(|p| p.1).sum();
    let c = parts.clone().map(|p| p.2 * p.1).sum::<DVec3>() / m;
    let i = parts.fold(DMat3::ZERO, |a, p| a + p.3 + pa(p.1, p.2 - c));
    (m, c, i)
}

/// The hubs' share as the explicit integrator carries them (rigcar
/// hub_tensor): held in the body's x and z, free along its up; own box
/// in full. About `c`.
fn held(m: f64, at: DVec3, own: DMat3, c: DVec3) -> DMat3 {
    let r = at - c;
    own + DMat3::from_cols(DVec3::new(r.y * r.y, -r.x * r.y, 0.0), DVec3::new(-r.x * r.y, r.x * r.x + r.z * r.z, -r.y * r.z), DVec3::new(0.0, -r.y * r.z, r.y * r.y)) * m
}

fn rel(a: DMat3, b: DMat3) -> f64 {
    let s = b.x_axis.x.abs().max(b.y_axis.y.abs()).max(b.z_axis.z.abs()).max(1e-3);
    let d = a - b;
    [d.x_axis, d.y_axis, d.z_axis].iter().map(|c| c.abs().max_element()).fold(0.0, f64::max) / s
}

fn diag(i: DMat3) -> DVec3 {
    DVec3::new(i.x_axis.x, i.y_axis.y, i.z_axis.z)
}

fn m3(i: Mat3) -> DMat3 {
    DMat3::from_cols(i.x_axis.as_dvec3(), i.y_axis.as_dvec3(), i.z_axis.as_dvec3())
}

// ------------------------------------------------------------ the check

/// Every car: the rig's bodies against the game's.
#[test]
#[ignore]
fn inertiaxc_bodies() {
    let (pkg, cars) = fleet();
    let (mut n, mut bad) = (0, Vec::new());
    let mut yaw_gap = Vec::new();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(g) = raw(&mut vfs) else { continue };
        n += 1;
        let mut diffs: Vec<String> = Vec::new();
        if (p.body_box - g.body_box).length() > 1e-6 || (p.mass_dry - g.total_mass).abs() > 1e-3 {
            diffs.push(format!("data: box {:?} mass {} for {:?} {}", p.body_box, p.mass_dry, g.body_box, g.total_mass));
        }
        let mut rc = new_rig(&p);
        rc.place(Vec3::ZERO, 0.0);
        let fuel = rc.fuel_l;
        rc.set_fuel_now(fuel);
        let gb = game_bodies(&p, &g, fuel);
        let (gm, gc, gi) = composite(gb.iter());
        let rods = rc.links.is_some();
        let line;
        if rods {
            let l = rc.links.as_ref().unwrap();
            let bodies = l.bodies_test();
            let (_, _, p0, _) = &bodies[0];
            let r = rc.rot().as_dmat3();
            // into the chassis frame, from the main body (the origin)
            let ev: Vec<Body> = bodies.iter().map(|(nm, m, at, i)| (nm.clone(), *m, r.transpose() * (*at - *p0), r.transpose() * *i * r)).collect();
            // the game's two chassis bodies are one when evoview's
            // stiffness is 0 (a fixed joint in the game: one rigid body)
            let one = !ev.iter().any(|b| b.0 == "second");
            // the hubs (and arms, axle) stand at rest x_static off their
            // design points after place() - the springs, not the mass
            // setup: their height is compared to 120 mm (the 296 GT3
            // droops 89), the game's whole car taken with them where
            // evoview's are
            let hung = |n: &str| n.starts_with("hub") || n.starts_with("arm") || n == "axle";
            let mut droop = 0.0f64;
            let design = gb.clone();
            let gb: Vec<Body> = gb.iter().map(|x| {
                let mut x = x.clone();
                if let Some(b) = ev.iter().find(|b| b.0 == x.0 && hung(&b.0)) {
                    droop = droop.max((b.2.y - x.2.y).abs());
                    x.2.y = b.2.y;
                }
                // a strut body rides its hub: on the line from the top
                // mount to the hub's tyreStrut where the hub stands at rest
                // (the rods rig, EVOVIEW_RODS_ALL)
                if let Some(k) = x.0.strip_prefix("strut ") {
                    let hub = format!("hub {k}");
                    if let (Some(h), Some(b)) = (design.iter().find(|d| d.0 == hub), ev.iter().find(|b| b.0 == hub)) {
                        let ax = k.parse::<usize>().unwrap_or(0) / 2;
                        if let Some(sl) = slider(&p.geo[ax]) {
                            // the top mount stays on the chassis, the hub's
                            // tyreStrut moves with the hub
                            let dy = b.2.y - h.2.y;
                            let (top, bot) = (sl.0, sl.1 + glam::Vec3::Y * dy as f32);
                            let (c, i) = game_strut_body(x.1, h.2, (top, bot));
                            x.2 = c;
                            x.3 = i;
                        }
                    }
                }
                x
            }).collect();
            if droop > 0.12 {
                diffs.push(format!("a hub {:.1} mm off its design height", droop * 1e3));
            }
            let (gm, gc, gi) = composite(gb.iter());
            for b in &ev {
                let want: Vec<&Body> = if one && b.0 == "main" { gb.iter().filter(|x| x.0 == "main" || x.0 == "second").collect() } else { gb.iter().filter(|x| x.0 == b.0).collect() };
                if want.is_empty() {
                    diffs.push(format!("{} {:.2} kg: no such body in the game", b.0, b.1));
                    continue;
                }
                let (wm, wc, wi) = composite(want.into_iter());
                if (b.1 - wm).abs() > 0.02 || (b.2 - wc).length() > 5e-4 || rel(b.3, wi) > 2e-3 {
                    diffs.push(format!("{}: {:.2} kg at {:+.4?} I {:.2?} for {wm:.2} at {wc:+.4?} I {:.2?}", b.0, b.1, b.2, diag(b.3), diag(wi)));
                }
            }
            for x in &gb {
                let base = x.0.split(' ').next().unwrap();
                if !ev.iter().any(|b| b.0 == x.0 || (one && x.0 == "second")) && base != "strut" {
                    diffs.push(format!("game body {} {:.2} kg missing", x.0, x.1));
                }
            }
            let (em, ec, ei) = composite(ev.iter());
            if (em - gm).abs() > 0.05 || (ec - gc).length() > 5e-4 || rel(ei, gi) > 2e-3 {
                diffs.push(format!("whole car {em:.2} kg at {ec:+.4?} I {:.1?} for {gm:.2} at {gc:+.4?} I {:.1?}", diag(ei), diag(gi)));
            }
            line = format!("rods {} bodies, hubs at rest {:.1} mm off design | whole car {gm:.1} kg yaw / pitch / roll {:.0} / {:.0} / {:.0} kg m^2, evoview {:.0} / {:.0} / {:.0}", ev.len(), droop * 1e3, gi.y_axis.y, gi.x_axis.x, gi.z_axis.z, ei.y_axis.y, ei.x_axis.x, ei.z_axis.z);
            yaw_gap.push((ei.y_axis.y / gi.y_axis.y - 1.0, car.clone()));
        } else {
            // the explicit integrator's one body: chassis + fuel + corner
            // bodies; its hubs held across up
            let body: Vec<&Body> = gb.iter().filter(|x| !(x.0.starts_with("hub") || x.0 == "axle")).collect();
            let (bm, bc, bi) = composite(body.iter().copied());
            let hubs_held = gb.iter().filter(|x| x.0.starts_with("hub") || x.0 == "axle").fold(DMat3::ZERO, |a, h| a + held(h.1, h.2, h.3, bc));
            let want = bi + hubs_held;
            let (cm, _) = rc.chassis_cm();
            let ei = m3(rc.i_full);
            if ((rc.mass as f64) - bm).abs() > 0.02 {
                diffs.push(format!("body {:.2} kg for {bm:.2}", rc.mass));
            }
            if (cm.as_dvec3() - bc).length() > 5e-4 {
                diffs.push(format!("centre of mass {:+.1?} mm for {:+.1?}", cm.as_dvec3() * 1e3, bc * 1e3));
            }
            if rel(ei, want) > 2e-3 {
                diffs.push(format!("tensor {:.1?} (products {:.1} {:.1} {:.1}) for {:.1?} (products {:.1} {:.1} {:.1})", diag(ei), ei.y_axis.z, ei.x_axis.z, ei.x_axis.y, diag(want), want.y_axis.z, want.x_axis.z, want.x_axis.y));
            }
            // the hubs as the rig carries them (m_unsprung at the design
            // points) against the game's hub bodies
            let mu: f64 = 2.0 * (rc.m_unsprung[0] + rc.m_unsprung[1]) as f64;
            let gh: f64 = gb.iter().filter(|x| x.0.starts_with("hub") || x.0 == "axle").map(|x| x.1).sum();
            if (mu - gh).abs() > 0.02 {
                diffs.push(format!("hubs {mu:.2} kg for {gh:.2}"));
            }
            // the car's yaw: the body's (hubs held) about its centre against
            // the game's whole car about its own
            let gap = ei.y_axis.y / gi.y_axis.y - 1.0;
            if gap.abs() > 5e-3 {
                diffs.push(format!("yaw {:.1} for the whole car's {:.1} ({:+.2} %)", ei.y_axis.y, gi.y_axis.y, gap * 100.0));
            }
            yaw_gap.push((gap, car.clone()));
            line = format!("explicit | whole car {gm:.1} kg yaw / pitch / roll {:.0} / {:.0} / {:.0} kg m^2, evoview's body (hubs held) {:.0} / {:.0} / {:.0}, products {:.1} {:.1} {:.1}", gi.y_axis.y, gi.x_axis.x, gi.z_axis.z, ei.y_axis.y, ei.x_axis.x, ei.z_axis.z, ei.y_axis.z, ei.x_axis.z, ei.x_axis.y);
        }
        println!("INERTIAXC {car}: {line} | {}", if diffs.is_empty() { "ok".to_string() } else { diffs.join("; ") });
        if !diffs.is_empty() {
            bad.push(car.clone());
        }
    }
    yaw_gap.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    if let (Some(lo), Some(hi)) = (yaw_gap.first(), yaw_gap.last()) {
        println!("INERTIAXC yaw against the game's whole car: {:+.2} % ({}) .. {:+.2} % ({})", lo.0 * 100.0, lo.1, hi.0 * 100.0, hi.1);
    }
    println!("INERTIAXC: {n} cars, {} with differences {bad:?}", bad.len());
    assert!(n > 0 && bad.is_empty(), "the bodies differ on {bad:?}");
}
