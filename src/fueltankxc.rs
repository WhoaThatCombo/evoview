//! Numeric cross-check of the fuel tank's once-a-second re-mass against
//! the game's 20261209 code, transcribed here (test only).
//!
//! The game side, by function:
//!   - the builder (Sept 0x14221e010, Dec FUN_14245f610) makes the fuel a
//!     body of its own (Dec car+0x358, Sept +0x370) at the chassis origin +
//!     GeneralCarData f4 tankPosition, welded to the main chassis body
//!     (Dec +0x348) with a fixed joint; the chassis bodies sit at the
//!     chassis origin (the second one, Dec +0x350, too);
//!   - once a second (Dec FUN_14247ebd0, Sept FUN_14223b220: the session
//!     clock car+0x398 -> +0x80, ms, more than 1000 past car+0x8fe0):
//!       chassis = FUN_142460d60: (float)totalMass (car+0x4a8) less the
//!       four suspensions' hub bodies (vt+0x98, summed in double through a
//!       float), + car+0x9088 (the server's ballast; 0 here);
//!       main = r / (r + 1) x chassis, r = (float)(-z_rear) / (float)z_front
//!       of suspension 0 / 2's design points, the second the rest, each a
//!       box of body_box_sizes (vt+0x50 with car+0x8f90 / 98 / a0);
//!       fuel = max((float)fuel (car+0x8fc0, double) x kgPerLiter
//!       (car+0x9134), 0.1f) on a 0.5 m box (DAT_1434916f8);
//!   - the design points (Sept FUN_1424123d0): front z = (1 - cg) x wb,
//!     rear z = -cg x wb from the chassis origin.
//!
//! What is checked, every car at a full, half and empty tank (GeneralCarData
//! f6 maxFuel, maxFuel / 2, 0), the tank set through the rig's re-mass:
//! the bodies' masses, the chassis' centre of mass from its origin, its
//! inertia (off the rods, where evoview folds the tank into one body: the
//! composite less each side's own chassis box), and the static load split
//! on a flat ground against the masses at their places (the chassis at its
//! origin, the tank at tankPosition, the hub and corner bodies at the hubs).
//!
//! `cargo test --release fueltankxc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::{RigCar, DT};
use crate::carphys::{Layout, SuspKind};
use crate::proto::fields;
use crate::trackdrive::{Controls, Ground};
use glam::{DMat3, DVec3, Vec3};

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
struct Raw {
    total_mass: f32,
    max_fuel: f32,
    kpl: f32,
    tank: Vec3,
    body_box: Vec3,
    wb: f32,
    cg: f32,
}

fn raw(vfs: &mut crate::load::Vfs) -> Option<Raw> {
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    let (ga, gb) = sub1(&d, 0, d.len(), 1)?;
    let (sa, sb) = sub1(&d, 0, d.len(), 2)?;
    Some(Raw {
        total_mass: getf(&d, ga, gb, 1)?,
        max_fuel: getf(&d, ga, gb, 6).unwrap_or(0.0),
        kpl: getf(&d, ga, gb, 8).unwrap_or(0.0),
        tank: vec3(&d, sub1(&d, ga, gb, 4)),
        body_box: vec3(&d, sub1(&d, ga, gb, 9)),
        wb: getf(&d, sa, sb, 2).unwrap_or(0.0),
        cg: getf(&d, sa, sb, 3).unwrap_or(0.0),
    })
}

// ------------------------------------------------------------ the game

/// A suspension's hub body mass (its vt+0x98): double wishbone / new
/// multilink all of hubMass, strut / strut multilink 0.8, trailing arm
/// 0.75, the axle half of AxleSuspensionData's mass (hubMass 20 when the
/// data has none); and the extra body the chassis carries at the corner
/// (the strut body 0.2, the trailing arm 0.25).
fn game_hub(g: &crate::carphys::Geometry) -> (f64, f64) {
    let h = if g.hub_mass > 0.0 { g.hub_mass } else { 20.0 } as f64;
    match (g.kind, g.layout.as_deref()) {
        (SuspKind::Axle, Some(Layout::Axle { mass, .. })) if *mass > 0.0 => (0.5 * *mass as f64, 0.0),
        (SuspKind::Strut, _) => (0.8 * h, 0.2 * h),
        (SuspKind::TrailingArm, _) => (0.75 * h, 0.25 * h),
        _ => (h, 0.0),
    }
}

/// FUN_142460d60: the chassis mass, in the game's precision (each hub's
/// double added to the float running sum)
fn game_chassis(total: f32, hubs: [f64; 4], ballast: f32) -> f32 {
    let mut s = 0.0f32;
    for h in hubs {
        s = (h + s as f64) as f32;
    }
    (total - s) + ballast
}

/// FUN_14247ebd0: (main, second, fuel) masses. `fuel` is the car's double
/// fuel litres.
fn game_remass(chassis: f32, wb: f32, cg: f32, fuel: f64, kpl: f32) -> (f64, f64, f32) {
    let zf = (1.0 - cg as f64) * wb as f64;
    let zr = -(wb as f64) * cg as f64;
    let r = (-zr) as f32 / zf as f32;
    let main = (r / (r + 1.0)) * chassis;
    let tank = ((fuel as f32) * kpl).max(0.1f32);
    (main as f64, (chassis - main) as f64, tank)
}

fn box_i(m: f64, s: DVec3) -> DMat3 {
    DMat3::from_diagonal(DVec3::new(s.y * s.y + s.z * s.z, s.x * s.x + s.z * s.z, s.x * s.x + s.y * s.y) * (m / 12.0))
}

/// the parallel-axis term of a point mass at d from the reference
fn pa(m: f64, d: DVec3) -> DMat3 {
    (DMat3::IDENTITY * d.length_squared() - DMat3::from_cols(d * d.x, d * d.y, d * d.z)) * m
}

/// The chassis as the game's bodies make it: (mass, centre of mass from
/// the chassis origin, inertia about it less the chassis box's own; the
/// full tensor) from point masses `parts` (mass, place, own inertia).
fn composite(parts: &[(f64, DVec3, DMat3)]) -> (f64, DVec3, DMat3) {
    let m: f64 = parts.iter().map(|p| p.0).sum();
    let c = parts.iter().map(|p| p.1 * p.0).sum::<DVec3>() / m;
    let i = parts.iter().fold(DMat3::ZERO, |a, p| a + p.2 + pa(p.0, p.1 - c));
    (m, c, i)
}

/// The game's corner bodies (the strut bodies, the trailing arms) from the
/// chassis origin: (mass, centre, own inertia). EVOVIEW_STRUT_BODY_AT_HUB=1
/// (the rig's old places): at the hub design points, no own box.
fn corner_bodies(p: &crate::carphys::Physics, g: &Raw) -> Vec<(f64, DVec3, DMat3)> {
    let gr = super::inertiaxc::Raw { total_mass: g.total_mass, kpl: g.kpl, tank: g.tank, body_box: g.body_box, wb: g.wb, cg: g.cg };
    (0..4).filter_map(|k| {
        let ax = k / 2;
        let m = game_hub(&p.geo[ax]).1;
        let at = super::inertiaxc::design_point(p, &gr, k);
        if m <= 0.0 {
            return None;
        }
        if super::strut_body_at_hub() {
            return Some((m, at, DMat3::ZERO));
        }
        Some(match (p.geo[ax].kind, super::inertiaxc::slider(&p.geo[ax])) {
            (SuspKind::Strut, Some(s)) => {
                let (c, i) = super::inertiaxc::game_strut_body(m, at, s);
                (m, c, i)
            }
            (SuspKind::Strut, None) => (m, at, DMat3::ZERO),
            _ => (m, at, box_i(m, DVec3::new(0.2, 0.6, 0.6))),
        })
    }).collect()
}

// ------------------------------------------------------------ the check

/// A flat ground of 0.25 m triangles over 24 x 24 m around the origin.
fn flat() -> Ground {
    let (n, s) = (96usize, 0.25f32);
    let mut c = crate::track::Collision { surfaces: vec!["xc_asphalt".into()], ..Default::default() };
    let o = -(n as f32) * s * 0.5;
    for j in 0..=n {
        for i in 0..=n {
            c.verts.push([o + i as f32 * s, 0.0, o + j as f32 * s]);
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

/// The static load split at rest on a flat ground: (the sim's front share
/// of the tyre loads, the data's: the masses at their places against the
/// contacts), %.
fn static_split(p: &crate::carphys::Physics, g: &Raw, fuel: f32, m_ch: f64, hub: [(f64, f64); 2]) -> (f64, f64, f32) {
    let ground = flat();
    let mut rc = new_rig(p);
    rc.auto_box = false;
    rc.set_fuel_now(fuel);
    rc.place(Vec3::ZERO, 0.0);
    let mut acc = 0.0;
    // (EVOVIEW_XC_BRAKE=1: brakes held; off by default - a held brake
    // locks the settle's tyre forces in, whose pitch moment moves load)
    let brake = if crate::envc::var_os("EVOVIEW_XC_BRAKE").is_some() { 1.0 } else { 0.0 };
    let ctl = Controls { brake, ..Default::default() };
    for _ in 0..((crate::envc::var("EVOVIEW_XC_SETTLE").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(3.0) / DT) as usize) {
        rc.step(&ctl, DT, &ground, &mut acc);
    }
    let r = rc.rot();
    let fw = Vec3::new((r * Vec3::Z).x, 0.0, (r * Vec3::Z).z).normalize().as_dvec3();
    let at = |v: Vec3| v.as_dvec3().dot(fw);
    let fz: Vec<f64> = rc.c.iter().map(|c| c.fz as f64).collect();
    let w: f64 = fz.iter().sum();
    let act = (fz[0] + fz[1]) / w;
    let ct: Vec<f64> = rc.c.iter().map(|c| c.contact.map_or(at(c.hub), at)).collect();
    let (zf, zr) = (0.5 * (ct[0] + ct[1]), 0.5 * (ct[2] + ct[3]));
    // the game's masses at their places now
    let origin = rc.cg + r * rc.origin_off;
    let kg = (fuel * g.kpl).max(0.1) as f64;
    let mut mm = vec![(m_ch, at(origin)), (kg, at(origin + r * g.tank))];
    for (k, c) in rc.c.iter().enumerate() {
        mm.push((hub[k / 2].0, at(c.hub)));
    }
    // the corner bodies at their places on the chassis (the strut body
    // below its top mount, the arm at the wheel)
    for c in corner_bodies(p, g) {
        mm.push((c.0, at(origin + r * c.1.as_vec3())));
    }
    let m: f64 = mm.iter().map(|x| x.0).sum();
    let zc = mm.iter().map(|x| x.0 * x.1).sum::<f64>() / m;
    let dat = (zc - zr) / (zf - zr);
    // the chassis' centre of mass from its origin, along the car
    let (cm, _) = rc.chassis_cm();
    (act * 100.0, dat * 100.0, cm.z)
}

/// Every car at a full, half and empty tank: the game's re-mass against
/// the rig's.
#[test]
#[ignore]
fn fueltankxc_remass() {
    let (pkg, cars) = fleet();
    let (mut n, mut bad) = (0, Vec::new());
    let mut worst_split = (0.0f64, String::new());
    let mut worst_dsplit = (0.0f64, String::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(g) = raw(&mut vfs) else { continue };
        n += 1;
        let mut diffs: Vec<String> = Vec::new();
        // the data the rig reads is the game's
        if (p.tank - g.tank).length() > 1e-6 || (p.kg_per_l - g.kpl).abs() > 1e-6 || (p.mass_dry - g.total_mass).abs() > 1e-3 {
            diffs.push(format!("data: tank {:?} kpl {} mass {} for {:?} {} {}", p.tank, p.kg_per_l, p.mass_dry, g.tank, g.kpl, g.total_mass));
        }
        let hub = [game_hub(&p.geo[0]), game_hub(&p.geo[1])];
        let m_ch = game_chassis(g.total_mass, [hub[0].0, hub[0].0, hub[1].0, hub[1].0], 0.0);
        let mut rc = new_rig(&p);
        rc.place(Vec3::ZERO, 0.0);
        let rods = rc.links.is_some();
        if rc.fuel_tank.is_none() {
            diffs.push("no live tank".into());
        }
        // the corner bodies the explicit integrator folds into its body,
        // at the hubs' design points from the chassis origin
        // (the strut bodies 0.1 m below their top mounts, the trailing arms
        // at the wheels, each with its own box: inertiaxc's transcription)
        let corner: Vec<(f64, DVec3, DMat3)> = if rods {
            Vec::new()
        } else {
            corner_bodies(&p, &g)
        };
        let mut line = Vec::new();
        let mut splits = Vec::new();
        for (name, lv) in [("full", g.max_fuel), ("half", 0.5 * g.max_fuel), ("empty", 0.0)] {
            rc.set_fuel_now(lv);
            let (gm, gs, gf) = game_remass(m_ch, g.wb, g.cg, lv as f64, g.kpl);
            let tank = g.tank.as_dvec3();
            // the game's chassis: its box at the origin, the tank, (off
            // the rods) the corner bodies evoview folds in
            let mut parts = vec![(gm + gs, DVec3::ZERO, box_i(gm + gs, g.body_box.as_dvec3())), (gf as f64, tank, box_i(gf as f64, DVec3::splat(0.5)))];
            parts.extend(corner.iter().copied());
            let (m, c, i) = composite(&parts);
            let i_rest = i - box_i(gm + gs, g.body_box.as_dvec3());
            let (cm, cm_m) = rc.chassis_cm();
            if rods {
                let l = rc.links.as_ref().unwrap();
                let (fm, fat) = l.fuel_body().unwrap_or((f32::NAN, Vec3::NAN));
                if (fm - gf).abs() > 1e-4 || (fat - g.tank).length() > 1e-5 {
                    diffs.push(format!("{name}: fuel body {fm:.3} kg at {fat:?} for {gf:.3} at {:?}", g.tank));
                }
                // the chassis bodies: the game's main + second (evoview's
                // one rigid body when the stiffness is 0)
                let ch: f32 = match l.torsion_bodies() {
                    Some([a, b]) => a.0 + b.0,
                    None => cm_m - fm,
                };
                if ((ch as f64) - (gm + gs)).abs() > 0.02 {
                    diffs.push(format!("{name}: chassis bodies {ch:.2} kg for {:.2}", gm + gs));
                }
            } else {
                if ((rc.mass as f64) - m).abs() > 0.02 {
                    diffs.push(format!("{name}: body {:.2} kg for {m:.2}", rc.mass));
                }
                let ft = rc.fuel_tank.unwrap();
                let ie = (ft.composite(ft.kg).1 - ft.i_box).as_dvec3();
                let ig = DVec3::new(i_rest.x_axis.x, i_rest.y_axis.y, i_rest.z_axis.z);
                let e = (ie - ig).abs().max_element() / ig.abs().max_element().max(1.0);
                if e > 2e-3 {
                    diffs.push(format!("{name}: inertia less the box {ie:.1} for {ig:.1}"));
                }
                // (the products of inertia evoview leaves out)
                let prod = i.y_axis.z.abs().max(i.x_axis.z.abs()).max(i.x_axis.y.abs());
                if name == "full" {
                    line.push(format!("max product {prod:.1} kg m^2 ({:.2} % of Iyy)", 100.0 * prod / i.y_axis.y));
                }
            }
            if (cm.as_dvec3() - c).length() > 5e-5 {
                diffs.push(format!("{name}: centre of mass {:+.2} {:+.2} {:+.2} mm for {:+.2} {:+.2} {:+.2}", cm.x * 1e3, cm.y * 1e3, cm.z * 1e3, c.x * 1e3, c.y * 1e3, c.z * 1e3));
            }
            line.push(format!("{name} {lv:.0} L {gf:.1} kg: cg {:+.1} {:+.1} {:+.1} mm", c.x * 1e3, c.y * 1e3, c.z * 1e3));
            let (act, dat, cz) = static_split(&p, &g, lv, m_ch as f64, hub);
            splits.push((act, dat));
            let e = (act - dat).abs();
            if e > worst_split.0 {
                worst_split = (e, format!("{car} {name}: {act:.2} % front for {dat:.2}"));
            }
            if e > 0.5 {
                diffs.push(format!("{name}: front {act:.2} % for {dat:.2}"));
            }
            line.push(format!("front {act:.2} % (data {dat:.2}), at rest cg z {:+.1} mm", cz * 1e3));
        }
        // full -> empty: the split's change against the data's
        let (da, dd) = (splits[0].0 - splits[2].0, splits[0].1 - splits[2].1);
        if (da - dd).abs() > worst_dsplit.0 {
            worst_dsplit = ((da - dd).abs(), format!("{car}: full -> empty {da:+.3} pp for {dd:+.3}"));
        }
        // (the rods' settle holds 0.1-0.2 pp of tyre preload that moves with
        // the settle's length - R8 GT4 41.47 % at 3 s, 41.73 at 6 s - so
        // the change is held to 0.25 pp, the split to 0.5)
        if (da - dd).abs() > 0.25 {
            diffs.push(format!("full -> empty front {da:+.3} pp for {dd:+.3}"));
        }
        println!("FUELTANKXC {car} ({}): {} | {}", if rods { "rods" } else { "explicit" }, line.join("; "), if diffs.is_empty() { "ok".to_string() } else { diffs.join("; ") });
        if !diffs.is_empty() {
            bad.push(car.clone());
        }
    }
    println!("FUELTANKXC worst static split {:.3} pp: {}", worst_split.0, worst_split.1);
    println!("FUELTANKXC worst full -> empty split change {:.3} pp: {}", worst_dsplit.0, worst_dsplit.1);
    println!("FUELTANKXC: {n} cars, {} with differences {bad:?}", bad.len());
    assert!(n > 0 && bad.is_empty(), "the re-mass differs on {bad:?}");
}

/// The game's clock: the tank set after more than a second, not before
/// (the burn's mass lands once a second, not every 0.1 L).
#[test]
#[ignore]
fn fueltankxc_timer() {
    let (pkg, cars) = fleet();
    let car = cars.iter().find(|c| c.as_str() == "ks_bmw_m4_gt3").or(cars.first()).unwrap();
    let mut vfs = crate::load::package_vfs(&pkg, car, None).unwrap();
    let p = crate::carphys::Physics::read(&mut vfs).unwrap();
    let ground = flat();
    let mut rc = new_rig(&p);
    rc.auto_box = false;
    rc.place(Vec3::ZERO, 0.0);
    let kg0 = rc.fuel_tank.unwrap().kg;
    rc.fuel_l = 0.0;
    let mut acc = 0.0;
    let ctl = Controls { brake: 1.0, ..Default::default() };
    let mut t_set = None;
    for i in 0..((1.5 / DT) as usize) {
        rc.step(&ctl, DT, &ground, &mut acc);
        if t_set.is_none() && rc.fuel_tank.unwrap().kg != kg0 {
            t_set = Some((i + 1) as f32 * DT);
        }
    }
    println!("FUELTANKXC timer {car}: {kg0:.1} kg -> {:.2} kg at {:?} s", rc.fuel_tank.unwrap().kg, t_set);
    let t = t_set.expect("never re-massed");
    assert!(t > 1.0 && t < 1.0 + 2.0 * DT, "re-mass at {t} s");
    assert!((rc.fuel_tank.unwrap().kg - 0.1).abs() < 1e-6);
}

/// (diagnostic) the chassisxc warp state's time series on one car (the
/// M4 CSL; EVOVIEW_XCHECK_CARS picks another): the twist, its torque and
/// the rear axle's moment, the body's speed every 0.25 s - with
/// EVOVIEW_TYRE_LOWSPEED_OLD=1 the explicit cars shudder there with the
/// brake held, never at rest; with the tyre's low-speed hold they rest
#[test]
#[ignore]
fn fueltankxc_twist_diag() {
    let (pkg, cars) = fleet();
    let car = cars.iter().find(|c| c.as_str() == "ks_bmw_m4_csl").or(cars.first()).unwrap();
    let mut vfs = crate::load::package_vfs(&pkg, car, None).unwrap();
    let p = crate::carphys::Physics::read(&mut vfs).unwrap();
    let (wb, tf) = (p.wheelbase.max(2.0), p.track[0].max(1.2));
    let a = 0.03 / (0.25 * tf * wb);
    let ground = {
        let (n, s) = (96usize, 0.25f32);
        let mut c = crate::track::Collision { surfaces: vec!["xc_asphalt".into()], ..Default::default() };
        let o = -(n as f32) * s * 0.5;
        for j in 0..=n {
            for i in 0..=n {
                let (x, z) = (o + i as f32 * s, o + j as f32 * s);
                c.verts.push([x, a * x * z, z]);
            }
        }
        for j in 0..n {
            for i in 0..n {
                let q = (j * (n + 1) + i) as u32;
                let (b, d, e) = (q + 1, q + n as u32 + 1, q + n as u32 + 2);
                c.tris.push([q, d, b]);
                c.tris.push([b, d, e]);
                c.tri_surf.push(0);
                c.tri_surf.push(0);
            }
        }
        Ground::new(&c, &[])
    };
    let mut rc = new_rig(&p);
    rc.auto_box = false;
    rc.place(Vec3::ZERO, 0.0);
    let mut acc = 0.0;
    let ctl = Controls { brake: 1.0, ..Default::default() };
    let n = (4.0 / DT) as usize;
    for i in 0..n {
        rc.step(&ctl, DT, &ground, &mut acc);
        if (i + 1) % ((0.25 / DT) as usize) == 0 || i + 1 == n {
            let t = rc.twist.unwrap_or_default();
            let r = rc.rot();
            let zb = r * Vec3::Z;
            let h = rc.cg + r * rc.origin_off;
            let mut tau = 0.0f64;
            for k in 2..4 {
                let c = &rc.c[k];
                if let Some(cp) = c.contact {
                    let f = Vec3::Y * c.fz + r * Vec3::Z * c.fx + r * Vec3::X * c.fy;
                    tau += zb.dot((cp - h).cross(f)) as f64;
                }
                tau += zb.dot((c.hub - h).cross(Vec3::Y * (-rc.m_unsprung[1] * 9.806))) as f64;
            }
            let tq = -(t.k * super::TORSION_DEG * t.phi + t.c * super::TORSION_DEG * t.rate);
            println!("DIAG t {:.2} phi {:+.4} deg rate {:+.4} T {tq:+.0} tau_rear {tau:+.0} | v {:.4} w {:.4} | cg {:+.4} {:+.4} {:+.4} | fz {:?} fx {:?} fy {:?}", (i + 1) as f32 * DT, -t.phi.to_degrees(), -t.rate.to_degrees(), rc.v.length(), rc.w.length(), rc.cg.x, rc.cg.y, rc.cg.z,
                rc.c.iter().map(|c| c.fz as i32).collect::<Vec<_>>(), rc.c.iter().map(|c| c.fx as i32).collect::<Vec<_>>(), rc.c.iter().map(|c| c.fy as i32).collect::<Vec<_>>());
        }
    }
}
