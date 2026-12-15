//! Where the independent suspensions hang on the chassis, against the
//! game's build, transcribed from both builds:
//!   - the design point: every independent layout's loader fills the same
//!     table (20260907 double wishbone FUN_1424123d0, strut FUN_14241c290,
//!     strut multilink FUN_142423e40, trailing arm FUN_14242b210, old
//!     multilink FUN_142420410, new multilink FUN_1424308f0, wishbone
//!     coilover FUN_142435430; 20261209 strut FUN_1426accb0, new multilink
//!     FUN_1426c0d10, the same) from SuspensionsData: suspension i (0 FL,
//!     1 FR, 2 RL, 3 RR) at (+track_front / 2, -track_front / 2,
//!     +track_rear / 2, -track_rear / 2; base_y_front / _rear; (1 - cg) x
//!     wheelbase front, -cg x wheelbase rear) from the centre of mass;
//!   - the pickups: the data's points as read, less BasicSuspensionData f6
//!     rimOffset in x on the double wishbone, strut, strut multilink,
//!     trailing arm and wishbone coilover ("APPLYING RIM OFFSET"; not the
//!     two multilinks), x negated when the design point's x is > 0, as
//!     points of the hub body placed at the design point (FUN_142420ef0
//!     puts the hub there, FUN_1424134f0 takes each point hub -> world ->
//!     chassis) - so every pickup, chassis end and hub end alike, is the
//!     design point + the mirrored point;
//!   - the trailing arm's body hinge through the middle of its two points.
//!
//! The axle is axlexc's (its own body, on the centre line).
//!
//! `cargo test --release hubtrackxc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path,
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::suspgeo::fleet;
use crate::proto::{fields, Val};
use glam::{DVec3, Quat, Vec3};

fn sub1(d: &[u8], a: usize, b: usize, want: u32) -> Option<(usize, usize)> {
    let mut out = None;
    fields(d, a, b, |f, x| {
        if f == want && out.is_none() {
            out = x.range();
        }
    });
    out
}

fn getf(d: &[u8], a: usize, b: usize, want: u32) -> Option<f64> {
    let mut v = None;
    fields(d, a, b, |f, x| {
        if f == want {
            v = Some(x.f32() as f64);
        }
    });
    v
}

/// a Vec3 message: nothing but fixed32 fields 1..3, read to its end
fn as_vec3(d: &[u8], a: usize, b: usize) -> Option<DVec3> {
    let mut v = DVec3::ZERO;
    let mut i = a;
    while i < b {
        let key = d[i];
        let (f, wt) = (key >> 3, key & 7);
        if wt != 5 || !(1..=3).contains(&f) || i + 5 > b {
            return None;
        }
        let x = f32::from_le_bytes([d[i + 1], d[i + 2], d[i + 3], d[i + 4]]) as f64;
        v[(f - 1) as usize] = x;
        i += 5;
    }
    Some(v)
}

/// every point (Vec3 message) under a message, nested ones too
fn points(d: &[u8], a: usize, b: usize, out: &mut Vec<DVec3>) {
    fields(d, a, b, |_, v| {
        if let Val::Bytes(x, y) = v {
            match as_vec3(d, x, y) {
                Some(p) => out.push(p),
                None => points(d, x, y, out),
            }
        }
    });
}

/// one axle's suspension as the file has it: the layout's field in
/// SuspensionGeometryData, rimOffset, every point
struct RawAxle {
    layout: u32,
    rim: f64,
    pts: Vec<DVec3>,
    /// the trailing arm's carHingeInt / carHingeExt (f1 / f2)
    hinge: Option<(DVec3, DVec3)>,
}

struct Raw {
    wb: f64,
    cg: f64,
    base_y: [f64; 2],
    track: [f64; 2],
    axle: [Option<RawAxle>; 2],
}

/// `caster`: the setup's front caster, the top point's z (the setup apply
/// FUN_1424747c0; see squatxc_caster)
fn geometry(d: &[u8], a: usize, b: usize, caster: Option<f64>) -> Option<RawAxle> {
    let mut rim = 0.0;
    let mut lay = None;
    fields(d, a, b, |f, v| {
        let Some(r) = v.range() else { return };
        if f == 1 {
            rim = getf(d, r.0, r.1, 6).unwrap_or(0.0);
        } else if (2..=9).contains(&f) {
            lay = Some((f, r));
        }
    });
    let (layout, r) = lay?;
    let mut pts = Vec::new();
    points(d, r.0, r.1, &mut pts);
    let pt = |k: u32| sub1(d, r.0, r.1, k).and_then(|q| as_vec3(d, q.0, q.1));
    let top = match layout {
        2 | 8 => pt(5),
        3 | 9 => pt(1),
        _ => None,
    };
    if let (Some(z), Some(t)) = (caster, top) {
        for q in pts.iter_mut().filter(|q| **q == t) {
            q.z = z;
        }
    }
    let hinge = (layout == 6).then(|| (pt(1).unwrap_or(DVec3::ZERO), pt(2).unwrap_or(DVec3::ZERO)));
    Some(RawAxle { layout, rim, pts, hinge })
}

fn raw(vfs: &mut crate::load::Vfs, setup: &str) -> Option<Raw> {
    let caster = (crate::carphys::setup_caster_on() && !setup.is_empty()).then(|| super::squatxc::setup_caster(&vfs.read(setup))).flatten();
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    let (sa, sb) = sub1(&d, 0, d.len(), 2)?;
    let mut axle = [None, None];
    for ax in 0..2 {
        axle[ax] = match sub1(&d, sa, sb, 40 + ax as u32) {
            Some(r) => geometry(&d, r.0, r.1, caster.filter(|_| ax == 0)),
            // the geometry in a file of its own (front / rear_suspension_path)
            None => {
                let path = sub1(&d, sa, sb, 22 + ax as u32).map(|r| String::from_utf8_lossy(&d[r.0..r.1]).to_string());
                path.and_then(|p| vfs.find(&p, None)).and_then(|k| {
                    let g = vfs.read(&k);
                    geometry(&g, 0, g.len(), caster.filter(|_| ax == 0))
                })
            }
        };
    }
    Some(Raw {
        wb: getf(&d, sa, sb, 2)?,
        cg: getf(&d, sa, sb, 3)?,
        base_y: [getf(&d, sa, sb, 50).unwrap_or(0.0), getf(&d, sa, sb, 51).unwrap_or(0.0)],
        track: [getf(&d, sa, sb, 52).unwrap_or(0.0), getf(&d, sa, sb, 53).unwrap_or(0.0)],
        axle,
    })
}

/// The game's design point of evoview's corner k (0 FR, 1 FL, 2 RR, 3 RL;
/// +x left: evoview's FL is the game's 0, at +track / 2) from the centre of
/// mass
fn design(r: &Raw, k: usize) -> DVec3 {
    let ax = k / 2;
    let x = if k % 2 == 1 { 0.5 * r.track[ax] } else { -0.5 * r.track[ax] };
    let z = if ax == 0 { (1.0 - r.cg) * r.wb } else { -r.cg * r.wb };
    DVec3::new(x, r.base_y[ax], z)
}

/// whether this layout's points take the rim offset
fn takes_rim(layout: u32) -> bool {
    matches!(layout, 2 | 3 | 6 | 8 | 9)
}

/// `cargo test --release hubtrackxc -- --ignored --nocapture`: every car,
/// the rig built with wheel "meshes" off the data's track as a car's mesh
/// puts them (each wheel 12 mm further out than track / 2 and all four
/// 5 mm to the left; the 718 GT4 RS's rear mesh sits 15.4 mm a side
/// inside its track), on the rods with the toe and rack at zero, against
/// the game's build transcribed above, from the raw .car:
///   1. each independent corner's design point (the rig's anchor from the
///      chassis origin) at the game's (x, base_y, z), within 0.1 mm;
///   2. every joint holding that corner's hub, strut body or trailing arm:
///      each rod end and ball anchor, from the hub body's centre (on the
///      design point), at one of the game's pickups (the design point + a
///      mirrored raw point, rim offset off where the layout takes it),
///      the trailing arm's body hinge at the middle of its two points,
///      within 0.02 mm.
/// Cars off the rods are checked on 1 only.
/// Before the port (EVOVIEW_HUB_MESH_TRACK=1) check 1 fails on every car's
/// independent corners by the mesh's offsets (12 +- 5 mm); check 2 passes
/// either way: the pickups always hung off the design point.
#[test]
#[ignore]
fn hubtrackxc() {
    let (pkg, cars) = fleet();
    let (wide, shift) = (0.012f32, 0.005f32);
    let (mut n, mut bad, mut n_joint) = (0, 0, 0);
    let (mut worst_d, mut worst_p) = (0.0f64, 0.0f64);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(r) = raw(&mut vfs, &p.setup_source) else {
            println!("HUBTRACKXC {car}: no raw SuspensionsData");
            bad += 1;
            continue;
        };
        n += 1;
        // (a track under 0.3 m as it is: the Morgan's one rear wheel)
        let tk = |t: f32| if t < 0.3 { t.max(0.0) } else { t.max(1.2) };
        let (wb, tf, tr) = (p.wheelbase.max(2.0), tk(p.track[0]), tk(p.track[1]));
        let c = [
            Vec3::new(-tf / 2.0 - wide + shift, 0.33, wb / 2.0),
            Vec3::new(tf / 2.0 + wide + shift, 0.33, wb / 2.0),
            Vec3::new(-tr / 2.0 - wide + shift, 0.33, -wb / 2.0),
            Vec3::new(tr / 2.0 + wide + shift, 0.33, -wb / 2.0),
        ];
        let mut rc = super::RigCar::new(&p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3]);
        let mut fails: Vec<String> = Vec::new();
        let indep = |k: usize| r.axle[k / 2].as_ref().is_some_and(|a| a.layout != 4);
        // 1. the design points
        let origin = rc.cg_local + rc.origin_off;
        let mut dmax = 0.0f64;
        for k in (0..4).filter(|&k| indep(k)) {
            let got = (rc.anchor[k] - origin).as_dvec3();
            let e = (got - design(&r, k)).length();
            dmax = dmax.max(e);
            if e > 1e-4 {
                fails.push(format!("corner {k} design {:.4?} against the game's {:.4?} ({:.1} mm)", got, design(&r, k), e * 1e3));
            }
        }
        worst_d = worst_d.max(dmax);
        // 2. the joints
        let mut pmax = 0.0f64;
        let mut nj = 0;
        if let Some(mut l) = rc.links.take() {
            l.set_toe_linear([0.0; 2]);
            l.set_wheel_angles([0.0; 4]);
            l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
            for (k, kind, pts, hub_arm, hub) in l.joints_test() {
                let Some(ra) = r.axle[k / 2].as_ref().filter(|a| a.layout != 4) else { continue };
                let left = design(&r, k).x > 0.0;
                let mir = |q: DVec3| if left { DVec3::new(-q.x, q.y, q.z) } else { q };
                let rim = if takes_rim(ra.layout) { ra.rim } else { 0.0 };
                let game: Vec<DVec3> = ra.pts.iter().map(|q| mir(*q - DVec3::X * rim)).collect();
                let want: Vec<DVec3> = match kind {
                    "rod" | "ball" => game.clone(),
                    // the hub's hinge on the arm: the game hands the wheel
                    // centre in the arm's frame to dJointSetHingeAnchor as a
                    // world point (rigwish keeps it); not a pickup
                    "hinge" if hub_arm => continue,
                    "hinge" => ra.hinge.iter().map(|(a, b)| mir(0.5 * (*a + *b) - DVec3::X * rim)).collect(),
                    _ => continue,
                };
                for a in pts {
                    nj += 1;
                    let rel = a - hub;
                    let e = want.iter().map(|w| (rel - *w).length()).fold(f64::INFINITY, f64::min);
                    pmax = pmax.max(e);
                    if e > 2e-5 {
                        fails.push(format!("corner {k} {kind} anchor {:.5?} from the hub, nearest game pickup {:.2} mm off", rel, e * 1e3));
                    }
                }
            }
        }
        n_joint += nj;
        worst_p = worst_p.max(pmax);
        let kinds = [0, 1].map(|ax| r.axle[ax].as_ref().map_or(0, |a| a.layout));
        let mesh_d = [0, 2].map(|k| (rc.anchor[k].x.abs() - 0.5 * p.track[k / 2]) * 1e3);
        println!("HUBTRACKXC {car} layouts {} / {} rim {:.4} / {:.4} | design worst {:.4} mm (rig |x| - track/2 F {:+.2} R {:+.2} mm) | {nj} anchors, worst {:.5} mm{}",
            kinds[0], kinds[1], r.axle[0].as_ref().map_or(0.0, |a| a.rim), r.axle[1].as_ref().map_or(0.0, |a| a.rim),
            dmax * 1e3, mesh_d[0], mesh_d[1], pmax * 1e3, if fails.is_empty() { String::new() } else { format!(" | FAIL {}", fails.join("; ")) });
        if !fails.is_empty() {
            bad += 1;
        }
    }
    println!("HUBTRACKXC {n} cars, {bad} failing; design points worst {:.4} mm, {n_joint} joint anchors worst {:.5} mm", worst_d * 1e3, worst_p * 1e3);
    assert!(n > 0, "no cars (set EVOVIEW_PKG)");
    assert_eq!(bad, 0, "{bad} cars off the game's design points / pickups");
}
