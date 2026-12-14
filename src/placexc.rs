//! Placement (trackdrive::ground_frame, after the game's Car::forcePosition
//! 20261209 FUN_14247ceb0): a car set down on a slope, a bank, a crest or a
//! dip stands square to the ground under its corners, is not thrown off it
//! and comes to rest.
//!
//! `cargo test --release placexc -- --include-ignored --nocapture` (the
//! ignored run needs the game's content.kspkg; EVOVIEW_PKG overrides the
//! path; EVOVIEW_XCHECK_CARS=a,b sets the cars, default the M4 GT3 and the
//! MX-5 NA).

use super::{ground_frame, Controls, Ground};
use crate::rigcar::{RigCar, DT};
use glam::Vec3;

/// A ground of 0.25 m triangles over 24 x 24 m around the origin at
/// height f(x, z) (one tagged surface), as restxc's.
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

/// tan 13 deg: the Eifel hillside that launched the car
const G13: f32 = 0.2309;

/// the grounds: 13 deg nose up, nose down and across, a 6 deg bank on a
/// 5 % grade (the Nurburgring's steepest corners), a crest and a dip of
/// 25 m radius and a 30 mm warp
fn grounds() -> Vec<(&'static str, Ground)> {
    vec![
        ("up13", ground_of(|_x, z| G13 * z)),
        ("down13", ground_of(|_x, z| -G13 * z)),
        ("side13", ground_of(|x, _z| G13 * x)),
        ("bank6+5%", ground_of(|x, z| 0.105 * x + 0.05 * z)),
        ("crest", ground_of(|_x, z| -z * z / 50.0)),
        ("dip", ground_of(|_x, z| z * z / 50.0)),
        ("warp", ground_of(|x, z| 0.012 * x * z)),
    ]
}

/// The pure geometry: on a plane the frame's up is the plane's normal, its
/// forward keeps the heading, and the origin lies on the plane under the
/// spot.
#[test]
fn placement_ground_frame() {
    let (a, b) = (0.12f32, -0.2f32);
    let g = ground_of(move |x, z| a * x + b * z + 1.0);
    let n = Vec3::new(-a, 1.0, -b).normalize();
    for yaw in [0.0f32, 0.7, -2.0, 3.0] {
        let at = Vec3::new(1.5, 0.0, -2.0);
        let (o, q) = ground_frame(&g, at, yaw, (1.0, 2.3, -2.1), W).expect("frame");
        assert!((q * Vec3::Y - n).length() < 1e-4, "up {:?} vs {n:?}", q * Vec3::Y);
        let f = q * Vec3::Z;
        let h = Vec3::new(yaw.sin(), 0.0, yaw.cos());
        assert!(Vec3::new(f.x, 0.0, f.z).normalize().dot(h) > 0.9999, "heading");
        assert!((o.x - at.x).abs() < 1e-6 && (o.z - at.z).abs() < 1e-6);
        assert!((o.y - (a * at.x + b * at.z + 1.0)).abs() < 1e-3, "height {} vs {}", o.y, a * at.x + b * at.z + 1.0);
    }
    // on a crest and in a dip: no wheel's ground above the car's plane
    // (through the origin, square to its up) and one wheel touching
    for f in [-0.02f32, 0.02] {
        let g = ground_of(move |_x, z| f * z * z);
        let (o, q) = ground_frame(&g, Vec3::ZERO, 0.3, (1.0, 2.3, -2.1), W).expect("frame");
        let up = q * Vec3::Y;
        let over = W.map(|(x, z)| {
            let w = o + q * Vec3::new(x, 0.0, z);
            let gy = g.probe(w.x, w.z, w.y + 1.0).unwrap().y;
            // the plane's height at the wheel, minus the ground's
            (o.y - (up.x * (w.x - o.x) + up.z * (w.z - o.z)) / up.y) - gy
        });
        let low = over.iter().copied().fold(f32::INFINITY, f32::min);
        assert!(low.abs() < 2e-3, "curvature {f}: wheels over the ground {over:?}");
    }
    // a ray off the ground: no frame (the level placement)
    assert!(ground_frame(&g, Vec3::new(11.5, 0.0, 0.0), 0.0, (1.0, 2.3, -2.1), W).is_none());
}

/// wheels' x, z in the car for the geometry test
const W: [(f32, f32); 4] = [(0.8, 1.3), (-0.8, 1.3), (0.8, -1.2), (-0.8, -1.2)];

fn new_rig(p: &crate::carphys::Physics) -> (RigCar, (f32, f32, f32), [(f32, f32); 4]) {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let centres = [Vec3::new(-tf / 2.0, r, wb / 2.0), Vec3::new(tf / 2.0, r, wb / 2.0), Vec3::new(-tr / 2.0, r, -wb / 2.0), Vec3::new(tr / 2.0, r, -wb / 2.0)];
    // TrackDrive::footprint from these centres
    let fp = (tf.max(tr) / 2.0 + 0.15, wb / 2.0 + 0.9, -wb / 2.0 - 0.8);
    (RigCar::new(p, centres, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3]), fp, centres.map(|c| (c.x, c.z)))
}

/// One run on its brakes, 6 s: the peak wheel load, the final (static)
/// loads' largest, the time any wheel was off the ground and when the body
/// last moved (restxc's measure: |v| or |w| over 0.005).
struct Run {
    peak: f32,
    stat: f32,
    air: f32,
    t_rest: f32,
}

fn run(p: &crate::carphys::Physics, g: &Ground, old: bool) -> Run {
    let (mut rc, fp, wh) = new_rig(p);
    rc.auto_box = false;
    // TrackDrive::place_from at the origin, heading +z
    let at = Vec3::new(0.0, g.probe(0.0, 0.0, 50.0).unwrap().y, 0.0);
    match ground_frame(g, at, 0.0, fp, wh).filter(|_| !old) {
        Some((o, q)) => rc.place_q(o, q),
        None => rc.place(at, 0.0),
    }
    let ctl = Controls { brake: 1.0, ..Default::default() };
    let mut acc = 0.0;
    let (mut peak, mut air, mut t_rest) = (0.0f32, 0.0f32, 0.0f32);
    let n = (6.0 / DT).round() as usize;
    for i in 0..n {
        rc.step(&ctl, DT, g, &mut acc);
        let t = (i + 1) as f32 * DT;
        peak = rc.c.iter().map(|c| c.fz).fold(peak, f32::max);
        if rc.c.iter().any(|c| !c.on_ground) {
            air += DT;
        }
        if rc.v.length() >= 0.005 || rc.w.length() >= 0.005 {
            t_rest = t;
        }
    }
    Run { peak, stat: rc.c.iter().map(|c| c.fz).fold(0.0, f32::max), air, t_rest }
}

/// The M4 GT3 and the MX-5 NA (EVOVIEW_XCHECK_CARS) set down on each
/// ground and held on their brakes: no wheel loaded past twice the largest
/// static wheel load, no wheel off the ground for more than 0.05 s (on the
/// warp no plane meets all four: the placement leaves the light diagonal
/// hanging ~25 mm rather than bury the other, and it drops for ~0.02 s),
/// at rest by 4 s (restxc's limit for a ring-down). EVOVIEW_PLACE_OLD's level placement is run
/// beside it for the record.
#[test]
#[ignore]
fn placexc_slopes() {
    let pkg: std::path::PathBuf = crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into());
    let cars: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect())
        .unwrap_or_else(|_| vec!["ks_bmw_m4_gt3".into(), "ks_mazda_mx5_na".into()]);
    let mut bad = Vec::new();
    for car in &cars {
        let mut vfs = crate::load::package_vfs(&pkg, car, None).expect("content.kspkg (set EVOVIEW_PKG)");
        let p = crate::carphys::Physics::read(&mut vfs).unwrap();
        for (name, g) in grounds() {
            let m = run(&p, &g, false);
            let o = run(&p, &g, true);
            let s = format!("{car} {name}: peak {:.0} N / static {:.0} N = {:.2}, off the ground {:.3} s, at rest from {:.2} s (level: {:.2}, {:.3} s, {:.2} s)",
                m.peak, m.stat, m.peak / m.stat.max(1.0), m.air, m.t_rest, o.peak / o.stat.max(1.0), o.air, o.t_rest);
            println!("PLACEXC {s}");
            if m.peak > 2.0 * m.stat || m.air > 0.05 || m.t_rest > 4.0 {
                bad.push(s);
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
}
