//! Numeric cross-check of the chassis structure against the game's
//! 20261209 code, transcribed here (test only): the two-body chassis and
//! its torsion, the flex bars, the box colliders.
//!
//! The game side, by function:
//!   - the chassis bodies: the car ctor's flag (Dec +0x8aba, passed as 1 by
//!     its one caller Dec 0x1424fc3c4) makes the suspension build (Dec
//!     FUN_14245f610, Sept 0x14221e010) create a second chassis body
//!     (Dec car+0x350) beside the main one (+0x348), and the fuel body
//!     (+0x358) welded to the main one; a hinge (HingeJointODE, Dec
//!     0x1427d4180) main -> second at the main body's centre on its forward
//!     axis when torsionalStiffness (Dec +0x92c0, double) > 0, else a fixed
//!     joint;
//!   - the mass split once a second (Dec FUN_14247ebd0): the chassis mass
//!     (FUN_142460d60: totalMass less the four hub bodies, + car+0x9218)
//!     times r / (r + 1) on the main body, r = (float)(-z_rear) /
//!     (float)z_front of suspension 0's and 2's design points (vt+0x60,
//!     +0x10), the rest on the second; the fuel body max(fuel x
//!     kgPerLiter, 0.1) on a 0.5 m box;
//!   - the design points (Sept FUN_1424123d0): front z = (1 - cg) x wb,
//!     rear z = -wb x cg (doubles from SuspensionsData f2 / f3);
//!   - the torque each car step (Dec 0x142479088): T = angle x
//!     57.29582595825195 x stiffness + rate x 57.29582595825195 x damping
//!     (doubles), body-relative (0, 0, -T) on the main body, (0, 0, +T) on
//!     the second; the angle is ODE's hinge angle (body 1 = main against
//!     body 2);
//!   - the flex bar (Dec FUN_142697da0, Sept FUN_1424063e0): both hubs' up
//!     axes (each suspension's vt+0x48 body: the hub; the axle's is the one
//!     axle body for both sides, Dec ctor FUN_1426b6600 param_1[2] =
//!     param_1[0xa6]) into the chassis frame, theta = asin(z . (u_left x
//!     u_right)), +up x stiffness x theta / 2 on each hub at its wheel
//!     centre, the opposite on the chassis there;
//!   - the box colliders: ODE's box-trimesh collider against the track
//!     (dCollideBTL, the port in ode/collision.rs), at most 4 contacts a
//!     box, kept where the normal is within 41 deg of the car's up (the
//!     contact callback FUN_142514b50: body-frame y >= 0.75).
//!
//! `cargo test --release chassisxc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path;
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::{BoxMesh, Controls, FlexBar, RigCar, DT, TORSION_DEG};
use crate::carphys::{Layout, SuspKind};
use crate::proto::fields;
use crate::trackdrive::Ground;
use glam::{Mat3, Quat, Vec3};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn getf(d: &[u8], a: usize, b: usize, want: u32) -> f32 {
    let mut v = 0.0;
    fields(d, a, b, |f, x| {
        if f == want {
            v = x.f32();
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

/// The car's raw data the game reads here.
struct Raw {
    total_mass: f32,
    wb: f32,
    cg: f32,
    k: f32,
    c: f32,
}

fn raw(vfs: &mut crate::load::Vfs) -> Option<Raw> {
    let key = crate::carphys::Physics::car_data_key(vfs)?;
    let d = vfs.read(&key);
    let (ga, gb) = sub1(&d, 0, d.len(), 1)?;
    let (sa, sb) = sub1(&d, 0, d.len(), 2)?;
    Some(Raw { total_mass: getf(&d, ga, gb, 1), wb: getf(&d, sa, sb, 2), cg: getf(&d, sa, sb, 3), k: getf(&d, ga, gb, 14), c: getf(&d, ga, gb, 15) })
}

// ------------------------------------------------------------ the game

/// The game's hub body mass for one suspension (the suspensions' vt+0x98):
/// double wishbone / new multilink all of hubMass, strut / strut
/// multilink 0.8, trailing arm 0.75, the axle half of AxleSuspensionData's
/// mass (20 kg hubMass when the data has none).
fn game_hub(g: &crate::carphys::Geometry) -> f32 {
    let h = if g.hub_mass > 0.0 { g.hub_mass } else { 20.0 };
    match (g.kind, g.layout.as_deref()) {
        (SuspKind::Axle, Some(Layout::Axle { mass, .. })) if *mass > 0.0 => 0.5 * mass,
        (SuspKind::Strut, _) => 0.8 * h,
        (SuspKind::TrailingArm, _) => 0.75 * h,
        _ => h,
    }
}

/// FUN_14247ebd0's split: (share, main mass, second mass) of the chassis
/// `m_ch`, in the game's precision
fn game_split(wb: f32, cg: f32, m_ch: f32) -> (f32, f32, f32) {
    let zf = (1.0 - cg as f64) * wb as f64;
    let zr = -(wb as f64) * cg as f64;
    let r = (-zr) as f32 / zf as f32;
    let share = r / (r + 1.0);
    let main = share * m_ch;
    (share, main, m_ch - main)
}

/// the car step's torsion torque (Dec 0x142479088), N m
fn game_torque(k: f32, c: f32, angle: f64, rate: f64) -> f64 {
    angle * 57.29582595825195 * k as f64 + rate * 57.29582595825195 * c as f64
}

/// FUN_142697da0's theta from the two hubs' up axes in the chassis frame
fn game_flex_theta(ul: Vec3, ur: Vec3) -> f64 {
    let (a, b) = (ul.as_dvec3().normalize(), ur.as_dvec3().normalize());
    // z . (a x b), z = (0, 0, 1)
    (a.x * b.y - a.y * b.x).clamp(-1.0, 1.0).asin()
}

/// A trailing arm's hub up axis (chassis frame) with the wheel centre
/// risen `x` along the chassis' up: the arm turned about its hinge
/// (carHingeInt -> carHingeExt through the hinge, the hub with it) by the
/// angle that lifts the wheel centre by x - solved on the arc, not
/// linearised; `left` mirrors the data's (right-wheel) geometry.
fn game_arm_up(hinge: (Vec3, Vec3), x: f32, left: bool) -> Vec3 {
    let (i, e) = (hinge.0.as_dvec3(), hinge.1.as_dvec3());
    let a = (e - i).normalize();
    // the wheel centre from a point on the axis
    let v = -i;
    let rise = |phi: f64| glam::DQuat::from_axis_angle(a, phi).mul_vec3(v).y - v.y;
    let mut phi = 0.0f64;
    for _ in 0..30 {
        let f = rise(phi) - x as f64;
        let d = (rise(phi + 1e-7) - rise(phi - 1e-7)) / 2e-7;
        if d.abs() < 1e-12 {
            break;
        }
        phi -= f / d;
    }
    let u = glam::DQuat::from_axis_angle(a, phi).mul_vec3(glam::DVec3::Y);
    let u = if left { glam::DVec3::new(-u.x, u.y, u.z) } else { u };
    u.as_vec3()
}

// ------------------------------------------------------------ torsion

/// The torsion's build and torque law, every car: the game's share,
/// masses and torque against what evoview built (rods: rigwish's two ODE
/// bodies; off the rods: ExplTwist).
#[test]
#[ignore]
fn chassisxc_torsion_build() {
    let (pkg, cars) = fleet();
    let (mut n, mut bad) = (0, Vec::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(g) = raw(&mut vfs) else { continue };
        n += 1;
        let hubs = 2.0 * (game_hub(&p.geo[0]) + game_hub(&p.geo[1]));
        let m_ch = g.total_mass - hubs;
        let (share, gm, gr) = game_split(g.wb, g.cg, m_ch);
        let m_fuel = p.fuel_mass();
        let mut rc = new_rig(&p);
        let mut diffs: Vec<String> = Vec::new();
        let mut path;
        if let Some(l) = rc.links.as_mut() {
            path = "rods";
            match (l.torsion_params(), l.torsion_bodies()) {
                (Some((k, c, s)), Some([bm, br])) => {
                    if (k - g.k).abs() > 1e-3 || (c - g.c).abs() > 1e-3 {
                        diffs.push(format!("k / c {k} / {c} for {} / {}", g.k, g.c));
                    }
                    if (s - share).abs() > 2e-5 {
                        diffs.push(format!("share {s:.6} for {share:.6}"));
                    }
                    // the second body: the game's chassis share; evoview's
                    // chassis leaves out the trailing arms' 0.25 hubMass
                    // bodies, which the game counts in the chassis too
                    let arms = if p.geo[1].kind == SuspKind::TrailingArm { 2.0 * 0.25 * if p.geo[1].hub_mass > 0.0 { p.geo[1].hub_mass } else { 20.0 } } else { 0.0 };
                    let gr_ev = gr - arms * (1.0 - share);
                    if (br.0 - gr_ev).abs() > 0.02 * gr_ev.max(1.0) {
                        diffs.push(format!("second body {:.1} kg for {:.1} (game {:.1} less the arms' share)", br.0, gr_ev, gr));
                    }
                    let _ = (bm, gm);
                    // the torque law: the second body turned 0.2 deg, 3 deg/s
                    for (phi, rate) in [(0.2f32.to_radians(), 3.0f32.to_radians()), (-0.05f32.to_radians(), -10.0f32.to_radians())] {
                        l.set_twist_test(phi, rate);
                        let (a, r, t) = l.twist().unwrap();
                        // ODE's hinge angle is the main body's against the second
                        let tg = game_torque(g.k, g.c, -phi as f64, -rate as f64);
                        if (a as f64 + phi.to_degrees() as f64).abs() > 1e-3 || (r as f64 + rate.to_degrees() as f64).abs() > 1e-2 || (t as f64 - tg).abs() > 1e-3 * tg.abs().max(1.0) {
                            diffs.push(format!("twist {:.4} deg {:.3} deg/s: angle {a:.4} rate {r:.3} torque {t:.1} for {:.1}", phi.to_degrees(), rate.to_degrees(), tg));
                        }
                    }
                }
                _ => {
                    path = "rods, rigid";
                    if g.k > 0.0 {
                        diffs.push("rigid".into());
                    }
                }
            }
        } else if let Some(t) = rc.twist {
            path = "explicit";
            if (t.k - g.k).abs() > 1e-3 || (t.c - g.c).abs() > 1e-3 {
                diffs.push(format!("k / c {} / {} for {} / {}", t.k, t.c, g.k, g.c));
            }
            if (t.share - share).abs() > 2e-5 {
                diffs.push(format!("share {:.6} for {share:.6}", t.share));
            }
            // the torque law, as ExplTwist applies it (rad, rad/s, phi =
            // -the game's hinge angle)
            let (phi, rate) = (0.2f32.to_radians(), 3.0f32.to_radians());
            let te = (t.k * TORSION_DEG * phi + t.c * TORSION_DEG * rate) as f64;
            let tg = -game_torque(g.k, g.c, -phi as f64, -rate as f64);
            if (te - tg).abs() > 1e-3 * tg.abs() {
                diffs.push(format!("torque {te:.1} for {tg:.1}"));
            }
        } else {
            path = "explicit, rigid";
            if g.k > 0.0 {
                diffs.push("rigid".into());
            }
        }
        println!("CHASSISXC torsion {car} ({path}): k {:.0} c {:.0} N m (s)/deg, share {:.4}, chassis {:.1} kg -> main {:.1} + fuel {:.1} / second {:.1} | {}",
            g.k, g.c, share, m_ch, gm, m_fuel, gr, if diffs.is_empty() { "ok".to_string() } else { diffs.join("; ") });
        if !diffs.is_empty() {
            bad.push(car.clone());
        }
    }
    println!("CHASSISXC torsion build: {n} cars, {} with differences {bad:?}", bad.len());
    assert!(bad.is_empty(), "torsion build differs on {bad:?}");
}

/// A ground of 0.25 m triangles over 24 x 24 m around the origin at
/// height f(x, z) (one tagged surface).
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

/// The chassis at rest on synthetic grounds - flat (static), a 4 % bank
/// (roll), a warp lifting the front-left and rear-right wheels and
/// dropping the others (twist: the axles rolled opposite ways), the
/// front axle on a 25 mm plateau (bump) - brakes on, 4 s: the twist, its
/// torque by the game's law, and the rear axle's moment about the hinge
/// axis from the rear tyres' loads and hub weights, which the second body
/// must carry through the hinge (the game's equilibrium: T + tau_rear = 0;
/// residual over max(|tau_rear|, 1000 N m)).
#[test]
#[ignore]
fn chassisxc_torsion_states() {
    let (pkg, cars) = fleet();
    let warp_amp = 0.03f32;
    let mut worst: Vec<(f32, String)> = Vec::new();
    let mut twist_worst = 0.0f32;
    let mut n = 0;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(g) = raw(&mut vfs) else { continue };
        if g.k <= 0.0 {
            continue;
        }
        n += 1;
        let (wb, tf) = (p.wheelbase.max(2.0), p.track[0].max(1.2));
        let a = warp_amp / (0.25 * tf * wb);
        let states: Vec<(&str, Box<dyn Fn(f32, f32) -> f32>)> = vec![
            ("static", Box::new(|_x, _z| 0.0)),
            ("roll", Box::new(|x, _z| 0.04 * x)),
            ("twist", Box::new(move |x, z| a * x * z)),
            ("bump", Box::new(|_x, z| if z > 0.3 { 0.025 } else if z > 0.0 { 0.025 * z / 0.3 } else { 0.0 })),
        ];
        let mut line = Vec::new();
        for (name, f) in states {
            let ground = ground_of(f);
            let mut rc = new_rig(&p);
            // (no auto box: a held brake at rest would select reverse)
            rc.auto_box = false;
            // the mesh origin (mid-wheelbase) over the warp's centre
            rc.place(Vec3::ZERO, 0.0);
            let mut acc = 0.0;
            let ctl = Controls { brake: 1.0, ..Default::default() };
            // Without the tyre's low-speed hold (EVOVIEW_TYRE_LOWSPEED_OLD=1)
            // the car does not come to rest: on the warp and the bank a
            // held brake with a lightly loaded wheel leaves the cars
            // shuddering (M4 CSL: 0.03-0.3 m/s, 0.05-0.3 rad/s through all
            // 4 s, the twist swinging 0.075-0.14 deg in the last half
            // second), so a snapshot at 4 s is a chaotic sample. With it
            // every car is at rest by 3 s (restxc_settle). The equilibrium
            // is held on the means over the last second (3-4 s): for a
            // bounded motion the mean of the rear body's moment about the
            // hinge axis, T + tau_rear, is the change of its angular
            // momentum over that second, ~0.
            let n_steps = (4.0 / DT) as usize;
            let n_avg = (1.0 / DT) as usize;
            let (mut s_angle, mut s_rate, mut s_t, mut s_tau, mut vmax) = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f32);
            for i in 0..n_steps {
                rc.step(&ctl, DT, &ground, &mut acc);
                if i + n_avg < n_steps {
                    continue;
                }
                let (angle, rate) = match (rc.links.as_ref().and_then(|l| l.twist()), rc.twist) {
                    (Some((a, r, _)), _) => (a as f64, r as f64),
                    (None, Some(t)) => (-t.phi.to_degrees() as f64, -t.rate.to_degrees() as f64),
                    _ => (0.0, 0.0),
                };
                // the rear axle's moment about the hinge axis (world ->
                // body z)
                let r = rc.rot();
                let zb = r * Vec3::Z;
                let h = rc.cg + r * rc.origin_off;
                let mut tau = 0.0f64;
                for k in 2..4 {
                    let c = &rc.c[k];
                    // the tyre's force: the load along the ground's normal
                    // (flat enough here to be up), Fx / Fy along the car's
                    // forward / left (the rear wheels unsteered)
                    if let Some(cp) = c.contact {
                        let f = Vec3::Y * c.fz + r * Vec3::Z * c.fx + r * Vec3::X * c.fy;
                        tau += zb.dot((cp - h).cross(f)) as f64;
                    }
                    tau += zb.dot((c.hub - h).cross(Vec3::Y * (-rc.m_unsprung[1] * 9.806))) as f64;
                }
                s_angle += angle;
                s_rate += rate;
                s_t += game_torque(g.k, g.c, angle.to_radians(), rate.to_radians());
                s_tau += tau;
                vmax = vmax.max(rc.v.length());
            }
            let na = n_avg as f64;
            let (angle, t_game, tau) = (s_angle / na, s_t / na, s_tau / na);
            let _ = s_rate;
            let res = t_game + tau;
            let rel = (res.abs() / tau.abs().max(1000.0)) as f32;
            let loads: Vec<String> = rc.c.iter().map(|c| format!("{:.0}", c.fz)).collect();
            line.push(format!("{name}: twist {angle:+.4} deg T {t_game:+.0} tau_rear {tau:+.0} N m (3-4 s means; loads {}, at {:.2} {:.2} {:.2}, |v| up to {vmax:.3} m/s)", loads.join(" "), rc.cg.x, rc.cg.y, rc.cg.z));
            if name == "twist" {
                twist_worst = twist_worst.max(rel);
            }
            worst.push((rel, format!("{car} {name}: twist {angle:+.4} deg, T {t_game:+.0} vs -tau_rear {:+.0} N m", -tau)));
        }
        println!("CHASSISXC states {car} ({}): {}", if rc_path(&p) { "rods" } else { "explicit" }, line.join(" | "));
    }
    worst.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());
    for (e, s) in worst.iter().take(12) {
        println!("CHASSISXC states worst {e:.3}: {s}");
    }
    println!("CHASSISXC states: {n} cars, the warp's |T + tau_rear| / |tau_rear| at most {twist_worst:.3}");
    // (the rear axle's moment here is from the tyres' loads and forces
    // along the car's axes at the contacts, the hubs' weights: the
    // contact frames' tilt, toe and the hubs' own dynamics are left out -
    // a 10-20 % residual on a stiff warp; the roll state's tyre preload on
    // the bank is not a twist and is not asserted)
    assert!(twist_worst < 0.25, "the twist's torque does not carry the rear axle's moment");
}

fn rc_path(p: &crate::carphys::Physics) -> bool {
    new_rig(p).links.is_some()
}

// ------------------------------------------------------------ flex bars

/// The flex bars on every car that has one: the game's theta and force
/// from the hub bodies' up axes against evoview's FlexBar at the same
/// wheel travels (static, roll, twist = this axle rolled against the
/// other, bump, droop).
#[test]
#[ignore]
fn chassisxc_flexbar() {
    let (pkg, cars) = fleet();
    let mut worst = 0.0f64;
    let mut n = 0;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        for ax in 0..2 {
            let k = p.flexbar[ax];
            if k <= 0.0 {
                continue;
            }
            n += 1;
            let geo = &p.geo[ax];
            let ev = FlexBar::new(k, geo);
            let rc = new_rig(&p);
            let x0 = rc.x_static[ax * 2] - rc.x_ref[ax * 2];
            let mut out = Vec::new();
            for (name, xl, xr) in [("static", x0, x0), ("roll", x0 + 0.03, x0 - 0.03), ("twist", x0 - 0.02, x0 + 0.02), ("bump", x0 + 0.04, x0 + 0.04), ("droop", x0 - 0.05, x0 - 0.05)] {
                // the game: each side's hub body
                let (ul, ur) = match (geo.kind, geo.hinge) {
                    (SuspKind::TrailingArm, Some(hg)) => (game_arm_up(hg, xl, true), game_arm_up(hg, xr, false)),
                    // the axle: both suspensions' body is the one axle body
                    (SuspKind::Axle, _) => {
                        let track = p.track[ax].max(1.0);
                        let u = Quat::from_rotation_z(((xl - xr) / track).atan()) * Vec3::Y;
                        (u, u)
                    }
                    _ => (Vec3::Y, Vec3::Y),
                };
                let th = game_flex_theta(ul, ur);
                // + on each hub along the chassis' up; as a spring's (hub
                // down) that is minus
                let fg = -(th * k as f64 * 0.5);
                let fe = ev.map_or(0.0, |f| f.force(xl, xr)) as f64;
                let e = (fe - fg).abs() / (k as f64 * 0.001).max(1.0);
                worst = worst.max(e);
                out.push(format!("{name} ({:+.0} / {:+.0} mm): game {fg:+.1} N evoview {fe:+.1} N", xl * 1000.0, xr * 1000.0));
            }
            println!("CHASSISXC flexbar {car} {} {:?} k {k:.0} {}: {}", ["front", "rear"][ax], geo.kind, if ev.is_some() { "evoview FlexBar" } else { "evoview none" }, out.join(" | "));
        }
    }
    println!("CHASSISXC flexbar: {n} bars, worst |evoview - game| {worst:.3} (in 0.1 % of the stiffness x 1 m)");
    assert!(worst < 0.05, "flex bar force differs");
}

// ------------------------------------------------------------ boxes

/// The box colliders over a kerb edge, every car with boxes: the car
/// standing level, its floor lowered over a 30 mm kerb ridge (a 0.12 m
/// flat top, 45 deg flanks, across the car) put under each box between
/// the old 3 x 3 samples; static: the flat road at rest. The game's
/// contacts (ODE's box-trimesh collider, 4 a box, the 41 deg normal
/// filter) against what evoview's floor_ground finds and pushes.
#[test]
#[ignore]
fn chassisxc_boxes() {
    let (pkg, cars) = fleet();
    let (mut n, mut missed_old, mut bad) = (0, 0, Vec::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        if p.box_colliders.is_empty() {
            continue;
        }
        n += 1;
        let mut rc = new_rig(&p);
        rc.place(Vec3::ZERO, 0.0);
        let mut line = Vec::new();
        for i in 0..rc.boxes.len() {
            let b = rc.boxes[i];
            let (c0, rot0) = rc.box_pose(i);
            // the box's bottom-face centre in the world, at rest
            let bottom = c0 + rot0 * Vec3::new(0.0, -0.5 * b.size.y, 0.0);
            // the ridge a quarter of the box's length ahead of its centre
            // (between the old samples at the middle and the front edge)
            let zk = bottom.z + 0.25 * b.size.z;
            let top = 0.03f32;
            let ridge = move |_x: f32, z: f32| {
                let d = (z - zk).abs();
                if d < 0.06 { top } else if d < 0.06 + top { top - (d - 0.06) } else { 0.0 }
            };
            for (name, depth) in [("static", -1.0f32), ("kerb", 0.012)] {
                // the floor lowered so the ridge reaches `depth` into it
                let ground = if depth < 0.0 { ground_of(|_x, _z| 0.0) } else { ground_of(ridge) };
                let mut rc = new_rig(&p);
                rc.place(Vec3::ZERO, 0.0);
                if depth >= 0.0 {
                    let (c, rot) = rc.box_pose(i);
                    let low = c + rot * Vec3::new(0.0, -0.5 * b.size.y, 0.0);
                    rc.cg.y -= low.y - (top - depth);
                }
                // the game: the collider and the callback's filter
                let (c, rot) = rc.box_pose(i);
                let mut bm = BoxMesh::new(&rc.boxes);
                bm.update(&ground, rc.cg);
                let rt = rc.rot().transpose();
                let game: Vec<(Vec3, Vec3, f32)> = bm.contacts(i, c, rot).into_iter().filter(|(_, nn, d)| *d > 0.0 && (rt * *nn).y >= 0.75).collect();
                let gdepth = game.iter().map(|g| g.2).fold(0.0f32, f32::max);
                // evoview: floor_ground on this box alone (the others
                // lifted out of the way), the impulse it gave
                let keep = rc.boxes.clone();
                rc.boxes = vec![keep[i]];
                rc.box_mesh = None;
                let v0 = rc.v;
                let h0 = rc.floor_contacts;
                rc.floor_ground(&ground, DT);
                let hits = rc.floor_contacts - h0;
                let dv = (rc.v - v0).y;
                // the old 3 x 3 samples on the same pose
                let old: Vec<f32> = rc.floor_points().iter().filter_map(|&(_, q)| ground.probe(q.x, q.z, q.y + b.size.y.max(0.05)).map(|h| h.y - q.y)).filter(|d| *d > 0.0).collect();
                if name == "kerb" && old.is_empty() && !game.is_empty() {
                    missed_old += 1;
                }
                if (hits as usize != game.len()) || (game.is_empty() != (dv <= 0.0)) {
                    bad.push(format!("{car} box {i} {name}: game {} contacts (deepest {:.1} mm), evoview {hits} (dv {dv:+.4})", game.len(), gdepth * 1000.0));
                }
                line.push(format!("box {i} {name}: game {} contacts deepest {:.1} mm, evoview {hits} contacts dv {:+.4} m/s, old samples {}", game.len(), gdepth * 1000.0, dv, old.len()));
            }
        }
        println!("CHASSISXC boxes {car}: {}", line.join(" | "));
    }
    println!("CHASSISXC boxes: {n} cars, {missed_old} kerb cases the old samples missed; differences {bad:?}");
    assert!(bad.is_empty());
}

/// The ODE port's box-trimesh normal points out of the box (toward the
/// mesh) for (trimesh, box): BoxMesh turns it around. A box sunk 1 cm into
/// a flat ground must come back with up-pointing normals.
#[test]
fn chassisxc_boxmesh_normal() {
    let ground = ground_of(|_x, _z| 0.0);
    let b = crate::carphys::BoxCollider { center: Vec3::ZERO, size: Vec3::new(1.0, 0.05, 2.0), pitch: 0.0 };
    let mut bm = BoxMesh::new(&[b]);
    bm.update(&ground, Vec3::ZERO);
    let cs = bm.contacts(0, Vec3::new(0.1, 0.015, 0.2), Mat3::IDENTITY);
    assert!(!cs.is_empty() && cs.len() <= 4, "{cs:?}");
    for (p, nn, d) in &cs {
        assert!(nn.y > 0.99 && (*d - 0.01).abs() < 1e-3 && p.y.abs() < 0.03, "{cs:?}");
    }
}
