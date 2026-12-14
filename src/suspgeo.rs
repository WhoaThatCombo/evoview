//! Wheel kinematics cross-check (test only): see the module's tests.

use super::RigCar;
use crate::carphys::{Layout, SuspKind};

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

pub(super) fn fleet() -> (std::path::PathBuf, Vec<String>) {
    let pkg = pkg_path();
    let only: Vec<String> = crate::envc::var("EVOVIEW_XCHECK_CARS").map(|v| v.split(',').map(str::to_string).collect()).unwrap_or_default();
    let mut cars = crate::load::list_package(&pkg).expect("content.kspkg (set EVOVIEW_PKG)");
    cars.retain(|c| c.starts_with("ks_") && (only.is_empty() || only.contains(c)));
    cars.sort();
    (pkg, cars)
}

pub(super) fn kind_name(g: &crate::carphys::Geometry) -> String {
    match (g.kind, g.layout.as_deref()) {
        (SuspKind::DoubleWishbone, _) => if g.coil.is_some() { "dw_coil(8)".into() } else { "dw(2)".into() },
        (SuspKind::Strut, _) => if g.thrust.is_some() { "strut_ml(9)".into() } else { "strut(3)".into() },
        (SuspKind::Axle, _) => "axle(4)".into(),
        (SuspKind::TrailingArm, _) => "trailing(6)".into(),
        (SuspKind::MultiLink, Some(Layout::MultiLink(r))) => format!("ml_old(5,{} rods)", r.len()),
        (SuspKind::MultiLink, _) => if g.ml_new.is_some() { "ml_new(7)".into() } else { "ml_new(7,no balls)".into() },
        (SuspKind::None, _) => "none".into(),
    }
}

#[test]
#[ignore]
fn suspgeo_inventory() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let links = {
            let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
            let c = [glam::Vec3::new(-tf / 2.0, 0.33, wb / 2.0), glam::Vec3::new(tf / 2.0, 0.33, wb / 2.0), glam::Vec3::new(-tr / 2.0, 0.33, -wb / 2.0), glam::Vec3::new(tr / 2.0, 0.33, -wb / 2.0)];
            RigCar::new(&p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3]).links.is_some()
        };
        println!("SUSPGEO-INV {car} front {} rear {} steer {} links {links}", kind_name(&p.geo[0]), kind_name(&p.geo[1]), p.geo[0].steer.is_some());
    }
}

pub(super) fn new_rig(p: &crate::carphys::Physics) -> RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let c = [glam::Vec3::new(-tf / 2.0, r, wb / 2.0), glam::Vec3::new(tf / 2.0, r, wb / 2.0), glam::Vec3::new(-tr / 2.0, r, -wb / 2.0), glam::Vec3::new(tr / 2.0, r, -wb / 2.0)];
    RigCar::new(p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

/// The game's wheel pose at travel `y` (m over the design point) and a
/// road-wheel steer command `cmd` (rad, + to +x), transcribed: the steer
/// setters (20260907 DW FUN_1424360e0 / strut FUN_14241cea0 / strut
/// multilink FUN_142424b80 / multilink-new FUN_142432290; 20261209
/// FUN_1426ad8b0) put the rack's rod's body anchor at its build position
/// + x (damage + steer + sign(hub x) sign(rod's hub z) toeOutLinear) - the
/// steer -linearSteerRodRatio x the road-wheel degrees from FUN_14268cb40,
/// here taken the way that turns the wheel the commanded way - and ODE's
/// joints (rods keeping their build lengths, the strut's ball + slider,
/// the trailing arm's hinges) put the hub where they close; the tyre's
/// camber is static_camber on that hub's lean. Returns (yaw, camber) in
/// RigCar::kin_pose's terms.
pub(super) fn game_pose(p: &crate::carphys::Physics, href: glam::Vec3, k: usize, y: f32, cmd: f32, rpr0: f32) -> Option<(f32, f32)> {
    let ax = k / 2;
    let def = p.geo[ax].kin.as_deref()?;
    let def = if href.x > 0.0 { def.mirrored() } else { def.clone() };
    let hub_z = def.tie_hub()?.z;
    let s0 = |v: f32| if v > 0.0 { 1.0 } else if v < 0.0 { -1.0 } else { 0.0 };
    let lin = p.align_design[ax].map_or(p.geo[ax].toe_out_linear, |a| a.1);
    let toe = s0(href.x) * (if hub_z < 0.0 { -1.0 } else { 1.0 }) * lin;
    let rod = if p.rod_ratio == 0.0 { 0.003 } else { p.rod_ratio.abs() };
    let steer = if ax == 0 { rod * cmd.to_degrees() * s0(rpr0) } else { 0.0 };
    let mut u = [0.0; 6];
    def.pose(0.0, (toe + steer) as f64, -href, &mut u)?;
    let q = def.pose(y as f64, (toe + steer) as f64, -href, &mut u)?;
    let (yaw, roll) = crate::suspkin::yaw_roll(q);
    let cam = p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0).to_radians();
    Some((yaw as f32, cam + if k % 2 == 1 { -roll as f32 } else { roll as f32 }))
}

/// the rack's m per yaw radian at the design point, by the game's pose
pub(super) fn game_rpr(p: &crate::carphys::Physics, href: glam::Vec3, k: usize) -> Option<f32> {
    let ax = k / 2;
    let def = p.geo[ax].kin.as_deref()?;
    let def = if href.x > 0.0 { def.mirrored() } else { def.clone() };
    let mut u = [0.0; 6];
    let a = crate::suspkin::yaw_roll(def.pose(0.0, 1e-4, -href, &mut u)?).0;
    let mut u = [0.0; 6];
    let b = crate::suspkin::yaw_roll(def.pose(0.0, -1e-4, -href, &mut u)?).0;
    Some((2e-4 / (a - b)) as f32)
}

/// `cargo test --release suspgeo_kin -- --ignored --nocapture`: every car
/// off the rods, each wheel over travel -80..80 mm x the steer command
/// -lock..lock: the game's pose (game_pose) against evoview's before (the
/// commanded angle + the setup's toe and camber with first-order gains)
/// and now (RigCar::kin_pose).
#[test]
#[ignore]
fn suspgeo_kin() {
    let (pkg, cars) = fleet();
    let (mut n, mut n_bad_before, mut n_bad_now) = (0, 0, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut rc = new_rig(&p);
        if rc.links.is_some() {
            continue;
        }
        n += 1;
        let lock = rc.max_steer;
        let (mut wb, mut wn) = ([0.0f32; 2], [0.0f32; 2]);
        let (mut cb_b, mut cb_n) = ([0.0f32; 2], [0.0f32; 2]);
        let mut notes = Vec::new();
        let mut ratio = [[0.0f32; 2]; 2];
        let mut static_line = Vec::new();
        for k in 0..4 {
            let ax = k / 2;
            let href = rc.anchor[k] - rc.cg_local;
            let Some(rpr) = game_rpr(&p, href, k) else {
                if p.geo[ax].kin.is_some() || k < 2 {
                    notes.push(format!("{} no game pose ({})", ["FR", "FL", "RR", "RL"][k], kind_name(&p.geo[ax])));
                }
                continue;
            };
            if rc.kin[k].is_none() {
                notes.push(format!("{} no table", ["FR", "FL", "RR", "RL"][k]));
            }
            // the hub at rest sits ys off its design point
            let ys = rc.x_static[k] - rc.x_ref[k];
            let cmds: Vec<f32> = if ax == 0 { [-1.0, -0.5, -0.25, -0.1, 0.0, 0.1, 0.25, 0.5, 1.0].iter().map(|f| f * lock).collect() } else { vec![0.0] };
            for &cmd in &cmds {
                for i in -4..=4 {
                    let y = ys + i as f32 * 0.02;
                    let Some((yg, cg)) = game_pose(&p, href, k, y, cmd, rpr) else { continue };
                    // before: the commanded angle + the setup's toe and
                    // camber at rest, first-order gains about it
                    let toe_k = rc.toe[ax] + rc.toe_gain[ax] * (y - ys);
                    let yb = if ax == 0 { cmd } else { 0.0 } + if k % 2 == 1 { -toe_k } else { toe_k };
                    let cbb = rc.camber[ax] + rc.camber_gain[ax] * (y - ys);
                    wb[ax] = wb[ax].max((yb - yg).abs());
                    cb_b[ax] = cb_b[ax].max((cbb - cg).abs());
                    if ax == 0 {
                        rc.steer = cmd;
                    }
                    if let Some((yn, cn)) = rc.kin_pose(k, y) {
                        wn[ax] = wn[ax].max((yn - yg).abs());
                        cb_n[ax] = cb_n[ax].max((cn - cg).abs());
                    } else {
                        wn[ax] = wn[ax].max((yb - yg).abs());
                        cb_n[ax] = cb_n[ax].max((cbb - cg).abs());
                    }
                }
            }
            rc.steer = 0.0;
            if ax == 0 {
                // commanded -> actual: the slope over +-10 % of lock
                let a = game_pose(&p, href, k, ys, 0.1 * lock, rpr).map(|v| v.0);
                let b = game_pose(&p, href, k, ys, -0.1 * lock, rpr).map(|v| v.0);
                if let (Some(a), Some(b)) = (a, b) {
                    ratio[0][k] = (a - b) / (0.2 * lock);
                }
                rc.steer = 0.1 * lock;
                let a = rc.kin_pose(k, ys).map_or(0.1 * lock, |v| v.0);
                rc.steer = -0.1 * lock;
                let b = rc.kin_pose(k, ys).map_or(-0.1 * lock, |v| v.0);
                rc.steer = 0.0;
                ratio[1][k] = (a - b) / (0.2 * lock);
            }
            if k % 2 == 0 {
                if let Some((yg, cg)) = game_pose(&p, href, k, ys, 0.0, rpr) {
                    static_line.push(format!("{} at rest ({:+.0} mm off design) toe-in {:+.3} camber {:+.2} deg (setup f3 {:+.3} f2 {:+.2})", ["front", "rear"][ax], ys * 1000.0, yg.to_degrees(), cg.to_degrees(), rc.toe[ax].to_degrees(), rc.camber[ax].to_degrees()));
                }
            }
        }
        let bad_b = wb.iter().chain(cb_b.iter()).any(|v| v.to_degrees() > 0.05);
        let bad_n = wn.iter().chain(cb_n.iter()).any(|v| v.to_degrees() > 0.05);
        n_bad_before += bad_b as usize;
        n_bad_now += bad_n as usize;
        println!(
            "SUSPGEO-KIN {car} {} / {} | ratio commanded->actual FR/FL game {:.3}/{:.3} before 1.000/1.000 now {:.3}/{:.3} | max |yaw diff| front/rear before {:.3}/{:.3} now {:.4}/{:.4} deg | camber before {:.3}/{:.3} now {:.4}/{:.4} deg | {} | {}",
            kind_name(&p.geo[0]),
            kind_name(&p.geo[1]),
            ratio[0][0], ratio[0][1], ratio[1][0], ratio[1][1],
            wb[0].to_degrees(), wb[1].to_degrees(), wn[0].to_degrees(), wn[1].to_degrees(),
            cb_b[0].to_degrees(), cb_b[1].to_degrees(), cb_n[0].to_degrees(), cb_n[1].to_degrees(),
            static_line.join("; "),
            notes.join("; ")
        );
    }
    println!("SUSPGEO-KIN: {n} cars off the rods, {n_bad_before} differ > 0.05 deg before, {n_bad_now} now");
}

/// `cargo test --release suspgeo_links -- --ignored --nocapture`: the cars
/// on the ODE rods (rigwish::Links), the chassis held still (1e7 kg, its
/// weight carried), each hub pulled to a height by a stiff damped spring
/// and the rack set, stepped until it settles; its yaw and camber against
/// the game's pose at the height it reached (game_pose).
#[test]
#[ignore]
fn suspgeo_links() {
    use glam::{Quat, Vec3};
    let (pkg, cars) = fleet();
    let (mut n, mut n_bad) = (0, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        let Some(mut l) = rc.links else { continue };
        n += 1;
        let big = 1e7f32;
        l.set_mass(big, rc.inertia * (big / rc.mass));
        let share = l.torsion_params().map(|t| t.2);
        l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
        let lock = rc.max_steer;
        let (mut wy, mut wc) = ([0.0f32; 2], [0.0f32; 2]);
        let mut worst = String::new();
        let mut ratio = [0.0f32; 2];
        // (wheel height, the rig's spring travel) per corner at the steer 0
        let mut trav: [Vec<(f32, f32)>; 4] = Default::default();
        // the wheel centres' heights, and whether the bar takes them now
        let mut wx: [Vec<(f32, f32)>; 4] = Default::default();
        let mut arbw = [false; 4];
        let mut coil = [false; 4];
        let dt = 0.0015;
        // the chassis' turn: the hubs are measured in its frame (the 1e7 kg
        // body still turns slowly under the joints' reactions - the strut
        // bodies' weight - over the sweep's 30 s)
        let mut cq = Quat::IDENTITY;
        for &cmd in &[0.0f32, -0.5, 0.5, -1.0, 1.0, 0.1, -0.1] {
            let cmd = cmd * lock;
            l.set_wheel_angles([cmd * rc.rack_gain[0], cmd * rc.rack_gain[1], 0.0, 0.0]);
            for i in [0i32, -2, -4, 2, 4] {
                for _ in 0..400 {
                    let kin = l.kin();
                    let mut f_hub = [Vec3::ZERO; 4];
                    for k in 0..4 {
                        // about the rest, x_static - x_ref off the design
                        let yt = rc.x_static[k] - rc.x_ref[k] + i as f32 * 0.02;
                        let y = (kin[k].hub - kin[k].href).y;
                        let m = rc.m_unsprung[k / 2];
                        f_hub[k] = Vec3::Y * (2e5 * (yt - y) - 2.0 * (2e5 * m).sqrt() * kin[k].v.y + m * 9.806);
                    }
                    let up = Vec3::Y * 9.806 * big;
                    let fb = match share {
                        Some(s) => [up * s, up * (1.0 - s)],
                        None => [up, Vec3::ZERO],
                    };
                    cq = l.step(fb, [Vec3::ZERO; 2], &f_hub, &[Vec3::ZERO; 4], dt).1;
                }
                let kin = l.kin();
                let ci = cq.inverse();
                for k in 0..4 {
                    let ax = k / 2;
                    let href = rc.anchor[k] - rc.cg_local;
                    let y = (ci * (kin[k].hub - kin[k].href)).y;
                    let rot = glam::Mat3::from_quat(ci) * kin[k].rot;
                    let Some(rpr) = game_rpr(&p, href, k) else { continue };
                    let Some((yg, cg)) = game_pose(&p, href, k, y, if ax == 0 { cmd } else { 0.0 }, rpr) else { continue };
                    if cmd == 0.0 {
                        trav[k].push((y, kin[k].travel - rc.x_static[k]));
                        wx[k].push((y, kin[k].wheel_x - rc.x_static[k]));
                        arbw[k] = kin[k].arb_wheel;
                        coil[k] = kin[k].per_wheel != 1.0;
                    }
                    let f = rot * Vec3::Z;
                    let yaw = f.x.atan2(f.z);
                    let roll = (rot * Vec3::X).y.clamp(-1.0, 1.0).asin();
                    let cam = rc.camber[ax] + if k % 2 == 1 { -roll } else { roll };
                    if crate::envc::var_os("SUSPGEO_TRACE").is_some() && k == 0 {
                        println!("TRACE cmd {:+.2} y {:+.1} mm: ODE yaw {:+.3} cam {:+.3} game {:+.3} {:+.3}", cmd.to_degrees(), y * 1000.0, yaw.to_degrees(), cam.to_degrees(), yg.to_degrees(), cg.to_degrees());
                    }
                    if (yaw - yg).abs() > wy[ax] {
                        wy[ax] = (yaw - yg).abs();
                        if ax == 0 {
                            worst = format!("worst front yaw at {:.0} mm cmd {:.1} deg: ODE {:.3} game {:.3}", y * 1000.0, cmd.to_degrees(), yaw.to_degrees(), yg.to_degrees());
                        }
                    }
                    wc[ax] = wc[ax].max((cam - cg).abs());
                    if i == 0 && ax == 0 && (cmd - 0.1 * lock).abs() < 1e-6 {
                        ratio[k] += yaw;
                    }
                    if i == 0 && ax == 0 && (cmd + 0.1 * lock).abs() < 1e-6 {
                        ratio[k] -= yaw;
                    }
                }
            }
        }
        // the anti-roll bar: the game (FUN_142697a20 / FUN_142406040) pushes
        // k x (the wheel centres' height difference) on each hub at its
        // centre along the chassis' up; the rig puts k x (the travel
        // difference) on the coilover line (x 1 / motion ratio). On a
        // 1-dof hub the two act alike through the force on the travel only:
        // game k dy, rig k dx (d travel / dy). Their ratio for a roll of
        // +-40 mm and +-80 mm, and in heave +40 mm with the other wheel at 0
        let mut arb_note = Vec::new();
        for k in [0usize, 2] {
            if !coil[k] && !coil[k + 1] {
                continue;
            }
            let t = |k: usize, y: f32| -> Option<(f32, f32)> {
                let v = if arbw[k] { &wx[k] } else { &trav[k] };
                let mut v: Vec<(f32, f32)> = v.clone();
                v.sort_by(|a, b| a.0.total_cmp(&b.0));
                let i = v.windows(2).position(|w| w[0].0 <= y && y <= w[1].0).or(if y < v.first()?.0 { Some(0) } else { Some(v.len() - 2) })?;
                let (a, b) = (v[i], v[i + 1]);
                let m = (b.1 - a.1) / (b.0 - a.0);
                Some((a.1 + (y - a.0) * m, m))
            };
            let ys = rc.x_static[k] - rc.x_ref[k];
            if arbw[k] {
                arb_note.push(format!("{} bar on the wheel centres (the game's):", ["front", "rear"][k / 2]));
            }
            for (yl, yr) in [(0.04f32, -0.04f32), (0.08, -0.08), (0.04, 0.0)] {
                if let (Some((xl, ml)), Some((xr, mr))) = (t(k + 1, ys + yl), t(k, ys + yr)) {
                    // the force on each wheel's travel
                    let (g, e) = (yl - yr, xl - xr);
                    arb_note.push(format!("{} roll {:+.0}/{:+.0} mm: rig/game on L {:.3} R {:.3}", ["front", "rear"][k / 2], yl * 1000.0, yr * 1000.0, e * ml / g, e * mr / g));
                }
            }
        }
        let bad = wy.iter().chain(wc.iter()).any(|v| v.to_degrees() > 0.05);
        n_bad += bad as usize;
        if !arb_note.is_empty() {
            println!("SUSPGEO-ARB {car} {}", arb_note.join("; "));
        }
        println!(
            "SUSPGEO-LINKS {car}{} {} / {} | ODE commanded->actual FR/FL {:.3}/{:.3} | max |yaw ODE - game| front/rear {:.4}/{:.4} deg, camber {:.4}/{:.4} deg | {worst}",
            if bad { " DIFF" } else { "" },
            kind_name(&p.geo[0]),
            kind_name(&p.geo[1]),
            ratio[0] / (0.2 * lock),
            ratio[1] / (0.2 * lock),
            wy[0].to_degrees(),
            wy[1].to_degrees(),
            wc[0].to_degrees(),
            wc[1].to_degrees()
        );
    }
    println!("SUSPGEO-LINKS: {n} cars on the rods, {n_bad} differ > 0.05 deg");
}

#[test]
#[ignore]
fn suspgeo_design_dbg() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        for k in [0usize, 2] {
            let ax = k / 2;
            let href = rc.anchor[k] - rc.cg_local;
            let Some(def) = p.geo[ax].kin.as_deref() else { continue };
            let mut u = [0.0; 6];
            let q0 = def.pose(0.0, 0.0, -href, &mut u).map(crate::suspkin::yaw_roll);
            println!(
                "SUSPGEO-DBG {car} {} {} data camber {} toe_lin {} rim {} | setup align (f2,f3) {:?} design (f5,f6) {:?} | pose at rack 0: yaw {:?} roll {:?} deg | toe_x {} rpr {:?} links {}",
                ["front", "rear"][ax],
                kind_name(&p.geo[ax]),
                p.geo[ax].static_camber,
                p.geo[ax].toe_out_linear,
                p.geo[ax].rim_offset,
                p.align[ax],
                p.align_design[ax],
                q0.map(|v| v.0.to_degrees()),
                q0.map(|v| v.1.to_degrees()),
                rc.kin_toe_x[k],
                rc.kin[k].as_ref().map(|t| t.rpr),
                rc.links.is_some()
            );
            // where the setup's (f2, f3) come out of (f5, f6): the travel
            // whose camber is f2
            let rpr = game_rpr(&p, href, k).unwrap_or(0.0);
            let mut best = (f32::MAX, 0.0, 0.0, 0.0);
            for i in -300..=300 {
                let y = i as f32 * 0.0005;
                if let Some((yaw, cb)) = game_pose(&p, href, k, y, 0.0, rpr) {
                    let want = p.align[ax].map_or(0.0, |a| a.0).to_radians();
                    if (cb - want).abs() < best.0 {
                        best = ((cb - want).abs(), y, yaw.to_degrees(), cb.to_degrees());
                    }
                }
            }
            println!("SUSPGEO-DBG2 {car} {}: camber f2 at travel {:+.1} mm (miss {:.3} deg), toe-in there {:+.3} (f3 {:+.3})", ["front", "rear"][ax], best.1 * 1000.0, best.0.to_degrees(), best.2, p.align[ax].map_or(0.0, |a| a.1));
        }
    }
}

/// The spring over one 3 ms game step: the game computes the coilover's
/// force once a step from the travel at its start and ODE carries it over
/// the step (FUN_142236d40 calls the suspension update once per car step);
/// the rig ran two 1.5 ms substeps, the second at the travel x0 + v dt / 2.
/// The step's mean force on the hub: game F(x0), rig before the mean of the
/// two, now F(x0) held. Over the fleet at rest and 30 mm into bump, hub
/// speeds 0.1 / 0.3 / 1 m/s.
#[test]
#[ignore]
fn suspgeo_spring() {
    let (pkg, cars) = fleet();
    let dt_sub = super::DT / super::SUB as f32;
    let (mut worst_b, mut worst_n, mut worst_car) = (0.0f32, 0.0f32, String::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        let mut line = Vec::new();
        for ax in 0..2 {
            let k = ax * 2;
            let f = |x: f32| -> f32 {
                let (cx, m) = rc.spring_tab[ax].as_deref().map_or((x * rc.mr[ax], rc.mr[ax]), |t| crate::suspkin::comp_at(t, x));
                rc.coil[ax].force(cx, 0.0).0 * m
            };
            let load = f(rc.x_static[k]).abs().max(1.0);
            let (mut db, mut dn) = (0.0f32, 0.0f32);
            for x0 in [rc.x_static[k], rc.x_static[k] + 0.03] {
                for v in [0.1f32, 0.3, 1.0, -0.1, -0.3, -1.0] {
                    let game = f(x0);
                    let before = 0.5 * (f(x0) + f(x0 + v * dt_sub));
                    let now = f(x0);
                    db = db.max((before - game).abs());
                    dn = dn.max((now - game).abs());
                }
            }
            line.push(format!("{} max |mean force - game| before {:.1} N ({:.2}% of the static load) now {:.1} N", ["front", "rear"][ax], db, 100.0 * db / load, dn));
            if 100.0 * db / load > worst_b {
                worst_b = 100.0 * db / load;
                worst_car = car.clone();
            }
            worst_n = worst_n.max(dn);
        }
        println!("SUSPGEO-SPRING {car} {}", line.join("; "));
    }
    println!("SUSPGEO-SPRING: worst before {worst_b:.2}% of the static load ({worst_car}), now {worst_n:.3} N");
}

/// `cargo test --release suspgeo_dwcoil_mr -- --ignored --nocapture`: the
/// double wishbone coilover's motion ratio on the explicit integrator
/// (Geometry::motion_ratio: the lower ball joint's vertical motion, first
/// order at the design point) against the linkage moved through its travel
/// as the game's joints hold it (suspkin: the four arm rods and the tie
/// rod, the coilover's bottom riding the lower arm), per wheel (hub)
/// travel, at the design point and at the car's rest.
#[test]
#[ignore]
fn suspgeo_dwcoil_mr() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        let mut line = Vec::new();
        for ax in 0..2 {
            let g = &p.geo[ax];
            if g.coil.is_none() || g.kind != SuspKind::DoubleWishbone {
                continue;
            }
            let t = g.dw_coil_table();
            let k = ax * 2;
            let xs = rc.x_static[k];
            match t {
                Some(t) => {
                    let (_, m0) = crate::suspkin::comp_at(&t, 0.0);
                    let (_, ms) = crate::suspkin::comp_at(&t, xs);
                    let (_, mb) = crate::suspkin::comp_at(&t, xs + 0.02);
                    let rig = rc.spring_tab[ax].as_deref().map_or(rc.mr[ax], |t| crate::suspkin::comp_at(t, xs).1);
                    line.push(format!("{} motion_ratio() {:.3}, rig at rest {:.3} (explicit {}) | linkage dl/dy at design {:.3}, at rest ({:+.1} mm) {:.3}, 20 mm into bump {:.3} | wheel rate motion_ratio()/linkage {:.3}, rig/linkage {:.3}",
                        ["front", "rear"][ax], g.motion_ratio(), rig, rc.links.is_none(), m0, xs * 1e3, ms, mb, (g.motion_ratio() / ms).powi(2), (rig / ms).powi(2)));
                }
                None => line.push(format!("{} linkage did not close", ["front", "rear"][ax])),
            }
        }
        if !line.is_empty() {
            println!("DWCOIL-MR {car} {} / {} | {}", kind_name(&p.geo[0]), kind_name(&p.geo[1]), line.join(" | "));
        }
    }
}

/// `cargo test --release aeroheight_map -- --ignored --nocapture`: the body
/// aero maps' response to the ride (diagnostic): the axle loads and drag
/// (N at 230 km/h, the live change from the setup's heights, lapsim
/// AeroMaps::delta, no yaw / pitch terms) on a grid of front / rear map
/// heights (mm), and the slopes per mm about EVOVIEW_AEROMAP_AT=fh,rh.
#[test]
#[ignore]
fn aeroheight_map() {
    let (pkg, cars) = fleet();
    let v2 = (230.0f32 / 3.6).powi(2);
    let at: Vec<f32> = crate::envc::var("EVOVIEW_AEROMAP_AT").ok().map(|s| s.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_default();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(m) = crate::lapsim::aero_maps(&mut vfs, &p) else { continue };
        let n = m.gains.len();
        let z = vec![0.0f32; n];
        let d = |fh: f32, rh: f32| m.delta(fh, rh, &z, &z).map(|x| x * v2);
        println!("AEROMAP {car}: setup heights {:?} mm, {} points, at 230 km/h, N (front axle, rear axle, drag) less the setup heights':", m.h0, n);
        for fh in [30.0f32, 35.0, 40.0, 45.0, 50.0, 55.0] {
            let row: Vec<String> = [35.0f32, 40.0, 45.0, 50.0, 55.0, 60.0, 70.0].iter().map(|&rh| {
                let x = d(fh, rh);
                format!("r{rh:.0}: {:+.0}/{:+.0}/{:+.0}", x[0], x[1], x[2])
            }).collect();
            println!("  f{fh:.0} | {}", row.join(" | "));
        }
        if at.len() == 2 {
            let (fh, rh) = (at[0], at[1]);
            let (a, bf, br) = (d(fh, rh), d(fh + 1.0, rh), d(fh, rh + 1.0));
            println!("  about f {fh} r {rh}: front +1 mm -> {:+.1} / {:+.1} / {:+.1} N, rear +1 mm -> {:+.1} / {:+.1} / {:+.1} N",
                bf[0] - a[0], bf[1] - a[1], bf[2] - a[2], br[0] - a[0], br[1] - a[1], br[2] - a[2]);
        }
    }
}
