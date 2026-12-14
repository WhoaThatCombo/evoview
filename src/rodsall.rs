//! Every suspension type on the ODE rods (EVOVIEW_RODS_ALL, rigwish.rs):
//! cross-checks of the strut, strut multilink and new multilink builds
//! against the game's joints as transcribed (suspkin.rs; suspgeo.rs's
//! game_pose). Test only.

use super::suspgeo::{fleet, game_pose, game_rpr, kind_name, new_rig};
use crate::carphys::SuspKind;
use glam::{DVec3, Quat, Vec3};

/// the axle's layout is one the rods did not build before this port
fn new_kind(g: &crate::carphys::Geometry) -> bool {
    // EVOVIEW_RODSALL_ANY=1: every layout (the wishbones too), for
    // comparison
    if crate::envc::var("EVOVIEW_RODSALL_ANY").is_ok_and(|v| v == "1") {
        return true;
    }
    match g.kind {
        SuspKind::Strut => true,
        SuspKind::MultiLink => g.layout.is_none(),
        _ => false,
    }
}

/// The tyre's lowest point on flat ground: the wheel centre plus the radius
/// down the wheel's plane (its axis `a`).
fn contact(c: DVec3, a: DVec3, r: f64) -> DVec3 {
    let d = -DVec3::Y - a * a.dot(-DVec3::Y);
    c + d.normalize_or_zero() * r
}

/// `cargo test --release rodsall_links -- --ignored --nocapture`: each car
/// whose front or rear is a strut, strut multilink or new multilink, on the
/// rods with the chassis held still (1e7 kg, its weight carried), each hub
/// pulled to a height (-80..80 mm about the rest by 20) by a stiff damped
/// spring with the rack set, stepped until it settles. Against the game's
/// joints (suspkin, suspgeo::game_pose) at the height it reached: (1) the
/// wheel's yaw and camber over travel and steer; (2) the spring's
/// compression against the transcribed spring table (carStrut ->
/// tyreStrut, car_coilover -> bottom_coilover or the attached link's
/// point: Geometry::spring); (3) the kinematic roll centre - the line from
/// the contact patch perpendicular to its path through travel, crossing
/// the centre line (a lateral force there jacks the body by F x its
/// slope) - at the rest height; (4) the wheel rate (spring + stops, N/m at
/// the wheel) from the coilover's force on the rods' travel, against the
/// table's.
#[test]
#[ignore]
fn rodsall_links() {
    let (pkg, cars) = fleet();
    let (mut n, mut n_bad) = (0, 0);
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        if !(new_kind(&p.geo[0]) || new_kind(&p.geo[1])) || crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v != *car) {
            continue;
        }
        let mut rc = new_rig(&p);
        let Some(mut l) = rc.links.take() else {
            println!("RODSALL-LINKS {car} {} / {} | NOT ON THE RODS", kind_name(&p.geo[0]), kind_name(&p.geo[1]));
            n_bad += 1;
            continue;
        };
        n += 1;
        if crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v == *car) {
            for ax in 0..2 {
                println!("TRACE {car} axle {ax} kin {:?} coil {:?} low {:?} thrust {:?}", p.geo[ax].kin, p.geo[ax].coil_line, p.geo[ax].low, p.geo[ax].thrust);
            }
        }
        let big = 1e7f32;
        l.set_mass(big, rc.inertia * (big / rc.mass));
        let share = l.torsion_params().map(|t| t.2);
        l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
        let lock = rc.max_steer;
        let (mut wy, mut wc, mut wsp) = ([0.0f32; 2], [0.0f32; 2], [0.0f32; 2]);
        // the same over the whole sweep, past the bump stops too
        let (mut wy_all, mut wc_all) = ([0.0f32; 2], [0.0f32; 2]);
        let dt = 0.0015;
        // the chassis' pose: the hubs are measured in its frame (it turns
        // slowly under the strut bodies' weight, the joints' reactions)
        let (mut cp, mut cq) = (Vec3::ZERO, Quat::IDENTITY);
        // the sweep stops 20 mm into the bump stop: past it a linkage can
        // run through a dead point (the 718 GT4 RS rear's toe link at +107
        // mm, 60 mm into the stop) and come out on the other branch, the
        // game's joints alike
        let y_top: [f32; 4] = [0, 1, 2, 3].map(|k| {
            let ax = k / 2;
            let lim = rc.coil[ax].stop_up.range + 0.02;
            let comp = |y: f32| p.geo[ax].spring.as_deref().map_or(y * l_mr(&rc, ax), |t| crate::suspkin::comp_at(t, y).0);
            let mut y = rc.x_static[k] - rc.x_ref[k];
            while y < 0.3 && comp(y) < lim {
                y += 0.001;
            }
            y
        });
        // the rack moves to each command over 0.6 s (a hand on the wheel,
        // not a step: a lock-to-lock jump in one step with the hub 30 mm
        // into the bump stop turns the Delta's front strut through its dead
        // point onto the other branch)
        let mut prev = 0.0f32;
        for &cmd in &[0.0f32, 0.1, -0.1, -0.5, 0.5, -1.0, 1.0, 0.1, -0.1, 0.0] {
            let cmd = cmd * lock;
            let prev_cmd = std::mem::replace(&mut prev, cmd);
            for i in [0i32, -1, -2, -3, -4, 1, 2, 3, 4] {
                for step in 0..800 {
                    if i == 0 {
                        let c = prev_cmd + (cmd - prev_cmd) * (step as f32 / 400.0).min(1.0);
                        l.set_wheel_angles([c * rc.rack_gain[0], c * rc.rack_gain[1], 0.0, 0.0]);
                    }
                    let kin = l.kin();
                    let mut f_hub = [Vec3::ZERO; 4];
                    for k in 0..4 {
                        let yt = (rc.x_static[k] - rc.x_ref[k] + i as f32 * 0.02).min(y_top[k]);
                        let y = (kin[k].hub - kin[k].href).y;
                        let m = rc.m_unsprung[k / 2];
                        f_hub[k] = Vec3::Y * (2e5 * (yt - y) - 2.0 * (2e5 * m).sqrt() * kin[k].v.y + m * 9.806);
                    }
                    let up = Vec3::Y * 9.806 * big;
                    let fb = match share {
                        Some(s) => [up * s, up * (1.0 - s)],
                        None => [up, Vec3::ZERO],
                    };
                    (cp, cq) = {
                        let s = l.step(fb, [Vec3::ZERO; 2], &f_hub, &[Vec3::ZERO; 4], dt);
                        (s.0, s.1)
                    };
                }
                let kin = l.kin();
                if crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v == *car) {
                    println!("TRACE {car} cmd {cmd:+.3} i {i} chassis {:?} strut errors (corner, turn deg, off line mm, ball gap mm) {:?}", cq.to_euler(glam::EulerRot::YXZ), l.strut_test());
                }
                for k in 0..4 {
                    let ax = k / 2;
                    if !new_kind(&p.geo[ax]) {
                        continue;
                    }
                    let href = rc.anchor[k] - rc.cg_local;
                    let ci = cq.inverse();
                    let y = (ci * (kin[k].hub - kin[k].href)).y;
                    let rot = glam::Mat3::from_quat(ci) * kin[k].rot;
                    let Some(rpr) = game_rpr(&p, href, k) else { continue };
                    let gcmd = if ax == 0 { cmd } else { 0.0 };
                    let Some((yg, cg)) = game_pose(&p, href, k, y, gcmd, rpr) else { continue };
                    let f = rot * Vec3::Z;
                    let yaw = f.x.atan2(f.z);
                    let roll = (rot * Vec3::X).y.clamp(-1.0, 1.0).asin();
                    let cam = rc.camber[ax] + if k % 2 == 1 { -roll } else { roll };
                    if crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v == *car) {
                        println!("TRACE {car} k{k} cmd {cmd:+.3} y {:+.4} yaw ODE {:+.3} game {:+.3} camber ODE {:+.3} game {:+.3}", y, yaw.to_degrees(), yg.to_degrees(), cam.to_degrees(), cg.to_degrees());
                    }
                    wy_all[ax] = wy_all[ax].max((yaw - yg).abs());
                    wc_all[ax] = wc_all[ax].max((cam - cg).abs());
                    // within the coilover's travel: the bump stops' ranges
                    // (+5 mm into them)
                    let comp_now = (kin[k].travel - rc.x_ref[k]) * l_mr(&rc, ax);
                    let co = &rc.coil[ax];
                    let in_range = comp_now <= co.stop_up.range + 0.005 && comp_now >= -co.stop_down.range - 0.005;
                    if crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v == *car) {
                        println!("TRACE {car} k{k} cmd {cmd:+.3} y {y:+.4} compression {:.1} mm (stops at {:.1} / -{:.1}) dyaw {:+.3} dcamber {:+.3}", comp_now * 1e3, co.stop_up.range * 1e3, co.stop_down.range * 1e3, (yaw - yg).to_degrees(), (cam - cg).to_degrees());
                    }
                    if in_range {
                        wy[ax] = wy[ax].max((yaw - yg).abs());
                        wc[ax] = wc[ax].max((cam - cg).abs());
                    }
                    if cmd != 0.0 {
                        continue;
                    }
                    let comp_ode = (kin[k].travel - rc.x_ref[k]) * l_mr(&rc, ax);
                    let comp_tab = p.geo[ax].spring.as_deref().map_or(f32::NAN, |t| crate::suspkin::comp_at(t, y).0);
                    if crate::envc::var("EVOVIEW_RODSALL_TRACE").is_ok_and(|v| v == *car) {
                        println!("TRACE {car} k{k} spring y {y:+.4} compression ODE {:.2} table {:.2} mm", comp_ode * 1e3, comp_tab * 1e3);
                    }
                    if comp_ode <= co.stop_up.range + 0.005 {
                        wsp[ax] = wsp[ax].max((comp_ode - comp_tab).abs());
                    }
                }
            }
        }
        // About the rest, held at -5 / 0 / +5 mm and then at 0 with a
        // sideways force of 500 N (EVOVIEW_RODSALL_FLAT; small enough to
        // stay linear: at 4 kN the hub moves mm and the path's slope with
        // it) at each contact patch (towards the car's
        // centre, as the outer wheel's in a turn): per corner the height,
        // the contact patch's x (chassis frame) and the coilover's
        // compression. The contact patch's path per travel gives the
        // kinematic roll centre (the line from the patch perpendicular to
        // its path, crossing the centre line); the force at the patch then
        // lifts the hub by F x that slope / k on the holding spring when
        // the joints carry it the way the kinematics say.
        l.set_wheel_angles([0.0; 4]);
        let mut held = [[(0.0f32, 0.0f64, 0.0f32); 4]; 4];
        let f_lat: f32 = crate::envc::var("EVOVIEW_RODSALL_FLAT").ok().and_then(|v| v.parse().ok()).unwrap_or(500.0);
        for (pass, (off, fl)) in [(-0.005f32, 0.0f32), (0.005, 0.0), (0.0, 0.0), (0.0, f_lat)].into_iter().enumerate() {
            for _ in 0..800 {
                let kin = l.kin();
                let mut f_hub = [Vec3::ZERO; 4];
                let mut t_hub = [Vec3::ZERO; 4];
                for k in 0..4 {
                    let yt = rc.x_static[k] - rc.x_ref[k] + off;
                    let y = (kin[k].hub - kin[k].href).y;
                    let m = rc.m_unsprung[k / 2];
                    f_hub[k] = Vec3::Y * (2e5 * (yt - y) - 2.0 * (2e5 * m).sqrt() * kin[k].v.y + m * 9.806);
                    let side = if kin[k].href.x > 0.0 { -1.0 } else { 1.0 };
                    let fx = Vec3::X * fl * side;
                    let cpt = contact(kin[k].hub.as_dvec3(), (kin[k].rot * Vec3::X).as_dvec3(), rc.radius(k) as f64).as_vec3();
                    f_hub[k] += fx;
                    t_hub[k] = (cpt - kin[k].hub).cross(fx);
                }
                let up = Vec3::Y * 9.806 * big;
                let fb = match share {
                    Some(s) => [up * s, up * (1.0 - s)],
                    None => [up, Vec3::ZERO],
                };
                (cp, cq) = {
                    let s = l.step(fb, [Vec3::ZERO; 2], &f_hub, &t_hub, dt);
                    (s.0, s.1)
                };
            }
            let kin = l.kin();
            let ci = cq.inverse();
            for k in 0..4 {
                let rot = glam::Mat3::from_quat(ci) * kin[k].rot;
                let x = contact((ci * (kin[k].hub - cp)).as_dvec3(), (rot * Vec3::X).as_dvec3(), rc.radius(k) as f64).x;
                held[pass][k] = ((ci * (kin[k].hub - kin[k].href)).y, x, (kin[k].travel - rc.x_ref[k]) * l_mr(&rc, k / 2));
            }
        }
        let mut rcs = Vec::new();
        for k in [0usize, 2] {
            let ax = k / 2;
            if !new_kind(&p.geo[ax]) {
                continue;
            }
            let href = rc.anchor[k] - rc.cg_local;
            let (lo, hi, mid, push) = (held[0][k], held[1][k], held[2][k], held[3][k]);
            let dy = (hi.0 - lo.0) as f64;
            // the game's contact patch at the same heights
            let Some(def) = p.geo[ax].kin.as_deref() else { continue };
            let def = if href.x > 0.0 { def.mirrored() } else { def.clone() };
            let s0 = |v: f32| if v > 0.0 { 1.0 } else if v < 0.0 { -1.0 } else { 0.0 };
            let lin = p.align_design[ax].map_or(p.geo[ax].toe_out_linear, |a| a.1);
            let toe = s0(href.x) * s0(def.tie_hub().map_or(1.0, |h| h.z)) * lin;
            let gx = |y: f32| -> Option<f64> {
                let mut u = [0.0; 6];
                let q = def.pose(y as f64, toe as f64, -href, &mut u)?;
                Some(contact(href.as_dvec3() + DVec3::new(u[3], u[4], u[5]), q * DVec3::X, rc.radius(k) as f64).x)
            };
            let (Some(glo), Some(ghi), Some(gmid)) = (gx(lo.0), gx(hi.0), gx(mid.0)) else { continue };
            let (s_ode, s_game) = ((hi.1 - lo.1) / dy, (ghi - glo) / dy);
            // the wheel rate: the coilover's force change x its compression
            // per travel, over the 10 mm
            let wr = |ca: f32, cb: f32| -> f32 {
                let co = &rc.coil[ax];
                let m = (cb - ca) / (hi.0 - lo.0);
                (co.force(cb, 0.0).0 - co.force(ca, 0.0).0) / (hi.0 - lo.0) * m
            };
            let tab = |y: f32| p.geo[ax].spring.as_deref().map_or(f32::NAN, |t| crate::suspkin::comp_at(t, y).0);
            let side = if href.x > 0.0 { -1.0 } else { 1.0 };
            let jack_kin = f_lat * s_ode as f32 * side / 2e5;
            let jack = push.0 - mid.0;
            // (reported, not asserted: within ~5 % on most corners, up to
            // 0.13 mm off at 500 N on a few - 240Z, 964, A45 fronts, M2 CS
            // Racing rear - where the force through the ODE joints and the
            // pose's path part; the MX-5's wishbones agree to 0.01 mm)
            rcs.push(format!(
                "{} roll centre ODE {:+.1} mm game {:+.1} mm (contact path dx/dy {:+.3}); {:.0} N sideways at the contact: hub {:+.3} mm (the path says {:+.3}); wheel rate ODE {:.0} table {:.0} N/m",
                ["front", "rear"][ax],
                mid.1 * s_ode * 1e3,
                gmid * s_game * 1e3,
                s_ode,
                f_lat,
                jack * 1e3,
                jack_kin * 1e3,
                wr(lo.2, hi.2),
                wr(tab(lo.0), tab(hi.0))
            ));
        }
        let bad = wy.iter().chain(wc.iter()).any(|v| v.to_degrees() > 0.05) || wsp.iter().any(|v| *v > 1e-3);
        n_bad += bad as usize;
        println!(
            "RODSALL-LINKS {car}{} {} / {} | within the bump stops max |yaw ODE - game| front/rear {:.4}/{:.4} deg, camber {:.4}/{:.4} deg (whole sweep {:.4}/{:.4}, {:.4}/{:.4}), spring compression {:.2}/{:.2} mm | {}",
            if bad { " DIFF" } else { "" },
            kind_name(&p.geo[0]),
            kind_name(&p.geo[1]),
            wy[0].to_degrees(),
            wy[1].to_degrees(),
            wc[0].to_degrees(),
            wc[1].to_degrees(),
            wy_all[0].to_degrees(),
            wy_all[1].to_degrees(),
            wc_all[0].to_degrees(),
            wc_all[1].to_degrees(),
            wsp[0] * 1e3,
            wsp[1] * 1e3,
            rcs.join("; ")
        );
    }
    println!("RODSALL-LINKS: {n} cars with a strut / new multilink axle on the rods, {n_bad} differ (> 0.05 deg or 1 mm of spring within the bump stops, or not on the rods)");
    assert_eq!(n_bad, 0);
}

fn l_mr(rc: &super::RigCar, ax: usize) -> f32 {
    rc.mr[ax].max(1e-3)
}

/// `cargo test --release rodsall_bodies -- --ignored --nocapture`: the
/// strut bodies as the game builds them (FUN_14241cbe0): 0.2 hubMass (20 kg
/// without one) each, 0.1 m down the strut from carStrut, the hubs 0.8
/// hubMass; and the whole car weighs totalMass + the strut bodies.
#[test]
#[ignore]
fn rodsall_bodies() {
    let (pkg, cars) = fleet();
    let mut n = 0;
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        if p.geo[0].kind != SuspKind::Strut && p.geo[1].kind != SuspKind::Strut {
            continue;
        }
        let rc = new_rig(&p);
        let Some(l) = rc.links.as_ref() else { continue };
        let b = l.bodies_test();
        let total: f64 = b.iter().map(|x| x.1).sum();
        let mut strut_m = 0.0;
        for ax in 0..2 {
            if p.geo[ax].kind != SuspKind::Strut {
                continue;
            }
            let hm = if p.geo[ax].hub_mass > 0.0 { p.geo[ax].hub_mass } else { 20.0 } as f64;
            strut_m += 2.0 * 0.2 * hm;
            // (the trailing arms behind a strut front: 0.25 hubMass each)
            if p.geo[1 - ax].kind == SuspKind::TrailingArm && ax == 0 {
                let hr = if p.geo[1].hub_mass > 0.0 { p.geo[1].hub_mass } else { 20.0 } as f64;
                strut_m += 2.0 * 0.25 * hr;
            }
            for k in [ax * 2, ax * 2 + 1] {
                let s = b.iter().find(|x| x.0 == format!("strut {k}")).expect("strut body");
                assert!((s.1 - 0.2 * hm).abs() < 1e-3, "{car} strut {k} mass {}", s.1);
                let h = b.iter().find(|x| x.0 == format!("hub {k}")).expect("hub body");
                assert!((h.1 - 0.8 * hm).abs() < 1e-3, "{car} hub {k} mass {}", h.1);
                // 0.1 m from the top mount
                let href = rc.anchor[k] - rc.cg_local;
                let (top, _) = p.geo[ax].coil_line.unwrap();
                let top = if href.x > 0.0 { Vec3::new(-top.x, top.y, top.z) } else { top } + href;
                let d = (s.2.as_vec3() - top).length();
                assert!((d - 0.1).abs() < 1e-4, "{car} strut {k} {d} m from carStrut");
            }
        }
        let want = p.mass as f64 + strut_m;
        println!("RODSALL-BODIES {car}: {} bodies, total {:.2} kg (totalMass {:.2} + strut bodies {:.2} = {:.2})", b.len(), total, p.mass, strut_m, want);
        assert!((total - want).abs() < 0.05 * want.max(1.0) * 1e-3 + 0.05, "{car}: {total} kg for {want}");
        n += 1;
    }
    println!("RODSALL-BODIES: {n} strut cars checked");
}

/// `cargo test --release rodsall_toe_table -- --ignored --nocapture`
/// (diagnostic): each car's right-hand wheels' toe-in and camber (deg) by
/// the game's joints (game_pose) at travel -90..+90 mm from the design
/// point, the rack straight - to set the setup's toe / camber against the
/// design pose and the rest pose (the static audit's travel).
#[test]
#[ignore]
fn rodsall_toe_table() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        for k in [0usize, 2] {
            let href = rc.anchor[k] - rc.cg_local;
            let Some(rpr) = game_rpr(&p, href, k) else { continue };
            let side = if href.x > 0.0 { -1.0 } else { 1.0 };
            let row: Vec<String> = (-9..=9).map(|i| {
                let y = i as f32 * 0.01;
                game_pose(&p, href, k, y, 0.0, rpr).map_or("nan,nan".into(), |(yaw, cam)| format!("{:.3},{:.3}", (side * yaw).to_degrees(), cam.to_degrees()))
            }).collect();
            println!("TOETAB {car} {k} {}", row.join(" "));
            // the toe at the design point with toe_out_linear as set, 0, negated
            let ax = k / 2;
            let lin = p.align_design[ax].map_or(p.geo[ax].toe_out_linear, |a| a.1);
            let cam = p.align_design[ax].map_or(p.geo[ax].static_camber, |a| a.0);
            let at = |l: f32| {
                let mut q = p.clone();
                q.align_design[ax] = Some((cam, l));
                game_pose(&q, href, k, 0.0, 0.0, rpr).map_or(f32::NAN, |(yaw, _)| (side * yaw).to_degrees())
            };
            println!("TOELIN {car} {k} lin {lin:.6} toe {:.3} / {:.3} / {:.3} (as set / 0 / negated)", at(lin), at(0.0), at(-lin));
        }
    }
}
