//! The rear live axle (AxleSuspensionData, SuspensionAxle) on the rods
//! against the game's build, transcribed from both builds:
//!   - ctor 20260907 0x142425e50 (FUN_142425930) / 20261209 FUN_1426b6600:
//!     one body box(f5 hubMass, 2 x half track, 0.2) at (0, base_y_rear,
//!     -wheelbase x cg) from the chassis origin, the half track
//!     SuspensionsData+0xb0 track_rear x 0.5 (param 0x88), attach f1
//!     (param 0x90, 1 when 0); linkCount DBall rods carSide -> axleSide,
//!     both from the axle's centre, not mirrored (FUN_142428b20), on the
//!     second chassis body when there is one (car+0x368);
//!   - vt+0x8 wheel matrix (0x142427de0 / FUN_1426b8370): the axle's
//!     matrix, the wheel at +-half track along its x, turned by its yaw;
//!   - vt+0x60 design point (0x142427780 / FUN_1426b7d10): (+-half track,
//!     base_y_rear, -wheelbase x cg);
//!   - vt+0x98 mass share (0x142428210 / FUN_1426b87a0): half the axle's
//!     mass a side off the chassis;
//!   - vt+0xb8 spring travel (0x142428630 / FUN_1426b8bc0): the seat
//!     (axle + its x x +-half track x attach) less the chassis point (the
//!     design centre + (+-half track x attach, 0, 0)) along the chassis'
//!     up;
//!   - vt+0xe0 force (0x142427230 / FUN_1426b79a0): -F up on the axle at
//!     the seat, +F up on the chassis at its point.
//!
//! The tyre's contact on an axle wheel comes from the probes in the
//! wheel's (pitched) frame (20261209 FUN_142622d10: the middle probe 0.1 R
//! behind the hub along its nose, cast down its -up).
//!
//! `cargo test --release axlexc -- --ignored --nocapture` (needs the
//! game's content.kspkg; EVOVIEW_PKG overrides the path,
//! EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::suspgeo::fleet;
use crate::carphys::{Layout, SuspKind};
use glam::{DMat3, DVec3, Quat, Vec3};

/// EVOVIEW_AXLEXC_STEPS=n: n x the settling steps (diagnostic)
fn steps_x() -> usize {
    crate::envc::var("EVOVIEW_AXLEXC_STEPS").ok().and_then(|v| v.parse().ok()).filter(|&n: &usize| n >= 1).unwrap_or(1)
}

/// The game's axle: centre and rods from its design centre `a0` (chassis
/// frame), half track, attach.
pub(super) struct GameAxle {
    pub(super) a0: DVec3,
    pub(super) ht: f64,
    pub(super) attach: f64,
    pub(super) rods: Vec<(DVec3, DVec3)>,
    pub(super) mass: f64,
}

/// axle rotation: yaw (y) x pitch (x) x roll (z)
pub(super) fn rot(p: f64, y: f64, r: f64) -> DMat3 {
    DMat3::from_rotation_y(y) * DMat3::from_rotation_x(p) * DMat3::from_rotation_z(r)
}

impl GameAxle {
    pub(super) fn wheel(&self, a: DVec3, r: &DMat3, s: f64) -> DVec3 {
        a + *r * DVec3::new(s * self.ht, 0.0, 0.0)
    }
    /// vt+0xb8: the seat against the chassis point, along the chassis' up
    fn travel(&self, a: DVec3, r: &DMat3, s: f64) -> f64 {
        let seat = a + *r * DVec3::new(s * self.ht * self.attach, 0.0, 0.0);
        let c = self.a0 + DVec3::new(s * self.ht * self.attach, 0.0, 0.0);
        (seat - c).y
    }
    /// The pose (centre, pitch, yaw, roll) with the rods at their build
    /// lengths and the wheel centres at heights `yw` [s = +1, s = -1] over
    /// the design centre (Newton from the design pose, in 20 steps).
    /// `x`: the centre's sideways place given too (a car whose rods barely
    /// locate the axle sideways - the G 63: four near-parallel rods, no
    /// Panhard rod - takes it from ODE's soft joints there; the rods then
    /// hold to their lengths within `rod_err`)
    pub(super) fn pose(&self, yw: [f64; 2], x: Option<f64>) -> (DVec3, f64, f64, f64) {
        let len: Vec<f64> = self.rods.iter().map(|(c, a)| (*c - *a).length()).collect();
        let res = |q: &[f64; 6], yw: [f64; 2]| -> Vec<f64> {
            let a = self.a0 + DVec3::new(q[0], q[1], q[2]);
            let r = rot(q[3], q[4], q[5]);
            let mut v: Vec<f64> = self.rods.iter().zip(&len).map(|((c, x), l)| ((self.a0 + *c) - (a + r * *x)).length() - l).collect();
            v.push(self.wheel(a, &r, 1.0).y - self.a0.y - yw[0]);
            v.push(self.wheel(a, &r, -1.0).y - self.a0.y - yw[1]);
            if let Some(x) = x {
                v.push(10.0 * (a.x - self.a0.x - x));
            }
            v
        };
        let mut q = [0.0f64; 6];
        let n = 20;
        for i in 1..=n {
            let t = [yw[0] * i as f64 / n as f64, yw[1] * i as f64 / n as f64];
            for _ in 0..30 {
                let r0 = res(&q, t);
                let m = r0.len();
                // least squares (m >= 6): J^T J dq = -J^T r
                let mut jac = vec![[0.0f64; 6]; m];
                for j in 0..6 {
                    let mut qq = q;
                    qq[j] += 1e-7;
                    let r1 = res(&qq, t);
                    for i in 0..m {
                        jac[i][j] = (r1[i] - r0[i]) / 1e-7;
                    }
                }
                let mut a = [[0.0f64; 7]; 6];
                for r in 0..6 {
                    for c in 0..6 {
                        a[r][c] = (0..m).map(|i| jac[i][r] * jac[i][c]).sum();
                    }
                    a[r][6] = -(0..m).map(|i| jac[i][r] * r0[i]).sum::<f64>();
                }
                let dq = solve6(a);
                for j in 0..6 {
                    q[j] += dq[j];
                }
                if dq.iter().map(|x| x.abs()).fold(0.0, f64::max) < 1e-12 {
                    break;
                }
            }
        }
        (self.a0 + DVec3::new(q[0], q[1], q[2]), q[3], q[4], q[5])
    }
    /// the largest rod length error at a pose, m
    fn rod_err(&self, a: DVec3, r: &DMat3) -> f64 {
        self.rods.iter().map(|(c, x)| (((self.a0 + *c) - (a + *r * *x)).length() - (*c - *x).length()).abs()).fold(0.0, f64::max)
    }
}

/// Gauss-Jordan with partial pivoting on a 6 x 7 augmented matrix.
fn solve6(mut a: [[f64; 7]; 6]) -> [f64; 6] {
    for c in 0..6 {
        let p = (c..6).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs())).unwrap();
        a.swap(c, p);
        let d = a[c][c];
        if d.abs() < 1e-300 {
            continue;
        }
        for k in c..7 {
            a[c][k] /= d;
        }
        for r in 0..6 {
            if r != c {
                let f = a[r][c];
                for k in c..7 {
                    a[r][k] -= f * a[c][k];
                }
            }
        }
    }
    std::array::from_fn(|i| a[i][6])
}

/// The rig as the game's design points have it, but with the mesh's wheel
/// centres off them as a car's mesh puts them: `wide` m further out a side
/// and `shift` m to one side (the AE86's mesh rear is 17 mm a side wider
/// than its track, the G 63's sits 16 mm to one side).
pub(super) fn rig(p: &crate::carphys::Physics, wide: f32, shift: f32) -> super::RigCar {
    let (wb, tf, tr) = (p.wheelbase.max(2.0), p.track[0].max(1.2), p.track[1].max(1.2));
    let r = 0.33;
    let c = [
        Vec3::new(-tf / 2.0, r, wb / 2.0),
        Vec3::new(tf / 2.0, r, wb / 2.0),
        Vec3::new(-tr / 2.0 - wide + shift, r, -wb / 2.0),
        Vec3::new(tr / 2.0 + wide + shift, r, -wb / 2.0),
    ];
    super::RigCar::new(p, c, 0.5, p.wheel_lock_deg().to_radians(), 0.0, [0.0; 3])
}

/// `cargo test --release axlexc -- --ignored --nocapture`: every car with
/// a live rear axle, on the rods with the chassis held still (1e7 kg, put
/// back at the origin after every step),
/// against the game's build transcribed above (an independent solve from
/// the raw data, f64):
///   1. the bodies: the axle's mass f5 hubMass, half of it a side unsprung;
///   2. the build: the axle's centre on the centre line at the design
///      centre and its wheels +-track_rear / 2 out, whatever the mesh's
///      wheels (the rig is built with the mesh's rear wheels 17 mm a side
///      wider and 16 mm to one side);
///   3. the kinematics: each wheel pulled to a height (-60..+140 mm from the
///      design point in heave, and +-30 mm of roll about +60) by a stiff
///      spring and settled: the wheel centres, the axle's pitch and yaw
///      and both springs' travel against the game's pose for the same two
///      wheel heights (rods at their build lengths; the G 63's four
///      near-parallel rods barely hold its axle sideways and ODE's soft
///      joints let it wander +-1 mm there, so where it is more than 0.3 mm
///      off the rigid solve the game's pose takes its sideways place and
///      the rods must still hold their lengths within 0.15 mm - they
///      stretch 0.03-0.1 mm under its loads - with the angles within
///      0.05 deg);
///   4. the statics: a load of 2400 N a side at the contact patch (the
///      middle probe's ray in the wheel's frame, 0.3 m down), the springs
///      a stiff rate about a travel, the axle's weight - settled, each
///      spring's force against the game's free-body balance of the axle
///      at the pose reached (four rod forces along the rods, two spring
///      forces, six equations), and what the rods carry vertically (not
///      compared on a car whose axle wandered sideways as above: there
///      the soft joints, not the rigid rods, share the load - the G 63's
///      springs come out up to 70 N apart side to side at rest).
///
/// Before the port (EVOVIEW_AXLE_MESH_TRACK=1) the build check fails on
/// every car: the axle centred between the mesh's wheels and as wide.
#[test]
#[ignore]
fn axlexc() {
    let (pkg, cars) = fleet();
    let (mut n, mut bad) = (0, 0);
    let mut worst = [0.0f64; 5];
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(Layout::Axle { attach, links, mass, half_track, .. }) = p.geo[1].layout.as_deref() else { continue };
        if p.geo[1].kind != SuspKind::Axle {
            continue;
        }
        n += 1;
        let (wide, shift) = (0.017f32, 0.016f32);
        let mut rc = rig(&p, wide, shift);
        let Some(mut l) = rc.links.take() else {
            println!("AXLEXC {car}: NOT ON THE RODS");
            bad += 1;
            continue;
        };
        let mut fails: Vec<String> = Vec::new();
        // 1. the bodies
        let b = l.bodies_test();
        let ab = b.iter().find(|x| x.0 == "axle").expect("axle body");
        let m_ax = if *mass > 0.0 { *mass as f64 } else { 2.0 * rc.m_unsprung[1] as f64 };
        if (ab.1 - m_ax).abs() > 1e-3 || (rc.m_unsprung[1] as f64 - 0.5 * m_ax).abs() > 1e-3 {
            fails.push(format!("axle body {:.2} kg, unsprung a side {:.2} (game {:.2} / {:.2})", ab.1, rc.m_unsprung[1], m_ax, 0.5 * m_ax));
        }
        // 2. the build: the design centre from the game's design points
        // (the rig's hrefs without the mesh's offsets)
        let big = 1e7f32;
        l.set_mass(big, rc.inertia * (big / rc.mass));
        let share = l.torsion_params().map(|t| t.2);
        l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
        let kin0 = l.kin();
        let href = |k: usize| (rc.anchor[k] - rc.cg_local).as_dvec3();
        let a0 = DVec3::new(0.0, 0.5 * (href(2).y + href(3).y), 0.5 * (href(2).z + href(3).z));
        let g = GameAxle { a0, ht: *half_track as f64, attach: *attach as f64, rods: links.iter().map(|(c, a)| (c.as_dvec3(), a.as_dvec3())).collect(), mass: m_ax };
        // the rig's chassis frame: its body centre sits at the origin
        let (cg0, _) = l.corner_body_pose(2);
        let at0 = |k: usize| kin0[k].hub.as_dvec3() - cg0.as_dvec3();
        // side: the rig's RR is -x (s = -1), RL +x
        let side = |k: usize| if k == 2 { -1.0 } else { 1.0 };
        let e_build = (2..4).map(|k| (at0(k) - g.wheel(g.a0, &DMat3::IDENTITY, side(k))).length()).fold(0.0, f64::max);
        if *half_track <= 0.0 || e_build > 1e-4 {
            fails.push(format!("built wheels {:?} / {:?} against the game's {:?} / {:?} ({:.1} mm)", at0(2), at0(3), g.wheel(g.a0, &DMat3::IDENTITY, -1.0), g.wheel(g.a0, &DMat3::IDENTITY, 1.0), e_build * 1e3));
        }
        worst[0] = worst[0].max(e_build * 1e3);
        // 3. the kinematics
        let dt = 0.0015;
        let m_hub = rc.m_unsprung[1];
        let hold = |l: &mut crate::rigwish::Links, target: [f32; 2], extra: &dyn Fn(&[crate::rigwish::Kin; 4], &mut [Vec3; 4], &mut [Vec3; 4])| {
            for _ in 0..2000 * steps_x() {
                let kin = l.kin();
                let (mut f_hub, mut t_hub) = ([Vec3::ZERO; 4], [Vec3::ZERO; 4]);
                for k in 2..4 {
                    let y = (kin[k].hub - kin[k].href).y;
                    let yt = target[k - 2];
                    f_hub[k] = Vec3::Y * (2e5 * (yt - y) - 2.0 * (2e5 * m_hub).sqrt() * kin[k].v.y + m_hub * 9.806);
                }
                extra(&kin, &mut f_hub, &mut t_hub);
                let up = Vec3::Y * 9.806 * big;
                let fb = match share {
                    Some(s) => [up * s, up * (1.0 - s)],
                    None => [up, Vec3::ZERO],
                };
                l.step(fb, [Vec3::ZERO; 2], &f_hub, &t_hub, dt);
                // the chassis held: put back where it was, still
                l.sync(Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO);
            }
        };
        let none = |_: &[crate::rigwish::Kin; 4], _: &mut [Vec3; 4], _: &mut [Vec3; 4]| {};
        let mut cases: Vec<[f32; 2]> = (-3..=7).map(|i| [i as f32 * 0.02; 2]).collect();
        cases.push([0.09, 0.03]);
        cases.push([0.03, 0.09]);
        let mut rest_line = String::new();
        // the axle wandered sideways on the soft joints somewhere
        let mut soft_car = false;
        for yt in cases {
            hold(&mut l, yt, &none);
            let kin = l.kin();
            let (cg, cq) = l.corner_body_pose(2);
            let ci = cq.inverse().as_dquat();
            let loc = |p: Vec3| ci * (p - cg).as_dvec3();
            // the heights reached, [s = +1 (RL), s = -1 (RR)]
            let yw = [loc(kin[3].hub).y - g.a0.y, loc(kin[2].hub).y - g.a0.y];
            let ax_ev = loc(l.corner_hub_pose(2).0);
            let free = g.pose(yw, None);
            let near = (free.0 - ax_ev).length() < 0.3e-3;
            soft_car |= !near;
            let (a, pitch, yaw, roll) = if near { free } else { g.pose(yw, Some(ax_ev.x - g.a0.x)) };
            let r = rot(pitch, yaw, roll);
            let soft = if near { String::new() } else { format!(" [sideways {:+.2} mm from the rigid solve, the rods {:.4} mm off length there]", (ax_ev.x - free.0.x) * 1e3, g.rod_err(a, &r) * 1e3) };
            if !near && g.rod_err(a, &r) > 0.15e-3 {
                fails.push(format!("at {:+.0} / {:+.0} mm the axle sits {:+.2} mm sideways of the rods' rigid solve{soft}", yw[1] * 1e3, yw[0] * 1e3, (ax_ev.x - free.0.x) * 1e3));
            }
            let rr = DMat3::from_quat(ci) * DMat3::from_quat(l.corner_hub_pose(2).1.as_dquat());
            let (ey, ep, er) = glam::DQuat::from_mat3(&rr).to_euler(glam::EulerRot::YXZ);
            let e_pos = (2..4).map(|k| (loc(kin[k].hub) - g.wheel(a, &r, side(k))).length()).fold(0.0, f64::max);
            let e_ang = (ep - pitch).abs().max((ey - yaw).abs()).max((er - roll).abs()).to_degrees();
            let e_tr = (2..4).map(|k| ((kin[k].travel - rc.x_ref[k]) as f64 - g.travel(a, &r, side(k))).abs()).fold(0.0, f64::max);
            worst[1] = worst[1].max(e_pos * 1e3);
            worst[2] = worst[2].max(e_ang);
            worst[3] = worst[3].max(e_tr * 1e3);
            if e_pos > 0.5e-3 || e_ang > if near { 0.02 } else { 0.05 } || e_tr > 0.5e-3 {
                fails.push(format!("at {:+.0} / {:+.0} mm: wheels {:.2} mm, angles {:.3} deg, travel {:.2} mm off{soft}", yw[1] * 1e3, yw[0] * 1e3, e_pos * 1e3, e_ang, e_tr * 1e3));
            }
            if yt[0] == yt[1] && (yt[0] - 0.12).abs() < 1e-4 {
                rest_line = format!("at +{:.0} mm pitch {:+.2} deg yaw {:+.3} deg centre z {:+.1} mm", yw[0] * 1e3, pitch.to_degrees(), yaw.to_degrees(), (a.z - g.a0.z) * 1e3);
            }
        }
        // 4. the statics, at +60 mm and +120 mm from the design point
        let mut stat = String::new();
        for t0 in [0.06f32, 0.12] {
            let (w, r_t, k_s) = (2400.0f32, 0.3f32, 5e5f32);
            // springs: a stiff rate about t0 on evoview's path (the seat on
            // the axle, along the chassis' up), the load at the contact
            let load = |kin: &[crate::rigwish::Kin; 4], f_hub: &mut [Vec3; 4], t_hub: &mut [Vec3; 4]| {
                for k in 2..4 {
                    let kn = &kin[k];
                    let fs = k_s * (kn.travel - rc.x_ref[k] - t0) + 2.0 * (k_s * 50.0).sqrt() * kn.rate;
                    let fh = -kn.axis * fs;
                    f_hub[k] = fh;
                    t_hub[k] = (kn.bottom - kn.hub).cross(fh);
                    let (up, nose) = (kn.rot * Vec3::Y, kn.rot * Vec3::Z);
                    let at = kn.hub - nose * (0.1 * r_t) - up * r_t;
                    f_hub[k] += Vec3::Y * w;
                    t_hub[k] += (at - kn.hub).cross(Vec3::Y * w);
                }
            };
            for _ in 0..4 {
                let none_hold = |l: &mut crate::rigwish::Links| {
                    for _ in 0..2000 * steps_x() {
                        let kin = l.kin();
                        let (mut f_hub, mut t_hub) = ([Vec3::ZERO; 4], [Vec3::ZERO; 4]);
                        load(&kin, &mut f_hub, &mut t_hub);
                        let up = Vec3::Y * 9.806 * big;
                        let fb = match share {
                            Some(s) => [up * s, up * (1.0 - s)],
                            None => [up, Vec3::ZERO],
                        };
                        l.step(fb, [Vec3::ZERO; 2], &f_hub, &t_hub, dt);
                // the chassis held: put back where it was, still
                l.sync(Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO);
                    }
                };
                none_hold(&mut l);
            }
            let kin = l.kin();
            let (cg, cq) = l.corner_body_pose(2);
            let ci = cq.inverse().as_dquat();
            let loc = |p: Vec3| ci * (p - cg).as_dvec3();
            let fs_ev: [f64; 2] = [3, 2].map(|k| (k_s * (kin[k].travel - rc.x_ref[k] - t0)) as f64);
            let yw = [loc(kin[3].hub).y - g.a0.y, loc(kin[2].hub).y - g.a0.y];
            let ax_ev = loc(l.corner_hub_pose(2).0);
            let free = g.pose(yw, None);
            let (a, pitch, yaw, roll) = if (free.0 - ax_ev).length() < 0.3e-3 { free } else { g.pose(yw, Some(ax_ev.x - g.a0.x)) };
            let r = rot(pitch, yaw, roll);
            let sideways = (ax_ev.x - free.0.x) * 1e3;
            let compared = sideways.abs() <= 0.3 && !soft_car;
            // the game's free body: unknowns 4 rod tensions (axle end ->
            // body end), the two springs (+ pushes the axle down)
            let mut m = [[0.0f64; 7]; 6];
            let mut col = |j: usize, f: DVec3, at: DVec3| {
                let t = (at - a).cross(f);
                for i in 0..3 {
                    m[i][j] += f[i];
                    m[i + 3][j] += t[i];
                }
            };
            for (j, (c, x)) in g.rods.iter().take(4).enumerate() {
                let ax = a + r * *x;
                col(j, ((g.a0 + *c) - ax).normalize(), ax);
            }
            for (j, s) in [(4usize, 1.0f64), (5, -1.0)] {
                col(j, -DVec3::Y, a + r * DVec3::new(s * g.ht * g.attach, 0.0, 0.0));
            }
            // known: the loads at the contacts and the weight
            let mut known = DVec3::ZERO;
            let mut known_t = DVec3::ZERO;
            for s in [1.0f64, -1.0] {
                let hub = g.wheel(a, &r, s);
                let at = hub - r * DVec3::Z * (0.1 * r_t as f64) - r * DVec3::Y * r_t as f64;
                let f = DVec3::Y * w as f64;
                known += f;
                known_t += (at - a).cross(f);
            }
            known += -DVec3::Y * g.mass * 9.806;
            for i in 0..3 {
                m[i][6] = -known[i];
                m[i + 3][6] = -known_t[i];
            }
            let x = if g.rods.len() == 4 { solve6(m) } else { [f64::NAN; 6] };
            let fs_game = [x[4], x[5]];
            let rods_v = 2.0 * w as f64 - g.mass * 9.806 - fs_game[0] - fs_game[1];
            let e = (fs_ev[0] - fs_game[0]).abs().max((fs_ev[1] - fs_game[1]).abs());
            if compared {
                worst[4] = worst[4].max(e);
            }
            if !(e <= 5.0) && compared {
                fails.push(format!("statics at +{:.0} mm: springs {:.1} / {:.1} N against the game's {:.1} / {:.1}", t0 * 1e3, fs_ev[0], fs_ev[1], fs_game[0], fs_game[1]));
            }
            stat += &format!(" | +{:.0} mm: springs {:.0} / {:.0} N (game {:.0} / {:.0}), the rods carry {:+.0} N up{}", t0 * 1e3, fs_ev[0], fs_ev[1], fs_game[0], fs_game[1], rods_v, if !compared { format!(" (the axle {sideways:+.2} mm sideways, a soft-joint car: not compared)") } else { String::new() });
        }
        println!("AXLEXC {car}: half track {:.4} attach {:.2} axle {:.0} kg, {} rods; {rest_line}{stat}{}", half_track, attach, m_ax, links.len(), if fails.is_empty() { " | OK".to_string() } else { format!(" | FAIL {}", fails.join("; ")) });
        if !fails.is_empty() {
            bad += 1;
        }
    }
    println!("AXLEXC: {n} axle cars, {bad} off; worst: build {:.3} mm, wheels {:.3} mm, angles {:.4} deg, travel {:.3} mm, spring force {:.2} N", worst[0], worst[1], worst[2], worst[3], worst[4]);
    assert!(n > 0, "no axle cars");
    assert_eq!(bad, 0, "axle cars off the game's build");
}
