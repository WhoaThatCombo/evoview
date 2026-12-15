//! Roll-stiffness chain cross-check (test only): the anti-roll bars
//! against the game's bar step, and each car's front share of the lateral
//! load transfer from its transcribed roll elements.
//!
//! The game's bar (20261209 FUN_142697a20, built by FUN_14245f2d0 at car+0x75b0
//! / +0x76f8; 20260907 FUN_142406040, built by FUN_14221dcd0 at car+0x79e0 /
//! +0x7b28) holds the axle's chassis body (the second body for the rear
//! when the chassis has two), its two suspensions and k (+0x140, a double):
//! CarData SuspensionsData f18 / f19 ARBData f1, overwritten by the setup's
//! mechanical_balance arbs as they are (the setup apply FUN_1424747c0 writes
//! car+0x76f0 / +0x7838 = the float, no table or rate conversion). When
//! ARBData f2 (a DynamicControllerData) has stages the builder makes a
//! controller and the step replaces k with its output each call; no stock
//! car has a stage (all 308 ARBData records of the 77 cars: 0). Each car
//! step: each suspension's wheel frame (vt+0x8: the hub body's matrix
//! turned about its z by +0xa8 - the position is the hub body's, the wheel
//! centre; the axle's ends on an axle), both taken into the chassis
//! body's frame (vt+0x78), dy = y2 - y1, and k dy along the body's up (its
//! matrix's y column, vt+0x68, normalised) on suspension 1's hub at its
//! wheel centre (vt+0x20), the body (0, -k dy, 0) in its own frame at the
//! same point (vt+0x158 Dec / 0x130 Sept); the mirror on suspension 2. The
//! hub body's position for the strut, both multilinks and the wishbones
//! (Dec vt+0x8 0x1426ac6c0 / 0x1426b08d0 / 0x1426c0340 / 0x1426b3e00 all
//! read the hub body, param_1+0x10).

use super::suspgeo::{fleet, kind_name, new_rig};
use super::RigCar;
use crate::rigwish::{Kin, Links};
use glam::{DVec3, Quat, Vec3};

const BIG: f32 = 1e7;
const DT: f32 = 0.0015;

/// Hold each hub at `off` (m) about its rest height with a stiff damped
/// spring, the chassis held still (1e7 kg), and step until it settles.
fn hold(l: &mut Links, rc: &RigCar, share: Option<f32>, off: [f32; 4]) -> [Kin; 4] {
    for _ in 0..400 {
        let kin = l.kin();
        let mut f_hub = [Vec3::ZERO; 4];
        for k in 0..4 {
            let yt = rc.x_static[k] - rc.x_ref[k] + off[k];
            let y = (kin[k].hub - kin[k].href).y;
            let m = rc.m_unsprung[k / 2];
            f_hub[k] = Vec3::Y * (2e5 * (yt - y) - 2.0 * (2e5 * m).sqrt() * kin[k].v.y + m * 9.806);
        }
        let up = Vec3::Y * 9.806 * BIG;
        let fb = match share {
            Some(s) => [up * s, up * (1.0 - s)],
            None => [up, Vec3::ZERO],
        };
        l.step(fb, [Vec3::ZERO; 2], &f_hub, &[Vec3::ZERO; 4], DT);
    }
    l.kin()
}

/// evoview's bar force on each hub of axle `ax` (world, N), as the car step
/// puts it on (rigcar: the arb_wheel corners along Links::arb_dir, the
/// rest through the spring's line with susp), for the travel difference
/// unheld
fn bar_rig(kin: &[Kin; 4], k_bar: f32, ax: usize, old_axis: bool) -> [Vec3; 2] {
    let (rk, lk) = (ax * 2, ax * 2 + 1);
    let one = |kn: &Kin, f: f32| -> Vec3 {
        if kn.arb_wheel {
            -(if old_axis { kn.axis } else { Links::arb_dir(kn) }) * f
        } else {
            -kn.axis * f * kn.per_wheel * kn.hub_share
        }
    };
    let d = if kin[lk].arb_wheel { kin[lk].wheel_x - kin[rk].wheel_x } else { kin[lk].travel - kin[rk].travel };
    [one(&kin[rk], -k_bar * d), one(&kin[lk], k_bar * d)]
}

/// The game's (FUN_142697a20 transcribed, f64): [right, left] hub forces
fn bar_game(kin: &[Kin; 4], k_bar: f32, ax: usize) -> [Vec3; 2] {
    let (rk, lk) = (ax * 2, ax * 2 + 1);
    // suspension 1 = left here (the force is symmetric in the order)
    let up = kin[lk].up.as_dvec3().normalize();
    let (p1, p2) = (kin[lk].hub.as_dvec3(), kin[rk].hub.as_dvec3());
    let dy = (p2 - p1).dot(up);
    let f1 = up * dy * k_bar as f64;
    [(-f1).as_vec3(), f1.as_vec3()]
}

/// `cargo test --release rollxc_arb -- --ignored --nocapture`: every car on
/// the rods with its chassis held, the hubs held at roll +-20 / +-40 mm and
/// a one-wheel bump (+40 / 0) about the rest: the bar's force on each hub
/// against the game's step at the same hub positions; and its rate on the
/// wheel's travel (the force along the wheel centre's path, from +-3 mm
/// about the rest) against the game's, with the bar pushing along the
/// spring's line (EVOVIEW_ARB_AXIS_OLD=1, before) and along the chassis'
/// up (now).
#[test]
#[ignore]
fn rollxc_arb() {
    let (pkg, cars) = fleet();
    let (mut n, mut n_bad, mut n_expl) = (0, 0, 0);
    let mut worst = (0.0f32, String::new());
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let mut rc = new_rig(&p);
        let k_bar = rc.arb;
        // the car's own value and the setup's (the setup apply writes the
        // float as it is): what the rig steps with
        let k_data = [p.coil[0].arb, p.coil[1].arb];
        assert_eq!(k_bar, k_data, "{car}: the rig's bar rates are not the car's");
        let Some(mut l) = rc.links.take() else {
            // the explicit integrator: k x the travel difference along the
            // chassis' up (susp), the game's on a vertical slider
            println!("ROLLXC-ARB {car} explicit (not on the rods): k F/R {:.0} / {:.0} N/m on the travel difference, along the chassis' up", k_bar[0], k_bar[1]);
            n_expl += 1;
            continue;
        };
        n += 1;
        l.set_mass(BIG, rc.inertia * (BIG / rc.mass));
        let share = l.torsion_params().map(|t| t.2);
        l.reset(Vec3::ZERO, Quat::IDENTITY, [0.0; 4]);
        // the wheel centre's path at the rest (world; the chassis is still)
        let lo = hold(&mut l, &rc, share, [-0.003; 4]);
        let hi = hold(&mut l, &rc, share, [0.003; 4]);
        let tang: [Vec3; 4] = std::array::from_fn(|k| (hi[k].hub - lo[k].hub).normalize_or_zero());
        let mut err = 0.0f32;
        let mut rate = [[0.0f32; 2]; 2];
        let mut f40 = [0.0f32; 2];
        for (yl, yr) in [(0.02f32, -0.02f32), (0.04, -0.04), (0.04, 0.0)] {
            let kin = hold(&mut l, &rc, share, [yr, yl, yr, yl]);
            for ax in 0..2 {
                if k_bar[ax] == 0.0 {
                    continue;
                }
                let (rk, lk) = (ax * 2, ax * 2 + 1);
                let g = bar_game(&kin, k_bar[ax], ax);
                let now = bar_rig(&kin, k_bar[ax], ax, crate::rigwish::Links::arb_axis_old());
                let old = bar_rig(&kin, k_bar[ax], ax, true);
                for (i, k) in [rk, lk].into_iter().enumerate() {
                    let e = (now[i] - g[i]).length() / g[i].length().max(1.0);
                    err = err.max(e);
                    if yl == 0.04 && yr == -0.04 {
                        let q = g[i].dot(tang[k]);
                        if q.abs() > 1.0 {
                            rate[ax][0] += 0.5 * old[i].dot(tang[k]) / q;
                            rate[ax][1] += 0.5 * now[i].dot(tang[k]) / q;
                        }
                        f40[ax] = g[i].length();
                    }
                }
            }
        }
        let bad = err > 1e-3;
        n_bad += bad as usize;
        if err > worst.0 {
            worst = (err, car.clone());
        }
        let arbw = |ax: usize| match (lo[ax * 2].arb_wheel, lo[ax * 2].per_wheel != 1.0) {
            (true, true) => "wheel centres, spring line",
            (true, false) => "wheel centres",
            (false, _) => "travel (= wheel centre, chassis up)",
        };
        println!(
            "ROLLXC-ARB {car}{} {} / {} | k F/R {:.0} / {:.0} N/m | roll 40 mm: game {:.0} / {:.0} N per hub; rate on the travel rig/game F {:.4} -> {:.4}, R {:.4} -> {:.4} (old axis -> now) | bar on F: {}, R: {} | max |rig - game| / game {:.2e}",
            if bad { " DIFF" } else { "" },
            kind_name(&p.geo[0]),
            kind_name(&p.geo[1]),
            k_bar[0],
            k_bar[1],
            f40[0],
            f40[1],
            rate[0][0],
            rate[0][1],
            rate[1][0],
            rate[1][1],
            arbw(0),
            arbw(1),
            err
        );
    }
    println!("ROLLXC-ARB: {n} cars on the rods ({n_expl} explicit), {n_bad} differ from the game's bar by > 0.1 %, worst {:.2e} ({})", worst.0, worst.1);
    assert_eq!(n_bad, 0);
}

/// The tyre's lowest point on flat ground (as rodsall)
fn contact(c: DVec3, a: DVec3, r: f64) -> DVec3 {
    let d = -DVec3::Y - a * a.dot(-DVec3::Y);
    c + d.normalize_or_zero() * r
}

/// One axle's roll elements at the rest, from the transcribed data
#[derive(Clone, Copy, Debug, Default)]
struct Axle {
    /// track (wheel centres, m)
    t: f32,
    /// wheel rate of the spring at the rest (N/m at the wheel: coilover
    /// force slope x motion ratio^2, helper / stops included)
    kw: f32,
    /// bar k (N/m on the wheel centres' height difference)
    k_bar: f32,
    /// tyre radial rate (N/m)
    kt: f32,
    /// the kinematic roll centre over the ground (m; the game's joints,
    /// suspkin::Def::pose, the contact patch's path at the rest)
    h_rc: f32,
    /// wheel travel (m) before the bump stop at the rest
    to_stop: f32,
}

impl Axle {
    /// roll stiffness (N m/rad): springs and bar in series with the tyres
    fn k_roll(&self) -> f32 {
        let s = self.t * self.t * (0.5 * self.kw + self.k_bar);
        let ty = self.t * self.t * 0.5 * self.kt;
        if ty > 0.0 { 1.0 / (1.0 / s + 1.0 / ty) } else { s }
    }
    /// the suspension's own (springs and bar, no tyres)
    fn k_susp(&self) -> f32 {
        self.t * self.t * (0.5 * self.kw + self.k_bar)
    }
}

fn axle(p: &crate::carphys::Physics, rc: &RigCar, ax: usize) -> Axle {
    let k = ax * 2;
    let t = (rc.anchor[k + 1].x - rc.anchor[k].x).abs();
    // the spring at the wheel, as the step takes it (rig travel x ->
    // coilover compression and ratio from the spring table)
    let f = |x: f32| {
        let (cx, m) = rc.spring_tab[ax].as_deref().map_or((x * rc.mr[ax], rc.mr[ax]), |tb| crate::suspkin::comp_at(tb, x));
        rc.coil[ax].force(cx, 0.0).0 * m
    };
    let x0 = rc.x_static[k];
    let d = 0.002;
    let kw = (f(x0 + d) - f(x0 - d)) / (2.0 * d);
    let (cx0, m0) = rc.spring_tab[ax].as_deref().map_or((x0 * rc.mr[ax], rc.mr[ax]), |tb| crate::suspkin::comp_at(tb, x0));
    let to_stop = (rc.coil[ax].stop_up.range - cx0) / m0.max(1e-3);
    let kt = rc.tyre[ax].as_ref().map_or(0.0, |ty| {
        // (the static load, about a quarter of the car's)
        let fz = 0.25 * 9.806 * (rc.mass + 2.0 * (rc.m_unsprung[0] + rc.m_unsprung[1]));
        ty.rate + ty.rate_prog * (fz / ty.rate.max(1.0))
    });
    // the roll centre: the game's joints (Def::pose) at the rest, the
    // contact patch's lateral path per travel; the perpendicular to it
    // through the patch crosses the centre line at x * dx/dy over it
    let href = rc.anchor[k] - rc.cg_local;
    let h_rc = p.geo[ax].kin.as_deref().and_then(|def| {
        let def = if href.x > 0.0 { def.mirrored() } else { def.clone() };
        let s0 = |v: f32| if v > 0.0 { 1.0 } else if v < 0.0 { -1.0 } else { 0.0 };
        let lin = p.align_design[ax].map_or(p.geo[ax].toe_out_linear, |a| a.1);
        let toe = s0(href.x) * s0(def.tie_hub().map_or(1.0, |h| h.z)) * lin;
        let gx = |y: f32| -> Option<DVec3> {
            let mut u = [0.0; 6];
            let q = def.pose(y as f64, toe as f64, -href, &mut u)?;
            Some(contact(href.as_dvec3() + DVec3::new(u[3], u[4], u[5]), q * DVec3::X, rc.radius(k) as f64))
        };
        let y0 = rc.x_static[k] - rc.x_ref[k];
        let (a, b, c) = (gx(y0 - 0.005)?, gx(y0 + 0.005)?, gx(y0)?);
        let s = (b.x - a.x) / (b.y - a.y);
        Some((c.x * s) as f32)
    })
    // (the trailing arm's pose gives no usable contact path here: its
    // roll centre is left out, taken at the ground)
    .filter(|h| h.abs() < 1.0)
    .unwrap_or(f32::NAN);
    Axle { t, kw, k_bar: rc.arb[ax], kt, h_rc, to_stop }
}

/// The front share of the lateral load transfer at 1 g, steady, from the
/// roll elements: elastic (the sprung mass' moment about the roll axis,
/// split by the axles' roll stiffness and, with the game's two-body
/// chassis, the twist hinge: main body share s of it on the front, the
/// rest on the rear), geometric (each axle's sprung load x its roll
/// centre) and unsprung (the hubs at the wheel centre). Returns (front
/// share, elastic-only share, body roll over the wheels deg/g (the
/// suspensions alone), twist deg/g).
fn lltd(rc: &RigCar, a: [Axle; 2], torsion: Option<(f32, f32)>) -> (f32, f32, f32, f32) {
    let g = 9.806f32;
    let ms = rc.mass;
    // sprung weight on the front axle: from the anchors' z and the centre
    // of mass
    let (zf, zr) = (rc.anchor[0].z, rc.anchor[2].z);
    let wf = (rc.cg_local.z - zr) / (zf - zr);
    // the centre of mass over the ground at the rest
    let h_cg = rc.rest_h;
    let (hf, hr) = (if a[0].h_rc.is_finite() { a[0].h_rc } else { 0.0 }, if a[1].h_rc.is_finite() { a[1].h_rc } else { 0.0 });
    let h_ra = hr + (hf - hr) * wf;
    let m = ms * g * (h_cg - h_ra);
    let (kf, kr) = (a[0].k_roll(), a[1].k_roll());
    let (p1, p2) = match torsion {
        Some((kt, s)) if kt > 0.0 => {
            // [kf + kt, -kt; -kt, kr + kt] [p1, p2] = [s m, (1 - s) m]
            let (a11, a12, a22) = (kf + kt, -kt, kr + kt);
            let det = a11 * a22 - a12 * a12;
            ((s * m * a22 - a12 * (1.0 - s) * m) / det, (a11 * (1.0 - s) * m - a12 * s * m) / det)
        }
        _ => (m / (kf + kr), m / (kf + kr)),
    };
    let el = [kf * p1 / a[0].t, kr * p2 / a[1].t];
    let geo = [ms * wf * g * hf / a[0].t, ms * (1.0 - wf) * g * hr / a[1].t];
    let un = [2.0 * rc.m_unsprung[0] * g * rc.radius(0) / a[0].t, 2.0 * rc.m_unsprung[1] * g * rc.radius(2) / a[1].t];
    let (f, r) = (el[0] + geo[0] + un[0], el[1] + geo[1] + un[1]);
    let el_only = kf / (kf + kr);
    (f / (f + r), el_only, (m / (a[0].k_susp() + a[1].k_susp())).to_degrees(), (p1 - p2).to_degrees())
}

/// `cargo test --release rollxc_lltd -- --ignored --nocapture`: per car the
/// roll elements at the rest (spring wheel rate, bar k, tyre radial rate,
/// the game's roll centres, the twist hinge) and the front share of the
/// lateral load transfer they give at 1 g; the bars' and springs' shares
/// of each axle's roll stiffness; the travel left to the bump stop against
/// the outer wheel's roll travel at 1 g. Report only (the circle's measured
/// share comes from the same elements through the rods, plus the tyres'
/// own lateral jacking and the aero).
#[test]
#[ignore]
fn rollxc_lltd() {
    let (pkg, cars) = fleet();
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let rc = new_rig(&p);
        let a = [axle(&p, &rc, 0), axle(&p, &rc, 1)];
        // the hinge: N m/deg -> N m/rad, the main body's share
        let tor = rc.links.as_ref().and_then(|l| l.torsion_params()).map(|(k, _, s)| (k * 57.29578, s));
        let (front, el, roll, twist) = lltd(&rc, a, tor);
        let (front_rigid, _, _, _) = lltd(&rc, a, None);
        let bar_share = |x: &Axle| x.k_bar / (0.5 * x.kw + x.k_bar);
        // the outer wheel's travel at 1 g: the body's roll over the wheels x
        // half the track, against the travel left to its bump stop
        let stop = |x: &Axle| if (roll.to_radians() * 0.5 * x.t) > x.to_stop { "on the stop" } else { "clear" };
        println!(
            "ROLLXC-LLTD {car} {} / {} | front share at 1 g {:.1} % (rigid chassis {:.1} %, roll stiffness alone {:.1} %) | roll over the wheels {:.2} deg/g, twist {:.3} deg/g | F: t {:.3} m, spring {:.0} N/m, bar {:.0} N/m ({:.0} % of the axle's), tyre {:.0} N/m, roll centre {:+.0} mm, {:.0} mm to the stop ({}) | R: t {:.3}, spring {:.0}, bar {:.0} ({:.0} %), tyre {:.0}, roll centre {:+.0} mm, {:.0} mm to the stop ({}) | cg {:.3} m, front weight {:.1} %",
            kind_name(&p.geo[0]),
            kind_name(&p.geo[1]),
            front * 100.0,
            front_rigid * 100.0,
            el * 100.0,
            roll,
            twist,
            a[0].t,
            a[0].kw,
            a[0].k_bar,
            bar_share(&a[0]) * 100.0,
            a[0].kt,
            a[0].h_rc * 1e3,
            a[0].to_stop * 1e3,
            stop(&a[0]),
            a[1].t,
            a[1].kw,
            a[1].k_bar,
            bar_share(&a[1]) * 100.0,
            a[1].kt,
            a[1].h_rc * 1e3,
            a[1].to_stop * 1e3,
            stop(&a[1]),
            rc.rest_h,
            100.0 * (rc.cg_local.z - rc.anchor[2].z) / (rc.anchor[0].z - rc.anchor[2].z)
        );
    }
}
