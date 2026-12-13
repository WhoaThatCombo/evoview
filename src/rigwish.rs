//! The rig car's double wishbones as AC EVO builds them in ODE
//! (the default; EVOVIEW_RIG_ODE=0 explicit, =1 slider; SPEC_PHYS "Double
//! wishbone in ODE"). A car without double wishbones and tie rods on both
//! axles falls back to the explicit path:
//!
//! - each hub one rigid body (a box of the unsprung mass, 0.2 x 0.6 x 0.6)
//!   at the wheel centre, held to the chassis by five DBall rods - the two
//!   legs of each wishbone to its ball joint, and the tie rod - with the
//!   game's joint ERP 0.6 / CFM 1e-7; no arm bodies;
//! - the rack slides each tie rod's body end sideways; toe and steer are
//!   rack travel, so bump steer and toe change come out of the linkage;
//! - the spring: at the wheel along the chassis' up axis when the data has
//!   no coilover, else between its body mount and a point on the virtual
//!   lower arm (fraction t along it, offset d off it, fixed at build).
//!
//! Points come in the CG frame (x left, y up, z forward); the data is for
//! the right-hand (-x) wheel, mirrored on x for the left (carphys keeps x
//! inboard-positive, the game negates x when the hub sits at +x).
//!
//! The rear may also be one of the layouts below, built as the game builds
//! them (20260907; the 20261209 builds match, joint ctors one vtable slot
//! on), when the front is a double wishbone (EVOVIEW_REAR_LAYOUT_OLD=1:
//! those cars take the explicit integrator as before):
//!
//! - trailing arm (SuspensionTrailingArm ctor 0x142428b90, joints
//!   0x142429b60; 20261209 0x1426b90e0 / 0x1426b9ef0): an arm body
//!   (hubMass x 0.25) on a hinge to the chassis through the middle of
//!   carHingeInt / carHingeExt along int - ext, the hub body (x 0.75) on
//!   a hinge to the arm along tyreTop - tyreBottom, and a DBall toe rod
//!   carSteer (on the arm; on the body with steer_link_to_body) ->
//!   tyreSteer. Both bodies are boxes 0.2 x 0.6 x 0.6 at the wheel centre.
//!   The hub hinge's anchor is the wheel centre taken into the ARM's frame
//!   and handed to dJointSetHingeAnchor as a world point - the origin, the
//!   centre of mass at build - so its axis runs through there; kept;
//! - old multilink (SuspensionML, loader 0x142420410): the hub body
//!   (hubMass, 0.2 x 0.6 x 0.6) on one DBall rod per jointCar / jointTyre
//!   pair; the last is the toe rod;
//! - axle (SuspensionAxle ctor 0x142425e50; the body is made by the car,
//!   FUN_14221e010 "Creating rigid axle body", car+0x378): ONE body for
//!   both wheels, box(axle hubMass, track, 0.2, 0.5) at (0, base_y, the
//!   rear axle's z), DBall rods carSide (body) -> axleSide (axle), both
//!   relative to that centre; each wheel sits at +-track / 2 along the
//!   axle's x (vt+0x8, 0x142427de0), turned by 10 x (toeOutLinear + the
//!   rack) radians; the spring and damper act at attachRelativePos x the
//!   half track along it against the same point on the chassis
//!   (0x142428630), and the anti-roll bar on the wheels' heights
//!   (0x142406040 via vt+0x8).

use crate::carphys::{Geometry, Layout, SuspKind};
use crate::ode::joints::{JointKind, PARAM_CFM, PARAM_ERP};
use crate::ode::{BodyId, JointId, Mass, World};
use crate::rigode::{evo_world, CFM, ERP};
use glam::{Mat3, Quat, Vec3};

/// the game's sign: 0 at 0 (FUN_14242bcf0's blend)
fn sign0(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

fn d3(v: Vec3) -> [f64; 3] {
    [v.x as f64, v.y as f64, v.z as f64]
}
fn f3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32)
}

enum Spring {
    /// spring and damper at the wheel, along the chassis' up axis
    Wheel,
    /// coilover from `top` (body) to the virtual lower arm A..B (A on the
    /// body, B hub-local): bottom = A + t (B - A) + d perp
    Arm { top: Vec3, a: Vec3, b: Vec3, t: f32, d: f32, perp: Vec3, len: f32, rest: f32 },
    /// the axle's: from `at` on the axle body (its frame) to `base` on the
    /// chassis (CG frame), along the chassis' up
    Axle { at: Vec3, base: Vec3 },
}

struct Link {
    hub: BodyId,
    /// the wheel centre in the hub body's frame (the axle: +-half track)
    off: Vec3,
    /// the toe rod (None: the axle, which turns the wheel frame itself)
    tie: Option<JointId>,
    /// the wheel centre at design (body frame); the tie rod's body end
    href: Vec3,
    tie_body: Vec3,
    /// rack metres per radian of wheel yaw about the kingpin, at design
    rack_per_rad: f32,
    /// ball joints, hub-local (upper, lower)
    ball_up: Vec3,
    ball_low: Vec3,
    spring: Spring,
    x_static: f32,
    mr: f32,
    /// the tie rod's body end moved along x by the toe (toe_out_linear), m
    toe_x: f32,
    /// the tie rod's hub end ahead of the wheel centre (+1) or behind (-1)
    tie_side: f32,
    /// the axle's wheel yaw, rad (Some only on the axle)
    yaw: Option<f32>,
    /// the anti-roll bar works on the wheel centres, not the spring line
    arb_wheel: bool,
}

/// One corner as the tyre and spring code need it this substep.
#[derive(Clone, Copy, Debug)]
pub struct Kin {
    pub hub: Vec3,
    pub rot: Mat3,
    pub v: Vec3,
    pub w: Vec3,
    /// the wheel centre's design point on the chassis, in the world
    pub href: Vec3,
    /// rig units: wheel travel (compression) and its rate
    pub travel: f32,
    pub rate: f32,
    /// the spring's line (top on the chassis, bottom on the hub side), its
    /// unit axis bottom -> top, and the share of the bottom force the hub
    /// takes (the rest goes into the arm's body pivot `pivot`)
    pub top: Vec3,
    pub bottom: Vec3,
    pub axis: Vec3,
    pub hub_share: f32,
    pub pivot: Vec3,
    /// spring force per unit of the rig's (wheel-rate) force
    pub per_wheel: f32,
    /// steering axis: lower ball (world) and unit direction up it
    pub kp: (Vec3, Vec3),
    /// the wheel centre's travel along the chassis' up from its design
    /// point (+ static), and whether the anti-roll bar takes it rather
    /// than `travel` (the axle)
    pub wheel_x: f32,
    pub arb_wheel: bool,
}

pub struct Links {
    w: World,
    body: BodyId,
    link: [Link; 4],
    /// the trailing arms' bodies (they hang on the chassis; their mass is
    /// taken off the chassis body)
    arms: Vec<BodyId>,
    arm_mass: f32,
    /// the axle's torque reaction (AxleSuspensionData f7) when the rear is
    /// one
    torque_reaction: Option<f32>,
    /// the gearbox's output torque this step (engine x clutch x ratio), N m
    drive_torque: f32,
    /// the chassis state last handed back (to see the rig move it itself)
    last: (Vec3, Quat, Vec3, Vec3),
}

impl Links {
    pub fn enabled() -> bool {
        crate::envc::var("EVOVIEW_RIG_ODE").map_or(true, |v| v == "links")
    }

    /// None unless the front is a double wishbone with tie rods and the
    /// rear one too, or (unless EVOVIEW_REAR_LAYOUT_OLD=1) a trailing arm,
    /// an old multilink or an axle with their points.
    #[allow(clippy::too_many_arguments)]
    pub fn new(mass: f32, inertia: Vec3, m_unsprung: [f32; 2], geo: [&Geometry; 2], anchor: &[Vec3; 4], cg_local: Vec3, x_static: [f32; 4], mr: [f32; 2], radius: [f32; 2]) -> Option<Links> {
        let dw = |g: &Geometry| g.kind == SuspKind::DoubleWishbone && g.low.is_some() && g.up.is_some() && g.steer.is_some();
        let rear_ok = |g: &Geometry| match g.layout.as_deref() {
            Some(Layout::Trailing { top, bottom, .. }) => g.kind == SuspKind::TrailingArm && g.hinge.is_some() && (*top - *bottom).length() > 1e-4,
            Some(Layout::MultiLink(l)) => g.kind == SuspKind::MultiLink && l.len() >= 5,
            Some(Layout::Axle { links, .. }) => g.kind == SuspKind::Axle && links.len() >= 4,
            None => false,
        };
        if !dw(geo[0]) || !(dw(geo[1]) || rear_ok(geo[1])) {
            return None;
        }
        let mut w = evo_world();
        let body = w.body_create();
        let set_mass = |w: &mut World, b: BodyId, mass: f32, inertia: Vec3| {
            let mut m = Mass { mass: mass as f64, ..Default::default() };
            m.i[0] = inertia.x as f64;
            m.i[5] = inertia.y as f64;
            m.i[10] = inertia.z as f64;
            w.body_set_mass(b, &m);
        };
        let rod = |w: &mut World, b1: BodyId, b2: BodyId, a: Vec3, b: Vec3| {
            let j = w.joint_create_dball(None);
            w.joint_attach(j, Some(b1), Some(b2));
            let (a, b) = (d3(a), d3(b));
            w.joint_set_dball_anchor1(j, a[0], a[1], a[2]);
            w.joint_set_dball_anchor2(j, b[0], b[1], b[2]);
            w.joint_set_erp_cfm_param(j, PARAM_ERP, ERP);
            w.joint_set_erp_cfm_param(j, PARAM_CFM, CFM);
            j
        };
        // the hinges take the joint ERP / CFM through their own params
        // (FUN_14242bb90 -> each joint's vt+8, as the rods)
        let hinge = |w: &mut World, b1: BodyId, b2: BodyId, at: Vec3, axis: Vec3| {
            let j = w.joint_create_hinge(None);
            w.joint_attach(j, Some(b1), Some(b2));
            let (a, x) = (d3(at), d3(axis));
            w.joint_set_hinge_anchor(j, a[0], a[1], a[2]);
            w.joint_set_hinge_axis(j, x[0], x[1], x[2]);
            w.joint_set_hinge_param(j, PARAM_ERP, ERP);
            w.joint_set_hinge_param(j, PARAM_CFM, CFM);
            j
        };
        let box_body = |w: &mut World, m: f32, size: Vec3, at: Vec3| {
            let b = w.body_create();
            w.body_set_mass(b, &Mass::box_total(m.max(0.1) as f64, size.x as f64, size.y as f64, size.z as f64));
            let p = d3(at);
            w.body_set_position(b, p[0], p[1], p[2]);
            b
        };
        let (mut arms, mut arm_mass) = (Vec::new(), 0.0f32);
        // the axle body, shared by both rear wheels
        let axle = match geo[1].layout.as_deref().filter(|_| !dw(geo[1])) {
            Some(Layout::Axle { mass, links, .. }) => {
                let c = 0.5 * ((anchor[2] - cg_local) + (anchor[3] - cg_local));
                let track = (anchor[2].x - anchor[3].x).abs();
                let b = box_body(&mut w, if *mass > 0.0 { *mass } else { 2.0 * m_unsprung[1] }, Vec3::new(track, 0.2, 0.5), c);
                for (car, ax) in links {
                    rod(&mut w, body, b, c + *car, c + *ax);
                }
                Some((b, c))
            }
            _ => None,
        };
        let link = [0usize, 1, 2, 3].map(|k| {
            let g = geo[k / 2];
            // FR FL RR RL: the left wheels (odd) mirror the data's x
            // (the game: when the design point's x > 0, so a wheel on the
            // centre line - the Morgan's rear - takes the data as it is)
            let href = anchor[k] - cg_local;
            let mir = |p: Vec3| if href.x > 0.0 { Vec3::new(-p.x, p.y, p.z) } else { p };
            let pt = |p: Vec3| mir(p) + href;
            let hub_m = if g.hub_mass > 0.0 { g.hub_mass } else { 20.0 };
            let mut l = Link { hub: body, off: Vec3::ZERO, tie: None, href, tie_body: Vec3::ZERO, rack_per_rad: 0.0, ball_up: Vec3::Y * 0.1, ball_low: -Vec3::Y * 0.1, spring: Spring::Wheel, x_static: x_static[k], mr: mr[k / 2].max(1e-3), toe_x: 0.0, tie_side: 1.0, yaw: None, arb_wheel: false };
            // rack per radian: turning the hub by dθ about the axis K..kd
            // moves the toe rod's hub end by dθ kd x (P8 - K); its body end
            // slides on x to keep the rod's length
            let rpr = |kb: Vec3, kd: Vec3, p6: Vec3, p8: Vec3| {
                let rod_v = p8 - p6;
                if rod_v.x.abs() > 1e-4 { rod_v.dot(kd.cross(p8 - kb)) / rod_v.x } else { 0.0 }
            };
            if k >= 2 && !dw(g) {
                match g.layout.as_deref() {
                    Some(Layout::Trailing { top, bottom, car_steer, tyre_steer, steer_to_body }) => {
                        let (hi, he) = g.hinge.unwrap();
                        let arm = box_body(&mut w, 0.25 * hub_m, Vec3::new(0.2, 0.6, 0.6), href);
                        let hub = box_body(&mut w, 0.75 * hub_m, Vec3::new(0.2, 0.6, 0.6), href);
                        arms.push(arm);
                        arm_mass += 0.25 * hub_m;
                        hinge(&mut w, body, arm, 0.5 * (pt(hi) + pt(he)), mir(hi - he));
                        // the game's anchor: the wheel centre in the arm's
                        // frame (zero) read as a world point
                        let kd = mir(*top - *bottom).normalize_or_zero();
                        hinge(&mut w, arm, hub, Vec3::ZERO, kd);
                        let b1 = if *steer_to_body { body } else { arm };
                        let tie = rod(&mut w, b1, hub, pt(*car_steer), pt(*tyre_steer));
                        l.hub = hub;
                        l.tie = Some(tie);
                        // the rod's inner end in its body's frame (the
                        // arm sits at the wheel centre, unturned)
                        l.tie_body = if *steer_to_body { pt(*car_steer) } else { mir(*car_steer) };
                        l.rack_per_rad = rpr(-href, kd, pt(*car_steer) - href, mir(*tyre_steer));
                        l.ball_low = mir(*bottom);
                        l.ball_up = mir(*top);
                        l.tie_side = sign0(tyre_steer.z);
                        return l;
                    }
                    Some(Layout::MultiLink(rods)) => {
                        let hub = box_body(&mut w, hub_m, Vec3::new(0.2, 0.6, 0.6), href);
                        let mut tie = None;
                        for (car, tyre) in rods {
                            tie = Some(rod(&mut w, body, hub, pt(*car), pt(*tyre)));
                        }
                        let (car, tyre) = *rods.last().unwrap();
                        l.hub = hub;
                        l.tie = tie;
                        l.tie_body = pt(car);
                        l.rack_per_rad = rpr(href, Vec3::Y, pt(car), pt(tyre));
                        l.tie_side = sign0(tyre.z);
                        return l;
                    }
                    Some(Layout::Axle { attach, .. }) => {
                        let (b, c) = axle.unwrap();
                        let off = Vec3::new(href.x - c.x, 0.0, 0.0);
                        l.hub = b;
                        l.off = off;
                        l.yaw = Some(0.0);
                        // the rack's metres per radian: the wheel turns by
                        // 10 x (rack + toeOutLinear) (0x1424285d0)
                        l.rack_per_rad = 0.1;
                        l.ball_low = off - Vec3::Y * 0.1;
                        l.ball_up = off + Vec3::Y * 0.1;
                        l.spring = Spring::Axle { at: off * *attach, base: c + off * *attach };
                        l.arb_wheel = true;
                        return l;
                    }
                    None => unreachable!(),
                }
            }
            let (u0, u1, ub) = g.up.unwrap();
            let (l0, l1, lb) = g.low.unwrap();
            let (t0, t1) = g.steer.unwrap();
            let hub = box_body(&mut w, m_unsprung[k / 2], Vec3::new(0.2, 0.6, 0.6), href);
            // the game's order: upper rear/front legs, lower, tie rod
            rod(&mut w, body, hub, pt(u1), pt(ub));
            rod(&mut w, body, hub, pt(u0), pt(ub));
            rod(&mut w, body, hub, pt(l1), pt(lb));
            rod(&mut w, body, hub, pt(l0), pt(lb));
            let tie = rod(&mut w, body, hub, pt(t0), pt(t1));
            let (kb, ku) = (pt(lb), pt(ub));
            let kd = (ku - kb).normalize_or_zero();
            let (p6, p8) = (pt(t0), pt(t1));
            let rack_per_rad = rpr(kb, kd, p6, p8);
            let spring = match g.coil {
                None => Spring::Wheel,
                Some((top, bot)) => {
                    let a = 0.5 * (pt(l0) + pt(l1));
                    let b = pt(lb);
                    let p9 = pt(bot);
                    let ab = b - a;
                    let len = ab.length().max(1e-4);
                    let t = (p9 - a).dot(ab) / (len * len);
                    let r = (p9 - a) - ab * t;
                    let d = r.length();
                    let (d, perp) = if d <= 1e-5 { (0.0, Vec3::ZERO) } else { (d, r / d) };
                    Spring::Arm { top: pt(top), a, b: mir(lb), t, d, perp, len, rest: (pt(top) - p9).length() }
                }
            };
            Link { hub, off: Vec3::ZERO, tie: Some(tie), href, tie_body: p6, rack_per_rad, ball_up: mir(ub), ball_low: mir(lb), spring, x_static: x_static[k], mr: mr[k / 2].max(1e-3), toe_x: 0.0, tie_side: if t1.z < 0.0 { -1.0 } else { 1.0 }, yaw: None, arb_wheel: false }
        });
        // the chassis weighs the car less the hubs (rigcar); the arms hang
        // on it as their own bodies
        set_mass(&mut w, body, mass - arm_mass, inertia);
        let torque_reaction = match geo[1].layout.as_deref().filter(|_| axle.is_some()) {
            Some(Layout::Axle { torque_reaction, .. }) => Some(*torque_reaction),
            _ => None,
        };
        if crate::envc::var_os("EVOVIEW_RIG_LINKLOG").is_some() {
            for ax in 0..2 {
                if let (1, Some(Layout::Axle { links, attach, mass, torque_reaction, .. })) = (ax, geo[1].layout.as_deref()) {
                    println!("LINK axle: attach {attach} mass {mass} torque reaction {torque_reaction} rods (body -> axle, from its centre) {links:?}");
                }
                println!("LINK geometry {}: roll centre {:.3} m over the ground, instant centre {:?}", ["front", "rear"][ax], roll_centre(geo[ax], anchor[ax * 2] - cg_local, radius[ax]).0, roll_centre(geo[ax], anchor[ax * 2] - cg_local, radius[ax]).1);
            }
        }
        Some(Links { w, body, link, arms, arm_mass, torque_reaction, drive_torque: 0.0, last: (Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO) })
    }

    /// At rest at (cg, q): the hubs back where they were built, nothing
    /// moving (a reset to the track)
    /// `up`: each hub's rest above its design point (body up), m.
    pub fn reset(&mut self, cg: Vec3, q: Quat, up: [f32; 4]) {
        // each hub body where its wheels' rest puts it (the axle: the mean
        // of its two); a trailing arm with its hub
        let mut done: Vec<BodyId> = Vec::new();
        for k in 0..4 {
            let hub = self.link[k].hub;
            if done.contains(&hub) {
                continue;
            }
            done.push(hub);
            let ks: Vec<usize> = (0..4).filter(|&j| self.link[j].hub == hub).collect();
            let at = ks.iter().map(|&j| self.link[j].href - self.link[j].off + Vec3::Y * up[j]).sum::<Vec3>() / ks.len() as f32;
            self.put(hub, cg + q * at, q, Vec3::ZERO, Vec3::ZERO);
        }
        for (i, arm) in self.arms.clone().into_iter().enumerate() {
            let k = 2 + i.min(1);
            self.put(arm, cg + q * (self.link[k].href + Vec3::Y * up[k]), q, Vec3::ZERO, Vec3::ZERO);
        }
        self.put(self.body, cg, q, Vec3::ZERO, Vec3::ZERO);
        self.last = (cg, q, Vec3::ZERO, Vec3::ZERO);
    }

    /// every body but the chassis, once each
    fn others(&self) -> Vec<BodyId> {
        let mut v: Vec<BodyId> = Vec::new();
        for b in self.link.iter().map(|l| l.hub).chain(self.arms.iter().copied()) {
            if !v.contains(&b) {
                v.push(b);
            }
        }
        v
    }

    fn get(&self, b: BodyId) -> (Vec3, Quat, Vec3, Vec3) {
        let b = &self.w.bodies[b];
        (f3(&b.pos), Quat::from_xyzw(b.q[1] as f32, b.q[2] as f32, b.q[3] as f32, b.q[0] as f32).normalize(), f3(&b.lvel), f3(&b.avel))
    }
    fn put(&mut self, b: BodyId, p: Vec3, q: Quat, v: Vec3, wv: Vec3) {
        let (p, v, wv) = (d3(p), d3(v), d3(wv));
        self.w.body_set_position(b, p[0], p[1], p[2]);
        self.w.body_set_quaternion(b, &[q.w as f64, q.x as f64, q.y as f64, q.z as f64]);
        self.w.body_set_linear_vel(b, v[0], v[1], v[2]);
        self.w.body_set_angular_vel(b, wv[0], wv[1], wv[2]);
    }

    /// A new chassis mass and inertia (the fuel burnt off).
    pub fn set_mass(&mut self, mass: f32, inertia: Vec3) {
        let mut m = Mass { mass: (mass - self.arm_mass) as f64, ..Default::default() };
        m.i[0] = inertia.x as f64;
        m.i[5] = inertia.y as f64;
        m.i[10] = inertia.z as f64;
        self.w.body_set_mass(self.body, &m);
    }

    /// The rig's chassis state: when the rig moved it (placing the car, an
    /// impulse off a wall), carry the hubs along rigidly.
    pub fn sync(&mut self, cg: Vec3, q: Quat, v: Vec3, w: Vec3) {
        let (c0, q0, v0, w0) = self.last;
        if (cg, q, v, w) == (c0, q0, v0, w0) {
            return;
        }
        let dq = q * q0.inverse();
        for b in self.others() {
            let (p, hq, hv, hw) = self.get(b);
            let rel = dq * (p - c0);
            let rv = dq * (hv - (v0 + w0.cross(p - c0)));
            let p1 = cg + rel;
            self.put(b, p1, (dq * hq).normalize(), v + w.cross(rel) + rv, w + dq * (hw - w0));
        }
        self.put(self.body, cg, q, v, w);
        self.last = (cg, q, v, w);
    }

    /// The gearbox's output torque for the axle's torque reaction, N m.
    pub fn set_drive_torque(&mut self, t: f32) {
        self.drive_torque = t;
    }

    /// Each wheel's yaw (steer + toe), rad, as rack travel.
    /// corner k's tie-rod travel per radian of wheel angle, m
    pub fn rack_per_rad(&self, k: usize) -> f32 {
        self.link[k].rack_per_rad
    }

    /// toe_out_linear per axle (m, toe-out +): the game moves the tie rod's
    /// body end by sign(hub x) x sign(the rod's hub end z) x it
    /// (FUN_142413050), outboard with the rod ahead of the axle.
    pub fn set_toe_linear(&mut self, lin: [f32; 2]) {
        for k in 0..4 {
            let l = &mut self.link[k];
            l.toe_x = sign0(l.href.x) * l.tie_side * lin[k / 2];
        }
    }

    pub fn set_wheel_angles(&mut self, ang: [f32; 4]) {
        for k in 0..4 {
            let l = &mut self.link[k];
            // the axle turns the wheel's frame: 10 x (rack + toe) rad
            if l.yaw.is_some() {
                l.yaw = Some(ang[k] + l.toe_x / l.rack_per_rad);
                continue;
            }
            let Some(tie) = l.tie else { continue };
            let at = l.tie_body + Vec3::X * (ang[k] * l.rack_per_rad + l.toe_x);
            if let JointKind::DBall(d) = &mut self.w.joints[tie].kind {
                d.anchor1[0] = at.x as f64;
                d.anchor1[1] = at.y as f64;
                d.anchor1[2] = at.z as f64;
            }
        }
    }

    pub fn kin(&self) -> [Kin; 4] {
        let (cg, q, v, w) = self.get(self.body);
        let r = Mat3::from_quat(q);
        let up = r * Vec3::Y;
        let pv = |p: Vec3, c: Vec3, v: Vec3, w: Vec3| v + w.cross(p - c);
        [0usize, 1, 2, 3].map(|k| {
            let l = &self.link[k];
            let (bp, hq, bv, hw) = self.get(l.hub);
            let hr = Mat3::from_quat(hq);
            // the wheel centre on its body (the axle's end), its velocity,
            // and the wheel's frame (the axle's turned by its yaw)
            let hp = bp + hr * l.off;
            let hv = bv + hw.cross(hr * l.off);
            let rot = l.yaw.map_or(hr, |y| hr * Mat3::from_rotation_y(y));
            let href = cg + r * l.href;
            let kb = bp + hr * l.ball_low;
            let kd = (hr * (l.ball_up - l.ball_low)).normalize_or_zero();
            let mut kn = Kin {
                hub: hp,
                rot,
                v: hv,
                w: hw,
                href,
                travel: 0.0,
                rate: 0.0,
                top: href,
                bottom: hp,
                axis: up,
                hub_share: 1.0,
                pivot: href,
                per_wheel: 1.0,
                kp: (kb, kd),
                wheel_x: l.x_static + (hp - href).dot(up),
                arb_wheel: l.arb_wheel,
            };
            match l.spring {
                Spring::Wheel => {
                    kn.travel = l.x_static + (hp - href).dot(up);
                    kn.rate = (hv - pv(href, cg, v, w)).dot(up);
                }
                Spring::Arm { top, a, b, t, d, perp, len, rest } => {
                    let aw = cg + r * a;
                    let bw = hp + hr * b;
                    let ab = bw - aw;
                    let u = ab.normalize_or_zero();
                    let mut pw = r * perp;
                    pw -= u * pw.dot(u);
                    let pw = pw.normalize_or_zero();
                    let bot = aw + ab * t + pw * d;
                    let (va, vb) = (pv(aw, cg, v, w), pv(bw, hp, hv, hw));
                    let om = ab.cross(vb - va) / (len * len);
                    let vbot = va + om.cross(bot - aw);
                    let tw = cg + r * top;
                    let ax = (tw - bot).normalize_or_zero();
                    let vt = pv(tw, cg, v, w);
                    kn.travel = l.x_static + (rest - (tw - bot).length()) / l.mr;
                    kn.rate = (vbot - vt).dot(ax) / l.mr;
                    kn.top = tw;
                    kn.bottom = bw;
                    kn.axis = ax;
                    kn.hub_share = t;
                    kn.pivot = aw;
                    kn.per_wheel = 1.0 / l.mr;
                }
                Spring::Axle { at, base } => {
                    let aw = bp + hr * at;
                    let bw = cg + r * base;
                    kn.travel = l.x_static + (aw - bw).dot(up);
                    kn.rate = (pv(aw, bp, bv, hw) - pv(bw, cg, v, w)).dot(up);
                    kn.top = bw;
                    kn.bottom = aw;
                    kn.pivot = bw;
                }
            }
            kn
        })
    }

    /// One substep with the chassis' and hubs' forces (torques about each
    /// body's centre); returns the chassis' new state.
    pub fn step(&mut self, f_body: Vec3, t_body: Vec3, f_hub: &[Vec3; 4], t_hub: &[Vec3; 4], dt: f32) -> (Vec3, Quat, Vec3, Vec3) {
        let add = |w: &mut World, b: BodyId, f: Vec3, t: Vec3| {
            let (f, t) = (d3(f), d3(t));
            w.body_add_force(b, f[0], f[1], f[2]);
            w.body_add_torque(b, t[0], t[1], t[2]);
        };
        add(&mut self.w, self.body, f_body, t_body);
        // the axle's torque reaction (20260907 FUN_1422e6120's tail,
        // 20261209 FUN_142547d40 with the rear an axle, car+0x8a54 == 2):
        // torquereaction x the gearbox's output torque about the chassis'
        // own z, minus that about the axle's (addRelTorque, vt+0x148)
        if let (Some(tr), Some(l)) = (self.torque_reaction, self.link.iter().find(|l| l.yaw.is_some())) {
            let ax = l.hub;
            let t = tr * self.drive_torque;
            let (_, qc, _, _) = self.get(self.body);
            let (_, qa, _, _) = self.get(ax);
            add(&mut self.w, self.body, Vec3::ZERO, qc * Vec3::Z * t);
            add(&mut self.w, ax, Vec3::ZERO, qa * Vec3::Z * -t);
        }
        // the torques come about each wheel centre: on the axle that is
        // off its body's centre
        for k in 0..4 {
            let l = &self.link[k];
            let (_, hq, _, _) = self.get(l.hub);
            let arm = Mat3::from_quat(hq) * l.off;
            add(&mut self.w, l.hub, f_hub[k], t_hub[k] + arm.cross(f_hub[k]));
        }
        self.w.quick_step(dt as f64);
        self.last = self.get(self.body);
        self.last
    }
}

/// Front-view roll centre of the right-hand (-x) corner at design: the arms
/// projected on x/y, their instant centre, the line from the contact patch
/// through it crossing the car's centre line. (height over the ground,
/// instant centre in the CG frame)
pub fn roll_centre(g: &Geometry, href: Vec3, radius: f32) -> (f32, glam::Vec2) {
    let (Some((u0, u1, ub)), Some((l0, l1, lb))) = (g.up, g.low) else { return (f32::NAN, glam::Vec2::NAN) };
    let p = |v: Vec3| glam::Vec2::new(v.x + href.x, v.y + href.y);
    let (ua, ubp) = (p(0.5 * (u0 + u1)), p(ub));
    let (la, lbp) = (p(0.5 * (l0 + l1)), p(lb));
    // intersect lines ua..ubp and la..lbp
    let (d1, d2) = (ubp - ua, lbp - la);
    let den = d1.x * d2.y - d1.y * d2.x;
    let ic = if den.abs() < 1e-9 { glam::Vec2::new(f32::INFINITY, f32::INFINITY) } else {
        let t = ((la.x - ua.x) * d2.y - (la.y - ua.y) * d2.x) / den;
        ua + d1 * t
    };
    let cp = glam::Vec2::new(href.x, href.y - radius);
    let s = (0.0 - cp.x) / (ic.x - cp.x);
    let y = cp.y + (ic.y - cp.y) * s;
    (y - cp.y, ic)
}
