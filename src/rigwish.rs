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
/// the game's radians -> degrees (float 57.295826 widened)
const TO_DEG: f64 = 57.29582595825195;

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
    /// takes at `bottom` (the rest goes into the arm's body pivot `pivot`;
    /// 1 unless EVOVIEW_COIL_SHARE_OLD=1)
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

/// The chassis' twist between the axles, as the game builds it (Sept
/// 20260907 / Dec 20261209):
///
/// - the car is always built with it (the car ctor's flag car+0x8cb0, Dec
///   +0x8aba, is passed as 1 by its only caller, 0x1424fc3c4 Dec): a second
///   chassis body car+0x368 (Dec +0x350) beside the main one car+0x360
///   (Dec +0x348), both at the centre of mass ("Using chassis torsion",
///   FUN_14221e010, Dec FUN_14245f610: the suspension build);
/// - the rear axle's suspensions, anti-roll bar and flex bar hang on the
///   second body (wheel index >= 2: FUN_14240fae0 / FUN_142421550 .. pick
///   car+0x368, FUN_14221dcd0), everything else on the main one;
/// - mass: each body a box of the body_box sizes at its share of the total
///   (FUN_14223b220, Dec FUN_14247ebd0): the main body -zr / (zf - zr), the
///   front axle's static share, from suspension 0 and 2's design points
///   (susp vtable +0x60, Dec susp+0x408);
/// - joint: when GeneralCarData f14 torsionalStiffness (car+0x9440, Dec
///   +0x92c0, loaded in FUN_142228810 / Dec FUN_14246a7d0 from general+0x50,
///   f15 +0x54 into car+0x9448 / Dec +0x92c8) > 0, an ODE hinge
///   (HingeJointODE, Dec 0x1427d4180: world ERP / CFM) main -> second,
///   anchored at the main body's centre on its forward (z) axis; else a
///   fixed joint;
/// - each car step (FUN_142235790, Dec 0x142479088) the hinge's angle and
///   rate (rad) x 57.29582595825195 x stiffness, then x damping, go on as
///   body-relative torques (dBodyAddRelTorque, RigidBodyODE vtable +0x148
///   Dec): (0, 0, -T) on the main body, (0, 0, +T) on the second.
///
/// EVOVIEW_RIG_TORSION=0: one rigid chassis body (the old evoview).
struct Torsion {
    rear: BodyId,
    hinge: Option<JointId>,
    /// N m / deg, N m s / deg
    k: f64,
    c: f64,
    /// the main (front) body's share of the chassis mass
    share: f32,
    /// the second body's mass and inertia: (1 - share) of the chassis
    /// alone - the fuel is a body welded to the main one (Sept
    /// 0x14221e010: car+0x370 fixed to car+0x360), so the main body takes
    /// it and its burn (EVOVIEW_TORSION_SPLIT_OLD=1: the share of
    /// everything, fuel in, as before - then None)
    rear_mass: Option<(f32, Vec3)>,
}

/// EVOVIEW_TORSION_SPLIT_OLD=1: the two chassis bodies' split as before -
/// the share from the design points against the centre of mass with the
/// fuel and corner bodies in, and that share of the fuel on the main body
pub fn torsion_split_old() -> bool {
    crate::envc::var_os("EVOVIEW_TORSION_SPLIT_OLD").is_some()
}

pub struct Links {
    w: World,
    body: BodyId,
    torsion: Option<Torsion>,
    /// the fuel tank: its own body welded to the main chassis body, and
    /// where it sits on the main body (its frame) - see Links::new's `tank`
    fuel: Option<(BodyId, Vec3)>,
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
    /// EVOVIEW_COIL_SHARE_OLD=1: the wishbone coilover's bottom force split
    /// as a lever - its fraction t on the hub at the lower ball joint, the
    /// rest into the chassis at the arm's body pivot - as before. The game
    /// (SuspensionWishboneCoil slot 0xe0, 20260907 FUN_142433150, 20261209
    /// FUN_1426c3a70) pushes (spring + damping) x the unit line on the
    /// chassis at the top mount (body vt+0x150 / Dec +0x178,
    /// dBodyAddForceAtPos) and all of it, negated, on the hub body at the
    /// virtual-arm point itself (slot 0x20, FUN_142433440 / FUN_1426c3b60:
    /// the hub's addForceAtPos at susp+0x38 / Dec +0x48, the point
    /// FUN_142432410 puts at fraction t along the arm and d off it). The
    /// lever split lost the d x F couple whenever the mount sits off the
    /// arm's line (the 296 GT3: a pitch couple that stood the car 50 / 50
    /// on its wheels instead of its data's 45 / 55).
    pub fn coil_share_old() -> bool {
        static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *V.get_or_init(|| crate::envc::var("EVOVIEW_COIL_SHARE_OLD").is_ok_and(|v| v != "0"))
    }

    pub fn arb_coil_old() -> bool {
        crate::envc::var_os("EVOVIEW_ARB_COIL_OLD").is_some()
    }

    pub fn enabled() -> bool {
        crate::envc::var("EVOVIEW_RIG_ODE").map_or(true, |v| v == "links")
    }

    /// Whether `new` can build the rods for these layouts (the front a
    /// double wishbone with its tie rod, the rear one too or a trailing
    /// arm, old multilink or axle with their points); otherwise the car
    /// runs on the explicit integrator.
    pub fn layouts_ok(geo: [&Geometry; 2]) -> bool {
        let dw = |g: &Geometry| g.kind == SuspKind::DoubleWishbone && g.low.is_some() && g.up.is_some() && g.steer.is_some();
        let rear_ok = |g: &Geometry| match g.layout.as_deref() {
            Some(Layout::Trailing { top, bottom, .. }) => g.kind == SuspKind::TrailingArm && g.hinge.is_some() && (*top - *bottom).length() > 1e-4,
            Some(Layout::MultiLink(l)) => g.kind == SuspKind::MultiLink && l.len() >= 5,
            Some(Layout::Axle { links, .. }) => g.kind == SuspKind::Axle && links.len() >= 4,
            None => false,
        };
        dw(geo[0]) && (dw(geo[1]) || rear_ok(geo[1]))
    }

    /// None unless the front is a double wishbone with tie rods and the
    /// rear one too, or (unless EVOVIEW_REAR_LAYOUT_OLD=1) a trailing arm,
    /// an old multilink or an axle with their points.
    #[allow(clippy::too_many_arguments)]
    /// `origin`: the game's chassis origin (the chassis' own centre of
    /// mass, without the fuel body) from `cg_local`; `m_fuel` / `i_box`:
    /// the fuel's mass and the chassis box's own inertia (for the two
    /// bodies' split).
    ///
    /// `tank`: Some(GeneralCarData tankPosition) makes the fuel a body of
    /// its own, as the game's builder does (20260907 0x14221e010: car+0x370,
    /// a 0.5 m box, fixed to the main chassis body car+0x360 with a joint
    /// at car+0x380; 20261209 car+0x358 on +0x348): `cg_local` is then the
    /// chassis origin (the chassis bodies' own centre, no fuel in them),
    /// the fuel body sits at origin + tank, `m_fuel` on it, and the chassis
    /// bodies carry `mass` less the fuel on the box's inertia `i_box`. Its
    /// mass follows the tank once a second (set_fuel). None: the fuel
    /// folded into the main body, `inertia` its parallel-axis sum (the
    /// load-time tank, EVOVIEW_FUEL_TANK_OLD=1).
    pub fn new(mass: f32, inertia: Vec3, m_unsprung: [f32; 2], geo: [&Geometry; 2], anchor: &[Vec3; 4], cg_local: Vec3, x_static: [f32; 4], mr: [f32; 2], radius: [f32; 2], torsion: (f32, f32), origin: Vec3, m_fuel: f32, i_box: Vec3, tank: Option<Vec3>) -> Option<Links> {
        if !Self::layouts_ok(geo) {
            return None;
        }
        let dw = |g: &Geometry| g.kind == SuspKind::DoubleWishbone && g.low.is_some() && g.up.is_some() && g.steer.is_some();
        let mut w = evo_world();
        let body = w.body_create();
        // the chassis' twist: a second body for the rear axle (see Torsion);
        // AC1 cars carry no torsion data and stay one body
        let torsion = (crate::envc::var("EVOVIEW_RIG_TORSION").map_or(true, |v| v != "0") && torsion.0 != 0.0).then(|| {
            // the game's (FUN_14223b220, Dec FUN_14247ebd0): suspension 0's
            // and 2's design points (susp vt+0x60, f32), which hang from
            // the chassis origin
            let o = if torsion_split_old() { cg_local } else { cg_local + origin };
            let (zf, zr) = ((anchor[0] - o).z, (anchor[2] - o).z);
            let r = -zr / zf;
            let share = if r.is_finite() && r > 0.0 { r / (r + 1.0) } else { 0.5 };
            let rear = w.body_create();
            let hinge = (torsion.0 > 0.0).then(|| {
                // both bodies at the origin, unrotated: the main body's
                // centre and forward axis - the game's main body centre is
                // the chassis origin (no fuel in it), `origin` from ours
                let j = w.joint_create_hinge(None);
                w.joint_attach(j, Some(body), Some(rear));
                let h = if torsion_split_old() { [0.0; 3] } else { d3(origin) };
                w.joint_set_hinge_anchor(j, h[0], h[1], h[2]);
                w.joint_set_hinge_axis(j, 0.0, 0.0, 1.0);
                j
            });
            if hinge.is_none() {
                let j = w.joint_create_fixed(None);
                w.joint_attach(j, Some(body), Some(rear));
                w.joint_set_fixed(j);
            }
            Torsion { rear, hinge, k: torsion.0 as f64, c: torsion.1 as f64, share, rear_mass: None }
        });
        let rear_body = torsion.as_ref().map_or(body, |t| t.rear);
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
                // on the rear chassis body when there are two (the axle's
                // ctor takes car+0x368, else +0x360)
                for (car, ax) in links {
                    rod(&mut w, rear_body, b, c + *car, c + *ax);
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
            // the rear axle's linkage on the second body (every layout's
            // ctor: index >= 2 takes car+0x368 when there is one - the
            // trailing arm 0x142428b90, the multilink 0x14241eaf0, the
            // wishbone 0x142421550 ..)
            let chassis = if k >= 2 { rear_body } else { body };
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
                        hinge(&mut w, chassis, arm, 0.5 * (pt(hi) + pt(he)), mir(hi - he));
                        // the game's anchor: the wheel centre in the arm's
                        // frame (zero) read as a world point
                        let kd = mir(*top - *bottom).normalize_or_zero();
                        hinge(&mut w, arm, hub, Vec3::ZERO, kd);
                        let b1 = if *steer_to_body { chassis } else { arm };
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
                            tie = Some(rod(&mut w, chassis, hub, pt(*car), pt(*tyre)));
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
            rod(&mut w, chassis, hub, pt(u1), pt(ub));
            rod(&mut w, chassis, hub, pt(u0), pt(ub));
            rod(&mut w, chassis, hub, pt(l1), pt(lb));
            rod(&mut w, chassis, hub, pt(l0), pt(lb));
            let tie = rod(&mut w, chassis, hub, pt(t0), pt(t1));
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
            // the anti-roll bar (FUN_142406040, Dec FUN_142697a20) pushes
            // k x the wheel centres' height difference on each hub at its
            // centre along the chassis' up, the chassis at the same point -
            // the coilover corners too (EVOVIEW_ARB_COIL_OLD=1: k x the
            // coilover travel difference on the spring's line)
            let arb_wheel = matches!(spring, Spring::Arm { .. }) && !Links::arb_coil_old();
            Link { hub, off: Vec3::ZERO, tie: Some(tie), href, tie_body: p6, rack_per_rad, ball_up: mir(ub), ball_low: mir(lb), spring, x_static: x_static[k], mr: mr[k / 2].max(1e-3), toe_x: 0.0, tie_side: if t1.z < 0.0 { -1.0 } else { 1.0 }, yaw: None, arb_wheel }
        });
        // the chassis weighs the car less the hubs (rigcar); the arms hang
        // on it as their own bodies
        // the second body: (1 - share) of the chassis without the fuel (and
        // without the arms, which are bodies of their own here); fixed
        // from now on - the burn goes on the main body with the fuel
        let mut torsion = torsion;
        if let Some(t) = torsion.as_mut().filter(|_| !torsion_split_old()) {
            let s = 1.0 - t.share;
            t.rear_mass = Some(((mass - arm_mass - m_fuel).max(1.0) * s, i_box * s));
        }
        let fuel = tank.map(|t| {
            // the fuel body: a 0.5 m box at the chassis origin + tankPosition,
            // welded to the main body (the fixed joint takes the world's ERP
            // / CFM, as the torsion's fixed joint)
            let at = origin + t;
            let f = box_body(&mut w, m_fuel.max(FUEL_MIN), Vec3::splat(FUEL_BOX), at);
            let j = w.joint_create_fixed(None);
            w.joint_attach(j, Some(body), Some(f));
            w.joint_set_fixed(j);
            (f, at)
        });
        if fuel.is_some() {
            chassis_mass(&mut w, body, torsion.as_ref(), mass - arm_mass - m_fuel, i_box);
        } else {
            chassis_mass(&mut w, body, torsion.as_ref(), mass - arm_mass, inertia);
        }
        // EVOVIEW_AXLE_TORQUE_REACTION=0: none (the axle's other parts stay)
        let tr_on = crate::envc::var("EVOVIEW_AXLE_TORQUE_REACTION").map_or(true, |v| v != "0");
        let torque_reaction = match geo[1].layout.as_deref().filter(|_| axle.is_some() && tr_on) {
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
        Some(Links { w, body, torsion, fuel, link, arms, arm_mass, torque_reaction, drive_torque: 0.0, last: (Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO) })
    }

    /// The chassis body corner k's linkage hangs on.
    fn chassis(&self, k: usize) -> BodyId {
        match &self.torsion {
            Some(t) if k >= 2 => t.rear,
            _ => self.body,
        }
    }

    /// (stiffness N m / deg, damping N m s / deg, the main body's mass
    /// share) when the chassis is two bodies
    pub fn torsion_params(&self) -> Option<(f32, f32, f32)> {
        self.torsion.as_ref().map(|t| (t.k as f32, t.c as f32, t.share))
    }

    /// (tests) every body the rods build, by role: ("main" / "second" /
    /// "fuel" / "hub k" / "axle" / "arm k", mass, centre (world), inertia
    /// about it in the world frame); the main body first.
    #[cfg(test)]
    pub fn bodies_test(&self) -> Vec<(String, f64, glam::DVec3, glam::DMat3)> {
        let one = |name: String, b: BodyId| {
            let bb = &self.w.bodies[b];
            let i = &bb.mass.i;
            let il = glam::DMat3::from_cols(glam::DVec3::new(i[0], i[4], i[8]), glam::DVec3::new(i[1], i[5], i[9]), glam::DVec3::new(i[2], i[6], i[10]));
            let q = glam::DQuat::from_xyzw(bb.q[1], bb.q[2], bb.q[3], bb.q[0]).normalize();
            let r = glam::DMat3::from_quat(q);
            (name, bb.mass.mass, glam::DVec3::new(bb.pos[0], bb.pos[1], bb.pos[2]), r * il * r.transpose())
        };
        let mut v = vec![one("main".into(), self.body)];
        if let Some(t) = &self.torsion {
            v.push(one("second".into(), t.rear));
        }
        if let Some((f, _)) = self.fuel {
            v.push(one("fuel".into(), f));
        }
        let mut seen = Vec::new();
        for (k, l) in self.link.iter().enumerate() {
            if l.hub != self.body && !seen.contains(&l.hub) {
                seen.push(l.hub);
                v.push(one(if l.off != Vec3::ZERO || l.yaw.is_some() { "axle".into() } else { format!("hub {k}") }, l.hub));
            }
        }
        for (k, &a) in self.arms.iter().enumerate() {
            v.push(one(format!("arm {}", k + 2), a));
        }
        v
    }

    /// The two chassis bodies' (mass, principal inertia): [main, second].
    pub fn torsion_bodies(&self) -> Option<[(f32, Vec3); 2]> {
        let t = self.torsion.as_ref()?;
        let mi = |b: BodyId| {
            let m = &self.w.bodies[b].mass;
            (m.mass as f32, Vec3::new(m.i[0] as f32, m.i[5] as f32, m.i[10] as f32))
        };
        Some([mi(self.body), mi(t.rear)])
    }

    /// (tests) the second body turned by `phi` (rad) against the main one
    /// about the hinge, `rate` rad/s faster about it
    #[cfg(test)]
    pub fn set_twist_test(&mut self, phi: f32, rate: f32) {
        let Some(t) = self.torsion.as_ref() else { return };
        let (rear, hinge) = (t.rear, t.hinge);
        let (c, q, v, wv) = self.get(self.body);
        let h = hinge.map_or(c, |j| {
            let a = self.w.joint_get_hinge_anchor(j);
            Vec3::new(a[0] as f32, a[1] as f32, a[2] as f32)
        });
        let qr = q * Quat::from_rotation_z(phi);
        let p = h + qr * (q.inverse() * (c - h));
        let wr = wv + q * Vec3::Z * rate;
        self.put(rear, p, qr, v + wv.cross(h - c) + wr.cross(p - h), wr);
    }

    /// The chassis' twist now: (hinge angle deg, its rate deg/s, the
    /// torsion torque N m); None when rigid.
    pub fn twist(&self) -> Option<(f32, f32, f32)> {
        let t = self.torsion.as_ref()?;
        let h = t.hinge?;
        let (a, r) = (self.w.joint_get_hinge_angle(h) * TO_DEG, self.w.joint_get_hinge_angle_rate(h) * TO_DEG);
        Some((a as f32, r as f32, (a * t.k + r * t.c) as f32))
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
        if let Some(r) = self.torsion.as_ref().map(|t| t.rear) {
            self.put(r, cg, q, Vec3::ZERO, Vec3::ZERO);
        }
        if let Some((f, at)) = self.fuel {
            self.put(f, cg + q * at, q, Vec3::ZERO, Vec3::ZERO);
        }
        self.last = (cg, q, Vec3::ZERO, Vec3::ZERO);
    }

    /// Every body's mass and world centre of mass, the main chassis body
    /// first (diagnostics: EVOVIEW_PAD_STATIC_DBG)
    pub fn bodies(&self) -> Vec<(f32, Vec3)> {
        std::iter::once(self.body).chain(self.others()).map(|b| (self.w.bodies[b].mass.mass as f32, self.get(b).0)).collect()
    }

    /// every body but the main chassis body, once each
    fn others(&self) -> Vec<BodyId> {
        let mut v: Vec<BodyId> = Vec::new();
        for b in self.link.iter().map(|l| l.hub).chain(self.arms.iter().copied()).chain(self.torsion.as_ref().map(|t| t.rear)).chain(self.fuel.map(|f| f.0)) {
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
    /// With the twist the two bodies split it (FUN_14223b220): the main
    /// body its share, the second the rest, each its share of the inertia
    /// (the game's two boxes of the same sizes).
    pub fn set_mass(&mut self, mass: f32, inertia: Vec3) {
        chassis_mass(&mut self.w, self.body, self.torsion.as_ref(), mass - self.arm_mass, inertia);
    }

    /// The fuel body's mass now (the once-a-second update, 20261209
    /// FUN_14247ebd0 / 20260907 FUN_14223b220: max(fuel L x kgPerLiter,
    /// 0.1) kg on the 0.5 m box, car+0x358 / +0x370 vt+0x50); the chassis
    /// bodies keep theirs. No-op without the fuel body.
    pub fn set_fuel(&mut self, kg: f32) {
        if let Some((f, _)) = self.fuel {
            let b = FUEL_BOX as f64;
            self.w.body_set_mass(f, &Mass::box_total(kg.max(FUEL_MIN) as f64, b, b, b));
        }
    }

    /// The fuel body: (its mass, where it sits on the main body, that
    /// body's frame); None when the fuel is folded into the main body.
    pub fn fuel_body(&self) -> Option<(f32, Vec3)> {
        self.fuel.map(|(f, at)| (self.w.bodies[f].mass.mass as f32, at))
    }

    /// The chassis' centre of mass in the world: the main body, the second
    /// one and the fuel body (the hubs and arms left out); mass, point.
    pub fn chassis_centre(&self) -> (f32, Vec3) {
        let (mut m, mut s) = (0.0f64, glam::DVec3::ZERO);
        for b in std::iter::once(self.body).chain(self.torsion.as_ref().map(|t| t.rear)).chain(self.fuel.map(|f| f.0)) {
            let bb = &self.w.bodies[b];
            m += bb.mass.mass;
            s += glam::DVec3::new(bb.pos[0], bb.pos[1], bb.pos[2]) * bb.mass.mass;
        }
        (m as f32, (s / m.max(1e-9)).as_vec3())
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
        let pv = |p: Vec3, c: Vec3, v: Vec3, w: Vec3| v + w.cross(p - c);
        [0usize, 1, 2, 3].map(|k| {
            // the body this corner hangs on (the second one at the rear)
            let (cg, q, v, w) = self.get(self.chassis(k));
            let r = Mat3::from_quat(q);
            let up = r * Vec3::Y;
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
                    kn.axis = ax;
                    kn.pivot = aw;
                    if Links::coil_share_old() {
                        kn.bottom = bw;
                        kn.hub_share = t;
                    } else {
                        // the whole force on the hub body at the arm point
                        kn.bottom = bot;
                    }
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
    /// body's centre); returns the chassis' new state. `f_body` / `t_body`:
    /// [the main body's, the rear axle's] (torques about the main body's
    /// centre); one rigid body takes both.
    pub fn step(&mut self, f_body: [Vec3; 2], t_body: [Vec3; 2], f_hub: &[Vec3; 4], t_hub: &[Vec3; 4], dt: f32) -> (Vec3, Quat, Vec3, Vec3) {
        let add = |w: &mut World, b: BodyId, f: Vec3, t: Vec3| {
            let (f, t) = (d3(f), d3(t));
            w.body_add_force(b, f[0], f[1], f[2]);
            w.body_add_torque(b, t[0], t[1], t[2]);
        };
        match &self.torsion {
            Some(tor) => {
                let rear = tor.rear;
                add(&mut self.w, self.body, f_body[0], t_body[0]);
                // the rear share's torque moved to the second body's centre
                let d = f3(&self.w.bodies[self.body].pos) - f3(&self.w.bodies[rear].pos);
                add(&mut self.w, rear, f_body[1], t_body[1] + d.cross(f_body[1]));
                if let Some(h) = tor.hinge {
                    let (k, c) = (tor.k, tor.c);
                    let t = self.w.joint_get_hinge_angle(h) * TO_DEG * k + self.w.joint_get_hinge_angle_rate(h) * TO_DEG * c;
                    self.w.body_add_rel_torque(self.body, 0.0, 0.0, -t);
                    self.w.body_add_rel_torque(rear, 0.0, 0.0, t);
                }
            }
            // (the rig leaves [1] at zero then: the old single body, bit for bit)
            None => add(&mut self.w, self.body, f_body[0] + f_body[1], t_body[0] + t_body[1]),
        }
        // the axle's torque reaction (20260907 FUN_1422e6120's tail,
        // 20261209 FUN_142547d40 with the rear an axle, car+0x8a54 == 2):
        // torquereaction x the gearbox's output torque about the chassis'
        // own z, minus that about the axle's (addRelTorque, vt+0x148). The
        // chassis here is the MAIN body (car+0x360, Dec +0x348) even when
        // the axle hangs on the second one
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

/// the fuel body's box side (m) and its least mass (kg): 20261209
/// FUN_14247ebd0 (DAT_1434916f8 0.5, DAT_143481004 0.1f)
pub const FUEL_BOX: f32 = 0.5;
pub const FUEL_MIN: f32 = 0.1;

/// The chassis' mass and inertia on its one body, or split over the two
/// (see Links::set_mass).
fn chassis_mass(w: &mut World, body: BodyId, torsion: Option<&Torsion>, mass: f32, inertia: Vec3) {
    let mut set = |b: BodyId, s: f32| {
        let mut m = Mass { mass: (mass * s) as f64, ..Default::default() };
        m.i[0] = (inertia.x * s) as f64;
        m.i[5] = (inertia.y * s) as f64;
        m.i[10] = (inertia.z * s) as f64;
        w.body_set_mass(b, &m);
    };
    match torsion {
        Some(Torsion { rear_mass: Some((m, i)), rear, .. }) => {
            let mut set_abs = |b: BodyId, m: f32, i: Vec3| {
                let mut ms = Mass { mass: m as f64, ..Default::default() };
                ms.i[0] = i.x as f64;
                ms.i[5] = i.y as f64;
                ms.i[10] = i.z as f64;
                w.body_set_mass(b, &ms);
            };
            set_abs(body, (mass - m).max(1.0), (inertia - *i).max(Vec3::splat(1.0)));
            set_abs(*rear, *m, *i);
        }
        Some(t) => {
            set(body, t.share);
            set(t.rear, 1.0 - t.share);
        }
        None => set(body, 1.0),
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
