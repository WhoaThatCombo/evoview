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
//!
//! With EVOVIEW_RODS_ALL (the default) the front may also be, and either
//! axle may be, one of the layouts below - every stock car then runs on
//! the rods, as the game builds every car from ODE bodies and joints
//! (EVOVIEW_RODS_ALL=0: those cars take the explicit integrator as before;
//! a list "strut,mlnew,rear" turns on only those):
//!
//! - strut (SuspensionStrut: 20260907 ctor FUN_142419fd0, joints
//!   FUN_14241af50, strut body FUN_14241cbe0, spring FUN_14241d0a0 (vt+0xb8),
//!   force FUN_14241a7b0 (vt+0xe0); 20261209 ctor FUN_1426aac20, joints
//!   FUN_1426ab9e0, body FUN_1426ad5f0, spring FUN_1426adab0, force
//!   FUN_1426ab410): the hub body (0.8 hubMass, 20 kg without one; box 0.2 x
//!   0.6 x 0.6) on DBall rods carBottomWBR -> tyreBottomWB, carBottomWBF ->
//!   tyreBottomWB and the tie rod carSteer -> tyreSteer; a strut body (0.2
//!   hubMass, box 0.05 x 0.5 x 0.2 with its y along the strut) placed 0.1 m
//!   (0.5 x susp+0x538 = 0.2) down the strut from carStrut, on a slider to
//!   the hub along carStrut -> tyreStrut (world slot 0xd0, Dec 0xd8:
//!   SliderJointODE) and a ball to the chassis at carStrut (slot 0xe0, Dec
//!   0xe8: BallJointODE); all five joints take the suspension's ERP / CFM
//!   (FUN_14241cb60). The spring's travel is the length carStrut (chassis)
//!   -> tyreStrut (hub) against its design length, its rate the two
//!   points' closing speed along that line, and the force (spring +
//!   damping) pushes the hub at tyreStrut and the chassis at carStrut along
//!   it - on the hub body, not the strut body;
//! - strut multilink (SuspensionStrutMultilink: ctor FUN_142421550, joints
//!   FUN_1424223a0, spring FUN_142424d80): the same, carBottomWBF's rod only
//!   when it differs from carBottomWBR, and carThrustBall1 (and 2 when it
//!   differs) -> tyreThrustArm rods after the ball;
//! - new multilink (SuspensionMLNew: ctor FUN_14242d840, loader
//!   FUN_1424308f0, coilover FUN_142432410 / attach FUN_1424306d0;
//!   20261209 loader FUN_1426c0d10, coilover FUN_1426c2c40, attach
//!   FUN_1426c0af0, force FUN_1426bec10): the hub body (hubMass) on one DBall
//!   rod per link (ball_car -> ball_Tyre) and two per arm (ball_car_1 / _2
//!   -> ball_tyre), the is_toe link the rack's; the coilover from
//!   car_coilover (chassis) to bottom_coilover on the hub, or - when a link
//!   or arm has has_coilover_attached - to the point riding that link at
//!   its design fraction along it and offset sideways (as the wishbone
//!   coilover's), the force on the hub at that point.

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
    /// from `top` (body) to `bot` on the hub (its frame): the strut's
    /// carStrut -> tyreStrut, the new multilink's car_coilover ->
    /// bottom_coilover; `rest` the design length
    Hub { top: Vec3, bot: Vec3, rest: f32 },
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
    /// the steering axis' upper end on the chassis (its frame): the
    /// strut's top mount (vt+0xb0, 20260907 FUN_14241c0b0: the hub's
    /// tyreBottomWB -> the chassis' carStrut); None: ball_up on the hub
    kp_top: Option<Vec3>,
    /// the steering axis' lower / upper end as a virtual ball, live: the
    /// closest approach of two links, each (its end on the hub, its end on
    /// the chassis) in those bodies' frames. The game takes these from the
    /// live bodies every call (vt+0xb0: strut multilink 20261209
    /// 0x1426b4210 the lower one, multilink-new 0x1426c0750 both, through
    /// 0x142695e40); None: ball_low / ball_up (or kp_top) as they are
    kp_balls: [Option<[(Vec3, Vec3); 2]>; 2],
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
    /// the up axis of the body this corner hangs on (the second body at
    /// the rear when there is one): the anti-roll bar's line
    pub up: Vec3,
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

/// EVOVIEW_RODS_ALL: which of the layouts the rods rig did not build
/// before it builds now - "strut" (strut and strut multilink), "mlnew"
/// (the new multilink), "rear" (a trailing arm, old multilink or axle rear
/// behind a strut / new multilink front). Unset or 1: all; 0: none (the
/// cars take the explicit integrator as before); else a comma list.
pub fn rods_all(kind: &str) -> bool {
    match crate::envc::var("EVOVIEW_RODS_ALL") {
        Err(_) => true,
        Ok(v) => v == "1" || (v != "0" && v.split(',').any(|x| x.trim() == kind)),
    }
}

/// The steering axis' upper end: on the chassis (the strut's top mount) or
/// on the hub (the new multilink's upper virtual ball), wheel-relative.
#[derive(Clone, Copy)]
enum KpUp {
    Body(Vec3),
    Hub(Vec3),
}

/// A strut, strut multilink or new multilink the rods can build (see the
/// module doc): its linkage (rods body -> hub, the strut's slider, the
/// rack's rod), the spring's line, the steering axis' lower point (hub)
/// and upper end. None for the other layouts, without their points, or
/// with that kind switched off (EVOVIEW_RODS_ALL).
fn generic(g: &Geometry) -> Option<(&crate::suspkin::Linkage, Vec3, crate::suspkin::Bottom, Vec3, KpUp, [Option<[(Vec3, Vec3); 2]>; 2])> {
    let Some(crate::suspkin::Def::Rods(l)) = g.kin.as_deref() else { return None };
    let (top, bot) = g.coil_line?;
    if !l.ok() || l.tie.is_none() {
        return None;
    }
    match g.kind {
        SuspKind::Strut if rods_all("strut") => {
            let (st, _) = l.slider?;
            // the steering axis (vt+0xb0): tyreBottomWB -> carStrut; the
            // strut multilink's from the two lower links' closest approach
            // (20260907 0x142423b40)
            let low = match g.thrust {
                Some([(a0, a1), (b0, b1)]) => crate::carphys::closest_mid(a0, a1, b0, b1),
                None => g.low?.2,
            };
            Some((l, top, bot, low, KpUp::Body(st), [g.thrust, None]))
        }
        SuspKind::MultiLink if g.layout.is_none() && rods_all("mlnew") => {
            let (lo, up) = g.ml_new?;
            let b = g.ml_new_pts.map(|p| ([p[0], p[1]], [p[2], p[3]]));
            Some((l, top, bot, lo, KpUp::Hub(up), [b.map(|b| b.0), b.map(|b| b.1)]))
        }
        _ => None,
    }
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
    /// the strut bodies: (body, corner, carStrut on the chassis, tyreStrut
    /// on the hub, its rotation against the chassis at build)
    struts: Vec<(BodyId, usize, Vec3, Vec3, Quat)>,
    /// each hub's (travel, move, turn) at rest off its design point, its rods
    /// at their length (set_rest)
    rest: [Option<(f32, Vec3, Quat)>; 4],
    /// the axle's torque reaction (AxleSuspensionData f7) when the rear is
    /// one
    torque_reaction: Option<f32>,
    /// the leaf springs' sideways stiffness, N/m a side (AxleSuspensionData
    /// f6 leafSpringLatK; 0: rods alone hold the axle). EVOVIEW_AXLE_LEAF=0
    leaf_k: f32,
    /// the gearbox's output torque this step (engine x clutch x ratio), N m
    drive_torque: f32,
    /// (axledriftxc) each step's torque reaction as applied: the drive
    /// torque, the chassis' and the axle's rotation, the world torques on
    /// the chassis and on the axle
    pub(crate) tr_rec: Option<Vec<(f32, Quat, Quat, Vec3, Vec3)>>,
    /// the chassis state last handed back (to see the rig move it itself)
    last: (Vec3, Quat, Vec3, Vec3),
    /// the solid bump / droop stops (see `set_stops`): the contact group
    /// they are made in for one world step, and this step's (corner, point
    /// on the hub, normal, depth)
    stop_group: crate::ode::GroupId,
    stops: Vec<(usize, Vec3, Vec3, f32)>,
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
        crate::envc::is_set!("EVOVIEW_ARB_COIL_OLD")
    }

    /// EVOVIEW_ARB_AXIS_OLD=1: the bar on a coilover or strut corner pushes
    /// along the spring's line, as before. Default: along the up axis of
    /// the body the corner hangs on, as the game's bar step does (20261209
    /// FUN_142697a20, 20260907 FUN_142406040: the body's matrix from vt+0x68,
    /// its y column, normalised)
    pub fn arb_axis_old() -> bool {
        static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *V.get_or_init(|| crate::envc::var_os("EVOVIEW_ARB_AXIS_OLD").is_some())
    }

    /// The line the anti-roll bar pushes a hub along (unit, world)
    pub fn arb_dir(kn: &Kin) -> Vec3 {
        if Self::arb_axis_old() { kn.axis } else { kn.up }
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
        if !dw(geo[0]) {
            // a strut or new multilink front (EVOVIEW_RODS_ALL), and behind
            // it anything the rods build
            let rear_ok = |g: &Geometry| match g.layout.as_deref() {
                Some(Layout::Trailing { top, bottom, .. }) => g.kind == SuspKind::TrailingArm && g.hinge.is_some() && (*top - *bottom).length() > 1e-4,
                Some(Layout::MultiLink(l)) => g.kind == SuspKind::MultiLink && l.len() >= 5,
                Some(Layout::Axle { links, .. }) => g.kind == SuspKind::Axle && links.len() >= 4,
                None => false,
            };
            return generic(geo[0]).is_some() && (dw(geo[1]) || generic(geo[1]).is_some() || (rods_all("rear") && rear_ok(geo[1])));
        }
        if generic(geo[1]).is_some() {
            return true;
        }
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
        let mut struts: Vec<(BodyId, usize, Vec3, Vec3, Quat)> = Vec::new();
        // the axle body, shared by both rear wheels
        let axle = match geo[1].layout.as_deref().filter(|_| !dw(geo[1])) {
            Some(Layout::Axle { mass, links, half_track, .. }) => {
                let mut c = 0.5 * ((anchor[2] - cg_local) + (anchor[3] - cg_local));
                let mut track = (anchor[2].x - anchor[3].x).abs();
                // the game's axle sits on the centre line, (0, base_y, the
                // rear axle's z) from the chassis origin, and is as wide as
                // the data's track (20260907 0x142425e50 / 20261209
                // FUN_1426b6600: param 0x88 = SuspensionsData track_rear x
                // 0.5), not the mesh's wheels (AE86 1.385 m against 1.35;
                // the G 63's mesh rear wheels sit 16 mm off to one side).
                // EVOVIEW_AXLE_MESH_TRACK=1: the mesh's, as before
                if !Self::axle_mesh_track() && *half_track > 0.0 {
                    c.x = 0.0;
                    track = 2.0 * *half_track;
                }
                let b = box_body(&mut w, if *mass > 0.0 { *mass } else { 2.0 * m_unsprung[1] }, Vec3::new(track, 0.2, 0.5), c);
                // on the rear chassis body when there are two (the axle's
                // ctor takes car+0x368, else +0x360)
                for (car, ax) in axle_links_diag(links) {
                    rod(&mut w, rear_body, b, c + car, c + ax);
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
            let mut l = Link { hub: body, off: Vec3::ZERO, tie: None, href, tie_body: Vec3::ZERO, rack_per_rad: 0.0, ball_up: Vec3::Y * 0.1, ball_low: -Vec3::Y * 0.1, spring: Spring::Wheel, x_static: x_static[k], mr: mr[k / 2].max(1e-3), toe_x: 0.0, tie_side: 1.0, yaw: None, arb_wheel: false, kp_top: None, kp_balls: [None; 2] };
            // rack per radian: turning the hub by dθ about the axis K..kd
            // moves the toe rod's hub end by dθ kd x (P8 - K); its body end
            // slides on x to keep the rod's length
            let rpr = |kb: Vec3, kd: Vec3, p6: Vec3, p8: Vec3| {
                let rod_v = p8 - p6;
                if rod_v.x.abs() > 1e-4 { rod_v.dot(kd.cross(p8 - kb)) / rod_v.x } else { 0.0 }
            };
            if let Some((lk, top, bot, kp_low, kp_up, balls)) = generic(g).filter(|_| !dw(g)) {
                let hub = box_body(&mut w, m_unsprung[k / 2], Vec3::new(0.2, 0.6, 0.6), href);
                let tie_i = lk.tie.unwrap();
                // the game's order: the rods up to the tie rod, the strut's
                // slider and ball, then the rest (the strut multilink's
                // thrust rods; the new multilink's links and arms in order)
                let mut tie = None;
                let mut after = Vec::new();
                for (i, &(car, tyre)) in lk.rods.iter().enumerate() {
                    if lk.slider.is_some() && i > tie_i {
                        after.push((car, tyre));
                        continue;
                    }
                    let j = rod(&mut w, chassis, hub, pt(car), pt(tyre));
                    if i == tie_i {
                        tie = Some(j);
                    }
                }
                if let Some((st, hp)) = lk.slider {
                    // the strut body (FUN_14241cbe0): 0.2 hubMass (20 kg
                    // without one), box (0.05, 0.5, 0.2) with its y along
                    // the strut, 0.1 m down it from the top mount
                    let (tw, hw) = (pt(st), pt(hp));
                    let u = (hw - tw).normalize_or_zero();
                    let zx = u.cross(Vec3::X).normalize_or_zero();
                    let rot = Quat::from_mat3(&Mat3::from_cols(u.cross(zx), u, zx)).normalize();
                    let m = 0.2 * if g.hub_mass > 0.0 { g.hub_mass } else { 20.0 };
                    let sb = box_body(&mut w, m, Vec3::new(0.05, 0.5, 0.2), tw + u * 0.1);
                    w.body_set_quaternion(sb, &[rot.w as f64, rot.x as f64, rot.y as f64, rot.z as f64]);
                    arm_mass += m;
                    struts.push((sb, k, tw, mir(hp), rot));
                    let sl = w.joint_create_slider(None);
                    w.joint_attach(sl, Some(sb), Some(hub));
                    let a = d3(hw - tw);
                    w.joint_set_slider_axis(sl, a[0], a[1], a[2]);
                    w.joint_set_slider_param(sl, PARAM_ERP, ERP);
                    w.joint_set_slider_param(sl, PARAM_CFM, CFM);
                    let ba = w.joint_create_ball(None);
                    w.joint_attach(ba, Some(chassis), Some(sb));
                    let t = d3(tw);
                    w.joint_set_ball_anchor(ba, t[0], t[1], t[2]);
                    w.joint_set_erp_cfm_param(ba, PARAM_ERP, ERP);
                    w.joint_set_erp_cfm_param(ba, PARAM_CFM, CFM);
                    for (car, tyre) in after {
                        rod(&mut w, chassis, hub, pt(car), pt(tyre));
                    }
                }
                let (t0, t1) = lk.rods[tie_i];
                let kb = pt(kp_low);
                let ku = match kp_up {
                    KpUp::Body(p) | KpUp::Hub(p) => pt(p),
                };
                let spring = match bot {
                    crate::suspkin::Bottom::Hub(p) => Spring::Hub { top: pt(top), bot: mir(p), rest: (pt(top) - pt(p)).length() },
                    crate::suspkin::Bottom::OnRod { a, h, p } => arm_spring(pt(top), pt(a), pt(h), mir(h), pt(p)),
                };
                return Link {
                    hub,
                    off: Vec3::ZERO,
                    tie,
                    href,
                    tie_body: pt(t0),
                    rack_per_rad: rpr(kb, (ku - kb).normalize_or_zero(), pt(t0), pt(t1)),
                    ball_up: match kp_up {
                        KpUp::Body(p) | KpUp::Hub(p) => mir(p),
                    },
                    ball_low: mir(kp_low),
                    spring,
                    x_static: x_static[k],
                    mr: mr[k / 2].max(1e-3),
                    toe_x: 0.0,
                    // FUN_14241cea0 / FUN_142432290: sign of the rack rod's
                    // hub end z (0 at 0)
                    tie_side: sign0(t1.z),
                    yaw: None,
                    // the bar on the wheel centres for every layout
                    // (FUN_142406040 reads each suspension's wheel frame)
                    arb_wheel: true,
                    kp_top: match kp_up {
                        KpUp::Body(p) => Some(pt(p)),
                        KpUp::Hub(_) => None,
                    },
                    // (hub end in the hub's frame, chassis end in the chassis')
                    // (EVOVIEW_RODS_KP_FIXED=1: frozen on the hub at the design pose)
                    kp_balls: if crate::envc::var("EVOVIEW_RODS_KP_FIXED").map_or(false, |v| v == "1") { [None; 2] } else { balls.map(|b| b.map(|l| l.map(|(h, c)| (mir(h), pt(c))))) },
                };
            }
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
                    Some(Layout::Axle { attach, half_track, .. }) => {
                        let (b, c) = axle.unwrap();
                        // the wheels at +-the half track on the axle (vt+0x8,
                        // 20261209 FUN_1426b8370), the springs at attach x it
                        let off = if !Self::axle_mesh_track() && *half_track > 0.0 {
                            // (its design point too: vt+0x60, 20261209
                            // FUN_1426b7d10, (+-half track, base_y, z))
                            let off = Vec3::new(half_track.copysign(href.x - c.x), 0.0, 0.0);
                            l.href = Vec3::new(c.x + off.x, href.y, href.z);
                            off
                        } else {
                            Vec3::new(href.x - c.x, 0.0, 0.0)
                        };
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
                Some((top, bot)) => arm_spring(pt(top), 0.5 * (pt(l0) + pt(l1)), pt(lb), mir(lb), pt(bot)),
            };
            // the anti-roll bar (FUN_142406040, Dec FUN_142697a20) pushes
            // k x the wheel centres' height difference on each hub at its
            // centre along the chassis' up, the chassis at the same point -
            // the coilover corners too (EVOVIEW_ARB_COIL_OLD=1: k x the
            // coilover travel difference on the spring's line)
            let arb_wheel = matches!(spring, Spring::Arm { .. }) && !Links::arb_coil_old();
            Link { hub, off: Vec3::ZERO, tie: Some(tie), href, tie_body: p6, rack_per_rad, ball_up: mir(ub), ball_low: mir(lb), spring, x_static: x_static[k], mr: mr[k / 2].max(1e-3), toe_x: 0.0, tie_side: if t1.z < 0.0 { -1.0 } else { 1.0 }, yaw: None, arb_wheel, kp_top: None, kp_balls: [None; 2] }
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
        let leaf_k = match geo[1].layout.as_deref().filter(|_| axle.is_some()) {
            Some(Layout::Axle { lat_k, .. }) if crate::envc::var("EVOVIEW_AXLE_LEAF").map_or(true, |v| v != "0") => *lat_k,
            _ => 0.0,
        };
        let tr_on = crate::envc::var("EVOVIEW_AXLE_TORQUE_REACTION").map_or(true, |v| v != "0");
        let torque_reaction = match geo[1].layout.as_deref().filter(|_| axle.is_some() && tr_on) {
            Some(Layout::Axle { torque_reaction, .. }) => Some(if axle_links_diag_mode() == "mirror" { -*torque_reaction } else { *torque_reaction }),
            _ => None,
        };
        if crate::envc::is_set!("EVOVIEW_RIG_LINKLOG") {
            for ax in 0..2 {
                if let (1, Some(Layout::Axle { links, attach, mass, torque_reaction, .. })) = (ax, geo[1].layout.as_deref()) {
                    println!("LINK axle: attach {attach} mass {mass} torque reaction {torque_reaction} rods (body -> axle, from its centre) {links:?}");
                }
                println!("LINK geometry {}: roll centre {:.3} m over the ground, instant centre {:?}", ["front", "rear"][ax], roll_centre(geo[ax], anchor[ax * 2] - cg_local, radius[ax]).0, roll_centre(geo[ax], anchor[ax * 2] - cg_local, radius[ax]).1);
            }
        }
        let stop_group = w.joint_group_create();
        Some(Links { w, body, torsion, fuel, link, arms, arm_mass, struts, rest: [None; 4], torque_reaction, leaf_k, drive_torque: 0.0, tr_rec: None, last: (Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO), stop_group, stops: Vec::new() })
    }

    /// EVOVIEW_STOP_CONTACT=0: no solid bump / droop stops (the stops'
    /// springs only, as before)
    pub fn stop_contact() -> bool {
        static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *V.get_or_init(|| crate::envc::var("EVOVIEW_STOP_CONTACT").map_or(true, |v| v != "0"))
    }

    /// The solid end of each bump / droop stop for the next world step.
    /// The game: the coilover (20260907 FUN_1423f7540, 20261209
    /// FUN_1426892f0) writes, past a stop's range, the travel beyond range
    /// + BumpStopData length (bump coil+0x1d8 / Dec +0x2e8; droop +0x1dc /
    /// +0x2ec, else -1); every suspension's force step (20260907 strut
    /// FUN_14241a7b0, double wishbone FUN_1424106e0, the multilinks,
    /// trailing arm, axle, wishbone coilover; 20261209 strut FUN_1426ab410
    /// -> FUN_142688ff0) queues, for each above 0.0001, (the coilover's
    /// point on the hub susp+0x38 / Dec +0x48, its unit line toward the
    /// chassis mount +0x50 / +0x60 - negated for the droop stop - that
    /// value, the chassis body, the hub body), and after each car's step
    /// the physics step (20260907 FUN_1422a0c10) makes each one an ODE
    /// contact joint between those two bodies (PhysicsCore vt+0x120,
    /// 20260907 FUN_1425127f0 / 20261209 FUN_1427d2ef0): depth = the
    /// value, mode 0x701c (bounce, soft ERP, soft CFM, friction
    /// approximation 1), mu 0.15, bounce 0.3 (from 0 m/s), soft ERP 0.9,
    /// soft CFM 1e-5, in a group emptied after the world step. So the
    /// stop's spring caps at its length (evophys BumpStop::push) and past
    /// that the stop is solid. `s`: (corner, point on the hub in the
    /// world, unit normal toward the chassis' side (bump) or away from it
    /// (droop), depth m).
    pub fn set_stops(&mut self, s: &[(usize, Vec3, Vec3, f32)]) {
        self.stops.clear();
        self.stops.extend_from_slice(s);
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
    /// The strut joints' errors (test): per strut, the hub's turn off the
    /// strut body's as built (deg), the hub's tyreStrut off the strut's line
    /// (mm), and the strut ball's gap (mm).
    #[cfg(test)]
    pub fn strut_test(&self) -> Vec<(usize, f32, f32, f32)> {
        self.struts.iter().map(|&(sb, k, top, hp, rot)| {
            let (cg, q, ..) = self.get(self.chassis(k));
            let (sp, sq, ..) = self.get(sb);
            let (bp, hq, ..) = self.get(self.link[k].hub);
            let rel = (sq * rot.inverse()).inverse() * hq;
            let ang = 2.0 * rel.xyz().length().min(1.0).asin();
            let u = sq * Vec3::Y;
            let h = bp + hq * hp;
            let off = (h - sp) - u * (h - sp).dot(u);
            let top_w = cg + q * top;
            let ball = sp + sq * (rot.inverse() * (top - (top + (hp + self.link[k].href - top).normalize_or_zero() * 0.1)));
            (k, ang.to_degrees(), off.length() * 1e3, (ball - top_w).length() * 1e3)
        }).collect()
    }

    /// (diagnostic, EVOVIEW_TOE_LOG) corner k's joints as they stand: the
    /// worst rod's length error (mm, + long) and its index, the tie rod's
    /// error (mm) and its lever (the rod's direction against the path its
    /// hub end takes as the hub turns about the steering axis `kp`: 1 =
    /// the rod holds the toe fully, 0 = a dead point), the strut's slider
    /// (the hub's tyreStrut off the strut body's line, mm; the hub's turn
    /// off the strut body's, deg) and the ball's gap (mm).
    pub fn joint_diag(&self, k: usize, kp: (Vec3, Vec3)) -> (f32, usize, f32, f32, f32, f32, f32) {
        use crate::ode::joints::JointKind as K;
        let l = &self.link[k];
        let mut worst = (0.0f32, usize::MAX);
        let (mut tie_e, mut lever) = (0.0f32, f32::NAN);
        let mut n = 0;
        for j in 0..self.w.joints.len() {
            let jt = &self.w.joints[j];
            if !jt.node.iter().flatten().any(|&b| b == l.hub) || l.hub == self.body {
                continue;
            }
            if let K::DBall(d) = &jt.kind {
                let (a, b) = (f3(&self.w.joint_get_dball_anchor1(j)), f3(&self.w.joint_get_dball_anchor2(j)));
                let e = ((a - b).length() as f64 - d.target_distance) as f32 * 1e3;
                if Some(j) == l.tie {
                    tie_e = e;
                    let (kb, kd) = kp;
                    let path = kd.cross(b - kb).normalize_or_zero();
                    lever = (b - a).normalize_or_zero().dot(path);
                }
                if e.abs() > worst.0.abs() {
                    worst = (e, n);
                }
                n += 1;
            }
        }
        let (mut off, mut ang, mut gap) = (0.0f32, 0.0f32, 0.0f32);
        if let Some(&(sb, _, top, hp, rot)) = self.struts.iter().find(|s| s.1 == k) {
            let (cg, q, ..) = self.get(self.chassis(k));
            let (sp, sq, ..) = self.get(sb);
            let (bp, hq, ..) = self.get(l.hub);
            let rel = (sq * rot.inverse()).inverse() * hq;
            ang = (2.0 * rel.xyz().length().min(1.0).asin()).to_degrees();
            let u = sq * Vec3::Y;
            let h = bp + hq * hp;
            off = ((h - sp) - u * (h - sp).dot(u)).length() * 1e3;
            // the ball: the strut body's point that was at the top mount
            let ball = sp - u * 0.1;
            gap = (ball - (cg + q * top)).length() * 1e3;
        }
        (worst.0, worst.1, tie_e, lever, off, ang, gap)
    }

    /// (tests) every joint the rods build, with the corner whose bodies it
    /// holds (a hub, its strut body or its trailing arm): (corner, kind,
    /// anchors in the world, the joint's other end is the hub-arm hinge,
    /// the wheel centre of that corner's hub body in the world). Rods give
    /// both ends, a ball and a hinge the one anchor; a slider none.
    #[cfg(test)]
    pub fn joints_test(&self) -> Vec<(usize, &'static str, Vec<glam::DVec3>, bool, glam::DVec3)> {
        use crate::ode::joints::JointKind as K;
        let dv = |a: [f64; 4]| glam::DVec3::new(a[0], a[1], a[2]);
        let corner = |b: BodyId| -> Option<usize> {
            if let Some(k) = (0..4).find(|&k| self.link[k].hub == b && self.link[k].hub != self.body && self.link[k].yaw.is_none()) {
                return Some(k);
            }
            if let Some(s) = self.struts.iter().find(|s| s.0 == b) {
                return Some(s.1);
            }
            self.arms.iter().position(|&a| a == b).map(|i| i + 2)
        };
        let mut out = Vec::new();
        for j in 0..self.w.joints.len() {
            let jt = &self.w.joints[j];
            let Some(k) = jt.node.iter().flatten().find_map(|&b| corner(b)) else { continue };
            let hub_arm = jt.node.iter().flatten().all(|&b| corner(b).is_some()) && jt.node.iter().flatten().any(|&b| self.arms.contains(&b));
            let hp = self.w.bodies[self.link[k].hub].pos;
            let hub = glam::DVec3::new(hp[0], hp[1], hp[2]);
            let (kind, pts) = match &jt.kind {
                K::DBall(_) => ("rod", vec![dv(self.w.joint_get_dball_anchor1(j)), dv(self.w.joint_get_dball_anchor2(j))]),
                K::Ball(_) => ("ball", vec![dv(self.w.joint_get_ball_anchor(j))]),
                K::Hinge(_) => ("hinge", vec![dv(self.w.joint_get_hinge_anchor(j))]),
                K::Slider(_) => ("slider", Vec::new()),
                _ => ("other", Vec::new()),
            };
            out.push((k, kind, pts, hub_arm, hub));
        }
        out
    }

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
        for &(b, k, ..) in &self.struts {
            v.push(one(format!("strut {k}"), b));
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
    /// The hubs' places at rest, `y` m of travel off their design points, with
    /// every rod at its own length. Lifted straight up a hub stretches them:
    /// a millimetre for a car that rests near its design points, but an AC1
    /// car's springs count from there and it can hang 9 cm away, where the
    /// solver's first step throws it into the air.
    pub fn set_rest(&mut self, geo: [&Geometry; 2], y: [f32; 4]) {
        use crate::suspkin::{Def, Linkage};
        for k in 0..4 {
            let g = geo[k / 2];
            let def = match (g.kind, g.up, g.low, g.steer) {
                (SuspKind::DoubleWishbone, Some((u0, u1, ub)), Some((l0, l1, lb)), Some(t)) => Some(Def::Rods(Linkage { rods: vec![(u1, ub), (u0, ub), (l1, lb), (l0, lb), t], slider: None, tie: Some(4) })),
                _ => g.kin.as_deref().cloned(),
            };
            let def = if self.link[k].href.x > 0.0 { def.map(|d| d.mirrored()) } else { def };
            self.rest[k] = def.and_then(|d| {
                let Def::Rods(l) = d else { return None };
                let n = (y[k].abs() / 0.01).ceil().max(1.0) as usize;
                let u = (1..=n).try_fold([0.0; 6], |u, i| l.solve(y[k] as f64 * i as f64 / n as f64, u))?;
                Some((y[k], Vec3::new(u[3] as f32, u[4] as f32, u[5] as f32), Linkage::rot(&u).as_quat()))
            });
        }
    }

    pub fn reset(&mut self, cg: Vec3, q: Quat, up: [f32; 4]) {
        let rest = [0, 1, 2, 3].map(|k| match self.rest[k] {
            Some((y, at, turn)) if y == up[k] => (at, turn),
            _ => (Vec3::Y * up[k], Quat::IDENTITY),
        });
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
            let at = ks.iter().map(|&j| self.link[j].href - self.link[j].off + rest[j].0).sum::<Vec3>() / ks.len() as f32;
            self.put(hub, cg + q * at, q * rest[k].1, Vec3::ZERO, Vec3::ZERO);
        }
        for (i, arm) in self.arms.clone().into_iter().enumerate() {
            let k = 2 + i.min(1);
            self.put(arm, cg + q * (self.link[k].href + Vec3::Y * up[k]), q, Vec3::ZERO, Vec3::ZERO);
        }
        // each strut body on its line from the top mount to the hub's
        // tyreStrut, 0.1 m down it, turned from its build by the least turn
        // that brings its y onto that line
        for (sb, k, top, hp, rot) in self.struts.clone() {
            let hw = self.link[k].href + rest[k].0 + rest[k].1 * hp;
            let u = (hw - top).normalize_or_zero();
            let turn = Quat::from_rotation_arc(rot * Vec3::Y, u);
            self.put(sb, cg + q * (top + u * 0.1), q * (turn * rot), Vec3::ZERO, Vec3::ZERO);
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
        for b in self.link.iter().map(|l| l.hub).chain(self.arms.iter().copied()).chain(self.struts.iter().map(|s| s.0)).chain(self.torsion.as_ref().map(|t| t.rear)).chain(self.fuel.map(|f| f.0)) {
            if !v.contains(&b) {
                v.push(b);
            }
        }
        v
    }

    /// (diagnostic, restxc) one world step of `dt` with `f` added at the
    /// world point `at` on hub `k` and `iters` QuickStep iterations, the
    /// bodies' states and ODE's random seed put back after: the change it
    /// makes in the hub's velocity at `at` and its spin, each against the
    /// chassis (the same step without `f` subtracted)
    pub fn leak_test(&mut self, k: usize, at: Vec3, f: Vec3, dt: f32, iters: u32) -> (Vec3, Vec3) {
        let saved = self.w.bodies.clone();
        let seed = crate::ode::math::rand_get_seed();
        let it0 = self.w.qs.num_iterations;
        let (hub, body) = (self.link[k].hub, self.body);
        let rel = |w: &mut World, force: Vec3| {
            w.bodies = saved.clone();
            crate::ode::math::rand_set_seed(seed);
            w.set_quickstep_iterations(iters);
            let (fd, pd) = (d3(force), d3(at));
            w.body_add_force_at_pos(hub, fd[0], fd[1], fd[2], pd[0], pd[1], pd[2]);
            w.quick_step(dt as f64);
            let (h, c) = (&w.bodies[hub], &w.bodies[body]);
            let pv = |b: &crate::ode::world::Body| f3(&b.lvel) + f3(&b.avel).cross(at - f3(&b.pos));
            (pv(h) - pv(c), f3(&h.avel) - f3(&c.avel))
        };
        let (v1, w1) = rel(&mut self.w, f);
        let (v0, w0) = rel(&mut self.w, Vec3::ZERO);
        self.w.bodies = saved;
        crate::ode::math::rand_set_seed(seed);
        self.w.set_quickstep_iterations(it0);
        (v1 - v0, w1 - w0)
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

    /// (diagnostics) the axle's torque reaction this step: torquereaction
    /// x the gearbox's output torque, N m about the chassis' z (None: no
    /// live axle or EVOVIEW_AXLE_TORQUE_REACTION=0)
    pub fn torque_reaction_now(&self) -> Option<f32> {
        self.torque_reaction.map(|tr| tr * self.drive_torque)
    }

    /// Each wheel's yaw (steer + toe), rad, as rack travel.
    /// corner k's tie-rod travel per radian of wheel angle, m
    pub fn rack_per_rad(&self, k: usize) -> f32 {
        self.link[k].rack_per_rad
    }

    /// EVOVIEW_AXLE_MESH_TRACK=1: the rear axle centred between the mesh's
    /// wheels and as wide as they are (before: the data's track)
    pub fn axle_mesh_track() -> bool {
        static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *V.get_or_init(|| crate::envc::var("EVOVIEW_AXLE_MESH_TRACK").is_ok_and(|v| v == "1"))
    }

    /// (tests) the pose of the chassis body corner k hangs on
    pub fn corner_body_pose(&self, k: usize) -> (Vec3, Quat) {
        let (p, q, _, _) = self.get(self.chassis(k));
        (p, q)
    }

    /// (tests) the pose of the body corner k's wheel rides (the axle's)
    pub fn corner_hub_pose(&self, k: usize) -> (Vec3, Quat) {
        let (p, q, _, _) = self.get(self.link[k].hub);
        (p, q)
    }

    /// whether corner k's wheel rides the rear axle body
    pub fn on_axle(&self, k: usize) -> bool {
        self.link[k].yaw.is_some()
    }

    /// toe_out_linear per wheel (m, toe-out +): the game moves the tie rod's
    /// body end by sign(hub x) x sign(the rod's hub end z) x it
    /// (FUN_142413050), outboard with the rod ahead of the axle; the axle
    /// turns side 0's wheel by +10 x it and side 1's by -10 x it (20260907
    /// FUN_142427de0).
    pub fn set_toe_linear(&mut self, lin: [f32; 4]) {
        for k in 0..4 {
            let l = &mut self.link[k];
            l.toe_x = sign0(l.href.x) * l.tie_side * lin[k];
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
            let ball = |b: &[(Vec3, Vec3); 2]| crate::carphys::closest_mid(bp + hr * b[0].0, cg + r * b[0].1, bp + hr * b[1].0, cg + r * b[1].1);
            let kb = l.kp_balls[0].as_ref().map_or(bp + hr * l.ball_low, ball);
            let ku = match (&l.kp_balls[1], l.kp_top) {
                (Some(b), _) => ball(b),
                (None, Some(t)) => cg + r * t,
                (None, None) => bp + hr * l.ball_up,
            };
            let kd = (ku - kb).normalize_or_zero();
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
                up,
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
                Spring::Hub { top, bot, rest } => {
                    // the strut / new multilink coilover (FUN_14241d0a0 /
                    // FUN_142432410): rest - |top - bottom|, its closing
                    // speed along the line
                    let tw = cg + r * top;
                    let bw = hp + hr * bot;
                    let ax = (tw - bw).normalize_or_zero();
                    kn.travel = l.x_static + (rest - (tw - bw).length()) / l.mr;
                    kn.rate = (pv(bw, bp, bv, hw) - pv(tw, cg, v, w)).dot(ax) / l.mr;
                    kn.top = tw;
                    kn.bottom = bw;
                    kn.axis = ax;
                    kn.pivot = tw;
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
        // (diagnostic) EVOVIEW_RIG_ODE_SUB=n: the same forces into n world
        // steps of dt / n
        static N: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
        let n = *N.get_or_init(|| crate::envc::var("EVOVIEW_RIG_ODE_SUB").ok().and_then(|v| v.parse().ok()).filter(|&n: &usize| n >= 1).unwrap_or(1));
        for _ in 1..n {
            self.step1(f_body, t_body, f_hub, t_hub, dt / n as f32);
        }
        self.step1(f_body, t_body, f_hub, t_hub, dt / n as f32)
    }

    fn step1(&mut self, f_body: [Vec3; 2], t_body: [Vec3; 2], f_hub: &[Vec3; 4], t_hub: &[Vec3; 4], dt: f32) -> (Vec3, Quat, Vec3, Vec3) {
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
            if let Some(r) = self.tr_rec.as_mut() {
                r.push((self.drive_torque, qc, qa, qc * Vec3::Z * t, qa * Vec3::Z * -t));
            }
        }
        // the leaf springs hold the axle sideways (20261209 FUN_1426b8bc0,
        // a suspension a side): the spring's seat on the axle, its offset
        // along the chassis' x from where it is by design x leafSpringLatK,
        // back on the axle and as much on the chassis, both at the seat. A
        // car with four rods lengthwise has nothing else for it: the 250
        // GTO's axle walked out from under it on a straight launch
        if self.leaf_k != 0.0 {
            for k in 2..4 {
                let Spring::Axle { at, base } = self.link[k].spring else { continue };
                let (hub, car) = (self.link[k].hub, self.chassis(k));
                let ((pc, qc, _, _), (pa, qa, _, _)) = (self.get(car), self.get(hub));
                let seat = pa + qa * at;
                let x = qc * Vec3::X;
                let f = x * ((seat - pc).dot(x) - base.x) * self.leaf_k;
                add(&mut self.w, hub, -f, (seat - pa).cross(-f));
                add(&mut self.w, car, f, (seat - pc).cross(f));
            }
        }
        // the torques come about each wheel centre: on the axle that is
        // off its body's centre
        for k in 0..4 {
            let l = &self.link[k];
            let (_, hq, _, _) = self.get(l.hub);
            let arm = Mat3::from_quat(hq) * l.off;
            add(&mut self.w, l.hub, f_hub[k], t_hub[k] + arm.cross(f_hub[k]));
        }
        // the solid stops (set_stops): one contact joint each, chassis
        // first, for this world step
        for i in 0..self.stops.len() {
            let (k, p, n, depth) = self.stops[i];
            let c = crate::ode::joints::Contact {
                surface: crate::ode::joints::Surface {
                    mode: 0x701c,
                    mu: 0.15,
                    bounce: 0.30000001192092896,
                    soft_erp: 0.8999999761581421,
                    soft_cfm: 9.999999747378752e-06,
                    ..Default::default()
                },
                geom: crate::ode::joints::ContactGeom { pos: [p.x as f64, p.y as f64, p.z as f64, 0.0], normal: [n.x as f64, n.y as f64, n.z as f64, 0.0], depth: depth as f64, ..Default::default() },
                fdir1: [0.0; 4],
            };
            let j = self.w.joint_create_contact(Some(self.stop_group), &c);
            let (b1, b2) = (self.chassis(k), self.link[k].hub);
            self.w.joint_attach(j, Some(b1), Some(b2));
        }
        self.w.quick_step(dt as f64);
        self.w.joint_group_empty(self.stop_group);
        self.last = self.get(self.body);
        self.last
    }
}

/// EVOVIEW_AXLE_LINKS_DIAG (diagnostic, the launch drift's left / right
/// symmetry): "mirror" builds the live axle's rods as their mirror image
/// (x -> -x) and turns the torque reaction round, so the whole car is its
/// own mirror image; "sym" replaces every rod on the right (car end x < 0)
/// with the mirror of its left partner (x > 0), "symr" the other way round.
/// Unset: the data's rods, as the game builds them (20261209 FUN_1426b6600)
pub(crate) fn axle_links_diag_mode() -> &'static str {
    static V: std::sync::OnceLock<String> = std::sync::OnceLock::new();
    V.get_or_init(|| crate::envc::var("EVOVIEW_AXLE_LINKS_DIAG").unwrap_or_default()).as_str()
}

/// The live axle's rods (body end, axle end; both from the axle's centre)
/// after the EVOVIEW_AXLE_LINKS_DIAG switch.
pub(crate) fn axle_links_diag(links: &[(Vec3, Vec3)]) -> Vec<(Vec3, Vec3)> {
    let m = |p: Vec3| Vec3::new(-p.x, p.y, p.z);
    match axle_links_diag_mode() {
        "mirror" => links.iter().map(|&(a, b)| (m(a), m(b))).collect(),
        mode @ ("sym" | "symr") => {
            let keep = |x: f32| if mode == "sym" { x > 1e-4 } else { x < -1e-4 };
            links.iter().map(|&(a, b)| {
                if a.x.abs() <= 1e-4 || keep(a.x) {
                    return (a, b);
                }
                // its partner: the kept rod whose mirrored body end is nearest
                // (within 5 cm; a Panhard rod has none and stays)
                links.iter().filter(|(p, _)| keep(p.x) && (m(*p) - a).length() < 0.05)
                    .min_by(|x, y| (m(x.0) - a).length().total_cmp(&(m(y.0) - a).length()))
                    .map_or((a, b), |&(p, q)| (m(p), m(q)))
            }).collect()
        }
        _ => links.to_vec(),
    }
}

/// A coilover from `top` (body) to the point riding the line `a` (body) ->
/// `b` (its hub end; `b_hub` in the hub's frame) at its design place `p9`:
/// the fraction t along the line and the offset d off it, in a direction
/// fixed in the body (20260907 FUN_142432410 / FUN_1424306d0, the wishbone
/// coilover's FUN_1424362e0).
fn arm_spring(top: Vec3, a: Vec3, b: Vec3, b_hub: Vec3, p9: Vec3) -> Spring {
    let ab = b - a;
    let len = ab.length().max(1e-4);
    let t = (p9 - a).dot(ab) / (len * len);
    let r = (p9 - a) - ab * t;
    let d = r.length();
    let (d, perp) = if d <= 1e-5 { (0.0, Vec3::ZERO) } else { (d, r / d) };
    Spring::Arm { top, a, b: b_hub, t, d, perp, len, rest: (top - p9).length() }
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
