//! The handful of physics numbers the viewer needs to move a car believably:
//! steering, suspension geometry and travel, springs, mass, gearing and revs.
//!
//! All of it comes from the car's own `CarData` (`data/<id>_car.car`, or
//! `data/cardata.car` on a converted mod) plus the `.carengine` it names. The
//! field numbers are the game's own (CarData.proto, embedded in the exe;
//! dumped to L:/evoview_work/anim/desc):
//!
//! ```text
//! CarData  1 general {1 totalMass, 9 body_box_sizes{x,y,z}}
//!          2 suspensions {2 wheel_base, 3 longitudinal_cg_location (front share),
//!                         50/51 base_y F/R, 52/53 track F/R,
//!                         8/9 coilover F/R {1 springRate, 3 bumpStopUp{1 Range, 5 length},
//!                                          4 bumpStopDown{1 Range, 5 length}},
//!                         18/19 arb F/R {1 stiffness}, 40/41 geometry F/R, 22/23 their paths}
//!          4 engine {5 minimum, 6 limiter}      20 .carengine path (same message)
//!          8 controls {2 steer_lock deg, 3 steerRatio (sign = rack side)}
//!         23 gearbox {2 gears{1 name, 2 ratio}, 3 final_ratio}
//! SuspensionGeometryData 2 double wishbone, 3 strut, 9 strut multilink,
//!          4 axle, 5/7 multilink, 6 trailing arm, 8 double wishbone + coilover
//! ```
//!
//! Hard points are relative to the wheel centre at rest, in metres, with
//! **x positive INBOARD**, y up, z forward - so for the left wheel (car +X)
//! a point maps to car space as (Wx - x, Wy + y, Wz + z) and for the right
//! wheel as (Wx + x, ...).

use crate::load::Vfs;
use crate::proto::{fields, text, Val};
use glam::Vec3;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SuspKind {
    DoubleWishbone,
    Strut,
    TrailingArm,
    Axle,
    MultiLink,
    None,
}

/// One axle's suspension geometry, left-wheel convention (see module doc).
#[derive(Clone, Debug)]
pub struct Geometry {
    pub kind: SuspKind,
    /// lower arm pivots on the body (front, rear) and the ball joint on the hub
    pub low: Option<(Vec3, Vec3, Vec3)>,
    /// upper arm pivots + ball joint (double wishbone)
    pub up: Option<(Vec3, Vec3, Vec3)>,
    /// strut top mount on the body (strut)
    pub strut_top: Option<Vec3>,
    /// trailing arm hinge (inner, outer)
    pub hinge: Option<(Vec3, Vec3)>,
    /// steering tie rod: body end, hub end
    pub steer: Option<(Vec3, Vec3)>,
    /// coilover body mount and its mount on the arm (DoubleWishBoneCoilover
    /// f9 carCoilover / f10 bottomCoilover); None = the spring acts at the
    /// wheel
    pub coil: Option<(Vec3, Vec3)>,
    /// BasicSuspensionData (geometry f1): hub mass (kg), static camber (deg)
    pub hub_mass: f32,
    pub static_camber: f32,
    /// BasicSuspensionData f4 toeOutLinear: the tie rod's body end moved
    /// outboard, m (toe-out +)
    pub toe_out_linear: f32,
    /// BasicSuspensionData f6 rimOffset, m, as read. The game moves the
    /// points of the double wishbone, strut, strut multilink, trailing arm
    /// and wishbone coilover by -rimOffset in x as it loads them ("APPLYING
    /// RIM OFFSET"); see `rim_applied`
    pub rim_offset: f32,
    /// the points above already carry the -rim_offset shift (read_geometry,
    /// unless EVOVIEW_RIDE_OLD=1 or a layout the game leaves unshifted)
    pub rim_applied: bool,
    /// spring compression against wheel travel (m, m) where the spring is
    /// not a vertical one at the hub - strut, strut multilink, new multilink
    /// (suspkin.rs); None: compression = wheel travel x motion_ratio()
    pub spring: Option<Vec<(f32, f32)>>,
    /// strut multilink (geometry f9): the two lower links, tyre end and the
    /// midpoint of their two body ends (f5 tyreBottomWB with f3/f4, f8
    /// tyreThrustArm with f6/f7). The game's steering axis runs from the
    /// lines' closest approach up to the strut top (SuspensionStrutMultilink
    /// vt+0xb0, 0x142423b40; closest-point helper 0x142404490)
    pub thrust: Option<[(Vec3, Vec3); 2]>,
    /// multilink-new (geometry f7, MultiLinkSuspensionNewData): the two
    /// virtual ball joints the game's steering axis runs through (lower,
    /// upper). Its loader (20260907 0x1424308f0 / 20261209 0x1426c0d10)
    /// files every link that is not the toe link by its tyre ball's height
    /// - above the wheel centre into the upper list (susp+0x2e8; Dec
    /// +0x408), else the lower (+0x300; Dec +0x420) - and then
    /// each arm (tyre ball, mid of its two body balls) the same way; the
    /// axis (vt+0xb0, 20260907 0x142430330 / 20261209 0x1426c0750) runs
    /// through the closest approach of each list's first two links (helper
    /// 0x142404490 / 0x142695e40), lower -> upper. That loader applies no
    /// rim offset.
    pub ml_new: Option<(Vec3, Vec3)>,
    /// the multilink-new's four links behind `ml_new`, (tyre ball, body
    /// ball): lower 0 / 1, upper 0 / 1 - the game takes the virtual balls
    /// each step from the hub's and the chassis' live poses (vt+0xb0)
    pub ml_new_pts: Option<[(Vec3, Vec3); 4]>,
    /// the rest of the trailing arm's, the old multilink's and the axle's
    /// points (rigwish.rs builds them as the game does); None for the
    /// other layouts, and with EVOVIEW_REAR_LAYOUT_OLD=1
    pub layout: Option<Box<Layout>>,
    /// the hub's whole linkage as the game's joints hold it (suspkin::Def;
    /// the wheel's yaw and camber against travel and rack for the cars the
    /// rig runs without its ODE rods); None for the axle
    pub kin: Option<Box<crate::suspkin::Def>>,
    /// the spring's line as the game measures it, for the strut, the strut
    /// multilink and the new multilink (wheel-relative, rim-shifted like
    /// the rest): the body mount and where the bottom rides - the hub
    /// (strut: f1 carStrut -> f2 tyreStrut, 20260907 FUN_14241d0a0 / Dec
    /// FUN_1426adab0; new multilink without an attached link: car_coilover
    /// -> bottom_coilover on the hub, FUN_142432410 / Dec FUN_1426c2c40) or
    /// a link / arm (has_coilover_attached: FUN_1424306d0 / Dec
    /// FUN_1426c0af0). rigwish.rs builds the coilover on it.
    pub coil_line: Option<(Vec3, crate::suspkin::Bottom)>,
}

/// The points of the layouts the plain fields above do not carry.
#[derive(Clone, Debug)]
pub enum Layout {
    /// TrailingArmData (geometry f6), wheel-relative like the others and
    /// with the rim offset applied (loader 20260907 0x14242b210): f3
    /// tyreTop / f4 tyreBottom (the hub's turning axis on the arm), f5
    /// carSteer / f6 tyreSteer (the toe rod) and f7 steer_link_to_body
    /// (the rod's inner end on the body, else on the arm)
    Trailing { top: Vec3, bottom: Vec3, car_steer: Vec3, tyre_steer: Vec3, steer_to_body: bool },
    /// MultiLinkSuspensionData (geometry f5): one rod per (f1 jointCar,
    /// f2 jointTyre) pair, wheel-relative, no rim offset (loader 20260907
    /// 0x142420410); the last is the toe rod
    MultiLink(Vec<(Vec3, Vec3)>),
    /// AxleSuspensionData (geometry f4; ctor 20260907 0x142425e50): rods
    /// f3 carSide -> f4 axleSide (the first f2 linkCount pairs), both
    /// relative to the axle's centre (x 0, base_y, the rear axle's z) and
    /// not mirrored; f1 attachRelativePos (0 -> 1: the springs sit at that
    /// share of the half track), f5 hubMass (the one axle body's mass),
    /// f6 leafSpringLatK, f7 torquereaction; `half_track`: SuspensionsData
    /// track (rear) / 2, where the ctor puts the wheels and the springs
    /// (param 0x88; 0 when the data has none)
    Axle { attach: f32, links: Vec<(Vec3, Vec3)>, mass: f32, lat_k: f32, torque_reaction: f32, half_track: f32 },
}

/// EVOVIEW_REAR_LAYOUT_OLD=1: the trailing arm, old multilink and axle as
/// before (a hinge / the kind only, the hub masses by the old shares, no
/// rods in the ODE rig)
pub fn rear_layout_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_REAR_LAYOUT_OLD").is_ok_and(|v| v != "0"))
}

/// The midpoint of the closest approach of the lines a0-a1 and b0-b1
/// (20260907 fn 0x142404490 / 20261209 0x142695e40, epsilon 1e-6; parallel
/// lines fall back to b's foot from a0).
pub fn closest_mid(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> Vec3 {
    let (w, u, v) = (a0 - b0, a1 - a0, b1 - b0);
    let (uu, uv, vv, wu, wv) = (u.dot(u), u.dot(v), v.dot(v), w.dot(u), w.dot(v));
    let den = vv * uu - uv * uv;
    let (s, t) = if den.abs() <= 1e-6 {
        (0.0, if vv <= 1e-6 { 0.0 } else { wv / vv })
    } else {
        ((uv * wv - vv * wu) / den, (uu * wv - uv * wu) / den)
    };
    (a0 + u * s + b0 + v * t) * 0.5
}

impl Geometry {
    /// Coilover motion ratio: spring compression per metre of wheel travel,
    /// from the lower arm turning about its body pivots (fronts and rears
    /// differ, which sets the roll-stiffness balance). 1 when the spring acts
    /// at the wheel.
    pub fn motion_ratio(&self) -> f32 {
        if let Some(t) = &self.spring {
            return crate::suspkin::comp_at(t, 0.0).1;
        }
        let (Some((top, bot)), Some((pf, pr, ball))) = (self.coil, self.low) else { return 1.0 };
        let axis = (pr - pf).normalize_or_zero();
        if axis == Vec3::ZERO {
            return 1.0;
        }
        // small rotation about the arm axis: velocity of a point = axis x r
        let v_at = |p: Vec3| axis.cross(p - pf);
        let (vb, vc) = (v_at(ball), v_at(bot));
        let dz = vb.y;
        let dl = -vc.dot((top - bot).normalize_or_zero());
        if dz.abs() < 1e-6 {
            return 1.0;
        }
        let mr = (dl / dz).abs();
        if (0.2..=1.5).contains(&mr) { mr } else { 1.0 }
    }

    /// The double wishbone coilover's spring compression against HUB
    /// travel (m, m), the linkage moved as the game's joints hold it
    /// (suspkin: the four arm rods and the tie rod) with the coilover's
    /// bottom riding the lower arm. The game's coilover step (20260907
    /// FUN_1424362e0) measures the coilover from its body mount to the point
    /// at the fraction +0x298 along the lower arm's line (the midpoint of
    /// its two body pivots to the ball joint) and +0x2a0 off it, against
    /// that length at the design point (susp+0x290 - length -> +0x20).
    /// motion_ratio() takes the first-order rate per lower BALL JOINT
    /// height, which is not the hub's (M4 GT3 front 0.760 against 0.731 at
    /// rest). None unless a double wishbone with its coilover, both arms and
    /// the tie rod.
    pub fn dw_coil_table(&self) -> Option<Vec<(f32, f32)>> {
        if self.kind != SuspKind::DoubleWishbone {
            return None;
        }
        let ((top, bot), (pf, pr, ball), (uf, ur, uball), (sb, sh)) = (self.coil?, self.low?, self.up?, self.steer?);
        let l = crate::suspkin::Linkage { rods: vec![(pf, ball), (pr, ball), (uf, uball), (ur, uball), (sb, sh)], slider: None, tie: Some(4) };
        l.spring_table(top, crate::suspkin::Bottom::OnRod { a: (pf + pr) * 0.5, h: ball, p: bot }, 0.01, 15)
    }

    fn empty() -> Self {
        Geometry { kind: SuspKind::None, low: None, up: None, strut_top: None, hinge: None, steer: None, coil: None, hub_mass: 0.0, static_camber: 0.0, toe_out_linear: 0.0, rim_offset: 0.0, rim_applied: false, spring: None, thrust: None, ml_new: None, ml_new_pts: None, layout: None, kin: None, coil_line: None }
    }
    /// Kingpin (steering) axis at rest, left-wheel convention: lower ball
    /// joint -> upper ball joint / strut top. None for a rigid or unknown
    /// layout.
    /// Camber change per metre of bump, rad (+ = the top goes outboard), from
    /// the linkage: the lower ball turns about the lower arm's axis, the upper
    /// ball about the upper arm's (double wishbone) or the strut top stays
    /// put (strut); the upright is the line between them. In the game ODE
    /// solves these joints; this is their first-order rate at ride height.
    pub fn camber_gain(&self) -> f32 {
        if let Some(w) = self.layout_twist() {
            return w.z;
        }
        let Some((pf, pr, lb)) = self.low else { return 0.0 };
        let ax = (pr - pf).normalize_or_zero();
        let mut vl = ax.cross(lb - pf);
        if vl.y.abs() < 1e-6 {
            return 0.0;
        }
        vl /= vl.y;
        let (d, dd) = match (self.kind, self.up, self.strut_top) {
            (SuspKind::DoubleWishbone, Some((uf, ur, ub)), _) | (SuspKind::MultiLink, Some((uf, ur, ub)), _) => {
                let au = (ur - uf).normalize_or_zero();
                let d = ub - lb;
                let tu = au.cross(ub - uf);
                let den = tu.dot(d);
                if den.abs() < 1e-9 {
                    return 0.0;
                }
                let vu = tu * (vl.dot(d) / den);
                (d, vu - vl)
            }
            (_, _, Some(top)) => (top - lb, -vl),
            _ => return 0.0,
        };
        // camber = atan2(-d.x, d.y) in the front view (x inboard)
        let n = d.x * d.x + d.y * d.y;
        if n < 1e-9 {
            return 0.0;
        }
        (-d.y * dd.x + d.x * dd.y) / n
    }

    /// Toe change per metre of bump, rad (+ = toe-in): the tie rod (or the
    /// rear's toe link) keeps its length, so as the upright rises and leans
    /// (camber_gain) the hub end of the rod turns it about the kingpin -
    /// bump steer. First-order rate at ride height, like camber_gain.
    pub fn toe_gain(&self) -> f32 {
        if let Some(w) = self.layout_twist() {
            return w.y;
        }
        let (Some((pf, pr, lb)), Some((t_in, t_hub)), Some((_, k))) = (self.low, self.steer, self.kingpin()) else { return 0.0 };
        let ax = (pr - pf).normalize_or_zero();
        let mut vl = ax.cross(lb - pf);
        if vl.y.abs() < 1e-6 {
            return 0.0;
        }
        vl /= vl.y;
        // the upright: carried with the lower ball, leaning at the camber
        // rate (about +z: the top goes outboard, -x)
        let wc = Vec3::new(0.0, 0.0, self.camber_gain());
        let h = t_hub - lb;
        let vh0 = vl + wc.cross(h);
        let r = t_hub - t_in;
        let turn = k.cross(h);
        let den = turn.dot(r);
        if den.abs() < 1e-9 {
            return 0.0;
        }
        // about +y (up): +z goes to +x, inboard = toe-in
        -(vh0.dot(r)) / den * k.y.signum()
    }

    /// The hub's turn per metre of bump (rad; z: the top outboard, y:
    /// toe-in) on the trailing arm and the old multilink, first order at
    /// the design point like camber_gain: the trailing arm's hub turns
    /// with its arm about the body hinge (and, with the toe rod on the
    /// body, about its own hinge tyreTop - tyreBottom to keep the rod's
    /// length); the multilink's hub moves so that none of its rods
    /// stretch. None for the other layouts (and with
    /// EVOVIEW_REAR_LAYOUT_OLD=1, where these were 0).
    fn layout_twist(&self) -> Option<Vec3> {
        match (self.kind, self.layout.as_deref()) {
            (SuspKind::TrailingArm, Some(&Layout::Trailing { top, bottom, car_steer, tyre_steer, steer_to_body })) => {
                let (hi, he) = self.hinge?;
                let ax = (hi - he).normalize_or_zero();
                let mid = 0.5 * (hi + he);
                // the wheel centre (the origin) on the arm
                let v = ax.cross(-mid);
                if v.y.abs() < 1e-6 {
                    return None;
                }
                let wa = ax / v.y;
                if !steer_to_body {
                    return Some(wa);
                }
                // the rod's hub end moves with the arm and turns about the
                // hub's hinge; its body end stays put
                let k = (top - bottom).normalize_or_zero();
                let rod = tyre_steer - car_steer;
                let den = k.cross(tyre_steer - bottom).dot(rod);
                if den.abs() < 1e-9 {
                    return Some(wa);
                }
                let phi = -wa.cross(tyre_steer - mid).dot(rod) / den;
                Some(wa + k * phi)
            }
            (SuspKind::MultiLink, Some(Layout::MultiLink(rods))) if rods.len() >= 5 => {
                // rows: each rod keeps its length, (v + w x p).d = 0, and
                // the wheel centre rises 1 m
                let mut a = [[0.0f64; 7]; 6];
                for (i, &(c, p)) in rods.iter().take(5).enumerate() {
                    let d = p - c;
                    let pd = p.cross(d);
                    a[i] = [d.x, d.y, d.z, pd.x, pd.y, pd.z, 0.0].map(|x| x as f64);
                }
                a[5] = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
                for col in 0..6 {
                    let piv = (col..6).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
                    if a[piv][col].abs() < 1e-9 {
                        return None;
                    }
                    a.swap(col, piv);
                    for r in 0..6 {
                        if r != col {
                            let f = a[r][col] / a[col][col];
                            for c in col..7 {
                                a[r][c] -= f * a[col][c];
                            }
                        }
                    }
                }
                let x = |i: usize| (a[i][6] / a[i][i]) as f32;
                Some(Vec3::new(x(3), x(4), x(5)))
            }
            _ => None,
        }
    }

    pub fn kingpin(&self) -> Option<(Vec3, Vec3)> {
        let b = self.low?.2;
        let t = self.up.map(|u| u.2).or(self.strut_top)?;
        let d = t - b;
        (d.length() > 1e-3).then(|| (b, d.normalize()))
    }

    /// The steering axis the game measures the rack torque about (each
    /// suspension's vt+0xb0, 20260907: double wishbone 0x1424121f0 /
    /// 0x142435250 = hub tyreBottom -> tyreTop; strut 0x14241c0b0 = hub
    /// tyreBottomWB -> body carStrut; strut multilink 0x142423b40 = the two
    /// lower links' virtual ball -> carStrut; multilink-new 0x142430330 =
    /// lower -> upper virtual ball, Geometry::ml_new), at rest, left-wheel
    /// convention, with the rim offset's shift (not on the multilink-new).
    /// None for the old multilink (its vt+0xb0, 0x1424203c0, is empty: the
    /// axis stays zero and that front adds nothing to the rack; no stock
    /// car has one in front) and the axle (evoview keeps the bare Mz there).
    /// EVOVIEW_FFB_OLD=1: kingpin() as before (no rim offset, the strut
    /// multilink's real lower ball).
    pub fn ffb_axis(&self) -> Option<(Vec3, Vec3)> {
        if crate::envc::var("EVOVIEW_FFB_OLD").map_or(false, |v| v == "1") {
            return self.kingpin();
        }
        // the multilink-new's virtual balls (EVOVIEW_FFB_MLNEW=0: none, the
        // bare Mz as before)
        if let Some((lo, up)) = self.ml_new {
            if crate::envc::var("EVOVIEW_FFB_MLNEW").map_or(true, |v| v != "0") {
                let d = up - lo;
                return (d.length() > 1e-3).then(|| ((lo + up) * 0.5, d.normalize()));
            }
            return None;
        }
        let (b, d) = match (self.thrust, self.strut_top) {
            (Some([(t0, c0), (t1, c1)]), Some(top)) => {
                let b = closest_mid(t0, c0, t1, c1);
                let d = top - b;
                if d.length() < 1e-3 {
                    return None;
                }
                (b, d.normalize())
            }
            _ => self.kingpin()?,
        };
        // the points carry the shift already when read_geometry applied it
        let rim = if self.rim_applied { 0.0 } else { self.rim_offset };
        Some((b - Vec3::new(rim, 0.0, 0.0), d))
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Coilover {
    pub spring: f32,
    /// metres of compression / extension available from rest: the gap to the
    /// bump stop plus the stop's own squash
    pub bump: f32,
    pub droop: f32,
    /// the gap to the bump stop alone - free travel before it engages
    pub bump_free: f32,
    pub arb: f32,
}

#[derive(Clone, Debug)]
pub struct Physics {
    pub source: String,
    /// an AC1 car's CSP physics script (carscript.rs)
    pub script: Option<std::sync::Arc<crate::carscript::Source>>,
    /// an AC1 car's second traction control (CSP)
    pub tc2: Option<std::sync::Arc<crate::ac1::tc2::Tc2>>,
    pub mass: f32,
    pub body_box: Vec3,
    /// GeneralCarData f14 torsionalStiffness (N m / deg) and f15
    /// torsionalDamping (N m s / deg): the chassis' twist between the axles
    /// (rigwish.rs; car load FUN_142228810, Dec FUN_14246a7d0)
    pub chassis_torsion: (f32, f32),
    /// AeroData (CarData f12) f1 slip_gain_mult and f2 speed_factor_mult:
    /// this car's wake as another car feels it. The aero init (20260907
    /// str__DYNAMIC_CONTROLLER_DOWNFORCE_OUT_OF_RANG_1422d92e0) copies them
    /// into the car's SlipStream (car+0x8ce0): +0x44 = f1 (message +0x88),
    /// +0x40 = f2 (+0x8c); absent = 0 (the message's own default)
    pub slip_gain: f32,
    pub slip_speed: f32,
    pub wheelbase: f32,
    /// static front weight share 0..1
    pub cg_front: f32,
    pub track: [f32; 2],
    pub base_y: [f32; 2],
    pub coil: [Coilover; 2],
    pub geo: [Geometry; 2],
    /// each axle's SuspensionGeometryData as read (inline or its file), so
    /// the setup's caster can read the front again with its top point
    /// moved (`read_geometry_cast`)
    pub geo_raw: [Option<std::sync::Arc<[u8]>>; 2],
    /// steering wheel degrees from centre to full lock
    pub steer_lock_deg: f32,
    pub steer_ratio: f32,
    /// SteerControlsData.ffMult: the game scales the rack force by
    /// ffMult * 0.001 before the wheel (Car::getFFB)
    pub ff_mult: f32,
    /// SteerControlsData f4 linearSteerRodRatio: rack metres per road-wheel
    /// degree (the game's front rack = -this x steer, FUN_1423fab20)
    pub rod_ratio: f32,
    /// SteeringSystemData f1 fourWSControllers (CarData f6): its output is
    /// the rear rack's travel in metres (FUN_1423fab20)
    pub four_ws: Option<crate::evophys::DynCtrl>,
    /// SteerControlsData f5 (named steerAssist in the proto): the car init
    /// stores it at car+0x8ca0, getFFB's output gamma (0 = 1, linear)
    pub ff_gamma: f32,
    pub idle_rpm: f32,
    pub limiter_rpm: f32,
    /// the limiter exactly as the data has it, before sanitising
    pub limiter_raw: f32,
    /// full-throttle torque before boost: (rpm, N m), from the power curve
    pub torque: Vec<(f32, f32)>,
    pub turbos: Vec<Turbo>,
    /// the default engine map's power multiplier (BoP / power modes)
    pub power_mult: f32,
    /// EngineData f4 maps[] (the throttle side; the setup's engine map picks
    /// one), else one default map from f40 / f41
    pub maps: Vec<EngineMap>,
    pub map_ix: usize,
    /// EngineData f61 limiter_type (1 = hysteretic), f62 hysteresis_RPM,
    /// f7 limiterCycles (a timed limiter's cut, in 3 ms steps)
    pub limiter_hysteretic: bool,
    pub limiter_hysteresis: f32,
    pub limiter_cycles: u32,
    /// what the car sound reads of EngineData (carsound.rs): f63
    /// audio_throttle_limiter_tau_ms (the audio throttle's smoothing, 0 =
    /// none), f34 max_turbo_boost (the boost parameter is the turbos' boost
    /// over it: 20260907 FUN_142223700, car+0xe10 / car+0xdf0) and f12
    /// bovThreshold (the blow-off valve opens when (1 - gas) x boost is
    /// over it, engine+0x150 in FUN_14237cf20)
    pub audio_tau_ms: f32,
    pub max_turbo_boost: f32,
    pub bov_threshold: f32,
    /// rolling radius of the driven (rear) tyre, from its .tyre file
    pub tyre_radius: Option<f32>,
    /// the front / rear tyres' grip model (.tyre f4 TyresModelData)
    pub tyres: [Option<TyreModel>; 2],
    /// the front / rear tyres' thermal model (.tyre f5, tyretherm.rs)
    pub thermal: [Option<crate::tyretherm::Data>; 2],
    /// DrivetrainData f2 TractionType: 0 RWD, 1 FWD, 2 FourWD, 3 AWD,
    /// 4 AWDF (front-biased)
    pub traction: u32,
    /// the game's full coilover per axle (spring, helper, stops, two-way
    /// damper), diff and brakes - evophys.rs
    pub coilover: [crate::evophys::Coilover; 2],
    /// SuspensionsData f17 heaveSprings (repeated CoiloverData: front,
    /// rear) - a coilover on the axle's mean travel (rigcar.rs heave);
    /// None without one
    pub heave: [Option<crate::evophys::Coilover>; 2],
    /// SuspensionsData f24 / f25 flexBarFront / flexBarRear (ARBData f1
    /// stiffness): the twist bar on the two hubs' relative roll (rigcar.rs)
    pub flexbar: [f32; 2],
    /// EngineData f1 inertia (kg m^2) and f3 coastCurve (rpm -> N m off throttle)
    pub engine_inertia: f32,
    /// the .carsetup applied on top (apply_stock_setup), "" for none
    pub setup_source: String,
    /// per axle from the setup's TyreAlignment (f4: 2 camber, 3 toe,
    /// 5 static_camber), degrees; None = not in the setup. Toe + = toe-in
    pub align: [Option<(f32, f32)>; 2],
    /// what the game puts into the hub at its design point (FUN_142231810:
    /// susp+0x98 static_camber f5, susp+0xa0 toe_out_linear f6): degrees,
    /// metres of tie-rod travel (toe-out +). `align` is where the linkage
    /// takes them at ride height
    pub align_design: [Option<(f32, f32)>; 2],
    /// `align_design` per wheel (FR FL RR RL, evoview's corner order): the
    /// game's setup apply (20261209 FUN_1424747c0, 20260907 FUN_142231810)
    /// writes every suspension's static_camber / toe_out_linear from its own
    /// TyreAlignment entry (setup order FL FR RL RR), and the setup screen's
    /// controller (20261209 FUN_14252a5a0, 20260907 FUN_1423bb1f0) solves
    /// them wheel by wheel, so the stock setups carry left / right values
    /// that differ (the AE86's rear toe_out_linear -0.00033 / +0.00033
    /// squares its yawed axle). None: the per-axle value (EVOVIEW_ALIGN_PER_WHEEL=0)
    pub align_wheel: [Option<(f32, f32)>; 4],
    /// GeneralCarData f10 / f11 pickupFrontHeight / pickupRearHeight: the
    /// ride-height points' y from the centre of mass (at x 0, the axle's z)
    pub pickup_h: [f32; 2],
    /// AeroData (CarData f12) f5 DownForceData f1 position: the body maps'
    /// height points, CG-relative. The game's ride-height solve
    /// (FUN_1424144e0, Dec FUN_1426a4eb0) reads wheel i's height from point
    /// i (aero+0x20 entry i, +0x94: the aero step's height in mm) when the
    /// car has these points, and from the pickup points only when it has
    /// none - so a setup's target heights are these points' heights
    pub aero_pts: Vec<Vec3>,
    /// GeneralCarData f18 bodyMeshOffset: the body mesh on the chassis body
    /// (position from the centre of mass, pitch rad, nose down +)
    pub mesh_offset: Option<(Vec3, f32)>,
    pub gearbox: Gearbox,
    pub clutch: Clutch,
    /// CarData f7 ElectronicsData f2 (None: the car has no ABS)
    pub abs: Option<crate::evophys::Abs>,
    /// CarData f7 ElectronicsData f1 (None: no TC)
    pub tc: Option<crate::evophys::Tc>,
    /// CarData f7 f4 ESPData (None: none, or no level with a gain)
    pub esp: Option<crate::evophys::Esp>,
    /// SuspensionsData f4 SuspensionDamageData (src/damage.rs)
    pub susp_damage: Option<crate::damage::SuspDamage>,
    /// CarData f7 f3 EDLData (None: none or inactive)
    pub edl: Option<crate::evophys::Edl>,
    /// CarData f30 performance modes: how many, and the one applied
    pub perf_modes: usize,
    pub perf_mode: usize,
    /// CarData f15 ERSData (hybrid motor + battery)
    pub ers: Option<crate::evophys::Ers>,
    /// EngineData f19 StartECUAssistData: the launch control (None: the
    /// car has none - neither slip_ratio_target nor gain set)
    pub launch: Option<crate::evophys::LaunchCtl>,
    /// EngineData f20 starterEngineTorque (N m) and f18 ignitionTimeS (s).
    /// The engine loader (20260907 FUN_14237b590, 20261209 FUN_14262cea0)
    /// takes both only when f20 > 0 - the ignition time then, 0.1 s when it
    /// is <= 0.0001 - and keeps the engine's defaults, 15 N m and 0.4 s
    /// (ctor FUN_142378060: engine+0x1e0 / +0x1dc), otherwise
    pub starter_torque: f32,
    pub ignition_time: f32,
    /// DrivetrainData f15 / f45: the AWD diffs and clutches
    pub awd: Option<crate::evophys::Awd>,
    /// DrivetrainData f8 / f7 / f5 front / centre / rear lock controllers
    /// (an eLSD: the output is the diff's lock torque, N m) and f101
    /// max_between_lsd_and_elsd (then max(ramp x input torque, it))
    pub lock_ctrl: [Option<crate::evophys::DynCtrl>; 3],
    pub lock_max_between: bool,
    /// SuspensionsData f60 dampers_controller, kept only when both
    /// coilovers set f10 has_active_damper (as the game: FUN_1426a9510)
    pub active_dampers: Option<crate::evophys::ActiveDampers>,
    /// DrivetrainData f46 / f47 / f102..f104: the driveline's twist
    pub torsion: Option<crate::evophys::Torsion>,
    /// CarData f9, the chassis' box colliders (the floor planks)
    pub box_colliders: Vec<BoxCollider>,
    pub coast: Vec<(f32, f32)>,
    pub diff: crate::evophys::Diff,
    pub brakes: crate::evophys::Brakes,
    /// the .carsetuplimits (CarData f16): what the cockpit may change
    pub limits: crate::aids::Limits,
    /// where each engine number came from, for --check
    pub engine_source: String,
    /// GeneralCarData f2 screenName (the game files the player's setups
    /// under it)
    pub screen_name: String,
    /// GeneralCarData f1 totalMass, without fuel; `mass` is this plus the
    /// setup's fuel (f8 kgPerLiter, 0.75 when absent)
    pub mass_dry: f32,
    pub kg_per_l: f32,
    pub fuel_l: f32,
    /// GeneralCarData f4 tankPosition: where the fuel sits against the
    /// chassis body's origin (its dry centre of mass), m
    pub tank: Vec3,
    /// BrakesData totalTorque before the setup's torque_multiplier
    pub brake_base: f32,
    /// per axle from the setup: cold tyre pressure psi (the tyre starts at
    /// it: fn 0x142370f30), target ride height m and wing angle deg (the
    /// aero, lapsim::aero)
    pub pressure: [Option<f32>; 2],
    pub ride_h: [Option<f32>; 2],
    pub wing: [Option<f32>; 2],
    /// DampersData f13 lut_list per axle: a LUT damper, whose setup slow
    /// values are clicks
    pub damper_lut: [Option<String>; 2],
    /// the player's setup on top of the stock one (EVOVIEW_SETUP), "" none
    pub user_setup: String,
    /// EngineData f51 engine_type = electric_motor
    pub electric: bool,
    /// EngineData f50 battery_data (electric cars)
    pub battery: Option<crate::evophys::Battery>,
    /// forward gear ratios, 1st first
    pub gears: Vec<f32>,
    pub reverse: f32,
    pub final_drive: f32,
    /// What was missing or clamped while reading - surfaced by --check.
    pub notes: Vec<String>,
    /// [ac1 physics] an Assetto Corsa (2014) car's extras (anchors, AWD
    /// split, kn5 placement); None for EVO cars
    pub ac1: Option<Box<crate::ac1::cardata::Extra>>,
}

fn v3(d: &[u8], s: usize, e: usize) -> Vec3 {
    let mut v = Vec3::ZERO;
    fields(d, s, e, |f, x| {
        if (1..=3).contains(&f) {
            v[(f - 1) as usize] = x.f32();
        }
    });
    v
}

fn sub(d: &[u8], s: usize, e: usize, want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    fields(d, s, e, |f, v| {
        if f == want && hit.is_none() {
            hit = v.range();
        }
    });
    hit
}

fn f32_of(d: &[u8], s: usize, e: usize, want: u32) -> Option<f32> {
    let mut hit = None;
    fields(d, s, e, |f, v| {
        if f == want {
            if let Val::F32(x) = v {
                hit = Some(x);
            } else if let Val::Varint(x) = v {
                hit = Some(x as f32);
            }
        }
    });
    hit
}

fn read_geometry(d: &[u8], s: usize, e: usize) -> Geometry {
    read_geometry_cast(d, s, e, None)
}

/// EVOVIEW_SETUP_CASTER=0: the setup's caster is not applied (the car
/// data's front top points, as before)
/// EVOVIEW_ALIGN_PER_WHEEL=0: every wheel takes its axle's left wheel's
/// static_camber / toe_out_linear (as before); default: each wheel its own
/// setup entry, as the game's setup apply does.
pub fn align_per_wheel_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_ALIGN_PER_WHEEL").map_or(true, |v| v != "0"))
}

pub fn setup_caster_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_SETUP_CASTER").map_or(true, |v| v.trim() != "0"))
}

/// `read_geometry` with the setup's caster: the setup apply (20261209
/// FUN_1424747c0, 20260907 FUN_142231810) writes the front suspensions'
/// alignment f4 `caster` (m) over one point's z - the double wishbone's and
/// the wishbone coilover's f5 tyreTop (Dec susp+0x4b8, Sept +0x3a0), the
/// strut's f1 carStrut (Dec +0x458, Sept +0x338) and the strut multilink's
/// f1 carStrut (Dec +0x468, Sept +0x348) - and when that changes it
/// rebuilds the joints (vt+0xd8: the strut's 20260907 FUN_14241ca50 drops
/// them and runs the joint build and the tie-rod setter again). So the
/// upper ball joint / strut top mount moves fore and aft; every joint,
/// the strut's spring line and the kinematic tables come from the moved
/// point. The other layouts have no such point and keep theirs.
fn read_geometry_cast(d: &[u8], s: usize, e: usize, caster: Option<f32>) -> Geometry {
    let mut g = Geometry::empty();
    let pt = |m: (usize, usize), f: u32| sub(d, m.0, m.1, f).map(|r| v3(d, r.0, r.1));
    // the strut top as the data has it, before the caster: the spring's
    // table and line below read it again from `d`
    let mut raw_top: Option<Vec3> = None;
    // the type's own message (field, range) for the spring's table below
    let mut body: Option<(u32, (usize, usize))> = None;
    let mut ml_new_body: Option<(usize, usize)> = None;
    fields(d, s, e, |f, v| {
        let Some(m) = v.range() else { return };
        match f {
            1 => {
                g.hub_mass = f32_of(d, m.0, m.1, 3).unwrap_or(0.0);
                g.static_camber = f32_of(d, m.0, m.1, 5).unwrap_or(0.0);
                g.toe_out_linear = f32_of(d, m.0, m.1, 4).unwrap_or(0.0);
                g.rim_offset = f32_of(d, m.0, m.1, 6).unwrap_or(0.0);
            }
            // double wishbone (2) and DW + coilover (8): same first 8 fields
            2 | 8 => {
                g.kind = SuspKind::DoubleWishbone;
                if let (Some(a), Some(b), Some(c)) = (pt(m, 1), pt(m, 2), pt(m, 5)) {
                    g.up = Some((a, b, caster.map_or(c, |z| Vec3::new(c.x, c.y, z))));
                }
                if let (Some(a), Some(b), Some(c)) = (pt(m, 3), pt(m, 4), pt(m, 6)) {
                    g.low = Some((a, b, c));
                }
                if let (Some(a), Some(b)) = (pt(m, 7), pt(m, 8)) {
                    g.steer = Some((a, b));
                }
                if f == 8 {
                    if let (Some(a), Some(b)) = (pt(m, 9), pt(m, 10)) {
                        g.coil = Some((a, b));
                    }
                }
            }
            // strut (3) and strut multilink (9): 1 top, 2 strut-on-hub, 3/4 lower pivots, 5 ball
            3 | 9 => {
                g.kind = SuspKind::Strut;
                raw_top = pt(m, 1);
                g.strut_top = raw_top.map(|t| caster.map_or(t, |z| Vec3::new(t.x, t.y, z)));
                if let (Some(a), Some(b), Some(c)) = (pt(m, 3), pt(m, 4), pt(m, 5)) {
                    g.low = Some((a, b, c));
                }
                if f == 9 {
                    if let (Some(wf), Some(wr), Some(wb), Some(t1), Some(t2), Some(tt)) = (pt(m, 3), pt(m, 4), pt(m, 5), pt(m, 6), pt(m, 7), pt(m, 8)) {
                        g.thrust = Some([(wb, (wf + wr) * 0.5), (tt, (t1 + t2) * 0.5)]);
                    }
                }
                let (sa, sb) = if f == 3 { (6, 7) } else { (9, 10) };
                if let (Some(a), Some(b)) = (pt(m, sa), pt(m, sb)) {
                    g.steer = Some((a, b));
                }
            }
            6 => {
                g.kind = SuspKind::TrailingArm;
                if let (Some(a), Some(b)) = (pt(m, 1), pt(m, 2)) {
                    g.hinge = Some((a, b));
                }
                // unset points are the proto's zero vector, as the game reads them
                let z = |k: u32| pt(m, k).unwrap_or(Vec3::ZERO);
                g.layout = Some(Box::new(Layout::Trailing {
                    top: z(3),
                    bottom: z(4),
                    car_steer: z(5),
                    tyre_steer: z(6),
                    steer_to_body: f32_of(d, m.0, m.1, 7).is_some_and(|x| x != 0.0),
                }));
            }
            4 => {
                g.kind = SuspKind::Axle;
                let (mut car, mut axle) = (Vec::new(), Vec::new());
                fields(d, m.0, m.1, |lf, lv| {
                    if let (3 | 4, Some(r)) = (lf, lv.range()) {
                        if lf == 3 { car.push(v3(d, r.0, r.1)) } else { axle.push(v3(d, r.0, r.1)) }
                    }
                });
                let n = (f32_of(d, m.0, m.1, 2).unwrap_or(0.0).max(0.0) as usize).min(car.len()).min(axle.len());
                let attach = f32_of(d, m.0, m.1, 1).unwrap_or(0.0);
                g.layout = Some(Box::new(Layout::Axle {
                    attach: if attach != 0.0 { attach } else { 1.0 },
                    links: car.into_iter().zip(axle).take(n).collect(),
                    mass: f32_of(d, m.0, m.1, 5).unwrap_or(0.0),
                    lat_k: f32_of(d, m.0, m.1, 6).unwrap_or(0.0),
                    torque_reaction: f32_of(d, m.0, m.1, 7).unwrap_or(0.0),
                    half_track: 0.0,
                }));
            }
            7 => {
                g.kind = SuspKind::MultiLink;
                // links (f1: 1 ball_car, 2 ball_Tyre, 6 is_toe), then arms
                // (f2: 1 / 4 ball_car_1 / _2, 2 ball_tyre), as (tyre, body)
                let (mut lo, mut up) = (Vec::new(), Vec::new());
                let mut arms = Vec::new();
                fields(d, m.0, m.1, |lf, lv| {
                    let Some(r) = lv.range() else { return };
                    match lf {
                        1 => {
                            let toe = f32_of(d, r.0, r.1, 6).map_or(false, |x| x != 0.0);
                            if let (false, Some(c), Some(t)) = (toe, pt(r, 1), pt(r, 2)) {
                                if t.y > 0.0 { up.push((t, c)) } else { lo.push((t, c)) }
                            }
                        }
                        2 => {
                            if let (Some(c1), Some(c2), Some(t)) = (pt(r, 1), pt(r, 4), pt(r, 2)) {
                                arms.push((t, (c1 + c2) * 0.5));
                            }
                        }
                        _ => {}
                    }
                });
                for (t, c) in arms {
                    if t.y > 0.0 { up.push((t, c)) } else { lo.push((t, c)) }
                }
                if lo.len() >= 2 && up.len() >= 2 {
                    g.ml_new = Some((closest_mid(lo[0].0, lo[0].1, lo[1].0, lo[1].1), closest_mid(up[0].0, up[0].1, up[1].0, up[1].1)));
                    g.ml_new_pts = Some([lo[0], lo[1], up[0], up[1]]);
                }
            }
            5 => {
                g.kind = SuspKind::MultiLink;
                let (mut car, mut tyre) = (Vec::new(), Vec::new());
                fields(d, m.0, m.1, |lf, lv| {
                    if let (1 | 2, Some(r)) = (lf, lv.range()) {
                        if lf == 1 { car.push(v3(d, r.0, r.1)) } else { tyre.push(v3(d, r.0, r.1)) }
                    }
                });
                g.layout = Some(Box::new(Layout::MultiLink(car.into_iter().zip(tyre).collect())));
            }
            _ => {}
        }
        if matches!(f, 3 | 7 | 9) {
            body = Some((f, m));
        }
        if f == 7 {
            ml_new_body = Some(m);
        }
    });
    // BasicSuspensionData f6 rimOffset: the game moves every point of the
    // double wishbone, strut, strut multilink, trailing arm and wishbone
    // coilover by -rimOffset in x before it builds the joints
    // ("APPLYING RIM OFFSET", FUN_1424123d0 / FUN_14241c290 / FUN_142423e40
    // / FUN_14242b210 / FUN_142435430); the multilinks and the axle keep
    // theirs. EVOVIEW_RIDE_OLD=1: as before (no rim offset, every spring a
    // vertical one at the hub).
    if rear_layout_old() {
        g.layout = None;
    }
    if ride_old() {
        return g;
    }
    let rim = g.rim_offset;
    let mv = |p: Vec3| Vec3::new(p.x - rim, p.y, p.z);
    let shifted = rim != 0.0 && !matches!(body.map(|b| b.0), Some(7)) && matches!(g.kind, SuspKind::DoubleWishbone | SuspKind::Strut | SuspKind::TrailingArm);
    g.rim_applied = shifted;
    if shifted {
        g.low = g.low.map(|(a, b, c)| (mv(a), mv(b), mv(c)));
        g.up = g.up.map(|(a, b, c)| (mv(a), mv(b), mv(c)));
        g.steer = g.steer.map(|(a, b)| (mv(a), mv(b)));
        g.coil = g.coil.map(|(a, b)| (mv(a), mv(b)));
        g.strut_top = g.strut_top.map(mv);
        g.hinge = g.hinge.map(|(a, b)| (mv(a), mv(b)));
        g.thrust = g.thrust.map(|t| t.map(|(a, b)| (mv(a), mv(b))));
        if let Some(Layout::Trailing { top, bottom, car_steer, tyre_steer, .. }) = g.layout.as_deref_mut() {
            for p in [top, bottom, car_steer, tyre_steer] {
                *p = mv(*p);
            }
        }
    }
    // the spring's table and line read the strut's points from `d` again:
    // its top takes the setup's caster there too
    let cast = |p: Vec3| match (caster, raw_top) {
        (Some(z), Some(t)) if p == t => Vec3::new(p.x, p.y, z),
        _ => p,
    };
    let sh = |p: Vec3| if shifted { mv(cast(p)) } else { cast(p) };
    if let Some((f, m)) = body {
        g.spring = spring_table(d, f, m, &sh);
        g.coil_line = spring_def(d, f, m, &sh).map(|(_, top, b)| (top, b));
    }
    g.kin = kin_def(d, &g, body.filter(|b| b.0 != 7).map(|b| b.1), ml_new_body, sh).map(Box::new);
    g
}

/// The hub's linkage as the game builds its joints (20260907): double
/// wishbone / wishbone coilover - upper rear, upper front, lower rear, lower
/// front rods and the tie rod (FUN_142413050's builder; the same in
/// 0x142432b10's); strut - lower WBR and WBF rods to the ball, the tie rod,
/// the strut body on a ball at carStrut sliding on the hub along carStrut ->
/// tyreStrut (FUN_14241af50); strut multilink - WBR (and WBF if apart), the
/// tie rod, thrust ball 1 (and 2 if apart) to the thrust arm, the same
/// slider (FUN_1424223a0); old multilink - one rod a pair, the last the toe
/// rod; new multilink - a rod per link, two per arm, the is_toe link the
/// rack's (loader FUN_1424308f0, steer setter FUN_142432290); trailing arm -
/// suspkin::Def::Trailing. The axle: None.
fn kin_def(d: &[u8], g: &Geometry, strut: Option<(usize, usize)>, ml_new: Option<(usize, usize)>, sh: impl Fn(Vec3) -> Vec3) -> Option<crate::suspkin::Def> {
    use crate::suspkin::{Def, Linkage};
    let rods = |rods: Vec<(Vec3, Vec3)>, slider: Option<(Vec3, Vec3)>, tie: usize| Def::Rods(Linkage { rods, slider, tie: Some(tie) });
    match (g.kind, g.layout.as_deref()) {
        (SuspKind::DoubleWishbone, _) => {
            let ((u0, u1, ub), (l0, l1, lb), (t0, t1)) = (g.up?, g.low?, g.steer?);
            Some(rods(vec![(u1, ub), (u0, ub), (l1, lb), (l0, lb), (t0, t1)], None, 4))
        }
        (SuspKind::Strut, _) => {
            let ((wbf, wbr, ball), (t0, t1), top) = (g.low?, g.steer?, g.strut_top?);
            let m = strut?;
            let pt = |f: u32| sub(d, m.0, m.1, f).map(|x| sh(v3(d, x.0, x.1)));
            // the strut's point on the hub (f2 tyreStrut)
            let hub_pt = pt(2)?;
            let mut r = vec![(wbr, ball)];
            if g.thrust.is_none() || wbf != wbr {
                r.push((wbf, ball));
            }
            r.push((t0, t1));
            let tie = r.len() - 1;
            if g.thrust.is_some() {
                let (t1b, t2b, tt) = (pt(6)?, pt(7)?, pt(8)?);
                r.push((t1b, tt));
                if t2b != t1b {
                    r.push((t2b, tt));
                }
            }
            Some(rods(r, Some((top, hub_pt)), tie))
        }
        (SuspKind::TrailingArm, Some(&Layout::Trailing { top, bottom, car_steer, tyre_steer, steer_to_body })) => {
            let (hi, he) = g.hinge?;
            Some(Def::Trailing { hi, he, top, bottom, car_steer, tyre_steer, to_body: steer_to_body })
        }
        (SuspKind::MultiLink, Some(Layout::MultiLink(r))) if r.len() >= 5 => Some(rods(r.clone(), None, r.len() - 1)),
        (SuspKind::MultiLink, _) => {
            let m = ml_new?;
            let mut r = Vec::new();
            let mut tie = None;
            fields(d, m.0, m.1, |k, v| {
                let Some(q) = v.range() else { return };
                let pt = |f: u32| sub(d, q.0, q.1, f).map(|x| v3(d, x.0, x.1));
                match k {
                    1 => {
                        if let (Some(a), Some(b)) = (pt(1), pt(2)) {
                            if f32_of(d, q.0, q.1, 6).is_some_and(|x| x != 0.0) && tie.is_none() {
                                tie = Some(r.len());
                            }
                            r.push((a, b));
                        }
                    }
                    2 => {
                        if let (Some(a), Some(c), Some(b)) = (pt(1), pt(4), pt(2)) {
                            r.push((a, b));
                            r.push((c, b));
                        }
                    }
                    _ => {}
                }
            });
            Some(Def::Rods(Linkage { rods: r, slider: None, tie }))
        }
        _ => None,
    }
}

/// The spring's compression against wheel travel for the strut (3), the
/// strut multilink (9) and the new multilink (7), from the points as the
/// game joins them (suspkin.rs): strut - rods lower pivots to the ball and
/// the tie rod, the slider through the top mount, spring = top mount to the
/// strut's hub point (FUN_14241af50); strut multilink - rods WBR (and WBF if
/// apart) to the ball, the tie rod, thrust ball 1 (and 2 if apart) to the
/// thrust arm's hub point, the same slider (FUN_1424223a0); new multilink -
/// a rod per link, two per arm, spring = car_coilover to bottom_coilover on
/// the hub or riding the link / arm marked has_coilover_attached
/// (FUN_142431..., FUN_142432410).
fn spring_table(d: &[u8], f: u32, m: (usize, usize), sh: &impl Fn(Vec3) -> Vec3) -> Option<Vec<(f32, f32)>> {
    let (l, top, bottom) = spring_def(d, f, m, sh)?;
    l.spring_table(top, bottom, 0.01, 15)
}

/// The linkage spring_table moves and the spring's line on it: (rods,
/// body mount, bottom).
fn spring_def(d: &[u8], f: u32, m: (usize, usize), sh: &impl Fn(Vec3) -> Vec3) -> Option<(crate::suspkin::Linkage, Vec3, crate::suspkin::Bottom)> {
    use crate::suspkin::{Bottom, Linkage};
    let pt = |m: (usize, usize), k: u32| sub(d, m.0, m.1, k).map(|r| sh(v3(d, r.0, r.1)));
    let mut l = Linkage::default();
    let (top, bottom) = match f {
        3 | 9 => {
            let (top, hub, wbf, wbr, ball) = (pt(m, 1)?, pt(m, 2)?, pt(m, 3)?, pt(m, 4)?, pt(m, 5)?);
            l.rods.push((wbr, ball));
            if f == 3 || wbf != wbr {
                l.rods.push((wbf, ball));
            }
            let (sa, sb) = if f == 3 { (6, 7) } else { (9, 10) };
            l.rods.push((pt(m, sa)?, pt(m, sb)?));
            if f == 9 {
                let (t1, t2, th) = (pt(m, 6)?, pt(m, 7)?, pt(m, 8)?);
                l.rods.push((t1, th));
                if t2 != t1 {
                    l.rods.push((t2, th));
                }
            }
            l.slider = Some((top, hub));
            (top, Bottom::Hub(hub))
        }
        7 => {
            let mut on: Option<(Vec3, Vec3)> = None;
            fields(d, m.0, m.1, |k, v| {
                let Some(r) = v.range() else { return };
                let flag = f32_of(d, r.0, r.1, 3).unwrap_or(0.0) != 0.0;
                match k {
                    1 => {
                        if let (Some(a), Some(b)) = (pt(r, 1), pt(r, 2)) {
                            l.rods.push((a, b));
                            if flag && on.is_none() {
                                on = Some((a, b));
                            }
                        }
                    }
                    2 => {
                        if let (Some(a), Some(c), Some(b)) = (pt(r, 1), pt(r, 4), pt(r, 2)) {
                            l.rods.push((a, b));
                            l.rods.push((c, b));
                            if flag && on.is_none() {
                                on = Some(((a + c) * 0.5, b));
                            }
                        }
                    }
                    _ => {}
                }
            });
            let (mut top, mut bot) = (pt(m, 9).unwrap_or(Vec3::ZERO), pt(m, 10).unwrap_or(Vec3::ZERO));
            // neither given: the game puts the top 0.35 m over the hub
            if top == Vec3::ZERO && bot == Vec3::ZERO {
                top = Vec3::new(0.0, 0.35, 0.0);
            }
            let b = match on {
                Some((a, h)) => Bottom::OnRod { a, h, p: bot },
                None => Bottom::Hub(std::mem::take(&mut bot)),
            };
            (top, b)
        }
        _ => return None,
    };
    Some((l, top, bottom))
}

/// EVOVIEW_RIDE_OLD=1: the car at rest as before this port - no rim
/// offset, every spring vertical at the hub (motion ratio 1 unless a
/// wishbone coilover), the setup's bump stops unread, the .car file by name.
/// EVOVIEW_SETUP_SUSP_OLD=1: the setup's missing helper fields and 0 bars
/// keep the car data's (before the 20261209 setup-apply check)
pub fn setup_susp_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_SETUP_SUSP_OLD").is_some())
}

/// EVOVIEW_STEER_LOCK_OLD=1: a setup steer ratio keeps the steering wheel's
/// lock (moving the road wheels' lock), as before
pub fn steer_lock_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var_os("EVOVIEW_STEER_LOCK_OLD").is_some())
}

pub fn ride_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RIDE_OLD").is_ok_and(|v| v != "0"))
}


/// One turbo: AC1 semantics, which EVO kept (TurboData).
#[derive(Clone, Debug)]
pub struct Turbo {
    pub max_boost: f32,
    pub wastegate: f32,
    pub rpm_ref: f32,
    pub gamma_rpm: f32,
    /// controller stages (DynamicControllerData; Add combinator): (input,
    /// LUT). The summed LUTs are the boost target. Input enum
    /// DynamicControllerStageData.Input: 18 RPMS, 2 Gas, 17 Const, ...
    pub ctrl: Vec<(u64, Vec<(f32, f32)>)>,
    /// the same controller as the game runs it (filters, modes, limits,
    /// every input); the rig steps it, ctrl above is the static estimate
    pub dyn_ctrl: crate::evophys::DynCtrl,
    /// EngineData f26 wasteGateControllers[i] for turbo i (RS 6 Avant, 964
    /// Turbo): the engine loader (20260907 0x14237c160, "Loading dynamic
    /// controller for Turbo Wastegate") pairs controller i with turbo i
    /// and flags it; the engine step FUN_14237da90 then writes its output
    /// to the turbo's wastegate (turbo+0x90) every step, where a boost
    /// controller writes max_boost (+0x74)
    pub wg_ctrl: crate::evophys::DynCtrl,
    /// TurboData f8 is_Adjustable and the level the setup / performance
    /// mode set (turbo+0x94, +0x68 via FUN_1424b11c0): an adjustable
    /// turbo's wastegate cap is wastegate x level (FUN_1424b1020), a fixed
    /// one's level is 1
    pub adjustable: bool,
    pub level: f32,
    /// TurboData f2 lag_UP / f3 lag_DN (AC1-style per-step keep factors),
    /// f15 k_plenum, f6 gamma_Gas and f5 gamma_Rpm as the data has them
    /// (absent = 0): the spool filter of FUN_1424b1200
    pub lag_up: f32,
    pub lag_dn: f32,
    pub k_plenum: f32,
    pub gamma_gas: f32,
    pub gamma_rpm_raw: f32,
}

/// a turbo's running state (turbo+0x6c the spool fraction, +0x70 the rpm
/// of the last step)
#[derive(Clone, Copy, Debug, Default)]
pub struct TurboState {
    pub spool: f32,
    pub last_rpm: f32,
}

/// EVOVIEW_LIMITER_CYCLES_OLD=1: a timed limiter cuts for limiterCycles
/// steps, not the loader's (1000 / limiterCycles) / 3
pub fn limiter_cycles_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_LIMITER_CYCLES_OLD").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_MAP_TYPES_OLD=1: every throttle map makes (power - coast) x gas
/// + coast; the game's power-based maps (types 1 / 2) go through
/// FUN_14262c3f0 / FUN_14262c490
pub fn map_types_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_MAP_TYPES_OLD").is_ok_and(|v| v != "0"))
}

/// The game's curve lookup (FUN_142a2b2f0) in f32: clamped at both ends,
/// linear between
pub fn lut_f32(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 0.0;
    }
    if !(c[0].0 < x) {
        return c[0].1;
    }
    for i in 1..c.len() {
        if x <= c[i].0 {
            return ((c[i].1 - c[i - 1].1) * (x - c[i - 1].0)) / (c[i].0 - c[i - 1].0) + c[i - 1].1;
        }
    }
    c[c.len() - 1].1
}

/// EVOVIEW_TURBO_INLINE=1: the engine file's inline TurboData (f24) win
/// over its turbos_to_load files (f29), as before; the game uses only the
/// files (the car assembler, see `read_engine`)
pub fn turbo_inline_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TURBO_INLINE").is_ok_and(|v| v != "0"))
}

/// EVOVIEW_TURBO_LAG_OLD=1: the old instantaneous boost, linear in throttle
pub fn turbo_lag_old() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_TURBO_LAG_OLD").is_ok_and(|v| v != "0"))
}

impl Turbo {
    /// The game's turbo step, FUN_1424b1200(turbo, gas, rpm, dt) (20261209:
    /// FUN_14277abf0), called per turbo from the engine step FUN_14237da90
    /// at dt 0.003 with the engine's gas (0 while it is off) and rpm.
    /// target = min(rpm / rpm_Ref, 1)^gamma_Rpm x min(gas, 1)^gamma_Gas (0
    /// with no rpm or no gas). The spool fraction (turbo+0x6c) moves toward
    /// it by k = rate x dt (clamped 0..1): falling, rate = lag_DN' (+0x7c);
    /// rising, rate = lag_UP' (+0x78) / (1 + k_plenum x rpm rise per ms).
    /// The engine loader (0x14237b590; 20261209 FUN_14262cea0, its turbo
    /// loop before the ctor FUN_1424b0e20 / FUN_14277a800) turns the data's AC1 keep factors into rates:
    /// lag' = (1 - lag) x 1.3333 / 0.003 per second. The wastegate then caps
    /// max_boost x spool at wastegate x level (spool = cap / max_boost).
    /// Returns the boost, max_boost x spool (FUN_1424b0ff0; its damage
    /// factor is inert, the engine damage row). `max_boost` is turbo+0x74,
    /// which a turbo controller overwrites each step (FUN_14237da90).
    /// `wastegate`: the live turbo+0x90 (the data's, or its wastegate
    /// controller's output this step); 0 = no cap, as the game tests it.
    pub fn step_lag(&self, st: &mut TurboState, gas: f32, rpm: f32, dt: f32, max_boost: f32, wastegate: f32) -> f32 {
        let rpm = rpm.max(0.0);
        let target = if rpm > 0.0 && gas > 0.0 {
            (rpm / self.rpm_ref).min(1.0).max(0.0).powf(self.gamma_rpm_raw) * gas.min(1.0).max(0.0).powf(self.gamma_gas)
        } else {
            0.0
        };
        let rate = |lag: f32| (1.0 - lag) * 1.333_333_4 / 0.003;
        let k = if target <= st.spool {
            dt * rate(self.lag_dn)
        } else {
            let drpm = ((rpm - st.last_rpm) / (dt * 1000.0)).max(0.0);
            rate(self.lag_up) / (drpm * self.k_plenum + 1.0) * dt
        };
        st.spool += k.clamp(0.0, 1.0) * (target - st.spool);
        if wastegate != 0.0 {
            let cap = self.cap_with(wastegate);
            if cap < max_boost * st.spool {
                st.spool = cap / max_boost;
            }
        }
        st.last_rpm = rpm;
        max_boost * st.spool
    }

    /// The boost at a fixed gas and rpm with no lag (FUN_14277aa00):
    /// min(rpm / rpm_Ref, 1)^gamma_Rpm x min(gas, 1)^gamma_Gas (0 with no
    /// rpm or gas), held under wastegate x level, x the ceiling `max_boost`
    pub fn static_boost(&self, rpm: f32, gas: f32, max_boost: f32, wastegate: f32) -> f32 {
        let mut f = 0.0f32;
        if 0.0 < rpm && 0.0 < gas {
            f = (rpm / self.rpm_ref).min(1.0).max(0.0).powf(self.gamma_rpm_raw) * gas.min(1.0).max(0.0).powf(self.gamma_gas);
        }
        if wastegate != 0.0 {
            let cap = self.cap_with(wastegate);
            if cap < max_boost * f {
                f = cap / max_boost;
            }
        }
        f * max_boost
    }

    /// the boost ceiling (turbo+0x74) the old static model used: max_boost,
    /// or a controller's static estimate when the turbo has controllers
    pub fn static_target(&self, rpm: f32, throttle: f32) -> f32 {
        if self.ctrl.is_empty() {
            self.max_boost
        } else {
            self.ctrl.iter().map(|(input, l)| match input {
                18 => lut(l, rpm),
                2 => lut(l, throttle),
                17 => l.first().map_or(0.0, |p| p.1),
                _ => l.iter().fold(0.0f32, |a, p| a.max(p.1)),
            }).sum::<f32>().max(0.0)
        }
    }

    /// the boost cap: wastegate, x the level on an adjustable turbo
    /// (EVOVIEW_TURBO_LEVEL_OFF=1: the plain wastegate)
    fn cap(&self) -> f32 {
        self.cap_with(self.wastegate)
    }

    fn cap_with(&self, wastegate: f32) -> f32 {
        if self.adjustable && crate::envc::var_os("EVOVIEW_TURBO_LEVEL_OFF").is_none() {
            wastegate * self.level
        } else {
            wastegate
        }
    }

    /// boost with the controller's target already evaluated
    pub fn boost_target(&self, target: f32, rpm: f32, throttle: f32) -> f32 {
        let spool = if self.rpm_ref > 0.0 { (rpm / self.rpm_ref).max(0.0).powf(self.gamma_rpm.max(0.1)).min(1.0) } else { 1.0 };
        let mut b = target.max(0.0) * spool * throttle;
        if self.wastegate > 0.0 {
            b = b.min(self.cap());
        }
        b.max(0.0)
    }

    pub fn boost(&self, rpm: f32, throttle: f32) -> f32 {
        let spool = if self.rpm_ref > 0.0 { (rpm / self.rpm_ref).max(0.0).powf(self.gamma_rpm.max(0.1)).min(1.0) } else { 1.0 };
        // ⚠ A turbo with a controller often has NO max_boost at all (296
        // GT3, KTM GT4: proto3 omits the zero) - the controller IS the boost
        // target. Without this those cars ran on 40% of their torque.
        let target = if self.ctrl.is_empty() {
            self.max_boost
        } else {
            self.ctrl.iter().map(|(input, l)| match input {
                18 => lut(l, rpm),
                2 => lut(l, throttle),
                17 => l.first().map_or(0.0, |p| p.1),
                // speed, gear, slip...: not modelled - take the LUT's peak
                _ => l.iter().fold(0.0f32, |a, p| a.max(p.1)),
            }).sum::<f32>().max(0.0)
        };
        let mut b = target * spool * throttle;
        if self.wastegate > 0.0 {
            b = b.min(self.cap());
        }
        b.max(0.0)
    }
}

fn lut(l: &[(f32, f32)], x: f32) -> f32 {
    match l.len() {
        0 => 0.0,
        1 => l[0].1,
        _ => {
            if x <= l[0].0 {
                return l[0].1;
            }
            for w in l.windows(2) {
                if x <= w[1].0 {
                    let t = (x - w[0].0) / (w[1].0 - w[0].0).max(1e-6);
                    return w[0].1 + (w[1].1 - w[0].1) * t;
                }
            }
            l[l.len() - 1].1
        }
    }
}

/// A `.curve` file: CurveData {1 values {1 x, 10 y}} (the y lands in field
/// 10 of the point, not 2).
pub fn read_curve(d: &[u8]) -> Vec<(f32, f32)> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        if let (1, Some((a, b))) = (f, v.range()) {
            let (mut x, mut y, mut y2) = (0.0f32, None, None);
            fields(d, a, b, |g, w| match g {
                1 => x = w.f32(),
                10 => y = Some(w.f32()),
                2 => y2 = Some(w.f32()),
                _ => {}
            });
            out.push((x, y.or(y2).unwrap_or(0.0)));
        }
    });
    out.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    out
}

fn read_curve_path(vfs: &mut Vfs, path: &str) -> Vec<(f32, f32)> {
    match vfs.find(path, None) {
        Some(k) => read_curve(&vfs.read(&k)),
        None => Vec::new(),
    }
}

/// BoxColliderData {1 center, 2 size, 3 pitch_rotation_deg}: a box on the
/// chassis body, its centre from the body's centre of mass (m, x right /
/// y up / z ahead), turned about the car's X by the pitch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoxCollider {
    pub center: Vec3,
    pub size: Vec3,
    /// rad (the game: deg x 0.017453, FUN_142407880)
    pub pitch: f32,
}

impl BoxCollider {
    pub fn read(d: &[u8], s: usize, e: usize) -> BoxCollider {
        let mut b = BoxCollider::default();
        fields(d, s, e, |f, v| match (f, v.range()) {
            (1, Some((x, y))) => b.center = v3(d, x, y),
            (2, Some((x, y))) => b.size = v3(d, x, y),
            (3, None) => b.pitch = v.f32() * 0.017453,
            _ => {}
        });
        b
    }
}

fn read_lock_ctrls(p: &mut Physics, d: &[u8], s: usize, e: usize) {
    fields(d, s, e, |f, v| match (f, v.range()) {
        (8 | 7 | 5, Some((a, b))) => {
            let c = crate::evophys::DynCtrl::read(d, a, b);
            if !c.is_empty() {
                p.lock_ctrl[match f { 8 => 0, 7 => 1, _ => 2 }] = Some(c);
            }
        }
        (101, None) => p.lock_max_between = v.f32() != 0.0,
        _ => {}
    });
    if let Some(t) = crate::evophys::Torsion::read(d, s, e) {
        p.torsion = Some(t);
    }
}

fn read_turbo(d: &[u8], s: usize, e: usize) -> Turbo {
    let mut t = Turbo { max_boost: 0.0, wastegate: 0.0, rpm_ref: 0.0, gamma_rpm: 1.0, ctrl: Vec::new(), dyn_ctrl: Default::default(), wg_ctrl: Default::default(), adjustable: false, level: 1.0,
                        lag_up: 0.0, lag_dn: 0.0, k_plenum: 0.0, gamma_gas: 0.0, gamma_rpm_raw: 0.0 };
    fields(d, s, e, |f, v| match f {
        1 => t.max_boost = v.f32(),
        2 => t.lag_up = v.f32(),
        3 => t.lag_dn = v.f32(),
        6 => t.gamma_gas = v.f32(),
        15 => t.k_plenum = v.f32(),
        4 => t.rpm_ref = v.f32(),
        5 => { t.gamma_rpm = v.f32(); t.gamma_rpm_raw = t.gamma_rpm }
        7 => t.wastegate = v.f32(),
        8 => t.adjustable = v.f32() != 0.0,
        _ => {}
    });
    t
}

/// GearBoxData's shifting side (what the box does around a change).
#[derive(Clone, Debug, Default)]
pub struct Gearbox {
    /// f4 / f5 gear_up_time / gear_dn_time, s
    pub up_time: f32,
    pub dn_time: f32,
    /// f6 auto_cut_off_time (s) and f18 gas_cut_off_level (0..1)
    pub cut_time: f32,
    pub gas_cut: f32,
    /// f19 has_dual_clutch, f7 is_shifter_supported (H-pattern)
    pub dual_clutch: bool,
    pub shifter: bool,
    /// f11 gearbox_inertia
    pub inertia: f32,
    /// f8 DownshiftProtectionData {1 isActive, 3 overrev rpm, 4 lockN}
    pub protect: bool,
    pub protect_overrev: f32,
    /// f12 AutoBlipData {1 profile, 2 isElectronic}: the throttle profile
    /// (s -> gas) a downshift plays (FUN_1423fd2c0), and whether the box
    /// blips by itself; otherwise only with the player's auto-blip assist
    pub autoblip: bool,
    pub blip_electronic: bool,
    pub blip_path: String,
    pub blip: Vec<(f32, f32)>,
    /// f8 lockN: no neutral from 1st above 2 km/h; whether f8 is present
    /// (without it a non-H box still protects, at 0 rpm over the limiter)
    pub lock_n: bool,
    pub protect_msg: bool,
    /// f9 valid_shift_rpm_window (0 = 500) and f10 controls_window_gain:
    /// an H gate refuses a gear while clutch x rpm gap x (1 + (gas - 1) x
    /// gain) is at or above the window (FUN_1422e5c90)
    pub shift_window: f32,
    pub window_gain: f32,
    /// f20 damageRpmWindow: each step a gear grinds, the window shrinks by
    /// it x 0.003 x the session's damage rate (FUN_1422e5c90)
    pub damage_window: f32,
    /// f13 AutoShifterData present (the auto-gear assist's own table)
    pub autoshifter: bool,
    /// AutoShifterData {1 up (rpm), 3 slipThreshold, 4 gasCutoffTime (s), 5
    /// down_rpm_threshold (rpm; under 10 = 15 % of up)} as the auto-gear's
    /// init takes them (Sept 0x142405410 from 0x142405490, Dec 0x142696e80).
    /// Every stock car also carries a field 2 (3000..14500) the game's
    /// parser does not know (fn 0x1421a24d0 reads 1, 3, 4, 5 only).
    pub as_up: f32,
    pub as_slip: f32,
    pub as_gas_cut: f32,
    pub as_margin: f32,
}

/// ClutchData {1 clutch_inertia, 2 clutch_max_torque, 3 autoclutch, 40
/// clutch_curve}. The drivetrain (fn 0x1420e58a0 / 0x1420e9cc0 /
/// 0x1420e4570) uses it as: engagement e = curve(clutch x 100) / 100
/// (default x^(1.3 + 0.7 cos(pi x)), clutch 1 = pedal up); slipping while
/// e < 1 or the two sides differ by >= 10 %; slip torque = -dw / (|dw| +
/// 4) x max_torque x e.
#[derive(Clone, Debug, Default)]
pub struct Clutch {
    pub inertia: f32,
    pub max_torque: f32,
    pub curve: Vec<(f32, f32)>,
    /// AutoClutchData {1 upshiftProfile, 2 downShiftProfile, 3 forcedOn,
    /// 4 min_rpms, 5 max_rpms, 6 useOnChanges}
    pub auto_forced: bool,
    pub auto_min_rpm: f32,
    pub auto_max_rpm: f32,
    /// the revs it opens under in 2nd and up; None (EVO's cars): auto_min_rpm
    pub auto_hold_rpm: Option<f32>,
    pub auto_on_changes: bool,
    /// the clutch through a gear change, (seconds, 1 engaged .. 0 open);
    /// empty = the auto-clutch leaves the clutch alone for that direction
    pub up_profile: Vec<(f32, f32)>,
    pub down_profile: Vec<(f32, f32)>,
}

/// The player's EVO driving assists that touch the box (CarAssistsValues as
/// RealtimePhysicsEngineController::onCarAssistsChangedCommand applies them:
/// f7 auto_gear -> car+0x7990, f8 auto_blip -> +0x78e8, f10 auto_clutch ->
/// +0x7565 and f11 auto_clutch_on_start -> +0x7564, the last two on H-gate
/// cars only, on start also on any car not forcedOn). Read from the preset
/// the game has applied, Saved Games/ACE/AssistSettings/current.assistpresetsave
/// {1 RacingSettingsAssistPreset: 1 automatic_gearbox, 2 automatic_clutch,
/// 7 automatic_clutch_on_start, 8 automatic_blip}, else the CUSTOM preset.
/// RacingSetting OFF 0 / ON 1 / FREE 2; the game tests > 0.
/// EVOVIEW_AUTO_SHIFT / EVOVIEW_AUTO_BLIP = 0 / 1 and EVOVIEW_AUTO_CLUTCH =
/// 0 / 1 (both) / start override.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Assists {
    pub gear: bool,
    pub blip: bool,
    pub clutch_changes: bool,
    pub clutch_start: bool,
}

impl Assists {
    pub fn read() -> Assists {
        let mut a = Assists::default();
        if let Some(home) = crate::envc::var_os("USERPROFILE") {
            let dir = std::path::Path::new(&home).join("Saved Games").join("ACE").join("AssistSettings");
            let preset = |d: &[u8], s: usize, e: usize, a: &mut Assists| fields(d, s, e, |f, v| match (f, v) {
                (1, Val::Varint(x)) => a.gear = x > 0,
                (2, Val::Varint(x)) => a.clutch_changes = x > 0,
                (7, Val::Varint(x)) => a.clutch_start = x > 0,
                (8, Val::Varint(x)) => a.blip = x > 0,
                _ => {}
            });
            if let Ok(d) = std::fs::read(dir.join("current.assistpresetsave")) {
                fields(&d, 0, d.len(), |f, v| {
                    if let (1, Some((s, e))) = (f, v.range()) {
                        preset(&d, s, e, &mut a);
                    }
                });
            } else if let Ok(d) = std::fs::read(dir.join("AssistPresetListType_CUSTOM.racingsettingsassistpreset")) {
                preset(&d, 0, d.len(), &mut a);
            }
        }
        let on = |k: &str| crate::envc::var(k).ok().map(|v| v != "0");
        if let Some(x) = on("EVOVIEW_AUTO_SHIFT") {
            a.gear = x;
        }
        if let Some(x) = on("EVOVIEW_AUTO_BLIP") {
            a.blip = x;
        }
        match crate::envc::var("EVOVIEW_AUTO_CLUTCH").as_deref() {
            Ok("0") => (a.clutch_changes, a.clutch_start) = (false, false),
            Ok("1") => (a.clutch_changes, a.clutch_start) = (true, true),
            Ok("start") => (a.clutch_changes, a.clutch_start) = (false, true),
            _ => {}
        }
        a
    }
}

/// Wet weather at load: drive on the car's wet setup and wet tyres.
/// EVOVIEW_TYRES=wet / dry decides; otherwise rain (EVOVIEW_RAIN) of 0.3 or
/// more. (The rain key F5 changes the sky, not the car already loaded.)
pub fn wants_wet() -> bool {
    match crate::envc::var("EVOVIEW_TYRES").as_deref() {
        Ok("wet") => return true,
        Ok("dry") => return false,
        _ => {}
    }
    crate::envc::var("EVOVIEW_RAIN").ok().and_then(|v| v.parse::<f32>().ok()).is_some_and(|r| r >= 0.3)
}

/// The setup the car loads with: in the wet CarData f191 wet_setup (else a
/// .carsetup named wet), dry f19 stock_setup (else the first dry one).
fn chosen_setup(vfs: &mut Vfs, cd: &[u8]) -> Option<String> {
    let wet = wants_wet();
    let mut named = String::new();
    fields(cd, 0, cd.len(), |f, v| {
        if let (19, Some(r)) = (f, v.range()) {
            if !wet {
                named = text(cd, r);
            }
        }
        if let (191, Some(r)) = (f, v.range()) {
            if wet {
                named = text(cd, r);
            }
        }
    });
    let mut keys = vfs.list_rec("data", "carsetup");
    // a car without a wet setup runs its dry one in the rain
    keys.sort_by_key(|k| k.contains("wet") != wet);
    let found = (!named.is_empty()).then(|| vfs.find(&named, None)).flatten();
    found.or_else(|| {
        let stock = if wet { chosen_setup_dry(cd) } else { None };
        stock.and_then(|s| vfs.find(&s, None)).or_else(|| keys.first().cloned())
    })
}

/// CarData f19 stock_setup.
fn chosen_setup_dry(cd: &[u8]) -> Option<String> {
    let mut named = None;
    fields(cd, 0, cd.len(), |f, v| {
        if let (19, Some(r)) = (f, v.range()) {
            named = Some(text(cd, r)).filter(|s| !s.is_empty());
        }
    });
    named
}

/// The tyres a setup fits: its alignments' f7 compound indexes the car's
/// .compatibletyres physic compounds (f2: {1 compound enum, 2 front .tyre,
/// 3 rear .tyre}); the M4 GT3's 0 is slicks, 1 wets.
///
/// The game (setup apply FUN_142231810, Sept build) calls each tyre's
/// setCompound((int) alignment.compound) (FUN_142370760), which indexes the
/// tyre's compound list, loaded by FUN_14236f340 from the CarData message's
/// frontTyreCompounds / rearTyreCompounds (repeated f10 / f11, at +0x38 /
/// +0x50). That list is the fitted rim's .compatibletyres at run time, not
/// the shipped .car's own f10 / f11 (the M4 GT3's .car lists the slick
/// alone, yet its wet setup's compound 1 is the wet). proto3 drops a 0, so
/// a stock setup without f7 fits list entry 0: HYPERCAR on the R8 V10 and
/// the 992 GT3 RS (their .car lists ROAD), SUPERCAR on the MX-5 NA (ECO).
/// EVOVIEW_COMPOUND0=cardata: compound 0 = the .car's own f10 / f11 (old).
///
/// Which .compatibletyres: the fitted rim's own (CompatibleRimData f7
/// compatible_tyre_compounds, a package path; the rim is the mech preset's
/// f5 or the final state's wheel set, load::fitted_compatible_rim - the
/// same rim the renderer fits). That list need not be the first in the
/// car's presets folder, nor in it at all: the RS6's rim names its 22"
/// list (the folder sorts the 21" first; 2 mm of radius), the GR86's its
/// 18" (17" first), the Dallara Stradale's its 18" (17" first), the X-Bow
/// GT2's the MC20 GT2's (325/660 slicks; its own list fits 285/645), the
/// 991 GT2 RS Clubsport's the 935's (285/645; its own 305/660), the Golf R
/// Mk8's the Golf GTI Mk8's (it has none). The radius is the list entry's
/// TyresData radius as it is (tyre+0x3c, copied by setCompound
/// FUN_142622250 from the compound record the loader FUN_14261b140 fills;
/// FUN_142620580 adds only the speed raise and the blown-tyre lerp).
/// A compound index past the list's end: setCompound refuses it ("warning
/// tyre compound requested : {}  of : {}") and the tyre keeps entry 0.
/// EVOVIEW_TYRE_LIST_OWN=1: the old pick - the first list in the car's own
/// presets folder that has an entry at the index, else the .car's f10 / f11.
fn setup_tyres(vfs: &mut Vfs, setup: &[u8]) -> Option<[String; 2]> {
    let mut idx = 0usize;
    fields(setup, 0, setup.len(), |f, v| {
        if let (4, Some((a, b))) = (f, v.range()) {
            if let Some(c) = f32_of(setup, a, b, 7) {
                idx = idx.max(c.max(0.0) as usize);
            }
        }
    });
    if idx == 0 && crate::envc::var("EVOVIEW_COMPOUND0").is_ok_and(|v| v == "cardata") {
        return None;
    }
    if let Some(list) = rim_tyre_list(vfs) {
        let ok = |t: &&[String; 2]| !t[0].is_empty() && !t[1].is_empty();
        return list.get(idx).filter(ok).or_else(|| list.first().filter(ok)).cloned();
    }
    for k in vfs.list("presets", "compatibletyres") {
        let d = vfs.read(&k);
        let list: Vec<[String; 2]> = compound_list(&d).into_iter().map(|(_, t)| t).collect();
        if let Some(t) = list.get(idx).filter(|t| !t[0].is_empty() && !t[1].is_empty()) {
            return Some(t.clone());
        }
    }
    None
}

/// CompatibleTyresData f2 physic_compounds: {1 compound, 2 front .tyre, 3
/// rear .tyre} in order.
fn compound_list(d: &[u8]) -> Vec<(u32, [String; 2])> {
    let mut out = Vec::new();
    fields(d, 0, d.len(), |f, v| {
        let (2, Some((a, b))) = (f, v.range()) else { return };
        let (mut kind, mut t) = (0u32, [String::new(), String::new()]);
        fields(d, a, b, |g, w| match (g, w) {
            (1, Val::Varint(x)) => kind = x as u32,
            (2, Val::Bytes(x, y)) => t[0] = text(d, (x, y)),
            (3, Val::Bytes(x, y)) => t[1] = text(d, (x, y)),
            _ => {}
        });
        out.push((kind, t));
    });
    out
}

/// The fitted rim's .compatibletyres (vfs key), None with
/// EVOVIEW_TYRE_LIST_OWN=1 or when the car has no rim chain.
pub(crate) fn rim_tyre_list_key(vfs: &mut Vfs) -> Option<String> {
    if crate::envc::var_os("EVOVIEW_TYRE_LIST_OWN").is_some() {
        return None;
    }
    let (_, crim) = crate::load::fitted_compatible_rim(vfs)?;
    let cd = vfs.read(&crim);
    let mut path = None;
    fields(&cd, 0, cd.len(), |f, v| {
        if let (7, Some(r)) = (f, v.range()) {
            path.get_or_insert_with(|| text(&cd, r));
        }
    });
    vfs.find(&path?, None)
}

/// The fitted rim's compound list (setup_tyres), front / rear .tyre paths.
fn rim_tyre_list(vfs: &mut Vfs) -> Option<Vec<[String; 2]>> {
    let k = rim_tyre_list_key(vfs)?;
    let d = vfs.read(&k);
    let list: Vec<[String; 2]> = compound_list(&d).into_iter().map(|(_, t)| t).collect();
    (!list.is_empty()).then_some(list)
}

/// CarSetupData (CarSetup.proto, embedded in the exe): what a .carsetup
/// holds - the car's own in data/setup and the player's in Saved
/// Games/ACE/Car Setups/<car screen name>/<track>/<name>.carsetup (the same
/// message). proto3 drops zeros: a field the file lacks reads 0 in the game.
/// Scalar groups are indexed by field number.
#[derive(Clone, Debug, Default)]
pub struct Setup {
    /// f1 mechanical_balance: 1 arbs [F, R] N/m, 2 steer_ratio, 3 brakes
    /// {1 front_bias %, 2 torque_multiplier %, 3 brake_ducts[]}
    pub arbs: Vec<f32>,
    pub steer_ratio: Option<f32>,
    pub brakes: [Option<f32>; 3],
    pub ducts: Vec<f32>,
    /// 4 differential: 1 power, 2 coast, 3 preload, 4 friction_faces,
    /// 5 power_ramp_deg, 6 coast_ramp_deg
    pub diff: [Option<f32>; 7],
    /// f2 suspensions x4 FL FR RL RR: 1 wheel_rate, 4 helper_rate, 5
    /// helper_range; bump_stop_up / _down {1 range, 2 rate}
    pub susp: Vec<[Option<f32>; 6]>,
    pub stops: Vec<[[Option<f32>; 3]; 2]>,
    /// f3 dampers x4: 1 slow_bump, 2 fast_bump, 3 slow_rebound, 4 fast_rebound
    pub damp: Vec<[Option<f32>; 5]>,
    /// f4 alignments x4: 1 pressure psi, 2 camber, 3 toe, 4 caster, 5
    /// static_camber, 6 toe_out_linear, 7 compound
    pub align: Vec<[Option<f32>; 8]>,
    /// f5 electronics: 1 tc1, 2 tc2, 3 abs, 4 engine_map, 5 telemetry laps,
    /// 6 esc, 7 turbo_boost_lv, 8-10 ers, 11 ebb
    pub elec: Option<[Option<f32>; 12]>,
    /// f6 aero: 1 collar_positions_mm x4, 2/3 front/rear target height mm,
    /// 4/5 front/rear wing angle
    pub collar_mm: Vec<f32>,
    pub aero: [Option<f32>; 6],
    /// f7 fuel_strategy {1 fuel litres}
    pub fuel: Option<f32>,
    /// f9 final_state_name: <car id>_preset_<mech>_preset_<visual>; since the Dec 2026 update final_state_path content\cars\<car>\presets\<preset>
    pub final_state: String,
    pub version: Option<u64>,
    /// CarSetupData f13 performance_mode (the car's PerformanceModeData)
    pub perf_mode: Option<u64>,
}

fn scalars<const N: usize>(d: &[u8], a: usize, b: usize) -> [Option<f32>; N] {
    let mut o = [None; N];
    fields(d, a, b, |f, v| {
        if let (true, Val::F32(x)) = ((f as usize) < N, v) {
            o[f as usize] = Some(x);
        }
    });
    o
}

/// A repeated float: packed, or one field per value.
fn floats(d: &[u8], a: usize, b: usize, want: u32) -> Vec<f32> {
    let mut out = Vec::new();
    fields(d, a, b, |f, v| match (f == want, v) {
        (true, Val::Bytes(x, y)) => out.extend(d[x..y].chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))),
        (true, Val::F32(x)) => out.push(x),
        _ => {}
    });
    out
}

/// Whether `d` is one protobuf message end to end (the field walk stops
/// quietly at junk; this says whether it got to the end).
fn proto_ok(d: &[u8]) -> bool {
    let mut i = 0usize;
    let vint = |i: &mut usize| -> Option<u64> {
        let (mut r, mut sh) = (0u64, 0u32);
        loop {
            let b = *d.get(*i)?;
            *i += 1;
            r |= ((b & 0x7f) as u64) << sh;
            if b < 0x80 {
                return Some(r);
            }
            sh += 7;
            if sh > 63 {
                return None;
            }
        }
    };
    while i < d.len() {
        let Some(k) = vint(&mut i) else { return false };
        if k >> 3 == 0 {
            return false;
        }
        match k & 7 {
            0 => {
                if vint(&mut i).is_none() {
                    return false;
                }
            }
            1 => i += 8,
            2 => match vint(&mut i) {
                Some(n) => i += n as usize,
                None => return false,
            },
            5 => i += 4,
            _ => return false,
        }
    }
    i == d.len()
}

impl Setup {
    pub fn parse(d: &[u8]) -> Setup {
        let mut s = Setup::default();
        fields(d, 0, d.len(), |f, v| match (f, v) {
            (1, Val::Bytes(a, b)) => {
                s.arbs = floats(d, a, b, 1);
                fields(d, a, b, |g, w| match (g, w) {
                    (2, Val::F32(x)) => s.steer_ratio = Some(x),
                    (3, Val::Bytes(x, y)) => {
                        s.brakes = scalars(d, x, y);
                        s.ducts = floats(d, x, y, 3);
                    }
                    (4, Val::Bytes(x, y)) => s.diff = scalars(d, x, y),
                    _ => {}
                });
            }
            (2, Val::Bytes(a, b)) => {
                s.susp.push(scalars(d, a, b));
                let st = |n| sub(d, a, b, n).map_or([None; 3], |(x, y)| scalars(d, x, y));
                s.stops.push([st(2), st(3)]);
            }
            (3, Val::Bytes(a, b)) => s.damp.push(scalars(d, a, b)),
            (4, Val::Bytes(a, b)) => s.align.push(scalars(d, a, b)),
            (5, Val::Bytes(a, b)) => s.elec = Some(scalars(d, a, b)),
            (6, Val::Bytes(a, b)) => {
                s.collar_mm = floats(d, a, b, 1);
                s.aero = scalars(d, a, b);
            }
            (7, Val::Bytes(a, b)) => s.fuel = f32_of(d, a, b, 1),
            (9, Val::Bytes(a, b)) => s.final_state = text(d, (a, b)),
            (10, Val::Varint(x)) => s.version = Some(x),
            (13, Val::Varint(x)) => s.perf_mode = Some(x),
            _ => {}
        });
        s
    }

    /// The car id the setup was saved for, "" when the file does not say.
    /// Before the Dec 2026 update the field was final_state_name
    /// ("<car>_preset_..."); since then it is final_state_path
    /// ("content\cars\<car>\presets\<preset>").
    pub fn car(&self) -> &str {
        let fs = self.final_state.as_str();
        let low = fs.to_ascii_lowercase().replace('\\', "/");
        if let Some(i) = low.find("content/cars/") {
            let rest = &fs[i + "content/cars/".len()..];
            return rest.split(['/', '\\']).next().unwrap_or("");
        }
        fs.split("_preset_").next().unwrap_or("")
    }

    /// A player's setup is the game's whole in-memory setup written out, so
    /// a field it lacks is a zero the player chose - wherever the car's own
    /// setup sets that field (toe taken to 0, TC off, a wing at 0 deg).
    /// Fields the stock setup never sets stay absent: the car does not
    /// adjust them.
    fn zero_fill(&mut self, stock: &Setup) {
        fn fill<const N: usize>(u: &mut [Option<f32>; N], s: &[Option<f32>; N]) {
            for i in 0..N {
                if u[i].is_none() && s[i].is_some() {
                    u[i] = Some(0.0);
                }
            }
        }
        fill(&mut self.brakes, &stock.brakes);
        fill(&mut self.diff, &stock.diff);
        fill(&mut self.aero, &stock.aero);
        for (u, s) in self.susp.iter_mut().zip(&stock.susp) {
            fill(u, s);
        }
        for (u, s) in self.damp.iter_mut().zip(&stock.damp) {
            fill(u, s);
        }
        for (u, s) in self.align.iter_mut().zip(&stock.align) {
            fill(u, s);
        }
        if let (Some(u), Some(s)) = (self.elec.as_mut(), stock.elec.as_ref()) {
            fill(u, s);
        }
        if self.fuel.is_none() && stock.fuel.is_some() {
            self.fuel = Some(0.0);
        }
    }
}

/// A LUT damper's force curve for one setup (fn 0x1423f5d90): the
/// rebound click's curve below 0 m/s, the bump click's above, each run
/// out to +-6 m/s at the setup's fast slope. Clicks are 1-based into the
/// .dampercurves list (DamperCurvesList f1; the apply step takes
/// round(click) - 1).
fn damper_lut(vfs: &mut Vfs, list: &str, bump: f32, rebound: f32, fast_bump: f32, fast_rebound: f32) -> Option<&'static [(f32, f32)]> {
    let k = vfs.find(list, None)?;
    let d = vfs.read(&k);
    let mut paths = Vec::new();
    fields(&d, 0, d.len(), |f, v| {
        if let (1, Some(r)) = (f, v.range()) {
            paths.push(text(&d, r));
        }
    });
    let curve = |vfs: &mut Vfs, click: f32| -> Vec<(f32, f32)> {
        let i = click.round() as i64 - 1;
        if i < 0 {
            return Vec::new();
        }
        paths.get(i as usize).map_or(Vec::new(), |p| read_curve_path(vfs, p))
    };
    let (b, r) = (curve(vfs, bump), curve(vfs, rebound));
    if b.is_empty() || r.is_empty() {
        return None;
    }
    let mut l = Vec::new();
    if r[0].0 < 0.0 {
        l.push((-6.0, r[0].1 - (-6.0 - r[0].0) * fast_rebound));
    }
    l.extend(r.iter().filter(|p| p.0 < 0.0 && p.0 > -6.0));
    l.push((0.0, 0.0));
    l.extend(b.iter().filter(|p| p.0 > 0.0 && p.0 < 6.0));
    if let Some(&last) = b.iter().filter(|p| p.0 > 0.0).last() {
        l.push((6.0, last.1 - (6.0 - last.0) * fast_bump));
    }
    l.dedup_by(|a, b| a.0 <= b.0);
    Some(Box::leak(l.into_boxed_slice()))
}

/// Put a setup on the car, field by field. Values outside what any car
/// could run are skipped (and noted), so a setup from another car or game
/// build cannot put NaN or a zero spring into the physics.
/// The hubs hang at the data's design points and the springs' travel counts
/// from there, as the game builds them (rigcar::RigCar::new);
/// EVOVIEW_RIG_DESIGN=0: the wheels' mesh centres as the car's rest, as
/// before.
pub fn design_ride() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| crate::envc::var("EVOVIEW_RIG_DESIGN").map_or(true, |v| v != "0"))
}

fn apply_setup(vfs: &mut Vfs, p: &mut Physics, s: &Setup) {
    let (mut skipped, mut lut_miss) = (Vec::new(), Vec::new());
    let mut ok = |v: Option<f32>, lo: f32, hi: f32, what: &str| -> Option<f32> {
        let v = v?;
        if v.is_finite() && (lo..=hi).contains(&v) {
            Some(v)
        } else {
            skipped.push(format!("setup {what} {v} outside {lo}..{hi}: kept the car's"));
            None
        }
    };
    // the setup's bars as they are, 0 too (FUN_1424747c0 writes car+0x76f0
    // / +0x7838, the bars' k, from the setup's arbs; the Caterham
    // Academy's, Purosangue's and X-Bow GT2's rear and the X-Bow GT4's two
    // are 0: no bar). EVOVIEW_SETUP_SUSP_OLD=1: a 0 keeps the car data's
    let susp_old = setup_susp_old();
    for ax in 0..2 {
        if let Some(v) = ok(s.arbs.get(ax).copied().filter(|v| *v > 0.0 || (!susp_old && *v == 0.0)), 0.0, 2e6, "arb") {
            p.coil[ax].arb = v;
        }
    }
    // the sign is the rack side (CarData controls f3): keep the car's
    if let Some(v) = ok(s.steer_ratio.map(f32::abs).filter(|v| *v > 1.0), 4.0, 30.0, "steer ratio") {
        // the setup apply writes car+0x40c = the setup's ratio and car+0x408
        // = |it| x car+0x410 (the car data's lock / |ratio|): the steering
        // wheel's lock follows the ratio and the road wheels' lock stays
        // the car data's (car step: steer = car+0x408 x input / car+0x40c).
        // EVOVIEW_STEER_LOCK_OLD=1: the wheel's lock stays (the road
        // wheels' lock moved with the ratio)
        if !steer_lock_old() && p.steer_ratio.abs() > 1.0 {
            p.steer_lock_deg *= v / p.steer_ratio.abs();
        }
        p.steer_ratio = v * if p.steer_ratio < 0.0 { -1.0 } else { 1.0 };
    }
    // (a fraction, as some car data stores it, read as %)
    if let Some(v) = ok(s.brakes[1].filter(|v| *v > 0.0).map(|v| if v <= 1.0 { v * 100.0 } else { v }), 20.0, 90.0, "brake bias") {
        p.brakes.front_bias = v * 0.01;
    }
    if let Some(v) = ok(s.brakes[2].filter(|v| *v > 0.0), 10.0, 300.0, "brake torque %") {
        p.brakes.total = p.brake_base * v * 0.01;
    }
    if !s.ducts.is_empty() {
        p.brakes.ducts = s.ducts.clone();
    }
    // power / coast are fractions as the data's are 0..1; a percent is scaled
    let frac = |v: f32| if v > 1.0 { v * 0.01 } else { v };
    if let Some(v) = ok(s.diff[1], 0.0, 100.0, "diff power") {
        p.diff.power = frac(v);
    }
    if let Some(v) = ok(s.diff[2], 0.0, 100.0, "diff coast") {
        p.diff.coast = frac(v);
    }
    if let Some(v) = ok(s.diff[3], 0.0, 5000.0, "diff preload") {
        p.diff.preload = v;
    }
    // the ramp model (FUN_142231810 -> car+0x9d8 / 0x9dc / 0x9ec, flag
    // 0x9d4): on when both ramp angles are > 0; the setup's faces and
    // angles replace the data's
    if let (Some(pw), Some(co)) = (s.diff[5], s.diff[6]) {
        if pw > 0.0 && co > 0.0 {
            let rad = std::f32::consts::PI / 180.0;
            p.diff.ramp = true;
            p.diff.ramp_power = pw * rad;
            p.diff.ramp_coast = co * rad;
            p.diff.faces = s.diff[4].unwrap_or(0.0).trunc();
            let d = &p.diff;
            let k = |a: f32| d.faces * d.fric_mu * d.fric_r / (a.tan() * d.ramp_r).max(1e-9);
            println!("setup: ramp diff {pw:.0} / {co:.0} deg, {} faces, mu {}, radii {} / {} m: lock {:.2} / {:.2} x input + {:.0} N m",
                     d.faces, d.fric_mu, d.fric_r, d.ramp_r, k(d.ramp_power), k(d.ramp_coast), d.preload);
        }
    }
    let lut_on = crate::envc::var("EVOVIEW_DAMPER_LUT").map_or(true, |v| v != "0");
    let static_camber = crate::envc::var("EVOVIEW_SETUP_CAMBER").is_ok_and(|v| v == "static");
    let collars = crate::envc::var("EVOVIEW_SETUP_COLLAR").map_or(true, |v| v != "0");
    // per axle from its left wheel: FL (0) and RL (2)
    for (ax, i) in [(0usize, 0usize), (1, 2)] {
        if let Some(u) = s.susp.get(i) {
            let c = &mut p.coilover[ax];
            if let Some(k) = ok(u[1].filter(|k| *k > 0.0), 5000.0, 1.5e6, "spring") {
                c.k = k;
            }
            // the helper as the file has it, a field it leaves out 0 (the
            // setup apply FUN_1424747c0 writes susp+0x248 / +0x250 from
            // helper_rate / helper_range unconditionally; EVOVIEW_SETUP_SUSP_OLD=1:
            // a missing one keeps the car data's)
            let asis = |v: Option<f32>| if susp_old { v } else { Some(v.unwrap_or(0.0)) };
            if let Some(h) = ok(asis(u[4]), 0.0, 1e6, "helper rate") {
                c.helper_k = h;
            }
            if let Some(h) = ok(asis(u[5]), 0.0, 0.5, "helper range") {
                c.helper_range = h;
            }
            // the bump stops: the game takes the setup's range for both
            // (susp+0x1d8 = up range, susp+0x208 = -down range) and its rate
            // as the stop's force (FUN_1423f7d40: stop+0x20), keeping the
            // car data's reference and gamma (FUN_142231810); a field the
            // file leaves out is 0 (EVOVIEW_RIDE_OLD=1: the car data's stops)
            // EVOVIEW_SETUP_BUMPSTOPS=0: the car data's stops alone (A/B switch)
            let setup_stops = crate::envc::var("EVOVIEW_SETUP_BUMPSTOPS").map_or(true, |v| v != "0");
            if let (Some(st), false, true) = (s.stops.get(i), ride_old(), setup_stops) {
                for (j, stop) in [&mut c.stop_up, &mut c.stop_down].into_iter().enumerate() {
                    stop.range = st[j][1].unwrap_or(0.0);
                    stop.force = st[j][2].unwrap_or(0.0);
                }
            }
        }
        if let Some(u) = s.damp.get(i) {
            // the four values as the file has them, a missing one 0 (the
            // setup apply FUN_1424747c0 writes damper [0] [2] [1] [3] from
            // f1..f4, or hands f2 / f4 to the LUT builder FUN_142687850 as
            // the slopes past the curve's ends: 0 = flat; the i30 N's and
            // Caterham Academy's setups have none). EVOVIEW_SETUP_SUSP_OLD=1:
            // a missing or 0 one keeps the car data's
            let asis = |v: Option<f32>| if susp_old { v.filter(|v| *v > 0.0) } else { Some(v.unwrap_or(0.0)) };
            let fb = ok(asis(u[2]), 0.0, 2e5, "fast bump");
            let fr = ok(asis(u[4]), 0.0, 2e5, "fast rebound");
            match p.damper_lut[ax].clone() {
                // a LUT car: the slow values are clicks into the curve list
                Some(list) => {
                    let dm = p.coilover[ax].damper;
                    let (fb, fr) = (fb.unwrap_or(dm.fast_bump), fr.unwrap_or(dm.fast_rebound));
                    if let (true, Some(b), Some(r)) = (lut_on, u[1], u[3]) {
                        match damper_lut(vfs, &list, b, r, fb, fr) {
                            Some(l) => p.coilover[ax].damper.lut = Some(l),
                            None => lut_miss.push(format!("setup damper clicks {b} / {r}: not in {list}")),
                        }
                    }
                    let dm = &mut p.coilover[ax].damper;
                    (dm.fast_bump, dm.fast_rebound) = (fb, fr);
                }
                None => {
                    let dm = &mut p.coilover[ax].damper;
                    let g = |f: usize| asis(u[f]).filter(|v| v.is_finite());
                    if let Some(v) = g(1) {
                        dm.slow_bump = v;
                    }
                    if let Some(v) = fb {
                        dm.fast_bump = v;
                    }
                    if let Some(v) = g(3) {
                        dm.slow_rebound = v;
                    }
                    if let Some(v) = fr {
                        dm.fast_rebound = v;
                    }
                }
            }
        }
        if let Some(u) = s.align.get(i) {
            // camber: the setup's camber (f2) is the wheel's at ride height;
            // static_camber (f5) is what the game puts into the hub so its
            // linkage ends there (the 296 rear: -2.5 from -6.1). evoview has
            // no hard-point camber at rest, so it takes f2 itself
            // (EVOVIEW_SETUP_CAMBER=static: f5, as before)
            let cam = if static_camber { u[5].or(u[2]) } else { u[2].or(u[5]) };
            let cam = ok(cam, -12.0, 6.0, "camber").unwrap_or(p.geo[ax].static_camber);
            // toe: the angle (f3); the game drives toe_out_linear (f6), the
            // tie-rod offset that gives it
            let toe = ok(Some(u[3].unwrap_or(0.0)), -5.0, 5.0, "toe").unwrap_or(0.0);
            p.align[ax] = Some((cam, toe));
            if let Some(c) = ok(u[5], -12.0, 6.0, "static camber") {
                p.align_design[ax] = Some((c, ok(u[6], -0.05, 0.05, "toe out linear").unwrap_or(p.geo[ax].toe_out_linear)));
            }
            if let Some(v) = ok(u[1], 5.0, 60.0, "tyre pressure") {
                p.pressure[ax] = Some(v);
            }
            // caster (f4, m): the front's top point z (`read_geometry_cast`;
            // FUN_1424747c0 reads the field, so one the file leaves out is
            // 0). The rear's is not touched.
            if ax == 0 && setup_caster_on() {
                if let (Some(z), Some(raw)) = (ok(Some(u[4].unwrap_or(0.0)), -0.5, 0.5, "caster"), p.geo_raw[0].clone()) {
                    let g = read_geometry_cast(&raw, 0, raw.len(), Some(z));
                    if g.kind == p.geo[0].kind {
                        p.geo[0] = g;
                    }
                }
            }
        }
        // the game: coilover collar = collar_positions_mm / 1000, the collar
        // its ride-height solve picked for the target heights
        // (EVOVIEW_SETUP_COLLAR=0: the car data's)
        if collars {
            if let Some(v) = ok(s.collar_mm.get(i).copied(), -200.0, 400.0, "collar mm") {
                p.coilover[ax].collar = v / 1000.0;
            }
        }
        if let Some(v) = ok(s.aero[2 + ax], 5.0, 400.0, "ride height mm") {
            p.ride_h[ax] = Some(v / 1000.0);
        }
        // (converted AC1 cars set theirs up to 90: the GT3 RS's 50)
        if let Some(v) = ok(s.aero[4 + ax], -90.0, 90.0, "wing angle") {
            p.wing[ax] = Some(v);
        }
    }
    // static_camber / toe_out_linear wheel by wheel, as the game's setup
    // apply writes them (setup order FL FR RL RR -> corners FR FL RR RL)
    if align_per_wheel_on() {
        for k in 0..4 {
            let i = [1usize, 0, 3, 2][k];
            let ax = k / 2;
            p.align_wheel[k] = s.align.get(i).and_then(|u| {
                let c = ok(u[5], -12.0, 6.0, "static camber")?;
                Some((c, ok(u[6], -0.05, 0.05, "toe out linear").unwrap_or(p.geo[ax].toe_out_linear)))
            });
        }
    }
    // The heave springs take entries 4 / 5 of the setup's suspensions and
    // dampers when the setup has six (FUN_142231810, Dec at 0x14247530a):
    // the bump stops' ranges and rates, wheel_rate as the spring,
    // helper_rate / helper_range, the dampers as the wheels'; the collar
    // becomes the left wheel's (and every step the mean of the two wheels'
    // collars - rigcar.rs).
    for ax in 0..2 {
        let Some(h) = p.heave[ax].as_mut() else { continue };
        let i = 4 + ax;
        if let Some(u) = s.susp.get(i).filter(|_| s.susp.len() == 6) {
            if let Some(k) = ok(u[1].filter(|k| *k > 0.0), 1000.0, 3e6, "heave spring") {
                h.k = k;
            }
            if let Some(v) = ok(u[4], 0.0, 1e6, "heave helper rate") {
                h.helper_k = v;
            }
            if let Some(v) = ok(u[5], 0.0, 0.5, "heave helper range") {
                h.helper_range = v;
            }
            if let Some(st) = s.stops.get(i) {
                for (j, stop) in [&mut h.stop_up, &mut h.stop_down].into_iter().enumerate() {
                    stop.range = st[j][1].unwrap_or(0.0);
                    stop.force = st[j][2].unwrap_or(0.0);
                }
            }
        }
        if let Some(u) = s.damp.get(i).filter(|_| s.damp.len() == 6) {
            let g = |f: usize| u[f].filter(|v| *v > 0.0 && v.is_finite());
            let dm = &mut h.damper;
            if let Some(v) = g(1) { dm.slow_bump = v; }
            if let Some(v) = g(2) { dm.fast_bump = v; }
            if let Some(v) = g(3) { dm.slow_rebound = v; }
            if let Some(v) = g(4) { dm.fast_rebound = v; }
        }
    }
    if let Some(mut e) = s.elec {
        // a whole record, as the game reads it (FUN_142231810 /
        // FUN_142230960 take every level as it stands: one the file leaves
        // out is 0)
        for k in [1, 3, 4, 6] {
            e[k] = e[k].or(Some(0.0));
        }
        if let (Some(l), Some(abs)) = (ok(e[3], 0.0, 20.0, "ABS level"), p.abs.as_mut()) {
            abs.level = l as usize;
        }
        if let (Some(l), Some(tc)) = (ok(e[1], 0.0, 20.0, "TC level"), p.tc.as_mut()) {
            tc.level = l as usize;
            // tc2, the cut index on a hasTC2 car (FUN_142231810 /
            // FUN_142230960 pass it to fn 0x142381930 only then); an absent
            // tc2 is 0, the record being whole
            tc.tc2 = e[2].unwrap_or(0.0).max(0.0) as usize;
        }
        if let (Some(l), Some(esp)) = (ok(e[6], 0.0, 20.0, "ESC level"), p.esp.as_mut()) {
            esp.level = l as usize;
        }
        // the turbo level (FUN_142231810 -> FUN_14237cea0): turbo_boost_lv
        // / 100 on every turbo; an absent level is 0, as the record is
        // whole
        if p.turbos.iter().any(|t| t.adjustable) {
            let lv = e[7].unwrap_or(0.0) / 100.0;
            for t in p.turbos.iter_mut() {
                t.level = lv;
            }
            p.notes.push(format!("turbo level {:.2} (setup turbo_boost_lv {:?})", lv, e[7]));
        }
        // the EBB's controller (ebb, FUN_1422d3110)
        p.brakes.ebb_ix = ok(e[11].or(Some(0.0)), 0.0, 20.0, "EBB map").unwrap_or(0.0) as usize;
        // the ERS's power controller (ers_deployment_map)
        if let (Some(m), Some(ers)) = (ok(e[8], 0.0, 20.0, "ERS map"), p.ers.as_mut()) {
            ers.index = m as usize;
        }
        if let Some(m) = ok(e[4], 0.0, 20.0, "engine map") {
            if (m as usize) < p.maps.len() {
                p.map_ix = m as usize;
                let pm = p.maps[p.map_ix].power_mult;
                if pm > 0.05 && pm < 5.0 {
                    p.power_mult = pm;
                }
            }
        }
    }
    if let Some(v) = ok(s.fuel, 0.0, 300.0, "fuel") {
        p.fuel_l = v;
    }
    p.notes.extend(skipped);
    p.notes.extend(lut_miss);
}

/// CarData f30 performance_modes[ix] over the setup, as the game applies
/// the active mode (CarSetupData f13, 0 unless the setup says): its
/// electronics (a whole record: an absent level is 0), brakes, dampers and
/// diff as setup values; f13 FourWD_differentials and f4 awd_clutches
/// replace the AWD's; f6 / f5 / f7 front / centre / rear lock controllers;
/// f10 turbo_settings boost_lv.
fn apply_perf_mode(vfs: &mut Vfs, p: &mut Physics, ix: usize) {
    let cd = vfs.read(&p.source);
    let mut modes = Vec::new();
    fields(&cd, 0, cd.len(), |f, v| {
        if let (30, Some(r)) = (f, v.range()) {
            modes.push(r);
        }
    });
    let Some(&(a, b)) = modes.get(ix).or(modes.first()) else { return };
    let mut s = Setup::default();
    let mut name = String::new();
    let mut awd: Option<crate::evophys::Awd> = None;
    let mut boost = None;
    let mut damper_gain = 1.0f32;
    fields(&cd, a, b, |f, v| match (f, v) {
        (11, Val::Bytes(x, y)) => name = text(&cd, (x, y)),
        (1, Val::Bytes(x, y)) => {
            // a whole record: the levels it leaves out are 0
            let mut e: [Option<f32>; 12] = scalars(&cd, x, y);
            for k in [1, 3, 4, 6, 8] {
                e[k] = e[k].or(Some(0.0));
            }
            s.elec = Some(e);
        }
        (2, Val::Bytes(x, y)) => s.brakes = scalars(&cd, x, y),
        (3, Val::Bytes(x, y)) => s.damp.push(scalars(&cd, x, y)),
        (12, Val::Bytes(x, y)) => s.diff = scalars(&cd, x, y),
        (10, Val::Bytes(x, y)) => boost = f32_of(&cd, x, y, 10),
        (15, Val::Bytes(x, y)) => damper_gain = f32_of(&cd, x, y, 1).unwrap_or(0.0),
        _ => {}
    });
    // f15 active_damper_settings {1 gain}: the mode's multiplier on the
    // active dampers' four gains (FUN_1424736b0 -> FUN_1426a9910; a mode
    // without one keeps 1, the record's default at 0x14244d8f2)
    if let Some(ad) = p.active_dampers.as_mut() {
        ad.gain = damper_gain as f64;
    }
    // dampers per wheel as the setup's (FL FR RL RR); one entry = all four
    if s.damp.len() == 1 {
        s.damp = vec![s.damp[0]; 4];
    } else if s.damp.len() == 2 {
        s.damp = vec![s.damp[0], s.damp[0], s.damp[1], s.damp[1]];
    }
    if let Some(m) = crate::evophys::Awd::read_fields(&cd, a, b, 13, 4) {
        awd = Some(m);
    }
    apply_setup(vfs, p, &s);
    if let Some(m) = awd {
        let base = p.awd.get_or_insert_with(Default::default);
        if m.front.is_some() || m.centre.is_some() || m.rear.is_some() {
            (base.front, base.centre, base.rear, base.front_share, base.centre_ty) = (m.front, m.centre, m.rear, m.front_share, m.centre_ty);
        }
        if !m.clutches.is_empty() {
            base.clutches = m.clutches;
            for c in &mut base.clutches {
                for st in &mut c.ctrl.stages {
                    if st.input != 17 && !st.lut_path.is_empty() {
                        st.lut = read_curve_path(vfs, &st.lut_path);
                    }
                }
            }
        }
    }
    fields(&cd, a, b, |f, v| {
        if let (6 | 5 | 7, Some((x, y))) = (f, v.range()) {
            let mut c = crate::evophys::DynCtrl::read(&cd, x, y);
            for st in &mut c.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = read_curve_path(vfs, &st.lut_path);
                }
            }
            if !c.is_empty() {
                p.lock_ctrl[match f { 6 => 0, 5 => 1, _ => 2 }] = Some(c);
            }
        }
    });
    // TurboSettings boost_lv / 100 on every turbo (FUN_142230960 ->
    // FUN_14237cea0); the mode's electronics turbo_boost_lv is not read
    if let Some(lv) = boost {
        for t in p.turbos.iter_mut() {
            t.level = lv / 100.0;
        }
        p.notes.push(format!("performance mode turbo level {:.2}", lv / 100.0));
    }
    p.perf_modes = modes.len();
    p.perf_mode = ix.min(modes.len() - 1);
    p.notes.push(format!("performance mode {} of {}: {name}", p.perf_mode, modes.len()));
}

/// The car's stock setup (CarData f19 stock_setup, else the first dry
/// .carsetup; the wet one in the rain) on top of the base data, as the game
/// loads a car. The MX-5 NA's base data has a 9.5 kN/m front bar and its
/// setup 20 kN/m; springs and dampers are the setup's too.
fn apply_stock_setup(vfs: &mut Vfs, p: &mut Physics) -> Option<Setup> {
    let cd = vfs.read(&p.source);
    let k = chosen_setup(vfs, &cd)?;
    let s = Setup::parse(&vfs.read(&k));
    apply_setup(vfs, p, &s);
    p.setup_source = k;
    Some(s)
}

/// Where the game keeps the player's setups (EVOVIEW_SETUPS_DIR overrides).
pub fn setups_dir() -> Option<std::path::PathBuf> {
    if let Some(d) = crate::envc::var_os("EVOVIEW_SETUPS_DIR") {
        return Some(d.into());
    }
    let home = crate::envc::var_os("USERPROFILE")?;
    Some(std::path::Path::new(&home).join("Saved Games").join("ACE").join("Car Setups"))
}

/// Every saved setup: (path, its path under the setups folder with '/'
/// separators, the parsed setup). The game files them as <car screen
/// name>/<track>/<name>.carsetup.
pub fn saved_setups() -> Vec<(std::path::PathBuf, String, Setup)> {
    let Some(root) = setups_dir() else { return Vec::new() };
    let mut out = Vec::new();
    let mut stack = vec![root.clone()];
    while let Some(dir) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&dir) else { continue };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
            } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("carsetup")) {
                let rel = p.strip_prefix(&root).map_or(p.display().to_string(), |r| r.display().to_string()).replace('\\', "/");
                let s = std::fs::read(&p).map(|d| Setup::parse(&d)).unwrap_or_default();
                out.push((p, rel, s));
            }
        }
    }
    out.sort_by(|a, b| a.1.to_lowercase().cmp(&b.1.to_lowercase()));
    out
}

/// Whether a setup saved for `setup_car` fits `car` (a mod built on a
/// Kunos car keeps its donor's final state: ks_toyota_gr86_mod_x <-
/// ks_toyota_gr86).
fn car_fits(setup_car: &str, car: &str) -> bool {
    let (a, b) = (setup_car.to_lowercase(), car.to_lowercase());
    !a.is_empty() && (a == b || b.starts_with(&format!("{a}_")))
}

/// `--list-setups [car]`: the player's saved setups, one per line,
/// tab-separated: path, car folder (screen name), track, setup name, the car
/// id it was saved for (its final state). With a car id, only that car's.
pub fn list_setups(car: Option<&str>) {
    let Some(root) = setups_dir() else {
        eprintln!("no USERPROFILE: cannot find Saved Games/ACE/Car Setups");
        return;
    };
    let all = saved_setups();
    println!("# {} setup(s) in {}{}", all.len(), root.display(), car.map_or(String::new(), |c| format!(", showing {c}'s")));
    println!("# path\tcar folder\ttrack\tname\tsaved for");
    for (p, rel, s) in &all {
        if car.is_some_and(|c| !car_fits(s.car(), c)) {
            continue;
        }
        let parts: Vec<&str> = rel.split('/').collect();
        let (folder, track) = match parts.len() {
            n if n >= 3 => (parts[n - 3], parts[n - 2]),
            2 => (parts[0], ""),
            _ => ("", ""),
        };
        let name = p.file_stem().map_or(String::new(), |s| s.to_string_lossy().into_owned());
        println!("{}\t{folder}\t{track}\t{name}\t{}", p.display(), if s.car().is_empty() { "?" } else { s.car() });
    }
}

/// The car id a Physics was read for: its .car sits in content/cars/<id>/.
fn car_id_of(source: &str) -> Option<String> {
    let low = source.replace('\\', "/").to_lowercase();
    let rest = low.split("content/cars/").nth(1)?;
    rest.split('/').next().map(|s| s.to_string()).filter(|s| !s.is_empty())
}

/// EVOVIEW_SETUP=<file | name> (main sets it from --setup): the player's
/// setup to drive with. A name is looked up under the setups folder by its
/// tail ("lagua", "laguna seca/lagua", "ferrari 296 gt3/laguna seca/lagua").
/// Err says why it was not used (the car then runs its stock setup).
fn user_setup(car: Option<&str>, screen: &str) -> Option<Result<(String, Vec<u8>, Setup), String>> {
    let want = crate::envc::var("EVOVIEW_SETUP").ok().filter(|v| !v.trim().is_empty())?;
    let path = if std::path::Path::new(&want).is_file() {
        std::path::PathBuf::from(&want)
    } else {
        let tail = want.replace('\\', "/").to_lowercase();
        let tail = tail.trim_end_matches(".carsetup");
        let mut hits: Vec<_> = saved_setups().into_iter().filter(|(_, rel, _)| {
            let r = rel.to_lowercase();
            let r = r.trim_end_matches(".carsetup");
            r == tail || r.ends_with(&format!("/{tail}"))
        }).collect();
        if hits.len() > 1 {
            if let Some(c) = car {
                hits.retain(|h| car_fits(h.2.car(), c));
            }
        }
        match hits.len() {
            0 => return Some(Err(format!("no setup file or saved setup named {want:?} (--list-setups shows them)"))),
            1 => hits.remove(0).0,
            _ => return Some(Err(format!("{want:?} matches {} saved setups: {}", hits.len(),
                                         hits.iter().map(|h| h.1.clone()).collect::<Vec<_>>().join(", ")))),
        }
    };
    let shown = path.display().to_string();
    let d = match std::fs::read(&path) {
        Ok(d) => d,
        Err(e) => return Some(Err(format!("{shown}: {e}"))),
    };
    if d.is_empty() || !proto_ok(&d) {
        return Some(Err(format!("{shown}: not a CarSetupData protobuf")));
    }
    let s = Setup::parse(&d);
    // any protobuf walks; a setup names its car or version, or has a
    // spring / tyre pressure as a plain float (the .carsetuplimits for the
    // same fields holds messages there)
    let floats_in = s.susp.iter().any(|u| u[1].is_some()) || s.align.iter().any(|u| u[1].is_some() || u[2].is_some());
    // the stock setups in the package carry neither (34 of 124): with
    // EVOVIEW_SETUP_FORCE=1 the springs / pressures are enough
    let forced = crate::envc::var_os("EVOVIEW_SETUP_FORCE").is_some();
    if !floats_in || (s.final_state.is_empty() && s.version.is_none() && !forced) {
        return Some(Err(format!("{shown}: not a car setup (no springs / pressures, final state or version in it)")));
    }
    // the car it was saved for: the final state's id, else the folder the
    // game filed it under (the car's screen name)
    let folder = path.parent().and_then(|t| t.parent()).and_then(|c| c.file_name()).map(|c| c.to_string_lossy().to_lowercase());
    let fits = match (s.car(), car) {
        ("", _) => folder.as_deref().map_or(true, |f| screen.is_empty() || f == screen.to_lowercase()),
        (_, None) => true,
        (sc, Some(c)) => car_fits(sc, c),
    };
    if !fits && crate::envc::var_os("EVOVIEW_SETUP_FORCE").is_none() {
        return Some(Err(format!("{shown} was saved for {} ({}), not {} - EVOVIEW_SETUP_FORCE=1 applies it anyway",
                                if s.car().is_empty() { "?" } else { s.car() }, folder.unwrap_or_default(),
                                car.unwrap_or(screen))));
    }
    Some(Ok((shown, d, s)))
}

/// Every setup-driven number, for the before / after table.
fn setup_rows(p: &Physics) -> Vec<(&'static str, String)> {
    let two = |a: f32, b: f32, prec: usize| format!("{a:.prec$} / {b:.prec$}");
    let c = &p.coilover;
    let opt = |v: Option<f32>, prec: usize| v.map_or("-".to_string(), |v| format!("{v:.prec$}"));
    let dmp = |ax: usize| {
        let d = &c[ax].damper;
        format!("{:.0} / {:.0} N @ 0.05 m/s, {:.0} / {:.0} @ 0.3{}", -d.force(0.05), d.force(-0.05), -d.force(0.3), d.force(-0.3),
                if d.lut.is_some() { format!(" (LUT x{:.2})", d.lut_scale) } else { String::new() })
    };
    vec![
        ("arb F / R N/m", two(p.coil[0].arb, p.coil[1].arb, 0)),
        ("steer ratio", format!("{:.2}", p.steer_ratio.abs())),
        ("brake bias % front", format!("{:.1}", p.brakes.front_bias * 100.0)),
        ("brake torque N m", format!("{:.0}", p.brakes.total)),
        ("diff power / coast", two(p.diff.power, p.diff.coast, 3)),
        ("diff preload N m", format!("{:.0}", p.diff.preload)),
        ("spring F / R N/m", two(c[0].k, c[1].k, 0)),
        ("helper F / R N/m", two(c[0].helper_k, c[1].helper_k, 0)),
        ("collar F / R mm", two(c[0].collar * 1000.0, c[1].collar * 1000.0, 2)),
        ("damper F bump / reb", dmp(0)),
        ("damper R bump / reb", dmp(1)),
        ("damper fast F / R", format!("{:.0}-{:.0} / {:.0}-{:.0} N s/m", c[0].damper.fast_bump, c[0].damper.fast_rebound, c[1].damper.fast_bump, c[1].damper.fast_rebound)),
        ("camber F / R deg", p.align.map(|a| opt(a.map(|a| a.0), 2)).join(" / ")),
        ("toe F / R deg", p.align.map(|a| opt(a.map(|a| a.1), 2)).join(" / ")),
        ("pressure F / R psi", p.pressure.map(|v| opt(v, 1)).join(" / ")),
        ("TC level", p.tc.as_ref().map_or("-".into(), |t| t.level.to_string())),
        ("ABS level", p.abs.as_ref().map_or("-".into(), |a| a.level.to_string())),
        ("wing F / R deg", p.wing.map(|v| opt(v, 1)).join(" / ")),
        ("ride height F / R mm", p.ride_h.map(|v| opt(v.map(|v| v * 1000.0), 0)).join(" / ")),
        ("fuel L", format!("{:.1}", p.fuel_l)),
        ("mass kg (with fuel)", format!("{:.1}", p.mass_dry + p.fuel_mass())),
    ]
}

/// Whether `key` is new this process: Physics is read several times for
/// one car (rig, drive, lap sim) and the setup report prints once.
fn first_time(key: String) -> bool {
    static SEEN: std::sync::OnceLock<std::sync::Mutex<std::collections::HashSet<String>>> = std::sync::OnceLock::new();
    SEEN.get_or_init(Default::default).lock().map_or(false, |mut s| s.insert(key))
}

/// The before / after table: the changed rows (EVOVIEW_SETUP_TABLE=1: all).
fn print_setup_change(before: &[(&'static str, String)], after: &[(&'static str, String)]) {
    let all = crate::envc::var_os("EVOVIEW_SETUP_TABLE").is_some();
    let mut n = 0;
    for ((name, b), (_, a)) in before.iter().zip(after) {
        if a != b || all {
            println!("setup: {}{name:22} {b:>40}  ->  {a}", if a != b { "* " } else { "  " });
            n += (a != b) as usize;
        }
    }
    println!("setup: {n} value(s) changed from the stock setup");
}

fn read_clutch(vfs: &mut Vfs, d: &[u8], s: usize, e: usize) -> Clutch {
    let mut c = Clutch { max_torque: 450.0, auto_min_rpm: 1500.0, auto_max_rpm: 2500.0, ..Default::default() };
    let mut curve = None;
    let mut profiles: (Option<String>, Option<String>) = (None, None);
    fields(d, s, e, |f, v| match (f, v) {
        (1, Val::F32(x)) => c.inertia = x,
        (2, Val::F32(x)) if x > 0.0 => c.max_torque = x,
        (40, Val::Bytes(a, b)) => curve = Some(text(d, (a, b))),
        (3, Val::Bytes(a, b)) => fields(d, a, b, |g, w| match (g, w) {
            (1, Val::Bytes(x, y)) => profiles.0 = Some(text(d, (x, y))),
            (2, Val::Bytes(x, y)) => profiles.1 = Some(text(d, (x, y))),
            (3, Val::Varint(x)) => c.auto_forced = x != 0,
            (4, Val::F32(x)) if x > 0.0 => c.auto_min_rpm = x,
            (5, Val::F32(x)) if x > 0.0 => c.auto_max_rpm = x,
            (6, Val::Varint(x)) => c.auto_on_changes = x != 0,
            _ => {}
        }),
        _ => {}
    });
    if let Some(path) = curve.filter(|p| !p.is_empty()) {
        c.curve = read_curve_path(vfs, &path);
    }
    if let Some(path) = profiles.0.filter(|p| !p.is_empty()) {
        c.up_profile = read_curve_path(vfs, &path);
    }
    if let Some(path) = profiles.1.filter(|p| !p.is_empty()) {
        c.down_profile = read_curve_path(vfs, &path);
    }
    c
}

fn read_gearbox(d: &[u8], s: usize, e: usize, p: &mut Physics) {
    let mut fwd = Vec::new();
    let gb = &mut p.gearbox;
    fields(d, s, e, |g, w| match (g, w) {
        (4, Val::F32(x)) => gb.up_time = x,
        (5, Val::F32(x)) => gb.dn_time = x,
        (6, Val::F32(x)) => gb.cut_time = x,
        (18, Val::F32(x)) => gb.gas_cut = x,
        (19, Val::Varint(x)) => gb.dual_clutch = x != 0,
        (7, Val::Varint(x)) => gb.shifter = x != 0,
        (11, Val::F32(x)) => gb.inertia = x,
        (8, Val::Bytes(a, b)) => {
            gb.protect_msg = true;
            fields(d, a, b, |h, x| match (h, x) {
                (1, Val::Varint(v)) => gb.protect = v != 0,
                (3, Val::Varint(v)) => gb.protect_overrev = v as f32,
                (4, Val::Varint(v)) => gb.lock_n = v != 0,
                _ => {}
            })
        }
        (9, Val::F32(x)) => gb.shift_window = x,
        (20, Val::F32(x)) => gb.damage_window = x,
        (10, Val::F32(x)) => gb.window_gain = x,
        (13, Val::Bytes(a, b)) => {
            gb.autoshifter = true;
            let mut margin = 0u64;
            fields(d, a, b, |h, x| match (h, x) {
                (1, Val::Varint(v)) => gb.as_up = v as i32 as f32,
                (3, Val::F32(v)) => gb.as_slip = v,
                (4, Val::F32(v)) => gb.as_gas_cut = v,
                (5, Val::Varint(v)) => margin = v,
                _ => {}
            });
            let margin = margin as i32;
            gb.as_margin = if margin < 10 { (gb.as_up as f64 * 0.15) as i32 as f32 } else { margin as f32 };
        }
        // AutoBlipData {1 profile, 2 isElectronic}
        (12, Val::Bytes(a, b)) => fields(d, a, b, |h, x| match (h, x) {
            (1, Val::Bytes(i, j)) if j > i => {
                gb.autoblip = true;
                gb.blip_path = text(d, (i, j));
            }
            (2, Val::Varint(v)) => gb.blip_electronic = v != 0,
            _ => {}
        }),
        _ => {}
    });
    fields(d, s, e, |g, w| match (g, w) {
        (2, Val::Bytes(a, b)) => {
            let mut name = String::new();
            let mut ratio = 0.0;
            fields(d, a, b, |h, x| match (h, x) {
                (1, Val::Bytes(i, j)) => name = text(d, (i, j)),
                (2, Val::F32(r)) => ratio = r,
                _ => {}
            });
            if name == "R" || ratio < 0.0 {
                p.reverse = ratio.abs();
            } else if name != "N" && ratio > 0.0 {
                fwd.push(ratio);
            }
        }
        (3, Val::F32(x)) => p.final_drive = x,
        _ => {}
    });
    if !fwd.is_empty() {
        p.gears = fwd;
    }
}

/// EngineData: 2 powerCurve (rpm -> N m before boost), 4 maps {1 powerMult},
/// 24 turbos (inline TurboData) / 29 turbos_to_load (.turbo paths),
/// 25 turboControllers {2 stages {1 inputVar, 2 combinator, 3 lut}}.
/// EngineMapData, as the engine's loader packs it (0xa8-byte record):
/// f9 type (0 gamma, 1 powerBased, 2 powerBasedUpdated), f1 powerMult, f3
/// throttleResponseCurve (pedal % -> throttle %), f4 throttleGainKRPM, f8
/// throttleRefRPMMove, f6 / f7 throttle_lag_up / _dn (rate = (1 - lag) x
/// 1.3333 / 0.003 per second), f10 throttling_factor.
#[derive(Clone, Debug, Default)]
pub struct EngineMap {
    pub kind: u64,
    pub power_mult: f32,
    pub curve: Vec<(f32, f32)>,
    pub gain_krpm: f32,
    pub ref_move: f32,
    pub rate_up: f32,
    pub rate_dn: f32,
    pub throttling: f32,
    /// f2 consumptionMult (0: 1)
    pub consumption: f32,
}

impl EngineMap {
    fn rate(lag: f32) -> f32 {
        (1.0 - lag) * 1.3333334 / 0.003
    }

    /// The throttle for a pedal (FUN_14237ac10): through the curve; a gamma
    /// map then bends it with rpm against the limiter.
    pub fn response(&self, pedal: f32, rpm: f32, limiter: f32) -> f32 {
        if self.curve.is_empty() {
            return pedal;
        }
        let y = (lut(&self.curve, pedal * 100.0) * 0.01).clamp(0.0, 1.0);
        if self.kind != 0 {
            return y;
        }
        let l = limiter;
        let f = l * y * self.ref_move;
        let e = if rpm < f { 0.0 } else { (1.0 - (l - rpm) * self.gain_krpm / (l - f)).clamp(0.0, 1.0) };
        y.powf(e)
    }
}

impl EngineMap {
    /// The torque at a throttle state for the map's type (the ICE step
    /// FUN_14262f160): type 0 (gamma) (full - coast) x gas + coast; type 1
    /// (powerBased, FUN_14262c3f0) and type 2 (powerBasedUpdated,
    /// FUN_14262c490) treat the gas as a demand on the engine's peak power
    /// `pmax` (W) x throttling_factor. `full` is the full-throttle torque
    /// (curve x (1 + boost) x powerMult), `coast` the coast curve's, both
    /// at `rpm`; the game uses these only with rpm > 0.
    pub fn torque(&self, rpm: f32, gas: f32, full: f32, coast: f32, pmax: f32) -> f32 {
        if map_types_old() || rpm <= 0.0 || !(self.kind == 1 || self.kind == 2) {
            return (full - coast) * gas + coast;
        }
        let w = (rpm * 3.14159) / 30.0;
        let p = (full - coast) * w;
        let th = self.throttling;
        if self.kind == 1 {
            let lim = th * pmax;
            let mut p = p;
            if lim * gas <= p {
                p = (((1.0 - gas as f64) * lim as f64 + p as f64) * gas as f64) as f32;
            }
            return (w * coast + p) / w;
        }
        let f2 = ((1.0 - th) * gas + th) * p;
        let f3 = pmax * gas;
        let f4 = (pmax * th * (1.0 - gas) + p) * gas;
        let f5 = f3 * 0.2;
        let f6 = f5 * th * (1.0 - gas);
        let out = if 1.0 <= gas || th <= 0.0 || f6 <= 0.0 {
            f4.min(f2)
        } else {
            let x = (((f3 - p) / f5) * 0.5 + 0.5).clamp(0.0, 1.0);
            (x * f2 + (1.0 - x) * f4) - x * f6 * (1.0 - x)
        };
        (w * coast + out) / w
    }
}

fn read_engine(vfs: &mut Vfs, d: &[u8], s: usize, e: usize, p: &mut Physics) {
    let mut curve = None;
    let mut coast = None;
    let mut map_mult = None;
    if let Some(x) = f32_of(d, s, e, 1) {
        p.engine_inertia = x;
    }
    let mut inline: Vec<Turbo> = Vec::new();
    let mut files: Vec<String> = Vec::new();
    let mut maps: Vec<(EngineMap, Option<String>)> = Vec::new();
    let g0 = |f| f32_of(d, s, e, f).unwrap_or(0.0);
    let (lag_up, lag_dn) = (g0(40), g0(41));
    p.limiter_hysteretic = g0(61) as u32 == 1;
    p.limiter_hysteresis = g0(62);
    p.limiter_cycles = g0(7).max(0.0) as u32;
    p.audio_tau_ms = g0(63);
    p.max_turbo_boost = g0(34);
    p.bov_threshold = g0(12);
    if g0(20) > 0.0 {
        p.starter_torque = g0(20);
        p.ignition_time = if g0(18) <= 0.0001 { 0.1 } else { g0(18) };
    }
    let mut ctrls: Vec<Vec<(u64, String)>> = Vec::new();
    let mut dctrls: Vec<crate::evophys::DynCtrl> = Vec::new();
    let mut wgctrls: Vec<crate::evophys::DynCtrl> = Vec::new();
    fields(d, s, e, |f, v| {
        let Some((a, b)) = v.range() else { return };
        match f {
            2 => curve = Some(text(d, (a, b))),
            3 => coast = Some(text(d, (a, b))),
            4 => {
                if map_mult.is_none() {
                    map_mult = f32_of(d, a, b, 1);
                }
                let g = |f| f32_of(d, a, b, f).unwrap_or(0.0);
                let mut path = None;
                fields(d, a, b, |h, u| {
                    if let (3, Some((x, y))) = (h, u.range()) {
                        path = Some(text(d, (x, y))).filter(|t| !t.is_empty());
                    }
                });
                maps.push((EngineMap {
                    kind: g(9) as u64, power_mult: g(1), curve: Vec::new(), gain_krpm: g(4), ref_move: g(8),
                    rate_up: EngineMap::rate(g(6)), rate_dn: EngineMap::rate(g(7)), throttling: g(10), consumption: g(2),
                }, path));
            }
            24 => inline.push(read_turbo(d, a, b)),
            19 => p.launch = crate::evophys::LaunchCtl::read(d, a, b, g0(5)),
            29 => files.push(text(d, (a, b))),
            25 => {
                let mut stages = Vec::new();
                fields(d, a, b, |g, w| {
                    if let (2, Some((x, y))) = (g, w.range()) {
                        let mut input = 0u64;
                        let mut path = None;
                        fields(d, x, y, |h, u| match (h, u) {
                            (1, Val::Varint(i)) => input = i,
                            (3, Val::Bytes(i, j)) => path = Some(text(d, (i, j))),
                            _ => {}
                        });
                        if let Some(pth) = path {
                            stages.push((input, pth));
                        }
                    }
                });
                ctrls.push(stages);
                dctrls.push(crate::evophys::DynCtrl::read(d, a, b));
            }
            26 => wgctrls.push(crate::evophys::DynCtrl::read(d, a, b)),
            _ => {}
        }
    });
    if let Some(c) = curve {
        p.torque = read_curve_path(vfs, &c);
    }
    if let Some(c) = coast {
        p.coast = read_curve_path(vfs, &c);
        if crate::envc::var_os("EVOVIEW_COAST_LOG").is_some() {
            println!("coast curve (rpm, N m): {:?}", p.coast);
        }
    }
    p.power_mult = map_mult.filter(|m| *m > 0.05 && *m < 5.0).unwrap_or(1.0);
    // the loader's default record when there are no maps: type 0, x1, no
    // curve (the pedal is the throttle), the engine's own lags
    p.maps = if maps.is_empty() {
        vec![EngineMap { power_mult: 1.0, rate_up: EngineMap::rate(lag_up), rate_dn: EngineMap::rate(lag_dn), throttling: 0.5, ..Default::default() }]
    } else {
        maps.into_iter().map(|(mut m, path)| {
            if let Some(t) = path {
                m.curve = read_curve_path(vfs, &t);
            }
            m
        }).collect()
    };
    // The car assembler (20261209 FUN_1418cd280, 20260907 FUN_14177daa0,
    // "loadMessage in car assembler") copies the .carengine file over
    // CarData.engine (CopyFrom), then clears EngineData.turbos (f24) and
    // adds one TurboData per turbos_to_load path (f29), loaded from its
    // file: the engine file's own inline turbos are never used. Seven cars'
    // inline copies differ from their .turbo files (Alfa 75 Turbo Evo, RS 3,
    // M2 Coupe, M8, SF-25, AMG GT2: lags, rpm_Ref, gammas; the RS 3's file
    // has no max_boost and no wastegate, its controller sets the boost);
    // the Junior's file has a turbo and no turbos_to_load (an EV either
    // way). EVOVIEW_TURBO_INLINE=1: the inline copies win when present, as
    // before.
    let inline_old = turbo_inline_old();
    let mut turbos = if inline_old { inline } else { Vec::new() };
    if turbos.is_empty() {
        for f in &files {
            if let Some(k) = vfs.find(f, None) {
                let td = vfs.read(&k);
                turbos.push(read_turbo(&td, 0, td.len()));
            }
        }
    }
    for (i, t) in turbos.iter_mut().enumerate() {
        if let Some(dc) = wgctrls.get(i) {
            t.wg_ctrl = dc.clone();
            for st in &mut t.wg_ctrl.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = read_curve_path(vfs, &st.lut_path);
                }
            }
        }
        if let Some(dc) = dctrls.get(i) {
            t.dyn_ctrl = dc.clone();
            for st in &mut t.dyn_ctrl.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = read_curve_path(vfs, &st.lut_path);
                }
            }
        }
        if let Some(stages) = ctrls.get(i) {
            for (input, st) in stages {
                let l = read_curve_path(vfs, st);
                if !l.is_empty() {
                    t.ctrl.push((*input, l));
                }
            }
        }
    }
    // (a turbo whose only boost comes from its dynamic controller - the
    // RS 3's file - is live too; the game keeps every record, those with
    // no boost add nothing)
    p.turbos = turbos.into_iter().filter(|t| t.max_boost > 0.0 || !t.ctrl.is_empty() || (!inline_old && !t.dyn_ctrl.is_empty())).collect();
}

impl Physics {
    /// Corner k's design alignment (static_camber deg, toe_out_linear m):
    /// its own setup entry, else its axle's, else the car data's.
    pub fn design_align(&self, k: usize) -> (f32, f32) {
        let ax = k / 2;
        self.align_wheel[k].or(self.align_design[ax]).unwrap_or((self.geo[ax].static_camber, self.geo[ax].toe_out_linear))
    }
    /// Full-throttle-scaled engine torque at the crank, N m: power curve x
    /// (1 + boost) x the engine map's power multiplier. None when the car
    /// has no power curve.
    pub fn engine_torque(&self, rpm: f32, throttle: f32) -> Option<f32> {
        if self.torque.len() < 2 {
            return None;
        }
        let base = lut(&self.torque, rpm.max(self.torque[0].0));
        let boost: f32 = self.turbos.iter().map(|t| t.boost(rpm, throttle)).sum();
        Some(base * (1.0 + boost) * self.power_mult * throttle)
    }

    /// engine_torque with each turbo's controller target given (the rig's
    /// stepped controllers; None = the turbo has none, its static boost)
    pub fn engine_torque_with(&self, rpm: f32, throttle: f32, targets: &[Option<f32>]) -> Option<f32> {
        if self.torque.len() < 2 {
            return None;
        }
        let base = lut(&self.torque, rpm.max(self.torque[0].0));
        let boost: f32 = self.turbos.iter().enumerate().map(|(i, t)| match targets.get(i).copied().flatten() {
            Some(x) => t.boost_target(x, rpm, throttle),
            None => t.boost(rpm, throttle),
        }).sum();
        Some(base * (1.0 + boost) * self.power_mult * throttle)
    }

    /// engine_torque with the turbos' summed boost given (the rig's stepped
    /// spool filters, Turbo::step_lag): power curve x (1 + boost) x map
    pub fn engine_torque_boost(&self, rpm: f32, throttle: f32, boost: f32) -> Option<f32> {
        if self.torque.len() < 2 {
            return None;
        }
        let base = lut(&self.torque, rpm.max(self.torque[0].0));
        Some(base * (1.0 + boost) * self.power_mult * throttle)
    }

    /// How many 3 ms steps a timed limiter cuts for: the engine loader
    /// (20261209 FUN_14262cea0, 20260907 FUN_14237b590) turns
    /// limiterCycles c into (1000 / c) / 3 in integer division, 50 when c is
    /// 0. EVOVIEW_LIMITER_CYCLES_OLD=1: c steps, as evoview first read it.
    pub fn limiter_steps(&self) -> u32 {
        let c = self.limiter_cycles;
        if limiter_cycles_old() {
            c
        } else if c == 0 {
            50
        } else {
            (1000 / c) / 3
        }
    }

    /// The engine's peak power at the crank, W (engine+0x440, FUN_14262e1c0,
    /// run once, from the controller loader FUN_14262da70 at the engine's
    /// load - before any setup: the first map, the turbos at level 1):
    /// every 50 rpm from 0 while under the power curve's last point, rpm x
    /// 2 pi / 60 x the full-throttle torque (FUN_14262bc60: the curve x the
    /// map's powerMult x (1 + each turbo's boost at full gas,
    /// FUN_14262c9c0 -> FUN_14277aa00, its controller stepped once from a
    /// saved copy for the boost ceiling)). The power-based throttle maps
    /// (types 1 and 2) scale the driver's demand by it.
    pub fn max_power(&self) -> f32 {
        self.full_torques().iter().map(|&(r, tq)| ((r * 6.28318) / 60.0) * tq).fold(0.0, |b, p| if b < p { p } else { b })
    }

    /// The (rpm, N m) `max_power` goes through; the same function keeps the most
    /// torque and its revs (engine+0x444, +0x44c).
    pub fn full_torques(&self) -> Vec<(f32, f32)> {
        let Some(last) = self.torque.last().map(|p| p.0) else { return Vec::new() };
        let mult = self.maps.first().map_or(1.0, |m| m.power_mult);
        let (mut all, mut i) = (Vec::new(), 0i32);
        let mut r = 0.0f32;
        if 0.0 < last {
            loop {
                let mut boost = 0.0f32;
                for t in &self.turbos {
                    let mut inp = crate::evophys::CtrlInputs([0.0; 33]);
                    (inp.0[2], inp.0[18]) = (1.0, r);
                    let mut wg = t.wastegate;
                    if !t.wg_ctrl.is_empty() {
                        wg = t.wg_ctrl.clone().step(&inp);
                    }
                    let mb = if t.dyn_ctrl.is_empty() { t.max_boost } else { t.dyn_ctrl.clone().step(&inp) };
                    let mut t1 = t.clone();
                    t1.level = 1.0;
                    boost += t1.static_boost(r, 1.0, mb, wg);
                }
                all.push((r, lut_f32(&self.torque, r) * mult * (boost + 1.0)));
                i += 50;
                r = i as f32;
                if !(r < last) {
                    break;
                }
            }
        }
        all
    }

    /// Peak of engine_torque at full throttle (diagnostic).
    pub fn peak_torque(&self) -> Option<(f32, f32)> {
        let mut best: Option<(f32, f32)> = None;
        let mut r = self.idle_rpm.max(500.0);
        while r <= self.limiter_rpm {
            if let Some(t) = self.engine_torque(r, 1.0) {
                if best.map_or(true, |b| t > b.1) {
                    best = Some((r, t));
                }
            }
            r += 100.0;
        }
        best
    }
}

fn read_coil(d: &[u8], s: usize, e: usize) -> Coilover {
    let mut c = Coilover::default();
    c.spring = f32_of(d, s, e, 1).unwrap_or(0.0);
    // travel to the bump stop plus the stop's own squash; the same for droop
    let stop = |f: u32| -> f32 {
        sub(d, s, e, f).map(|r| {
            f32_of(d, r.0, r.1, 1).unwrap_or(0.0).max(0.0) + f32_of(d, r.0, r.1, 5).unwrap_or(0.0).max(0.0)
        }).unwrap_or(0.0)
    };
    c.bump = stop(3);
    c.droop = stop(4);
    c.bump_free = sub(d, s, e, 3).and_then(|r| f32_of(d, r.0, r.1, 1)).unwrap_or(c.bump).max(0.0);
    c
}

impl Physics {
    /// the .car the game loads: the one the car's final states name, else
    /// by name (see `read`)
    pub fn car_data_key(vfs: &mut Vfs) -> Option<String> {
        let mut cars: Vec<String> = vfs.list("data", "car");
        cars.sort_by_key(|k| (!k.ends_with("_car.car"), !k.ends_with("cardata.car"), k.clone()));
        // the .car the car's final states name (CarFinalState f1) - the one
        // the game loads; the M2 CS Racing ships two (EVOVIEW_RIDE_OLD=1: by
        // name as before)
        if !ride_old() {
            let named: Vec<String> = vfs.list("presets", "carfinalstate").iter().filter_map(|k| {
                let d = vfs.read(k);
                let mut n = None;
                fields(&d, 0, d.len(), |f, v| {
                    if let (1, Some(r)) = (f, v.range()) {
                        if n.is_none() {
                            n = Some(text(&d, r).replace('\\', "/").to_lowercase());
                        }
                    }
                });
                n
            }).collect();
            let base = |k: &str| k.rsplit('/').next().unwrap_or(k).to_lowercase();
            if let Some(i) = cars.iter().position(|c| named.iter().any(|n| base(n) == base(c))) {
                let k = cars.remove(i);
                cars.insert(0, k);
            }
        }
        cars.into_iter().next()
    }

    /// AeroData f1 slip_gain_mult / f2 speed_factor_mult of a car's data
    /// alone (absent = 0), for cars evoview draws without their physics
    /// (online cars)
    pub fn slipstream_of(vfs: &mut Vfs) -> Option<(f32, f32)> {
        let key = Self::car_data_key(vfs)?;
        let d = vfs.read(&key);
        let (a, b) = sub(&d, 0, d.len(), 12)?;
        Some((f32_of(&d, a, b, 1).unwrap_or(0.0), f32_of(&d, a, b, 2).unwrap_or(0.0)))
    }

    pub fn read(vfs: &mut Vfs) -> Option<Physics> {
        let key = Self::car_data_key(vfs)?;
        let d = vfs.read(&key);
        if d.is_empty() {
            return None;
        }
        let mut p = Physics {
            script: None,
            tc2: None,
            source: key.clone(),
            mass: 1200.0,
            body_box: Vec3::new(1.8, 1.3, 4.3),
            tank: Vec3::ZERO,
            chassis_torsion: (0.0, 0.0),
            slip_gain: 0.0,
            slip_speed: 0.0,
            wheelbase: 0.0,
            cg_front: 0.5,
            track: [0.0; 2],
            base_y: [0.0; 2],
            coil: [Coilover::default(); 2],
            geo: [Geometry::empty(), Geometry::empty()],
            steer_lock_deg: 0.0,
            ff_mult: 0.0,
            rod_ratio: 0.0,
            four_ws: None,
            ff_gamma: 0.0,
            steer_ratio: 0.0,
            idle_rpm: 0.0,
            limiter_rpm: 0.0,
            limiter_raw: 0.0,
            torque: Vec::new(),
            turbos: Vec::new(),
            power_mult: 1.0,
            maps: Vec::new(),
            map_ix: 0,
            limiter_hysteretic: false,
            limiter_hysteresis: 0.0,
            limiter_cycles: 0,
            audio_tau_ms: 0.0,
            max_turbo_boost: 0.0,
            bov_threshold: 0.0,
            tyre_radius: None,
            tyres: [None, None],
            thermal: [None, None],
            traction: 0,
            coilover: Default::default(),
            heave: [None; 2],
            flexbar: [0.0; 2],
            engine_inertia: 0.0,
            setup_source: String::new(),
            align: [None, None],
            gearbox: Gearbox::default(),
            clutch: Clutch { max_torque: 450.0, auto_min_rpm: 1500.0, auto_max_rpm: 2500.0, ..Default::default() },
            abs: None,
            tc: None,
            esp: None,
            susp_damage: None,
            edl: None,
            ers: None,
            launch: None,
            starter_torque: 15.0,
            ignition_time: 0.4,
            perf_modes: 0,
            perf_mode: 0,
            awd: None,
            lock_ctrl: [None, None, None],
            lock_max_between: false,
            active_dampers: None,
            torsion: None,
            box_colliders: Vec::new(),
            coast: Vec::new(),
            diff: Default::default(),
            brakes: Default::default(),
            limits: Default::default(),
            engine_source: String::new(),
            screen_name: String::new(),
            mass_dry: 0.0,
            kg_per_l: 0.75,
            fuel_l: 0.0,
            brake_base: 0.0,
            pressure: [None; 2],
            ride_h: [None; 2],
            align_design: [None; 2],
            align_wheel: [None; 4],
            geo_raw: [None, None],
            pickup_h: [0.0; 2],
            aero_pts: Vec::new(),
            mesh_offset: None,
            wing: [None; 2],
            damper_lut: [None, None],
            user_setup: String::new(),
            electric: false,
            battery: None,
            gears: Vec::new(),
            reverse: 0.0,
            final_drive: 0.0,
            notes: Vec::new(),
            ac1: None,
        };
        // what the final state's tuning parts changed (the bytes `d` are
        // already the assembled car: Vfs::read, tuning.rs)
        p.notes.extend(crate::tuning::summary(vfs, &key));
        let n = d.len();
        let mut geo_paths: [Option<String>; 2] = [None, None];
        let mut active_axle = [false; 2];
        let mut active_ctrl: Option<Result<crate::evophys::ActiveDampers, String>> = None;
        let mut engine_path = None;
        let mut engine_inline: Option<(usize, usize)> = None;
        let mut gearbox_path = None;
        let mut clutch_inline: Option<(usize, usize)> = None;
        let mut clutch_path: Option<String> = None;
        let mut tyre_paths: [Option<String>; 2] = [None, None];
        let mut drivetrain_path: Option<String> = None;
        let mut diff_curves = (String::new(), String::new());
        let mut brakes_path: Option<String> = None;
        let mut limits_path: Option<String> = None;
        let traction_of = |d: &[u8], s: usize, e: usize| -> Option<u32> {
            let mut t = None;
            fields(d, s, e, |g, w| {
                if let (2, Val::Varint(x)) = (g, w) {
                    t = Some(x as u32);
                }
            });
            t
        };
        p.aero_pts.clear();
        fields(&d, 0, n, |f, v| {
            let Some((s, e)) = v.range() else { return };
            if f == 12 {
                p.slip_gain = f32_of(&d, s, e, 1).unwrap_or(0.0);
                p.slip_speed = f32_of(&d, s, e, 2).unwrap_or(0.0);
                fields(&d, s, e, |g, w| {
                    if let (5, Some((a, b))) = (g, w.range()) {
                        p.aero_pts.push(sub(&d, a, b, 1).map_or(Vec3::ZERO, |r| v3(&d, r.0, r.1)));
                    }
                });
            }
            match f {
                1 => {
                    if let Some(m) = f32_of(&d, s, e, 1) { p.mass = m; }
                    if let Some(k) = f32_of(&d, s, e, 8).filter(|k| (0.3..1.5).contains(k)) { p.kg_per_l = k; }
                    if let Some(r) = sub(&d, s, e, 2) { p.screen_name = text(&d, r); }
                    if let Some(r) = sub(&d, s, e, 9) {
                        let b = v3(&d, r.0, r.1);
                        if b.min_element() > 0.1 { p.body_box = b; }
                    }
                    if let Some(r) = sub(&d, s, e, 4) {
                        p.tank = v3(&d, r.0, r.1);
                    }
                    p.pickup_h = [f32_of(&d, s, e, 10).unwrap_or(0.0), f32_of(&d, s, e, 11).unwrap_or(0.0)];
                    // EVOVIEW_RIG_TORSION_K: a test multiplier on both (default 1)
                    let tk: f32 = crate::envc::var("EVOVIEW_RIG_TORSION_K").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0);
                    p.chassis_torsion = (f32_of(&d, s, e, 14).unwrap_or(0.0) * tk, f32_of(&d, s, e, 15).unwrap_or(0.0) * tk);
                    if let Some(r) = sub(&d, s, e, 18) {
                        let pos = sub(&d, r.0, r.1, 1).map_or(Vec3::ZERO, |q| v3(&d, q.0, q.1));
                        let rot = sub(&d, r.0, r.1, 2).map_or(Vec3::ZERO, |q| v3(&d, q.0, q.1));
                        p.mesh_offset = Some((pos, rot.x.to_radians()));
                    }
                }
                2 => fields(&d, s, e, |g, w| match (g, w) {
                    (2, Val::F32(x)) => p.wheelbase = x,
                    (3, Val::F32(x)) => p.cg_front = x,
                    (50, Val::F32(x)) => p.base_y[0] = x,
                    (51, Val::F32(x)) => p.base_y[1] = x,
                    (52, Val::F32(x)) => p.track[0] = x,
                    (53, Val::F32(x)) => p.track[1] = x,
                    (4, Val::Bytes(a, b)) => p.susp_damage = crate::damage::read_susp(&d, a, b),
                    (8 | 9, Val::Bytes(a, b)) => {
                        let arb = p.coil[(g - 8) as usize].arb;
                        p.coil[(g - 8) as usize] = read_coil(&d, a, b);
                        p.coilover[(g - 8) as usize] = crate::evophys::Coilover::read(&d, a, b);
                        // CoiloverData f6 damper -> DampersData f13 lut_list
                        p.damper_lut[(g - 8) as usize] = sub(&d, a, b, 6).and_then(|r| sub(&d, r.0, r.1, 13))
                            .map(|r| text(&d, r)).filter(|t| !t.is_empty());
                        p.coil[(g - 8) as usize].arb = arb;
                        // CoiloverData f10 has_active_damper
                        fields(&d, a, b, |f, v| {
                            if let (10, Val::Varint(x)) = (f, v) {
                                active_axle[(g - 8) as usize] = x != 0;
                            }
                        });
                    }
                    (60, Val::Bytes(a, b)) => active_ctrl = Some(crate::evophys::ActiveDampers::read(&d, a, b)),
                    (18 | 19, Val::Bytes(a, b)) => {
                        p.coil[(g - 18) as usize].arb = f32_of(&d, a, b, 1).unwrap_or(0.0);
                    }
                    // the heave springs, front then rear (the game's
                    // FUN_1423f7f50 takes entry 0 / 1 for the front / rear)
                    (17, Val::Bytes(a, b)) => {
                        if let Some(h) = p.heave.iter_mut().find(|h| h.is_none()) {
                            *h = Some(crate::evophys::Coilover::read(&d, a, b));
                        }
                    }
                    (24 | 25, Val::Bytes(a, b)) => p.flexbar[(g - 24) as usize] = f32_of(&d, a, b, 1).unwrap_or(0.0),
                    (40 | 41, Val::Bytes(a, b)) => {
                        p.geo[(g - 40) as usize] = read_geometry(&d, a, b);
                        p.geo_raw[(g - 40) as usize] = Some(d[a..b].into());
                    }
                    (22 | 23, Val::Bytes(a, b)) => geo_paths[(g - 22) as usize] = Some(text(&d, (a, b))),
                    _ => {}
                }),
                4 => {
                    if let Some(x) = f32_of(&d, s, e, 5) { p.idle_rpm = x; }
                    if let Some(x) = f32_of(&d, s, e, 6) { p.limiter_rpm = x; }
                    engine_inline = Some((s, e));
                }
                20 => engine_path = Some(text(&d, (s, e))),
                3 => {
                    if let Some(t) = traction_of(&d, s, e) { p.traction = t; }
                    if let Some((a, b)) = sub(&d, s, e, 39) { p.diff = crate::evophys::Diff::read(&d, a, b); diff_curves = crate::evophys::Diff::curve_paths(&d, a, b); }
                    if let Some(a) = crate::evophys::Awd::read(&d, s, e) { p.awd = Some(a); }
                    read_lock_ctrls(&mut p, &d, s, e);
                }
                22 => drivetrain_path = Some(text(&d, (s, e))),
                9 => {
                    let b = BoxCollider::read(&d, s, e);
                    if b.size.min_element() > 0.0 { p.box_colliders.push(b); }
                }
                5 => p.brakes = crate::evophys::Brakes::read(&d, s, e),
                27 => brakes_path = Some(text(&d, (s, e))),
                16 => limits_path = Some(text(&d, (s, e))),
                24 => gearbox_path = Some(text(&d, (s, e))),
                10 => tyre_paths[0] = Some(text(&d, (s, e))),
                11 => tyre_paths[1] = Some(text(&d, (s, e))),
                8 => {
                    if let Some(x) = f32_of(&d, s, e, 1) { p.ff_mult = x; }
                    if let Some(x) = f32_of(&d, s, e, 2) { p.steer_lock_deg = x; }
                    if let Some(x) = f32_of(&d, s, e, 3) { p.steer_ratio = x; }
                    if let Some(x) = f32_of(&d, s, e, 4) { p.rod_ratio = x; }
                    if let Some(x) = f32_of(&d, s, e, 5) { p.ff_gamma = x; }
                }
                23 => read_gearbox(&d, s, e, &mut p),
                25 => clutch_inline = Some((s, e)),
                26 => clutch_path = Some(text(&d, (s, e))),
                _ => {}
            }
        });
        // active dampers as the game takes them (FUN_1426a9510): both
        // coilovers flagged and a dampers_controller, or the car is passive
        if active_axle[0] || active_axle[1] {
            match active_ctrl {
                _ if active_axle[0] != active_axle[1] => p.notes.push("active dampers on one axle only: both axles stay passive".into()),
                None => p.notes.push("active damper coilovers without dampers_controller: dampers stay passive".into()),
                Some(Err(e)) => p.notes.push(format!("active dampers not used ({e}): dampers stay passive")),
                Some(Ok(ad)) => {
                    p.notes.push(format!("active dampers: gains wheel {} heave {} roll {} pitch {}", ad.gains[0], ad.gains[1], ad.gains[2], ad.gains[3]));
                    p.active_dampers = Some(ad);
                }
            }
        }
        // geometry kept in its own file when CarData does not inline it
        for a in 0..2 {
            if p.geo[a].kind == SuspKind::None {
                if let Some(k) = geo_paths[a].as_ref().and_then(|g| vfs.find(g, None)) {
                    let gd = vfs.read(&k);
                    p.geo[a] = read_geometry(&gd, 0, gd.len());
                    p.geo_raw[a] = Some(gd[..].into());
                }
            }
        }
        // The engine: the .carengine file (CarData f20) is what the game
        // loads; the inline copy (f4) is a fallback for files that lack it.
        let engine_file = engine_path.as_ref().and_then(|e| vfs.find(e, None));
        let (ed, es, ee, src) = match engine_file {
            Some(k) => {
                let ed = vfs.read(&k);
                let n = ed.len();
                (ed, 0, n, k)
            }
            None => match engine_inline {
                Some((a, b)) => (d.clone(), a, b, format!("{key} (inline f4)")),
                None => (Vec::new(), 0, 0, String::new()),
            },
        };
        if !ed.is_empty() {
            p.engine_source = src;
            if let Some(x) = f32_of(&ed, es, ee, 6) { p.limiter_rpm = x; }
            if let Some(x) = f32_of(&ed, es, ee, 5) { p.idle_rpm = x; }
            p.electric = f32_of(&ed, es, ee, 51).map_or(false, |t| t == 1.0);
            if let Some((a, b)) = sub(&ed, es, ee, 50) {
                p.battery = crate::evophys::Battery::read(&ed, a, b);
            }
            read_engine(vfs, &ed, es, ee, &mut p);
        }
        if p.gears.is_empty() {
            if let Some(k) = gearbox_path.as_ref().and_then(|g| vfs.find(g, None)) {
                let gd = vfs.read(&k);
                read_gearbox(&gd, 0, gd.len(), &mut p);
            }
        }
        if !p.gearbox.blip_path.is_empty() {
            p.gearbox.blip = read_curve_path(vfs, &p.gearbox.blip_path.clone());
        }
        // the clutch: inline, else its own file
        if let Some((a, b)) = clutch_inline {
            p.clutch = read_clutch(vfs, &d, a, b);
        } else if let Some(k) = clutch_path.as_ref().and_then(|c| vfs.find(c, None)) {
            let cd = vfs.read(&k);
            p.clutch = read_clutch(vfs, &cd, 0, cd.len());
        }
        // the drivetrain file, when the layout is not inline
        if let Some(k) = drivetrain_path.as_ref().and_then(|t| vfs.find(t, None)) {
            let dd = vfs.read(&k);
            if let Some(t) = traction_of(&dd, 0, dd.len()) {
                p.traction = t;
            }
            if let Some(a) = crate::evophys::Awd::read(&dd, 0, dd.len()) {
                p.awd = Some(a);
            }
            read_lock_ctrls(&mut p, &dd, 0, dd.len());
            if let Some((a, b)) = sub(&dd, 0, dd.len(), 39) {
                p.diff = crate::evophys::Diff::read(&dd, a, b);
                diff_curves = crate::evophys::Diff::curve_paths(&dd, a, b);
            }
        }
        // the LSD's plate mu curves (DifferentialData f20 / f21, loaded by
        // the diff init FUN_1422e1160 into diff+0x88 / +0x108)
        if !diff_curves.0.is_empty() {
            p.diff.mu_temp = crate::evophys::Curve16::from(&read_curve_path(vfs, &diff_curves.0));
        }
        if !diff_curves.1.is_empty() {
            p.diff.mu_rpm = crate::evophys::Curve16::from(&read_curve_path(vfs, &diff_curves.1));
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 7).and_then(|(a, b)| sub(&d, a, b, 1)) {
            let tc = crate::evophys::Tc::read(&d, a, b);
            if tc.levels.iter().any(|l| l[0] > 0.0) {
                p.tc = Some(tc);
            }
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 7).and_then(|(a, b)| sub(&d, a, b, 2)) {
            let abs = crate::evophys::Abs::read(&d, a, b);
            if abs.levels.iter().any(|l| l[0] > 0.0) {
                p.abs = Some(abs);
            }
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 7).and_then(|(a, b)| sub(&d, a, b, 3)) {
            p.edl = crate::evophys::Edl::read(&d, a, b);
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 6).and_then(|(a, b)| sub(&d, a, b, 1)) {
            p.four_ws = Some(crate::evophys::DynCtrl::read(&d, a, b)).filter(|c| !c.is_empty());
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 15) {
            p.ers = crate::evophys::Ers::read(&d, a, b);
            if let Some(e) = p.ers.as_mut() {
                e.torque_lut = read_curve_path(vfs, &e.torque_path);
                e.coast_lut = read_curve_path(vfs, &e.coast_path);
                if !e.front_path.is_empty() {
                    e.front_lut = read_curve_path(vfs, &e.front_path);
                }
                for c in e.rear.iter_mut().chain(e.front.iter_mut()) {
                    for st in &mut c.stages {
                        if st.input != 17 && !st.lut_path.is_empty() {
                            st.lut = read_curve_path(vfs, &st.lut_path);
                        }
                    }
                }
                p.notes.push(format!("ers: {:.0} kJ battery, {} rear / {} front controllers (using {}), torque {} pts, front motors {}",
                                     e.capacity / 1000.0, e.rear.len(), e.front.len(), e.index, e.torque_lut.len(), !e.front_lut.is_empty()));
            }
        }
        for c in p.lock_ctrl.iter_mut().flatten() {
            for st in &mut c.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = read_curve_path(vfs, &st.lut_path);
                }
            }
        }
        if let Some(awd) = p.awd.as_mut() {
            for c in &mut awd.clutches {
                for st in &mut c.ctrl.stages {
                    if st.input != 17 && !st.lut_path.is_empty() {
                        st.lut = read_curve_path(vfs, &st.lut_path);
                    }
                }
            }
        }
        if let Some((a, b)) = sub(&d, 0, d.len(), 7).and_then(|(a, b)| sub(&d, a, b, 4)) {
            let esp = crate::evophys::Esp::read(&d, a, b);
            if esp.levels.iter().any(|l| l[0] > 0.0) {
                p.esp = Some(esp);
            }
        }
        // The game's car assembler (tuning.rs game_load; 20261209
        // FUN_1418cd280) copies the brake system file over the inline brakes,
        // then clears the disc compounds and refills them ONLY from the
        // compound paths (f12 / f13): a brake system file's own disc
        // records are never driven (75 Turbo Evo, Giulia GTA, 288 GTO, F40
        // LM, 718 GT4 RS, 992 GT3 RS carry some and no path: the brakes keep
        // the default record). EVOVIEW_TUNING_ASSEMBLE_ALL=0: the inline
        // discs, else the file's, as before.
        let game_discs = crate::tuning::enabled() && crate::tuning::assemble_all();
        if game_discs {
            if let Some(k) = brakes_path.as_ref().and_then(|t| vfs.find(t, None)) {
                let bd = vfs.read(&k);
                p.brakes = crate::evophys::Brakes::read(&bd, 0, bd.len());
            }
            p.brakes.discs = [None, None];
        } else if let Some(k) = brakes_path.as_ref().and_then(|t| vfs.find(t, None)) {
            let bd = vfs.read(&k);
            let inline = std::mem::replace(&mut p.brakes, crate::evophys::Brakes::read(&bd, 0, bd.len()));
            // the disc compounds: the car's own copy is the one the build
            // baked from the compound file (the .brakesystem's can be stale)
            for ax in 0..2 {
                if inline.discs[ax].is_some() {
                    p.brakes.discs[ax] = inline.discs[ax].clone();
                }
                if p.brakes.disc_paths[ax].is_none() {
                    p.brakes.disc_paths[ax] = inline.disc_paths[ax].clone();
                }
            }
        }
        // a compound path (f12 / f13) replaces the inline compound; then the
        // pad's temperature curve
        for ax in 0..2 {
            if let Some(k) = p.brakes.disc_paths[ax].clone().and_then(|t| vfs.find(&t, None)) {
                let bd = vfs.read(&k);
                p.brakes.discs[ax] = Some(crate::evophys::BrakeDisc::read(&bd, 0, bd.len()));
            }
            if let Some(dsc) = p.brakes.discs[ax].as_mut() {
                if !dsc.perf_path.is_empty() {
                    let path = dsc.perf_path.clone();
                    dsc.perf = read_curve_path(vfs, &path);
                }
            }
        }
        if let Some(k) = limits_path.as_ref().and_then(|t| vfs.find(t, None)) {
            p.limits = crate::aids::Limits::read(&vfs.read(&k));
        }
        p.brake_base = p.brakes.total;
        p.mass_dry = p.mass;
        // the player's setup (EVOVIEW_SETUP): checked against this car now,
        // applied over the stock setup below
        let car_id = car_id_of(&key);
        let user = if crate::envc::var_os("EVOVIEW_NO_SETUP").is_none() {
            match user_setup(car_id.as_deref(), &p.screen_name) {
                Some(Ok(u)) => Some(u),
                Some(Err(e)) => {
                    // once per process, loud: the car runs its stock setup
                    if first_time(format!("err {e}")) {
                        eprintln!("setup: ⚠ {e} - driving the stock setup");
                    }
                    p.notes.push(format!("EVOVIEW_SETUP not used: {e}"));
                    None
                }
                None => None,
            }
        } else {
            None
        };
        // the tyres the setup fits (the wet setup's in the wet; the
        // player's compound when theirs is loaded)
        if crate::envc::var_os("EVOVIEW_NO_SETUP").is_none() {
            let from = match &user {
                Some((k, sd, _)) => Some((k.clone(), sd.clone())),
                None => chosen_setup(vfs, &d).map(|k| { let sd = vfs.read(&k); (k, sd) }),
            };
            if let Some((k, sd)) = from {
                if let Some(t) = setup_tyres(vfs, &sd) {
                    p.notes.push(format!("tyres from {k}: {} / {}", t[0], t[1]));
                    tyre_paths = [Some(t[0].clone()), Some(t[1].clone())];
                }
            }
        }
        // EVOVIEW_COMPOUND=<part of a name>: one of the car's compatible
        // compounds instead (the stock MX-5 NA setup fits ECO; a time
        // attack lap is on SUPERCAR)
        if let Ok(want) = crate::envc::var("EVOVIEW_COMPOUND") {
            let want = want.to_ascii_lowercase();
            if let Some((_, t)) = compatible_tyres(vfs, &key).into_iter().find(|(_, t)| t[0].to_ascii_lowercase().contains(&want)) {
                p.notes.push(format!("tyres from EVOVIEW_COMPOUND: {} / {}", t[0], t[1]));
                tyre_paths = [Some(t[0].clone()), Some(t[1].clone())];
            }
        }
        // each axle's tyre model: TyresCompoundData f4 TyresModelData
        for (ax, tp) in tyre_paths.iter().enumerate() {
            let Some(k) = tp.as_ref().and_then(|t| vfs.find(t, None)) else { continue };
            let td = vfs.read(&k);
            let Some((a, b)) = sub(&td, 0, td.len(), 4) else { continue };
            let g = |f: u32| f32_of(&td, a, b, f);
            let m = TyreModel {
                dy0: g(1).unwrap_or(0.0),
                dx0: g(2).unwrap_or(0.0),
                ls_y: g(3).unwrap_or(0.0),
                ls_x: g(4).unwrap_or(0.0),
                fz0: g(5).unwrap_or(0.0),
                peak_deg: g(6).unwrap_or(0.0),
                sctm: crate::sctm::Sctm::from_compound(&td),
            };
            if m.dy0 > 0.3 && m.fz0 > 100.0 {
                p.tyres[ax] = Some(m);
            }
            p.thermal[ax] = crate::tyretherm::Data::read(&td, &mut |c| read_curve_path(vfs, c));
            if crate::envc::var_os("EVOVIEW_TYRE_LOG").is_some() {
                if let Some(d) = &p.thermal[ax] {
                    println!("TYRE RR axle {ax}: rr {:?} pressure gain {} ideal {} psi spring gain {} curve {:?} limit-angle gain {}", d.rr, d.rr_p_gain, d.ideal_p, d.spring_gain, d.spring_curve, d.limit_gain);
                }
            }
        }
        // driven-tyre radius: the rear .tyre (f11), else the front (f10)
        for tp in [&tyre_paths[1], &tyre_paths[0]] {
            if p.tyre_radius.is_some() {
                break;
            }
            if let Some(k) = tp.as_ref().and_then(|t| vfs.find(t, None)) {
                let td = vfs.read(&k);
                if let Some((a, b)) = sub(&td, 0, td.len(), 3) {
                    if let Some(r) = f32_of(&td, a, b, 2).filter(|r| (0.15..0.6).contains(r)) {
                        p.tyre_radius = Some(r);
                    }
                }
            }
        }
        for c in p.brakes.ebb_ctrls.iter_mut().chain(p.brakes.ebb_torque.iter_mut()).chain(p.brakes.steer_brake.iter_mut()).chain(p.four_ws.iter_mut()) {
            for st in &mut c.stages {
                if st.input != 17 && !st.lut_path.is_empty() {
                    st.lut = read_curve_path(vfs, &st.lut_path);
                }
            }
        }
        if p.brakes.ebb_mode != 0 {
            p.notes.push(format!("ebb: mode {}, {} controllers, front x{}, from {} km/h", p.brakes.ebb_mode, p.brakes.ebb_ctrls.len(), p.brakes.ebb_mult, p.brakes.ebb_min_kmh));
        }
        if crate::envc::var_os("EVOVIEW_NO_SETUP").is_none() {
            // the car's constructor applies mode 0 (FUN_142230960 with
            // car+0x9098 = 0), then the setup goes over it (FUN_142231810):
            // the mode's AWD / lock controllers stay, its electronics,
            // brakes, dampers and diff are the setup's
            apply_perf_mode(vfs, &mut p, 0);
            let stock = apply_stock_setup(vfs, &mut p).unwrap_or_default();
            let mut mode = stock.perf_mode;
            if let Some((path, _, mut s)) = user {
                mode = s.perf_mode.or(mode);
                let before = setup_rows(&p);
                let n0 = p.notes.len();
                s.zero_fill(&stock);
                if s.version.map_or(true, |v| v > 1) {
                    p.notes.push(format!("setup {path}: version {:?} (this build writes 1) - applied anyway", s.version));
                }
                if s.susp.len() != 4 || s.align.len() != 4 {
                    p.notes.push(format!("setup {path}: {} suspensions / {} alignments, not 4", s.susp.len(), s.align.len()));
                }
                apply_setup(vfs, &mut p, &s);
                let after = setup_rows(&p);
                if first_time(format!("{key} {path}")) {
                    println!("setup: {path} (saved for {}, version {:?}) over the stock {}", if s.car().is_empty() { "?" } else { s.car() }, s.version, p.setup_source);
                    print_setup_change(&before, &after);
                    for n in p.notes[n0..].iter().filter(|n| n.starts_with("setup ")) {
                        println!("setup: ⚠ {n}");
                    }
                }
                p.user_setup = path;
            }
            // a mode picked afterwards (the cockpit switch, FUN_142230960
            // from the realtime controller): EVOVIEW_PERF_MODE=n, or a
            // setup that names one other than 0
            let mode = crate::envc::var("EVOVIEW_PERF_MODE").ok().and_then(|v| v.parse::<u64>().ok()).or(mode.filter(|m| *m > 0));
            if let Some(m) = mode {
                apply_perf_mode(vfs, &mut p, m as usize);
            }
        }
        // EVOVIEW_FUEL_L=<litres>: a test override of the starting fuel
        if let Some(v) = crate::envc::var("EVOVIEW_FUEL_L").ok().and_then(|v| v.parse::<f32>().ok()).filter(|v| (0.0..=300.0).contains(v)) {
            p.fuel_l = v;
        }
        // the fuel the setup carries (EVOVIEW_FUEL_MASS=0: the dry mass, as
        // before). GUESS that totalMass excludes it, as AC1's TOTALMASS does
        if crate::envc::var("EVOVIEW_FUEL_MASS").map_or(true, |v| v != "0") {
            p.mass = p.mass_dry + p.fuel_mass();
        }
        // the axle's half track: the SuspensionsData track, as its ctor
        // reads it (20260907 0x142425e50 / 20261209 FUN_1426b6600:
        // param 0x88 = SuspensionsData+0xb0 track_rear x 0.5)
        for ax in 0..2 {
            let t = p.track[ax];
            if let Some(Layout::Axle { half_track, .. }) = p.geo[ax].layout.as_deref_mut() {
                *half_track = 0.5 * t;
            }
        }
        p.limiter_raw = p.limiter_rpm;
        p.sanitise();
        Some(p)
    }

    /// Replace missing or absurd values with something drivable, and say so.
    pub(crate) fn sanitise(&mut self) {
        let mut note = |s: String| self.notes.push(s);
        if !(1.5..=4.5).contains(&self.wheelbase) {
            note(format!("wheelbase {:.3} out of range", self.wheelbase));
        }
        for (i, ax) in ["front", "rear"].iter().enumerate() {
            if !(1.0..=2.3).contains(&self.track[i]) {
                note(format!("{ax} track {:.3} out of range", self.track[i]));
            }
            let c = &mut self.coil[i];
            if !(5000.0..=1.5e6).contains(&c.spring) {
                note(format!("{ax} spring {:.0} N/m out of range", c.spring));
                c.spring = c.spring.clamp(5000.0, 1.5e6);
            }
            if !(0.005..=0.40).contains(&c.bump) {
                note(format!("{ax} bump travel {:.3} m out of range", c.bump));
                c.bump = c.bump.clamp(0.02, 0.15);
            }
            if !(0.003..=c.bump).contains(&c.bump_free) {
                c.bump_free = c.bump * 0.75;
            }
            if !(0.005..=0.40).contains(&c.droop) {
                note(format!("{ax} droop travel {:.3} m out of range", c.droop));
                c.droop = c.droop.clamp(0.02, 0.15);
            }
            if self.geo[i].kind == SuspKind::None {
                note(format!("{ax} suspension geometry missing"));
            }
        }
        if !(90.0..=1080.0).contains(&self.steer_lock_deg) {
            note(format!("steer lock {:.0} deg out of range", self.steer_lock_deg));
            self.steer_lock_deg = 360.0;
        }
        if !(4.0..=30.0).contains(&self.steer_ratio.abs()) {
            note(format!("steer ratio {:.2} out of range", self.steer_ratio));
            self.steer_ratio = 14.0;
        }
        if self.limiter_rpm > 0.0 && self.limiter_rpm < 100.0 {
            note(format!("rev limiter {:.0} rpm: looks like thousands of rpm (a unit slip)", self.limiter_rpm));
        }
        if !(1000.0..=22000.0).contains(&self.limiter_rpm) {
            note(format!("rev limiter {:.0} out of range", self.limiter_rpm));
            self.limiter_rpm = 7000.0;
        }
        if !(300.0..=3000.0).contains(&self.idle_rpm) {
            self.idle_rpm = 900.0;
        }
        if self.gears.is_empty() {
            note("no forward gears".into());
            self.gears = vec![3.2, 2.1, 1.5, 1.2, 1.0, 0.85];
        }
        if !(0.8..=12.0).contains(&self.final_drive) {
            note(format!("final drive {:.2} out of range", self.final_drive));
            self.final_drive = 4.0;
        }
        if self.reverse <= 0.0 {
            self.reverse = self.gears[0];
        }
        if !(0.2..=0.8).contains(&self.cg_front) {
            self.cg_front = 0.5;
        }
        if !(300.0..=4000.0).contains(&self.mass) {
            self.mass = 1200.0;
        }
    }

    /// kg of fuel the setup carries
    pub fn fuel_mass(&self) -> f32 {
        self.fuel_l * self.kg_per_l
    }

    /// Road-wheel angle at full lock, degrees.
    pub fn wheel_lock_deg(&self) -> f32 {
        self.steer_lock_deg / self.steer_ratio.abs()
    }
}

/// A tyre's grip, from its .tyre file (TyresData.proto TyresModelData): the
/// game's own brush-model numbers, of which a peak-friction curve uses the
/// peak friction at a reference load, the load sensitivity and the peak
/// slip angle.
#[derive(Clone, Copy, Debug)]
pub struct TyreModel {
    /// f1 Dy0 / f2 Dx0: peak lateral / longitudinal friction at Fz0
    pub dy0: f32,
    pub dx0: f32,
    /// f3 lsExpY / f4 lsExpX: load sensitivity exponents (grip ~ Fz^ls)
    pub ls_y: f32,
    pub ls_x: f32,
    /// f5 Fz0: reference load per tyre (N)
    pub fz0: f32,
    /// f6 friction_limit_angle: slip angle of peak lateral force (deg)
    pub peak_deg: f32,
    /// the whole compound as the game's tyre model runs it (sctm.rs)
    pub sctm: Option<crate::sctm::Sctm>,
}

impl TyreModel {
    /// Peak lateral friction of one tyre at load `fz` (N).
    ///
    /// The game's own (ksTyreModel, verified in the exe): at load the
    /// compound stores K = D0 Fz0 / Fz0^ls, and its friction function is
    /// mu(Fz) = K Fz^ls / Fz - i.e. D0 (Fz / Fz0)^(ls - 1). On top the
    /// runtime applies thermal grip, 1 / (1 + |p - p_ideal| k), the wear
    /// curve and 1 / (1 + 0.2 clamp(x / 100)), all ~1 for a fresh tyre at
    /// temperature.
    pub fn mu_y(&self, fz: f32) -> f32 {
        let ls = if self.ls_y > 0.3 && self.ls_y <= 1.2 { self.ls_y } else { 0.85 };
        (self.dy0 * (fz.max(50.0) / self.fz0).powf(ls - 1.0)).clamp(0.4, 3.0)
    }

    pub fn mu_x(&self, fz: f32) -> f32 {
        // the game: Dx0 == 0 means 1.2 x Dy0
        let d = if self.dx0 > 0.3 { self.dx0 } else { self.dy0 * 1.2 };
        let ls = if self.ls_x > 0.3 && self.ls_x <= 1.2 { self.ls_x } else { 0.85 };
        (d * (fz.max(50.0) / self.fz0).powf(ls - 1.0)).clamp(0.4, 3.0)
    }

    /// Peak slip angle, radians (4..15 degrees).
    pub fn peak(&self) -> f32 {
        (if self.peak_deg > 1.0 { self.peak_deg } else { 8.0 }).clamp(4.0, 15.0).to_radians()
    }
}

// ---- pit stop tyre choices (pits.rs) ----

/// One .tyre as a pit stop fits it: the grip model and the thermal data,
/// read the way Physics::read reads the car's own.
pub fn read_tyre(vfs: &mut Vfs, path: &str) -> Option<(TyreModel, Option<crate::tyretherm::Data>)> {
    let k = vfs.find(path, None)?;
    let td = vfs.read(&k);
    let (a, b) = sub(&td, 0, td.len(), 4)?;
    let g = |f: u32| f32_of(&td, a, b, f);
    let m = TyreModel {
        dy0: g(1).unwrap_or(0.0),
        dx0: g(2).unwrap_or(0.0),
        ls_y: g(3).unwrap_or(0.0),
        ls_x: g(4).unwrap_or(0.0),
        fz0: g(5).unwrap_or(0.0),
        peak_deg: g(6).unwrap_or(0.0),
        sctm: crate::sctm::Sctm::from_compound(&td),
    };
    let th = crate::tyretherm::Data::read(&td, &mut |c| read_curve_path(vfs, c));
    (m.dy0 > 0.3 && m.fz0 > 100.0).then_some((m, th))
}

/// The tyres the car may fit: presets/*.compatibletyres f2 {1 compound
/// (PhysicsTyreCompound), 2 front .tyre, 3 rear .tyre}, in order (the
/// setups' alignment f7 indexes it: the M4 GT3's 0 slicks, 1 wets). Else
/// the CarData's own f10 / f11.
pub fn compatible_tyres(vfs: &mut Vfs, car_data: &str) -> Vec<(u32, [String; 2])> {
    let mut out = Vec::new();
    // the fitted rim's list (setup_tyres; EVOVIEW_TYRE_LIST_OWN=1: the old
    // first own list)
    if let Some(k) = rim_tyre_list_key(vfs) {
        let d = vfs.read(&k);
        out = compound_list(&d).into_iter().filter(|(_, t)| !t[0].is_empty() && !t[1].is_empty()).collect();
        if !out.is_empty() {
            return out;
        }
    }
    for k in vfs.list("presets", "compatibletyres") {
        let d = vfs.read(&k);
        fields(&d, 0, d.len(), |f, v| {
            let (2, Some((a, b))) = (f, v.range()) else { return };
            let (mut kind, mut t) = (0u32, [String::new(), String::new()]);
            fields(&d, a, b, |g, w| match (g, w) {
                (1, Val::Varint(x)) => kind = x as u32,
                (2, Val::Bytes(x, y)) => t[0] = text(&d, (x, y)),
                (3, Val::Bytes(x, y)) => t[1] = text(&d, (x, y)),
                _ => {}
            });
            if !t[0].is_empty() && !t[1].is_empty() {
                out.push((kind, t));
            }
        });
        if !out.is_empty() {
            return out;
        }
    }
    let d = vfs.read(car_data);
    let mut t = [String::new(), String::new()];
    fields(&d, 0, d.len(), |f, v| match (f, v.range()) {
        (10, Some(r)) if t[0].is_empty() => t[0] = text(&d, r),
        (11, Some(r)) if t[1].is_empty() => t[1] = text(&d, r),
        _ => {}
    });
    if !t[0].is_empty() && !t[1].is_empty() {
        out.push((21, t));
    }
    out
}

#[cfg(test)]
#[path = "tyreradxc.rs"]
mod tyreradxc;

/// Schema-coverage harness: which data fields change anything evoview loads.
///
/// `SCHEMA_MANIFEST=<file> SCHEMA_OUT=<file> cargo test --release
/// schema_coverage -- --ignored`. Each manifest line is
/// `car \t group \t variant \t (key \t replacement file)+`; the first variant of
/// a group is its "base" (the file round-tripped unchanged), the rest are
/// edits of one field. Every variant swaps its file into the car's Vfs and
/// fingerprints what the car load produces: the Physics (normal, each
/// performance mode, EVOVIEW_NO_SETUP=1), the aero (lapsim::aero_full /
/// aero_maps), the pit-stop car (pits::PitCar::load) and the setup page
/// (setup::sheet_for). Output per variant: the passes that differ from the group's
/// base and the text around the first difference.
/// (L:/evoview_work/q/agents/schema/cov.py writes the manifests.)
#[cfg(test)]
mod schema_cov {
    use super::*;

    fn fingerprint(vfs: &mut Vfs) -> Vec<(String, String)> {
        let mut out = Vec::new();
        crate::envc::remove_var("EVOVIEW_NO_SETUP");
        let Some(p) = Physics::read(vfs) else {
            out.push(("phys".into(), "None".into()));
            return out;
        };
        out.push(("phys".into(), format!("{p:?}")));
        for m in 1..p.perf_modes {
            let mut q = p.clone();
            apply_perf_mode(vfs, &mut q, m);
            out.push((format!("mode{m}"), format!("{q:?}")));
        }
        out.push(("aero".into(), format!("{:?} {:?}", crate::lapsim::aero_full(vfs, &p), crate::lapsim::aero_maps(vfs, &p))));
        let pc = crate::pits::PitCar::load(vfs, &p);
        out.push(("pits".into(), format!("{} {} {} {:?} {} {:?} {:?} {:?} {:?} {:?} {}", pc.max_fuel, pc.kg_per_l, pc.fuel, pc.fitted, pc.single, pc.psi, pc.setup_psi, pc.arb, pc.aero_now, pc.aero_lim, pc.compounds.len())));
        out.push(("sheet".into(), format!("{:?}", crate::setup::sheet_for(vfs, &p, &[], None))));
        crate::envc::set_var("EVOVIEW_NO_SETUP", "1");
        out.push(("nosetup".into(), format!("{:?}", Physics::read(vfs))));
        crate::envc::remove_var("EVOVIEW_NO_SETUP");
        out
    }

    fn context(a: &str, b: &str) -> String {
        let (a, b) = (a.as_bytes(), b.as_bytes());
        let i = a.iter().zip(b).position(|(x, y)| x != y).unwrap_or(a.len().min(b.len()));
        let s = String::from_utf8_lossy(&a[i.saturating_sub(90)..(i + 30).min(a.len())]).into_owned();
        let t = String::from_utf8_lossy(&b[i..(i + 30).min(b.len())]).into_owned();
        format!("{} || {}", s, t).replace(['\t', '\n', '\r'], " ")
    }

    #[test]
    #[ignore]
    fn schema_coverage() {
        let Ok(man) = std::env::var("SCHEMA_MANIFEST") else { return };
        let out_path = std::env::var("SCHEMA_OUT").expect("SCHEMA_OUT");
        let pkg_path = std::env::var("SCHEMA_PKG").unwrap_or_else(|_| "K:/SteamLibrary/steamapps/common/Assetto Corsa EVO/content.kspkg".into());
        let mut out = std::io::BufWriter::new(std::fs::File::create(&out_path).unwrap());
        use std::io::Write;
        let (mut cur_car, mut cur_group) = (String::new(), String::new());
        let mut vfs: Option<Vfs> = None;
        let mut base: Vec<(String, String)> = Vec::new();
        for line in std::fs::read_to_string(&man).unwrap().lines() {
            let c: Vec<&str> = line.split('\t').collect();
            if c.len() < 5 {
                continue;
            }
            let (car, group, variant) = (c[0], c[1], c[2]);
            if car != cur_car {
                let own = format!("content\\cars\\{}\\", car.to_lowercase());
                let pkg = crate::pkg::Package::open_filtered(std::path::Path::new(&pkg_path), &[own.as_str(), "content\\cars\\common_phsx\\"]).unwrap();
                vfs = Some(Vfs::package(pkg, car));
                cur_car = car.to_string();
                cur_group.clear();
            }
            let v = vfs.as_mut().unwrap();
            // one or more (key, replacement) pairs, all swapped in at once
            let mut origs = Vec::new();
            for pair in c[3..].chunks(2).filter(|p| p.len() == 2) {
                let k = pair[0].replace('\\', "/").to_lowercase();
                origs.push((k.clone(), v.read(&k)));
                v.put_key(&k, std::fs::read(pair[1]).unwrap());
            }
            let fp = fingerprint(v);
            for (k, o) in origs.into_iter().rev() {
                v.put_key(&k, o);
            }
            if group != cur_group {
                base = fp;
                cur_group = group.to_string();
                writeln!(out, "{group}\t{variant}\tBASE\t").unwrap();
                continue;
            }
            let mut hit = Vec::new();
            let mut ctx = String::new();
            for (name, s) in &fp {
                match base.iter().find(|(n, _)| n == name) {
                    Some((_, b)) if b == s => {}
                    Some((_, b)) => {
                        if ctx.is_empty() {
                            ctx = context(b, s);
                        }
                        hit.push(name.clone());
                    }
                    None => hit.push(format!("{name}(new)")),
                }
            }
            writeln!(out, "{group}\t{variant}\t{}\t{ctx}", if hit.is_empty() { "-".to_string() } else { hit.join(",") }).unwrap();
            out.flush().unwrap();
        }
    }
}
