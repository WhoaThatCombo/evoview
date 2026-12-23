//! Numeric cross-check of the force-feedback chain against the game's
//! 20261209 code, transcribed here line by line from the decompile (test
//! only; the 20260907 addresses in brackets).
//!
//! The rack torque (what getFFB reads):
//!   - each front suspension keeps a per-step accumulator (vt+0x38: DW
//!     0x1426a2e10 -> susp+0x6b0, DW coilover 0x1426c5b30 +0x6b0, strut
//!     0x1426acc70 +0x628, strut multilink 0x1426b44d0 +0x6c8, multilink-new
//!     0x1426c0ab0 +0x498), zeroed by vt+0xb8 (DW 0x1426a3c40 [0x142413280])
//!     at the start of the step;
//!   - vt+0x20 addForceAtPos(F, P, flag) (DW 0x1426a1500, DW coilover
//!     0x1426c3b60, strut 0x1426ab590, strut multilink 0x1426b2660,
//!     multilink-new 0x1426bed00) hands F at P to the hub body (vt+0x178)
//!     and, with the flag, adds ((P - a) x F) . d about the axis (a, d) of
//!     vt+0xb0 - the strut and strut multilink compile it as acc - (the
//!     same product with its terms swapped), transcribed as written;
//!   - vt+0x28 addTorque(T) (0x1426a1870, 0x1426c3ed0, 0x1426ab920,
//!     0x1426b29f0, 0x1426bf070) hands T to the hub body (vt+0x180) and
//!     always adds T . d;
//!   - vt+0xb0, the axis, from the live bodies each call (hub = susp+0x10,
//!     chassis = susp+0x08, body vt+0x70 = local -> world): DW 0x1426a2c70
//!     / DW coilover 0x1426c5990 hub(+0x4a8 tyreTop), hub(+0x4c0
//!     tyreBottom); strut 0x1426acad0 chassis(+0x528 carStrut),
//!     hub(+0x4a8 tyreBottomWB); strut multilink 0x1426b4210 chassis(+0x580
//!     carStrut) and the closest approach (0x142695e40) of hub(+0x4b8
//!     tyreBottomWB) - chassis(mid +0x5b0 / +0x5c8 carBottomWBF / R) and
//!     hub(+0x500 tyreThrustArm) - chassis(mid +0x5f8 / +0x610 carThrustBall
//!     1 / 2); multilink-new 0x1426c0750 the closest approaches of the
//!     upper list (+0x408) and the lower (+0x420), first two records each
//!     (tyre ball on the hub at +0, body ball on the chassis at +0x18,
//!     records 0x48 apart). d = (p1 - p2) / |p1 - p2| (the upper point
//!     first), a = (p1 + p2) x 0.5;
//!   - the callers: the tyre force step FUN_14261ca80 [0x14236b450] calls
//!     vt+0x20(F = tyre+0x3d0, the road-plane force it hands the hub, P =
//!     tyre+0x690 the contact, flag 1) when tyre+0xaa8 == 0 [Sept: car
//!     +0x8cf0 == 0] and then vt+0x28(Mz (local_138) x tyre+0x6a8, the
//!     normal the probes hand on); the main step FUN_142624350 calls
//!     vt+0x20 with the load x normal and flag 0 (not in the rack), and
//!     vt+0x28 with (brake + handbrake + electric torque) x the spin axis
//!     only when tyre+0xaa8 == 1 (a mode with no writer in the decompile;
//!     the player's car is taken as mode 0, as evoview always was).
//!
//! The chain (constants read from the 20261209 file image, py/consts.py):
//!   - getFFB 0x142467ef0 [0x142225f30];
//!   - updateFFB 0x14246f6f0 [0x14222d070], with the rack stop
//!     0x142478920 [0x142235590] (checked in the disassembly) and the
//!     fade-in;
//!   - InputManager::setFF 0x142337170 [0x1420f9160] and
//!     DirectInputDevice::setFF 0x14236e8f0 [0x14212f0b0];
//!   - the road effects FUN_14246fd20 [0x14222d4f0] and the device's
//!     offset 0x142368200 [0x142128e70].
//!
//! `cargo test --release ffbxc` (synthetic: axis, chain, effects, flat
//! spots); `cargo test --release ffbxc -- --ignored --nocapture` drives
//! every car (needs the game's content.kspkg; EVOVIEW_PKG overrides the
//! path; EVOVIEW_XCHECK_CARS=a,b limits the cars).

use super::{Controls, KpDef, RackRec, RigCar, DT};
use crate::proto::fields;
use crate::trackdrive::Ground;
use glam::{DMat3, DVec3, Mat3, Quat, Vec3};

// ---- 20261209 constants (.rdata unless noted)
/// DAT_1435148c0, the physics step getFFB / updateFFB divide by
const G_DT: f32 = 0.003;
/// DAT_14348f5ec, the steer rate's low-pass
const G_RATE_LP: f32 = 0.2;
/// DAT_143481080, the damping's wheel-speed cap
const G_DAMP_CAP: f32 = 60.0;
/// DAT_1460358d0, DAT_1434916f8
const G_DAMP_W: f64 = 1.0800000429153442;
const G_HALF: f64 = 0.5;
/// DAT_1434916e4
const G_OUT: f32 = 0.9;
/// DAT_14357b864, DAT_146035960, DAT_146035830 (flat spots, blisters)
const G_FLAT_W: f32 = 7.0;
const G_FLAT_P: f32 = 12.566_360;
const G_BLISTER: f64 = 0.003000000026077032;
/// DAT_143481054 (f32) / DAT_143594a88 (f64): 3.6
const G_KMH: f32 = 3.6;
const G_KMH_D: f64 = 3.5999999046325684;
/// DAT_14349a694, DAT_14673bcc0 (.data), DAT_14673bcc4 (.data)
const G_REV_KMH: f32 = 5.0;
const G_REV_FLOOR: f32 = 0.25;
const G_REV_DAMPER: f32 = 0.7;
/// DAT_143481064, DAT_1434c27f8: the damper's 10 km/h and parked 0.7
const G_DAMPER_KMH: f32 = 10.0;
const G_DAMPER_PARK: f32 = 0.7;
/// DAT_1435c36d8, DAT_146035814, DAT_1434982d4, DAT_1434b22bc, DAT_14673bcb4
const G_LOAD_FAST: f32 = 0.04;
const G_LOAD_SLOW: f32 = 0.0006;
/// the rack stop: DAT_14603583c, DAT_14603581c, DAT_14349acb4, DAT_14349a650
const G_STOP_AT: f32 = 0.94;
const G_STOP_RAMP: f32 = 0.06;
const G_STOP_K: f32 = 40.0;
const G_STOP_RATE: f32 = 1.8;
/// DAT_1434b22dc
const G_DI: f32 = 10000.0;
/// the switches (.data / .bss, read by these functions only): DAT_14673bcb0
/// = 1 (no +1 bias), DAT_14673bcb1 = 1 (the rate low-passed),
/// DAT_14673bcb2 = 1 (the reverse fade), DAT_14743c0f2 = 0 (bss, no
/// writer: no load normaliser), DAT_14743c0f3 = 0 (bss, no writer: no slew)
const G_BIAS_OFF: bool = true;
const G_RATE_SMOOTH: bool = true;
const G_REV_ON: bool = true;
const G_LOAD_NORM: bool = false;
const G_SLEW_ON: bool = false;
/// the closest-approach helper's epsilon, DAT_146035820
const G_EPS: f64 = 1e-6;

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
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

// =====================================================================
// The rack: the game's suspensions
// =====================================================================

type D3 = [f64; 3];

fn d3(v: Vec3) -> D3 {
    [v.x as f64, v.y as f64, v.z as f64]
}

/// An ODE body as vt+0x70 sees it: local -> world.
#[derive(Clone, Copy)]
struct GBody {
    pos: DVec3,
    rot: DMat3,
}

impl GBody {
    fn of(pos: Vec3, rot: Mat3) -> GBody {
        GBody { pos: pos.as_dvec3(), rot: DMat3::from_cols(rot.x_axis.as_dvec3(), rot.y_axis.as_dvec3(), rot.z_axis.as_dvec3()) }
    }
    /// vt+0x70
    fn to_world(&self, p: D3) -> D3 {
        let w = self.pos + self.rot * DVec3::from_array(p);
        w.to_array()
    }
}

/// FUN_142695e40: the midpoint of the closest approach of the lines
/// p2 - p3 and p4 - p5, as written.
fn g_closest(p2: D3, p3: D3, p4: D3, p5: D3) -> D3 {
    let d13 = G_HALF;
    let mut d4 = p2[0] - p4[0];
    let mut d16 = p2[1] - p4[1];
    let d5 = p2[2] - p4[2];
    let d6 = p3[0] - p2[0];
    let d7 = p3[1] - p2[1];
    let d8 = p3[2] - p2[2];
    let d9 = p5[0] - p4[0];
    let d10 = p5[1] - p4[1];
    let d11 = p5[2] - p4[2];
    let mut d15 = d7 * d7 + d6 * d6 + d8 * d8;
    let d1 = d10 * d7 + d9 * d6 + d11 * d8;
    let d2 = d10 * d10 + d9 * d9 + d11 * d11;
    let d3 = d16 * d7 + d4 * d6 + d5 * d8;
    let d12 = d2 * d15 - d1 * d1;
    d4 = d16 * d10 + d4 * d9 + d5 * d11;
    if d12.abs() <= G_EPS {
        d15 = 0.0;
        if d2 <= G_EPS {
            d16 = 0.0;
        } else {
            d16 = d4 / d2;
            d15 = 0.0;
        }
    } else {
        d16 = (d15 * d4 - d1 * d3) / d12;
        d15 = (d1 * d4 - d2 * d3) / d12;
    }
    [
        (d6 * d15 + p2[0] + d9 * d16 + p4[0]) * G_HALF,
        (d7 * d15 + p2[1] + d10 * d16 + p4[1]) * d13,
        (d8 * d15 + p2[2] + d16 * d11 + p4[2]) * d13,
    ]
}

/// The game's front suspension as its loader leaves it: the points in
/// their bodies' frames (data convention, left wheel mirrored), the rim
/// offset applied where the loader applies it.
#[derive(Clone, Debug)]
enum GSusp {
    /// DW (CarData geometry f2) and DW coilover (f8): tyreTop, tyreBottom
    Dw { coil: bool, top: D3, bottom: D3 },
    /// strut (f3): carStrut, tyreBottomWB
    Strut { car_strut: D3, tyre_bottom: D3 },
    /// strut multilink (f9)
    StrutMl { car_strut: D3, tyre_bottom: D3, wbf: D3, wbr: D3, tyre_thrust: D3, tb1: D3, tb2: D3 },
    /// multilink-new (f7): the upper and lower lists' first two (tyre,
    /// body) records
    MlNew { upper: [(D3, D3); 2], lower: [(D3, D3); 2] },
}

impl GSusp {
    fn name(&self) -> &'static str {
        match self {
            GSusp::Dw { coil: false, .. } => "DW",
            GSusp::Dw { coil: true, .. } => "DW-coil",
            GSusp::Strut { .. } => "strut",
            GSusp::StrutMl { .. } => "strut-ML",
            GSusp::MlNew { .. } => "ML-new",
        }
    }

    fn mirrored(&self) -> GSusp {
        let m = |p: D3| [-p[0], p[1], p[2]];
        let mp = |(a, b): (D3, D3)| (m(a), m(b));
        match self.clone() {
            GSusp::Dw { coil, top, bottom } => GSusp::Dw { coil, top: m(top), bottom: m(bottom) },
            GSusp::Strut { car_strut, tyre_bottom } => GSusp::Strut { car_strut: m(car_strut), tyre_bottom: m(tyre_bottom) },
            GSusp::StrutMl { car_strut, tyre_bottom, wbf, wbr, tyre_thrust, tb1, tb2 } => GSusp::StrutMl {
                car_strut: m(car_strut),
                tyre_bottom: m(tyre_bottom),
                wbf: m(wbf),
                wbr: m(wbr),
                tyre_thrust: m(tyre_thrust),
                tb1: m(tb1),
                tb2: m(tb2),
            },
            GSusp::MlNew { upper, lower } => GSusp::MlNew { upper: upper.map(mp), lower: lower.map(mp) },
        }
    }

    /// vt+0xb0: (point, direction)
    fn vt_b0(&self, chassis: &GBody, hub: &GBody) -> (D3, D3) {
        let (p1, p2) = match self {
            GSusp::Dw { top, bottom, .. } => (hub.to_world(*top), hub.to_world(*bottom)),
            GSusp::Strut { car_strut, tyre_bottom } => (chassis.to_world(*car_strut), hub.to_world(*tyre_bottom)),
            GSusp::StrutMl { car_strut, tyre_bottom, wbf, wbr, tyre_thrust, tb1, tb2 } => {
                let top = chassis.to_world(*car_strut);
                let a = hub.to_world(*tyre_bottom);
                let mid = |x: D3, y: D3| [(x[0] + y[0]) * G_HALF, (x[1] + y[1]) * G_HALF, (x[2] + y[2]) * G_HALF];
                let b = chassis.to_world(mid(*wbf, *wbr));
                let c = hub.to_world(*tyre_thrust);
                let d = chassis.to_world(mid(*tb1, *tb2));
                (top, g_closest(a, b, c, d))
            }
            GSusp::MlNew { upper, lower } => {
                let ball = |l: &[(D3, D3); 2]| g_closest(hub.to_world(l[0].0), chassis.to_world(l[0].1), hub.to_world(l[1].0), chassis.to_world(l[1].1));
                (ball(upper), ball(lower))
            }
        };
        let (d4, d5, d6) = (p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]);
        let len = (d5 * d5 + d4 * d4 + d6 * d6).sqrt();
        let k = 1.0 / len;
        let dir = [k * d4, k * d5, k * d6];
        let pt = [(p1[0] + p2[0]) * G_HALF, (p1[1] + p2[1]) * G_HALF, (p1[2] + p2[2]) * G_HALF];
        (pt, dir)
    }

    /// vt+0x20 with flag 1: the accumulator's change for F at P
    fn vt_20(&self, acc: f64, f: D3, p: D3, chassis: &GBody, hub: &GBody) -> f64 {
        let (a, d) = self.vt_b0(chassis, hub);
        let (l68, s60, l58) = (a[0], a[1], a[2]);
        let (l50, s48, l40) = (d[0], d[1], d[2]);
        match self {
            // 0x1426a1500 / 0x1426c3b60 / 0x1426bed00
            GSusp::Dw { .. } | GSusp::MlNew { .. } => {
                ((p[1] - s60) * f[2] - (p[2] - l58) * f[1]) * l50 + ((p[2] - l58) * f[0] - (p[0] - l68) * f[2]) * s48 + ((p[0] - l68) * f[1] - (p[1] - s60) * f[0]) * l40 + acc
            }
            // 0x1426ab590 / 0x1426b2660
            GSusp::Strut { .. } | GSusp::StrutMl { .. } => {
                acc - (((p[0] - l68) * f[2] - (p[2] - l58) * f[0]) * s48 + ((p[2] - l58) * f[1] - (p[1] - s60) * f[2]) * l50 + ((p[1] - s60) * f[0] - (p[0] - l68) * f[1]) * l40)
            }
        }
    }

    /// vt+0x28: T . d added
    fn vt_28(&self, acc: f64, t: D3, chassis: &GBody, hub: &GBody) -> f64 {
        let (_, d) = self.vt_b0(chassis, hub);
        d[1] * t[1] + d[0] * t[0] + d[2] * t[2] + acc
    }
}

/// The car's raw front geometry, read as the game's loaders read it
/// (independent of carphys::read_geometry).
/// `caster`: the setup's front caster (m), which the setup apply
/// (20261209 FUN_1424747c0) writes over the top point's z: tyreTop on the
/// double wishbones, carStrut on the struts (see squatxc_caster)
fn game_front(d: &[u8], caster: Option<f64>) -> Result<GSusp, String> {
    let sub = |a: usize, b: usize, want: u32| {
        let mut out = None;
        fields(d, a, b, |f, x| {
            if f == want && out.is_none() {
                out = x.range();
            }
        });
        out
    };
    let getf = |a: usize, b: usize, want: u32| {
        let mut out = 0.0f32;
        fields(d, a, b, |f, x| {
            if f == want {
                if let crate::proto::Val::F32(v) = x {
                    out = v;
                }
            }
        });
        out
    };
    // a missing point is the proto's default instance: (0, 0, 0)
    let v3 = |r: Option<(usize, usize)>| -> D3 { r.map_or([0.0; 3], |(a, b)| [getf(a, b, 1) as f64, getf(a, b, 2) as f64, getf(a, b, 3) as f64]) };
    let (sa, sb) = sub(0, d.len(), 2).ok_or("no SuspensionsData")?;
    let (ga, gb) = sub(sa, sb, 40).ok_or("no suspension_geometry_front")?;
    let rim = sub(ga, gb, 1).map_or(0.0, |(a, b)| getf(a, b, 6)) as f64;
    // "APPLYING RIM OFFSET": x -= rimOffset on every point of these
    let mv = |p: D3| [p[0] - rim, p[1], p[2]];
    let pt = |m: (usize, usize), f: u32| v3(sub(m.0, m.1, f));
    let top = |p: D3| caster.map_or(p, |z| [p[0], p[1], z]);
    if let Some(m) = sub(ga, gb, 2).map(|m| (m, false)).or_else(|| sub(ga, gb, 8).map(|m| (m, true))) {
        let (m, coil) = m;
        return Ok(GSusp::Dw { coil, top: top(mv(pt(m, 5))), bottom: mv(pt(m, 6)) });
    }
    if let Some(m) = sub(ga, gb, 9) {
        return Ok(GSusp::StrutMl {
            car_strut: top(mv(pt(m, 1))),
            tyre_bottom: mv(pt(m, 5)),
            wbf: mv(pt(m, 3)),
            wbr: mv(pt(m, 4)),
            tyre_thrust: mv(pt(m, 8)),
            tb1: mv(pt(m, 6)),
            tb2: mv(pt(m, 7)),
        });
    }
    if let Some(m) = sub(ga, gb, 3) {
        return Ok(GSusp::Strut { car_strut: top(mv(pt(m, 1))), tyre_bottom: mv(pt(m, 5)) });
    }
    if let Some((ma, mb)) = sub(ga, gb, 7) {
        // the loader: links (not the toe link) then arms, each filed by its
        // tyre ball's height - above the wheel centre upper, else lower
        let (mut up, mut lo) = (Vec::new(), Vec::new());
        let mut arms = Vec::new();
        fields(d, ma, mb, |f, x| {
            let Some(r) = x.range() else { return };
            match f {
                1 => {
                    let mut toe = false;
                    fields(d, r.0, r.1, |g, y| {
                        if g == 6 {
                            if let crate::proto::Val::Varint(v) = y {
                                toe = v != 0;
                            }
                        }
                    });
                    if !toe {
                        let (c, t) = (pt(r, 1), pt(r, 2));
                        if t[1] > 0.0 { up.push((t, c)) } else { lo.push((t, c)) }
                    }
                }
                2 => {
                    let (c1, c2, t) = (pt(r, 1), pt(r, 4), pt(r, 2));
                    arms.push((t, [(c1[0] + c2[0]) * 0.5, (c1[1] + c2[1]) * 0.5, (c1[2] + c2[2]) * 0.5]));
                }
                _ => {}
            }
        });
        for (t, c) in arms {
            if t[1] > 0.0 { up.push((t, c)) } else { lo.push((t, c)) }
        }
        if up.len() < 2 || lo.len() < 2 {
            return Err(format!("multilink-new with {} upper / {} lower links", up.len(), lo.len()));
        }
        return Ok(GSusp::MlNew { upper: [up[0], up[1]], lower: [lo[0], lo[1]] });
    }
    Err("front not DW / strut / multilink-new".into())
}

/// The game's rack contribution of one front tyre evaluation, from the
/// recorded state: vt+0x20(F, P, 1) then vt+0x28(Mz x n_raw).
fn game_contrib(s: &GSusp, r: &RackRec) -> f64 {
    let chassis = GBody::of(r.base, r.body_rot);
    let hub = GBody::of(r.hub, r.hub_rot);
    let acc = s.vt_20(0.0, d3(r.f), d3(r.p), &chassis, &hub);
    let t = [r.mz as f64 * r.n_raw.x as f64, r.mz as f64 * r.n_raw.y as f64, r.mz as f64 * r.n_raw.z as f64];
    s.vt_28(acc, t, &chassis, &hub)
}

/// The game's axis as evoview's (point, unit direction): the angle between
/// the directions (deg) and the distance of evoview's point from the game's
/// line (mm).
fn axis_gap(s: &GSusp, r: &RackRec) -> Option<(f64, f64)> {
    let (a, d) = r.axis?;
    let (ga, gd) = s.vt_b0(&GBody::of(r.base, r.body_rot), &GBody::of(r.hub, r.hub_rot));
    let (ga, gd) = (DVec3::from_array(ga), DVec3::from_array(gd));
    let (a, d) = (a.as_dvec3(), d.as_dvec3().normalize());
    // atan2, not acos: an f32 unit vector is 1 only to ~1e-7, and acos
    // near 1 turns that into ~0.03 deg
    let ang = d.cross(gd).length().atan2(d.dot(gd)).to_degrees();
    let w = a - ga;
    Some((ang, (w - gd * w.dot(gd)).length() * 1000.0))
}

/// A sinusoidally bumpy strip (+-15 mm, a 1.4 m by 2.6 m pattern) 360 m
/// long and 40 m wide along +z from z = -180: where the three probes
/// disagree and the normal they hand on is shorter than 1.
fn bumpy_strip() -> Ground {
    let s = 0.5f32;
    let (nx, nz) = (80usize, 720usize);
    let mut c = crate::track::Collision { surfaces: vec!["xc_asphalt".into()], ..Default::default() };
    for j in 0..=nz {
        for i in 0..=nx {
            let (x, z) = (-20.0 + i as f32 * s, -180.0 + j as f32 * s);
            let y = 0.015 * (x / 1.4 * std::f32::consts::TAU).sin() * (z / 2.6 * std::f32::consts::TAU).sin();
            c.verts.push([x, y, z]);
        }
    }
    for j in 0..nz {
        for i in 0..nx {
            let a = (j * (nx + 1) + i) as u32;
            let (b, d, e) = (a + 1, a + nx as u32 + 1, a + nx as u32 + 2);
            c.tris.push([a, d, b]);
            c.tris.push([b, d, e]);
            c.tri_surf.push(0);
            c.tri_surf.push(0);
        }
    }
    Ground::new(&c, &[])
}

/// The three runs the rack is recorded over: a 50 m pad circle with the
/// speed ramped from 30 km/h (20 s), a +-3 deg 0.5 Hz slalom at 100 km/h
/// (8 s) and a +-2 deg slalom over the bumpy strip at 60 km/h (5 s).
fn drive_runs(rc: &mut RigCar, pad: &Ground, bumpy: &Ground) -> Vec<(&'static str, Vec<RackRec>)> {
    let mut out = Vec::new();
    let mut acc = 0.0;
    let place = |rc: &mut RigCar, at: Vec3, kmh: f32, gear: i32| {
        rc.place(at, 0.0);
        rc.v = rc.forward() * (kmh / 3.6);
        for c in rc.c.iter_mut() {
            c.omega = kmh / 3.6 / 0.34;
        }
        rc.gear = gear;
    };
    let hold = |rc: &RigCar, kmh: f32| {
        let err = kmh / 3.6 - rc.speed();
        ((err * 0.5).clamp(0.0, 1.0), (-err * 0.3).clamp(0.0, 1.0))
    };
    // 1. circle
    place(rc, Vec3::new(0.0, 0.0, -60.0), 30.0, 2);
    rc.rack_rec = Some(Vec::new());
    let r0 = 50.0f32;
    let mut st = (rc.phys.wheelbase.max(2.0) / r0).min(rc.max_steer);
    for i in 0..(20.0 / DT) as usize {
        let t = i as f32 * DT;
        let (thr, brk) = hold(rc, 30.0 + 1.5 * t);
        let v = rc.speed().max(1.0);
        st = (st + 4.0 * (1.0 / r0 - rc.w.dot(rc.up()) / v) * DT).clamp(-rc.max_steer, rc.max_steer);
        let c = Controls { throttle: thr, brake: brk, steer: st / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        rc.step(&c, DT, pad, &mut acc);
    }
    out.push(("circle", rc.rack_rec.replace(Vec::new()).unwrap()));
    // 2. slalom
    place(rc, Vec3::new(0.0, 0.0, -150.0), 100.0, 3);
    rc.rack_rec = Some(Vec::new());
    for i in 0..(8.0 / DT) as usize {
        let t = i as f32 * DT;
        let deg = 3.0 * (std::f32::consts::TAU * 0.5 * t).sin();
        let (thr, brk) = hold(rc, 100.0);
        let c = Controls { throttle: thr, brake: brk, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        rc.step(&c, DT, pad, &mut acc);
    }
    out.push(("slalom", rc.rack_rec.replace(Vec::new()).unwrap()));
    // 3. bumps
    place(rc, Vec3::new(0.0, 0.0, -170.0), 60.0, 2);
    rc.rack_rec = Some(Vec::new());
    for i in 0..(5.0 / DT) as usize {
        let t = i as f32 * DT;
        let deg = 2.0 * (std::f32::consts::TAU * 0.5 * t).sin();
        let (thr, brk) = hold(rc, 60.0);
        let c = Controls { throttle: thr, brake: brk, steer: deg.to_radians() / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
        rc.step(&c, DT, bumpy, &mut acc);
    }
    out.push(("bumps", rc.rack_rec.take().unwrap()));
    out
}

#[derive(Default, Clone, Copy)]
struct Gap {
    n: usize,
    max: f64,
    sq: f64,
    scale: f64,
    ang: f64,
    off: f64,
    no_axis: usize,
}

impl Gap {
    fn add(&mut self, game: f64, ev: f64, ax: Option<(f64, f64)>) {
        let e = (ev - game).abs();
        self.n += 1;
        self.max = self.max.max(e);
        self.sq += e * e;
        self.scale = self.scale.max(game.abs());
        match ax {
            Some((a, o)) => {
                self.ang = self.ang.max(a);
                self.off = self.off.max(o);
            }
            None => self.no_axis += 1,
        }
    }
    fn rms(&self) -> f64 {
        (self.sq / self.n.max(1) as f64).sqrt()
    }
}

/// Every car's front tyre evaluations over the three runs, evoview's rack
/// contribution against the game's from the same recorded state; then the
/// same with the old axis / normal (EVOVIEW_FFB_AXIS_OLD / _NRAW_OLD).
#[test]
#[ignore]
fn ffbxc_rack() {
    let (pkg, cars) = fleet();
    let pad = super::flat_pad();
    let bumpy = bumpy_strip();
    let mut worst = (0.0f64, String::new());
    let mut fails = Vec::new();
    println!("FFBXC rack: car | front | links | run | evaluations | max |evoview - game| N m (rms) | max |game| N m | axis: max angle deg / offset mm || before: max N m, angle, offset");
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let Some(key) = crate::carphys::Physics::car_data_key(&mut vfs) else { continue };
        let d = vfs.read(&key);
        let caster = (crate::carphys::setup_caster_on() && !p.setup_source.is_empty()).then(|| super::squatxc::setup_caster(&vfs.read(&p.setup_source))).flatten();
        let gs = match game_front(&d, caster) {
            Ok(g) => g,
            Err(e) => {
                println!("FFBXC {car}: {e}");
                continue;
            }
        };
        // FR (ours 0) as the data, FL (ours 1) mirrored
        let gsk = [gs.clone(), gs.mirrored()];
        let mut runs_by = Vec::new();
        for old in [false, true] {
            let mut rc = new_rig(&p);
            rc.ffb_axis_old = old;
            rc.ffb_nraw_old = old;
            runs_by.push(drive_runs(&mut rc, &pad, &bumpy));
        }
        let links = runs_by[0][0].1.first().map_or(false, |r| r.links);
        for (ri, (run, recs)) in runs_by[0].iter().enumerate() {
            let mut g = Gap::default();
            for r in recs {
                g.add(game_contrib(&gsk[r.k], r), r.contrib as f64, axis_gap(&gsk[r.k], r));
            }
            let mut b = Gap::default();
            for r in &runs_by[1][ri].1 {
                b.add(game_contrib(&gsk[r.k], r), r.contrib as f64, axis_gap(&gsk[r.k], r));
            }
            println!("FFBXC {car} | {} | {} | {run} | {} | {:.3} ({:.3}) | {:.0} | {:.4} / {:.3}{} || {:.2}, {:.3}, {:.2}",
                gsk[0].name(), links, g.n, g.max, g.rms(), g.scale, g.ang, g.off,
                if g.no_axis > 0 { format!(" ({} bare Mz)", g.no_axis) } else { String::new() }, b.max, b.ang, b.off);
            // f32 world-frame products: allow 0.05 % of the rack's size + 0.5 N m
            if g.max > 0.5 + 5e-4 * g.scale {
                fails.push(format!("{car} {run}: {:.2} N m of {:.0}", g.max, g.scale));
            }
            if g.max > worst.0 {
                worst = (g.max, format!("{car} {run}"));
            }
        }
    }
    println!("FFBXC rack worst {:.3} N m ({})", worst.0, worst.1);
    assert!(fails.is_empty(), "rack differs from the game's: {fails:?}");
}

/// The explicit rig's axis (KpDef) against the game's vt+0xb0 on made-up
/// poses: the hub moved and tilted, the chassis rolled - each suspension
/// type, both sides.
#[test]
fn ffbxc_axis_synthetic() {
    let p = |x: f32, y: f32, z: f32| Vec3::new(x, y, z);
    // data convention: x inboard of the wheel centre
    let types: [(GSusp, KpDef); 4] = [
        (
            GSusp::Dw { coil: true, top: d3(p(0.12, 0.17, -0.02)), bottom: d3(p(0.08, -0.13, 0.01)) },
            KpDef::Hub { low: p(0.08, -0.13, 0.01), top: p(0.12, 0.17, -0.02) },
        ),
        (
            GSusp::Strut { car_strut: d3(p(0.13, 0.42, -0.05)), tyre_bottom: d3(p(0.05, -0.17, 0.0)) },
            KpDef::Strut { low: p(0.05, -0.17, 0.0), top: p(0.13, 0.42, -0.05) },
        ),
        (
            GSusp::StrutMl {
                car_strut: d3(p(0.13, 0.42, -0.05)),
                tyre_bottom: d3(p(0.05, -0.17, 0.02)),
                wbf: d3(p(0.41, -0.17, 0.32)),
                wbr: d3(p(0.39, -0.16, 0.30)),
                tyre_thrust: d3(p(0.06, -0.16, -0.05)),
                tb1: d3(p(0.40, -0.15, -0.35)),
                tb2: d3(p(0.42, -0.15, -0.33)),
            },
            KpDef::StrutMl { links: [(p(0.05, -0.17, 0.02), p(0.40, -0.165, 0.31)), (p(0.06, -0.16, -0.05), p(0.41, -0.15, -0.34))], top: p(0.13, 0.42, -0.05) },
        ),
        (
            GSusp::MlNew {
                upper: [(d3(p(0.10, 0.15, 0.05)), d3(p(0.35, 0.20, 0.25))), (d3(p(0.11, 0.16, -0.06)), d3(p(0.36, 0.19, -0.22)))],
                lower: [(d3(p(0.06, -0.14, 0.07)), d3(p(0.40, -0.12, 0.30))), (d3(p(0.07, -0.15, -0.08)), d3(p(0.41, -0.13, -0.28)))],
            },
            KpDef::MlNew {
                lo: [(p(0.06, -0.14, 0.07), p(0.40, -0.12, 0.30)), (p(0.07, -0.15, -0.08), p(0.41, -0.13, -0.28))],
                up: [(p(0.10, 0.15, 0.05), p(0.35, 0.20, 0.25)), (p(0.11, 0.16, -0.06), p(0.36, 0.19, -0.22))],
            },
        ),
    ];
    let body = Mat3::from_quat(Quat::from_rotation_y(0.4) * Quat::from_rotation_z(0.03) * Quat::from_rotation_x(-0.02));
    let hub_rot = body * Mat3::from_quat(Quat::from_rotation_y(0.12) * Quat::from_rotation_z(-0.02));
    let base = p(3.0, 0.35, -7.0);
    for (gs, kd) in &types {
        for side in 0..2 {
            let (gs, kd) = if side == 1 { (gs.mirrored(), kd.mirrored()) } else { (gs.clone(), *kd) };
            for bump in [-0.04f32, 0.0, 0.03] {
                let hub = base + body * p(0.0, bump, 0.0);
                let (ga, gd) = gs.vt_b0(&GBody::of(base, body), &GBody::of(hub, hub_rot));
                let (a, d) = kd.axis(hub, hub_rot, base, body).unwrap();
                let (ga, gd) = (DVec3::from_array(ga), DVec3::from_array(gd));
                assert!((d.as_dvec3() - gd).length() < 1e-5, "{} side {side} bump {bump}: dir {d:?} game {gd:?}", gs.name());
                assert!((a.as_dvec3() - ga).length() < 1e-5, "{} side {side} bump {bump}: point {a:?} game {ga:?}", gs.name());
                // and the moment through both, a force at a contact below
                let r = RackRec {
                    t: 0.0,
                    k: side,
                    links: false,
                    p: hub + body * p(0.01, -0.31, 0.02),
                    f: body * p(2500.0, 0.0, -900.0),
                    mz: 45.0,
                    n: body * Vec3::Y,
                    n_raw: body * Vec3::Y * 0.98,
                    hub,
                    hub_rot,
                    base,
                    body_rot: body,
                    steer: 0.0,
                    axis: Some((a, d)),
                    contrib: 0.0,
                };
                let ev = (r.p - a).cross(r.f).dot(d) + r.mz * d.dot(r.n_raw);
                let g = game_contrib(&gs, &r);
                assert!((ev as f64 - g).abs() < 1e-2, "{}: {ev} game {g}", gs.name());
            }
        }
    }
    // the helper itself against carphys::closest_mid
    let (a0, a1, b0, b1) = (p(0.1, -0.2, 0.3), p(0.5, -0.1, 0.35), p(0.12, -0.18, -0.1), p(0.45, -0.15, -0.3));
    let g = DVec3::from_array(g_closest(d3(a0), d3(a1), d3(b0), d3(b1)));
    assert!((crate::carphys::closest_mid(a0, a1, b0, b1).as_dvec3() - g).length() < 1e-6);
}

// =====================================================================
// The chain: getFFB, updateFFB, rack stop, setFF, the device
// =====================================================================

/// The car's FFB state (20261209 car offsets).
#[derive(Clone, Copy, Default)]
struct GFfb {
    /// +0x8f8c the rack low-passed, +0x908c the last steer, +0x8a68 the
    /// rate low-passed, +0x907c the flat-spot phase
    rack_lp: f32,
    steer_prev: f32,
    rate_lp: f32,
    phase: f32,
    /// +0x8a6c / +0x8a70 the load normaliser's fast and slow means
    load_fast: f32,
    load_slow: f32,
    /// +0x8a7c the slew's last, +0x8a80 its flag
    slew_prev: f32,
    slew_flag: bool,
    /// +0x8ab4 the stop's last steer, +0x92b8 the fade-in time
    stop_prev: f32,
    fade_t: f32,
}

/// What getFFB / updateFFB read each step.
#[derive(Clone, Copy, Default)]
struct GIn {
    /// both front suspensions' vt+0x38 (FL, FR)
    rack: [f64; 2],
    /// car+0x3c4: the wheel over its lock, -1..1, + right
    steer: f32,
    /// the front tyres' spin (tyre+0x3b8) and loads (tyre+0x398), FL FR
    w: [f64; 2],
    load: [f64; 2],
    /// tyre+0x518 all four, tyre+0x528 the fronts
    blister: [f64; 4],
    flat: [f64; 2],
    /// car+0x8d94 |velocity| m/s; the chassis' velocity in its frame, z
    v: f32,
    vz: f64,
}

/// The car's and the player's settings the chain reads.
#[derive(Clone, Copy)]
struct GSet {
    /// the provider's +0xc rack low-pass
    k: f32,
    /// PhysicsEngine +0x48 dynamic damping, +0x430 the flat-spot gain,
    /// +0x68 / +0x6c the low-speed fade
    damping: f32,
    vib: f32,
    fade_kmh: f32,
    fade_floor: f32,
    /// car+0x4ac (ffMult x 0.001), +0x8ab0 gamma
    ff: f32,
    gamma: f32,
    /// the provider's vt+0x30 min damper; the device settings' +0x10 gain,
    /// +0x20 damper gain; DAT_14673a1ac the per-car gain
    min_damper: f32,
    gain: f32,
    damper_gain: f32,
    custom: f32,
}

/// FUN_142a580f0
fn g_saw(x: f32, p: f32) -> f32 {
    ((x - (x / p) as i32 as f32 * p) - p * 0.5) / (p * 0.5)
}

fn g_sgn(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// getFFB 0x142467ef0
fn g_get_ffb(st: &mut GFfb, s: &GSet, i: &GIn) -> f32 {
    // (float)(vt38(susp[0]) + vt38(susp[1]))
    let r = (i.rack[0] + i.rack[1]) as f32;
    let f6 = (st.rack_lp - r) * s.k + r;
    let mut f14 = (i.steer - st.steer_prev) / G_DT;
    st.rack_lp = f6;
    let d7 = (i.w[0] + i.w[1]).abs() * G_DAMP_W * G_HALF;
    let a17 = d7 as f32;
    if !G_RATE_SMOOTH {
        f14 = f14 * s.damping * a17;
    } else {
        f14 = (f14 - st.rate_lp) * G_RATE_LP + st.rate_lp;
        st.rate_lp = f14;
        f14 = f14 * s.damping * if G_DAMP_CAP < a17 { G_DAMP_CAP } else { a17 };
    }
    st.steer_prev = i.steer;
    let f24 = -(f6 + f14) * G_OUT;
    let mut a25 = f24;
    let bmax = i.blister[2].max(i.blister[3]).max(i.blister[0].max(i.blister[1]));
    let a12 = i.flat[1].max(i.flat[0]) as f32;
    let a19 = (bmax * G_BLISTER) as f32;
    let f15 = (i.w[0].abs() + i.w[1].abs()) as f32;
    let m = if a19 > a12 { a19 } else { a12 };
    let ph = f15 * G_DT + st.phase;
    st.phase = ph;
    if G_FLAT_W < f15 {
        let d = i.load[1] + i.load[0];
        let saw = g_saw(ph, G_FLAT_P);
        let f = ((saw * m * s.vib) as f64 * d * G_HALF) as f32;
        a25 = if !G_BIAS_OFF { f24 + f + 1.0 } else { f24 + f };
    }
    if s.gamma == 1.0 {
        a25 * -s.ff
    } else {
        (s.ff * a25).abs().powf(s.gamma) * -g_sgn(a25)
    }
}

/// the rack stop 0x142478920 (as the disassembly runs)
fn g_stop(x: f32, rate: f32) -> f32 {
    let over = x.abs() - G_STOP_AT;
    if !(0.0 < over) {
        return 0.0;
    }
    let s = (over / G_STOP_RAMP).min(1.0);
    let sg = g_sgn(x);
    let spring = -sg * s * G_STOP_K * over;
    let out = (x > 0.0 && rate > 0.0) || (x < 0.0 && rate < 0.0);
    let damp = if out { -sg * G_STOP_RATE * rate.abs() * s } else { 0.0 };
    -spring - damp
}

/// updateFFB 0x14246f6f0: (force, damper) to the provider's setFF
fn g_update_ffb(st: &mut GFfb, s: &GSet, i: &GIn) -> (f32, f32) {
    let f5 = g_get_ffb(st, s, i);
    let f7 = (i.load[1] + i.load[0]) as f32;
    let mut f8 = st.load_slow;
    if st.load_slow <= 0.0 {
        st.load_fast = f7;
        f8 = f7;
    }
    let f10 = (f7 - st.load_fast) * G_LOAD_FAST + st.load_fast;
    let f8 = (f7 - f8) * G_LOAD_SLOW + f8;
    st.load_fast = f10;
    st.load_slow = f8;
    let mut norm_k = 1.0f32;
    if 1.0 < f8 {
        norm_k = (f10 / f8).clamp(0.25, 4.0);
    }
    let norm = if G_LOAD_NORM { (1.0 / norm_k).powf(0.5) } else { 1.0 };
    let mut out = norm * f5;
    if s.fade_kmh != 0.0 {
        let x = (i.v * G_KMH) / s.fade_kmh;
        let k = (if 1.0 <= x { 1.0 } else { x }).max(0.0);
        out = (k * (1.0 - s.fade_floor) + s.fade_floor) * out;
    }
    let mut r = 0.0f32;
    if G_REV_ON {
        let x = -((i.vz * G_KMH_D) as f32) / G_REV_KMH;
        r = (if 1.0 <= x { 1.0 } else { x }).max(0.0);
        out = ((G_REV_FLOOR - 1.0) * r + 1.0) * out;
    }
    if G_SLEW_ON || st.slew_flag {
        let lim = G_DT * 25.0;
        let dlt = out - st.slew_prev;
        st.slew_flag = lim < dlt.abs();
        out = st.slew_prev + dlt.clamp(-lim, lim);
    }
    st.slew_prev = out;
    let x = (i.v * G_KMH) / G_DAMPER_KMH;
    let k = (if 1.0 <= x { 1.0 } else { x }).max(0.0);
    let a = r * G_REV_DAMPER;
    let b = (s.min_damper - G_DAMPER_PARK) * k + G_DAMPER_PARK;
    let damper = if a > b { a } else { b };
    let stop = g_stop(i.steer, (i.steer - st.stop_prev) / G_DT);
    let mut f = stop + out;
    st.stop_prev = i.steer;
    if 0.0 < st.fade_t {
        let k = (if 1.0 <= 1.0 - st.fade_t { 1.0 } else { 1.0 - st.fade_t }).max(0.0);
        f = k * (f - 0.0) + 0.0;
        st.fade_t -= G_DT;
    }
    (f, damper)
}

/// InputManager::setFF 0x142337170 + DirectInputDevice::setFF 0x14236e8f0
/// (soft clip, LUT and min force off): (lMagnitude, damper 0..1)
fn g_set_ff(s: &GSet, f: f32, damper: f32, offset: f32) -> (i32, f32) {
    let d = damper * s.damper_gain;
    let f16 = s.gain * f * s.custom;
    let sum = offset + f16;
    let dev = sum - offset;
    let m = ((dev + offset) * G_DI) as i64;
    let m = if m < -(1 << 31) || m >= 1 << 31 { i32::MIN as i64 } else { m };
    let m = (if -10001 < m { m } else { -10000 }).min(10000) as i32;
    (m, d.min(1.0).max(0.0))
}

/// The road effects FUN_14246fd20 (the five values) and the device's
/// offset 0x142368200.
#[derive(Clone, Copy, Default)]
struct GFx {
    /// car+0x9078 distance (f32), +0x9208 time (f64)
    dist: f32,
    t: f64,
    v: [f32; 5],
}

#[derive(Clone, Copy, Default)]
struct GFxIn {
    /// car+0x92f8 = car+0x8d94 |velocity|
    speed: f32,
    /// per tyre: load (tyre+0x398), its surface (vibrationGain +0x34,
    /// vibrationLength +0x38; None: no surface), nd (tyre+0x418)
    tyres: [(f64, Option<(f32, f32)>, f64); 4],
    /// car+0x4b8 the up g
    up_g: f64,
    /// car+0x1980 / +0x1981, PhysicsEngine+0x80 (ms)
    abs: bool,
    t_ms: f64,
}

impl GFx {
    fn step(&mut self, i: &GFxIn, dt: f32) {
        let f17 = i.speed;
        let f4 = f17 * dt + self.dist;
        self.dist = f4;
        let (mut len, mut gain) = (0.0f32, 0.0f32);
        let mut x = 0.0f64;
        for (load, surf, nd) in i.tyres {
            if 0.0 < load {
                if let Some((g, l)) = surf {
                    if gain < g {
                        len = l;
                        gain = g;
                    }
                }
                x = (nd - 0.5).max(x);
            }
        }
        if x <= 1.0 {
            x *= x;
        }
        let mut kerb = 0.0f32;
        if gain != 0.0 && len != 0.0 {
            kerb = g_saw(f4, len) * gain;
        }
        let a36 = i.up_g.abs().max(0.0).min(1.0);
        let t = dt as f64 + self.t;
        self.t = t;
        let bump = (a36 * ((self.dist * 30.0).sin()) as f64) as f32;
        let slip = ((t * 120.0).sin() * (x * 0.4000000059604645).max(0.0).min(1.0)) as f32;
        let fade = (f17 - 0.5).min(1.0).max(0.0);
        let abs = if i.abs {
            let sq = if 0.0 < ((i.t_ms as f32) / 10.277_491_6).sin() { 1.0 } else { -1.0 };
            sq * f17.min(1.0).max(0.0)
        } else {
            0.0
        };
        self.v = [fade * kerb, bump, fade * slip, 0.0, abs];
    }
    /// 0x142368200: (v1 gforce + curbs v0 + v2 slips + v4 abs) x gain
    fn offset(&self, e: &crate::ffb::Enhance, gain: f32) -> f32 {
        let x = (self.v[1] * e.gforce + e.curbs * self.v[0] + self.v[2] * e.slips + self.v[4] * e.abs) * gain;
        x.max(-1.0).min(1.0)
    }
}

/// One synthetic step's inputs, both ways.
#[derive(Clone, Copy)]
struct Step {
    g: GIn,
    fx: GFxIn,
    reset: bool,
}

/// evoview's chain over the same steps: ffb::Ffb (+ the effects, the stop
/// and the device as render.rs / wheel.rs run them); per step the device
/// magnitude and damper, both ways, and the force before the device.
fn run_chain(s: &GSet, enh: crate::ffb::Enhance, lock: f32, steps: &[Step], old: bool) -> Vec<((i32, f32), (i32, f32))> {
    let set = crate::ffb::Settings {
        gain: s.gain,
        smooth: s.k,
        rate_damping: s.damping,
        min_damper: s.min_damper,
        damper_gain: s.damper_gain,
        fade_kmh: s.fade_kmh,
        fade_floor: s.fade_floor,
        enh,
        stop_old: old,
        ..Default::default()
    };
    let mut gst = GFfb::default();
    let mut gfx = GFx::default();
    let mut ev = crate::ffb::Ffb::default();
    let mut efx = crate::ffb::Effects::default();
    let mut phase = 0.0f32;
    let mut out = Vec::new();
    for st in steps {
        let i = &st.g;
        // the game
        if st.reset {
            gst.fade_t = 1.0;
        }
        gfx.step(&st.fx, G_DT);
        let off = gfx.offset(&enh, s.gain);
        let (f, d) = g_update_ffb(&mut gst, s, i);
        let game = g_set_ff(s, f, d, off);
        // evoview: the flat spots come off the rack in rigcar
        let flat = super::flat_spot_rack(&mut phase, [i.w[0] as f32, i.w[1] as f32], i.flat[0].max(i.flat[1]) as f32, i.blister.iter().fold(0.0f64, |a, b| a.max(*b)) as f32, s.vib, [i.load[0] as f32, i.load[1] as f32], DT, old);
        let tyres = st.fx.tyres.map(|(l, sf, nd)| (l as f32, sf.unwrap_or((0.0, 0.0)), nd as f32));
        efx.step(&crate::ffb::FxIn::from_tyres(st.fx.speed, st.fx.up_g as f32, st.fx.abs, &tyres), DT);
        ev.fx = efx.offset(&set);
        if st.reset {
            ev.start_fade_in(&set);
        }
        let inp = crate::ffb::In {
            rack: (i.rack[0] + i.rack[1]) as f32 - flat,
            steer: -i.steer * lock,
            lock,
            omega_front: (i.w[0] + i.w[1]) as f32,
            v_fwd_kmh: i.vz as f32 * 3.6,
            v_kmh: i.v * 3.6,
            ff_mult: s.ff / 0.001,
            gamma: s.gamma, over: None
        };
        let o = ev.step(&set, &inp, DT);
        // render.rs: the stop from the wheel's degrees (+ left)
        let stop_deg = 450.0;
        let x = -i.steer;
        let rate = (x - if ev.lock_prev.is_nan() { x } else { ev.lock_prev }) / DT;
        ev.lock_prev = x;
        let force = crate::ffb::with_stop(&set, &o, crate::ffb::soft_lock(x * stop_deg, stop_deg, rate), ev.fade_k);
        out.push((game, (crate::ffb::di_magnitude(force), o.damper)));
    }
    out
}

fn steps_of(n: usize, f: impl Fn(usize, f32) -> Step) -> Vec<Step> {
    (0..n).map(|k| f(k, k as f32 * DT)).collect()
}

fn base_in(kmh: f32, rack: f64, steer: f32) -> GIn {
    let v = kmh / 3.6;
    let w = (v / 0.33) as f64;
    GIn { rack: [rack * 0.5, rack * 0.5], steer, w: [w, w], load: [3200.0, 3300.0], v: v.abs(), vz: v as f64, ..Default::default() }
}

fn fx_in(speed: f32) -> GFxIn {
    let t = (3500.0, Some((0.0, 0.0)), 0.3);
    GFxIn { speed: speed.abs(), tyres: [t; 4], ..Default::default() }
}

/// The scenarios: corner build-up and release, a slalom with damping, a
/// stop to reverse, a reset mid-corner, the stop against a clipped force,
/// the optional settings (gamma, smoothing, gains), flat spots and
/// blisters, and the road effects.
fn scenarios() -> Vec<(&'static str, GSet, crate::ffb::Enhance, Vec<Step>)> {
    let s0 = GSet { k: 0.0, damping: 0.2, vib: 0.05, fade_kmh: 3.0, fade_floor: 0.5, ff: 1.2 * 0.001, gamma: 1.0, min_damper: 0.0, gain: 1.0, damper_gain: 0.1, custom: 1.0 };
    let e0 = crate::ffb::Enhance::default();
    let mut v = Vec::new();
    v.push(("corner", s0, e0, steps_of(2000, |_, t| {
        let a = (t / 2.0).min(1.0) - ((t - 4.0) / 1.0).clamp(0.0, 1.0);
        Step { g: base_in(80.0, 1100.0 * a as f64, -0.25 * a), fx: fx_in(22.0), reset: false }
    })));
    v.push(("slalom", s0, e0, steps_of(2000, |_, t| {
        let x = (std::f32::consts::TAU * 1.0 * t).sin();
        Step { g: base_in(100.0, 700.0 * x as f64, -0.3 * x), fx: fx_in(28.0), reset: false }
    })));
    v.push(("reverse", s0, e0, steps_of(3000, |_, t| {
        let kmh = 20.0 - 6.0 * t;
        Step { g: base_in(kmh, 250.0, -0.1), fx: fx_in(kmh / 3.6), reset: false }
    })));
    v.push(("reset", s0, e0, steps_of(1000, |k, _| Step { g: base_in(60.0, 900.0, -0.2), fx: fx_in(16.0), reset: k == 300 })));
    v.push(("stop", s0, e0, steps_of(1500, |_, t| {
        // to full lock and past, the rack pulling the other way past the
        // wheel's full scale (a slide held at lock)
        let x = (t / 2.0).min(1.0) * 1.0;
        Step { g: base_in(40.0, -2500.0, x), fx: fx_in(11.0), reset: false }
    })));
    let s1 = GSet { k: 0.5, damping: 0.35, gamma: 0.8, ff: 2.5 * 0.001, min_damper: 0.3, gain: 0.7, damper_gain: 0.5, ..s0 };
    v.push(("settings", s1, e0, steps_of(2000, |_, t| {
        let x = (std::f32::consts::TAU * 0.7 * t).sin();
        Step { g: base_in(30.0 + 40.0 * t, 400.0 * x as f64, -0.2 * x), fx: fx_in(10.0), reset: false }
    })));
    v.push(("flatspot", s0, e0, steps_of(2000, |_, t| {
        let mut g = base_in(60.0 + 30.0 * t, 300.0, -0.08);
        g.flat = [0.3, 0.1];
        g.blister = [0.0, 0.0, 40.0 * t as f64, 0.0];
        Step { g, fx: fx_in(17.0), reset: false }
    })));
    let e1 = crate::ffb::Enhance { curbs: 0.5, gforce: 0.4, slips: 0.6, abs: 0.3 };
    v.push(("effects", s0, e1, steps_of(3000, |k, t| {
        let mut fx = fx_in((t * 6.0).min(25.0));
        let on_kerb = (k / 300) % 2 == 1;
        fx.tyres[0].1 = Some(if on_kerb { (0.3, 0.45) } else { (0.0, 0.0) });
        fx.tyres[1].1 = Some((0.1, 0.8));
        fx.tyres[1].0 = if k % 7 == 0 { 0.0 } else { 3000.0 };
        fx.tyres[2].2 = 0.4 + 1.6 * (t / 9.0) as f64;
        fx.up_g = 1.3 * (t * 9.0).sin() as f64;
        fx.abs = (k / 450) % 2 == 1;
        // the ABS square wave runs on PhysicsEngine+0x80 (ms), the
        // engine's clock, not the car's: evoview has its own time since the
        // effects started (after this step's increment), so the phase of the
        // wave is arbitrary in both - fed the same clock here
        fx.t_ms = (k + 1) as f64 * DT as f64 * 1000.0;
        Step { g: base_in(fx.speed * 3.6, 300.0, -0.1), fx, reset: false }
    })));
    v
}

/// The chain, evoview against the transcription, per step: the
/// DirectInput magnitude within 1 (f32 rounding of the same products in a
/// different order) and the damper within 1e-6.
#[test]
fn ffbxc_chain() {
    let lock = 0.3f32;
    let mut bad = Vec::new();
    for (name, s, e, steps) in scenarios() {
        let rows = run_chain(&s, e, lock, &steps, false);
        let mut worst = (0i32, 0usize, 0.0f32);
        for (k, ((gm, gd), (em, ed))) in rows.iter().enumerate() {
            let dm = (gm - em).abs();
            if dm > worst.0 {
                worst.0 = dm;
                worst.1 = k;
            }
            worst.2 = worst.2.max((gd - ed).abs());
        }
        let old = run_chain(&s, e, lock, &steps, true);
        let ow = rows.iter().zip(&old).map(|((g, _), (_, (o, _)))| (g.0 - o).abs()).max().unwrap_or(0);
        println!("FFBXC chain {name}: max |device| diff {} (step {}), damper {:.2e}; with the old switches {}", worst.0, worst.1, worst.2, ow);
        if worst.0 > 1 || worst.2 > 1e-6 {
            let k = worst.1;
            bad.push(format!("{name}: step {k} game {:?} evoview {:?}", rows[k].0, rows[k].1));
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

/// The rack stop: evoview's soft_lock against 0x142478920 over the lock and
/// rates both ways (evoview's wheel is + left, the game's steer + right).
#[test]
fn ffbxc_stop() {
    for xi in -110..=110 {
        let x = xi as f32 * 0.01;
        for rate in [-3.0f32, -0.4, 0.0, 0.5, 2.5] {
            let g = g_stop(x, rate);
            let e = crate::ffb::soft_lock(-x * 450.0, 450.0, -rate);
            assert!((g - e).abs() < 1e-5, "x {x} rate {rate}: game {g} evoview {e}");
        }
    }
}

// =====================================================================
// Steady state: every car on a 50 m circle at 60 km/h
// =====================================================================

/// The rack (N m) and the device (DirectInput / 10000 at gain 1, the
/// game's chain) held on a 50 m circle at 60 km/h (0.57 g), the last 3 s of
/// 12; before = EVOVIEW_FFB_AXIS_OLD / _NRAW_OLD / _FLAT_OLD.
#[test]
#[ignore]
fn ffbxc_circle() {
    let (pkg, cars) = fleet();
    let pad = super::flat_pad();
    let class = |c: &str| {
        if c.contains("f2004") || c.contains("sf_25") {
            "open-wheel"
        } else if ["gt3", "gt2", "gt4", "_cup", "challenge", "lms", "rennsport", "clubsport", "cs_racing", "academy", "dallara_exp", "huracan_st_evo2", "porsche_935"].iter().any(|k| c.contains(k)) {
            "race"
        } else {
            "road"
        }
    };
    // (class, front, rack before, after, device before, after)
    let mut rows: Vec<(&str, String, f32, f32, f32, f32)> = Vec::new();
    println!("FFBXC circle: car | class | front | ffMult | lat g | rack N m before -> after | device before -> after");
    for car in &cars {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let front = KpDef::of(&p.geo[0]).map_or("other".to_string(), |d| match d {
            KpDef::Hub { .. } => "DW".into(),
            KpDef::Strut { .. } => "strut".into(),
            KpDef::StrutMl { .. } => "strut-ML".into(),
            KpDef::MlNew { .. } => "ML-new".into(),
        });
        let mut res = [(0.0f32, 0.0f32, 0.0f32); 2];
        for (j, old) in [true, false].into_iter().enumerate() {
            let mut rc = new_rig(&p);
            rc.ffb_axis_old = old;
            rc.ffb_nraw_old = old;
            rc.ffb_flat_old = old;
            let set = crate::ffb::Settings::default();
            let mut ffb = crate::ffb::Ffb::default();
            let mut acc = 0.0;
            rc.place(Vec3::new(0.0, 0.0, -60.0), 0.0);
            rc.v = rc.forward() * (60.0 / 3.6);
            for c in rc.c.iter_mut() {
                c.omega = 60.0 / 3.6 / 0.34;
            }
            rc.gear = 2;
            let r0 = 50.0f32;
            let mut st = (rc.phys.wheelbase.max(2.0) / r0).min(rc.max_steer);
            let n = (12.0 / DT) as usize;
            let (mut sr, mut sd, mut sg, mut k) = (0.0f64, 0.0f64, 0.0f64, 0usize);
            for i in 0..n {
                let err = 60.0 / 3.6 - rc.speed();
                let v = rc.speed().max(1.0);
                st = (st + 4.0 * (1.0 / r0 - rc.w.dot(rc.up()) / v) * DT).clamp(-rc.max_steer, rc.max_steer);
                let c = Controls { throttle: (err * 0.5).clamp(0.0, 1.0), brake: (-err * 0.3).clamp(0.0, 1.0), steer: st / rc.max_steer.max(1e-3), analog: true, ..Default::default() };
                rc.step(&c, DT, &pad, &mut acc);
                let mut inp = rc.ffb_in(&set);
                inp.rack = rc.mz_mean();
                let o = ffb.step(&set, &inp, DT);
                if i as f32 * DT >= 9.0 {
                    sr += inp.rack as f64;
                    sd += o.raw as f64;
                    sg += (rc.speed() * rc.w.dot(rc.up()) / 9.806) as f64;
                    k += 1;
                }
            }
            let k = k.max(1) as f64;
            res[j] = ((sr / k) as f32, (sd / k) as f32, (sg / k) as f32);
        }
        println!("FFBXC {car} | {} | {front} | {:.2} | {:.2} | {:+.0} -> {:+.0} | {:+.3} -> {:+.3}", class(car), p.ff_mult, res[1].2, res[0].0, res[1].0, res[0].1, res[1].1);
        rows.push((class(car), front, res[0].0, res[1].0, res[0].1, res[1].1));
    }
    for cl in ["race", "road", "open-wheel"] {
        for fr in ["DW", "strut", "strut-ML", "ML-new", "other"] {
            let sel: Vec<_> = rows.iter().filter(|r| r.0 == cl && r.1 == fr).collect();
            if sel.is_empty() {
                continue;
            }
            let med = |f: &dyn Fn(&&(&str, String, f32, f32, f32, f32)) -> f32| {
                let mut v: Vec<f32> = sel.iter().map(f).collect();
                v.sort_by(|x, y| x.partial_cmp(y).unwrap());
                v[v.len() / 2]
            };
            let dmax = sel.iter().map(|r| ((r.3 - r.2) / r.2.abs().max(1.0)).abs()).fold(0.0f32, f32::max);
            println!("FFBXC class {cl} / {fr}: {} cars, rack median {:+.0} -> {:+.0} N m, device median {:+.3} -> {:+.3}, largest rack change {:.1} %",
                sel.len(), med(&|r| r.2), med(&|r| r.3), med(&|r| r.4), med(&|r| r.5), dmax * 100.0);
        }
    }
}
