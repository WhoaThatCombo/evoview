//! An AC1 car's data (data.acd, or a loose data/ folder) -> evoview's car
//! physics (`carphys::Physics`), so it drives with evoview's EVO model: the
//! rig car (EVOVIEW_RIGCAR=1, rigcar.rs) and the simple model alike.
//!
//! What maps one to one (EVO kept AC1's data model for these; the field
//! meanings are rustyAC's: crates/rustyac-physics car/*.rs):
//! - car.ini: TOTALMASS (+ FUEL x 0.75 kg/l), INERTIA (the box evoview's
//!   inertia comes from), STEER_LOCK / STEER_RATIO, FFMULT (the same
//!   ffMult x 0.001 the EVO FFB applies), GRAPHICS_OFFSET (kn5 -> car frame)
//! - suspensions.ini: WHEELBASE, CG_LOCATION, TRACK, BASEY, HUB_MASS,
//!   STATIC_CAMBER, the hard points (x inboard, y up, z forward from the
//!   wheel centre, RIM_OFFSET applied as the game does) -> Geometry; the
//!   coilover: SPRING_RATE (a wheel rate: motion ratio 1),
//!   PROGRESSIVE_SPRING_RATE, ROD_LENGTH = the EVO collar (both preload the
//!   spring: force = (t pk + k) t, t = travel + rod), BUMPSTOP_UP / _DN and
//!   BUMP_STOP_RATE = the EVO bump stops, the two-speed damper as is; ARB
//!   FRONT / REAR (the same F = k dz between the hubs)
//! - engine.ini + power.lut (torque, rpm), LIMITER, MINIMUM, INERTIA,
//!   COAST_REF (a straight line to TORQUE at RPM), [TURBO_n] MAX_BOOST /
//!   WASTEGATE / REFERENCE_RPM / GAMMA (EVO's TurboData is AC1's)
//! - drivetrain.ini: TYPE (+ [AWD] FRONT_SHARE), GEAR_n / GEAR_R / FINAL,
//!   [DIFFERENTIAL] POWER / COAST / PRELOAD, [GEARBOX] times and inertia,
//!   [CLUTCH], [AUTOCLUTCH] (+ its profiles), [AUTOBLIP]
//! - brakes.ini MAX_TORQUE / FRONT_SHARE / HANDBRAKE_TORQUE
//! - electronics.ini [ABS_V2] or [ABS], [TRACTION_CONTROL] (CSP's second: tc2.rs): slip limit (CURVE:
//!   the levels a driver picks from), rate, channels, min speed (AC1 cuts to 0
//!   past the limit: EVO's levels with cut level 0); [EDL]
//! - ctrl_ebb.ini (the brakes' front share), steer_brake_controller.ini,
//!   ctrl_4ws.ini (the rear wheels' tie rods): EVO's controllers, alike
//! - aero.ini / drs.ini -> evoview's live wings (aero.rs)
//! - tyres.ini (the [COMPOUND_DEFAULT] compound): size and carcass only -
//!   the grip is an EVO compound's (tyremap.rs).
//!
//! The AC1 power.lut is the torque the game feeds its loss-free drivetrain;
//! evoview's rig car runs at drive efficiency 1.0 too (validated on EVO
//! replays), so the curve goes in as it is.

use super::ini::{lut_at, parse_inline_lut, parse_lut, Ini};
use crate::carphys::{Clutch, Gearbox, Geometry, Physics, SuspKind, Turbo, TyreModel};
use glam::{Mat4, Vec3};
use std::collections::HashMap;
use std::path::{Path, PathBuf};

const G: f32 = 9.81;
/// AC1's air density at 25 C (PhysicsEngine::getAirDensity: 1.2922 - 0.0041 T)
const RHO: f32 = 1.2922 - 25.0 * 0.0041;

/// An aid's levels, loosest first after "off", and the one the car starts
/// at: its CURVE's slip ratios (a table by the knob's position), else its one
/// SLIP_RATIO_LIMIT. 0 when the car has it switched off.
fn aid_levels(el: &Ini, s: &str, lut: &dyn Fn(&str) -> Vec<(f32, f32)>) -> (Vec<f32>, usize) {
    let limit = el.f32_or(s, "SLIP_RATIO_LIMIT", 0.15);
    let mut l: Vec<f32> = el.get(s, "CURVE").filter(|c| !c.is_empty()).map(|c| lut(c)).unwrap_or_default().into_iter().map(|p| p.1).filter(|v| *v > 0.0 && *v < 1.0).collect();
    if l.is_empty() {
        l.push(limit);
    }
    l.sort_by(|a, b| b.total_cmp(a));
    l.dedup();
    let at = (0..l.len()).min_by(|a, b| (l[*a] - limit).abs().total_cmp(&(l[*b] - limit).abs())).unwrap_or(0);
    (l, if el.f32_or(s, "ACTIVE", 0.0) != 0.0 { at + 1 } else { 0 })
}

/// [EDL]: the brake that holds a spinning driven wheel. AC1's has no least speed.
fn edl(el: &Ini) -> Option<crate::evophys::Edl> {
    let g = |k: &str| el.f32_or("EDL", k, 0.0);
    if g("PRESENT") == 0.0 || g("ACTIVE") == 0.0 {
        return None;
    }
    let gain = |max: f32, dead: f32| if max > dead { 1.0 / (max - dead) } else { 0.0 };
    let dead = [g("DEAD_ZONE_POWER"), g("DEAD_ZONE_COAST")];
    Some(crate::evophys::Edl { torque: [g("BRAKE_TORQUE_POWER"), g("BRAKE_TORQUE_COAST")], dead, gain: [gain(g("MAX_SPIN_POWER"), dead[0]), gain(g("MAX_SPIN_COAST"), dead[1])], min_kmh: 0.0 })
}

/// The parts of an AC1 car evoview's physics needs beyond `Physics`.
#[derive(Clone, Debug)]
pub struct Extra {
    /// the wheel centres at design ride in the car frame (FR, FL, RR, RL;
    /// +X left, +Z forward, y up from the ground under the CG): the rig
    /// car's anchors
    pub anchors: [Vec3; 4],
    /// share of the drive at the front (AWD's [AWD] FRONT_SHARE)
    pub front_share: Option<f32>,
    /// kn5 model space -> the car frame above (GRAPHICS_OFFSET and
    /// GRAPHICS_PITCH_ROTATION about the CG, AC1's body origin)
    pub kn5_to_car: Mat4,
    /// CG height over the ground at design ride, m
    pub cg_h: f32,
    /// the EVO compounds the AC1 tyres were matched to (front, rear) and why
    pub tyre_map: [String; 2],
    /// what setup.ini lets the garage change here: a front and a rear wing,
    /// the anti-roll bars (min, max, step, N/m)
    pub wings: [Option<super::aero::SetupWing>; 2],
    pub arbs: [Option<[f32; 3]>; 2],
}

/// A car's data files: the archive's when it has data.acd, else data/.
pub struct Files {
    pub dir: PathBuf,
    files: HashMap<String, Vec<u8>>,
    pub from_acd: bool,
}

impl Files {
    pub fn open(dir: &Path) -> Result<Files, String> {
        let acd = dir.join("data.acd");
        let mut files = HashMap::new();
        let from_acd = acd.is_file();
        if from_acd {
            let a = rustyac_content::acd::Acd::open(&acd)?;
            for (n, b) in a.entries() {
                files.insert(n.to_ascii_lowercase(), b.to_vec());
            }
        } else {
            let d = dir.join("data");
            let rd = std::fs::read_dir(&d).map_err(|e| format!("{}: {e}", d.display()))?;
            for e in rd.flatten() {
                if e.path().is_file() {
                    if let Ok(b) = std::fs::read(e.path()) {
                        files.insert(e.file_name().to_string_lossy().to_ascii_lowercase(), b);
                    }
                }
            }
        }
        if !files.contains_key("car.ini") {
            return Err(format!("{}: no car.ini in its data", dir.display()));
        }
        Ok(Files { dir: dir.to_path_buf(), files, from_acd })
    }

    /// The text files (ini, lua, lut) by lower-case name.
    fn texts(&self) -> std::collections::BTreeMap<String, String> {
        self.files.iter().filter(|(k, _)| [".ini", ".lua", ".lut"].iter().any(|e| k.ends_with(e)))
            .map(|(k, v)| (k.clone(), String::from_utf8_lossy(v).into_owned())).collect()
    }

    pub fn get(&self, name: &str) -> Option<&[u8]> {
        self.files.get(&name.trim().to_ascii_lowercase()).map(|v| v.as_slice())
    }

    pub fn ini(&self, name: &str) -> Ini {
        self.get(name).map(Ini::parse).unwrap_or_default()
    }

    /// A lut by file name, or an inline `(|x=y|...)` value.
    pub fn lut(&self, name: &str) -> Vec<(f32, f32)> {
        let n = name.trim();
        if n.starts_with('(') {
            return parse_inline_lut(n);
        }
        self.get(n).map(parse_lut).unwrap_or_default()
    }
}

/// The car folder of an `ac1:` name.
pub fn car_folder(name: &str) -> Result<PathBuf, String> {
    let (folder, _) = super::parse(name).ok_or_else(|| format!("{name}: not an ac1:<folder> name"))?;
    super::car_dir(&folder).ok_or_else(|| format!("{folder}: no such car in the Assetto Corsa install ({})",
        super::install().map_or("not found".into(), |p| p.display().to_string())))
}

/// One axle's suspension geometry from its section (AC1: x inboard, y up,
/// z forward from the wheel centre - evoview's Geometry convention).
fn geometry(s: &Ini, sec: &str, version: f32) -> Geometry {
    let p = |k: &str| s.vec3(sec, k).map(Vec3::from);
    // VERSION > 1: RIM_OFFSET moves every point inboard by -offset
    let rim = if version > 1.0 { -s.f32_or(sec, "RIM_OFFSET", 0.0) } else { 0.0 };
    let q = |k: &str| p(k).map(|v| Vec3::new(v.x + rim, v.y, v.z));
    let ty = s.str_or(sec, "TYPE", "DWB").to_ascii_uppercase();
    let mut g = Geometry {
        kind: SuspKind::None,
        low: None,
        up: None,
        strut_top: None,
        hinge: None,
        steer: None,
        coil: None,
        hub_mass: s.f32_or(sec, "HUB_MASS", 0.0),
        static_camber: s.f32_or(sec, "STATIC_CAMBER", 0.0),
        // (EVO moves the tie rod's body end out by it with the rod ahead of
        // the wheel, in with it behind; AC1 out always:
        // Suspension::setSteerLengthOffset)
        toe_out_linear: s.f32_or(sec, "TOE_OUT", 0.0) * p("WBTYRE_STEER").map_or(1.0, |v| if v.z < 0.0 { -1.0 } else { 1.0 }),
        // already in the points above
        rim_offset: 0.0,
        thrust: None,
        ml_new: None,
        ml_new_pts: None,
        rim_applied: false,
        spring: None,
        layout: None,
        kin: None,
        coil_line: None,
    };
    let steer = match (q("WBCAR_STEER"), q("WBTYRE_STEER")) {
        (Some(a), Some(b)) => Some((a, b)),
        _ => None,
    };
    match ty.as_str() {
        "DWB" => {
            g.kind = SuspKind::DoubleWishbone;
            if let (Some(a), Some(b), Some(c)) = (q("WBCAR_BOTTOM_FRONT"), q("WBCAR_BOTTOM_REAR"), q("WBTYRE_BOTTOM")) {
                g.low = Some((a, b, c));
            }
            if let (Some(a), Some(b), Some(c)) = (q("WBCAR_TOP_FRONT"), q("WBCAR_TOP_REAR"), q("WBTYRE_TOP")) {
                g.up = Some((a, b, c));
            }
            g.steer = steer;
        }
        "STRUT" => {
            g.kind = SuspKind::Strut;
            if let (Some(a), Some(b), Some(c)) = (q("WBCAR_BOTTOM_FRONT"), q("WBCAR_BOTTOM_REAR"), q("WBTYRE_BOTTOM")) {
                g.low = Some((a, b, c));
            }
            g.strut_top = q("STRUT_CAR");
            g.steer = steer;
            strut_rods(&mut g, q("STRUT_TYRE"));
        }
        "AXLE" => {
            g.kind = SuspKind::Axle;
            // (its wheels sit square on it, whatever the data says)
            (g.static_camber, g.toe_out_linear) = (0.0, 0.0);
            g.layout = axle_layout(s, sec, version);
        }
        // a 5-link hub: kept as multilink with no arms (no camber / toe
        // gain from the linkage)
        "ML" => g.kind = SuspKind::MultiLink,
        _ => {}
    }
    g
}

/// A strut's linkage as the solver builds EVO's: the lower arm's two rods, the
/// tie rod, and the strut sliding through its top mount, with the spring along
/// it (`hub`: STRUT_TYRE). Without a point of it, or if it does not move as a
/// suspension does, the strut stays without rods and runs on the simpler
/// integrator. EVOVIEW_AC1_STRUT_RODS=0: all of them do.
fn strut_rods(g: &mut Geometry, hub: Option<Vec3>) {
    use crate::suspkin::{Bottom, Def, Linkage};
    let (Some((wbf, wbr, ball)), Some((t0, t1)), Some(top), Some(hub)) = (g.low, g.steer, g.strut_top, hub) else { return };
    if crate::envc::var("EVOVIEW_AC1_STRUT_RODS").is_ok_and(|v| v == "0") {
        return;
    }
    let l = Linkage { rods: vec![(wbr, ball), (wbf, ball), (t0, t1)], slider: Some((top, hub)), tie: Some(2) };
    let Some(t) = l.spring_table(top, Bottom::Hub(hub), 0.01, 15) else { return };
    g.spring = Some(t);
    g.coil_line = Some((top, Bottom::Hub(hub)));
    g.kin = Some(Box::new(Def::Rods(l)));
}

/// The rigid axle of an axle section with TYPE=AXLE: one body on LINK_COUNT
/// rods (J<n>_CAR to J<n>_AXLE, from the axle's middle), its springs at
/// ATTACH_REL_POS of the half track (read from VERSION 4 on, else at the
/// wheels), leaf springs that hold it sideways, the drive's torque on the
/// body. EVO's axle is AC1's (acs.exe SuspensionAxle), RIM_OFFSET unused in both.
fn axle_layout(s: &Ini, sec: &str, version: f32) -> Option<Box<crate::carphys::Layout>> {
    let n = s.f32_or("AXLE", "LINK_COUNT", 0.0) as usize;
    let links: Vec<(Vec3, Vec3)> = (0..n.min(16)).filter_map(|k| Some((s.vec3("AXLE", &format!("J{k}_CAR"))?.into(), s.vec3("AXLE", &format!("J{k}_AXLE"))?.into()))).collect();
    (links.len() >= 4).then(|| Box::new(crate::carphys::Layout::Axle {
        attach: s.f32("AXLE", "ATTACH_REL_POS").filter(|_| version >= 4.0).unwrap_or(1.0),
        links,
        mass: s.f32_or(sec, "HUB_MASS", 0.0),
        lat_k: s.f32_or("AXLE", "LEAF_SPRING_LAT_K", 0.0),
        torque_reaction: s.f32_or("AXLE", "TORQUE_REACTION", 0.0),
        half_track: 0.5 * s.f32_or(sec, "TRACK", 1.5),
    }))
}

/// What a corner's wheel carries off the springs, kg: its hub, 0.8 of it
/// with a strut (whose body the chassis carries), or half the axle both share.
fn unsprung(g: &Geometry) -> f32 {
    let m = if g.hub_mass > 0.0 { g.hub_mass } else { 20.0 };
    match g.kind {
        SuspKind::Axle if g.layout.is_some() => 0.5 * m,
        SuspKind::Strut => 0.8 * m,
        _ => m,
    }
}

/// The fuel, kg a litre and where its tank is from the centre of mass, m.
fn fuel(car: &Ini) -> (f32, Vec3) {
    (car.f32("FUEL_EXT", "KG_PER_LITER").filter(|v| (0.3..1.5).contains(v)).unwrap_or(0.75), car.vec3("FUELTANK", "POSITION").map(Vec3::from).unwrap_or(Vec3::ZERO))
}

/// What each corner's spring carries at rest, N (front, rear): its share of
/// the weight on the springs, the fuel where its tank is, and a strut's body,
/// which both games put on top of the car's own weight.
fn spring_loads(geo: &[Geometry; 2], total: f32, cgf: f32, wb: f32, tank: Vec3, fuel: f32) -> [f32; 2] {
    let sprung = (total - 2.0 * (unsprung(&geo[0]) + unsprung(&geo[1]))).max(100.0);
    let front = cgf + tank.z * fuel / (sprung * wb.max(1.0));
    let strut = |g: &Geometry| if g.kind == SuspKind::Strut { 0.25 * unsprung(g) } else { 0.0 };
    [(0.5 * sprung * front + strut(&geo[0])) * G, (0.5 * sprung * (1.0 - front) + strut(&geo[1])) * G]
}

/// An AC1 compound's peak lateral friction: at its reference load, and at
/// `load` (N). CSP's DY_CURVE (mu by load) stands in for everything else where
/// there is one (the T-180s: DY0 and DY_REF 0, read as no grip they got
/// economy tyres; the nohesi_realistic_*: DY_REF 0.5, "not used"); else
/// DY_REF (Fz / FZ0)^(LS_EXPY - 1), else DY0 in the old files.
fn tyre_grip(t: &Ini, sec: &str, curve: &[(f32, f32)], load: f32) -> (f32, f32) {
    grip(t, sec, 'Y', curve, load)
}

/// `tyre_grip` of an axis: 'Y' sideways, 'X' along.
fn grip(t: &Ini, sec: &str, axis: char, curve: &[(f32, f32)], load: f32) -> (f32, f32) {
    let fz0 = t.f32_or(sec, "FZ0", 3000.0).max(100.0);
    let ls = t.f32_or(sec, &format!("LS_EXP{axis}"), 0.85);
    let some = |k: &str| t.f32(sec, &format!("D{axis}{k}")).filter(|v| *v > 0.1);
    // the older files: friction D0, and what a kilonewton takes off it
    if curve.len() < 2 && (some("_REF").is_none() || t.f32(sec, "FZ0").is_none()) {
        if let Some(d0) = some("0") {
            let d1 = t.f32_or(sec, &format!("D{axis}1"), 0.0);
            let mu = |z: f32| (d0 + d1 * z / 1000.0).max(0.2 * d0);
            return (mu(fz0), mu(load));
        }
    }
    if curve.len() >= 2 {
        return (lut_at(curve, fz0), lut_at(curve, load));
    }
    let d = some("_REF").or(some("0")).unwrap_or(1.2);
    (d, d * (load / fz0).powf(if ls > 0.0 { ls } else { 0.85 } - 1.0))
}

/// EVO's grip over AC1's of the same car, as the car converter found it on
/// the cars both games have.
const GRIP_K: f32 = 0.98;

/// EVO's (k, ls) of a peak force k x Fz^ls, from AC1's frictions at the
/// static load `z`, at 0.7 and at 1.4 of it.
fn own_grip(at: f32, light: f32, heavy: f32, z: f32) -> (f32, f32) {
    let ls = (1.0 + (heavy / light.max(0.01)).max(0.01).ln() / 2f32.ln()).clamp(0.6, 1.1);
    (GRIP_K * at * z.max(50.0).powf(1.0 - ls), ls)
}

/// The rest of AC1's tyre that EVO's model has a place for, name by name:
/// the slip angle at the peak and its growth with load, the fall past the
/// peak, the braking extra. The converter fits EVO's tyre to AC1's curve
/// instead and lands within 0.1 % of this. The curve up to the peak, the
/// slip ratio at it, heat, wear and pressure stay the EVO tyre's.
fn ac1_shape(s: &mut crate::sctm::Sctm, t: &Ini, sec: &str, z: f32) {
    let g = |k: &str| t.f32(sec, k);
    if let Some(fla) = g("FRICTION_LIMIT_ANGLE").filter(|v| *v > 1.0 && *v < 30.0) {
        let fz0 = g("FZ0").filter(|v| *v > 100.0).unwrap_or(z);
        let at = |f: f32| (fla * (1.0 + g("FLEX_GAIN").unwrap_or(0.0) * (f / fz0 - 1.0))).clamp(1.0, 35.0).to_radians().tan();
        (s.tan_peak, s.tan_peak_loaded) = (at(s.fz0), at(2.0 * s.fz0));
    }
    // (no level or no speed: AC1's force stays at its peak)
    let level = g("FALLOFF_LEVEL").filter(|v| *v > 0.0 && *v < 1.0);
    let speed = g("FALLOFF_SPEED").filter(|v| *v > 0.0);
    // the fade with sliding speed is a term of its own in both games, and so
    // is camber's, the same formula (EVOVIEW_AC1_FADE=0: the EVO tyre's, with
    // AC1's level what is left after both, or a locked slick held 0.64 of its
    // peak for AC1's 0.9)
    let own = crate::envc::var("EVOVIEW_AC1_FADE").map_or(true, |v| v != "0");
    let ss = g("SPEED_SENSITIVITY").filter(|k| own && *k > 0.0 && *k < 0.05);
    if let Some(k) = ss {
        (s.falloff_y, s.falloff_x) = (crate::sctm::Falloff::of_sensitivity(k, 120.0), crate::sctm::Falloff::of_sensitivity(k, 80.0));
    }
    if let (true, Some(k0), Some(k1), true) = (own, g("DCAMBER_0"), g("DCAMBER_1"), t.str_or(sec, "DCAMBER_LUT", "").trim().is_empty()
        // (12 mods' second term is near nothing: over 80 % more grip at 12
        // degrees, for 0 .. 11 % of the other cars'; the EVO tyre's for them)
        && (0..=12).map(|d| (d as f32).to_radians()).all(|c| (0.8..2.0).contains(&(1.0 - g("DCAMBER_0").unwrap_or(0.0) * c - g("DCAMBER_1").unwrap_or(0.0) * c * c)))) {
        (s.camber_gain, s.dcamber0, s.dcamber1) = (g("CAMBER_GAIN").unwrap_or(0.0), k0, k1);
        (s.dcamber0_x, s.dcamber1_x) = (0.0, 0.0);
    }
    for (p, fade) in [(&mut s.post_y, s.falloff_y), (&mut s.post_x, s.falloff_x)] {
        let kept = if ss.is_some() { 1.0 } else { fade.apply(20.0, 1.0, fade.t_ref).clamp(0.3, 1.0) };
        *p = match (level.map(|l| l / kept), speed) {
            (Some(l), Some(r)) if l < 0.995 => [l, r, if p[2] > 0.0 { p[2] } else { 1.0 }],
            _ => [0.0; 3],
        };
    }
    s.brake_dx = 1.0 + g("BRAKE_DX_MOD").unwrap_or(0.0).clamp(-0.5, 0.5);
}

/// [AWD] FRONT_SHARE is percent, always (A1 quattro 98, Gallardo 1): read as
/// a share it was capped at 1, and every AC1 four-wheel-drive car drove its
/// front wheels alone.
fn front_share(dt: &Ini) -> f32 {
    (dt.f32_or("AWD", "FRONT_SHARE", 40.0) / 100.0).clamp(0.0, 1.0)
}

/// An AC1 AWD / AWD2 car's differentials and clutches (as our converter
/// carries them into EVO: the models are the same ones).
fn awd(dt: &Ini, ty: &str, ini: &dyn Fn(&str) -> Option<Ini>, lut: &dyn Fn(&str) -> Vec<(f32, f32)>) -> Option<crate::evophys::Awd> {
    use crate::evophys::{Awd, AwdClutch, CtrlStage, Diff, DiffKind, DynCtrl};
    let diff = |sec: &str, pre: &str| {
        let g = |k: &str| dt.f32(sec, &format!("{pre}{k}")).or(dt.f32("DIFFERENTIAL", k).filter(|_| pre.starts_with("REAR"))).unwrap_or(0.0);
        let mut d = Diff { power: g("POWER").clamp(0.0, 1.0), coast: g("COAST").clamp(0.0, 1.0), preload: g("PRELOAD").max(0.0), ..Default::default() };
        if d.power >= 1.0 && d.coast >= 1.0 {
            d.kind = DiffKind::Spool;
        }
        d
    };
    match ty {
        "AWD" | "4WD" => {
            let mut centre = diff("AWD", "CENTRE_DIFF_");
            if centre.kind != DiffKind::Spool {
                centre.kind = DiffKind::EpiLsd;
            }
            Some(Awd {
                front: Some(diff("AWD", "FRONT_DIFF_")),
                rear: Some(diff("AWD", "REAR_DIFF_")),
                centre: Some(centre),
                // (an epicyclic one: the kind that splits unevenly)
                centre_ty: 4,
                front_share: front_share(dt),
                clutches: Vec::new(),
            })
        }
        "AWD2" => {
            // the centre clutch as one clutch per front wheel, half the torque
            // each: ctrl_awd2.ini's (its output is the lock torque, N m), else
            // AC1's ramp - N m per rad/s between the axles, up to a maximum -
            // which EVO's clutch (torque x dw / (|dw| + 1)) meets at 3 rad/s
            let mut stages = ini("ctrl_awd2.ini").map(|c| super::hybrid::stages(&c, lut, false, 0.5)).unwrap_or_default();
            if !stages.iter().any(|s| s.mode == 1) {
                let (ramp, max) = (dt.f32_or("AWD2", "CENTRE_RAMP_TORQUE", 0.0), dt.f32_or("AWD2", "CENTRE_MAX_TORQUE", f32::MAX));
                stages = vec![CtrlStage { input: 17, mode: 1, konst: (4.0 * ramp).min(max).max(0.0) * 0.5, rate: 444.0, ..Default::default() }];
            }
            let clutch = |pos: u32| AwdClutch { pos, ctrl: DynCtrl { stages: stages.clone() }, ..Default::default() };
            Some(Awd { front: Some(diff("AWD2", "FRONT_DIFF_")), rear: Some(diff("AWD2", "REAR_DIFF_")), clutches: vec![clutch(0), clutch(1)], ..Default::default() })
        }
        _ => None,
    }
}

/// The auto-shift rpm: the first given that is within reach (a drift mod's
/// AI shifts at 1900 of 7400), kept under the limiter it would else sit on.
fn shift_point(own: Option<f32>, ai: Option<f32>, limiter: f32) -> f32 {
    own.into_iter().chain(ai).find(|v| *v > 0.5 * limiter).unwrap_or(0.95 * limiter).min(0.97 * limiter)
}

/// The automatic clutch's window, rpm: MIN_RPM / MAX_RPM (1500 / 2500 when
/// either is missing), moved over an idle it would bite at. AC1's engine
/// cannot stall; the game's, which runs these cars, is dragged under the revs
/// it makes power at, and the car crawls off the line for seconds. Every
/// stock car idles with the clutch open.
fn clutch_window(dt: &Ini, idle: f32, limiter: f32) -> (f32, f32) {
    let g = |k: &str| dt.f32("AUTOCLUTCH", k).filter(|v| *v > 0.0);
    let (lo, hi) = match (g("MIN_RPM"), g("MAX_RPM")) {
        (Some(a), Some(b)) => (a, b),
        _ => (1500.0, 2500.0),
    };
    if lo >= idle {
        return (lo, hi);
    }
    let from = (idle * 1.1).round();
    // (it still closes where AC1's does when that is far enough up: an
    // Indycar's 1200 - 9000 over an idle of 6000)
    (from, hi.max(from + 500.0).min(limiter.max(from + 400.0) * 0.9).max(from + 200.0).round())
}

fn folder_name(d: &Path) -> String {
    d.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()
}

/// The coilover of a wheel on CSP's free multibody suspension (TYPE=COSMIC):
/// its `[<sec>_COILOVER_0]` between two points, near upright on every car seen.
/// Its length at the design pose is the points' distance; it bears no load
/// there (PULL_FORCE 0), MIN_LENGTH / MAX_LENGTH are its stops (END_RATE),
/// the soft end BUMPSTOP_GAP before them.
fn cosmic_coilover(s: &Ini, sec: &str) -> Option<crate::evophys::Coilover> {
    use crate::evophys::{BumpStop, Damper};
    let c = format!("{sec}_COILOVER_0");
    let c = c.as_str();
    let (a, b) = (Vec3::from(s.vec3(c, "POS_A")?), Vec3::from(s.vec3(c, "POS_B")?));
    let len = (a - b).length();
    let k = s.f32(c, "RATE").filter(|k| *k > 0.0)?;
    let end = s.f32_or(c, "END_RATE", 250_000.0);
    let gap = s.f32_or(c, "BUMPSTOP_GAP", 0.0);
    let stop = |range: f32| BumpStop { range: range.max(0.01), reference: 1.0, force: end, gamma: 1.0, length: 0.0, damping: 0.0 };
    let (lo, hi) = (s.f32_or(c, "MIN_LENGTH", len - 0.1), s.f32_or(c, "MAX_LENGTH", len + 0.1));
    let nz = |v: f32, d: f32| if v != 0.0 { v } else { d };
    let (bump, rebound) = (s.f32_or(c, "DAMP_BUMP", 3000.0), s.f32_or(c, "DAMP_REBOUND", 5000.0));
    Some(crate::evophys::Coilover {
        k,
        k_prog: 0.0,
        collar: 0.0,
        helper_k: 0.0,
        helper_range: 0.0,
        stop_up: stop(len - lo - gap),
        stop_down: stop(hi - len - gap),
        damper: Damper {
            slow_bump: bump,
            slow_rebound: rebound,
            fast_bump: nz(s.f32_or(c, "DAMP_FAST_BUMP", 0.0), bump),
            fast_rebound: nz(s.f32_or(c, "DAMP_FAST_REBOUND", 0.0), rebound),
            fast_threshold_bump: nz(s.f32_or(c, "DAMP_FAST_BUMPTHRESHOLD", 0.0), 0.2),
            fast_threshold_rebound: nz(s.f32_or(c, "DAMP_FAST_REBOUNDTHRESHOLD", 0.0), 0.2),
            lut: None,
            lut_scale: 1.0,
            setup_c: None,
        },
    })
}

/// The EVO coilover from an AC1 wheel section (see module doc).
fn coilover(s: &Ini, sec: &str) -> crate::evophys::Coilover {
    use crate::evophys::{BumpStop, Damper};
    if s.str_or(sec, "TYPE", "").eq_ignore_ascii_case("COSMIC") && s.f32(sec, "SPRING_RATE").is_none() {
        if let Some(c) = cosmic_coilover(s, sec) {
            return c;
        }
    }
    let k = s.f32_or(sec, "SPRING_RATE", 0.0);
    let rod = s.f32_or(sec, "ROD_LENGTH", 0.0);
    // (a live axle's have no packer and stops of a fixed rate: SuspensionAxle::step)
    let axle = s.str_or(sec, "TYPE", "").eq_ignore_ascii_case("AXLE");
    let rate = s.f32(sec, "BUMP_STOP_RATE").filter(|r| *r != 0.0 && !axle).unwrap_or(500_000.0);
    let up = s.f32_or(sec, "BUMPSTOP_UP", 0.0);
    let packer = if axle { 0.0 } else { s.f32_or(sec, "PACKER_RANGE", 0.0) };
    // AC1 has two: the packer (travel incl. the rod past PACKER_RANGE) and
    // the bump stop (travel without it past BUMPSTOP_UP), at the same rate.
    // EVO has one: the first to touch.
    let mut range_up = if up > 0.0 { up } else { f32::INFINITY };
    if packer > 0.0 {
        range_up = range_up.min(packer - rod);
    }
    if !range_up.is_finite() {
        range_up = 0.15;
    }
    let dn = s.f32_or(sec, "BUMPSTOP_DN", 0.0);
    // (a spring all the way: EVO's turns solid past its length, at once with
    // none, and a car resting on its packers stood 2-3 cm high. One no spring
    // of the car's could carry it on - a monster truck's 10 N/m - stays solid)
    let length = if rate.max(k) < 2000.0 { 0.0 } else { 1.0 };
    let stop = |range: f32| BumpStop { range, reference: 1.0, force: rate, gamma: 1.0, length, damping: 0.0 };
    let slow_b = s.f32_or(sec, "DAMP_BUMP", 0.0);
    let slow_r = s.f32_or(sec, "DAMP_REBOUND", 0.0);
    // the game's fall-backs: a fast rate of 0 is the slow one, a threshold
    // of 0 is 0.2 m/s
    let nz = |v: f32, d: f32| if v != 0.0 { v } else { d };
    crate::evophys::Coilover {
        k,
        k_prog: s.f32_or(sec, "PROGRESSIVE_SPRING_RATE", 0.0),
        collar: rod,
        helper_k: 0.0,
        helper_range: 0.0,
        stop_up: stop(range_up),
        stop_down: stop(if dn > 0.0 { dn } else { 0.15 }),
        damper: Damper {
            slow_bump: slow_b,
            slow_rebound: slow_r,
            fast_bump: nz(s.f32_or(sec, "DAMP_FAST_BUMP", 0.0), slow_b),
            fast_rebound: nz(s.f32_or(sec, "DAMP_FAST_REBOUND", 0.0), slow_r),
            fast_threshold_bump: nz(s.f32_or(sec, "DAMP_FAST_BUMPTHRESHOLD", 0.0), 0.2),
            fast_threshold_rebound: nz(s.f32_or(sec, "DAMP_FAST_REBOUNDTHRESHOLD", 0.0), 0.2),
            lut: None,
            lut_scale: 1.0,
            setup_c: None,
        },
    }
}

/// The third spring of an axle, [HEAVE_FRONT] / [HEAVE_REAR], on the mean
/// height of its two hubs: the full force on each, compressed by the corners'
/// own ROD_LENGTH `rod` on top (acs.exe HeaveSpring::step, and EVO's). Its
/// stops are of the fixed rate, its packer of BUMP_STOP_RATE: EVO has one,
/// the first to touch. Both games run them on double wishbones only.
fn heave(s: &Ini, sec: &str, rod: f32) -> Option<crate::evophys::Coilover> {
    let sec = format!("HEAVE_{sec}");
    s.f32(&sec, "SPRING_RATE").filter(|k| *k != 0.0)?;
    let mut c = coilover(s, &sec);
    let (up, packer) = (s.f32_or(&sec, "BUMPSTOP_UP", 0.0), s.f32_or(&sec, "PACKER_RANGE", 0.0));
    c.collar = rod;
    (c.stop_up.range, c.stop_down.force) = (if up != 0.0 { up } else { 1.0 }, 500_000.0);
    if packer != 0.0 && packer - rod < c.stop_up.range {
        c.stop_up.range = packer - rod;
    } else {
        c.stop_up.force = 500_000.0;
    }
    if s.f32_or(&sec, "BUMPSTOP_DN", 0.0) == 0.0 {
        c.stop_down.range = 1.0;
    }
    Some(c)
}

/// Both axles' third springs, with all four corners on wishbones.
fn heaves(s: &Ini, geo: &[Geometry; 2], coil: &[crate::evophys::Coilover; 2]) -> [Option<crate::evophys::Coilover>; 2] {
    if geo.iter().any(|g| g.kind != SuspKind::DoubleWishbone) {
        return [None; 2];
    }
    [heave(s, "FRONT", coil[0].collar), heave(s, "REAR", coil[1].collar)]
}

/// Wheel travel (from design ride, + compression) that holds `load` N, with
/// the axle's third spring `heave` helping. `line`: a strut's compression
/// against the wheel's travel (it leans: both its travel and its push are the
/// smaller for it); without one the spring stands on the wheel.
fn static_travel(c: &crate::evophys::Coilover, heave: Option<&crate::evophys::Coilover>, line: Option<&[(f32, f32)]>, load: f32) -> f32 {
    let on = |x: f32| line.map_or((x, 1.0), |t| crate::suspkin::comp_at(t, x));
    let (mut lo, mut hi) = (-0.3f32, 0.5f32);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        let (x, m) = on(mid);
        if c.force(x, 0.0).0 * m + heave.map_or(0.0, |h| h.force(mid, 0.0).0) < load {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let x = 0.5 * (lo + hi);
    if c.stop_up.length == 0.0 { x.min(c.stop_up.range) } else { x }
}

/// An AC1 clutch / blip profile section: POINT_0 (ms to the first state),
/// POINT_1 (ms the second starts), POINT_2 (ms it ends).
fn profile(d: &Ini, sec: &str, from: f32, to: f32, scale_s: bool) -> Vec<(f32, f32)> {
    let (Some(a), Some(b), Some(c)) = (d.f32(sec, "POINT_0"), d.f32(sec, "POINT_1"), d.f32(sec, "POINT_2")) else { return Vec::new() };
    let t = |ms: f32| if scale_s { ms * 0.001 } else { ms };
    vec![(0.0, from), (t(a), to), (t(b), to), (t(c), from)]
}

/// tyres.ini's default compound's sections (front, rear) and its index.
fn tyre_sections(tyres: &Ini) -> (String, String, usize) {
    let ci = tyres.f32("COMPOUND_DEFAULT", "INDEX").map_or(0, |v| v.max(0.0) as usize);
    let ci = crate::envc::var("EVOVIEW_AC1_COMPOUND").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(ci);
    let sec_of = |base: &str, n: usize| if n == 0 { base.to_string() } else { format!("{base}_{n}") };
    if tyres.has(&sec_of("FRONT", ci)) { (sec_of("FRONT", ci), sec_of("REAR", ci), ci) } else { ("FRONT".to_string(), "REAR".to_string(), 0) }
}

/// AC1's CG height at design ride: the mean of radius - BASEY front and rear.
fn cg_height(radius: [f32; 2], base_y: [f32; 2]) -> f32 {
    // (a monster truck's is over 1.5 m)
    (0.5 * ((radius[0] - base_y[0]) + (radius[1] - base_y[1]))).clamp(0.15, 3.0)
}


/// The wheel centres at rest (front and rear axle: z along, y up) in the
/// car frame (origin on the ground under the CG at design ride): the design
/// points (CG height + BASEY) plus the spring's static travel under the
/// corner's share of the sprung weight - where the physics settles, so
/// where the model's wheels belong (ac1/car.rs turns the model to that
/// line, replayscene places it on it).
pub fn rest_hubs(dir: &Path) -> Option<[(f32, f32); 2]> {
    let f = Files::open(dir).ok()?;
    let (car, susp, tyres) = (f.ini("car.ini"), f.ini("suspensions.ini"), f.ini("tyres.ini"));
    let (tf, tr, _) = tyre_sections(&tyres);
    let radius = [tyres.f32_or(&tf, "RADIUS", 0.31), tyres.f32_or(&tr, "RADIUS", 0.31)];
    let secs = ["FRONT", "REAR"];
    let base_y = secs.map(|s| susp.f32_or(s, "BASEY", -0.1));
    let cg_h = cg_height(radius, base_y);
    let wb = susp.f32_or("BASIC", "WHEELBASE", 2.6);
    let cgf = susp.f32_or("BASIC", "CG_LOCATION", 0.5);
    let sv = susp.f32_or("HEADER", "VERSION", 1.0);
    let (kg_l, tank) = fuel(&car);
    let m_fuel = car.f32_or("FUEL", "FUEL", 0.0).max(0.0) * kg_l;
    let total = car.f32_or("BASIC", "TOTALMASS", 1200.0) + m_fuel;
    let geo = secs.map(|s| geometry(&susp, s, sv));
    let coil = secs.map(|s| coilover(&susp, s));
    let heave = heaves(&susp, &geo, &coil);
    let z = [(1.0 - cgf) * wb, -cgf * wb];
    let load = spring_loads(&geo, total, cgf, wb, tank, m_fuel);
    Some([0, 1].map(|ax| {
        let x = static_travel(&coil[ax], heave[ax].as_ref(), geo[ax].spring.as_deref(), load[ax]);
        (z[ax], cg_h + base_y[ax] + x)
    }))
}

/// The physics of `ac1:<folder>`, its aero, and the AC1 extras. `pkg`: content.kspkg (the EVO tyres).
pub fn load(pkg: &Path, name: &str) -> Result<(Physics, crate::lapsim::AeroSet, Extra), String> {
    let dir = car_folder(name)?;
    let f = Files::open(&dir)?;
    let car = f.ini("car.ini");
    let susp = f.ini("suspensions.ini");
    let eng = f.ini("engine.ini");
    let dt = f.ini("drivetrain.ini");
    let brakes = f.ini("brakes.ini");
    let tyres = f.ini("tyres.ini");
    let el = f.ini("electronics.ini");
    let mut notes: Vec<String> = Vec::new();
    if f.from_acd {
        notes.push("data from data.acd".into());
    } else {
        notes.push("data from the loose data/ folder".into());
    }

    // ---- body ----
    let mass_dry = car.f32_or("BASIC", "TOTALMASS", 1200.0);
    let fuel_l = car.f32_or("FUEL", "FUEL", 0.0).max(0.0);
    let inertia = car.vec3("BASIC", "INERTIA").map(Vec3::from).unwrap_or(Vec3::new(1.8, 1.2, 4.3));
    let wb = susp.f32_or("BASIC", "WHEELBASE", 2.6);
    let cgf = susp.f32_or("BASIC", "CG_LOCATION", 0.5);
    let sv = susp.f32_or("HEADER", "VERSION", 1.0);
    let secs = ["FRONT", "REAR"];
    let track = secs.map(|s| susp.f32_or(s, "TRACK", 1.5));
    let base_y = secs.map(|s| susp.f32_or(s, "BASEY", -0.1));
    let coil = secs.map(|s| coilover(&susp, s));
    let geo = secs.map(|s| geometry(&susp, s, sv));
    let heave = heaves(&susp, &geo, &coil);
    if heave.iter().any(|h| h.is_some()) {
        notes.push(format!("third springs {:?} N/m", heave.map(|h| h.map_or(0.0, |h| h.k))));
    }
    let arb = [susp.f32_or("ARB", "FRONT", 0.0), susp.f32_or("ARB", "REAR", 0.0)];
    match geo[1].layout.as_deref() {
        Some(crate::carphys::Layout::Axle { links, attach, lat_k, torque_reaction, .. }) => {
            notes.push(format!("rear: live axle on {} rods, springs at {attach:.2} of the half track, leaf springs {lat_k:.0} N/m sideways, torque reaction {torque_reaction:.2}", links.len()));
        }
        _ if geo[1].kind == SuspKind::Axle => notes.push("rear: live axle without its rods - run as independent wheels".into()),
        _ => {}
    }

    // ---- tyres: the default compound's size + carcass, EVO grip ----
    let (tf, tr, ci) = tyre_sections(&tyres);
    let radius = [tyres.f32_or(&tf, "RADIUS", 0.31), tyres.f32_or(&tr, "RADIUS", 0.31)];
    let width = [tyres.f32_or(&tf, "WIDTH", 0.22), tyres.f32_or(&tr, "WIDTH", 0.22)];
    let (kg_per_l, tank) = fuel(&car);
    let total = mass_dry + fuel_l * kg_per_l;
    let corner = [total * G * cgf * 0.5, total * G * (1.0 - cgf) * 0.5];
    let p = crate::pkg::Package::open_filtered(pkg, &["content\\cars\\common_phsx\\"])
        .map_err(|e| format!("the EVO tyres: {e}"))?;
    let cat = super::tyremap::catalogue(&p);
    if cat.is_empty() {
        return Err("no EVO tyres (content\\cars\\common_phsx\\tyres) in the EVO install".into());
    }
    let script = crate::carscript::Source::read(&folder_name(&f.dir), &f.texts()).map(std::sync::Arc::new);
    let mut tyre_models: [Option<TyreModel>; 2] = [None, None];
    let mut thermal: [Option<crate::tyretherm::Data>; 2] = [None, None];
    let mut tyre_map = [String::new(), String::new()];
    // (the family is one for the car, by the axles' mean friction)
    let mu_of = |ax: usize, sec: &str| tyre_grip(&tyres, sec, &f.lut(&tyres.str_or(sec, "DY_CURVE", "")), corner[ax]).1;
    let mean_mu = GRIP_K * (mu_of(0, &tf) * cgf + mu_of(1, &tr) * (1.0 - cgf));
    for (ax, sec) in [&tf, &tr].into_iter().enumerate() {
        let name = tyres.str_or(sec, "NAME", "");
        let short = tyres.str_or(sec, "SHORT_NAME", "");
        let (dy0, mu) = tyre_grip(&tyres, sec, &f.lut(&tyres.str_or(sec, "DY_CURVE", "")), corner[ax]);
        let class = super::tyremap::ac1_class(&name, &short, dy0);
        let slick = name.to_ascii_lowercase().contains("slick") && !name.to_ascii_lowercase().contains("semi");
        let class = if class == super::tyremap::Class::Slick && !slick { super::tyremap::Class::Semislick } else { class };
        let want = super::tyremap::Want { class, width: width[ax], radius: radius[ax], mu: mean_mu };
        let t = super::tyremap::pick(&cat, &want).ok_or("no EVO tyre matched")?;
        let td = p.read(p.by_path[&t.path]);
        let Some((a, b)) = sub(&td, 4) else { return Err(format!("{}: no tyre model", t.path)) };
        let g = |n: u32| f32_in(&td, a, b, n).unwrap_or(0.0);
        let mut sctm = crate::sctm::Sctm::from_compound(&td).ok_or_else(|| format!("{}: no SCTM data", t.path))?;
        // the car's own grip: EVO's tyre lifted or lowered to the friction
        // AC1's holds at the car's static load, with its load sensitivity,
        // both ways. A family's level is one number for every car in it: an
        // Indycar's slick held 1.57 for its own 1.80, a hatchback's street
        // tyre more than it should. EVOVIEW_AC1_GRIP=0: the family's
        if crate::envc::var("EVOVIEW_AC1_GRIP").map_or(true, |v| v != "0") {
            let at = |axis: char, z: f32| grip(&tyres, sec, axis, &f.lut(&tyres.str_or(sec, &format!("D{axis}_CURVE"), "")), z).1;
            for (axis, k, ls) in [('Y', &mut sctm.ky, &mut sctm.ls_y), ('X', &mut sctm.kx, &mut sctm.ls_x)] {
                (*k, *ls) = own_grip(at(axis, corner[ax]), at(axis, 0.7 * corner[ax]), at(axis, 1.4 * corner[ax]), corner[ax]);
            }
            ac1_shape(&mut sctm, &tyres, sec, corner[ax]);
        }
        // the AC1 wheel: its size, on the EVO family's carcass - radial rate,
        // damping, and the spin inertia by width x radius^2 - as Kunos did
        // with the cars both games have (inertia, AC1 -> EVO: MX-5 0.66 ->
        // 1.70, AE86 0.83 -> 1.70, Supra 1.36 -> 2.36, F2004 1.24 -> 3.28)
        // and as the converter does. EVOVIEW_AC1_CARCASS=1: AC1's own
        if crate::envc::var("EVOVIEW_AC1_CARCASS").is_ok_and(|v| v == "1") {
            sctm.rate = tyres.f32(sec, "RATE").filter(|r| *r > 1000.0).unwrap_or(sctm.rate);
            sctm.rate_prog = 0.0;
            sctm.damping = tyres.f32(sec, "DAMP").filter(|r| *r > 0.0).unwrap_or(sctm.damping);
            sctm.inertia = tyres.f32(sec, "ANGULAR_INERTIA").filter(|r| *r > 0.0).unwrap_or(sctm.inertia);
        } else if t.width > 0.05 && t.radius > 0.1 {
            sctm.inertia *= (width[ax] / t.width) * (radius[ax] / t.radius).powi(2);
        }
        sctm.radius = radius[ax];
        // AC1's HUB_MASS is the whole unsprung corner (no tyre mass of its own)
        if geo[ax].hub_mass > 0.0 {
            sctm.mass = 0.5;
        }
        tyre_models[ax] = Some(TyreModel { dy0: sctm.ky * sctm.fz0.powf(sctm.ls_y - 1.0), dx0: sctm.kx * sctm.fz0.powf(sctm.ls_x - 1.0), ls_y: sctm.ls_y, ls_x: sctm.ls_x, fz0: g(5), peak_deg: sctm.tan_peak.atan().to_degrees(), sctm: Some(sctm) });
        let mut th = crate::tyretherm::Data::read(&td, &mut |c: &str| {
            let k = c.to_ascii_lowercase().replace('/', "\\");
            p.by_path.get(&k).map(|e| crate::carphys::read_curve(&p.read(*e))).unwrap_or_default()
        });
        if let Some(th) = th.as_mut() {
            th.width = width[ax];
            th.radius = radius[ax];
            th.rim_radius = tyres.f32_or(sec, "RIM_RADIUS", th.rim_radius);
            // the car's own grip by temperature, deg C on both sides (EVO's
            // curves are AC1's in form: 0.6 from 250 on most of either)
            let c = f.lut(&tyres.str_or(&format!("THERMAL_{sec}"), "PERFORMANCE_CURVE", ""));
            let peak = c.iter().map(|p| p.1).fold(0.0, f32::max);
            // EVOVIEW_AC1_TCURVE=0: the stand-in tyre's
            let own = crate::envc::var("EVOVIEW_AC1_TCURVE").map_or(true, |v| v != "0");
            if own && c.len() >= 2 && (0.5..=2.0).contains(&peak) && c.iter().all(|p| p.1 >= 0.0) {
                th.refit(c, sctm.d_y(3000.0), corner[ax]);
            }
            // a car its script presses to the ground (a T-180: 2 t of it at
            // 340 km/h) on its own radial rate. The stand-in, an F1 car's
            // slick of 80 kN/m at its 10 psi, was flat at 9 kN a wheel: from
            // 320 km/h they went through the road and were thrown off it
            if script.as_ref().is_some_and(|s| s.rods.is_some()) {
                if let (Some(rate), Some(m)) = (tyres.f32(sec, "RATE").filter(|r| *r > 1000.0), tyre_models[ax].as_mut().and_then(|m| m.sctm.as_mut())) {
                    th.spring_gain = tyres.f32_or(sec, "PRESSURE_SPRING_GAIN", th.spring_gain);
                    th.spring_curve.clear();
                    (m.rate, m.rate_prog) = (rate - (th.start_p() - th.ideal_p) * th.spring_gain, 0.0);
                }
            }
        }
        thermal[ax] = th;
        let evo_mu = t.mu(corner[ax]);
        tyre_map[ax] = format!("{} \"{name}\" {:.3}x{:.3} mu {mu:.3} @ {:.0} N -> {} ({}, {:.3}x{:.3}, EVO mu {evo_mu:.3})",
            class.name(), width[ax], radius[ax], corner[ax], t.path.trim_start_matches(super::tyremap::ROOT), t.family, t.width, t.radius);
    }
    notes.push(format!("tyre compound {ci}: {} / {}", tyres.str_or(&tf, "NAME", "?"), tyres.str_or(&tr, "NAME", "?")));

    // ---- the car frame ----
    let cg_h = cg_height(radius, base_y);
    let zf = (1.0 - cgf) * wb;
    let zr = -cgf * wb;
    let anchors = [
        Vec3::new(-track[0] * 0.5, cg_h + base_y[0], zf),
        Vec3::new(track[0] * 0.5, cg_h + base_y[0], zf),
        Vec3::new(-track[1] * 0.5, cg_h + base_y[1], zr),
        Vec3::new(track[1] * 0.5, cg_h + base_y[1], zr),
    ];
    let go = car.vec3("BASIC", "GRAPHICS_OFFSET").map(Vec3::from).unwrap_or(Vec3::ZERO);
    let pitch = car.f32_or("BASIC", "GRAPHICS_PITCH_ROTATION", 0.0).to_radians();
    let kn5_to_car = Mat4::from_translation(Vec3::new(0.0, cg_h, 0.0) + go) * Mat4::from_rotation_x(pitch);
    notes.push(format!("BASEY {:.3}/{:.3}, wheel radius {:.3}/{:.3}, GRAPHICS_OFFSET {:?}, GRAPHICS_PITCH_ROTATION {:.2} deg",
        base_y[0], base_y[1], radius[0], radius[1], go, pitch.to_degrees()));

    // ---- engine ----
    let power_file = eng.str_or("HEADER", "POWER_CURVE", "power.lut");
    let mut torque = f.lut(&power_file);
    torque.retain(|p| p.0.is_finite() && p.1.is_finite());
    // (a car its script drives has no curve of its own: the T-180 Talon's and
    // Fumee's power.lut is `0|0`)
    if torque.len() < 2 && f.get("script.lua").is_some() {
        torque = vec![(0.0, 0.0), (10_000.0, 0.0)];
    }
    if torque.len() < 2 {
        return Err(format!("{}: no power curve ({power_file})", dir.display()));
    }
    let idle = eng.f32_or("ENGINE_DATA", "MINIMUM", 900.0);
    let mut limiter = eng.f32_or("ENGINE_DATA", "LIMITER", 0.0);
    if limiter <= 0.0 {
        // no limiter: where the curve ends (its last point with torque)
        limiter = torque.iter().filter(|p| p.1 > 0.0).map(|p| p.0).fold(0.0, f32::max);
        notes.push(format!("LIMITER 0: the power curve's end, {limiter:.0} rpm"));
    }
    let coast_rpm = eng.f32_or("COAST_REF", "RPM", limiter);
    let coast_t = eng.f32_or("COAST_REF", "TORQUE", 0.0).abs();
    // ⚠ EVO's engine takes the coast curve SIGNED (rigcar: coast_signed):
    // positive below idle - that hump is what holds the idle, the zero
    // crossing is the idle - and a drag above it. The old positive ramp
    // (0, 0) -> (COAST_REF rpm, +torque) drove the engine: an AC1 car left
    // alone revved to its limiter in 2 s (and stalled once the clutch bit).
    // Now EVO's shape: a hump of a quarter of the peak torque (30..90 N m,
    // the MX-5 NA has 35, the M4 GT3 80) under AC1's MINIMUM, zero there,
    // then AC1's own linear coast (COAST_REF: torque x rpm / ref rpm).
    let peak = torque.iter().map(|p| p.1).fold(0.0f32, f32::max);
    let (c_rpm, c_t) = if coast_t > 0.0 && coast_rpm > 0.0 { (coast_rpm, coast_t) } else { (limiter.max(3000.0), 0.1 * peak) };
    let k = c_t / c_rpm;
    let hump = (0.25 * peak).clamp(30.0, 90.0);
    let coast = vec![
        (0.0, 0.6 * hump),
        (0.6 * idle, hump),
        (0.85 * idle, 0.6 * hump),
        (idle, 0.0),
        (idle * 1.5, -k * idle * 1.5),
        (c_rpm.max(idle * 2.0), -k * c_rpm.max(idle * 2.0)),
        (c_rpm.max(idle * 2.0) * 2.0, -k * c_rpm.max(idle * 2.0) * 2.0),
    ];
    let has_ini = |n: &str| f.get(n).map(Ini::parse);
    let ctrl = |n: &str| crate::evophys::DynCtrl { stages: has_ini(n).map(|c| super::hybrid::stages(&c, &|l| f.lut(l), false, 1.0)).unwrap_or_default() };
    let mut turbos = Vec::new();
    // (one pair a gear on some: the 488 GTB has fourteen)
    for n in 0..64 {
        let s = format!("TURBO_{n}");
        if !eng.has(&s) {
            break;
        }
        let t = Turbo {
            max_boost: eng.f32_or(&s, "MAX_BOOST", 0.0),
            wastegate: eng.f32_or(&s, "WASTEGATE", 0.0),
            rpm_ref: eng.f32_or(&s, "REFERENCE_RPM", 0.0),
            gamma_rpm: eng.f32_or(&s, "GAMMA", 1.0),
            ctrl: super::hybrid::steady(&ctrl(&format!("ctrl_turbo{n}.ini")), limiter),
            // a boost (or wastegate) of gear, revs, throttle: its output
            // stands in for MAX_BOOST (WASTEGATE), as in EVO
            dyn_ctrl: ctrl(&format!("ctrl_turbo{n}.ini")),
            wg_ctrl: ctrl(&format!("ctrl_wastegate{n}.ini")),
            // the boost knob: its share of the wastegate's pressure
            adjustable: eng.f32_or(&s, "COCKPIT_ADJUSTABLE", 0.0) != 0.0,
            level: if eng.f32_or(&s, "COCKPIT_ADJUSTABLE", 0.0) != 0.0 { eng.f32_or("ENGINE_DATA", "DEFAULT_TURBO_ADJUSTMENT", 1.0).clamp(0.0, 1.0) } else { 1.0 },
            // AC1's keep factors, which EVO's loader converts the same way
            // (Turbo::step_lag); AC1 boost is linear in gas
            lag_up: eng.f32_or(&s, "LAG_UP", 0.0),
            lag_dn: eng.f32_or(&s, "LAG_DN", 0.0),
            k_plenum: 0.0,
            gamma_gas: 1.0,
            gamma_rpm_raw: eng.f32_or(&s, "GAMMA", 1.0),
        };
        if t.max_boost > 0.0 || !t.dyn_ctrl.is_empty() {
            turbos.push(t);
        }
    }
    if !turbos.is_empty() {
        notes.push(format!("{} turbo(s), wastegate {:?}, spool lag from LAG_UP / LAG_DN", turbos.len(), turbos.iter().map(|t| t.wastegate).collect::<Vec<_>>()));
        let n = turbos.iter().map(|t: &Turbo| !t.dyn_ctrl.is_empty() as u32 + !t.wg_ctrl.is_empty() as u32).sum::<u32>();
        if n > 0 {
            notes.push(format!("{n} turbo controller(s) (ctrl_turbo / ctrl_wastegate)"));
        }
        if let Some(t) = turbos.iter().find(|t| t.adjustable) {
            notes.push(format!("boost knob at {:.0} %", t.level * 100.0));
        }
    }
    let ers = super::hybrid::ers(&has_ini, &|l| f.lut(l), limiter).map(|(e, note)| {
        notes.push(note);
        e
    });

    // ---- drivetrain ----
    let ty = dt.str_or("TRACTION", "TYPE", "RWD").to_ascii_uppercase();
    let (traction, front_share) = match ty.as_str() {
        "FWD" => (1, None),
        // AWD: a geared split (EVO's FourWD); AWD2: the rears driven, the
        // fronts through a clutch (EVO's AWD)
        "AWD2" => (3, Some(0.0)),
        "AWD" | "4WD" => (2, Some(front_share(&dt))),
        _ => (0, None),
    };
    let count = dt.f32_or("GEARS", "COUNT", 0.0) as usize;
    let gears: Vec<f32> = (1..=count.max(1)).filter_map(|n| dt.f32("GEARS", &format!("GEAR_{n}"))).filter(|r| *r > 0.0).collect();
    let mut diff = crate::evophys::Diff {
        power: dt.f32_or("DIFFERENTIAL", "POWER", 0.0),
        coast: dt.f32_or("DIFFERENTIAL", "COAST", 0.0),
        preload: dt.f32_or("DIFFERENTIAL", "PRELOAD", 0.0),
        ..Default::default()
    };
    if diff.power >= 1.0 && diff.coast >= 1.0 {
        diff.kind = crate::evophys::DiffKind::Spool;
    }
    let blip = profile(&dt, "AUTOBLIP", 0.0, dt.f32_or("AUTOBLIP", "LEVEL", 0.8), false);
    // the automatic box's shift point (AutoShifterData: a road speed, so a
    // slipping clutch does not make it hunt): [AUTO_SHIFTER] UP, else the AI's
    let shift_up = shift_point(dt.f32("AUTO_SHIFTER", "UP"), f.ini("ai.ini").f32("GEARS", "UP"), limiter);
    let gearbox = Gearbox {
        up_time: dt.f32_or("GEARBOX", "CHANGE_UP_TIME", 100.0),
        dn_time: dt.f32_or("GEARBOX", "CHANGE_DN_TIME", 150.0),
        cut_time: dt.f32_or("GEARBOX", "AUTO_CUTOFF_TIME", 0.0),
        gas_cut: 0.0,
        dual_clutch: false,
        shifter: dt.f32_or("GEARBOX", "SUPPORTS_SHIFTER", 0.0) != 0.0,
        inertia: dt.f32_or("GEARBOX", "INERTIA", 0.02),
        protect: false,
        protect_overrev: 0.0,
        autoblip: !blip.is_empty(),
        blip_electronic: dt.f32_or("AUTOBLIP", "ELECTRONIC", 0.0) != 0.0,
        blip_path: String::new(),
        blip,
        lock_n: false,
        protect_msg: false,
        shift_window: dt.f32_or("GEARBOX", "VALID_SHIFT_RPM_WINDOW", 0.0),
        window_gain: dt.f32_or("GEARBOX", "CONTROLS_WINDOW_GAIN", 0.0),
        damage_window: 0.0,
        autoshifter: true,
        as_up: shift_up,
        as_slip: dt.f32("AUTO_SHIFTER", "SLIP_THRESHOLD").filter(|v| *v > 0.0).unwrap_or(0.95),
        as_gas_cut: dt.f32_or("AUTO_SHIFTER", "GAS_CUTOFF_TIME", 0.25),
        // (the game's own when the data has none: 15 % of up)
        as_margin: (shift_up * 0.15).floor(),
    };
    let prof = |key: &str| {
        let s = dt.str_or("AUTOCLUTCH", key, "NONE");
        if s.eq_ignore_ascii_case("NONE") { Vec::new() } else { profile(&dt, &s, 1.0, 0.0, true) }
    };
    let window = clutch_window(&dt, idle, limiter);
    let clutch = Clutch {
        inertia: 0.0,
        max_torque: dt.f32("CLUTCH", "MAX_TORQUE").filter(|t| *t > 0.0).unwrap_or(450.0),
        curve: Vec::new(),
        auto_forced: dt.f32_or("AUTOCLUTCH", "FORCED_ON", 0.0) != 0.0,
        auto_min_rpm: window.0,
        auto_max_rpm: window.1,
        // (rolling, it lets go under AC1's own: an Indycar with an idle of
        // 6000, in 3rd at 85 km/h, opened and closed it for ever)
        auto_hold_rpm: dt.f32("AUTOCLUTCH", "MIN_RPM").filter(|v| *v > 0.0 && *v < window.0),
        auto_on_changes: dt.f32_or("AUTOCLUTCH", "USE_ON_CHANGES", 0.0) != 0.0,
        up_profile: prof("UPSHIFT_PROFILE"),
        down_profile: prof("DOWNSHIFT_PROFILE"),
    };

    // ---- brakes, aids ----
    // the electronic balance (the front share each step in place of
    // FRONT_SHARE) and the brake that steers, + on the right rear; the front
    // share keeps to the setup's range (BrakeSystem::step)
    let controller = |n: &str| super::hybrid::controller(has_ini(n), &|l| f.lut(l));
    let ebb = controller("ctrl_ebb.ini");
    let bias = |k: &str, d: f32| f.ini("setup.ini").f32("FRONT_BIAS", k).map_or(d, |v| v * 0.01);
    let br = crate::evophys::Brakes {
        total: brakes.f32("DATA", "MAX_TORQUE").filter(|t| *t > 0.0).unwrap_or(2000.0),
        front_bias: brakes.f32("DATA", "FRONT_SHARE").map(|b| if b > 1.0 { b * 0.01 } else { b }).unwrap_or(0.7),
        handbrake: brakes.f32_or("DATA", "HANDBRAKE_TORQUE", 0.0),
        ebb_mode: if ebb.is_some() { 2 } else { brakes.has("EBB") as u32 },
        ebb_mult: brakes.f32_or("EBB", "FRONT_SHARE_MULTIPLIER", 1.1),
        ebb_ctrls: ebb.into_iter().collect(),
        steer_brake: controller("steer_brake_controller.ini"),
        bias_lim: (bias("MIN", 0.0), bias("MAX", 1.0)),
        ..Default::default()
    };
    let four_ws = controller("ctrl_4ws.ini");
    let edl = edl(&el);
    for (on, what) in [(br.ebb_mode != 0, "electronic brake balance"), (br.steer_brake.is_some(), "brake steering"), (four_ws.is_some(), "rear-wheel steering"), (edl.is_some(), "electronic differential lock")] {
        if on {
            notes.push(what.into());
        }
    }
    let brake_total = br.total;
    let present = |s: &str| el.f32_or(s, "PRESENT", 0.0) != 0.0;
    // AC1 ABS / TC: levels that cut to 0 past the slip limit (level 0 = off).
    // [ABS_V2] stands in for [ABS] and has the channels (ABS::init)
    let abs_sec = if el.has("ABS_V2") { "ABS_V2" } else { "ABS" };
    let abs = present(abs_sec).then(|| {
        let mut a = crate::evophys::Abs::default();
        let (l, at) = aid_levels(&el, abs_sec, &|v| f.lut(v));
        a.levels = std::iter::once([0.0; 5]).chain(l.iter().map(|&sr| [sr, sr, 0.0, 0.0, 1.0])).collect();
        a.frequency = el.f32_or(abs_sec, "RATE_HZ", 50.0).max(1.0);
        a.channels = if abs_sec == "ABS_V2" { el.f32_or(abs_sec, "CHANNELS", 4.0) as i32 } else { 4 };
        a.min_speed = 20.0 / 3.6;
        a.level = at;
        a.mult = [1.0; 4];
        a
    });
    let tc = present("TRACTION_CONTROL").then(|| {
        let mut t = crate::evophys::Tc::default();
        let (l, at) = aid_levels(&el, "TRACTION_CONTROL", &|v| f.lut(v));
        t.levels = std::iter::once([0.0; 7]).chain(l.iter().map(|&sr| [sr, sr, 0.0, 0.0, 0.0, 0.0, 0.0])).collect();
        t.frequency = el.f32_or("TRACTION_CONTROL", "RATE_HZ", 50.0).max(1.0);
        t.min_speed = el.f32_or("TRACTION_CONTROL", "MIN_SPEED_KMH", 0.0) / 3.6;
        t.level = at;
        t.mult = 1.0;
        t
    });

    // ---- static ride ----
    let load = spring_loads(&geo, total, cgf, wb, tank, total - mass_dry);
    let sag = [0, 1].map(|ax| static_travel(&coil[ax], heave[ax].as_ref(), geo[ax].spring.as_deref(), load[ax]));
    let pickup = [car.f32_or("RIDE", "PICKUP_FRONT_HEIGHT", -0.3), car.f32_or("RIDE", "PICKUP_REAR_HEIGHT", -0.3)];
    let ride = [0, 1].map(|ax| (cg_h + pickup[ax] - sag[ax]).max(0.0));
    let (aero, aero_notes) = super::aero::load(&f, &super::aero::Rest { cg_h, sag, z: [zf, zr] });
    notes.extend(aero_notes);

    let mut p = Physics {
        source: name.to_string(),
        tc2: super::tc2::Tc2::load(&el, &|n| f.get(n).map(|b| String::from_utf8_lossy(b).into_owned()), &|n| f.lut(n)).map(std::sync::Arc::new),
        script,
        mass: total,
        body_box: inertia,
        tank,
        // AC1 cars have no chassis torsion data: rigid
        chassis_torsion: (0.0, 0.0),
        slip_gain: f.ini("aero.ini").f32_or("SLIPSTREAM", "EFFECT_GAIN_MULT", 1.0),
        slip_speed: f.ini("aero.ini").f32_or("SLIPSTREAM", "SPEED_FACTOR_MULT", 1.0),
        wheelbase: wb,
        cg_front: cgf,
        track,
        base_y,
        coil: [0, 1].map(|ax| crate::carphys::Coilover {
            spring: coil[ax].k,
            bump: coil[ax].stop_up.range.max(0.01) + 0.03,
            droop: coil[ax].stop_down.range.max(0.01),
            bump_free: coil[ax].stop_up.range.max(0.003),
            arb: arb[ax],
        }),
        geo,
        steer_lock_deg: car.f32_or("CONTROLS", "STEER_LOCK", 360.0),
        steer_ratio: car.f32_or("CONTROLS", "STEER_RATIO", 14.0),
        ff_mult: car.f32_or("CONTROLS", "FFMULT", 0.0),
        // metres of rack a degree at the road wheel, for the car's own arms
        // (left at EVO's 0.003 the front wheels turned 1.7 times too far on a
        // Miata, 1.4 on an E30). A CSP multibody's says nothing of them
        rod_ratio: car.f32("CONTROLS", "LINEAR_STEER_ROD_RATIO").map(f32::abs).filter(|r| (0.0005..0.008).contains(r)).unwrap_or(0.0),
        four_ws,
        ff_gamma: 0.0,
        // EVO's EngineData `minimum`: no power under it. AC1's MINIMUM is the
        // idle itself, which EVO cars hold well above theirs (MX-5 NA 500
        // under a 1050 idle): half of it
        idle_rpm: 0.5 * idle,
        limiter_rpm: limiter,
        limiter_raw: limiter,
        torque,
        turbos,
        power_mult: 1.0,
        tyre_radius: Some(radius[1]),
        tyres: tyre_models,
        thermal,
        traction,
        coilover: coil,
        heave,
        flexbar: [0.0; 2],
        engine_inertia: eng.f32_or("ENGINE_DATA", "INERTIA", 0.1),
        setup_source: String::new(),
        align: [None, None],
        gearbox,
        clutch,
        abs,
        tc,
        coast,
        diff,
        brakes: br,
        limits: Default::default(),
        engine_source: format!("{name} engine.ini + {power_file}"),
        screen_name: car.str_or("INFO", "SCREEN_NAME", name),
        mass_dry,
        kg_per_l,
        fuel_l,
        brake_base: brake_total,
        pressure: [None, None],
        ride_h: [Some(ride[0]), Some(ride[1])],
        align_design: [None; 2],
        align_wheel: [None; 4],
        geo_raw: [None, None],
        pickup_h: [0.0; 2],
        aero_pts: Vec::new(),
        mesh_offset: None,
        wing: [None, None],
        damper_lut: [None, None],
        user_setup: String::new(),
        electric: false,
        battery: None,
        gears,
        reverse: dt.f32_or("GEARS", "GEAR_R", 0.0).abs(),
        final_drive: dt.f32_or("GEARS", "FINAL", 4.0),
        notes,
        ac1: None,
        maps: Vec::new(),
        map_ix: 0,
        limiter_hysteretic: false,
        limiter_hysteresis: 0.0,
        // LIMITER_HZ, as EVO's field is (Physics::limiter_steps; 0 or none: 50
        // steps in both)
        limiter_cycles: eng.f32_or("ENGINE_DATA", "LIMITER_HZ", 0.0).max(0.0) as u32,
        // (an AC1 car has no audio throttle smoothing, max_turbo_boost or
        // bov threshold: the car sound sends no boost for it)
        audio_tau_ms: 0.0,
        max_turbo_boost: 0.0,
        bov_threshold: 0.0,
        esp: None,
        susp_damage: None,
        edl,
        ers,
        launch: None,
        // the game's engine defaults (carphys::Physics::starter_torque)
        starter_torque: 15.0,
        ignition_time: 0.4,
        perf_modes: 0,
        perf_mode: 0,
        awd: awd(&dt, &ty, &|n| f.get(n).map(Ini::parse), &|v| f.lut(v)),
        lock_ctrl: [None, None, None],
        active_dampers: None,
        lock_max_between: false,
        torsion: None,
        box_colliders: Vec::new(),
    };
    let setup = f.ini("setup.ini");
    let arbs = ["ARB_FRONT", "ARB_REAR"].map(|s| Some([setup.f32(s, "MIN")?, setup.f32(s, "MAX")?, setup.f32_or(s, "STEP", 1000.0)]).filter(|r| r[1] > r[0]));
    let wings = super::aero::setup_wings(&f.ini("aero.ini"), &setup);
    p.wing = [0, 1].map(|ax| wings[ax].as_ref().map(|w| w.angle));
    let extra = Extra { anchors, front_share, kn5_to_car, cg_h, tyre_map, wings, arbs };
    p.ac1 = Some(Box::new(extra.clone()));
    p.sanitise();
    Ok((p, aero, extra))
}

fn sub(d: &[u8], want: u32) -> Option<(usize, usize)> {
    let mut hit = None;
    crate::proto::fields(d, 0, d.len(), |f, v| if f == want && hit.is_none() { hit = v.range() });
    hit
}

fn f32_in(d: &[u8], a: usize, b: usize, want: u32) -> Option<f32> {
    let mut hit = None;
    crate::proto::fields(d, a, b, |f, v| if f == want { if let crate::proto::Val::F32(x) = v { hit = Some(x) } });
    hit
}

/// `--ac1-check <ac1:car>`: the car as evoview's physics reads it.
pub fn print_check(pkg: &Path, name: &str) {
    let name = if super::is_ac1(name) { name.to_string() } else { format!("{}{name}", super::PREFIX) };
    match load(pkg, &name) {
        Err(e) => eprintln!("ac1-check: {e}"),
        Ok((p, (aero, ..), x)) => {
            println!("{} ({}): mass {:.0} kg ({:.0} dry + {:.0} l fuel), CG {:.0}% front {:.3} m high, wheelbase {:.3}, track {:.3}/{:.3}",
                     name, p.screen_name, p.mass, p.mass_dry, p.fuel_l, p.cg_front * 100.0, x.cg_h, p.wheelbase, p.track[0], p.track[1]);
            println!("  anchors {:?}", x.anchors.map(|a| [a.x, a.y, a.z]));
            println!("  kn5 -> car {:?}", x.kn5_to_car.w_axis.truncate());
            let pk = p.peak_torque();
            println!("  engine idle {:.0} limiter {:.0} peak {:?} N m, {:.0} kW max, {} turbo(s), inertia {:.3}",
                     p.idle_rpm, p.limiter_rpm, pk, {
                         let mut best = 0.0f32;
                         let mut r = p.idle_rpm;
                         while r <= p.limiter_rpm { best = best.max(p.engine_torque(r, 1.0).unwrap_or(0.0) * r * 0.10472e-3); r += 50.0; }
                         best
                     }, p.turbos.len(), p.engine_inertia);
            println!("  gears {:?} R {:.3} final {:.3}, traction {} front share {:?}, diff {:?}", p.gears, p.reverse, p.final_drive, p.traction, x.front_share, p.diff);
            println!("  steer lock {:.0} deg ratio {:.1} -> {:.1} deg at the wheel, ffmult {:.2}", p.steer_lock_deg, p.steer_ratio, p.wheel_lock_deg(), p.ff_mult);
            for ax in 0..2 {
                let c = &p.coilover[ax];
                println!("  {} {:?} k {:.0} prog {:.0} rod {:.3} stops +{:.3}/-{:.3} @ {:.0} damp {:.0}/{:.0} fast {:.0}/{:.0} arb {:.0} hub {:.1} kg camber {:.2} mr {:.2} camber gain {:.2} deg/10cm",
                         ["front", "rear"][ax], p.geo[ax].kind, c.k, c.k_prog, c.collar, c.stop_up.range, c.stop_down.range, c.stop_up.force,
                         c.damper.slow_bump, c.damper.slow_rebound, c.damper.fast_bump, c.damper.fast_rebound, p.coil[ax].arb, p.geo[ax].hub_mass,
                         p.geo[ax].static_camber, p.geo[ax].motion_ratio(), p.geo[ax].camber_gain().to_degrees() * 0.1);
                println!("  tyre {}: {}", ["front", "rear"][ax], x.tyre_map[ax]);
            }
            println!("  brakes {:.0} N m, {:.0}% front, handbrake {:.0}; ABS {}; TC {}", p.brakes.total, p.brakes.front_bias * 100.0, p.brakes.handbrake,
                     p.abs.as_ref().map_or("none".into(), |a| format!("{:?} level {}", a.levels.get(1), a.level)),
                     p.tc.as_ref().map_or("none".into(), |t| format!("{:?} level {}", t.levels.get(1), t.level)));
            println!("  aero front {:.4} rear {:.4} drag {:.4} N/(m/s)^2 = {:.0} N downforce, {:.0} N drag at 200 km/h; ride {:?} mm",
                     aero[0], aero[1], aero[2], (aero[0] + aero[1]) * 3086.4, aero[2] * 3086.4, p.ride_h.map(|h| h.map(|v| (v * 1e3) as i32)));
            println!("  clutch {:.0} N m forced {} on-changes {} up {:?} down {:?}; box up {:.0} dn {:.0} cut {:.0} ms, shifter {}, blip {:?}",
                     p.clutch.max_torque, p.clutch.auto_forced, p.clutch.auto_on_changes, p.clutch.up_profile, p.clutch.down_profile,
                     p.gearbox.up_time, p.gearbox.dn_time, p.gearbox.cut_time, p.gearbox.shifter, p.gearbox.blip);
            for n in &p.notes {
                println!("  note: {n}");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coilover_maps_rod_packer_and_stops() {
        let s = Ini::parse(b"[FRONT]\nSPRING_RATE=11708\nPROGRESSIVE_SPRING_RATE=10000\nROD_LENGTH=0.180\nBUMP_STOP_RATE=50000\nBUMPSTOP_UP=0.100\nBUMPSTOP_DN=0.085\nPACKER_RANGE=0.200\nDAMP_BUMP=3500\nDAMP_FAST_BUMP=2100\nDAMP_FAST_BUMPTHRESHOLD=0.100\nDAMP_REBOUND=5500\nDAMP_FAST_REBOUND=0\nDAMP_FAST_REBOUNDTHRESHOLD=0\n");
        let c = coilover(&s, "FRONT");
        assert_eq!(shift_point(Some(7000.0), Some(6500.0), 7400.0), 7000.0);
        assert_eq!(shift_point(None, Some(1900.0), 7400.0), 0.95 * 7400.0);
        // the clutch's window clear of the idle
        let cw = |t: &str, idle: f32, lim: f32| clutch_window(&Ini::parse(t.as_bytes()), idle, lim);
        assert_eq!(cw("[AUTOCLUTCH]\nMIN_RPM=100\nMAX_RPM=200\n", 1500.0, 7100.0), (1650.0, 2150.0));
        assert_eq!(cw("[AUTOCLUTCH]\nMIN_RPM=1200\nMAX_RPM=9000\n", 6000.0, 12_000.0), (6600.0, 9000.0));
        assert_eq!(cw("[AUTOCLUTCH]\nMIN_RPM=0\nMAX_RPM=3000\n", 900.0, 7000.0), (1500.0, 2500.0));
        assert_eq!(shift_point(Some(7700.0), None, 7000.0), 0.97 * 7000.0);
        // four-wheel drive: AWD's share is percent; AWD2's fronts by a clutch
        let d = Ini::parse(b"[AWD]\nFRONT_SHARE=30\nCENTRE_DIFF_POWER=0.6\nREAR_DIFF_PRELOAD=5\n[AWD2]\nCENTRE_RAMP_TORQUE=77\nCENTRE_MAX_TORQUE=1000\n");
        let a = awd(&d, "AWD", &|_| None, &|_| Vec::new()).unwrap();
        assert!((a.front_share - 0.3).abs() < 1e-6 && a.epicyclic().is_some() && a.centre.unwrap().power == 0.6 && a.rear.unwrap().preload == 5.0);
        let ct = Ini::parse(b"[CONTROLLER_0]\nINPUT=GAS\nCOMBINATOR=ADD\nLUT=x\nUP_LIMIT=900\n[CONTROLLER_1]\nINPUT=SPEED_KMH\nCOMBINATOR=MULT\nLUT=x\n");
        let b = awd(&d, "AWD2", &|_| Some(ct.clone()), &|_| vec![(0.0, 0.0), (1.0, 400.0)]).unwrap();
        assert_eq!((b.clutches.len(), b.clutches[1].pos, b.clutches[0].ctrl.stages[0].lut[1].1, b.clutches[0].ctrl.stages[0].up, b.clutches[0].ctrl.stages[1].lut[1].1), (2, 1, 200.0, 450.0, 400.0));
        assert_eq!(awd(&d, "AWD2", &|_| None, &|_| Vec::new()).unwrap().clutches[0].ctrl.stages[0].konst, 154.0);
        assert!(awd(&d, "RWD", &|_| None, &|_| Vec::new()).is_none());
        // grip: by a power law, by CSP's curve, by neither
        let t = Ini::parse(b"[A]\nDY_REF=1.5\nFZ0=3000\nLS_EXPY=0.8\nDY0=1.2\n[B]\nDY_REF=0.5\nDY0=0\nFZ0=3000\nLS_EXPY=0\n[C]\nDY0=1.4\nFZ0=3000\n");
        let curve = [(0.0, 5.0), (2000.0, 1.9), (3000.0, 1.8)];
        assert!((tyre_grip(&t, "A", &[], 1500.0).1 - 1.5 * 0.5f32.powf(-0.2)).abs() < 1e-4);
        // carried into EVO's form it is AC1's at every load, at EVO's level
        let ac1 = |z: f32| 1.6 * (z / 3000.0f32).powf(-0.18);
        let (k, ls) = own_grip(ac1(2500.0), ac1(1750.0), ac1(3500.0), 2500.0);
        for z in [1000.0f32, 2500.0, 6000.0] {
            assert!((k * z.powf(ls - 1.0) - GRIP_K * ac1(z)).abs() < 1e-3);
        }
        let g = tyre_grip(&t, "B", &curve, 2000.0);
        assert!((g.0 - 1.8).abs() < 1e-5 && (g.1 - 1.9).abs() < 1e-5, "{g:?}");
        assert!((tyre_grip(&t, "C", &[], 3000.0).1 - 1.4).abs() < 1e-5);
        assert_eq!(c.collar, 0.18);
        // the packer (0.2 - 0.18 = 0.02 m of travel) touches before the bump stop (0.1)
        assert!((c.stop_up.range - 0.02).abs() < 1e-6);
        assert_eq!(c.stop_down.range, 0.085);
        // fall-backs: fast rebound = slow, threshold 0.2
        assert_eq!(c.damper.fast_rebound, 5500.0);
        assert_eq!(c.damper.fast_threshold_rebound, 0.2);
        // AC1's spring: (t pk + k) t with t = x + rod
        let x = 0.01f32;
        let t = x + 0.18;
        assert!((c.force(x, 0.0).0 - (t * 10000.0 + 11708.0) * t).abs() < 0.5);
        // a static travel that holds 2700 N sits just under the packer
        let s0 = static_travel(&c, None, None, 2700.0);
        assert!(s0 > 0.0 && s0 < 0.02, "{s0}");
    }

    #[test]
    fn aids_and_controllers() {
        let l = |v: &str| parse_inline_lut(v);
        let el = Ini::parse(b"[ABS_V2]\nSLIP_RATIO_LIMIT=0.12\nCURVE=(|0=0|1=0.08|2=0.10|3=0.12|4=0.16|)\nPRESENT=1\nACTIVE=1\n[TRACTION_CONTROL]\nSLIP_RATIO_LIMIT=0.1\nCURVE=\nPRESENT=1\nACTIVE=0\n\
            [EDL]\nPRESENT=1\nACTIVE=1\nMAX_SPIN_POWER=0.8\nMAX_SPIN_COAST=0.1\nBRAKE_TORQUE_POWER=100\nBRAKE_TORQUE_COAST=50\nDEAD_ZONE_POWER=0.3\nDEAD_ZONE_COAST=0.5\n");
        // loosest first, at the entry the car starts with; one level without a table
        assert_eq!(aid_levels(&el, "ABS_V2", &l), (vec![0.16, 0.12, 0.10, 0.08], 2));
        assert_eq!(aid_levels(&el, "TRACTION_CONTROL", &l), (vec![0.1], 0));
        // the wheel that spins half as fast again is braked by (0.5 - 0.3) / 0.5 of 100 N m
        let e = edl(&el).unwrap();
        let t = e.step(5.0, [30.0, 20.0], true);
        assert!((t[0] - 40.0).abs() < 1e-3 && t[1] == 0.0, "{t:?}");
        assert_eq!(e.step(5.0, [30.0, 20.0], false), [0.0, 0.0]);
        // a controller whose input nobody knows reads its table at 0
        let c = Ini::parse(b"[CONTROLLER_0]\nINPUT=STEER_DEG\nCOMBINATOR=ADD\nLUT=(|0=0|90=0.001|)\nUP_LIMIT=1\nDOWN_LIMIT=-1\n[CONTROLLER_1]\nINPUT=SCRIPT_20\nCOMBINATOR=MULT\nLUT=(|0=0.5|1=9|)\nUP_LIMIT=1\nDOWN_LIMIT=-1\n");
        let c = super::super::hybrid::controller(Some(c), &l).unwrap();
        assert_eq!((c.stages[0].input, c.stages[1].input, c.stages[1].konst), (16, 17, 0.5));
        assert!(super::super::hybrid::controller(None, &l).is_none());
    }

    #[test]
    fn weights_as_ac1_shares_them() {
        let strut = geometry(&Ini::parse(b"[F]\nTYPE=STRUT\nHUB_MASS=50\nTOE_OUT=0.0004\nWBTYRE_STEER=0.1,-0.04,-0.15\n"), "F", 2.0);
        let dwb = geometry(&Ini::parse(b"[R]\nTYPE=DWB\nHUB_MASS=40\nTOE_OUT=0.0004\nWBTYRE_STEER=0.1,-0.04,0.15\n"), "R", 2.0);
        // the rod's end goes out in AC1, whichever side of the wheel it is
        assert_eq!((strut.toe_out_linear, dwb.toe_out_linear), (-0.0004, 0.0004));
        // a 1000 kg car, 30 of them fuel a metre behind the middle
        let l = spring_loads(&[strut, dwb], 1000.0, 0.5, 2.5, Vec3::new(0.0, 0.0, -1.0), 30.0);
        let sprung = 1000.0 - 2.0 * (40.0 + 40.0);
        assert!((2.0 * (l[0] + l[1]) / G - (sprung + 2.0 * 10.0)).abs() < 0.01);
        assert!((2.0 * l[1] / G - (0.5 * sprung + 30.0 / 2.5)).abs() < 0.01, "{l:?}");
        assert_eq!(fuel(&Ini::parse(b"[FUEL_EXT]\nKG_PER_LITER=0.832\n[FUELTANK]\nPOSITION=0,-0.08,-0.20\n")), (0.832, Vec3::new(0.0, -0.08, -0.2)));
    }

    #[test]
    fn a_strut_gets_its_rods() {
        // ks_toyota_ae86's front: a leaning strut sinks further on its spring
        // than a wheel on a spring of its own (44.3 mm for 41.9, as the car converter has it)
        let s = Ini::parse(b"[F]\nTYPE=STRUT\nHUB_MASS=46\nRIM_OFFSET=0.098\nROD_LENGTH=0.08\nSPRING_RATE=18000\nBUMP_STOP_RATE=30000\nPACKER_RANGE=0.18\nBUMPSTOP_UP=0.1\nBUMPSTOP_DN=0.045\n\
            STRUT_CAR=0.177,0.5262,-0.018\nSTRUT_TYRE=0.135,-0.1238,0.01125\nWBCAR_BOTTOM_FRONT=0.44,-0.0688,0.425\nWBCAR_BOTTOM_REAR=0.44,-0.0688,0\nWBTYRE_BOTTOM=0.135,-0.1238,0.01125\nWBCAR_STEER=0.44,-0.0688,-0.1\nWBTYRE_STEER=0.135,-0.1238,-0.1\n");
        let g = geometry(&s, "F", 4.0);
        assert!(crate::rigwish::Links::layouts_ok([&g, &g]), "the full solver takes it");
        let c = coilover(&s, "F");
        let y = static_travel(&c, None, g.spring.as_deref(), 2194.27);
        assert!((y - 0.0443).abs() < 0.0005, "{y}");
        assert!(y > static_travel(&c, None, None, 2194.27));
        // no points, no rods: the simpler integrator, as before
        assert!(geometry(&Ini::parse(b"[F]\nTYPE=STRUT\n"), "F", 1.0).kin.is_none());
    }

    #[test]
    fn third_spring() {
        let s = Ini::parse(b"[FRONT]\nTYPE=DWB\nROD_LENGTH=0.02\nSPRING_RATE=100000\n[HEAVE_FRONT]\nROD_LENGTH=0.01\nSPRING_RATE=120000\nBUMP_STOP_RATE=160000\nBUMPSTOP_UP=0.03\nBUMPSTOP_DN=0.01\nPACKER_RANGE=0.04\nDAMP_BUMP=1500\n[HEAVE_REAR]\nSPRING_RATE=0\n");
        let c = coilover(&s, "FRONT");
        let h = heave(&s, "FRONT", c.collar).unwrap();
        // the packer first (0.04 less the corners' 0.02), at its own rate
        assert_eq!((h.k, h.collar, h.stop_down.range, h.stop_down.force, h.stop_up.force), (120_000.0, 0.02, 0.01, 500_000.0, 160_000.0));
        assert!((h.stop_up.range - 0.02).abs() < 1e-6);
        assert!(heave(&s, "REAR", 0.0).is_none());
        // it carries its share: 220 N/mm for the wheel, less the 20 mm already on
        assert!((static_travel(&c, Some(&h), None, 4840.0) - 0.002).abs() < 1e-4);
    }

    #[test]
    fn live_axle_reads_its_rods() {
        let t = "[REAR]\nTYPE=AXLE\nHUB_MASS=100\nTRACK=1.35\nRIM_OFFSET=0.018\nROD_LENGTH=0.02\nSPRING_RATE=22000\nBUMP_STOP_RATE=50000\nBUMPSTOP_UP=0.12\nPACKER_RANGE=0.12\n\
            [AXLE]\nLINK_COUNT=4\nJ0_CAR=0.49,-0.02,0.498\nJ0_AXLE=0.49,-0.08,0\nJ1_CAR=-0.49,-0.02,0.498\nJ1_AXLE=-0.49,-0.08,0\nJ2_CAR=0.25,0.075,0.24\nJ2_AXLE=0.25,0.02,0\n\
            J3_CAR=-0.25,0.075,0.24\nJ3_AXLE=-0.25,0.02,0\nATTACH_REL_POS=0.72\nTORQUE_REACTION=-0.5\n";
        let s = Ini::parse(t.as_bytes());
        let g = geometry(&s, "REAR", 4.0);
        let Some(crate::carphys::Layout::Axle { attach, links, mass, torque_reaction, half_track, .. }) = g.layout.as_deref() else { panic!() };
        assert_eq!((*attach, links.len(), *mass, *torque_reaction, *half_track), (0.72, 4, 100.0, -0.5, 0.675));
        // the points as they are, and half the axle a wheel
        assert_eq!((links[0].1, unsprung(&g)), (Vec3::new(0.49, -0.08, 0.0), 50.0));
        // the springs' place is read from VERSION 4 on
        assert!(matches!(geometry(&s, "REAR", 1.0).layout.as_deref(), Some(crate::carphys::Layout::Axle { attach, .. }) if *attach == 1.0));
        // no packer, stops of the fixed rate
        let c = coilover(&s, "REAR");
        assert_eq!((c.stop_up.range, c.stop_up.force), (0.12, 500_000.0));
    }

    #[test]
    fn geometry_applies_rim_offset_inboard() {
        let s = Ini::parse(b"[FRONT]\nTYPE=DWB\nRIM_OFFSET=0.037\nWBCAR_TOP_FRONT=0.38, 0.12, 0.13\nWBCAR_TOP_REAR=0.38, 0.12, -0.16\nWBCAR_BOTTOM_FRONT=0.45, -0.07, -0.03\nWBCAR_BOTTOM_REAR=0.42, -0.08, -0.39\nWBTYRE_TOP=0.15, 0.11, -0.03\nWBTYRE_BOTTOM=0.10, -0.10, 0.0\nHUB_MASS=27\nSTATIC_CAMBER=-0.4\n");
        let g = geometry(&s, "FRONT", 2.0);
        assert_eq!(g.kind, SuspKind::DoubleWishbone);
        let (pf, _, ball) = g.low.unwrap();
        assert!((pf.x - (0.45 - 0.037)).abs() < 1e-6);
        assert!((ball.x - (0.10 - 0.037)).abs() < 1e-6);
        assert_eq!(g.hub_mass, 27.0);
        assert!(g.kingpin().is_some());
        // version 1: no offset
        let g1 = geometry(&s, "FRONT", 1.0);
        assert!((g1.low.unwrap().0.x - 0.45).abs() < 1e-6);
    }

    #[test]
    fn profiles() {
        let d = Ini::parse(b"[DOWNSHIFT_PROFILE]\nPOINT_0=50\nPOINT_1=280\nPOINT_2=600\n");
        assert_eq!(profile(&d, "DOWNSHIFT_PROFILE", 1.0, 0.0, true), vec![(0.0, 1.0), (0.05, 0.0), (0.28, 0.0), (0.6, 1.0)]);
        assert!(profile(&d, "NONE", 1.0, 0.0, true).is_empty());
    }
}
