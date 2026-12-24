//! An AC1 car's aero.ini and drs.ini as the wings evoview flies for EVO's
//! cars (lapsim::LiveWing): each at its own place on the body, its angle set
//! by its [DYNAMIC_CONTROLLER_n] (speed, brake, throttle, steer, g, rear
//! suspension), its lift and drag by its height over the road (LUT_GH_CL /
//! _CD), the air's pitch and yaw there, its damage and the DRS. EVO's wing is
//! AC1's: Wing::step / addDrag / addLift / stepDynamicControllers and
//! DynamicWingController::step (acs.exe) do what LiveWing::forces and
//! ctrl_angle do, constant for constant.

use super::cardata::Files;
use super::ini::Ini;
use crate::lapsim::{AeroMaps, AeroSet, LiveWing, WingCtrl};
use glam::Vec3;

/// The controllers' inputs on a fast straight: flat out at 150 km/h
const STRAIGHT: [f32; 9] = [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 150.0, 0.0, 0.0];

/// Where the wings are at rest: the car's centre of mass over the road at
/// the design ride, how far the spring's travel lets each axle down (m), and
/// the axles' places along the car.
pub struct Rest {
    pub cg_h: f32,
    pub sag: [f32; 2],
    pub z: [f32; 2],
}

impl Rest {
    fn front(&self, z: f32) -> f32 {
        (z - self.z[1]) / (self.z[0] - self.z[1]).max(0.5)
    }

    fn height(&self, p: Vec3) -> f32 {
        let f = self.front(p.z).clamp(-0.5, 1.5);
        self.cg_h + p.y - self.sag[0] * f - self.sag[1] * (1.0 - f)
    }
}

/// [DYNAMIC_CONTROLLER_n] INPUT -> WingCtrl's; 0 reads 0: CSP's lights
/// (HEADLIGHTS, LIGHT_EXTRA_A..), which evoview's AC1 cars leave off
fn input(v: &str) -> u32 {
    match v.trim().to_ascii_uppercase().as_str() {
        "BRAKE" => 1,
        "GAS" => 2,
        "LATG" => 3,
        "LONG" => 4,
        "STEER" => 5,
        "SPEED_KMH" => 6,
        "SUS_TRAVEL_LR" => 7,
        "SUS_TRAVEL_RR" => 8,
        _ => 0,
    }
}

/// The controllers of [WING_`n`], in the file's order.
fn controllers(a: &Ini, n: usize, lut: &dyn Fn(&str) -> Vec<(f32, f32)>) -> Vec<WingCtrl> {
    let mut out = Vec::new();
    for s in a.sections().iter().filter(|s| s.starts_with("DYNAMIC_CONTROLLER_")) {
        if a.f32(s, "WING").map(|w| w as i64) != Some(n as i64) {
            continue;
        }
        let l = lut(&a.str_or(s, "LUT", ""));
        // (AC1 stops at a lut it cannot read)
        if l.is_empty() {
            continue;
        }
        out.push(WingCtrl {
            mode: if a.str_or(s, "COMBINATOR", "").trim().eq_ignore_ascii_case("MULT") { 2 } else { 1 },
            input: input(&a.str_or(s, "INPUT", "")),
            // (AC1 takes the step's 3 ms into it the same way)
            k: (1.0 - a.f32_or(s, "FILTER", 0.0)) * 1.3333334,
            up: a.f32_or(s, "UP_LIMIT", 0.0),
            down: a.f32_or(s, "DOWN_LIMIT", 0.0),
            lut: l,
        });
    }
    out
}

/// The wings and fins of aero.ini with their drs.ini connections.
pub fn wings(a: &Ini, drs: &Ini, rest: &Rest, lut: &dyn Fn(&str) -> Vec<(f32, f32)>) -> Vec<LiveWing> {
    // Wing::Wing reads the damage zones from VERSION 2, the yaw gain from 3
    let version = a.f32_or("HEADER", "VERSION", 1.0);
    let mut out = Vec::new();
    for (prefix, fin) in [("WING_", false), ("FIN_", true)] {
        for n in 0..32 {
            let s = format!("{prefix}{n}");
            if !a.has(&s) {
                break;
            }
            let zones = |k: &str| ["FRONT", "REAR", "LEFT", "RIGHT"].map(|z| a.f32_or(&s, &format!("ZONE_{z}_{k}"), 0.0));
            let curve = |k: &str| a.get(&s, k).filter(|v| !v.is_empty()).map(|v| lut(v)).unwrap_or_default();
            let pos = a.vec3(&s, "POSITION").map(Vec3::from).unwrap_or(Vec3::ZERO);
            let mut w = LiveWing {
                name: a.str_or(&s, "NAME", &s),
                pos,
                front: rest.front(pos.z).clamp(-0.5, 1.5),
                c_l: curve("LUT_AOA_CL"),
                c_d: curve("LUT_AOA_CD"),
                g_l: curve("LUT_GH_CL"),
                g_d: curve("LUT_GH_CD"),
                h0: rest.height(pos),
                base: a.f32_or(&s, "ANGLE", 0.0),
                yaw_gain: if version >= 3.0 { a.f32_or(&s, "YAW_CL_GAIN", 0.0) } else { 0.0 },
                ctrls: if fin { Vec::new() } else { controllers(a, n, lut) },
                vertical: fin,
                area: a.f32_or(&s, "CHORD", 1.0) * a.f32_or(&s, "SPAN", 1.0),
                cl_gain: a.f32_or(&s, "CL_GAIN", 1.0),
                cd_gain: a.f32_or(&s, "CD_GAIN", 1.0),
                dmg: (version >= 2.0).then(|| (zones("CL"), zones("CD"))),
                drs: (!fin && drs.has(&s)).then(|| (drs.str_or(&s, "MODE", "").trim().eq_ignore_ascii_case("ANGLE") as u64, drs.f32_or(&s, "EFFECT", 0.0), drs.f32_or(&s, "ANGLE", 0.0))),
                ..Default::default()
            };
            // the angle the still figures are taken at: on a fast straight
            w.a0 = w.steady_angle(&STRAIGHT);
            w.scale();
            out.push(w);
        }
    }
    out
}

/// A wing the garage may turn: its range (min, max, step, deg), the angle it
/// has, and the [WING_n] that turn with it.
#[derive(Clone, Debug, PartialEq)]
pub struct SetupWing {
    pub range: [f32; 3],
    pub angle: f32,
    pub wings: Vec<usize>,
}

/// setup.ini's [WING_n] as evoview's garage has them, a front and a rear one:
/// the first ahead of the centre of mass and the first behind it, with any
/// other of the same range and angle (the SF70H's front halves). CSP's
/// EXT_CONTROLLER rows are no angles.
pub fn setup_wings(a: &Ini, setup: &Ini) -> [Option<SetupWing>; 2] {
    let mut out = [None, None];
    for s in setup.sections() {
        let Some(n) = s.strip_prefix("WING_").and_then(|n| n.parse::<usize>().ok()) else { continue };
        let g = |k: &str| setup.f32(s, k);
        let (Some(lo), Some(hi)) = (g("MIN"), g("MAX")) else { continue };
        if hi <= lo || !a.has(s) || setup.get(s, "EXT_CONTROLLER").is_some() {
            continue;
        }
        let angle = a.f32_or(s, "ANGLE", 0.0);
        let range = [lo.min(angle), hi.max(angle), g("STEP").filter(|v| *v > 0.0).unwrap_or(1.0)];
        let ax = (a.vec3(s, "POSITION").map_or(0.0, |p| p[2]) < 0.0) as usize;
        match &mut out[ax] {
            None => out[ax] = Some(SetupWing { range, angle, wings: vec![n] }),
            Some(w) if w.range == range && w.angle == angle => w.wings.push(n),
            _ => {}
        }
    }
    out
}

/// The car's aero with some of its wings turned to `deg`.
pub fn turned(m: &AeroMaps, which: &[usize], deg: f32) -> AeroSet {
    let mut ws = m.wings.clone();
    for &n in which {
        if let Some(w) = ws.get_mut(n) {
            w.base = deg;
            w.a0 = w.steady_angle(&STRAIGHT);
        }
    }
    AeroMaps::of_wings(ws, m.drs_g)
}

/// The gains (lift, drag) a car's own script gives wing `n` while it drives:
/// `ac.setWingGain(n, cl, cd)` with plain numbers.
fn script_gain(script: &str, n: usize) -> Option<(f32, f32)> {
    script.split("setWingGain").skip(1).find_map(|c| {
        let args = c.trim_start().strip_prefix('(')?.split(')').next()?;
        let v: Vec<f32> = args.split(',').map_while(|x| x.trim().parse().ok()).collect();
        match v[..] {
            [w, l, d] if w == n as f32 && l.abs() <= 10.0 && (0.0..=10.0).contains(&d) => Some((l, d)),
            _ => None,
        }
    })
}

/// 78 cars of the library stand still by a wing of gain 750 (a drag area of
/// 500 m^2) until their script gives it the gains they drive with. Two set the
/// drag to 0, next to no air resistance: those keep their curve as it is.
fn free_wings(ws: &mut [LiveWing], script: &str) -> Option<String> {
    let mut said = None;
    for (n, w) in ws.iter_mut().enumerate().filter(|(_, w)| !w.vertical && w.cd_gain * w.area.abs() >= 100.0) {
        if let Some((l, d)) = script_gain(script, n) {
            said = Some(format!("aero {}: held the car with gain {:.0}, has its script's now: {l} lift, {} drag", w.name, w.cd_gain, if d > 0.0 { d } else { 1.0 }));
            (w.cl_gain, w.cd_gain) = (l, if d > 0.0 { d } else { 1.0 });
            w.scale();
        }
    }
    said
}

/// A car's aero from its data, and what to say of it.
pub fn load(f: &Files, rest: &Rest) -> (AeroSet, Vec<String>) {
    let (a, d) = (f.ini("aero.ini"), f.ini("drs.ini"));
    let mut ws = wings(&a, &d, rest, &|v| f.lut(v));
    let mut notes = Vec::new();
    if let Some(s) = f.get("script.lua") {
        notes.extend(free_wings(&mut ws, &String::from_utf8_lossy(s.as_ref())));
    }
    for w in &ws {
        let k = w.still(w.a0);
        notes.push(format!("aero {}: {:.1} N down, {:.1} N drag at 100 km/h at {:.1} deg, {:.0}% front, {:.0} mm up{}{}{}", w.name, k.0 * 771.6, k.1 * 771.6, w.a0,
            w.front * 100.0, w.h0 * 1e3, if w.has_gh() { ", ground effect" } else { "" },
            if w.ctrls.is_empty() { String::new() } else { format!(", {} controller(s) from {:.1} deg", w.ctrls.len(), w.base) },
            w.drs.map_or(String::new(), |(m, e, an)| if m == 1 { format!(", DRS {an:.1} deg") } else { format!(", DRS x{e:.2}") })));
    }
    // no car has 20 m^2 of drag (road cars 0.5..1, prototypes 1..3). Live wings
    // that size throw the car about; the still figures hold it where it stands
    let cda: f32 = ws.iter().map(|w| w.still(w.base).1).sum::<f32>() / 0.61;
    let shut = cda > 20.0;
    if shut {
        notes.push(format!("aero.ini as it ships cannot be driven: drag area {cda:.0} m^2"));
    }
    // EVOVIEW_AC1_WINGS=0: one lift and drag figure at the data's angles, as before
    if shut || crate::envc::var("EVOVIEW_AC1_WINGS").is_ok_and(|v| v == "0") {
        let ws = ws.into_iter().map(|w| LiveWing { a0: w.base, ..w }).collect();
        return ((AeroMaps::of_wings(ws, 0.0).0, None, Vec::new(), None), notes);
    }
    (AeroMaps::of_wings(ws, d.f32_or("DEACTIVATION", "LIMIT_G", 0.0)), notes)
}

#[cfg(test)]
mod tests {
    use super::*;

    const REST: Rest = Rest { cg_h: 0.45, sag: [0.02, 0.04], z: [1.5, -1.5] };

    fn lut(v: &str) -> Vec<(f32, f32)> {
        super::super::ini::parse_inline_lut(v)
    }

    /// A road car with an active rear wing (the McLaren P1's scheme: by speed,
    /// then up on the brakes) and a splitter that works by its height.
    const AERO: &[u8] = b"[HEADER]\nVERSION=3\n[WING_0]\nNAME=SPLITTER\nCHORD=1\nSPAN=2\nPOSITION=0,-0.35,1.5\nLUT_AOA_CL=(|0=0.1|10=0.3|)\nLUT_AOA_CD=(|0=0.1|)\n\
        LUT_GH_CL=(|0.05=2|0.1=1|)\nCL_GAIN=1\nCD_GAIN=1\nANGLE=5\nZONE_FRONT_CL=0.02\n\
        [WING_1]\nNAME=REAR\nCHORD=1\nSPAN=1\nPOSITION=0,0.6,-1.5\nLUT_AOA_CL=(|0=0|60=1.2|)\nLUT_AOA_CD=(|0=0|60=0.6|)\nCL_GAIN=1\nCD_GAIN=1\nANGLE=60\nYAW_CL_GAIN=-0.5\n\
        [FIN_0]\nNAME=FIN\nCHORD=1\nSPAN=1\nPOSITION=0,0.5,-1\nLUT_AOA_CL=(|-10=-1|10=1|)\nLUT_AOA_CD=(|0=0|)\nCL_GAIN=1\nCD_GAIN=1\nANGLE=0\n\
        [DYNAMIC_CONTROLLER_0]\nWING=1\nCOMBINATOR=MULT \nINPUT=SPEED_KMH\nLUT=(|0=0|50=0.5|)\nFILTER=0.98\nUP_LIMIT=60\nDOWN_LIMIT=0\n\
        [DYNAMIC_CONTROLLER_1]\nWING=1\nCOMBINATOR=ADD\nINPUT=BRAKE\nLUT=(|0=0|1=20|)\nFILTER=0.9\nUP_LIMIT=40\nDOWN_LIMIT=0\n\
        [DYNAMIC_CONTROLLER_2]\nWING=0\nCOMBINATOR=ADD\nINPUT=LIGHT_EXTRA_A\nLUT=(|0=0|1=9|)\nFILTER=0.9\nUP_LIMIT=40\nDOWN_LIMIT=0\n";

    #[test]
    fn a_held_car_gets_its_scripts_gains() {
        let a = Ini::parse(b"[WING_0]\nNAME=BODY\nCHORD=1\nSPAN=2\nLUT_AOA_CL=(|0=0.1|)\nLUT_AOA_CD=(|0=0.35|)\nCL_GAIN=750\nCD_GAIN=750\n");
        for (script, cd) in [("if x then ac.setWingGain(0,1.429,1.429) end", 1.429), ("ac.setWingGain(0,1,0)", 1.0), ("ac.setWingGain(0,n,n)", 750.0), ("", 750.0)] {
            let mut w = wings(&a, &Ini::parse(b""), &REST, &lut);
            assert_eq!(free_wings(&mut w, script).is_some(), cd < 750.0);
            assert!((w[0].still(0.0).1 - 0.61 * 2.0 * 0.35 * cd).abs() < 1e-3 * cd, "{script}: {:?}", w[0].still(0.0));
        }
    }

    #[test]
    fn wings_read_and_controlled() {
        let a = Ini::parse(AERO);
        let d = Ini::parse(b"[WING_1]\nMODE=ANGLE\nEFFECT=0.1\nANGLE=10\n");
        let w = wings(&a, &d, &REST, &lut);
        assert_eq!(w.len(), 3);
        // by speed 60 x 0.5, on the brakes 20 more; the light's controller adds nothing
        assert_eq!((w[1].a0, w[0].a0), (30.0, 5.0));
        assert_eq!(w[1].steady_angle(&[0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 200.0, 0.0, 0.0]), 40.0);
        assert_eq!(w[1].steady_angle(&[0.0; 9]), 0.0);
        assert!((w[1].ctrls[0].k - 0.02 * 1.3333334).abs() < 1e-6);
        assert_eq!((w[1].yaw_gain, w[1].drs, w[2].vertical), (-0.5, Some((1, 0.1, 10.0)), true));
        // the splitter's height at rest, its lift by it, its place
        assert!((w[0].h0 - (0.45 - 0.35 - 0.02)).abs() < 1e-6, "{}", w[0].h0);
        assert!((w[0].still(5.0).0 - 0.61 * 2.0 * 0.2 * 1.4).abs() < 1e-4);
        assert_eq!((w[0].front, w[1].front), (1.0, 0.0));
        // the whole car's still figures: the fin has no downforce
        let (k, m, _, drs) = AeroMaps::of_wings(w, 0.5);
        assert!((k[0] - 0.61 * 0.56).abs() < 1e-4 && (k[1] - 0.61 * 0.6).abs() < 1e-4 && (k[2] - 0.61 * (0.2 + 0.3)).abs() < 1e-4, "{k:?}");
        assert!((drs.unwrap()[1] - 0.61 * (0.2 - 0.6)).abs() < 1e-4);
        assert!(m.is_some_and(|m| m.drs_g == 0.5 && !m.body && m.wings.len() == 3));
    }

    #[test]
    fn garage_turns_wings() {
        let a = Ini::parse(b"[WING_0]\nANGLE=2\n[WING_1]\nPOSITION=-0.5,0,2.7\nANGLE=14\n[WING_2]\nPOSITION=0.5,0,2.7\nANGLE=14\n[WING_3]\nPOSITION=0,0.5,-1.7\nANGLE=16\nLUT_AOA_CL=(|0=0|10=1|20=2|)\nCL_GAIN=1\n");
        let s = Ini::parse(b"[WING_1]\nMIN=0\nMAX=30\nSTEP=1\n[WING_2]\nMIN=0\nMAX=30\nSTEP=1\n[WING_3]\nMIN=0\nMAX=15\nSTEP=5\n[WING_9]\nMIN=0\nMAX=3\n[WING_0]\nMIN=0\nMAX=3\nEXT_CONTROLLER=x.ini\n");
        let [f, r] = setup_wings(&a, &s);
        assert_eq!(f, Some(SetupWing { range: [0.0, 30.0, 1.0], angle: 14.0, wings: vec![1, 2] }));
        // (a range that leaves the car's own angle out is widened to it)
        assert_eq!(r, Some(SetupWing { range: [0.0, 16.0, 5.0], angle: 16.0, wings: vec![3] }));
        let (k, m, ..) = AeroMaps::of_wings(wings(&a, &Ini::default(), &REST, &lut), 0.0);
        let (k2, m2, ..) = turned(&m.unwrap(), &[3], 8.0);
        assert!((k2[1] / k[1] - 0.5).abs() < 1e-4, "{k:?} {k2:?}");
        assert_eq!(m2.unwrap().wings[3].base, 8.0);
    }

    #[test]
    fn older_files_have_no_yaw_gain_and_no_damage() {
        let t = String::from_utf8_lossy(AERO).replace("VERSION=3", "VERSION=1");
        let w = wings(&Ini::parse(t.as_bytes()), &Ini::default(), &REST, &lut);
        assert!(w.iter().all(|w| w.yaw_gain == 0.0 && w.dmg.is_none() && w.drs.is_none()));
    }
}
