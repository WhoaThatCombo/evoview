//! AC1's controller files (`ctrl_*.ini`: stages of a look-up table over an
//! input, added or multiplied) as EVO's dynamic controllers, and what they
//! run here: an AC1 hybrid's electric motors (`ers.ini`, the older
//! `kers.ini`) in EVO's ERS, which kept AC1's vocabulary - the SF-25's data
//! is AC1's SF15-T's - so the values go over as they are.
//!
//! OURS (as the car converter does it):
//! - AC1 recovers energy from the brakes by itself (CHARGE_K); EVO recovers
//!   through a negative controller output, so a car with CHARGE_K > 0 gets
//!   the harvest pair every stock EVO hybrid ends with: -0.2 off the
//!   throttle, up to five times that on the brakes;
//! - battery = the motors' peak power x their DISCHARGE_TIME;
//! - a MAX_KJ_PER_LAP of 1e6 or more is AC1's "no limit".

use super::ini::Ini;
use crate::evophys::{CtrlStage, DynCtrl, Ers};

type Lut = Vec<(f32, f32)>;

/// AC1's controller input names in EVO's numbers. `front`: the slip ratios
/// of a front motor's controller are the front wheels'.
pub fn input(name: &str, front: bool) -> Option<u32> {
    Some(match name.trim().to_ascii_uppercase().replace(['_', ' '], "").as_str() {
        "BRAKE" => 1, "GAS" | "THROTTLE" => 2, "LATG" => 3, "LONG" | "LONGG" => 4, "STEER" => 5, "SPEEDKMH" | "SPEED" => 6, "GEAR" => 7,
        "SLIPANGLEFRONTAVERAGE" => 10, "SLIPANGLEREARAVERAGE" => 11, "SLIPANGLEFRONTMAX" => 12, "SLIPANGLEREARMAX" => 13,
        "OVERSTEERFACTOR" => 14, "REARSPEEDRATIO" => 15, "STEERDEG" => 16, "CONST" => 17, "RPMS" | "RPM" => 18, "WHEELSTEERDEG" => 19,
        "SLIPRATIOFRONTAVERAGE" => 25, "SLIPRATIOREARAVERAGE" => 26, "SLIPRATIOFRONTMAX" => 27, "SLIPRATIOREARMAX" => 28,
        "SLIPRATIOMAX" => if front { 27 } else { 28 },
        "SLIPRATIOAVG" | "SLIPRATIOAVERAGE" => if front { 25 } else { 26 },
        _ => return None,
    })
}

/// A controller file's stages as AC1 runs them (DynamicController::eval): an
/// input it does not know (CSP's SCRIPT_n, a typo) reads 0. None: no such file.
pub fn controller(c: Option<Ini>, lut: &dyn Fn(&str) -> Lut) -> Option<DynCtrl> {
    let c = c?;
    let mut out = Vec::new();
    for n in 0.. {
        let s = format!("CONTROLLER_{n}");
        if !c.has(&s) {
            break;
        }
        let name = c.str_or(&s, "INPUT", "");
        out.push(match input(&name, false) {
            Some(i) => stage_of(&c, &s, i, lut, 1.0),
            None => {
                let st = stage_of(&c, &s, 17, lut, 1.0);
                CtrlStage { konst: super::ini::lut_at(&st.lut, 0.0), ..st }
            }
        });
    }
    (!out.is_empty()).then_some(DynCtrl { stages: out })
}

/// A controller file's stages; `k` scales what it puts out.
pub fn stages(c: &Ini, lut: &dyn Fn(&str) -> Lut, front: bool, k: f32) -> Vec<CtrlStage> {
    let mut out = Vec::new();
    for n in 0.. {
        let s = format!("CONTROLLER_{n}");
        if !c.has(&s) {
            break;
        }
        out.extend(stage(c, &s, lut, front, k));
    }
    out
}

fn stage(c: &Ini, s: &str, lut: &dyn Fn(&str) -> Lut, front: bool, k: f32) -> Option<CtrlStage> {
    Some(stage_of(c, s, input(&c.str_or(s, "INPUT", ""), front)?, lut, k))
}

fn stage_of(c: &Ini, s: &str, input: u32, lut: &dyn Fn(&str) -> Lut, k: f32) -> CtrlStage {
    let add = !c.str_or(s, "COMBINATOR", "ADD").trim().eq_ignore_ascii_case("MULT");
    let ks = if add { k } else { 1.0 };
    CtrlStage {
        input,
        mode: if add { 1 } else { 2 },
        lut: lut(&c.str_or(s, "LUT", "")).into_iter().map(|p| (p.0, p.1 * ks)).collect(),
        rate: rate(c.f32_or(s, "FILTER", 0.0)),
        up: c.f32_or(s, "UP_LIMIT", 0.0) * k,
        down: c.f32_or(s, "DOWN_LIMIT", 0.0) * k,
        konst: c.f32_or(s, "CONST_VALUE", 0.0) * ks,
        ..Default::default()
    }
}

/// A boost controller's settled output over the revs, flat out in 3rd: the
/// power figures' estimate (a gear's own turbos only count in that gear).
pub fn steady(c: &DynCtrl, limiter: f32) -> Vec<(u64, Lut)> {
    if c.is_empty() {
        return Vec::new();
    }
    let at = |rpm: f32| {
        let mut v = 0.0f32;
        for s in &c.stages {
            let x = match s.input {
                17 => s.konst,
                2 | 6 | 7 | 18 => crate::carphys::lut_f32(&s.lut, match s.input { 2 => 1.0, 6 => 100.0, 7 => 3.0, _ => rpm }),
                _ => s.lut.iter().map(|p| p.1).fold(0.0, f32::max),
            };
            v = if s.mode == 2 { v * x } else { v + x };
            if s.up != 0.0 || s.down != 0.0 {
                v = v.max(s.down).min(s.up);
            }
        }
        v.max(0.0)
    };
    vec![(18, (0..=(limiter / 250.0) as i32 + 1).map(|i| i as f32 * 250.0).map(|r| (r, at(r))).collect())]
}

/// The game's reading of AC1's per-step keep factor.
fn rate(filter: f32) -> f32 {
    (1.0 - filter) * 1.333_333_4 / 0.003
}

fn peak_w(l: &[(f32, f32)], top: f32) -> f32 {
    let end = l.iter().map(|p| p.0).fold(0.0, f32::max).min(top);
    (0..=(end / 25.0) as i32).map(|i| i as f32 * 25.0).map(|r| crate::carphys::lut_f32(l, r) * r * std::f32::consts::TAU / 60.0).fold(0.0, f32::max)
}

fn harvest() -> [CtrlStage; 2] {
    let st = |input, mode, lut: &[(f32, f32)]| CtrlStage { input, mode, lut: lut.to_vec(), rate: rate(0.96), up: 1.0, down: -1.0, ..Default::default() };
    [st(2, 1, &[(0.0, -0.2), (0.01, -0.2), (0.02, 0.0), (1.0, 0.0)]), st(1, 2, &[(0.0, 1.0), (0.05, 1.0), (1.0, 5.0)])]
}

/// The car's hybrid system, and a line about it.
pub fn ers(ini: &dyn Fn(&str) -> Option<Ini>, lut: &dyn Fn(&str) -> Lut, limiter: f32) -> Option<(Ers, String)> {
    let (t, k) = match ini("ers.ini") {
        Some(t) if t.has("KINETIC") => (t, "KINETIC"),
        _ => (ini("kers.ini").filter(|t| t.has("KERS"))?, "KERS"),
    };
    let old = k == "KERS";
    let torque = lut(&t.str_or(k, "TORQUE_CURVE", ""));
    let front_lut = if old { Vec::new() } else { lut(&t.str_or("FRONT_MOTORS", "TORQUE_CURVE", "")) };
    let (kin, fw) = (peak_w(&torque, limiter), peak_w(&front_lut, f32::MAX));
    // (a curve that never drives is a mod's rev limiter, no hybrid)
    if torque.len() < 2 || kin + fw <= 0.0 {
        return None;
    }
    let list = |stem: &str, front: bool| -> Vec<DynCtrl> {
        (0..32).map_while(|n| ini(&format!("{stem}{n}.ini"))).map(|c| DynCtrl { stages: stages(&c, lut, front, 1.0) }).collect()
    };
    let mut rear = if old { ini(t.str_or(k, "CONTROLLER", "").trim()).map(|c| DynCtrl { stages: stages(&c, lut, false, 1.0) }).into_iter().collect() } else { list("ctrl_ers_", false) };
    if rear.is_empty() {
        // the button alone
        rear.push(DynCtrl { stages: vec![CtrlStage { input: 17, mode: 1, rate: rate(0.96), up: 1.0, down: -1.0, ..Default::default() }] });
    }
    if t.f32_or(k, "CHARGE_K", 0.0) > 0.0 {
        for c in &mut rear {
            c.stages.extend(harvest());
        }
    }
    let lap = t.f32_or(k, "MAX_KJ_PER_LAP", 0.0);
    let lap = if lap > 0.0 && lap < 1e6 { lap * 1000.0 } else { 0.0 };
    let mut battery = kin * t.f32_or(k, "DISCHARGE_TIME", 0.0) / 1000.0 + fw * t.f32_or("FRONT_MOTORS", "DISCHARGE_TIME", 0.0) / 1000.0;
    if battery <= 0.0 {
        battery = if lap > 0.0 { lap } else { kin * 33.33 };
    }
    let coast = if old { Vec::new() } else { lut(&t.str_or(k, "COAST_CURVE", "")) };
    let heat = if old { 0.0 } else { t.f32_or("HEAT", "TORQUE_PERC", 0.0) };
    let n = rear.len();
    let e = Ers {
        torque_path: "ers.ini".into(),
        // (the game recovers half of what this curve says)
        coast_lut: if coast.len() >= 2 { coast.iter().map(|p| (p.0, p.1.abs() * 2.0)).collect() } else { torque.clone() },
        torque_lut: torque,
        capacity: battery,
        charge: battery,
        max_deploy_lap: lap,
        heat_perc: if heat > 0.0 { 1.0 } else { 0.0 },
        heat_w: heat / 100.0 * kin,
        index: (t.f32_or(k, "DEFAULT_CONTROLLER", 0.0).max(0.0) as usize).min(n - 1),
        button_override: t.f32_or(k, "HAS_BUTTON_OVERRIDE", if old { 1.0 } else { 0.0 }) > 0.0,
        rear,
        front: if front_lut.len() >= 2 { list("ctrl_ers_front_", true) } else { Vec::new() },
        front_lut,
        tv_bias: t.f32_or("FRONT_MOTORS", "FRONT_TORQUE_VECTORING_BIAS", 0.0),
        ..Default::default()
    };
    let note = format!("hybrid: {:.0} kW on the crank{}, battery {:.0} kJ, map {} of {n}", kin / 1000.0,
        if fw > 0.0 { format!(", {:.0} kW on the front wheels", fw / 1000.0) } else { String::new() }, battery / 1000.0, e.index);
    Some((e, note))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::evophys::CtrlInputs;

    #[test]
    fn a_hybrid_from_its_files() {
        let ini = |n: &str| -> Option<Ini> {
            Some(Ini::parse(match n {
                "ers.ini" => b"[KINETIC]\nCHARGE_K=0.0002\nTORQUE_CURVE=t.lut\nDISCHARGE_TIME=10000\nMAX_KJ_PER_LAP=10000000\nDEFAULT_CONTROLLER=1\n[HEAT]\nTORQUE_PERC=0\n".as_slice(),
                "ctrl_ers_0.ini" => b"[CONTROLLER_0]\nINPUT=CONST\nCOMBINATOR=ADD\nCONST_VALUE=0\nFILTER=0\n",
                "ctrl_ers_1.ini" => b"[CONTROLLER_0]\nINPUT=GAS\nCOMBINATOR=ADD\nLUT=g.lut\nFILTER=0\nUP_LIMIT=1\nDOWN_LIMIT=0\n",
                _ => return None,
            }))
        };
        let lut = |n: &str| match n {
            "t.lut" => vec![(0.0, 100.0), (6000.0, 100.0)],
            "g.lut" => vec![(0.0, 0.0), (1.0, 1.0)],
            _ => Vec::new(),
        };
        let (mut e, note) = ers(&ini, &lut, 6000.0).unwrap();
        // 100 N m at 6000 rpm, ten seconds of it
        assert!((e.capacity - 628_318.0).abs() < 2000.0, "{note} {}", e.capacity);
        assert_eq!((e.index, e.rear.len(), e.max_deploy_lap), (1, 2, 0.0));
        let mut go = |gas: f32, brake: f32, e: &mut Ers| {
            let mut i = CtrlInputs([0.0; 33]);
            (i.0[1], i.0[2]) = (brake, gas);
            let mut r = (0.0, 0.0);
            for _ in 0..600 {
                r = e.step(&i, 0.003, 5000.0, 523.0, 800.0, true, gas, 6000.0, 0.0, [0.0; 2]);
            }
            r
        };
        let full = go(1.0, 0.0, &mut e);
        assert!((full.0 - 100.0).abs() < 3.0, "{full:?}");
        let left = e.charge;
        let stop = go(0.0, 1.0, &mut e);
        assert!(left < e.capacity && stop.1 < -40.0 && e.charge > left, "{stop:?}");
        assert!(ers(&|_| None, &lut, 6000.0).is_none());
    }
}
