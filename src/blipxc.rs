//! Numeric cross-check of the auto-blip and the downshift protection
//! against the game's code (test only).
//!
//! The game side (20261209, the 20260907 twins in brackets):
//!   - AutoBlip (in the car, 20260907 car+0x78e8). Init FUN_14268ef80
//!     [FUN_1423fcf40]: +0x10 the profile AutoBlipData f1 (x in ms), +0x98
//!     isElectronic f2, +0xa0 the profile's last x. +0 the assist: the
//!     object's ctor [FUN_1423fd120] sets it to 1, the player controller
//!     [FUN_140776710] sets 1 again, RealtimePhysicsEngineController::
//!     onCarAssistsChangedCommand [0x1414cfec0] writes the preset's
//!     automatic_blip > 0 (CarAssistsValues f8), the AI driver
//!     [AIDriverHybrid FUN_142261c30] 1 (restored on hand-back,
//!     [FUN_142264550]). The content's presets: automatic_blip ON in
//!     BEGINNER, ROOKIE, EXPERT and the default CUSTOM, OFF in PRO;
//!   - its gear event FUN_14268f0b0 [FUN_1423fd070]: on OnGearRequestEvent
//!     kind 2 (a downshift, raised by the request FUN_1425430d0
//!     [FUN_1422e1510]; kind 1 the upshift FUN_1422e1a10) with the clutch
//!     (car+0x3c8 [+0x3e0]) above 0.1, +0x90 = the car's clock (*(car+0x398)
//!     +0x80 [*(car+0x3b0)+0x80], milliseconds - the AI shifter
//!     [FUN_142277740] keeps 1000.0 between its changes, the car's
//!     once-a-second update [FUN_14223b220] waits for 1000.0 of it);
//!   - its step FUN_14268f300 [FUN_1423fd2c0]: nothing when the car is
//!     held (car+0x90a4) or under 5 km/h; else with a change running
//!     (gearbox+0x1170 != 0, FUN_142545f90 [FUN_1422e43e0]) whose target
//!     index (+0x1188; 0 R, 1 N, 2 first) is above 1, and the assist on or
//!     the box electronic: t = clock - event; while 0 <= t < last x and the
//!     profile has points, gas (car+0x3bc [+0x3d4]) = clamp01(max(profile(t),
//!     gas)), the profile linear between points and flat past its ends
//!     (FUN_142a2b2f0 [FUN_142762960]);
//!   - the protection in the down request FUN_1425430d0 [FUN_1422e1510]:
//!     with +0xeb8 (DownshiftProtectionData isActive; with no data, or an
//!     H gate, it is !is_shifter_supported - the drivetrain loader
//!     [FUN_1422e3430]) and a forward gear (+0x1154 >= 1, both ratios
//!     non-zero): wheels +0x2a8 / +0x2ac (the driven pair: FWD fronts,
//!     else rears, FUN_1422e5eb0), each w + down_time x min(0, (w -
//!     w_prev) / 0.003), mean x the lower gear's ratio x final -> rpm;
//!     refused (and logged "DSP: ...") above limiter + overrev.
//!
//! What is checked (needs the game's content.kspkg; EVOVIEW_PKG overrides
//! the path, EVOVIEW_XCHECK_CARS=a,b the cars, default every car):
//!   - blipxc_fleet: per car the decision table (electronic, the four
//!     ways a change is asked for, assist on / off) and the profile; then
//!     the rig rolling in 3rd off the gas at 50 % of the limiter in 2nd,
//!     a paddle downshift, and 30 ms after that change ends an upshift
//!     (inside the blip window where the profile outlasts the change by
//!     more than that: M4 GT3, Dallara EXP, 296 GTB, AMG GT2, 718 GT4 CS
//!     MR - "+up" in the table), with the assist off and on:
//!     every engine step's gas after the blip must equal this file's own
//!     transcription (1e-6) fed the step's speed, change and the request's
//!     clock, and the clock must be the steps counted since the request.
//!     Also the auto-gear's down points (AutoShifterData) per gear;
//!   - blipxc_dsp: cars with the protection on, braked from 0.9 x the
//!     limiter in 4th with the brake pedal at 1 and paddle downshifts
//!     asked every step: the rig's refusal against this file's own
//!     projection from the wheel spins it saw.
//!
//! `cargo test --release blipxc -- --include-ignored --nocapture`

use super::{flat_pad, pad_roll, Controls, RigCar, DT};
use std::f32::consts::TAU;

fn pkg_path() -> std::path::PathBuf {
    crate::envc::var("EVOVIEW_PKG").map(Into::into).unwrap_or_else(|_| r"K:\SteamLibrary\steamapps\common\Assetto Corsa EVO\content.kspkg".into())
}

fn cars() -> Vec<String> {
    if let Ok(v) = crate::envc::var("EVOVIEW_XCHECK_CARS") {
        return v.split(',').map(str::to_string).collect();
    }
    crate::load::list_package(&pkg_path()).unwrap_or_default()
}

/// FUN_142a2b2f0: the first y at or before the first x, the last past the
/// last, linear between
fn xc_curve(c: &[(f32, f32)], x: f32) -> f32 {
    if c.is_empty() {
        return 0.0;
    }
    if x <= c[0].0 {
        return c[0].1;
    }
    for i in 1..c.len() {
        if x <= c[i].0 {
            return (c[i].1 - c[i - 1].1) * (x - c[i - 1].0) / (c[i].0 - c[i - 1].0) + c[i - 1].1;
        }
    }
    c[c.len() - 1].1
}

/// FUN_14268f300, written out again: the gas after the blip
fn xc_blip(gas: f32, kmh: f32, target: Option<i32>, assist: bool, electronic: bool, t_ms: Option<f32>, prof: &[(f32, f32)]) -> f32 {
    if kmh < 5.0 {
        return gas;
    }
    // the target index (0 R, 1 N, 2 first) must be above 1
    let Some(idx) = target.map(|g| g + 1) else { return gas };
    if idx <= 1 || !(electronic || assist) {
        return gas;
    }
    let Some(t) = t_ms else { return gas };
    let dur = prof.last().map_or(0.0, |p| p.0) as f64;
    if !(0.0 <= t as f64 && (t as f64) < dur) || prof.is_empty() {
        return gas;
    }
    xc_curve(prof, t).max(gas).min(1.0).max(0.0)
}

/// a rig rolling in `gear` at `rpm_low` in the gear below, off the gas,
/// the clutch closed (`pad_roll` then the gear set by hand)
fn rolling(p: &crate::carphys::Physics, gear: i32, assist: bool) -> RigCar {
    let mut rc = super::restxc::new_rig(p);
    rc.auto_box = false;
    rc.assists.blip = assist;
    rc.assists.gear = false;
    rc.bot_blip = false;
    rc.blip_old = false;
    rc.dsp_old = false;
    let mut acc = 0.0;
    let g = flat_pad();
    rc.place(glam::Vec3::new(0.0, 0.0, -1800.0), 0.0);
    for _ in 0..(1.0 / DT) as usize {
        rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
    }
    let r = rc.tyre[1].map_or(0.33, |t| t.radius);
    let w = rc.limiter * 0.5 * TAU / 60.0 / rc.gear_ratio(gear - 1).abs().max(1e-3);
    pad_roll(&mut rc, w * r, 0.0);
    rc.gear = gear;
    rc.engine_w = (rc.driven_omega() * rc.ratio()).abs();
    rc
}

const DOWN_AT: usize = 5;

struct Run {
    recs: Vec<(usize, super::BlipRec)>,
    /// step index of each request, and whether it went in
    down_at: Option<usize>,
    up_at: Option<usize>,
}

/// downshift at step 5 (the clutch the request sees is the last step's:
/// after `rolling` the auto-clutch has to close first), coast with the
/// brake at 0.3; 30 ms after that change ends ask for an upshift; 1.2 s in
/// all
fn scenario(rc: &mut RigCar) -> Run {
    let g = flat_pad();
    let mut acc = 0.0;
    let mut run = Run { recs: Vec::new(), down_at: None, up_at: None };
    let mut ended: Option<usize> = None;
    rc.blip_rec = Some(Vec::new());
    for i in 0..(1.2 / DT) as usize {
        let was = rc.shift.is_some();
        let mut c = Controls { brake: 0.3, analog: true, ..Default::default() };
        if i == DOWN_AT {
            c.shift_down = true;
        }
        if let Some(e) = ended {
            if i == e + 10 {
                c.shift_up = true;
            }
        }
        let n0 = rc.blip_rec.as_ref().map_or(0, |r| r.len());
        rc.step(&c, DT, &g, &mut acc);
        if i == DOWN_AT && rc.shift.is_some() {
            run.down_at = Some(DOWN_AT);
        }
        if c.shift_up && rc.shift.is_some() {
            run.up_at = Some(i);
        }
        if was && rc.shift.is_none() && ended.is_none() {
            ended = Some(i);
        }
        let recs = rc.blip_rec.as_mut().unwrap();
        for r in recs.drain(n0..) {
            run.recs.push((i, r));
        }
    }
    rc.blip_rec = None;
    run
}

#[test]
#[ignore]
fn blipxc_fleet() {
    let pkg = pkg_path();
    let (mut bad, mut n_cars, mut n_steps, mut n_blip) = (Vec::new(), 0, 0usize, 0usize);
    println!("BLIPXC {:34} {:4} {:>5} {:>5} {:>6} {:>5} | {:^23} | {}", "car", "box", "dn ms", "blip", "peak", "@ms", "blips? assist off / on", "auto-gear down points km/h (gear: from)");
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let gb = &p.gearbox;
        if gb.blip.is_empty() || p.gears.len() < 3 {
            println!("BLIPXC {car:34} no blip profile or under 3 gears");
            continue;
        }
        n_cars += 1;
        let dn = if gb.dn_time > 0.0 { gb.dn_time } else { 150.0 };
        let last = gb.blip.last().unwrap().0;
        let (peak_x, peak) = gb.blip.iter().fold((0.0f32, 0.0f32), |a, b| if b.1 > a.1 { (b.0, b.1) } else { a });
        // the decision: a paddle / sequential / auto-gear change raises
        // the event; an H lever does not (FUN_1422e5c90 sets the gear
        // directly, no change runs)
        let dec = |assist: bool| match (gb.blip_electronic || assist, gb.shifter) {
            (false, _) => "no",
            (true, true) => "paddle/auto",
            (true, false) => "yes",
        };
        // the auto-gear's down points: speed of (r_g / r_g-1) x up -
        // margin in gear g, on the rear radius x 0.95 (0x142696ec0)
        let r = super::restxc::new_rig(&p).tyre[1].map_or(0.33, |t| t.radius) * 0.95;
        let mut downs = String::new();
        if gb.autoshifter && gb.as_up > 0.0 {
            for gi in 2..=p.gears.len() {
                let down = ((p.gears[gi - 1] / p.gears[gi - 2]) * gb.as_up - gb.as_margin) as i32 as f32;
                let v = down / (p.gears[gi - 1] * p.final_drive) * r * TAU / 60.0 * 3.6;
                downs += &format!(" {gi}:{v:.0}");
            }
        }
        // the rig against the transcription, assist off and on
        let mut what = Vec::new();
        for assist in [false, true] {
            let mut rc = rolling(&p, 3, assist);
            let run = scenario(&mut rc);
            let (mut worst, mut blipped, mut clock_bad) = (0.0f32, 0usize, 0usize);
            for (i, r) in &run.recs {
                n_steps += 1;
                if r.assist != assist {
                    clock_bad += 1;
                }
                // the clock: steps since the request (the request's own
                // step reads 0)
                if let (Some(d), Some(t)) = (run.down_at, r.since_ms) {
                    if *i < d || (t - (*i - d) as f32 * DT * 1000.0).abs() > 0.05 {
                        clock_bad += 1;
                    }
                }
                let rig = r.blip.map_or(r.gas, |b| r.gas.max(b));
                let want = xc_blip(r.gas, r.kmh, r.change_to, assist, gb.blip_electronic, r.since_ms, &gb.blip);
                worst = worst.max((rig - want).abs());
                if want > r.gas + 1e-6 {
                    blipped += 1;
                }
            }
            n_blip += blipped;
            what.push(format!("{}{}{}", if blipped > 0 { "B" } else { "-" }, if run.up_at.is_some() && run.recs.iter().any(|(i, r)| Some(*i) >= run.up_at && r.blip.is_some()) { "+up" } else { "" },
                if run.down_at.is_none() { "(refused)" } else { "" }));
            if worst > 1e-6 || clock_bad > 0 {
                bad.push(format!("{car} assist {assist}: worst {worst:.2e}, clock/assist mismatches {clock_bad}"));
            }
            // with the assist on and a change asked for, a profile above 0
            // inside the change must have blipped
            let expect = (gb.blip_electronic || assist) && run.down_at.is_some() && gb.blip.iter().any(|q| q.1 > 0.0 && q.0 < dn);
            if expect && blipped == 0 {
                bad.push(format!("{car} assist {assist}: no blip where the profile has gas inside the change"));
            }
        }
        println!("BLIPXC {car:34} {:4} {dn:5.0} {last:5.0} {peak:6.2} {peak_x:5.0} | {:>11} {:>5} {:>5} | {} / {}{}", if gb.shifter { "H" } else if gb.dual_clutch { "DCT" } else { "seq" },
            if gb.blip_electronic { "electronic" } else { "assist" }, dec(false), dec(true), what[0], what[1], downs);
    }
    println!("BLIPXC {n_cars} cars, {n_steps} engine steps compared, {n_blip} blipped");
    assert!(n_cars > 0, "no car with a blip profile read");
    assert!(bad.is_empty(), "blipxc mismatches:\n{}", bad.join("\n"));
}

#[test]
#[ignore]
fn blipxc_dsp() {
    let pkg = pkg_path();
    let mut bad = Vec::new();
    let mut n = 0usize;
    for car in cars() {
        let Ok(mut vfs) = crate::load::package_vfs(&pkg, &car, None) else { continue };
        let Some(p) = crate::carphys::Physics::read(&mut vfs) else { continue };
        let gb = &p.gearbox;
        let active = !gb.shifter && (!gb.protect_msg || gb.protect);
        if !active || p.gears.len() < 4 {
            continue;
        }
        let mut rc = super::restxc::new_rig(&p);
        rc.auto_box = false;
        rc.dsp_old = false;
        let g = flat_pad();
        let mut acc = 0.0;
        rc.place(glam::Vec3::new(0.0, 0.0, -1800.0), 0.0);
        for _ in 0..(1.0 / DT) as usize {
            rc.step(&Controls { brake: 1.0, ..Default::default() }, DT, &g, &mut acc);
        }
        let r = rc.tyre[1].map_or(0.33, |t| t.radius);
        let w = rc.limiter * 0.9 * TAU / 60.0 / rc.gear_ratio(4).abs().max(1e-3);
        pad_roll(&mut rc, w * r, 0.0);
        rc.gear = 4;
        rc.engine_w = (rc.driven_omega() * rc.ratio()).abs();
        let (a, b) = if rc.front_share >= 0.999 { (0, 1) } else { (2, 3) };
        let dn = if gb.dn_time > 0.0 { gb.dn_time } else { 150.0 } * 0.001;
        let (mut prev, mut refused, mut taken, mut mism) = ([rc.c[a].omega, rc.c[b].omega], 0, 0, 0);
        for _ in 0..(4.0 / DT) as usize {
            let w_now = [rc.c[a].omega, rc.c[b].omega];
            let dw = [(w_now[0] - prev[0]) / DT, (w_now[1] - prev[1]) / DT];
            prev = w_now;
            if rc.shift.is_none() && rc.gear > 1 {
                // this file's projection
                let to = rc.gear - 1;
                let p2 = |k: usize| w_now[k] + dn * dw[k].min(0.0);
                let rpm = ((p2(0) + p2(1)) * 0.5 * rc.gear_ratio(to)).abs() * 60.0 / TAU;
                let want = rpm > (rc.limiter as i32 + gb.protect_overrev as i32) as f32;
                let gear0 = rc.gear;
                rc.step(&Controls { brake: 1.0, shift_down: true, analog: true, ..Default::default() }, DT, &g, &mut acc);
                let went = rc.shift.is_some() || rc.gear != gear0;
                if went == want {
                    mism += 1;
                }
                if want { refused += 1 } else { taken += 1 }
                n += 1;
            } else {
                rc.step(&Controls { brake: 1.0, analog: true, ..Default::default() }, DT, &g, &mut acc);
            }
            if rc.speed().abs() < 1.0 {
                break;
            }
        }
        println!("BLIPXC dsp {car:34} overrev {:+5.0} rpm: {refused} refused, {taken} taken, {mism} disagree", gb.protect_overrev);
        if mism > 0 {
            bad.push(format!("{car}: {mism} protection decisions differ"));
        }
    }
    assert!(n > 0, "no car with the protection on");
    assert!(bad.is_empty(), "blipxc_dsp:\n{}", bad.join("\n"));
}
