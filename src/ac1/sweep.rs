//! `--ac1-sweep [part of a name...]`: every installed AC1 car driven on a flat
//! pad - does it stand, launch, stop and turn as its data and its own page
//! (ui_car.json) say? One tab-separated line a car, no graphics and no track,
//! so a whole library takes minutes: four-wheel-drive cars had driven their
//! front wheels alone for weeks with nothing to show it.

use super::{cardata, drive};
use crate::rigcar::RigCar;
use crate::trackdrive::{Controls, Ground, TrackDrive};
use glam::Vec3;
use std::path::{Path, PathBuf};
use std::sync::Arc;

const DT: f32 = 0.01;

#[derive(Default, Debug)]
struct Run {
    /// seconds to 60 / 100 / 200 km/h flat out; speed after 1000 m
    t60: Option<f32>,
    t100: Option<f32>,
    t200: Option<f32>,
    v1000: f32,
    /// drift to the side over the launch, m, and turn, deg
    drift: f32,
    turn: f32,
    /// highest gear used, share of the launch at the limiter
    gear: i32,
    limiter: f32,
    /// wheels turning over twice the road speed, share of the launch (front, rear)
    spin: [f32; 2],
    /// metres from 100 km/h
    stop: Option<f32>,
    /// steady cornering near 80 km/h: g, and the slip angle at it, deg
    lat: f32,
    slip: f32,
    /// m/s backwards after 4 s in reverse
    back: f32,
    /// at rest: load / weight, the axles against AC1's own rest (mm), lean (deg)
    load: f32,
    sit: f32,
    lean: f32,
    /// at 200 km/h: downforce and drag, N, and the front axle's share of the first
    air: (f32, f32, f32),
    /// why it is not a number, or stopped
    fault: String,
}

fn finite(rc: &RigCar) -> bool {
    rc.cg.is_finite() && rc.v.is_finite() && rc.w.is_finite() && rc.c.iter().all(|c| c.omega.is_finite() && c.fz.is_finite())
}

/// A car to drive: an `ac1:` folder as evoview reads it, or a mod's package
/// (the car converter's), under the game's own rules.
struct Subject {
    p: crate::carphys::Physics,
    aero: [f32; 3],
    maps: Option<Arc<crate::lapsim::AeroMaps>>,
    drs: Option<[f32; 3]>,
    centres: [Vec3; 4],
    info: String,
}

fn drive_name(t: i64) -> &'static str {
    ["RWD", "FWD", "AWD", "AWD2", "AWDF"].get(t as usize).unwrap_or(&"?")
}

fn ac1_subject(pkg: &Path, name: &str) -> Result<Subject, String> {
    let (p, (aero, maps, _, drs), x) = cardata::load(pkg, name)?;
    let info = format!("{:.0}\t{}\t{:.2}\t{}", p.mass, drive_name(p.traction as i64),
        x.front_share.unwrap_or(0.0), x.tyre_map[1].split("->").nth(1).unwrap_or("").split('(').next().unwrap_or("").trim());
    Ok(Subject { centres: x.anchors, p, aero, maps, drs, info })
}

fn mod_subject(pkg: &Path, file: &Path) -> Result<Subject, String> {
    let id = file.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    // (not package_vfs: a package of physics alone lists no car)
    let mut vfs = crate::load::Vfs::package(crate::pkg::Package::open(file)?, &id);
    vfs.under(crate::pkg::Package::open(pkg)?);
    evo_subject(vfs)
}

/// A car in the game's own format.
fn evo_subject(mut vfs: crate::load::Vfs) -> Result<Subject, String> {
    let p = crate::carphys::Physics::read(&mut vfs).ok_or("no CarData")?;
    let (aero, _, drs) = crate::lapsim::aero_full(&mut vfs, &p);
    let maps = crate::lapsim::aero_maps(&mut vfs, &p).map(Arc::new);
    // its wheels where its data has them (there may be no model to measure)
    let (r, wb, cg) = (p.tyre_radius.unwrap_or(0.31), p.wheelbase, p.cg_front);
    let at = |ax: usize, side: f32| Vec3::new(side * 0.5 * p.track[ax].max(1.0), r, if ax == 0 { (1.0 - cg) * wb } else { -cg * wb });
    let centres = [at(0, -1.0), at(0, 1.0), at(1, -1.0), at(1, 1.0)];
    let info = format!("{:.0}\t{}\t{:.2}\t{}", p.mass, drive_name(p.traction as i64), p.awd.as_ref().map_or(0.0, |a| a.front_share), p.source.replace('\\', "/").rsplit('/').next().unwrap_or(""));
    Ok(Subject { p, aero, maps, drs, centres, info })
}

fn built(s: &Subject, name: &str, ground: &Arc<Ground>) -> Result<RigCar, String> {
    let slot = drive::bare_slot(name, s.centres, s.p.tyre_radius.unwrap_or(0.31));
    let mut td = TrackDrive::with_model(ground.clone(), slot, Some(s.p.clone()), true, false);
    let (mut rc, _) = td.rig.take().ok_or("no rigid-body car")?;
    rc.aero = s.aero;
    rc.aero_maps = s.maps.clone();
    rc.drs = s.drs;
    rc.auto_box = true;
    rc.place(Vec3::new(0.0, 0.0, -1500.0), 0.0);
    Ok(rc)
}

/// Metres from 100 km/h to a stop, all on the brakes.
fn stop(rc: &mut RigCar, name: &str, ground: &Arc<Ground>, log: u32) -> Option<f32> {
    rc.roll(100.0 / 3.6);
    let (from, mut acc) = (rc.origin(), 0.0);
    // (a T-180's clutch pedal is its afterburner)
    let clutch = if rc.script.is_none() { Some(1.0) } else { None };
    for k in 0..1500u32 {
        rc.step(&Controls { analog: true, brake: 1.0, clutch, ..Default::default() }, DT, ground, &mut acc);
        if k % (log / 4).max(1) == 0 && log < 10_000 {
            eprintln!("STOP {name} t {:4.2} {:5.1} km/h wheels {:?} load {:?} fx {:?}", k as f32 * DT, rc.speed() * 3.6, [0, 2].map(|i| (rc.c[i].omega * rc.radius(i) * 3.6) as i32),
                [0, 2].map(|i| rc.c[i].fz as i32), [0, 2].map(|i| (rc.c[i].fx / rc.c[i].fz.max(1.0) * 100.0).round() / 100.0));
        }
        if rc.speed() < 0.5 {
            return Some((rc.origin() - from).length());
        }
    }
    None
}

/// A slowly tightening turn at `kmh`: the most it holds for a second (g), and
/// the slip angle at it. (A car whose script steers all four wheels corners
/// sideways: for it a large slip angle is no spin)
fn turn(rc: &mut RigCar, name: &str, kmh: f32, ground: &Arc<Ground>, log: u32) -> (f32, f32) {
    turn_axles(rc, name, kmh, ground, log, 0.0, &mut Vec::new())
}

/// `turn`; into `axles` the g and the front and rear tyres' slip angles (deg, by
/// their loads) as they go. `grip`: the game's help for its AI's tyres.
fn turn_axles(rc: &mut RigCar, name: &str, kmh: f32, ground: &Arc<Ground>, log: u32, grip: f32, axles: &mut Vec<[f32; 3]>) -> (f32, f32) {
    rc.roll(kmh / 3.6);
    let (mut held, mut t, mut acc) = (std::collections::VecDeque::new(), 0.0f32, 0.0);
    let (mut last, mut best) = (rc.v, (0.0, 0.0));
    let most = if rc.script.is_some() { 60.0 } else { 15.0 };
    while t < 16.0 && finite(rc) {
        let v = rc.speed() * 3.6;
        rc.step(&Controls { analog: true, throttle: ((kmh - v) * 0.1 + 0.1).clamp(0.0, 0.8), steer: (t / 14.0).min(1.0), ai_grip: grip, ..Default::default() }, DT, ground, &mut acc);
        t += DT;
        // (what the path bends by, not the yaw: a spin is no cornering)
        let dir = Vec3::new(rc.v.x, 0.0, rc.v.z);
        held.push_back(if v > 5.0 { last.angle_between(dir) / DT * dir.length() / 9.81 } else { 0.0 });
        last = dir;
        if v < 0.5625 * kmh {
            break;
        }
        if held.len() > 100 {
            held.pop_front();
            let g = held.iter().sum::<f32>() / 100.0;
            let slip = rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees();
            let ax = |a: usize, b: usize| ((rc.c[a].fz * rc.c[a].alpha + rc.c[b].fz * rc.c[b].alpha) / (rc.c[a].fz + rc.c[b].fz).max(1.0)).to_degrees().abs();
            axles.push([g, ax(0, 1), ax(2, 3)]);
            if (t / DT).round() as u32 % log == 0 {
                eprintln!("TURN {name} t {t:4.1} {v:5.1} km/h {g:.2} g slip {slip:+.1} steer {:.1} deg roll {:.1} load {:?} alpha {:?} lean {:?} fy/fz {:?}", rc.steer.to_degrees(), rc.up().angle_between(Vec3::Y).to_degrees(),
                    [0, 1, 2, 3].map(|i| rc.c[i].fz as i32), [0, 1, 2, 3].map(|i| (rc.c[i].alpha.to_degrees() * 10.0).round() / 10.0),
                    rc.wheel_frames_rel().map(|m| (m.x_axis.y.asin().to_degrees() * 10.0).round() / 10.0), [0, 1, 2, 3].map(|i| (rc.c[i].fy / rc.c[i].fz.max(1.0) * 100.0).round() / 100.0));
            }
            if g > best.0 && slip.abs() < most && v > 0.6875 * kmh {
                best = (g, slip);
            }
        }
    }
    best
}

/// What a car holds on the pad, g: cornering near 80 and near 160 km/h, and
/// braking from 100 (the AI's figures of an AC1 car, ai.rs), and how many degrees
/// the front and the rear tyres slip a g on the way there. Last, how much more it
/// corners at 80 on the tyres the game gives its AI (aidrv::AI_GRIP).
pub fn holds(p: &crate::carphys::Physics, a: &crate::lapsim::AeroSet, name: &str) -> Option<([f32; 3], [f32; 2], f32)> {
    let s = Subject { centres: p.ac1.as_ref()?.anchors, p: p.clone(), aero: a.0, maps: a.1.clone(), drs: a.3, info: String::new() };
    let (h, slip) = held_slip(&s, name)?;
    let ground = Arc::new(crate::rigcar::flat_pad());
    let more = turn_axles(&mut built(&s, name, &ground).ok()?, name, 80.0, &ground, u32::MAX, crate::aidrv::AI_GRIP, &mut Vec::new()).0;
    Some((h, slip, more / h[0]))
}

/// The same of one of the game's cars, with its mass, the wheels' brake
/// force together (N) and its still aero.
pub fn holds_evo(pkg: &Path, car: &str) -> Option<([f32; 3], f32, f32, [f32; 3])> {
    let s = evo_subject(crate::load::Vfs::package(crate::pkg::Package::open(pkg).ok()?, car)).ok()?;
    let brakes = 2.0 * s.p.brakes.total / s.p.tyre_radius.unwrap_or(0.31).max(0.1);
    Some((held(&s, car)?, s.p.mass, brakes, s.aero))
}

/// `--ac1-sweep ai-figures [folder of .kspkg]`: what a car's .aicardata tells
/// the game's AI (g in a corner at 80 and 160 km/h, on the brakes at 100)
/// beside what it holds on the pad; the game's own cars without a folder.
fn figures(pkg: &Path, mods: Option<&Path>) {
    let cars: Vec<(PathBuf, String)> = match mods {
        Some(d) => std::fs::read_dir(d).into_iter().flatten().flatten().map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "kspkg"))
            .filter_map(|p| Some((p.clone(), p.file_stem()?.to_string_lossy().into_owned()))).collect(),
        None => crate::pkg::Package::open(pkg).map(|k| k.cars()).unwrap_or_default().into_iter().map(|c| (pkg.to_path_buf(), c)).collect(),
    };
    println!("AI\tcar\tlat80\theld\tlat160\theld\tbrake100\theld\tcurves");
    std::panic::set_hook(Box::new(|_| {}));
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..3 {
            s.spawn(|| while let Some((file, car)) = cars.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                let row = std::panic::catch_unwind(|| {
                    let c = crate::aidrv::CarAi::own(file, car)?;
                    let s = if mods.is_some() { mod_subject(pkg, file) } else { evo_subject(crate::load::Vfs::package(crate::pkg::Package::open(pkg).ok()?, car)) }.ok()?;
                    let h = held(&s, car)?;
                    let v = |kmh: f32| c.lat_g(kmh / 3.6) * c.tyres_hint;
                    let b = c.plan_decel(100.0 / 3.6, 1.0, 1.0, f32::INFINITY) / 9.81;
                    Some(format!("{:.2}\t{:.2}\t{:.2}\t{:.2}\t{b:.2}\t{:.2}\t{}", v(80.0), h[0], v(160.0), h[1], h[2], !c.lat_curve.is_empty()))
                }).ok().flatten();
                println!("AI\t{car}\t{}", row.unwrap_or_else(|| "-".into()));
            });
        }
    });
}

fn held(s: &Subject, name: &str) -> Option<[f32; 3]> {
    held_slip(s, name).map(|h| h.0)
}

fn held_slip(s: &Subject, name: &str) -> Option<([f32; 3], [f32; 2])> {
    let ground = Arc::new(crate::rigcar::flat_pad());
    let mut ax = Vec::new();
    let mut g = |kmh: f32| {
        ax.clear();
        Some(turn_axles(&mut built(s, name, &ground).ok()?, name, kmh, &ground, u32::MAX, 0.0, &mut ax).0).filter(|g| *g > 0.3)
    };
    let (hi, lo) = (g(160.0)?, g(80.0)?);
    let slip = ax.iter().find(|a| a[0] > 0.6 * lo).map_or([0.0; 2], |a| [a[1] / a[0], a[2] / a[0]]);
    let d = stop(&mut built(s, name, &ground).ok()?, name, &ground, u32::MAX)?;
    Some(([lo, hi, (100.0f32 / 3.6).powi(2) / (2.0 * d.max(5.0)) / 9.81], slip))
}

/// Does a car its script steers (a T-180) go round with a fifth of the wheel
/// on at 160 km/h? The Talon does; the others settle into a slide.
pub fn goes_round(p: &crate::carphys::Physics, a: &crate::lapsim::AeroSet, name: &str) -> Option<bool> {
    let s = Subject { centres: p.ac1.as_ref()?.anchors, p: p.clone(), aero: a.0, maps: a.1.clone(), drs: a.3, info: String::new() };
    let ground = Arc::new(crate::rigcar::flat_pad());
    let (mut rc, mut acc) = (built(&s, name, &ground).ok()?, 0.0);
    rc.roll(160.0 / 3.6);
    for k in 0..240 {
        let on = ((160.0 - rc.speed() * 3.6) * 0.1 + 0.1).clamp(0.0, 1.0);
        rc.step(&Controls { analog: true, throttle: on, steer: if k < 50 { 0.0 } else { 0.2 }, ..Default::default() }, DT, &ground, &mut acc);
        if !finite(&rc) || rc.v.angle_between(rc.forward()) > 45f32.to_radians() {
            return Some(true);
        }
    }
    Some(false)
}

fn car(s: &Subject, name: &str, ground: &Arc<Ground>) -> Result<(Run, String), String> {
    let (p, info) = (&s.p, s.info.clone());
    let mk = || built(s, name, ground);
    let mut r = Run::default();
    let mut acc = 0.0;
    let base = Controls { analog: true, ..Default::default() };
    // ---- at rest
    let mut rc = mk()?;
    // EVOVIEW_SWEEP_TYRES=1: what its tyres are, to set beside another's
    if crate::envc::var_os("EVOVIEW_SWEEP_TYRES").is_some() {
        for (ax, t) in p.tyres.iter().enumerate() {
            eprintln!("TYRE {ax} {:#?}", t.and_then(|t| t.sctm));
            eprintln!("HEAT {ax} {:#?}", p.thermal[ax]);
        }
    }
    // (no brake: the automatic takes it for reverse)
    for _ in 0..300 {
        rc.step(&base, DT, ground, &mut acc);
    }
    if !finite(&rc) {
        r.fault = "not a number at rest".into();
        return Ok((r, info));
    }
    r.load = rc.c.iter().map(|c| c.fz).sum::<f32>() / (p.mass * 9.81);
    // how far the axles stand from where AC1's data puts them at rest, which
    // is where the model's wheels are drawn (the worse axle, mm)
    if let Some(want) = cardata::car_folder(name).ok().and_then(|d| cardata::rest_hubs(&d)) {
        for (ax, (_, y)) in want.into_iter().enumerate() {
            let is = 0.5 * (rc.c[ax * 2].hub + rc.c[ax * 2 + 1].hub);
            let off = ((is - rc.origin()).dot(rc.up()) - y) * 1000.0;
            if off.abs() > r.sit.abs() {
                r.sit = off;
            }
        }
    }
    r.lean = rc.up().angle_between(Vec3::Y).to_degrees();
    // ---- launch
    let log = crate::envc::var("EVOVIEW_SWEEP_LOG").ok().and_then(|v| v.parse().ok()).unwrap_or(u32::MAX);
    let from = rc.origin();
    let (mut t, mut n, mut lim, mut spin) = (0.0f32, 0u32, 0u32, [0u32; 2]);
    while t < 45.0 {
        rc.step(&Controls { throttle: 1.0, ..base }, DT, ground, &mut acc);
        t += DT;
        n += 1;
        // EVOVIEW_SWEEP_LOG=<steps>: the launch, every so many hundredths
        if n % log == 0 {
            eprintln!("{} t {t:4.1} {:5.1} km/h height {:.3} gear {} rpm {:.0} clutch {:.2} running {} wheels {:?} load {:?}", rc.engine_note(), rc.speed() * 3.6, rc.origin().y, rc.gear, rc.rpm,
                rc.clutch_e, rc.running, [0, 1, 2, 3].map(|i| (rc.c[i].omega * 10.0).round() / 10.0), [0, 1, 2, 3].map(|i| rc.c[i].fz as i32));
        }
        if !finite(&rc) {
            r.fault = format!("not a number at {t:.1} s of the launch");
            return Ok((r, info));
        }
        let kmh = rc.speed() * 3.6;
        for (v, at) in [(60.0, &mut r.t60), (100.0, &mut r.t100), (200.0, &mut r.t200)] {
            if at.is_none() && kmh >= v {
                *at = Some(t);
            }
        }
        lim += (rc.rpm > rc.limiter_rpm() * 0.985) as u32;
        for (a, s) in spin.iter_mut().enumerate() {
            let w = rc.c[a * 2].omega.max(rc.c[a * 2 + 1].omega) * rc.radius(a * 2);
            *s += (w > 2.0 * rc.speed().max(3.0)) as u32;
        }
        r.gear = r.gear.max(rc.gear);
        let d = rc.origin() - from;
        if d.z >= 1000.0 {
            r.v1000 = kmh;
            r.drift = d.x;
            break;
        }
    }
    r.turn = rc.forward().x.asin().to_degrees();
    (r.limiter, r.spin) = (lim as f32 / n as f32, spin.map(|s| s as f32 / n as f32));
    // ---- from 100 km/h to a stop
    r.stop = stop(&mut mk()?, name, ground, log);
    // ---- a turn at 80 km/h
    let mut rc = mk()?;
    (r.lat, r.slip) = turn(&mut rc, name, 80.0, ground, log);
    if !finite(&rc) {
        r.fault = "not a number in the turn".into();
    }
    // ---- the air at 200 km/h, settled on its springs
    let mut rc = mk()?;
    rc.roll(200.0 / 3.6);
    for _ in 0..150 {
        let v = rc.speed() * 3.6;
        rc.step(&Controls { throttle: ((200.0 - v) * 0.1 + 0.3).clamp(0.0, 1.0), ..base }, DT, ground, &mut acc);
    }
    let (d, f, share) = rc.air_now();
    let k = (200.0 / 3.6 / rc.speed().max(10.0)).powi(2);
    r.air = (d * k, f * k, share);
    // ---- backwards
    let mut rc = mk()?;
    for k in 0..500 {
        rc.step(&Controls { brake: if k > 100 { 1.0 } else { 0.0 }, ..Default::default() }, DT, ground, &mut acc);
    }
    r.back = -rc.speed();
    Ok((r, info))
}

/// ui_car.json's claims: 0-100 s, top speed km/h, bhp, kg.
fn claims(dir: &Path) -> [String; 4] {
    let t = std::fs::read(dir.join("ui").join("ui_car.json")).map(|b| String::from_utf8_lossy(&b).into_owned()).unwrap_or_default();
    ["acceleration", "topspeed", "bhp", "weight"].map(|k| {
        let v = t.split(&format!("\"{k}\"")).nth(1).and_then(|r| r.split('"').nth(1)).unwrap_or("");
        let n: String = v.chars().skip_while(|c| !c.is_ascii_digit()).take_while(|c| c.is_ascii_digit() || *c == '.' || *c == ',').collect();
        n.replace(',', ".")
    })
}

/// `only`: parts of names; a first one that is a folder of `.kspkg` mods
/// drives those (`<id>.kspkg`) instead, against `<folder>.txt`'s lines of
/// `id<tab>ac1 folder` for their pages.
pub fn run(pkg: &Path, only: &[String]) {
    if only.first().is_some_and(|o| o == "ai-figures") {
        return figures(pkg, only.get(1).map(Path::new));
    }
    let Some(root) = super::install() else {
        eprintln!("ac1: no Assetto Corsa found");
        return;
    };
    let mods = only.first().map(std::path::PathBuf::from).filter(|d| d.is_dir());
    let only = if mods.is_some() { &only[1..] } else { only };
    let of: std::collections::HashMap<String, String> = mods.as_ref().and_then(|d| std::fs::read_to_string(d.with_extension("txt")).ok()).unwrap_or_default()
        .lines().filter_map(|l| l.split_once('\t').map(|(a, b)| (a.to_string(), b.trim().to_string()))).collect();
    let dir = mods.clone().unwrap_or_else(|| root.join("content").join("cars"));
    let mut cars: Vec<String> = std::fs::read_dir(dir).into_iter().flatten().flatten()
        .filter(|e| e.path().is_dir() == mods.is_none()).map(|e| e.file_name().to_string_lossy().into_owned())
        .filter_map(|n| if mods.is_some() { n.strip_suffix(".kspkg").map(str::to_string) } else { Some(n) })
        .filter(|n| only.is_empty() || only.iter().any(|o| n.contains(o.as_str()))).collect();
    cars.sort();
    let ground = Arc::new(crate::rigcar::flat_pad());
    println!("SWEEP\tcar\tkg\tdrive\tfront\ttyre\tt60\tt100\tt200\tv1000\tdrift\tturn\tgear\tlimiter\tspinF\tspinR\tstop\tlat\tslip\tback\tload\tsit\tlean\tui100\tuiTop\tuiBhp\tuiKg\tfault\tdown\tdrag\tfrontD");
    std::panic::set_hook(Box::new(|_| {}));
    let next = std::sync::atomic::AtomicUsize::new(0);
    // EVOVIEW_SWEEP_THREADS (3): the machine is someone's
    let threads = crate::envc::var("EVOVIEW_SWEEP_THREADS").ok().and_then(|v| v.parse().ok()).unwrap_or(3usize);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(c) = cars.get(i) else { break };
                let name = if mods.is_some() { c.clone() } else { format!("ac1:{c}") };
                let folder = if mods.is_some() { of.get(c).cloned().unwrap_or_else(|| c.clone()) } else { c.clone() };
                let o = |v: Option<f32>| v.map_or("-".into(), |v| format!("{v:.2}"));
                let ui = claims(&root.join("content").join("cars").join(&folder));
                let line = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let s = match &mods { Some(d) => mod_subject(pkg, &d.join(format!("{c}.kspkg")))?, None => ac1_subject(pkg, &name)? };
                    car(&s, &name, &ground)
                })) {
                    Ok(Ok((r, info))) => format!("{info}\t{}\t{}\t{}\t{:.0}\t{:.1}\t{:.1}\t{}\t{:.2}\t{:.2}\t{:.2}\t{}\t{:.2}\t{:.1}\t{:.1}\t{:.2}\t{:.0}\t{:.1}\t{}\t{}\t{:.0}\t{:.0}\t{:.2}",
                        o(r.t60), o(r.t100), o(r.t200), r.v1000, r.drift, r.turn, r.gear, r.limiter, r.spin[0], r.spin[1], o(r.stop), r.lat, r.slip, r.back, r.load, r.sit, r.lean, ui.join("\t"), r.fault, r.air.0, r.air.1, r.air.2),
                    Ok(Err(e)) => format!("ERROR {}", e.replace(['\n', '\t'], " ")),
                    Err(p) => format!("PANIC {}", p.downcast_ref::<String>().map(|s| s.as_str()).or(p.downcast_ref::<&str>().copied()).unwrap_or("?").replace('\n', " ")),
                };
                println!("SWEEP\t{folder}\t{line}");
            });
        }
    });
}
