//! `--ac1-sweep [part of a name...]`: every installed AC1 car driven on a flat
//! pad - does it stand, launch, stop and turn as its data and its own page
//! (ui_car.json) say? One tab-separated line a car, no graphics and no track,
//! so a whole library takes minutes: four-wheel-drive cars had driven their
//! front wheels alone for weeks with nothing to show it.

use super::{cardata, drive};
use crate::rigcar::RigCar;
use crate::trackdrive::{Controls, Ground, TrackDrive};
use glam::Vec3;
use std::path::Path;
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
    /// why it is not a number, or stopped
    fault: String,
}

fn finite(rc: &RigCar) -> bool {
    rc.cg.is_finite() && rc.v.is_finite() && rc.w.is_finite() && rc.c.iter().all(|c| c.omega.is_finite() && c.fz.is_finite())
}

fn car(pkg: &Path, name: &str, ground: &Arc<Ground>) -> Result<(Run, String), String> {
    let (p, aero, x) = cardata::load(pkg, name)?;
    let info = format!("{:.0}\t{}\t{:.2}\t{}", p.mass, ["RWD", "FWD", "AWD", "AWD2", "AWDF"].get(p.traction as usize).unwrap_or(&"?"),
        x.front_share.unwrap_or(0.0), x.tyre_map[1].split("->").nth(1).unwrap_or("").split('(').next().unwrap_or("").trim());
    let mk = || -> Result<RigCar, String> {
        let slot = drive::bare_slot(name, x.anchors, p.tyre_radius.unwrap_or(0.31));
        let mut td = TrackDrive::with_model(ground.clone(), slot, Some(p.clone()), true, false);
        let (mut rc, _) = td.rig.take().ok_or("no rigid-body car")?;
        rc.aero = aero;
        rc.auto_box = true;
        rc.place(Vec3::new(0.0, 0.0, -1500.0), 0.0);
        Ok(rc)
    };
    let mut r = Run::default();
    let mut acc = 0.0;
    let base = Controls { analog: true, ..Default::default() };
    // ---- at rest
    let mut rc = mk()?;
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
            eprintln!("{} t {t:4.1} {:5.1} km/h gear {} rpm {:.0} clutch {:.2} running {} wheels {:?} load {:?}", rc.engine_note(), rc.speed() * 3.6, rc.gear, rc.rpm,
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
    let mut rc = mk()?;
    rc.roll(100.0 / 3.6);
    let from = rc.origin();
    for _ in 0..1500 {
        rc.step(&Controls { brake: 1.0, clutch: Some(1.0), ..base }, DT, ground, &mut acc);
        if rc.speed() < 0.5 {
            r.stop = Some((rc.origin() - from).length());
            break;
        }
    }
    // ---- a slowly tightening turn at 80 km/h: the most it holds for a second
    // (a car its script steers takes another road: carscript.rs's own test)
    let mut rc = mk()?;
    rc.roll(80.0 / 3.6);
    let (mut held, mut t) = (std::collections::VecDeque::new(), 0.0f32);
    while t < 16.0 && finite(&rc) {
        let v = rc.speed() * 3.6;
        rc.step(&Controls { throttle: ((80.0 - v) * 0.1 + 0.1).clamp(0.0, 0.8), steer: (t / 14.0).min(1.0), ..base }, DT, ground, &mut acc);
        t += DT;
        held.push_back((rc.v.length() * rc.w.y).abs() / 9.81);
        if held.len() > 100 {
            held.pop_front();
            let g = held.iter().sum::<f32>() / 100.0;
            let slip = rc.v.dot(rc.left()).atan2(rc.speed()).to_degrees();
            if g > r.lat && slip.abs() < 15.0 && v > 55.0 {
                (r.lat, r.slip) = (g, slip);
            }
        }
    }
    if !finite(&rc) {
        r.fault = "not a number in the turn".into();
    }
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

pub fn run(pkg: &Path, only: &[String]) {
    let Some(root) = super::install() else {
        eprintln!("ac1: no Assetto Corsa found");
        return;
    };
    let mut cars: Vec<String> = std::fs::read_dir(root.join("content").join("cars")).into_iter().flatten().flatten()
        .filter(|e| e.path().is_dir()).map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| only.is_empty() || only.iter().any(|o| n.contains(o.as_str()))).collect();
    cars.sort();
    let ground = Arc::new(crate::rigcar::flat_pad());
    println!("SWEEP\tcar\tkg\tdrive\tfront\ttyre\tt60\tt100\tt200\tv1000\tdrift\tturn\tgear\tlimiter\tspinF\tspinR\tstop\tlat\tslip\tback\tload\tsit\tlean\tui100\tuiTop\tuiBhp\tuiKg\tfault");
    std::panic::set_hook(Box::new(|_| {}));
    let next = std::sync::atomic::AtomicUsize::new(0);
    // EVOVIEW_SWEEP_THREADS (3): the machine is someone's
    let threads = crate::envc::var("EVOVIEW_SWEEP_THREADS").ok().and_then(|v| v.parse().ok()).unwrap_or(3usize);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(c) = cars.get(i) else { break };
                let name = format!("ac1:{c}");
                let o = |v: Option<f32>| v.map_or("-".into(), |v| format!("{v:.2}"));
                let ui = claims(&root.join("content").join("cars").join(c));
                let line = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| car(pkg, &name, &ground))) {
                    Ok(Ok((r, info))) => format!("{info}\t{}\t{}\t{}\t{:.0}\t{:.1}\t{:.1}\t{}\t{:.2}\t{:.2}\t{:.2}\t{}\t{:.2}\t{:.1}\t{:.1}\t{:.2}\t{:.0}\t{:.1}\t{}\t{}",
                        o(r.t60), o(r.t100), o(r.t200), r.v1000, r.drift, r.turn, r.gear, r.limiter, r.spin[0], r.spin[1], o(r.stop), r.lat, r.slip, r.back, r.load, r.sit, r.lean, ui.join("\t"), r.fault),
                    Ok(Err(e)) => format!("ERROR {}", e.replace(['\n', '\t'], " ")),
                    Err(p) => format!("PANIC {}", p.downcast_ref::<String>().map(|s| s.as_str()).or(p.downcast_ref::<&str>().copied()).unwrap_or("?").replace('\n', " ")),
                };
                println!("SWEEP\t{c}\t{line}");
            });
        }
    });
}
