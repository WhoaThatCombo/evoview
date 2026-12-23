//! An AC1 car's sound: its own FMOD bank, driven as AC1 drives it.
//!
//! The events (engine_ext / engine_int, gearbox, turbo, skids ...) and their
//! parameters are the ones of Kunos' "AC Audio Pipeline" document (in AC1's
//! sdk folder); when each plays, how loud and from where is read out of AC1's
//! own CarAudioFMOD (acs.exe with its acs.pdb: startStopEvents,
//! setEventVolumes, renderAudio, updateSkids, updateWheels, computeTransforms,
//! BackfireParams::checkBackfire).
//!
//! The banks are FMOD Studio 1.8's; the game's FMOD 2.3 reads them with the
//! game's two DSP plugins loaded. They have an FMOD system of their own beside
//! the game's (carsound.rs): both projects' mixers are loaded nowhere together
//! (FMOD_ERR_INTERNAL). AC1's is its common.bank - without it an event's
//! instance dies as it starts. A car bank carries no names: sfx/GUIDs.txt (a
//! Kunos car's: content/sfx/GUIDs.txt) says which id is which event. Some mods
//! name another car's events there and leave the sound to that car's bank.

use crate::ac1::ini::Ini;
use crate::carfx::Sound;
use crate::carsound::Feed;
use crate::fmodsys::{Fmod, Inst};
use crate::scriptsound::ScriptVoices;
use glam::Vec3;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

/// The level of AC1's mix in evoview's, outside and in the cockpit: its cars as
/// loud as the game's (`--sound-levels`, A-weighted over no, half and full
/// throttle at three speeds; five AC1 cars against the MX-5, 992 GT3 RS and
/// M4 GT3. The game's cockpits are 6 dB quieter than 6 m behind, AC1's 2 dB
/// louder).
const GAIN: [f32; 2] = [0.85, 0.35];

/// One event of a GUIDs.txt: {id}, the car it is filed under, its name.
#[derive(Clone, Debug, PartialEq)]
struct Named {
    id: String,
    car: String,
    event: String,
}

/// The car events of a GUIDs.txt.
fn guids(text: &str) -> Vec<Named> {
    text.lines().filter_map(|l| {
        let (id, path) = l.trim().split_once(' ')?;
        let mut p = path.trim().strip_prefix("event:/cars/")?.rsplit('/');
        let event = p.next()?.to_lowercase();
        Some(Named { id: id.to_lowercase(), car: p.next()?.to_lowercase(), event })
    }).collect()
}

/// A {guid} as a bank holds it.
fn guid_bytes(id: &str) -> Option<[u8; 16]> {
    let h: Vec<u8> = id.trim_matches(['{', '}']).bytes().filter(|b| *b != b'-').collect();
    if h.len() != 32 {
        return None;
    }
    let mut b = [0u8; 16];
    for (i, x) in b.iter_mut().enumerate() {
        *x = u8::from_str_radix(std::str::from_utf8(&h[i * 2..i * 2 + 2]).ok()?, 16).ok()?;
    }
    b[..4].reverse();
    b[4..6].reverse();
    b[6..8].reverse();
    Some(b)
}

/// Whether a bank has an event (its id, in the lists before the samples).
fn holds(bank: &[u8], id: &str) -> bool {
    let Some(g) = guid_bytes(id) else { return false };
    let mut at = 0;
    while let Some(p) = bank[at..].iter().position(|b| *b == g[0]) {
        at += p;
        if bank[at..].starts_with(&g) {
            return true;
        }
        at += 1;
    }
    false
}

fn sfx_root() -> Option<PathBuf> {
    Some(crate::ac1::install()?.join("content").join("sfx"))
}

/// content/sfx/GUIDs.txt: Kunos' own cars.
fn kunos() -> &'static [Named] {
    static G: OnceLock<Vec<Named>> = OnceLock::new();
    G.get_or_init(|| sfx_root().and_then(|p| std::fs::read(p.join("GUIDs.txt")).ok()).map(|b| guids(&String::from_utf8_lossy(&b))).unwrap_or_default())
}

/// AC1's shared bank, the mixer of every car's.
pub fn common_bank() -> Result<Vec<u8>, String> {
    let p = sfx_root().ok_or("no AC1 install")?.join("common.bank");
    std::fs::read(&p).map_err(|e| format!("{}: {e}", p.display()))
}

/// A car's sound on disk.
pub struct Found {
    pub bank: Vec<u8>,
    /// event name -> {id}
    pub ids: HashMap<String, String>,
    /// the car whose bank it is, when another's
    pub borrowed: Option<String>,
}

/// Finds a car's bank and which event is which. Err: why it has no sound.
pub fn find(dir: &Path) -> Result<Found, String> {
    let folder = dir.file_name().map(|n| n.to_string_lossy().to_lowercase()).unwrap_or_default();
    let sfx = dir.join("sfx");
    let mut banks: Vec<PathBuf> = std::fs::read_dir(&sfx).map_err(|_| "no sfx folder".to_string())?.flatten().map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("bank"))).collect();
    banks.sort();
    let stem = |p: &PathBuf| p.file_stem().map(|s| s.to_string_lossy().to_lowercase()).unwrap_or_default();
    let own = std::fs::read(sfx.join("GUIDs.txt")).map(|b| guids(&String::from_utf8_lossy(&b))).unwrap_or_default();
    let names = if own.iter().any(|n| n.event == "engine_ext" || n.event == "engine_int") { &own[..] } else { kunos() };
    // filed under the folder's name, or (a renamed folder) a bank's in it
    let has = |car: &str| names.iter().any(|n| n.car == car);
    let car = std::iter::once(folder.clone()).chain(banks.iter().map(stem)).find(|c| has(c))
        .or_else(|| (names.as_ptr() == own.as_ptr()).then(|| own[0].car.clone()))
        .ok_or("its events are in no GUIDs.txt")?;
    let ids: HashMap<String, String> = names.iter().filter(|n| n.car == car).map(|n| (n.event.clone(), n.id.clone())).collect();
    let key = ids.get("engine_ext").or(ids.get("engine_int")).ok_or("GUIDs.txt names no engine event")?.clone();
    let read = |p: &Path| std::fs::read(p).ok().filter(|b| holds(b, &key));
    banks.sort_by_key(|p| (stem(p) != folder, stem(p) != car));
    if let Some(bank) = banks.iter().find_map(|p| read(p)) {
        return Ok(Found { bank, ids, borrowed: None });
    }
    // another car's sound: whoever else has that engine
    let cars = dir.parent().unwrap_or(Path::new("."));
    for n in kunos().iter().chain(&own).filter(|n| n.id == key && n.car != folder) {
        if let Some(bank) = read(&cars.join(&n.car).join("sfx").join(format!("{}.bank", n.car))) {
            return Ok(Found { bank, ids, borrowed: Some(n.car.clone()) });
        }
    }
    Err(if banks.is_empty() { "no bank".into() } else { "its bank has not the engine its GUIDs.txt names, nor has another car's".into() })
}

/// AC1's SmoothValue: towards the target at `rate` a second.
fn smooth(v: &mut f32, to: f32, rate: f32, dt: f32) {
    *v = if rate * dt >= 1.0 { to } else { *v + (to - *v) * rate * dt };
}

/// When AC1 lets a backfire off: the throttle was past MAXGAS x TRIGGERGAS of
/// its most, and comes under MAXGAS of it between MINRPM and MAXRPM; at most
/// one a second. (BackfireParams; MAXGAS at least 0.3.)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Backfire {
    max_gas: f32,
    min_rpm: f32,
    max_rpm: f32,
    trigger_gas: f32,
    most: f32,
    ready: bool,
    since: f32,
}

impl Backfire {
    fn read(ini: &Ini) -> Option<Backfire> {
        let f = |k: &str| ini.f32("BACKFIRE", k);
        Some(Backfire { max_gas: f("MAXGAS")?.max(0.3), min_rpm: f("MINRPM")?, max_rpm: f("MAXRPM")?, trigger_gas: f("TRIGGERGAS")?, ..Default::default() })
    }

    /// (AC1 skips a pedal at exactly 0, which its analog pedals pass on the
    /// way; a key's never is anywhere else.)
    fn step(&mut self, gas: f32, rpm: f32, dt: f32) -> bool {
        self.since += dt;
        self.most = self.most.max(gas);
        self.ready |= gas > 0.0 && gas >= self.most * self.trigger_gas;
        if self.ready && gas < self.most * self.max_gas && rpm > self.min_rpm && rpm <= self.max_rpm && self.since > 1.0 {
            (self.ready, self.since) = (false, 0.0);
            return true;
        }
        false
    }
}

/// One wheel's skid sound: (volume, pitch) before smoothing. `share` is its
/// load over half the car's.
fn skid(speed: f32, omega: f32, sr: f32, nd: f32, share: f32) -> (f32, f32) {
    const ENTRY: f32 = 0.5;
    if (speed > 1.0 || omega.abs() > 8.0) && sr.abs() > 0.8 {
        // locked or spinning
        return ((speed * 3.6 * 0.05).clamp(0.0, 1.0), 1.2);
    }
    if speed <= 1.0 || nd < ENTRY {
        return (0.0, 0.0);
    }
    let x = ((nd - ENTRY) / 6.0).clamp(0.0, 1.0);
    ((x * 2.5 * share.max(0.2)).clamp(0.0, 1.0), (x * 0.8 + 0.75).clamp(0.75, 1.2))
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum EnginePos {
    Body,
    Front,
    Rear,
}

/// AC1's own levels (its cfg/audio.ini): what setEventVolumes makes of them
/// for the car one drives.
const ENGINE: f32 = 1.0 * 1.5;
const TRANSMISSION: f32 = 1.0 * 3.0 * 1.5;
const WIND: f32 = 0.4;
const TYRES: f32 = 0.5;

pub struct Ac1Sound {
    pub fmod: Fmod,
    /// the events its graphics script plays (scriptsound.rs)
    pub script: Option<ScriptVoices>,
    engine: [Option<Inst>; 2],
    gear: [Option<Inst>; 2],
    backfire: [Option<Inst>; 2],
    tc: [Option<Inst>; 2],
    grind: Option<Inst>,
    horn: Option<Inst>,
    limiter: Option<Inst>,
    turbo: Option<Inst>,
    transmission: Option<Inst>,
    bodywork: Option<Inst>,
    wind: Option<Inst>,
    wheels: [Option<Inst>; 4],
    /// exterior, interior; per wheel
    skids: [[Option<Inst>; 4]; 2],
    /// event name -> {id}
    ids: HashMap<String, String>,
    pos: EnginePos,
    bf: Option<Backfire>,
    /// engine.ini: the turbos' MAX_BOOST summed, the blow-off's threshold
    max_boost: f32,
    bov_at: f32,
    // state
    gas: f32,
    body: f32,
    skid_v: [(f32, f32); 4],
    last_gear: i32,
    /// seconds since the limiter, the traction control and the blow-off
    lim_t: f32,
    tc_t: f32,
    bov_t: f32,
}

impl Ac1Sound {
    /// `game`: the folder with the game's fmod.dll; `dir` the AC1 car's.
    /// `wav`: into that file, unheard. `script`: the events its graphics
    /// script made, if it has one.
    pub fn new(game: &Path, dir: &Path, script: Option<&[String]>, wav: Option<&Path>) -> Result<Ac1Sound, String> {
        let folder = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let found = find(dir)?;
        let mut fmod = Fmod::new_opts(game, wav)?;
        fmod.load_extra(&common_bank()?)?;
        fmod.load_extra(&found.bank)?;
        if wav.is_some() {
            // (an offline render runs ahead of FMOD's loader thread)
            fmod.load_samples();
        }
        let ids = found.ids;
        let make = |n: &str| ids.get(n).and_then(|id| fmod.create(id));
        // (a scripted car's empty engine event ends as it starts)
        let engine = ["engine_ext", "engine_int"].map(|n| make(n).filter(|_| !fmod.oneshot(&ids[n])));
        let ini = |n: &str| crate::ac1::car::data_file(dir, n).map(|t| Ini::parse(t.as_bytes())).unwrap_or_default();
        let (snd, eng) = (ini("sounds.ini"), ini("engine.ini"));
        let s = Ac1Sound {
            engine,
            gear: ["gear_ext", "gear_int"].map(make),
            backfire: ["backfire_ext", "backfire_int"].map(make),
            tc: ["tractioncontrol_ext", "tractioncontrol_int"].map(make),
            grind: make("gear_grind"),
            horn: make("horn"),
            limiter: make("limiter"),
            turbo: make("turbo"),
            transmission: make("transmission"),
            bodywork: make("bodywork"),
            wind: make("wind"),
            wheels: std::array::from_fn(|_| make("wheel")),
            skids: ["skid_ext", "skid_int"].map(|n| std::array::from_fn(|_| make(n))),
            script: script.map(|l| ScriptVoices::new(&fmod, &ids, l)),
            pos: match snd.get("ENGINE", "POSITION").map(|p| p.trim().to_lowercase()).as_deref() {
                Some("front") => EnginePos::Front,
                Some("rear") => EnginePos::Rear,
                _ => EnginePos::Body,
            },
            bf: Backfire::read(&snd),
            max_boost: (0..10).filter_map(|i| eng.f32(&format!("TURBO_{i}"), "MAX_BOOST")).sum(),
            bov_at: eng.f32_or("BOV", "PRESSURE_THRESHOLD", 0.2),
            gas: 0.0,
            body: 0.0,
            skid_v: [(0.0, 0.1); 4],
            last_gear: 0,
            lim_t: 99.0,
            tc_t: 99.0,
            bov_t: 99.0,
            fmod,
            ids,
        };
        let n = s.all().count();
        println!("car sound: ac1:{folder} from {}: engine{}{}, {n} instance(s), engine at the {:?}",
            found.borrowed.map_or("its own bank".into(), |c| format!("{c}'s bank")),
            if s.engine[0].is_some() { " ext" } else { " -" }, if s.engine[1].is_some() { " + int" } else { "" }, s.pos);
        Ok(s)
    }

    fn all(&self) -> impl Iterator<Item = Inst> + '_ {
        self.engine.iter().chain(&self.gear).chain(&self.backfire).chain(&self.tc)
            .chain([&self.grind, &self.horn, &self.limiter, &self.turbo, &self.transmission, &self.bodywork, &self.wind])
            .chain(&self.wheels).chain(self.skids.iter().flatten()).flatten().copied()
    }

    pub fn stop(&self) {
        self.all().for_each(|i| self.fmod.stop(i));
        if let Some(s) = self.script.as_ref() {
            s.stop(&self.fmod);
        }
        self.fmod.update();
    }

    /// The graphics script's events this frame, before `update` (see
    /// ScriptVoices::update; `vol` the player's volume).
    pub fn update_script(&mut self, sounds: &[Sound], params: &[String], car: glam::Mat4, vel: [f32; 3], inside: bool, vol: f32) {
        if let Some(s) = self.script.as_mut() {
            s.update(&self.fmod, sounds, params, car, vel, inside, vol * GAIN[inside as usize]);
        }
    }

    /// The script is gone: so are its sounds.
    pub fn drop_script(&mut self) {
        if let Some(s) = self.script.take() {
            s.stop(&self.fmod);
        }
    }

    /// A frame. `vol` the player's volume (0 muted); `solo` whether an event
    /// is heard (EVOVIEW_SND_SOLO).
    pub fn update(&mut self, f: &Feed, dt: f32, vol: f32, solo: &dyn Fn(&str) -> bool) {
        let fm = &self.fmod;
        let e = f.eng.unwrap_or_default();
        let inside = f.onboard as usize;
        let vol = |n: &str, v: f32| if solo(n) { v * vol * GAIN[inside] } else { 0.0 };
        // ---- where (computeTransforms): from the cockpit the engine sits half
        // a metre ahead of or behind one's ears, else at its axle
        let (fwd, ear, body) = (Vec3::from(f.car_fwd), Vec3::from(f.cam_pos), Vec3::from(f.car_pos));
        // (AC1 hands FMOD the car's back as the event's front: the cone of
        // engine_ext is loudest at the exhaust)
        let back = (-fwd).to_array();
        let axle = |a: usize| f.wheels.map_or(body + fwd * [1.3, -1.3][a], |w| (Vec3::from(w[a * 2].pos) + Vec3::from(w[a * 2 + 1].pos)) * 0.5);
        let (engine, exhaust, wind) = if f.onboard {
            let k = match self.pos { EnginePos::Front => 0.5, EnginePos::Rear => -0.5, EnginePos::Body => 0.0 };
            (ear + fwd * k, ear - fwd * 0.5, ear + fwd * 0.5)
        } else {
            let at = match self.pos { EnginePos::Front => axle(0), EnginePos::Rear => axle(1) + fwd * 0.5, EnginePos::Body => body };
            (at, axle(1) - fwd * 0.5, axle(1) + fwd * 0.5)
        };
        let put = |i: Inst, p: Vec3| fm.p3d(i, p.to_array(), f.car_vel, back, f.car_up);
        let play = |i: Inst, on: bool| match (on, fm.playing(i)) {
            (true, false) => fm.start(i),
            (false, true) => fm.stop_fade(i),
            _ => {}
        };
        // ---- what
        let kmh = f.speed_kmh.abs();
        smooth(&mut self.gas, f.throttle.clamp(0.0, 1.0), 10.0, dt);
        for (k, i) in self.engine.iter().enumerate() {
            let Some(i) = *i else { continue };
            fm.pset(i, "rpms", f.rpm.max(1.0));
            fm.pset(i, "throttle", self.gas);
            put(i, engine);
            fm.pvol(i, vol(["engine_ext", "engine_int"][k], ENGINE));
            play(i, k == inside);
        }
        // a change of gear, through neutral or not: 1 up, 0 down
        if f.gear != 0 && f.gear != self.last_gear {
            if let Some(i) = self.gear[inside].filter(|_| self.last_gear != 0) {
                if !fm.playing(i) {
                    fm.pset(i, "state", if f.gear > self.last_gear { 1.0 } else { 0.0 });
                    fm.start(i);
                }
            }
            self.last_gear = f.gear;
        }
        for (k, i) in self.gear.iter().enumerate() {
            if let Some(i) = *i {
                put(i, body);
                fm.pvol(i, vol(["gear_ext", "gear_int"][k], ENGINE));
            }
        }
        let bang = self.bf.as_mut().is_some_and(|b| b.step(self.gas, f.rpm, dt));
        for (k, i) in self.backfire.iter().enumerate() {
            let Some(i) = *i else { continue };
            fm.pset(i, "throttle", self.gas);
            put(i, exhaust);
            fm.pvol(i, vol(["backfire_ext", "backfire_int"][k], ENGINE));
            if bang && k == inside {
                fm.start(i);
            }
        }
        // the limiter and the traction control play on for 10 s, their `decay`
        // the time since they last cut in
        let limiting = f.limiter || (e.limiter_rpm > 0.0 && f.rpm >= e.limiter_rpm - 1.0);
        self.lim_t = if limiting { 0.0 } else { self.lim_t + dt };
        self.tc_t = if e.tc || f.tc_active { 0.0 } else { self.tc_t + dt };
        if let Some(i) = self.limiter {
            fm.pset(i, "decay", self.lim_t);
            put(i, engine);
            fm.pvol(i, vol("limiter", ENGINE));
            play(i, self.lim_t <= 10.0);
        }
        for (k, i) in self.tc.iter().enumerate() {
            let Some(i) = *i else { continue };
            fm.pset(i, "decay", self.tc_t);
            put(i, engine);
            fm.pvol(i, vol(["tractioncontrol_ext", "tractioncontrol_int"][k], ENGINE));
            play(i, k == inside && self.tc_t <= 10.0);
        }
        if let Some(i) = self.turbo.filter(|_| self.max_boost > 0.0) {
            let bov = f.eng.is_some() && (1.0 - e.gas) * e.boost > self.bov_at;
            self.bov_t = if bov { 0.0 } else { self.bov_t + dt };
            let boost = if f.eng.is_some() { e.boost } else { f.boost };
            fm.pset(i, "boost", boost.max(0.0) / self.max_boost);
            fm.pset(i, "bov", bov as u32 as f32);
            fm.pset(i, "bov_decay", self.bov_t);
            put(i, engine);
            fm.pvol(i, vol("turbo", ENGINE));
            play(i, true);
        }
        if let Some(i) = self.transmission {
            fm.pset(i, "drivetrain_speed", if f.eng.is_some() { e.shaft_speed } else { kmh / 3.6 / f.wheel_radius.max(0.2) });
            fm.pset(i, "throttle", self.gas);
            put(i, engine);
            fm.pvol(i, vol("transmission", TRANSMISSION));
            play(i, f.onboard);
        }
        // the four suspensions' speeds summed (EngSnd has half of it)
        smooth(&mut self.body, 2.0 * e.susp_speed, 3.2, dt);
        self.body = self.body.clamp(0.0, 1.0);
        if let Some(i) = self.bodywork {
            fm.pset(i, "susp_travel_speed", self.body);
            put(i, body);
            fm.pvol(i, vol("bodywork", ENGINE));
            play(i, f.onboard);
        }
        if let Some(i) = self.wind {
            fm.pset(i, "speed", kmh);
            fm.pset(i, "air_pressure", 1.2102);
            put(i, wind);
            fm.pvol(i, vol("wind", WIND));
            play(i, true);
        }
        for (i, n, on) in [(self.horn, "horn", f.horn), (self.grind, "gear_grind", e.grind)] {
            if let Some(i) = i {
                put(i, body);
                fm.pvol(i, vol(n, ENGINE));
                play(i, on);
            }
        }
        // ---- the tyres
        let half: f32 = f.wheels.map_or(0.0, |w| w.iter().map(|w| w.fz.max(0.0)).sum::<f32>() * 0.125);
        for k in 0..4 {
            let w = f.wheels.map(|w| w[k]);
            let at = w.map_or(body, |w| Vec3::from(w.pos));
            if let Some(i) = self.wheels[k] {
                fm.pset(i, "speed", kmh);
                fm.pset(i, "brake", f.brake);
                fm.pset(i, "inflation", 1.0); // (0 a flat tyre)
                fm.pset(i, "suspension_damage", 0.0);
                put(i, at);
                fm.pvol(i, vol("wheel", TYRES));
                play(i, true);
            }
            // (not off the road: AC1's surfaces under 0.9 of the grip)
            let (v, p) = match w.filter(|w| matches!(w.kind, 0 | 2 | 5) && w.fz > 0.0) {
                Some(w) => skid(kmh / 3.6, w.omega, w.sr, w.nd, w.fz / half.max(1.0)),
                None => (0.0, 0.0),
            };
            let s = &mut self.skid_v[k];
            smooth(&mut s.0, v, 60.0, dt);
            smooth(&mut s.1, p.max(0.1), 60.0, dt);
            for (n, set) in self.skids.iter().enumerate() {
                let Some(i) = set[k] else { continue };
                put(i, at);
                fm.pitch(i, s.1);
                fm.pvol(i, vol(["skid_ext", "skid_int"][n], TYRES * s.0 * [1.5, 1.0][n]));
                play(i, n == inside);
            }
        }
        fm.listener(f.cam_pos, f.car_vel, f.cam_fwd, f.cam_up);
        fm.update();
    }
}

/// `--ac1-sound-check [part of a name] --pkg content.kspkg`: every AC1 car's
/// bank - found, loaded, its engine events and their parameters there - and
/// a line for each that is not right.
pub fn check(game: &Path, want: &str) {
    let Some(cars) = crate::ac1::install().map(|p| p.join("content").join("cars")) else {
        eprintln!("no AC1 install");
        return;
    };
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(&cars).map(|d| d.flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect()).unwrap_or_default();
    dirs.sort();
    let out = std::env::temp_dir().join("evoview_ac1_sound_check.wav");
    let mut fm = match Fmod::new_opts(game, Some(&out)) {
        Ok(f) => f,
        Err(e) => return eprintln!("{e}"),
    };
    if let Err(e) = common_bank().and_then(|b| fm.load_extra(&b).map(|_| ())) {
        return eprintln!("{e}");
    }
    let (mut n, mut good, mut lent) = (0, 0, 0);
    let mut have: std::collections::BTreeMap<String, usize> = Default::default();
    for d in dirs {
        let name = d.file_name().unwrap_or_default().to_string_lossy().into_owned();
        if !name.contains(want) {
            continue;
        }
        n += 1;
        let r = find(&d).and_then(|f| {
            let b = fm.load(&f.bank)?;
            let mut bad = Vec::new();
            for e in ["engine_ext", "engine_int"] {
                match f.ids.get(e).and_then(|id| fm.event_info(id)) {
                    None => bad.push(format!("no {e}")),
                    Some((p, _)) => {
                        for k in ["rpms", "throttle"] {
                            if !p.iter().any(|x| x.0 == k) {
                                bad.push(format!("{e} without {k}"));
                            }
                        }
                        if fm.oneshot(&f.ids[e]) {
                            bad.push(format!("{e} is empty (its script plays the engine)"));
                        }
                    }
                }
            }
            for (e, id) in &f.ids {
                if fm.event_info(id).is_some() {
                    *have.entry(e.clone()).or_default() += 1;
                }
            }
            fm.unload(b);
            if let Some(c) = &f.borrowed {
                lent += 1;
                println!("AC1SOUND {name}: plays {c}'s bank");
            }
            if bad.is_empty() { Ok(()) } else { Err(bad.join(", ")) }
        });
        match r {
            Ok(()) => good += 1,
            Err(e) => println!("AC1SOUND {name}: {e}"),
        }
    }
    let mut have: Vec<_> = have.into_iter().filter(|h| h.1 > 2).collect();
    have.sort_by_key(|h| std::cmp::Reverse(h.1));
    println!("AC1SOUND {good} of {n} car(s) right, {lent} with another car's bank; events: {}", have.iter().map(|(e, n)| format!("{e} {n}")).collect::<Vec<_>>().join(", "));
    fm.release();
    let _ = std::fs::remove_file(out);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_ids() {
        let g = guids("{D5655177-f8ad-45c3-a7ba-a6c9f861eab4} event:/cars/X/Engine_ext\r\n{08f6ba78-f576-4f9f-a232-47657d5fec19} bus:/\r\n\r\n\
            {aa6ba78f-f576-4f9f-a232-47657d5fec19} event:/cars/x/y/turbo\n{47dcf37a-6a8d-4ef6-9f82-2e0398fa69f9} bank:/common\n");
        assert_eq!(g, [Named { id: "{d5655177-f8ad-45c3-a7ba-a6c9f861eab4}".into(), car: "x".into(), event: "engine_ext".into() },
            Named { id: "{aa6ba78f-f576-4f9f-a232-47657d5fec19}".into(), car: "y".into(), event: "turbo".into() }]);
        let mut bank = vec![0x77u8; 40];
        let b = guid_bytes(&g[0].id).unwrap();
        assert_eq!(&b[..8], &[0x77, 0x51, 0x65, 0xd5, 0xad, 0xf8, 0xc3, 0x45]);
        assert!(!holds(&bank, &g[0].id));
        bank.extend(b);
        assert!(holds(&bank, &g[0].id) && !holds(&bank, &g[1].id) && !holds(&bank, "{x}"));
    }

    /// Folders as mods come: named as their bank; renamed; with another car's
    /// sound; with nothing.
    #[test]
    fn whose_bank() {
        let root = std::env::temp_dir().join(format!("evoview_ac1sound_{}", std::process::id()));
        let id = |c: char| format!("{{{0}{0}{0}{0}{0}{0}{0}{0}-1111-2222-3333-444444444444}}", c);
        let car = |name: &str, bank: Option<(&str, char)>, guids: &str| {
            let d = root.join(name);
            std::fs::create_dir_all(d.join("sfx")).unwrap();
            if let Some((n, c)) = bank {
                std::fs::write(d.join("sfx").join(n), [&b"RIFF"[..], &guid_bytes(&id(c)).unwrap()].concat()).unwrap();
            }
            if !guids.is_empty() {
                std::fs::write(d.join("sfx/GUIDs.txt"), guids).unwrap();
            }
            d
        };
        let line = |c: char, n: &str| format!("{} event:/cars/{n}/engine_ext\r\n", id(c));
        let a = car("evo_a", Some(("evo_a.bank", 'a')), &line('a', "evo_a"));
        assert!(find(&a).unwrap().borrowed.is_none());
        let b = car("evo_b_2", Some(("evo_b.bank", 'b')), &(line('c', "other") + &line('b', "evo_b")));
        assert_eq!(find(&b).unwrap().ids["engine_ext"], id('b'));
        // its own bank is another's build; its ids are car a's, which it names too
        let c = car("evo_c", Some(("evo_c.bank", 'e')), &(line('a', "evo_c") + &line('a', "evo_a")));
        assert_eq!(find(&c).unwrap().borrowed.as_deref(), Some("evo_a"));
        for d in [car("evo_d", None, &line('d', "evo_d")), car("evo_e", Some(("evo_e.bank", 'e')), &line('d', "evo_e")), car("evo_f", Some(("evo_f.bank", 'e')), "")] {
            assert!(find(&d).is_err());
        }
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn backfires_on_a_lift() {
        let mut b = Backfire { max_gas: 0.4, min_rpm: 3500.0, max_rpm: 15000.0, trigger_gas: 0.8, ..Default::default() };
        let mut n = 0;
        // full throttle, off, held off, a blip too small, full and off at idle
        for (gas, rpm, secs) in [(1.0, 6000.0, 2.0), (0.1, 6000.0, 2.0), (0.5, 6000.0, 1.0), (0.0, 6000.0, 1.0), (1.0, 2000.0, 1.0), (0.0, 2000.0, 1.0)] {
            for _ in 0..(secs * 100.0) as i32 { n += b.step(gas, rpm, 0.01) as i32; }
        }
        assert_eq!(n, 1);
    }

    #[test]
    fn skids() {
        assert_eq!(skid(30.0, 90.0, 0.05, 0.4, 1.0), (0.0, 0.0));
        // at the peak of the grip a little, far over it more and higher
        let (a, b) = (skid(30.0, 90.0, 0.05, 1.0, 2.0), skid(30.0, 90.0, 0.3, 3.0, 2.0));
        assert!(a.0 > 0.0 && b.0 > a.0 && b.1 > a.1, "{a:?} {b:?}");
        // locked, at a crawl and standing
        assert_eq!(skid(30.0, 0.0, -1.0, 9.0, 2.0), (1.0, 1.2));
        assert_eq!(skid(0.0, 0.0, 0.0, 0.0, 2.0), (0.0, 0.0));
    }
}
