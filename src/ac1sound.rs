//! An AC1 car's sound: its own FMOD bank, driven as AC1 drives it.
//!
//! The events (engine_ext / engine_int, gearbox, turbo, skids ...) and their
//! parameters are the ones of Kunos' "AC Audio Pipeline" document (in AC1's
//! sdk folder); when each plays, how loud and from where is read out of AC1's
//! own CarAudioFMOD (acs.exe with its acs.pdb: startStopEvents,
//! setEventVolumes, renderAudio, updateSkids, updateWheels, computeTransforms,
//! BackfireParams::checkBackfire; the road's and the hits' updateSurfaces,
//! playSurface, onCarHit).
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
use crate::carsound::{Contact, Feed};
use crate::fmodsys::{Fmod, Inst};
use crate::scriptsound::ScriptVoices;
use glam::Vec3;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};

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
fn common_bank() -> Result<PathBuf, String> {
    Some(sfx_root().ok_or("no AC1 install")?.join("common.bank")).filter(|p| p.is_file()).ok_or("AC1's common.bank is not there".into())
}

/// The events of the shared bank by path (surfaces/kerb, collisions/car/hit).
fn shared() -> &'static HashMap<String, String> {
    static G: OnceLock<HashMap<String, String>> = OnceLock::new();
    G.get_or_init(|| {
        let t = sfx_root().and_then(|p| std::fs::read(p.join("GUIDs.txt")).ok()).unwrap_or_default();
        String::from_utf8_lossy(&t).lines().filter_map(|l| {
            let (id, path) = l.trim().split_once(' ')?;
            let path = path.trim().strip_prefix("event:/")?;
            (!path.starts_with("cars/")).then(|| (path.to_lowercase(), id.to_lowercase()))
        }).collect()
    })
}

/// A bank's lists: all but its samples (some are half a gigabyte).
fn lists(p: &Path) -> std::io::Result<Vec<u8>> {
    use std::io::{Read, Seek, SeekFrom};
    let mut f = std::fs::File::open(p)?;
    let len = f.metadata()?.len();
    let (mut at, mut out) = (12u64, Vec::new());
    while at + 8 <= len {
        let mut h = [0u8; 8];
        f.seek(SeekFrom::Start(at))?;
        f.read_exact(&mut h)?;
        let n = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as u64;
        if &h[..4] == b"LIST" {
            f.by_ref().take(n).read_to_end(&mut out)?;
        }
        at += 8 + n + (n & 1);
    }
    Ok(out)
}

/// A car's sound on disk.
#[derive(Debug)]
pub struct Found {
    pub bank: PathBuf,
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
    let has_it = |p: &Path| lists(p).is_ok_and(|b| holds(&b, &key));
    banks.sort_by_key(|p| (stem(p) != folder, stem(p) != car));
    if let Some(bank) = banks.iter().find(|p| has_it(p)).cloned() {
        return Ok(Found { bank, ids, borrowed: None });
    }
    // another car's sound: whoever else has that engine
    let cars = dir.parent().unwrap_or(Path::new("."));
    for n in kunos().iter().chain(&own).filter(|n| n.id == key && n.car != folder) {
        let bank = cars.join(&n.car).join("sfx").join(format!("{}.bank", n.car));
        if has_it(&bank) {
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
pub(crate) struct Backfire {
    max_gas: f32,
    min_rpm: f32,
    max_rpm: f32,
    trigger_gas: f32,
    most: f32,
    ready: bool,
    since: f32,
}

impl Backfire {
    pub(crate) fn read(ini: &Ini) -> Option<Backfire> {
        let f = |k: &str| ini.f32("BACKFIRE", k);
        Some(Backfire { max_gas: f("MAXGAS")?.max(0.3), min_rpm: f("MINRPM")?, max_rpm: f("MAXRPM")?, trigger_gas: f("TRIGGERGAS")?, ..Default::default() })
    }

    /// (AC1 skips a pedal at exactly 0, which its analog pedals pass on the
    /// way; a key's never is anywhere else.)
    pub(crate) fn step(&mut self, gas: f32, rpm: f32, dt: f32) -> bool {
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

/// What a model's sound needs of its folder; its cars share it.
#[derive(Debug)]
pub struct Kit {
    pub found: Found,
    pos: EnginePos,
    bf: Option<Backfire>,
    /// engine.ini: the turbos' MAX_BOOST summed, the blow-off's threshold
    max_boost: f32,
    bov_at: f32,
    /// CSP's [AUDIO_VOLUME]: x an event's volume (143 of the cars here set it)
    gains: HashMap<String, f32>,
}

/// [AUDIO_VOLUME] of an ext_config.ini, by event name.
fn gains(ini: &Ini) -> HashMap<String, f32> {
    EVENTS.iter().filter_map(|e| {
        let k = e.to_uppercase().replace("TRACTIONCONTROL", "TRACTION_CONTROL");
        Some((e.to_string(), ini.f32("AUDIO_VOLUME", &k)?.clamp(0.0, 10.0)))
    }).collect()
}

const EVENTS: [&str; 19] = ["engine_ext", "engine_int", "gear_ext", "gear_int", "backfire_ext", "backfire_int", "tractioncontrol_ext", "tractioncontrol_int",
    "limiter", "turbo", "transmission", "bodywork", "wind", "horn", "gear_grind", "wheel", "skid_ext", "skid_int", "door"];

impl Kit {
    pub fn read(dir: &Path) -> Result<Kit, String> {
        let found = find(dir)?;
        let ini = |n: &str| crate::ac1::car::data_file(dir, n).map(|t| Ini::parse(t.as_bytes())).unwrap_or_default();
        let (snd, eng) = (ini("sounds.ini"), ini("engine.ini"));
        Ok(Kit {
            found,
            pos: match snd.get("ENGINE", "POSITION").map(|p| p.trim().to_lowercase()).as_deref() {
                Some("front") => EnginePos::Front,
                Some("rear") => EnginePos::Rear,
                _ => EnginePos::Body,
            },
            bf: Backfire::read(&snd),
            max_boost: (0..10).filter_map(|i| eng.f32(&format!("TURBO_{i}"), "MAX_BOOST")).sum(),
            bov_at: eng.f32_or("BOV", "PRESSURE_THRESHOLD", 0.2),
            gains: std::fs::read(dir.join("extension/ext_config.ini")).map(|b| gains(&Ini::parse(&b))).unwrap_or_default(),
        })
    }
}

/// One car's events, and their state.
pub struct Voices {
    kit: Arc<Kit>,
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
    // state
    bf: Option<Backfire>,
    gas: f32,
    body: f32,
    skid_v: [(f32, f32); 4],
    last_gear: i32,
    /// seconds since the limiter, the traction control and the blow-off
    lim_t: f32,
    tc_t: f32,
    bov_t: f32,
}

impl Voices {
    /// `mine`: the car one sits in or watches; another's has the outside
    /// events AC1 gives it.
    pub fn new(fmod: &Fmod, kit: &Arc<Kit>, mine: bool) -> Voices {
        let ids = &kit.found.ids;
        let make = |n: &str| ids.get(n).and_then(|id| fmod.create(id));
        let own = |n: &str| if mine { make(n) } else { None };
        // (a scripted car's empty engine event ends as it starts)
        let whole = |i: Option<Inst>, n: &str| i.filter(|_| !fmod.oneshot(&ids[n]));
        Voices {
            engine: [whole(make("engine_ext"), "engine_ext"), whole(own("engine_int"), "engine_int")],
            gear: [make("gear_ext"), own("gear_int")],
            backfire: [make("backfire_ext"), own("backfire_int")],
            tc: [make("tractioncontrol_ext"), own("tractioncontrol_int")],
            grind: own("gear_grind"),
            horn: make("horn"),
            limiter: make("limiter"),
            turbo: make("turbo").filter(|_| kit.max_boost > 0.0),
            transmission: own("transmission"),
            bodywork: own("bodywork"),
            wind: own("wind"),
            wheels: std::array::from_fn(|_| own("wheel")),
            skids: [std::array::from_fn(|_| make("skid_ext")), std::array::from_fn(|_| own("skid_int"))],
            bf: kit.bf,
            kit: kit.clone(),
            gas: 0.0,
            body: 0.0,
            skid_v: [(0.0, 0.1); 4],
            last_gear: 0,
            lim_t: 99.0,
            tc_t: 99.0,
            bov_t: 99.0,
        }
    }

    fn all(&self) -> impl Iterator<Item = Inst> + '_ {
        self.engine.iter().chain(&self.gear).chain(&self.backfire).chain(&self.tc)
            .chain([&self.grind, &self.horn, &self.limiter, &self.turbo, &self.transmission, &self.bodywork, &self.wind])
            .chain(&self.wheels).chain(self.skids.iter().flatten()).flatten().copied()
    }

    /// Out of earshot: every event ends with its own fade and is freed.
    fn release(self, fm: &Fmod) {
        self.all().for_each(|i| fm.stop_release(i));
    }

    /// A frame. `vol` the player's volume (0 muted); `solo` whether an event
    /// is heard (EVOVIEW_SND_SOLO).
    pub fn update(&mut self, fm: &Fmod, f: &Feed, dt: f32, vol: f32, solo: &dyn Fn(&str) -> bool) {
        let kit = self.kit.clone();
        let e = f.eng.unwrap_or_default();
        let inside = f.onboard as usize;
        let vol = |n: &str, v: f32| if solo(n) { v * vol * GAIN[inside] * kit.gains.get(n).unwrap_or(&1.0) } else { 0.0 };
        // ---- where (computeTransforms): from the cockpit the engine sits half
        // a metre ahead of or behind one's ears, else at its axle
        let (fwd, ear, body) = (Vec3::from(f.car_fwd), Vec3::from(f.cam_pos), Vec3::from(f.car_pos));
        // (AC1 hands FMOD the car's back as the event's front: the cone of
        // engine_ext is loudest at the exhaust)
        let back = (-fwd).to_array();
        let axle = |a: usize| f.wheels.map_or(body + fwd * [1.3, -1.3][a], |w| (Vec3::from(w[a * 2].pos) + Vec3::from(w[a * 2 + 1].pos)) * 0.5);
        let (engine, exhaust, wind) = if f.onboard {
            let k = match kit.pos { EnginePos::Front => 0.5, EnginePos::Rear => -0.5, EnginePos::Body => 0.0 };
            (ear + fwd * k, ear - fwd * 0.5, ear + fwd * 0.5)
        } else {
            let at = match kit.pos { EnginePos::Front => axle(0), EnginePos::Rear => axle(1) + fwd * 0.5, EnginePos::Body => body };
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
        if let Some(i) = self.turbo {
            let bov = f.eng.is_some() && (1.0 - e.gas) * e.boost > kit.bov_at;
            self.bov_t = if bov { 0.0 } else { self.bov_t + dt };
            let boost = if f.eng.is_some() { e.boost } else { f.boost };
            fm.pset(i, "boost", boost.max(0.0) / kit.max_boost);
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
    }
}

/// What a wheel runs over, as AC1's surfaces.ini names it (WAV=kerb.wav):
/// an event of its shared bank under surfaces/, its `speed` km/h. 0: nothing.
pub const SURFACES: [&str; 8] = ["", "extraturf", "grass", "gravel", "kerb", "old", "sand", "tyre_rolling"];

/// The surface sound of a track's surface: an AC1 track's own WAV, else what
/// AC1 has for the game's surface type (0 asphalt, 1 extra turf, 2 kerb, 3
/// grass, 4 sand / gravel, 5 flat kerb).
pub fn surface_sound(wav: Option<&str>, kind: u32) -> u8 {
    let n = match (wav, kind) {
        (Some(w), _) => w.trim_end_matches(".wav"),
        (None, 1) => "extraturf",
        (None, 2 | 5) => "kerb",
        (None, 3) => "grass",
        (None, 4) => "sand",
        _ => "",
    };
    SURFACES.iter().position(|s| *s == n).unwrap_or(0) as u8
}

/// The tyres on kerbs, grass and sand, and what the car hits.
struct Road {
    /// per wheel, per SURFACES: made when first run over
    tyres: [[Option<Inst>; 8]; 4],
    now: [u8; 4],
    /// another car, the track, an object: collisions/<..>/hit and /scrape
    hit: [Option<Inst>; 3],
    scrape: [Option<Inst>; 3],
    scrape_t: [f32; 3],
    /// stones and dirt under the floor (common/dirt)
    dirt: Option<Inst>,
    hits: u32,
}

impl Road {
    fn new(fm: &Fmod) -> Road {
        let make = |n: &str| shared().get(n).and_then(|id| fm.create(id));
        let what = ["car", "track", "object"];
        Road {
            tyres: [[None; 8]; 4],
            now: [0; 4],
            hit: what.map(|w| make(&format!("collisions/{w}/hit"))),
            scrape: what.map(|w| make(&format!("collisions/{w}/scrape"))),
            scrape_t: [99.0; 3],
            dirt: make("common/dirt"),
            hits: 0,
        }
    }

    fn all(&self) -> impl Iterator<Item = Inst> + '_ {
        self.tyres.iter().flatten().chain(&self.hit).chain(&self.scrape).chain([&self.dirt]).flatten().copied()
    }

    /// AC1's collider groups: 1 the track, 4 and 8 a car, 16 an object. Ours
    /// has the undertray's own touches as 1 and walls as 2: both the track.
    fn what(group: u32) -> usize {
        match group {
            4 | 8 => 0,
            16 => 2,
            _ => 1,
        }
    }

    /// `dirt` the four tyres' summed.
    #[allow(clippy::too_many_arguments)]
    fn update(&mut self, fm: &Fmod, f: &Feed, contacts: &[Contact], dirt: f32, dt: f32, vol: f32, solo: &dyn Fn(&str) -> bool) {
        const SURF: f32 = 0.9;
        let vol = |n: &str, v: f32| if solo(n) { v * vol * GAIN[f.onboard as usize] } else { 0.0 };
        let (kmh, back) = (f.speed_kmh.abs(), [-f.car_fwd[0], -f.car_fwd[1], -f.car_fwd[2]]);
        for k in 0..4 {
            let w = f.wheels.map(|w| w[k]).filter(|w| w.fz > 0.0);
            let s = w.map_or(0, |w| w.snd).min(7);
            if s != self.now[k] {
                if let Some(i) = self.tyres[k][self.now[k] as usize] {
                    fm.stop_fade(i);
                }
                self.now[k] = s;
            }
            let (Some(w), true) = (w, s > 0) else { continue };
            let slot = &mut self.tyres[k][s as usize];
            if slot.is_none() {
                *slot = shared().get(&format!("surfaces/{}", SURFACES[s as usize])).and_then(|id| fm.create(id));
            }
            let Some(i) = *slot else { continue };
            fm.pset(i, "speed", kmh);
            fm.p3d(i, w.pos, f.car_vel, back, f.car_up);
            fm.pvol(i, vol("surfaces", SURF));
            if !fm.playing(i) {
                fm.start(i);
            }
        }
        for c in contacts.iter().filter(|c| c.kmh >= 2.0) {
            let k = Self::what(c.group);
            if let Some(i) = self.hit[k].filter(|i| !fm.playing(*i)) {
                fm.p3d(i, c.at, [0.0; 3], back, f.car_up);
                fm.pset(i, "impact_speed", c.kmh);
                fm.pvol(i, vol("hit", SURF));
                fm.start(i);
                self.hits += 1;
            }
            if let Some(i) = self.scrape[k] {
                fm.p3d(i, c.at, [0.0; 3], back, f.car_up);
            }
            self.scrape_t[k] = 0.0;
        }
        for k in 0..3 {
            self.scrape_t[k] += dt;
            let Some(i) = self.scrape[k] else { continue };
            if self.scrape_t[k] > 1.0 {
                if fm.playing(i) {
                    fm.stop_fade(i);
                }
                continue;
            }
            fm.pset(i, "decay", self.scrape_t[k]);
            fm.pset(i, "speed", kmh);
            fm.pvol(i, vol("scrape", SURF));
            if !fm.playing(i) {
                fm.start(i);
            }
        }
        if let Some(i) = self.dirt {
            let on = f.onboard && dirt > 0.0;
            fm.pset(i, "dirtiness", (dirt * 0.1).clamp(0.0, 1.0));
            fm.pset(i, "speed", kmh);
            fm.p3d(i, f.car_pos, f.car_vel, back, f.car_up);
            fm.pvol(i, vol("dirt", 1.0));
            if on != fm.playing(i) {
                if on { fm.start(i) } else { fm.stop_fade(i) }
            }
        }
    }
}

/// An FMOD system with AC1's shared bank in: any thread's to make.
fn system(game: &Path, wav: Option<&Path>) -> Result<Fmod, String> {
    let fmod = Fmod::new_opts(game, wav)?;
    fmod.load_file(&common_bank()?, false)?;
    Ok(fmod)
}

/// The driven (or watched) AC1 car.
pub struct Ac1Sound {
    pub fmod: Fmod,
    /// the events its graphics script plays (scriptsound.rs)
    pub script: Option<ScriptVoices>,
    car: Voices,
    road: Road,
    pending: Vec<Contact>,
}

impl Ac1Sound {
    /// `game`: the folder with the game's fmod.dll; `dir` the AC1 car's.
    /// `wav`: into that file, unheard. `script`: the events its graphics
    /// script made, if it has one.
    pub fn new(game: &Path, dir: &Path, script: Option<&[String]>, wav: Option<&Path>) -> Result<Ac1Sound, String> {
        let folder = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let kit = Arc::new(Kit::read(dir)?);
        let fmod = system(game, wav)?;
        fmod.load_file(&kit.found.bank, false)?;
        if wav.is_some() {
            // (an offline render runs ahead of FMOD's loader thread)
            fmod.load_samples();
        }
        let car = Voices::new(&fmod, &kit, true);
        println!("car sound: ac1:{folder} from {}: engine{}{}, {} instance(s), engine at the {:?}",
            kit.found.borrowed.as_ref().map_or("its own bank".into(), |c| format!("{c}'s bank")),
            if car.engine[0].is_some() { " ext" } else { " -" }, if car.engine[1].is_some() { " + int" } else { "" }, car.all().count(), kit.pos);
        Ok(Ac1Sound { script: script.map(|l| ScriptVoices::new(&fmod, &kit.found.ids, l)), road: Road::new(&fmod), pending: Vec::new(), car, fmod })
    }

    pub fn stop(&self) {
        self.car.all().chain(self.road.all()).for_each(|i| self.fmod.stop(i));
        if let Some(s) = self.script.as_ref() {
            s.stop(&self.fmod);
        }
        self.fmod.update();
    }

    /// What the car touched since the last frame, heard in the next `update`.
    pub fn contacts(&mut self, cs: &[Contact]) {
        self.pending.extend_from_slice(cs);
    }

    /// Hits heard so far.
    pub fn hits(&self) -> u32 {
        self.road.hits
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

    /// A frame (see Voices::update; `dirt` the four tyres' summed), mixed.
    pub fn update(&mut self, f: &Feed, dirt: f32, dt: f32, vol: f32, solo: &dyn Fn(&str) -> bool) {
        self.car.update(&self.fmod, f, dt, vol, solo);
        self.road.update(&self.fmod, f, &std::mem::take(&mut self.pending), dirt, dt, vol, solo);
        self.fmod.listener(f.cam_pos, f.car_vel, f.cam_fwd, f.cam_up);
        self.fmod.update();
    }
}

/// A model as the others' sound has it.
enum Model {
    /// asked of the reader thread
    Asked,
    /// FMOD is loading its bank
    Loading(Arc<Kit>, *mut std::ffi::c_void),
    Ready(Arc<Kit>),
    Silent,
}

struct SendFmod(Result<Fmod, String>);
// SAFETY: as ScriptVoices' and CarSound's: a studio system in its default,
// asynchronous mode may be used from any thread; it is handed over once.
unsafe impl Send for SendFmod {}

type Kits = (std::sync::mpsc::Sender<String>, std::sync::mpsc::Receiver<(String, Result<Kit, String>)>);

/// The AC1 cars others drive: opponents, online players, a replay's. One set
/// of voices a car near enough (carsound.rs says which: as many as of the
/// game's cars), its model's bank shared by every car of the model. All
/// loading is off the frame: the FMOD system and AC1's shared bank on a
/// thread, a model's files on another, its bank by FMOD's own.
#[derive(Default)]
pub struct Others {
    /// (its own system unless the player's car is an AC1 one)
    fmod: Option<Fmod>,
    starting: Option<std::thread::JoinHandle<SendFmod>>,
    failed: bool,
    kits: Option<Kits>,
    models: HashMap<String, Model>,
    /// by the car's place in the list
    voices: HashMap<usize, (String, Voices)>,
    pub starts: u32,
    pub stops: u32,
    /// the most a frame of it has taken, ms
    pub worst: f32,
}

impl Others {
    /// Once a frame before the cars: `near` the cars (their place in the
    /// list, model) that are to be heard, `all` every AC1 model there is.
    /// `mine`: the player's AC1 car, whose FMOD system then does.
    pub fn begin(&mut self, game: &Path, mine: Option<&Ac1Sound>, all: &[&str], near: &[(usize, &str)], wav: Option<&Path>) {
        if all.is_empty() && self.voices.is_empty() || self.failed {
            return;
        }
        if mine.is_none() && self.fmod.is_none() {
            let (game, wav) = (game.to_path_buf(), wav.map(Path::to_path_buf));
            // (an offline render waits: it has no time to pass meanwhile)
            let wait = wav.is_some();
            let job = self.starting.get_or_insert_with(|| std::thread::spawn(move || SendFmod(system(&game, wav.as_deref()))));
            if !job.is_finished() && !wait {
                return;
            }
            match self.starting.take().unwrap().join() {
                Ok(SendFmod(Ok(f))) => self.fmod = Some(f),
                r => {
                    println!("AI sound: AC1 cars are silent: {}", if let Ok(SendFmod(Err(e))) = r { e } else { "the loader stopped".into() });
                    self.failed = true;
                    return;
                }
            }
        }
        let Some(fm) = mine.map(|m| &m.fmod).or(self.fmod.as_ref()) else { return };
        let kits = self.kits.get_or_insert_with(|| {
            let (tx, rx) = std::sync::mpsc::channel::<String>();
            let (ktx, krx) = std::sync::mpsc::channel();
            // (if it cannot start the models stay asked for, and silent)
            let _ = std::thread::Builder::new().name("ac1 banks".into()).spawn(move || {
                for m in rx {
                    let k = crate::ac1::parse(&m).and_then(|(f, _)| crate::ac1::car_dir(&f)).ok_or("not in the AC1 install".to_string()).and_then(|d| Kit::read(&d));
                    if ktx.send((m, k)).is_err() {
                        break;
                    }
                }
            });
            (tx, krx)
        });
        for m in all {
            if !self.models.contains_key(*m) {
                self.models.insert(m.to_string(), Model::Asked);
                let _ = kits.0.send(m.to_string());
            }
        }
        let wait = wav.is_some() && self.models.values().any(|m| matches!(m, Model::Asked));
        while let Some((m, k)) = if wait { kits.1.recv_timeout(std::time::Duration::from_secs(20)).ok() } else { kits.1.try_recv().ok() } {
            let new = k.and_then(|k| {
                let k = Arc::new(k);
                // (a bank two models share, or the player's, is in already)
                let id = &k.found.ids[if k.found.ids.contains_key("engine_ext") { "engine_ext" } else { "engine_int" }];
                if fm.event_info(id).is_some() {
                    return Ok(Model::Ready(k));
                }
                let b = fm.load_file(&k.found.bank, wav.is_none())?;
                Ok(if wav.is_none() { Model::Loading(k, b) } else { fm.load_samples(); Model::Ready(k) })
            });
            let new = new.unwrap_or_else(|e| {
                println!("AI sound {m}: silent: {e}");
                Model::Silent
            });
            self.models.insert(m, new);
            if wait && !self.models.values().any(|m| matches!(m, Model::Asked)) {
                break;
            }
        }
        for (m, v) in self.models.iter_mut() {
            if let Model::Loading(k, b) = v {
                match fm.bank_events(*b) {
                    None => {}
                    // (70: another model brought the same events in)
                    Some(Err(e)) if !e.contains("FMOD_RESULT 70") => {
                        println!("AI sound {m}: silent: {e}");
                        *v = Model::Silent;
                    }
                    Some(_) => {
                        println!("AI sound {m}: from {}", k.found.borrowed.as_deref().unwrap_or("its own bank"));
                        *v = Model::Ready(k.clone());
                    }
                }
            }
        }
        let gone: Vec<usize> = self.voices.iter().filter(|(k, v)| !near.iter().any(|n| n.0 == **k && n.1 == v.0)).map(|(k, _)| *k).collect();
        for k in gone {
            self.voices.remove(&k).unwrap().1.release(fm);
            self.stops += 1;
        }
        // one car a frame: its two dozen instances are ~0.2 ms to make
        if let Some((k, m, kit)) = near.iter().filter(|n| !self.voices.contains_key(&n.0)).find_map(|(k, m)| match self.models.get(*m) {
            Some(Model::Ready(kit)) => Some((*k, *m, kit)),
            _ => None,
        }) {
            self.voices.insert(k, (m.to_string(), Voices::new(fm, kit, false)));
            self.starts += 1;
        }
    }

    /// Car `k` of the list, if it is heard. `vol` the volume, the opponents'
    /// level in it.
    pub fn car(&mut self, mine: Option<&Ac1Sound>, k: usize, f: impl FnOnce() -> Feed, dt: f32, vol: f32) {
        if let (Some(v), Some(fm)) = (self.voices.get_mut(&k), mine.map(|m| &m.fmod).or(self.fmod.as_ref())) {
            v.1.update(fm, &Feed { onboard: false, ..f() }, dt, vol, &|_| true);
        }
    }

    pub fn live(&self) -> usize {
        self.voices.len()
    }

    /// Once a frame after everything: their own system's mix.
    pub fn mix(&self, f: &Feed) {
        if let Some(fm) = self.fmod.as_ref() {
            fm.listener(f.cam_pos, f.car_vel, f.cam_fwd, f.cam_up);
            fm.update();
        }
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
    let fm = match Fmod::new_opts(game, Some(&out)) {
        Ok(f) => f,
        Err(e) => return eprintln!("{e}"),
    };
    if let Err(e) = common_bank().and_then(|b| fm.load_file(&b, false).map(|_| ())) {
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
            let b = fm.load_file(&f.bank, false)?;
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
                std::fs::write(d.join("sfx").join(n), [&b"RIFF....FEV FMT \x02\0\0\0..LIST\x10\0\0\0"[..], &guid_bytes(&id(c)).unwrap(), b"SND \x04\0\0\0...."].concat()).unwrap();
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
    fn csp_volumes() {
        let g = gains(&Ini::parse(b"[AUDIO_VOLUME]\nENGINE_EXT = 3.0\nTRACTION_CONTROL_INT=0\nDOWN_SHIFT=1\nWIND=0.5\n"));
        assert_eq!((g.len(), g["engine_ext"], g["tractioncontrol_int"], g["wind"]), (3, 3.0, 0.0, 0.5));
    }

    #[test]
    fn what_a_wheel_runs_over() {
        let n = |w, k| SURFACES[surface_sound(w, k) as usize];
        // an AC1 track says itself, nothing too; the game's by type
        assert_eq!([n(Some("kerb"), 0), n(Some(""), 2), n(Some("bridge"), 0), n(None, 0), n(None, 2), n(None, 4)], ["kerb", "", "", "", "kerb", "sand"]);
        assert_eq!([1, 2, 4, 8, 16].map(Road::what), [1, 1, 0, 0, 2]);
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
