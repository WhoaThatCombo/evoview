//! The sound a CSP car's graphics script makes (carfx.rs): its FMOD events -
//! a T-180's turbines, fuel pumps, piston engine and jump jacks - out of the
//! car's own AC1 bank, played by the game's FMOD (fmodsys.rs).
//!
//! AC1's banks are FMOD Studio 1.8's; the game's FMOD 2.3 reads them with the
//! game's two DSP plugins loaded. A car bank has no names: sfx/GUIDs.txt gives
//! each event's id. Its buses lead into AC1's common.bank: without that an
//! event's instance dies as it starts.
//!
//! An FMOD system of its own next to carsound.rs's: AC1's mixer stays apart
//! from the game's.

use crate::carfx::Sound;
use crate::fmodsys::{Fmod, Inst};
use std::collections::HashMap;
use std::path::Path;

struct Voice {
    inst: Inst,
    oneshot: bool,
    /// Sound::starts as last seen, and whether it was let play
    starts: Option<u32>,
    on: bool,
}

pub struct ScriptSound {
    pub fmod: Fmod,
    /// per event of the script; None: the bank has no such event
    voices: Vec<Option<Voice>>,
    pub muted: bool,
    pub volume: f32,
    /// EVOVIEW_SCRIPT_SOLO=turbine: only that event heard (measuring one)
    solo: Option<Vec<bool>>,
}

// SAFETY: made on a loader thread and handed over once, whole; FMOD Studio's
// objects may be used from any thread outside FMOD_STUDIO_INIT_SYNCHRONOUS_UPDATE,
// which only the offline WAV output sets.
unsafe impl Send for ScriptSound {}

/// Where the camera is.
pub struct Ear {
    pub pos: [f32; 3],
    pub fwd: [f32; 3],
    pub up: [f32; 3],
    /// in the car
    pub inside: bool,
}

/// GUIDs.txt: event path (after `event:`, lower case) -> {id}.
fn guids(text: &str) -> HashMap<String, String> {
    text.lines().filter_map(|l| {
        let (id, path) = l.trim().split_once(' ')?;
        Some((path.trim().strip_prefix("event:")?.to_lowercase(), id.to_string()))
    }).collect()
}

impl ScriptSound {
    /// `game`: the folder with the game's fmod.dll; `car`: the AC1 car's;
    /// `events` as the script names them. `wav`: into that file, unheard.
    pub fn new(game: &Path, car: &Path, events: &[String], wav: Option<&Path>) -> Result<ScriptSound, String> {
        let folder = car.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let sfx = car.join("sfx");
        let common = crate::ac1::install().ok_or("no AC1 install")?.join("content").join("sfx");
        let rd = |p: std::path::PathBuf| std::fs::read(&p).map_err(|e| format!("{}: {e}", p.display()));
        let ids = guids(&String::from_utf8_lossy(&rd(sfx.join("GUIDs.txt")).or_else(|_| rd(common.join("GUIDs.txt")))?));
        let mut fmod = Fmod::new_opts(game, wav)?;
        fmod.load_extra(&rd(common.join("common.bank"))?)?;
        fmod.load_extra(&rd(sfx.join(format!("{folder}.bank")))?)?;
        if wav.is_some() {
            fmod.load_samples();
        }
        let mut missing = Vec::new();
        let voices: Vec<Option<Voice>> = events.iter().map(|e| {
            let key = e.trim_start_matches("event:").to_lowercase();
            let key = if key.starts_with('/') { key } else { format!("/{key}") };
            let v = ids.get(&key).and_then(|id| {
                let inst = fmod.create(id)?;
                let oneshot = fmod.oneshot(id);
                Some(Voice { inst, oneshot, starts: None, on: false })
            });
            if v.is_none() {
                missing.push(key);
            }
            v
        }).collect();
        if !missing.is_empty() {
            missing.dedup();
            println!("script sound: {folder}'s bank has no {}", missing.join(", "));
        }
        println!("script sound: {} of {} event(s) of {folder} from its own bank", voices.iter().flatten().count(), events.len());
        let solo = crate::envc::var("EVOVIEW_SCRIPT_SOLO").ok().filter(|v| !v.is_empty())
            .map(|v| events.iter().map(|e| e.rsplit('/').next().is_some_and(|n| n.eq_ignore_ascii_case(&v))).collect());
        Ok(ScriptSound { fmod, voices, muted: false, volume: 1.0, solo })
    }

    /// A frame: the script's sounds as they stand (its order of `events`) with
    /// `params` naming what they set; `car` the model's axes in the world.
    pub fn update(&mut self, sounds: &[Sound], params: &[String], car: glam::Mat4, vel: [f32; 3], ear: &Ear) {
        let k = if self.muted { 0.0 } else { self.volume };
        for (n, (s, v)) in sounds.iter().zip(&mut self.voices).enumerate() {
            let Some(v) = v else { continue };
            let i = v.inst;
            let k = if self.solo.as_ref().is_some_and(|l| !l[n]) { 0.0 } else { k };
            for (p, x) in &s.params {
                if let Some(n) = params.get(*p) {
                    // (one the event lacks - the T-180s set a `damage` theirs has not - does nothing)
                    self.fmod.pset(i, n, *x);
                }
            }
            self.fmod.pvol(i, k * s.volume * if ear.inside { s.inside } else { s.outside });
            let dir = |d: [f32; 3], or: glam::Vec3| car.transform_vector3(d.into()).normalize_or(or).to_array();
            self.fmod.p3d(i, car.transform_point3(s.pos.into()).to_array(), vel, dir(s.dir, glam::Vec3::Z), dir(s.up, glam::Vec3::Y));
            // joining late (the bank takes a second to load): what still
            // plays starts now, a bang that is over does not
            let fresh = v.starts != Some(s.starts) && s.starts > 0 && !(v.starts.is_none() && v.oneshot);
            if s.on && (fresh || !v.on) && !(v.oneshot && !fresh) {
                self.fmod.start(i);
            } else if !s.on && v.on {
                self.fmod.stop_fade(i);
            }
            (v.starts, v.on) = (Some(s.starts), s.on);
        }
        self.fmod.listener(ear.pos, vel, ear.fwd, ear.up);
        self.fmod.update();
    }
}

/// EVOVIEW_RIG_PAD=1 EVOVIEW_RIG_SCRIPT=1 EVOVIEW_SCRIPT_WAV=out.wav: a
/// scripted car on the pad with its sound into a WAV, 6 m behind it (or
/// EVOVIEW_SCRIPT_EAR=in: at the driver): idle, half and full throttle, the
/// afterburner, off it, a jump. Prints when each part starts.
pub fn wav_test(rc: &mut crate::rigcar::RigCar, game: &Path, dir: &Path, wav: &Path) -> Result<(), String> {
    use crate::carscript::Keys;
    use crate::trackdrive::Controls;
    let folder = dir.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let src = crate::carfx::Source::read(dir, &folder, 0.0).ok_or("no graphics script")?;
    let mut fx = crate::carfx::CarFx::new(&src)?;
    let mut snd = ScriptSound::new(game, dir, &fx.events, Some(wav))?;
    let inside = crate::envc::var("EVOVIEW_SCRIPT_EAR").is_ok_and(|v| v == "in");
    let dt = snd.fmod.block_seconds();
    let ground = &crate::rigcar::flat_pad();
    rc.auto_box = true;
    rc.place(glam::Vec3::new(0.0, 0.0, -1500.0), 0.0);
    let base = Controls { analog: true, ..Default::default() };
    let (mut acc, mut t) = (0.0, 0.0f32);
    let jump = Keys { jacks: true, ..Default::default() };
    let burn = Keys { burner: true, ..Default::default() };
    for (what, secs, c) in [("idle", 3.0, base), ("half", 4.0, Controls { throttle: 0.5, ..base }), ("full", 4.0, Controls { throttle: 1.0, ..base }),
        ("burner", 4.0, Controls { throttle: 1.0, script: burn, ..base }), ("lift", 3.0, base), ("charge", 1.0, Controls { script: jump, ..base }), ("jump", 2.0, base)] {
        let end = t + secs;
        while t < end {
            rc.step(&c, dt, ground, &mut acc);
            let inputs = rc.script.as_ref().ok_or("the physics script stopped")?.push.inputs;
            let st = rc.csp_state(rc.script.as_ref().unwrap().offset(), rc.script.as_ref().unwrap().steers(), None);
            fx.step(&st, &inputs, &rc.script_keys, false, dt)?;
            let car = glam::Mat4::from_cols(glam::Vec3::from(st.side).extend(0.0), glam::Vec3::from(st.up).extend(0.0), glam::Vec3::from(st.look).extend(0.0), glam::Vec3::from(st.pos).extend(1.0));
            let ear = if inside { [0.0, 0.8, 0.0] } else { [0.0, 1.6, -6.0] };
            let ear = Ear { pos: car.transform_point3(ear.into()).to_array(), fwd: st.look, up: st.up, inside };
            snd.update(&fx.frame.sounds, &fx.params, car, st.v_world, &ear);
            t += dt;
        }
        let i = rc.script.as_ref().ok_or("the physics script stopped")?.push.inputs;
        println!("SCRIPTWAV {what} {:.2} {:.2} | rpm {:.0} throttle {:.2} burner {:.2} | glow {:.1?} | {} flame(s) | {:.0} us a frame", t - secs, t, i[10], i[8], i[12], fx.frame.glow, fx.frame.flames.len(), fx.cost_us());
    }
    snd.fmod.release();
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn event_ids() {
        let g = super::guids("{d5655177-f8ad-45c3-a7ba-a6c9f861eab4} event:/cars/X/turbine\r\n{08f6ba78-f576-4f9f-a232-47657d5fec19} bus:/\r\n\r\n");
        assert_eq!(g.len(), 1);
        assert_eq!(g["/cars/x/turbine"], "{d5655177-f8ad-45c3-a7ba-a6c9f861eab4}");
    }
}
