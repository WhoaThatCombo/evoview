//! The sound a CSP car's graphics script makes (carfx.rs): its FMOD events -
//! a T-180's turbines, fuel pumps, piston engine and jump jacks - out of the
//! car's own AC1 bank, played by the game's FMOD (fmodsys.rs).
//!
//! They play next to the car's other sound (ac1sound.rs), which has its bank.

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

/// The events a script made, in one car's FMOD system (carsound.rs).
pub struct ScriptVoices {
    /// per event of the script; None: the bank has no such event
    voices: Vec<Option<Voice>>,
    /// EVOVIEW_SCRIPT_SOLO=turbine: only that event heard (measuring one)
    solo: Option<Vec<bool>>,
}

impl ScriptVoices {
    /// `ids`: the car's events (ac1sound.rs); `events` as the script names
    /// them (/cars/<car>/<event>).
    pub fn new(fmod: &Fmod, ids: &HashMap<String, String>, events: &[String]) -> ScriptVoices {
        let short = |e: &String| e.rsplit('/').next().unwrap_or("").to_lowercase();
        let mut missing: Vec<String> = Vec::new();
        let voices: Vec<Option<Voice>> = events.iter().map(|e| {
            let v = ids.get(&short(e)).and_then(|id| Some(Voice { inst: fmod.create(id)?, oneshot: fmod.oneshot(id), starts: None, on: false }));
            if v.is_none() && !missing.contains(e) {
                missing.push(e.clone());
            }
            v
        }).collect();
        if !missing.is_empty() {
            println!("script sound: the car's bank has no {}", missing.join(", "));
        }
        println!("script sound: {} of {} event(s)", voices.iter().flatten().count(), events.len());
        let solo = crate::envc::var("EVOVIEW_SCRIPT_SOLO").ok().filter(|v| !v.is_empty())
            .map(|v| events.iter().map(|e| short(e) == v.to_lowercase()).collect());
        ScriptVoices { voices, solo }
    }

    pub fn stop(&self, fm: &Fmod) {
        self.voices.iter().flatten().for_each(|v| fm.stop(v.inst));
    }

    /// A frame: the script's sounds as they stand (its order of `events`) with
    /// `params` naming what they set; `car` the model's axes in the world;
    /// `vol` the player's volume.
    #[allow(clippy::too_many_arguments)]
    pub fn update(&mut self, fm: &Fmod, sounds: &[Sound], params: &[String], car: glam::Mat4, vel: [f32; 3], inside: bool, vol: f32) {
        for (n, (s, v)) in sounds.iter().zip(&mut self.voices).enumerate() {
            let Some(v) = v else { continue };
            let i = v.inst;
            for (p, x) in &s.params {
                if let Some(n) = params.get(*p) {
                    // (one the event lacks - the T-180s set a `damage` theirs has not - does nothing)
                    fm.pset(i, n, *x);
                }
            }
            let k = if self.solo.as_ref().is_some_and(|l| !l[n]) { 0.0 } else { vol };
            fm.pvol(i, k * s.volume * if inside { s.inside } else { s.outside });
            let dir = |d: [f32; 3], or: glam::Vec3| car.transform_vector3(d.into()).normalize_or(or).to_array();
            fm.p3d(i, car.transform_point3(s.pos.into()).to_array(), vel, dir(s.dir, glam::Vec3::Z), dir(s.up, glam::Vec3::Y));
            // joining late (the bank takes a second to load): what still
            // plays starts now, a bang that is over does not
            let fresh = v.starts != Some(s.starts) && s.starts > 0 && !(v.starts.is_none() && v.oneshot);
            if s.on && (fresh || !v.on) && !(v.oneshot && !fresh) {
                fm.start(i);
            } else if !s.on && v.on {
                fm.stop_fade(i);
            }
            (v.starts, v.on) = (Some(s.starts), s.on);
        }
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
    let mut snd = crate::ac1sound::Ac1Sound::new(game, dir, Some(&fx.events), Some(wav))?;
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
            snd.update_script(&fx.frame.sounds, &fx.params, car, st.v_world, inside, 1.0);
            snd.fmod.listener(car.transform_point3(ear.into()).to_array(), st.v_world, st.look, st.up);
            snd.fmod.update();
            t += dt;
        }
        let i = rc.script.as_ref().ok_or("the physics script stopped")?.push.inputs;
        println!("SCRIPTWAV {what} {:.2} {:.2} | rpm {:.0} throttle {:.2} burner {:.2} | glow {:.1?} | {} flame(s) | {:.0} us a frame", t - secs, t, i[10], i[8], i[12], fx.frame.glow, fx.frame.flames.len(), fx.cost_us());
    }
    snd.fmod.release();
    Ok(())
}
