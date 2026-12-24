//! The driven car's sound on a track (`--drive-car`): the game's own FMOD
//! events, fed the game's own inputs from the drive model (trackdrive.rs).
//!
//! Replays use it too (render.rs `rep_snd`, `replay_feed`): the watched
//! car as the player, the others as AI voices.
//!
//! ⚠ What made the old replay engine (audio.rs, gone) sound wrong: it fed the engine
//! event only `speed` and `gear`, after a probe that guessed the name "rpm"
//! concluded there was no engine-speed input. There is - it is `rpms` - and
//! the event also takes throttle_position, torque, limiter, boost, gear_up /
//! gear_dn, ignition and more (`--fmodprobe-all` lists every event's real
//! parameters). The car bank's events also lean on the shared banks (turbo,
//! transmission, gearbox, backfire ...), so those are loaded too.
//!
//! Events used, all 3D at the car with the camera as listener:
//!   evo_cars/<model>/engine_ext / engine_int  (outside / onboard mix)
//!   wheel/wheel_ext / wheel_int               (rolling, slip, surface)
//!   parts/brakes/brakes_street                (brake noise)
//!   environment/wind                          (wind at speed)
//!   environment/track_ambience                (2D bed)

use std::path::Path;

use crate::fmodsys::{Fmod, Inst};

/// Shared banks the car's events can reference, in load order. free_roam
/// (100 MB) comes only where a zone wants it (want_free_roam); gui is left out.
const SHARED: &[&str] = &["wheel", "wheel_hub", "turbo", "transmission", "gearbox", "brakes", "backfire",
                          "bodywork", "damage", "environment", "horn", "indicators", "effect_chain"];

/// The events of free_roam.bank.
const FREE_ROAM: &str = "event:/free_roam/";

/// free_roam.bank on its way in.
#[derive(Default)]
struct FreeRoam {
    pkg: Option<std::path::PathBuf>,
    asked: bool,
    read: Option<std::thread::JoinHandle<Option<Vec<u8>>>>,
    bank: Option<crate::fmodsys::Bank>,
    /// ms the handing over took
    took: f32,
}

/// One frame of input, in the game's units.
#[derive(Clone, Copy, Debug, Default)]
pub struct Feed {
    pub rpm: f32,
    pub throttle: f32,
    pub brake: f32,
    /// -1 reverse, 0 neutral, 1.. gears
    pub gear: i32,
    pub speed_kmh: f32,
    pub torque: f32,
    pub boost: f32,
    pub limiter: bool,
    /// tyre slip angle (rad, largest axle) and longitudinal use (0..2)
    pub slip: f32,
    pub spin: f32,
    /// 1 asphalt .. lower off the road
    pub grip: f32,
    pub load: f32,
    pub wheel_radius: f32,
    pub tc_active: bool,
    pub abs_active: bool,
    /// world placement of the car and the listener (right-handed)
    pub car_pos: [f32; 3],
    pub car_vel: [f32; 3],
    pub car_fwd: [f32; 3],
    pub car_up: [f32; 3],
    pub cam_pos: [f32; 3],
    pub cam_fwd: [f32; 3],
    pub cam_up: [f32; 3],
    pub onboard: bool,
    /// engine load, % of the torque curve's peak (negative on the overrun)
    pub load_pct: f32,
    pub horn: bool,
    /// the engine as the game's sound reads it (the rigid-body car; None:
    /// the inputs above stand in)
    pub eng: Option<EngSnd>,
    /// each wheel as the game's wheel and brake sounds read it (the
    /// rigid-body car; None: one wheel sound from the inputs above)
    pub wheels: Option<[WheelSnd; 4]>,
}

/// What the game's car sound reads of the engine each frame (20260907
/// VehicleSystem fill FUN_142223700 into the car-audio state, read by
/// CarAudio FUN_141b9f290 / FUN_141b9fb30; 20261209 FUN_141d782a0).
#[derive(Clone, Copy, Debug, Default)]
pub struct EngSnd {
    /// the engine's own gas after its lag, the limiter's cut and the
    /// aids (engine+0x37c, state+0x754)
    pub gas: f32,
    pub running: bool,
    /// EngineData limiter (rpm), f61 limiter_type == hysteretic, f62
    /// hysteresis_RPM, f7 limiterCycles, f63 audio_throttle_limiter_tau_ms
    pub limiter_rpm: f32,
    pub hysteretic: bool,
    pub hyst_rpm: f32,
    pub cycles: u32,
    pub tau_ms: f32,
    /// the turbos' boost summed (bar), EngineData f34 max_turbo_boost and
    /// f12 bovThreshold
    pub boost: f32,
    pub max_boost: f32,
    pub bov_threshold: f32,
    /// the traction control / launch control cutting
    pub tc: bool,
    pub lc: bool,
    /// half the sum of the four suspensions' travel speeds, m/s (state
    /// +0x74c: 0.5 x the sum of |hub velocity - body velocity| along up)
    pub susp_speed: f32,
    /// the driveline twist's torque on the engine side, N m (state +0x290
    /// = car +0x1928 = drivetrain +0x1250, 20260907 FUN_1422dff90), and the
    /// gearbox output shaft's speed, rad/s (state +0x724, |FUN_1422e1cf0|:
    /// drivetrain shaft 1, which turns at the driven wheels' mean spin)
    pub drive_torque: f32,
    pub shaft_speed: f32,
    /// the start flags (state +0x2c0, filled by FUN_142223700's lambdas):
    /// bit 0 the starter cranking (engine +0x380), bit 1 the engine live
    /// (ignition on and rpm over EngineData minimum), bit 2 the ignition on
    /// (engine +0x468; 20261209 +0x46c)
    pub cranking: bool,
    pub live: bool,
    pub ign_on: bool,
    /// a gear that would not go in, still asked for (AC1's gear_grind)
    pub grind: bool,
}

/// One contact as the game's car sound takes it (20260907 FUN_141b9cd10,
/// fed per physics contact through AudioManager FUN_141b87c40 from
/// VehicleSystem's collision event): the collider group bit (1 a floor
/// box, 2 the track, 4 / 8 another car, 0x10 an object - FUN_141b9bdf0),
/// whether it was the body's own collider (false: a floor contact, which
/// only sets the bottoming), the point and normal (world, right-handed)
/// and the closing speed along the normal, km/h.
#[derive(Clone, Copy, Debug, Default)]
pub struct Contact {
    pub group: u32,
    pub body: bool,
    pub at: [f32; 3],
    pub n: [f32; 3],
    pub kmh: f32,
}

/// The game's ignition / starter inputs (20261209 FUN_141d730b0, 20260907
/// thunk_FUN_141b9ba50 - the same; the 0.1 s is DAT_143481004), run once a
/// frame from the engine update (D FUN_141d785e0 / S FUN_141b9f5b0) on the
/// start flags (EngSnd cranking / live / ign_on). `prev` is last frame's
/// flags (CarAudio +0x190 D / +0x180 S, stored at the end of the engine
/// update), `last_ign` the ignition sent last (+0x191), the timers +0x194
/// / +0x198. The constructor zeroes them all.
///   starter:  2 live; else 1 while cranking, 3 for 0.1 s after the engine
///             died or the starter let go, then 0
///   ignition: 0 off; 1 for 0.1 s after it goes on, then 2
#[derive(Clone, Copy, Debug, Default)]
pub struct IgnState {
    prev: u8,
    last_ign: u8,
    st_t: f32,
    ig_t: f32,
}

impl IgnState {
    /// (ignition, starter) for this frame's flags (bit 0 cranking, 1 live,
    /// 2 ignition on).
    pub fn step(&mut self, flags: u8, dt: f32) -> (u8, u8) {
        const T: f32 = 0.1;
        let live = flags & 2 != 0;
        let ign = flags & 4 != 0;
        let mut st = if live { 2 } else { 3 };
        if !live {
            if flags & 1 != 0 {
                st = 1;
                self.st_t = 0.0;
            }
            if self.prev & 2 != 0 {
                st = 3;
                self.st_t = 0.0;
            }
            if self.st_t < T {
                self.st_t += dt;
            } else {
                st = 0;
            }
        }
        let mut ig = if ign { 2 } else { 0 };
        if self.last_ign == 1 {
            if self.ig_t < T {
                ig = 1;
            }
            self.ig_t += dt;
        }
        if ign && self.prev & 4 == 0 {
            ig = 1;
            self.ig_t = 0.0;
        }
        self.last_ign = ig;
        self.prev = flags;
        (ig, st)
    }
}

/// One slot of the game's hit pool (CarAudio +0x138 S / +0x148 D: six
/// event:/damage/hit instances, made in the AudioManager's car setup,
/// 20260907 around FUN_141b87c40's caller): the type (0 free, 2 track,
/// 3 car, 4 object), scraping, its age, the closing speed it started
/// with and the contact point in the car's frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HitSlot {
    pub ty: u8,
    pub scraping: bool,
    pub timer: f32,
    pub value: f32,
    pub local: [f32; 3],
}

/// The game's hits, scrapes and bottoming (20260907 FUN_141b9cd10 the
/// trigger, FUN_141b9fd10 the inputs, FUN_141b9e3f0 the per-frame loop;
/// 20261209 the same in FUN_141d78f80).
#[derive(Clone, Copy, Debug, Default)]
pub struct Hits {
    pub slots: [HitSlot; 6],
    /// the last hit's point (x, 0, z in the car's frame, +0x2c0) and the
    /// 0.3 s cooldown (+0x2dc)
    last: [f32; 3],
    cool: f32,
    /// the bottoming timers, front and rear (+0x24c / +0x250)
    pub bottom: [f32; 2],
}

impl Hits {
    /// One contact (FUN_141b9cd10): `local` the point in the car's frame
    /// (x side, y up, z forward), `n` the normal and `vel` the car's
    /// velocity (world). Returns the slot to (re)start, if any.
    pub fn contact(&mut self, c: &Contact, local: [f32; 3], vel: [f32; 3]) -> Option<usize> {
        let ty: u8 = match c.group {
            1 => 1,
            2 => 2,
            4 | 8 => 3,
            0x10 => 4,
            _ => 0,
        };
        // a floor (or a wheel's) contact: the bottoming, front when the
        // point is ahead of the car's origin; a track one is dropped
        if !c.body && (ty == 1 || ty == 2) {
            if ty == 1 {
                self.bottom[if local[2] >= 0.0 { 0 } else { 1 }] = 1.0;
            }
            return None;
        }
        if ty == 1 {
            return None;
        }
        let p = [local[0], 0.0, local[2]];
        let v = (vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]).sqrt();
        let cosa = (vel[0] * c.n[0] + vel[1] * c.n[1] + vel[2] * c.n[2]) / v;
        let ang = (cosa.acos() * 57.29578).abs();
        let scraping = ang > 75.0 && ang < 120.0 && c.kmh.abs() < 20.0 && ty == 2;
        if scraping {
            // a scrape already playing goes on
            if let Some(s) = self.slots.iter_mut().find(|s| s.scraping) {
                s.timer = 0.0;
                return None;
            }
        } else {
            if !(c.kmh >= 0.1) {
                return None;
            }
            let d = ((p[0] - self.last[0]).powi(2) + (p[2] - self.last[2]).powi(2)).sqrt();
            if !(d >= 0.5 || self.cool <= 0.0) {
                return None;
            }
        }
        self.last = p;
        self.cool = 0.3;
        let set = |s: &mut HitSlot| *s = HitSlot { ty, scraping, timer: 0.0, value: c.kmh, local };
        // a young slot near this point with a like speed takes it; the
        // oldest past 1 s (or a longer-running softer one) is the fallback
        let mut cand = None;
        let mut best = 0.0f32;
        for k in 0..6 {
            let s = self.slots[k];
            if s.ty == 0 {
                continue;
            }
            let dv = s.value - c.kmh;
            if s.timer < 0.2 && dv.abs() < 20.0 {
                let d = ((s.local[0] - p[0]).powi(2) + (s.local[2] - p[2]).powi(2)).sqrt();
                if d < 0.5 {
                    set(&mut self.slots[k]);
                    return Some(k);
                }
            }
            if s.timer > 1.0 || (best < s.timer && dv < 0.0) {
                best = s.timer;
                cand = Some(k);
            }
        }
        let k = self.slots.iter().position(|s| s.ty == 0).or(cand)?;
        set(&mut self.slots[k]);
        Some(k)
    }

    /// The frame's ageing (FUN_141b9e3f0): each slot's timer, freed past
    /// 0.2 s (a hit) / 0.3 s (a scrape) or when its event has stopped
    /// (`playing`); the cooldown; the bottoming timers at 15 /s
    /// (FUN_141ba0ca0). Returns the slots freed this frame.
    pub fn step(&mut self, dt: f32, playing: impl Fn(usize) -> bool) -> Vec<usize> {
        let mut freed = Vec::new();
        for k in 0..6 {
            let s = &mut self.slots[k];
            if s.ty == 0 {
                continue;
            }
            s.timer += dt;
            let lim = if s.scraping { 0.3 } else { 0.2 };
            if s.timer > lim || !playing(k) {
                *s = HitSlot::default();
                freed.push(k);
            }
        }
        self.cool -= dt;
        for b in self.bottom.iter_mut() {
            *b = (*b - 15.0 * dt).max(0.0);
        }
        freed
    }
}

/// One wheel as the game's wheel / brake sounds read it (20260907
/// FUN_141ba0810, 20261209 FUN_141d7a410).
#[derive(Clone, Copy, Debug, Default)]
pub struct WheelSnd {
    /// spin rad/s, slip ratio, the tyre's normalised slip, load (N; 0 in
    /// the air), the surface's SurfaceDefinitionData surface_type, and the
    /// wheel centre (world, right-handed)
    pub omega: f32,
    pub sr: f32,
    pub nd: f32,
    pub fz: f32,
    pub kind: u32,
    pub pos: [f32; 3],
    /// the brake disc's temperature, C (the brake event's disc_temp: its
    /// hot-disc layer only sounds with it)
    pub disc_t: f32,
    /// the surface's dirtAdditiveK (SurfaceDefinitionData f7) and the
    /// tread's speed |radius x spin|, m/s: the inputs of the tyre's dirt
    /// step (`WheelDirt`)
    pub dirt_k: f32,
    /// what AC1 plays on the surface (ac1sound.rs SURFACES)
    pub snd: u8,
    pub tread: f32,
}

/// The tyre's dirt (20260907 tyre+0x3f8, stepped by FUN_1423740c0 from the
/// tyre step FUN_14236b1e0; 20261209 tyre+0x448, 0x142625cf0, the same
/// code), which the car-state fill copies per wheel to state+0x3a4[i]
/// (FUN_142223700: car+0x2020 + i x 0x1248, the tyres at car+0x1c28) and
/// the wheel event reads as wheel_dirt (FUN_141ba0810 -> CarAudio +0x430).
/// Each tyre step, with k the surface's dirtAdditiveK and v = |tyre+0x420
/// (effective radius) x tyre+0x388 (spin)|: under 5 the dirt grows by
/// k v 0.01 dt; on a surface with k <= 0 it falls by v 0.009 dt, down to
/// 0. The rates are the tyre ctor's constants (S FUN_14220d2e0 +0xa98 /
/// +0xaa0, D FUN_14244e390 +0xaf0 / +0xaf8); the tyre starts clean and is
/// cleaned by a reset or a compound change. The same step scales the
/// tyre's grip by max(0.98, 1 - 0.05 dirt) (physics, not ported here).
#[derive(Clone, Copy, Debug, Default)]
pub struct WheelDirt(pub [f64; 4]);

impl WheelDirt {
    pub fn step(&mut self, w: &[WheelSnd; 4], dt: f32) {
        for (d, w) in self.0.iter_mut().zip(w) {
            let (k, v, dt) = (w.dirt_k as f64, w.tread.abs() as f64, dt as f64);
            if *d < 5.0 {
                *d += k * v * 0.009999999776482582 * dt;
            }
            if k <= 0.0 && *d > 0.0 {
                *d = (*d - v * 0.008999999612569809 * dt).max(0.0);
            }
        }
    }
}

/// EVOVIEW_SND_DIRT=0: wheel_dirt left unset (the event's default 0), as
/// before
fn dirt_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| snd_on("EVOVIEW_SND_DIRT"))
}

/// An EVOVIEW_SND_<x> switch: on unless set to 0 (0 = the old behaviour).
fn snd_on(name: &str) -> bool {
    crate::envc::var(name).map_or(true, |v| v != "0")
}

/// EVOVIEW_SND_START=0: ignition fixed at 1 (EVOVIEW_SND_IGN), no starter,
/// no gear gate - the old inputs
fn start_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| snd_on("EVOVIEW_SND_START"))
}

/// EVOVIEW_SND_DRIVELINE=0: torque = the engine's load %, drivetrain_speed
/// = km/h - the old inputs
fn driveline_on() -> bool {
    static V: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *V.get_or_init(|| snd_on("EVOVIEW_SND_DRIVELINE"))
}

/// rpm to rad/s as the game rounds it (0x3dd67750)
const RPM_W: f32 = 0.10471967;

/// The game's audio throttle and limiter flag (20260907 FUN_141b9fb30,
/// CarAudio +0x318 / +0x388): the engine's gas, but at the limiter the
/// throttle follows the rev needle - 1 while it climbs, 0 while it falls -
/// inside a 300 rpm window under the limit, then smoothed with
/// audio_throttle_limiter_tau_ms. The limiter flag latches at the limit
/// and lets go after 1 / limiterCycles s (timed) or once the revs are
/// hysteresis_RPM under it (hysteretic). (FUN_141b9c7b0 / FUN_141b9bec0
/// load the defaults: 0.02 s, 300 rpm.)
#[derive(Clone, Copy, Debug, Default)]
pub struct AudioThrottle {
    pub out: f32,
    lim: bool,
    latch: bool,
    /// +0x38a: came up from under the window, no forced 1 until it falls
    below: bool,
    timer: f32,
    last_w: f32,
}

impl AudioThrottle {
    /// (throttle, limiter) for this frame.
    pub fn step(&mut self, rpm: f32, gas: f32, e: &EngSnd, dt: f32) -> (f32, bool) {
        let w = rpm * RPM_W;
        let lim_w = e.limiter_rpm * RPM_W;
        let mut target = gas;
        let latched = if w >= lim_w {
            self.lim = true;
            self.latch = true;
            true
        } else {
            self.latch
        };
        let timed = !e.hysteretic;
        if self.lim && timed {
            self.timer += dt;
        }
        if timed {
            let hold = if e.cycles == 0 { 0.02 } else { 1.0 / e.cycles as f32 };
            if self.timer >= hold {
                self.timer = 0.0;
                self.lim = false;
            }
        } else {
            let hyst = if e.hyst_rpm > 0.0 { e.hyst_rpm } else { 300.0 };
            if w < lim_w - hyst * RPM_W {
                self.lim = false;
            }
        }
        if w >= lim_w - 300.0 * RPM_W {
            if latched {
                if w - self.last_w <= 0.0 {
                    self.below = false;
                    target = 0.0;
                } else if !self.below {
                    target = 1.0;
                }
            }
        } else {
            self.latch = false;
            self.below = true;
        }
        let tau = e.tau_ms.max(0.0) / 1000.0;
        self.out = if dt + tau > 0.0 { self.out + dt / (dt + tau) * (target - self.out) } else { target };
        self.last_w = w;
        (self.out, self.lim)
    }
}

/// The game's gear-change pulse (20260907 FUN_141b9e3f0, CarAudio
/// +0x2e8): when the gear index changes and no pulse runs, gear_up or
/// gear_dn is 1 for 0.1 s - any change, into and out of neutral too.
#[derive(Clone, Copy, Debug, Default)]
pub struct GearPulse {
    last: Option<i32>,
    t: f32,
    up: bool,
}

impl GearPulse {
    pub fn step(&mut self, gear: i32, dt: f32) -> (bool, bool) {
        self.step_gated(gear, dt, true)
    }

    /// `open` false: no pulse starts this frame (20261209 FUN_141d78f80
    /// starts one only once the ignition and the starter both read 2), the
    /// gear still noted.
    pub fn step_gated(&mut self, gear: i32, dt: f32, open: bool) -> (bool, bool) {
        if self.last.is_none() {
            self.t = -1.0;
        }
        if let Some(l) = self.last {
            if open && gear != l && self.t < 0.0 {
                self.t = 0.1;
                self.up = l < gear;
            }
        }
        self.last = Some(gear);
        let r = (self.t > 0.0 && self.up, self.t > 0.0 && !self.up);
        self.t -= dt;
        r
    }
}

/// The engine event's inputs this frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EngVals {
    pub rpms: f32,
    pub throttle: f32,
    pub gear: f32,
    pub up: bool,
    pub dn: bool,
    pub limiter: bool,
    pub boost: f32,
    pub bov: bool,
    pub tc: bool,
    pub lc: bool,
    pub speed: f32,
    pub brake: f32,
    /// (ignition, starter) as the game sends them (IgnState); None: the
    /// old fixed ignition (EVOVIEW_SND_START=0, or no engine state)
    pub start: Option<(u8, u8)>,
}

/// One engine's sound state: the game's audio throttle and gear pulse,
/// and the old gear pulse (EVOVIEW_SND_ENGINE=0).
#[derive(Clone, Copy, Debug)]
pub struct EngState {
    pub at: AudioThrottle,
    pub pulse: GearPulse,
    pub ign: IgnState,
    old_last: i32,
    old_t: f32,
    old_up: bool,
}

impl Default for EngState {
    fn default() -> Self {
        EngState { at: AudioThrottle::default(), pulse: GearPulse::default(), ign: IgnState::default(), old_last: 1, old_t: 9.0, old_up: true }
    }
}

/// The engine's inputs as the game sets them (EngineEnum order, 20260907
/// FUN_141b9f290 / 20261209 FUN_141d782a0):
///   rpms              the engine's rpm, at least 500 while it runs
///   throttle_position the audio throttle (AudioThrottle), 0 when off
///   gear              the gear index: 0 reverse, 1 neutral, 2 first ...
///                     (the 20261209 build sends 0 until the engine runs)
///   gear_up / gear_dn the 0.1 s pulse (GearPulse)
///   limiter           the audio limiter flag (AudioThrottle)
///   boost             the turbos' boost over max_turbo_boost
///   bov               (1 - gas) x boost over bovThreshold (FUN_14237cf20)
///   traction_control / launch_control  the aid cutting
///   speed             km/h; brake_position the brake
/// `game` false (EVOVIEW_SND_ENGINE=0): the old inputs - the pedal, the
/// gear number, a 0.18 s pulse not into or out of neutral, the boost in
/// bar, the bov when the pedal is up with 0.3 bar.
pub fn engine_vals(f: &Feed, st: &mut EngState, dt: f32, game: bool) -> EngVals {
    if f.gear != st.old_last {
        if st.old_last != 0 && f.gear > 0 {
            st.old_up = f.gear > st.old_last;
            st.old_t = 0.0;
        }
        st.old_last = f.gear;
    }
    st.old_t += dt;
    let speed = f.speed_kmh.abs();
    if !game {
        let sh = st.old_t < 0.18;
        return EngVals {
            rpms: f.rpm,
            throttle: f.throttle,
            gear: f.gear.max(0) as f32,
            up: sh && st.old_up,
            dn: sh && !st.old_up,
            limiter: f.limiter,
            boost: f.boost.clamp(0.0, 3.0),
            bov: f.throttle < 0.1 && f.boost > 0.3,
            tc: f.tc_active,
            lc: false,
            speed,
            brake: f.brake,
            start: None,
        };
    }
    // the ignition and starter (IgnState); the 20261209 build sends gear 0
    // and starts no gear pulse until both read 2 (FUN_141d782a0 /
    // FUN_141d78f80: CarAudio +0x1ffc, the other way through, is only ever
    // cleared). EVOVIEW_SND_START=0: the old fixed ignition, no gate.
    let start = f.eng.filter(|_| start_on()).map(|e| {
        let flags = e.cranking as u8 | (e.live as u8) << 1 | (e.ign_on as u8) << 2;
        st.ign.step(flags, dt)
    });
    let open = start.map_or(true, |s| s == (2, 2));
    let (up, dn) = st.pulse.step_gated(f.gear + 1, dt, open);
    let gear = if open { (f.gear + 1).max(0) as f32 } else { 0.0 };
    match f.eng {
        Some(e) => {
            let (thr, lim) = st.at.step(f.rpm, e.gas, &e, dt);
            EngVals {
                rpms: if e.running { f.rpm.max(500.0) } else { f.rpm.max(0.0) },
                throttle: if e.running { thr } else { 0.0 },
                gear,
                up,
                dn,
                limiter: lim,
                boost: if e.max_boost > 0.0 { (e.boost / e.max_boost).max(0.0) } else { 0.0 },
                // (the 1e-3 floor: the rig's gas lag stalls a few 1e-7 under
                // 1 in f32, which with bovThreshold 0 - all three audit
                // cars - held the valve open at full throttle)
                bov: (1.0 - e.gas) * e.boost > e.bov_threshold.max(1e-3),
                tc: e.tc,
                lc: e.lc,
                speed,
                brake: f.brake,
                start,
            }
        }
        // (no engine state: a replay's recorded car, the simple model)
        None => EngVals {
            rpms: f.rpm,
            throttle: f.throttle,
            gear,
            up,
            dn,
            limiter: f.limiter,
            boost: f.boost.clamp(0.0, 3.0),
            bov: f.throttle < 0.1 && f.boost > 0.3,
            tc: f.tc_active,
            lc: false,
            speed,
            brake: f.brake,
            start: None,
        },
    }
}

/// One wheel's inputs as the game sets them (20260907 FUN_141ba0810):
/// (wheel_angular_speed |rad/s|, slip_ratio |sr| to 1, nd_slip to 10 -
/// 0 below 1 m/s and 8 rad/s -, tyre_load = its share of the four loads,
/// surface_type).
pub fn wheel_vals(w: &[WheelSnd; 4], i: usize, speed_kmh: f32) -> (f32, f32, f32, f32, f32) {
    let c = &w[i];
    let total: f32 = w.iter().map(|w| w.fz.max(0.0)).sum();
    let nd = if speed_kmh.abs() / 3.6 > 1.0 || c.omega.abs() > 8.0 { c.nd.clamp(0.0, 10.0) } else { 0.0 };
    (c.omega.abs(), c.sr.abs().clamp(0.0, 1.0), nd, (c.fz.max(0.0) / total.max(0.01)).clamp(0.0, 1.0), c.kind as f32)
}

/// The VCAs the game's AudioManager sets from the audio settings
/// (20260907 FUN_141b82410: volume type -> VCA; AudioVolumeType 0 main
/// and 8 opponent are kept by the manager, not VCAs).
pub const GAME_VCAS: [&str; 13] = ["vca:/vca_main", "vca:/vca_engineEXT", "vca:/vca_engineINT", "vca:/vca_wheel", "vca:/vca_wind",
    "vca:/vca_parts", "vca:/vca_damage", "vca:/vca_comms", "vca:/vca_environment", "vca:/vca_gui", "vca:/vca_music",
    "vca:/vca_bodywork", "vca:/vca_traffic"];

/// The player's in-game volumes (Saved Games/ACE/audio.audiosettings,
/// AudioSettingsData f2 VolumesData), read-only: (VCA, volume) for the
/// VCAs, and the opponent volume. None without the file.
pub fn game_volumes(d: &[u8]) -> Option<(Vec<(&'static str, f32)>, f32)> {
    // f2 VolumesData
    let mut vols: Option<&[u8]> = None;
    walk_pb(d, |f, wt, v| if f == 2 && wt == 2 { vols = Some(v) });
    let v = vols?;
    let mut x = [0.0f32; 17];
    walk_pb(v, |f, wt, b| if wt == 5 && (f as usize) < x.len() && b.len() == 4 {
        x[f as usize] = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    });
    // VolumesData field -> VCA (FUN_141b82410's volume types)
    let map: [(usize, &'static str); 10] = [(2, "vca:/vca_engineEXT"), (3, "vca:/vca_engineINT"), (4, "vca:/vca_wheel"),
        (5, "vca:/vca_wind"), (6, "vca:/vca_parts"), (9, "vca:/vca_environment"), (10, "vca:/vca_gui"),
        (11, "vca:/vca_music"), (13, "vca:/vca_bodywork"), (14, "vca:/vca_damage")];
    let mut out: Vec<(&'static str, f32)> = map.iter().map(|&(k, n)| (n, x[k].clamp(0.0, 2.0))).collect();
    out.push(("vca:/vca_traffic", x[16].clamp(0.0, 2.0)));
    Some((out, x[12].clamp(0.0, 2.0)))
}

/// A protobuf message's top-level fields: (field, wire type, payload)
/// (varints as their bytes).
fn walk_pb<'a>(d: &'a [u8], mut f: impl FnMut(u32, u8, &'a [u8])) {
    let var = |d: &[u8], i: &mut usize| -> Option<u64> {
        let mut v = 0u64;
        for sh in (0..64).step_by(7) {
            let b = *d.get(*i)?;
            *i += 1;
            v |= ((b & 0x7f) as u64) << sh;
            if b < 0x80 {
                return Some(v);
            }
        }
        None
    };
    let mut i = 0;
    while i < d.len() {
        let Some(k) = var(d, &mut i) else { return };
        let (field, wt) = ((k >> 3) as u32, (k & 7) as u8);
        let st = i;
        let end = match wt {
            0 => { if var(d, &mut i).is_none() { return } i }
            1 => i + 8,
            2 => { let Some(n) = var(d, &mut i) else { return }; let s2 = i; i = s2 + n as usize; f(field, wt, d.get(s2..i).unwrap_or(&[])); continue }
            5 => i + 4,
            _ => return,
        };
        if end > d.len() {
            return;
        }
        f(field, wt, &d[st..end]);
        i = end;
    }
}

/// The game's backfire state machine (the CarExhaustBackFireData runtime
/// object, ctor 20260907 0x141b90d00; 20261209 FUN_141d63d00 and on, the
/// same code), which decides the backfire event's "backfire_type" (its +0x60,
/// read into CarAudio +0x228 by FUN_140c99b10). The driver FUN_141b91cb0:
/// gear change (+0x58) = gear index - last (+0x54), the current state's
/// update, then the timer FUN_141b92280. States (FUN_141b915c0): 0 onResting
/// FUN_141b92090, 1 onGas FUN_141b91f50, 2 onCoast FUN_141b91e20, 3
/// onWaiting FUN_141b92220, 4 onTimeBlip FUN_141b92140. A launch
/// (str__BackFireLog_launch_KO_141b916b0): type 1..5 rolls rand() / 32767 x
/// 100 against audio_backfire_type_N_probability, a miss resets (KO,
/// FUN_141b916a0) and launches 0; either way back to onResting. The inputs
/// (VehicleSystem fill FUN_142223700): rpm (state +0x288, max(rpm, 0)), the
/// gas pedal (+0x2ac = car +0x3d4), the gear index (+700) and a flag that
/// holds the rpm rate (+0x294 = car +0xb78 vtable +0x10, the Engine's
/// FUN_14237c7d0: engine+0x430 == 1, the rev limiter's cut, which the
/// engine step FUN_14237cf20 sets when the revs pass the limiter and holds
/// for limiterCycles steps or, hysteretic, until the revs fall
/// hysteresis_RPM under it; 20261209 onGas 0x141d64e30 reads the same
/// +0x294). While the limiter cuts, onGas keeps the rpm last on the gas
/// but not the rate (EVOVIEW_SND_BF_CUT=0: taken as clear, as before).
/// The constructor zeroes everything, the multiplier +0x48
/// included (so the first lift-off waits 0 s). rand() is the MSVC LCG
/// (seed 1: the game never seeds it on the path read).
#[derive(Clone, Copy, Debug)]
pub struct BackfireState {
    pub st: u8,
    /// +0x30 the rpm-rate clock, +0x34 the wait clock, +0x3c the rpm rate,
    /// +0x40 the rpm last on the gas, +0x44 the rate's first rpm, +0x48 the
    /// multiplier, +0x4c the blip clock, +0x50 the blip's gas seen
    t30: f32,
    t34: f32,
    rate: f32,
    rpm40: f32,
    rpm44: f32,
    mult: f32,
    t4c: f32,
    gas_seen: bool,
    /// +0x54 last gear index, +0x58 its change
    prev_gear: i32,
    gd: i32,
    /// +0x5c launched, +0x60 playing (the event's backfire_type), +0x64 timer
    launched: i32,
    pub playing: i32,
    timer: f32,
    rng: u32,
    pub launches: u32,
}

impl Default for BackfireState {
    fn default() -> Self {
        BackfireState { st: 0, t30: 0.0, t34: 0.0, rate: 0.0, rpm40: 0.0, rpm44: 0.0, mult: 0.0, t4c: 0.0, gas_seen: false,
                        prev_gear: 0, gd: 0, launched: 0, playing: 0, timer: 0.0, rng: 1, launches: 0 }
    }
}

impl BackfireState {
    fn rand(&mut self) -> f32 {
        self.rng = self.rng.wrapping_mul(214013).wrapping_add(2531011);
        ((self.rng >> 16) & 0x7fff) as f32
    }

    /// FUN_141b916a0
    fn reset(&mut self) {
        self.t30 = 0.0;
        self.launched = 0;
        self.playing = 0;
    }

    fn launch(&mut self, c: &crate::fxdata::Backfire, ty: i32) {
        let mut ty = ty;
        if ty != 0 {
            let roll = self.rand() / 32767.0 * 100.0;
            let p = if (1..=5).contains(&ty) { c.audio_prob[ty as usize - 1] } else { 0.0 };
            if p < roll {
                self.reset();
                ty = 0;
            }
        }
        if ty > 0 {
            self.launches += 1;
        }
        self.launched = ty;
        self.st = 0;
    }

    /// FUN_141b91350: the rpm's rate of change since the clock started.
    fn rpm_rate(&mut self, rpm: f32, dt: f32) -> f32 {
        let t0 = self.t30;
        self.t30 += dt;
        if t0 == 0.0 {
            self.rpm44 = rpm;
            0.0
        } else {
            (rpm - self.rpm44) / self.t30
        }
    }

    pub fn step(&mut self, c: &crate::fxdata::Backfire, rpm: f32, gas: f32, gear: i32, cut: bool, dt: f32) {
        let rpm = rpm.max(0.0);
        self.gd = gear - self.prev_gear;
        self.prev_gear = gear;
        match self.st {
            0 => {
                if gas > 0.0 {
                    self.t30 = 0.0;
                    self.st = 1;
                }
                if self.gd < 0 && c.low_rpms < rpm {
                    self.st = 4;
                }
            }
            1 => {
                if gas > 0.04 {
                    self.rpm40 = rpm;
                    if !cut {
                        self.rate = self.rpm_rate(rpm, dt);
                    }
                    if gas >= 0.9 && c.high_rpms < self.rpm40 && self.gd > 0 {
                        self.launch(c, 4);
                    }
                } else {
                    self.st = 2;
                }
                if self.gd < 0 && c.low_rpms < rpm {
                    self.st = 4;
                }
            }
            2 => {
                if gas > 0.1 {
                    self.st = 0;
                }
                if self.gd >= 0 || rpm <= c.low_rpms {
                    let r = self.rpm40;
                    if r <= self.mult * c.high_rpms {
                        if !(r <= c.min_rpms || c.low_rpms <= r) {
                            self.rpm40 = 0.0;
                            self.launch(c, 3);
                        }
                    } else {
                        self.rpm40 = 0.0;
                        if self.rate <= self.mult * c.high_rate {
                            self.st = 3;
                        } else {
                            self.launch(c, 1);
                        }
                    }
                } else {
                    self.st = 4;
                }
            }
            3 => {
                if self.mult * c.delay < self.t34 {
                    self.launch(c, 2);
                    self.t34 = 0.0;
                } else {
                    self.t34 += dt;
                }
            }
            _ => {
                if self.t4c < self.mult * c.blip_time {
                    if gas > 0.0 {
                        self.gas_seen = true;
                    }
                    let mut t = self.t4c;
                    if self.gas_seen && gas <= 0.1 {
                        self.launch(c, 5);
                        t = 0.0;
                    }
                    self.t4c = t + dt;
                } else {
                    self.st = 0;
                    self.t4c = dt;
                }
            }
        }
        // FUN_141b92280: a launched type starts playing for `time` (x the
        // new multiplier's clock); the clock runs 3x on the gas (onGas's
        // rate, vtable +0x18); idle, everything resets each frame
        if self.timer <= 0.0 && self.launched != 0 {
            self.playing = self.launched;
            let v = c.variation;
            self.mult = self.rand() / 32767.0 * (v - -v) + -v + 1.0;
            self.launched = 0;
            self.timer = c.time;
            return;
        }
        if self.timer > 0.0 {
            let k = if self.st == 1 { 3.0 } else { 1.0 };
            self.timer -= (dt * self.mult * k).max(0.0);
            return;
        }
        self.reset();
    }
}

pub struct CarSound {
    pub fmod: Fmod,
    /// an AC1 car's own sound (ac1sound.rs), instead of the game's events
    /// for a car below
    pub ac1: Option<crate::ac1sound::Ac1Sound>,
    /// the AC1 cars others drive, and where an offline render has them
    pub ac1_others: crate::ac1sound::Others,
    wav: Option<std::path::PathBuf>,
    engine_ext: Option<Inst>,
    engine_int: Option<Inst>,
    wheel_ext: Option<Inst>,
    wheel_int: Option<Inst>,
    brakes: Option<Inst>,
    wind: Option<Inst>,
    ambience: Option<Inst>,
    /// the car's other parts (AudioEventDataType, instance): bodywork 7,
    /// turbo 8, backfire 9, wheel hub 11, gearbox 12, transmission 13,
    /// horn 14, indicators 16
    parts: Vec<(u32, Inst)>,
    /// the player's engine sound state (audio throttle, gear pulse)
    eng: EngState,
    /// one wheel_ext / wheel_int / brakes instance per wheel (the game's
    /// lists at CarAudio +0xd8 / +0xc0 / +0xf0, each at its wheel; empty
    /// with EVOVIEW_SND_WHEELS=0: one of each at the car, as before), and
    /// the wheel the round robin updates next (+0x2f0)
    wheels4: Vec<[Option<Inst>; 3]>,
    rr: usize,
    /// the bodywork's smoothed suspension speed (CarAudio +0x1a4)
    susp: f32,
    /// EVOVIEW_SND_ENGINE / _PARTS switches (0 = the old inputs)
    game_eng: bool,
    game_parts: bool,
    /// the opponents' engines' gain: the game's 0.85 for a car that is not
    /// the listener's (FUN_141b9bc60) x the player's opponent volume
    ai_gain: f32,
    /// EVOVIEW_SND_SOLO=engine|wheels|brakes|wind|parts|ambience: only that
    /// layer heard (measuring one layer of a render)
    solo: Option<String>,
    /// EVOVIEW_SND_TRACE=<file.csv>: the inputs set each update, and the time
    trace: Option<std::io::BufWriter<std::fs::File>>,
    t: f32,
    pub muted: bool,
    /// the zones are heard all the same (listening while a map is edited)
    pub zones_heard: bool,
    pub volume: f32,
    /// the opponents' engines (race.rs)
    pub ai: AiEngines,
    pkg: std::path::PathBuf,
    model: String,
    /// the player's model's exterior engine event
    engine_event: Option<String>,
    /// the hit pool's six event:/damage/hit instances (not started) and
    /// its state; the contacts not yet taken (`contacts`); empty with
    /// EVOVIEW_SND_HITS=0
    hit_inst: Vec<Inst>,
    pub hits: Hits,
    pending: Vec<Contact>,
    /// EVOVIEW_SND_BOTTOMING=0: no bottoming input (as before)
    bottoming: bool,
    /// hits started so far (the render's count)
    pub hits_started: u32,
    /// the last contact number taken (`contacts_from`)
    contact_seen: u64,
    /// EVOVIEW_SND_ZONES: the track's sound zones (soundzone.rs), each with
    /// its event instance (created, started by the volume law); the global
    /// parameters snapshot kinds 7 / 8 drive; the player's zone flag this
    /// frame (its volume); the 0.4 s zone mute after the engine comes to
    /// life and last frame's running (CarAudio +0x184 / +0x18c, S)
    zones: Vec<(crate::soundzone::Zone, Option<Inst>)>,
    free: FreeRoam,
    snap_params: [Option<String>; 2],
    pub zone_vol: Option<f32>,
    zone_mute: f32,
    was_running: bool,
    pub snap_levels: [f32; 2],
    /// EVOVIEW_SND_BACKFIRE: the car's CarExhaustBackFireData and the game's
    /// state machine over it
    backfire: Option<(crate::fxdata::Backfire, BackfireState)>,
    /// the four tyres' dirt (wheel_dirt; EVOVIEW_SND_DIRT)
    dirt: WheelDirt,
    /// EVOVIEW_SND_REFLECT: the two reflection instances (CarAudio +0x10 /
    /// +0x20, S), their smoothed volumes (+0x1e0 / +0x1e8) and this frame's
    /// rays (direction, hit distance) from `reflections_from`
    refl: [Option<Inst>; 2],
    pub refl_v: [f32; 2],
    refl_ray: [([f32; 3], Option<f32>); 2],
    /// the player's car last update (the AI gate's distance rank)
    player_pos: [f32; 3],
}

/// The game's wall-reflection rays' reach (m). The audio raycast (S
/// FUN_142258e80 / D FUN_14249f0b0) casts a RayCaster whose ray length was
/// not found; 5 m is where the volume law 1 - d / 5 reaches 0 (past it a
/// hit only adds the 0.1 floor). EVOVIEW_SND_REFLECT_LEN overrides.
fn reflect_len() -> f32 {
    crate::envc::var("EVOVIEW_SND_REFLECT_LEN").ok().and_then(|v| v.parse().ok()).unwrap_or(5.0)
}

/// The engine's inputs on one instance (the player's ext / int, an AI's).
fn engine_params(fm: &Fmod, i: Inst, f: &Feed, e: &EngVals, d: f32, vol: f32) {
    let b = |x: bool| if x { 1.0 } else { 0.0 };
    fm.pset(i, "rpms", e.rpms);
    fm.pset(i, "throttle_position", e.throttle);
    fm.pset(i, "gear", e.gear);
    fm.pset(i, "speed", e.speed);
    // the game's (S FUN_141b9f290 / D FUN_141d782a0, raw): the driveline
    // twist's torque on the engine side and the gearbox output shaft's
    // speed in rad/s; EVOVIEW_SND_DRIVELINE=0 (or no engine state): the
    // engine's load % and the road speed in km/h, as before
    let (dts, tq) = driveline(f);
    fm.pset(i, "drivetrain_speed", dts);
    fm.pset(i, "torque", tq);
    fm.pset(i, "limiter", b(e.limiter));
    fm.pset(i, "boost", e.boost);
    fm.pset(i, "bov", b(e.bov));
    fm.pset(i, "gear_up", b(e.up));
    fm.pset(i, "gear_dn", b(e.dn));
    match e.start {
        Some((ig, st)) => {
            fm.pset(i, "ignition", ig as f32);
            fm.pset(i, "starter", st as f32);
        }
        None => {
            fm.pset(i, "ignition", crate::envc::var("EVOVIEW_SND_IGN").ok().and_then(|v| v.parse().ok()).unwrap_or(1.0));
        }
    }
    fm.pset(i, "traction_control", b(e.tc));
    fm.pset(i, "launch_control", b(e.lc));
    fm.pset(i, "brake_position", e.brake);
    fm.pset(i, "engine_distance", d);
    fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
    fm.pvol(i, vol);
}

/// (drivetrain_speed, torque) for the engine and transmission events.
fn driveline(f: &Feed) -> (f32, f32) {
    match f.eng.filter(|_| driveline_on()) {
        Some(e) => (e.shaft_speed, e.drive_torque),
        None => (f.speed_kmh.abs(), f.load_pct.clamp(-200.0, 200.0)),
    }
}

/// Where the car banks are in the game's package (<model>.bank).
const SFX_DIR: &str = "content\\sfx\\";

/// One AI car's engine: its exterior engine event while it is among the
/// nearest (EVOVIEW_AI_SOUND_N, default 5, within EVOVIEW_AI_SOUND_M m,
/// default 300) - started when it gets in, stopped (with the event's own
/// fade) a second after it drops out, so a car on the edge does not flap.
#[derive(Default)]
struct AiVoice {
    inst: Option<Inst>,
    /// seconds it has been out of the nearest set
    out_t: f32,
    eng: EngState,
}

#[derive(Default)]
pub struct AiEngines {
    voices: Vec<AiVoice>,
    /// engine_ext event per AI model (None: no bank / no such event)
    events: Vec<(String, Option<String>)>,
    /// seconds to the next EVOVIEW_AI_SND_LOG line
    log_t: f32,
    /// models whose bank was asked of the reader thread, and that thread:
    /// (models to read, (model, bank bytes) read). Opening the package and
    /// reading a bank took ~50 ms on the render thread - a hitch at the
    /// first frame and whenever an online player joined in a new model.
    asked: std::collections::HashSet<String>,
    reader: Option<(std::sync::mpsc::Sender<String>, std::sync::mpsc::Receiver<(String, Vec<u8>)>)>,
    /// banks FMOD is loading on its own thread (model, bank)
    loading: Vec<(String, *mut std::ffi::c_void)>,
    /// the reader thread could not start or died (a panic reading a damaged
    /// bank): banks are read on the render thread from then on
    reader_dead: bool,
    pub starts: u32,
    pub stops: u32,
}

/// One AI car for `CarSound::update_ai`: its model, where it is, and the
/// car its feed (placed in the world, like the player's) is made from.
/// The feed is made only for a car that has a voice: making it for every
/// car every frame (its engine's peak torque is a scan of the torque
/// curve) cost more than the five voices that play.
/// EVOVIEW_AI_SOUND_LAZY=0: every car's feed up front, as before.
pub struct AiCar<'a> {
    pub name: &'a str,
    pub model: &'a str,
    /// the feed's `car_pos`
    pub pos: [f32; 3],
    pub src: AiSrc<'a>,
}

/// Where an AI car's feed comes from: a driven car (race.rs), or one made
/// already (a replay's recorded car, `replay_feed`).
pub enum AiSrc<'a> {
    Drive(&'a crate::trackdrive::TrackDrive),
    Feed(Feed),
}

impl AiCar<'_> {
    pub fn feed(&self) -> Feed {
        match &self.src {
            AiSrc::Drive(td) => {
                let mut f = td.sound_feed(false);
                let p = td.pose();
                f.car_pos = self.pos;
                f.car_vel = td.vel().to_array();
                f.car_fwd = p.forward.to_array();
                f.car_up = p.up.to_array();
                f
            }
            AiSrc::Feed(f) => Feed { car_pos: self.pos, ..*f },
        }
    }

    fn gear(&self) -> i32 {
        match &self.src {
            AiSrc::Drive(td) => td.gear,
            AiSrc::Feed(f) => f.gear,
        }
    }
}

/// A recorded car's feed (replays): what the recording holds - rpm, the
/// pedals, the gear, the speed, where it is and how it moves. There is no
/// torque or boost on record: the load follows the throttle, with the
/// overrun below zero off it. None where the car is not in the session.
pub fn replay_feed(rep: &crate::replay::Replay, car: usize, t: f32) -> Option<Feed> {
    let p = rep.sample(car, t)?;
    if p.pos.length_squared() < 1.0 {
        return None; // (a car not in the session sits at the origin)
    }
    let vel = match (rep.sample(car, (t - 0.05).max(0.0)), rep.sample(car, t + 0.05)) {
        (Some(a), Some(b)) if a.pos.distance(b.pos) < 12.0 => (b.pos - a.pos) / 0.1,
        _ => glam::Vec3::ZERO,
    };
    let kmh = rep.speed(car, t) * 3.6;
    // The recorded rpm only where the recorded wheels agree with the speed
    // on screen (a safety net: with Replay's per-frame clock they agree
    // 98-100 % of the time; before it they drifted by up to a lap).
    let tl = rep.telemetry(car, t).filter(|tl| {
        let wheel = tl.wheel.iter().sum::<f32>() / 4.0 * 0.34 * 3.6;
        tl.rpm > 1.0 && (wheel - kmh).abs() < 15.0 + 0.15 * kmh
    });
    // Only the recording player's own car has rpm and gear in an online
    // session; the others read 0. Theirs come from the speed through a
    // generic six-speed racing gearbox, the pedals from the acceleration.
    let (rpm, gear, thr, brk) = if let Some(tl) = tl {
        (tl.rpm, tl.gear as i32 - 1, tl.throttle.clamp(0.0, 1.0), tl.brake.clamp(0.0, 1.0))
    } else if kmh < 3.0 {
        (1000.0, 0, 0.0, 0.0)
    } else {
        const TOP: [f32; 6] = [100.0, 140.0, 175.0, 210.0, 245.0, 290.0];
        let g = TOP.iter().position(|&v| kmh < v * 0.97).unwrap_or(TOP.len() - 1);
        let acc = (rep.speed(car, t + 0.15) - rep.speed(car, (t - 0.15).max(0.0))) / 0.3;
        ((7800.0 * kmh / TOP[g]).max(if g == 0 { 1500.0 } else { 4000.0 }), g as i32 + 1,
         if acc > -1.0 { (acc / 4.0 + 0.2).clamp(0.0, 1.0) } else { 0.0 },
         ((-acc - 3.0) / 10.0).clamp(0.0, 1.0))
    };
    Some(Feed {
        rpm,
        throttle: thr,
        brake: brk,
        gear,
        speed_kmh: kmh,
        load_pct: if thr > 0.02 { thr * 100.0 } else if rpm > 2500.0 { -40.0 } else { 0.0 },
        boost: thr * (rpm / 6000.0).min(1.0),
        grip: 1.0,
        wheel_radius: 0.34,
        car_pos: (p.pos + p.up * 0.5).to_array(),
        car_vel: vel.to_array(),
        car_fwd: p.forward.to_array(),
        car_up: p.up.to_array(),
        ..Default::default()
    })
}

impl CarSound {
    /// Load the banks out of `pkg` and start every event. `wav`: render
    /// offline into that file (see Fmod::new_opts).
    /// `events`: the car actor's audio_events (fxdata ActorFx) - the exact
    /// set the game plays for this car; empty = the generic set.
    /// An `ac1:` car: its own bank instead, and `script` the events its
    /// graphics script made.
    pub fn new(pkg: &Path, model: &str, events: &[(String, u32, String)], script: Option<&[String]>, wav: Option<&Path>) -> Result<CarSound, String> {
        let dir = pkg.parent().unwrap_or(Path::new("."));
        let mut p = crate::pkg::Package::open_filtered(pkg, &[r"content\sfx\"])
            .map_err(|e| format!("audio: {e}"))?;
        let mut grab = |n: &str| -> Vec<u8> {
            p.by_path.get(&format!(r"content\sfx\{n}.bank")).copied().map(|e| p.read(e)).unwrap_or_default()
        };
        let master = grab("master_bank");
        let strings = grab("master_bank.strings");
        let mut car = grab(&model.to_ascii_lowercase());
        // an AC1 car has its own bank and FMOD system; here are the track's
        // sounds and the other cars' (offline, in <out>.game.wav)
        let ac1 = crate::ac1::parse(model).map(|(f, _)| crate::ac1::car_dir(&f).ok_or(format!("no AC1 car {f}"))).transpose()?;
        // a mod car carries its own FMOD project inside its kspkg
        // (content/cars/<id>/sfx/master_bank + strings; the actor's events
        // point there), loaded next to the game's
        let mut mod_strings = Vec::new();
        if car.is_empty() {
            let id = model.to_ascii_lowercase();
            let mp = crate::envc::var_os("USERPROFILE").map(|h| Path::new(&h).join("Saved Games").join("ACE").join("mods").join(format!("{id}.kspkg")));
            let pre = format!(r"content\cars\{id}\sfx\");
            if let Some(Ok(m)) = mp.filter(|p| p.exists()).map(|p| crate::pkg::Package::open_filtered(&p, &[pre.as_str()])) {
                let rd = |n: &str| m.by_path.get(&format!("{pre}{n}.bank")).copied().map(|e| m.read(e)).unwrap_or_default();
                car = rd("master_bank");
                mod_strings = rd("master_bank.strings");
            }
        }
        if car.is_empty() && ac1.is_none() {
            return Err(format!("no sound bank for {model}"));
        }
        let game_car = ac1.is_none();
        let mut fmod = Fmod::new_opts(dir, if game_car { wav.map(Path::to_path_buf) } else { wav.map(|w| w.with_extension("game.wav")) }.as_deref())?;
        let events_of_car = if game_car { fmod.load_banks(&master, &strings, &car)? } else { fmod.load_base(&master, &strings)?; Vec::new() };
        let ac1 = ac1.and_then(|d| match crate::ac1sound::Ac1Sound::new(dir, &d, script, wav) {
            Ok(a) => Some(a),
            Err(e) => {
                // (the track and the other cars are still heard)
                println!("car sound: {model} is silent: {e}");
                None
            }
        });
        if !mod_strings.is_empty() {
            if let Err(e) = fmod.load_extra(&mod_strings) {
                eprintln!("audio: mod strings bank: {e}");
            }
        }
        // EVOVIEW_SND_NO_SHARED: the car bank alone (comparing what the
        // shared banks add)
        let shared: &[&str] = if crate::envc::var_os("EVOVIEW_SND_NO_SHARED").is_some() { &[] } else { SHARED };
        for b in shared {
            let d = grab(b);
            if !d.is_empty() {
                if let Err(e) = fmod.load_extra(&d) {
                    eprintln!("audio: {b}.bank: {e}");
                }
            }
        }
        let pick = |suffix: &str| events_of_car.iter().find(|e| e.ends_with(suffix)).cloned();
        let by_type = |ty: u32| events.iter().find(|e| e.1 == ty).map(|e| e.0.clone());
        let ev = |ty: u32, fallback: Option<String>| by_type(ty).or(fallback).filter(|_| game_car);
        let mut parts = Vec::new();
        for (e, ty, _) in events {
            if matches!(ty, 7 | 8 | 9 | 11 | 12 | 13 | 14 | 16) {
                match fmod.spawn(e) {
                    Some(i) => parts.push((*ty, i)),
                    None => eprintln!("audio: {e} did not start"),
                }
            }
        }
        // EVOVIEW_SND_WHEELS=0: one wheel / brake sound at the car, as before
        let (ev_we, ev_wi, ev_br) = (ev(3, Some("event:/wheel/wheel_ext".into())), ev(2, Some("event:/wheel/wheel_int".into())),
                                     ev(10, Some("event:/parts/brakes/brakes_street".into())));
        let per_wheel = snd_on("EVOVIEW_SND_WHEELS");
        let wheels4: Vec<[Option<Inst>; 3]> = if per_wheel {
            (0..4).map(|_| [ev_we.as_deref().and_then(|e| fmod.spawn(e)), ev_wi.as_deref().and_then(|e| fmod.spawn(e)),
                            ev_br.as_deref().and_then(|e| fmod.spawn(e))]).collect()
        } else {
            Vec::new()
        };
        let one = |e: &Option<String>, fmod: &Fmod| if per_wheel { None } else { e.as_deref().and_then(|e| fmod.spawn(e)) };
        // EVOVIEW_SND_MIX=0: no game mix (VCAs at 1, opponents at 1)
        let mut ai_gain = 1.0;
        if snd_on("EVOVIEW_SND_MIX") {
            // the player's settings, else the game's defaults (the package's
            // system/audio.audiosettings: main 1, engines / tyres / wind /
            // environment 0.8, parts / bodywork 0.7, opponent 0.65)
            let set = crate::envc::var_os("USERPROFILE").map(|h| Path::new(&h).join("Saved Games").join("ACE").join("audio.audiosettings"))
                .and_then(|p| std::fs::read(p).ok()).and_then(|d| game_volumes(&d))
                .or_else(|| crate::pkg::Package::open_filtered(pkg, &[r"system\"]).ok()
                    .and_then(|p| p.by_path.get(r"system\audio.audiosettings").copied().map(|e| p.read(e)))
                    .and_then(|d| game_volumes(&d)));
            match set {
                Some((vcas, opp)) => {
                    for (v, x) in &vcas {
                        fmod.vca_volume(v, *x);
                    }
                    ai_gain = 0.85 * opp;
                    println!("car sound: the game's volumes ({})", vcas.iter().map(|(v, x)| format!("{} {x:.2}", v.trim_start_matches("vca:/vca_"))).collect::<Vec<_>>().join(", "));
                }
                None => ai_gain = 0.85,
            }
        }
        let mut s = CarSound {
            engine_ext: ev(1, pick("engine_ext")).and_then(|e| fmod.spawn(&e)),
            engine_int: ev(0, pick("engine_int")).and_then(|e| fmod.spawn(&e)),
            wheel_ext: one(&ev_we, &fmod),
            wheel_int: one(&ev_wi, &fmod),
            brakes: one(&ev_br, &fmod),
            wind: ev(6, Some("event:/environment/wind".into())).and_then(|e| fmod.spawn(&e)),
            ambience: fmod.spawn("event:/environment/track_ambience"),
            parts,
            ac1,
            ac1_others: Default::default(),
            wav: wav.map(|w| w.with_extension("ac1.wav")),
            fmod,
            eng: EngState::default(),
            wheels4,
            rr: 0,
            susp: 0.0,
            game_eng: snd_on("EVOVIEW_SND_ENGINE"),
            game_parts: snd_on("EVOVIEW_SND_PARTS"),
            ai_gain,
            solo: crate::envc::var("EVOVIEW_SND_SOLO").ok(),
            trace: crate::envc::var("EVOVIEW_SND_TRACE").ok().and_then(|p| std::fs::File::create(p).ok()).map(|f| {
                use std::io::Write;
                let mut w = std::io::BufWriter::new(f);
                let _ = writeln!(w, "t,rpms,throttle,gear,up,dn,limiter,boost,bov,tc,speed,brake,w0_omega,w0_sr,w0_nd,w0_load,w0_surf,susp,w0_disc,ignition,starter,torque,drivetrain_speed,bot_f,bot_r,hits,zone,snap_reverb,snap_underpass,backfire_type,refl_0,refl_1,dirt_0,dirt_2");
                w
            }),
            t: 0.0,
            muted: false,
            zones_heard: false,
            free: Default::default(),
            volume: 1.0,
            ai: AiEngines::default(),
            pkg: pkg.to_path_buf(),
            model: model.to_ascii_lowercase(),
            engine_event: None,
            hit_inst: Vec::new(),
            hits: Hits::default(),
            pending: Vec::new(),
            bottoming: snd_on("EVOVIEW_SND_BOTTOMING"),
            hits_started: 0,
            contact_seen: 0,
            zones: Vec::new(),
            snap_params: [None, None],
            zone_vol: None,
            zone_mute: 0.0,
            was_running: false,
            snap_levels: [0.0; 2],
            backfire: None,
            dirt: WheelDirt::default(),
            refl: [None, None],
            refl_v: [0.0; 2],
            refl_ray: [([0.0; 3], None); 2],
            player_pos: [0.0; 3],
        };
        // EVOVIEW_SND_REFLECT=0: no wall reflections (as before). Two more
        // exterior engine instances (created, started while their volume is
        // above 0, FUN_141b9e120)
        if snd_on("EVOVIEW_SND_REFLECT") {
            if let Some(e) = ev(1, pick("engine_ext")) {
                s.refl = [s.fmod.create(&e), s.fmod.create(&e)];
            }
        }
        // the hit pool: six instances (the AudioManager's car setup makes
        // six, 20260907 near "event:/damage/hit" in its car-audio init)
        // (an AC1 car has AC1's: ac1sound.rs `Road`)
        if snd_on("EVOVIEW_SND_HITS") && s.ac1.is_none() {
            s.hit_inst = (0..6).filter_map(|_| s.fmod.create("event:/damage/hit")).collect();
            if s.hit_inst.len() != 6 {
                s.hit_inst.clear();
            }
        }
        s.engine_event = ev(1, pick("engine_ext"));
        if let Some(a) = s.ambience {
            s.fmod.pset(a, "sunny", 1.0);
        }
        if !game_car {
            return Ok(s);
        }
        println!("car sound: {} part event(s) from the actor: {}", s.parts.len(),
                 events.iter().filter(|e| matches!(e.1, 7 | 8 | 9 | 11 | 12 | 13 | 14 | 16))
                     .map(|e| e.0.rsplit('/').next().unwrap_or("")).collect::<Vec<_>>().join(", "));
        println!("car sound: {model} via the game's FMOD (engine {}{}, tyres, brakes, wind, ambience)",
                 if s.engine_ext.is_some() { "ext" } else { "-" },
                 if s.engine_int.is_some() { " + int" } else { "" });
        Ok(s)
    }

    /// The track's sound zones (EVOVIEW_SND_ZONES=0: none, the 2D
    /// track_ambience bed as before). With zones the ambience is the
    /// track's own track_ambience zone (and the crowds, swooshes and
    /// reverb / underpass snapshots around the track).
    pub fn set_track(&mut self, pkg: &Path, track: &str) {
        if !snd_on("EVOVIEW_SND_ZONES") {
            return;
        }
        self.free.pkg = Some(pkg.to_path_buf());
        let zones = crate::soundzone::load(pkg, track);
        if zones.is_empty() {
            println!("car sound: no sound zones on {track}");
            return;
        }
        self.set_zones(zones, track);
    }

    /// Towns, woods, cows and the sea have a bank of their own, 100 MB: read on
    /// a thread and once only, when a zone has one of its events.
    /// EVOVIEW_SND_FREE_ROAM=0: never, as before.
    fn want_free_roam(&mut self, zones: &[crate::soundzone::Zone]) {
        if self.free.asked || !snd_on("EVOVIEW_SND_FREE_ROAM") || !zones.iter().any(|z| z.event.starts_with(FREE_ROAM)) {
            return;
        }
        let Some(pkg) = self.free.pkg.clone() else { return };
        self.free.asked = true;
        self.free.read = std::thread::Builder::new().name("free roam sounds".into()).spawn(move || {
            let key = r"content\sfx\free_roam.bank";
            let p = crate::pkg::Package::open_filtered(&pkg, &[key]).ok()?;
            p.by_path.get(key).copied().map(|e| p.read(e))
        }).ok();
    }

    /// Its events, once it is in.
    fn free_roam_in(&mut self) {
        if self.free.read.as_ref().is_some_and(|j| j.is_finished()) {
            // (FMOD keeps a copy of its own and loads it on its own thread)
            if let Some(d) = self.free.read.take().and_then(|j| j.join().ok()).flatten() {
                let t = std::time::Instant::now();
                self.free.bank = self.fmod.load_extra_async(&d).map_err(|e| eprintln!("audio: free_roam.bank: {e}")).ok();
                self.free.took = t.elapsed().as_secs_f32() * 1000.0;
            }
        }
        let t = std::time::Instant::now();
        let Some(r) = self.free.bank.and_then(|b| self.fmod.bank_events(b)) else { return };
        self.free.bank = None;
        match r {
            Ok(e) => {
                let mut n = 0;
                for (z, i) in self.zones.iter_mut().filter(|(z, i)| i.is_none() && !z.trigger && z.event.starts_with(FREE_ROAM)) {
                    *i = self.fmod.create(&z.event);
                    n += i.is_some() as u32;
                }
                println!("car sound: free_roam.bank is in ({} events), {n} zone(s) have their event now ({:.0} + {:.0} ms of two frames)", e.len(), self.free.took, t.elapsed().as_secs_f32() * 1000.0);
            }
            Err(e) => eprintln!("audio: free_roam.bank: {e}"),
        }
    }

    /// These zones instead of the ones there are (the track editor's map).
    pub fn set_zones(&mut self, zones: Vec<crate::soundzone::Zone>, track: &str) {
        self.want_free_roam(&zones);
        for (_, i) in std::mem::take(&mut self.zones) {
            if let Some(i) = i {
                self.fmod.stop_release(i);
            }
        }
        if zones.is_empty() {
            return;
        }
        let names: Vec<String> = self.fmod.global_params().into_iter().map(|p| p.0).collect();
        let find = |k: &str| names.iter().find(|n| n.to_lowercase().contains(k)).cloned();
        // (the master bank's names, snap_reverb_level / snap_underpass_level:
        // FMOD lists no global parameter descriptions for it here)
        self.snap_params = [find("reverb").or(Some("snap_reverb_level".into())), find("underpass").or(Some("snap_underpass_level".into()))];
        for p in self.snap_params.iter().flatten() {
            if !self.fmod.set_global(p, 0.0) {
                println!("car sound: global parameter {p} refused by FMOD");
            }
        }
        let mut made = 0;
        for z in zones {
            let inst = if z.event.is_empty() || z.trigger { None } else { self.fmod.create(&z.event) };
            if let Some(i) = inst {
                made += 1;
                if z.event.ends_with("track_ambience") {
                    self.fmod.pset(i, "sunny", 1.0);
                }
            }
            self.zones.push((z, inst));
        }
        if self.zones.iter().any(|(z, i)| i.is_some() && z.event.ends_with("track_ambience")) {
            if let Some(a) = self.ambience.take() {
                self.fmod.stop_release(a);
            }
        }
        let n = |k: u32| self.zones.iter().filter(|(z, i)| z.kind == k && i.is_some()).count();
        println!("car sound: {} sound zone(s) on {track} ({made} with an event: {} ambient, {} snapshot; global {:?} / {:?})",
                 self.zones.len(), n(0), n(1), self.snap_params[0], self.snap_params[1]);
    }

    /// The car's CarExhaustBackFireData for the backfire's state machine
    /// (EVOVIEW_SND_BACKFIRE=0: backfire_type 1 always, as before).
    pub fn set_backfire(&mut self, b: Option<crate::fxdata::Backfire>) {
        if snd_on("EVOVIEW_SND_BACKFIRE") {
            self.backfire = b.map(|b| (b, BackfireState::default()));
        }
    }

    /// The backfires launched so far (the render's count).
    pub fn backfires(&self) -> u32 {
        self.backfire.as_ref().map_or(0, |b| b.1.launches)
    }

    /// The wall-reflection rays of the driven car (S FUN_141b9fea0, D
    /// FUN_141d799b0): from the car along its x axis and against it
    /// (FUN_142866770 / D FUN_142b35170: the matrix's first row), the
    /// nearest wall within reach (evoview's wall outlines whose height
    /// overlaps the car's), taken in the next `update`.
    pub fn reflections_from(&mut self, td: &crate::trackdrive::TrackDrive) {
        if self.refl[0].is_none() {
            return;
        }
        let p = td.pose();
        let len = reflect_len();
        let o = p.pos;
        let mut near = Vec::new();
        td.ground.walls_near(o, len, o.y - 0.5, o.y + 1.5, &mut near);
        for (k, dir) in [p.right, -p.right].into_iter().enumerate() {
            let d2 = glam::Vec2::new(dir.x, dir.z);
            let l2 = d2.length();
            let mut best: Option<f32> = None;
            if l2 > 1e-4 {
                let u = d2 / l2;
                for &(_, _, wi) in &near {
                    let (_, w) = td.ground.wall(wi);
                    let (a, b) = (glam::Vec2::new(w[0], w[1]), glam::Vec2::new(w[2], w[3]));
                    let e = b - a;
                    let den = u.perp_dot(e);
                    if den.abs() < 1e-9 {
                        continue;
                    }
                    let ao = a - glam::Vec2::new(o.x, o.z);
                    let t = ao.perp_dot(e) / den;
                    let s = ao.perp_dot(u) / den;
                    if (0.0..=1.0).contains(&s) && t >= 0.0 && t <= len * l2 {
                        // the distance from the car to the hit point (3D:
                        // along the ray)
                        let d = t / l2;
                        if best.map_or(true, |b| d < b) {
                            best = Some(d);
                        }
                    }
                }
            }
            self.refl_ray[k] = (dir.to_array(), best);
        }
    }

    /// The driven car's new contacts (TrackDrive::sound_contacts), taken in
    /// the next `update`.
    pub fn contacts_from(&mut self, td: &crate::trackdrive::TrackDrive) {
        let (cs, seq) = td.sound_contacts(self.contact_seen);
        self.contact_seen = seq;
        self.contacts(&cs);
    }

    /// The car's contacts since the last frame, taken in the next `update`.
    pub fn contacts(&mut self, cs: &[Contact]) {
        if let Some(a) = self.ac1.as_mut() {
            return a.contacts(cs);
        }
        if self.hit_inst.is_empty() && !self.bottoming {
            return;
        }
        self.pending.extend_from_slice(cs);
    }

    /// The hits, scrapes and bottoming this frame (FUN_141b9cd10 per
    /// contact, FUN_141b9fd10 the inputs, FUN_141b9e3f0 the ageing).
    fn hits_update(&mut self, f: &Feed, dt: f32, vol: f32) {
        let fw = f.car_fwd;
        let up = f.car_up;
        // the car's side axis, x = up x forward
        let sd = [up[1] * fw[2] - up[2] * fw[1], up[2] * fw[0] - up[0] * fw[2], up[0] * fw[1] - up[1] * fw[0]];
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let speed = (dot(f.car_vel, f.car_vel)).sqrt() * 3.6;
        let world = |l: [f32; 3]| std::array::from_fn::<f32, 3, _>(|k| f.car_pos[k] + sd[k] * l[0] + up[k] * l[1] + fw[k] * l[2]);
        let pend = std::mem::take(&mut self.pending);
        for c in &pend {
            let d = [c.at[0] - f.car_pos[0], c.at[1] - f.car_pos[1], c.at[2] - f.car_pos[2]];
            let local = [dot(d, sd), dot(d, up), dot(d, fw)];
            if !c.body && !self.bottoming {
                continue;
            }
            if c.body && self.hit_inst.is_empty() {
                continue;
            }
            let Some(k) = self.hits.contact(c, local, f.car_vel) else { continue };
            let i = self.hit_inst[k];
            let s = self.hits.slots[k];
            let fm = &self.fmod;
            let v = |t: u8| if s.ty == t { s.value } else { 0.0 };
            fm.pset(i, "car_to_car", v(3));
            fm.pset(i, "car_to_obj", v(4));
            fm.pset(i, "car_to_track", v(2));
            fm.pset(i, "scraping", if s.scraping { 1.0 } else { 0.0 });
            fm.pset(i, "speed", speed);
            fm.p3d(i, world(s.local), f.car_vel, f.car_fwd, f.car_up);
            fm.start(i);
            self.hits_started += 1;
        }
        if self.hit_inst.is_empty() {
            self.hits.step(dt, |_| true);
            return;
        }
        let fm = &self.fmod;
        let inst = &self.hit_inst;
        for k in self.hits.step(dt, |k| fm.playing(inst[k])) {
            for p in ["car_to_car", "car_to_obj", "car_to_track", "scraping"] {
                fm.pset(inst[k], p, 0.0);
            }
        }
        for (k, s) in self.hits.slots.iter().enumerate() {
            if s.ty != 0 && s.scraping {
                fm.pset(inst[k], "speed", speed);
            }
            fm.p3d(inst[k], world(s.local), f.car_vel, f.car_fwd, f.car_up);
            fm.pvol(inst[k], vol);
        }
    }

    /// Feed one frame and let FMOD mix. `dt` seconds since the last call.
    pub fn update(&mut self, f: &Feed, dt: f32) {
        let e = engine_vals(f, &mut self.eng, dt, self.game_eng);
        {
            let master = if self.muted { 0.0 } else { self.volume };
            let solo = self.solo.as_deref().map_or(1.0, |s| if s == "hits" { 1.0 } else { 0.0 });
            self.hits_update(f, dt, master * solo);
        }
        // the bottoming input, front wheels / rear wheels (FUN_141ba0810)
        let bot_v = self.hits.bottom.map(|t| if t > 0.0 { 1.0 } else { 0.0 });
        let bot = |k: usize| bot_v[k / 2];
        self.t += dt;
        self.free_roam_in();
        let fm = &self.fmod;
        let d = {
            let v = [f.car_pos[0] - f.cam_pos[0], f.car_pos[1] - f.cam_pos[1], f.car_pos[2] - f.cam_pos[2]];
            (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
        };
        let master = if self.muted { 0.0 } else { self.volume };
        let solo = |l: &str| self.solo.as_deref().map_or(1.0, |s| if s == l { 1.0 } else { 0.0 });
        let b = |x: bool| if x { 1.0 } else { 0.0 };
        self.player_pos = f.car_pos;
        // the track's sound zones (S FUN_141b8f550 / D FUN_141d60f10):
        // ambient ones at the listener, the snapshots at the car (the
        // listener's car is the focused one; evoview has no hood camera).
        // The car's flag keeps the last zone's volume over 0 in the zone
        // map's order (ascending world guid: soundzone::load sorts them so;
        // D FUN_141d60f10 sets it through FUN_141d76140 for each zone over
        // 0). EVOVIEW_SND_ZONE_ORDER=0: the largest, as before (Imola's two
        // copies of one underpass: the container's copy, 0.7, comes last)
        self.zone_vol = None;
        let last_wins = crate::soundzone::order_on();
        if !self.zones.is_empty() {
            let (ear, car) = (glam::Vec3::from(f.cam_pos), glam::Vec3::from(f.car_pos));
            let mut lv = [0.0f32; 2];
            for (z, inst) in &self.zones {
                let v = z.volume(if z.kind == 1 { car } else { ear });
                if z.kind == 1 {
                    if v > 0.0 {
                        self.zone_vol = Some(if last_wins { v } else { self.zone_vol.map_or(v, |o| o.max(v)) });
                    }
                    if let Some(k) = crate::soundzone::snap_kind(&z.event) {
                        lv[k as usize - 7] = lv[k as usize - 7].max(v);
                    }
                }
                let Some(i) = *inst else { continue };
                if v > 0.0 && !z.trigger && !fm.playing(i) {
                    fm.start(i);
                }
                let (zf, zu) = (z.m.z_axis.truncate().normalize_or_zero(), z.m.y_axis.truncate().normalize_or_zero());
                let (zf, zu) = if zf.length_squared() > 0.5 && zu.length_squared() > 0.5 { (zf, zu) } else { (glam::Vec3::Z, glam::Vec3::Y) };
                fm.p3d(i, z.pos().to_array(), [0.0; 3], zf.to_array(), zu.to_array());
                if z.kind == 0 {
                    if z.speed_update {
                        fm.pset(i, "speed", f.speed_kmh.abs());
                    }
                    fm.pvol(i, v * if self.zones_heard { self.volume } else { master } * solo("ambience"));
                }
            }
            for (k, p) in self.snap_params.iter().enumerate() {
                if let Some(p) = p {
                    fm.set_global(p, lv[k]);
                }
            }
            self.snap_levels = lv;
        }
        // the zone's hold on the cockpit (S FUN_141b9f5b0 / D FUN_141d785e0):
        // the flag is dropped for 0.4 s after the engine comes to life, and
        // in the cockpit until ignition and starter both read 2
        let running = f.eng.map_or(true, |x| x.running || x.live);
        if running && !self.was_running {
            self.zone_mute = 0.4;
        }
        self.was_running = running;
        let mut mute = false;
        if self.zone_mute > 0.0 {
            self.zone_mute -= dt;
            mute = true;
        }
        let ign_hold = f.onboard && e.start.is_some_and(|s| s != (2, 2));
        if mute || ign_hold {
            self.zone_vol = None;
        }
        // in a zone the cockpit also hears the exterior engine, at the
        // zone's volume (unsmoothed)
        let ext_in = if f.onboard { self.zone_vol.unwrap_or(0.0) } else { 1.0 };
        for (inst, inside) in [(self.engine_ext, false), (self.engine_int, true)] {
            let Some(i) = inst else { continue };
            let on = if inside { b(f.onboard) } else { ext_in };
            engine_params(fm, i, f, &e, d, master * solo("engine") * on);
        }
        // the wall reflections (S FUN_141b9fea0): for the listener's car on
        // the cockpit camera, a hit at d metres takes its instance to
        // max(clamp(1 - d / 5) x 0.7, 0.1), a miss to 0, at 0.9 /s
        // (FUN_141b9e340, rate CarAudio +0x1dc / +0x1e4); each at the car +
        // d along its ray. Off the cockpit the volumes hold.
        for k in 0..2 {
            let Some(i) = self.refl[k] else { continue };
            if f.onboard {
                let (dir, hit) = self.refl_ray[k];
                let target = match hit {
                    Some(dd) => ((1.0 - dd / 5.0).clamp(0.0, 1.0) * 0.7).max(0.1),
                    None => 0.0,
                };
                let r = 0.9 * dt;
                self.refl_v[k] = if r < 1.0 { self.refl_v[k] + (target - self.refl_v[k]) * r } else { target };
                if let Some(dd) = hit {
                    engine_params(fm, i, f, &e, d, 0.0);
                    let at = [f.car_pos[0] + dir[0] * dd, f.car_pos[1] + dir[1] * dd, f.car_pos[2] + dir[2] * dd];
                    fm.p3d(i, at, f.car_vel, f.car_fwd, f.car_up);
                }
            }
            fm.pvol(i, self.refl_v[k] * master * solo("engine"));
            let play = fm.playing(i);
            if self.refl_v[k] > 0.0 && !play {
                fm.start(i);
            } else if self.refl_v[k] <= 0.0 && play {
                fm.stop(i);
            }
        }
        if let Some((c, bs)) = self.backfire.as_mut() {
            // the engine's limiter cut (Feed.limiter: the rig's lim_cut)
            let cut = f.limiter && snd_on("EVOVIEW_SND_BF_CUT");
            bs.step(c, f.rpm, f.throttle, f.gear, cut, dt);
        }
        let bf_type = self.backfire.as_ref().map_or(1.0, |b| b.1.playing as f32);
        let ang = if f.wheel_radius > 0.05 { f.speed_kmh.abs() / 3.6 / f.wheel_radius } else { 0.0 };
        for (inst, inside) in [(self.wheel_ext, false), (self.wheel_int, true)] {
            let Some(i) = inst else { continue };
            fm.pset(i, "speed", f.speed_kmh.abs());
            fm.pset(i, "wheel_angular_speed", ang.min(500.0));
            fm.pset(i, "slip_ratio", (f.spin - 0.9).clamp(0.0, 1.0));
            fm.pset(i, "nd_slip", (f.slip.abs() / 0.14 + (f.spin - 0.9).max(0.0) * 4.0).clamp(0.0, 10.0));
            fm.pset(i, "tyre_load", f.load.clamp(0.0, 1.0));
            // 0 asphalt; off the road the grip drops (grass / gravel)
            fm.pset(i, "surface_type", if f.grip > 0.85 { 0.0 } else if f.grip > 0.65 { 2.0 } else { 3.0 });
            fm.pset(i, "wheel_ext_distance", d);
            fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
            fm.pvol(i, master * solo("wheels") * if inside == f.onboard { 1.0 } else { 0.0 });
        }
        if let Some(i) = self.brakes {
            fm.pset(i, "brake_position", f.brake);
            fm.pset(i, "speed", f.speed_kmh.abs());
            fm.pset(i, "wheel_angular_speed", ang.min(500.0));
            fm.pset(i, "abs", if f.abs_active { 1.0 } else { 0.0 });
            fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
            fm.pvol(i, master * solo("brakes"));
        }
        // a wheel / brake sound per wheel (20260907 FUN_141ba0ca0, 20261209
        // FUN_141d7a8a0): each at its wheel, one wheel's inputs per frame
        // (round robin; EVOVIEW_SND_WHEEL_RR=0: all four each frame)
        let mut w0 = (0.0, 0.0, 0.0, 0.0, 0.0);
        let w0_disc = f.wheels.map_or(0.0, |w| w[0].disc_t);
        if !self.wheels4.is_empty() {
            let rr_all = !snd_on("EVOVIEW_SND_WHEEL_RR");
            let k_now = self.rr;
            self.rr = (self.rr + 1) % 4;
            for (k, ins) in self.wheels4.iter().enumerate() {
                let Some(ws) = f.wheels.as_ref() else {
                    // no per-wheel state (the simple model): wheel 0 plays the
                    // car's single wheel inputs, the others are quiet
                    for (j, i) in ins.iter().enumerate() {
                        let Some(i) = *i else { continue };
                        let on = k == 0 && (j == 2 || (j == 1) == f.onboard);
                        if j < 2 {
                            fm.pset(i, "speed", f.speed_kmh.abs());
                            fm.pset(i, "wheel_angular_speed", ang.min(500.0));
                            fm.pset(i, "slip_ratio", (f.spin - 0.9).clamp(0.0, 1.0));
                            fm.pset(i, "nd_slip", (f.slip.abs() / 0.14 + (f.spin - 0.9).max(0.0) * 4.0).clamp(0.0, 10.0));
                            fm.pset(i, "tyre_load", 0.25);
                            fm.pset(i, "inflation", 1.0);
                            fm.pset(i, "puddle_level", 0.0);
                        } else {
                            fm.pset(i, "brake_position", f.brake);
                            fm.pset(i, "speed", f.speed_kmh.abs());
                            fm.pset(i, "wheel_angular_speed", ang.min(500.0));
                        }
                        fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
                        fm.pvol(i, if on { master * solo(if j == 2 { "brakes" } else { "wheels" }) } else { 0.0 });
                    }
                    continue;
                };
                let (om, sr, nd, load, surf) = wheel_vals(ws, k, f.speed_kmh);
                if k == 0 && dirt_on() {
                    self.dirt.step(ws, dt);
                }
                if k == 0 {
                    w0 = (om, sr, nd, load, surf);
                }
                let fresh = rr_all || k == k_now;
                for (j, i) in ins.iter().enumerate() {
                    let Some(i) = *i else { continue };
                    if fresh {
                        if j < 2 {
                            fm.pset(i, "speed", f.speed_kmh.abs());
                            fm.pset(i, "wheel_angular_speed", om);
                            fm.pset(i, "slip_ratio", sr);
                            fm.pset(i, "nd_slip", nd);
                            fm.pset(i, "tyre_load", load);
                            fm.pset(i, "surface_type", surf);
                            fm.pset(i, "brake_position", f.brake);
                            // a whole tyre (1 - puncture) and a dry track
                            // (rain - its smoothed self): the event's own
                            // defaults are 0 and -1
                            fm.pset(i, "inflation", 1.0);
                            fm.pset(i, "puddle_level", 0.0);
                            fm.pset(i, "wheel_ext_distance", d);
                            if dirt_on() {
                                fm.pset(i, "wheel_dirt", self.dirt.0[k] as f32);
                            }
                            if self.bottoming {
                                fm.pset(i, "bottoming", bot(k));
                            }
                        } else {
                            // FUN_141b9f170: brake_wear 0; disc_temp (state
                            // +0x9b0[i]) and abs for the listener's car
                            fm.pset(i, "brake_position", f.brake);
                            fm.pset(i, "wheel_angular_speed", om);
                            fm.pset(i, "speed", f.speed_kmh.abs());
                            fm.pset(i, "abs", b(f.abs_active));
                            fm.pset(i, "disc_temp", ws[k].disc_t);
                        }
                        fm.p3d(i, ws[k].pos, f.car_vel, f.car_fwd, f.car_up);
                    }
                    let on = j == 2 || (j == 1) == f.onboard;
                    fm.pvol(i, if on { master * solo(if j == 2 { "brakes" } else { "wheels" }) } else { 0.0 });
                }
            }
        }
        if let Some(i) = self.wind {
            fm.pset(i, "speed", f.speed_kmh.abs());
            fm.pset(i, "Distance", d);
            // the game: the air density, 1.2102 when there is none
            // (FUN_141ba1190), and the wind only for the listener's car on an
            // interior camera (view [2] && [3]); EVOVIEW_SND_PARTS=0: 1.0, always
            fm.pset(i, "air_pressure", if self.game_parts { 1.2102 } else { 1.0 });
            fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
            fm.pvol(i, master * solo("wind") * if self.game_parts && !f.onboard { 0.0 } else { 1.0 });
        }
        if let Some(i) = self.ambience {
            fm.pvol(i, master * solo("ambience"));
        }
        // the bodywork's suspension speed: 0.5 x the summed travel speeds,
        // smoothed at 3.2 /s (FUN_141b9e340, rate set at CarAudio +0x1a0),
        // only on an interior camera (FUN_141b9ef20)
        let susp = match (self.game_parts, f.eng) {
            (true, Some(en)) => {
                if f.onboard {
                    let k = 3.2 * dt;
                    self.susp = if k < 1.0 { self.susp + (en.susp_speed - self.susp) * k } else { en.susp_speed };
                    self.susp.clamp(0.0, 1.0)
                } else {
                    0.0
                }
            }
            _ => (f.slip.abs() * 2.0 + f.speed_kmh.abs() / 400.0).clamp(0.0, 1.0),
        };
        // the parts, each with the inputs its AudioData enum lists
        let up = b(e.up);
        let dn = b(e.dn);
        let bov = b(e.bov);
        for &(ty, i) in &self.parts {
            match ty {
                7 => {
                    fm.pset(i, "speed", f.speed_kmh.abs());
                    fm.pset(i, "Distance", d);
                    fm.pset(i, "susp_travel_speed", susp);
                }
                8 => {
                    fm.pset(i, "boost", e.boost);
                    fm.pset(i, "bov", bov);
                    fm.pset(i, "throttle_position", e.throttle);
                    fm.pset(i, "rpms", e.rpms);
                    fm.pset(i, "engine_distance", d);
                }
                9 => {
                    // the state machine's playing type (BackfireState;
                    // EVOVIEW_SND_BACKFIRE=0 or no data: 1, as before)
                    fm.pset(i, "backfire_type", bf_type);
                    fm.pset(i, "rpms", e.rpms);
                    fm.pset(i, "throttle_position", e.throttle);
                    fm.pset(i, "limiter", b(e.limiter));
                    fm.pset(i, "boost", e.boost);
                    fm.pset(i, "gear_up", up);
                    fm.pset(i, "launch_control", b(e.lc));
                    fm.pset(i, "engine_distance", d);
                }
                11 => {
                    fm.pset(i, "wheel_hub_state", if f.speed_kmh.abs() > 1.0 { 1.0 } else { 0.0 });
                }
                12 => {
                    fm.pset(i, "throttle_position", e.throttle);
                    fm.pset(i, "gear", e.gear);
                    fm.pset(i, "gear_up", up);
                    fm.pset(i, "gear_dn", dn);
                    fm.pset(i, "rpms", e.rpms);
                    fm.pset(i, "engine_distance", d);
                }
                13 => {
                    fm.pset(i, "rpms", e.rpms);
                    fm.pset(i, "throttle_position", e.throttle);
                    // FUN_141ba06c0: the engine's two (EVOVIEW_SND_DRIVELINE=0:
                    // load %, km/h to 300)
                    let (dts, tq) = driveline(f);
                    fm.pset(i, "torque", tq);
                    fm.pset(i, "drivetrain_speed", if driveline_on() { dts } else { dts.min(300.0) });
                    fm.pset(i, "gear", e.gear);
                    fm.pset(i, "gear_up", up);
                    fm.pset(i, "gear_dn", dn);
                    fm.pset(i, "engine_distance", d);
                }
                14 => {
                    fm.pset(i, "horn_sound", if f.horn { 1.0 } else { 0.0 });
                    fm.pset(i, "engine_distance", d);
                }
                _ => {}
            }
            fm.p3d(i, f.car_pos, f.car_vel, f.car_fwd, f.car_up);
            fm.pvol(i, master * solo("parts"));
        }
        if let Some(w) = self.trace.as_mut() {
            use std::io::Write;
            let (ig, st) = e.start.map_or((-1, -1), |(a, b)| (a as i32, b as i32));
            let (dts, tq) = driveline(f);
            let _ = writeln!(w, "{:.4},{:.0},{:.3},{},{},{},{},{:.3},{},{},{:.1},{:.3},{:.1},{:.3},{:.2},{:.3},{},{:.3},{:.0},{},{},{:.1},{:.2},{},{},{},{:.3},{:.3},{:.3},{},{:.3},{:.3},{:.4},{:.4}",
                self.t, e.rpms, e.throttle, e.gear, b(e.up), b(e.dn), b(e.limiter), e.boost, bov, b(e.tc), e.speed, e.brake,
                w0.0, w0.1, w0.2, w0.3, w0.4, susp, w0_disc, ig, st, tq, dts,
                b(self.hits.bottom[0] > 0.0), b(self.hits.bottom[1] > 0.0), self.hits_started,
                self.zone_vol.unwrap_or(0.0), self.snap_levels[0], self.snap_levels[1], bf_type, self.refl_v[0], self.refl_v[1],
                self.dirt.0[0], self.dirt.0[2]);
        }
        let fm = &self.fmod;
        if let Some(a) = self.ac1.as_mut() {
            let want = self.solo.as_deref();
            a.update(f, self.dirt.0.iter().sum::<f64>() as f32, dt, master, &|e| want.map_or(true, |s| e.starts_with(s)));
        }
        self.ac1_others.mix(f);
        fm.listener(f.cam_pos, f.car_vel, f.cam_fwd, f.cam_up);
        fm.update();
    }

    /// The opponents' engines this frame (before `update`, which mixes):
    /// `cars` in the race's AI order, `ear` the listener's position.
    pub fn update_ai(&mut self, cars: &[AiCar], ear: [f32; 3], dt: f32) {
        let n_max = crate::envc::var("EVOVIEW_AI_SOUND_N").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(5);
        let r_max = crate::envc::var("EVOVIEW_AI_SOUND_M").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(300.0);
        if self.ai.voices.len() != cars.len() {
            self.ai.voices.resize_with(cars.len(), AiVoice::default);
        }
        // each model's event, its bank loaded once (the player's is in);
        // the bank is read on a thread of its own and loaded once it is there
        // (banks read this frame, and whether the reader thread is gone)
        let mut inline: Vec<(String, Vec<u8>)> = Vec::new();
        let mut reader_gone = false;
        for c in cars {
            // (the usual case first, without the lowercase copy)
            if crate::ac1::is_ac1(c.model) || self.ai.events.iter().any(|e| e.0.eq_ignore_ascii_case(c.model)) {
                continue;
            }
            let m = c.model.to_ascii_lowercase();
            if m == self.model {
                println!("AI sound {m}: {}", self.engine_event.as_deref().unwrap_or("no engine event"));
                self.ai.events.push((m, self.engine_event.clone()));
                continue;
            }
            if !self.ai.asked.insert(m.clone()) {
                continue;
            }
            if self.ai.reader_dead {
                let key = format!("{SFX_DIR}{m}.bank");
                let bank = crate::pkg::Package::open_filtered(&self.pkg, &[SFX_DIR]).ok()
                    .and_then(|p| p.by_path.get(&key).copied().map(|e| p.read(e))).unwrap_or_default();
                inline.push((m, bank));
                continue;
            }
            let pkg = self.pkg.clone();
            let reader = self.ai.reader.get_or_insert_with(|| {
                let (tx, rx) = std::sync::mpsc::channel::<String>();
                let (btx, brx) = std::sync::mpsc::channel();
                // EVOVIEW_AI_BANK_READER_OFF=1: no reader thread (tests the
                // fallback below, as if it could not start)
                std::thread::Builder::new().name("ai banks".into()).spawn(move || {
                    if crate::envc::var_os("EVOVIEW_AI_BANK_READER_OFF").is_some() {
                        return;
                    }
                    let p = crate::pkg::Package::open_filtered(&pkg, &[SFX_DIR]).ok();
                    for m in rx {
                        let key = format!("{SFX_DIR}{m}.bank");
                        let bank = p.as_ref().and_then(|p| p.by_path.get(&key).copied().map(|e| p.read(e))).unwrap_or_default();
                        if btx.send((m, bank)).is_err() {
                            break;
                        }
                    }
                }).ok();
                (tx, brx)
            });
            // (a reader that could not start dropped its receiver)
            if reader.0.send(m).is_err() {
                reader_gone = true;
            }
        }
        // EVOVIEW_AI_BANK_ASYNC=0: the bank loaded blocking, in this frame
        let bank_async = crate::envc::var("EVOVIEW_AI_BANK_ASYNC").map_or(true, |v| v != "0");
        let mut k = 0;
        while k < self.ai.loading.len() {
            let (m, b) = self.ai.loading[k].clone();
            let Some(r) = self.fmod.bank_events(b) else { k += 1; continue };
            self.ai.loading.remove(k);
            let ev = match r {
                Ok(evs) => evs.into_iter().find(|e| e.ends_with("engine_ext")),
                Err(e) => {
                    eprintln!("AI sound {m}: {e}");
                    None
                }
            };
            println!("AI sound {m}: {}", ev.as_deref().unwrap_or("no engine event"));
            self.ai.events.push((m, ev));
        }
        loop {
            let Some(r) = self.ai.reader.as_ref() else { break };
            match r.1.try_recv() {
                Ok(x) => inline.push(x),
                Err(std::sync::mpsc::TryRecvError::Empty) => break,
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    reader_gone = true;
                    break;
                }
            }
        }
        for (m, bank) in std::mem::take(&mut inline) {
            if bank_async && !bank.is_empty() {
                match self.fmod.load_extra_async(&bank) {
                    Ok(b) => {
                        self.ai.loading.push((m, b));
                        continue;
                    }
                    Err(e) => eprintln!("AI sound {m}: {e} (loading it blocking)"),
                }
            }
            let ev = if bank.is_empty() {
                None
            } else {
                match self.fmod.load_extra(&bank) {
                    Ok(evs) => evs.into_iter().find(|e| e.ends_with("engine_ext")),
                    Err(e) => {
                        eprintln!("AI sound {m}: {e}");
                        None
                    }
                }
            };
            println!("AI sound {m}: {}", ev.as_deref().unwrap_or("no engine event"));
            self.ai.events.push((m, ev));
        }
        // the reader is gone: said once, and the models it never answered
        // are asked again next frame (read here, on this thread)
        if reader_gone && !self.ai.reader_dead {
            eprintln!("AI sound: the bank reader thread is gone; reading the opponents' banks on the render thread");
            self.ai.reader = None;
            self.ai.reader_dead = true;
            let (ev, ld) = (&self.ai.events, &self.ai.loading);
            self.ai.asked.retain(|m| ev.iter().any(|e| &e.0 == m) || ld.iter().any(|l| &l.0 == m));
        }
        let eager: Option<Vec<Feed>> = crate::envc::var("EVOVIEW_AI_SOUND_LAZY").map_or(false, |v| v == "0")
            .then(|| cars.iter().map(|c| c.feed()).collect());
        let feed = |k: usize| eager.as_ref().map_or_else(|| cars[k].feed(), |e| e[k]);
        let dist = |c: &AiCar| {
            let p = c.pos;
            ((p[0] - ear[0]).powi(2) + (p[1] - ear[1]).powi(2) + (p[2] - ear[2]).powi(2)).sqrt()
        };
        // EVOVIEW_SND_AI_GATE (default on): the game's gate (S FUN_141b9f5b0
        // / D FUN_141d785e0): a car plays while it is under 2000 m from the
        // listener and its rank (+0x210 S / +0x220 D, FUN_140b50790: every
        // car, the listener's own included, by distance from the listener,
        // 0 nearest) is 6 or less; stopped as soon as it is not. (The 35 %
        // fade by +0x16c is dead code: nothing but the constructor writes
        // it.) =0: the nearest EVOVIEW_AI_SOUND_N (5) within
        // EVOVIEW_AI_SOUND_M (300 m), a playing car counted 20% nearer, a
        // second's grace, as before
        let gate = snd_on("EVOVIEW_SND_AI_GATE");
        let rank: Vec<(f32, usize)> = if gate {
            let pp = self.player_pos;
            let pd = ((pp[0] - ear[0]).powi(2) + (pp[1] - ear[1]).powi(2) + (pp[2] - ear[2]).powi(2)).sqrt();
            let mut all: Vec<(f32, Option<usize>)> = cars.iter().enumerate().map(|(k, c)| (dist(c), Some(k))).collect();
            all.push((pd, None));
            all.sort_by(|a, b| a.0.total_cmp(&b.0));
            all.into_iter().take(7).filter_map(|(d, k)| k.filter(|_| d < 2000.0).map(|k| (d, k))).collect()
        } else {
            // the nearest n, a playing car counted 20% nearer (hysteresis)
            let mut rank: Vec<(f32, usize)> = cars.iter().enumerate()
                .map(|(k, c)| (dist(c) * if self.ai.voices[k].inst.is_some() { 0.8 } else { 1.0 }, k))
                .filter(|(d, _)| *d < r_max)
                .collect();
            rank.sort_by(|a, b| a.0.total_cmp(&b.0));
            rank.truncate(n_max);
            rank
        };
        let grace = if gate { 0.0 } else { 1.0 };
        // EVOVIEW_AI_VOLUME: the opponents against the player's car (1 = the game's mix)
        // (default: the game's mix, `ai_gain`; 1 with EVOVIEW_SND_MIX=0)
        let gain = crate::envc::var("EVOVIEW_AI_VOLUME").ok().and_then(|v| v.parse::<f32>().ok()).unwrap_or(self.ai_gain);
        let master = if self.muted { 0.0 } else { self.volume * gain };
        // the AC1 ones among the nearest, in their own system
        let t0 = std::time::Instant::now();
        let mut all: Vec<&str> = cars.iter().map(|c| c.model).filter(|m| crate::ac1::is_ac1(m)).collect();
        all.sort_unstable();
        all.dedup();
        let near: Vec<(usize, &str)> = rank.iter().map(|r| (r.1, cars[r.1].model)).filter(|n| crate::ac1::is_ac1(n.1)).collect();
        self.ac1_others.begin(self.pkg.parent().unwrap_or(Path::new(".")), self.ac1.as_ref(), &all, &near, self.wav.as_deref());
        for (k, _) in &near {
            self.ac1_others.car(self.ac1.as_ref(), *k, || feed(*k), dt, master);
        }
        self.ac1_others.worst = self.ac1_others.worst.max(t0.elapsed().as_secs_f32() * 1000.0);
        let fm = &self.fmod;
        for (k, c) in cars.iter().enumerate() {
            if crate::ac1::is_ac1(c.model) {
                continue;
            }
            let v = &mut self.ai.voices[k];
            let want = rank.iter().any(|r| r.1 == k);
            v.out_t = if want { 0.0 } else { v.out_t + dt };
            if v.out_t > grace {
                if let Some(i) = v.inst.take() {
                    fm.stop_release(i);
                    self.ai.stops += 1;
                }
            }
            if want && v.inst.is_none() {
                if let Some(e) = self.ai.events.iter().find(|e| e.0.eq_ignore_ascii_case(c.model)).and_then(|e| e.1.as_deref()) {
                    v.inst = fm.spawn(e);
                    v.eng = EngState { old_last: c.gear(), ..EngState::default() };
                    self.ai.starts += 1;
                }
            }
            let Some(i) = v.inst else { continue };
            let f = &feed(k);
            let e = engine_vals(f, &mut v.eng, dt, self.game_eng);
            engine_params(fm, i, f, &e, dist(c), master);
        }
        // EVOVIEW_AI_SND_LOG=1: the live voices twice a second
        if crate::envc::var_os("EVOVIEW_AI_SND_LOG").is_some() {
            self.ai.log_t -= dt;
            if self.ai.log_t <= 0.0 {
                self.ai.log_t = 0.5;
                let live: Vec<String> = cars.iter().zip(&self.ai.voices).filter(|(_, v)| v.inst.is_some())
                    .map(|(c, _)| {
                        let f = c.feed();
                        format!("{} {:.0}m {:.0}rpm thr {:.2} load {:.0}% g{} {:.0}km/h", c.name, dist(c), f.rpm, f.throttle, f.load_pct, f.gear, f.speed_kmh)
                    })
                    .collect();
                if !all.is_empty() {
                    let o = &self.ac1_others;
                    println!("AISND AC1 {} live (starts {} stops {}), longest frame {:.2} ms", o.live(), o.starts, o.stops, o.worst);
                }
                println!("AISND {} live (starts {} stops {}): {}", live.len(), self.ai.starts, self.ai.stops, live.join(" | "));
            }
        }
    }

    /// What an AC1 car's graphics script plays this frame (carfx.rs), before
    /// `update`; None: the script is gone.
    pub fn script(&mut self, g: Option<&crate::carfx::CarFx>, car: glam::Mat4, vel: [f32; 3], inside: bool) {
        let k = if self.muted { 0.0 } else { self.volume };
        match (self.ac1.as_mut(), g) {
            (Some(a), Some(g)) => a.update_script(&g.frame.sounds, &g.params, car, vel, inside, k),
            (Some(a), None) => a.drop_script(),
            _ => {}
        }
    }

    pub fn stop_all(&self) {
        if let Some(a) = self.ac1.as_ref() {
            a.stop();
        }
        for i in [self.engine_ext, self.engine_int, self.wheel_ext, self.wheel_int, self.brakes, self.wind, self.ambience]
            .into_iter().flatten().chain(self.parts.iter().map(|p| p.1)).chain(self.ai.voices.iter().filter_map(|v| v.inst))
            .chain(self.wheels4.iter().flat_map(|w| w.iter().flatten().copied())).chain(self.hit_inst.iter().copied())
            .chain(self.zones.iter().filter_map(|z| z.1)).chain(self.refl.iter().flatten().copied()) {
            self.fmod.stop(i);
        }
        self.fmod.update();
    }
}

/// `--sound-test <model> --pkg content.kspkg [--wav out.wav]`: a scripted
/// drive rendered offline - idle, a full-throttle pull through the gears,
/// lift, brake - so the mix can be checked without speakers.
pub fn sound_test(pkg: &Path, model: &str, out: &Path) {
    let mut s = match CarSound::new(pkg, model, &[], None, Some(out)) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{e}");
            return;
        }
    };
    // one FMOD block per update (1024 frames at 48 kHz)
    let dt = s.fmod.block_seconds();
    let gears = [3.3f32, 2.1, 1.5, 1.15, 0.95];
    let (fd, r) = (3.7f32, 0.32f32);
    let mut v = 0.0f32; // m/s
    let mut gear = 1i32;
    let mut t = 0.0f32;
    let car = [0.0f32, 0.5, 0.0];
    while t < 16.0 {
        let phase_throttle = if t < 2.0 { 0.0 } else if t < 11.0 { 1.0 } else { 0.0 };
        let brake = if t > 12.0 && t < 15.0 { 1.0 } else { 0.0 };
        let ratio = gears[(gear - 1) as usize] * fd;
        let mut rpm = (v / r * 60.0 / std::f32::consts::TAU * ratio).max(900.0);
        if t >= 2.0 && t < 11.0 && v < 3.0 {
            rpm = rpm.max(3500.0);
        }
        if rpm > 6800.0 && (gear as usize) < gears.len() {
            gear += 1;
        } else if gear > 1 && rpm < 2500.0 && phase_throttle < 0.5 {
            gear -= 1;
        }
        let acc = phase_throttle * 9.0 / ratio.max(1.0) * 3.0 - brake * 9.0 - 0.02 * v;
        v = (v + acc * dt).max(0.0);
        let f = Feed {
            rpm: rpm.min(7000.0),
            throttle: phase_throttle,
            brake,
            gear,
            speed_kmh: v * 3.6,
            torque: if phase_throttle > 0.0 { 420.0 } else { -60.0 },
            load_pct: if phase_throttle > 0.0 { 100.0 } else { -25.0 },
            boost: if phase_throttle > 0.0 { (rpm / 4500.0).min(1.0) * 1.1 } else { 0.0 },
            limiter: rpm >= 6990.0,
            slip: 0.0,
            spin: 0.3,
            grip: 1.0,
            load: 0.5,
            wheel_radius: r,
            car_pos: car,
            car_vel: [0.0, 0.0, -v],
            car_fwd: [0.0, 0.0, -1.0],
            car_up: [0.0, 1.0, 0.0],
            // a chase camera 6 m behind
            cam_pos: [0.0, 1.8, 6.0],
            cam_fwd: [0.0, -0.2, -1.0],
            cam_up: [0.0, 1.0, 0.0],
            ..Default::default()
        };
        s.update(&f, dt);
        t += dt;
    }
    s.stop_all();
    s.fmod.release();
    println!("sound test: {} written", out.display());
}

/// `--sound-levels <model> --pkg content.kspkg [--redline rpm] [--inside]
/// [--wav out.wav]`: the car standing, its engine held at 30, 60 and 90 % of
/// the redline with no, half and full throttle for 1.5 s each, then its horn
/// and its limiter,
/// 6 m behind it or in the cockpit; prints when each part is, for comparing
/// cars' levels and pitch in the file.
pub fn level_test(pkg: &Path, model: &str, redline: f32, inside: bool, out: &Path) {
    let mut s = match CarSound::new(pkg, model, &[], None, Some(out)) {
        Ok(s) => s,
        Err(e) => return eprintln!("{e}"),
    };
    s.fmod.load_samples();
    // (the car alone)
    if let Some(a) = s.ambience.take() {
        s.fmod.stop(a);
    }
    let dt = s.fmod.block_seconds();
    let mut t = 0.0f32;
    let parts = [0.3f32, 0.6, 0.9].iter().flat_map(|r| [0.0f32, 0.5, 1.0].map(|g| (*r, g, false))).chain([(0.12, 0.0, true), (1.0, 1.0, false)]);
    for (r, gas, horn) in parts {
        let (t0, rpm) = (t, r * redline);
        while t < t0 + 1.5 {
            let eng = EngSnd { gas, running: true, live: true, ign_on: true, limiter_rpm: redline, ..Default::default() };
            let f = Feed {
                rpm, throttle: gas, gear: 1, load_pct: if gas > 0.0 { gas * 100.0 } else { -25.0 }, torque: 300.0 * gas - 40.0,
                grip: 1.0, wheel_radius: 0.32, horn, eng: Some(eng), onboard: inside,
                car_pos: [0.0, 0.5, 0.0], car_fwd: [0.0, 0.0, -1.0], car_up: [0.0, 1.0, 0.0],
                cam_pos: if inside { [0.0, 1.0, 0.0] } else { [0.0, 1.8, 6.0] }, cam_fwd: [0.0, -0.1, -1.0], cam_up: [0.0, 1.0, 0.0],
                ..Default::default()
            };
            s.update(&f, dt);
            t += dt;
        }
        println!("LEVEL {} {t0:.3} {t:.3} | rpm {rpm:.0} throttle {gas}", if horn { "horn".into() } else { format!("{:.0}%/{gas}", r * 100.0) });
    }
    s.stop_all();
    s.fmod.release();
}

/// `--replay-sound <file.rpy> --pkg content.kspkg [--car n] [--time t]
/// [--secs s] [--wav out.wav]`: a replay's sound as the viewer plays it -
/// car n from a chase position 6 m behind, the nearest others as voices -
/// rendered offline, with the watched car's rpm logged once a second.
pub fn replay_sound_test(pkg: &Path, rep: &crate::replay::Replay, car: usize, t0: f32, secs: f32, out: &Path) {
    // EVOVIEW_REPLAY_SOUND_CARS=id1,id2: these models instead (a recording heard
    // as AC1 cars)
    let own: Vec<String> = crate::envc::var("EVOVIEW_REPLAY_SOUND_CARS").unwrap_or_default().split(',').filter(|s| !s.is_empty()).map(str::to_string).collect();
    let name = |k: usize| if own.is_empty() { rep.cars.get(k).and_then(|c| c.model.clone()) } else { rep.cars.get(k).map(|_| own[k % own.len()].clone()) };
    let Some(model) = name(car) else {
        eprintln!("no car {car}");
        return;
    };
    let names: Vec<String> = (0..rep.cars.len()).map(|k| name(k).unwrap_or_default()).collect();
    let mut s = match CarSound::new(pkg, &model, &[], None, Some(out)) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{e}");
            return;
        }
    };
    let dt = s.fmod.block_seconds();
    let (mut t, mut log) = (t0, t0);
    while t < t0 + secs {
        let mut f = replay_feed(rep, car, t).unwrap_or_default();
        let fwd = glam::Vec3::from(f.car_fwd);
        f.cam_pos = (glam::Vec3::from(f.car_pos) - fwd * 6.0 + glam::Vec3::Y * 1.5).to_array();
        f.cam_fwd = fwd.to_array();
        f.cam_up = [0.0, 1.0, 0.0];
        let feeds: Vec<Option<Feed>> = (0..rep.cars.len()).map(|k| if k == car { None } else { replay_feed(rep, k, t) }).collect();
        let cars: Vec<AiCar> = names.iter().zip(&feeds).map(|(m, fd)| AiCar {
            name: "", model: m,
            pos: fd.map_or([0.0, -1.0e6, 0.0], |x| x.car_pos),
            src: AiSrc::Feed(fd.unwrap_or_default()),
        }).collect();
        s.update_ai(&cars, f.cam_pos, dt);
        s.update(&f, dt);
        if t >= log {
            log += 1.0;
            let live = s.ai.voices.iter().filter(|v| v.inst.is_some()).count() + s.ac1_others.live();
            let near = feeds.iter().flatten().map(|x| glam::Vec3::from(x.car_pos).distance(glam::Vec3::from(f.cam_pos))).fold(f32::INFINITY, f32::min);
            println!("  t {t:6.1}  {:5.0} rpm  g{}  {:3.0} km/h  thr {:.2}  ({live} other engine(s), nearest {near:.0} m)", f.rpm, f.gear, f.speed_kmh, f.throttle);
        }
        t += dt;
    }
    s.stop_all();
    s.fmod.release();
    println!("replay sound: {} written", out.display());
}

/// Numeric cross-checks of the car sound's inputs against the game's
/// functions, transcribed by hand from the 20260907 decompile (addresses in
/// each test) - SOUND_PARITY.md has the table.
#[cfg(test)]
mod soundxc {
    use super::*;

    fn eng(limiter_rpm: f32) -> EngSnd {
        EngSnd { gas: 0.7, running: true, limiter_rpm, cycles: 60, live: true, ign_on: true, ..Default::default() }
    }

    /// FUN_141b9f290: GEAR = (float) state+700, the gear index (0 R, 1 N,
    /// 2 first; the FMOD parameter runs 0..8)
    #[test]
    fn gear_is_the_game_index() {
        let mut st = EngState::default();
        // (past the ignition's 0.1 s at 1: the 20261209 gear gate)
        for _ in 0..20 {
            engine_vals(&Feed { eng: Some(eng(7000.0)), ..Default::default() }, &mut st, 0.01, true);
        }
        for (g, want) in [(-1, 0.0), (0, 1.0), (1, 2.0), (6, 7.0)] {
            let f = Feed { gear: g, eng: Some(eng(7000.0)), ..Default::default() };
            assert_eq!(engine_vals(&f, &mut st, 0.01, true).gear, want);
        }
        // the old input: the gear number, neutral and reverse at 0
        let f = Feed { gear: -1, ..Default::default() };
        assert_eq!(engine_vals(&f, &mut EngState::default(), 0.01, false).gear, 0.0);
    }

    /// FUN_141b9e3f0: a change starts a 0.1 s pulse (+0x2e8) when none runs;
    /// up = old < new; into neutral counts
    #[test]
    fn gear_pulse() {
        let mut p = GearPulse::default();
        assert_eq!(p.step(2, 0.01), (false, false));
        let mut n = 0;
        for k in 0..30 {
            let (u, d) = p.step(if k < 5 { 3 } else { 4 }, 0.01);
            assert!(!d);
            n += u as i32;
        }
        // 0.1 s at 0.01 s a frame (the change to 4 at k = 5 falls inside
        // the pulse and is dropped)
        assert!((10..=11).contains(&n), "{n}");
        let (u, d) = p.step(1, 0.01);
        assert!(!u && d);
    }

    /// FUN_141b9fb30, worked through by hand: lim 7000 rpm, timed, 60
    /// cycles (hold 1/60 s), tau 0, gas 0.7
    #[test]
    fn audio_throttle_at_the_limiter() {
        let e = eng(7000.0);
        let mut a = AudioThrottle::default();
        let dt = 0.01;
        // under the 300 rpm window: the gas
        assert_eq!(a.step(5000.0, 0.7, &e, dt), (0.7, false));
        // in the window, not latched: the gas
        assert_eq!(a.step(6800.0, 0.7, &e, dt), (0.7, false));
        // at the limit, rising, but came up from under the window (+0x38a):
        // still the gas; the flag latches; the timer runs 0.01 s
        assert_eq!(a.step(7000.0, 0.7, &e, dt), (0.7, true));
        // falling inside the window: 0, and the timer reaches the hold
        assert_eq!(a.step(6950.0, 0.7, &e, dt), (0.0, false));
        // rising again inside the window: 1
        assert_eq!(a.step(6990.0, 0.7, &e, dt), (1.0, false));
        // under the window: the latch lets go, the gas again
        assert_eq!(a.step(6500.0, 0.7, &e, dt), (0.7, false));
    }

    /// FUN_141b9fb30 hysteretic: the flag holds until hysteresis_RPM under
    #[test]
    fn audio_limiter_hysteretic() {
        let e = EngSnd { hysteretic: true, hyst_rpm: 200.0, ..eng(7000.0) };
        let mut a = AudioThrottle::default();
        assert!(a.step(7001.0, 1.0, &e, 0.01).1);
        assert!(a.step(6850.0, 1.0, &e, 0.01).1);
        assert!(!a.step(6790.0, 1.0, &e, 0.01).1);
    }

    /// FUN_141b9fb30: f += dt / (dt + tau) (target - f), tau = f63 / 1000
    #[test]
    fn audio_throttle_smoothing() {
        let e = EngSnd { tau_ms: 100.0, ..eng(7000.0) };
        let mut a = AudioThrottle::default();
        let (t, _) = a.step(3000.0, 1.0, &e, 0.01);
        assert!((t - 0.01 / 0.11).abs() < 1e-6, "{t}");
        assert!((RPM_W - std::f32::consts::PI / 30.0).abs() < 1e-6);
    }

    /// FUN_142223700: boost = car+0xe10 / car+0xdf0 (the summed boost over
    /// max_turbo_boost); FUN_14237cf20: bov = (1 - gas) x boost > bovThreshold;
    /// FUN_141b9f290: rpms at least 500 while running, throttle 0 when not
    #[test]
    fn boost_bov_rpm() {
        let mut st = EngState::default();
        let e = EngSnd { boost: 0.8, max_boost: 1.6, gas: 0.2, bov_threshold: 0.3, ..eng(7000.0) };
        let v = engine_vals(&Feed { rpm: 300.0, eng: Some(e), ..Default::default() }, &mut st, 0.01, true);
        assert_eq!(v.boost, 0.5);
        assert!(v.bov);
        assert_eq!(v.rpms, 500.0);
        let e2 = EngSnd { gas: 0.7, max_boost: 0.0, running: false, ..e };
        let v = engine_vals(&Feed { rpm: 300.0, eng: Some(e2), ..Default::default() }, &mut st, 0.01, true);
        assert_eq!(v.boost, 0.0);
        assert!(!v.bov);
        assert_eq!((v.rpms, v.throttle), (300.0, 0.0));
    }

    /// FUN_141ba0810: tyre_load = Fz_i / max(sum Fz, 0.01); slip_ratio =
    /// |sr| to 1; nd_slip to 10, 0 under 1 m/s and 8 rad/s
    #[test]
    fn wheel_inputs() {
        let w = |fz: f32, om: f32, sr: f32, nd: f32| WheelSnd { fz, omega: om, sr, nd, kind: 2, pos: [0.0; 3], disc_t: 400.0, ..Default::default() };
        let ws = [w(3000.0, -50.0, -1.4, 12.0), w(3000.0, 50.0, 0.1, 0.5), w(2000.0, 5.0, 0.0, 3.0), w(2000.0, 50.0, 0.0, 0.0)];
        let (om, sr, nd, load, surf) = wheel_vals(&ws, 0, 100.0);
        assert_eq!((om, sr, nd, surf), (50.0, 1.0, 10.0, 2.0));
        assert!((load - 0.3).abs() < 1e-6);
        // parked: no slip noise from a still wheel
        assert_eq!(wheel_vals(&ws, 2, 2.0).2, 0.0);
        // a moving wheel at walking pace still counts
        assert_eq!(wheel_vals(&ws, 1, 2.0).2, 0.5);
        let none = [WheelSnd::default(); 4];
        assert_eq!(wheel_vals(&none, 0, 0.0).3, 0.0);
    }

    /// AudioSettingsData f2 VolumesData -> VCAs (FUN_141b82410), opponent
    #[test]
    fn game_volume_settings() {
        let mut vols = Vec::new();
        for (f, x) in [(1u8, 0.15f32), (2, 0.8), (4, 0.6), (6, 0.7), (12, 0.65), (13, 0.5), (16, 1.0)] {
            // (the tag as a varint: field 16 takes two bytes)
            let tag = (f as u16) << 3 | 5;
            if tag < 0x80 {
                vols.push(tag as u8);
            } else {
                vols.extend_from_slice(&[(tag & 0x7f) as u8 | 0x80, (tag >> 7) as u8]);
            }
            vols.extend_from_slice(&x.to_le_bytes());
        }
        // f15 opponent_horn (a varint)
        vols.extend_from_slice(&[15 << 3, 1]);
        let mut d = vec![0x0a, 3, b'a', b'b', b'c', 0x12, vols.len() as u8];
        d.extend_from_slice(&vols);
        d.extend_from_slice(&[0xa0, 0x06, 0x03]);
        let (v, opp) = game_volumes(&d).unwrap();
        let get = |n: &str| v.iter().find(|x| x.0 == n).unwrap().1;
        assert_eq!(get("vca:/vca_engineEXT"), 0.8);
        assert_eq!(get("vca:/vca_engineINT"), 0.0);
        assert_eq!(get("vca:/vca_wheel"), 0.6);
        assert_eq!(get("vca:/vca_parts"), 0.7);
        assert_eq!(get("vca:/vca_bodywork"), 0.5);
        assert_eq!(get("vca:/vca_traffic"), 1.0);
        assert_eq!(opp, 0.65);
        // the main volume is not a VCA
        assert!(v.iter().all(|x| x.0 != "vca:/vca_main"));
        assert!(game_volumes(&[0xff]).is_none());
    }

    /// 20261209 FUN_141d730b0 (= 20260907 FUN_141b9ba50), worked through
    /// by hand at 1/32 s a frame (exact in binary): flags bit 0 cranking,
    /// bit 1 live, bit 2 ignition on
    #[test]
    fn ignition_and_starter() {
        let dt = 1.0 / 32.0;
        // a session start with the engine running: ignition 1 for frames
        // 0..4 (its timer 0, 1/32 .. 4/32 when checked < 0.1), then 2;
        // the starter 2 throughout
        let mut s = IgnState::default();
        let seq: Vec<(u8, u8)> = (0..7).map(|_| s.step(6, dt)).collect();
        assert_eq!(seq, vec![(1, 2), (1, 2), (1, 2), (1, 2), (1, 2), (2, 2), (2, 2)]);
        // a cold start: the key on, engine down - starter 3 for 4 frames
        // (0.1 s) then 0
        let mut s = IgnState::default();
        let st: Vec<u8> = (0..6).map(|_| s.step(4, dt).1).collect();
        assert_eq!(st, vec![3, 3, 3, 3, 0, 0]);
        // cranking: 1; let go without a start: 3 for 0.1 s from the last
        // cranking frame's reset (its timer then at 1/32), then 0
        let st: Vec<u8> = (0..3).map(|_| s.step(5, dt).1).collect();
        assert_eq!(st, vec![1, 1, 1]);
        let st: Vec<u8> = (0..5).map(|_| s.step(4, dt).1).collect();
        assert_eq!(st, vec![3, 3, 3, 0, 0]);
        // cranks, catches: 2; dies: 3 (timer reset by the last frame's
        // live) for 0.1 s, then 0; the ignition stays 2
        s.step(5, dt);
        assert_eq!(s.step(6, dt), (2, 2));
        let st: Vec<(u8, u8)> = (0..6).map(|_| s.step(4, dt)).collect();
        assert_eq!(st, vec![(2, 3), (2, 3), (2, 3), (2, 3), (2, 0), (2, 0)]);
        // the key off: 0; on again: 1 for 0.1 s
        assert_eq!(s.step(0, dt).0, 0);
        assert_eq!(s.step(4, dt).0, 1);
    }

    /// FUN_141d782a0: gear 0 (and no gear pulse, FUN_141d78f80) until the
    /// ignition and the starter both read 2
    #[test]
    fn gear_gated_until_started() {
        let mut st = EngState::default();
        let cold = EngSnd { live: false, ign_on: true, running: false, ..eng(7000.0) };
        let f = Feed { gear: 1, eng: Some(cold), ..Default::default() };
        let v = engine_vals(&f, &mut st, 0.01, true);
        assert_eq!((v.gear, v.start), (0.0, Some((1, 3))));
        // a change while gated starts no pulse
        let f2 = Feed { gear: 2, ..f };
        let v = engine_vals(&f2, &mut st, 0.01, true);
        assert!(!v.up && !v.dn && v.gear == 0.0);
        // started: past the ignition's 0.1 s the gear reads through
        let run = Feed { gear: 2, eng: Some(eng(7000.0)), ..Default::default() };
        for _ in 0..15 {
            engine_vals(&run, &mut st, 0.01, true);
        }
        let v = engine_vals(&run, &mut st, 0.01, true);
        assert_eq!((v.gear, v.start), (3.0, Some((2, 2))));
        // no engine state (a replay): the old fixed ignition, no gate
        let v = engine_vals(&Feed { gear: 1, ..Default::default() }, &mut EngState::default(), 0.01, true);
        assert_eq!((v.gear, v.start), (2.0, None));
    }

    /// FUN_1422dff90: +0x1250 = (w_e - w_e') (i_eng gear^2) / dt x gear,
    /// i.e. the engine side's speed step (the step's d_eng) over dt times
    /// its inertia through the gear; FUN_141b9f290 sends it and the shaft
    /// speed raw
    #[test]
    fn driveline_torque_and_shaft_speed() {
        let mut t = crate::evophys::Torsion::default();
        t.stiffness = 3000.0;
        t.damping = 0.2;
        let (dt, i_eng, gear) = (0.003f64, 0.25f64, 3.1f32);
        for k in 0..20 {
            let (d_eng, _) = t.step(dt, false, 400.0, 100.0 * k as f64, 2.0, i_eng, gear, 3.5, 0.0, false);
            let want = d_eng / dt * i_eng * (gear * gear) as f64;
            assert!((t.torque - want).abs() <= 1e-9 * want.abs().max(1.0), "{k}: {} vs {want}", t.torque);
        }
        assert!(t.torque != 0.0);
        t.reset();
        assert_eq!(t.torque, 0.0);
        let e = EngSnd { drive_torque: -35.0, shaft_speed: 120.0, ..eng(7000.0) };
        let f = Feed { speed_kmh: 150.0, load_pct: 80.0, eng: Some(e), ..Default::default() };
        if driveline_on() {
            assert_eq!(driveline(&f), (120.0, -35.0));
        }
        assert_eq!(driveline(&Feed { eng: None, ..f }), (150.0, 80.0));
    }

    fn wall(at: [f32; 3], n: [f32; 3], kmh: f32) -> Contact {
        Contact { group: 2, body: true, at, n, kmh }
    }

    /// FUN_141b9cd10 / FUN_141b9e3f0: hits, scrapes and the bottoming
    #[test]
    fn hits_scrapes_bottoming() {
        let v = [0.0, 0.0, 30.0];
        let mut h = Hits::default();
        // head on into a wall (normal against the velocity: 180 deg)
        let c = wall([0.0; 3], [0.0, 0.0, -1.0], 40.0);
        assert_eq!(h.contact(&c, [0.0, 0.3, 2.0], v), Some(0));
        assert_eq!(h.slots[0], HitSlot { ty: 2, scraping: false, timer: 0.0, value: 40.0, local: [0.0, 0.3, 2.0] });
        // the same spot inside the 0.3 s cooldown: dropped; 0.6 m along:
        // a young slot with a like speed is not within 0.5 m - a new one
        assert_eq!(h.contact(&c, [0.2, 0.3, 2.0], v), None);
        assert_eq!(h.contact(&c, [0.6, 0.3, 2.0], v), Some(1));
        // under 0.1 km/h: nothing
        assert_eq!(h.contact(&wall([0.0; 3], [0.0, 0.0, -1.0], 0.05), [3.0, 0.0, 0.0], v), None);
        // glancing (normal across the velocity: 90 deg, < 20 km/h, track):
        // a scrape; while it plays another only keeps it going
        let g = wall([0.0; 3], [1.0, 0.0, 0.0], 3.0);
        assert_eq!(h.contact(&g, [0.9, 0.3, 0.0], v), Some(2));
        assert!(h.slots[2].scraping);
        h.slots[2].timer = 0.25;
        assert_eq!(h.contact(&g, [0.9, 0.3, -1.0], v), None);
        assert_eq!(h.slots[2].timer, 0.0);
        // a car (group 4 / 8 -> type 3), a glancing one is a hit, not a scrape
        let car = Contact { group: 4, body: true, at: [0.0; 3], n: [1.0, 0.0, 0.0], kmh: 5.0 };
        h.cool = 0.0;
        assert_eq!(h.contact(&car, [-0.9, 0.3, -1.5], v).map(|k| h.slots[k].ty), Some(3));
        // the floor: bottoming only, front for a point ahead of the origin
        let fl = Contact { group: 1, body: false, at: [0.0; 3], n: [0.0, 1.0, 0.0], kmh: 1.0 };
        assert_eq!(h.contact(&fl, [0.0, -0.1, 1.2], v), None);
        assert_eq!(h.bottom, [1.0, 0.0]);
        assert_eq!(h.contact(&fl, [0.0, -0.1, -1.2], v), None);
        assert_eq!(h.bottom, [1.0, 1.0]);
        // a track contact off the body: dropped
        assert_eq!(h.contact(&Contact { body: false, ..c }, [5.0, 0.0, 5.0], v), None);
        // ageing: hits go after 0.2 s, the scrape after 0.3 s; the
        // bottoming at 15 /s (on for under 1/15 s)
        // (1/16 s a frame, exact in binary)
        let mut freed = Vec::new();
        for _ in 0..4 {
            freed.extend(h.step(0.0625, |_| true));
        }
        assert_eq!(h.bottom, [0.0, 0.0]);
        freed.sort();
        assert_eq!(freed, vec![0, 1, 3]);
        assert_eq!(h.step(0.0625, |_| true), vec![2]);
        assert!(h.slots.iter().all(|s| s.ty == 0));
        // an event that has stopped frees its slot at once
        h.cool = 0.0;
        let k = h.contact(&c, [0.0, 0.3, 2.0], v).unwrap();
        assert_eq!(h.step(0.01, |_| false), vec![k]);
    }

    /// the pool is six: all young, a seventh distinct hit has no slot
    #[test]
    fn hit_pool_of_six() {
        let mut h = Hits::default();
        let v = [0.0, 0.0, 30.0];
        for k in 0..6 {
            h.cool = 0.0;
            let c = wall([0.0; 3], [0.0, 0.0, -1.0], 30.0 + 25.0 * k as f32);
            assert_eq!(h.contact(&c, [k as f32, 0.0, 2.0], v), Some(k));
        }
        h.cool = 0.0;
        assert_eq!(h.contact(&wall([0.0; 3], [0.0, 0.0, -1.0], 400.0), [9.0, 0.0, 2.0], v), None);
        // one older than 1 s is taken over
        h.slots[4].timer = 1.5;
        h.cool = 0.0;
        assert_eq!(h.contact(&wall([0.0; 3], [0.0, 0.0, -1.0], 400.0), [9.0, 0.0, 2.0], v), Some(4));
    }

    fn bf_cfg(prob: f32) -> crate::fxdata::Backfire {
        crate::fxdata::Backfire { high_rpms: 6000.0, low_rpms: 3000.0, min_rpms: 1500.0, high_rate: 1000.0, blip_time: 0.3,
                                  delay: 0.2, variation: 0.0, time: 0.5, audio_prob: [prob; 5], ..Default::default() }
    }

    /// The backfire state machine (FUN_141b91cb0 and its states) against a
    /// hand trace: on the gas, a lift: onCoast (the rpm rate is 0 - the idle
    /// reset clears its clock every frame - and the multiplier still the
    /// constructor's 0) -> onWaiting -> a type 2 launch the frame its clock
    /// passes 0 x delay; it plays `time` (multiplier 1 with no variation),
    /// then resets. A probability of 0 never launches (KO).
    #[test]
    fn soundxc_backfire_lift_off() {
        let c = bf_cfg(100.0);
        let mut b = BackfireState::default();
        let dt = 0.01;
        let mut seen = Vec::new();
        for k in 0..100 {
            let gas = if k < 20 { 1.0 } else { 0.0 };
            b.step(&c, 7000.0, gas, 3, false, dt);
            seen.push((b.st, b.playing));
        }
        // k 0 resting -> gas; 20 lift (gas -> coast); 21 coast -> waiting;
        // 22 the wait clock to dt; 23 launch 2 -> playing
        assert_eq!(seen[0].0, 1);
        assert_eq!(seen[20], (2, 0));
        assert_eq!(seen[21], (3, 0));
        assert_eq!(seen[22], (3, 0));
        assert_eq!(seen[23], (0, 2));
        // 0.5 s at x1 (resting): ~50 frames, then the reset
        let last = seen.iter().rposition(|s| s.1 == 2).unwrap();
        assert!((72..=74).contains(&last), "{last}");
        assert_eq!(seen[99].1, 0);
        assert_eq!(b.launches, 1);
        // KO: no launch at 0 %
        let c0 = bf_cfg(0.0);
        let mut b = BackfireState::default();
        for k in 0..100 {
            b.step(&c0, 7000.0, if k < 20 { 1.0 } else { 0.0 }, 3, false, dt);
            assert_eq!(b.playing, 0);
        }
        assert_eq!(b.launches, 0);
        // the upshift at full gas over high_rpms: type 4 (onGas)
        let mut b = BackfireState::default();
        b.step(&c, 7000.0, 1.0, 3, false, dt);
        b.step(&c, 7000.0, 1.0, 3, false, dt);
        b.step(&c, 7000.0, 1.0, 4, false, dt);
        assert_eq!(b.playing, 4);
    }

    /// onGas (S FUN_141b91f50, D 0x141d64e30) with the limiter cutting
    /// (+0x294 set): the rpm on the gas follows, the rpm rate holds; hand
    /// values: gas from rest at 5000 rpm, +100 rpm a 0.01 s frame
    #[test]
    fn soundxc_backfire_rate_holds_on_cut() {
        let c = bf_cfg(100.0);
        let mut b = BackfireState::default();
        let dt = 0.01;
        // a backfire still playing (else the idle reset clears the rate's
        // clock every frame, FUN_141b92280)
        b.timer = 10.0;
        b.mult = 1.0;
        // frame 0: resting -> onGas; frame 1: the rate clock starts (0);
        // frame 2: (5200 - 5100) / 0.02 = 5000 rpm/s
        b.step(&c, 5000.0, 1.0, 3, false, dt);
        b.step(&c, 5100.0, 1.0, 3, false, dt);
        assert_eq!(b.rate, 0.0);
        b.step(&c, 5200.0, 1.0, 3, false, dt);
        assert!((b.rate - 5000.0).abs() < 1.0, "{}", b.rate);
        // the cut: rpm40 moves, the rate and its clock stay
        b.step(&c, 5250.0, 1.0, 3, true, dt);
        assert_eq!(b.rpm40, 5250.0);
        assert!((b.rate - 5000.0).abs() < 1.0, "{}", b.rate);
        assert!((b.t30 - 0.02).abs() < 1e-6, "{}", b.t30);
        // the cut off again: the clock resumes from where it stopped,
        // (5400 - 5100) / 0.03 = 10000 rpm/s
        b.step(&c, 5400.0, 1.0, 3, false, dt);
        assert!((b.rate - 10000.0).abs() < 1.0, "{}", b.rate);
    }

    /// The tyre's dirt step (S FUN_1423740c0, D 0x142625cf0) by hand:
    /// grass (dirtAdditiveK 1) at 30 m/s for 1 s: 30 x 0.01 = 0.3; the road
    /// (k 0) cleans 30 x 0.009 = 0.27 a second, down to 0; the 5 cap is
    /// tested before the add (one step may pass it); k > 0 never cleans
    #[test]
    fn soundxc_wheel_dirt() {
        let w = |k: f32, v: f32| WheelSnd { dirt_k: k, tread: v, ..Default::default() };
        let mut d = WheelDirt::default();
        let grass = [w(1.0, 30.0), w(1.0, 30.0), w(0.0, 30.0), w(0.5, 30.0)];
        for _ in 0..100 {
            d.step(&grass, 0.01);
        }
        assert!((d.0[0] - 0.3).abs() < 1e-6, "{}", d.0[0]);
        assert_eq!(d.0[2], 0.0);
        assert!((d.0[3] - 0.15).abs() < 1e-6, "{}", d.0[3]);
        let road = [w(0.0, 30.0); 4];
        for _ in 0..100 {
            d.step(&road, 0.01);
        }
        assert!((d.0[0] - 0.03).abs() < 1e-6, "{}", d.0[0]);
        for _ in 0..100 {
            d.step(&road, 0.01);
        }
        assert_eq!(d.0[0], 0.0);
        let mut d = WheelDirt([4.999, 5.0, 6.0, 0.0]);
        d.step(&grass, 0.01);
        assert!((d.0[0] - 5.002).abs() < 1e-6, "{}", d.0[0]);
        assert_eq!(d.0[1], 5.0);
        assert!((d.0[2] - (6.0 - 30.0 * 0.009 * 0.01)).abs() < 1e-9, "{}", d.0[2]);
    }
}
